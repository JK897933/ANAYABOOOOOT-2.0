"""Módulo serial, homing con switches y jogging para el Calibrador de Casillas."""

import os
import sys
import time
import math
import json
import queue
import threading
import subprocess
import tkinter as tk
from tkinter import ttk, messagebox

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    serial = None

from app.modules.constants import *
from app.modules.kinematics import KinematicsEngine

class CalibradorSerialMixin:
    def load_config(self):
        if os.path.exists(self.config_path):
            try:
                with open(self.config_path, "r", encoding="utf-8") as f:
                    return json.load(f)
            except Exception:
                pass
        return {"current_profile": "Prueba 3", "profiles": {}}

    def load_calibrated_cells(self):
        default_data = {str(i): None for i in range(1, 10)}
        default_data["pick"] = None

        if os.path.exists(self.calib_path):
            try:
                with open(self.calib_path, "r", encoding="utf-8") as f:
                    data = json.load(f)
                    grip = data.get("gripper", {})
                    if "open_deg" in grip:
                        self.gripper_open_deg = max(0.0, min(50.0, float(grip["open_deg"])))
                        self.current_gripper_deg = self.gripper_open_deg
                    if "close_deg" in grip:
                        self.gripper_close_deg = max(0.0, min(50.0, float(grip["close_deg"])))
                    if hasattr(self, "var_gripper_deg"):
                        self.var_gripper_deg.set(f"{self.current_gripper_deg:.1f}")
                    for k in default_data:
                        if k in data.get("cells", {}):
                            default_data[k] = data["cells"][k]
                    return default_data
            except Exception:
                pass
        return default_data

    def save_calibrated_cells(self):
        data = {
            "profile_name": self.active_profile,
            "date": time.strftime("%Y-%m-%d %H:%M:%S"),
            "link_lengths": {
                "d1": self.kin.d1,
                "a1": self.kin.a1,
                "a2": self.kin.a2,
                "a3": self.kin.a3
            },
            "gripper": {
                "open_deg": round(self.gripper_open_deg, 1),
                "close_deg": round(self.gripper_close_deg, 1)
            },
            "cells": self.calibrated_cells
        }
        with open(self.calib_path, "w", encoding="utf-8") as f:
            json.dump(data, f, indent=4)

    # --------------------------------------------------------------------------
    # COMUNICACIÓN SERIAL CON ESP32
    # --------------------------------------------------------------------------
    def calculate_checksum(self, text):
        cs = 0
        for ch in text:
            cs ^= ord(ch)
        return cs

    def send_cmd(self, cmd_name, p1=0.0, p2=0.0, p3=0.0, motor_id=0):
        if not (self.serial_running and self.serial_port and self.serial_port.is_open):
            return
        self.pkt_seq = (self.pkt_seq + 1) % 10000
        payload = f"PKT,{self.pkt_seq},{motor_id},{cmd_name},{p1:.2f},{p2:.2f},{p3:.2f}"
        cs = self.calculate_checksum(payload)
        line = f"${payload}*{cs:02X}\r\n"
        try:
            self._tx_queue.put_nowait(line.encode("utf-8"))
        except queue.Full:
            try:
                self._tx_queue.get_nowait()
                self._tx_queue.put_nowait(line.encode("utf-8"))
            except Exception:
                pass

    def serial_tx_loop(self):
        """Hilo de escritura serial no bloqueante para evitar que Tkinter deje de responder."""
        while self.serial_running:
            try:
                data = self._tx_queue.get(timeout=0.1)
            except queue.Empty:
                continue
            sp = self.serial_port
            if not (self.serial_running and sp and sp.is_open):
                break
            try:
                with self._serial_lock:
                    sp.write(data)
            except serial.SerialTimeoutException:
                print("Advertencia: timeout TX Serial (ESP32 ocupado o desconectado).")
            except Exception as e:
                print(f"Error TX Serial: {e}")
                self.after(0, lambda: self._handle_serial_disconnect(auto_retry=True))
                break

    def _handle_serial_disconnect(self, auto_retry=False):
        self.serial_running = False
        sp = self.serial_port
        self.serial_port = None
        if sp is not None:
            def _close():
                try:
                    if hasattr(sp, "cancel_write"):
                        sp.cancel_write()
                    if hasattr(sp, "cancel_read"):
                        sp.cancel_read()
                    if sp.is_open:
                        sp.close()
                except Exception:
                    pass
            threading.Thread(target=_close, daemon=True).start()
        if auto_retry and not self._user_disconnected and self._last_port:
            self.btn_connect.config(text="Cancelar", bg=COLOR_AMBER, fg="#ffffff")
            self.lbl_status.config(text=f"[RECONECTANDO {self._last_port}...]", fg=COLOR_AMBER)
            self.after(1500, self._try_auto_reconnect)
        else:
            self.btn_connect.config(text="Conectar ESP32", bg=COLOR_ACCENT, fg="#ffffff")
            self.lbl_status.config(text="[DESCONECTADO]", fg=COLOR_TEXT_MUTED)

    def _try_auto_reconnect(self):
        if self._user_disconnected or self.serial_running or not self._last_port:
            return
        try:
            self.serial_port = serial.Serial(
                port=self._last_port, baudrate=115200, timeout=0.1, write_timeout=0.3
            )
            while not self._tx_queue.empty():
                try:
                    self._tx_queue.get_nowait()
                except queue.Empty:
                    break
            self.serial_running = True
            self.btn_connect.config(text="Desconectar", bg=COLOR_RED, fg="#ffffff")
            self.lbl_status.config(text=f"[CONECTADO {self._last_port}]", fg=COLOR_GREEN)
            self.rx_thread = threading.Thread(target=self.serial_rx_loop, daemon=True)
            self.rx_thread.start()
            self.tx_thread = threading.Thread(target=self.serial_tx_loop, daemon=True)
            self.tx_thread.start()
        except Exception:
            self.after(1500, self._try_auto_reconnect)

    def refresh_ports(self):
        if not serial:
            return
        comports = list(serial.tools.list_ports.comports())
        usb_ports = []
        other_ports = []
        preferred = None
        for p in comports:
            desc = (p.description or "").upper()
            hwid = (p.hwid or "").upper()
            is_bt = ("BLUETOOTH" in desc or "BTHENUM" in hwid or "VÍNCULO" in desc or "VINCULO" in desc)
            is_esp32 = ("303A" in hwid or "ESP32" in desc or "JTAG" in desc)
            if is_esp32:
                preferred = p.device
                usb_ports.insert(0, p.device)
            elif not is_bt and ("USB" in desc or "UART" in desc or "CH340" in desc or "CP210" in desc):
                usb_ports.append(p.device)
            else:
                other_ports.append(p.device)
        final_ports = usb_ports + other_ports
        self.combo_ports["values"] = final_ports
        if preferred or final_ports:
            self.combo_ports.set(preferred or (usb_ports[0] if usb_ports else final_ports[0]))

    def toggle_connection(self):
        if not serial:
            messagebox.showerror("Error", "pyserial no está instalado.")
            return

        if not self.serial_running and self._user_disconnected:
            port = self.combo_ports.get()
            if not port:
                messagebox.showwarning("Aviso", "Selecciona un puerto COM.")
                return
            try:
                self.serial_port = serial.Serial(
                    port=port, baudrate=115200, timeout=0.1, write_timeout=0.3
                )
                while not self._tx_queue.empty():
                    try:
                        self._tx_queue.get_nowait()
                    except queue.Empty:
                        break
                self._user_disconnected = False
                self._last_port = port
                self.serial_running = True
                self.btn_connect.config(text="Desconectar", bg=COLOR_RED, fg="#ffffff")
                self.lbl_status.config(text=f"[CONECTADO {port}]", fg=COLOR_GREEN)
                self.rx_thread = threading.Thread(target=self.serial_rx_loop, daemon=True)
                self.rx_thread.start()
                self.tx_thread = threading.Thread(target=self.serial_tx_loop, daemon=True)
                self.tx_thread.start()
                # Al conectar, ejecutar Homing con Switches para fijar (0.0°, 0.0°, 0.0°) real
                self.after(500, self.cmd_homing_switches)
            except Exception as e:
                messagebox.showerror("Error de Conexión", f"No se pudo abrir {port}:\n{e}")
        else:
            self._user_disconnected = True
            self._handle_serial_disconnect(auto_retry=False)

    def serial_rx_loop(self):
        err_cnt = 0
        rx_buf = b""
        while self.serial_running:
            sp = self.serial_port
            if not (sp and sp.is_open):
                break
            try:
                chunk = b""
                with self._serial_lock:
                    n = sp.in_waiting
                    if n > 0:
                        chunk = sp.read(min(n, 512))
                if not chunk:
                    time.sleep(0.01)
                    continue
                err_cnt = 0
                rx_buf += chunk
                while b"\n" in rx_buf:
                    raw_line, rx_buf = rx_buf.split(b"\n", 1)
                    line = raw_line.decode("utf-8", errors="ignore").strip()
                    if not line:
                        continue
                    if line.startswith("$") and "*" in line:
                        star = line.rfind("*")
                        payload = line[1:star]
                        parts = payload.split(",")
                        if parts[0] == "TEL3" and len(parts) >= 10:
                            self.current_angles[0] = float(parts[2])
                            self.current_angles[1] = float(parts[5])
                            self.current_angles[2] = float(parts[8])
                        elif parts[0] == "SW" and len(parts) >= 4:
                            sw = [int(parts[1]), int(parts[2]), int(parts[3])]
                            txt = f"SW: M1[{sw[0]}] M2[{sw[1]}] M3[{sw[2]}]"
                            fg = COLOR_GREEN if any(sw) else COLOR_TEXT_MUTED
                            self.after(0, lambda t=txt, c=fg: hasattr(self, "lbl_sw_status") and self.lbl_sw_status.config(text=t, fg=c))
                        elif parts[0] == "ACK" and len(parts) >= 3 and parts[2] == "HOMING_OK":
                            self.after(0, lambda: self._on_homing_result(True, ""))
                        elif parts[0] == "ALARM" and len(parts) >= 3 and parts[1] in ("HOMING_TIMEOUT", "HOMING_SW_STUCK"):
                            ax = f"{parts[2]} (SWITCH TRABADO EN 1)" if parts[1] == "HOMING_SW_STUCK" else parts[2]
                            self.after(0, lambda a=ax: self._on_homing_result(False, a))
            except serial.SerialException:
                err_cnt += 1
                if err_cnt >= 3:
                    self.after(0, lambda: self._handle_serial_disconnect(auto_retry=True))
                    break
                time.sleep(0.05)
            except Exception:
                time.sleep(0.01)

    def _on_homing_result(self, ok, axis_name=""):
        keep_gripper = getattr(self, "_homing_keep_gripper", False)
        self._homing_keep_gripper = False
        if ok:
            self.current_angles = [0.0, 0.0, 0.0]
            self.target_angles = [0.0, 0.0, 0.0]
            self.motors_free_state = False
            if not keep_gripper:
                # Abrir la pinza al ángulo abierto configurado al terminar Home con Switches
                self.gripper_state = False
                self.current_gripper_deg = self.gripper_open_deg
                self.send_cmd("GRIPPER_ANG", self.gripper_open_deg)
                if hasattr(self, "var_gripper_deg"):
                    self.var_gripper_deg.set(f"{self.gripper_open_deg:.1f}")
                if hasattr(self, "btn_gripper"):
                    self.btn_gripper.config(
                        text=f"Pinza SG90: ABIERTA ({self.gripper_open_deg:.0f}°)",
                        bg="#475569"
                    )
            if hasattr(self, "var_x"):
                self.var_x.set("0.00")
                self.var_y.set("0.00")
                self.var_z.set("0.00")
            pinza_txt = "PINZA CERRADA" if keep_gripper else "PINZA ABIERTA"
            self.lbl_mode_pill.config(
                text=f"HOMING OK — CERO (0.0°, 0.0°, 0.0°) FIJADO | {pinza_txt}",
                bg=COLOR_GREEN_BG, fg=COLOR_GREEN
            )
            if hasattr(self, "lbl_xyz_ik_info"):
                self.lbl_xyz_ik_info.config(
                    text=f"Switches en Cero -> M1=0.0°, M2=0.0°, M3=0.0° | {pinza_txt}",
                    fg=COLOR_GREEN
                )
        else:
            self.lbl_mode_pill.config(
                text=f"ERROR HOMING: {axis_name}",
                bg=COLOR_AMBER_BG, fg=COLOR_RED
            )
        ev = getattr(self, "_homing_done_event", None)
        if ev is not None:
            ev.set()

    def reset_table_to_zero(self):
        """Reinicia las 9 casillas y el dispensador a 0.0°, 0.0°, 0.0° (origen de switches)."""
        if not messagebox.askyesno(
            "Poner Tabla en 0",
            "¿Deseas reiniciar las 9 casillas y el dispensador a (0.0°, 0.0°, 0.0°)?"
        ):
            return
        now = time.strftime("%H:%M:%S")
        for key in [str(i) for i in range(1, 10)] + ["pick"]:
            self.calibrated_cells[key] = {
                "angles": [0.0, 0.0, 0.0],
                "cartesian": [0.0, 0.0, 0.0],
                "gripper_deg": round(self.gripper_open_deg, 1),
                "gripper_open": True,
                "recorded_at": now
            }
        self.save_calibrated_cells()
        self.update_cells_display()
        if hasattr(self, "var_x"):
            self.var_x.set("0.00")
            self.var_y.set("0.00")
            self.var_z.set("0.00")

    # --------------------------------------------------------------------------
    # COMANDOS DE CONTROL
    # --------------------------------------------------------------------------
    def cmd_motors_free(self):
        self.motors_free_state = True
        self.send_cmd("MOTORS_FREE")
        self.lbl_mode_pill.config(text="MOTORES LIBRES (MOVER A MANO)", bg=COLOR_AMBER_BG, fg=COLOR_AMBER)

    def cmd_motors_lock(self):
        self.motors_free_state = False
        self.target_angles = list(self.current_angles)
        self.send_cmd("LOCK")
        self.lbl_mode_pill.config(text="MOTORES BLOQUEADOS (CON TORQUE)", bg=COLOR_BLUE_BG, fg=COLOR_BLUE)

    def cmd_home(self):
        self.motors_free_state = False
        self.send_cmd("HOME")
        self.lbl_mode_pill.config(text="MOTORES BLOQUEADOS (CON TORQUE)", bg=COLOR_BLUE_BG, fg=COLOR_BLUE)

    def cmd_homing_switches(self, keep_gripper=False):
        """Ejecuta en la ESP32 la rutina de Homing físico (M3 -> M2 -> M1)."""
        self.motors_free_state = False
        self._homing_keep_gripper = bool(keep_gripper)
        if not keep_gripper:
            self.gripper_state = False
            self.current_gripper_deg = self.gripper_open_deg
            self.send_cmd("GRIPPER_ANG", self.gripper_open_deg)
            if hasattr(self, "var_gripper_deg"):
                self.var_gripper_deg.set(f"{self.gripper_open_deg:.1f}")
            if hasattr(self, "btn_gripper"):
                self.btn_gripper.config(
                    text=f"Pinza SG90: ABIERTA ({self.gripper_open_deg:.0f}°)",
                    bg="#475569"
                )
        self.send_cmd("HOMING")
        self.lbl_mode_pill.config(text="HOMING CON SWITCHES EN CURSO (3s c/u)...", bg=COLOR_AMBER_BG, fg=COLOR_AMBER)

    def return_to_home_with_switches(self, keep_gripper=False, timeout=45.0):
        """
        Regresa rápido cerca de (0°, 0°, 0°) para despegar del tablero y luego
        ejecuta HOMING físico presionando y confirmando los 3 switches (3 s c/u).
        """
        self.target_angles = [0.0, 0.0, 0.0]
        self.after(0, lambda: (
            self.var_x.set("0.00"),
            self.var_y.set("0.00"),
            self.var_z.set("0.00")
        ) if hasattr(self, "var_x") else None)
        self.send_cmd("ANGLES", 0.0, 0.0, 0.0)
        self._wait_angles_reached([0.0, 0.0, 0.0], timeout=5.0)

        if self.serial_running and self.serial_port and self.serial_port.is_open:
            if not hasattr(self, "_homing_done_event") or self._homing_done_event is None:
                self._homing_done_event = threading.Event()
            self._homing_done_event.clear()
            self.after(0, lambda kg=keep_gripper: self.cmd_homing_switches(keep_gripper=kg))
            self._homing_done_event.wait(timeout=timeout)

    def toggle_gripper(self):
        self.gripper_state = not self.gripper_state
        ang = self.gripper_close_deg if self.gripper_state else self.gripper_open_deg
        self.current_gripper_deg = ang
        if hasattr(self, "var_gripper_deg"):
            self.var_gripper_deg.set(f"{ang:.1f}")
        self.send_cmd("GRIPPER_ANG", ang)
        self.btn_gripper.config(
            text=f"Pinza SG90: CERRADA ({ang:.0f}°)" if self.gripper_state else f"Pinza SG90: ABIERTA ({ang:.0f}°)",
            bg=COLOR_GREEN if self.gripper_state else "#475569"
        )

    def move_gripper_angle(self):
        try:
            ang = max(0.0, min(50.0, float(self.var_gripper_deg.get())))
        except ValueError:
            messagebox.showerror("Valor inválido", "Ingresa un ángulo válido para la pinza (0° a 180°).")
            return
        self.current_gripper_deg = ang
        self.gripper_state = abs(ang - self.gripper_close_deg) < abs(ang - self.gripper_open_deg)
        self.send_cmd("GRIPPER_ANG", ang)
        self.btn_gripper.config(
            text=f"Pinza SG90: {'CERRADA' if self.gripper_state else 'ABIERTA'} ({ang:.0f}°)",
            bg=COLOR_GREEN if self.gripper_state else "#475569"
        )

    def save_gripper_preset(self, is_open):
        try:
            ang = max(0.0, min(50.0, float(self.var_gripper_deg.get())))
        except ValueError:
            messagebox.showerror("Valor inválido", "Ingresa un ángulo válido para la pinza (0° a 180°).")
            return
        if is_open:
            self.gripper_open_deg = ang
        else:
            self.gripper_close_deg = ang
        self.current_gripper_deg = ang
        self.save_calibrated_cells()
        if hasattr(self, "lbl_gripper_presets"):
            self.lbl_gripper_presets.config(
                text=f"Guardado -> Abierta: {self.gripper_open_deg:.0f}° | Cerrada (Agarrar): {self.gripper_close_deg:.0f}°",
                fg=COLOR_GREEN
            )

    def jog_axis(self, axis_idx, delta_deg):
        self.motors_free_state = False
        new_ang = list(self.target_angles)
        new_ang[axis_idx] = round(new_ang[axis_idx] + delta_deg, 2)
        self.target_angles = new_ang
        if hasattr(self, "var_x"):
            self.var_x.set(f"{new_ang[0]:.2f}")
            self.var_y.set(f"{new_ang[1]:.2f}")
            self.var_z.set(f"{new_ang[2]:.2f}")
        self.send_cmd("ANGLES", new_ang[0], new_ang[1], new_ang[2])
        self.lbl_mode_pill.config(text="MOTORES BLOQUEADOS (CON TORQUE)", bg=COLOR_BLUE_BG, fg=COLOR_BLUE)

    def jog_direction(self, d_m1=0.0, d_m2=0.0, d_m3=0.0):
        """Mueve el robot directamente en los sentidos reales desde el cero de los switches."""
        self.motors_free_state = False
        try:
            step = float(self.var_jog_step.get().replace("°", "").strip())
        except Exception:
            step = 5.0
        new_ang = [
            round(self.target_angles[0] + d_m1 * step, 2),
            round(self.target_angles[1] + d_m2 * step, 2),
            round(self.target_angles[2] + d_m3 * step, 2),
        ]
        self.target_angles = new_ang
        if hasattr(self, "var_x"):
            self.var_x.set(f"{new_ang[0]:.2f}")
            self.var_y.set(f"{new_ang[1]:.2f}")
            self.var_z.set(f"{new_ang[2]:.2f}")
        self.send_cmd("ANGLES", new_ang[0], new_ang[1], new_ang[2])
        self.lbl_mode_pill.config(text="MOTORES BLOQUEADOS (CON TORQUE)", bg=COLOR_BLUE_BG, fg=COLOR_BLUE)
        if hasattr(self, "lbl_xyz_ik_info"):
            self.lbl_xyz_ik_info.config(
                text=f"Objetivo -> M1={new_ang[0]:+.1f}°, M2={new_ang[1]:+.1f}°, M3={new_ang[2]:+.1f}°",
                fg=COLOR_BLUE
            )

