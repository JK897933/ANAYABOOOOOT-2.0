"""Módulo de comunicación serial bidireccional con ESP32-S3."""

import os
import sys
import json
import math
import re
import queue
import threading
import time
import subprocess
import tkinter as tk
from tkinter import ttk, messagebox
from PIL import Image, ImageTk

try:
    import cv2
    import numpy as np
except ImportError:
    cv2 = None
    np = None

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    serial = None

from libs.board_detector import BoardDetector
from libs.piece_detector import PieceDetector
from libs.camera_manager import open_camera
from libs.game_ai import EMPTY, GATO, RATON
from libs.paths import (
    ROBOT_CONFIG_FILE,
    CALIBRATED_CELLS_FILE,
    BOARD_CONFIG_FILE,
    PIECE_CONFIG_FILE,
    DOCS_DIR,
)
from app.modules.constants import *
from app.modules.kinematics import RobotMK2Kinematics

class RobotSerialMixin:
# ==============================================================================
# ╔════════════════════════════════════════════════════════════════════════════╗
# ║ TEMA 4: PROTOCOLO DE COMUNICACIÓN SERIAL CON ESP32                         ║
# ╚════════════════════════════════════════════════════════════════════════════╝
# ==============================================================================

    def calculate_checksum(self, text):
        """Calcula el Checksum XOR de 8 bits sobre la cadena de payload."""
        cs = 0
        for ch in text:
            cs ^= ord(ch)
        return cs

    def send_angles_command(self, q1, q2, q3, direct=False):
        """
        Transmite una consigna articular al firmware del ESP32 con protocolo $PKT.
        Si direct=True (posiciones calibradas del Calibrador o HOME), envía los ángulos
        exactos sin recortarlos a [-90, 90] ni alterar con backlash para coincidir 1:1 con el Calibrador.
        """
        if getattr(self, 'motors_free_state', False):
            # En modo MOTORES LIBRES, NUNCA transmitir consignas que reactiven torque o causen tics
            return

        if direct:
            cmd_q1 = max(-360.0, min(360.0, float(q1)))
            cmd_q2 = max(-360.0, min(360.0, float(q2)))
            cmd_q3 = max(-360.0, min(360.0, float(q3)))
            self.last_nominal_target = [cmd_q1, cmd_q2, cmd_q3]
            self.last_backlash_offset = [0.0, 0.0, 0.0]
            self.pkt_seq = (self.pkt_seq + 1) % 10000
            payload = f"PKT,{self.pkt_seq},0,ANGLES,{cmd_q1:.2f},{cmd_q2:.2f},{cmd_q3:.2f}"
            cs = self.calculate_checksum(payload)
            self.send_serial_raw(f"${payload}*{cs:02X}\r\n")
            return

        nominal = [float(q1), float(q2), float(q3)]
        compensated = [nominal[0], nominal[1], nominal[2]]

        if not hasattr(self, 'last_nominal_target'):
            self.last_nominal_target = [0.0, 0.0, 0.0]
        if not hasattr(self, 'last_backlash_offset'):
            self.last_backlash_offset = [0.0, 0.0, 0.0]

        is_active = getattr(self, 'backlash_active', False)
        if not is_active and hasattr(self, 'var_backlash_enable'):
            is_active = bool(self.var_backlash_enable.get())

        if is_active:
            ratio = 31.0
            deg_per_turn = 360.0 / ratio  # ~11.6129° de reductor por vuelta de motor NEMA 17

            b_turns = getattr(self, 'backlash_turns', {
                "m1_cw": 0.0, "m1_ccw": 0.0,
                "m2_cw": 0.0, "m2_ccw": 0.0,
                "m3_cw": 0.0, "m3_ccw": 0.0,
            })

            for i in range(3):
                delta = nominal[i] - self.last_nominal_target[i]
                if delta > 0.15:  # Giro en sentido Horario (CW / +)
                    turns = float(b_turns.get(f"m{i+1}_cw", 0.0))
                    offset = turns * deg_per_turn
                    self.last_backlash_offset[i] = offset
                elif delta < -0.15:  # Giro en sentido Antihorario (CCW / -)
                    turns = float(b_turns.get(f"m{i+1}_ccw", 0.0))
                    offset = -turns * deg_per_turn
                    self.last_backlash_offset[i] = offset
                else:
                    offset = self.last_backlash_offset[i]

                compensated[i] = nominal[i] + offset
                self.last_nominal_target[i] = nominal[i]
        else:
            self.last_nominal_target = list(nominal)
            self.last_backlash_offset = [0.0, 0.0, 0.0]

        # REGLA DE OPERACIÓN (LÍMITES CONFIGURADOS):
        l1_min, l1_max = self.kin.limits[0]
        l2_min, l2_max = self.kin.limits[1]
        l3_min, l3_max = self.kin.limits[2]

        m1 = abs(self.last_backlash_offset[0]) + 1.0 if is_active else 0.0
        m2 = abs(self.last_backlash_offset[1]) + 1.0 if is_active else 0.0
        m3 = abs(self.last_backlash_offset[2]) + 1.0 if is_active else 0.0

        cmd_q1 = max(max(-360.0, l1_min - m1), min(min(360.0, l1_max + m1), float(compensated[0])))
        cmd_q2 = max(max(-90.0,  l2_min - m2), min(min(90.0,  l2_max + m2), float(compensated[1])))
        cmd_q3 = max(max(-90.0,  l3_min - m3), min(min(90.0,  l3_max + m3), float(compensated[2])))
        self.pkt_seq = (self.pkt_seq + 1) % 10000
        payload = f"PKT,{self.pkt_seq},0,ANGLES,{cmd_q1:.2f},{cmd_q2:.2f},{cmd_q3:.2f}"
        cs = self.calculate_checksum(payload)
        self.send_serial_raw(f"${payload}*{cs:02X}\r\n")

    def cmd_stop(self):
        """Envía comando de Paro de Emergencia inmediato al robot."""
        self.pkt_seq = (self.pkt_seq + 1) % 10000
        payload = f"PKT,{self.pkt_seq},0,STOP,0.0,0.0,0.0"
        cs = self.calculate_checksum(payload)
        self.send_serial_raw(f"${payload}*{cs:02X}\r\n")

    def toggle_gripper(self):
        """Conmuta el estado del Gripper / Electroimán (ON/OFF) y envía comando al ESP32."""
        self.gripper_state = not self.gripper_state
        st = 1.0 if self.gripper_state else 0.0
        self.pkt_seq = (self.pkt_seq + 1) % 10000
        payload = f"PKT,{self.pkt_seq},0,GRIPPER,{st:.2f},0.0,0.0"
        cs = self.calculate_checksum(payload)
        self.send_serial_raw(f"${payload}*{cs:02X}\r\n")
        self.update_gripper_button()

    def send_gripper_manual(self):
        """Envía al efector el ángulo introducido manualmente por el usuario."""
        try:
            ang = float(self.ent_grp_angle.get())
        except Exception:
            messagebox.showwarning("Valor inválido", "Ingresa un ángulo numérico entre 0 y 180.")
            return
        self.send_gripper_angle(ang)

    def send_gripper_angle(self, angle_deg):
        """Envía un ángulo seguro (0° a 50°) al servo SG90 del efector final."""
        if not (0.0 <= angle_deg <= 50.0):
            messagebox.showwarning("Fuera de rango seguro", "El ángulo seguro del efector debe estar entre 0° y 50° para no dañar la pinza.")
            return
        self.pkt_seq = (self.pkt_seq + 1) % 10000
        payload = f"PKT,{self.pkt_seq},0,GRIPPER_ANG,{angle_deg:.2f},0.0,0.0"
        cs = self.calculate_checksum(payload)
        self.send_serial_raw(f"${payload}*{cs:02X}\r\n")
        self.gripper_state = (angle_deg < 15.0)
        self.update_gripper_button()
        if hasattr(self, 'ent_grp_angle'):
            self.ent_grp_angle.delete(0, tk.END)
            self.ent_grp_angle.insert(0, f"{angle_deg:.1f}")
        if hasattr(self, 'lbl_grp_pos'):
            estado = "Cerrado" if self.gripper_state else "Abierto"
            self.lbl_grp_pos.config(
                text=f"{angle_deg:.1f}° ({estado})",
                fg="#b91c1c" if self.gripper_state else "#15803d"
            )

    def send_serial_raw(self, text):
        """Encola una cadena de texto para envío serial asíncrono sin bloquear el hilo UI."""
        if not (self.running and self.serial_port and self.serial_port.is_open):
            return
        try:
            self._tx_queue.put_nowait(text.encode('utf-8'))
        except queue.Full:
            try:
                self._tx_queue.get_nowait()
                self._tx_queue.put_nowait(text.encode('utf-8'))
            except Exception:
                pass

    def serial_write_loop(self):
        """Hilo dedicado de escritura serial para evitar congelamientos de Tkinter si el USB falla."""
        while self.running:
            try:
                data = self._tx_queue.get(timeout=0.1)
            except queue.Empty:
                continue
            sp = self.serial_port
            if not (self.running and sp and sp.is_open):
                break
            try:
                sp.write(data)
            except serial.SerialTimeoutException:
                print("Advertencia: timeout escribiendo al puerto serial (ESP32 ocupado o desconectado).")
            except Exception as e:
                print(f"Error escribiendo al puerto serial: {e}")
                self.dispatch_ui(self.handle_serial_disconnect)
                break

    def refresh_ports(self):
        """Escanea los puertos serie COM disponibles priorizando el puerto USB del ESP32-S3 (COM12)."""
        if not serial:
            return
        comports = list(serial.tools.list_ports.comports())
        if not comports:
            self.combo_ports['values'] = []
            return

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
        if not preferred and usb_ports:
            preferred = usb_ports[0]
        elif not preferred and final_ports:
            preferred = final_ports[0]

        self.combo_ports['values'] = final_ports
        if preferred:
            self.combo_ports.set(preferred)

    def toggle_connection(self):
        """Abre o cierra la conexión serial con el microcontrolador ESP32."""
        if not serial:
            return
        if not self.running:
            p = self.combo_ports.get()
            if not p:
                return
            try:
                self.serial_port = serial.Serial(
                    port=p,
                    baudrate=115200,
                    bytesize=serial.EIGHTBITS,
                    parity=serial.PARITY_NONE,
                    stopbits=serial.STOPBITS_ONE,
                    timeout=0.1,
                    write_timeout=0.3
                )
                while not self._tx_queue.empty():
                    try:
                        self._tx_queue.get_nowait()
                    except queue.Empty:
                        break
                self.running = True
                self.btn_connect.config(text="Desconectar", bg=COLOR_RED_DANGER)
                self.lbl_status.config(text="● CONECTADO", fg=COLOR_GREEN_SUCCESS)
                self.reader_thread = threading.Thread(target=self.serial_read_loop, daemon=True)
                self.reader_thread.start()
                self.writer_thread = threading.Thread(target=self.serial_write_loop, daemon=True)
                self.writer_thread.start()
                self.after(350, self.query_esp32_limits)
                # Auto-homing al conectar deshabilitado para no interferir con calibración o motores libres
                # self.after(600, self.cmd_homing_switches)
            except Exception as e:
                messagebox.showerror("Error de Conexión", f"No se pudo conectar al puerto {p}:\n{e}")
        else:
            self.handle_serial_disconnect()

    def query_esp32_limits(self):
        """Consulta los límites angulares configurados en la memoria NVS del ESP32."""
        if self.running and self.serial_port and self.serial_port.is_open:
            self.pkt_seq = (self.pkt_seq + 1) % 10000
            payload = f"PKT,{self.pkt_seq},0,GET_LIMITS,0.0,0.0,0.0"
            cs = self.calculate_checksum(payload)
            self.send_serial_raw(f"${payload}*{cs:02X}\r\n")

    def handle_serial_disconnect(self):
        """Maneja el cierre seguro de la conexión serie y actualiza la interfaz gráfica sin bloquear."""
        self.running = False
        sp = self.serial_port
        self.serial_port = None
        if sp is not None:
            def _close_port():
                try:
                    if hasattr(sp, "cancel_write"):
                        sp.cancel_write()
                    if hasattr(sp, "cancel_read"):
                        sp.cancel_read()
                    if sp.is_open:
                        sp.close()
                except Exception:
                    pass
            threading.Thread(target=_close_port, daemon=True).start()
        self.btn_connect.config(text="Conectar ESP32", bg="#0284c7")
        self.lbl_status.config(text="● DESCONECTADO", fg="#64748b")

    def serial_read_loop(self):
        """
        Hilo en segundo plano para recepción continua de telemetría desde el ESP32:
        - Decodificación de tramas robustas $TEL3 con Checksum XOR.
        - Compatibilidad de respaldo con texto ASCII plano por expresiones regulares.
        """
        re_j1 = re.compile(r"J1\(Base\):\s*([-\d.]+)°", re.IGNORECASE)
        re_j2 = re.compile(r"J2\(Hombro\):\s*([-\d.]+)°", re.IGNORECASE)
        re_j3 = re.compile(r"J3\(Codo\):\s*([-\d.]+)°", re.IGNORECASE)

        while self.running and self.serial_port and self.serial_port.is_open:
            try:
                line = self.serial_port.readline().decode('utf-8', errors='ignore').strip()
                if not line:
                    continue

                # 1. Trama enmarcada $TEL3 con Checksum XOR
                if line.startswith('$') and '*' in line:
                    star_idx = line.rfind('*')
                    payload = line[1:star_idx]
                    cs_str = line[star_idx+1:]
                    try:
                        received_cs = int(cs_str, 16)
                        if received_cs == 0 or self.calculate_checksum(payload) == received_cs:
                            parts = payload.split(',')
                            if parts[0] == "TEL3" and len(parts) >= 10:
                                self.current_angles[0] = float(parts[2])
                                self.speeds_hz[0]      = int(parts[3])
                                self.current_angles[1] = float(parts[5])
                                self.speeds_hz[1]      = int(parts[6])
                                self.current_angles[2] = float(parts[8])
                                self.speeds_hz[2]      = int(parts[9])
                                if len(parts) > 10:
                                    self.gripper_state = (parts[10] == '1')
                                if self.motors_free_state:
                                    self.target_angles[0] = self.current_angles[0]
                                    self.target_angles[1] = self.current_angles[1]
                                    self.target_angles[2] = self.current_angles[2]
                                    def _sync_sliders_free():
                                        if hasattr(self, 'sliders_ax') and len(self.sliders_ax) >= 3:
                                            self._suppress_slider_tx = True
                                            try:
                                                for k in range(3):
                                                    self.sliders_ax[k].set(self.current_angles[k])
                                            finally:
                                                self._suppress_slider_tx = False
                                    self.dispatch_ui(_sync_sliders_free)
                                continue

                            # Alarmas de Homing:
                            if parts[0] == "ALARM" and len(parts) >= 3:
                                if parts[1] in ("HOMING_TIMEOUT", "HOMING_SW_STUCK"):
                                    ax_name = f"{parts[2]} (SWITCH TRABADO EN 1)" if parts[1] == "HOMING_SW_STUCK" else parts[2]
                                    self.dispatch_ui(lambda ax=ax_name: self._on_homing_result(False, ax))
                                continue

                            # Confirmación de Homing con Switches
                            if parts[0] == "ACK" and len(parts) >= 3 and parts[2] == "HOMING_OK":
                                self.dispatch_ui(lambda: self._on_homing_result(True, ""))
                                continue

                            # Ángulos informativos de encoders AS5600 (solo lectura, no PID)
                            if parts[0] == "ENC_INFO" and len(parts) >= 4:
                                try:
                                    self.encoder_info_deg = [float(parts[1]), float(parts[2]), float(parts[3])]
                                    if hasattr(self, "lbl_enc_info"):
                                        txt = f"Encoders (Solo Info): M1={self.encoder_info_deg[0]:+.1f}° | M2={self.encoder_info_deg[1]:+.1f}° | M3={self.encoder_info_deg[2]:+.1f}°"
                                        self.dispatch_ui(lambda t=txt: self.lbl_enc_info.config(text=t))
                                except Exception:
                                    pass
                                continue

                            # Estado en vivo de los 3 switches de límite de Home
                            if parts[0] == "SW" and len(parts) >= 4:
                                try:
                                    self.limit_switches = [int(parts[1]), int(parts[2]), int(parts[3])]
                                    if hasattr(self, "lbl_sw_status"):
                                        sw_txt = f"Switches Home: M1[{self.limit_switches[0]}] M2[{self.limit_switches[1]}] M3[{self.limit_switches[2]}]"
                                        sw_fg = COLOR_GREEN_SUCCESS if any(self.limit_switches) else COLOR_TEXT_MUTED
                                        self.dispatch_ui(lambda t=sw_txt, fg=sw_fg: self.lbl_sw_status.config(text=t, fg=fg))
                                except Exception:
                                    pass
                                continue

                            # Trama de telemetría de Encoders: $ENC,1,<valid>,<md>,<raw>,2,...
                            if parts[0] == "ENC" and len(parts) >= 13:
                                now_enc = time.time()
                                for m_idx in range(3):
                                    offset = 1 + m_idx * 4
                                    is_val = (parts[offset + 1] == "1")
                                    if is_val:
                                        self.last_encoder_valid_time[m_idx] = now_enc
                                        self.encoder_status[m_idx]["connected"] = True
                                        self.encoder_status[m_idx]["magnet"]    = (parts[offset + 2] == "1")
                                        self.encoder_status[m_idx]["raw"]       = int(parts[offset + 3])
                                    else:
                                        # Tolerar micro-incomunicaciones: solo alarmar si no hay respuesta tras >= 0.20 segundos
                                        if (now_enc - self.last_encoder_valid_time[m_idx]) >= 0.20:
                                            self.encoder_status[m_idx]["connected"] = False
                                            self.encoder_status[m_idx]["magnet"]    = (parts[offset + 2] == "1")
                                            self.encoder_status[m_idx]["raw"]       = int(parts[offset + 3])
                                continue

                            # Trama individual de Encoder: $TEL,<ID>,<CALIB_DEG>,<RAW>,<SPEED_HZ>,<ERROR>,<STATE>,<AGC>,<MAG_STAT>
                            if parts[0] == "TEL" and len(parts) >= 6:
                                m_idx = int(parts[1]) - 1
                                if 0 <= m_idx < 3:
                                    raw_deg = float(parts[2])
                                    self.current_angles[m_idx] = raw_deg
                                    self.encoder_status[m_idx]["raw"] = int(parts[3])
                                    self.speeds_hz[m_idx] = int(parts[4])
                                    self.last_encoder_valid_time[m_idx] = time.time()
                                    self.encoder_status[m_idx]["connected"] = True
                                    if len(parts) > 8:
                                        self.encoder_status[m_idx]["magnet"] = (parts[8] == "1")
                                continue

                            # Respuesta de diagnóstico de Encoders: $ACK,<seq>,ENC_STATUS,...
                            if len(parts) >= 3 and parts[2] == "ENC_STATUS":
                                for seg in parts[3:]:
                                    if ":" in seg:
                                        sub = seg.split(":")
                                        if len(sub) >= 4:
                                            m_idx = int(sub[0]) - 1
                                            if 0 <= m_idx < 3:
                                                self.encoder_status[m_idx]["connected"] = (sub[1] == "1")
                                                self.encoder_status[m_idx]["magnet"]    = (sub[2] == "1")
                                                self.encoder_status[m_idx]["raw"]       = int(sub[3])
                                continue

                            # Sincronización de Límites de Seguridad: $ACK,<seq>,LIMITS,1:<min>:<max>,...
                            if len(parts) >= 3 and parts[2] == "LIMITS":
                                for seg in parts[3:]:
                                    if ":" in seg:
                                        sub = seg.split(":")
                                        if len(sub) >= 3:
                                            m_idx = int(sub[0]) - 1
                                            if 0 <= m_idx < 3:
                                                lmin_val = float(sub[1])
                                                lmax_val = float(sub[2])
                                                # Asegurar límites amplios para no restringir el movimiento
                                                if m_idx == 0:
                                                    lmin_val = -180.0
                                                    lmax_val = 180.0
                                                elif m_idx == 1:
                                                    lmin_val = -90.0
                                                    lmax_val = 90.0
                                                elif m_idx == 2:
                                                    lmin_val = -90.0
                                                    lmax_val = 90.0
                                                self.kin.limits[m_idx] = (lmin_val, lmax_val)
                                                self.gauge_ranges[m_idx] = (lmin_val, lmax_val)
                                                if m_idx < len(self.sliders_ax):
                                                    self.dispatch_ui(lambda a=m_idx, mn=lmin_val, mx=lmax_val: self.sliders_ax[a].config(from_=mn, to=mx))
                                                if m_idx < len(self.ent_lim_min):
                                                    self.dispatch_ui(lambda a=m_idx, mn=lmin_val: (self.ent_lim_min[a].delete(0, tk.END), self.ent_lim_min[a].insert(0, f"{mn:.1f}")))
                                                if m_idx < len(self.ent_lim_max):
                                                    self.dispatch_ui(lambda a=m_idx, mx=lmax_val: (self.ent_lim_max[a].delete(0, tk.END), self.ent_lim_max[a].insert(0, f"{mx:.1f}")))
                                continue

                            # Respuestas de Calibración de Posición Cero:
                            if len(parts) >= 3 and ("SAVE_GAME" in parts[2] or "LOAD_GAME" in parts[2] or "MOTORS_" in parts[2]):
                                if "SAVE_GAME" in parts[2] or "LOAD_GAME" in parts[2]:
                                    self.zero_calibrated = True
                                    self.motors_free_state = False
                                elif "MOTORS_FREE" in parts[2]:
                                    self.motors_free_state = True
                                elif "MOTORS_LOCK" in parts[2]:
                                    self.motors_free_state = False
                                self.update_zero_bar_ui()
                                continue
                    except ValueError:
                        pass

                # 2. Respaldo por texto ASCII plano y Diagnóstico de Encoders
                if "ALERTA ANTI-CHOQUE" in line or ("ALARM" in line and "STALL" in line):
                    m_match = re.search(r"M([123])", line)
                    m_id = int(m_match.group(1)) if m_match else 0
                    self.dispatch_ui(lambda mi=m_id: self.handle_stall_collision_alarm(mi, 0.0, 0.0))

                re_enc_log = re.compile(r"M([123])\([^)]+\):.*?Raw:\s*(\d+).*?MD:([01])", re.IGNORECASE)
                m_enc = re_enc_log.search(line)
                if m_enc:
                    m_idx = int(m_enc.group(1)) - 1
                    raw_val = int(m_enc.group(2))
                    md_val = (m_enc.group(3) == "1")
                    self.encoder_status[m_idx]["connected"] = True
                    self.encoder_status[m_idx]["magnet"] = md_val
                    self.encoder_status[m_idx]["raw"] = raw_val

                re_boot_ok = re.compile(r"Encoder Motor ([123]).*?OK", re.IGNORECASE)
                mb_ok = re_boot_ok.search(line)
                if mb_ok:
                    self.encoder_status[int(mb_ok.group(1)) - 1]["connected"] = True

                re_boot_fail = re.compile(r"Encoder Motor ([123]).*?NO responde", re.IGNORECASE)
                mb_fail = re_boot_fail.search(line)
                if mb_fail:
                    self.encoder_status[int(mb_fail.group(1)) - 1]["connected"] = False
                m1 = re_j1.search(line)
                if m1:
                    self.current_angles[0] = float(m1.group(1))
                m2 = re_j2.search(line)
                if m2:
                    self.current_angles[1] = float(m2.group(1))
                m3 = re_j3.search(line)
                if m3:
                    self.current_angles[2] = float(m3.group(1))

            except (serial.SerialException, OSError):
                self.handle_serial_disconnect()
                break
            except Exception:
                time.sleep(0.01)


# ==============================================================================
