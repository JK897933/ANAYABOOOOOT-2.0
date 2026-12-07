"""Módulo de animación principal, perfiles, asistente de inicio, diagnósticos y plantilla 2D."""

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
    APP_DIR,
    ROBOT_CONFIG_FILE,
    CALIBRATED_CELLS_FILE,
    BOARD_CONFIG_FILE,
    PIECE_CONFIG_FILE,
    DOCS_DIR,
)
from app.modules.constants import *
from app.modules.kinematics import RobotMK2Kinematics

class RobotModalsMixin:
# ╔════════════════════════════════════════════════════════════════════════════╗
# ║ TEMA 11: CICLO DE ANIMACIÓN PRINCIPAL Y PUNTO DE ENTRADA                   ║
# ╚════════════════════════════════════════════════════════════════════════════╝
# ==============================================================================

    def draw_encoder_graph(self):
        """Dibuja la gráfica en tiempo real de los 3 encoders AS5600 (solo monitoreo, sin PID)."""
        if not hasattr(self, "canvas_enc_graph"):
            return
        cv = self.canvas_enc_graph
        cv.delete("all")
        w = cv.winfo_width()
        h = cv.winfo_height()
        if w < 40 or h < 30:
            return

        # Rejilla horizontal (-90°, 0°, +90°)
        pad_l, pad_r, pad_t, pad_b = 30, 8, 8, 10
        gw = max(10, w - pad_l - pad_r)
        gh = max(10, h - pad_t - pad_b)

        for deg_ref in (-90, -45, 0, 45, 90):
            y_ref = pad_t + gh * (1.0 - (deg_ref + 90.0) / 180.0)
            col = "#cbd5e1" if deg_ref == 0 else "#f1f5f9"
            cv.create_line(pad_l, y_ref, w - pad_r, y_ref, fill=col, width=1)
            if deg_ref in (-90, 0, 90):
                cv.create_text(pad_l - 3, y_ref, text=f"{deg_ref}°", anchor="e", fill="#64748b", font=("Consolas", 7))

        colors_enc = ("#0284c7", "#16a34a", "#d97706")
        n_max = getattr(self, "enc_history_max", 120)

        for ax in range(3):
            hist = self.enc_history[ax]
            if len(hist) < 2:
                continue
            pts = []
            for idx, val in enumerate(hist):
                clamped = max(-90.0, min(90.0, val))
                px = pad_l + (idx / max(1, n_max - 1)) * gw
                py = pad_t + gh * (1.0 - (clamped + 90.0) / 180.0)
                pts.extend([px, py])
            cv.create_line(*pts, fill=colors_enc[ax], width=1.8, smooth=False)

    def animate(self):
        """
        Bucle recurrente de animación y telemetría a 25 FPS (~40 ms):
          1. Despacha tareas de interfaz seguras encoladas en `ui_queue`.
          2. Interpola suavemente el movimiento angular en modo simulación virtual.
          3. Dibuja los velocímetros semicirculares por articulación.
          4. Renderiza la escena 3D y el feed de la WebCam.
          5. Recalcula los torques dinámicos de Lagrange-Euler y verifica sobrecargas.
        """
        # 1. Despacho seguro de callbacks GUI encolados
        while not self.ui_queue.empty():
            try:
                fn, a_args, a_kwargs = self.ui_queue.get_nowait()
                fn(*a_args, **a_kwargs)
            except Exception:
                break

        # 2. Interpolación suave de ángulos en modo simulación
        if not self.running:
            speed_deg = 2.4  # Grados por fotograma (~60 °/s)
            for ax in range(3):
                diff = self.target_angles[ax] - self.current_angles[ax]
                if abs(diff) > 0.05:
                    step = min(abs(diff), speed_deg)
                    self.current_angles[ax] += math.copysign(step, diff)
                    self.sliders_ax[ax].set(self.current_angles[ax])
                else:
                    self.current_angles[ax] = self.target_angles[ax]

        # 3. Actualización visual de lecturas y gráfica de encoders (sin PID)
        for ax in range(3):
            self.draw_single_gauge(ax)
            self.gauge_labels[ax].config(text=f"{self.current_angles[ax]:06.2f}°")
            if hasattr(self, 'encoder_readout_labels') and ax < len(self.encoder_readout_labels):
                enc_val = self.encoder_info_deg[ax] if self.running else self.current_angles[ax]
                self.encoder_readout_labels[ax].config(text=f"Enc: {enc_val:+.1f}°")
            if hasattr(self, 'enc_history'):
                enc_val = self.encoder_info_deg[ax] if self.running else self.current_angles[ax]
                self.enc_history[ax].append(enc_val)
                if len(self.enc_history[ax]) > self.enc_history_max:
                    self.enc_history[ax].pop(0)
            if hasattr(self, 'lbl_turns_nema') and ax < len(self.lbl_turns_nema):
                turns_equiv = (self.current_angles[ax] * 31.0) / 360.0
                self.lbl_turns_nema[ax].config(text=f"NEMA 17: {turns_equiv:5.2f} / 31.0 revs")
            if ax < len(self.encoder_badge_labels):
                st = self.encoder_status[ax]
                if not self.running:
                    self.encoder_badge_labels[ax].config(
                        text="● NO SERIAL", bg="#1e293b", fg="#64748b"
                    )
                    self.encoder_raw_labels[ax].config(text="Raw: ----", fg="#64748b")
                else:
                    if st["connected"] and st["magnet"]:
                        self.encoder_badge_labels[ax].config(
                            text="● ENCODER OK (IMÁN DETECTADO)", bg="#dcfce7", fg="#15803d", relief=tk.SOLID, bd=1
                        )
                        self.encoder_raw_labels[ax].config(text=f"Raw: {st['raw']:04d}", fg="#0f172a")
                    elif st["connected"] and not st["magnet"]:
                        self.encoder_badge_labels[ax].config(
                            text="▲ I2C OK (SIN IMÁN)", bg="#fef3c7", fg="#92400e", relief=tk.SOLID, bd=1
                        )
                        self.encoder_raw_labels[ax].config(text=f"Raw: {st['raw']:04d}", fg="#f59e0b")
                    else:
                        self.encoder_badge_labels[ax].config(
                            text="● DESCONECTADO (ERROR I2C)", bg="#fee2e2", fg="#991b1b", relief=tk.SOLID, bd=1
                        )
                        self.encoder_raw_labels[ax].config(text="Raw: N/A", fg="#ef4444")

        self.draw_encoder_graph()

        # 4. Redibujado de la escena 3D interactiva y cámara
        self.draw_simulation()
        self.update_video_canvas()

        # 5. Cálculo y monitoreo en tiempo real de torques de gravedad
        t1, t2, t3 = self.kin.calculate_lagrange_torques(
            self.current_angles[0], self.current_angles[1], self.current_angles[2]
        )
        self.lbl_torques.config(
            text=f"τ1 (Base):   {t1:+.3f} N·m\nτ2 (Hombro): {t2:+.3f} N·m\nτ3 (Codo):   {t3:+.3f} N·m"
        )
        if hasattr(self, 'lbl_zero_quick_angles'):
            self.lbl_zero_quick_angles.config(
                text=f"M1: {self.current_angles[0]:+06.2f}° | M2: {self.current_angles[1]:+06.2f}° | M3: {self.current_angles[2]:+06.2f}°"
            )
        if abs(t2) > 1.8:
            self.lbl_torque_warning.config(text="Alerta: Carga de Hombro alta (>1.8 N·m)", fg=COLOR_RED_DANGER)
        else:
            self.lbl_torque_warning.config(text="● Carga dentro del rango nominal", fg=COLOR_GREEN_SUCCESS)

        # Planificar siguiente fotograma a 40 ms (25 FPS)
        self.after(40, self.animate)


    def cmd_zero_encoder(self, motor_id=0):
        """Fija el cero (tara) del encoder seleccionado (1..3 o 0 para todos)."""
        self.pkt_seq = (self.pkt_seq + 1) % 10000
        payload = f"PKT,{self.pkt_seq},{motor_id},ZERO,0.0,0.0,0.0"
        cs = self.calculate_checksum(payload)
        self.send_serial_raw(f"${payload}*{cs:02X}\r\n")
        if motor_id == 0:
            self.send_serial_raw("ZERO\n")
            for i in range(3):
                self.current_angles[i] = 0.0
                self.target_angles[i] = 0.0
        elif 1 <= motor_id <= 3:
            self.current_angles[motor_id - 1] = 0.0
            self.target_angles[motor_id - 1] = 0.0

    def cmd_reset_zero_encoder(self, motor_id=0):
        """Restaura el ángulo absoluto sin offset del encoder seleccionado."""
        self.pkt_seq = (self.pkt_seq + 1) % 10000
        payload = f"PKT,{self.pkt_seq},{motor_id},RESET_ZERO,0.0,0.0,0.0"
        cs = self.calculate_checksum(payload)
        self.send_serial_raw(f"${payload}*{cs:02X}\r\n")

    # ==========================================================================
    # SISTEMA GESTOR DE PERFILES Y ASISTENTE DE INICIO DEL ROBOT
    # ==========================================================================
    def load_robot_config_file(self):
        """Carga el archivo de configuración persistente robot_config.json con tolerancia a fallos."""
        default_cfg = {
            "current_profile": "Robot MK2 Gato 31:1 (Predeterminado)",
            "profiles": {
                "Robot MK2 Gato 31:1 (Predeterminado)": {
                    "name": "Robot MK2 Gato 31:1 (Predeterminado)",
                    "description": "Configuración estándar SolidWorks con reductores cicloidales 31:1 y electroimán en GPIO 7",
                    "date": "2026-10-30",
                    "geometry": {"d1": 10.0, "a1": 11.0, "a2": 32.922, "a3": 32.934},
                    "reduction": {"m1": 31.0, "m2": 31.0, "m3": 31.0},
                    "limits": {"m1": [-60.0, 60.0], "m2": [-60.0, 60.0], "m3": [0.0, 45.0]},
                    "tool": {"type": "Electroimán 12V (GPIO 7)", "pick_z": 6.0, "place_z": 3.0, "hover_z": 8.0},
                    "dynamics": {"speed_mode": "Normal (2400 Hz)", "max_speed_hz": 2400, "accel_hz_s": 2500},
                    "zero_calibrated": True
                }
            }
        }
        if not os.path.exists(self.config_file_path):
            self.save_robot_config_file(default_cfg)
            return default_cfg
        try:
            with open(self.config_file_path, "r", encoding="utf-8") as f:
                data = json.load(f)
                if "profiles" not in data or not data["profiles"]:
                    return default_cfg
                return data
        except Exception as e:
            print(f"Error leyendo robot_config.json: {e}")
            return default_cfg

    def save_robot_config_file(self, config_data=None):
        """Guarda los perfiles y el perfil activo en robot_config.json."""
        if config_data is None:
            config_data = getattr(self, "robot_config", {})
        try:
            with open(self.config_file_path, "w", encoding="utf-8") as f:
                json.dump(config_data, f, indent=4, ensure_ascii=False)
            return True
        except Exception as e:
            print(f"Error guardando robot_config.json: {e}")
            return False

    def apply_robot_profile(self, profile_name, silent=False):
        """Aplica las características del perfil seleccionado a la cinemática, sliders, GUI y firmware."""
        profiles = self.robot_config.get("profiles", {})
        if profile_name not in profiles:
            return False
        p = profiles[profile_name]
        self.active_profile_name = profile_name
        self.robot_config["current_profile"] = profile_name
        self.save_robot_config_file(self.robot_config)

        # 1. Actualizar Geometría en Cinemática Analítica (Base Z=0, Hombro Z=18 cm)
        geom = p.get("geometry", {})
        d1 = float(geom.get("d1", 18.0))
        a1 = float(geom.get("a1", 11.0))
        a2 = float(geom.get("a2", 32.922))
        a3 = float(geom.get("a3", 32.934))
        self.kin.d1 = d1; self.kin.d1_m = d1 / 100.0
        self.kin.a1 = a1; self.kin.a1_m = a1 / 100.0
        self.kin.a2 = a2; self.kin.a2_m = a2 / 100.0
        self.kin.a3 = a3; self.kin.a3_m = a3 / 100.0

        # 2. Actualizar Límites Angulares de Seguridad
        lims = p.get("limits", {})
        raw_m1 = lims.get("m1", [-180.0, 180.0])
        l_m1 = (min(float(raw_m1[0]), float(raw_m1[1])), max(float(raw_m1[0]), float(raw_m1[1])))

        raw_m2 = lims.get("m2", [-90.0, 95.0])
        l_m2 = (min(float(raw_m2[0]), float(raw_m2[1])), max(float(raw_m2[0]), float(raw_m2[1])))

        raw_m3 = lims.get("m3", [0.0, 85.0])
        l_m3 = (min(float(raw_m3[0]), float(raw_m3[1])), max(float(raw_m3[0]), float(raw_m3[1])))
        self.kin.limits = [l_m1, l_m2, l_m3]
        self.gauge_ranges = [l_m1, l_m2, l_m3]

        # 2b. Cargar Compensación de Backlash (Vueltas Extras Motor NEMA 17)
        b_turns = p.get("backlash_turns", {})
        self.backlash_turns = {
            "m1_cw": float(b_turns.get("m1_cw", 0.0)),
            "m1_ccw": float(b_turns.get("m1_ccw", 0.0)),
            "m2_cw": float(b_turns.get("m2_cw", 0.0)),
            "m2_ccw": float(b_turns.get("m2_ccw", 0.0)),
            "m3_cw": float(b_turns.get("m3_cw", 0.0)),
            "m3_ccw": float(b_turns.get("m3_ccw", 0.0)),
        }
        b_enabled = bool(p.get("backlash_enabled", False))
        self.backlash_active = b_enabled
        if hasattr(self, 'var_backlash_enable'):
            self.var_backlash_enable.set(b_enabled)

        if hasattr(self, 'ent_backlash_cw') and hasattr(self, 'ent_backlash_ccw'):
            for m_i in range(3):
                if m_i < len(self.ent_backlash_cw):
                    self.ent_backlash_cw[m_i].delete(0, tk.END)
                    self.ent_backlash_cw[m_i].insert(0, f"{self.backlash_turns[f'm{m_i+1}_cw']:.2f}")
                if m_i < len(self.ent_backlash_ccw):
                    self.ent_backlash_ccw[m_i].delete(0, tk.END)
                    self.ent_backlash_ccw[m_i].insert(0, f"{self.backlash_turns[f'm{m_i+1}_ccw']:.2f}")

        self._update_backlash_button_ui()

        # Actualizar casillas y dispensador según la geometría del perfil
        self.recalculate_board_cells()

        if hasattr(self, 'sliders_ax') and len(self.sliders_ax) >= 3:
            for idx, lim in enumerate([l_m1, l_m2, l_m3]):
                self.sliders_ax[idx].config(from_=lim[0], to=lim[1])
        if hasattr(self, 'ent_lim_min') and len(self.ent_lim_min) >= 3:
            for idx, lim in enumerate([l_m1, l_m2, l_m3]):
                self.ent_lim_min[idx].delete(0, tk.END); self.ent_lim_min[idx].insert(0, f"{lim[0]:.1f}")
                self.ent_lim_max[idx].delete(0, tk.END); self.ent_lim_max[idx].insert(0, f"{lim[1]:.1f}")

        # 3. Transmitir Límites al Firmware ESP32 si está conectado
        if self.running and self.serial_port and self.serial_port.is_open:
            for idx, lim in enumerate([l_m1, l_m2, l_m3]):
                self.pkt_seq = (self.pkt_seq + 1) % 10000
                payload = f"PKT,{self.pkt_seq},{idx+1},LIMITS,{lim[0]:.1f},{lim[1]:.1f},0.0"
                cs = self.calculate_checksum(payload)
                self.send_serial_raw(f"${payload}*{cs:02X}\r\n")

        # 4. Actualizar Botón de Perfil en la barra superior
        if hasattr(self, 'btn_robot_config'):
            self.btn_robot_config.config(text=f"Perfil: {profile_name[:16]}")

        # 5. Estado de Calibración de Posición Cero Persistente
        self.zero_calibrated = bool(p.get("zero_calibrated", True))
        self.motors_free_state = not self.zero_calibrated
        self.update_zero_bar_ui()

        if not silent:
            messagebox.showinfo("Perfil Aplicado", f"Se cargó con éxito el perfil de robot:\n\n'{profile_name}'\n\nGeometría, límites y parámetros actualizados correctamente.")
        return True

    def show_startup_robot_wizard(self, initial_view="welcome"):
        """
        Asistente de Inicio Interactivo:
          - Paso 1: Pregunta si desea 'Cargar Robot Guardado' o 'Configurar Robot Nuevo'.
          - Paso 2: Permite configurar y guardar las características completas del manipulador:
            * Posición Cero (Calibración de Origen y encoders AS5600 en vivo).
            * Geometría de eslabones (d1, a1, a2, a3).
            * Relación de reducción cicloidal (31:1).
            * Límites de seguridad mecánica.
            * Efector final y alturas del tablero.
            * Dinámica y velocidad máxima.
        """
        modal = tk.Toplevel(self)
        modal.title("Asistente de Inicio — Selección y Características del Manipulador (3 GDL)")
        modal.geometry("940x720")
        modal.minsize(860, 640)
        modal.configure(bg=COLOR_BG_MAIN)
        modal.transient(self)

        modal_running = [True]
        def on_modal_close():
            modal_running[0] = False
            modal.destroy()
        modal.protocol("WM_DELETE_WINDOW", on_modal_close)

        view_container = tk.Frame(modal, bg=COLOR_BG_MAIN)
        view_container.pack(fill=tk.BOTH, expand=True)

        def clear_view():
            for w in view_container.winfo_children():
                w.destroy()

        # ======================================================================
        # VISTA 1: BIENVENIDA — CARGAR ROBOT vs NUEVO ROBOT
        # ======================================================================
        def render_welcome_view():
            clear_view()

            # Encabezado principal
            hdr = tk.Frame(view_container, bg=COLOR_BG_PANEL, padx=16, pady=14, highlightthickness=1, highlightbackground=COLOR_BORDER)
            hdr.pack(fill=tk.X, padx=16, pady=(14, 10))

            tk.Label(
                hdr, text="BIENVENIDO AL SISTEMA DE CONTROL CINEMÁTICO ROBOT 3 GDL",
                bg=COLOR_BG_PANEL, fg=COLOR_ACCENT, font=("Segoe UI", 13, "bold")
            ).pack(anchor=tk.W)

            tk.Label(
                hdr,
                text="Para comenzar a operar el brazo robótico, selecciona si deseas cargar un robot previamente guardado\n"
                     "o configurar un robot nuevo con sus características mecánicas, reducciones cicloidales y posición cero.",
                bg=COLOR_BG_PANEL, fg=COLOR_TEXT_MUTED, font=("Segoe UI", 9), justify=tk.LEFT
            ).pack(anchor=tk.W, pady=(6, 0))

            # Contenedor dividido en 2 columnas: CARGAR ROBOT (izq) y NUEVO ROBOT (der)
            body = tk.Frame(view_container, bg=COLOR_BG_MAIN)
            body.pack(fill=tk.BOTH, expand=True, padx=16, pady=6)

            # --- TARJETA 1: CARGAR ROBOT GUARDADO ---
            card_load = tk.Frame(body, bg=COLOR_BG_PANEL, padx=14, pady=12, highlightthickness=1, highlightbackground=COLOR_BORDER)
            card_load.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(0, 8))

            c_hdr = tk.Frame(card_load, bg=COLOR_BG_PANEL)
            c_hdr.pack(fill=tk.X)
            tk.Label(c_hdr, text="CARGAR ROBOT GUARDADO", bg=COLOR_BG_PANEL, fg=COLOR_CYAN_ACCENT, font=("Segoe UI", 11, "bold")).pack(side=tk.LEFT)
            tk.Label(c_hdr, text="PERFILES EN DISCO", bg="#dbeafe", fg="#1e40af", relief=tk.SOLID, bd=1, font=("Segoe UI", 8, "bold"), padx=6, pady=2).pack(side=tk.RIGHT)

            tk.Label(
                card_load,
                text="Recupera la configuración de eslabones, límites seguros, herramienta y calibración de un robot guardado.",
                bg=COLOR_BG_PANEL, fg=COLOR_TEXT_MUTED, font=("Segoe UI", 8), justify=tk.LEFT, wraplength=380
            ).pack(anchor=tk.W, pady=(6, 10))

            tk.Label(card_load, text="Selecciona el Perfil del Robot:", bg=COLOR_BG_PANEL, fg=COLOR_TEXT_PRIMARY, font=("Segoe UI", 8, "bold")).pack(anchor=tk.W)

            profiles = self.robot_config.get("profiles", {})
            profile_names = list(profiles.keys())
            combo_prof = ttk.Combobox(card_load, values=profile_names, state="readonly", font=("Segoe UI", 9))
            if self.active_profile_name in profile_names:
                combo_prof.set(self.active_profile_name)
            elif profile_names:
                combo_prof.set(profile_names[0])
            combo_prof.pack(fill=tk.X, pady=(4, 10))

            # Caja de detalles del perfil seleccionado
            f_specs = tk.Frame(card_load, bg=COLOR_BG_CARD, padx=10, pady=8, highlightthickness=1, highlightbackground=COLOR_BORDER)
            f_specs.pack(fill=tk.BOTH, expand=True, pady=4)

            lbl_spec_title = tk.Label(f_specs, text="Ficha Técnica del Perfil:", bg=COLOR_BG_CARD, fg=COLOR_CYAN_ACCENT, font=("Segoe UI", 8, "bold"))
            lbl_spec_title.pack(anchor=tk.W)

            lbl_spec_details = tk.Label(f_specs, text="", bg=COLOR_BG_CARD, fg=COLOR_TEXT_PRIMARY, font=("Consolas", 8), justify=tk.LEFT)
            lbl_spec_details.pack(anchor=tk.W, pady=4)

            def update_specs_card(*_):
                sel = combo_prof.get()
                p = profiles.get(sel, {})
                geom = p.get("geometry", {})
                lim = p.get("limits", {})
                red = p.get("reduction", {})
                tool = p.get("tool", {})
                dyn = p.get("dynamics", {})

                txt = (
                    f"• Geometría: d1={geom.get('d1', 18.0)}cm | a1={geom.get('a1', 11.0)}cm\n"
                    f"             a2={geom.get('a2', 32.922)}cm | a3={geom.get('a3', 32.934)}cm\n"
                    f"• Reducción: M1={red.get('m1', 31)}:1 | M2={red.get('m2', 31)}:1 | M3={red.get('m3', 31)}:1\n"
                    f"• Límites:   M1 {lim.get('m1', [-60,60])}° | M2 {lim.get('m2', [0,95])}°\n"
                    f"             M3 {lim.get('m3', [-165,5])}°\n"
                    f"• Efector:   {tool.get('type', 'Electroimán')} (Z_pick={tool.get('pick_z', 6)}cm)\n"
                    f"• Dinámica:  {dyn.get('speed_mode', 'Normal 2400 Hz')}"
                )
                lbl_spec_details.config(text=txt)

            combo_prof.bind("<<ComboboxSelected>>", update_specs_card)
            update_specs_card()

            def on_load_click():
                sel = combo_prof.get()
                if sel:
                    self.apply_robot_profile(sel)
                    if self.running and self.serial_port and self.serial_port.is_open:
                        self.cmd_load_game()
                    on_modal_close()

            def on_edit_click():
                sel = combo_prof.get()
                p = profiles.get(sel, {})
                render_config_view(profile_data=p)

            btn_box_l = tk.Frame(card_load, bg=COLOR_BG_PANEL)
            btn_box_l.pack(fill=tk.X, pady=(10, 0))

            tk.Button(
                btn_box_l, text="Editar Características", bg="#e2e8f0", fg=COLOR_TEXT_PRIMARY,
                activebackground="#cbd5e1", font=("Segoe UI", 8, "bold"), relief=tk.SOLID, bd=1, padx=10, pady=6,
                cursor="hand2", command=on_edit_click
            ).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4))

            tk.Button(
                btn_box_l, text="CARGAR Y CONTINUAR", bg="#15803d", fg="#ffffff",
                activebackground="#166534", font=("Segoe UI", 9, "bold"), relief=tk.FLAT, padx=12, pady=6,
                cursor="hand2", command=on_load_click
            ).pack(side=tk.RIGHT, fill=tk.X, expand=True, padx=(4, 0))

            # --- TARJETA 2: NUEVO ROBOT ---
            card_new = tk.Frame(body, bg=COLOR_BG_PANEL, padx=14, pady=12, highlightthickness=1, highlightbackground=COLOR_BORDER)
            card_new.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True, padx=(8, 0))

            cnew_hdr = tk.Frame(card_new, bg=COLOR_BG_PANEL)
            cnew_hdr.pack(fill=tk.X)
            tk.Label(cnew_hdr, text="NUEVO ROBOT", bg=COLOR_BG_PANEL, fg=COLOR_GREEN_SUCCESS, font=("Segoe UI", 11, "bold")).pack(side=tk.LEFT)
            tk.Label(cnew_hdr, text="ASISTENTE COMPLETO", bg="#dcfce7", fg="#15803d", relief=tk.SOLID, bd=1, font=("Segoe UI", 8, "bold"), padx=6, pady=2).pack(side=tk.RIGHT)

            tk.Label(
                card_new,
                text="Configura un nuevo manipulador o adapta los parámetros mecánicos y electrónicos a tu prototipo:",
                bg=COLOR_BG_PANEL, fg=COLOR_TEXT_MUTED, font=("Segoe UI", 8), justify=tk.LEFT, wraplength=380
            ).pack(anchor=tk.W, pady=(6, 12))

            items_box = tk.Frame(card_new, bg=COLOR_BG_CARD, padx=12, pady=10, highlightthickness=1, highlightbackground=COLOR_BORDER)
            items_box.pack(fill=tk.BOTH, expand=True, pady=4)

            steps = [
                ("Posición Cero (Calibración de Origen 0.0°)", "Calibra el origen 0.0° sin giros descontrolados de 360°."),
                ("Dimensiones de Eslabones", "Define alturas d1, a1, brazo a2 y antebrazo a3 (SolidWorks)."),
                ("Reductores Cicloidales 31:1", "Establece la relación de transmisión de cada articulación."),
                ("Límites Angulares de Seguridad", "Protege al robot contra colisiones y sobre-carrera."),
                ("Efector Final y Alturas de Tablero", "Configura electroimán/pinza y alturas de Pick, Place y Hover."),
                ("Dinámica y Velocidad de Juego", "Ajusta rampas suaves de aceleración y velocidad máxima.")
            ]

            for title, desc in steps:
                s_frame = tk.Frame(items_box, bg=COLOR_BG_CARD)
                s_frame.pack(fill=tk.X, pady=3)
                tk.Label(s_frame, text=title, bg=COLOR_BG_CARD, fg=COLOR_CYAN_ACCENT, font=("Segoe UI", 8, "bold")).pack(anchor=tk.W)
                tk.Label(s_frame, text=desc, bg=COLOR_BG_CARD, fg=COLOR_TEXT_MUTED, font=("Segoe UI", 7)).pack(anchor=tk.W)

            tk.Button(
                card_new, text="CONFIGURAR NUEVO ROBOT (PASO A PASO)", bg="#15803d", fg="#ffffff",
                activebackground="#166534", font=("Segoe UI", 9, "bold"), relief=tk.FLAT, padx=14, pady=8,
                cursor="hand2", command=lambda: render_config_view(profile_data=None)
            ).pack(fill=tk.X, pady=(12, 0))

            # Barra inferior con botón cerrar
            btn_bottom = tk.Frame(view_container, bg=COLOR_BG_MAIN)
            btn_bottom.pack(fill=tk.X, padx=16, pady=(6, 14))
            tk.Button(
                btn_bottom, text="Cerrar Asistente", bg="#e2e8f0", fg=COLOR_TEXT_PRIMARY,
                activebackground="#cbd5e1", font=("Segoe UI", 8, "bold"), relief=tk.SOLID, bd=1, padx=14, pady=5,
                cursor="hand2", command=on_modal_close
            ).pack(side=tk.RIGHT)

        # ======================================================================
        # VISTA 2: FORMULARIO COMPLETO DE CARACTERÍSTICAS DEL ROBOT
        # ======================================================================
        def render_config_view(profile_data=None):
            clear_view()

            is_new = (profile_data is None)
            base_data = profile_data or {
                "name": "Mi Robot Gato MK2",
                "geometry": {"d1": 10.0, "a1": 11.0, "a2": 32.922, "a3": 32.934},
                "reduction": {"m1": 31.0, "m2": 31.0, "m3": 31.0},
                "limits": {"m1": [-60.0, 60.0], "m2": [0.0, 95.0], "m3": [-165.0, 5.0]},
                "tool": {"type": "Electroimán 12V (GPIO 7)", "pick_z": 6.0, "place_z": 3.0, "hover_z": 8.0},
                "dynamics": {"speed_mode": "Normal (2400 Hz)", "max_speed_hz": 2400, "accel_hz_s": 2500}
            }

            # Barra superior con nombre de perfil
            top_bar_v2 = tk.Frame(view_container, bg=COLOR_BG_PANEL, padx=14, pady=10, highlightthickness=1, highlightbackground=COLOR_BORDER)
            top_bar_v2.pack(fill=tk.X, padx=14, pady=(12, 6))

            tk.Label(top_bar_v2, text="Nombre del Robot / Perfil:", bg=COLOR_BG_PANEL, fg=COLOR_TEXT_PRIMARY, font=("Segoe UI", 9, "bold")).pack(side=tk.LEFT, padx=(0, 6))
            ent_name = tk.Entry(top_bar_v2, bg="#ffffff", fg=COLOR_TEXT_PRIMARY, insertbackground="#0f172a", font=("Segoe UI", 9, "bold"), width=30, relief=tk.SOLID, bd=1)
            ent_name.insert(0, base_data.get("name", "Mi Robot Gato"))
            ent_name.pack(side=tk.LEFT, padx=(0, 10))

            tk.Label(
                top_bar_v2,
                text=" CONFIGURACIÓN DE NUEVO ROBOT" if is_new else "️ EDITANDO PERFIL DE ROBOT",
                bg="#064e3b" if is_new else "#0c4a6e",
                fg="#a7f3d0" if is_new else "#bae6fd",
                font=("Segoe UI", 8, "bold"), padx=8, pady=2
            ).pack(side=tk.RIGHT)

            # Contenedor dividido en 2 columnas: Columna 1 (Cero + Límites + Dinámica) | Columna 2 (Geometría + Reductores + Herramienta)
            form_frame = tk.Frame(view_container, bg=COLOR_BG_MAIN)
            form_frame.pack(fill=tk.BOTH, expand=True, padx=14, pady=4)

            col1 = tk.Frame(form_frame, bg=COLOR_BG_MAIN)
            col1.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(0, 5))

            col2 = tk.Frame(form_frame, bg=COLOR_BG_MAIN)
            col2.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True, padx=(5, 0))

            # ------------------------------------------------------------------
            # COLUMNA 1: SECCIÓN 1 - POSICIÓN CERO (CALIBRACIÓN DE ORIGEN)
            # ------------------------------------------------------------------
            c_zero = tk.Frame(col1, bg=COLOR_BG_PANEL, padx=10, pady=8, highlightthickness=1, highlightbackground=COLOR_BORDER)
            c_zero.pack(fill=tk.X, pady=(0, 6))

            z_top = tk.Frame(c_zero, bg=COLOR_BG_PANEL)
            z_top.pack(fill=tk.X)
            tk.Label(z_top, text="1. CALIBRACIÓN DE POSICIÓN CERO", bg=COLOR_BG_PANEL, fg=COLOR_CYAN_ACCENT, font=("Segoe UI", 9, "bold")).pack(side=tk.LEFT)
            lbl_conn_stat = tk.Label(
                z_top,
                text="● SERIAL ACTIVO" if self.running else "● SIN CONEXIÓN SERIAL",
                bg="#064e3b" if self.running else "#1e293b",
                fg="#34d399" if self.running else "#94a3b8",
                font=("Segoe UI", 7, "bold"), padx=4, pady=1
            )
            lbl_conn_stat.pack(side=tk.RIGHT)

            tk.Label(
                c_zero,
                text="Evita que M1 gire 360° al arrancar. Coloca el robot a mano o carga el cero guardado en NVS:",
                bg=COLOR_BG_PANEL, fg=COLOR_TEXT_MUTED, font=("Segoe UI", 7), justify=tk.LEFT
            ).pack(anchor=tk.W, pady=(2, 4))

            # Mini tarjetas de ángulos en vivo
            ang_row = tk.Frame(c_zero, bg=COLOR_BG_PANEL)
            ang_row.pack(fill=tk.X, pady=2)
            ang_v2_labels = []
            for i, ax_name in enumerate(["M1 (Base)", "M2 (Hombro)", "M3 (Codo)"]):
                af = tk.Frame(ang_row, bg=COLOR_BG_CARD, padx=4, pady=3, highlightthickness=1, highlightbackground=COLOR_BORDER)
                af.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=2)
                tk.Label(af, text=ax_name, bg=COLOR_BG_CARD, fg=COLOR_TEXT_MUTED, font=("Segoe UI", 7)).pack()
                la = tk.Label(af, text=f"{self.current_angles[i]:+06.2f}°", bg=COLOR_BG_CARD, fg=COLOR_CYAN_ACCENT, font=("Consolas", 10, "bold"))
                la.pack()
                ang_v2_labels.append(la)

            # Botón de Homing físico con Switches (único origen 0.0°)
            z_btns1 = tk.Frame(c_zero, bg=COLOR_BG_PANEL)
            z_btns1.pack(fill=tk.X, pady=(4, 2))
            tk.Button(
                z_btns1, text="HOME CON SWITCHES (CERO 0.0°)", bg="#b45309", fg="#ffffff",
                font=("Segoe UI", 8, "bold"), relief=tk.FLAT, padx=6, pady=4, cursor="hand2",
                command=self.cmd_homing_switches
            ).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=1)

            z_btns2 = tk.Frame(c_zero, bg=COLOR_BG_PANEL)
            z_btns2.pack(fill=tk.X, pady=(2, 0))
            tk.Button(
                z_btns2, text="MOTORES LIBRES (A MANO)", bg="#b45309", fg="#ffffff",
                font=("Segoe UI", 8, "bold"), relief=tk.FLAT, padx=6, pady=3, cursor="hand2",
                command=self.cmd_motors_free
            ).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=1)
            tk.Button(
                z_btns2, text="BLOQUEAR TORQUE", bg="#475569", fg="#ffffff",
                font=("Segoe UI", 8, "bold"), relief=tk.FLAT, padx=6, pady=3, cursor="hand2",
                command=self.cmd_motors_lock
            ).pack(side=tk.RIGHT, fill=tk.X, expand=True, padx=1)

            # ------------------------------------------------------------------
            # COLUMNA 1: SECCIÓN 2 - LÍMITES ANGULARES DE SEGURIDAD
            # ------------------------------------------------------------------
            c_lim = tk.Frame(col1, bg=COLOR_BG_PANEL, padx=10, pady=8, highlightthickness=1, highlightbackground=COLOR_BORDER)
            c_lim.pack(fill=tk.X, pady=(0, 6))

            tk.Label(c_lim, text="2. Límites Angulares de Seguridad (°)", bg=COLOR_BG_PANEL, fg=COLOR_GREEN_SUCCESS, font=("Segoe UI", 9, "bold")).pack(anchor=tk.W)
            tk.Label(
                c_lim, text="Acotan el movimiento del reductor para evitar sobre-carrera o roturas:",
                bg=COLOR_BG_PANEL, fg=COLOR_TEXT_MUTED, font=("Segoe UI", 7)
            ).pack(anchor=tk.W, pady=(1, 4))

            lims_in = base_data.get("limits", {})
            ent_lims = []
            for ax_idx, ax_lbl, l_def in [
                (1, "M1 Base:   ", lims_in.get("m1", [-60.0, 60.0])),
                (2, "M2 Hombro: ", lims_in.get("m2", [0.0, 95.0])),
                (3, "M3 Codo:   ", lims_in.get("m3", [-165.0, 5.0]))
            ]:
                row = tk.Frame(c_lim, bg=COLOR_BG_PANEL)
                row.pack(fill=tk.X, pady=2)
                tk.Label(row, text=ax_lbl, bg=COLOR_BG_PANEL, fg=COLOR_TEXT_PRIMARY, font=("Segoe UI", 8, "bold"), width=11, anchor=tk.W).pack(side=tk.LEFT)
                tk.Label(row, text="Mín:", bg=COLOR_BG_PANEL, fg=COLOR_TEXT_MUTED, font=("Segoe UI", 7)).pack(side=tk.LEFT, padx=1)
                e_min = tk.Entry(row, bg="#ffffff", fg=COLOR_TEXT_PRIMARY, font=("Consolas", 8, "bold"), width=7, relief=tk.SOLID, bd=1)
                e_min.insert(0, f"{l_def[0]:.1f}")
                e_min.pack(side=tk.LEFT, padx=2)
                tk.Label(row, text="Máx:", bg=COLOR_BG_PANEL, fg=COLOR_TEXT_MUTED, font=("Segoe UI", 7)).pack(side=tk.LEFT, padx=1)
                e_max = tk.Entry(row, bg="#ffffff", fg=COLOR_TEXT_PRIMARY, font=("Consolas", 8, "bold"), width=7, relief=tk.SOLID, bd=1)
                e_max.insert(0, f"{l_def[1]:.1f}")
                e_max.pack(side=tk.LEFT, padx=2)
                tk.Label(row, text="grados", bg=COLOR_BG_PANEL, fg="#64748b", font=("Segoe UI", 7)).pack(side=tk.LEFT, padx=2)
                ent_lims.append((e_min, e_max))

            # ------------------------------------------------------------------
            # COLUMNA 1: SECCIÓN 3 - DINÁMICA Y VELOCIDAD
            # ------------------------------------------------------------------
            c_dyn = tk.Frame(col1, bg=COLOR_BG_PANEL, padx=10, pady=8, highlightthickness=1, highlightbackground=COLOR_BORDER)
            c_dyn.pack(fill=tk.X)

            tk.Label(c_dyn, text="3. DINÁMICA Y VELOCIDAD DE TRASLACIÓN", bg=COLOR_BG_PANEL, fg=COLOR_CYAN_ACCENT, font=("Segoe UI", 9, "bold")).pack(anchor=tk.W)
            dyn_in = base_data.get("dynamics", {})
            combo_speed = ttk.Combobox(
                c_dyn, state="readonly", font=("Segoe UI", 8),
                values=["Seguro / Calibración (1200 Hz)", "Normal / Fluido (2400 Hz)", "Competición / Rápido (3600 Hz)"]
            )
            cur_sp = dyn_in.get("speed_mode", "Normal (2400 Hz)")
            if "1200" in cur_sp: combo_speed.set("Seguro / Calibración (1200 Hz)")
            elif "3600" in cur_sp: combo_speed.set("Competición / Rápido (3600 Hz)")
            else: combo_speed.set("Normal / Fluido (2400 Hz)")
            combo_speed.pack(fill=tk.X, pady=4)
            tk.Label(
                c_dyn, text="Rampas suaves de aceleración (2500 Hz/s) para evitar inercia y rebotes.",
                bg=COLOR_BG_PANEL, fg="#64748b", font=("Segoe UI", 7)
            ).pack(anchor=tk.W)

            # ------------------------------------------------------------------
            # COLUMNA 2: SECCIÓN 4 - GEOMETRÍA Y ESLABONES
            # ------------------------------------------------------------------
            c_geom = tk.Frame(col2, bg=COLOR_BG_PANEL, padx=10, pady=8, highlightthickness=1, highlightbackground=COLOR_BORDER)
            c_geom.pack(fill=tk.X, pady=(0, 6))

            g_top = tk.Frame(c_geom, bg=COLOR_BG_PANEL)
            g_top.pack(fill=tk.X)
            tk.Label(g_top, text="4. GEOMETRÍA DE ESLABONES (cm)", bg=COLOR_BG_PANEL, fg=COLOR_CYAN_ACCENT, font=("Segoe UI", 9, "bold")).pack(side=tk.LEFT)
            tk.Button(
                g_top, text="↺ Reset MK2", bg="#e2e8f0", fg=COLOR_TEXT_PRIMARY, font=("Segoe UI", 7, "bold"), relief=tk.SOLID, bd=1, padx=4, pady=1, cursor="hand2",
                command=lambda: (ent_d1.delete(0, tk.END), ent_d1.insert(0, "18.0"),
                                 ent_a1.delete(0, tk.END), ent_a1.insert(0, "11.0"),
                                 ent_a2.delete(0, tk.END), ent_a2.insert(0, "32.922"),
                                 ent_a3.delete(0, tk.END), ent_a3.insert(0, "32.934"))
            ).pack(side=tk.RIGHT)

            geom_in = base_data.get("geometry", {})
            g_grid = tk.Frame(c_geom, bg=COLOR_BG_PANEL)
            g_grid.pack(fill=tk.X, pady=3)

            tk.Label(g_grid, text="d1 (Elevación vertical Base):", bg=COLOR_BG_PANEL, fg=COLOR_TEXT_PRIMARY, font=("Segoe UI", 8)).grid(row=0, column=0, sticky=tk.W, pady=2)
            ent_d1 = tk.Entry(g_grid, bg="#ffffff", fg=COLOR_TEXT_PRIMARY, font=("Consolas", 8, "bold"), width=8, relief=tk.SOLID, bd=1)
            ent_d1.insert(0, str(geom_in.get("d1", 18.0)))
            ent_d1.grid(row=0, column=1, padx=4)
            tk.Label(g_grid, text="cm", bg=COLOR_BG_PANEL, fg="#64748b", font=("Segoe UI", 7)).grid(row=0, column=2, sticky=tk.W)

            tk.Label(g_grid, text="a1 (Offset horizontal Hombro):", bg=COLOR_BG_PANEL, fg=COLOR_TEXT_PRIMARY, font=("Segoe UI", 8)).grid(row=1, column=0, sticky=tk.W, pady=2)
            ent_a1 = tk.Entry(g_grid, bg="#ffffff", fg=COLOR_TEXT_PRIMARY, font=("Consolas", 8, "bold"), width=8, relief=tk.SOLID, bd=1)
            ent_a1.insert(0, str(geom_in.get("a1", 11.0)))
            ent_a1.grid(row=1, column=1, padx=4)
            tk.Label(g_grid, text="cm", bg=COLOR_BG_PANEL, fg="#64748b", font=("Segoe UI", 7)).grid(row=1, column=2, sticky=tk.W)

            tk.Label(g_grid, text="a2 (Longitud Brazo Hombro-Codo):", bg=COLOR_BG_PANEL, fg=COLOR_TEXT_PRIMARY, font=("Segoe UI", 8)).grid(row=2, column=0, sticky=tk.W, pady=2)
            ent_a2 = tk.Entry(g_grid, bg="#ffffff", fg=COLOR_TEXT_PRIMARY, font=("Consolas", 8, "bold"), width=8, relief=tk.SOLID, bd=1)
            ent_a2.insert(0, str(geom_in.get("a2", 32.922)))
            ent_a2.grid(row=2, column=1, padx=4)
            tk.Label(g_grid, text="cm", bg=COLOR_BG_PANEL, fg="#64748b", font=("Segoe UI", 7)).grid(row=2, column=2, sticky=tk.W)

            tk.Label(g_grid, text="a3 (Antebrazo Codo-Efector):", bg=COLOR_BG_PANEL, fg=COLOR_TEXT_PRIMARY, font=("Segoe UI", 8)).grid(row=3, column=0, sticky=tk.W, pady=2)
            ent_a3 = tk.Entry(g_grid, bg="#ffffff", fg=COLOR_TEXT_PRIMARY, font=("Consolas", 8, "bold"), width=8, relief=tk.SOLID, bd=1)
            ent_a3.insert(0, str(geom_in.get("a3", 32.934)))
            ent_a3.grid(row=3, column=1, padx=4)
            tk.Label(g_grid, text="cm", bg=COLOR_BG_PANEL, fg="#64748b", font=("Segoe UI", 7)).grid(row=3, column=2, sticky=tk.W)

            # ------------------------------------------------------------------
            # COLUMNA 2: SECCIÓN 5 - REDUCCIÓN CICLOIDAL
            # ------------------------------------------------------------------
            c_red = tk.Frame(col2, bg=COLOR_BG_PANEL, padx=10, pady=8, highlightthickness=1, highlightbackground=COLOR_BORDER)
            c_red.pack(fill=tk.X, pady=(0, 6))

            tk.Label(c_red, text="5. REDUCTORES CICLOIDALES (RATIO : 1)", bg=COLOR_BG_PANEL, fg=COLOR_AMBER_WARNING, font=("Segoe UI", 9, "bold")).pack(anchor=tk.W)
            red_in = base_data.get("reduction", {})
            r_grid = tk.Frame(c_red, bg=COLOR_BG_PANEL)
            r_grid.pack(fill=tk.X, pady=2)
            ent_r = []
            for idx, r_name, r_val in [
                (0, "M1 Base:", red_in.get("m1", 31.0)),
                (1, "M2 Hombro:", red_in.get("m2", 31.0)),
                (2, "M3 Codo:", red_in.get("m3", 31.0))
            ]:
                rf = tk.Frame(r_grid, bg=COLOR_BG_PANEL)
                rf.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=2)
                tk.Label(rf, text=r_name, bg=COLOR_BG_PANEL, fg=COLOR_TEXT_PRIMARY, font=("Segoe UI", 7)).pack()
                er = tk.Entry(rf, bg="#ffffff", fg=COLOR_TEXT_PRIMARY, font=("Consolas", 8, "bold"), width=6, relief=tk.SOLID, bd=1)
                er.insert(0, f"{float(r_val):.1f}")
                er.pack()
                ent_r.append(er)
            tk.Label(c_red, text="31 vueltas de rotor NEMA 17 equivalen a 360° en la junta de salida.", bg=COLOR_BG_PANEL, fg="#64748b", font=("Segoe UI", 7)).pack(anchor=tk.W, pady=(2, 0))

            # ------------------------------------------------------------------
            # COLUMNA 2: SECCIÓN 6 - EFECTOR FINAL Y ALTURAS DEL GATO
            # ------------------------------------------------------------------
            c_tool = tk.Frame(col2, bg=COLOR_BG_PANEL, padx=10, pady=8, highlightthickness=1, highlightbackground=COLOR_BORDER)
            c_tool.pack(fill=tk.X)

            tk.Label(c_tool, text="6. Herramienta y Alturas de Trabajo (cm)", bg=COLOR_BG_PANEL, fg=COLOR_GREEN_SUCCESS, font=("Segoe UI", 9, "bold")).pack(anchor=tk.W)
            tool_in = base_data.get("tool", {})

            t_row = tk.Frame(c_tool, bg=COLOR_BG_PANEL)
            t_row.pack(fill=tk.X, pady=2)
            tk.Label(t_row, text="Tipo de Efector:", bg=COLOR_BG_PANEL, fg=COLOR_TEXT_PRIMARY, font=("Segoe UI", 8)).pack(side=tk.LEFT)
            combo_tool = ttk.Combobox(t_row, state="readonly", font=("Segoe UI", 8), width=20,
                                      values=["Electroimán 12V (GPIO 7)", "Pinza / Gripper Servo", "Ventosa de Vacío"])
            cur_t = tool_in.get("type", "Electroimán 12V (GPIO 7)")
            combo_tool.set(cur_t if cur_t in combo_tool['values'] else "Electroimán 12V (GPIO 7)")
            combo_tool.pack(side=tk.LEFT, padx=6)

            h_row = tk.Frame(c_tool, bg=COLOR_BG_PANEL)
            h_row.pack(fill=tk.X, pady=3)
            tk.Label(h_row, text="Z_pick:", bg=COLOR_BG_PANEL, fg=COLOR_TEXT_MUTED, font=("Segoe UI", 7)).pack(side=tk.LEFT)
            ent_z_pick = tk.Entry(h_row, bg="#ffffff", fg=COLOR_TEXT_PRIMARY, font=("Consolas", 8), width=5, relief=tk.SOLID, bd=1)
            ent_z_pick.insert(0, str(tool_in.get("pick_z", 6.0)))
            ent_z_pick.pack(side=tk.LEFT, padx=2)

            tk.Label(h_row, text="Z_place:", bg=COLOR_BG_PANEL, fg=COLOR_TEXT_MUTED, font=("Segoe UI", 7)).pack(side=tk.LEFT, padx=(4, 0))
            ent_z_place = tk.Entry(h_row, bg="#ffffff", fg=COLOR_TEXT_PRIMARY, font=("Consolas", 8), width=5, relief=tk.SOLID, bd=1)
            ent_z_place.insert(0, str(tool_in.get("place_z", 3.0)))
            ent_z_place.pack(side=tk.LEFT, padx=2)

            tk.Label(h_row, text="Z_hover:", bg=COLOR_BG_PANEL, fg=COLOR_TEXT_MUTED, font=("Segoe UI", 7)).pack(side=tk.LEFT, padx=(4, 0))
            ent_z_hover = tk.Entry(h_row, bg="#ffffff", fg=COLOR_TEXT_PRIMARY, font=("Consolas", 8), width=5, relief=tk.SOLID, bd=1)
            ent_z_hover.insert(0, str(tool_in.get("hover_z", 8.0)))
            ent_z_hover.pack(side=tk.LEFT, padx=2)

            # --- BOTONES DE GUARDAR Y VOLVER ---
            btn_bar_v2 = tk.Frame(view_container, bg=COLOR_BG_MAIN)
            btn_bar_v2.pack(fill=tk.X, padx=14, pady=(8, 14))

            tk.Button(
                btn_bar_v2, text="Volver a Selección", bg="#e2e8f0", fg=COLOR_TEXT_PRIMARY,
                font=("Segoe UI", 9, "bold"), relief=tk.SOLID, bd=1, padx=14, pady=7, cursor="hand2", command=render_welcome_view
            ).pack(side=tk.LEFT)

            def on_save_profile_and_enter():
                try:
                    p_name = ent_name.get().strip() or "Robot MK2 Personalizado"
                    new_profile = {
                        "name": p_name,
                        "description": "Perfil configurado desde el Asistente de Inicio",
                        "date": "2026-10-30",
                        "geometry": {
                            "d1": float(ent_d1.get()),
                            "a1": float(ent_a1.get()),
                            "a2": float(ent_a2.get()),
                            "a3": float(ent_a3.get())
                        },
                        "reduction": {
                            "m1": float(ent_r[0].get()),
                            "m2": float(ent_r[1].get()),
                            "m3": float(ent_r[2].get())
                        },
                        "limits": {
                            "m1": [min(float(ent_lims[0][0].get()), float(ent_lims[0][1].get())), max(float(ent_lims[0][0].get()), float(ent_lims[0][1].get()))],
                            "m2": [min(float(ent_lims[1][0].get()), float(ent_lims[1][1].get())), max(float(ent_lims[1][0].get()), float(ent_lims[1][1].get()))],
                            "m3": [min(float(ent_lims[2][0].get()), float(ent_lims[2][1].get())), max(float(ent_lims[2][0].get()), float(ent_lims[2][1].get()))]
                        },
                        "tool": {
                            "type": combo_tool.get(),
                            "pick_z": float(ent_z_pick.get()),
                            "place_z": float(ent_z_place.get()),
                            "hover_z": float(ent_z_hover.get())
                        },
                        "dynamics": {
                            "speed_mode": combo_speed.get(),
                            "max_speed_hz": 3600 if "3600" in combo_speed.get() else (1200 if "1200" in combo_speed.get() else 2400),
                            "accel_hz_s": 2500
                        },
                        "zero_calibrated": self.zero_calibrated
                    }

                    if "profiles" not in self.robot_config:
                        self.robot_config["profiles"] = {}
                    self.robot_config["profiles"][p_name] = new_profile
                    self.robot_config["current_profile"] = p_name
                    self.save_robot_config_file(self.robot_config)
                    self.apply_robot_profile(p_name, silent=True)

                    messagebox.showinfo(
                        "¡Robot Configurado!",
                        f"¡Características guardadas con éxito para el perfil:\n'{p_name}'!\n\n"
                        f"  • Posición Cero: Calibrada / Sincronizada\n"
                        f"  • Eslabones: d1={new_profile['geometry']['d1']}cm, a2={new_profile['geometry']['a2']}cm\n"
                        f"  • Reducción: 31:1 cicloidal\n"
                        f"  • Límites seguros aplicados al manipulador.\n\n"
                        f"Entrando al entorno de juego y control..."
                    )
                    on_modal_close()
                except ValueError as ve:
                    messagebox.showerror("Error en Valores", f"Revisa los campos numéricos ingresados:\n{ve}")

            tk.Button(
                btn_bar_v2, text="Guardar Características y Entrar",
                bg="#15803d", fg="#ffffff", activebackground="#166534",
                font=("Segoe UI", 9, "bold"), relief=tk.FLAT, padx=16, pady=7, cursor="hand2",
                command=on_save_profile_and_enter
            ).pack(side=tk.RIGHT)

            # Bucle de actualización en tiempo real de los ángulos en el formulario
            def update_v2_angles():
                if not modal_running[0] or not modal.winfo_exists():
                    return
                for idx in range(3):
                    if idx < len(ang_v2_labels):
                        ang_v2_labels[idx].config(text=f"{self.current_angles[idx]:+06.2f}°")
                modal.after(60, update_v2_angles)

            update_v2_angles()

        # Iniciar en la vista correspondiente
        if initial_view == "config":
            render_config_view(profile_data=self.robot_config.get("profiles", {}).get(self.active_profile_name))
        else:
            render_welcome_view()


    # ==========================================================================
    # GESTOR DE POSICIÓN CERO (ORIGEN 0.0° - PREVENCIÓN GIRO 360°)
    # ==========================================================================
    def update_zero_bar_ui(self):
        """Actualiza los indicadores y botones de la barra de Posición Cero."""
        def _do_update():
            try:
                if not hasattr(self, 'lbl_zero_status'):
                    return
                if self.motors_free_state:
                    self.lbl_zero_status.config(
                        text="Motores Libres (A mano)",
                        bg="#fef3c7", fg="#92400e", relief=tk.SOLID, bd=1
                    )
                    self.btn_toggle_motors.config(
                        text="Bloquear Motores",
                        bg="#0284c7"
                    )
                else:
                    if self.zero_calibrated:
                        self.lbl_zero_status.config(
                            text="POSICIÓN CERO: OK (0.0°)",
                            bg="#dcfce7", fg="#15803d", relief=tk.SOLID, bd=1
                        )
                    else:
                        self.lbl_zero_status.config(
                            text="MOTORES BLOQUEADOS (CON TORQUE)",
                            bg="#dbeafe", fg="#1e40af", relief=tk.SOLID, bd=1
                        )
                    self.btn_toggle_motors.config(
                        text="MOTORES LIBRES",
                        bg="#334155"
                    )
                if hasattr(self, 'lbl_zero_quick_angles'):
                    self.lbl_zero_quick_angles.config(
                        text=f"M1: {self.current_angles[0]:+06.2f}° | M2: {self.current_angles[1]:+06.2f}° | M3: {self.current_angles[2]:+06.2f}°"
                    )
            except Exception:
                pass
        self.dispatch_ui(_do_update)

    def toggle_motors_lock_free(self):
        """Alterna entre modo libre (sin torque para manipular con la mano) y bloqueo rígido."""
        if self.motors_free_state:
            self.cmd_motors_lock()
        else:
            self.cmd_motors_free()

    def cmd_save_game(self):
        """Guarda la postura física actual de los 3 motores como CERO absoluto en Flash NVS y perfil local."""
        self.pkt_seq = (self.pkt_seq + 1) % 10000
        payload = f"PKT,{self.pkt_seq},0,SAVE_GAME,0.0,0.0,0.0"
        cs = self.calculate_checksum(payload)
        self.send_serial_raw(f"${payload}*{cs:02X}\r\n")
        self.zero_calibrated = True
        self.motors_free_state = False
        if self.active_profile_name in self.robot_config.get("profiles", {}):
            self.robot_config["profiles"][self.active_profile_name]["zero_calibrated"] = True
            self.save_robot_config_file(self.robot_config)
        self.update_zero_bar_ui()
        for i in range(3):
            self.current_angles[i] = 0.0
            self.target_angles[i] = 0.0
            if hasattr(self, 'sliders_ax') and i < len(self.sliders_ax):
                self._suppress_slider_tx = True
                try:
                    self.sliders_ax[i].set(0.0)
                finally:
                    self._suppress_slider_tx = False
            if hasattr(self, 'entries_ax') and i < len(self.entries_ax):
                self.entries_ax[i].delete(0, tk.END)
                self.entries_ax[i].insert(0, "0.0")
        self.HOME_X = 55.0
        self.HOME_Y = 0.0
        self.HOME_Z = 10.0
        self.update_cartesian_entries(55.0, 0.0, 10.0)

    def cmd_load_game(self):
        """Carga el punto cero previamente guardado en Flash NVS y desplaza el robot suavemente a 0.0°."""
        self.pkt_seq = (self.pkt_seq + 1) % 10000
        payload = f"PKT,{self.pkt_seq},0,LOAD_GAME,0.0,0.0,0.0"
        cs = self.calculate_checksum(payload)
        self.send_serial_raw(f"${payload}*{cs:02X}\r\n")
        self.zero_calibrated = True
        self.motors_free_state = False
        self.target_angles = [0.0, 0.0, 0.0]
        for i in range(3):
            if hasattr(self, 'sliders_ax') and i < len(self.sliders_ax):
                self._suppress_slider_tx = True
                try:
                    self.sliders_ax[i].set(0.0)
                finally:
                    self._suppress_slider_tx = False
            if hasattr(self, 'entries_ax') and i < len(self.entries_ax):
                self.entries_ax[i].delete(0, tk.END)
                self.entries_ax[i].insert(0, "0.0")
        self.HOME_X = 55.0
        self.HOME_Y = 0.0
        self.HOME_Z = 10.0
        self.update_cartesian_entries(55.0, 0.0, 10.0)
        self.update_zero_bar_ui()
        # Enviar consigna de regreso al cero calibrado
        self.send_angles_command(0.0, 0.0, 0.0)

    def cmd_motors_free(self):
        """Desactiva los drivers TB6600 para mover el robot libremente con las manos."""
        self.pkt_seq = (self.pkt_seq + 1) % 10000
        payload = f"PKT,{self.pkt_seq},0,FREE,0.0,0.0,0.0"
        cs = self.calculate_checksum(payload)
        self.send_serial_raw(f"${payload}*{cs:02X}\r\n")
        self.send_serial_raw("FREE\n")
        self.send_serial_raw("STOP\n")
        self.motors_free_state = True
        self.update_zero_bar_ui()

    def cmd_motors_lock(self):
        """Activa el torque de retención suave en la postura actual sin generar movimiento."""
        self.pkt_seq = (self.pkt_seq + 1) % 10000
        payload = f"PKT,{self.pkt_seq},0,LOCK,0.0,0.0,0.0"
        cs = self.calculate_checksum(payload)
        self.send_serial_raw(f"${payload}*{cs:02X}\r\n")
        self.send_serial_raw("LOCK\n")
        self.motors_free_state = False
        self.update_zero_bar_ui()

    def show_zero_calibration_modal(self):
        """
        Abre la ventana interactiva de Calibración de Posición Cero (0.0°).
        Evita que M1 gire 360° al iniciar y permite acomodar el robot a mano antes de guardar.
        """
        self.zero_modal_shown = True
        modal = tk.Toplevel(self)
        modal.title("Gestor de Posición Cero — Calibración de Origen (Robot 3 GDL)")
        modal.geometry("840x630")
        modal.minsize(760, 560)
        modal.configure(bg=COLOR_BG_MAIN)
        modal.transient(self)

        modal_running = [True]
        def on_modal_close():
            modal_running[0] = False
            modal.destroy()
        modal.protocol("WM_DELETE_WINDOW", on_modal_close)

        # Header de Calibración de Posición Cero
        hdr = tk.Frame(modal, bg=COLOR_BG_PANEL, padx=16, pady=12, highlightthickness=1, highlightbackground=COLOR_BORDER)
        hdr.pack(fill=tk.X, padx=14, pady=(12, 8))

        top_row = tk.Frame(hdr, bg=COLOR_BG_PANEL)
        top_row.pack(fill=tk.X)
        tk.Label(
            top_row, text="GESTOR DE POSICIÓN CERO — CALIBRACIÓN",
            bg=COLOR_BG_PANEL, fg=COLOR_ACCENT, font=("Segoe UI", 13, "bold")
        ).pack(side=tk.LEFT)

        status_pill = tk.Label(
            top_row,
            text="MOTORES LIBRES (SIN TORQUE)" if self.motors_free_state else "MOTORES BLOQUEADOS",
            bg="#78350f" if self.motors_free_state else "#064e3b",
            fg="#fbbf24" if self.motors_free_state else "#34d399",
            font=("Segoe UI", 9, "bold"), padx=10, pady=3
        )
        status_pill.pack(side=tk.RIGHT)

        tk.Label(
            hdr,
            text="Al encender el robot, los 3 motores arrancan en REPOSO (sin torque) para evitar que M1 gire 360°.\n"
                 "Elige una de las siguientes opciones para inicializar tu posición de juego:",
            bg=COLOR_BG_PANEL, fg=COLOR_TEXT_MUTED, font=("Segoe UI", 9), justify=tk.LEFT
        ).pack(anchor=tk.W, pady=(6, 0))

        # Tarjetas de monitoreo en vivo de los 3 encoders AS5600
        cards_frame = tk.Frame(modal, bg=COLOR_BG_MAIN)
        cards_frame.pack(fill=tk.X, padx=14, pady=6)

        ang_cards = []
        joint_names = ["M1 (Base - Giro)", "M2 (Hombro - Elevación)", "M3 (Codo - Alcance)"]
        colors = ["#38bdf8", "#34d399", "#a78bfa"]

        for i in range(3):
            c_box = tk.Frame(cards_frame, bg=COLOR_BG_PANEL, padx=12, pady=8, highlightthickness=1, highlightbackground=COLOR_BORDER)
            c_box.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=4)

            tk.Label(c_box, text=joint_names[i], bg=COLOR_BG_PANEL, fg=COLOR_CYAN_ACCENT, font=("Segoe UI", 9, "bold")).pack(anchor=tk.W)
            lbl_ang = tk.Label(c_box, text=f"{self.current_angles[i]:+06.2f}°", bg=COLOR_BG_PANEL, fg=COLOR_TEXT_PRIMARY, font=("Consolas", 18, "bold"))
            lbl_ang.pack(pady=4)
            lbl_info = tk.Label(c_box, text="Sensor AS5600: Esperando...", bg=COLOR_BG_PANEL, fg=COLOR_TEXT_MUTED, font=("Segoe UI", 8))
            lbl_info.pack(anchor=tk.W)
            ang_cards.append((lbl_ang, lbl_info))

        # Contenedor de las 3 opciones de juego
        opts_frame = tk.Frame(modal, bg=COLOR_BG_MAIN)
        opts_frame.pack(fill=tk.BOTH, expand=True, padx=14, pady=8)

        # OPCIÓN 1: NUEVA PARTIDA (Guardar Posición Actual como Cero)
        card_new = tk.Frame(opts_frame, bg=COLOR_BG_PANEL, padx=14, pady=10, highlightthickness=1, highlightbackground=COLOR_BORDER)
        card_new.pack(fill=tk.X, pady=4)

        cnew_top = tk.Frame(card_new, bg=COLOR_BG_PANEL)
        cnew_top.pack(fill=tk.X)
        tk.Label(cnew_top, text="GUARDAR POSICIÓN CERO ACTUAL (0.0°)", bg=COLOR_BG_PANEL, fg=COLOR_TEXT_PRIMARY, font=("Segoe UI", 11, "bold")).pack(side=tk.LEFT)
        tk.Label(cnew_top, text="Recomendado para calibrar", bg="#dcfce7", fg="#15803d", font=("Segoe UI", 8, "bold"), padx=6, pady=2).pack(side=tk.RIGHT)

        tk.Label(
            card_new,
            text="Acomoda el robot en su postura inicial (marcas de cero o plantilla). "
                 "Al pulsar aquí, la posición física actual se define como 0.00° en los 3 ejes, "
                 "se almacena permanentemente en la memoria Flash (NVS) del ESP32 y los motores se bloquean suavemente sin girar.",
            bg=COLOR_BG_PANEL, fg=COLOR_TEXT_MUTED, font=("Segoe UI", 8), justify=tk.LEFT, wraplength=740
        ).pack(anchor=tk.W, pady=4)

        def on_save_click():
            self.cmd_save_game()
            status_pill.config(text="POSICIÓN CERO: OK (0.0°)", bg="#dcfce7", fg="#15803d", relief=tk.SOLID, bd=1)
            messagebox.showinfo(
                "Posición Cero Guardada",
                "¡Posición CERO guardada con éxito en la memoria Flash del ESP32!\n\n"
                "  • M1 (Base):   0.00°\n"
                "  • M2 (Hombro): 0.00°\n"
                "  • M3 (Codo):   0.00°\n\n"
                "Los motores ahora mantienen torque de retención suave sin giros bruscos."
            )
            on_modal_close()

        tk.Button(
            card_new, text="GUARDAR POSICIÓN ACTUAL COMO CERO (0.0°)",
            bg="#059669", fg="#ffffff", activebackground="#047857",
            font=("Segoe UI", 9, "bold"), padx=14, pady=6, bd=0, cursor="hand2",
            command=on_save_click
        ).pack(anchor=tk.E, pady=(4, 0))

        # OPCIÓN 2: CONTINUAR PARTIDA (Cargar de Memoria Flash)
        card_load = tk.Frame(opts_frame, bg=COLOR_BG_PANEL, padx=14, pady=10, highlightthickness=1, highlightbackground=COLOR_BORDER)
        card_load.pack(fill=tk.X, pady=4)

        cload_top = tk.Frame(card_load, bg=COLOR_BG_PANEL)
        cload_top.pack(fill=tk.X)
        tk.Label(cload_top, text="CARGAR POSICIÓN CERO GUARDADA", bg=COLOR_BG_PANEL, fg=COLOR_TEXT_PRIMARY, font=("Segoe UI", 11, "bold")).pack(side=tk.LEFT)
        tk.Label(cload_top, text="MEMORIA FLASH NVS", bg="#dbeafe", fg="#1e40af", font=("Segoe UI", 8, "bold"), padx=6, pady=2).pack(side=tk.RIGHT)

        tk.Label(
            card_load,
            text="Recupera los ceros calibrados de la Flash NVS del ESP32 y comanda a los 3 motores "
                 "a desplazarse suavemente de regreso a su postura cero de origen (0.00°, 0.00°, 0.00°).",
            bg=COLOR_BG_PANEL, fg=COLOR_TEXT_MUTED, font=("Segoe UI", 8), justify=tk.LEFT, wraplength=740
        ).pack(anchor=tk.W, pady=4)

        def on_load_click():
            self.cmd_load_game()
            status_pill.config(text="CERO CARGADO (0.0°)", bg="#dbeafe", fg="#1e40af", relief=tk.SOLID, bd=1)
            messagebox.showinfo(
                "Posición Cero Cargada",
                "Se cargó la calibración de cero desde la memoria Flash NVS.\n\n"
                "El robot se está desplazando suavemente de regreso a su posición cero (0.0°, 0.0°, 0.0°)."
            )
            on_modal_close()

        tk.Button(
            card_load, text="Cargar Cero (0.0°)",
            bg="#0284c7", fg="#ffffff", activebackground="#0369a1",
            font=("Segoe UI", 9, "bold"), padx=14, pady=6, bd=0, cursor="hand2",
            command=on_load_click
        ).pack(anchor=tk.E, pady=(4, 0))

        # OPCIÓN 3: MODO LIBRE (Acomodar Robot con la Mano)
        card_free = tk.Frame(opts_frame, bg=COLOR_BG_PANEL, padx=14, pady=10, highlightthickness=1, highlightbackground=COLOR_BORDER)
        card_free.pack(fill=tk.X, pady=4)

        cfree_top = tk.Frame(card_free, bg=COLOR_BG_PANEL)
        cfree_top.pack(fill=tk.X)
        tk.Label(cfree_top, text="MODO LIBRE (ACOMODAR CON LA MANO)", bg=COLOR_BG_PANEL, fg=COLOR_TEXT_PRIMARY, font=("Segoe UI", 11, "bold")).pack(side=tk.LEFT)
        tk.Label(cfree_top, text="Calibración Manual", bg="#fef3c7", fg="#92400e", font=("Segoe UI", 8, "bold"), padx=6, pady=2).pack(side=tk.RIGHT)

        tk.Label(
            card_free,
            text="Desactiva la señal ENA de los 3 drivers TB6600 para que los ejes queden sin fuerza. "
                 "Puedes mover el robot con la mano con total suavidad mientras observas los ángulos en vivo arriba. "
                 "Una vez colocado en su posición inicial, pulsa 'Guardar Posición Actual como Cero'.",
            bg=COLOR_BG_PANEL, fg=COLOR_TEXT_MUTED, font=("Segoe UI", 8), justify=tk.LEFT, wraplength=740
        ).pack(anchor=tk.W, pady=4)

        def on_free_click():
            self.cmd_motors_free()
            status_pill.config(text="MOTORES LIBRES (SIN TORQUE)", bg="#fef3c7", fg="#92400e", relief=tk.SOLID, bd=1)

        def on_lock_click():
            self.cmd_motors_lock()
            status_pill.config(text="MOTORES BLOQUEADOS", bg="#dcfce7", fg="#15803d", relief=tk.SOLID, bd=1)

        b_row = tk.Frame(card_free, bg=COLOR_BG_PANEL)
        b_row.pack(anchor=tk.E, pady=(4, 0))

        tk.Button(
            b_row, text="LIBERAR MOTORES (SIN FUERZA)",
            bg="#d97706", fg="#ffffff", activebackground="#b45309",
            font=("Segoe UI", 8, "bold"), padx=10, pady=5, bd=0, cursor="hand2",
            command=on_free_click
        ).pack(side=tk.LEFT, padx=3)

        tk.Button(
            b_row, text="BLOQUEAR (CON TORQUE)",
            bg="#334155", fg="#ffffff", activebackground="#475569",
            font=("Segoe UI", 8, "bold"), padx=10, pady=5, bd=0, cursor="hand2",
            command=on_lock_click
        ).pack(side=tk.LEFT, padx=3)

        # Barra Inferior con enlaces rápidos
        btn_bar = tk.Frame(modal, bg=COLOR_BG_MAIN)
        btn_bar.pack(fill=tk.X, padx=14, pady=(6, 12))

        tk.Button(
            btn_bar, text="Abrir Plantilla Gato", bg="#1e40af", fg="#ffffff", relief=tk.FLAT,
            activebackground="#1d4ed8", font=("Segoe UI", 8, "bold"), padx=10, pady=6,
            cursor="hand2", command=self.show_board_position_template_modal
        ).pack(side=tk.LEFT, padx=4)

        tk.Button(
            btn_bar, text="Cerrar Asistente", bg="#e2e8f0", fg=COLOR_TEXT_PRIMARY, relief=tk.SOLID, bd=1,
            activebackground="#cbd5e1", font=("Segoe UI", 9, "bold"), padx=16, pady=6,
            cursor="hand2", command=on_modal_close
        ).pack(side=tk.RIGHT)

        # Bucle de actualización en tiempo real de los ángulos en el modal
        def update_modal_angles():
            if not modal_running[0] or not modal.winfo_exists():
                return
            for i in range(3):
                lbl_ang, lbl_info = ang_cards[i]
                lbl_ang.config(text=f"{self.current_angles[i]:+06.2f}°")
                st = self.encoder_status[i]
                if st["connected"] and st["magnet"]:
                    lbl_info.config(text=f"AS5600: OK (Imán Óptimo) | Raw: {st['raw']:04d}", fg="#34d399")
                elif st["connected"]:
                    lbl_info.config(text=f"AS5600: I2C OK (Sin Imán) | Raw: {st['raw']:04d}", fg="#fbbf24")
                else:
                    lbl_info.config(text="AS5600: Esperando señal...", fg="#64748b")
            modal.after(50, update_modal_angles)

        update_modal_angles()

    def cmd_check_encoders(self):
        """Envía solicitud inmediata de prueba de encoders al ESP32."""
        self.pkt_seq = (self.pkt_seq + 1) % 10000
        payload = f"PKT,{self.pkt_seq},0,CHECK_ENC,0.0,0.0,0.0"
        cs = self.calculate_checksum(payload)
        self.send_serial_raw(f"${payload}*{cs:02X}\r\n")
        self.send_serial_raw("CHECK_ENC\r\n")

    def show_encoder_diagnostics_modal(self):
        """Abre una ventana emergente interactiva de diagnóstico detallado para los 3 encoders AS5600."""
        self.cmd_check_encoders()
        
        modal = tk.Toplevel(self)
        modal.title("Diagnóstico de Encoders AS5600 (3 Buses I2C Dedicados)")
        modal.geometry("620x520")
        modal.configure(bg=COLOR_BG_MAIN)
        modal.transient(self)
        modal.grab_set()

        tk.Label(
            modal, text="DIAGNÓSTICO EN TIEMPO REAL: ENCODERS AS5600",
            bg=COLOR_BG_MAIN, fg=COLOR_CYAN_ACCENT, font=("Segoe UI", 12, "bold")
        ).pack(pady=(12, 4))
        
        tk.Label(
            modal, text="Monitoreo independiente de los 3 buses I2C dedicados en ESP32-S3",
            bg=COLOR_BG_MAIN, fg="#94a3b8", font=("Segoe UI", 8)
        ).pack(pady=(0, 10))

        cards_frame = tk.Frame(modal, bg=COLOR_BG_MAIN)
        cards_frame.pack(fill=tk.BOTH, expand=True, padx=16, pady=4)

        motors_meta = [
            {"name": "Motor 1: BASE (Yaw / J1)", "sda": "GPIO 1", "scl": "GPIO 2", "bus": "Bus I2C #1"},
            {"name": "Motor 2: HOMBRO (Pitch / J2)", "sda": "GPIO 8", "scl": "GPIO 9", "bus": "Bus I2C #2"},
            {"name": "Motor 3: CODO (Pitch / J3)", "sda": "GPIO 10", "scl": "GPIO 11", "bus": "Bus I2C #3"}
        ]

        card_widgets = []

        for ax in range(3):
            meta = motors_meta[ax]
            card = tk.Frame(cards_frame, bg=COLOR_BG_CARD, padx=12, pady=10, highlightthickness=1, highlightbackground=COLOR_BORDER_FOCUS)
            card.pack(fill=tk.X, pady=4)

            # Fila superior: Título y Pines
            r_top = tk.Frame(card, bg=COLOR_BG_CARD)
            r_top.pack(fill=tk.X)
            tk.Label(r_top, text=meta["name"], bg=COLOR_BG_CARD, fg=COLOR_TEXT_PRIMARY, font=("Segoe UI", 9, "bold")).pack(side=tk.LEFT)
            tk.Label(r_top, text=f"{meta['bus']} | SDA: {meta['sda']} | SCL: {meta['scl']}", bg=COLOR_BG_CARD, fg="#38bdf8", font=("Consolas", 8)).pack(side=tk.RIGHT)

            # Fila media: Estado y Raw
            r_mid = tk.Frame(card, bg=COLOR_BG_CARD)
            r_mid.pack(fill=tk.X, pady=(6, 2))
            lbl_st = tk.Label(r_mid, text="Consultando...", bg="#1e293b", fg="#94a3b8", font=("Segoe UI", 8, "bold"), padx=8, pady=3)
            lbl_st.pack(side=tk.LEFT)
            lbl_details = tk.Label(r_mid, text="Ángulo: --.-° | Raw: ----", bg=COLOR_BG_CARD, fg=COLOR_TEXT_PRIMARY, font=("Consolas", 8))
            lbl_details.pack(side=tk.RIGHT)

            # Fila inferior: Consejo o solución
            lbl_hint = tk.Label(card, text="...", bg=COLOR_BG_CARD, fg="#94a3b8", font=("Segoe UI", 7, "italic"), wraplength=560, justify=tk.LEFT)
            lbl_hint.pack(anchor=tk.W, pady=(4, 0))

            card_widgets.append((lbl_st, lbl_details, lbl_hint))

        def refresh_modal():
            if not self.running:
                for lbl_st, lbl_details, lbl_hint in card_widgets:
                    lbl_st.config(text="PUERTO SERIAL CERRADO", bg="#450a0a", fg="#f87171")
                    lbl_details.config(text="Conecta el ESP32 en la ventana principal")
                    lbl_hint.config(text="Selecciona el puerto COM correspondiente y pulsa 'CONECTAR ESP32'.")
                return

            for ax in range(3):
                st = self.encoder_status[ax]
                lbl_st, lbl_details, lbl_hint = card_widgets[ax]
                ang = self.current_angles[ax]
                raw = st["raw"]

                if st["connected"] and st["magnet"]:
                    lbl_st.config(text=" CONECTADO (IMÁN ÓPTIMO)", bg="#dcfce7", fg="#15803d", relief=tk.SOLID, bd=1)
                    lbl_details.config(text=f"Ángulo: {ang:+06.2f}° | Raw: {raw:04d} (12-bit)", fg="#38bdf8")
                    lbl_hint.config(
                        text="● Comunicación I2C estable. El campo magnético está en el rango óptimo (1.0 - 2.5 mm del chip).",
                        fg="#86efac"
                    )
                elif st["connected"] and not st["magnet"]:
                    lbl_st.config(text="I2C RESPONDE | SIN IMÁN", bg="#fef3c7", fg="#92400e", relief=tk.SOLID, bd=1)
                    lbl_details.config(text=f"Ángulo: {ang:+06.2f}° | Raw: {raw:04d}", fg="#fbbf24")
                    lbl_hint.config(
                        text="▲ El chip responde en la dirección 0x36, pero el sensor no detecta el imán diametral de neodimio o está muy lejos/desalineado.",
                        fg="#fde047"
                    )
                else:
                    meta = motors_meta[ax]
                    lbl_st.config(text="● DESCONECTADO (ERROR I2C)", bg="#fee2e2", fg="#991b1b", relief=tk.SOLID, bd=1)
                    lbl_details.config(text="No hay respuesta en bus I2C", fg="#f87171")
                    lbl_hint.config(
                        text=f" El ESP32 no recibe ACK en el bus. Revisa los cables de {meta['sda']} (SDA) y {meta['scl']} (SCL), la alimentación de 3.3V/GND o soldaduras frías en la PCB.",
                        fg="#fca5a5"
                    )

            modal.after(100, refresh_modal)

        btn_bar = tk.Frame(modal, bg=COLOR_BG_MAIN)
        btn_bar.pack(fill=tk.X, padx=16, pady=(6, 14))

        tk.Button(
            btn_bar, text="Actualizar Diagnóstico", bg="#0284c7", fg="#ffffff",
            activebackground="#0369a1", font=("Segoe UI", 8, "bold"), bd=0, padx=10, pady=6,
            cursor="hand2", command=self.cmd_check_encoders
        ).pack(side=tk.LEFT, padx=(0, 4))

        tk.Button(
            btn_bar, text="LIBERAR EJES (STOP)", bg="#065f46", fg="#a7f3d0",
            activebackground="#047857", font=("Segoe UI", 8, "bold"), bd=0, padx=10, pady=6,
            cursor="hand2", command=self.cmd_stop
        ).pack(side=tk.LEFT, padx=4)

        tk.Button(
            btn_bar, text="CERO A TODOS", bg="#1e293b", fg="#38bdf8",
            activebackground="#334155", font=("Segoe UI", 8, "bold"), bd=0, padx=10, pady=6,
            cursor="hand2", command=lambda: self.cmd_zero_encoder(0)
        ).pack(side=tk.LEFT, padx=4)

        tk.Button(
            btn_bar, text="CERRAR", bg="#334155", fg="#ffffff",
            activebackground="#475569", font=("Segoe UI", 8, "bold"), bd=0, padx=12, pady=6,
            cursor="hand2", command=modal.destroy
        ).pack(side=tk.RIGHT)

        refresh_modal()

    def launch_calibrador_casillas(self):
        """Lanza la herramienta gráfica dedicada de calibración de casillas y ajuste de cinemática inversa."""
        import subprocess, sys
        calib_script = os.path.join(APP_DIR, "calibrador_casillas.py")
        if os.path.exists(calib_script):
            subprocess.Popen([sys.executable, calib_script])
        else:
            messagebox.showerror("Archivo no encontrado", f"No se encontró:\n{calib_script}")

    def show_board_position_template_modal(self):
        """
        Abre una ventana interactiva de alta precisión con la plantilla 2D ortográfica
        del tablero de gato para verificar en tiempo real si el robot está centrado
        y en posición exacta sobre cualquiera de las 9 casillas.
        """
        modal = tk.Toplevel(self)
        modal.title("Plantilla de Verificación de Posición y Calibración - Gato 3x3")
        modal.geometry("960x650")
        modal.minsize(860, 580)
        modal.configure(bg=COLOR_BG_MAIN)
        modal.transient(self)

        selected_cell_idx = tk.IntVar(value=4)  # Casilla 5 (Centro) por defecto
        view_mode_zoom = tk.BooleanVar(value=False)
        modal_running = [True]

        def on_modal_close():
            modal_running[0] = False
            modal.destroy()

        modal.protocol("WM_DELETE_WINDOW", on_modal_close)

        # Encabezado superior del modal
        top_m = tk.Frame(modal, bg=COLOR_BG_PANEL, padx=14, pady=8, highlightthickness=1, highlightbackground=COLOR_BORDER)
        top_m.pack(fill=tk.X, padx=12, pady=(10, 6))

        h_info = tk.Frame(top_m, bg=COLOR_BG_PANEL)
        h_info.pack(side=tk.LEFT)
        tk.Label(h_info, text="PLANTILLA DE CALIBRACIÓN Y VERIFICACIÓN DE POSICIÓN DEL GATO", bg=COLOR_BG_PANEL, fg=COLOR_CYAN_ACCENT, font=("Segoe UI", 11, "bold")).pack(anchor=tk.W)
        tk.Label(h_info, text="Comprobación visual y milimétrica en tiempo real: Compara la posición real con el centro de las casillas.", bg=COLOR_BG_PANEL, fg="#94a3b8", font=("Segoe UI", 8)).pack(anchor=tk.W)

        # Contenedor principal dividido en dos columnas (Canvas 2D izquierda / Diagnóstico derecha)
        body = tk.Frame(modal, bg=COLOR_BG_MAIN)
        body.pack(fill=tk.BOTH, expand=True, padx=12, pady=(0, 10))

        # --- COLUMNA IZQUIERDA: CANVAS 2D DE LA PLANTILLA ---
        f_left = tk.Frame(body, bg=COLOR_BG_PANEL, padx=8, pady=8, highlightthickness=1, highlightbackground=COLOR_BORDER)
        f_left.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(0, 6))

        bar_canvas_tools = tk.Frame(f_left, bg=COLOR_BG_PANEL)
        bar_canvas_tools.pack(fill=tk.X, pady=(0, 4))
        tk.Label(bar_canvas_tools, text="PLANTILLA 2D CENITAL (VISTA SUPERIOR DE LA MESA):", bg=COLOR_BG_PANEL, fg=COLOR_TEXT_PRIMARY, font=("Segoe UI", 8, "bold")).pack(side=tk.LEFT)

        chk_zoom = tk.Checkbutton(
            bar_canvas_tools, text="Zoom al Tablero 3x3", variable=view_mode_zoom,
            bg=COLOR_BG_PANEL, fg=COLOR_TEXT_PRIMARY, selectcolor="#ffffff", activebackground=COLOR_BG_PANEL,
            activeforeground=COLOR_CYAN_ACCENT, font=("Segoe UI", 8, "bold")
        )
        chk_zoom.pack(side=tk.RIGHT)

        canvas_tpl = tk.Canvas(f_left, bg="#ffffff", highlightthickness=1, highlightbackground=COLOR_BORDER)
        canvas_tpl.pack(fill=tk.BOTH, expand=True)

        # --- COLUMNA DERECHA: SELECCIÓN Y TELEMETRÍA DE ALINEACIÓN ---
        f_right = tk.Frame(body, bg=COLOR_BG_PANEL, padx=10, pady=8, highlightthickness=1, highlightbackground=COLOR_BORDER, width=380)
        f_right.pack(side=tk.RIGHT, fill=tk.BOTH, padx=(6, 0))
        f_right.pack_propagate(False)

        # 1. Tarjeta: Selector de Casilla Objetivo
        card_sel = tk.Frame(f_right, bg=COLOR_BG_CARD, padx=8, pady=6, highlightthickness=1, highlightbackground=COLOR_BORDER_FOCUS)
        card_sel.pack(fill=tk.X, pady=(0, 6))
        tk.Label(card_sel, text="CASILLA A COMPROBAR (1 a 9):", bg=COLOR_BG_CARD, fg=COLOR_AMBER_WARNING, font=("Segoe UI", 8, "bold")).pack(anchor=tk.W)

        grid_btns = tk.Frame(card_sel, bg=COLOR_BG_CARD)
        grid_btns.pack(pady=4)
        c_buttons = []
        for i in range(9):
            btn_ci = tk.Button(
                grid_btns, text=f"C{i+1}", width=4, font=("Segoe UI", 9, "bold"),
                bg="#1e293b" if i != 4 else "#0284c7", fg="#ffffff", activebackground="#0369a1", bd=0, cursor="hand2",
                command=lambda idx=i: on_select_cell(idx)
            )
            btn_ci.grid(row=i//3, column=i%3, padx=2, pady=2)
            c_buttons.append(btn_ci)

        def on_select_cell(idx):
            selected_cell_idx.set(idx)
            for j, b in enumerate(c_buttons):
                b.config(bg="#0284c7" if j == idx else "#1e293b")
            lbl_tgt_info.config(text=f"Objetivo: Casilla {idx+1} | X={self.cell_coords[idx][0]:.1f}, Y={self.cell_coords[idx][1]:.1f}, Z=3.0 cm")

        lbl_tgt_info = tk.Label(card_sel, text="Objetivo: Casilla 5 | X=26.0, Y=0.0, Z=3.0 cm", bg=COLOR_BG_CARD, fg=COLOR_CYAN_ACCENT, font=("Consolas", 8, "bold"))
        lbl_tgt_info.pack(pady=(2, 4))

        # Botón para comandar al robot a la casilla
        f_action_btns = tk.Frame(card_sel, bg=COLOR_BG_CARD)
        f_action_btns.pack(fill=tk.X, pady=2)

        btn_go_place = tk.Button(
            f_action_btns, text="▶ IR (TABLERO Z=3)", bg="#059669", fg="#ffffff", activebackground="#047857",
            font=("Segoe UI", 8, "bold"), bd=0, pady=3, cursor="hand2",
            command=lambda: self.cmd_goto_cell(selected_cell_idx.get())
        )
        btn_go_place.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=1)

        btn_go_hover = tk.Button(
            f_action_btns, text="▲ HOVER (Z=8)", bg="#0284c7", fg="#ffffff", activebackground="#0369a1",
            font=("Segoe UI", 8, "bold"), bd=0, pady=3, cursor="hand2",
            command=lambda: (self.cell_action_mode.set("hover"), self.cmd_goto_cell(selected_cell_idx.get()), self.cell_action_mode.set("place"))
        )
        btn_go_hover.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=1)

        # 2. Tarjeta: Semáforo y Métricas de Precisión Milimétrica
        card_metrics = tk.Frame(f_right, bg=COLOR_BG_CARD, padx=8, pady=6, highlightthickness=1, highlightbackground=COLOR_BORDER_FOCUS)
        card_metrics.pack(fill=tk.X, pady=(0, 6))

        tk.Label(card_metrics, text="Evaluación de Alineación:", bg=COLOR_BG_CARD, fg=COLOR_TEXT_PRIMARY, font=("Segoe UI", 8, "bold")).pack(anchor=tk.W)

        lbl_semaforo = tk.Label(
            card_metrics, text="EVALUANDO POSICIÓN...", bg="#1e293b", fg="#94a3b8",
            font=("Segoe UI", 11, "bold"), pady=6
        )
        lbl_semaforo.pack(fill=tk.X, pady=(4, 6))

        lbl_err_radial = tk.Label(card_metrics, text="Desviación Radial: 0.0 mm", bg=COLOR_BG_CARD, fg=COLOR_TEXT_PRIMARY, font=("Consolas", 10, "bold"))
        lbl_err_radial.pack(anchor=tk.W)

        lbl_coord_real = tk.Label(card_metrics, text="Pos. Actual (FK): X=--.-, Y=--.-, Z=--.- cm", bg=COLOR_BG_CARD, fg="#94a3b8", font=("Consolas", 8))
        lbl_coord_real.pack(anchor=tk.W, pady=(2, 0))

        lbl_deltas = tk.Label(card_metrics, text="ΔX: 0.0 mm | ΔY: 0.0 mm | ΔZ: 0.0 mm", bg=COLOR_BG_CARD, fg="#94a3b8", font=("Consolas", 8))
        lbl_deltas.pack(anchor=tk.W)

        lbl_joint_errors = tk.Label(card_metrics, text="Error Articular: J1: 0.0° | J2: 0.0° | J3: 0.0°", bg=COLOR_BG_CARD, fg="#64748b", font=("Consolas", 7))
        lbl_joint_errors.pack(anchor=tk.W, pady=(2, 0))

        # 3. Tarjeta: Controles Rápidos y Ayuda
        card_actions = tk.Frame(f_right, bg=COLOR_BG_CARD, padx=8, pady=6, highlightthickness=1, highlightbackground=COLOR_BORDER_FOCUS)
        card_actions.pack(fill=tk.X)

        tk.Label(card_actions, text="ACCIONES RÁPIDAS:", bg=COLOR_BG_CARD, fg=COLOR_TEXT_PRIMARY, font=("Segoe UI", 8, "bold")).pack(anchor=tk.W)

        r_quick = tk.Frame(card_actions, bg=COLOR_BG_CARD)
        r_quick.pack(fill=tk.X, pady=4)

        tk.Button(r_quick, text="Home", bg="#1e40af", fg="#ffffff", font=("Segoe UI", 8, "bold"), relief=tk.FLAT, padx=6, pady=3, cursor="hand2", command=self.cmd_home).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=1)
        tk.Button(r_quick, text="Herramienta", bg="#e2e8f0", fg=COLOR_TEXT_PRIMARY, font=("Segoe UI", 8, "bold"), relief=tk.SOLID, bd=1, padx=6, pady=3, cursor="hand2", command=self.toggle_gripper).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=1)
        tk.Button(r_quick, text="PARO", bg=COLOR_RED_DANGER, fg="#ffffff", font=("Segoe UI", 8, "bold"), bd=0, padx=6, pady=3, cursor="hand2", command=self.cmd_stop).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=1)

        # Función recurrente de renderizado de la plantilla 2D a 25 FPS
        def update_template_canvas():
            if not modal_running[0] or not modal.winfo_exists():
                return

            w = canvas_tpl.winfo_width()
            h = canvas_tpl.winfo_height()
            if w < 50 or h < 50:
                modal.after(50, update_template_canvas)
                return

            canvas_tpl.delete("all")

            # Cinemática Directa del robot en tiempo real
            q1, q2, q3 = self.current_angles
            x_real, y_real, z_real = self.kin.forward_kinematics(q1, q2, q3)

            # Casilla objetivo
            c_idx = selected_cell_idx.get()
            x_tgt, y_tgt, z_tgt = self.cell_coords[c_idx]

            # Errores en milímetros
            dx_mm = (x_real - x_tgt) * 10.0
            dy_mm = (y_real - y_tgt) * 10.0
            dz_mm = (z_real - z_tgt) * 10.0
            dr_mm = math.sqrt(dx_mm**2 + dy_mm**2)

            # Actualizar Semáforo y textos
            lbl_coord_real.config(text=f"Pos. Actual (FK): X={x_real:5.1f}, Y={y_real:5.1f}, Z={z_real:5.1f} cm")
            lbl_deltas.config(text=f"ΔX: {dx_mm:+5.1f} mm | ΔY: {dy_mm:+5.1f} mm | ΔZ: {dz_mm:+5.1f} mm")
            lbl_err_radial.config(text=f"Desviación Radial: {dr_mm:5.1f} mm ({dr_mm/10.0:4.2f} cm)")

            # Ángulos consigna esperados
            tgt_angles, _, _ = self.kin.inverse_kinematics(x_tgt, y_tgt, z_tgt)
            dj1 = q1 - tgt_angles[0]
            dj2 = q2 - tgt_angles[1]
            dj3 = q3 - tgt_angles[2]
            lbl_joint_errors.config(text=f"Error Articular: J1:{dj1:+.1f}° | J2:{dj2:+.1f}° | J3:{dj3:+.1f}°")

            if dr_mm <= 8.0:
                lbl_semaforo.config(
                    text=f"EN POSICIÓN (Alineado: {dr_mm:.1f} mm)",
                    bg="#dcfce7", fg="#15803d", relief=tk.SOLID, bd=1
                )
            elif dr_mm <= 25.0:
                lbl_semaforo.config(
                    text=f"Aproximando... ({dr_mm:.1f} mm)",
                    bg="#fef3c7", fg="#92400e", relief=tk.SOLID, bd=1
                )
            else:
                lbl_semaforo.config(
                    text=f"Fuera de Casilla ({dr_mm:.1f} mm)",
                    bg="#450a0a", fg="#f87171"
                )

            # Configuración de proyección 2D
            is_zoom = view_mode_zoom.get()
            if not is_zoom:
                # Vista completa de mesa (X: 0..38 cm, Y: -20..+20 cm)
                scale = min((w - 40) / 40.0, (h - 40) / 40.0)
                cx_proj = w / 2.0
                cy_proj = h - 30.0
                def to_screen(rx, ry):
                    return cx_proj - ry * scale, cy_proj - rx * scale
            else:
                # Vista en zoom del tablero (X: 18..34 cm, Y: -9..+9 cm)
                scale = min((w - 40) / 20.0, (h - 40) / 18.0)
                cx_proj = w / 2.0
                cy_proj = h / 2.0
                def to_screen(rx, ry):
                    return cx_proj - ry * scale, cy_proj - (rx - 26.0) * scale

            # 1. Cuadrícula milimétrica / centimétrica de fondo
            grid_min_x = 0 if not is_zoom else 18
            grid_max_x = 36 if not is_zoom else 34
            grid_min_y = -18 if not is_zoom else -8
            grid_max_y = 18 if not is_zoom else 8

            for gx in range(grid_min_x, grid_max_x + 1, 2):
                p1_u, p1_v = to_screen(gx, grid_min_y)
                p2_u, p2_v = to_screen(gx, grid_max_y)
                canvas_tpl.create_line(p1_u, p1_v, p2_u, p2_v, fill="#f1f5f9" if gx % 10 != 0 else "#cbd5e1", width=1)
            for gy in range(grid_min_y, grid_max_y + 1, 2):
                p1_u, p1_v = to_screen(grid_min_x, gy)
                p2_u, p2_v = to_screen(grid_max_x, gy)
                canvas_tpl.create_line(p1_u, p1_v, p2_u, p2_v, fill="#f1f5f9" if gy % 10 != 0 else "#cbd5e1", width=1)

            # 2. Origen de la Base del Robot (0, 0) y Ejes
            if not is_zoom:
                b_u, b_v = to_screen(0, 0)
                canvas_tpl.create_oval(b_u - 14, b_v - 14, b_u + 14, b_v + 14, fill="#ffffff", outline="#1e40af", width=1.5)
                canvas_tpl.create_oval(b_u - 3, b_v - 3, b_u + 3, b_v + 3, fill="#0284c7")
                canvas_tpl.create_text(b_u, b_v + 10, text="BASE (0,0)", fill="#0284c7", font=("Segoe UI", 6, "bold"))
                # Eje de hombro a1=11cm
                sh_u, sh_v = to_screen(self.kin.a1, 0)
                canvas_tpl.create_line(b_u, b_v, sh_u, sh_v, fill="#f59e0b", width=2, dash=(2, 2))
                canvas_tpl.create_oval(sh_u - 3, sh_v - 3, sh_u + 3, sh_v + 3, fill="#f59e0b")

                # Dispensadores
                disp_o_u, disp_o_v = to_screen(*self.pick_coord[:2])
                canvas_tpl.create_oval(disp_o_u - 10, disp_o_v - 10, disp_o_u + 10, disp_o_v + 10, fill="#0c4a6e", outline="#38bdf8")
                canvas_tpl.create_text(disp_o_u, disp_o_v, text="DISP 'O'", fill="#ffffff", font=("Segoe UI", 6, "bold"))

            # 3. Contorno del Tablero 3x3
            tb_u1, tb_v1 = to_screen(19.25, -6.75)
            tb_u2, tb_v2 = to_screen(32.75, 6.75)
            canvas_tpl.create_rectangle(tb_u1, tb_v1, tb_u2, tb_v2, fill="#f8fafc", outline="#cbd5e1", width=2)

            # Líneas del gato (#)
            for lx in [23.75, 28.25]:
                lu1, lv1 = to_screen(lx, -6.75)
                lu2, lv2 = to_screen(lx, 6.75)
                canvas_tpl.create_line(lu1, lv1, lu2, lv2, fill="#94a3b8", width=1.5)
            for ly in [-2.25, 2.25]:
                lu1, lv1 = to_screen(19.25, ly)
                lu2, lv2 = to_screen(32.75, ly)
                canvas_tpl.create_line(lu1, lv1, lu2, lv2, fill="#94a3b8", width=1.5)

            # 4. Dibujar las 9 Casillas
            for idx, (cell_x, cell_y, _) in enumerate(self.cell_coords):
                cu, cv_pos = to_screen(cell_x, cell_y)
                is_selected = (idx == c_idx)

                # Anillo 15 mm
                r15_px = 1.5 * scale
                canvas_tpl.create_oval(cu - r15_px, cv_pos - r15_px, cu + r15_px, cv_pos + r15_px, fill="", outline="#1e293b", width=1)

                # Anillo 5 mm
                r5_px = 0.5 * scale
                canvas_tpl.create_oval(cu - r5_px, cv_pos - r5_px, cu + r5_px, cv_pos + r5_px, fill="", outline="#334155", width=1)

                # Cruz central
                cr_len = max(4.0, 0.4 * scale)
                canvas_tpl.create_line(cu - cr_len, cv_pos, cu + cr_len, cv_pos, fill="#64748b", width=1)
                canvas_tpl.create_line(cu, cv_pos - cr_len, cu, cv_pos + cr_len, fill="#64748b", width=1)

                # Resplandor cian si es la casilla objetivo seleccionada
                if is_selected:
                    canvas_tpl.create_oval(cu - r15_px - 3, cv_pos - r15_px - 3, cu + r15_px + 3, cv_pos + r15_px + 3, fill="", outline="#38bdf8", width=2)
                    canvas_tpl.create_text(cu, cv_pos - r15_px - 7, text="OBJETIVO", fill="#38bdf8", font=("Segoe UI", 6, "bold"))

                # Etiqueta de la casilla
                t_color = "#38bdf8" if is_selected else "#94a3b8"
                canvas_tpl.create_text(cu, cv_pos + r15_px + 6, text=f"C{idx+1}", fill=t_color, font=("Segoe UI", 7, "bold"))

            # 5. Representación en tiempo real del Brazo y Efector Final
            t_u, t_v = to_screen(x_real, y_real)

            if not is_zoom:
                canvas_tpl.create_line(b_u, b_v, t_u, t_v, fill="#0284c7", width=2, dash=(3, 2))

            tgt_u, tgt_v = to_screen(x_tgt, y_tgt)
            line_color = "#22c55e" if dr_mm <= 8.0 else ("#f59e0b" if dr_mm <= 25.0 else "#ef4444")
            canvas_tpl.create_line(t_u, t_v, tgt_u, tgt_v, fill=line_color, width=1.5, dash=(2, 2))

            # Cursor del Efector Final
            cursor_r = 7
            canvas_tpl.create_oval(t_u - cursor_r, t_v - cursor_r, t_u + cursor_r, t_v + cursor_r, fill="", outline=line_color, width=2)
            canvas_tpl.create_oval(t_u - 2, t_v - 2, t_u + 2, t_v + 2, fill=line_color)
            canvas_tpl.create_line(t_u - 12, t_v, t_u + 12, t_v, fill=line_color, width=1.5)
            canvas_tpl.create_line(t_u, t_v - 12, t_u, t_v + 12, fill=line_color, width=1.5)

            canvas_tpl.create_text(
                t_u + 14, t_v - 10,
                text=f"ROBOT REAL\n({x_real:.1f}, {y_real:.1f})",
                fill="#0f172a", font=("Consolas", 7, "bold"), anchor=tk.W
            )

            modal.after(40, update_template_canvas)

        update_template_canvas()

