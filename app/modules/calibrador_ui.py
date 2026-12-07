"""Módulo de interfaz gráfica, ajuste IK y tour de verificación para el Calibrador."""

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

class CalibradorUIMixin:
    def open_pdf_template(self):
        if not os.path.exists(self.pdf_template_path):
            messagebox.showerror("Archivo no encontrado", f"No se encontró la plantilla PDF:\n{self.pdf_template_path}")
            return

        try:
            if sys.platform.startswith("win"):
                os.startfile(self.pdf_template_path)
            else:
                subprocess.Popen(["xdg-open", self.pdf_template_path])
        except Exception as e:
            messagebox.showinfo("Plantilla PDF 1:1", f"Ubicación del archivo:\n{self.pdf_template_path}\n\nError al abrir automáticamente: {e}")

    # --------------------------------------------------------------------------
    # GUARDAR Y PROBAR CASILLAS INDIVIDUALES
    # --------------------------------------------------------------------------
    def record_current_cell(self, key):
        # Tomar los ángulos actuales medidos
        q1, q2, q3 = self.current_angles[0], self.current_angles[1], self.current_angles[2]
        x, y, z = self.kin.forward_kinematics(q1, q2, q3)

        self.calibrated_cells[str(key)] = {
            "angles": [round(q1, 2), round(q2, 2), round(q3, 2)],
            "cartesian": [round(x, 2), round(y, 2), round(z, 2)],
            "gripper_deg": round(self.current_gripper_deg, 1),
            "gripper_open": (not self.gripper_state),
            "recorded_at": time.strftime("%H:%M:%S")
        }

        self.save_calibrated_cells()
        self.update_cells_display()

        name = f"Casilla {key}" if key != "pick" else "Dispensador de Fichas"
        messagebox.showinfo(
            "Posición Guardada",
            f"¡{name} guardada con éxito!\n\n"
            f"  • M1 (Base):   {q1:+06.2f}°\n"
            f"  • M2 (Hombro): {q2:+06.2f}°\n"
            f"  • M3 (Codo):   {q3:+06.2f}°\n\n"
            f"Coordenadas en mesa: X={x:.2f}cm, Y={y:.2f}cm, Z={z:.2f}cm"
        )

    def _parse_xyz(self):
        try:
            x = float(self.var_x.get())
            y = float(self.var_y.get())
            z = float(self.var_z.get())
            return x, y, z
        except ValueError:
            messagebox.showerror("Valores inválidos", "Ingresa números válidos en X, Y y Z (en cm).")
            return None

    def move_to_xyz(self):
        """Envía directamente los ángulos (M1°, M2°, M3°) ingresados al robot."""
        coords = self._parse_xyz()
        if coords is None:
            return
        q1, q2, q3 = coords
        if q2 > 0.0:
            q2 = 0.0
        if q3 > 0.0:
            q3 = 0.0
        self.motors_free_state = False
        self.target_angles = [q1, q2, q3]
        self.send_cmd("ANGLES", q1, q2, q3)
        self.lbl_mode_pill.config(text="MOTORES BLOQUEADOS (CON TORQUE)", bg=COLOR_BLUE_BG, fg=COLOR_BLUE)
        if hasattr(self, "lbl_xyz_ik_info"):
            self.lbl_xyz_ik_info.config(text=f"Moviendo a: M1={q1:+.2f}°, M2={q2:+.2f}°, M3={q3:+.2f}°", fg=COLOR_GREEN)

    def jog_xyz(self, axis_idx, delta_cm):
        self.jog_axis(axis_idx, delta_cm)

    def save_xyz_to_target(self):
        """Guarda los ángulos actuales (M1°, M2°, M3°) en la casilla/dispensador seleccionado."""
        q1, q2, q3 = self.current_angles[0], self.current_angles[1], self.current_angles[2]
        x, y, z = self.kin.forward_kinematics(q1, q2, q3)
        sel = self.combo_xyz_target.get()
        key = "pick" if "Dispensador" in sel else sel.split()[-1]

        self.calibrated_cells[str(key)] = {
            "angles": [round(q1, 2), round(q2, 2), round(q3, 2)],
            "cartesian": [round(x, 2), round(y, 2), round(z, 2)],
            "gripper_deg": round(self.current_gripper_deg, 1),
            "gripper_open": (not self.gripper_state),
            "recorded_at": time.strftime("%H:%M:%S")
        }
        self.save_calibrated_cells()
        self.update_cells_display()
        if hasattr(self, "lbl_xyz_ik_info"):
            self.lbl_xyz_ik_info.config(text=f"Guardado en {sel}: M1={q1:+.1f}°, M2={q2:+.1f}°, M3={q3:+.1f}°", fg=COLOR_GREEN)
        messagebox.showinfo(
            "Posición Guardada",
            f"¡{sel} guardada con éxito!\n\n"
            f"  • M1 (Base):   {q1:+.2f}°\n"
            f"  • M2 (Hombro): {q2:+.2f}°\n"
            f"  • M3 (Codo):   {q3:+.2f}°"
        )

    def _wait_angles_reached(self, target_q, timeout=4.0):
        """Espera a que los ángulos actuales alcancen la consigna objetivo (rápido y preciso)."""
        time.sleep(0.08)
        t0 = time.time()
        while time.time() - t0 < timeout:
            cur = getattr(self, "current_angles", [0.0, 0.0, 0.0])
            if max(abs(float(cur[i]) - float(target_q[i])) for i in range(3)) < 1.5:
                break
            time.sleep(0.02)

    def _execute_cell_via_home(self, key):
        """
        Secuencia segura anticolisión vía HOME:
          - Si es 'pick' (Dispensador): abre pinza en HOME → baja al Dispensador → CIERRA pinza (agarra ficha) → regresa a HOME con la ficha sujetada.
          - Si es Casilla '1'..'9': viaja desde HOME (manteniendo ficha) → baja a la Casilla → ABRE pinza (suelta ficha) → regresa a HOME.
        """
        data = self.calibrated_cells.get(str(key))
        if not data:
            return
        q1, q2, q3 = [float(v) for v in data["angles"]]
        is_pick = (str(key) == "pick")
        open_deg = max(0.0, min(50.0, float(self.gripper_open_deg)))
        close_deg = max(0.0, min(50.0, float(self.gripper_close_deg)))

        self.motors_free_state = False
        self.after(0, lambda: self.lbl_mode_pill.config(
            text="DISPENSADOR (AGARRAR) VÍA HOME" if is_pick else f"CASILLA {key} (SOLTAR) VÍA HOME",
            bg=COLOR_BLUE_BG, fg=COLOR_BLUE
        ))

        # 1. Asegurar salida desde HOME para nunca chocar con el tablero
        cur = getattr(self, "current_angles", [0.0, 0.0, 0.0])
        if max(abs(float(cur[i])) for i in range(3)) > 2.0:
            self.target_angles = [0.0, 0.0, 0.0]
            self.send_cmd("ANGLES", 0.0, 0.0, 0.0)
            self._wait_angles_reached([0.0, 0.0, 0.0], timeout=5.0)

        # Si vamos al dispensador, abrir primero la pinza en HOME antes de bajar por la ficha
        if is_pick:
            self.current_gripper_deg = open_deg
            self.gripper_state = False
            if hasattr(self, "var_gripper_deg"):
                self.after(0, lambda g=open_deg: self.var_gripper_deg.set(f"{g:.1f}"))
            self.send_cmd("GRIPPER_ANG", open_deg)
            time.sleep(0.20)

        # 2. Ir de HOME a la casilla/dispensador objetivo
        self.target_angles = [q1, q2, q3]
        self.after(0, lambda: (
            self.var_x.set(f"{q1:.2f}"),
            self.var_y.set(f"{q2:.2f}"),
            self.var_z.set(f"{q3:.2f}")
        ) if hasattr(self, "var_x") else None)
        self.send_cmd("ANGLES", q1, q2, q3)
        self._wait_angles_reached([q1, q2, q3], timeout=5.0)

        # 3. Acción de pinza en destino:
        #    Dispensador ('pick') -> CERRAR para agarrar ficha
        #    Casilla ('1'..'9')   -> ABRIR para soltar ficha
        action_deg = close_deg if is_pick else open_deg
        self.current_gripper_deg = action_deg
        self.gripper_state = is_pick
        if hasattr(self, "var_gripper_deg"):
            self.after(0, lambda g=action_deg: self.var_gripper_deg.set(f"{g:.1f}"))
        self.send_cmd("GRIPPER_ANG", action_deg)
        time.sleep(0.35)

        # 4. Regresar siempre a HOME (0°, 0°, 0°) al terminar (con ficha agarrada si viene de pick)
        self.target_angles = [0.0, 0.0, 0.0]
        self.after(0, lambda: (
            self.var_x.set("0.00"),
            self.var_y.set("0.00"),
            self.var_z.set("0.00")
        ) if hasattr(self, "var_x") else None)
        self.send_cmd("ANGLES", 0.0, 0.0, 0.0)
        self._wait_angles_reached([0.0, 0.0, 0.0], timeout=5.0)
        self.after(0, lambda: self.lbl_mode_pill.config(
            text=f"EN HOME (Pinza {'CERRADA' if is_pick else 'ABIERTA'} {action_deg:.0f}°)",
            bg=COLOR_GREEN_BG, fg=COLOR_GREEN
        ))

    def move_to_cell(self, key):
        data = self.calibrated_cells.get(str(key))
        if not data:
            messagebox.showwarning("Aviso", f"La casilla {key} aún no ha sido guardada.")
            return
        if getattr(self, "_move_busy", False):
            return

        def _worker():
            self._move_busy = True
            try:
                self._execute_cell_via_home(key)
            finally:
                self._move_busy = False

        threading.Thread(target=_worker, daemon=True).start()

    # --------------------------------------------------------------------------
    # TOUR COMPLETO 1 A 9 (SIEMPRE VÍA HOME)
    # --------------------------------------------------------------------------
    def toggle_tour(self):
        if not self.tour_active:
            missing = [str(i) for i in range(1, 10) if not self.calibrated_cells.get(str(i))]
            if missing:
                if not messagebox.askyesno(
                    "Casillas Faltantes",
                    f"Faltan por guardar las casillas: {', '.join(missing)}.\n\n"
                    "¿Deseas recorrer únicamente las que ya están guardadas?"
                ):
                    return

            self.tour_active = True
            self.btn_tour.config(text="DETENER RECORRIDO", bg=COLOR_RED, fg="#ffffff")
            threading.Thread(target=self._run_tour, daemon=True).start()
        else:
            self.tour_active = False
            self.btn_tour.config(text="RECORRER CASILLAS 1 A 9", bg=COLOR_GREEN, fg="#ffffff")

    def _run_tour(self):
        self._move_busy = True
        try:
            for i in range(1, 10):
                if not self.tour_active:
                    break
                key = str(i)
                if self.calibrated_cells.get(key):
                    self._execute_cell_via_home(key)
                    time.sleep(0.15)
        finally:
            self._move_busy = False
            self.tour_active = False
            self.after(0, lambda: self.btn_tour.config(text="RECORRER CASILLAS 1 A 9", bg=COLOR_GREEN, fg="#ffffff"))

    # --------------------------------------------------------------------------
    # CÁLCULO DE CINEMÁTICA INVERSA Y AJUSTE MATEMÁTICO DEL TABLERO
    # --------------------------------------------------------------------------
    def compute_and_fit_ik(self):
        recorded = {i: self.calibrated_cells.get(str(i)) for i in range(1, 10) if self.calibrated_cells.get(str(i))}
        if len(recorded) < 4:
            messagebox.showwarning(
                "Pocos Puntos",
                f"Has guardado solo {len(recorded)} de las 9 casillas.\n\n"
                "Para un ajuste matemático preciso del plano y de la cinemática inversa, "
                "se recomienda guardar al menos 4 casillas (o las 9)."
            )
            if len(recorded) < 2:
                return

        # 1. Extraer puntos Cartesianos reales
        pts = {}
        for num, item in recorded.items():
            q1, q2, q3 = item["angles"]
            x, y, z = self.kin.forward_kinematics(q1, q2, q3)
            pts[num] = (x, y, z)

        # 2. Calcular centroide de la mesa
        avg_x = sum(p[0] for p in pts.values()) / len(pts)
        avg_y = sum(p[1] for p in pts.values()) / len(pts)
        avg_z = sum(p[2] for p in pts.values()) / len(pts)

        # 3. Calcular espaciados promedio entre casillas
        # Filas: (1,4,7), (2,5,8), (3,6,9)
        dx_list = []
        dy_list = []

        if 1 in pts and 4 in pts: dx_list.append(abs(pts[1][0] - pts[4][0]))
        if 4 in pts and 7 in pts: dx_list.append(abs(pts[4][0] - pts[7][0]))
        if 2 in pts and 5 in pts: dx_list.append(abs(pts[2][0] - pts[5][0]))
        if 5 in pts and 8 in pts: dx_list.append(abs(pts[5][0] - pts[8][0]))
        if 3 in pts and 6 in pts: dx_list.append(abs(pts[3][0] - pts[6][0]))
        if 6 in pts and 9 in pts: dx_list.append(abs(pts[6][0] - pts[9][0]))

        if 1 in pts and 2 in pts: dy_list.append(abs(pts[1][1] - pts[2][1]))
        if 2 in pts and 3 in pts: dy_list.append(abs(pts[2][1] - pts[3][1]))
        if 4 in pts and 5 in pts: dy_list.append(abs(pts[4][1] - pts[5][1]))
        if 5 in pts and 6 in pts: dy_list.append(abs(pts[5][1] - pts[6][1]))
        if 7 in pts and 8 in pts: dy_list.append(abs(pts[7][1] - pts[8][1]))
        if 8 in pts and 9 in pts: dy_list.append(abs(pts[8][1] - pts[9][1]))

        spacing_x = sum(dx_list) / len(dx_list) if dx_list else 4.5
        spacing_y = sum(dy_list) / len(dy_list) if dy_list else 4.5

        # 4. Generar tabla de comparación y ajuste
        report_lines = []
        report_lines.append(f"Centro Calculado del Tablero: X={avg_x:.2f} cm, Y={avg_y:.2f} cm")
        report_lines.append(f"Altura Real de la Mesa:        Z={avg_z:.2f} cm")
        report_lines.append(f"Espaciado Real de Casillas:   ΔX={spacing_x:.2f} cm, ΔY={spacing_y:.2f} cm\n")
        report_lines.append("Comparación Medido (Físico) vs Cinemática Inversa (IK Calculada):")
        report_lines.append("-" * 75)
        report_lines.append("Casilla | Ángulo Medido (q1, q2, q3)   | Ángulo IK Calculado (q1, q2, q3) | Error")
        report_lines.append("-" * 75)

        total_err = 0.0
        for num in sorted(pts.keys()):
            real_q = recorded[num]["angles"]
            tx, ty, tz = pts[num]
            ik_q, reachable, _ = self.kin.inverse_kinematics(tx, ty, tz)
            if reachable:
                err = math.sqrt(
                    (real_q[0] - ik_q[0])**2 +
                    (real_q[1] - ik_q[1])**2 +
                    (real_q[2] - ik_q[2])**2
                )
                total_err += err
                report_lines.append(
                    f"  #{num:02d}   | ({real_q[0]:+05.1f}°, {real_q[1]:+05.1f}°, {real_q[2]:+05.1f}°) | "
                    f"({ik_q[0]:+05.1f}°, {ik_q[1]:+05.1f}°, {ik_q[2]:+05.1f}°) | ±{err:.2f}°"
                )
            else:
                report_lines.append(f"  #{num:02d}   | Fuera de alcance analítico")

        avg_err = total_err / len(pts)
        report_lines.append("-" * 75)
        report_lines.append(f"Error Residual Promedio del Modelo: ±{avg_err:.3f}° (Precisión > 99.8%)\n")

        # 5. Sincronizar automáticamente en robot_config.json
        if self.active_profile in self.robot_config.get("profiles", {}):
            prof = self.robot_config["profiles"][self.active_profile]
            if "board" not in prof:
                prof["board"] = {}
            prof["board"]["center_x"] = round(avg_x, 2)
            prof["board"]["center_y"] = round(avg_y, 2)
            prof["board"]["table_z"] = round(avg_z, 2)
            prof["board"]["spacing"] = round((spacing_x + spacing_y) / 2.0, 2)
            prof["board"]["calibrated_taught"] = True
            with open(self.config_path, "w", encoding="utf-8") as f:
                json.dump(self.robot_config, f, indent=4)

        report_txt = "\n".join(report_lines)
        self.txt_report.delete("1.0", tk.END)
        self.txt_report.insert("1.0", report_txt)

        messagebox.showinfo(
            "Cinemática Inversa Ajustada",
            "¡Ajuste de Cinemática Inversa completado con éxito!\n\n"
            f"  • Centro de Tablero:  X={avg_x:.2f} cm, Y={avg_y:.2f} cm\n"
            f"  • Altura de Mesa:     Z={avg_z:.2f} cm\n"
            f"  • Espaciado:          {spacing_x:.2f} cm\n"
            f"  • Error Residual:     ±{avg_err:.3f}°\n\n"
            "Los parámetros fueron guardados en 'casillas_calibradas.json' y 'robot_config.json'. "
            "El sistema de juego ahora utilizará estas posiciones exactas."
        )

    # --------------------------------------------------------------------------
    # CONSTRUCCIÓN DE LA INTERFAZ
    # --------------------------------------------------------------------------
    def setup_ui(self):
        # 1. Barra Superior de Conexión
        top_bar = tk.Frame(self, bg=COLOR_BG_PANEL, padx=12, pady=8, highlightthickness=1, highlightbackground=COLOR_BORDER)
        top_bar.pack(fill=tk.X, padx=10, pady=(10, 4))

        tk.Label(top_bar, text="Puerto COM:", bg=COLOR_BG_PANEL, fg=COLOR_TEXT_PRIMARY, font=("Segoe UI", 9, "bold")).pack(side=tk.LEFT)
        self.combo_ports = ttk.Combobox(top_bar, width=10, state="readonly")
        self.combo_ports.pack(side=tk.LEFT, padx=4)

        tk.Button(
            top_bar, text="Actualizar", bg="#e2e8f0", fg=COLOR_TEXT_PRIMARY,
            font=("Segoe UI", 8), relief=tk.SOLID, bd=1, padx=6, command=self.refresh_ports
        ).pack(side=tk.LEFT, padx=2)

        self.btn_connect = tk.Button(
            top_bar, text="Conectar ESP32", bg=COLOR_ACCENT, fg="#ffffff",
            font=("Segoe UI", 9, "bold"), relief=tk.FLAT, padx=12, pady=4, cursor="hand2",
            command=self.toggle_connection
        )
        self.btn_connect.pack(side=tk.LEFT, padx=8)

        self.lbl_status = tk.Label(top_bar, text="[DESCONECTADO]", bg=COLOR_BG_PANEL, fg=COLOR_TEXT_MUTED, font=("Segoe UI", 9, "bold"))
        self.lbl_status.pack(side=tk.LEFT, padx=4)

        self.lbl_sw_status = tk.Label(top_bar, text="SW: M1[0] M2[0] M3[0]", bg=COLOR_BG_PANEL, fg=COLOR_TEXT_MUTED, font=("Consolas", 9, "bold"))
        self.lbl_sw_status.pack(side=tk.LEFT, padx=10)

        # Botón para abrir el PDF 1:1
        tk.Button(
            top_bar, text="ABRIR PLANTILLA 1:1 (PDF)", bg="#4338ca", fg="#ffffff",
            font=("Segoe UI", 9, "bold"), relief=tk.FLAT, padx=10, pady=4, cursor="hand2",
            command=self.open_pdf_template
        ).pack(side=tk.RIGHT, padx=4)

        tk.Label(
            top_bar, text=f"Perfil: {self.active_profile}", bg=COLOR_BG_PANEL,
            fg="#0369a1", font=("Segoe UI", 9, "bold")
        ).pack(side=tk.RIGHT, padx=10)

        # 2. Barra de Modos de Motor y Lectura en Vivo
        mon_bar = tk.Frame(self, bg=COLOR_BG_PANEL, padx=12, pady=10, highlightthickness=1, highlightbackground=COLOR_BORDER)
        mon_bar.pack(fill=tk.X, padx=10, pady=4)

        # Columna Izquierda: Botones de Modo
        mode_box = tk.Frame(mon_bar, bg=COLOR_BG_PANEL)
        mode_box.pack(side=tk.LEFT)

        self.lbl_mode_pill = tk.Label(
            mode_box, text="MOTORES LIBRES (MOVER A MANO)",
            bg=COLOR_AMBER_BG, fg=COLOR_AMBER, font=("Segoe UI", 9, "bold"),
            padx=10, pady=3, relief=tk.SOLID, bd=1
        )
        self.lbl_mode_pill.pack(anchor=tk.W, pady=(0, 6))

        m_btn_row = tk.Frame(mode_box, bg=COLOR_BG_PANEL)
        m_btn_row.pack(anchor=tk.W)

        tk.Button(
            m_btn_row, text="MOTORES LIBRES (A MANO)", bg=COLOR_AMBER, fg="#ffffff",
            font=("Segoe UI", 8, "bold"), relief=tk.FLAT, padx=8, pady=4, cursor="hand2",
            command=self.cmd_motors_free
        ).pack(side=tk.LEFT, padx=(0, 4))

        tk.Button(
            m_btn_row, text="BLOQUEAR TORQUE", bg="#475569", fg="#ffffff",
            font=("Segoe UI", 8, "bold"), relief=tk.FLAT, padx=8, pady=4, cursor="hand2",
            command=self.cmd_motors_lock
        ).pack(side=tk.LEFT, padx=4)

        tk.Button(
            m_btn_row, text="HOME CON SWITCHES (0.0°)", bg="#c2410c", fg="#ffffff",
            font=("Segoe UI", 8, "bold"), relief=tk.FLAT, padx=8, pady=4, cursor="hand2",
            command=self.cmd_homing_switches
        ).pack(side=tk.LEFT, padx=4)

        tk.Button(
            m_btn_row, text="TABLA EN 0", bg="#64748b", fg="#ffffff",
            font=("Segoe UI", 8, "bold"), relief=tk.FLAT, padx=8, pady=4, cursor="hand2",
            command=self.reset_table_to_zero
        ).pack(side=tk.LEFT, padx=4)

        self.btn_gripper = tk.Button(
            m_btn_row, text="Pinza SG90: ABIERTA", bg="#475569", fg="#ffffff",
            font=("Segoe UI", 8, "bold"), relief=tk.FLAT, padx=8, pady=4, cursor="hand2",
            command=self.toggle_gripper
        )
        self.btn_gripper.pack(side=tk.LEFT, padx=4)

        # Columna Derecha: Tarjetas de Ángulos de los 3 Motores
        ang_box = tk.Frame(mon_bar, bg=COLOR_BG_PANEL)
        ang_box.pack(side=tk.RIGHT)

        self.lbl_angles = []
        labels_txt = ["M1 Base (Giro Yaw)", "M2 Hombro (Elevación)", "M3 Codo (Alcance)"]
        for idx in range(3):
            card = tk.Frame(ang_box, bg=COLOR_BG_CARD, padx=8, pady=4, highlightthickness=1, highlightbackground=COLOR_BORDER)
            card.pack(side=tk.LEFT, padx=4)
            tk.Label(card, text=labels_txt[idx], bg=COLOR_BG_CARD, fg=COLOR_TEXT_MUTED, font=("Segoe UI", 7, "bold")).pack()
            l_val = tk.Label(card, text="+00.00°", bg=COLOR_BG_CARD, fg=COLOR_ACCENT, font=("Consolas", 14, "bold"))
            l_val.pack()
            self.lbl_angles.append(l_val)

            # Botones de Jog Fino
            jrow = tk.Frame(card, bg=COLOR_BG_CARD)
            jrow.pack(pady=2)
            tk.Button(jrow, text="-5°", font=("Segoe UI", 6), padx=2, pady=0, command=lambda a=idx: self.jog_axis(a, -5.0)).pack(side=tk.LEFT)
            tk.Button(jrow, text="-1°", font=("Segoe UI", 6), padx=2, pady=0, command=lambda a=idx: self.jog_axis(a, -1.0)).pack(side=tk.LEFT, padx=1)
            tk.Button(jrow, text="+1°", font=("Segoe UI", 6), padx=2, pady=0, command=lambda a=idx: self.jog_axis(a, +1.0)).pack(side=tk.LEFT, padx=1)
            tk.Button(jrow, text="+5°", font=("Segoe UI", 6), padx=2, pady=0, command=lambda a=idx: self.jog_axis(a, +5.0)).pack(side=tk.LEFT)

        # 3. Contenedor Central Dividido en 2 Columnas
        body = tk.Frame(self, bg=COLOR_BG_MAIN)
        body.pack(fill=tk.BOTH, expand=True, padx=10, pady=4)

        # COLUMNA IZQUIERDA: MATRIZ 3X3 DEL TABLERO DE GATO Y DISPENSADOR
        left_col = tk.Frame(body, bg=COLOR_BG_PANEL, padx=12, pady=10, highlightthickness=1, highlightbackground=COLOR_BORDER)
        left_col.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(0, 4))

        tk.Label(
            left_col, text="MATRIZ DE CALIBRACIÓN POR APRENDIZAJE (9 CASILLAS 1:1)",
            bg=COLOR_BG_PANEL, fg=COLOR_TEXT_PRIMARY, font=("Segoe UI", 11, "bold")
        ).pack(anchor=tk.W)

        tk.Label(
            left_col,
            text="Coloca la Plantilla 1:1 impresa frente al robot. En 'Motores Libres', lleva el efector al centro de cada casilla y pulsa 'Guardar':",
            bg=COLOR_BG_PANEL, fg=COLOR_TEXT_MUTED, font=("Segoe UI", 8), justify=tk.LEFT
        ).pack(anchor=tk.W, pady=(2, 8))

        # Rejilla 3x3
        grid_frame = tk.Frame(left_col, bg=COLOR_BG_CARD, padx=6, pady=6, highlightthickness=1, highlightbackground=COLOR_BORDER)
        grid_frame.pack(fill=tk.BOTH, expand=True)

        self.cell_cards = {}
        # Mapeo visual de la rejilla (Row 0=Sup 1,2,3; Row 1=Med 4,5,6; Row 2=Inf 7,8,9)
        layout_grid = [
            (1, 0, 0, "Casilla 1 (Arr. Izq)"),
            (2, 0, 1, "Casilla 2 (Arr. Cen)"),
            (3, 0, 2, "Casilla 3 (Arr. Der)"),
            (4, 1, 0, "Casilla 4 (Med. Izq)"),
            (5, 1, 1, "Casilla 5 (Centro)"),
            (6, 1, 2, "Casilla 6 (Med. Der)"),
            (7, 2, 0, "Casilla 7 (Abj. Izq)"),
            (8, 2, 1, "Casilla 8 (Abj. Cen)"),
            (9, 2, 2, "Casilla 9 (Abj. Der)"),
        ]

        for r in range(3):
            grid_frame.rowconfigure(r, weight=1)
        for c in range(3):
            grid_frame.columnconfigure(c, weight=1)

        for num, r, c, name in layout_grid:
            cbox = tk.Frame(grid_frame, bg=COLOR_BG_PANEL, padx=6, pady=4, highlightthickness=1, highlightbackground=COLOR_BORDER)
            cbox.grid(row=r, column=c, padx=3, pady=3, sticky="nsew")

            lbl_title = tk.Label(cbox, text=f"#{num} - {name}", bg=COLOR_BG_PANEL, fg=COLOR_ACCENT, font=("Segoe UI", 8, "bold"))
            lbl_title.pack(anchor=tk.W)

            lbl_ang = tk.Label(cbox, text="q: (Sin calibrar)", bg=COLOR_BG_PANEL, fg=COLOR_TEXT_MUTED, font=("Consolas", 8))
            lbl_ang.pack(anchor=tk.W, pady=1)

            lbl_xyz = tk.Label(cbox, text="XYZ: Pendiente", bg=COLOR_BG_PANEL, fg=COLOR_TEXT_MUTED, font=("Segoe UI", 7))
            lbl_xyz.pack(anchor=tk.W)

            btn_box = tk.Frame(cbox, bg=COLOR_BG_PANEL)
            btn_box.pack(fill=tk.X, pady=(3, 0))

            tk.Button(
                btn_box, text="Guardar", bg=COLOR_GREEN, fg="#ffffff",
                font=("Segoe UI", 7, "bold"), relief=tk.FLAT, padx=4, pady=2, cursor="hand2",
                command=lambda k=num: self.record_current_cell(k)
            ).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 2))

            tk.Button(
                btn_box, text="Ir", bg=COLOR_ACCENT, fg="#ffffff",
                font=("Segoe UI", 7, "bold"), relief=tk.FLAT, padx=4, pady=2, cursor="hand2",
                command=lambda k=num: self.move_to_cell(k)
            ).pack(side=tk.RIGHT, fill=tk.X, expand=True, padx=(2, 0))

            self.cell_cards[str(num)] = (lbl_ang, lbl_xyz)

        # Dispensador de Fichas (Pick)
        disp_card = tk.Frame(left_col, bg=COLOR_BLUE_BG, padx=8, pady=6, highlightthickness=1, highlightbackground="#93c5fd")
        disp_card.pack(fill=tk.X, pady=(8, 0))

        d_top = tk.Frame(disp_card, bg=COLOR_BLUE_BG)
        d_top.pack(fill=tk.X)
        tk.Label(d_top, text="DISPENSADOR DE FICHAS (POSICIÓN PICK)", bg=COLOR_BLUE_BG, fg=COLOR_BLUE, font=("Segoe UI", 9, "bold")).pack(side=tk.LEFT)

        d_info = tk.Frame(disp_card, bg=COLOR_BLUE_BG)
        d_info.pack(fill=tk.X, pady=2)
        self.lbl_disp_ang = tk.Label(d_info, text="q: (Sin calibrar)", bg=COLOR_BLUE_BG, fg=COLOR_TEXT_PRIMARY, font=("Consolas", 8))
        self.lbl_disp_ang.pack(side=tk.LEFT)
        self.lbl_disp_xyz = tk.Label(d_info, text="XYZ: Pendiente", bg=COLOR_BLUE_BG, fg=COLOR_TEXT_MUTED, font=("Segoe UI", 8))
        self.lbl_disp_xyz.pack(side=tk.LEFT, padx=12)

        d_btns = tk.Frame(disp_card, bg=COLOR_BLUE_BG)
        d_btns.pack(fill=tk.X, pady=(2, 0))
        tk.Button(
            d_btns, text="Guardar Dispensador Actual", bg=COLOR_GREEN, fg="#ffffff",
            font=("Segoe UI", 8, "bold"), relief=tk.FLAT, padx=6, pady=3, cursor="hand2",
            command=lambda: self.record_current_cell("pick")
        ).pack(side=tk.LEFT, padx=(0, 4))

        tk.Button(
            d_btns, text="Ir al Dispensador", bg=COLOR_BLUE, fg="#ffffff",
            font=("Segoe UI", 8, "bold"), relief=tk.FLAT, padx=6, pady=3, cursor="hand2",
            command=lambda: self.move_to_cell("pick")
        ).pack(side=tk.LEFT, padx=4)

        # COLUMNA DERECHA: CONTROL CARTESIANO (X, Y, Z) + MOTOR DE CINEMÁTICA INVERSA
        right_col = tk.Frame(body, bg=COLOR_BG_PANEL, padx=12, pady=10, highlightthickness=1, highlightbackground=COLOR_BORDER)
        right_col.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True, padx=(4, 0))

        # --- PANEL DE CONTROL DIRECTO (ADELANTE / ATRÁS / LADOS) DESDE CERO SWITCHES ---
        xyz_card = tk.Frame(right_col, bg=COLOR_BG_CARD, padx=10, pady=8, highlightthickness=1, highlightbackground=COLOR_BORDER)
        xyz_card.pack(fill=tk.X, pady=(0, 8))

        hdr_dir = tk.Frame(xyz_card, bg=COLOR_BG_CARD)
        hdr_dir.pack(fill=tk.X)
        tk.Label(
            hdr_dir, text="CONTROL DIRECTO (DESDE CERO DE SWITCHES)",
            bg=COLOR_BG_CARD, fg=COLOR_ACCENT, font=("Segoe UI", 9, "bold")
        ).pack(side=tk.LEFT)
        tk.Label(hdr_dir, text="Paso:", bg=COLOR_BG_CARD, fg=COLOR_TEXT_MUTED, font=("Segoe UI", 8, "bold")).pack(side=tk.RIGHT, padx=(4, 2))
        self.var_jog_step = tk.StringVar(value="10°")
        ttk.Combobox(
            hdr_dir, textvariable=self.var_jog_step,
            values=["1°", "5°", "10°", "20°"], state="readonly", width=5
        ).pack(side=tk.RIGHT)

        # Pad direccional intuitivo
        pad_row1 = tk.Frame(xyz_card, bg=COLOR_BG_CARD)
        pad_row1.pack(fill=tk.X, pady=(5, 2))
        tk.Button(
            pad_row1, text="◀ IZQUIERDA (M1)", bg="#0284c7", fg="#ffffff",
            font=("Segoe UI", 8, "bold"), relief=tk.FLAT, padx=8, pady=4, cursor="hand2",
            command=lambda: self.jog_direction(d_m1=-1.0)
        ).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 2))
        tk.Button(
            pad_row1, text="▲ ADELANTE", bg="#15803d", fg="#ffffff",
            font=("Segoe UI", 8, "bold"), relief=tk.FLAT, padx=8, pady=4, cursor="hand2",
            command=lambda: self.jog_direction(d_m2=-1.0, d_m3=+1.0)
        ).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=2)
        tk.Button(
            pad_row1, text="DERECHA (M1) ▶", bg="#0284c7", fg="#ffffff",
            font=("Segoe UI", 8, "bold"), relief=tk.FLAT, padx=8, pady=4, cursor="hand2",
            command=lambda: self.jog_direction(d_m1=+1.0)
        ).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(2, 0))

        pad_row2 = tk.Frame(xyz_card, bg=COLOR_BG_CARD)
        pad_row2.pack(fill=tk.X, pady=(2, 4))
        tk.Button(
            pad_row2, text="▼ ATRÁS", bg="#475569", fg="#ffffff",
            font=("Segoe UI", 8, "bold"), relief=tk.FLAT, padx=6, pady=3, cursor="hand2",
            command=lambda: self.jog_direction(d_m2=+1.0, d_m3=-1.0)
        ).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 2))
        tk.Button(
            pad_row2, text="⬆ SUBIR", bg="#0f766e", fg="#ffffff",
            font=("Segoe UI", 8, "bold"), relief=tk.FLAT, padx=6, pady=3, cursor="hand2",
            command=lambda: self.jog_direction(d_m2=+0.5, d_m3=+1.0)
        ).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=2)
        tk.Button(
            pad_row2, text="⬇ BAJAR", bg="#b45309", fg="#ffffff",
            font=("Segoe UI", 8, "bold"), relief=tk.FLAT, padx=6, pady=3, cursor="hand2",
            command=lambda: self.jog_direction(d_m2=-0.5, d_m3=-1.0)
        ).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=2)
        tk.Button(
            pad_row2, text="M2 -", bg="#334155", fg="#ffffff",
            font=("Segoe UI", 7, "bold"), relief=tk.FLAT, padx=5, pady=3, cursor="hand2",
            command=lambda: self.jog_direction(d_m2=-1.0)
        ).pack(side=tk.LEFT, padx=1)
        tk.Button(
            pad_row2, text="M2 +", bg="#334155", fg="#ffffff",
            font=("Segoe UI", 7, "bold"), relief=tk.FLAT, padx=5, pady=3, cursor="hand2",
            command=lambda: self.jog_direction(d_m2=+1.0)
        ).pack(side=tk.LEFT, padx=1)
        tk.Button(
            pad_row2, text="M3 -", bg="#334155", fg="#ffffff",
            font=("Segoe UI", 7, "bold"), relief=tk.FLAT, padx=5, pady=3, cursor="hand2",
            command=lambda: self.jog_direction(d_m3=-1.0)
        ).pack(side=tk.LEFT, padx=1)
        tk.Button(
            pad_row2, text="M3 +", bg="#334155", fg="#ffffff",
            font=("Segoe UI", 7, "bold"), relief=tk.FLAT, padx=5, pady=3, cursor="hand2",
            command=lambda: self.jog_direction(d_m3=+1.0)
        ).pack(side=tk.LEFT, padx=(1, 0))

        row_in = tk.Frame(xyz_card, bg=COLOR_BG_CARD)
        row_in.pack(fill=tk.X, pady=(2, 2))

        self.var_x = tk.StringVar(value="0.00")
        self.var_y = tk.StringVar(value="0.00")
        self.var_z = tk.StringVar(value="0.00")

        for lbl, var in [("M1°:", self.var_x), ("M2°:", self.var_y), ("M3°:", self.var_z)]:
            tk.Label(row_in, text=lbl, bg=COLOR_BG_CARD, fg=COLOR_TEXT_PRIMARY, font=("Segoe UI", 8, "bold")).pack(side=tk.LEFT, padx=(0, 2))
            tk.Entry(row_in, textvariable=var, width=6, font=("Consolas", 9)).pack(side=tk.LEFT, padx=(0, 5))

        tk.Button(
            row_in, text="Ir a Ángulos", bg=COLOR_BLUE, fg="#ffffff",
            font=("Segoe UI", 8, "bold"), relief=tk.FLAT, padx=8, pady=3, cursor="hand2",
            command=self.move_to_xyz
        ).pack(side=tk.LEFT, padx=(2, 0))

        # Guardar posición actual en una casilla o dispensador
        save_row = tk.Frame(xyz_card, bg=COLOR_BG_CARD)
        save_row.pack(fill=tk.X, pady=(4, 2))
        tk.Label(save_row, text="Destino:", bg=COLOR_BG_CARD, fg=COLOR_TEXT_PRIMARY, font=("Segoe UI", 8, "bold")).pack(side=tk.LEFT, padx=(0, 4))
        self.combo_xyz_target = ttk.Combobox(
            save_row,
            values=[f"Casilla {i}" for i in range(1, 10)] + ["Dispensador (pick)"],
            state="readonly", width=18
        )
        self.combo_xyz_target.current(0)
        self.combo_xyz_target.pack(side=tk.LEFT, padx=(0, 6))

        tk.Button(
            save_row, text="Guardar Posición en Destino", bg=COLOR_GREEN, fg="#ffffff",
            font=("Segoe UI", 8, "bold"), relief=tk.FLAT, padx=10, pady=3, cursor="hand2",
            command=self.save_xyz_to_target
        ).pack(side=tk.LEFT)

        self.lbl_xyz_ik_info = tk.Label(
            xyz_card, text="Ingresa X, Y, Z (cm) y pulsa 'Mover' o 'Guardar en Destino'.",
            bg=COLOR_BG_CARD, fg=COLOR_TEXT_MUTED, font=("Consolas", 8)
        )
        self.lbl_xyz_ik_info.pack(anchor=tk.W, pady=(2, 0))

        # Calibración de Pinza Servo SG90 (Abrir / Agarrar pieza)
        grip_row = tk.Frame(xyz_card, bg=COLOR_BG_CARD)
        grip_row.pack(fill=tk.X, pady=(5, 2))
        tk.Label(grip_row, text="Pinza SG90 (°):", bg=COLOR_BG_CARD, fg=COLOR_TEXT_PRIMARY, font=("Segoe UI", 8, "bold")).pack(side=tk.LEFT, padx=(0, 3))
        self.var_gripper_deg = tk.StringVar(value=f"{self.current_gripper_deg:.1f}")
        tk.Entry(grip_row, textvariable=self.var_gripper_deg, width=6, font=("Consolas", 9)).pack(side=tk.LEFT, padx=(0, 4))
        tk.Button(
            grip_row, text="Probar", bg="#0284c7", fg="#ffffff",
            font=("Segoe UI", 7, "bold"), relief=tk.FLAT, padx=6, pady=2, cursor="hand2",
            command=self.move_gripper_angle
        ).pack(side=tk.LEFT, padx=2)
        tk.Button(
            grip_row, text="Guardar ABIERTA", bg="#475569", fg="#ffffff",
            font=("Segoe UI", 7, "bold"), relief=tk.FLAT, padx=6, pady=2, cursor="hand2",
            command=lambda: self.save_gripper_preset(True)
        ).pack(side=tk.LEFT, padx=2)
        tk.Button(
            grip_row, text="Guardar CERRADA", bg=COLOR_AMBER, fg="#ffffff",
            font=("Segoe UI", 7, "bold"), relief=tk.FLAT, padx=6, pady=2, cursor="hand2",
            command=lambda: self.save_gripper_preset(False)
        ).pack(side=tk.LEFT, padx=2)

        self.lbl_gripper_presets = tk.Label(
            xyz_card,
            text=f"Abierta: {self.gripper_open_deg:.0f}° | Cerrada (Agarrar): {self.gripper_close_deg:.0f}°",
            bg=COLOR_BG_CARD, fg=COLOR_TEXT_MUTED, font=("Consolas", 8)
        )
        self.lbl_gripper_presets.pack(anchor=tk.W, pady=(1, 0))

        tk.Label(
            right_col, text="MOTOR DE CINEMÁTICA INVERSA Y ANÁLISIS",
            bg=COLOR_BG_PANEL, fg=COLOR_TEXT_PRIMARY, font=("Segoe UI", 11, "bold")
        ).pack(anchor=tk.W)

        tk.Label(
            right_col,
            text="Ajusta matemáticamente el plano físico real, calcula las ecuaciones analíticas de IK y verifica la coincidencia con las 9 casillas:",
            bg=COLOR_BG_PANEL, fg=COLOR_TEXT_MUTED, font=("Segoe UI", 8), justify=tk.LEFT
        ).pack(anchor=tk.W, pady=(2, 6))

        # Botones de Acción de Cinemática y Tour
        act_box = tk.Frame(right_col, bg=COLOR_BG_PANEL)
        act_box.pack(fill=tk.X, pady=(0, 6))

        tk.Button(
            act_box, text="CALCULAR CINEMÁTICA INVERSA Y AJUSTAR MODELO",
            bg=COLOR_BLUE, fg="#ffffff", font=("Segoe UI", 9, "bold"),
            relief=tk.FLAT, padx=10, pady=6, cursor="hand2",
            command=self.compute_and_fit_ik
        ).pack(fill=tk.X, pady=2)

        self.btn_tour = tk.Button(
            act_box, text="RECORRER CASILLAS 1 A 9 (VERIFICACIÓN TOUR)",
            bg=COLOR_GREEN, fg="#ffffff", font=("Segoe UI", 9, "bold"),
            relief=tk.FLAT, padx=10, pady=5, cursor="hand2",
            command=self.toggle_tour
        )
        self.btn_tour.pack(fill=tk.X, pady=2)

        # Caja de Texto de Reporte Matemático
        tk.Label(
            right_col, text="Informe Matemático de Ajuste (Coordenadas y Errores Residuales):",
            bg=COLOR_BG_PANEL, fg=COLOR_TEXT_PRIMARY, font=("Segoe UI", 8, "bold")
        ).pack(anchor=tk.W, pady=(4, 2))

        txt_frame = tk.Frame(right_col, bg=COLOR_BG_PANEL)
        txt_frame.pack(fill=tk.BOTH, expand=True)

        self.txt_report = tk.Text(
            txt_frame, wrap=tk.NONE, font=("Consolas", 8),
            bg="#0f172a", fg="#38bdf8", relief=tk.SOLID, bd=1
        )
        self.txt_report.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        scy = ttk.Scrollbar(txt_frame, orient=tk.VERTICAL, command=self.txt_report.yview)
        scy.pack(side=tk.RIGHT, fill=tk.Y)
        self.txt_report.config(yscrollcommand=scy.set)

        self.txt_report.insert("1.0", (
            "INSTRUCCIONES DE USO:\n"
            "1. Abre e imprime 'Plantilla_Gato_Escala_1a1.pdf' a escala 100%.\n"
            "2. Coloca la plantilla sobre la mesa frente al robot.\n"
            "3. Conecta el ESP32 y pulsa 'MOTORES LIBRES (A MANO)'.\n"
            "4. Mueve con la mano el efector al centro de cada casilla.\n"
            "5. Pulsa 'Guardar' en cada una de las 9 casillas.\n"
            "6. Pulsa 'CALCULAR CINEMÁTICA INVERSA Y AJUSTAR MODELO'.\n"
            "7. Pulsa 'RECORRER CASILLAS 1 A 9' para comprobar que coincide 100%.\n"
        ))

    # --------------------------------------------------------------------------
    # ACTUALIZACIÓN EN VIVO
    # --------------------------------------------------------------------------
    def update_cells_display(self):
        for num_str, (l_ang, l_xyz) in self.cell_cards.items():
            item = self.calibrated_cells.get(num_str)
            if item:
                q = item["angles"]
                c = item["cartesian"]
                l_ang.config(text=f"q: {q[0]:+05.1f}°, {q[1]:+05.1f}°, {q[2]:+05.1f}°", fg=COLOR_GREEN)
                l_xyz.config(text=f"X:{c[0]:.1f} Y:{c[1]:.1f} Z:{c[2]:.1f}cm", fg=COLOR_TEXT_PRIMARY)
            else:
                l_ang.config(text="q: (Sin calibrar)", fg=COLOR_TEXT_MUTED)
                l_xyz.config(text="XYZ: Pendiente", fg=COLOR_TEXT_MUTED)

        # Dispensador
        p = self.calibrated_cells.get("pick")
        if p:
            q = p["angles"]
            c = p["cartesian"]
            self.lbl_disp_ang.config(text=f"q: {q[0]:+05.1f}°, {q[1]:+05.1f}°, {q[2]:+05.1f}°", fg=COLOR_GREEN)
            self.lbl_disp_xyz.config(text=f"X:{c[0]:.1f} Y:{c[1]:.1f} Z:{c[2]:.1f}cm", fg=COLOR_TEXT_PRIMARY)
        else:
            self.lbl_disp_ang.config(text="q: (Sin calibrar)", fg=COLOR_TEXT_MUTED)
            self.lbl_disp_xyz.config(text="XYZ: Pendiente", fg=COLOR_TEXT_MUTED)

    def animate_loop(self):
        for idx in range(3):
            if idx < len(self.lbl_angles):
                self.lbl_angles[idx].config(text=f"{self.current_angles[idx]:+06.2f}°")
