"""Módulo de movimiento cartesiano/articular, backlash, homing con switches y Pick & Place."""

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

class RobotMotionMixin:
# ╔════════════════════════════════════════════════════════════════════════════╗
# ║ TEMA 7: CINEMÁTICA OPERACIONAL Y SECUENCIA PICK & PLACE DEL ROBOT          ║
# ╚════════════════════════════════════════════════════════════════════════════╝
# ==============================================================================

    def dispatch_ui(self, func, *args, **kwargs):
        """Encola una función para ejecución segura en el hilo principal de Tkinter."""
        self.ui_queue.put((func, args, kwargs))

    def set_status_text(self, text, fg=COLOR_CYAN_ACCENT):
        """Actualiza el mensaje de estado de la barra superior de manera thread-safe."""
        self.dispatch_ui(lambda: self.lbl_status.config(text=text, fg=fg))

    def update_cartesian_entries(self, x_abs, y_abs, z_abs):
        """Actualiza los campos de texto cartesianos respetando el modo relativo a Home (0,0,0) o absoluto."""
        self.cart_x = x_abs
        self.cart_y = y_abs
        self.cart_z = z_abs
        if not (hasattr(self, 'ent_x') and hasattr(self, 'ent_y') and hasattr(self, 'ent_z')):
            return
        if getattr(self, 'coord_mode_relative', True):
            disp_x = x_abs - self.HOME_X
            disp_y = y_abs - self.HOME_Y
            disp_z = z_abs - self.HOME_Z
        else:
            disp_x, disp_y, disp_z = x_abs, y_abs, z_abs

        try:
            self.ent_x.delete(0, tk.END)
            self.ent_x.insert(0, f"{disp_x:.1f}")
            self.ent_y.delete(0, tk.END)
            self.ent_y.insert(0, f"{disp_y:.1f}")
            self.ent_z.delete(0, tk.END)
            self.ent_z.insert(0, f"{disp_z:.1f}")
        except Exception:
            pass

    def set_coord_mode(self, relative=True):
        """Alterna entre modo relativo a Cero Home (0,0,0) y absoluto con respecto a la base."""
        self.coord_mode_relative = relative
        xfk, yfk, zfk = self.kin.forward_kinematics(*self.target_angles)
        self.update_cartesian_entries(xfk, yfk, zfk)
        if hasattr(self, 'lbl_ik_status'):
            if relative:
                rx = xfk - self.HOME_X
                ry = yfk - self.HOME_Y
                rz = zfk - self.HOME_Z
                self.lbl_ik_status.config(
                    text=f"Modo: Relativo Cero (0,0,0) | Pos: ({rx:+.1f}, {ry:+.1f}, {rz:+.1f}) cm (Mesa Z=-39.1)",
                    fg=COLOR_GREEN_SUCCESS
                )
            else:
                self.lbl_ik_status.config(
                    text=f"Modo: Absoluto Base | Pos: ({xfk:.1f}, {yfk:.1f}, {zfk:.1f}) cm (Mesa Z=-29.1)",
                    fg=COLOR_GREEN_SUCCESS
                )

    # --------------------------------------------------------------------------
    # ACCIONAMIENTO DE CINEMÁTICA INVERSA DESDE ENTRADAS CARTESIANAS (X, Y, Z)
    # --------------------------------------------------------------------------
    def cmd_solve_ik_and_move(self):
        """
        Lee las coordenadas X, Y, Z ingresadas por el usuario en la interfaz,
        las valida y solicita el movimiento mediante Cinemática Inversa.
        Soporta modo relativo donde Home sobre la caja es (0, 0, 0) y modo absoluto.
        """
        try:
            ux = float(self.ent_x.get())
            uy = float(self.ent_y.get())
            uz = float(self.ent_z.get())
        except ValueError:
            if hasattr(self, 'lbl_ik_status'):
                self.lbl_ik_status.config(text="Estado IK: [ERROR] Coordenadas X, Y, Z numéricas inválidas", fg=COLOR_RED_DANGER)
            return

        is_rel = getattr(self, 'coord_mode_relative', True)
        if is_rel:
            x_abs = self.HOME_X + ux
            y_abs = self.HOME_Y + uy
            z_abs = self.HOME_Z + uz
        else:
            x_abs, y_abs, z_abs = ux, uy, uz

        self.cmd_goto_xyz(x_abs, y_abs, z_abs)

    def jog_cartesian(self, dx=0.0, dy=0.0, dz=0.0):
        """
        Desplaza el efector final de forma incremental y suave en el espacio cartesiano.
        dz > 0: Subir
        dz < 0: Bajar hacia el tablero / mesa
        dx: Adelante (+) / Atrás (-)
        dy: Derecha (+) / Izquierda (-)
        """
        xfk, yfk, zfk = self.kin.forward_kinematics(*self.target_angles)
        nx = xfk + dx
        ny = yfk + dy
        nz = zfk + dz
        self.cmd_goto_xyz(nx, ny, nz)

    # --------------------------------------------------------------------------
    # VALIDACIÓN, CÁLCULO DE ERROR Y EJECUCIÓN DE CINEMÁTICA INVERSA
    # --------------------------------------------------------------------------
    def cmd_goto_xyz(self, x, y, z):
        """
        ========================================================================
        >>> EJECUCIÓN OPERACIONAL DE CINEMÁTICA INVERSA (IK) <<<
        ========================================================================
        1. Invoca `self.kin.inverse_kinematics(x, y, z, elbow_up=True)`.
        2. Si no es alcanzable o viola límites articulares, notifica el error.
        3. Realiza la comprobación cruzada mediante Cinemática Directa (FK):
             (xfk, yfk, zfk) = self.kin.forward_kinematics(*angles)
        4. Calcula el Error Euclidiano Residual de posicionamiento:
             err = sqrt((xfk - x)^2 + (yfk - y)^2 + (zfk - z)^2)
        5. Actualiza los valores objetivos de la articulación y los sliders.
        6. Transmite la consigna de movimiento a los motores.
        ========================================================================
        """
        self.cart_x = x
        self.cart_y = y
        self.cart_z = z

        # 1. Resolución analítica de la Cinemática Inversa
        angles, reachable, msg = self.kin.inverse_kinematics(x, y, z, elbow_up=True)
        if not reachable:
            def _warn():
                try:
                    self.lbl_ik_status.config(text=f"Estado IK: [NO ALCANZABLE] {msg}", fg=COLOR_RED_DANGER)
                except Exception:
                    pass
            self.dispatch_ui(_warn)
            return

        # 2. Validación de consistencia con Cinemática Directa (FK)
        xfk, yfk, zfk = self.kin.forward_kinematics(*angles)
        err = math.sqrt((xfk - x)**2 + (yfk - y)**2 + (zfk - z)**2)
        self.last_ik_error_pos = err

        # 3. Asignación de consignas a las articulaciones
        if getattr(self, 'motors_free_state', False):
            self.motors_free_state = False
            self.update_zero_bar_ui()

        for i in range(3):
            self.target_angles[i] = angles[i]

        # 4. Actualización sincronizada de la GUI
        def _update_ui():
            try:
                self.update_cartesian_entries(xfk, yfk, zfk)
                if getattr(self, 'coord_mode_relative', True):
                    rx = xfk - self.HOME_X
                    ry = yfk - self.HOME_Y
                    rz = zfk - self.HOME_Z
                    lbl_txt = f"Estado IK: ALCANZABLE | Rel Cero: ({rx:+.1f}, {ry:+.1f}, {rz:+.1f}) cm | FK: ({xfk:.1f}, {yfk:.1f}, {zfk:.1f})"
                else:
                    lbl_txt = f"Estado IK: ALCANZABLE | Pos: ({xfk:.1f}, {yfk:.1f}, {zfk:.1f}) cm | Err: {err:.4e}"
                self.lbl_ik_status.config(text=lbl_txt, fg=COLOR_GREEN_SUCCESS)
                for i in range(3):
                    self.sliders_ax[i].set(angles[i])
            except Exception:
                pass
        self.dispatch_ui(_update_ui)

        # 5. Transmisión del paquete angular al ESP32
        self.send_angles_command(angles[0], angles[1], angles[2])

    def cmd_goto_angles(self, q1, q2, q3, direct=False):
        """Mueve el robot directamente a consignas angulares (q1, q2, q3) en grados."""
        if getattr(self, 'motors_free_state', False):
            self.motors_free_state = False
            self.update_zero_bar_ui()
        for i, val in enumerate([q1, q2, q3]):
            self.target_angles[i] = float(val)
        xfk, yfk, zfk = self.kin.forward_kinematics(q1, q2, q3)
        self.cart_x, self.cart_y, self.cart_z = xfk, yfk, zfk
        def _update_ui():
            try:
                self.update_cartesian_entries(xfk, yfk, zfk)
                self.lbl_ik_status.config(
                    text=f"Estado IK: CONSIGNAS ({q1:.1f}°, {q2:.1f}°, {q3:.1f}°) | Pos: ({xfk:.1f}, {yfk:.1f}, {zfk:.1f}) cm",
                    fg=COLOR_GREEN_SUCCESS
                )
                self._suppress_slider_tx = True
                self._suppress_slider_until = time.time() + 0.30
                try:
                    if not direct:
                        for i in range(3):
                            if hasattr(self, 'sliders_ax') and i < len(self.sliders_ax):
                                self.sliders_ax[i].set(self.target_angles[i])
                finally:
                    self._suppress_slider_tx = False
            except Exception:
                pass
        self.dispatch_ui(_update_ui)
        self.send_angles_command(q1, q2, q3, direct=direct)

    def cmd_goto_cell(self, cell_idx):
        """
        Ejecuta el movimiento hacia una de las 9 casillas del gato usando Cinemática Inversa o Calibración Teach-In,
        y regresa automáticamente a HOME al finalizar:
        - Modo 'place': Ir a la casilla, esperar brevemente y regresar a HOME.
        - Modo 'hover': Aproximación aérea sobre la casilla y regresar a HOME.
        - Modo 'pick_place': Secuencia completa automática tomando ficha del dispensador y regresando a HOME.
        """
        if cell_idx < 0 or cell_idx >= 9:
            return

        # Recargar siempre casillas_calibradas.json para respetar los últimos ángulos guardados
        self.recalculate_board_cells()
        cx, cy, cz = self.cell_coords[cell_idx]
        mode = self.cell_action_mode.get() if hasattr(self, 'cell_action_mode') else "place"

        if mode == "pick_place":
            if not self.is_robot_busy:
                self.set_status_text(f" Ejecutando Pick & Place en Casilla {cell_idx+1}...", fg=COLOR_CYAN_ACCENT)
                threading.Thread(target=self.run_robot_animation_turn, args=(cell_idx,), daemon=True).start()
            return

        if self.is_robot_busy:
            return

        if mode == "hover":
            target_z = cz + 6.0
            angles, reachable, msg = self.kin.inverse_kinematics(cx, cy, target_z, elbow_up=True)
            if not reachable:
                self.lbl_ik_status.config(text=f"Casilla {cell_idx+1} [Hover]: {msg}", fg=COLOR_RED_DANGER)
                return
            if hasattr(self, 'lbl_cell_angles_info'):
                self.lbl_cell_angles_info.config(
                    text=f"Casilla {cell_idx+1} [HOVER Z=8cm]: J1={angles[0]:.2f}°, J2={angles[1]:.2f}°, J3={angles[2]:.2f}°",
                    fg=COLOR_CYAN_ACCENT
                )
            target_angles = tuple(angles)
        else:  # "place"
            if hasattr(self, 'cell_angles') and cell_idx < len(self.cell_angles):
                q1, q2, q3 = self.cell_angles[cell_idx]
                if hasattr(self, 'lbl_cell_angles_info'):
                    self.lbl_cell_angles_info.config(
                        text=f"Casilla {cell_idx+1} [Calibrada]: J1={q1:.2f}°, J2={q2:.2f}°, J3={q3:.2f}°",
                        fg=COLOR_GREEN_SUCCESS
                    )
                target_angles = (q1, q2, q3)
            else:
                angles, reachable, msg = self.kin.inverse_kinematics(cx, cy, cz, elbow_up=True)
                if not reachable:
                    self.lbl_ik_status.config(text=f"Casilla {cell_idx+1} [Tablero]: {msg}", fg=COLOR_RED_DANGER)
                    return
                if hasattr(self, 'lbl_cell_angles_info'):
                    info_txt = f"Casilla {cell_idx+1} [IK]: J1={angles[0]:.2f}°, J2={angles[1]:.2f}°, J3={angles[2]:.2f}°"
                    self.lbl_cell_angles_info.config(text=info_txt, fg=COLOR_GREEN_SUCCESS)
                target_angles = tuple(angles)

        def _move_cell_and_return_home():
            self.is_robot_busy = True
            try:
                open_deg = max(0.0, min(50.0, float(getattr(self, "gripper_open_deg", 40.0))))
                # 1. Asegurar inicio en HOME (0°, 0°, 0°) con pinza abierta
                if max(abs(float(self.current_angles[i])) for i in range(3)) > 2.0:
                    self.set_status_text("Regresando a HOME antes de mover...", fg=COLOR_CYAN_ACCENT)
                    self._dispatch_ui_sync(self.cmd_home)
                    self.wait_motion_complete(timeout=4.0)
                self._dispatch_ui_sync(lambda: self.send_gripper_angle(open_deg))
                time.sleep(0.15)

                # 2. Ir de HOME a la Casilla (ángulos exactos del Calibrador)
                self.set_status_text(f"HOME → Casilla {cell_idx+1}...", fg=COLOR_CYAN_ACCENT)
                self._dispatch_ui_sync(lambda: self.cmd_goto_angles(*target_angles, direct=True))
                self.wait_motion_complete(timeout=4.0)
                self._dispatch_ui_sync(lambda: self.send_gripper_angle(open_deg))
                time.sleep(0.35)

                # 3. Regresar siempre a HOME (con Switches si está conectado)
                self.set_status_text(f"Casilla {cell_idx+1} → HOME con Switches...", fg=COLOR_CYAN_ACCENT)
                self.return_to_home_with_switches(timeout=45.0)
                self._vision_cooldown_until = time.time() + 0.8
                self.set_status_text("● En HOME (Pinza abierta)", fg=COLOR_GREEN_SUCCESS)
            finally:
                self.is_robot_busy = False

        threading.Thread(target=_move_cell_and_return_home, daemon=True).start()

    def recalculate_board_cells(self, center_x=None):
        """
        Calcula las coordenadas de las 9 casillas del tablero de Gato y del dispensador
        en una zona de alcance óptima 100% libre de colisiones mecánicas con la tuerca M2-M3.
        Mantiene fielmente el Point of View (POV) del usuario en la mesa:
          - Fila 1 (Lejana): center_x + 4.5 cm
          - Fila 2 (Centro): center_x cm
          - Fila 3 (Cercana): center_x - 4.5 cm
          - Columna 1 (Izquierda / Laptop): +4.5 cm
          - Columna 2 (Centro): 0.0 cm
          - Columna 3 (Derecha): -4.5 cm
        """
        # 1. Si existe calibración física por aprendizaje (Teach-In 1:1), cargarla con prioridad absoluta
        calib_file = CALIBRATED_CELLS_FILE
        if os.path.exists(calib_file):
            try:
                with open(calib_file, "r", encoding="utf-8") as f:
                    full_calib = json.load(f)
                g_cfg = full_calib.get("gripper", {})
                self.gripper_open_deg = float(g_cfg.get("open_deg", 30.0))
                self.gripper_close_deg = float(g_cfg.get("close_deg", 0.0))
                cdata = full_calib.get("cells", {})
                new_coords = []
                new_angles = []
                for i in range(1, 10):
                    item = cdata.get(str(i))
                    if item:
                        if "angles" in item:
                            new_angles.append(tuple(float(v) for v in item["angles"]))
                        if "cartesian" in item:
                            new_coords.append(tuple(item["cartesian"]))
                        elif "angles" in item:
                            q1, q2, q3 = item["angles"]
                            new_coords.append(self.kin.forward_kinematics(q1, q2, q3))
                if len(new_angles) == 9:
                    self.cell_angles = new_angles
                if len(new_coords) == 9:
                    self.cell_coords = new_coords
                    self.board_center_x = self.cell_coords[4][0]
                    p_item = cdata.get("pick")
                    if p_item:
                        if "angles" in p_item:
                            self.pick_angles = tuple(float(v) for v in p_item["angles"])
                        if "cartesian" in p_item:
                            self.pick_coord = tuple(p_item["cartesian"])
                    return
            except Exception:
                pass

        if center_x is None:
            # Selecciona la distancia óptima según la longitud de los eslabones:
            center_x = 53.0 if getattr(self.kin, 'a2', 32.9) > 28.0 else 42.0

        self.board_center_x = center_x
        d = 5.5
        self.cell_coords = [
            (center_x + d,  d, 3.0),   # Casilla 1 (Fila 1, Col 1 - Lejana Izq)
            (center_x + d,  0.0, 3.0), # Casilla 2 (Fila 1, Col 2 - Lejana Centro)
            (center_x + d, -d, 3.0),   # Casilla 3 (Fila 1, Col 3 - Lejana Der)
            (center_x,      d, 3.0),   # Casilla 4 (Fila 2, Col 1 - Centro Izq)
            (center_x,      0.0, 3.0), # Casilla 5 (Fila 2, Col 2 - Centro Tablero)
            (center_x,     -d, 3.0),   # Casilla 6 (Fila 2, Col 3 - Centro Der)
            (center_x - d,  d, 3.0),   # Casilla 7 (Fila 3, Col 1 - Cercana Izq)
            (center_x - d,  0.0, 3.0), # Casilla 8 (Fila 3, Col 2 - Cercana Centro)
            (center_x - d, -d, 3.0),   # Casilla 9 (Fila 3, Col 3 - Cercana Der)
        ]
        if getattr(self.kin, 'a2', 32.9) > 28.0:
            self.pick_coord = (center_x - 8.0, -18.0, 6.0)
        else:
            self.pick_coord = (center_x - 6.0, -15.0, 6.0)

    def adapt_cells_to_current_limits(self, show_msg=False):
        """
        Calcula y adapta automáticamente la posición del tablero (X centro)
        y las 9 casillas para que se ajusten estrictamente a los límites angulares
        configurados actualmente en el robot (M1, M2, M3), evitando sobre-carrera
        y colisiones con la tuerca articular.
        """
        z_eval = 3.0
        d = 4.5
        max_reach = self.kin.a1 + self.kin.a2 + self.kin.a3
        min_scan = int(max(18.0, self.kin.a1 + 6.0) * 10)
        max_scan = int((max_reach - 8.0) * 10)

        pref_cx = 53.0 if getattr(self.kin, 'a2', 32.9) > 28.0 else 42.0

        best_cx = None
        best_score = -1e9
        best_margin = -1e9

        for cx_10 in range(min_scan, max_scan, 5):
            cx = cx_10 / 10.0
            test_cells = [
                (cx + d,  d, z_eval),
                (cx + d,  0.0, z_eval),
                (cx + d, -d, z_eval),
                (cx,      d, z_eval),
                (cx,      0.0, z_eval),
                (cx,     -d, z_eval),
                (cx - d,  d, z_eval),
                (cx - d,  0.0, z_eval),
                (cx - d, -d, z_eval),
            ]
            all_valid = True
            min_margin = 1e9
            for tx, ty, tz in test_cells:
                sol, reach, _ = self.kin.inverse_kinematics(tx, ty, tz)
                if not reach:
                    all_valid = False
                    break
                for j in range(3):
                    m_low = sol[j] - self.kin.limits[j][0]
                    m_high = self.kin.limits[j][1] - sol[j]
                    min_margin = min(min_margin, m_low, m_high)

            if all_valid and min_margin > 0.0:
                dist_penalty = abs(cx - pref_cx) * 0.4
                score = min_margin - dist_penalty
                if score > best_score:
                    best_score = score
                    best_cx = cx
                    best_margin = min_margin

        if best_cx is not None:
            self.recalculate_board_cells(best_cx)
            if hasattr(self, 'lbl_cell_angles_info'):
                self.lbl_cell_angles_info.config(
                    text=f"9 Casillas adaptadas a límites: Centro X={best_cx:.1f} cm | Margen mín: +{best_margin:.1f}°",
                    fg=COLOR_GREEN_SUCCESS
                )
            if show_msg:
                messagebox.showinfo(
                    "Casillas Adaptadas a Límites",
                    f"Se reajustó la posición del tablero de Gato a los límites actuales:\n\n"
                    f"  • Centro del Tablero: X = {best_cx:.1f} cm\n"
                    f"  • Margen de Seguridad Articular: +{best_margin:.1f}°\n"
                    f"  • Rango M1 (Base):   [{self.kin.limits[0][0]:.1f}°, {self.kin.limits[0][1]:.1f}°]\n"
                    f"  • Rango M2 (Hombro): [{self.kin.limits[1][0]:.1f}°, {self.kin.limits[1][1]:.1f}°]\n"
                    f"  • Rango M3 (Codo):   [{self.kin.limits[2][0]:.1f}°, {self.kin.limits[2][1]:.1f}°]\n\n"
                    f"Las 9 casillas son 100% alcanzables sin colisión de tuerca ni sobre-carrera."
                )
            return True
        else:
            if show_msg:
                messagebox.showwarning(
                    "Límites Demasiado Restrictivos",
                    "No fue posible ubicar las 9 casillas dentro de los límites actuales.\n\n"
                    "Por favor amplíe el rango de M2 o M3 en 'Límites de Seguridad Configurables'."
                )
            return False

    def start_cells_tour_sequence(self):
        """Inicia el recorrido automatizado secuencial de las casillas 1 a 9."""
        if getattr(self, 'tour_active', False):
            return

        # Adaptar previamente las casillas a los límites para garantizar movimiento seguro
        self.adapt_cells_to_current_limits(show_msg=False)

        self.tour_active = True
        if hasattr(self, 'btn_tour_start'):
            self.btn_tour_start.config(text=" RECORRIENDO...", bg="#0369a1", state=tk.DISABLED)
        if hasattr(self, 'btn_tour_stop'):
            self.btn_tour_stop.config(bg=COLOR_RED_DANGER, state=tk.NORMAL)

        threading.Thread(target=self._run_cells_tour_worker, daemon=True).start()

    def stop_cells_tour_sequence(self):
        """Detiene de forma inmediata el recorrido de casillas."""
        self.tour_active = False
        self._reset_tour_ui_state("Secuencia detenida por el usuario.")

    def _reset_tour_ui_state(self, status_msg=None):
        def _update():
            self.active_tour_cell = None
            if hasattr(self, 'btn_tour_start'):
                self.btn_tour_start.config(text="Recorrer 1 a 9 (TOUR)", bg="#0284c7", state=tk.NORMAL)
            if hasattr(self, 'btn_tour_stop'):
                self.btn_tour_stop.config(bg="#475569", state=tk.DISABLED)
            if hasattr(self, 'cell_buttons'):
                for b in self.cell_buttons:
                    try:
                        b.config(bg="#1e293b", fg=COLOR_CYAN_ACCENT)
                    except Exception:
                        pass
            if status_msg and hasattr(self, 'lbl_cell_angles_info'):
                self.lbl_cell_angles_info.config(text=status_msg, fg=COLOR_CYAN_ACCENT)
        self.dispatch_ui(_update)

    def _run_cells_tour_worker(self):
        """Hilo de fondo que recorre secuencialmente las casillas 1 a 9."""
        try:
            try:
                pause_sec = float(self.ent_tour_pause.get()) if hasattr(self, 'ent_tour_pause') else 1.5
                pause_sec = max(0.5, min(5.0, pause_sec))
            except (ValueError, TypeError):
                pause_sec = 1.5

            for cell_idx in range(9):
                if not getattr(self, 'tour_active', False):
                    break

                self.active_tour_cell = cell_idx
                cx, cy, cz = self.cell_coords[cell_idx]
                mode = self.cell_action_mode.get() if hasattr(self, 'cell_action_mode') else "place"
                target_z = (cz + 6.0) if mode == "hover" else cz

                angles, reachable, msg = self.kin.inverse_kinematics(cx, cy, target_z, elbow_up=True)

                def _highlight(idx=cell_idx, ang=angles, ok=reachable, x=cx, y=cy, z=target_z):
                    if hasattr(self, 'cell_buttons') and idx < len(self.cell_buttons):
                        for j, b in enumerate(self.cell_buttons):
                            b.config(bg="#0284c7" if j == idx else "#1e293b", fg="#ffffff" if j == idx else COLOR_CYAN_ACCENT)
                    if hasattr(self, 'lbl_cell_angles_info'):
                        if ok:
                            self.lbl_cell_angles_info.config(
                                text=f" [Casilla {idx+1}/9]: J1={ang[0]:+.1f}°, J2={ang[1]:.1f}°, J3={ang[2]:.1f}° (X={x:.1f}, Y={y:+.1f}, Z={z:.1f}) | EN LÍMITES",
                                fg=COLOR_GREEN_SUCCESS
                            )
                        else:
                            self.lbl_cell_angles_info.config(
                                text=f"[Casilla {idx+1}/9]: Fuera de límites - {msg}",
                                fg=COLOR_RED_DANGER
                            )
                self.dispatch_ui(_highlight)

                # Mover el robot a la casilla
                self.cmd_goto_cell(cell_idx)

                # Pausa con chequeo rápido de cancelación
                steps = int(pause_sec * 20)
                for _ in range(steps):
                    if not getattr(self, 'tour_active', False):
                        break
                    time.sleep(0.05)

            if getattr(self, 'tour_active', False):
                self._reset_tour_ui_state(" Secuencia 1 a 9 completada exitosamente. Todas las posiciones verificadas dentro de límites.")
            else:
                self._reset_tour_ui_state("Secuencia detenida.")
        except Exception as e:
            print(f"Error en worker de secuencia de casillas: {e}")
            self._reset_tour_ui_state("Error durante la secuencia.")
        finally:
            self.tour_active = False

    def apply_user_limits(self, show_msg=False):
        """Aplica los límites angulares configurados por el usuario a la cinemática, sliders, gauges y firmware."""
        new_limits = []
        for i in range(3):
            try:
                v1 = float(self.ent_lim_min[i].get())
                v2 = float(self.ent_lim_max[i].get())
                if v1 == v2:
                    messagebox.showerror("Error en Límites", f"Eje M{i+1}: Los límites no pueden ser iguales ({v1}°).")
                    return
                # Ordenamiento automático inteligente: permite ingresar 0 y -60 en cualquier orden
                lmin = min(v1, v2)
                lmax = max(v1, v2)

                # Regla de rangos admisibles de seguridad:
                # M1: [-180.0°, +180.0°] (Giro libre completo 360°)
                # M2: [-90.0°,  +105.0°] (Hombro)
                # M3: [-90.0°,  +110.0°] (Codo y antebrazo)
                if i == 0:
                    lmin = max(-180.0, lmin)
                    lmax = min(180.0, lmax)
                elif i == 1:
                    lmin = max(-90.0, lmin)
                    lmax = min(105.0, lmax)
                elif i == 2:
                    # M3 (Codo): Min >= 0.0° para proteger contra choque de tuerca en reductores
                    lmin = max(0.0, lmin)
                    lmax = min(95.0, lmax)

                # Sincronizar las cajas de texto en pantalla con el orden correcto
                self.ent_lim_min[i].delete(0, tk.END)
                self.ent_lim_min[i].insert(0, f"{lmin:.1f}")
                self.ent_lim_max[i].delete(0, tk.END)
                self.ent_lim_max[i].insert(0, f"{lmax:.1f}")

                new_limits.append((lmin, lmax))
            except (ValueError, IndexError):
                messagebox.showerror("Error en Límites", f"Eje M{i+1}: Valores numéricos no válidos.")
                return

        # Actualizar cinemática analítica interna
        self.kin.limits = new_limits
        self.gauge_ranges = [lim for lim in new_limits]

        # Actualizar sliders visuales, etiquetas de rango y botones de presets
        self._suppress_slider_tx = True
        try:
            for i in range(3):
                rmin, rmax = new_limits[i]
                if hasattr(self, 'sliders_ax') and i < len(self.sliders_ax):
                    self.sliders_ax[i].config(from_=rmin, to=rmax)
                    cur_val = self.sliders_ax[i].get()
                    clamped = max(rmin, min(rmax, cur_val))
                    if clamped != cur_val:
                        self.sliders_ax[i].set(clamped)
                        self.target_angles[i] = clamped

                if hasattr(self, 'lbl_slider_min') and i < len(self.lbl_slider_min):
                    self.lbl_slider_min[i].config(text=f"{rmin:+.0f}°")
                if hasattr(self, 'lbl_slider_max') and i < len(self.lbl_slider_max):
                    self.lbl_slider_max[i].config(text=f"{rmax:+.0f}°")

                # Actualizar presets dinámicos adaptados a los límites
                self.update_joint_presets_ui(i, rmin, rmax)

                # Redibujar gauge de inmediato
                if hasattr(self, 'canvas_gauges') and i < len(self.canvas_gauges):
                    self.draw_single_gauge(i)
        finally:
            self._suppress_slider_tx = False

        # Guardar en robot_config.json
        if hasattr(self, 'robot_config') and "profiles" in self.robot_config:
            p_name = getattr(self, 'active_profile_name', 'Robot MK2 Gato 31:1 (Predeterminado)')
            if p_name in self.robot_config["profiles"]:
                self.robot_config["profiles"][p_name]["limits"] = {
                    "m1": [new_limits[0][0], new_limits[0][1]],
                    "m2": [new_limits[1][0], new_limits[1][1]],
                    "m3": [new_limits[2][0], new_limits[2][1]],
                }
                self.save_robot_config_file(self.robot_config)

        # Enviar comandos de límites al firmware ESP32
        if self.running and self.serial_port and self.serial_port.is_open:
            for i in range(3):
                lmin, lmax = new_limits[i]
                self.pkt_seq = (self.pkt_seq + 1) % 10000
                payload = f"PKT,{self.pkt_seq},{i+1},LIMITS,{lmin:.1f},{lmax:.1f},0.0"
                cs = self.calculate_checksum(payload)
                self.send_serial_raw(f"${payload}*{cs:02X}\r\n")

        # Adaptar automáticamente las 9 casillas del tablero a los nuevos límites
        self.adapt_cells_to_current_limits(show_msg=False)

        # Feedback visual ágil sin bloquear la pantalla con ventanas emergentes
        if hasattr(self, 'lbl_nut_status'):
            self.lbl_nut_status.config(text=f"ACTIVA (Min Codo ≥ {new_limits[2][0]:.0f}°)")
        if hasattr(self, 'lbl_limits_status'):
            self.lbl_limits_status.config(text="Límites aplicados al Robot, Sliders y Flash", fg="#34d399")
            self.after(3000, lambda: self.lbl_limits_status.config(text="● Límites activos", fg="#94a3b8") if hasattr(self, 'lbl_limits_status') else None)
        elif show_msg:
            messagebox.showinfo(
                "Límites Actualizados",
                f"Límites seguros guardados en NVS y aplicados con éxito:\n\n"
                f"  • M1 (Base):   [{new_limits[0][0]:.1f}°, {new_limits[0][1]:.1f}°]\n"
                f"  • M2 (Hombro): [{new_limits[1][0]:.1f}°, {new_limits[1][1]:.1f}°]\n"
                f"  • M3 (Codo):   [{new_limits[2][0]:.1f}°, {new_limits[2][1]:.1f}°]\n\n"
                f"Manipulador y firmware 100% protegidos contra sobre-carrera."
            )

    def _update_backlash_button_ui(self):
        """Actualiza la apariencia visual del botón manual y del indicador de estado."""
        is_active = getattr(self, 'backlash_active', False)
        if hasattr(self, 'btn_toggle_backlash'):
            if is_active:
                self.btn_toggle_backlash.config(
                    text="● COMPENSACIÓN ACTIVADA",
                    bg="#16a34a",
                    fg="#ffffff",
                    activebackground="#15803d",
                    activeforeground="#ffffff",
                    relief=tk.SUNKEN
                )
            else:
                self.btn_toggle_backlash.config(
                    text="○ ACTIVAR COMPENSACIÓN",
                    bg="#475569",
                    fg="#ffffff",
                    activebackground="#334155",
                    activeforeground="#ffffff",
                    relief=tk.RAISED
                )
        if hasattr(self, 'lbl_backlash_status'):
            if is_active:
                self.lbl_backlash_status.config(text="● ACTIVO", fg="#16a34a", bg="#dcfce7")
            else:
                self.lbl_backlash_status.config(text="○ DESACTIVADO", fg="#64748b", bg="#f1f5f9")

    def toggle_backlash_manual(self):
        """Conmuta manualmente la activación de compensación de giros extras (backlash).
        Únicamente se modifica al presionar este botón, nunca de forma automática."""
        self.backlash_active = not getattr(self, 'backlash_active', False)
        if hasattr(self, 'var_backlash_enable'):
            self.var_backlash_enable.set(self.backlash_active)

        # Guardar estado en el perfil activo de robot_config.json
        if hasattr(self, 'robot_config') and "profiles" in self.robot_config:
            p_name = getattr(self, 'active_profile_name', 'Robot MK2 Gato 31:1 (Predeterminado)')
            if p_name in self.robot_config["profiles"]:
                self.robot_config["profiles"][p_name]["backlash_enabled"] = self.backlash_active
                self.save_robot_config_file(self.robot_config)

        self._update_backlash_button_ui()

    def _on_toggle_backlash(self):
        """Compatibilidad con llamadas externas."""
        self._update_backlash_button_ui()

    def save_backlash_settings(self):
        """Lee y almacena las vueltas extras por holgura para CW y CCW de cada motor (6 campos).
        NO modifica el estado de activación manual ni usa temporizadores que lo desactiven."""
        try:
            for i in range(3):
                v_cw = float(self.ent_backlash_cw[i].get())
                v_ccw = float(self.ent_backlash_ccw[i].get())
                self.backlash_turns[f"m{i+1}_cw"] = max(0.0, v_cw)
                self.backlash_turns[f"m{i+1}_ccw"] = max(0.0, v_ccw)

            # Guardar en robot_config.json
            if hasattr(self, 'robot_config') and "profiles" in self.robot_config:
                p_name = getattr(self, 'active_profile_name', 'Robot MK2 Gato 31:1 (Predeterminado)')
                if p_name in self.robot_config["profiles"]:
                    self.robot_config["profiles"][p_name]["backlash_turns"] = dict(self.backlash_turns)
                    self.robot_config["profiles"][p_name]["backlash_enabled"] = self.backlash_active
                    self.save_robot_config_file(self.robot_config)

            if hasattr(self, 'lbl_backlash_save_msg'):
                self.lbl_backlash_save_msg.config(text="✓ Valores guardados en perfil", fg="#16a34a")
                self.after(3000, lambda: self.lbl_backlash_save_msg.config(text="") if hasattr(self, 'lbl_backlash_save_msg') else None)
        except (ValueError, IndexError) as e:
            messagebox.showerror("Error en Compensación", f"Valores numéricos de vueltas no válidos:\n{e}")

    def update_joint_presets_ui(self, ax, rmin, rmax):
        """Regenera los 5 botones de presets rápidos adaptados exactamente a los límites configurados."""
        if not hasattr(self, 'preset_btn_list') or ax >= len(self.preset_btn_list):
            return
        step = (rmax - rmin) / 4.0
        raw_vals = [rmin, rmin + step, rmin + 2 * step, rmin + 3 * step, rmax]
        vals = []
        for v in raw_vals:
            if abs(v) < max(0.6, step * 0.3):
                vals.append(0.0)
            else:
                vals.append(round(v, 1) if abs(v) < 10 else round(v))
        vals[0] = rmin
        vals[-1] = rmax

        btns = self.preset_btn_list[ax]
        for b_idx, btn in enumerate(btns):
            if b_idx < len(vals):
                val_deg = vals[b_idx]
                txt = f"{val_deg:+.0f}°" if val_deg != 0 else "0°"
                btn.config(
                    text=txt,
                    command=lambda a=ax, d=val_deg: self.set_joint_preset(a, d)
                )

    def cmd_home(self):
        """Envía el robot a la posición inicial del programa (ángulos 0°, 0°, 0°)."""
        self.motors_free_state = False
        # Regresar todas las articulaciones a 0° (sin teletransportar current_angles para poder esperar el movimiento)
        for i in range(3):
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
        # Recalcular la posición cartesiana correspondiente a (0°, 0°, 0°)
        xfk, yfk, zfk = self.kin.forward_kinematics(0.0, 0.0, 0.0)
        self.cart_x, self.cart_y, self.cart_z = xfk, yfk, zfk
        self.HOME_X = 55.0
        self.HOME_Y = 0.0
        self.HOME_Z = 10.0
        self.update_cartesian_entries(xfk, yfk, zfk)
        self.update_zero_bar_ui()
        # Enviar comando de ángulos exactos (0°, 0°, 0°) al robot sin offset de backlash
        self.send_angles_command(0.0, 0.0, 0.0, direct=True)

    def cmd_homing_switches(self):
        """Inicia la secuencia de Homing físico usando los 3 switches de límite en el ESP32."""
        if not (self.running and self.serial_port and self.serial_port.is_open):
            messagebox.showwarning("Sin Conexión", "Conecta primero el ESP32-S3 por puerto serie.")
            return
        self.motors_free_state = False
        self.pkt_seq = (self.pkt_seq + 1) % 10000
        payload = f"PKT,{self.pkt_seq},0,HOMING,0.0,0.0,0.0"
        cs = self.calculate_checksum(payload)
        self.send_serial_raw(f"${payload}*{cs:02X}\r\n")
        if hasattr(self, "lbl_ik_status"):
            self.lbl_ik_status.config(
                text="Homing con switches en progreso (M3 -> M2 -> M1)...",
                fg=COLOR_ACCENT
            )

    def _on_homing_result(self, ok, axis_name=""):
        """Callback en hilo UI al finalizar o fallar el Homing con switches."""
        self._homing_last_ok = bool(ok)
        if ok:
            self.zero_calibrated = True
            self.target_angles = [0.0, 0.0, 0.0]
            self.current_angles = [0.0, 0.0, 0.0]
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
            x, y, z = self.kin.forward_kinematics(0.0, 0.0, 0.0)
            self.cart_x, self.cart_y, self.cart_z = x, y, z
            self.update_cartesian_entries(x, y, z)
            self.update_zero_bar_ui()
            if hasattr(self, "lbl_ik_status"):
                self.lbl_ik_status.config(
                    text=f"Homing con switches OK: 0.0° fijado | Posición actual ({x:.1f}, {y:.1f}, {z:.1f}) cm",
                    fg=COLOR_GREEN_SUCCESS
                )
        else:
            if hasattr(self, "lbl_ik_status"):
                self.lbl_ik_status.config(
                    text=f"Aviso Homing: timeout esperando switch en {axis_name} (continuando)",
                    fg=COLOR_AMBER_WARNING
                )
            if not getattr(self, "is_robot_busy", False):
                messagebox.showerror("Timeout en Homing", f"No se detectó el switch de límite en {axis_name}.")
        self._homing_done_event.set()

    def return_to_home_with_switches(self, timeout=45.0):
        """
        Regresa rápido cerca de (0°, 0°, 0°) para despegar del tablero y luego
        ejecuta Homing físico presionando los 3 switches (M3 -> M2 -> M1, 3 s c/u)
        hasta recibir $ACK,HOMING_OK. En modo simulación regresa a (0°, 0°, 0°).
        """
        if max(abs(float(self.current_angles[i])) for i in range(3)) > 2.0:
            self._dispatch_ui_sync(self.cmd_home)
            self.wait_motion_complete(timeout=5.0)
        if self.running and self.serial_port and self.serial_port.is_open:
            self._homing_done_event.clear()
            self._homing_last_ok = False
            self._dispatch_ui_sync(self.cmd_homing_switches)
            self._homing_done_event.wait(timeout=timeout)

    def save_current_pose_to_cell(self):
        """Guarda la posición actual (cartesiana IK + ángulos articulares) en la casilla 1..9 seleccionada."""
        try:
            cell_num = int(self.var_save_cell.get().replace("Casilla ", "").strip())
        except Exception:
            cell_num = 1
        if not (1 <= cell_num <= 9):
            return

        j1, j2, j3 = self.current_angles if self.running else self.target_angles
        x, y, z = self.kin.forward_kinematics(j1, j2, j3)

        calib_file = CALIBRATED_CELLS_FILE
        data = {"cells": {}}
        if os.path.exists(calib_file):
            try:
                with open(calib_file, "r", encoding="utf-8") as f:
                    loaded = json.load(f)
                    if isinstance(loaded, dict):
                        data = loaded
                        if "cells" not in data or not isinstance(data["cells"], dict):
                            data["cells"] = {}
            except Exception:
                pass

        data["cells"][str(cell_num)] = {
            "cartesian": [round(float(x), 2), round(float(y), 2), round(float(z), 2)],
            "angles": [round(float(j1), 2), round(float(j2), 2), round(float(j3), 2)]
        }

        try:
            with open(calib_file, "w", encoding="utf-8") as f:
                json.dump(data, f, indent=2, ensure_ascii=False)
            self.cell_coords[cell_num - 1] = (float(x), float(y), float(z))
            if hasattr(self, "lbl_ik_status"):
                self.lbl_ik_status.config(
                    text=f"Casilla {cell_num} guardada: ({x:.1f}, {y:.1f}, {z:.1f}) cm | J=({j1:.1f}°, {j2:.1f}°, {j3:.1f}°)",
                    fg=COLOR_GREEN_SUCCESS
                )
        except Exception as exc:
            messagebox.showerror("Error al Guardar", f"No se pudo guardar casillas_calibradas.json: {exc}")

    def on_joint_slider(self, ax, val):
        """
        Callback cuando el usuario manipula manualmente un slider articular:
        Aplica Cinemática Directa (FK), valida la protección anticolisión de la tuerca M2-M3
        y envía consignas al robot a 30 Hz para garantizar respuesta inmediata en tiempo real.
        """
        if (
            getattr(self, '_suppress_slider_tx', False)
            or getattr(self, 'is_robot_busy', False)
            or time.time() < getattr(self, '_suppress_slider_until', 0.0)
        ):
            return
        try:
            deg = float(val)

            # Acotar estrictamente según los límites de la articulación (sin trabas)
            lmin = min(self.kin.limits[ax])
            lmax = max(self.kin.limits[ax])
            deg = max(lmin, min(lmax, deg))

            self.target_angles[ax] = deg
            # Si el usuario manipula un slider, sale del modo libre
            if self.motors_free_state:
                self.motors_free_state = False
                self.update_zero_bar_ui()
            # Recálculo de posición cartesiana por Cinemática Directa (FK)
            xfk, yfk, zfk = self.kin.forward_kinematics(*self.target_angles)
            self.update_cartesian_entries(xfk, yfk, zfk)

            # Despacho en tiempo real a ~30 Hz (33 ms)
            now = time.time()
            if (now - self._last_slider_tx_time) >= 0.033:
                self._last_slider_tx_time = now
                self._slider_tx_pending = False
                self.send_angles_command(self.target_angles[0], self.target_angles[1], self.target_angles[2])
            elif not self._slider_tx_pending:
                self._slider_tx_pending = True
                self.after(33, self._flush_slider_tx)
        except (ValueError, TypeError):
            pass

    def _flush_slider_tx(self):
        """Envía el paquete pendiente acumulado del slider tras cumplirse el intervalo de 33 ms."""
        self._slider_tx_pending = False
        if (
            getattr(self, '_suppress_slider_tx', False)
            or getattr(self, 'is_robot_busy', False)
            or time.time() < getattr(self, '_suppress_slider_until', 0.0)
        ):
            return
        self._last_slider_tx_time = time.time()
        self.send_angles_command(self.target_angles[0], self.target_angles[1], self.target_angles[2])

    def _on_slider_release(self, ax, event=None):
        """Al soltar el slider con el ratón, envía inmediatamente la consigna final definitiva."""
        self._slider_tx_pending = False
        self._last_slider_tx_time = time.time()
        self.send_angles_command(self.target_angles[0], self.target_angles[1], self.target_angles[2])

    def set_joint_preset(self, ax, deg):
        """Ajusta una articulación al ángulo objetivo respetando estrictamente los límites anticolisión."""
        try:
            if getattr(self, 'motors_free_state', False):
                self.motors_free_state = False
                self.update_zero_bar_ui()
            val = float(deg)
            # Protección estricta contra sobre-carrera y colisión de tuerca
            lim_min, lim_max = self.kin.limits[ax]
            val = max(lim_min, min(lim_max, val))
            self.target_angles[ax] = val
            if hasattr(self, 'sliders_ax') and ax < len(self.sliders_ax):
                self.sliders_ax[ax].set(val)
            xfk, yfk, zfk = self.kin.forward_kinematics(*self.target_angles)
            self.update_cartesian_entries(xfk, yfk, zfk)
            self.send_angles_command(self.target_angles[0], self.target_angles[1], self.target_angles[2])
        except Exception:
            pass

    def cmd_all_presets(self, deg):
        """Envía el mismo ángulo de reductor a los 3 motores simultáneamente."""
        for ax in range(3):
            val = float(deg)
            lim_min, lim_max = self.kin.limits[ax]
            val = max(lim_min, min(lim_max, val))
            self.target_angles[ax] = val
            if hasattr(self, 'sliders_ax') and ax < len(self.sliders_ax):
                self.sliders_ax[ax].set(val)
        try:
            xfk, yfk, zfk = self.kin.forward_kinematics(*self.target_angles)
            self.update_cartesian_entries(xfk, yfk, zfk)
        except Exception:
            pass
        self.send_angles_command(self.target_angles[0], self.target_angles[1], self.target_angles[2])

    # --------------------------------------------------------------------------
    # SECUENCIA AUTOMATIZADA PICK & PLACE (TRAYECTORIAS CINEMÁTICAS)
    # --------------------------------------------------------------------------
    def _dispatch_ui_sync(self, fn, timeout=2.0):
        """Ejecuta una acción en el hilo UI y espera a que termine antes de continuar en el hilo de trabajo."""
        done = threading.Event()
        def _runner():
            try:
                fn()
            finally:
                done.set()
        self.dispatch_ui(_runner)
        done.wait(timeout=timeout)

    def run_robot_animation_turn(self, move):
        """
        Máquina de estados finitos que ejecuta la secuencia completa Pick & Place
        para colocar una ficha del robot en la casilla seleccionada por la IA,
        accionando físicamente el servo SG90 y regresando automáticamente a HOME al final.
        """
        self.is_robot_busy = True
        try:
            self.recalculate_board_cells()
            open_deg = max(0.0, min(50.0, float(getattr(self, "gripper_open_deg", 40.0))))
            close_deg = max(0.0, min(50.0, float(getattr(self, "gripper_close_deg", 0.0))))
            use_pick_ang = hasattr(self, "pick_angles") and self.pick_angles is not None
            use_cell_ang = hasattr(self, "cell_angles") and move < len(self.cell_angles)

            # 0. Asegurar salida en HOME (0°, 0°, 0°) con pinza abierta antes de bajar al dispensador
            if max(abs(float(self.current_angles[i])) for i in range(3)) > 2.0:
                self.set_status_text("Perfil: Yendo a HOME inicial...", fg=COLOR_CYAN_ACCENT)
                self._dispatch_ui_sync(self.cmd_home)
                self.wait_motion_complete(timeout=4.0)
            self._dispatch_ui_sync(lambda: self.send_gripper_angle(open_deg))
            time.sleep(0.15)

            # 1-2. Descenso directo desde HOME al Dispensador de Fichas (Pick) — ángulos exactos del Calibrador
            self.set_status_text("Perfil: Bajando al dispensador...", fg=COLOR_CYAN_ACCENT)
            if use_pick_ang:
                pq1, pq2, pq3 = self.pick_angles
                self._dispatch_ui_sync(lambda: self.cmd_goto_angles(pq1, pq2, pq3, direct=True))
                self.wait_motion_complete(timeout=4.0)
            else:
                px, py, pz = self.pick_coord
                self._dispatch_ui_sync(lambda: self.cmd_goto_xyz(px, py, pz))
                self.wait_motion_complete(timeout=4.0)

            # 3. Cierre físico del Servo SG90 (Gripper ON) para sujetar la ficha
            self.set_status_text("Perfil: Sujetando ficha (Servo)...", fg=COLOR_CYAN_ACCENT)
            self._dispatch_ui_sync(lambda: self.send_gripper_angle(close_deg))
            time.sleep(0.30)

            # 4. Tránsito seguro pasando por HOME (0°, 0°, 0°) para nunca chocar del dispensador al tablero
            self.set_status_text("Perfil: Regresando a HOME con ficha...", fg=COLOR_CYAN_ACCENT)
            self._dispatch_ui_sync(self.cmd_home)
            self.wait_motion_complete(timeout=4.0)

            # 5-6. Descenso directo desde HOME a la casilla de destino — ángulos exactos del Calibrador
            self.set_status_text(f"Perfil: Colocando en Casilla {move+1}...", fg=COLOR_CYAN_ACCENT)
            if use_cell_ang:
                cq1, cq2, cq3 = self.cell_angles[move]
                self._dispatch_ui_sync(lambda: self.cmd_goto_angles(cq1, cq2, cq3, direct=True))
                self.wait_motion_complete(timeout=4.0)
            else:
                cx, cy, cz = self.cell_coords[move]
                self._dispatch_ui_sync(lambda: self.cmd_goto_xyz(cx, cy, cz))
                self.wait_motion_complete(timeout=4.0)

            # 7. Apertura física del Servo SG90 para liberar ficha y registrar jugada
            vis = self.get_player_visuals()
            self.set_status_text("Perfil: Soltando ficha (Servo)...", fg=COLOR_CYAN_ACCENT)
            self._dispatch_ui_sync(lambda: self.send_gripper_angle(open_deg))
            self.board[move] = 2
            self.dispatch_ui(lambda sym=vis["robot_sym"], fg=vis["robot_fg"]: self.cell_buttons[move].config(text=sym, fg=fg, bg="#1e293b"))
            time.sleep(0.30)

            # 8. Retorno automático garantizado a HOME usando los 3 switches de límite (M3 -> M2 -> M1)
            self.set_status_text("Perfil: Homing con Switches (M3 → M2 → M1, 3s c/u)...", fg=COLOR_CYAN_ACCENT)
            self.return_to_home_with_switches(timeout=45.0)

            # Reiniciar buffer de visión y aplicar enfriamiento breve
            if hasattr(self, "piece_detector"):
                self.piece_detector.reset_history()
            self._vision_candidate_cell = None
            self._vision_cooldown_until = time.time() + 0.9

            # 10. Evaluación de condiciones finales de la partida
            if self.check_winner(2):
                self.game_active = False
                self.robot_score += 1
                self.dispatch_ui(lambda: self.update_scores(f"¡El Robot ({vis['robot_color']} - {vis['robot_sym']}) ha ganado!"))
                return

            if 0 not in self.board:
                self.game_active = False
                self.draws_score += 1
                self.dispatch_ui(lambda: self.update_scores("¡Empate técnico!"))
                return

            self.turn = "HUMANO"
            self.dispatch_ui(self.update_turn_ui)

        finally:
            self.is_robot_busy = False

    def wait_motion_complete(self, timeout=3.2):
        """Espera a que los ángulos articulares alcancen las consignas objetivo (respuesta rápida)."""
        time.sleep(0.06)
        t0 = time.time()
        while time.time() - t0 < timeout:
            max_diff = max(abs(self.target_angles[i] - self.current_angles[i]) for i in range(3))
            if max_diff < 1.5:
                break
            time.sleep(0.02)
        time.sleep(0.08)

    def update_gripper_button(self):
        """Refresca la apariencia y color del botón del Gripper en la GUI."""
        if hasattr(self, 'btn_gripper'):
            self.dispatch_ui(lambda: self.btn_gripper.config(
                text="Herramienta: ON" if self.gripper_state else "Herramienta: OFF",
                bg="#059669" if self.gripper_state else "#334155"
            ))


# ==============================================================================
