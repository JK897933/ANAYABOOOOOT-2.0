"""Módulo de simulación 3D interactiva y velocímetros/gauges analógicos."""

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

class RobotSim3DMixin:
# ╔════════════════════════════════════════════════════════════════════════════╗
# ║ TEMA 8: SIMULACIÓN GRÁFICA 3D INTERACTIVA Y CÁMARA ORBITAL                 ║
# ╚════════════════════════════════════════════════════════════════════════════╝
# ==============================================================================

    def project_3d(self, x, y, z, cx, cy, scale):
        """
        Proyección 3D interactiva en perspectiva/isométrica con cámara orbital:
          - Eje X: Eje frontal hacia el tablero de juego (+X hacia el frente).
          - Eje Y: Eje lateral (+Y izquierda, -Y derecha / dispensador).
          - Eje Z: Eje vertical (+Z hacia arriba).

        Transformaciones aplicadas:
          1. Rotación de azimut (yaw) sobre el eje Z.
          2. Inclinación de elevación (pitch) sobre el plano visual.
          3. Escalamiento y traslación al origen de pantalla (cx, cy).
        """
        xr = x * math.cos(self.cam_yaw) - y * math.sin(self.cam_yaw)
        yr = x * math.sin(self.cam_yaw) + y * math.cos(self.cam_yaw)

        sin_p = math.sin(self.cam_pitch)
        cos_p = math.cos(self.cam_pitch)

        u = cx + xr * scale
        v = cy - (yr * sin_p + z * cos_p) * scale
        return u, v

    # Presets de cámara rápida
    def view_user_pov(self):
        """Ajusta la cámara 3D para coincidir exactamente con la perspectiva del usuario frente a la mesa."""
        self.cam_yaw = math.radians(-70.0)
        self.cam_pitch = math.radians(22.0)
        self.cam_zoom = 1.05

    def view_isometric(self):
        """Ajusta la cámara a la perspectiva isométrica estándar (40°, 24°)."""
        self.cam_yaw = math.radians(40.0)
        self.cam_pitch = math.radians(24.0)
        self.cam_zoom = 1.0

    def view_top(self):
        """Ajusta la cámara a la vista de planta superior (0°, 82°)."""
        self.cam_yaw = math.radians(0.0)
        self.cam_pitch = math.radians(82.0)
        self.cam_zoom = 1.0

    def view_side(self):
        """Ajusta la cámara a la vista de perfil lateral (90°, 12°)."""
        self.cam_yaw = math.radians(90.0)
        self.cam_pitch = math.radians(12.0)
        self.cam_zoom = 1.0

    # Eventos de ratón para manipulación orbital 3D
    def on_sim_mouse_down(self, event):
        self.cam_last_x = event.x
        self.cam_last_y = event.y

    def on_sim_mouse_drag(self, event):
        dx = event.x - self.cam_last_x
        dy = event.y - self.cam_last_y
        self.cam_last_x = event.x
        self.cam_last_y = event.y

        self.cam_yaw += dx * 0.009
        self.cam_pitch -= dy * 0.009
        self.cam_pitch = max(math.radians(6.0), min(math.radians(85.0), self.cam_pitch))

    def on_sim_mouse_wheel(self, event):
        if event.delta > 0:
            self.cam_zoom = min(2.5, self.cam_zoom * 1.1)
        else:
            self.cam_zoom = max(0.4, self.cam_zoom / 1.1)

    def draw_simulation(self):
        """
        Dibuja la escena completa 3D sobre el Canvas de Tkinter:
          1. Cuadrícula del suelo (Z = 0) y sistema de coordenadas cartesiano.
          2. Dispensadores cilíndricos de fichas (O a la izquierda, X a la derecha).
          3. Tablero elevado 3x3 y fichas volumétricas colocadas.
          4. Robot antropomórfico MK2 con eslabones proporcionales y articulaciones.
          5. Indicadores HUD con coordenadas del efector y mini radar 2D de planta.
        """
        cv = self.canvas_sim
        cv.delete("all")
        w = cv.winfo_width()
        h = cv.winfo_height()
        if w < 60 or h < 60:
            return

        cx = w * 0.35
        cy = h * 0.72
        scale = min(w / 96.0, (h - 40) / 72.0) * self.cam_zoom

        q1_deg = self.current_angles[0]
        q2_deg = self.current_angles[1]
        q3_deg = self.current_angles[2]

        q1 = math.radians(q1_deg)
        q2 = math.radians(q2_deg)
        q3 = math.radians(q3_deg)

        # ----------------------------------------------------------------------
        # 1. CUADRÍCULA DEL SUELO (Z = 0) Y EJES COORDENADOS
        # ----------------------------------------------------------------------
        for gx in range(-15, 75, 10):
            u1, v1 = self.project_3d(gx, -30, 0.0, cx, cy, scale)
            u2, v2 = self.project_3d(gx,  30, 0.0, cx, cy, scale)
            cv.create_line(u1, v1, u2, v2, fill="#e2e8f0", width=1)
        for gy in range(-30, 35, 10):
            u1, v1 = self.project_3d(-15, gy, 0.0, cx, cy, scale)
            u2, v2 = self.project_3d( 70, gy, 0.0, cx, cy, scale)
            cv.create_line(u1, v1, u2, v2, fill="#e2e8f0", width=1)

        # Ejes coordenados principales (Origen X=Rojo, Y=Verde, Z=Cian)
        u0, v0 = self.project_3d(0, 0, 0, cx, cy, scale)
        ux, vx = self.project_3d(7, 0, 0, cx, cy, scale)
        uy, vy = self.project_3d(0, 7, 0, cx, cy, scale)
        uz, vz = self.project_3d(0, 0, 7, cx, cy, scale)
        cv.create_line(u0, v0, ux, vx, fill=COLOR_RED_DANGER, width=2, arrow=tk.LAST)
        cv.create_line(u0, v0, uy, vy, fill=COLOR_GREEN_SUCCESS, width=2, arrow=tk.LAST)
        cv.create_line(u0, v0, uz, vz, fill=COLOR_CYAN_ACCENT, width=2, arrow=tk.LAST)
        cv.create_text(ux + 6, vx, text="X", fill=COLOR_RED_DANGER, font=("Segoe UI", 6, "bold"))
        cv.create_text(uy + 6, vy, text="Y", fill=COLOR_GREEN_SUCCESS, font=("Segoe UI", 6, "bold"))
        cv.create_text(uz, vz - 6, text="Z", fill=COLOR_CYAN_ACCENT, font=("Segoe UI", 6, "bold"))

        # ----------------------------------------------------------------------
        # 2. DISPENSADORES DE FICHAS 3D (Cilindros 'O' y 'X')
        # ----------------------------------------------------------------------
        r_disp = 2.4
        dz_disp = 6.0

        # Dispensador Izquierdo: 'O' (Robot / Fichas Azules / Y = -14 cm)
        dx_o, dy_o = 18.0, -14.0
        poly_o_bot, poly_o_top = [], []
        for i in range(12):
            th = 2.0 * math.pi * i / 12
            bx = dx_o + r_disp * math.cos(th)
            by = dy_o + r_disp * math.sin(th)
            u_b, v_b = self.project_3d(bx, by, 0.0, cx, cy, scale)
            u_t, v_t = self.project_3d(bx, by, dz_disp, cx, cy, scale)
            poly_o_bot.extend([u_b, v_b])
            poly_o_top.extend([u_t, v_t])
        cv.create_polygon(poly_o_bot, fill="#e0f2fe", outline="#0284c7")
        cv.create_polygon(poly_o_top, fill="#bae6fd", outline="#0284c7", width=1.5)
        ud_o, vd_o = self.project_3d(dx_o, dy_o, dz_disp, cx, cy, scale)
        cv.create_text(ud_o, vd_o - 8, text="DISP. 'O'", fill="#0369a1", font=("Segoe UI", 6, "bold"))

        # Dispensador Derecho: 'X' (Humano / Fichas Rojas / Y = +14 cm)
        dx_x, dy_x = 18.0, 14.0
        poly_x_bot, poly_x_top = [], []
        for i in range(12):
            th = 2.0 * math.pi * i / 12
            bx = dx_x + r_disp * math.cos(th)
            by = dy_x + r_disp * math.sin(th)
            u_b, v_b = self.project_3d(bx, by, 0.0, cx, cy, scale)
            u_t, v_t = self.project_3d(bx, by, dz_disp, cx, cy, scale)
            poly_x_bot.extend([u_b, v_b])
            poly_x_top.extend([u_t, v_t])
        cv.create_polygon(poly_x_bot, fill="#fee2e2", outline="#dc2626")
        cv.create_polygon(poly_x_top, fill="#fecaca", outline="#dc2626", width=1.5)
        ud_x, vd_x = self.project_3d(dx_x, dy_x, dz_disp, cx, cy, scale)
        cv.create_text(ud_x, vd_x - 8, text="DISP. 'X'", fill="#b91c1c", font=("Segoe UI", 6, "bold"))

        # ----------------------------------------------------------------------
        # 3. TABLERO DE GATO 3X3 ELEVADO Y FICHAS TRIDIMENSIONALES
        # ----------------------------------------------------------------------
        all_x = [c[0] for c in self.cell_coords]
        all_y = [c[1] for c in self.cell_coords]
        b_x1, b_x2 = min(all_x) - 2.5, max(all_x) + 2.5
        b_y1, b_y2 = min(all_y) - 2.5, max(all_y) + 2.5
        p_board_top = []
        for px, py in [(b_x1, b_y1), (b_x2, b_y1), (b_x2, b_y2), (b_x1, b_y2)]:
            u, v = self.project_3d(px, py, 0.8, cx, cy, scale)
            p_board_top.extend([u, v])
        cv.create_polygon(p_board_top, fill="#f8fafc", outline="#cbd5e1", width=2)

        # 9 Casillas del tablero con representación de fichas
        for idx, (cx_c, cy_c, cz_c) in enumerate(self.cell_coords):
            s_c = 1.9
            p_c = []
            for dxi, dyi in [(-s_c, -s_c), (s_c, -s_c), (s_c, s_c), (-s_c, s_c)]:
                u, v = self.project_3d(cx_c + dxi, cy_c + dyi, 0.9, cx, cy, scale)
                p_c.extend([u, v])

            # Resaltado especial durante la secuencia de verificación 1 a 9
            is_active_tour = (getattr(self, 'active_tour_cell', None) == idx)
            fill_c = "#dbeafe" if is_active_tour else "#ffffff"
            outline_c = "#1e40af" if is_active_tour else "#cbd5e1"
            width_c = 2.5 if is_active_tour else 1
            cv.create_polygon(p_c, fill=fill_c, outline=outline_c, width=width_c)

            val = self.board[idx]
            cu, cv_pos = self.project_3d(cx_c, cy_c, 1.0, cx, cy, scale)
            if is_active_tour:
                # Indicador flotante 3D sobre la casilla en verificación
                cu_t, cv_t = self.project_3d(cx_c, cy_c, 3.8, cx, cy, scale)
                cv.create_text(cu_t, cv_t, text=f"CASILLA {idx+1}", fill=COLOR_CYAN_ACCENT, font=("Segoe UI", 8, "bold"))
            if val == 0:
                cv.create_text(cu, cv_pos, text=f"{idx+1}", fill="#0f172a", font=("Segoe UI", 7, "bold"))
            elif val == 1:
                # Ficha Humana 'X' (Cilindro Rojo)
                p_puck = []
                for pt in range(10):
                    th = 2.0 * math.pi * pt / 10
                    u_p, v_p = self.project_3d(cx_c + 1.4 * math.cos(th), cy_c + 1.4 * math.sin(th), 2.2, cx, cy, scale)
                    p_puck.extend([u_p, v_p])
                cv.create_polygon(p_puck, fill="#dc2626", outline=COLOR_RED_DANGER, width=1.5)
                cu_top, cv_top = self.project_3d(cx_c, cy_c, 2.3, cx, cy, scale)
                cv.create_text(cu_top, cv_top, text="X", fill="#ffffff", font=("Segoe UI", 9, "bold"))
            elif val == 2:
                # Ficha Robot 'O' (Cilindro Verde)
                p_puck = []
                for pt in range(10):
                    th = 2.0 * math.pi * pt / 10
                    u_p, v_p = self.project_3d(cx_c + 1.4 * math.cos(th), cy_c + 1.4 * math.sin(th), 2.2, cx, cy, scale)
                    p_puck.extend([u_p, v_p])
                cv.create_polygon(p_puck, fill="#15803d", outline=COLOR_GREEN_SUCCESS, width=1.5)
                cu_top, cv_top = self.project_3d(cx_c, cy_c, 2.3, cx, cy, scale)
                cv.create_text(cu_top, cv_top, text="O", fill="#ffffff", font=("Segoe UI", 9, "bold"))

        # ----------------------------------------------------------------------
        # 4. ROBOT ANTROPOMÓRFICO MK2 DE 3 GDL (CINEMÁTICA Y VOLUMEN)
        # ----------------------------------------------------------------------
        # Base plato giratorio (turntable) que rota con q1
        r_base = 7.0
        poly_base_bot = []
        poly_base_top = []
        for i in range(16):
            th = 2.0 * math.pi * i / 16
            bx = r_base * math.cos(th)
            by = r_base * math.sin(th)
            u_b, v_b = self.project_3d(bx, by, 0.0, cx, cy, scale)
            u_t, v_t = self.project_3d(bx, by, 2.0, cx, cy, scale)
            poly_base_bot.extend([u_b, v_b])
            poly_base_top.extend([u_t, v_t])
        cv.create_polygon(poly_base_bot, fill="#cbd5e1", outline="#94a3b8")
        cv.create_polygon(poly_base_top, fill="#e2e8f0", outline="#1e40af", width=1.5)

        # Indicador vectorial de la rotación de la base (dirección q1)
        ptr_x = 5.6 * math.cos(q1)
        ptr_y = 5.6 * math.sin(q1)
        u_p0, v_p0 = self.project_3d(0, 0, 2.0, cx, cy, scale)
        u_p1, v_p1 = self.project_3d(ptr_x, ptr_y, 2.0, cx, cy, scale)
        cv.create_line(u_p0, v_p0, u_p1, v_p1, fill=COLOR_CYAN_ACCENT, width=3, arrow=tk.LAST)

        # Columna vertical de la base (d1 = 18.0 cm)
        u_col_b, v_col_b = self.project_3d(0, 0, 2.0, cx, cy, scale)
        u_col_t, v_col_t = self.project_3d(0, 0, self.kin.d1, cx, cy, scale)
        cv.create_line(u_col_b, v_col_b, u_col_t, v_col_t, fill="#94a3b8", width=14, capstyle=tk.ROUND)
        cv.create_line(u_col_b, v_col_b, u_col_t, v_col_t, fill="#0284c7", width=10, capstyle=tk.ROUND)

        # Cálculo de las posiciones espaciales de cada articulación
        p0 = (0.0, 0.0, self.kin.d1)
        p1 = (self.kin.a1 * math.cos(q1), self.kin.a1 * math.sin(q1), self.kin.d1)
        r_elbow = self.kin.a1 + self.kin.a2 * math.cos(q2)
        p2 = (r_elbow * math.cos(q1), r_elbow * math.sin(q1), self.kin.d1 + self.kin.a2 * math.sin(q2))
        r_ee = r_elbow + self.kin.a3 * math.cos(q3)
        p3 = (r_ee * math.cos(q1), r_ee * math.sin(q1), p2[2] - self.kin.a3 * math.sin(q3))

        u0_j, v0_j = self.project_3d(*p0, cx, cy, scale)
        u1_j, v1_j = self.project_3d(*p1, cx, cy, scale)
        u2_j, v2_j = self.project_3d(*p2, cx, cy, scale)
        u3_j, v3_j = self.project_3d(*p3, cx, cy, scale)

        # Eslabón 1: Offset horizontal de la base (a1 = 11cm, gira con q1)
        cv.create_line(u0_j, v0_j, u1_j, v1_j, fill="#0369a1", width=9, capstyle=tk.ROUND)
        cv.create_line(u0_j, v0_j, u1_j, v1_j, fill=COLOR_CYAN_ACCENT, width=5, capstyle=tk.ROUND)
        cv.create_oval(u0_j - 5, v0_j - 5, u0_j + 5, v0_j + 5, fill=COLOR_CYAN_ACCENT, outline="#ffffff", width=1)

        # Varilla paralela de tracción/empuje (Mecanismo Paralelogramo 4 Barras MK2)
        rod_h = 4.2  # Altura de los balancines/cuernos articulares
        p_crank_base = (
            (self.kin.a1 - rod_h * math.sin(q3)) * math.cos(q1),
            (self.kin.a1 - rod_h * math.sin(q3)) * math.sin(q1),
            self.kin.d1 + rod_h * math.cos(q3)
        )
        p_crank_elbow = (
            (r_elbow - rod_h * math.sin(q3)) * math.cos(q1),
            (r_elbow - rod_h * math.sin(q3)) * math.sin(q1),
            p2[2] + rod_h * math.cos(q3)
        )
        ur_b, vr_b = self.project_3d(*p_crank_base, cx, cy, scale)
        ur_e, vr_e = self.project_3d(*p_crank_elbow, cx, cy, scale)
        # Balancines de accionamiento M3 (base y codo)
        cv.create_line(u1_j, v1_j, ur_b, vr_b, fill="#334155", width=4, capstyle=tk.ROUND)
        cv.create_line(u2_j, v2_j, ur_e, vr_e, fill="#334155", width=4, capstyle=tk.ROUND)
        # Varilla negra paralela (guarda sincronía de antebrazo)
        cv.create_line(ur_b, vr_b, ur_e, vr_e, fill="#0f172a", width=3, capstyle=tk.ROUND)

        # Eslabón 2: Brazo Superior (a2 = 32.922 cm)
        cv.create_line(u1_j, v1_j, u2_j, v2_j, fill="#065f46", width=10, capstyle=tk.ROUND)
        cv.create_line(u1_j, v1_j, u2_j, v2_j, fill=COLOR_GREEN_SUCCESS, width=6, capstyle=tk.ROUND)
        cv.create_oval(u1_j - 6, v1_j - 6, u1_j + 6, v1_j + 6, fill="#ffffff", outline=COLOR_GREEN_SUCCESS, width=2)

        # Eslabón 3: Antebrazo con orientación desacoplada (a3 = 32.934 cm)
        cv.create_line(u2_j, v2_j, u3_j, v3_j, fill="#9a3412", width=9, capstyle=tk.ROUND)
        cv.create_line(u2_j, v2_j, u3_j, v3_j, fill=COLOR_AMBER_WARNING, width=5, capstyle=tk.ROUND)
        cv.create_oval(u2_j - 5, v2_j - 5, u2_j + 5, v2_j + 5, fill="#ffffff", outline=COLOR_AMBER_WARNING, width=2)

        # Marcador visual de la Tuerca Articular M2-M3 (Protección Anticolisión)
        is_col, is_warn, _ = self.kin.check_m2_m3_collision(q2_deg, q3_deg)
        if is_col:
            cv.create_oval(u2_j - 10, v2_j - 10, u2_j + 10, v2_j + 10, fill="", outline=COLOR_RED_DANGER, width=3)
            cv.create_oval(u2_j - 6, v2_j - 6, u2_j + 6, v2_j + 6, fill=COLOR_RED_DANGER, outline="#ffffff", width=1.5)
            cv.create_text(u2_j, v2_j - 16, text="[COLISIÓN TUERCA]", fill=COLOR_RED_DANGER, font=("Segoe UI", 7, "bold"))
        elif is_warn:
            cv.create_oval(u2_j - 9, v2_j - 9, u2_j + 9, v2_j + 9, fill="", outline=COLOR_AMBER_WARNING, width=2)
            cv.create_oval(u2_j - 5, v2_j - 5, u2_j + 5, v2_j + 5, fill=COLOR_AMBER_WARNING, outline="#ffffff", width=1.5)
            cv.create_text(u2_j, v2_j - 16, text="[TUERCA PRÓXIMA]", fill=COLOR_AMBER_WARNING, font=("Segoe UI", 7, "bold"))
        else:
            cv.create_oval(u2_j - 4, v2_j - 4, u2_j + 4, v2_j + 4, fill="#475569", outline="#94a3b8", width=1.5)

        # Efector Final y Dedos del Gripper
        cv.create_oval(u3_j - 4, v3_j - 4, u3_j + 4, v3_j + 4, fill="#ffffff", outline=COLOR_BG_MAIN, width=1)
        g_len = 10
        g_spread = 8 if not self.gripper_state else 4
        cv.create_line(u3_j, v3_j, u3_j + g_len, v3_j - g_spread, fill="#94a3b8", width=2.5)
        cv.create_line(u3_j, v3_j, u3_j + g_len, v3_j + g_spread, fill="#94a3b8", width=2.5)

        # Si el Gripper está cerrado transportando una ficha:
        if self.gripper_state:
            cv.create_oval(u3_j + 5 - 5, v3_j - 5, u3_j + 5 + 5, v3_j + 5, fill=COLOR_GREEN_SUCCESS, outline="#ffffff", width=1.5)
            cv.create_text(u3_j + 5, v3_j, text="O", fill="#ffffff", font=("Segoe UI", 6, "bold"))

        # ----------------------------------------------------------------------
        # 5. OVERLAYS Y HUD INFORMATIVO EN PANTALLA
        # ----------------------------------------------------------------------
        cv.create_text(
            12, 14,
            text=f"ROBOT MK2 3D | CÁMARA ({math.degrees(self.cam_yaw):.0f}°, {math.degrees(self.cam_pitch):.0f}°) | ARRASTRA EL RATÓN PARA ROTAR",
            fill="#0f172a", font=("Segoe UI", 8, "bold"), anchor=tk.W
        )

        # Banner de estado anticolisión en tiempo real
        if is_col:
            cv.create_rectangle(12, 28, 410, 48, fill="#7f1d1d", outline=COLOR_RED_DANGER, width=1)
            cv.create_text(16, 38, text=f"[ANTICOLISIÓN]: Codo frenado para evitar choque de tuerca ({q3_deg:+.1f}°)",
                           fill="#ffffff", font=("Segoe UI", 7, "bold"), anchor=tk.W)
        elif is_warn:
            cv.create_rectangle(12, 28, 410, 48, fill="#78350f", outline=COLOR_AMBER_WARNING, width=1)
            cv.create_text(16, 38, text=f"[ADVERTENCIA]: Tuerca a {q3_deg - self.kin.limits[2][0]:.1f}° del choque con M2 ({q3_deg:+.1f}°)",
                           fill="#fef08a", font=("Segoe UI", 7, "bold"), anchor=tk.W)

        # Banner de estado de la secuencia de recorrido 1 a 9
        if getattr(self, 'tour_active', False) and getattr(self, 'active_tour_cell', None) is not None:
            c_curr = self.active_tour_cell + 1
            cv.create_rectangle(12, 52, 430, 72, fill="#0c4a6e", outline=COLOR_CYAN_ACCENT, width=1)
            cv.create_text(16, 62, text=f"Secuencia en curso: Mostrando Casilla {c_curr} de 9 (Posición adaptada a límites)",
                           fill="#ffffff", font=("Segoe UI", 7, "bold"), anchor=tk.W)
        if getattr(self, 'coord_mode_relative', True):
            rx = p3[0] - self.HOME_X
            ry = p3[1] - self.HOME_Y
            rz = p3[2] - self.HOME_Z
            hud_coord_txt = f"Efector [Rel 0,0,0]: X={rx:+.1f} cm | Y={ry:+.1f} cm | Z={rz:+.1f} cm (Mesa Z=-39.1)  •  q1={q1_deg:+.1f}° q2={q2_deg:+.1f}° q3={q3_deg:+.1f}°"
        else:
            hud_coord_txt = f"Efector [Abs Base]: X={p3[0]:.1f} cm | Y={p3[1]:.1f} cm | Z={p3[2]:.1f} cm  •  q1={q1_deg:+.1f}° q2={q2_deg:+.1f}° q3={q3_deg:+.1f}°"
        cv.create_text(
            12, h - 14,
            text=hud_coord_txt,
            fill="#0f172a", font=("Consolas", 8, "bold"), anchor=tk.W
        )

        # Mini Radar Superior (Planta 2D) en la esquina superior derecha
        pip_w = 90
        pip_h = 90
        pip_x = w - pip_w - 10
        pip_y = 10
        cv.create_rectangle(pip_x, pip_y, pip_x + pip_w, pip_y + pip_h, fill="#ffffff", outline="#cbd5e1", width=1)
        cv.create_text(pip_x + 4, pip_y + 8, text="RADAR 2D", fill="#64748b", font=("Segoe UI", 6, "bold"), anchor=tk.W)

        pip_cx = pip_x + pip_w * 0.35
        pip_cy = pip_y + pip_h * 0.50
        pip_sc = pip_w / 75.0

        # Casillas en radar
        for idx, (cx_c, cy_c, cz_c) in enumerate(self.cell_coords):
            rc_x = pip_cx + cx_c * pip_sc
            rc_y = pip_cy - cy_c * pip_sc
            v_c = self.board[idx]
            c_col = COLOR_RED_DANGER if v_c == 1 else (COLOR_GREEN_SUCCESS if v_c == 2 else "#1e293b")
            cv.create_rectangle(rc_x - 2, rc_y - 2, rc_x + 2, rc_y + 2, fill=c_col, outline="")

        # Brazo proyectado en el mini radar
        ree_x = pip_cx + p3[0] * pip_sc
        ree_y = pip_cy - p3[1] * pip_sc
        cv.create_line(pip_cx, pip_cy, ree_x, ree_y, fill=COLOR_CYAN_ACCENT, width=1.5)
        cv.create_oval(pip_cx - 2, pip_cy - 2, pip_cx + 2, pip_cy + 2, fill="#0284c7", outline="")
        cv.create_oval(ree_x - 2, ree_y - 2, ree_x + 2, ree_y + 2, fill=COLOR_AMBER_WARNING, outline="")


# ==============================================================================
# ╔════════════════════════════════════════════════════════════════════════════╗
# ║ TEMA 9: INSTRUMENTACIÓN VIRTUAL ANALÓGICA (VELOCÍMETROS / GAUGES)          ║
# ╚════════════════════════════════════════════════════════════════════════════╝
# ==============================================================================

    def draw_single_gauge(self, ax):
        """
        Dibuja un velocímetro semicircular analógico (180°) para la articulación ax:
          - Arco tricolor de tres segmentos (Verde: rango óptimo, Ámbar: advertencia, Rojo: límite).
          - Aguja analógica dinámica en tiempo real que apunta al ángulo medido.
          - Pivote central blanco y graduaciones en los extremos.
        """
        if not hasattr(self, 'canvas_gauges') or ax >= len(self.canvas_gauges):
            return
        cv = self.canvas_gauges[ax]
        cv.delete("all")
        w = cv.winfo_width()
        h = cv.winfo_height()
        if w < 30 or h < 25:
            return

        cx = w / 2
        cy = h - 8
        radius = max(18.0, min(w / 2.3, h - 14.0))
        arc_thickness = 5

        box = [cx - radius, cy - radius, cx + radius, cy + radius]

        # 1. Segmento Verde
        cv.create_arc(box, start=120, extent=60, style=tk.ARC, outline=COLOR_GREEN_SUCCESS, width=arc_thickness)
        # 2. Segmento Ámbar
        cv.create_arc(box, start=60, extent=60, style=tk.ARC, outline=COLOR_AMBER_WARNING, width=arc_thickness)
        # 3. Segmento Rojo
        cv.create_arc(box, start=0, extent=60, style=tk.ARC, outline=COLOR_RED_DANGER, width=arc_thickness)

        # Mapeo normalizado del ángulo actual (0° a 360° en reductor)
        rmin, rmax = self.gauge_ranges[ax] if hasattr(self, 'gauge_ranges') else (-60.0, 60.0)
        ang = self.current_angles[ax]
        norm = (ang - rmin) / (rmax - rmin) if rmax > rmin else 0.0
        norm = max(0.0, min(1.0, norm))

        deg_canvas = 180.0 - (norm * 180.0)
        rad = math.radians(deg_canvas)

        # Aguja analógica roja
        needle_len = radius * 0.88
        nx = cx + needle_len * math.cos(rad)
        ny = cy - needle_len * math.sin(rad)
        cv.create_line(cx, cy, nx, ny, fill=COLOR_RED_DANGER, width=2.2, capstyle=tk.ROUND)

        # Pivote central
        cv.create_oval(cx - 4, cy - 4, cx + 4, cy + 4, fill="#ffffff", outline=COLOR_BG_MAIN, width=1)

        # Textos de límites angulares y centro
        cv.create_text(cx - radius + 2, cy - 5, text=f"{rmin:.0f}°", fill="#475569", font=("Segoe UI", 6, "bold"))
        cv.create_text(cx + radius - 2, cy - 5, text=f"{rmax:.0f}°", fill="#475569", font=("Segoe UI", 6, "bold"))
        mid_val = (rmin + rmax) / 2.0
        cv.create_text(cx, cy - radius - 2, text=f"{mid_val:.0f}°", fill="#475569", font=("Segoe UI", 6, "bold"))


# ==============================================================================
