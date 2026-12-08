"""Módulo de construcción de la interfaz gráfica principal (3 paneles)."""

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

class RobotUIMixin:
# ╔════════════════════════════════════════════════════════════════════════════╗
# ║ TEMA 10: CONSTRUCCIÓN DE LA INTERFAZ GRÁFICA (GUI TKINTER)                 ║
# ╚════════════════════════════════════════════════════════════════════════════╝
# ==============================================================================

    def setup_ui(self):
        """Construye todos los widgets, marcos, botones y paneles de la GUI."""
        style = ttk.Style(self)
        style.theme_use('clam')
        style.configure("TCombobox", fieldbackground="#ffffff", background="#e2e8f0", foreground="#0f172a")
        style.map("TCombobox", fieldbackground=[("readonly", "#ffffff")])

        # ----------------------------------------------------------------------
        # BARRA SUPERIOR: CONEXIÓN SERIAL & CONTROL WEBCAM
        # ----------------------------------------------------------------------
        top_bar = tk.Frame(self, bg=COLOR_BG_PANEL, padx=16, pady=8, highlightthickness=1, highlightbackground=COLOR_BORDER)
        top_bar.pack(fill=tk.X, padx=12, pady=(10, 6))

        tk.Label(top_bar, text="PUERTO COM:", bg=COLOR_BG_PANEL, fg=COLOR_TEXT_MUTED, font=("Segoe UI", 9, "bold")).pack(side=tk.LEFT, padx=(0, 4))
        self.combo_ports = ttk.Combobox(top_bar, width=11, state="readonly")
        self.combo_ports.pack(side=tk.LEFT, padx=3)

        btn_refresh = tk.Button(
            top_bar, text="Actualizar", bg="#e2e8f0", fg="#0f172a", activebackground="#cbd5e1",
            font=("Segoe UI", 8), bd=0, padx=6, relief=tk.FLAT, cursor="hand2", command=self.refresh_ports
        )
        btn_refresh.pack(side=tk.LEFT, padx=3)

        self.btn_connect = tk.Button(
            top_bar, text="Conectar ESP32", bg="#1e40af", fg="#ffffff", activebackground="#1d4ed8",
            font=("Segoe UI", 9, "bold"), padx=12, pady=2, bd=0, relief=tk.FLAT, cursor="hand2", command=self.toggle_connection
        )
        self.btn_connect.pack(side=tk.LEFT, padx=(8, 10))

        # Botón para abrir la Plantilla de Posición del Gato
        btn_template = tk.Button(
            top_bar, text="Plantilla Tablero", bg="#475569", fg="#ffffff", activebackground="#334155",
            font=("Segoe UI", 9, "bold"), padx=10, pady=2, bd=0, relief=tk.FLAT, cursor="hand2", command=self.show_board_position_template_modal
        )
        btn_template.pack(side=tk.LEFT, padx=(0, 6))

        # Botón para Calibrador de Casillas (Teach-In 1:1)
        btn_calib = tk.Button(
            top_bar, text="Calibrador 1:1", bg="#15803d", fg="#ffffff", activebackground="#166534",
            font=("Segoe UI", 9, "bold"), padx=10, pady=2, bd=0, relief=tk.FLAT, cursor="hand2", command=self.launch_calibrador_casillas
        )
        btn_calib.pack(side=tk.LEFT, padx=(0, 12))

        # Control WebCam
        tk.Label(top_bar, text="Cámara Web:", bg=COLOR_BG_PANEL, fg=COLOR_CYAN_ACCENT, font=("Segoe UI", 9, "bold")).pack(side=tk.LEFT, padx=(6, 4))
        self.combo_cam = ttk.Combobox(top_bar, width=9, state="readonly", values=["Cámara 0", "Cámara 1", "Cámara 2"])
        self.combo_cam.set("Cámara 0")
        self.combo_cam.pack(side=tk.LEFT, padx=3)

        self.btn_camera = tk.Button(
            top_bar, text="Iniciar Video", bg="#15803d", fg="#ffffff", activebackground="#166534",
            font=("Segoe UI", 9, "bold"), padx=10, pady=2, bd=0, relief=tk.FLAT, cursor="hand2", command=self.toggle_camera
        )
        self.btn_camera.pack(side=tk.LEFT, padx=4)

        self.chk_auto_vision_var = tk.BooleanVar(value=True)
        chk_vis = tk.Checkbutton(
            top_bar, text="Detección Automática", variable=self.chk_auto_vision_var,
            bg=COLOR_BG_PANEL, fg="#0f172a", selectcolor="#ffffff", activebackground=COLOR_BG_PANEL,
            activeforeground=COLOR_GREEN_SUCCESS, font=("Segoe UI", 8, "bold")
        )
        chk_vis.pack(side=tk.LEFT, padx=10)

        self.lbl_status = tk.Label(top_bar, text="● DESCONECTADO", bg=COLOR_BG_PANEL, fg="#64748b", font=("Segoe UI", 9, "bold"))
        self.lbl_status.pack(side=tk.RIGHT, padx=4)

        # ----------------------------------------------------------------------
        # BARRA DE CONTROL DE POSICIÓN CERO (CALIBRACIÓN DE ORIGEN 0.0°)
        # ----------------------------------------------------------------------
        self.zero_bar = tk.Frame(self, bg=COLOR_BG_PANEL, padx=16, pady=5, highlightthickness=1, highlightbackground=COLOR_BORDER)
        self.zero_bar.pack(fill=tk.X, padx=12, pady=(0, 6))

        tk.Label(
            self.zero_bar, text="POSICIÓN DE ORIGEN (CERO):",
            bg=COLOR_BG_PANEL, fg=COLOR_ACCENT, font=("Segoe UI", 9, "bold")
        ).pack(side=tk.LEFT, padx=(0, 8))

        self.lbl_zero_status = tk.Label(
            self.zero_bar, text="Motores Libres (A mano)",
            bg="#fef3c7", fg="#92400e", relief=tk.SOLID, bd=1, font=("Segoe UI", 8, "bold"), padx=8, pady=2
        )
        self.lbl_zero_status.pack(side=tk.LEFT, padx=(0, 10))

        self.btn_homing_sw = tk.Button(
            self.zero_bar, text="Home con Switches (0.0°)", bg="#b45309", fg="#ffffff",
            activebackground="#92400e", font=("Segoe UI", 8, "bold"), padx=12, pady=2, bd=0,
            cursor="hand2", command=self.cmd_homing_switches
        )
        self.btn_homing_sw.pack(side=tk.LEFT, padx=3)

        self.btn_toggle_motors = tk.Button(
            self.zero_bar, text="Bloquear Motores", bg="#475569", fg="#ffffff",
            activebackground="#475569", font=("Segoe UI", 8, "bold"), padx=10, pady=2, bd=0,
            cursor="hand2", command=self.toggle_motors_lock_free
        )
        self.btn_toggle_motors.pack(side=tk.LEFT, padx=3)

        self.lbl_zero_quick_angles = tk.Label(
            self.zero_bar, text="M1: +0.00° | M2: +0.00° | M3: +0.00°",
            bg=COLOR_BG_PANEL, fg=COLOR_TEXT_PRIMARY, font=("Consolas", 9, "bold")
        )
        self.lbl_zero_quick_angles.pack(side=tk.RIGHT, padx=4)

        # ----------------------------------------------------------------------
        # CUERPO PRINCIPAL CON 3 PANELES (IZQUIERDA - CENTRO - DERECHA)
        # ----------------------------------------------------------------------
        self.main_frame = tk.Frame(self, bg=COLOR_BG_MAIN)
        self.main_frame.pack(fill=tk.BOTH, expand=True, padx=12, pady=(0, 8))
        main_frame = self.main_frame

        # ======================================================================
        # PANEL IZQUIERDO: WEBCAM + TABLERO INTERACTIVO DEL GATO
        # ======================================================================
        p_left = tk.Frame(main_frame, bg=COLOR_BG_PANEL, padx=12, pady=10, highlightthickness=1, highlightbackground=COLOR_BORDER, width=410)
        p_left.pack(side=tk.LEFT, fill=tk.BOTH, padx=(0, 6))
        p_left.pack_propagate(False)

        tk.Label(p_left, text="Visión Artificial (WebCam)", bg=COLOR_BG_PANEL, fg=COLOR_CYAN_ACCENT, font=("Segoe UI", 10, "bold")).pack(anchor=tk.W)

        self.canvas_cam = tk.Canvas(p_left, bg="#05070a", width=386, height=215, highlightthickness=1, highlightbackground=COLOR_BORDER_FOCUS)
        self.canvas_cam.pack(pady=(4, 3))
        self.canvas_cam.bind("<Button-1>", self.on_cam_canvas_click)

        cam_tools = tk.Frame(p_left, bg=COLOR_BG_PANEL)
        cam_tools.pack(fill=tk.X, pady=(0, 4))
        tk.Button(cam_tools, text="Auto Tablero", bg="#0284c7", fg="#ffffff", font=("Segoe UI", 7, "bold"),
                  padx=6, pady=2, bd=0, cursor="hand2", command=self.cam_auto_detect_board).pack(side=tk.LEFT, padx=(0, 3))
        tk.Button(cam_tools, text="4 Esquinas", bg="#475569", fg="#ffffff", font=("Segoe UI", 7, "bold"),
                  padx=6, pady=2, bd=0, cursor="hand2", command=self.cam_start_corners_calib).pack(side=tk.LEFT, padx=3)
        tk.Button(cam_tools, text="Calibrar 'X'", bg="#dc2626", fg="#ffffff", font=("Segoe UI", 7, "bold"),
                  padx=6, pady=2, bd=0, cursor="hand2", command=lambda: self.cam_start_color_calib(GATO)).pack(side=tk.LEFT, padx=3)
        tk.Button(cam_tools, text="Calibrar 'O'", bg="#1d4ed8", fg="#ffffff", font=("Segoe UI", 7, "bold"),
                  padx=6, pady=2, bd=0, cursor="hand2", command=lambda: self.cam_start_color_calib(RATON)).pack(side=tk.LEFT, padx=3)
        self.var_cam_flip = tk.BooleanVar(value=False)
        tk.Checkbutton(
            cam_tools, text="Espejo", variable=self.var_cam_flip,
            bg=COLOR_BG_PANEL, fg=COLOR_TEXT_PRIMARY, selectcolor="#ffffff",
            font=("Segoe UI", 7, "bold"), cursor="hand2"
        ).pack(side=tk.RIGHT, padx=2)

        self.lbl_vision_info = tk.Label(p_left, text="Visión: En espera...", bg=COLOR_BG_PANEL, fg=COLOR_TEXT_MUTED, font=("Segoe UI", 8))
        self.lbl_vision_info.pack(anchor=tk.W, pady=(0, 6))

        tk.Label(p_left, text="Tablero de Juego (3x3)", bg=COLOR_BG_PANEL, fg=COLOR_GREEN_SUCCESS, font=("Segoe UI", 10, "bold")).pack(anchor=tk.W, pady=(2, 2))

        # Selector de quién es Rojo/Azul y quién empieza
        setup_box = tk.Frame(p_left, bg=COLOR_BG_CARD, padx=6, pady=4, highlightthickness=1, highlightbackground=COLOR_BORDER_FOCUS)
        setup_box.pack(fill=tk.X, pady=(0, 3))

        row_color = tk.Frame(setup_box, bg=COLOR_BG_CARD)
        row_color.pack(fill=tk.X)
        tk.Label(row_color, text="Color:", bg=COLOR_BG_CARD, fg=COLOR_TEXT_PRIMARY, font=("Segoe UI", 7, "bold")).pack(side=tk.LEFT)
        tk.Radiobutton(
            row_color, text="Humano Rojo / Robot Azul", variable=self.var_human_color, value="ROJO",
            bg=COLOR_BG_CARD, fg="#dc2626", selectcolor="#ffffff", font=("Segoe UI", 7, "bold"),
            command=self.on_game_setup_changed
        ).pack(side=tk.LEFT, padx=(4, 2))
        tk.Radiobutton(
            row_color, text="Humano Azul / Robot Rojo", variable=self.var_human_color, value="AZUL",
            bg=COLOR_BG_CARD, fg="#1d4ed8", selectcolor="#ffffff", font=("Segoe UI", 7, "bold"),
            command=self.on_game_setup_changed
        ).pack(side=tk.LEFT, padx=2)

        row_start = tk.Frame(setup_box, bg=COLOR_BG_CARD)
        row_start.pack(fill=tk.X, pady=(2, 0))
        tk.Label(row_start, text="Empieza:", bg=COLOR_BG_CARD, fg=COLOR_TEXT_PRIMARY, font=("Segoe UI", 7, "bold")).pack(side=tk.LEFT)
        tk.Radiobutton(
            row_start, text="Humano", variable=self.var_first_turn, value="HUMANO",
            bg=COLOR_BG_CARD, fg="#0f172a", selectcolor="#ffffff", font=("Segoe UI", 7, "bold"),
            command=self.on_game_setup_changed
        ).pack(side=tk.LEFT, padx=(6, 4))
        tk.Radiobutton(
            row_start, text="Robot", variable=self.var_first_turn, value="ROBOT",
            bg=COLOR_BG_CARD, fg="#1e40af", selectcolor="#ffffff", font=("Segoe UI", 7, "bold"),
            command=self.on_game_setup_changed
        ).pack(side=tk.LEFT, padx=4)

        tk.Label(row_start, text="Espera (s):", bg=COLOR_BG_CARD, fg=COLOR_TEXT_PRIMARY, font=("Segoe UI", 7, "bold")).pack(side=tk.LEFT, padx=(10, 2))
        tk.Spinbox(
            row_start, from_=1.0, to=10.0, increment=0.5, textvariable=self.var_vision_delay_s,
            width=4, font=("Segoe UI", 7, "bold")
        ).pack(side=tk.LEFT)

        self.lbl_turn_banner = tk.Label(
            setup_box, text="● EN ESPERA — Pulsa 'Iniciar / Reiniciar Partida'", bg="#ffffff", fg=COLOR_AMBER_WARNING,
            font=("Segoe UI", 8, "bold"), pady=2, highlightthickness=1, highlightbackground=COLOR_BORDER
        )
        self.lbl_turn_banner.pack(fill=tk.X, pady=(3, 0))

        # Marcador de resultados
        score_box = tk.Frame(p_left, bg=COLOR_BG_CARD, padx=8, pady=3, highlightthickness=1, highlightbackground=COLOR_BORDER_FOCUS)
        score_box.pack(fill=tk.X, pady=3)
        self.lbl_scores = tk.Label(
            score_box, text="Humano (Rojo/X): 0  |  Robot (Azul/O): 0  |  Empates: 0",
            bg=COLOR_BG_CARD, fg="#0f172a", font=("Segoe UI", 8, "bold")
        )
        self.lbl_scores.pack()

        # Botones principales de partida (siempre visibles arriba del tablero 3x3)
        game_btns = tk.Frame(p_left, bg=COLOR_BG_PANEL)
        game_btns.pack(fill=tk.X, pady=(2, 3))

        btn_reset = tk.Button(
            game_btns, text="Iniciar / Reiniciar Partida", bg="#15803d", fg="#ffffff",
            activebackground="#166534", font=("Segoe UI", 8, "bold"), pady=5,
            relief=tk.FLAT, bd=0, cursor="hand2", command=self.reset_game
        )
        btn_reset.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 3))

        btn_sim_robot = tk.Button(
            game_btns, text="Turno del Robot", bg="#1e40af", fg="#ffffff",
            activebackground="#1d4ed8", font=("Segoe UI", 8, "bold"), pady=5,
            bd=0, relief=tk.FLAT, cursor="hand2", command=self.trigger_robot_play
        )
        btn_sim_robot.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(3, 0))

        # Grilla 3x3 de botones del tablero
        grid_frame = tk.Frame(p_left, bg=COLOR_BORDER_FOCUS, padx=3, pady=3)
        grid_frame.pack(pady=2)

        self.cell_buttons = []
        for i in range(9):
            btn = tk.Button(
                grid_frame, text=" ", bg="#ffffff", fg="#0f172a", activebackground="#e2e8f0", font=("Segoe UI", 14, "bold"), width=3, height=1, relief=tk.SOLID, bd=1, cursor="hand2",
                command=lambda idx=i: self.on_cell_clicked(idx)
            )
            btn.grid(row=i//3, column=i%3, padx=2, pady=2)
            self.cell_buttons.append(btn)

        btn_open_tpl_left = tk.Button(
            p_left, text="Verificar Plantilla 2D", bg="#475569", fg="#ffffff", activebackground="#334155",
            font=("Segoe UI", 8, "bold"), pady=4, bd=0, relief=tk.FLAT, cursor="hand2", command=self.show_board_position_template_modal
        )
        btn_open_tpl_left.pack(fill=tk.X, pady=(0, 0))

        # ======================================================================
        # PANEL CENTRAL: CINEMÁTICA CARTESIANA (IK) Y SIMULADOR 3D
        # ======================================================================
        p_center = tk.Frame(main_frame, bg=COLOR_BG_PANEL, padx=12, pady=10, highlightthickness=1, highlightbackground=COLOR_BORDER)
        p_center.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=3)

        tk.Label(p_center, text="Control Cartesiano (Cinemática Inversa MK2)", bg=COLOR_BG_PANEL, fg=COLOR_AMBER_WARNING, font=("Segoe UI", 10, "bold")).pack(anchor=tk.W)

        # Caja de entrada de coordenadas cartesianas (X, Y, Z) y Control de Movimiento
        ik_input_box = tk.Frame(p_center, bg=COLOR_BG_CARD, padx=10, pady=8, highlightthickness=1, highlightbackground=COLOR_BORDER_FOCUS)
        ik_input_box.pack(fill=tk.X, pady=6)

        # Fila 1: Selector de Modo de Coordenadas (Absoluto Base / Relativo Cero Home)
        r_mode = tk.Frame(ik_input_box, bg=COLOR_BG_CARD)
        r_mode.pack(fill=tk.X, pady=(0, 4))
        self.var_coord_mode = tk.StringVar(value="abs")
        tk.Label(r_mode, text="Sistema:", bg=COLOR_BG_CARD, fg=COLOR_TEXT_MUTED, font=("Segoe UI", 8, "bold")).pack(side=tk.LEFT, padx=(0, 4))
        rb_abs = tk.Radiobutton(
            r_mode, text="Absoluto Base (0,0,0) [Recomendado]", variable=self.var_coord_mode, value="abs",
            bg=COLOR_BG_CARD, fg="#0f172a", selectcolor="#e2e8f0", activebackground=COLOR_BG_CARD,
            font=("Segoe UI", 8, "bold"), command=lambda: self.set_coord_mode(False)
        )
        rb_abs.pack(side=tk.LEFT, padx=(0, 8))
        rb_rel = tk.Radiobutton(
            r_mode, text="Relativo Cero Home", variable=self.var_coord_mode, value="rel",
            bg=COLOR_BG_CARD, fg="#64748b", selectcolor="#e2e8f0", activebackground=COLOR_BG_CARD,
            font=("Segoe UI", 8), command=lambda: self.set_coord_mode(True)
        )
        rb_rel.pack(side=tk.LEFT)

        # Fila 2: Inputs numéricos X, Y, Z y botón de cálculo IK
        r_inputs = tk.Frame(ik_input_box, bg=COLOR_BG_CARD)
        r_inputs.pack(fill=tk.X, pady=(2, 4))

        tk.Label(r_inputs, text="Destino:", bg=COLOR_BG_CARD, fg="#0284c7", font=("Segoe UI", 8, "bold")).pack(side=tk.LEFT, padx=(0, 4))
        tk.Label(r_inputs, text="X (cm):", bg=COLOR_BG_CARD, fg=COLOR_TEXT_MUTED, font=("Segoe UI", 9, "bold")).pack(side=tk.LEFT, padx=(0, 2))
        self.ent_x = tk.Entry(r_inputs, width=6, bg="#ffffff", fg="#0f172a", font=("Consolas", 10, "bold"), bd=1, relief=tk.SOLID, insertbackground="#0f172a")
        self.ent_x.insert(0, f"{self.cart_x:.1f}")
        self.ent_x.pack(side=tk.LEFT, padx=(0, 10))

        tk.Label(r_inputs, text="Y (cm):", bg=COLOR_BG_CARD, fg=COLOR_TEXT_MUTED, font=("Segoe UI", 9, "bold")).pack(side=tk.LEFT, padx=(0, 2))
        self.ent_y = tk.Entry(r_inputs, width=6, bg="#ffffff", fg="#0f172a", font=("Consolas", 10, "bold"), bd=1, relief=tk.SOLID, insertbackground="#0f172a")
        self.ent_y.insert(0, f"{self.cart_y:.1f}")
        self.ent_y.pack(side=tk.LEFT, padx=(0, 10))

        tk.Label(r_inputs, text="Z (cm):", bg=COLOR_BG_CARD, fg=COLOR_TEXT_MUTED, font=("Segoe UI", 9, "bold")).pack(side=tk.LEFT, padx=(0, 2))
        self.ent_z = tk.Entry(r_inputs, width=6, bg="#ffffff", fg="#0f172a", font=("Consolas", 10, "bold"), bd=1, relief=tk.SOLID, insertbackground="#0f172a")
        self.ent_z.insert(0, f"{self.cart_z:.1f}")
        self.ent_z.pack(side=tk.LEFT, padx=(0, 12))

        btn_ik_go = tk.Button(
            r_inputs, text="Calcular IK y Mover", bg="#1e40af", fg="#ffffff", activebackground="#1d4ed8",
            font=("Segoe UI", 8, "bold"), padx=10, pady=3, bd=0, relief=tk.FLAT, cursor="hand2", command=self.cmd_solve_ik_and_move
        )
        btn_ik_go.pack(side=tk.RIGHT)

        # Fila 3: Botones de Paso Rápido Jog (Subir / Bajar / Movimiento Cartesiano)
        r_jog = tk.Frame(ik_input_box, bg=COLOR_BG_CARD)
        r_jog.pack(fill=tk.X, pady=(3, 2))

        tk.Label(r_jog, text="Paso Z:", bg=COLOR_BG_CARD, fg=COLOR_TEXT_MUTED, font=("Segoe UI", 8, "bold")).pack(side=tk.LEFT, padx=(0, 3))
        btn_z_up10 = tk.Button(r_jog, text="▲ +10cm", bg="#0284c7", fg="#ffffff", activebackground="#0369a1", font=("Segoe UI", 7, "bold"), padx=3, pady=1, bd=0, relief=tk.FLAT, cursor="hand2", command=lambda: self.jog_cartesian(dz=10.0))
        btn_z_up10.pack(side=tk.LEFT, padx=1)
        btn_z_up5 = tk.Button(r_jog, text="▲ +5cm", bg="#0284c7", fg="#ffffff", activebackground="#0369a1", font=("Segoe UI", 7, "bold"), padx=3, pady=1, bd=0, relief=tk.FLAT, cursor="hand2", command=lambda: self.jog_cartesian(dz=5.0))
        btn_z_up5.pack(side=tk.LEFT, padx=1)
        btn_z_up1 = tk.Button(r_jog, text="▲ +1cm", bg="#0284c7", fg="#ffffff", activebackground="#0369a1", font=("Segoe UI", 7, "bold"), padx=3, pady=1, bd=0, relief=tk.FLAT, cursor="hand2", command=lambda: self.jog_cartesian(dz=1.0))
        btn_z_up1.pack(side=tk.LEFT, padx=1)
        btn_z_dn1 = tk.Button(r_jog, text="▼ -1cm", bg="#d97706", fg="#ffffff", activebackground="#b45309", font=("Segoe UI", 7, "bold"), padx=3, pady=1, bd=0, relief=tk.FLAT, cursor="hand2", command=lambda: self.jog_cartesian(dz=-1.0))
        btn_z_dn1.pack(side=tk.LEFT, padx=1)
        btn_z_dn5 = tk.Button(r_jog, text="▼ -5cm", bg="#d97706", fg="#ffffff", activebackground="#b45309", font=("Segoe UI", 7, "bold"), padx=3, pady=1, bd=0, relief=tk.FLAT, cursor="hand2", command=lambda: self.jog_cartesian(dz=-5.0))
        btn_z_dn5.pack(side=tk.LEFT, padx=1)
        btn_z_dn10 = tk.Button(r_jog, text="▼ -10cm", bg="#d97706", fg="#ffffff", activebackground="#b45309", font=("Segoe UI", 7, "bold"), padx=3, pady=1, bd=0, relief=tk.FLAT, cursor="hand2", command=lambda: self.jog_cartesian(dz=-10.0))
        btn_z_dn10.pack(side=tk.LEFT, padx=(1, 5))

        tk.Label(r_jog, text="Paso X:", bg=COLOR_BG_CARD, fg=COLOR_TEXT_MUTED, font=("Segoe UI", 8, "bold")).pack(side=tk.LEFT, padx=(0, 2))
        btn_x_b10 = tk.Button(r_jog, text="X -10", bg="#475569", fg="#ffffff", activebackground="#334155", font=("Segoe UI", 7, "bold"), padx=3, pady=1, bd=0, relief=tk.FLAT, cursor="hand2", command=lambda: self.jog_cartesian(dx=-10.0))
        btn_x_b10.pack(side=tk.LEFT, padx=1)
        btn_x_b5 = tk.Button(r_jog, text="X -5", bg="#475569", fg="#ffffff", activebackground="#334155", font=("Segoe UI", 7, "bold"), padx=3, pady=1, bd=0, relief=tk.FLAT, cursor="hand2", command=lambda: self.jog_cartesian(dx=-5.0))
        btn_x_b5.pack(side=tk.LEFT, padx=1)
        btn_x_back = tk.Button(r_jog, text="X -2", bg="#475569", fg="#ffffff", activebackground="#334155", font=("Segoe UI", 7, "bold"), padx=3, pady=1, bd=0, relief=tk.FLAT, cursor="hand2", command=lambda: self.jog_cartesian(dx=-2.0))
        btn_x_back.pack(side=tk.LEFT, padx=1)
        btn_x_fwd = tk.Button(r_jog, text="X +2", bg="#475569", fg="#ffffff", activebackground="#334155", font=("Segoe UI", 7, "bold"), padx=3, pady=1, bd=0, relief=tk.FLAT, cursor="hand2", command=lambda: self.jog_cartesian(dx=2.0))
        btn_x_fwd.pack(side=tk.LEFT, padx=1)
        btn_x_f5 = tk.Button(r_jog, text="X +5", bg="#475569", fg="#ffffff", activebackground="#334155", font=("Segoe UI", 7, "bold"), padx=3, pady=1, bd=0, relief=tk.FLAT, cursor="hand2", command=lambda: self.jog_cartesian(dx=5.0))
        btn_x_f5.pack(side=tk.LEFT, padx=1)
        btn_x_f10 = tk.Button(r_jog, text="X +10", bg="#475569", fg="#ffffff", activebackground="#334155", font=("Segoe UI", 7, "bold"), padx=3, pady=1, bd=0, relief=tk.FLAT, cursor="hand2", command=lambda: self.jog_cartesian(dx=10.0))
        btn_x_f10.pack(side=tk.LEFT, padx=(1, 4))

        btn_zero_fast = tk.Button(r_jog, text="⟲ Cero (0,0,0)", bg="#15803d", fg="#ffffff", activebackground="#166534", font=("Segoe UI", 7, "bold"), padx=6, pady=1, bd=0, relief=tk.FLAT, cursor="hand2", command=self.cmd_home)
        btn_zero_fast.pack(side=tk.RIGHT)

        # Fila 3b: Paso Jog Eje Y (Giro Izquierda / Derecha Incremental)
        r_jog_y = tk.Frame(ik_input_box, bg=COLOR_BG_CARD)
        r_jog_y.pack(fill=tk.X, pady=(2, 2))

        tk.Label(r_jog_y, text="Paso Y (Incremental):", bg=COLOR_BG_CARD, fg=COLOR_TEXT_MUTED, font=("Segoe UI", 8, "bold")).pack(side=tk.LEFT, padx=(0, 3))
        for dy_val in [-20.0, -10.0, -5.0, -2.0]:
            b = tk.Button(
                r_jog_y, text=f"Y {dy_val:+.0f}", bg="#475569" if abs(dy_val) <= 2 else "#3b82f6",
                fg="#ffffff", activebackground="#1d4ed8", font=("Segoe UI", 7, "bold"),
                padx=3, pady=1, bd=0, relief=tk.FLAT, cursor="hand2",
                command=lambda d=dy_val: self.jog_cartesian(dy=d)
            )
            b.pack(side=tk.LEFT, padx=1)
        for dy_val in [2.0, 5.0, 10.0, 20.0]:
            b = tk.Button(
                r_jog_y, text=f"Y +{dy_val:.0f}", bg="#475569" if abs(dy_val) <= 2 else "#3b82f6",
                fg="#ffffff", activebackground="#1d4ed8", font=("Segoe UI", 7, "bold"),
                padx=3, pady=1, bd=0, relief=tk.FLAT, cursor="hand2",
                command=lambda d=dy_val: self.jog_cartesian(dy=d)
            )
            b.pack(side=tk.LEFT, padx=1)

        # Fila 4: Guardar posición actual en Casilla 1..9 + Estado Switches/Encoders (Solo Info)
        r_save_cell = tk.Frame(ik_input_box, bg=COLOR_BG_CARD)
        r_save_cell.pack(fill=tk.X, pady=(4, 2))

        tk.Label(
            r_save_cell, text="Calibrar Casilla:", bg=COLOR_BG_CARD, fg=COLOR_TEXT_MUTED, font=("Segoe UI", 8, "bold")
        ).pack(side=tk.LEFT, padx=(0, 4))
        self.var_save_cell = tk.StringVar(value="Casilla 1")
        self.combo_save_cell = ttk.Combobox(
            r_save_cell, textvariable=self.var_save_cell,
            values=[f"Casilla {i}" for i in range(1, 10)], state="readonly", width=10
        )
        self.combo_save_cell.pack(side=tk.LEFT, padx=(0, 6))
        btn_save_cell = tk.Button(
            r_save_cell, text="Guardar Posición en Casilla", bg="#059669", fg="#ffffff",
            activebackground="#047857", font=("Segoe UI", 8, "bold"), padx=8, pady=2, bd=0,
            relief=tk.FLAT, cursor="hand2", command=self.save_current_pose_to_cell
        )
        btn_save_cell.pack(side=tk.LEFT, padx=(0, 10))

        self.lbl_sw_status = tk.Label(
            r_save_cell, text="Switches Home: M1[0] M2[0] M3[0]",
            bg=COLOR_BG_CARD, fg=COLOR_TEXT_MUTED, font=("Consolas", 8, "bold")
        )
        self.lbl_sw_status.pack(side=tk.RIGHT, padx=(6, 0))

        # Fila 5: Diagnóstico IK + Encoders AS5600 (Solo Información)
        r_diag = tk.Frame(ik_input_box, bg=COLOR_BG_CARD)
        r_diag.pack(fill=tk.X, pady=(4, 0))

        self.lbl_ik_status = tk.Label(
            r_diag, text="Estado IK: Listo | Control Lazo Abierto (Micropasos)",
            bg=COLOR_BG_CARD, fg=COLOR_GREEN_SUCCESS, font=("Consolas", 8)
        )
        self.lbl_ik_status.pack(side=tk.LEFT)

        self.lbl_enc_info = tk.Label(
            r_diag, text="Encoders (Solo Info): M1=+0.0° | M2=+0.0° | M3=+0.0°",
            bg=COLOR_BG_CARD, fg=COLOR_TEXT_MUTED, font=("Consolas", 8)
        )
        self.lbl_enc_info.pack(side=tk.RIGHT)

        # Botones de accesos rápidos a posiciones clave: Exclusivamente HOME (Cero calibrado)
        quick_frame = tk.Frame(p_center, bg=COLOR_BG_PANEL)
        quick_frame.pack(fill=tk.X, pady=4)

        tk.Label(quick_frame, text="POSICIÓN CLAVE:", bg=COLOR_BG_PANEL, fg="#475569", font=("Segoe UI", 8, "bold")).pack(side=tk.LEFT, padx=(0, 6))

        btn_p_home = tk.Button(
            quick_frame, text="HOME (Cero 0.0°)", bg="#1e40af", fg="#ffffff", activebackground="#1d4ed8",
            font=("Segoe UI", 8, "bold"), padx=12, pady=3, relief=tk.FLAT, cursor="hand2", command=self.cmd_home
        )
        btn_p_home.pack(side=tk.LEFT, padx=2)

        # Caja interactiva para las 9 Casillas del Tablero de Gato (Cinemática Inversa MK2)
        cell_box = tk.Frame(p_center, bg=COLOR_BG_CARD, padx=8, pady=5, highlightthickness=1, highlightbackground=COLOR_BORDER_FOCUS)
        cell_box.pack(fill=tk.X, pady=(2, 6))

        r_cbox_top = tk.Frame(cell_box, bg=COLOR_BG_CARD)
        r_cbox_top.pack(fill=tk.X)
        tk.Label(r_cbox_top, text="Casillas del Tablero (1 a 9)", bg=COLOR_BG_CARD, fg=COLOR_GREEN_SUCCESS, font=("Segoe UI", 9, "bold")).pack(side=tk.LEFT)

        btn_tpl_top = tk.Button(
            r_cbox_top, text="Plantilla 2D", bg="#475569", fg="#ffffff", activebackground="#334155",
            font=("Segoe UI", 7, "bold"), bd=0, padx=6, pady=1, cursor="hand2", command=self.show_board_position_template_modal
        )
        btn_tpl_top.pack(side=tk.LEFT, padx=(8, 0))

        btn_calib_top = tk.Button(
            r_cbox_top, text="Calibrador 1:1", bg="#15803d", fg="#ffffff", activebackground="#166534",
            font=("Segoe UI", 7, "bold"), bd=0, padx=6, pady=1, cursor="hand2", command=self.launch_calibrador_casillas
        )
        btn_calib_top.pack(side=tk.LEFT, padx=(4, 0))

        # Selector de Modo de Acción para las 9 Casillas (por defecto Pick & Place completo vía HOME)
        self.cell_action_mode = tk.StringVar(value="pick_place")
        rb_place = tk.Radiobutton(r_cbox_top, text="Tablero (Z=3cm)", variable=self.cell_action_mode, value="place",
                                  bg=COLOR_BG_CARD, fg="#0f172a", selectcolor="#ffffff", activebackground=COLOR_BG_CARD,
                                  activeforeground=COLOR_GREEN_SUCCESS, font=("Segoe UI", 7, "bold"))
        rb_place.pack(side=tk.RIGHT, padx=2)
        rb_hover = tk.Radiobutton(r_cbox_top, text="Hover (Z=8cm)", variable=self.cell_action_mode, value="hover",
                                  bg=COLOR_BG_CARD, fg="#0f172a", selectcolor="#ffffff", activebackground=COLOR_BG_CARD,
                                  activeforeground=COLOR_CYAN_ACCENT, font=("Segoe UI", 7, "bold"))
        rb_hover.pack(side=tk.RIGHT, padx=2)
        rb_pnp = tk.Radiobutton(r_cbox_top, text="Pick & Place", variable=self.cell_action_mode, value="pick_place",
                                bg=COLOR_BG_CARD, fg="#0f172a", selectcolor="#ffffff", activebackground=COLOR_BG_CARD,
                                activeforeground=COLOR_AMBER_WARNING, font=("Segoe UI", 7, "bold"))
        rb_pnp.pack(side=tk.RIGHT, padx=2)

        # Botones de las 9 casillas distribuidos equitativamente
        r_cbox_btns = tk.Frame(cell_box, bg=COLOR_BG_CARD)
        r_cbox_btns.pack(fill=tk.X, pady=(4, 2))
        self.cell_buttons = []
        for c_idx in range(9):
            btn_c = tk.Button(
                r_cbox_btns, text=f"Casilla {c_idx+1}", bg="#ffffff", fg="#1e40af", activebackground="#1e40af",
                activeforeground="#ffffff", relief=tk.SOLID, bd=1, font=("Segoe UI", 8, "bold"), padx=2, pady=3,
                cursor="hand2", command=lambda idx=c_idx: self.cmd_goto_cell(idx)
            )
            btn_c.pack(side=tk.LEFT, expand=True, fill=tk.X, padx=1)
            self.cell_buttons.append(btn_c)

        # Barra de Control de Secuencia Automatizada (1 a 9) y Adaptación a Límites
        r_tour_bar = tk.Frame(cell_box, bg=COLOR_BG_CARD)
        r_tour_bar.pack(fill=tk.X, pady=(4, 2))

        self.btn_tour_start = tk.Button(
            r_tour_bar, text="Recorrer 1 a 9", bg="#15803d", fg="#ffffff",
            activebackground="#0369a1", font=("Segoe UI", 8, "bold"), bd=0, padx=8, pady=2,
            cursor="hand2", command=self.start_cells_tour_sequence
        )
        self.btn_tour_start.pack(side=tk.LEFT, padx=(0, 4))

        self.btn_tour_stop = tk.Button(
            r_tour_bar, text="Detener", bg="#b91c1c", fg="#ffffff",
            activebackground="#334155", font=("Segoe UI", 8, "bold"), bd=0, padx=8, pady=2,
            cursor="hand2", state=tk.DISABLED, command=self.stop_cells_tour_sequence
        )
        self.btn_tour_stop.pack(side=tk.LEFT, padx=3)

        btn_adapt = tk.Button(
            r_tour_bar, text="Adaptar a Límites", bg="#0284c7", fg="#ffffff",
            activebackground="#0d9488", font=("Segoe UI", 8, "bold"), bd=0, padx=8, pady=2,
            cursor="hand2", command=lambda: self.adapt_cells_to_current_limits(show_msg=True)
        )
        btn_adapt.pack(side=tk.LEFT, padx=3)

        tk.Label(r_tour_bar, text="Pausa:", bg=COLOR_BG_CARD, fg="#94a3b8", font=("Segoe UI", 7)).pack(side=tk.LEFT, padx=(6, 2))
        self.ent_tour_pause = tk.Entry(r_tour_bar, width=4, bg="#ffffff", fg="#0f172a", font=("Consolas", 8, "bold"), bd=1, relief=tk.SOLID)
        self.ent_tour_pause.insert(0, "1.5")
        self.ent_tour_pause.pack(side=tk.LEFT)
        tk.Label(r_tour_bar, text="s", bg=COLOR_BG_CARD, fg="#64748b", font=("Segoe UI", 7)).pack(side=tk.LEFT, padx=(2, 0))

        self.lbl_cell_angles_info = tk.Label(
            cell_box,
            text="Haga clic en una casilla o use 'Recorrer 1 a 9' para ver cada postura adaptada a los límites.",
            bg=COLOR_BG_CARD, fg=COLOR_TEXT_MUTED, font=("Consolas", 8)
        )
        self.lbl_cell_angles_info.pack(anchor=tk.W, pady=(2, 0))

        # Encabezado del Canvas 3D con presets de cámara orbital
        sim_header = tk.Frame(p_center, bg=COLOR_BG_PANEL)
        sim_header.pack(fill=tk.X, pady=(6, 2))
        tk.Label(sim_header, text="Simulación 3D del Manipulador MK2", bg=COLOR_BG_PANEL, fg=COLOR_CYAN_ACCENT, font=("Segoe UI", 9, "bold")).pack(side=tk.LEFT)

        btn_v_user = tk.Button(sim_header, text="Vista Usuario (POV)", bg="#1e40af", fg="#ffffff", font=("Segoe UI", 7, "bold"), bd=0, padx=6, pady=1, cursor="hand2", command=self.view_user_pov)
        btn_v_user.pack(side=tk.RIGHT, padx=2)
        btn_v_iso = tk.Button(sim_header, text="Isométrica", bg="#e2e8f0", fg="#0f172a", relief=tk.SOLID, bd=1, font=("Segoe UI", 7), padx=6, pady=1, cursor="hand2", command=self.view_isometric)
        btn_v_iso.pack(side=tk.RIGHT, padx=2)
        btn_v_top = tk.Button(sim_header, text="Planta", bg="#e2e8f0", fg="#0f172a", relief=tk.SOLID, bd=1, font=("Segoe UI", 7), padx=6, pady=1, cursor="hand2", command=self.view_top)
        btn_v_top.pack(side=tk.RIGHT, padx=2)
        btn_v_side = tk.Button(sim_header, text="Perfil", bg="#e2e8f0", fg="#0f172a", relief=tk.SOLID, bd=1, font=("Segoe UI", 7), padx=6, pady=1, cursor="hand2", command=self.view_side)
        btn_v_side.pack(side=tk.RIGHT, padx=2)

        self.canvas_sim = tk.Canvas(p_center, bg="#ffffff", height=340, highlightthickness=1, highlightbackground=COLOR_BORDER, cursor="fleur")
        self.canvas_sim.pack(fill=tk.BOTH, expand=True)

        # Enlace de eventos de ratón para rotación orbital y zoom
        self.canvas_sim.bind("<ButtonPress-1>", self.on_sim_mouse_down)
        self.canvas_sim.bind("<B1-Motion>", self.on_sim_mouse_drag)
        self.canvas_sim.bind("<MouseWheel>", self.on_sim_mouse_wheel)

        # ======================================================================
        # PANEL DERECHO: CONTROL ARTICULAR LIMPIO + GRÁFICA ENCODERS (SIN PID)
        # ======================================================================
        p_right = tk.Frame(main_frame, bg=COLOR_BG_PANEL, padx=6, pady=6, highlightthickness=1, highlightbackground=COLOR_BORDER, width=410)
        p_right.pack(side=tk.RIGHT, fill=tk.BOTH, padx=(6, 0))
        p_right.pack_propagate(False)

        header_frame = tk.Frame(p_right, bg=COLOR_BG_PANEL)
        header_frame.pack(fill=tk.X, pady=(0, 4))
        tk.Label(header_frame, text="Control Articular y Encoders", bg=COLOR_BG_PANEL, fg=COLOR_CYAN_ACCENT, font=("Segoe UI", 9, "bold")).pack(side=tk.LEFT)
        btn_test_enc = tk.Button(
            header_frame, text="Diagnóstico Encoders", bg="#475569", fg="#ffffff",
            activebackground="#0d9488", font=("Segoe UI", 7, "bold"), bd=0, padx=6, pady=2,
            cursor="hand2", command=self.show_encoder_diagnostics_modal
        )
        btn_test_enc.pack(side=tk.RIGHT)

        # Barra fija inferior (siempre visible en cualquier pestaña)
        act_box = tk.Frame(p_right, bg=COLOR_BG_PANEL)
        act_box.pack(side=tk.BOTTOM, fill=tk.X, pady=(6, 0))

        self.btn_gripper = tk.Button(
            act_box, text="Herramienta: OFF", bg="#475569", fg="#ffffff", activebackground="#334155",
            font=("Segoe UI", 8, "bold"), pady=5, bd=0, relief=tk.FLAT, cursor="hand2", command=self.toggle_gripper
        )
        self.btn_gripper.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 3))

        btn_estop = tk.Button(
            act_box, text="PARO DE EMERGENCIA", bg=COLOR_RED_DANGER, fg="#ffffff", activebackground="#b91c1c",
            font=("Segoe UI", 8, "bold"), pady=5, bd=0, relief=tk.FLAT, cursor="hand2", command=self.cmd_stop
        )
        btn_estop.pack(side=tk.RIGHT, fill=tk.X, expand=True, padx=(3, 0))

        # Pestañas limpias para evitar saturación visual
        nb_right = ttk.Notebook(p_right)
        nb_right.pack(fill=tk.BOTH, expand=True)

        tab_ctrl = tk.Frame(nb_right, bg=COLOR_BG_PANEL, padx=4, pady=4)
        tab_cfg = tk.Frame(nb_right, bg=COLOR_BG_PANEL, padx=4, pady=4)
        nb_right.add(tab_ctrl, text="  Control & Gráfica  ")
        nb_right.add(tab_cfg, text="  Límites & Backlash  ")

        # Variables de control articular
        self.gauge_ranges = [lim for lim in self.kin.limits]
        self.canvas_gauges = []
        self.gauge_labels = []
        self.sliders_ax = []
        self.lbl_slider_min = []
        self.lbl_slider_max = []
        self.preset_btn_list = []
        self.lbl_turns_nema = []
        self.encoder_readout_labels = []
        self.enc_history = [[], [], []]
        self.enc_history_max = 120

        gauge_titles = [
            "M1: BASE (YAW)",
            "M2: HOMBRO (PITCH)",
            "M3: CODO (PITCH)"
        ]
        joint_presets = [
            [-60, -30, 0, 30, 60],     # M1: Base (solo hacia adelante)
            [-60, -30, 0, 30, 60],     # M2: Hombro
            [0, 15, 30, 45, 60]        # M3: Codo
        ]
        enc_colors = ["#0284c7", "#16a34a", "#d97706"]

        for ax in range(3):
            g_box = tk.Frame(tab_ctrl, bg=COLOR_BG_CARD, padx=6, pady=4, highlightthickness=1, highlightbackground=COLOR_BORDER)
            g_box.pack(fill=tk.X, pady=3)

            r_title = tk.Frame(g_box, bg=COLOR_BG_CARD)
            r_title.pack(fill=tk.X)
            tk.Label(r_title, text=gauge_titles[ax], bg=COLOR_BG_CARD, fg="#0f172a", font=("Segoe UI", 8, "bold")).pack(side=tk.LEFT)

            lbl_enc_ax = tk.Label(r_title, text="Enc: +0.0°", bg=COLOR_BG_CARD, fg=enc_colors[ax], font=("Consolas", 8, "bold"))
            lbl_enc_ax.pack(side=tk.RIGHT, padx=(6, 0))
            self.encoder_readout_labels.append(lbl_enc_ax)

            lbl_deg = tk.Label(r_title, text="000.00°", bg=COLOR_BG_CARD, fg="#0f172a", font=("Consolas", 9, "bold"))
            lbl_deg.pack(side=tk.RIGHT)
            self.gauge_labels.append(lbl_deg)

            # Fila de Slider: [Min] ==== Slider ==== [Max]
            rmin, rmax = self.kin.limits[ax]
            r_slider = tk.Frame(g_box, bg=COLOR_BG_CARD)
            r_slider.pack(fill=tk.X, pady=2)

            lbl_smin = tk.Label(r_slider, text=f"{rmin:+.0f}°", width=5, bg=COLOR_BG_CARD, fg="#475569", font=("Consolas", 7))
            lbl_smin.pack(side=tk.LEFT)
            self.lbl_slider_min.append(lbl_smin)

            slider = tk.Scale(
                r_slider, from_=rmin, to=rmax, resolution=0.5, orient=tk.HORIZONTAL,
                bg=COLOR_BG_CARD, fg=COLOR_TEXT_PRIMARY, activebackground="#1e40af", highlightthickness=0,
                troughcolor="#e2e8f0", font=("Segoe UI", 7), showvalue=False, bd=0, sliderlength=20,
                command=lambda val, a=ax: self.on_joint_slider(a, val)
            )
            slider.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=2)
            self.sliders_ax.append(slider)

            lbl_smax = tk.Label(r_slider, text=f"{rmax:+.0f}°", width=5, bg=COLOR_BG_CARD, fg="#475569", font=("Consolas", 7))
            lbl_smax.pack(side=tk.RIGHT)
            self.lbl_slider_max.append(lbl_smax)

            # Fila de Presets compactos
            p_presets = tk.Frame(g_box, bg=COLOR_BG_CARD)
            p_presets.pack(fill=tk.X, pady=(1, 0))
            ax_preset_btns = []
            for deg_preset in joint_presets[ax]:
                btn_p = tk.Button(
                    p_presets, text=f"{deg_preset:+d}°" if deg_preset != 0 else "0°", bg="#ffffff", fg="#0f172a",
                    activebackground="#1e40af", activeforeground="#ffffff", relief=tk.SOLID, bd=1,
                    font=("Segoe UI", 7, "bold"), padx=2, pady=1, cursor="hand2",
                    command=lambda a=ax, d=deg_preset: self.set_joint_preset(a, d)
                )
                btn_p.pack(side=tk.LEFT, expand=True, fill=tk.X, padx=1)
                ax_preset_btns.append(btn_p)
            self.preset_btn_list.append(ax_preset_btns)

        # Control del Efector Final (Gripper SG90 - GPIO 7) en lugar de Gráfica de Encoders
        gripper_box = tk.Frame(tab_ctrl, bg=COLOR_BG_CARD, padx=6, pady=6, highlightthickness=1, highlightbackground=COLOR_BORDER)
        gripper_box.pack(fill=tk.BOTH, expand=True, pady=(4, 0))

        r_grp_hdr = tk.Frame(gripper_box, bg=COLOR_BG_CARD)
        r_grp_hdr.pack(fill=tk.X, pady=(0, 4))
        tk.Label(r_grp_hdr, text="Control Efector Final (SG90)", bg=COLOR_BG_CARD, fg="#0f172a", font=("Segoe UI", 8, "bold")).pack(side=tk.LEFT)
        self.lbl_grp_pos = tk.Label(r_grp_hdr, text="30.0° (Abierto)", bg=COLOR_BG_CARD, fg="#15803d", font=("Consolas", 8, "bold"))
        self.lbl_grp_pos.pack(side=tk.RIGHT)

        r_grp_manual = tk.Frame(gripper_box, bg=COLOR_BG_CARD)
        r_grp_manual.pack(fill=tk.X, pady=(2, 6))
        tk.Label(r_grp_manual, text="Ángulo (°):", bg=COLOR_BG_CARD, fg="#475569", font=("Segoe UI", 8)).pack(side=tk.LEFT)
        self.ent_grp_angle = tk.Entry(r_grp_manual, width=7, bg="#ffffff", fg="#0f172a", font=("Consolas", 9, "bold"), bd=1, relief=tk.SOLID)
        self.ent_grp_angle.insert(0, "30.0")
        self.ent_grp_angle.pack(side=tk.LEFT, padx=5)
        self.ent_grp_angle.bind("<Return>", lambda e: self.send_gripper_manual())
        tk.Button(
            r_grp_manual, text="Enviar", bg="#0284c7", fg="#ffffff",
            font=("Segoe UI", 8, "bold"), padx=10, pady=2, bd=0, relief=tk.FLAT, cursor="hand2",
            command=self.send_gripper_manual
        ).pack(side=tk.LEFT, fill=tk.X, expand=True)

        r_grp_presets = tk.Frame(gripper_box, bg=COLOR_BG_CARD)
        r_grp_presets.pack(fill=tk.X, pady=(0, 2))
        tk.Button(
            r_grp_presets, text="Abrir (30°)", bg="#15803d", fg="#ffffff",
            font=("Segoe UI", 8, "bold"), pady=4, bd=0, relief=tk.FLAT, cursor="hand2",
            command=lambda: self.send_gripper_angle(30.0)
        ).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 3))
        tk.Button(
            r_grp_presets, text="Cerrar (0°)", bg="#b91c1c", fg="#ffffff",
            font=("Segoe UI", 8, "bold"), pady=4, bd=0, relief=tk.FLAT, cursor="hand2",
            command=lambda: self.send_gripper_angle(0.0)
        ).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(3, 0))

        # --- PESTAÑA 2: LÍMITES, BACKLASH Y TORQUES ---
        lim_box = tk.Frame(tab_cfg, bg=COLOR_BG_CARD, padx=6, pady=5, highlightthickness=1, highlightbackground=COLOR_BORDER_FOCUS)
        lim_box.pack(fill=tk.X, pady=(0, 5))

        r_lim_header = tk.Frame(lim_box, bg=COLOR_BG_CARD)
        r_lim_header.pack(fill=tk.X)
        tk.Label(r_lim_header, text="Límites de Seguridad Articular", bg=COLOR_BG_CARD, fg=COLOR_AMBER_WARNING, font=("Segoe UI", 8, "bold")).pack(side=tk.LEFT)
        self.lbl_limits_status = tk.Label(r_lim_header, text="● Límites activos", bg=COLOR_BG_CARD, fg="#15803d", font=("Segoe UI", 7, "bold"))
        self.lbl_limits_status.pack(side=tk.RIGHT)

        self.ent_lim_min = []
        self.ent_lim_max = []
        lim_names = ["M1 Base:", "M2 Hombro:", "M3 Codo:"]
        for m_i in range(3):
            r_lim = tk.Frame(lim_box, bg=COLOR_BG_CARD)
            r_lim.pack(fill=tk.X, pady=1)
            tk.Label(r_lim, text=lim_names[m_i], width=11, anchor=tk.W, bg=COLOR_BG_CARD, fg="#0f172a", font=("Consolas", 8, "bold")).pack(side=tk.LEFT)
            tk.Label(r_lim, text="Min:", bg=COLOR_BG_CARD, fg="#64748b", font=("Segoe UI", 7)).pack(side=tk.LEFT)
            e_min = tk.Entry(r_lim, width=6, bg="#ffffff", fg="#0f172a", font=("Consolas", 8, "bold"), bd=1, relief=tk.SOLID)
            e_min.insert(0, f"{self.kin.limits[m_i][0]:.1f}")
            e_min.pack(side=tk.LEFT, padx=(2, 6))
            self.ent_lim_min.append(e_min)

            tk.Label(r_lim, text="Max:", bg=COLOR_BG_CARD, fg="#64748b", font=("Segoe UI", 7)).pack(side=tk.LEFT)
            e_max = tk.Entry(r_lim, width=6, bg="#ffffff", fg="#0f172a", font=("Consolas", 8, "bold"), bd=1, relief=tk.SOLID)
            e_max.insert(0, f"{self.kin.limits[m_i][1]:.1f}")
            e_max.pack(side=tk.LEFT, padx=2)
            self.ent_lim_max.append(e_max)

        r_nut = tk.Frame(lim_box, bg="#f1f5f9", padx=4, pady=2, highlightthickness=1, highlightbackground=COLOR_BORDER)
        r_nut.pack(fill=tk.X, pady=(3, 2))
        tk.Label(r_nut, text="Anticolisión M2-M3 (Tuerca):", bg="#f1f5f9", fg="#b45309", font=("Segoe UI", 7, "bold")).pack(side=tk.LEFT)
        self.lbl_nut_status = tk.Label(r_nut, text=f"ACTIVA (Min Codo ≥ {self.kin.limits[2][0]:.0f}°)", bg="#f1f5f9", fg="#15803d", font=("Consolas", 7, "bold"))
        self.lbl_nut_status.pack(side=tk.RIGHT)

        btn_apply_limits = tk.Button(
            lim_box, text="Aplicar Límites a NVS", bg="#1e40af", fg="#ffffff",
            activebackground="#0d9488", font=("Segoe UI", 8, "bold"), pady=2, bd=0, relief=tk.FLAT, cursor="hand2",
            command=self.apply_user_limits
        )
        btn_apply_limits.pack(fill=tk.X, pady=(3, 1))

        # Compensación de Backlash
        backlash_box = tk.Frame(tab_cfg, bg=COLOR_BG_CARD, padx=6, pady=5, highlightthickness=1, highlightbackground=COLOR_BORDER_FOCUS)
        backlash_box.pack(fill=tk.X, pady=(0, 5))

        r_b_hdr = tk.Frame(backlash_box, bg=COLOR_BG_CARD)
        r_b_hdr.pack(fill=tk.X)
        tk.Label(r_b_hdr, text="Compensación Backlash (31:1)", bg=COLOR_BG_CARD, fg="#0284c7", font=("Segoe UI", 8, "bold")).pack(side=tk.LEFT)
        self.lbl_backlash_status = tk.Label(r_b_hdr, text="○ DESACTIVADO", bg="#f1f5f9", fg="#64748b", font=("Segoe UI", 7, "bold"), padx=5, pady=1)
        self.lbl_backlash_status.pack(side=tk.RIGHT)

        self.ent_backlash_cw = []
        self.ent_backlash_ccw = []
        b_names = ["M1 Base:", "M2 Hombro:", "M3 Codo:"]
        for m_i in range(3):
            r_b = tk.Frame(backlash_box, bg=COLOR_BG_CARD)
            r_b.pack(fill=tk.X, pady=1)
            tk.Label(r_b, text=b_names[m_i], width=11, anchor=tk.W, bg=COLOR_BG_CARD, fg="#0f172a", font=("Consolas", 8, "bold")).pack(side=tk.LEFT)
            tk.Label(r_b, text="CW (+):", bg=COLOR_BG_CARD, fg="#0284c7", font=("Segoe UI", 7, "bold")).pack(side=tk.LEFT)
            e_cw = tk.Entry(r_b, width=5, bg="#ffffff", fg="#0f172a", font=("Consolas", 8, "bold"), bd=1, relief=tk.SOLID)
            e_cw.insert(0, f"{self.backlash_turns.get(f'm{m_i+1}_cw', 0.0):.2f}")
            e_cw.pack(side=tk.LEFT, padx=(2, 6))
            self.ent_backlash_cw.append(e_cw)

            tk.Label(r_b, text="CCW (-):", bg=COLOR_BG_CARD, fg="#d97706", font=("Segoe UI", 7, "bold")).pack(side=tk.LEFT)
            e_ccw = tk.Entry(r_b, width=5, bg="#ffffff", fg="#0f172a", font=("Consolas", 8, "bold"), bd=1, relief=tk.SOLID)
            e_ccw.insert(0, f"{self.backlash_turns.get(f'm{m_i+1}_ccw', 0.0):.2f}")
            e_ccw.pack(side=tk.LEFT, padx=2)
            self.ent_backlash_ccw.append(e_ccw)

        self.btn_toggle_backlash = tk.Button(
            backlash_box, text="○ ACTIVAR COMPENSACIÓN", bg="#475569", fg="#ffffff",
            activebackground="#334155", activeforeground="#ffffff",
            font=("Segoe UI", 8, "bold"), pady=3, bd=1, relief=tk.RAISED, cursor="hand2",
            command=self.toggle_backlash_manual
        )
        self.btn_toggle_backlash.pack(fill=tk.X, pady=(4, 2))

        btn_save_backlash = tk.Button(
            backlash_box, text="💾 Guardar Valores (6 Campos)", bg="#0284c7", fg="#ffffff",
            activebackground="#0369a1", font=("Segoe UI", 7, "bold"), pady=2, bd=0, relief=tk.FLAT, cursor="hand2",
            command=self.save_backlash_settings
        )
        btn_save_backlash.pack(fill=tk.X, pady=(1, 1))

        self.lbl_backlash_save_msg = tk.Label(backlash_box, text="", bg=COLOR_BG_CARD, font=("Segoe UI", 7, "bold"))
        self.lbl_backlash_save_msg.pack(anchor=tk.CENTER)

        self._update_backlash_button_ui()

        # Panel de Dinámica Lagrange-Euler (Torques en tiempo real)
        dyn_box = tk.Frame(tab_cfg, bg=COLOR_BG_CARD, padx=8, pady=5, highlightthickness=1, highlightbackground=COLOR_BORDER_FOCUS)
        dyn_box.pack(fill=tk.X, pady=(0, 2))

        tk.Label(dyn_box, text="Torques Lagrange-Euler G(q)", bg=COLOR_BG_CARD, fg=COLOR_AMBER_WARNING, font=("Segoe UI", 8, "bold")).pack(anchor=tk.W)
        self.lbl_torques = tk.Label(
            dyn_box,
            text="τ1 (Base): 0.000 N·m  |  τ2 (Hombro): 0.000 N·m  |  τ3 (Codo): 0.000 N·m",
            bg=COLOR_BG_CARD, fg="#0f172a", font=("Consolas", 7), justify=tk.LEFT
        )
        self.lbl_torques.pack(anchor=tk.W, pady=(1, 1))
        self.lbl_torque_warning = tk.Label(dyn_box, text="● Carga dentro del rango nominal", bg=COLOR_BG_CARD, fg=COLOR_GREEN_SUCCESS, font=("Segoe UI", 7))
        self.lbl_torque_warning.pack(anchor=tk.W)


# ==============================================================================
