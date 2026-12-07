#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Calibrador de Casillas y Ajuste de Cinemática Inversa (Teach-In 1:1) — Programa Principal.
Sus funciones están modularizadas en `app/modules/`:
  - kinematics.py        : Motor cinemático FK / IK
  - calibrador_serial.py : Comunicación serial, switches Home y jogging
  - calibrador_ui.py     : Interfaz gráfica, ajuste IK y tour de verificación
"""

import os
import sys
import queue
import threading
import tkinter as tk

_ROOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _ROOT_DIR not in sys.path:
    sys.path.insert(0, _ROOT_DIR)

from app.modules.constants import *
from app.modules.kinematics import KinematicsEngine
from app.modules.calibrador_serial import CalibradorSerialMixin
from app.modules.calibrador_ui import CalibradorUIMixin


class CalibradorCasillasApp(CalibradorSerialMixin, CalibradorUIMixin, tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("Calibrador de Casillas y Ajuste de Cinemática Inversa — Robot 3 GDL (UPA)")
        self.geometry("1100x780")
        self.minsize(980, 700)
        self.configure(bg=COLOR_BG_MAIN)

        # Rutas de archivos (carpeta config/ y docs/ en la raíz del proyecto)
        _root_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        if _root_dir not in sys.path:
            sys.path.insert(0, _root_dir)
        from libs.paths import ROBOT_CONFIG_FILE, CALIBRATED_CELLS_FILE, PDF_TEMPLATE_FILE
        self.base_dir = _root_dir
        self.config_path = ROBOT_CONFIG_FILE
        self.calib_path = CALIBRATED_CELLS_FILE
        self.pdf_template_path = PDF_TEMPLATE_FILE

        # Cargar configuración del robot
        self.robot_config = self.load_config()
        self.active_profile = self.robot_config.get("current_profile", "Prueba 3")
        prof = self.robot_config.get("profiles", {}).get(self.active_profile, {})

        geom = prof.get("geometry", {})
        self.kin = KinematicsEngine(
            d1=geom.get("d1", 10.0),
            a1=geom.get("a1", 11.0),
            a2=geom.get("a2", 22.0),
            a3=geom.get("a3", 22.0)
        )

        lims = prof.get("limits", {})
        self.kin.limits = [
            (float(lims.get("m1", [-60.0, 60.0])[0]), float(lims.get("m1", [-60.0, 60.0])[1])),
            (float(lims.get("m2", [-60.0, 60.0])[0]), float(lims.get("m2", [-60.0, 60.0])[1])),
            (float(lims.get("m3", [-115.0, 5.0])[0]), float(lims.get("m3", [-115.0, 5.0])[1]))
        ]

        # Estado Serial y Encoders
        self.serial_port = None
        self.serial_running = False
        self._user_disconnected = True
        self._last_port = None
        self._serial_lock = threading.Lock()
        self._tx_queue = queue.Queue(maxsize=128)
        self.tx_thread = None
        self.current_angles = [0.0, 0.0, 0.0]
        self.target_angles = [0.0, 0.0, 0.0]
        self.pkt_seq = 0
        self.motors_free_state = True
        self.gripper_state = False
        self.gripper_open_deg = 40.0
        self.gripper_close_deg = 0.0
        self.current_gripper_deg = 40.0

        # Datos de Casillas Calibradas (1..9 + Dispensador)
        self.calibrated_cells = self.load_calibrated_cells()

        # Control de Tour de Verificación
        self.tour_active = False

        # Construir Interfaz
        self.setup_ui()
        self.refresh_ports()
        self.update_cells_display()
        self.animate_loop()

    # --------------------------------------------------------------------------
    # CARGA Y GUARDADO DE ARCHIVOS
    # --------------------------------------------------------------------------


if __name__ == "__main__":
    app = CalibradorCasillasApp()
    app.mainloop()
