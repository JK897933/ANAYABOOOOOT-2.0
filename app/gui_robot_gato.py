"""
Robot 3 GDL MK2 Jugador de Gato — Programa Principal.
La lógica y funciones están modularizadas en `app/modules/`:
  - constants.py       : Paleta de colores y constantes mecánicas
  - kinematics.py      : Cinemática directa/inversa y torques Lagrange-Euler
  - robot_serial.py    : Protocolo serial con ESP32-S3
  - robot_vision.py    : Visión artificial (OpenCV + protección mano + espera)
  - robot_game.py      : Lógica del juego de Gato (Minimax, colores y turnos)
  - robot_motion.py    : Control cartesiano, backlash, switches Home y Pick & Place
  - robot_sim3d.py     : Simulación 3D interactiva y gauges analógicos
  - robot_ui.py        : Construcción de la interfaz principal (3 paneles)
  - robot_modals.py    : Bucle de animación, perfiles, asistente y modales
"""

import os
import sys
import math
import queue
import threading
import time
import tkinter as tk

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    serial = None

_ROOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _ROOT_DIR not in sys.path:
    sys.path.insert(0, _ROOT_DIR)

from libs.board_detector import BoardDetector
from libs.piece_detector import PieceDetector
from libs.paths import (
    ROBOT_CONFIG_FILE,
    BOARD_CONFIG_FILE,
    PIECE_CONFIG_FILE,
)
from app.modules.constants import *
from app.modules.kinematics import RobotMK2Kinematics
from app.modules.robot_serial import RobotSerialMixin
from app.modules.robot_vision import RobotVisionMixin
from app.modules.robot_game import RobotGameMixin
from app.modules.robot_motion import RobotMotionMixin
from app.modules.robot_sim3d import RobotSim3DMixin
from app.modules.robot_ui import RobotUIMixin
from app.modules.robot_modals import RobotModalsMixin


class Robot3GDLGatoVisionController(
    RobotSerialMixin,
    RobotVisionMixin,
    RobotGameMixin,
    RobotMotionMixin,
    RobotSim3DMixin,
    RobotUIMixin,
    RobotModalsMixin,
    tk.Tk,
):
    """Controlador principal del Robot 3 GDL MK2 (ensambla los módulos de `app/modules/`)."""

    def __init__(self):
        super().__init__()

        # Configuración básica de la ventana principal adaptada a la resolución de pantalla
        self.title("Controlador Cinemático & Jugador de Gato Robot MK2 (3 GDL) | UPA")
        screen_w = self.winfo_screenwidth()
        screen_h = self.winfo_screenheight()
        init_w = min(1400, max(1080, screen_w - 40))
        init_h = min(900, max(640, screen_h - 60))
        self.geometry(f"{init_w}x{init_h}")
        self.minsize(980, 560)
        try:
            self.state('zoomed')
        except Exception:
            pass
        self.configure(bg=COLOR_BG_MAIN)

        # Instancia del modelo cinemático analítico
        self.kin = RobotMK2Kinematics()

        # Comunicación Serial con ESP32 y control de tasa en tiempo real
        self.serial_port = None
        self.running = False
        self.reader_thread = None
        self.writer_thread = None
        self._tx_queue = queue.Queue(maxsize=128)
        self.pkt_seq = 200
        self._last_slider_tx_time = 0.0
        self._slider_tx_pending = False
        self.lbl_slider_min = []
        self.lbl_slider_max = []
        self.preset_btn_list = []

        # Estado cinemático del manipulador
        self.current_angles = [0.0, 0.0, 0.0]  # [J1, J2, J3] actuales (reales o simulados)
        self.target_angles  = [0.0, 0.0, 0.0]  # [J1, J2, J3] consignas objetivo
        self.speeds_hz      = [0, 0, 0]        # Frecuencias de micropasos por articulación
        self.gripper_state  = False            # False: Desactivado / True: Sujetando ficha
        self.var_human_color = tk.StringVar(value="ROJO")   # "ROJO" o "AZUL"
        self.var_first_turn  = tk.StringVar(value="HUMANO") # "HUMANO" o "ROBOT"
        self.var_vision_delay_s = tk.DoubleVar(value=3.0)   # Segundos de espera antes de confirmar jugada
        self._vision_candidate_cell = None
        self._vision_candidate_since = 0.0
        self._vision_cooldown_until = 0.0
        self._homing_done_event = threading.Event()
        self._homing_last_ok = False

        # Estado de conexión y salud de los 3 encoders AS5600
        self.encoder_status = [
            {"connected": False, "magnet": False, "raw": 0, "msg": "Esperando..."}
            for _ in range(3)
        ]
        self.last_encoder_valid_time = [time.time(), time.time(), time.time()]
        self.encoder_badge_labels = []
        self.encoder_raw_labels = []

        # Sistema Gestor de Posición Cero y Home de Trabajo Natural:
        # Home de reposo óptimo en el centro del espacio de trabajo del MK2:
        # X=55.0cm, Y=0.0cm, Z=10.0cm (articulaciones hombro ~48.1°, codo ~48.1°)
        self.HOME_X = 55.0
        self.HOME_Y = 0.0
        self.HOME_Z = 10.0
        self.zero_modal_shown = True
        self.zero_calibrated = True
        self.motors_free_state = False

        # Sistema de Coordenadas: Origen (0,0,0) absoluto en el centro de la base
        # X: Adelante (+) / Atrás (-)
        # Y: Izquierda (+) / Derecha (-)
        # Z: Arriba (+) / Abajo (-) con Base a Z=0, Hombro a Z=18.0cm
        self.coord_mode_relative = False
        self.cart_x = 45.0
        self.cart_y = 0.0
        self.cart_z = 15.0
        self.last_ik_error_pos = 0.0

        # Compensación de Holgura / Juego Mecánico (Backlash en vueltas extras motor NEMA 17)
        self.backlash_active = False
        self.var_backlash_enable = tk.BooleanVar(value=False)
        self.backlash_turns = {
            "m1_cw": 0.0, "m1_ccw": 0.0,
            "m2_cw": 0.0, "m2_ccw": 0.0,
            "m3_cw": 0.0, "m3_ccw": 0.0
        }
        self.last_nominal_target = [0.0, 0.0, 0.0]
        self.last_backlash_offset = [0.0, 0.0, 0.0]
        self.encoder_info_deg = [0.0, 0.0, 0.0]
        self.limit_switches = [0, 0, 0]

        # Disposición espacial de las 9 casillas del tablero de Gato y Dispensador
        # Calculadas automáticamente en la zona segura libre de colisión de tuerca M2-M3
        self.board_center_x = 48.0
        self.recalculate_board_cells()

        # Estado del Juego de Gato (0=Vacío, 1=Humano 'X', 2=Robot 'O')
        self.board = [0] * 9
        self.game_active = False
        self.turn = "HUMANO"
        self.human_score = 0
        self.robot_score = 0
        self.draws_score = 0

        # Visión Artificial por WebCam (OpenCV - Captura-de-imagen)
        self.cap = None
        self.camera_running = False
        self.camera_thread = None
        self.current_frame = None
        self.last_raw_bgr_frame = None
        self.last_detected_board = [0] * 9
        self.detection_stability_count = 0
        self.board_detector = BoardDetector(warped_size=450, config_file=BOARD_CONFIG_FILE)
        self.piece_detector = PieceDetector(config_file=PIECE_CONFIG_FILE)
        self.cam_calib_mode = None  # None, 'corners', 'color_G', 'color_R'
        self.cam_manual_corners = []

        # Variables de la Cámara 3D Interactiva & Animación
        # Ajustado a la perspectiva física real del usuario en su mesa (laptop a la izq, robot a la der)
        self.cam_yaw = math.radians(-70.0)     # Ángulo horizontal POV usuario (-70°)
        self.cam_pitch = math.radians(22.0)    # Inclinación visual natural (22°)
        self.cam_zoom = 1.05                   # Zoom óptimo
        self.cam_last_x = 0
        self.cam_last_y = 0
        self.is_robot_busy = False             # Bloqueo durante trayectoria de pick & place
        self.ui_queue = queue.Queue()          # Cola segura para sincronizar eventos con Tkinter

        # Secuencia automatizada de Casillas 1 a 9
        self.tour_active = False
        self.active_tour_cell = None
        self.cell_buttons = []

        # Configuración persistente del robot y perfiles guardados
        self.config_file_path = ROBOT_CONFIG_FILE
        self.robot_config = self.load_robot_config_file()
        self.active_profile_name = self.robot_config.get("current_profile", "Robot MK2 Gato 31:1 (Predeterminado)")

        # Construcción de la interfaz y arranque del bucle
        self.setup_ui()
        self.refresh_ports()
        self.apply_robot_profile(self.active_profile_name, silent=True)
        self.adapt_cells_to_current_limits(show_msg=False)
        self.animate()
        self.after(200, self.auto_connect_if_usb)
        # Lanzamiento del Asistente de Inicio solo si no está calibrado
        if not self.zero_calibrated:
            self.after(350, self.show_startup_robot_wizard)

    def auto_connect_if_usb(self):
        """Conecta automáticamente si detecta un puerto USB nativo del ESP32-S3."""
        if not serial or self.running:
            return
        for p in serial.tools.list_ports.comports():
            hwid = (p.hwid or "").upper()
            desc = (p.description or "").upper()
            if "303A" in hwid or ("USB" in desc and "BLUETOOTH" not in desc):
                self.combo_ports.set(p.device)
                self.toggle_connection()
                break




if __name__ == "__main__":
    app = Robot3GDLGatoVisionController()
    app.mainloop()
