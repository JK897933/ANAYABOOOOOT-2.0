"""Rutas centralizadas del proyecto Robot 3 GDL (funcionan desde cualquier subcarpeta)."""

import os

ROOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
APP_DIR = os.path.join(ROOT_DIR, "app")
LIBS_DIR = os.path.join(ROOT_DIR, "libs")
TESTS_DIR = os.path.join(ROOT_DIR, "tests")
CONFIG_DIR = os.path.join(ROOT_DIR, "config")
DOCS_DIR = os.path.join(ROOT_DIR, "docs")
ASSETS_DIR = os.path.join(ROOT_DIR, "assets")
FIRMWARE_BIN_DIR = os.path.join(ROOT_DIR, "firmware_bin")

ROBOT_CONFIG_FILE = os.path.join(CONFIG_DIR, "robot_config.json")
CALIBRATED_CELLS_FILE = os.path.join(CONFIG_DIR, "casillas_calibradas.json")
BOARD_CONFIG_FILE = os.path.join(CONFIG_DIR, "board_config.json")
PIECE_CONFIG_FILE = os.path.join(CONFIG_DIR, "piece_config.json")
PDF_TEMPLATE_FILE = os.path.join(DOCS_DIR, "Plantilla_Gato_Escala_1a1.pdf")
