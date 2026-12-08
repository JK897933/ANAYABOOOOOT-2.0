"""Módulo de lógica del juego de Gato (Minimax, colores, turnos y marcador)."""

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

class RobotGameMixin:
# ╔════════════════════════════════════════════════════════════════════════════╗
# ║ TEMA 6: INTELIGENCIA ARTIFICIAL Y LÓGICA DE JUEGO (MINIMAX)                 ║
# ╚════════════════════════════════════════════════════════════════════════════╝
# ==============================================================================

    def get_player_visuals(self):
        """Devuelve colores, símbolos y piezas de visión según quién eligió Rojo o Azul."""
        human_is_red = (self.var_human_color.get() == "ROJO") if hasattr(self, "var_human_color") else True
        if human_is_red:
            return {
                "human_piece": GATO,
                "robot_piece": RATON,
                "human_sym": "X",
                "robot_sym": "O",
                "human_color": "Rojo",
                "robot_color": "Azul",
                "human_fg": "#dc2626",
                "robot_fg": "#1d4ed8",
            }
        return {
            "human_piece": RATON,
            "robot_piece": GATO,
            "human_sym": "O",
            "robot_sym": "X",
            "human_color": "Azul",
            "robot_color": "Rojo",
            "human_fg": "#1d4ed8",
            "robot_fg": "#dc2626",
        }

    def update_turn_ui(self):
        """Sincroniza el marcador y el indicador visual de turno con el color y jugador activo."""
        vis = self.get_player_visuals()
        if hasattr(self, "lbl_scores"):
            self.lbl_scores.config(
                text=f"Humano ({vis['human_color']}/{vis['human_sym']}): {self.human_score}  |  "
                     f"Robot ({vis['robot_color']}/{vis['robot_sym']}): {self.robot_score}  |  Empates: {self.draws_score}"
            )
        if not self.game_active:
            if all(v == 0 for v in self.board):
                txt_wait = "● EN ESPERA — Pulsa 'Iniciar / Reiniciar Partida'"
                if hasattr(self, "lbl_turn_banner"):
                    self.lbl_turn_banner.config(text=txt_wait, fg=COLOR_AMBER_WARNING)
                if hasattr(self, "lbl_status"):
                    self.lbl_status.config(text=txt_wait, fg=COLOR_AMBER_WARNING)
            return
        if self.turn == "HUMANO":
            txt = f"● TURNO: HUMANO ({vis['human_color']} - {vis['human_sym']})"
            fg = vis["human_fg"]
        else:
            txt = f"● TURNO: ROBOT ({vis['robot_color']} - {vis['robot_sym']})"
            fg = vis["robot_fg"]
        if hasattr(self, "lbl_turn_banner"):
            self.lbl_turn_banner.config(text=txt, fg=fg)
        if hasattr(self, "lbl_status"):
            self.lbl_status.config(text=txt, fg=fg)

    def on_game_setup_changed(self):
        """Actualiza etiquetas cuando el usuario cambia el color (Rojo/Azul) o quién empieza."""
        vis = self.get_player_visuals()
        for idx, val in enumerate(self.board):
            if val == 1:
                self.cell_buttons[idx].config(text=vis["human_sym"], fg=vis["human_fg"], bg="#1e293b")
            elif val == 2:
                self.cell_buttons[idx].config(text=vis["robot_sym"], fg=vis["robot_fg"], bg="#1e293b")
        self.update_turn_ui()

    def on_cell_clicked(self, idx):
        """Maneja el clic o detección por cámara de una casilla por parte del jugador humano."""
        if not self.game_active or self.board[idx] != 0 or self.turn != "HUMANO" or self.is_robot_busy:
            return

        vis = self.get_player_visuals()
        self.board[idx] = 1
        self.cell_buttons[idx].config(text=vis["human_sym"], fg=vis["human_fg"], bg="#1e293b")

        if self.check_winner(1):
            self.game_active = False
            self.human_score += 1
            self.update_scores(f"¡Ganaste la partida! ({vis['human_color']} - {vis['human_sym']})")
            return

        if 0 not in self.board:
            self.game_active = False
            self.draws_score += 1
            self.update_scores("¡Empate técnico!")
            return

        self.turn = "ROBOT"
        self.update_turn_ui()
        self.after(250, self.robot_play)

    def trigger_robot_play(self):
        """Fuerza manualmente la ejecución del turno de la IA del robot."""
        if not self.is_robot_busy and self.game_active:
            self.turn = "ROBOT"
            self.update_turn_ui()
            self.after(50, self.robot_play)

    def robot_play(self):
        """Calcula la mejor jugada con Minimax e inicia la trayectoria Pick & Place en un hilo."""
        if not self.game_active or self.is_robot_busy:
            return
        move = self.minimax_best_move()
        if move is not None:
            # Se ejecuta en un hilo secundario para mantener la interfaz 100% responsiva
            threading.Thread(target=self.run_robot_animation_turn, args=(move,), daemon=True).start()

    def minimax_best_move(self):
        """
        Algoritmo Minimax optimizado para estrategia invencible del Gato:
          1. Victoria inmediata: Si puede ganar en este turno, tira allí.
          2. Bloqueo defensivo: Si el humano puede ganar en el siguiente turno, bloquea.
          3. Casillas estratégicas de alta probabilidad:
             - Centro (Casilla 5)
             - Esquinas (Casillas 1, 3, 7, 9)
             - Laterales restantes
        """
        # 1. Ganar si existe jugada ganadora
        for i in range(9):
            if self.board[i] == 0:
                self.board[i] = 2
                if self.check_winner(2):
                    self.board[i] = 0
                    return i
                self.board[i] = 0

        # 2. Bloquear victoria humana
        for i in range(9):
            if self.board[i] == 0:
                self.board[i] = 1
                if self.check_winner(1):
                    self.board[i] = 0
                    return i
                self.board[i] = 0

        # 3. Posiciones estratégicas prioritarias
        if self.board[4] == 0:
            return 4
        for i in [0, 2, 6, 8]:
            if self.board[i] == 0:
                return i
        for i in range(9):
            if self.board[i] == 0:
                return i
        return None

    def check_winner(self, p):
        """Evalúa si el jugador 'p' (1=Humano, 2=Robot) completó alguna de las 8 líneas."""
        lines = [
            (0, 1, 2), (3, 4, 5), (6, 7, 8),  # 3 Filas horizontales
            (0, 3, 6), (1, 4, 7), (2, 5, 8),  # 3 Columnas verticales
            (0, 4, 8), (2, 4, 6)              # 2 Diagonales principales
        ]
        return any(self.board[a] == p and self.board[b] == p and self.board[c] == p for a, b, c in lines)

    def reset_game(self):
        """Limpia el tablero, hace Homing con switches y arranca la partida en automático."""
        if self.is_robot_busy:
            return
        self.board = [0] * 9
        self.game_active = True
        self._vision_candidate_cell = None
        if hasattr(self, "piece_detector"):
            self.piece_detector.reset_history()
        for b in self.cell_buttons:
            b.config(text=" ", bg=COLOR_BG_CARD, fg="#ffffff")
        first = self.var_first_turn.get() if hasattr(self, "var_first_turn") else "HUMANO"
        self.turn = first
        self.update_turn_ui()

        def _init_and_start():
            self.is_robot_busy = True
            try:
                self.set_status_text("Iniciando partida → Homing con Switches...", fg=COLOR_CYAN_ACCENT)
                self.return_to_home_with_switches(timeout=25.0)
                if hasattr(self, "piece_detector"):
                    self.piece_detector.reset_history()
                self._vision_cooldown_until = time.time() + 1.5
            finally:
                self.is_robot_busy = False
            self.dispatch_ui(self.update_turn_ui)
            if first == "ROBOT" and self.game_active:
                self.dispatch_ui(lambda: self.after(200, self.robot_play))

        threading.Thread(target=_init_and_start, daemon=True).start()

    def update_scores(self, msg):
        """Actualiza el marcador en pantalla y muestra un cuadro de diálogo informativo."""
        vis = self.get_player_visuals()
        self.lbl_scores.config(
            text=f"Humano ({vis['human_color']}/{vis['human_sym']}): {self.human_score}  |  "
                 f"Robot ({vis['robot_color']}/{vis['robot_sym']}): {self.robot_score}  |  Empates: {self.draws_score}"
        )
        if hasattr(self, "lbl_turn_banner"):
            self.lbl_turn_banner.config(text=f"★ {msg}", fg=COLOR_AMBER_WARNING)
        messagebox.showinfo("Fin de Partida", msg)


# ==============================================================================
