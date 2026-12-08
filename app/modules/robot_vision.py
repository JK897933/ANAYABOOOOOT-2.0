"""Módulo de visión artificial por WebCam (OpenCV + BoardDetector + PieceDetector)."""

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

class RobotVisionMixin:
# ╔════════════════════════════════════════════════════════════════════════════╗
# ║ TEMA 5: VISIÓN ARTIFICIAL Y PROCESAMIENTO DE IMÁGENES (OPENCV)             ║
# ╚════════════════════════════════════════════════════════════════════════════╝
# ==============================================================================

    def toggle_camera(self):
        """Inicia o detiene la captura y análisis de video de la WebCam."""
        if not cv2:
            messagebox.showerror("Error", "OpenCV no está disponible en este entorno.")
            return

        if not self.camera_running:
            idx = int(self.combo_cam.get().split()[-1])
            opened_cap, used_backend = open_camera(idx)

            if opened_cap is None:
                messagebox.showerror(
                    "Error de Cámara",
                    f"No se pudo abrir la Cámara {idx} con ningún backend (DirectShow/MSMF/Auto).\n"
                    "Verifica que la cámara esté conectada y no esté siendo usada por otra aplicación."
                )
                return

            self.cap = opened_cap
            self.camera_running = True
            self.btn_camera.config(text="Detener VIDEO", bg=COLOR_RED_DANGER)
            self.lbl_vision_info.config(
                text=f"Visión: Cámara {idx} activa ({used_backend}).", fg=COLOR_GREEN_SUCCESS
            )
            self.camera_thread = threading.Thread(target=self.camera_loop, daemon=True)
            self.camera_thread.start()
        else:
            self.camera_running = False
            if self.cap:
                try:
                    self.cap.release()
                except Exception:
                    pass
                self.cap = None
            self.current_frame = None
            self.btn_camera.config(text="Iniciar Video", bg="#059669")
            self.lbl_vision_info.config(text="Visión: WebCam detenida.", fg=COLOR_TEXT_MUTED)

    def camera_loop(self):
        """
        Hilo en segundo plano usando BoardDetector (homografía 450x450) y
        PieceDetector (HSV + morfología + estabilización temporal) de Captura-de-imagen.
        """
        while self.camera_running and self.cap and self.cap.isOpened():
            ret, frame = self.cap.read()
            if not ret:
                time.sleep(0.03)
                continue

            if getattr(self, "var_cam_flip", None) and self.var_cam_flip.get():
                frame = cv2.flip(frame, 1)
            self.last_raw_bgr_frame = frame.copy()
            h, w, _ = frame.shape

            if self.board_detector.corners is None:
                self.board_detector.set_default_centered_roi(w, h, box_size=min(int(w * 0.58), h - 60))

            warped = self.board_detector.get_warped_board(frame)
            if warped is not None:
                _, stable_board = self.piece_detector.update_and_detect_board(warped)
            else:
                stable_board = [[EMPTY for _ in range(3)] for _ in range(3)]

            # Dibujar cuadrícula 3x3 proyectada por homografía
            self.board_detector.draw_board_overlay(frame, color=(0, 245, 212), thickness=2)

            vis = self.get_player_visuals()
            human_piece = vis["human_piece"]
            robot_piece = vis["robot_piece"]

            detected_cells = [0] * 9
            for r in range(3):
                for c in range(3):
                    idx = r * 3 + c
                    piece = stable_board[r][c]
                    quad = self.board_detector.get_cell_quad_in_frame(r, c)
                    cx = int(np.mean(quad[:, 0, 0]))
                    cy = int(np.mean(quad[:, 0, 1]))
                    if piece == human_piece:
                        detected_cells[idx] = 1
                        bgr = (0, 0, 255) if human_piece == GATO else (255, 160, 0)
                        cv2.putText(frame, f"{vis['human_sym']}(H)", (cx - 22, cy + 10), cv2.FONT_HERSHEY_SIMPLEX, 0.8, bgr, 2)
                    elif piece == robot_piece:
                        detected_cells[idx] = 2
                        bgr = (0, 0, 255) if robot_piece == GATO else (255, 160, 0)
                        cv2.putText(frame, f"{vis['robot_sym']}(R)", (cx - 22, cy + 10), cv2.FONT_HERSHEY_SIMPLEX, 0.8, bgr, 2)
                    else:
                        cv2.putText(frame, f"{idx+1}", (cx - 8, cy + 6), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (180, 180, 180), 1)

            # Dibujar puntos si está en calibración manual de 4 esquinas
            for i_pt, pt in enumerate(self.cam_manual_corners):
                cv2.circle(frame, (int(pt[0]), int(pt[1])), 6, (0, 255, 255), -1)
                cv2.putText(frame, f"E{i_pt+1}", (int(pt[0]) + 8, int(pt[1]) - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 2)

            # Disparo automático de jugada humana con protección contra mano y tiempo de espera configurable
            now_t = time.time()
            if (
                self.chk_auto_vision_var.get()
                and self.game_active
                and self.turn == "HUMANO"
                and not self.is_robot_busy
                and now_t >= getattr(self, "_vision_cooldown_until", 0.0)
            ):
                new_human_cells = [k for k in range(9) if detected_cells[k] == 1 and self.board[k] == 0]
                if len(new_human_cells) > 1:
                    # Varias casillas cubiertas a la vez: probablemente la mano sobre el tablero
                    self._vision_candidate_cell = None
                    cv2.rectangle(frame, (0, 0), (w, 34), (0, 140, 255), -1)
                    cv2.putText(
                        frame,
                        "MANO DETECTADA - Retira la mano del tablero",
                        (10, 23),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.6,
                        (255, 255, 255),
                        2,
                    )
                elif len(new_human_cells) == 1:
                    cand = new_human_cells[0]
                    if self._vision_candidate_cell != cand:
                        self._vision_candidate_cell = cand
                        self._vision_candidate_since = now_t
                    try:
                        delay_s = max(0.5, float(self.var_vision_delay_s.get()))
                    except Exception:
                        delay_s = 3.0
                    elapsed = now_t - self._vision_candidate_since
                    remaining = max(0.0, delay_s - elapsed)
                    if remaining > 0.0:
                        cv2.rectangle(frame, (0, 0), (w, 34), (30, 64, 175), -1)
                        cv2.putText(
                            frame,
                            f"Casilla {cand+1} detectada - Robot juega en {remaining:.1f}s...",
                            (10, 23),
                            cv2.FONT_HERSHEY_SIMPLEX,
                            0.55,
                            (255, 255, 255),
                            2,
                        )
                    else:
                        self._vision_candidate_cell = None
                        self._vision_cooldown_until = now_t + 2.0
                        self.after(0, lambda pos=cand: self.on_cell_clicked(pos))
                else:
                    self._vision_candidate_cell = None
            else:
                self._vision_candidate_cell = None

            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            self.current_frame = rgb
            time.sleep(0.03)

    def cam_auto_detect_board(self):
        if self.last_raw_bgr_frame is None:
            messagebox.showinfo("Cámara", "Inicia el video primero para detectar el tablero.")
            return
        if self.board_detector.auto_detect_board(self.last_raw_bgr_frame):
            self.board_detector.save_config()
            self.lbl_vision_info.config(text="Tablero detectado y guardado (board_config.json).", fg=COLOR_GREEN_SUCCESS)
        else:
            self.lbl_vision_info.config(text="No se detectó contorno cuadrado; usa '4 Esquinas'.", fg=COLOR_AMBER_WARNING)

    def cam_start_corners_calib(self):
        self.cam_calib_mode = "corners"
        self.cam_manual_corners = []
        self.lbl_vision_info.config(text="Haz clic en las 4 esquinas del tablero en el video.", fg=COLOR_CYAN_ACCENT)

    def cam_start_color_calib(self, piece_type):
        self.cam_calib_mode = f"color_{piece_type}"
        nombre = "Rojo ('X')" if piece_type == GATO else "Azul ('O')"
        self.lbl_vision_info.config(text=f"Haz clic sobre una ficha {nombre} en el video.", fg=COLOR_CYAN_ACCENT)

    def on_cam_canvas_click(self, event):
        if not self.camera_running or self.last_raw_bgr_frame is None or self.cam_calib_mode is None:
            return
        cw = max(1, self.canvas_cam.winfo_width())
        ch = max(1, self.canvas_cam.winfo_height())
        fh, fw = self.last_raw_bgr_frame.shape[:2]
        fx = int(event.x * fw / cw)
        fy = int(event.y * fh / ch)

        if self.cam_calib_mode == "corners":
            self.cam_manual_corners.append([fx, fy])
            if len(self.cam_manual_corners) >= 4:
                self.board_detector.set_corners(np.array(self.cam_manual_corners[:4], dtype="float32"))
                self.board_detector.save_config()
                self.cam_calib_mode = None
                self.cam_manual_corners = []
                self.lbl_vision_info.config(text="4 esquinas guardadas en board_config.json.", fg=COLOR_GREEN_SUCCESS)
            else:
                self.lbl_vision_info.config(text=f"Esquina {len(self.cam_manual_corners)}/4 marcada...", fg=COLOR_CYAN_ACCENT)
        elif self.cam_calib_mode in (f"color_{GATO}", f"color_{RATON}"):
            ptype = GATO if self.cam_calib_mode.endswith(GATO) else RATON
            hsv = cv2.cvtColor(self.last_raw_bgr_frame, cv2.COLOR_BGR2HSV)
            self.piece_detector.calibrate_color_at_point(hsv, fx, fy, ptype)
            self.cam_calib_mode = None
            nombre = "Rojo ('X')" if ptype == GATO else "Azul ('O')"
            self.lbl_vision_info.config(text=f"Color {nombre} calibrado en piece_config.json.", fg=COLOR_GREEN_SUCCESS)

    def update_video_canvas(self):
        """Actualiza el widget Canvas de Tkinter con el fotograma RGB en vivo."""
        if self.camera_running and self.current_frame is not None:
            try:
                cw = self.canvas_cam.winfo_width()
                ch = self.canvas_cam.winfo_height()
                if cw > 50 and ch > 50:
                    img = Image.fromarray(self.current_frame)
                    img = img.resize((cw, ch), Image.Resampling.BILINEAR)
                    self.photo_img = ImageTk.PhotoImage(image=img)
                    if getattr(self, "_cam_canvas_img_id", None) is None:
                        self._cam_canvas_img_id = self.canvas_cam.create_image(
                            0, 0, image=self.photo_img, anchor=tk.NW
                        )
                    else:
                        self.canvas_cam.itemconfig(self._cam_canvas_img_id, image=self.photo_img)
            except Exception:
                pass


# ==============================================================================
