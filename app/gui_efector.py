"""gui_efector.py
Interfaz gráfica dedicada exclusivamente al control del efector final (Servo SG90 en GPIO 7).
Muestra la posición actual y permite enviar actualizaciones de ángulo (0° a 180°) vía COM.
"""

import os
import sys
import threading
import time
import tkinter as tk
from tkinter import ttk, messagebox
import serial

_ROOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _ROOT_DIR not in sys.path:
    sys.path.insert(0, _ROOT_DIR)

from app.modules.serial_protocol import build_packet, detect_esp32_ports


class EfectorGUI(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("Control de Efector Final (SG90 - GPIO 7)")
        self.geometry("480x500")
        self.resizable(False, False)
        self.configure(bg="#f1f5f9")

        self.ser = None
        self.running = False
        self.pkt_seq = 0
        self.current_angle = 30.0
        self.gripper_active = False

        self._build_ui()
        self.refresh_ports()
        self.protocol("WM_DELETE_WINDOW", self.on_close)

    def _build_ui(self):
        # Barra de conexión
        conn_frame = tk.LabelFrame(self, text="Conexión Serial", bg="#ffffff", fg="#0f172a", font=("Segoe UI", 9, "bold"), padx=10, pady=8)
        conn_frame.pack(fill=tk.X, padx=12, pady=(10, 6))

        tk.Label(conn_frame, text="Puerto:", bg="#ffffff", font=("Segoe UI", 9)).pack(side=tk.LEFT)
        self.port_var = tk.StringVar(value="COM6")
        self.port_combo = ttk.Combobox(conn_frame, textvariable=self.port_var, width=10, state="readonly")
        self.port_combo.pack(side=tk.LEFT, padx=6)

        tk.Button(conn_frame, text="↻", command=self.refresh_ports, bg="#e2e8f0", relief=tk.FLAT, padx=6, cursor="hand2").pack(side=tk.LEFT, padx=(0, 6))

        self.btn_connect = tk.Button(conn_frame, text="Conectar", command=self.toggle_connection, bg="#1e40af", fg="#ffffff", font=("Segoe UI", 9, "bold"), relief=tk.FLAT, padx=12, cursor="hand2")
        self.btn_connect.pack(side=tk.LEFT)

        self.lbl_status = tk.Label(conn_frame, text="● DESCONECTADO", bg="#ffffff", fg="#b91c1c", font=("Segoe UI", 9, "bold"))
        self.lbl_status.pack(side=tk.RIGHT)

        # Posición actual
        pos_frame = tk.LabelFrame(self, text="Posición Actual del Efector", bg="#ffffff", fg="#0f172a", font=("Segoe UI", 9, "bold"), padx=10, pady=10)
        pos_frame.pack(fill=tk.X, padx=12, pady=6)

        self.lbl_pos = tk.Label(pos_frame, text="30.0°", bg="#ffffff", fg="#1e40af", font=("Segoe UI", 28, "bold"))
        self.lbl_pos.pack()

        self.lbl_state = tk.Label(pos_frame, text="Estado: ABIERTA (OFF)", bg="#ffffff", fg="#475569", font=("Segoe UI", 10, "bold"))
        self.lbl_state.pack(pady=(2, 0))

        # Control de actualización
        ctrl_frame = tk.LabelFrame(self, text="Enviar Actualización", bg="#ffffff", fg="#0f172a", font=("Segoe UI", 9, "bold"), padx=10, pady=10)
        ctrl_frame.pack(fill=tk.X, padx=12, pady=6)

        self.angle_var = tk.DoubleVar(value=30.0)
        self.slider = tk.Scale(
            ctrl_frame, from_=0, to=50, orient=tk.HORIZONTAL,
            variable=self.angle_var, resolution=1.0, length=420,
            bg="#ffffff", highlightthickness=0, font=("Segoe UI", 9)
        )
        self.slider.pack(pady=(0, 8))

        entry_row = tk.Frame(ctrl_frame, bg="#ffffff")
        entry_row.pack(fill=tk.X, pady=(0, 8))

        tk.Label(entry_row, text="Ángulo (°):", bg="#ffffff", font=("Segoe UI", 9)).pack(side=tk.LEFT)
        self.entry_angle = tk.Entry(entry_row, width=10, font=("Segoe UI", 10))
        self.entry_angle.insert(0, "30.0")
        self.entry_angle.pack(side=tk.LEFT, padx=8)
        self.entry_angle.bind("<Return>", lambda e: self.send_from_entry())

        tk.Button(
            entry_row, text="Enviar Actualización", command=self.send_from_entry,
            bg="#15803d", fg="#ffffff", font=("Segoe UI", 9, "bold"), relief=tk.FLAT, padx=12, pady=4, cursor="hand2"
        ).pack(side=tk.LEFT, padx=4)

        tk.Button(
            entry_row, text="Enviar Slider", command=lambda: self.send_angle(self.angle_var.get()),
            bg="#0284c7", fg="#ffffff", font=("Segoe UI", 9, "bold"), relief=tk.FLAT, padx=10, pady=4, cursor="hand2"
        ).pack(side=tk.RIGHT)

        # Botones rápidos
        quick_row = tk.Frame(ctrl_frame, bg="#ffffff")
        quick_row.pack(fill=tk.X, pady=(4, 0))
        for label, ang, color in [
            ("Cerrar (0°)", 0.0, "#b91c1c"),
            ("20°", 20.0, "#475569"),
            ("Abrir (30°)", 30.0, "#15803d"),
            ("40°", 40.0, "#0284c7"),
            ("Máx (50°)", 50.0, "#b45309"),
        ]:
            tk.Button(
                quick_row, text=label, command=lambda a=ang: self.send_angle(a),
                bg=color, fg="#ffffff", font=("Segoe UI", 8, "bold"), relief=tk.FLAT, padx=8, pady=5, cursor="hand2"
            ).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=2)

        tk.Button(
            ctrl_frame, text="▶ Barrido Test Servo (0° ↔ 30°)", command=self.run_sweep_test,
            bg="#7c3aed", fg="#ffffff", font=("Segoe UI", 8, "bold"), relief=tk.FLAT, padx=8, pady=5, cursor="hand2"
        ).pack(fill=tk.X, pady=(6, 0))

        # Log serial
        log_frame = tk.LabelFrame(self, text="Registro Serial", bg="#ffffff", fg="#0f172a", font=("Segoe UI", 9, "bold"), padx=8, pady=6)
        log_frame.pack(fill=tk.BOTH, expand=True, padx=12, pady=(6, 12))

        self.txt_log = tk.Text(log_frame, height=6, bg="#0f172a", fg="#e2e8f0", font=("Consolas", 8), state=tk.DISABLED)
        self.txt_log.pack(fill=tk.BOTH, expand=True)

    def log(self, msg: str):
        def _append():
            self.txt_log.config(state=tk.NORMAL)
            self.txt_log.insert(tk.END, msg + "\n")
            self.txt_log.see(tk.END)
            self.txt_log.config(state=tk.DISABLED)
        self.after(0, _append)

    def refresh_ports(self):
        ports = detect_esp32_ports()
        if ports:
            self.port_var.set(ports[0])
        self.port_combo["values"] = ports

    def run_sweep_test(self):
        if not (self.running and self.ser and self.ser.is_open):
            messagebox.showwarning("Sin conexión", "Conecta primero la ESP32.")
            return
        def _sweep():
            for ang in (0.0, 30.0, 0.0, 30.0):
                if not self.running:
                    break
                self.after(0, lambda a=ang: self.send_angle(a))
                time.sleep(0.9)
        threading.Thread(target=_sweep, daemon=True).start()

    def toggle_connection(self):
        if self.running:
            self.disconnect()
        else:
            self.connect()

    def connect(self):
        port = self.port_var.get()
        if not port:
            messagebox.showwarning("Puerto", "Selecciona un puerto COM.")
            return
        try:
            self.ser = serial.Serial(port, 115200, timeout=0.2)
            self.running = True
            self.btn_connect.config(text="Desconectar", bg="#b91c1c")
            self.lbl_status.config(text="● CONECTADO", fg="#15803d")
            self.log(f"Conectado a {port} @ 115200")
            threading.Thread(target=self._read_loop, daemon=True).start()
        except serial.SerialException as e:
            messagebox.showerror("Error de Conexión", f"No se pudo abrir {port}:\n{e}")

    def disconnect(self):
        self.running = False
        if self.ser and self.ser.is_open:
            try:
                self.ser.close()
            except Exception:
                pass
        self.btn_connect.config(text="Conectar", bg="#1e40af")
        self.lbl_status.config(text="● DESCONECTADO", fg="#b91c1c")
        self.log("Desconectado.")

    def _read_loop(self):
        while self.running and self.ser and self.ser.is_open:
            try:
                raw = self.ser.readline()
                if not raw:
                    continue
                line = raw.decode("utf-8", errors="ignore").strip()
                if not line:
                    continue
                if line.startswith("$TEL3,"):
                    parts = line.split("*")[0].split(",")
                    if len(parts) >= 11:
                        active = (parts[10] == "1")
                        self.gripper_active = active
                        self.after(0, lambda a=active: self.lbl_state.config(
                            text=f"Estado: {'CERRADA (ON)' if a else 'ABIERTA (OFF)'}",
                            fg="#b91c1c" if a else "#15803d"
                        ))
                elif line.startswith(("$TEL,", "$ENC,", "$ENC_INFO,", "$SW,", "---", "M1(", "M2(", "M3(")):
                    continue
                else:
                    self.log(f"ESP32: {line}")
            except Exception:
                time.sleep(0.05)

    def send_from_entry(self):
        try:
            val = float(self.entry_angle.get())
        except ValueError:
            messagebox.showwarning("Valor inválido", "Ingresa un número entre 0 y 180.")
            return
        self.send_angle(val)

    def send_angle(self, angle: float):
        if not (0.0 <= angle <= 50.0):
            messagebox.showwarning("Fuera de rango seguro", "El ángulo seguro de la pinza debe estar entre 0° y 50° (protección mecánica).")
            return
        if not (self.running and self.ser and self.ser.is_open):
            messagebox.showwarning("Sin conexión", "Conecta primero la ESP32.")
            return

        self.pkt_seq = (self.pkt_seq + 1) % 10000
        frame = build_packet(self.pkt_seq, 0, "GRIPPER_ANG", angle, 0.0, 0.0)

        try:
            self.ser.write(frame.encode("utf-8"))
            self.current_angle = angle
            self.angle_var.set(angle)
            self.entry_angle.delete(0, tk.END)
            self.entry_angle.insert(0, f"{angle:.1f}")
            self.lbl_pos.config(text=f"{angle:.1f}°")
            self.log(f"TX: {frame.strip()}")
        except Exception as e:
            self.log(f"Error TX: {e}")

    def on_close(self):
        self.disconnect()
        self.destroy()


if __name__ == "__main__":
    app = EfectorGUI()
    app.mainloop()
