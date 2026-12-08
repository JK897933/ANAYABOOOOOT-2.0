"""tests/test_switches.py
Monitor gráfico en vivo para comprobar los 3 switches de límite (M1 GPIO 18, M2 GPIO 21, M3 GPIO 38).
Presiona cada switch a mano y verifica que cambie de LIBRE (0) a PRESIONADO (1).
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

from app.modules.serial_protocol import detect_esp32_ports


class SwitchTesterGUI(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("Comprobador de Switches de Límite (M1 / M2 / M3)")
        self.geometry("520x320")
        self.resizable(False, False)
        self.configure(bg="#f1f5f9")

        self.ser = None
        self.running = False
        self.cards = []
        self._build_ui()
        self.refresh_ports()
        self.protocol("WM_DELETE_WINDOW", self.on_close)

    def _build_ui(self):
        top = tk.Frame(self, bg="#ffffff", padx=12, pady=10, highlightthickness=1, highlightbackground="#cbd5e1")
        top.pack(fill=tk.X, padx=12, pady=(12, 8))

        tk.Label(top, text="Puerto ESP32:", bg="#ffffff", font=("Segoe UI", 9, "bold")).pack(side=tk.LEFT)
        self.port_var = tk.StringVar()
        self.combo = ttk.Combobox(top, textvariable=self.port_var, width=10, state="readonly")
        self.combo.pack(side=tk.LEFT, padx=6)
        tk.Button(top, text="↻", command=self.refresh_ports, bg="#e2e8f0", relief=tk.FLAT, padx=6).pack(side=tk.LEFT, padx=(0, 6))
        self.btn_conn = tk.Button(top, text="Conectar", command=self.toggle_conn, bg="#1e40af", fg="#ffffff",
                                  font=("Segoe UI", 9, "bold"), relief=tk.FLAT, padx=12)
        self.btn_conn.pack(side=tk.LEFT)
        self.lbl_st = tk.Label(top, text="● DESCONECTADO", bg="#ffffff", fg="#b91c1c", font=("Segoe UI", 9, "bold"))
        self.lbl_st.pack(side=tk.RIGHT)

        grid = tk.Frame(self, bg="#f1f5f9")
        grid.pack(fill=tk.BOTH, expand=True, padx=12, pady=6)

        specs = [
            ("M1 — Base", "GPIO 18 (COM→GND, NO→18)"),
            ("M2 — Hombro", "GPIO 21 (COM→GND, NO→21)"),
            ("M3 — Codo", "GPIO 38 (COM→GND, NO→38)"),
        ]
        for idx, (title, pin_txt) in enumerate(specs):
            card = tk.Frame(grid, bg="#ffffff", padx=10, pady=12, highlightthickness=2, highlightbackground="#cbd5e1")
            card.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=4)
            tk.Label(card, text=title, bg="#ffffff", fg="#0f172a", font=("Segoe UI", 10, "bold")).pack()
            tk.Label(card, text=pin_txt, bg="#ffffff", fg="#475569", font=("Consolas", 8)).pack(pady=(2, 8))
            lbl_val = tk.Label(card, text="0 — LIBRE", bg="#e2e8f0", fg="#334155",
                               font=("Segoe UI", 11, "bold"), pady=10, width=14)
            lbl_val.pack(fill=tk.X)
            self.cards.append((card, lbl_val))

        self.lbl_hint = tk.Label(
            self,
            text="Presiona cada microswitch a mano: debe pasar de 0 (LIBRE) a 1 (PRESIONADO).\n"
                 "Si marca 1 sin tocarlo, revisa que esté conectado en pin NO (no NC) y sin corto a GND.",
            bg="#f1f5f9", fg="#334155", font=("Segoe UI", 8), justify=tk.CENTER
        )
        self.lbl_hint.pack(pady=(4, 10))

    def refresh_ports(self):
        ports = detect_esp32_ports()
        self.combo["values"] = ports
        if ports:
            self.port_var.set(ports[0])

    def toggle_conn(self):
        if self.running:
            self.running = False
            if self.ser and self.ser.is_open:
                self.ser.close()
            self.btn_conn.config(text="Conectar", bg="#1e40af")
            self.lbl_st.config(text="● DESCONECTADO", fg="#b91c1c")
        else:
            port = self.port_var.get()
            if not port:
                messagebox.showwarning("Puerto", "Selecciona un puerto COM.")
                return
            try:
                self.ser = serial.Serial(port, 115200, timeout=0.25)
                self.running = True
                self.btn_conn.config(text="Desconectar", bg="#b91c1c")
                self.lbl_st.config(text=f"● {port}", fg="#15803d")
                threading.Thread(target=self._rx_loop, daemon=True).start()
            except Exception as e:
                messagebox.showerror("Error", f"No se pudo abrir {port}:\n{e}")

    def _rx_loop(self):
        while self.running and self.ser and self.ser.is_open:
            try:
                line = self.ser.readline().decode("utf-8", errors="ignore").strip()
                if line.startswith("$SW,") and "*" in line:
                    parts = line[1:line.rfind("*")].split(",")
                    if len(parts) >= 4:
                        vals = [int(parts[1]), int(parts[2]), int(parts[3])]
                        self.after(0, lambda v=vals: self._update_cards(v))
            except Exception:
                time.sleep(0.05)

    def _update_cards(self, vals):
        for i, v in enumerate(vals):
            card, lbl = self.cards[i]
            if v:
                card.config(highlightbackground="#15803d")
                lbl.config(text="1 — PRESIONADO", bg="#dcfce7", fg="#15803d")
            else:
                card.config(highlightbackground="#cbd5e1")
                lbl.config(text="0 — LIBRE", bg="#e2e8f0", fg="#334155")

    def on_close(self):
        self.running = False
        if self.ser and self.ser.is_open:
            self.ser.close()
        self.destroy()


if __name__ == "__main__":
    app = SwitchTesterGUI()
    app.mainloop()
