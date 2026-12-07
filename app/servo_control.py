"""servo_control.py
Programa independiente para controlar únicamente el efector final (servo SG90 en GPIO 7).

Uso:
    python servo_control.py --angle <grados> [--port COM6]
    python servo_control.py                  (modo interactivo)
"""

import argparse
import os
import sys
import time
import serial

_ROOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _ROOT_DIR not in sys.path:
    sys.path.insert(0, _ROOT_DIR)

from app.modules.serial_protocol import build_packet, detect_esp32_ports


def detect_esp32_port() -> str:
    ports = detect_esp32_ports()
    return ports[0] if ports else "COM12"


def build_gripper_command(angle: float) -> str:
    angle = max(0.0, min(50.0, angle))
    return build_packet(1, 0, "GRIPPER_ANG", angle, 0.0, 0.0)


def send_angle(ser: serial.Serial, angle: float) -> None:
    if not (0.0 <= angle <= 50.0):
        print("Error: el ángulo seguro de la pinza debe estar entre 0° y 50°.")
        return
    cmd = build_gripper_command(angle)
    ser.write(cmd.encode("utf-8"))
    print(f"Enviado: {cmd.strip()}")
    time.sleep(0.1)
    while ser.in_waiting:
        line = ser.readline().decode("utf-8", errors="ignore").strip()
        if line:
            print(f"ESP32: {line}")


def main():
    parser = argparse.ArgumentParser(description="Control exclusivo del efector final (SG90).")
    parser.add_argument("--angle", type=float, default=None, help="Ángulo del servo (0 a 180 grados)")
    parser.add_argument("--port", type=str, default=None, help="Puerto COM (auto-detecta ESP32-S3 si se omite)")
    parser.add_argument("--cli", action="store_true", help="Usar modo consola interactiva en lugar de ventana gráfica")
    args = parser.parse_args()

    # Si se ejecuta sin argumentos y no se pidió --cli, abrir la interfaz gráfica de prueba de servo
    if args.angle is None and not args.cli:
        import os
        _root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        if _root not in sys.path:
            sys.path.insert(0, _root)
        from app.gui_efector import EfectorGUI
        app = EfectorGUI()
        app.mainloop()
        return

    port = args.port or detect_esp32_port()
    try:
        ser = serial.Serial(port, 115200, timeout=1)
    except serial.SerialException as e:
        sys.exit(f"No se pudo abrir {port}: {e}")

    try:
        if args.angle is not None:
            send_angle(ser, args.angle)
        else:
            print(f"Conectado a {port}. Ingresa ángulo (0-180) o 'q' para salir.")
            while True:
                val = input("Ángulo (°): ").strip()
                if val.lower() in ("q", "salir", "exit"):
                    break
                try:
                    send_angle(ser, float(val))
                except ValueError:
                    print("Ingresa un número válido entre 0 y 180.")
    finally:
        ser.close()


if __name__ == "__main__":
    main()
