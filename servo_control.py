"""servo_control.py
Programa independiente para controlar únicamente el efector final (servo SG90 en GPIO 7).

Uso:
    python servo_control.py --angle <grados> [--port COM6]
    python servo_control.py                  (modo interactivo)
"""

import argparse
import sys
import time
import serial


def calculate_checksum(payload: str) -> int:
    cs = 0
    for ch in payload:
        cs ^= ord(ch)
    return cs


def build_gripper_command(angle: float) -> str:
    angle = max(0.0, min(180.0, angle))
    payload = f"PKT,1,0,GRIPPER_ANG,{angle:.2f},0.0,0.0"
    cs = calculate_checksum(payload)
    return f"${payload}*{cs:02X}\r\n"


def send_angle(ser: serial.Serial, angle: float) -> None:
    if not (0.0 <= angle <= 180.0):
        print("Error: el ángulo debe estar entre 0° y 180°.")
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
    parser.add_argument("--port", type=str, default="COM6", help="Puerto COM (por defecto COM6)")
    args = parser.parse_args()

    try:
        ser = serial.Serial(args.port, 115200, timeout=1)
    except serial.SerialException as e:
        sys.exit(f"No se pudo abrir {args.port}: {e}")

    try:
        if args.angle is not None:
            send_angle(ser, args.angle)
        else:
            print(f"Conectado a {args.port}. Ingresa ángulo (0-180) o 'q' para salir.")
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
