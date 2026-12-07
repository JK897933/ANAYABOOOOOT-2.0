"""Utilidades compartidas de protocolo serial ($PKT...*CS) y detección de puertos ESP32-S3."""

from typing import List
try:
    import serial.tools.list_ports
except ImportError:
    serial = None


def calculate_checksum(payload: str) -> int:
    """Calcula el checksum XOR de 8 bits para las tramas $PKT."""
    cs = 0
    for ch in payload:
        cs ^= ord(ch)
    return cs


def build_packet(seq: int, motor_id: int, cmd: str, p1: float = 0.0, p2: float = 0.0, p3: float = 0.0) -> str:
    """Construye una trama serial lista para enviar al ESP32-S3."""
    payload = f"PKT,{seq},{motor_id},{cmd},{p1:.2f},{p2:.2f},{p3:.2f}"
    cs = calculate_checksum(payload)
    return f"${payload}*{cs:02X}\r\n"


def detect_esp32_ports() -> List[str]:
    """Devuelve puertos COM ordenados priorizando ESP32-S3 (VID 303A) y puertos USB no-Bluetooth."""
    if serial is None:
        return []
    comports = list(serial.tools.list_ports.comports())
    esp = [p.device for p in comports if "303A" in (p.hwid or "").upper() or "ESP32" in (p.description or "").upper()]
    usb = [p.device for p in comports if "USB" in (p.description or "").upper() and "BLUETOOTH" not in (p.description or "").upper() and p.device not in esp]
    rest = [p.device for p in comports if p.device not in esp and p.device not in usb]
    return esp + usb + rest
