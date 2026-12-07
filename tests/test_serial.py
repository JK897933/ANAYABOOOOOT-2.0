import serial

# Puerto y velocidad que usa el robot (cámbialos si tu configuración es distinta)
PORT = "COM6"
BAUDRATE = 115200

def main():
    try:
        ser = serial.Serial(PORT, BAUDRATE, timeout=1)
        print(f"✅ Puerto {PORT} abierto correctamente a {BAUDRATE} baudios")
        ser.close()
    except Exception as e:
        print(f"❌ No se pudo abrir {PORT}: {e}")

if __name__ == "__main__":
    main()
