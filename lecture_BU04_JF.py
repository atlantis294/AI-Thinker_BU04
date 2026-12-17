#!/usr/bin/env python3
"""
Lecture UART simple pour JF_firmware (BU04)
Format attendu : ID_LOCAL,ID_TAG,DISTANCE_M,ANGLE_DEG (ex: 0001,0002,0.85,+12.4)
"""
import serial

PORT = "/dev/ttyUSB0"  # Adapter selon votre port (/dev/ttyUSB0 ou /dev/ttyACM0)
BAUDRATE = 115200

def decode_ligne(ligne_bytes):
    """Décode une ligne CSV envoyée par le LOG() du firmware C."""
    try:
        texte = ligne_bytes.decode("ascii", errors="ignore").strip()
        if not texte:
            return None
        parties = texte.split(",")
    except Exception:
        return None

    if len(parties) != 5:
        return None

    try:
        src = parties[0]
        dest = parties[1]
        dist = float(parties[2])
        angle = float(parties[3])
        yaw = float(parties[4])
        return src, dest, dist, angle, yaw
    except ValueError:
        return None

def main():
    print(f"Ouverture du port {PORT} à {BAUDRATE} bauds...")
    ser = serial.Serial(PORT, BAUDRATE, timeout=0.1)
    ser.dtr = True
    ser.rts = True

    try:
        while True:
            raw_line = ser.readline()
            if not raw_line:
                print('Pas de ligne')
                continue

            resultat = decode_ligne(raw_line)
            if resultat:
                src, dest, dist, angle, yaw = resultat
                print(f"{src} {dest} {dist:6.2f} m {angle:3.0f}° {yaw:3.0f}°")
            else:
                brute = raw_line.decode("ascii", errors="ignore").strip()
                if brute:
                    print(f"{brute}")

    except KeyboardInterrupt:
        print("\nArrêt de la lecture.")
    finally:
        ser.close()

if __name__ == "__main__":
    main()
