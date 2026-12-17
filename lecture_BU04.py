#!/usr/bin/env python3
"""
Visualisation radar temps réel MULTI-TAGS (Matplotlib) des trames PDOA BU04
- Gère automatiquement autant de Tags que vous en ajoutez sur l'Ancre
- Moyenne glissante sur 100 ms par Tag (sans les angles à 0)
- Couleur et légende distinctes par Tag (0x8834, 0x8835, etc.)
"""
import math
import struct
from collections import defaultdict
import serial
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

PORT = "/dev/ttyACM1"
FRAME_LEN = 31
PAYLOAD_LEN = 27
UPDATE_MS = 100          # Fenêtre d'accumulation et de mise à jour (100 ms)
MAX_DIST_CM = 100.0      # Rayon fixe du radar : 100 cm (1 m)
TAG_TIMEOUT_S = 2.0      # Efface un tag du radar s'il n'émet plus depuis 2 secondes

PALETTE = ["#ff4b4b", "#00ffcc", "#ffbe0b", "#3a86ff", "#ff006e", "#8ac926"]


def xor(data):
    x = 0
    for b in data:
        x ^= b
    return x


def decode(frame):
    """Décode une trame validée de 31 octets."""
    return {
        "sn": frame[2],
        "addr": struct.unpack_from("<H", frame, 3)[0],
        "angle": struct.unpack_from("<i", frame, 5)[0],      # degrés
        "distance": struct.unpack_from("<i", frame, 9)[0],   # cm
    }


def extract_frames(buf):
    """Extrait toutes les trames valides de `buf` (bytearray)."""
    frames = []
    while len(buf) >= FRAME_LEN:
        if (buf[0] == 0x2A and buf[1] == PAYLOAD_LEN and buf[30] == 0x23
                and xor(buf[2:29]) == buf[29]):
            frames.append(bytes(buf[:FRAME_LEN]))
            del buf[:FRAME_LEN]
        else:
            del buf[0]
    return frames


def main():
    ser = serial.Serial(PORT, 115200, timeout=0.01)
    ser.dtr = True
    ser.rts = True
    buf = bytearray()

    # Dictionnaires d'état par adresse courte de Tag (ex: 0x8834, 0x8835)
    tags_artists = {}     # addr -> (point, ligne, label_texte)
    last_angles = {}      # addr -> dernier angle valide en degrés
    last_seen = {}        # addr -> compteur de cycles d'inactivité

    plt.style.use("dark_background")
    fig = plt.figure(figsize=(10, 10))
    ax = fig.add_subplot(111, projection="polar")

    ax.set_theta_zero_location("N")
    ax.set_theta_direction(-1)
    ax.set_thetamin(-90)
    ax.set_thetamax(90)
    ax.set_ylim(0, MAX_DIST_CM)
    ax.set_yticks([20, 40, 60, 80, 100])
    ax.set_yticklabels(["20 cm", "40 cm", "60 cm", "80 cm", "100 cm"], fontsize=9, color="#8899a6")
    ax.grid(True, color="#2c3e50", linestyle="--")
    ax.set_title("Radar UWB BU04 Multi-Tags (Portée 1 m - Moyenne 100 ms)", pad=20, fontsize=13)

    texte_info = fig.text(
        0.5, 0.3, "En attente de trames...",
        ha="center", va="center", fontsize=10, fontweight="bold", family="monospace",
        bbox=dict(boxstyle="round,pad=0.6", facecolor="#1a252f", edgecolor="#00ffcc")
    )

    def get_or_create_tag(addr):
        if addr not in tags_artists:
            color = PALETTE[len(tags_artists) % len(PALETTE)]
            pt, = ax.plot([], [], "o", color=color, markersize=11, label=f"0x{addr:04x}")
            line, = ax.plot([], [], "--", color=color, linewidth=1.4, alpha=0.7)
            lbl = ax.text(0, 0, f"0x{addr:04x}", color=color, fontsize=9, fontweight="bold")
            tags_artists[addr] = (pt, line, lbl)
            ax.legend(loc="upper right", bbox_to_anchor=(1.12, 1.05), fontsize=9)
        return tags_artists[addr]

    def update(_frame_idx):
        nonlocal buf
        if ser.in_waiting > 0:
            buf += ser.read(ser.in_waiting)

        frames = extract_frames(buf)
        grouped = defaultdict(list)
        for f in frames:
            d = decode(f)
            grouped[d["addr"]].append(d)

        lignes_statut = []
        max_idle_cycles = int((TAG_TIMEOUT_S * 1000) / UPDATE_MS)

        # Mise à jour des tags actifs dans cette fenêtre de 100 ms
        for addr, items in sorted(grouped.items()):
            pt, line, lbl = get_or_create_tag(addr)
            last_seen[addr] = 0

            avg_dist = sum(d["distance"] for d in items) / len(items)
            valid_angles = [d["angle"] for d in items if d["angle"] != 0]

            if valid_angles:
                avg_angle = sum(valid_angles) / len(valid_angles)
                last_angles[addr] = avg_angle
            else:
                avg_angle = last_angles.get(addr, 0.0)

            display_dist = min(max(0.0, avg_dist), MAX_DIST_CM)
            angle_rad = math.radians(avg_angle)

            pt.set_data([angle_rad], [display_dist])
            line.set_data([0, angle_rad], [0, display_dist])
            lbl.set_position((angle_rad, min(display_dist + 6, MAX_DIST_CM)))
            lbl.set_visible(True)

            lignes_statut.append(
                f"Tag 0x{addr:04x} : {avg_dist:5.1f} cm | {avg_angle:+5.1f}° ({len(items)} trames)"
            )

        # Masque les tags devenus silencieux
        for addr in list(tags_artists.keys()):
            if addr not in grouped:
                last_seen[addr] = last_seen.get(addr, 0) + 1
                if last_seen[addr] > max_idle_cycles:
                    pt, line, lbl = tags_artists[addr]
                    pt.set_data([], [])
                    line.set_data([], [])
                    lbl.set_visible(False)

        if lignes_statut:
            texte_info.set_text("\n".join(lignes_statut))

        return [texte_info]

    ani = FuncAnimation(fig, update, interval=UPDATE_MS, blit=False, cache_frame_data=False)

    try:
        plt.subplots_adjust(bottom=0.22, top=0.90)
        plt.show()
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()


if __name__ == "__main__":
    main()
