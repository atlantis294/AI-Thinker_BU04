#!/usr/bin/env python3

import serial
import math
import threading
import time
from collections import deque

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.ticker import NullFormatter

# ----------------------------------------------------------------------------
# PARAMÈTRES
# ----------------------------------------------------------------------------
PORT = "/dev/ttyUSB0"      # adapter selon votre port (/dev/ttyUSB0 ou /dev/ttyACM0)
BAUDRATE = 115200
SMOOTH = 5                 # nombre de mesures moyennées pour la position affichée
STALE_S = 3.0              # un point sans nouvelle mesure disparaît après ce délai (s)
R_MIN = 1.0                # portée minimale affichée (m)
SOURCE_FILTER = None       # ex. "0001" pour ne garder que les mesures faites par cette carte
LOG_SERIAL = True          # affiche chaque trame série reçue / décodée dans la console


# ----------------------------------------------------------------------------
# LECTURE ET DÉCODAGE
# ----------------------------------------------------------------------------
def decode_ligne(ligne_bytes):
    """Décode une ligne CSV envoyée par uart_print() du firmware C."""
    texte = ligne_bytes.decode("ascii", errors="ignore").strip()
    parties = texte.split(",")
    if len(parties) not in (4, 5):
        return None
    try:
        src, dest = parties[0].strip(), parties[1].strip()
        int(src, 16)
        int(dest, 16)
        dist = float(parties[2])
        angle = float(parties[3])
        yaw = float(parties[4]) if len(parties) == 5 else 0.0
    except ValueError:
        return None
    return src, dest, dist, angle, yaw


def alpha_rad(angle_deg, yaw_deg):
    """Angle de tracé : alpha = pi/2 + yaw - theta."""
    return math.pi / 2 + math.radians(yaw_deg) - math.radians(angle_deg)


def ingest(tags, lock, src, dest, dist, angle, yaw, t=None):
    """Range une mesure (instant, distance, alpha) dans la file de la paire src>dest."""
    if SOURCE_FILTER and src != SOURCE_FILTER:
        return
    t = time.time() if t is None else t
    with lock:
        tags.setdefault(f"{src}>{dest}", deque(maxlen=200)).append(
            (t, dist, alpha_rad(angle, yaw), dest)
        )


def reader(ser, tags, lock, stop):
    """Thread de lecture série."""
    while not stop.is_set():
        try:
            raw = ser.readline()
        except Exception as exc: 
            return
        if not raw:
            continue

        res = decode_ligne(raw)
        if res:
            src, dest, dist, angle, yaw = res
            if LOG_SERIAL:
                filtered = " (filtré)" if (SOURCE_FILTER and src != SOURCE_FILTER) else ""
                print(
                    f"{src} -> {dest} | d={dist:.2f} m | "
                    f"angle={angle:3.0f}° | yaw={yaw:3.0f}°{filtered}"
                )
            ingest(tags, lock, *res)


# ----------------------------------------------------------------------------
# RADAR
# ----------------------------------------------------------------------------
def ring_step(rmax):
    for s in (0.25, 0.5, 1, 2, 5, 10):
        if rmax / s <= 6:
            return s
    return 10


def mean_polar(samples):
    """Distance moyenne et angle moyen (moyenne circulaire : pas de saut à ±180°)."""
    d = sum(s[1] for s in samples) / len(samples)
    sin_m = sum(math.sin(s[2]) for s in samples) / len(samples)
    cos_m = sum(math.cos(s[2]) for s in samples) / len(samples)
    return d, math.atan2(sin_m, cos_m)


def build_radar(tags, lock):
    fig = plt.figure(figsize=(12, 12))
    ax = fig.add_subplot(111, projection="polar")
    ax.set_autoscale_on(False)          # la portée est pilotée par update()
    ax.xaxis.set_major_formatter(NullFormatter())  # pas de graduations d'angle

    dots = {}
    labels = {}

    def update(_frame):
        now = time.time()
        with lock:
            snap = {k: list(q)[-SMOOTH:] for k, q in tags.items()}

        pos = {}
        dest_names = {}
        for key, samples in snap.items():
            if samples and now - samples[-1][0] <= STALE_S:
                d, alpha = mean_polar(samples)
                pos[key] = (d, alpha)
                dest_names[key] = samples[-1][3]

        rmax = max(
            [R_MIN] + [d * 1.15 for d, _ in pos.values()]
        )
        step = ring_step(rmax)
        ticks = [i * step for i in range(1, int(rmax / step + 1e-9) + 1)]
        ax.set_ylim(0, rmax)
        ax.set_rticks(ticks)
        ax.set_yticklabels([f"{r:g} m" for r in ticks])

        for key in snap:
            if key not in dots:
                (dots[key],) = ax.plot([], [], "o", ms=10)
                labels[key] = ax.text(
                    0, 0, "", fontsize=9, fontweight="bold",
                    ha="center", va="bottom",
                    bbox=dict(boxstyle="round,pad=0.15", fc="white", ec="none", alpha=0.75),
                )

            if key in pos:
                d, alpha = pos[key]
                dest = dest_names[key]
                dots[key].set_data([alpha], [d])
                dots[key].set_visible(True)

                # Petit décalage radial pour éviter que le texte ne recouvre le point
                r_offset = max(rmax * 0.04, 0.05)
                labels[key].set_position((alpha, d + r_offset))
                labels[key].set_text(dest)
                labels[key].set_visible(True)
            else:
                dots[key].set_visible(False)
                labels[key].set_visible(False)

        return list(dots.values()) + list(labels.values())

    return fig, update


def main():
    ser = serial.Serial(PORT, BAUDRATE, timeout=0.1)
    ser.dtr = True
    ser.rts = True

    tags, lock, stop = {}, threading.Lock(), threading.Event()
    thread = threading.Thread(target=reader, args=(ser, tags, lock, stop), daemon=True)
    thread.start()

    fig, update = build_radar(tags, lock)
    anim = FuncAnimation(fig, update, interval=100, cache_frame_data=False)  # noqa: F841
    try:
        plt.show()
    except KeyboardInterrupt:
        stop.set()
        thread.join(timeout=1)
        ser.close()


if __name__ == "__main__":
    main()
