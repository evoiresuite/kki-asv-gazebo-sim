"""Layout lapangan KKI 2026 ASV (1 lapangan 30x30 m), versi robot darat.
Origin (0,0) = pojok kiri bawah lapangan, x ke kanan, y ke atas. Satuan meter.
Arah putar: berlawanan jarum jam (CCW), merah di kiri jalur, hijau di kanan jalur.
Kalau Juknis bilang beda, ubah daftar PAIRS / urutan di mission.py.
"""
import math

FIELD = (30.0, 30.0)

# (merah, hijau) urut sesuai urutan dilewati robot
PAIRS = [
    ((24.3, 9.8),  (26.3, 9.8)),    # sisi kanan, naik
    ((23.3, 13.1), (25.3, 13.0)),
    ((24.7, 16.0), (26.7, 15.9)),
    ((18.2, 22.1), (18.2, 24.1)),   # sisi atas, ke kiri
    ((16.4, 22.1), (16.4, 24.1)),
    ((14.5, 22.1), (14.5, 24.1)),
    ((12.7, 22.1), (12.7, 24.1)),
    ((5.6, 18.1),  (3.6, 18.5)),    # sisi kiri, turun
    ((4.1, 15.0),  (2.1, 15.1)),
    ((4.0, 12.2),  (2.0, 11.9)),
]

BOX_BLUE = (5.3, 6.3)     # kotak biru (foto bawah air)
BOX_GREEN = (8.0, 3.3)    # kotak hijau (foto permukaan)
BOX_SIZE = 0.5

DOCK_WALL = (25.4, 2.4)   # dinding dermaga
DOCK_BALLS = [(25.1, 2.1), (25.1, 2.4), (25.1, 2.7)]  # 3 bola biru, jarak 30 cm

START_POSE = (25.0, 4.0, math.pi / 2)   # x, y, yaw


def gate_mid(pair):
    (rx, ry), (gx, gy) = pair
    return ((rx + gx) / 2, (ry + gy) / 2)


def all_markers():
    out = []
    for r, g in PAIRS:
        out += [r, g]
    return out


# ---- Misi: tiap segmen = (titik-titik lewat, pose berhenti, aksi) ----
# aksi: "photo_blue" / "photo_green" / "dock" / None
BLUE_STOP = (3.2, 6.3, 0.0)                 # menghadap timur ke kotak biru
GREEN_STOP = (8.0, 4.8, -math.pi / 2)       # menghadap selatan ke kotak hijau
DOCK_STOP = (24.6, 2.4, 0.0)

SEGMENTS = [
    ([START_POSE[:2]] + [gate_mid(p) for p in PAIRS] + [BLUE_STOP[:2]], BLUE_STOP, "photo_blue"),
    ([BLUE_STOP[:2], (3.3, 5.0), (5.5, 4.8), GREEN_STOP[:2]], GREEN_STOP, "photo_green"),
    ([GREEN_STOP[:2], (10.5, 3.0), (14.0, 2.0), (19.0, 1.8), (23.0, 2.4), DOCK_STOP[:2]], DOCK_STOP, "dock"),
]
