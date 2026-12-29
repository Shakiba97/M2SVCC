"""HRL architecture diagram for the repo README (Slides/HRL_diagram.png), same layout idea as
Slides/Diagram2.png: agent panel on the left, SUMO environment on the right.

Usage (needs matplotlib, PIL and the Lato font):
  python make_readme_diagram.py ../../Slides/HRL_diagram.png isec.png
where isec.png is the intersection picture cropped from Slides/Diagram2.png, box (1356, 526, 1850, 954)."""
import sys
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch
from matplotlib.colors import to_rgba
from PIL import Image
import numpy as np

plt.rcParams["font.family"] = "Lato"
OUT = sys.argv[1] if len(sys.argv) > 1 else "HRL_diagram.png"

# layout: agent panel [PX0, PR], its blocks [BX, BR]; environment panel [EX, EX + EW]
PX0, BX, BW = 0.35, 0.75, 5.0
BR = BX + BW
PR = BR + 0.4
EX, EW = BR + 2.35, 5.05
W, H = EX + EW + 0.35, 10.0

fig = plt.figure(figsize=(W, H), dpi=150)
ax = fig.add_axes([0, 0, 1, 1])
ax.set_xlim(0, W); ax.set_ylim(0, H); ax.axis("off")

PANEL = "#f3f3f3"; EDGE = "#9a9a9a"; INK = "#1f1f1f"; INK2 = "#555555"
ORANGE, PURPLE, GREEN, RED, BLUE = "#d9901a", "#6b4fb3", "#15866a", "#c9393b", "#2f6db5"
DARK = {PURPLE: "#46307f", RED: "#9b2324"}


def box(x, y, w, h, fc, ec=None, r=0.25, lw=1.5, z=2):
    p = FancyBboxPatch((x, y), w, h, boxstyle=f"round,pad=0,rounding_size={r}",
                       fc=fc, ec=ec or fc, lw=lw, zorder=z)
    ax.add_patch(p)
    return p


def arrow(x0, y0, x1, y1, color=INK, lw=3.2, label=None, lx=None, ly=None, ha="left", fs=15):
    a = FancyArrowPatch((x0, y0), (x1, y1), arrowstyle="-|>", mutation_scale=24, lw=lw,
                        color=color, zorder=5, shrinkA=0, shrinkB=0)
    ax.add_patch(a)
    if label:
        ax.text(lx, ly, label, fontsize=fs, color=INK, ha=ha, va="center", style="italic", zorder=6)


# ---------------------------------------------------------------- agent panel
box(PX0, 1.75, PR - PX0, 7.95, PANEL, EDGE, r=0.6, lw=1.6, z=1)
ax.text((PX0 + PR) / 2, 9.18, "Hierarchical RL Agent", fontsize=27, weight="bold", ha="center", va="center", color=INK)

# blocks, top to bottom; agents: solid colour, white text; supporting parts: tinted, coloured border
TOP, BH, GAP, BH_SIG = 8.65, 1.25, 0.40, 1.65
y_sig = TOP - BH_SIG
y_wm = y_sig - GAP - BH
y_cav = y_wm - GAP - BH
y_cbf = y_cav - GAP - BH

# signal agent (taller: title, subtitle and the action mask)
box(BX, y_sig, BW, BH_SIG, ORANGE, r=0.22)
ax.text(BX + 0.3, y_sig + 1.28, "Signal agent  ·  upper SAC", fontsize=19, weight="bold", color="white", va="center")
ax.text(BX + 0.3, y_sig + 0.86, "picks the next signal phase every 5 s", fontsize=15, color="white", va="center")
box(BX + 0.3, y_sig + 0.17, 3.75, 0.38, "#fbecc9", "#fbecc9", r=0.13, lw=1, z=3)
ax.text(BX + 0.3 + 3.75 / 2, y_sig + 0.36, "masked: min/max green, pedestrian clearance",
        fontsize=11.5, color="#6b4a08", va="center", ha="center", zorder=4)

rows = [  # y, colour, title, subtitle, agent?
    (y_wm, PURPLE, "World model", "predicts 3 windows ahead → a target per CAV", False),
    (y_cav, GREEN, "CAV agent  ·  lower SAC (shared)", "IDM + GLOSA + learned correction, every 0.5 s", True),
    (y_cbf, RED, "CBF safety filter", "red light & stopping distance (proven) · headway", False),
]
for y, c, t, s, agent in rows:
    if agent:
        box(BX, y, BW, BH, c, r=0.22)
        tc = sc = "white"
    else:
        box(BX, y, BW, BH, to_rgba(c, 0.16), c, r=0.22, lw=2.4)
        tc, sc = DARK[c], INK
    ax.text(BX + 0.3, y + BH * 0.67, t, fontsize=19, weight="bold", color=tc, va="center")
    ax.text(BX + 0.3, y + BH * 0.29, s, fontsize=15, color=sc, va="center")

# vertical flow arrows between the blocks
cx = BX + BW / 2
arrow(cx, y_sig, cx, y_wm + BH + 0.02, label="phase", lx=cx + 0.18, ly=y_sig - GAP / 2)
arrow(cx, y_wm, cx, y_cav + BH + 0.02, label="target position", lx=cx + 0.18, ly=y_wm - GAP / 2)
arrow(cx, y_cav, cx, y_cbf + BH + 0.02, label="acceleration", lx=cx + 0.18, ly=y_cav - GAP / 2)

# ---------------------------------------------------------- environment panel
box(EX, 1.75, EW, 7.95, PANEL, EDGE, r=0.6, lw=1.6, z=1)
ax.text(EX + EW / 2, 9.18, "Simulation Environment", fontsize=27, weight="bold", ha="center", va="center", color=INK)
ax.text(EX + EW / 2, 8.62, "SUMO single intersection", fontsize=16, ha="center", va="center", color=INK2)
img = np.asarray(Image.open(sys.argv[2] if len(sys.argv) > 2 else "isec.png").convert("RGB"))
ih, iw = img.shape[:2]
pw = EW - 0.7; ph = pw * ih / iw
ix0, iy0 = EX + 0.35, 4.05
ax.imshow(img, extent=(ix0, ix0 + pw, iy0, iy0 + ph), zorder=3, interpolation="lanczos")
ax.text(EX + EW / 2, 3.35, "cars · CAVs (electric and petrol)", fontsize=15, ha="center", color=INK)
ax.text(EX + EW / 2, 2.75, "pedestrians · cyclists", fontsize=15, ha="center", color=INK)

# ------------------------------------------------------------ loop arrows
mx = (EX + BR) / 2
arrow(EX, y_sig + 1.2, BR + 0.02, y_sig + 1.2, label="traffic state", lx=mx, ly=y_sig + 1.53, ha="center")
arrow(BR, y_sig + 0.55, EX, y_sig + 0.55, color=ORANGE, label="signal phase", lx=mx, ly=y_sig + 0.22, ha="center")
arrow(EX, y_cav + 0.62, BR + 0.02, y_cav + 0.62, label="CAV state", lx=mx, ly=y_cav + 0.95, ha="center")
arrow(BR, y_cbf + 0.62, EX, y_cbf + 0.62, color=RED, label="safe acceleration", lx=mx, ly=y_cbf + 0.95, ha="center")

# ---------------------------------------------------------------- learning strip
box(PX0, 0.25, EX + EW - PX0, 1.2, BLUE, r=0.3)
ax.text(0.75, 1.0, "Learning", fontsize=19, weight="bold", color="white", va="center")
ax.text(0.75, 0.6, "trained on 1,750 episodes of random car, pedestrian and cyclist demand", fontsize=14,
        color="white", va="center")
ax.text(EX - 0.55, 1.0, "signal reward: weighted delay of cars, pedestrians, cyclists", fontsize=14, color="white", va="center")
ax.text(EX - 0.55, 0.6, "CAV reward: energy, progress, safety", fontsize=14, color="white", va="center")

fig.savefig(OUT, dpi=150, facecolor="white")
print(OUT)
