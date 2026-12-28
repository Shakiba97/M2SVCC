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
PX0, BX, BW = 0.35, 1.0, 6.45
BR = BX + BW
PR = BR + 0.65
EX, EW = BR + 2.35, 5.05
W, H = EX + EW + 0.35, 10.0
fig = plt.figure(figsize=(W, H), dpi=150)
ax = fig.add_axes([0, 0, 1, 1])
ax.set_xlim(0, W); ax.set_ylim(0, H); ax.axis("off")

PANEL = "#f3f3f3"; EDGE = "#9a9a9a"; INK = "#1f1f1f"; INK2 = "#555555"
ORANGE, PURPLE, GREEN, RED, BLUE = "#d9901a", "#6b4fb3", "#15866a", "#c9393b", "#2f6db5"


def box(x, y, w, h, fc, ec=None, r=0.25, lw=1.5, z=2):
    p = FancyBboxPatch((x, y), w, h, boxstyle=f"round,pad=0,rounding_size={r}",
                       fc=fc, ec=ec or fc, lw=lw, zorder=z)
    ax.add_patch(p)
    return p


def arrow(x0, y0, x1, y1, color=INK, lw=3.2, label=None, lx=None, ly=None, ha="left", conn="arc3", fs=15):
    a = FancyArrowPatch((x0, y0), (x1, y1), arrowstyle="-|>", mutation_scale=24, lw=lw,
                        color=color, connectionstyle=conn, zorder=5, shrinkA=0, shrinkB=0)
    ax.add_patch(a)
    if label:
        ax.text(lx, ly, label, fontsize=fs, color=INK, ha=ha, va="center", style="italic", zorder=6)


# ---------------------------------------------------------------- agent panel
box(PX0, 1.75, PR - PX0, 7.95, PANEL, EDGE, r=0.6, lw=1.6, z=1)
ax.text((PX0 + PR) / 2, 9.18, "Hierarchical RL Agent", fontsize=27, weight="bold", ha="center", va="center", color=INK)

BH = 1.32
# agents: solid colour, white text; supporting parts (world model, filter): tinted, coloured border
rows = [  # y, colour, title, subtitle, agent?
    (7.25, ORANGE, "Signal agent  ·  upper SAC", "picks the next signal phase every 5 s", True),
    (5.45, PURPLE, "World model", "predicts the next 3 signal windows → a target for every CAV", False),
    (3.65, GREEN, "CAV agent  ·  lower SAC, shared by all CAVs", "IDM + GLOSA reference + learned correction, every 0.5 s", True),
    (1.98, RED, "CBF safety filter", "red light & stopping distance (proven safe) · headway", False),
]
DARK = {PURPLE: "#46307f", RED: "#9b2324"}
for y, c, t, s, agent in rows:
    if agent:
        box(BX, y, BW, BH, c, r=0.22)
        tc = sc = "white"
    else:
        box(BX, y, BW, BH, to_rgba(c, 0.16), c, r=0.22, lw=2.4)
        tc, sc = DARK[c], INK
    ax.text(BX + 0.3, y + BH * 0.66, t, fontsize=19, weight="bold", color=tc, va="center")
    ax.text(BX + 0.3, y + BH * 0.28, s, fontsize=15, color=sc, va="center")

# action mask chip inside the signal agent box
box(BR - 2.95, 7.25 + BH * 0.66 - 0.21, 2.8, 0.42, "#fbecc9", "#fbecc9", r=0.14, lw=1, z=3)
ax.text(BR - 2.95 + 1.4, 7.25 + BH * 0.66, "masked: min/max green, ped. clearance",
        fontsize=11, color="#6b4a08", va="center", ha="center", zorder=4)

# vertical flow arrows between the blocks
cx = BX + BW / 2
arrow(cx, 7.25, cx, 5.45 + BH + 0.02, label="phase", lx=cx + 0.18, ly=7.0)
arrow(cx, 5.45, cx, 3.65 + BH + 0.02, label="target position", lx=cx + 0.18, ly=5.2)
arrow(cx, 3.65, cx, 1.98 + BH + 0.02, label="acceleration", lx=cx + 0.18, ly=3.4)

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
# observations: environment -> agent (top)
arrow(EX, 8.05, BR + 0.02, 8.05, label="traffic state", lx=(EX + BR) / 2, ly=8.38, ha="center")
# signal phase: agent -> environment
arrow(BR, 7.55, EX, 7.55, color=ORANGE, label="signal phase", lx=(EX + BR) / 2, ly=7.22, ha="center")
# safe acceleration: filter -> environment
arrow(BR, 2.64, EX, 2.64, color=RED, label="safe acceleration", lx=(EX + BR) / 2, ly=2.97, ha="center")
# CAV state into the lower level
arrow(EX, 4.3, BR + 0.02, 4.3, label="CAV state", lx=(EX + BR) / 2, ly=4.63, ha="center")

# ---------------------------------------------------------------- learning strip
box(PX0, 0.25, EX + EW - PX0, 1.2, BLUE, r=0.3)
ax.text(0.75, 1.0, "Learning", fontsize=19, weight="bold", color="white", va="center")
ax.text(0.75, 0.6, "trained on 1,750 episodes of randomly sampled car, pedestrian and cyclist demand", fontsize=14,
        color="white", va="center")
ax.text(8.55, 1.0, "signal reward: weighted delay of cars, pedestrians, cyclists", fontsize=14, color="white", va="center")
ax.text(8.55, 0.6, "CAV reward: energy, progress, safety", fontsize=14, color="white", va="center")

fig.savefig(OUT, dpi=150, facecolor="white")
print(OUT)
