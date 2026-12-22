"""One figure style for every README figure: white background, sans text, units on every axis, Okabe-Ito colours plus greys,
no top/right spines, labels outside the data, one legend strip per figure, bold panel letters."""
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
BLUE, ORANGE, GREEN, PURPLE, SKY, YELLOW, VERM = "#0072B2", "#E69F00", "#009E73", "#CC79A7", "#56B4E9", "#F0E442", "#D55E00"
INK, G1, G2, G3, G4 = "#1a1a1a", "#555555", "#8c8c8c", "#c8c8c8", "#ededed"
DRONE = [BLUE, VERM, PURPLE, "#8C6D1F"]      # drone 0..3 (green and orange are kept for people)
plt.rcParams.update({
    "font.family": "sans-serif", "font.sans-serif": ["Liberation Sans", "Arial", "Helvetica", "DejaVu Sans"],
    "font.size": 9, "axes.titlesize": 9, "axes.labelsize": 9, "xtick.labelsize": 8, "ytick.labelsize": 8, "legend.fontsize": 8.5,
    "axes.linewidth": 0.6, "xtick.major.width": 0.6, "ytick.major.width": 0.6, "xtick.major.size": 2.5, "ytick.major.size": 2.5,
    "axes.spines.top": False, "axes.spines.right": False, "axes.edgecolor": G1, "xtick.color": G1, "ytick.color": G1,
    "axes.labelcolor": INK, "text.color": INK, "axes.grid": False, "grid.color": G4, "grid.linewidth": 0.5, "axes.axisbelow": True,
    "legend.frameon": False, "lines.linewidth": 1.2, "savefig.dpi": 200, "figure.dpi": 100, "axes.titlelocation": "left",
    "figure.facecolor": "white", "axes.facecolor": "white"})


def letter(ax, s, dx=-0.02, dy=1.02):
    ax.text(dx, dy, f"({s})", transform=ax.transAxes, ha="right", va="bottom", fontsize=9, weight="bold")


def strip(fig, handles, ncol=None, y=0.0):
    return fig.legend(handles=handles, loc="upper center", bbox_to_anchor=(0.5, y), ncol=ncol or len(handles), frameon=False,
                      handlelength=1.6, columnspacing=1.4, borderaxespad=0)
