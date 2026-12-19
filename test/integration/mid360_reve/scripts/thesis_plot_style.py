#!/usr/bin/env python3
"""Global plotting style configuration for Chinese engineering Master's thesis figures.

Design standards:
- Pure white background, closed black axis box, inward ticks, subtle dashed grid.
- Chinese text in Songti (宋体); English/numbers in Times New Roman (or metric-compatible
  Liberation Serif / STIXGeneral on Linux); mathematical variables in STIX math font.
- Semantic academic palette:
    * Original FAST-LIO2 : deep navy blue solid line (#1B3B6F)
    * Proposed method    : vermilion orange-red dashed line (#D94E28)
    * Reference / GT     : black solid line (#1A1A1A)
- A4 Master's thesis text width (~148 mm) so figures insert at 1:1 scale with crisp typography.
- Exports PDF (vector), SVG (vector), and 600 DPI PNG simultaneously.
- Supports bilingual switching: lang="zh" (default) or lang="en".
"""

import os
from typing import Dict, Iterable, Optional, Sequence, Tuple

import matplotlib
try:
    import cairo  # noqa: F401
    matplotlib.use("cairo")
except ImportError:
    matplotlib.use("Agg")
import matplotlib.font_manager as fm
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties

MM_TO_IN = 1.0 / 25.4
A4_TEXT_WIDTH_MM = 150.0
FIG_FULL_W = 148.0 * MM_TO_IN   # ~5.83 in (standard A4 full text width)
FIG_HALF_W = 72.0 * MM_TO_IN    # ~2.83 in (half width)

# Preferred font fallback chains (checked dynamically against system fonts)
SONGTI_CANDIDATES: Tuple[str, ...] = (
    "SimSun",
    "Songti SC",
    "Noto Serif CJK SC",
    "Noto Serif CJK JP",
    "AR PL UMing CN",
    "STSong",
)

LATIN_SERIF_CANDIDATES: Tuple[str, ...] = (
    "Times New Roman",
    "Liberation Serif",
    "Nimbus Roman",
    "STIXGeneral",
    "DejaVu Serif",
)

# Unified academic color & line-style specification
THESIS_STYLE: Dict[str, Dict] = {
    # Primary comparison methods
    "fastlio2": {
        "color": "#1B3F6B",      # Deep academic navy blue (matches thesis figs)
        "linestyle": "-",
        "linewidth": 1.30,
    },
    "proposed": {
        "color": "#C0451E",      # Academic brick red (matches thesis figs)
        "linestyle": "--",
        "linewidth": 1.30,
        "dashes": (4.0, 1.8),
    },
    "reference": {
        "color": "#1A1A1A",      # Solid black (reference / ground truth)
        "linestyle": "-",
        "linewidth": 1.05,
    },
    "radar_obs": {
        "color": "#333333",      # Charcoal dots for sparse radar Doppler samples
        "marker": "o",
        "s": 7.0,
        "alpha": 0.50,
        "edgecolors": "none",
        "zorder": 2,
    },
    # Three-axis error/difference curves (X/Y/Z or Roll/Pitch/Yaw)
    "axis_x": {"color": "#1B3B6F", "linestyle": "-", "linewidth": 0.95},
    "axis_y": {"color": "#D94E28", "linestyle": "-", "linewidth": 0.95},
    "axis_z": {"color": "#2E7D5B", "linestyle": "-", "linewidth": 0.95},
    "norm_3d": {"color": "#1A1A1A", "linestyle": "--", "linewidth": 1.05, "dashes": (3.5, 1.6)},
    "threshold": {"color": "#1A1A1A", "linestyle": "--", "linewidth": 1.05, "dashes": (4.0, 2.0)},
    "accepted": {"color": "#1B3B6F", "marker": "o", "s": 10.0, "alpha": 0.72, "edgecolors": "none"},
    "rejected": {"color": "#D94E28", "marker": "x", "s": 28.0, "linewidths": 1.25},
    "hist_fill": {"facecolor": "#CBD6E6", "edgecolor": "#1B3B6F", "linewidth": 0.65, "alpha": 0.80},
    "median_line": {"color": "#D94E28", "linestyle": "--", "linewidth": 1.10, "dashes": (3.5, 1.8)},
}

# Font sizes tailored for 1:1 insertion into A4 Chinese Master's thesis (5-hao / small-5-hao)
FONT_SIZES = {
    "sublabel": 10.0,
    "axis_label": 10.0,
    "tick_label": 9.2,
    "legend": 9.0,
    "annotation": 8.5,
}

_ACTIVE_FONTS: Dict[str, str] = {}
_ACTIVE_LANG: str = "zh"


def check_system_fonts(verbose: bool = True) -> Dict[str, Optional[str]]:
    """Inspect installed Linux/OS fonts and pick the best Songti and Times-style serif fonts."""
    available = {f.name for f in fm.fontManager.ttflist}

    cjk_font = next((name for name in SONGTI_CANDIDATES if name in available), None)
    latin_font = next((name for name in LATIN_SERIF_CANDIDATES if name in available), None)

    if cjk_font is None:
        raise RuntimeError(
            "No Chinese Songti font found in matplotlib font cache. "
            f"Checked: {SONGTI_CANDIDATES}"
        )
    if latin_font is None:
        latin_font = cjk_font

    info = {
        "cjk_songti": cjk_font,
        "latin_serif": latin_font,
        "has_simsun": "SimSun" in available,
        "has_times_new_roman": "Times New Roman" in available,
        "mathtext_fontset": "stix",
    }
    if verbose:
        print(
            f"[thesis_plot_style] CJK Songti='{cjk_font}' "
            f"(SimSun={'yes' if info['has_simsun'] else 'no, using Noto/AR PL Songti'}), "
            f"Latin Serif='{latin_font}' "
            f"(Times New Roman={'yes' if info['has_times_new_roman'] else 'no, using metric-compatible serif'}), "
            f"Math='stix'"
        )
    return info


def apply_thesis_style(lang: str = "zh", verbose: bool = False) -> Dict[str, str]:
    """Configure matplotlib rcParams globally for Chinese (default) or English thesis plots."""
    global _ACTIVE_FONTS, _ACTIVE_LANG
    if lang not in ("zh", "en"):
        raise ValueError(f"Unsupported language mode: {lang!r}. Use 'zh' or 'en'.")

    info = check_system_fonts(verbose=verbose)
    cjk_font = info["cjk_songti"]
    latin_font = info["latin_serif"]

    # Matplotlib 3.1.2 does not support per-glyph multi-font fallback, so in Chinese mode
    # the primary serif must be the Songti font (which renders both Chinese Songti and serif Latin),
    # while tick numerals are explicitly set to the Times-style Latin font and math uses STIX.
    primary_serif = [cjk_font, latin_font] if lang == "zh" else [latin_font, cjk_font]

    plt.rcParams.update({
        # Fonts
        "font.family": "serif",
        "font.serif": primary_serif,
        "font.weight": "normal",
        "font.size": FONT_SIZES["axis_label"],
        "mathtext.fontset": "stix",
        "mathtext.default": "it",
        "axes.unicode_minus": False,
        # Pure white background & crisp academic frame
        "figure.facecolor": "white",
        "figure.edgecolor": "white",
        "axes.facecolor": "white",
        "axes.edgecolor": "#000000",
        "axes.linewidth": 1.05,
        "axes.spines.top": True,
        "axes.spines.right": True,
        "axes.spines.left": True,
        "axes.spines.bottom": True,
        # Axis labels & titles
        "axes.labelsize": FONT_SIZES["axis_label"],
        "axes.labelpad": 4.0,
        "axes.titlesize": FONT_SIZES["sublabel"],
        "axes.titlepad": 5.0,
        # Ticks (inward on bottom/left only, matching redrawn thesis figs)
        "xtick.direction": "in",
        "ytick.direction": "in",
        "xtick.top": False,
        "ytick.right": False,
        "xtick.labelsize": FONT_SIZES["tick_label"],
        "ytick.labelsize": FONT_SIZES["tick_label"],
        "xtick.major.size": 3.5,
        "ytick.major.size": 3.5,
        "xtick.major.width": 1.0,
        "ytick.major.width": 1.0,
        "xtick.minor.size": 1.8,
        "ytick.minor.size": 1.8,
        "xtick.minor.width": 0.6,
        "ytick.minor.width": 0.6,
        "xtick.major.pad": 3.5,
        "ytick.major.pad": 3.5,
        # Subtle academic dashed grid
        "axes.grid": True,
        "grid.color": "#D0D7DE",
        "grid.linestyle": "--",
        "grid.linewidth": 0.65,
        "grid.alpha": 0.90,
        # Legend (frameless, matching redrawn thesis figs)
        "legend.fontsize": FONT_SIZES["legend"],
        "legend.frameon": False,
        "legend.facecolor": "white",
        "legend.edgecolor": "#C6CBD4",
        "legend.framealpha": 0.90,
        "legend.fancybox": False,
        "legend.borderpad": 0.25,
        "legend.borderaxespad": 0.35,
        "legend.handlelength": 1.45,
        "legend.handletextpad": 0.40,
        "legend.labelspacing": 0.20,
        "legend.columnspacing": 0.85,
        # Vector & high-DPI export settings (critical for CJK PDF/SVG portability)
        "pdf.fonttype": 42,
        "ps.fonttype": 42,
        "svg.fonttype": "path",
        "savefig.dpi": 600,
        "savefig.facecolor": "white",
        "savefig.edgecolor": "white",
        "savefig.bbox": "tight",
        "savefig.pad_inches": 0.04,
    })

    _ACTIVE_FONTS = {"cjk": cjk_font, "latin": latin_font}
    _ACTIVE_LANG = lang
    return dict(_ACTIVE_FONTS)


def get_latin_fontprop(size: Optional[float] = None) -> FontProperties:
    """Return FontProperties for Times New Roman / metric-compatible Latin serif."""
    family = _ACTIVE_FONTS.get("latin", "Liberation Serif")
    return FontProperties(family=family, size=size or FONT_SIZES["tick_label"])


def format_axes(
    ax,
    grid: bool = True,
    minor_ticks: bool = False,
) -> None:
    """Apply consistent thesis styling and Times-style tick numeral fonts to an Axes."""
    ax.set_facecolor("white")
    for spine in ax.spines.values():
        spine.set_visible(True)
        spine.set_color("#1A1A1A")
        spine.set_linewidth(0.75)

    ax.tick_params(
        which="both",
        direction="in",
        top=True,
        right=True,
        colors="#1A1A1A",
    )
    if minor_ticks:
        ax.minorticks_on()

    ax.grid(grid, which="major", color="#D4D8DF", linestyle="--", linewidth=0.5, alpha=0.75)
    ax.set_axisbelow(True)

    # Render numeric tick labels explicitly in Times New Roman / Liberation Serif
    tick_fp = get_latin_fontprop(FONT_SIZES["tick_label"])
    for lbl in list(ax.get_xticklabels()) + list(ax.get_yticklabels()):
        lbl.set_fontproperties(tick_fp)


def add_sublabel(ax, label: str, position: str = "top_center", y_offset: float = -0.22) -> None:
    """Add standardized thesis subfigure label like '(a) ...' without a redundant suptitle.

    position:
        - 'top_center': centered above the subplot (best for stacked or side-by-side panels)
        - 'bottom_center': centered below the x-axis label (classic Chinese thesis side-by-side)
        - 'inside_tl': top-left inside the subplot with clean white box (compact multi-row plots)
    """
    if position == "top_center":
        ax.set_title(label, fontsize=FONT_SIZES["sublabel"], pad=4.5, loc="center", color="#1A1A1A")
    elif position == "bottom_center":
        ax.text(
            0.5,
            y_offset,
            label,
            transform=ax.transAxes,
            ha="center",
            va="top",
            fontsize=FONT_SIZES["sublabel"],
            color="#1A1A1A",
        )
    elif position == "inside_tl":
        ax.text(
            0.015,
            0.91,
            label,
            transform=ax.transAxes,
            ha="left",
            va="top",
            fontsize=FONT_SIZES["sublabel"],
            color="#1A1A1A",
            bbox=dict(facecolor="white", edgecolor="none", alpha=0.82, pad=1.2),
            zorder=6,
        )
    else:
        raise ValueError(f"Unknown sublabel position: {position!r}")


def style_legend(ax, loc: str = "best", ncol: int = 1, **kwargs):
    """Create a clean, compact, square-bordered thesis legend."""
    leg = ax.legend(loc=loc, ncol=ncol, **kwargs)
    if leg is not None:
        frame = leg.get_frame()
        frame.set_linewidth(0.5)
        frame.set_edgecolor("#C6CBD4")
        frame.set_facecolor("white")
        frame.set_alpha(0.90)
    return leg


def save_thesis_figure(
    fig,
    output_stem: str,
    dpi: int = 600,
    formats: Sequence[str] = ("png", "pdf", "svg"),
) -> Dict[str, str]:
    """Save figure simultaneously to PNG (600 DPI), PDF (vector), and SVG (vector)."""
    out_dir = os.path.dirname(os.path.abspath(output_stem))
    os.makedirs(out_dir, exist_ok=True)

    # Refresh tick fonts right before saving so auto-generated tick labels inherit Times serif
    tick_fp = get_latin_fontprop(FONT_SIZES["tick_label"])
    for ax in fig.axes:
        for lbl in list(ax.get_xticklabels()) + list(ax.get_yticklabels()):
            lbl.set_fontproperties(tick_fp)

    saved: Dict[str, str] = {}
    for ext in formats:
        ext_clean = ext.lstrip(".").lower()
        out_path = f"{output_stem}.{ext_clean}"
        save_kwargs = {
            "facecolor": "white",
            "edgecolor": "white",
            "bbox_inches": "tight",
            "pad_inches": 0.04,
        }
        if ext_clean == "png":
            save_kwargs["dpi"] = dpi
        fig.savefig(out_path, **save_kwargs)
        saved[ext_clean] = out_path
    return saved
