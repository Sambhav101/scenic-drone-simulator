"""The ONE plotting helper. Every figure of the project is made through it:
figure creation, common style, axis labels, threshold lines, saving.
"""

import matplotlib

# DESIGN CHOICE: the "Agg" backend draws straight to files, so the scripts
# run without a screen (and never open a window).
matplotlib.use("Agg")

import matplotlib.pyplot as plt  # noqa: E402  (must come after the backend choice)


def style():
    """Colours and sizes used by all figures.

    DESIGN CHOICE: two series colours only, blue = rule satisfied / delivered,
    orange = rule violated / crashed. The pair was checked with a
    colour-blindness simulator script (worst-case separation passes), and
    every use also has a text label or a different marker, so nothing depends
    on colour alone.
    """
    return {
        "ok": "#2a78d6",
        "fail": "#eb6834",
        "ink": "#0b0b0b",
        "ink_soft": "#52514e",
        "muted": "#898781",
        "grid": "#e1e0d9",
        "axis": "#c3c2b7",
        "surface": "#fcfcfb",
        "building": "#c3c2b7",
        # The two moving things of the tracking study, kept apart from the blue/orange
        # that mean "sees the person" / "person hidden": the person green (the shirt
        # of the Webots pedestrian), the drone purple.
        "person": "#1a9a6c",
        "drone": "#7b3fbf",
        "delivery_building": "#898781",
        # DESIGN CHOICE: 170 dpi, inside the 150-200 range asked for; sharp in
        # a PDF report without making multi-megabyte files.
        "dpi": 170,
        "font_size": 10,
    }


def apply_style():
    """Set matplotlib's defaults for this run and return the style dict."""
    s = style()
    plt.rcParams.update({
        "font.size": s["font_size"],
        "axes.titlesize": s["font_size"] + 1,
        "axes.labelsize": s["font_size"],
        "axes.edgecolor": s["axis"],
        "axes.labelcolor": s["ink"],
        "axes.titlecolor": s["ink"],
        "axes.facecolor": s["surface"],
        "figure.facecolor": "white",
        "xtick.color": s["ink_soft"],
        "ytick.color": s["ink_soft"],
        "grid.color": s["grid"],
        "grid.linewidth": 0.8,
        "legend.frameon": False,
        "lines.linewidth": 2,
    })
    return s


def new_figure(nrows=1, ncols=1, size=(7, 4.2), **subplot_options):
    """A figure with a grid of ordinary (2D) axes, already styled.

    Returns (fig, axes, style). axes is a single Axes for a 1x1 grid.
    """
    s = apply_style()
    fig, axes = plt.subplots(nrows, ncols, figsize=size, **subplot_options)
    for ax in fig.axes:
        clean_axes(ax, s)
    return fig, axes, s


def new_empty_figure(size):
    """A styled figure with no axes yet (for mixed 2D + 3D layouts)."""
    s = apply_style()
    return plt.figure(figsize=size), s


def clean_axes(ax, s):
    """Light horizontal grid behind the data, no top/right frame lines."""
    ax.grid(True, axis="y")
    ax.set_axisbelow(True)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)


def label_axes(ax, xlabel=None, ylabel=None, title=None):
    """Axis labels (with units, written by the caller) and a left-aligned title."""
    if xlabel is not None:
        ax.set_xlabel(xlabel)
    if ylabel is not None:
        ax.set_ylabel(ylabel)
    if title is not None:
        ax.set_title(title, loc="left")


def threshold_line(ax, value, label, s, orientation="horizontal", label_at="right"):
    """A dashed line at a rule threshold, with its label written next to it.

    label_at: 'left' or 'right' end for a horizontal line, or 'legend' to
    put the label into the axes legend instead (for crowded plots); for a
    vertical line the label sits at the top.
    """
    if orientation == "horizontal" and label_at == "legend":
        ax.axhline(value, color=s["ink_soft"], linestyle=(0, (4, 3)), linewidth=1.2, zorder=1, label=label)
    elif orientation == "horizontal":
        ax.axhline(value, color=s["ink_soft"], linestyle=(0, (4, 3)), linewidth=1.2, zorder=1)
        x, align = (0.99, "right") if label_at == "right" else (0.01, "left")
        ax.annotate(label, xy=(x, value), xycoords=("axes fraction", "data"),
                    xytext=(0, 3), textcoords="offset points",
                    ha=align, va="bottom", fontsize=s["font_size"] - 1, color=s["ink_soft"])
    else:
        ax.axvline(value, color=s["ink_soft"], linestyle=(0, (4, 3)), linewidth=1.2, zorder=1)
        ax.annotate(label, xy=(value, 0.98), xycoords=("data", "axes fraction"),
                    xytext=(4, 0), textcoords="offset points",
                    ha="left", va="top", fontsize=s["font_size"] - 1, color=s["ink_soft"])


def note(fig, text, s):
    """A small grey line of text under the figure (what the error bars are, n, source)."""
    fig.text(0.01, 0.005, text, ha="left", va="bottom", fontsize=s["font_size"] - 2,
             color=s["muted"], wrap=True)


def save(fig, config, file_name, s, bottom_space=0.0, top_space=0.0):
    """Save a figure as PNG into results/figures/ and close it. Returns the path.

    bottom_space / top_space: fraction of the figure height kept free at the
    bottom (for note() or a figure legend) and at the top (for a figure title).
    """
    folder = config["figures_dir"]
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / file_name
    fig.tight_layout(rect=(0, bottom_space, 1, 1 - top_space))
    fig.savefig(path, dpi=s["dpi"])
    plt.close(fig)
    return path
