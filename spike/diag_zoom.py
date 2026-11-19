"""Diagnostic: when does a zoomed Spectra line plot draw no line pixels?

Renders headless through EmbedSurface (no Qt) and counts bright, saturated
pixels (line colours) inside the frame, for each combination of point count,
shading bar on/off and x-range.
"""
import os
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = Path(os.environ.get("SPECTRA_ROOT", HERE.parent.parent / "Spectra"))
os.environ.setdefault("SPECTRA_EMBED_LIB", str(ROOT / "build-win" / "spectra_embed.dll"))
sys.path.insert(0, str(ROOT / "python"))
from spectra._embed import EmbedSurface  # noqa: E402


def line_pixels(img):
    rgb = img[..., :3].astype(int)
    mx, mn = rgb.max(-1), rgb.min(-1)
    return int(((mx > 150) & (mx - mn > 90)).sum())


def run(n, bar, xlim, save=None, ylim=None):
    rate = n / 1200.0
    t = np.arange(n) / rate
    y = np.sin(2 * np.pi * 0.5 * t) + 0.1 * np.sin(2 * np.pi * 14 * t)
    s = EmbedSurface(800, 400)
    ax = s.figure().subplot(1, 1, 1)
    ax.line(t, y, label="y")
    if bar:
        b = ax.bar([305.0], [2.4])
        b.set_bar_width(10.0)
        b.set_bar_baseline(-1.2)
        b.set_color(1.0, 0.6, 0.1, 0.25)
    if xlim:
        ax.set_xlim(*xlim)
    if ylim:
        ax.set_ylim(*ylim)
    s.update(0.016)
    img = s.render_numpy()
    if save:
        s.render_png(str(HERE / save))
    s.close()
    return line_pixels(img)


if __name__ == "__main__":
    print(f"{'points':>9} {'bar':>4} {'xlim':>16} {'line px':>8}")
    for n in (12_000, 120_000, 1_200_000):
        for bar in (False, True):
            for xlim in (None, (297.5, 312.5)):
                px = run(n, bar, xlim)
                print(f"{n:>9} {str(bar):>4} {str(xlim):>16} {px:>8}")
    run(1_200_000, False, (297.5, 312.5), save="diag_zoom_1M_nobar.png")
    run(12_000, False, (297.5, 312.5), save="diag_zoom_12k_nobar.png")
