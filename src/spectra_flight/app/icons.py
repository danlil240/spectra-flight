"""Crisp HiDPI vector icons painted on demand with QPainter (zero external asset deps)."""

from __future__ import annotations

from collections.abc import Callable

from PySide6.QtCore import QPointF, QRectF, Qt
from PySide6.QtGui import QColor, QIcon, QLinearGradient, QPainter, QPainterPath, QPen, QPixmap

from spectra_flight.app import theme

_ICON_CACHE: dict[tuple[str, str, int], QIcon] = {}


def _render_icon(
    draw_fn: Callable[[QPainter, float], None],
    color: str,
    size: int = 18,
) -> QIcon:
    dpr = 2
    px = size * dpr
    pm = QPixmap(px, px)
    pm.setDevicePixelRatio(dpr)
    pm.fill(Qt.GlobalColor.transparent)
    p = QPainter(pm)
    p.setRenderHint(QPainter.RenderHint.Antialiasing, True)
    pen = QPen(
        QColor(color),
        1.7,
        Qt.PenStyle.SolidLine,
        Qt.PenCapStyle.RoundCap,
        Qt.PenJoinStyle.RoundJoin,
    )
    p.setPen(pen)
    p.setBrush(Qt.BrushStyle.NoBrush)
    draw_fn(p, float(size))
    p.end()
    return QIcon(pm)


def _draw_open(p: QPainter, s: float) -> None:
    path = QPainterPath()
    path.moveTo(s * 0.14, s * 0.28)
    path.lineTo(s * 0.40, s * 0.28)
    path.lineTo(s * 0.50, s * 0.39)
    path.lineTo(s * 0.86, s * 0.39)
    path.lineTo(s * 0.86, s * 0.78)
    path.lineTo(s * 0.14, s * 0.78)
    path.closeSubpath()
    p.drawPath(path)


def _draw_refresh(p: QPainter, s: float) -> None:
    rect = QRectF(s * 0.20, s * 0.20, s * 0.60, s * 0.60)
    p.drawArc(rect, 35 * 16, 290 * 16)
    p.drawLine(QPointF(s * 0.74, s * 0.20), QPointF(s * 0.80, s * 0.38))
    p.drawLine(QPointF(s * 0.80, s * 0.38), QPointF(s * 0.62, s * 0.36))


def _draw_report(p: QPainter, s: float) -> None:
    p.drawRoundedRect(QRectF(s * 0.22, s * 0.14, s * 0.56, s * 0.72), 2.5, 2.5)
    p.drawLine(QPointF(s * 0.34, s * 0.36), QPointF(s * 0.66, s * 0.36))
    p.drawLine(QPointF(s * 0.34, s * 0.52), QPointF(s * 0.66, s * 0.52))
    p.drawLine(QPointF(s * 0.34, s * 0.68), QPointF(s * 0.54, s * 0.68))


def _draw_diff(p: QPainter, s: float) -> None:
    # Two opposing comparison arrows
    p.drawLine(QPointF(s * 0.20, s * 0.36), QPointF(s * 0.80, s * 0.36))
    p.drawLine(QPointF(s * 0.64, s * 0.22), QPointF(s * 0.80, s * 0.36))
    p.drawLine(QPointF(s * 0.64, s * 0.50), QPointF(s * 0.80, s * 0.36))
    p.drawLine(QPointF(s * 0.80, s * 0.66), QPointF(s * 0.20, s * 0.66))
    p.drawLine(QPointF(s * 0.36, s * 0.52), QPointF(s * 0.20, s * 0.66))
    p.drawLine(QPointF(s * 0.36, s * 0.80), QPointF(s * 0.20, s * 0.66))


def _draw_model(p: QPainter, s: float) -> None:
    # Isometric cube representing physical vehicle model
    top = QPainterPath()
    top.moveTo(s * 0.50, s * 0.14)
    top.lineTo(s * 0.84, s * 0.32)
    top.lineTo(s * 0.84, s * 0.68)
    top.lineTo(s * 0.50, s * 0.86)
    top.lineTo(s * 0.16, s * 0.68)
    top.lineTo(s * 0.16, s * 0.32)
    top.closeSubpath()
    p.drawPath(top)
    p.drawLine(QPointF(s * 0.16, s * 0.32), QPointF(s * 0.50, s * 0.50))
    p.drawLine(QPointF(s * 0.84, s * 0.32), QPointF(s * 0.50, s * 0.50))
    p.drawLine(QPointF(s * 0.50, s * 0.50), QPointF(s * 0.50, s * 0.86))


def _draw_export(p: QPainter, s: float) -> None:
    p.drawLine(QPointF(s * 0.50, s * 0.62), QPointF(s * 0.50, s * 0.18))
    p.drawLine(QPointF(s * 0.32, s * 0.34), QPointF(s * 0.50, s * 0.18))
    p.drawLine(QPointF(s * 0.68, s * 0.34), QPointF(s * 0.50, s * 0.18))
    path = QPainterPath()
    path.moveTo(s * 0.18, s * 0.58)
    path.lineTo(s * 0.18, s * 0.82)
    path.lineTo(s * 0.82, s * 0.82)
    path.lineTo(s * 0.82, s * 0.58)
    p.drawPath(path)


def _draw_fit(p: QPainter, s: float) -> None:
    # Expand-to-fit corners
    m, a = s * 0.18, s * 0.38
    e = s - m
    b = s - a
    p.drawLine(QPointF(m, a), QPointF(m, m))
    p.drawLine(QPointF(m, m), QPointF(a, m))
    p.drawLine(QPointF(b, m), QPointF(e, m))
    p.drawLine(QPointF(e, m), QPointF(e, a))
    p.drawLine(QPointF(m, b), QPointF(m, e))
    p.drawLine(QPointF(m, e), QPointF(a, e))
    p.drawLine(QPointF(b, e), QPointF(e, e))
    p.drawLine(QPointF(e, e), QPointF(e, b))


def _draw_external(p: QPainter, s: float) -> None:
    path = QPainterPath()
    path.moveTo(s * 0.46, s * 0.22)
    path.lineTo(s * 0.20, s * 0.22)
    path.lineTo(s * 0.20, s * 0.80)
    path.lineTo(s * 0.78, s * 0.80)
    path.lineTo(s * 0.78, s * 0.54)
    p.drawPath(path)
    p.drawLine(QPointF(s * 0.58, s * 0.20), QPointF(s * 0.82, s * 0.20))
    p.drawLine(QPointF(s * 0.82, s * 0.20), QPointF(s * 0.82, s * 0.44))
    p.drawLine(QPointF(s * 0.46, s * 0.56), QPointF(s * 0.82, s * 0.20))


def _draw_timeline(p: QPainter, s: float) -> None:
    p.drawLine(QPointF(s * 0.14, s * 0.76), QPointF(s * 0.86, s * 0.76))
    p.drawRoundedRect(QRectF(s * 0.18, s * 0.26, s * 0.26, s * 0.22), 2, 2)
    p.drawRoundedRect(QRectF(s * 0.52, s * 0.26, s * 0.30, s * 0.22), 2, 2)
    p.drawLine(QPointF(s * 0.32, s * 0.58), QPointF(s * 0.32, s * 0.76))
    p.drawLine(QPointF(s * 0.66, s * 0.58), QPointF(s * 0.66, s * 0.76))


def _draw_signals(p: QPainter, s: float) -> None:
    path = QPainterPath()
    path.moveTo(s * 0.12, s * 0.54)
    path.lineTo(s * 0.30, s * 0.54)
    path.lineTo(s * 0.42, s * 0.22)
    path.lineTo(s * 0.58, s * 0.78)
    path.lineTo(s * 0.70, s * 0.46)
    path.lineTo(s * 0.88, s * 0.46)
    p.drawPath(path)


def _draw_replay(p: QPainter, s: float) -> None:
    path = QPainterPath()
    path.moveTo(s * 0.30, s * 0.20)
    path.lineTo(s * 0.80, s * 0.50)
    path.lineTo(s * 0.30, s * 0.80)
    path.closeSubpath()
    p.drawPath(path)


def _draw_search(p: QPainter, s: float) -> None:
    p.drawEllipse(QRectF(s * 0.18, s * 0.18, s * 0.46, s * 0.46))
    p.drawLine(QPointF(s * 0.58, s * 0.58), QPointF(s * 0.82, s * 0.82))


def _draw_upload_drop(p: QPainter, s: float) -> None:
    p.drawRoundedRect(QRectF(s * 0.14, s * 0.14, s * 0.72, s * 0.72), 6, 6)
    p.drawLine(QPointF(s * 0.50, s * 0.66), QPointF(s * 0.50, s * 0.32))
    p.drawLine(QPointF(s * 0.36, s * 0.46), QPointF(s * 0.50, s * 0.32))
    p.drawLine(QPointF(s * 0.64, s * 0.46), QPointF(s * 0.50, s * 0.32))


def _draw_help(p: QPainter, s: float) -> None:
    p.drawEllipse(QRectF(s * 0.14, s * 0.14, s * 0.72, s * 0.72))
    # Question mark arc + stem + dot
    path = QPainterPath()
    path.moveTo(s * 0.38, s * 0.38)
    path.cubicTo(s * 0.38, s * 0.25, s * 0.62, s * 0.25, s * 0.62, s * 0.39)
    path.cubicTo(s * 0.62, s * 0.48, s * 0.50, s * 0.49, s * 0.50, s * 0.58)
    p.drawPath(path)
    p.drawPoint(QPointF(s * 0.50, s * 0.71))


def _draw_vehicle(p: QPainter, s: float) -> None:
    # Clean 4-rotor X-frame quadcopter silhouette
    p.drawLine(QPointF(s * 0.27, s * 0.27), QPointF(s * 0.73, s * 0.73))
    p.drawLine(QPointF(s * 0.73, s * 0.27), QPointF(s * 0.27, s * 0.73))
    p.drawRoundedRect(QRectF(s * 0.39, s * 0.39, s * 0.22, s * 0.22), 2.0, 2.0)
    r = s * 0.14
    for cx, cy in ((0.24, 0.24), (0.76, 0.24), (0.24, 0.76), (0.76, 0.76)):
        p.drawEllipse(QPointF(s * cx, s * cy), r, r)


def _draw_catalog(p: QPainter, s: float) -> None:
    # 2x2 rounded hardware catalog grid
    for x in (0.16, 0.54):
        for y in (0.16, 0.54):
            p.drawRoundedRect(QRectF(s * x, s * y, s * 0.30, s * 0.30), 2.0, 2.0)


_DRAWERS: dict[str, Callable[[QPainter, float], None]] = {
    "open": _draw_open,
    "refresh": _draw_refresh,
    "report": _draw_report,
    "diff": _draw_diff,
    "model": _draw_model,
    "export": _draw_export,
    "fit": _draw_fit,
    "external": _draw_external,
    "timeline": _draw_timeline,
    "signals": _draw_signals,
    "replay": _draw_replay,
    "search": _draw_search,
    "upload": _draw_upload_drop,
    "help": _draw_help,
    "vehicle": _draw_vehicle,
    "catalog": _draw_catalog,
}


def icon(name: str, color: str = theme.TEXT_SECONDARY, size: int = 18) -> QIcon:
    """Return a cached HiDPI QIcon by name."""
    key = (name, color, size)
    cached = _ICON_CACHE.get(key)
    if cached is not None:
        return cached
    drawer = _DRAWERS.get(name)
    if drawer is None:
        return QIcon()
    built = _render_icon(drawer, color, size)
    _ICON_CACHE[key] = built
    return built


def brand_pixmap(size: int = 40) -> QPixmap:
    """Render the luminous indigo-to-cyan aerodynamic chevron emblem."""
    dpr = 2
    px = size * dpr
    pm = QPixmap(px, px)
    pm.setDevicePixelRatio(dpr)
    pm.fill(Qt.GlobalColor.transparent)
    p = QPainter(pm)
    p.setRenderHint(QPainter.RenderHint.Antialiasing, True)

    grad = QLinearGradient(0, 0, size, size)
    grad.setColorAt(0.0, QColor("#818cf8"))
    grad.setColorAt(0.55, QColor("#6366f1"))
    grad.setColorAt(1.0, QColor("#38bdf8"))

    # Rounded square badge backdrop
    p.setPen(QPen(QColor(129, 140, 248, 90), 1.2))
    p.setBrush(QColor("#141a2b"))
    p.drawRoundedRect(QRectF(1.0, 1.0, size - 2.0, size - 2.0), size * 0.26, size * 0.26)

    # Stylized swept wing + telemetry pulse
    p.setPen(Qt.PenStyle.NoPen)
    p.setBrush(grad)
    wing = QPainterPath()
    wing.moveTo(size * 0.22, size * 0.66)
    wing.lineTo(size * 0.52, size * 0.24)
    wing.lineTo(size * 0.78, size * 0.34)
    wing.lineTo(size * 0.56, size * 0.44)
    wing.lineTo(size * 0.74, size * 0.70)
    wing.lineTo(size * 0.54, size * 0.58)
    wing.lineTo(size * 0.34, size * 0.74)
    wing.closeSubpath()
    p.drawPath(wing)

    p.end()
    return pm


def level_dot_icon(level: str, size: int = 10) -> QIcon:
    """Anti-aliased glowing status dot icon for a finding level."""
    dot_hex = theme.LEVEL_STYLES.get(level, (theme.TEXT_MUTED, "", "", ""))[0]
    dpr = 2
    px = size * dpr
    pm = QPixmap(px, px)
    pm.setDevicePixelRatio(dpr)
    pm.fill(Qt.GlobalColor.transparent)
    p = QPainter(pm)
    p.setRenderHint(QPainter.RenderHint.Antialiasing, True)
    c = QColor(dot_hex)
    glow = QColor(c)
    glow.setAlpha(70)
    p.setPen(Qt.PenStyle.NoPen)
    p.setBrush(glow)
    p.drawEllipse(QRectF(0.5, 0.5, size - 1.0, size - 1.0))
    p.setBrush(c)
    inset = size * 0.22
    p.drawEllipse(QRectF(inset, inset, size - 2 * inset, size - 2 * inset))
    p.end()
    return QIcon(pm)
