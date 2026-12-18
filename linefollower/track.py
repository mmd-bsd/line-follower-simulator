"""Open sample track: geometry, sensor hit queries and finish-line detection."""
from __future__ import annotations

import math
from dataclasses import dataclass

from .config import TrackConfig


class _PathBuilder:
    """Turtle-style path builder. Positive turn angles turn clockwise on screen."""

    def __init__(self, x: float, y: float, heading: float = 0.0) -> None:
        self.x = x
        self.y = y
        self.heading = heading
        self.points: list[tuple[float, float]] = [(x, y)]

    def straight(self, length: float) -> "_PathBuilder":
        n = max(1, int(round(length / 0.002)))
        ds = length / n
        for _ in range(n):
            self.x += math.cos(self.heading) * ds
            self.y += math.sin(self.heading) * ds
            self.points.append((self.x, self.y))
        return self

    def arc(self, angle_deg: float, radius: float) -> "_PathBuilder":
        angle = math.radians(angle_deg)
        turn = 1.0 if angle > 0 else -1.0
        length = radius * abs(angle)
        n = max(1, int(round(length / 0.002)))
        ds = length / n
        for _ in range(n):
            # Half-step heading integration keeps even a coarse step accurate.
            self.heading += turn * 0.5 * ds / radius
            self.x += math.cos(self.heading) * ds
            self.y += math.sin(self.heading) * ds
            self.heading += turn * 0.5 * ds / radius
            self.points.append((self.x, self.y))
        return self


@dataclass(frozen=True)
class FinishLine:
    x: float
    y: float
    tangent_x: float
    tangent_y: float
    half_width: float

    def signed(self, px: float, py: float) -> float:
        """Distance in front of (+) or behind (-) the finish plane."""
        return (px - self.x) * self.tangent_x + (py - self.y) * self.tangent_y

    def lateral(self, px: float, py: float) -> float:
        """Sideways distance from the finish point (unused sign, absolute value)."""
        dx = px - self.x
        dy = py - self.y
        return abs(self.tangent_x * dy - self.tangent_y * dx)

    def crossed(self, before_x: float, before_y: float,
                after_x: float, after_y: float) -> bool:
        if self.signed(before_x, before_y) >= 0.0:
            return False
        if self.signed(after_x, after_y) < 0.0:
            return False
        # Interpolate where the crossing happened to check the gate width.
        d0 = self.signed(before_x, before_y)
        d1 = self.signed(after_x, after_y)
        t = -d0 / (d1 - d0) if d1 != d0 else 0.0
        cx = before_x + (after_x - before_x) * t
        cy = before_y + (after_y - before_y) * t
        return self.lateral(cx, cy) <= self.half_width


class Track:
    """Centreline represented as a uniformly sampled polyline."""

    def __init__(self, points: list[tuple[float, float]],
                 cfg: TrackConfig | None = None) -> None:
        self.cfg = cfg or TrackConfig()
        self.points = points
        self.n = len(points)
        self.total_length = (self.n - 1) * self.cfg.sample_step

        self.start_x, self.start_y = points[0]
        # Aim the start heading at the line point one sensor lookahead (11 cm)
        # ahead, so the front sensor bar starts centred on the line even on
        # drawn / curved tracks.
        lookahead = 0.11
        target = None
        for i in range(1, self.n):
            dx = points[i][0] - self.start_x
            dy = points[i][1] - self.start_y
            d = math.hypot(dx, dy)
            if d >= lookahead:
                pdx = points[i - 1][0] - self.start_x
                pdy = points[i - 1][1] - self.start_y
                pd = math.hypot(pdx, pdy)
                f = (lookahead - pd) / (d - pd) if d > pd else 0.0
                f = max(0.0, min(1.0, f))
                target = (pdx + (dx - pdx) * f, pdy + (dy - pdy) * f)
                break
        if target is None:
            idx = min(4, self.n - 1)
            target = (points[idx][0] - self.start_x,
                      points[idx][1] - self.start_y)
        self.heading0 = math.atan2(target[1], target[0])

        # Finish tangent measured over the final 3 cm to smooth pixel noise.
        back = min(8, self.n - 1)
        ex, ey = points[-1]
        bx, by = points[-1 - back]
        tangent = math.atan2(ey - by, ex - bx)
        self.finish = FinishLine(
            x=ex, y=ey,
            tangent_x=math.cos(tangent), tangent_y=math.sin(tangent),
            half_width=self.cfg.line_width / 2.0 + 0.045,
        )

        self.on_threshold = self.cfg.line_width / 2.0 + self.cfg.sensor_radius
        self.off_threshold = self.on_threshold + self.cfg.hysteresis

        xs = [p[0] for p in points]
        ys = [p[1] for p in points]
        self.min_x, self.max_x = min(xs), max(xs)
        self.min_y, self.max_y = min(ys), max(ys)

    def nearest_distance(self, x: float, y: float) -> float:
        """Shortest distance from (x, y) to the centreline."""
        best = float("inf")
        for px, py in self.points:
            dx = px - x
            dy = py - y
            d = dx * dx + dy * dy
            if d < best:
                best = d
        return math.sqrt(best)

    def is_on_line(self, x: float, y: float, was_on: bool) -> bool:
        limit = self.off_threshold if was_on else self.on_threshold
        return self.nearest_distance(x, y) <= limit


def _resample(raw: list[tuple[float, float]], step: float) -> list[tuple[float, float]]:
    """Resample a dense polyline at uniform arc-length spacing."""
    cumulative = [0.0]
    for (x0, y0), (x1, y1) in zip(raw, raw[1:]):
        cumulative.append(cumulative[-1] + math.hypot(x1 - x0, y1 - y0))
    total = cumulative[-1]
    count = max(1, int(round(total / step)))
    out: list[tuple[float, float]] = []
    j = 0
    for i in range(count + 1):
        target = min(total, i * step)
        while j < len(cumulative) - 2 and cumulative[j + 1] < target:
            j += 1
        seg = cumulative[j + 1] - cumulative[j]
        t = 0.0 if seg <= 1e-12 else (target - cumulative[j]) / seg
        x0, y0 = raw[j]
        x1, y1 = raw[j + 1]
        out.append((x0 + (x1 - x0) * t, y0 + (y1 - y0) * t))
    return out


def build_sample_track(cfg: TrackConfig | None = None) -> Track:
    """Straight, wide curve, tight curve, S-bend and a final finish straight."""
    cfg = cfg or TrackConfig()
    b = _PathBuilder(0.30, 0.30, heading=0.0)
    b.straight(0.22)
    b.arc(90, 0.24)        # wide right-hand sweeper
    b.straight(0.14)
    b.arc(-90, 0.14)       # tight left-hand curve
    b.straight(0.16)
    b.arc(-35, 0.18)       # S-bend: left, right, left
    b.arc(70, 0.18)
    b.arc(-35, 0.18)
    b.straight(0.24)       # finish straight
    return Track(_resample(b.points, cfg.sample_step), cfg)
