"""Headless helpers for the path-painter mode (no pygame imports).

The user draws a stroke in world metres on a 10 cm sheet. A stroke is stored
as a dense polyline (~4 mm spacing). Before it becomes a Track it is
resampled, smoothed with a Gaussian filter (endpoints held fixed) and
resampled again, so freehand wobble turns into a line the robot can follow.
"""
from __future__ import annotations

import math

from .config import TrackConfig
from .track import Track

# Sheet geometry in world metres. The UI draws a 10 cm grid on this sheet.
SHEET_W = 1.6
SHEET_H = 1.4
GRID = 0.1

MIN_PATH_LENGTH = 0.25     # m, shortest path that can be followed
SMOOTH_SIGMA = 0.030       # m, Gaussian smoothing; rounds sharp drawn corners
MAX_PATH_LENGTH = 30.0     # m, sanity cap on a single drawn stroke


def polyline_length(points: list[tuple[float, float]]) -> float:
    total = 0.0
    for (x0, y0), (x1, y1) in zip(points, points[1:]):
        total += math.hypot(x1 - x0, y1 - y0)
    return total


def line_path(a: tuple[float, float], b: tuple[float, float],
              step: float = 0.004) -> list[tuple[float, float]]:
    """Straight sampled segment from a to b, both endpoints included."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    dist = math.hypot(dx, dy)
    if dist < 1e-9:
        return [a]
    n = max(1, int(math.ceil(dist / step)))
    return [(a[0] + dx * i / n, a[1] + dy * i / n) for i in range(n + 1)]


def extend_path(points: list[tuple[float, float]], target: tuple[float, float],
                step: float = 0.004) -> None:
    """Append an interpolated stroke up to target, in place, at ~step spacing."""
    if not points:
        points.append(target)
        return
    if polyline_length(points) > MAX_PATH_LENGTH:
        return
    lx, ly = points[-1]
    dx, dy = target[0] - lx, target[1] - ly
    dist = math.hypot(dx, dy)
    if dist < 1e-9:
        return
    n = max(1, int(math.ceil(dist / step)))
    for i in range(1, n + 1):
        t = i / n
        points.append((lx + dx * t, ly + dy * t))


def erase_path(points: list[tuple[float, float]], center: tuple[float, float],
               radius: float) -> list[tuple[float, float]]:
    """Remove points within radius of center; keep the longest remaining piece."""
    cx, cy = center
    r2 = radius * radius
    runs: list[list[tuple[float, float]]] = []
    run: list[tuple[float, float]] = []
    for p in points:
        if (p[0] - cx) ** 2 + (p[1] - cy) ** 2 <= r2:
            if run:
                runs.append(run)
                run = []
        else:
            run.append(p)
    if run:
        runs.append(run)
    if not runs:
        return []
    return max(runs, key=len)


def resample(raw: list[tuple[float, float]], step: float) -> list[tuple[float, float]]:
    """Uniform arc-length resampling that always keeps the exact endpoints."""
    if len(raw) < 2:
        return list(raw)
    cumulative = [0.0]
    for (x0, y0), (x1, y1) in zip(raw, raw[1:]):
        cumulative.append(cumulative[-1] + math.hypot(x1 - x0, y1 - y0))
    total = cumulative[-1]
    if total <= 1e-12:
        return [raw[0]]
    count = max(1, int(round(total / step)))
    out: list[tuple[float, float]] = []
    j = 0
    for i in range(count + 1):
        target = total if i == count else min(total, i * step)
        while j < len(cumulative) - 2 and cumulative[j + 1] < target:
            j += 1
        seg = cumulative[j + 1] - cumulative[j]
        t = 0.0 if seg <= 1e-12 else (target - cumulative[j]) / seg
        x0, y0 = raw[j]
        x1, y1 = raw[j + 1]
        out.append((x0 + (x1 - x0) * t, y0 + (y1 - y0) * t))
    return out


def _reflect(points: list[tuple[float, float]], i: int) -> tuple[float, float]:
    """Odd reflection past the ends preserves endpoint position and slope."""
    n = len(points)
    if i < 0:
        j = min(-i, n - 1)
        x0, y0 = points[0]
        x, y = points[j]
        return 2.0 * x0 - x, 2.0 * y0 - y
    if i >= n:
        j = max(0, 2 * (n - 1) - i)
        x0, y0 = points[-1]
        x, y = points[j]
        return 2.0 * x0 - x, 2.0 * y0 - y
    return points[i]


def smooth_polyline(points: list[tuple[float, float]], step: float,
                    sigma: float = SMOOTH_SIGMA) -> list[tuple[float, float]]:
    """Gaussian-smooth a uniformly sampled polyline; endpoints stay put."""
    n = len(points)
    if n < 3 or sigma <= 0.0:
        return list(points)
    reach = max(1, int(math.ceil(3.0 * sigma / step)))
    weights = [math.exp(-0.5 * (k * step / sigma) ** 2)
               for k in range(-reach, reach + 1)]
    wsum = sum(weights)
    out = [points[0]]
    for i in range(1, n - 1):
        sx = sy = 0.0
        for k, wk in zip(range(-reach, reach + 1), weights):
            x, y = _reflect(points, i + k)
            sx += wk * x
            sy += wk * y
        out.append((sx / wsum, sy / wsum))
    out.append(points[-1])
    return out


def process_path(raw: list[tuple[float, float]],
                 track_cfg: TrackConfig | None = None) -> list[tuple[float, float]]:
    """Dense drawn stroke -> uniformly sampled, smoothed centreline."""
    cfg = track_cfg or TrackConfig()
    step = cfg.sample_step
    sampled = resample(raw, step)
    smoothed = smooth_polyline(sampled, step, SMOOTH_SIGMA)
    return resample(smoothed, step)


def build_track_from_path(raw: list[tuple[float, float]],
                          track_cfg: TrackConfig | None = None
                          ) -> tuple[Track | None, str | None]:
    """Turn a drawn stroke into a followable Track, or return an error reason."""
    cfg = track_cfg or TrackConfig()
    if raw is None or len(raw) < 2:
        return None, "Draw a path on the sheet first"
    if polyline_length(raw) < MIN_PATH_LENGTH:
        return None, f"Too short — draw at least {int(round(MIN_PATH_LENGTH * 100))} cm"
    points = process_path(raw, cfg)
    if len(points) < 12:
        return None, "Path is too short or has no length"
    track = Track(points, cfg)
    return track, None
