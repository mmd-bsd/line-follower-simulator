"""Pygame front end: track view, robot rendering, telemetry, sliders, graphs."""
from __future__ import annotations

import math

import pygame

from .config import STEP_DT
from .simulation import FINISHED, LINE_LOST, READY, RUNNING, Simulation

# ------------------------------------------------------------------ palette
WIDTH, HEIGHT = 1280, 800
PANEL_X = 872
PANEL_W = WIDTH - PANEL_X
CANVAS_W = PANEL_X

BG = (10, 14, 22)
PANEL_BG = (14, 19, 29)
CARD = (22, 30, 44)
CARD_HI = (28, 38, 55)
CARD_LINE = (42, 55, 76)
TEXT = (233, 239, 247)
MUTED = (138, 153, 175)
DIM = (92, 106, 127)
ACCENT = (64, 196, 255)
SPEED_COL = (84, 208, 255)
ACCEL_COL = (255, 172, 72)
GREEN = (74, 235, 145)
AMBER = (255, 196, 84)
RED = (255, 96, 110)

FLOOR = (236, 232, 223)
FLOOR_GRID = (222, 217, 206)
TRACK_COL = (37, 43, 55)
ROBOT_BODY = (226, 232, 240)
ROBOT_EDGE = (58, 72, 92)
ROBOT_PLATE = (203, 213, 226)
WHEEL_COL = (30, 35, 44)
WHEEL_TREAD = (66, 76, 92)
LED_OFF = (94, 104, 117)
LED_ON = (56, 255, 150)

STATE_COLORS = {
    READY: MUTED,
    RUNNING: GREEN,
    FINISHED: ACCENT,
    LINE_LOST: RED,
}

UI_FONT = "segoeui,arial,dejavusans"
MONO_FONT = "consolas,dejavusansmono,couriernew"


def _clamp(v, lo, hi):
    return max(lo, min(hi, v))


def _nice_scale(value: float, candidates: tuple[float, ...]) -> float:
    for c in candidates:
        if value <= c:
            return c
    return value * 1.1


class Slider:
    def __init__(self, attr: str, label: str, vmin: float, vmax: float,
                 fmt: str, suffix: str = "") -> None:
        self.attr = attr
        self.label = label
        self.vmin = vmin
        self.vmax = vmax
        self.fmt = fmt
        self.suffix = suffix
        self.row = pygame.Rect(0, 0, 0, 0)   # clickable row, set by App
        self.dragging = False

    def fraction(self, value: float) -> float:
        return _clamp((value - self.vmin) / (self.vmax - self.vmin), 0.0, 1.0)

    def from_x(self, x: float, left: float, track_w: float) -> float:
        f = _clamp((x - left) / track_w, 0.0, 1.0)
        return self.vmin + f * (self.vmax - self.vmin)


class App:
    def __init__(self) -> None:
        pygame.init()
        pygame.display.set_caption("2-Sensor Line Follower  ·  Robot Simulator")
        self.screen = pygame.display.set_mode((WIDTH, HEIGHT))
        self.clock = pygame.time.Clock()

        self.fonts = {
            "title": pygame.font.SysFont(UI_FONT, 21, bold=True),
            "sub": pygame.font.SysFont(UI_FONT, 12),
            "label": pygame.font.SysFont(UI_FONT, 11, bold=True),
            "tiny": pygame.font.SysFont(UI_FONT, 10),
            "small": pygame.font.SysFont(UI_FONT, 12),
            "body": pygame.font.SysFont(UI_FONT, 13),
            "state": pygame.font.SysFont(UI_FONT, 14, bold=True),
            "badge": pygame.font.SysFont(UI_FONT, 12, bold=True),
            "hint": pygame.font.SysFont(UI_FONT, 11),
            "big": pygame.font.SysFont(MONO_FONT, 29, bold=True),
            "med": pygame.font.SysFont(MONO_FONT, 15, bold=True),
            "mini": pygame.font.SysFont(MONO_FONT, 13, bold=True),
            "mono_s": pygame.font.SysFont(MONO_FONT, 11),
            "time": pygame.font.SysFont(MONO_FONT, 16, bold=True),
            "result": pygame.font.SysFont(MONO_FONT, 30, bold=True),
            "btn": pygame.font.SysFont(UI_FONT, 13, bold=True),
        }

        self.sim = Simulation()
        self.paused = False
        self._accumulator = 0.0

        # Fit the world onto the left canvas.
        t = self.sim.track
        margin = 0.16
        span_x = (t.max_x - t.min_x) + 2 * margin
        span_y = (t.max_y - t.min_y) + 2 * margin
        self.scale = min((CANVAS_W - 2 * 54) / span_x, (HEIGHT - 2 * 130) / span_y)
        cx = (t.min_x + t.max_x) * 0.5
        cy = (t.min_y + t.max_y) * 0.5
        self.ox = CANVAS_W * 0.5 - cx * self.scale
        self.oy = HEIGHT * 0.5 - cy * self.scale + 8
        self.line_px = max(6, int(round(self.sim.track_cfg.line_width * self.scale)))

        # Interactive widgets.
        self.sliders = [
            Slider("kp", "Kp · proportional", 0.0, 0.30, "{:.2f}"),
            Slider("ki", "Ki · integral", 0.0, 0.30, "{:.2f}"),
            Slider("kd", "Kd · derivative", 0.0, 0.05, "{:.3f}"),
            Slider("base_speed", "Base speed", 0.15, 0.75, "{:.2f}", " m/s"),
        ]
        for i, sl in enumerate(self.sliders):
            sl.row = pygame.Rect(PANEL_X + 20, 564 + i * 36, PANEL_W - 40, 34)
        self.btn_primary = pygame.Rect(PANEL_X + 20, 716, 226, 40)
        self.btn_secondary = pygame.Rect(self.btn_primary.right + 10, 716, 132, 40)

        self._overlay = pygame.Surface((CANVAS_W, HEIGHT), pygame.SRCALPHA)
        self._active_slider: Slider | None = None
        self.next_mode: str | None = None

    # ------------------------------------------------------------ coordinates
    def w2s(self, wx: float, wy: float) -> tuple[int, int]:
        return int(round(self.ox + wx * self.scale)), int(round(self.oy + wy * self.scale))

    # ------------------------------------------------------------- text helper
    @staticmethod
    def text(surface, fnt, string, color, x, y, anchor="topleft"):
        img = fnt.render(string, True, color)
        rect = img.get_rect(**{anchor: (x, y)})
        surface.blit(img, rect)
        return rect

    @staticmethod
    def alpha_panel(surface, rect, rgba, radius=12, border=None, border_w=1):
        temp = pygame.Surface((rect.w, rect.h), pygame.SRCALPHA)
        pygame.draw.rect(temp, rgba, temp.get_rect(), border_radius=radius)
        if border is not None:
            pygame.draw.rect(temp, border, temp.get_rect(), width=border_w,
                             border_radius=radius)
        surface.blit(temp, rect.topleft)

    # ------------------------------------------------------------- action API
    def start_run(self) -> None:
        self.sim.start()
        self.paused = False
        self._accumulator = 0.0

    def toggle_pause(self) -> None:
        if self.sim.state == RUNNING:
            self.paused = not self.paused

    # ------------------------------------------------------------------ events
    def handle_event(self, event: pygame.event.Event) -> bool:
        """Returns False when the app should quit."""
        if event.type == pygame.QUIT:
            return False
        if event.type == pygame.KEYDOWN:
            if event.key == pygame.K_ESCAPE:
                return False
            if event.key == pygame.K_d:
                self.next_mode = "paint"
                return False
            if event.key == pygame.K_r:
                self.start_run()
            elif event.key == pygame.K_SPACE:
                self.toggle_pause()
        elif event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
            pos = event.pos
            if self.btn_primary.collidepoint(pos):
                self.start_run()
            elif self.btn_secondary.collidepoint(pos):
                self.toggle_pause()
            else:
                for sl in self.sliders:
                    if sl.row.collidepoint(pos):
                        self._active_slider = sl
                        sl.dragging = True
                        self._set_slider_from_mouse(sl, pos[0])
                        break
        elif event.type == pygame.MOUSEMOTION and self._active_slider is not None:
            self._set_slider_from_mouse(self._active_slider, event.pos[0])
        elif event.type == pygame.MOUSEBUTTONUP and event.button == 1:
            if self._active_slider is not None:
                self._active_slider.dragging = False
            self._active_slider = None
        return True

    def _slider_geometry(self, sl: Slider):
        left = sl.row.x + 2
        width = sl.row.w - 4
        cy = sl.row.y + 25
        return left, width, cy

    def _set_slider_from_mouse(self, sl: Slider, mx: int) -> None:
        left, width, _ = self._slider_geometry(sl)
        value = sl.from_x(mx, left, width)
        setattr(self.sim.controller_cfg, sl.attr, value)

    # -------------------------------------------------------------------- loop
    def run(self) -> str | None:
        running = True
        while running:
            frame_dt = min(self.clock.tick(60) / 1000.0, 0.1)
            for event in pygame.event.get():
                running = self.handle_event(event)
                if not running:
                    break
            if not running:
                break

            if self.sim.state != READY and not self.paused:
                self._accumulator += frame_dt
                steps = 0
                while self._accumulator >= STEP_DT and steps < 40:
                    self.sim.step(STEP_DT)
                    self._accumulator -= STEP_DT
                    steps += 1
                if steps == 40:
                    self._accumulator = 0.0
            self.draw()
            pygame.display.flip()
        pygame.quit()
        return self.next_mode

    # =========================================================== drawing: frame
    def draw(self, surface: pygame.Surface | None = None) -> None:
        screen = surface or self.screen
        screen.fill(BG)
        self._draw_canvas(screen)
        self._draw_panel(screen)

    # ------------------------------------------------------------- canvas side
    def _draw_canvas(self, screen) -> None:
        canvas = pygame.Rect(0, 0, CANVAS_W, HEIGHT)
        screen.set_clip(canvas)
        screen.fill(FLOOR, canvas)

        # Faint 10 cm floor grid aligned to world coordinates.
        wx0 = math.floor((0 - self.ox) / self.scale / 0.1) * 0.1
        x = wx0
        while True:
            sx = self.ox + x * self.scale
            if sx > CANVAS_W:
                break
            if sx >= 0:
                pygame.draw.line(screen, FLOOR_GRID, (sx, 0), (sx, HEIGHT), 1)
            x += 0.1
        wy0 = math.floor((0 - self.oy) / self.scale / 0.1) * 0.1
        y = wy0
        while True:
            sy = self.oy + y * self.scale
            if sy > HEIGHT:
                break
            if sy >= 0:
                pygame.draw.line(screen, FLOOR_GRID, (0, sy), (CANVAS_W, sy), 1)
            y += 0.1

        self._draw_track(screen)
        self._draw_markers(screen)
        self._draw_robot(screen)
        self._draw_canvas_hud(screen)
        screen.set_clip(None)

        # Divider between canvas and panel.
        pygame.draw.line(screen, (48, 62, 84), (CANVAS_W, 0), (CANVAS_W, HEIGHT), 1)

    def _track_points_px(self) -> list[tuple[float, float]]:
        return [(self.ox + x * self.scale, self.oy + y * self.scale)
                for x, y in self.sim.track.points]

    @staticmethod
    def _ribbon(pts: list[tuple[float, float]], half: float) -> list[tuple[float, float]]:
        """Closed polygon of constant half-width around a polyline."""
        n = len(pts)
        k = 4  # samples either side for a smooth, noise-free tangent
        left: list[tuple[float, float]] = []
        right: list[tuple[float, float]] = []
        last_n = (0.0, 1.0)
        for i, (x, y) in enumerate(pts):
            x0, y0 = pts[max(0, i - k)]
            x1, y1 = pts[min(n - 1, i + k)]
            dx, dy = x1 - x0, y1 - y0
            length = math.hypot(dx, dy)
            if length < 1e-9:
                nx, ny = last_n
            else:
                nx, ny = -dy / length, dx / length
                last_n = (nx, ny)
            left.append((x + nx * half, y + ny * half))
            right.append((x - nx * half, y - ny * half))
        return left + right[::-1]

    def _draw_track(self, screen) -> None:
        pts = self._track_points_px()
        # The tape is a constant-width ribbon built from offset curves, not a
        # thick stroked polyline, so its width never pinches or scallops on
        # the bends. A slightly wider ribbon underneath gives a soft edge.
        half = self.sim.track_cfg.line_width * self.scale / 2.0
        edge = 3.0
        pygame.draw.polygon(screen, (210, 204, 192), self._ribbon(pts, half + edge))
        pygame.draw.polygon(screen, TRACK_COL, self._ribbon(pts, half))
        for p in (pts[0], pts[-1]):
            pygame.draw.circle(screen, (210, 204, 192), p, int(round(half + edge)))
            pygame.draw.circle(screen, TRACK_COL, p, int(round(half)))

    def _draw_markers(self, screen) -> None:
        t = self.sim.track
        # Start bar across the line.
        hx, hy = math.cos(t.heading0), math.sin(t.heading0)
        nx, ny = -hy, hx
        half = self.line_px * 0.95
        p0 = self.w2s(t.start_x, t.start_y)
        a = (int(p0[0] - nx * half), int(p0[1] - ny * half))
        b = (int(p0[0] + nx * half), int(p0[1] + ny * half))
        pygame.draw.line(screen, (36, 190, 120), a, b, 5)
        # Label it on the outside of the track (below the line, clear of the robot).
        lx, ly = self.w2s(t.start_x + nx * 0.085, t.start_y + ny * 0.085)
        self.text(screen, self.fonts["badge"], "START", (32, 146, 96), lx, ly, "midleft")

        # Checkered finish line.
        f = t.finish
        tx, ty = f.tangent_x, f.tangent_y
        nx, ny = -ty, tx
        depth = 0.020
        cols, rows = 8, 2
        half_w = f.half_width
        for r in range(rows):
            for c in range(cols):
                u0 = -depth / 2 + depth * r / rows
                u1 = -depth / 2 + depth * (r + 1) / rows
                w0 = -half_w + 2 * half_w * c / cols
                w1 = -half_w + 2 * half_w * (c + 1) / cols
                quad = []
                for u, w in ((u0, w0), (u0, w1), (u1, w1), (u1, w0)):
                    wx = f.x + tx * u + nx * w
                    wy = f.y + ty * u + ny * w
                    quad.append(self.w2s(wx, wy))
                color = (24, 28, 36) if (r + c) % 2 == 0 else (250, 250, 248)
                pygame.draw.polygon(screen, color, quad)
                pygame.draw.polygon(screen, (30, 34, 42), quad, 1)
        fx, fy = self.w2s(f.x + nx * (half_w + 0.035), f.y + ny * (half_w + 0.035))
        self.text(screen, self.fonts["badge"], "FINISH", (52, 62, 78), fx, fy, "center")

    def _sensor_world(self):
        return self.sim.robot.sensor_positions()

    def _draw_robot(self, screen) -> None:
        robot = self.sim.robot
        ctrl = self.sim.controller
        scale = self.scale

        # --- underlay: sensor footprints + soft shadow ----------------------
        ov = self._overlay
        ov.fill((0, 0, 0, 0))
        (lx, ly), (rx, ry) = self._sensor_world()
        radius_m = self.sim.track.on_threshold
        fp_r = max(7, int(round(radius_m * scale)))
        for (wx, wy), on in (((lx, ly), ctrl.sensor_left), ((rx, ry), ctrl.sensor_right)):
            px, py = self.w2s(wx, wy)
            if on:
                pygame.draw.circle(ov, (52, 220, 130, 34), (px, py), fp_r)
                pygame.draw.circle(ov, (40, 190, 110, 110), (px, py), fp_r, 1)
            else:
                pygame.draw.circle(ov, (60, 70, 84, 16), (px, py), fp_r)
                pygame.draw.circle(ov, (80, 92, 108, 60), (px, py), fp_r, 1)
        cx, cy = self.w2s(robot.x + 0.016, robot.y + 0.022)
        shadow = pygame.Rect(0, 0, int(0.19 * scale), int(0.125 * scale))
        shadow.center = (cx, cy)
        pygame.draw.ellipse(ov, (20, 26, 34, 46), shadow)
        screen.blit(ov, (0, 0))

        # --- robot layer: draw in local pixels, then rotate about the axle --
        surf = self._robot_surface(robot, ctrl)
        rotated = pygame.transform.rotozoom(surf, -math.degrees(robot.theta), 1.0)
        rx_px, ry_px = self.w2s(robot.x, robot.y)
        rect = rotated.get_rect(center=(rx_px, ry_px))
        screen.blit(rotated, rect)

        # --- on top: LED glow ----------------------------------------------
        ov.fill((0, 0, 0, 0))
        for (wx, wy), on in (((lx, ly), ctrl.sensor_left), ((rx, ry), ctrl.sensor_right)):
            if not on:
                continue
            px, py = self.w2s(wx, wy)
            pygame.draw.circle(ov, (60, 255, 150, 28), (px, py), 15)
            pygame.draw.circle(ov, (60, 255, 150, 64), (px, py), 9)
            pygame.draw.circle(ov, (90, 255, 170, 125), (px, py), 5)
        screen.blit(ov, (0, 0))

    def _robot_surface(self, robot, ctrl) -> pygame.Surface:
        """Top view in local pixels: +x = forward, +y = robot's right side."""
        cfg = robot.cfg
        sc = self.scale
        size = 200
        c = size // 2
        surf = pygame.Surface((size, size), pygame.SRCALPHA)

        def L(fx, fy):
            return c + fx * sc, c + fy * sc

        def lrect(fx0, fy0, fx1, fy1):
            x0, y0 = L(fx0, fy0)
            x1, y1 = L(fx1, fy1)
            return pygame.Rect(int(round(min(x0, x1))), int(round(min(y0, y1))),
                               max(2, int(round(abs(x1 - x0)))),
                               max(2, int(round(abs(y1 - y0)))))

        # Drive wheels (rear, left and right of the axle).
        wheel_len = 0.072
        wheel_w = 0.024
        half_len = wheel_len / 2 * sc
        tread_spacing = max(5.0, 0.018 * sc)
        for side, angle in ((-1, robot.wheel_angle_left), (1, robot.wheel_angle_right)):
            wy = side * cfg.half_track
            wr = lrect(-wheel_len / 2, wy - wheel_w / 2, wheel_len / 2, wy + wheel_w / 2)
            pygame.draw.rect(surf, WHEEL_COL, wr, border_radius=4)
            pygame.draw.rect(surf, (14, 17, 23), wr, width=1, border_radius=4)
            offset = (angle * cfg.wheel_radius * sc) % tread_spacing
            k = 0
            while True:
                tx = -half_len + ((k * tread_spacing + offset) % (2 * half_len))
                if k * tread_spacing >= 2 * half_len + tread_spacing:
                    break
                x = int(round(c + tx))
                pygame.draw.line(surf, WHEEL_TREAD, (x, wr.top + 2), (x, wr.bottom - 3), 1)
                k += 1

        # Chassis. The rear edge stops ahead of the axle so both drive wheels
        # (and their motors) are clearly visible at the back of the robot.
        body = lrect(-0.020, -0.050, 0.126, 0.050)
        pygame.draw.rect(surf, ROBOT_BODY, body, border_radius=int(0.016 * sc))
        pygame.draw.rect(surf, ROBOT_EDGE, body, width=2, border_radius=int(0.016 * sc))
        # Rear bumper stripe.
        bumper = lrect(-0.020, -0.050, -0.006, 0.050)
        pygame.draw.rect(surf, (255, 152, 60), bumper, border_radius=6)
        pygame.draw.rect(surf, ROBOT_EDGE, bumper, width=2, border_radius=6)
        # Top plate.
        plate = lrect(-0.002, -0.034, 0.078, 0.034)
        pygame.draw.rect(surf, ROBOT_PLATE, plate, border_radius=6)
        pygame.draw.rect(surf, (166, 179, 196), plate, width=1, border_radius=6)
        # Two drive motors at the rear, inboard of the wheels.
        for side in (-1, 1):
            motor = lrect(0.000, side * 0.030 - 0.009, 0.034, side * 0.030 + 0.009)
            pygame.draw.rect(surf, (184, 140, 78), motor, border_radius=3)
            pygame.draw.rect(surf, (96, 68, 36), motor, width=1, border_radius=3)
            cap_x = L(0.034, side * 0.030)[0]
            pygame.draw.line(surf, (120, 128, 142), (cap_x, motor.centery),
                             (int(c + 0.041 * sc), motor.centery), 2)
            hub_x = L(0.004, side * 0.030)[0]
            pygame.draw.line(surf, (96, 68, 36), (hub_x, motor.top + 2),
                             (hub_x, motor.bottom - 2), 1)
        # Small controller board with pins, purely cosmetic.
        board = lrect(0.016, -0.017, 0.058, 0.017)
        pygame.draw.rect(surf, (36, 84, 108), board, border_radius=3)
        pygame.draw.rect(surf, (20, 44, 60), board, width=1, border_radius=3)
        chip = lrect(0.028, -0.008, 0.046, 0.008)
        pygame.draw.rect(surf, (22, 28, 36), chip, border_radius=1)
        for k in range(4):
            px = L(0.020 + k * 0.011, -0.017)[0]
            pygame.draw.line(surf, (255, 206, 110), (px, L(0, -0.017)[1]),
                             (px, L(0, -0.022)[1]), 1)
            pygame.draw.line(surf, (255, 206, 110), (px, L(0, 0.017)[1]),
                             (px, L(0, 0.022)[1]), 1)
        # Screws.
        for fx, fy in ((-0.013, -0.044), (-0.013, 0.044), (0.070, -0.026), (0.070, 0.026)):
            pygame.draw.circle(surf, (126, 139, 156), L(fx, fy), 2)
        # Front caster, visible as a small swivel wheel under the nose.
        cast = L(0.086, 0.0)
        pygame.draw.circle(surf, (150, 160, 174), cast, max(3, int(0.010 * sc)))
        pygame.draw.circle(surf, ROBOT_EDGE, cast, max(3, int(0.010 * sc)), 1)
        pygame.draw.circle(surf, (70, 80, 94), cast, max(1, int(0.004 * sc)))
        # Forward arrow on the plate.
        ax, ay = L(0.064, 0.0)
        arrow = [(ax + int(0.011 * sc), ay), (ax, ay - int(0.010 * sc)),
                 (ax, ay + int(0.010 * sc))]
        pygame.draw.polygon(surf, (70, 170, 215), arrow)

        # Sensor bracket (protruding slightly past the nose) and two domes.
        bar = lrect(0.100, -0.032, 0.134, 0.032)
        pygame.draw.rect(surf, (34, 42, 55), bar, border_radius=max(4, int(0.009 * sc)))
        pygame.draw.rect(surf, (16, 21, 29), bar, width=1,
                         border_radius=max(4, int(0.009 * sc)))
        r_outer = max(4.6, 0.0090 * sc)
        r_led = max(3.2, 0.0060 * sc)
        for side, on in ((-1, ctrl.sensor_left), (1, ctrl.sensor_right)):
            sx, sy = L(cfg.sensor_long, side * cfg.sensor_half_span)
            pygame.draw.circle(surf, (18, 24, 32), (int(sx), int(sy)), int(round(r_outer)))
            pygame.draw.circle(surf, (58, 70, 86), (int(sx), int(sy)), int(round(r_outer)), 1)
            led_col = LED_ON if on else LED_OFF
            pygame.draw.circle(surf, led_col, (int(sx), int(sy)), int(round(r_led)))
            if on:
                pygame.draw.circle(surf, (196, 255, 224),
                                   (int(sx) - 1, int(sy) - 1), 1)
            else:
                pygame.draw.circle(surf, (70, 80, 94), (int(sx), int(sy)),
                                   int(round(r_led)), 1)
        return surf

    def _draw_canvas_hud(self, screen) -> None:
        sim = self.sim
        # State badge, top-left.
        pill = pygame.Rect(16, 16, 206, 40)
        self.alpha_panel(screen, pill, (13, 18, 27, 228), radius=12,
                         border=(52, 66, 88, 255))
        col = STATE_COLORS.get(sim.state, MUTED)
        pygame.draw.circle(screen, col, (38, 36), 5)
        self.text(screen, self.fonts["state"], sim.state, TEXT, 52, 36, "midleft")

        # Timer, top-right.
        tp = pygame.Rect(CANVAS_W - 16 - 172, 16, 172, 40)
        self.alpha_panel(screen, tp, (13, 18, 27, 228), radius=12,
                         border=(52, 66, 88, 255))
        self.text(screen, self.fonts["label"], "TIME", MUTED, tp.x + 14, 36, "midleft")
        self.text(screen, self.fonts["time"], f"{sim.elapsed:6.3f} s", TEXT,
                  tp.right - 14, 36, "midright")

        if self.paused and sim.state == RUNNING:
            pp = pygame.Rect(CANVAS_W // 2 - 118, 16, 236, 40)
            self.alpha_panel(screen, pp, (38, 29, 8, 238), radius=12,
                             border=(255, 196, 84, 255))
            self.text(screen, self.fonts["state"], "PAUSED  ·  SPACE TO RESUME", AMBER,
                      pp.centerx, pp.centery, "center")

        # Key hints, bottom-left.
        self.text(screen, self.fonts["hint"],
                  "R  start / restart      SPACE  pause      drag sliders to tune live      D  draw path",
                  (96, 104, 116), 18, HEIGHT - 18, "bottomleft")

        # Result cards under the top badges.
        if sim.state == FINISHED:
            self._draw_finish_card(screen)
        elif sim.state == LINE_LOST:
            self._draw_lost_card(screen)

    def _draw_finish_card(self, screen) -> None:
        sim = self.sim
        card = pygame.Rect(CANVAS_W // 2 - 196, 70, 392, 118)
        self.alpha_panel(screen, card, (12, 18, 27, 236), radius=14,
                         border=(64, 196, 255, 255))
        self.text(screen, self.fonts["badge"], "RUN COMPLETE", GREEN,
                  card.x + 18, card.y + 14)
        self.text(screen, self.fonts["result"], f"{sim.elapsed:.2f}", TEXT,
                  card.x + 18, card.y + 38)
        tw = self.fonts["result"].size(f"{sim.elapsed:.2f}")[0]
        self.text(screen, self.fonts["small"], "s", MUTED, card.x + 22 + tw, card.y + 56)
        self.text(screen, self.fonts["tiny"], "RUN TIME", MUTED, card.x + 20, card.y + 84)
        sx = card.x + 178
        rows = (
            ("AVG SPEED", f"{sim.average_speed:.2f} m/s"),
            ("PEAK SPEED", f"{sim.peak_speed:.2f} m/s"),
            ("PEAK ACCEL", f"{sim.peak_accel:.2f} m/s²"),
        )
        for i, (label, value) in enumerate(rows):
            yy = card.y + 16 + i * 22
            self.text(screen, self.fonts["tiny"], label, MUTED, sx, yy)
            self.text(screen, self.fonts["mini"], value, TEXT, card.right - 18, yy - 2,
                      "topright")
        self.text(screen, self.fonts["hint"], "R  run again", ACCENT, card.right - 18,
                  card.bottom - 12, "bottomright")

    def _draw_lost_card(self, screen) -> None:
        card = pygame.Rect(CANVAS_W // 2 - 196, 70, 392, 86)
        self.alpha_panel(screen, card, (12, 18, 27, 236), radius=14,
                         border=(255, 96, 110, 255))
        self.text(screen, self.fonts["badge"], "LINE LOST", RED, card.x + 18, card.y + 14)
        self.text(screen, self.fonts["body"],
                  "Neither sensor saw the line for 0.55 s, so the motors stopped.",
                  TEXT, card.x + 18, card.y + 40)
        self.text(screen, self.fonts["small"],
                  "Try a lower base speed or Kp, then press R to run again.",
                  MUTED, card.x + 18, card.y + 60)

    # -------------------------------------------------------------- panel side
    def _card(self, screen, rect, color=CARD, border=CARD_LINE, radius=13):
        pygame.draw.rect(screen, color, rect, border_radius=radius)
        if border is not None:
            pygame.draw.rect(screen, border, rect, width=1, border_radius=radius)

    def _draw_panel(self, screen) -> None:
        x0 = PANEL_X + 20
        w = PANEL_W - 40
        sim = self.sim
        robot = sim.robot
        ctrl = sim.controller

        pygame.draw.rect(screen, PANEL_BG, pygame.Rect(PANEL_X, 0, PANEL_W, HEIGHT))

        # Header.
        self.text(screen, self.fonts["title"], "LINE FOLLOWER", TEXT, x0, 16)
        self.text(screen, self.fonts["sub"],
                  "2 sensors  ·  2 rear drive motors  ·  live dynamics", MUTED, x0, 44)

        # ---- speed & acceleration cards -----------------------------------
        cy, ch = 66, 96
        card_w = (w - 10) // 2
        speed_card = pygame.Rect(x0, cy, card_w, ch)
        accel_card = pygame.Rect(speed_card.right + 10, cy, card_w, ch)

        self._metric_card(screen, speed_card, "SPEED", f"{robot.speed:.2f}", "m/s",
                          f"{robot.speed * 3.6:.2f} km/h", SPEED_COL,
                          robot.speed / 1.0)
        self._metric_card(screen, accel_card, "ACCELERATION", f"{robot.accel:.2f}",
                          "m/s²", f"peak {sim.peak_accel:.2f}", ACCEL_COL,
                          robot.accel / 2.5)

        # ---- wheel / motor mini stats -------------------------------------
        stats_rect = pygame.Rect(x0, 172, w, 50)
        self._card(screen, stats_rect, color=CARD_HI, border=None, radius=11)
        r = robot.cfg.wheel_radius
        def _fmt_torque(tau: float) -> str:
            val = tau * 1000.0
            return f"{0.0 if abs(val) < 0.5 else val:.0f} mN·m"

        def _fmt_wheel(w: float) -> str:
            return f"{0.0 if abs(w) < 0.005 else w:.2f} m/s"

        stats = (
            ("LEFT WHEEL", _fmt_wheel(robot.wheel_left * r)),
            ("RIGHT WHEEL", _fmt_wheel(robot.wheel_right * r)),
            ("LEFT TORQUE", _fmt_torque(robot.torque_left)),
            ("RIGHT TORQUE", _fmt_torque(robot.torque_right)),
        )
        col_w = w / 4
        for i, (label, value) in enumerate(stats):
            cx = x0 + i * col_w + 13
            self.text(screen, self.fonts["mini"], value, TEXT, cx, 179)
            self.text(screen, self.fonts["tiny"], label, MUTED, cx, 199)
            if i:
                lx = int(x0 + i * col_w)
                pygame.draw.line(screen, CARD_LINE, (lx, 181), (lx, 213), 1)

        # ---- sensor LEDs ---------------------------------------------------
        s_rect = pygame.Rect(x0, 232, w, 46)
        self._card(screen, s_rect)
        self._led_chip(screen, s_rect.x + 16, s_rect.centery, ctrl.sensor_left, "LEFT")
        self._led_chip(screen, s_rect.x + 122, s_rect.centery, ctrl.sensor_right, "RIGHT")
        if ctrl.line_lost:
            status, col = "LINE LOST", RED
        elif ctrl.sensor_left and ctrl.sensor_right:
            status, col = "BOTH ON LINE", GREEN
        elif ctrl.sensor_left:
            status, col = "LEFT ON LINE", GREEN
        elif ctrl.sensor_right:
            status, col = "RIGHT ON LINE", GREEN
        elif ctrl.searching:
            status, col = "SEARCHING…", AMBER
        else:
            status, col = "NO LINE", RED
        self.text(screen, self.fonts["label"], status, col, s_rect.right - 14,
                  s_rect.centery, "midright")

        # ---- strip charts ---------------------------------------------------
        self._draw_chart(screen, pygame.Rect(x0, 288, w, 118), "SPEED", "m/s", 1,
                         SPEED_COL, (0.5, 0.75, 1.0, 1.5, 2.0, 2.5, 3.0, 4.0))
        self._draw_chart(screen, pygame.Rect(x0, 416, w, 118), "ACCELERATION", "m/s²",
                         2, ACCEL_COL, (1.5, 2.0, 2.5, 3.0, 4.0, 5.0))

        # ---- sliders --------------------------------------------------------
        self.text(screen, self.fonts["label"], "PID TUNING  ·  LIVE", MUTED, x0, 548)
        for sl in self.sliders:
            self._draw_slider(screen, sl)

        # ---- buttons --------------------------------------------------------
        if sim.state == READY:
            primary_label = "START RUN"
        elif sim.state == RUNNING:
            primary_label = "RESTART"
        else:
            primary_label = "RUN AGAIN"
        self._button(screen, self.btn_primary, primary_label, primary=True)
        if sim.state == RUNNING and self.paused:
            sec_label, sec_active = "RESUME", True
        else:
            sec_label, sec_active = "PAUSE", False
        self._button(screen, self.btn_secondary, sec_label, primary=False,
                     active=sec_active, enabled=(sim.state == RUNNING))

        # Footer.
        self.text(screen, self.fonts["tiny"],
                  "240 Hz physics  ·  motor torque, slip & inertia",
                  DIM, x0, HEIGHT - 14, "bottomleft")
        self.text(screen, self.fonts["tiny"], "R restart  ·  SPACE pause", DIM,
                  x0 + w, HEIGHT - 14, "bottomright")

    def _metric_card(self, screen, rect, label, value, unit, secondary, color, frac):
        """Big number with its unit set on the same baseline, never overlapping."""
        self._card(screen, rect)
        self.text(screen, self.fonts["label"], label, MUTED,
                  rect.x + 14, rect.y + 19, "midleft")
        self.text(screen, self.fonts["mono_s"], secondary, MUTED,
                  rect.right - 14, rect.y + 19, "midright")
        num = self.text(screen, self.fonts["big"], value, color,
                        rect.x + 13, rect.y + 31)
        self.text(screen, self.fonts["small"], unit, MUTED,
                  num.right + 5, num.bottom - 7, "bottomleft")
        bar = pygame.Rect(rect.x + 14, rect.bottom - 14, rect.w - 28, 5)
        self._bar(screen, bar, _clamp(frac, 0, 1), color)

    def _bar(self, screen, rect, frac, color):
        pygame.draw.rect(screen, (38, 49, 67), rect, border_radius=3)
        fill_w = int(rect.w * _clamp(frac, 0, 1))
        if fill_w > 2:
            pygame.draw.rect(screen, color, pygame.Rect(rect.x, rect.y, fill_w, rect.h),
                             border_radius=3)

    def _led_chip(self, screen, x, cy, on, label):
        col = LED_ON if on else (52, 62, 78)
        pygame.draw.circle(screen, col, (x + 8, cy), 7)
        if on:
            pygame.draw.circle(screen, (180, 255, 214), (x + 6, cy - 2), 2)
            pygame.draw.circle(screen, (40, 130, 90), (x + 8, cy), 9, 1)
        else:
            pygame.draw.circle(screen, (86, 98, 116), (x + 8, cy), 7, 2)
        self.text(screen, self.fonts["label"], label, TEXT if on else MUTED, x + 24, cy,
                  "midleft")

    def _draw_chart(self, screen, rect, title, unit, series, color, candidates) -> None:
        self._card(screen, rect)
        sim = self.sim
        history = sim.history
        window = 8.0
        now = sim.elapsed
        values = [h[series] for h in history if h[0] >= now - window]
        current = sim.robot.speed if series == 1 else sim.robot.accel
        scale = _nice_scale(max(values + [current, candidates[0]]), candidates)

        self.text(screen, self.fonts["label"], title, MUTED,
                  rect.x + 13, rect.y + 17, "midleft")
        self.text(screen, self.fonts["tiny"], f"last {window:.0f} s", DIM,
                  rect.x + 13 + self.fonts["label"].size(title)[0] + 8,
                  rect.y + 18, "midleft")
        self.text(screen, self.fonts["mono_s"], f"max {scale:.1f} {unit}", MUTED,
                  rect.right - 13, rect.y + 17, "midright")

        plot = pygame.Rect(rect.x + 13, rect.y + 32, rect.w - 26, rect.h - 54)
        # Grid + axis labels.
        for i in range(5):
            gy = plot.bottom - int(plot.h * i / 4)
            col = (46, 60, 82) if i in (0, 4) else (33, 44, 61)
            pygame.draw.line(screen, col, (plot.left, gy), (plot.right, gy), 1)
        for i in range(5):
            gx = plot.left + int(plot.w * i / 4)
            pygame.draw.line(screen, (31, 41, 57), (gx, plot.top), (gx, plot.bottom), 1)
        # Time labels sit in their own strip below the plot frame.
        self.text(screen, self.fonts["tiny"], "now", DIM, plot.right, rect.bottom - 8,
                  "bottomright")
        self.text(screen, self.fonts["tiny"], f"-{window:.0f} s", DIM, plot.left,
                  rect.bottom - 8, "bottomleft")

        pts = []
        for t, spd, acc in history:
            age = now - t
            if age < -0.001 or age > window:
                continue
            val = spd if series == 1 else acc
            px = int(plot.right - (age / window) * plot.w)
            py = int(plot.bottom - _clamp(val / scale, 0.0, 1.0) * plot.h)
            pts.append((px, py))

        old_clip = screen.get_clip()
        screen.set_clip(plot.inflate(2, 2))
        if len(pts) >= 2:
            pygame.draw.lines(screen, color, False, pts, 2)
            # Soft fill between the curve and zero line.
            if len(pts) > 1:
                poly = pts + [(pts[-1][0], plot.bottom), (pts[0][0], plot.bottom)]
                fill = pygame.Surface(plot.size, pygame.SRCALPHA)
                local = [(x - plot.x, y - plot.y) for x, y in poly]
                pygame.draw.polygon(fill, (*color, 30), local)
                screen.blit(fill, plot.topleft)
        if pts:
            pygame.draw.circle(screen, color, pts[-1], 4)
            pygame.draw.circle(screen, TEXT, pts[-1], 2)
        screen.set_clip(old_clip)

    def _draw_slider(self, screen, sl: Slider) -> None:
        row = sl.row
        value = getattr(self.sim.controller_cfg, sl.attr)
        self.text(screen, self.fonts["small"], sl.label, TEXT if not sl.dragging else ACCENT,
                  row.x + 2, row.y + 3)
        self.text(screen, self.fonts["mini"], sl.fmt.format(value) + sl.suffix, TEXT,
                  row.x + row.w - 2, row.y + 2, "topright")
        left, width, cy = self._slider_geometry(sl)
        track = pygame.Rect(left, cy - 3, width, 6)
        pygame.draw.rect(screen, (36, 47, 65), track, border_radius=3)
        frac = sl.fraction(value)
        kx = int(left + frac * width)
        if kx > left + 2:
            pygame.draw.rect(screen, ACCENT, pygame.Rect(left, cy - 3, kx - left, 6),
                             border_radius=3)
        knob_col = (245, 250, 255)
        pygame.draw.circle(screen, (10, 14, 22), (kx, cy), 8)
        pygame.draw.circle(screen, ACCENT if (sl.dragging or sl.row.collidepoint(pygame.mouse.get_pos()))
                           else knob_col, (kx, cy), 6)
        if sl.dragging:
            pygame.draw.circle(screen, TEXT, (kx, cy), 2)

    def _button(self, screen, rect, label, primary=False, active=False, enabled=True):
        mouse = pygame.mouse.get_pos()
        hover = enabled and rect.collidepoint(mouse)
        if primary:
            if not enabled:
                self._card(screen, rect, color=(42, 58, 76), border=None, radius=11)
                self.text(screen, self.fonts["btn"], label, DIM, rect.centerx,
                          rect.centery, "center")
            else:
                col = (86, 210, 255) if hover else ACCENT
                self._card(screen, rect, color=col, border=None, radius=11)
                self.text(screen, self.fonts["btn"], label, (8, 16, 26), rect.centerx,
                          rect.centery, "center")
        else:
            if not enabled:
                bg, border, fg = (19, 26, 38), (34, 45, 62), DIM
            elif active:
                bg, border, fg = (54, 43, 14), AMBER, AMBER
            else:
                bg = CARD_HI if hover else CARD
                border, fg = (70, 88, 114) if hover else CARD_LINE, TEXT
            self._card(screen, rect, color=bg, border=border, radius=11)
            self.text(screen, self.fonts["btn"], label, fg, rect.centerx, rect.centery,
                      "center")


def run() -> None:
    App().run()
