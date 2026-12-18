"""Paint-style path editor: draw tape on a 10 cm grid sheet, then run the robot on it."""
from __future__ import annotations

import math

import pygame

from . import paint
from .app import (
    ACCEL_COL, ACCENT, AMBER, App, BG, CANVAS_W, CARD, CARD_HI, CARD_LINE, DIM,
    FLOOR, FLOOR_GRID, GREEN, HEIGHT, MUTED, PANEL_BG, PANEL_W, PANEL_X, RED,
    SPEED_COL, STATE_COLORS, TEXT, TRACK_COL, WIDTH, _clamp,
)
from .simulation import FINISHED, LINE_LOST, READY, RUNNING

ERASER_RADIUS = 0.045   # m, world-space radius of the eraser stroke


class PaintApp(App):
    """Draw a path with mouse tools on a 10 cm sheet; the robot follows it."""

    def __init__(self) -> None:
        super().__init__()
        pygame.display.set_caption("2-Sensor Line Follower  ·  Path Painter")
        self.next_mode = None

        # Fixed sheet view (world metres -> canvas pixels). The sheet itself is
        # 1.6 m x 1.4 m = 16 x 14 cells of 10 cm.
        margin_l, margin_r, margin_t, margin_b = 58, 28, 64, 44
        avail_w = CANVAS_W - margin_l - margin_r
        avail_h = HEIGHT - margin_t - margin_b
        self.scale = min(avail_w / paint.SHEET_W, avail_h / paint.SHEET_H)
        self.ox = margin_l + (avail_w - paint.SHEET_W * self.scale) * 0.5
        self.oy = margin_t + (avail_h - paint.SHEET_H * self.scale) * 0.5
        self.sheet_rect = pygame.Rect(
            int(round(self.ox)), int(round(self.oy)),
            int(round(paint.SHEET_W * self.scale)),
            int(round(paint.SHEET_H * self.scale)))
        self.line_px = max(6, int(round(self.sim.track_cfg.line_width * self.scale)))

        # Paint state.
        self.path: list[tuple[float, float]] = []
        self.track_valid = False
        self.status_msg = "Drag on the sheet to draw the tape path."
        self.undo_stack: list[list[tuple[float, float]]] = []
        self.tool = "pen"
        self.drag_mode: str | None = None       # "pen" | "line" | "erase"
        self.line_start: tuple[float, float] | None = None
        self.line_end: tuple[float, float] | None = None
        self.cursor_px: tuple[int, int] | None = None
        self._erase_changed = False

        # Widgets in the right panel.
        x0 = PANEL_X + 20
        w = PANEL_W - 40
        gap = 8
        tw = (w - 2 * gap) // 3
        self.tool_rects = {
            "pen": pygame.Rect(x0, 88, tw, 36),
            "line": pygame.Rect(x0 + tw + gap, 88, tw, 36),
            "erase": pygame.Rect(x0 + 2 * (tw + gap), 88, tw, 36),
        }
        self.btn_undo = pygame.Rect(x0, 132, (w - gap) // 2, 32)
        self.btn_clear = pygame.Rect(self.btn_undo.right + gap, 132,
                                     w - (w - gap) // 2 - gap, 32)
        self.btn_run = pygame.Rect(x0, 266, 142, 40)
        self.btn_pause = pygame.Rect(self.btn_run.right + gap, 266, 105, 40)
        self.btn_edit = pygame.Rect(self.btn_pause.right + gap, 266,
                                    w - 142 - 105 - 2 * gap, 40)
        for i, sl in enumerate(self.sliders):
            sl.row = pygame.Rect(x0, 486 + i * 36, w, 34)

    # ------------------------------------------------------------ coordinates
    def _to_world(self, pos) -> tuple[float, float]:
        wx = _clamp((pos[0] - self.ox) / self.scale, 0.0, paint.SHEET_W)
        wy = _clamp((pos[1] - self.oy) / self.scale, 0.0, paint.SHEET_H)
        return wx, wy

    # ------------------------------------------------------------- action API
    def start_run(self) -> None:
        if not self.track_valid:
            return
        super().start_run()

    def edit_path(self) -> None:
        if not self.track_valid:
            return
        self.sim.reset()
        self.paused = False
        self._accumulator = 0.0

    def _push_undo(self) -> None:
        self.undo_stack.append(list(self.path))
        if len(self.undo_stack) > 40:
            self.undo_stack.pop(0)

    def _prepare_edit(self) -> None:
        """Entering edit mode aborts any run / result so the sheet is editable."""
        if self.sim.state != READY:
            self.sim.reset()
            self.paused = False
            self._accumulator = 0.0

    def undo(self) -> None:
        if not self.undo_stack:
            return
        self._prepare_edit()
        self.path = self.undo_stack.pop()
        self.drag_mode = None
        self._finalize()

    def clear_path(self) -> None:
        if not self.path:
            return
        self._prepare_edit()
        self._push_undo()
        self.path = []
        self.drag_mode = None
        self._finalize()

    def _finalize(self) -> None:
        self.drag_mode = None
        self.line_start = None
        self.line_end = None
        if not self.path:
            self.track_valid = False
            self.status_msg = "Drag on the sheet to draw the tape path."
            return
        track, err = paint.build_track_from_path(self.path, self.sim.track_cfg)
        if track is None:
            self.track_valid = False
            self.status_msg = err or "Path cannot be followed"
        else:
            self.sim.set_track(track)
            self.track_valid = True
            self.status_msg = "Ready — press RUN and the robot follows the tape."

    # ------------------------------------------------------------------ events
    def handle_event(self, event: pygame.event.Event) -> bool:
        if event.type == pygame.QUIT:
            return False
        if event.type == pygame.KEYDOWN:
            if event.key == pygame.K_ESCAPE:
                return False
            if event.key == pygame.K_t:
                self.next_mode = "sim"
                return False
            if event.key == pygame.K_r:
                self.start_run()
            elif event.key == pygame.K_SPACE:
                self.toggle_pause()
            elif event.key == pygame.K_z and (event.mod & pygame.KMOD_CTRL):
                self.undo()
            return True
        if event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
            pos = event.pos
            self.cursor_px = pos
            if self._handle_panel_click(pos):
                return True
            if pos[0] < CANVAS_W:
                self._canvas_mouse_down(pos)
        elif event.type == pygame.MOUSEMOTION:
            self.cursor_px = event.pos
            if self._active_slider is not None:
                self._set_slider_from_mouse(self._active_slider, event.pos[0])
            else:
                self._canvas_mouse_move(event.pos)
        elif event.type == pygame.MOUSEBUTTONUP and event.button == 1:
            if self._active_slider is not None:
                self._active_slider.dragging = False
                self._active_slider = None
            else:
                self._canvas_mouse_up(event.pos)
        return True

    def _handle_panel_click(self, pos) -> bool:
        if pos[0] < PANEL_X:
            return False
        for name, rect in self.tool_rects.items():
            if rect.collidepoint(pos):
                self.tool = name
                return True
        if self.btn_undo.collidepoint(pos):
            self.undo()
            return True
        if self.btn_clear.collidepoint(pos):
            self.clear_path()
            return True
        if self.btn_run.collidepoint(pos):
            self.start_run()
            return True
        if self.btn_pause.collidepoint(pos):
            self.toggle_pause()
            return True
        if self.btn_edit.collidepoint(pos):
            self.edit_path()
            return True
        for sl in self.sliders:
            if sl.row.collidepoint(pos):
                self._active_slider = sl
                sl.dragging = True
                self._set_slider_from_mouse(sl, pos[0])
                break
        return True

    def _canvas_mouse_down(self, pos) -> None:
        if not self.sheet_rect.collidepoint(pos) or self.sim.state == RUNNING:
            return
        world = self._to_world(pos)
        if self.tool == "pen":
            self._prepare_edit()
            self._push_undo()
            self.path = [world]
            self.drag_mode = "pen"
            self.track_valid = False
            self.status_msg = "Drawing… release to finish the path."
        elif self.tool == "line":
            self._prepare_edit()
            self.line_start = world
            self.line_end = world
            self.drag_mode = "line"
            # Undo snapshot is pushed on release, only if a line was drawn.
        elif self.tool == "erase":
            if not self.path:
                return
            self._prepare_edit()
            self._erase_changed = False   # undo snapshot pushed on first cut
            self.drag_mode = "erase"
            self.track_valid = False
            self._erase_at(world)
            self.status_msg = "Erasing… release to finish the path."
        self.cursor_px = pos

    def _erase_at(self, world) -> None:
        new_path = paint.erase_path(self.path, world, ERASER_RADIUS)
        if new_path != self.path:
            if not self._erase_changed:
                self._push_undo()
                self._erase_changed = True
            self.path = new_path

    def _canvas_mouse_move(self, pos) -> None:
        step = self.sim.track_cfg.sample_step
        if self.drag_mode == "pen":
            paint.extend_path(self.path, self._to_world(pos), step)
        elif self.drag_mode == "line":
            self.line_end = self._to_world(pos)
        elif self.drag_mode == "erase":
            self._erase_at(self._to_world(pos))

    def _canvas_mouse_up(self, pos) -> None:
        mode = self.drag_mode
        if mode is None:
            return
        if mode == "line" and self.line_start is not None:
            end = self._to_world(pos)
            if math.hypot(end[0] - self.line_start[0],
                          end[1] - self.line_start[1]) >= 0.01:
                self._push_undo()
                self.path = paint.line_path(self.line_start, end,
                                            self.sim.track_cfg.sample_step)
        # For pen/line/erase, self.path already holds the result.
        if mode in ("pen", "erase") and not self.path:
            self._prepare_edit()
        self._finalize()

    # ------------------------------------------------------------- canvas side
    def _draw_canvas(self, screen) -> None:
        canvas = pygame.Rect(0, 0, CANVAS_W, HEIGHT)
        screen.set_clip(canvas)
        screen.fill(BG, canvas)
        self._draw_sheet(screen)
        self._draw_path(screen)
        self._draw_canvas_hud(screen)
        self._draw_cursor(screen)
        screen.set_clip(None)
        pygame.draw.line(screen, (48, 62, 84), (CANVAS_W, 0), (CANVAS_W, HEIGHT), 1)

    def _draw_sheet(self, screen) -> None:
        r = self.sheet_rect
        pygame.draw.rect(screen, (5, 8, 14), r.move(4, 5), border_radius=4)
        pygame.draw.rect(screen, FLOOR, r, border_radius=4)

        nx = int(round(paint.SHEET_W / paint.GRID))
        ny = int(round(paint.SHEET_H / paint.GRID))
        for i in range(nx + 1):
            x = int(round(self.ox + i * paint.GRID * self.scale))
            major = i % 5 == 0
            col = (201, 195, 181) if major else FLOOR_GRID
            pygame.draw.line(screen, col, (x, r.top), (x, r.bottom),
                             2 if major else 1)
            label = str(i * 10)
            self.text(screen, self.fonts["tiny"], label,
                      (104, 112, 124) if major else DIM,
                      x, r.top - 5, "midbottom")
        for j in range(ny + 1):
            y = int(round(self.oy + j * paint.GRID * self.scale))
            major = j % 5 == 0
            col = (201, 195, 181) if major else FLOOR_GRID
            pygame.draw.line(screen, col, (r.left, y), (r.right, y),
                             2 if major else 1)
            if j > 0:
                self.text(screen, self.fonts["tiny"], str(j * 10),
                          (104, 112, 124) if major else DIM,
                          r.left - 7, y, "midright")
        self.text(screen, self.fonts["tiny"], "cm", DIM, r.right + 8, r.top - 5,
                  "midleft")
        pygame.draw.rect(screen, (176, 170, 156), r, 2, border_radius=4)

    def _draw_path(self, screen) -> None:
        if self.drag_mode == "line" and self.line_start is not None \
                and self.line_end is not None:
            pts_w = paint.line_path(self.line_start, self.line_end,
                                    self.sim.track_cfg.sample_step)
        elif self.track_valid and self.drag_mode is None:
            pts_w = self.sim.track.points
        else:
            pts_w = self.path

        half = self.sim.track_cfg.line_width * self.scale / 2.0
        edge = 3.0
        if len(pts_w) >= 2:
            pts = [(self.ox + x * self.scale, self.oy + y * self.scale)
                   for x, y in pts_w]
            pygame.draw.polygon(screen, (205, 199, 186), self._ribbon(pts, half + edge))
            pygame.draw.polygon(screen, TRACK_COL, self._ribbon(pts, half))
            for p in (pts[0], pts[-1]):
                pygame.draw.circle(screen, (205, 199, 186), p, int(round(half + edge)))
                pygame.draw.circle(screen, TRACK_COL, p, int(round(half)))
        elif len(pts_w) == 1:
            p = self.w2s(*pts_w[0])
            pygame.draw.circle(screen, TRACK_COL, p, max(2, int(round(half))))

        if self.track_valid and self.drag_mode is None:
            self._draw_markers(screen)
            self._draw_robot(screen)
        elif len(pts_w) >= 2:
            # Direction hint while drawing: green start dot, amber end dot.
            p0 = self.w2s(*pts_w[0])
            p1 = self.w2s(*pts_w[-1])
            for p, col in ((p0, GREEN), (p1, AMBER)):
                pygame.draw.circle(screen, (20, 26, 34), p, 7)
                pygame.draw.circle(screen, col, p, 5)

    def _draw_cursor(self, screen) -> None:
        if self.cursor_px is None or self.sim.state == RUNNING:
            return
        mouse = self.cursor_px
        if not self.sheet_rect.collidepoint(mouse):
            return
        if self.tool == "erase":
            radius = max(4, int(round(ERASER_RADIUS * self.scale)))
            pygame.draw.circle(screen, (205, 74, 84), mouse, radius, 2)
            pygame.draw.circle(screen, (205, 74, 84), mouse, radius + 3, 1)
        else:
            pygame.draw.circle(screen, (34, 44, 60), mouse, 4, 1)
            pygame.draw.circle(screen, (34, 44, 60), mouse, 1)

    def _draw_canvas_hud(self, screen) -> None:
        sim = self.sim
        pill = pygame.Rect(16, 10, 190, 36)
        self.alpha_panel(screen, pill, (13, 18, 27, 228), radius=12,
                         border=(52, 66, 88, 255))
        col = STATE_COLORS.get(sim.state, MUTED)
        pygame.draw.circle(screen, col, (37, 28), 5)
        self.text(screen, self.fonts["state"], sim.state, TEXT, 50, 28, "midleft")

        tp = pygame.Rect(CANVAS_W - 16 - 172, 10, 172, 36)
        self.alpha_panel(screen, tp, (13, 18, 27, 228), radius=12,
                         border=(52, 66, 88, 255))
        self.text(screen, self.fonts["label"], "TIME", MUTED, tp.x + 14, 28, "midleft")
        self.text(screen, self.fonts["time"], f"{sim.elapsed:6.3f} s", TEXT,
                  tp.right - 14, 28, "midright")

        if self.paused and sim.state == RUNNING:
            pp = pygame.Rect(CANVAS_W // 2 - 118, 10, 236, 36)
            self.alpha_panel(screen, pp, (38, 29, 8, 238), radius=12,
                             border=(255, 196, 84, 255))
            self.text(screen, self.fonts["state"], "PAUSED  ·  SPACE TO RESUME", AMBER,
                      pp.centerx, pp.centery, "center")

        self.text(screen, self.fonts["hint"],
                  "Drag on the sheet to draw   ·   10 cm grid   ·   R run   ·   "
                  "SPACE pause   ·   Ctrl+Z undo   ·   T sample track",
                  (96, 104, 116), 18, HEIGHT - 12, "bottomleft")

        if self.track_valid and sim.state == FINISHED:
            self._draw_finish_card(screen)
        elif self.track_valid and sim.state == LINE_LOST:
            self._draw_lost_card(screen)

    # -------------------------------------------------------------- panel side
    def _draw_panel(self, screen) -> None:
        x0 = PANEL_X + 20
        w = PANEL_W - 40
        sim = self.sim
        robot = sim.robot
        ctrl = sim.controller

        pygame.draw.rect(screen, PANEL_BG, pygame.Rect(PANEL_X, 0, PANEL_W, HEIGHT))
        self.text(screen, self.fonts["title"], "PATH PAINTER", TEXT, x0, 16)
        self.text(screen, self.fonts["sub"],
                  "Draw a tape path  ·  the robot follows it", MUTED, x0, 44)

        # ---- tools ----------------------------------------------------------
        self.text(screen, self.fonts["label"], "TOOLS", MUTED, x0, 70)
        labels = {"pen": "PEN", "line": "LINE", "erase": "ERASER"}
        for name, rect in self.tool_rects.items():
            self._tool_button(screen, rect, labels[name], self.tool == name)
        self._button(screen, self.btn_undo, "UNDO", enabled=bool(self.undo_stack))
        self._button(screen, self.btn_clear, "CLEAR", enabled=bool(self.path))

        # ---- path info ------------------------------------------------------
        info = pygame.Rect(x0, 174, w, 66)
        self._card(screen, info)
        length = self._display_length()
        self.text(screen, self.fonts["label"], "PATH LENGTH", MUTED,
                  info.x + 13, info.y + 12, "midleft")
        self.text(screen, self.fonts["med"], f"{length * 100.0:.1f} cm", TEXT,
                  info.right - 13, info.y + 12, "midright")
        status_col = GREEN if self.track_valid else (
            MUTED if not self.path else AMBER)
        self.text(screen, self.fonts["tiny"], self.status_msg, status_col,
                  info.x + 13, info.y + 36, "midleft")
        self.text(screen, self.fonts["tiny"],
                  "Tape 3.6 cm wide · smoothing rounds sharp corners",
                  DIM, info.x + 13, info.y + 52, "midleft")

        # ---- run controls ---------------------------------------------------
        self.text(screen, self.fonts["label"], "RUN", MUTED, x0, 250)
        if sim.state == READY:
            run_label = "START RUN"
        elif sim.state == RUNNING:
            run_label = "RESTART"
        else:
            run_label = "RUN AGAIN"
        self._button(screen, self.btn_run, run_label, primary=True,
                     enabled=self.track_valid)
        pause_label, pause_active = ("RESUME", True) if (
            sim.state == RUNNING and self.paused) else ("PAUSE", False)
        self._button(screen, self.btn_pause, pause_label, active=pause_active,
                     enabled=(sim.state == RUNNING))
        self._button(screen, self.btn_edit, "EDIT", enabled=(sim.state != READY))

        # ---- speed & acceleration ------------------------------------------
        cy, ch = 318, 88
        card_w = (w - 10) // 2
        speed_card = pygame.Rect(x0, cy, card_w, ch)
        accel_card = pygame.Rect(speed_card.right + 10, cy, card_w, ch)
        self._metric_card(screen, speed_card, "SPEED", f"{robot.speed:.2f}", "m/s",
                          f"{robot.speed * 3.6:.2f} km/h", SPEED_COL,
                          robot.speed / 1.0)
        self._metric_card(screen, accel_card, "ACCELERATION", f"{robot.accel:.2f}",
                          "m/s²", f"peak {sim.peak_accel:.2f}", ACCEL_COL,
                          robot.accel / 2.5)

        # ---- sensors --------------------------------------------------------
        s_rect = pygame.Rect(x0, 416, w, 44)
        self._card(screen, s_rect)
        if self.track_valid and self.drag_mode is None:
            self._led_chip(screen, s_rect.x + 16, s_rect.centery,
                           ctrl.sensor_left, "LEFT")
            self._led_chip(screen, s_rect.x + 122, s_rect.centery,
                           ctrl.sensor_right, "RIGHT")
            if ctrl.line_lost:
                status, scol = "LINE LOST", RED
            elif ctrl.sensor_left and ctrl.sensor_right:
                status, scol = "BOTH ON LINE", GREEN
            elif ctrl.sensor_left:
                status, scol = "LEFT ON LINE", GREEN
            elif ctrl.sensor_right:
                status, scol = "RIGHT ON LINE", GREEN
            elif ctrl.searching:
                status, scol = "SEARCHING…", AMBER
            else:
                status, scol = "NO LINE", RED
            self.text(screen, self.fonts["label"], status, scol, s_rect.right - 14,
                      s_rect.centery, "midright")
        else:
            self.text(screen, self.fonts["label"], "NO PATH YET", DIM,
                      s_rect.centerx, s_rect.centery, "center")

        # ---- live PID sliders ----------------------------------------------
        self.text(screen, self.fonts["label"], "PID TUNING  ·  LIVE", MUTED, x0, 470)
        for sl in self.sliders:
            self._draw_slider(screen, sl)

        # ---- speed chart ----------------------------------------------------
        self._draw_chart(screen, pygame.Rect(x0, 634, w, 132), "SPEED", "m/s", 1,
                         SPEED_COL, (0.5, 0.75, 1.0, 1.5, 2.0, 2.5, 3.0, 4.0))

        self.text(screen, self.fonts["tiny"], "240 Hz physics  ·  10 cm sheet grid",
                  DIM, x0, HEIGHT - 9, "bottomleft")
        self.text(screen, self.fonts["tiny"], "T  sample track", DIM,
                  x0 + w, HEIGHT - 9, "bottomright")

    def _display_length(self) -> float:
        if self.track_valid and self.drag_mode is None:
            return paint.polyline_length(self.sim.track.points)
        if self.drag_mode == "line" and self.line_start and self.line_end:
            return math.hypot(self.line_end[0] - self.line_start[0],
                              self.line_end[1] - self.line_start[1])
        return paint.polyline_length(self.path)

    def _tool_button(self, screen, rect, label, active) -> None:
        hover = rect.collidepoint(pygame.mouse.get_pos())
        if active:
            bg, border, fg = (22, 54, 72), ACCENT, ACCENT
        else:
            bg = CARD_HI if hover else CARD
            border = (70, 88, 114) if hover else CARD_LINE
            fg = TEXT
        self._card(screen, rect, color=bg, border=border, radius=10)
        self.text(screen, self.fonts["btn"], label, fg, rect.centerx, rect.centery,
                  "center")


def run() -> None:
    PaintApp().run()
