import tkinter as tk
import numpy as np
import time
from audio_engine import SPEED_OF_SOUND

MAX_RANGE = 1000.0

class RadarCanvas:
    def __init__(self, parent, size=500):
        self.sz = size
        self.h = size // 2
        self.waves = []
        self.canvas = tk.Canvas(parent, width=size, height=size, bg="#0b0c0e", highlightthickness=1, highlightbackground="#333333")
        self.canvas.pack(padx=10, pady=8)
        self._draw_grid()

    def _draw_grid(self):
        h = self.h
        for i in range(0, self.sz + 1, 25):
            c = "#2a2e35" if i == h else "#16181c"
            self.canvas.create_line(i, 0, i, self.sz, fill=c)
            self.canvas.create_line(0, i, self.sz, i, fill=c)
        for d in (250, 500, 750, 1000):
            r = (d / MAX_RANGE) * h
            self.canvas.create_oval(h - r, h - r, h + r, h + r, outline="#1f2630", dash=(3, 5))
            self.canvas.create_text(h + 20, h - r + 8, text=f"{d}m", fill="#445566", font=("Arial", 7))
        self.canvas.create_polygon(h, h - 9, h - 5, h + 4, h + 5, h + 4, fill="#ff3355")
        self.dist_line = self.canvas.create_line(h, h, h, h, fill="#224466", dash=(2, 2))
        self.wind_line = self.canvas.create_line(35, 35, 55, 35, fill="#44aa88", arrow=tk.LAST, width=2)
        self.canvas.create_text(35, 14, text="WIND", fill="#44aa88", font=("Arial", 7, "bold"))
        self.heli_ring = self.canvas.create_oval(0, 0, 0, 0, outline="#555555", width=2)
        self.heli_dot = self.canvas.create_oval(0, 0, 0, 0, fill="#555555", outline="")

    def to_meters(self, px, py):
        mx = np.clip(((px - self.h) / self.h) * MAX_RANGE, -MAX_RANGE, MAX_RANGE)
        my = np.clip(((self.h - py) / self.h) * MAX_RANGE, -MAX_RANGE, MAX_RANGE)
        return float(mx), float(my)

    def set_engine_color(self, on):
        c = "#3399ff" if on else "#555555"
        self.canvas.itemconfig(self.heli_ring, outline=c)
        self.canvas.itemconfig(self.heli_dot, fill=c)

    def spawn_wave(self, x, y):
        oid = self.canvas.create_oval(0, 0, 0, 0, outline="#2288aa", width=1)
        self.waves.append({"x": x, "y": y, "t0": time.time(), "id": oid})

    def draw_path(self, nav):
        self.canvas.delete("nav_path")
        if len(nav.curve_pts) >= 2:
            coords = []
            for pt in nav.curve_pts:
                coords.extend([self.h + (pt[0] / MAX_RANGE) * self.h, self.h - (pt[1] / MAX_RANGE) * self.h])
            self.canvas.create_line(*coords, fill="#aa8822", width=2, dash=(4, 3), tags="nav_path")
        for idx, (wx, wy) in enumerate(nav.waypoints):
            px, py = self.h + (wx / MAX_RANGE) * self.h, self.h - (wy / MAX_RANGE) * self.h
            self.canvas.create_oval(px - 4, py - 4, px + 4, py + 4, fill="#ffcc33", outline="", tags="nav_path")
            self.canvas.create_text(px + 9, py - 7, text=str(idx + 1), fill="#ffcc33", font=("Arial", 8, "bold"), tags="nav_path")

    def update(self, audio):
        h = self.h
        px, py = h + (audio.x / MAX_RANGE) * h, h - (audio.y / MAX_RANGE) * h
        self.canvas.coords(self.dist_line, h, h, px, py)
        r = 9 + (audio.altitude / 500.0) * 18
        self.canvas.coords(self.heli_ring, px - r, py - r, px + r, py + r)
        self.canvas.coords(self.heli_dot, px - 3, py - 3, px + 3, py + 3)
        w_rad = np.radians(audio.wind_dir)
        wx, wy = np.sin(w_rad) * audio.wind_speed, np.cos(w_rad) * audio.wind_speed
        self.canvas.coords(self.wind_line, 35, 35, 35 + np.sin(w_rad) * 18, 35 - np.cos(w_rad) * 18)
        now = time.time()
        for w in self.waves[:]:
            age = now - w["t0"]
            rad_m = age * SPEED_OF_SOUND
            if rad_m > 2200.0:
                self.canvas.delete(w["id"])
                self.waves.remove(w)
            else:
                cx = h + ((w["x"] + wx * age) / MAX_RANGE) * h
                cy = h - ((w["y"] + wy * age) / MAX_RANGE) * h
                rp = (rad_m / MAX_RANGE) * h
                self.canvas.coords(w["id"], cx - rp, cy - rp, cx + rp, cy + rp)
