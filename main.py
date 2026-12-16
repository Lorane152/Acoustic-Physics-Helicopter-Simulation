import tkinter as tk
import numpy as np
from audio_engine import HelicopterAudio, PRESETS, SPEED_OF_SOUND, EAR_HEIGHT
from navigation import CurvedNavigator
from radar_ui import RadarCanvas, MAX_RANGE

class HelicopterApp:
    def __init__(self, root):
        self.root = root
        self.root.title("3D Helicopter Acoustic Simulator")
        self.root.configure(bg="#111111")
        self.audio = HelicopterAudio()
        self.nav = CurvedNavigator()
        self.radar = RadarCanvas(self.root, 500)
        self.mode = "Manual"
        self.ap_t = 0.0
        self.last_rmb_y = None
        self.keys = set()
        self.vx = 0.0
        self.vy = 0.0
        self.vz = 0.0
        self.bind_events()
        self.build_controls()
        self.tick_ui()

    def bind_events(self):
        c = self.radar.canvas
        c.bind("<Button-1>", self.on_lmb)
        c.bind("<B1-Motion>", lambda e: self.on_lmb(e) if not (e.state & 0x0004) else None)
        c.bind("<Button-3>", self.on_rmb)
        c.bind("<B3-Motion>", self.on_rmb_drag)
        c.bind("<MouseWheel>", lambda e: self.change_rpm(0.5 if e.delta > 0 else -0.5))
        c.bind("<Button-4>", lambda e: self.change_rpm(0.5))
        c.bind("<Button-5>", lambda e: self.change_rpm(-0.5))
        self.root.bind("<KeyPress>", self.on_key_down)
        self.root.bind("<KeyRelease>", self.on_key_up)

    def on_key_down(self, e):
        self.keys.add(e.keysym)
        if e.keysym in ("Up", "Down", "Left", "Right") and self.mode != "Manual":
            self.mode = "Manual"
            self.btn_mode.config(text="Mode: Manual")

    def on_key_up(self, e):
        self.keys.discard(e.keysym)

    def build_controls(self):
        r1 = tk.Frame(self.root, bg="#111111")
        r1.pack(fill=tk.X, padx=10, pady=2)
        self.btn_eng = tk.Button(r1, text="START ENGINE", command=self.toggle_engine, bg="#1b4d2e", fg="white", font=("Arial", 9, "bold"), width=13, relief=tk.FLAT)
        self.btn_eng.pack(side=tk.LEFT, padx=3)
        self.btn_mode = tk.Button(r1, text="Mode: Manual", command=self.cycle_mode, bg="#223344", fg="white", font=("Arial", 9), width=13, relief=tk.FLAT)
        self.btn_mode.pack(side=tk.LEFT, padx=3)
        self.btn_pre = tk.Button(r1, text="Light 2-Blade", command=self.cycle_preset, bg="#2d2640", fg="white", font=("Arial", 9), width=14, relief=tk.FLAT)
        self.btn_pre.pack(side=tk.LEFT, padx=3)
        tk.Button(r1, text="PING WAVE", command=lambda: self.radar.spawn_wave(self.audio.x, self.audio.y), bg="#1f3b4d", fg="#66ccff", font=("Arial", 9), width=10, relief=tk.FLAT).pack(side=tk.LEFT, padx=3)
        self.btn_rec = tk.Button(r1, text="REC WAV", command=self.toggle_rec, bg="#333333", fg="white", font=("Arial", 9, "bold"), width=9, relief=tk.FLAT)
        self.btn_rec.pack(side=tk.LEFT, padx=3)
        r2 = tk.Frame(self.root, bg="#111111")
        r2.pack(fill=tk.X, padx=10, pady=2)
        for lbl, attr, lo, hi, val in [("Wind m/s:", "wind_speed", 0, 25, 5), ("Wind Deg:", "wind_dir", 0, 360, 90), ("Humidity %:", "humidity", 10, 100, 50)]:
            tk.Label(r2, text=lbl, fg="#888888", bg="#111111", font=("Arial", 8)).pack(side=tk.LEFT)
            s = tk.Scale(r2, from_=lo, to=hi, orient=tk.HORIZONTAL, bg="#111111", fg="white", troughcolor="#222222", highlightthickness=0, length=85, command=lambda v, a=attr: setattr(self.audio, a, float(v)))
            s.set(val)
            s.pack(side=tk.LEFT, padx=3)
        tk.Label(self.root, text="Arrows: Fly | PgUp/PgDn: Alt | Ctrl+LMB: Path | Ctrl+RMB: Clear", fg="#667788", bg="#111111", font=("Arial", 8)).pack()
        self.info = tk.Label(self.root, text="", fg="#3399ff", bg="#111111", font=("Consolas", 9))
        self.info.pack(pady=3)

    def toggle_engine(self):
        self.audio.engine_on = not self.audio.engine_on
        on = self.audio.engine_on
        self.btn_eng.config(text="STOP ENGINE" if on else "START ENGINE", bg="#6e1e26" if on else "#1b4d2e")
        self.radar.set_engine_color(on)
        if on:
            self.radar.spawn_wave(self.audio.x, self.audio.y)

    def cycle_mode(self):
        modes = ["Manual", "Flyby", "Orbit", "Path"]
        self.mode = modes[(modes.index(self.mode) + 1) % len(modes)]
        self.ap_t = 0.0
        self.vx = self.vy = 0.0
        self.btn_mode.config(text=f"Mode: {self.mode}")

    def cycle_preset(self):
        names = list(PRESETS.keys())
        self.audio.preset_name = names[(names.index(self.audio.preset_name) + 1) % len(names)]
        self.audio.target_freq = PRESETS[self.audio.preset_name]["freq"]
        self.btn_pre.config(text=self.audio.preset_name)

    def toggle_rec(self):
        if not self.audio.recording:
            self.audio.rec_frames = []
            self.audio.recording = True
            self.btn_rec.config(text="STOP REC", bg="#aa2222")
        else:
            self.audio.recording = False
            self.btn_rec.config(text="REC WAV", bg="#333333")
            self.audio.save_wav()

    def on_lmb(self, e):
        mx, my = self.radar.to_meters(e.x, e.y)
        if e.state & 0x0004:
            self.nav.add_point(mx, my)
            self.radar.draw_path(self.nav)
            if len(self.nav.waypoints) >= 2:
                self.mode = "Path"
                self.btn_mode.config(text="Mode: Path")
            return
        if self.mode != "Manual":
            self.mode = "Manual"
            self.btn_mode.config(text="Mode: Manual")
        self.vx = self.vy = 0.0
        self.audio.x, self.audio.y = mx, my

    def on_rmb(self, e):
        if e.state & 0x0004:
            self.nav.clear()
            self.radar.draw_path(self.nav)
            return
        self.last_rmb_y = e.y

    def on_rmb_drag(self, e):
        if self.last_rmb_y is not None and not (e.state & 0x0004):
            self.audio.altitude = np.clip(self.audio.altitude + (self.last_rmb_y - e.y) * 1.5, 2.5, 500.0)
            self.last_rmb_y = e.y

    def change_rpm(self, d):
        self.audio.target_freq = np.clip(self.audio.target_freq + d, 7.0, 32.0)

    def update_keyboard_flight(self, dt):
        ax = (1.0 if "Right" in self.keys else 0.0) - (1.0 if "Left" in self.keys else 0.0)
        ay = (1.0 if "Up" in self.keys else 0.0) - (1.0 if "Down" in self.keys else 0.0)
        az = (1.0 if "Prior" in self.keys else 0.0) - (1.0 if "Next" in self.keys else 0.0)
        if ax != 0.0 and ay != 0.0:
            ax *= 0.7071
            ay *= 0.7071
        accel, drag, max_v = 110.0, 2.2, 75.0
        self.vx += (ax * accel - self.vx * drag) * dt
        self.vy += (ay * accel - self.vy * drag) * dt
        self.vz += (az * 50.0 - self.vz * 3.0) * dt
        spd = np.hypot(self.vx, self.vy)
        if spd > max_v:
            self.vx *= max_v / spd
            self.vy *= max_v / spd
        self.audio.x = float(np.clip(self.audio.x + self.vx * dt, -MAX_RANGE, MAX_RANGE))
        self.audio.y = float(np.clip(self.audio.y + self.vy * dt, -MAX_RANGE, MAX_RANGE))
        self.audio.altitude = float(np.clip(self.audio.altitude + self.vz * dt, 2.5, 500.0))

    def tick_ui(self):
        dt = 0.04
        if self.mode == "Manual":
            self.update_keyboard_flight(dt)
        elif self.mode == "Flyby":
            self.ap_t += dt
            self.audio.x, self.audio.y = ((self.ap_t * 55.0 + 1000.0) % 2000.0) - 1000.0, 140.0
        elif self.mode == "Orbit":
            self.ap_t += 0.015
            self.audio.x, self.audio.y = 320.0 * np.cos(self.ap_t), 320.0 * np.sin(self.ap_t)
        elif self.mode == "Path":
            pos = self.nav.step(dt)
            if pos is not None:
                self.audio.x, self.audio.y = pos
        self.radar.update(self.audio)
        dist = np.sqrt(self.audio.x**2 + self.audio.y**2 + (self.audio.altitude - EAR_HEIGHT)**2)
        rec_s = " [REC]" if self.audio.recording else ""
        self.info.config(text=f"[{'ON' if self.audio.engine_on else 'OFF'}]{rec_s} Dist:{dist:6.1f}m | Alt:{self.audio.altitude:4.0f}m | Lag:{dist/SPEED_OF_SOUND:4.2f}s | RPM:{self.audio.target_freq:4.1f}Hz")
        self.root.after(40, self.tick_ui)

    def close(self):
        self.audio.stop()
        self.root.destroy()

if __name__ == "__main__":
    root = tk.Tk()
    app = HelicopterApp(root)
    root.protocol("WM_DELETE_WINDOW", app.close)
    root.mainloop()
