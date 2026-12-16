import tkinter as tk
import numpy as np
import sounddevice as sd

SAMPLE_RATE = 44100
BLOCK_SIZE = 1024
SPEED_OF_SOUND = 343.0
MAX_RANGE = 1000.0
EAR_HEIGHT = 1.7
import numpy as np
import sounddevice as sd
import wave

SAMPLE_RATE = 44100
BLOCK_SIZE = 1024
SPEED_OF_SOUND = 343.0
EAR_HEIGHT = 1.7

PRESETS = {
    "Light 2-Blade": {"freq": 13.5, "sharp": 3.2, "bass": 0.30, "tail": 0.12, "sub": 0.0},
    "Heavy Transport": {"freq": 10.5, "sharp": 2.4, "bass": 0.55, "tail": 0.07, "sub": 0.25},
    "Coaxial": {"freq": 16.5, "sharp": 2.8, "bass": 0.42, "tail": 0.0, "sub": 0.18},
}

class HelicopterAudio:
    def __init__(self):
        self.x, self.y, self.altitude = 0.0, 200.0, 45.0
        self.prev_x, self.prev_y = self.x, self.y
        self.engine_on = False
        self.preset_name = "Light 2-Blade"
        self.target_freq = PRESETS[self.preset_name]["freq"]
        self.current_freq, self.phase = 0.0, 0.0
        self.wind_speed, self.wind_dir, self.humidity = 5.0, 90.0, 50.0
        self.recording = False
        self.rec_frames = []
        self.b = np.zeros(7)
        self.buf_len = SAMPLE_RATE * 5
        self.wave_buf = np.zeros(self.buf_len)
        self.smooth_delay = 0.6 * SAMPLE_RATE
        self.lp_l = self.lp_r = self.sub_l = self.sub_r = 0.0
        self.stream = sd.OutputStream(samplerate=SAMPLE_RATE, blocksize=BLOCK_SIZE, channels=2, callback=self.callback)
        self.stream.start()

    def pink_noise(self, n):
        w = np.random.uniform(-1, 1, n)
        out = np.zeros(n)
        c1 = np.array([0.99886, 0.99332, 0.96900, 0.86650, 0.55000, -0.7616])
        c2 = np.array([0.0555179, 0.0750759, 0.1538520, 0.3104856, 0.5329522, -0.0168980])
        for i in range(n):
            self.b[:6] = c1 * self.b[:6] + w[i] * c2
            out[i] = np.sum(self.b) + w[i] * 0.5362
            self.b[6] = w[i] * 0.115926
        return out * 0.25

    def read_delayed(self, delays):
        idx = np.clip((self.buf_len - BLOCK_SIZE) + np.arange(BLOCK_SIZE) - delays, 0, self.buf_len - 2)
        i0 = idx.astype(np.int32)
        frac = idx - i0
        return self.wave_buf[i0] * (1.0 - frac) + self.wave_buf[i0 + 1] * frac

    def save_wav(self, filename="helicopter_rec.wav"):
        if self.rec_frames:
            data = np.concatenate(self.rec_frames, axis=0)
            pcm = np.int16(np.clip(data, -1.0, 1.0) * 32767)
            with wave.open(filename, "wb") as wf:
                wf.setnchannels(2)
                wf.setsampwidth(2)
                wf.setframerate(SAMPLE_RATE)
                wf.writeframes(pcm.tobytes())

    def callback(self, outdata, frames, t_info, status):
        dt_blk = frames / SAMPLE_RATE
        p = PRESETS[self.preset_name]
        goal = self.target_freq if self.engine_on else 0.0
        rate = 3.0 if self.engine_on else 1.6
        self.current_freq = min(goal, self.current_freq + rate * dt_blk) if self.current_freq < goal else max(goal, self.current_freq - rate * dt_blk)
        spool = np.clip(self.current_freq / 12.0, 0.0, 1.2)
        vx, vy = (self.x - self.prev_x) / dt_blk, (self.y - self.prev_y) / dt_blk
        self.prev_x, self.prev_y = self.x, self.y
        speed = np.hypot(vx, vy)
        bvi = 0.0
        if speed > 1.0:
            to_l = np.array([-self.x, -self.y]) / (np.hypot(self.x, self.y) + 1e-5)
            bvi = np.clip(np.dot(np.array([vx, vy]) / speed, to_l), 0.0, 1.0) * np.clip(speed / 60.0, 0.0, 1.0)
        if self.current_freq > 0.05:
            freq = max(0.1, self.current_freq - (self.altitude / 500.0) * 0.7)
            ph = self.phase + np.arange(frames) * freq / SAMPLE_RATE
            self.phase = (self.phase + frames * freq / SAMPLE_RATE) % 1.0
            sin_p = np.sin(2 * np.pi * ph)
            env = 0.18 + (0.82 + bvi * 0.5) * (np.maximum(0, sin_p) ** (p["sharp"] + bvi * 3.0))
            tail = p["tail"] * np.sin(11 * np.pi * ph) * (0.5 + 0.5 * np.sin(4 * np.pi * ph))
            sub = p["sub"] * np.sin(4 * np.pi * ph)
            src = (self.pink_noise(frames) + 0.15 * np.sin(6 * np.pi * ph) + tail + sub + p["bass"] * sin_p) * env * spool
        else:
            src = np.zeros(frames)
        self.wave_buf = np.roll(self.wave_buf, -frames)
        self.wave_buf[-frames:] = src
        d_horiz = np.hypot(self.x, self.y)
        dist_dir = np.sqrt(d_horiz**2 + (self.altitude - EAR_HEIGHT)**2) + 1.0
        dist_gnd = np.sqrt(d_horiz**2 + (self.altitude + EAR_HEIGHT)**2) + 1.0
        w_rad = np.radians(self.wind_dir)
        wind_along = (np.sin(w_rad) * (-self.x) + np.cos(w_rad) * (-self.y)) / (d_horiz + 1e-5) * self.wind_speed
        eff_c = max(250.0, SPEED_OF_SOUND + wind_along)
        target_delay = (dist_dir / eff_c) * SAMPLE_RATE
        delays = np.linspace(self.smooth_delay, target_delay, frames)
        self.smooth_delay = target_delay
        gnd_wave = self.read_delayed(delays + ((dist_gnd - dist_dir) / eff_c) * SAMPLE_RATE) * 0.65
        att = np.clip((30.0 / (dist_dir + 15.0)) ** 1.15 * np.exp(-dist_dir / (550.0 + self.humidity * 3.5)), 0.0, 1.0)
        az = self.x / dist_dir
        itd = abs(az) * (0.09 / eff_c) * SAMPLE_RATE * 2.1
        sig_l = (self.read_delayed(delays + (itd if az >= 0 else 0.0)) + gnd_wave * 0.5) * att
        sig_r = (self.read_delayed(delays + (0.0 if az >= 0 else itd)) + gnd_wave * 0.5) * att
        base_a = np.clip(0.02 + 0.92 * np.exp(-dist_dir / (240.0 + self.humidity * 1.4)), 0.02, 0.92) * (0.90 if self.y >= 0 else 0.55)
        al = np.clip(base_a * (1.0 - max(0.0, az) * 0.35), 0.015, 0.95)
        ar = np.clip(base_a * (1.0 - max(0.0, -az) * 0.35), 0.015, 0.95)
        for i in range(frames):
            self.lp_l += al * (sig_l[i] - self.lp_l)
            self.lp_r += ar * (sig_r[i] - self.lp_r)
            self.sub_l += (al * 0.65) * (self.lp_l - self.sub_l)
            self.sub_r += (ar * 0.65) * (self.lp_r - self.sub_r)
            sig_l[i], sig_r[i] = self.sub_l, self.sub_r
        ang = (np.clip(az * np.exp(-dist_dir / 950.0), -1.0, 1.0) + 1.0) * (np.pi / 4.0)
        outdata[:, 0], outdata[:, 1] = sig_l * np.cos(ang), sig_r * np.sin(ang)
        if self.recording:
            self.rec_frames.append(outdata.copy())

    def stop(self):
        self.stream.stop()
        self.stream.close()


class HelicopterPhysicsSim:
    def __init__(self, root):
        self.root = root
        self.root.title("Acoustic Physics Helicopter Sim")
        self.root.configure(bg="#111111")
        self.x, self.y, self.altitude = 0.0, 150.0, 40.0
        self.prev_x, self.prev_y = self.x, self.y
        self.engine_on = False
        self.target_freq, self.current_freq, self.phase = 16.0, 0.0, 0.0
        self.last_rmb_y = None
        self.b = np.zeros(7)
        self.buf_len = SAMPLE_RATE * 4
        self.wave_buf = np.zeros(self.buf_len)
        self.smooth_delay = np.sqrt(self.x**2 + self.y**2 + (self.altitude - EAR_HEIGHT)**2) / SPEED_OF_SOUND * SAMPLE_RATE
        self.lp_l = self.lp_r = self.sub_l = self.sub_r = 0.0
        self.setup_ui()
        self.stream = sd.OutputStream(samplerate=SAMPLE_RATE, blocksize=BLOCK_SIZE, channels=2, callback=self.audio_callback)
        self.stream.start()

    def setup_ui(self):
        self.sz = 520
        self.canvas = tk.Canvas(self.root, width=self.sz, height=self.sz, bg="#0b0c0e", highlightthickness=1, highlightbackground="#333333")
        self.canvas.pack(padx=10, pady=10)
        h = self.sz // 2
        for i in range(0, self.sz + 1, 26):
            c = "#2a2e35" if i == h else "#16181c"
            self.canvas.create_line(i, 0, i, self.sz, fill=c)
            self.canvas.create_line(0, i, self.sz, i, fill=c)
        for d in (250, 500, 750, 1000):
            r = (d / MAX_RANGE) * h
            self.canvas.create_oval(h - r, h - r, h + r, h + r, outline="#1f2630", dash=(3, 5))
            self.canvas.create_text(h + 20, h - r + 8, text=f"{d}m", fill="#445566", font=("Arial", 7))
        self.canvas.create_polygon(h, h - 10, h - 5, h + 4, h + 5, h + 4, fill="#ff3355")
        self.dist_line = self.canvas.create_line(h, h, h, h, fill="#224466", dash=(2, 2))
        self.heli_ring = self.canvas.create_oval(0, 0, 0, 0, outline="#555555", width=2)
        self.heli_dot = self.canvas.create_oval(0, 0, 0, 0, fill="#555555", outline="")
        self.canvas.bind("<Button-1>", self.on_lmb)
        self.canvas.bind("<B1-Motion>", self.on_lmb)
        self.canvas.bind("<Button-3>", lambda e: setattr(self, "last_rmb_y", e.y))
        self.canvas.bind("<B3-Motion>", self.on_rmb)
        self.canvas.bind("<MouseWheel>", lambda e: self.change_rpm(0.5 if e.delta > 0 else -0.5))
        self.canvas.bind("<Button-4>", lambda e: self.change_rpm(0.5))
        self.canvas.bind("<Button-5>", lambda e: self.change_rpm(-0.5))
        ctrl = tk.Frame(self.root, bg="#111111")
        ctrl.pack(fill=tk.X, padx=10, pady=4)
        self.btn = tk.Button(ctrl, text="START ENGINE", command=self.toggle_engine, bg="#1b4d2e", fg="white", font=("Arial", 10, "bold"), width=15, relief=tk.FLAT)
        self.btn.pack(side=tk.LEFT, padx=5)
        tk.Label(ctrl, text="LMB: Move (1km) | RMB: Altitude | Wheel: RPM", fg="#888888", bg="#111111", font=("Arial", 9)).pack(side=tk.LEFT, padx=10)
        self.info = tk.Label(self.root, text="", fg="#3399ff", bg="#111111", font=("Consolas", 9))
        self.info.pack(pady=5)
        self.update_ui()

    def toggle_engine(self):
        self.engine_on = not self.engine_on
        self.btn.config(text="STOP ENGINE" if self.engine_on else "START ENGINE", bg="#6e1e26" if self.engine_on else "#1b4d2e")
        c = "#3399ff" if self.engine_on else "#555555"
        self.canvas.itemconfig(self.heli_ring, outline=c)
        self.canvas.itemconfig(self.heli_dot, fill=c)
        self.update_ui()

    def on_lmb(self, e):
        h = self.sz / 2
        self.x = np.clip(((e.x - h) / h) * MAX_RANGE, -MAX_RANGE, MAX_RANGE)
        self.y = np.clip(((h - e.y) / h) * MAX_RANGE, -MAX_RANGE, MAX_RANGE)
        self.update_ui()

    def on_rmb(self, e):
        if self.last_rmb_y is not None:
            self.altitude = np.clip(self.altitude + (self.last_rmb_y - e.y) * 1.5, 2.5, 500.0)
            self.last_rmb_y = e.y
            self.update_ui()

    def change_rpm(self, d):
        self.target_freq = np.clip(self.target_freq + d, 8.0, 32.0)
        self.update_ui()

    def update_ui(self):
        h = self.sz / 2
        px, py = h + (self.x / MAX_RANGE) * h, h - (self.y / MAX_RANGE) * h
        self.canvas.coords(self.dist_line, h, h, px, py)
        r = 10 + (self.altitude / 500.0) * 20
        self.canvas.coords(self.heli_ring, px - r, py - r, px + r, py + r)
        self.canvas.coords(self.heli_dot, px - 3, py - 3, px + 3, py + 3)
        dist = np.sqrt(self.x**2 + self.y**2 + (self.altitude - EAR_HEIGHT)**2)
        lag = dist / SPEED_OF_SOUND
        self.info.config(text=f"[{'ON' if self.engine_on else 'OFF'}] Dist:{dist:6.1f}m | Alt:{self.altitude:4.0f}m | Sound Lag:{lag:4.2f}s | RPM:{self.target_freq:4.1f}Hz")

    def pink_noise(self, n):
        w = np.random.uniform(-1, 1, n)
        out = np.zeros(n)
        c1 = np.array([0.99886, 0.99332, 0.96900, 0.86650, 0.55000, -0.7616])
        c2 = np.array([0.0555179, 0.0750759, 0.1538520, 0.3104856, 0.5329522, -0.0168980])
        for i in range(n):
            self.b[:6] = c1 * self.b[:6] + w[i] * c2
            out[i] = np.sum(self.b) + w[i] * 0.5362
            self.b[6] = w[i] * 0.115926
        return out * 0.25

    def read_delayed(self, delays):
        idx = (self.buf_len - BLOCK_SIZE) + np.arange(BLOCK_SIZE) - delays
        idx = np.clip(idx, 0, self.buf_len - 2)
        i0 = idx.astype(np.int32)
        frac = idx - i0
        return self.wave_buf[i0] * (1.0 - frac) + self.wave_buf[i0 + 1] * frac

    def audio_callback(self, outdata, frames, time, status):
        dt_blk = frames / SAMPLE_RATE
        goal = self.target_freq if self.engine_on else 0.0
        rate = 3.0 if self.engine_on else 1.6
        self.current_freq = min(goal, self.current_freq + rate * dt_blk) if self.current_freq < goal else max(goal, self.current_freq - rate * dt_blk)
        spool = np.clip(self.current_freq / 14.0, 0.0, 1.2)
        vx, vy = (self.x - self.prev_x) / dt_blk, (self.y - self.prev_y) / dt_blk
        self.prev_x, self.prev_y = self.x, self.y
        speed = np.hypot(vx, vy)
        bvi_slap = 0.0
        if speed > 1.0:
            to_listener = np.array([-self.x, -self.y]) / (np.hypot(self.x, self.y) + 1e-5)
            vel_dir = np.array([vx, vy]) / speed
            bvi_slap = np.clip(np.dot(vel_dir, to_listener), 0.0, 1.0) * np.clip(speed / 60.0, 0.0, 1.0)
        if self.current_freq > 0.05:
            freq = max(0.1, self.current_freq - (self.altitude / 500.0) * 0.7)
            ph = self.phase + np.arange(frames) * freq / SAMPLE_RATE
            self.phase = (self.phase + frames * freq / SAMPLE_RATE) % 1.0
            sin_p = np.sin(2 * np.pi * ph)
            sharpness = 2.6 + bvi_slap * 3.5
            env = 0.18 + (0.82 + bvi_slap * 0.5) * (np.maximum(0, sin_p) ** sharpness)
            src = (self.pink_noise(frames) + 0.15 * np.sin(6 * np.pi * ph) * spool + 0.38 * sin_p) * env * spool
        else:
            src = np.zeros(frames)
        self.wave_buf = np.roll(self.wave_buf, -frames)
        self.wave_buf[-frames:] = src
        d_horiz = np.hypot(self.x, self.y)
        dist_direct = np.sqrt(d_horiz**2 + (self.altitude - EAR_HEIGHT)**2) + 1.0
        dist_ground = np.sqrt(d_horiz**2 + (self.altitude + EAR_HEIGHT)**2) + 1.0
        target_delay = (dist_direct / SPEED_OF_SOUND) * SAMPLE_RATE
        delays = np.linspace(self.smooth_delay, target_delay, frames)
        self.smooth_delay = target_delay
        path_diff_samples = ((dist_ground - dist_direct) / SPEED_OF_SOUND) * SAMPLE_RATE
        direct_wave = self.read_delayed(delays)
        ground_wave = self.read_delayed(delays + path_diff_samples) * 0.65
        att = np.clip((30.0 / (dist_direct + 15.0)) ** 1.15 * np.exp(-dist_direct / 700.0), 0.0, 1.0)
        mono = (direct_wave + ground_wave) * att
        az = self.x / dist_direct
        itd = abs(az) * (0.09 / SPEED_OF_SOUND) * SAMPLE_RATE * 2.1
        sig_l = self.read_delayed(delays + (itd if az >= 0 else 0.0)) * att + ground_wave * att * 0.5
        sig_r = self.read_delayed(delays + (0.0 if az >= 0 else itd)) * att + ground_wave * att * 0.5
        base_a = np.clip(0.02 + 0.92 * np.exp(-dist_direct / 300.0), 0.02, 0.92) * (0.90 if self.y >= 0 else 0.55)
        al = np.clip(base_a * (1.0 - max(0.0, az) * 0.35), 0.015, 0.95)
        ar = np.clip(base_a * (1.0 - max(0.0, -az) * 0.35), 0.015, 0.95)
        for i in range(frames):
            self.lp_l += al * (sig_l[i] - self.lp_l)
            self.lp_r += ar * (sig_r[i] - self.lp_r)
            self.sub_l += (al * 0.65) * (self.lp_l - self.sub_l)
            self.sub_r += (ar * 0.65) * (self.lp_r - self.sub_r)
            sig_l[i], sig_r[i] = self.sub_l, self.sub_r
        ang = (np.clip(az * np.exp(-dist_direct / 950.0), -1.0, 1.0) + 1.0) * (np.pi / 4.0)
        outdata[:, 0], outdata[:, 1] = sig_l * np.cos(ang), sig_r * np.sin(ang)

    def close(self):
        self.stream.stop()
        self.stream.close()
        self.root.destroy()

if __name__ == "__main__":
    root = tk.Tk()
    app = HelicopterPhysicsSim(root)
    root.protocol("WM_DELETE_WINDOW", app.close)
    root.mainloop()
