
Helicopter Sound Simulator

An interactive 2D radar and procedural helicopter sound synthesizer written in Python. The audio is generated in real time from pink noise without any pre-recorded samples, simulating basic outdoor acoustic physics.

How It Works

• Sound Synthesis: Built on a pink noise generator (Paul Kellet's filter) amplitude-modulated to replicate rotor blade slaps, layered with low-frequency engine hum and forward-flight blade-vortex interaction (BVI) crackle.
• Acoustic Physics:
	• Speed of sound (~343 m/s): At a 1 km distance, sound arrives with a realistic ~3-second delay.
	• Doppler effect: Moving the helicopter dynamically shifts the delay buffer read pointer, naturally shifting pitch and rotor tempo.
	• Ground reflection (Lloyd's mirror effect): Calculates path differences between direct and ground-reflected sound waves, altering the timbre as altitude changes.
	• Atmospheric attenuation: High frequencies roll off over distance, leaving only a deep low-end rumble far away.
	• Binaural 3D audio: Uses interaural time difference (ITD) and head-shadow filtering (best experienced with headphones).

Controls

• START / STOP ENGINE — Spools the rotor up or down with inertia.
• Left Click + Drag — Move the helicopter across the radar up to a 1000 m radius.
• Right Click + Drag (Up/Down) — Adjust altitude (2.5 m to 500 m).
• Mouse Wheel — Adjust target rotor RPM.

Installation & Usage

Install numpy and sounddevice (tkinter comes pre-installed with most Python distributions):
pip install numpy sounddevice
python helicopter_real_physics.py
