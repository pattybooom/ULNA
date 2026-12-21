"""Small two-joint simulator and loose-servo bench controller.

Run from the ULNA folder with its virtual environment active:
    python concept2/software/two_motor_control.py
Simulation is selected by default. Real mode addresses only ID 1 or ID 2,
one at a time, and releases torque after each small move.
"""
import math
import queue
import sys
import threading
import tkinter as tk
from tkinter import ttk, messagebox
from pathlib import Path

SOFTWARE = Path(__file__).resolve().parent
sys.path.insert(0, str(SOFTWARE / 'simulator'))
from arm_model import fk
from hardware import usb_ports
from move_motor import SingleMotor


class TwoMotorApp:
    def __init__(self, root):
        self.root = root
        self.root.title('ULNA · Two Motor Control')
        self.root.geometry('760x560')
        self.root.minsize(620, 480)
        self.angles = [0.0, 0.0]
        self.busy = False
        self.results = queue.Queue()
        self.slider_vars = [tk.DoubleVar(value=0), tk.DoubleVar(value=0)]
        self.speed = tk.DoubleVar(value=20)
        self.speed_label = tk.StringVar(value='20°/s')
        self.angle_labels = []
        self.updating_sliders = False
        self.mode = tk.StringVar(value='Simulation')
        self.port = tk.StringVar()
        self.status = tk.StringVar(value='Simulation ready · drag either joint slider.')
        self.motor = None
        self.motor_key = None
        self.real_zero = {}
        self.real_angles = {}
        self.close_requested = False
        self._build()
        self.speed_scale.configure(state='disabled')
        self.refresh_ports()
        self.draw()
        self.root.protocol('WM_DELETE_WINDOW', self.close_window)
        self.root.after(100, self.check_results)

    def _build(self):
        root = self.root
        root.columnconfigure(0, weight=1)
        root.rowconfigure(1, weight=1)
        top = ttk.Frame(root, padding=(16, 14, 16, 8))
        top.grid(row=0, column=0, sticky='ew')
        ttk.Label(top, text='ULNA / TWO MOTORS', font=('TkDefaultFont', 16, 'bold')).pack(anchor='w')
        ttk.Label(top, text='Motor 1: base  ·  Motor 2: shoulder').pack(anchor='w', pady=(3, 0))

        body = ttk.Frame(root, padding=(16, 4, 16, 10))
        body.grid(row=1, column=0, sticky='nsew')
        body.columnconfigure(0, weight=1, minsize=275)
        body.columnconfigure(1, weight=2, minsize=290)
        body.rowconfigure(0, weight=1)

        controls = ttk.Frame(body)
        controls.grid(row=0, column=0, sticky='nsew', padx=(0, 14))
        mode_box = ttk.LabelFrame(controls, text='Control mode', padding=10)
        mode_box.pack(fill='x', pady=(0, 10))
        self.mode_buttons = []
        for text, value in (('Simulation (safe)', 'Simulation'), ('Real motors (bench)', 'Real motors')):
            button = ttk.Radiobutton(mode_box, text=text, variable=self.mode,
                                     value=value, command=self.mode_changed)
            button.pack(anchor='w')
            self.mode_buttons.append(button)
        portrow = ttk.Frame(mode_box)
        portrow.pack(fill='x', pady=(7, 0))
        self.port_box = ttk.Combobox(portrow, textvariable=self.port, state='readonly')
        self.port_box.pack(side='left', fill='x', expand=True)
        self.scan_button = ttk.Button(portrow, text='↻', width=3, command=self.refresh_ports)
        self.scan_button.pack(side='left', padx=(5, 0))

        move_box = ttk.LabelFrame(controls, text='Joint angles', padding=10)
        move_box.pack(fill='x', pady=(0, 10))
        self.sliders = []
        for sid, label in ((1, 'MOTOR 1  ·  BASE'), (2, 'MOTOR 2  ·  SHOULDER')):
            row = ttk.Frame(move_box)
            row.pack(fill='x', pady=5)
            heading = ttk.Frame(row)
            heading.pack(fill='x')
            ttk.Label(heading, text=label, font=('TkDefaultFont', 9, 'bold')).pack(side='left')
            value_label = ttk.Label(heading, text='0°', width=6, anchor='e')
            value_label.pack(side='right')
            self.angle_labels.append(value_label)
            scale = tk.Scale(row, variable=self.slider_vars[sid-1], orient='horizontal',
                             from_=-150 if sid == 1 else -100,
                             to=150 if sid == 1 else 100, resolution=1,
                             showvalue=False, length=240,
                             command=lambda value, i=sid: self.slider_changed(i, value),
                             highlightthickness=0, bd=0)
            scale.pack(fill='x', pady=(1, 0))
            scale.bind('<ButtonRelease-1>', lambda _event, i=sid: self.send_slider(i))
            scale.bind('<KeyRelease>', lambda _event, i=sid: self.send_slider(i))
            self.sliders.append(scale)
        self.reset_button = ttk.Button(move_box, text='Reset simulation pose', command=self.reset_sim)
        self.reset_button.pack(fill='x', pady=(8, 0))

        speed_box = ttk.LabelFrame(controls, text='Real motor speed limit', padding=(10, 5))
        speed_box.pack(fill='x', pady=(0, 8))
        speed_heading = ttk.Frame(speed_box)
        speed_heading.pack(fill='x')
        ttk.Label(speed_heading, text='Degrees per second').pack(side='left')
        ttk.Label(speed_heading, textvariable=self.speed_label, width=7, anchor='e').pack(side='right')
        self.speed_scale = tk.Scale(speed_box, variable=self.speed, from_=1, to=100,
                                    orient='horizontal', resolution=1, showvalue=False,
                                    highlightthickness=0, bd=0,
                                    command=self.speed_changed)
        self.speed_scale.pack(fill='x')

        ttk.Label(controls, textvariable=self.status, wraplength=270,
                  foreground='#444444').pack(fill='x', pady=(5, 0))
        ttk.Label(controls, text='Simulation follows joint sliders instantly. In real mode, release a joint slider to move that motor at the selected speed (1–100°/s). Loose motors only; torque releases at the target.',
                  foreground='#777777', justify='left').pack(anchor='w', pady=(10, 0))

        self.canvas = tk.Canvas(body, background='#f4f5f6', highlightthickness=0)
        self.canvas.grid(row=0, column=1, sticky='nsew')
        self.canvas.bind('<Configure>', lambda _event: self.draw())

    def refresh_ports(self):
        ports = usb_ports()
        devices = [row['device'] for row in ports]
        self.port_box['values'] = devices
        if devices and self.port.get() not in devices:
            self.port.set(devices[0])
        if not devices:
            self.port.set('')

    def mode_changed(self):
        live = self.mode.get() == 'Real motors'
        if self.busy:
            self.status.set('Wait for the current motor move to finish before changing mode.')
            return
        self.close_motor()
        self.angles[:] = [0.0, 0.0]
        if live:
            self.real_zero.clear()
            self.real_angles.clear()
        self.updating_sliders = True
        for i, scale in enumerate(self.sliders):
            scale.configure(from_=-60, to=60) if live else scale.configure(
                from_=-150 if i == 0 else -100, to=150 if i == 0 else 100)
            self.set_slider(i, 0)
        self.updating_sliders = False
        self.status.set('REAL OUTPUT · move one selected ID; targets are relative to its current shaft position.' if live else
                        'Simulation ready · drag either joint slider.')
        self.speed_scale.configure(state='normal' if live else 'disabled')
        self.draw()

    def slider_changed(self, sid, value):
        if self.updating_sliders:
            return
        if self.mode.get() == 'Simulation':
            self.angles[sid-1] = float(value)
            self.angle_labels[sid-1].configure(text=f'{self.angles[sid-1]:+.0f}°')
            self.status.set(f'Simulated motor {sid}: {self.angles[sid-1]:+.0f}°')
            self.draw()

    def speed_changed(self, value):
        self.speed_label.set(f'{float(value):.0f}°/s')

    def set_slider(self, index, value):
        self.slider_vars[index].set(value)
        self.angle_labels[index].configure(text=f'{value:+.0f}°')

    def send_slider(self, sid):
        if self.mode.get() == 'Simulation' or self.updating_sliders or self.busy:
            return
        target = float(self.slider_vars[sid-1].get())
        key = (self.port.get(), sid)
        current = self.real_angles.get(key, 0.0)
        if abs(target-current) < 0.5:
            return
        port = self.port.get()
        if not port:
            self.refresh_ports()
            messagebox.showerror('No servo adapter', 'Connect the USB servo adapter and press ↻.')
            return
        self.busy = True
        self.set_controls_enabled(False)
        self.status.set(f'Moving motor {sid} to {target:+.0f}° …')
        threading.Thread(target=self.real_move, args=(port, sid, target, float(self.speed.get())), daemon=True).start()

    def set_controls_enabled(self, enabled):
        state = 'normal' if enabled else 'disabled'
        for widget in [*self.mode_buttons, self.port_box, self.scan_button, *self.sliders, self.reset_button]:
            widget.configure(state=state)
        self.speed_scale.configure(state='normal' if enabled and self.mode.get() == 'Real motors' else 'disabled')

    def real_move(self, port, sid, target, speed):
        key = (port, sid)
        position = None
        try:
            if self.motor is None or self.motor_key != key:
                if self.motor is not None:
                    self.motor.close()
                self.motor = SingleMotor(port, sid)
                self.motor_key = key
            if key not in self.real_zero:
                self.real_zero[key] = self.motor.position()
            position = self.real_angles.get(key, 0.0)
            while abs(target-position) > 0.25:
                increment = max(-60.0, min(60.0, target-position))
                self.motor.move(increment, speed)
                position += increment
                self.real_angles[key] = position
            raw = self.motor.position()
            zero = self.real_zero[key]
            ticks = (raw-zero+2048) % 4096 - 2048
            position = ticks * 360 / 4096
            self.real_angles[key] = position
            self.results.put((sid, position, None))
        except Exception as error:
            if self.motor is not None and self.motor_key == key:
                try:
                    raw = self.motor.position()
                    zero = self.real_zero.get(key, raw)
                    ticks = (raw-zero+2048) % 4096 - 2048
                    position = ticks * 360 / 4096
                    self.real_angles[key] = position
                except Exception:
                    position = None
            self.results.put((sid, position, str(error)))

    def close_motor(self):
        if self.motor is not None:
            self.motor.close()
            self.motor = None
            self.motor_key = None

    def close_window(self):
        if self.busy:
            self.close_requested = True
            self.status.set('Finishing this bounded move, then closing…')
            return
        try:
            self.close_motor()
        finally:
            self.root.destroy()

    def check_results(self):
        try:
            while True:
                sid, angle, error = self.results.get_nowait()
                self.busy = False
                self.set_controls_enabled(True)
                if error:
                    self.status.set(f'Motor {sid} stopped: {error}')
                    if angle is not None:
                        self.angles[sid-1] = angle
                        self.set_slider(sid-1, angle)
                        self.draw()
                else:
                    self.angles[sid - 1] = angle
                    self.set_slider(sid-1, angle)
                    self.status.set(f'Motor {sid} at {angle:+.1f}° · torque released.')
                    self.draw()
        except queue.Empty:
            pass
        if self.close_requested and not self.busy:
            self.close_window()
            return
        self.root.after(100, self.check_results)

    def reset_sim(self):
        if self.mode.get() != 'Simulation':
            self.status.set('Switch to Simulation to reset the drawing.')
            return
        self.angles[:] = [0.0, 0.0]
        self.updating_sliders = True
        for index in range(len(self.slider_vars)):
            self.set_slider(index, 0)
        self.updating_sliders = False
        self.status.set('Simulation reset to home.')
        self.draw()

    def draw(self):
        if not hasattr(self, 'canvas'):
            return
        c = self.canvas
        c.delete('all')
        w, h = max(c.winfo_width(), 300), max(c.winfo_height(), 300)
        c.create_text(18, 18, anchor='nw', text='LIVE SIMULATION', fill='#707780',
                      font=('TkDefaultFont', 9, 'bold'))
        q = [self.angles[0], self.angles[1], 0, 0, 0]
        points = fk(q)
        scale = min(w / 500, h / 470, .9)
        yaw = math.radians(self.angles[0])
        def screen(p):
            x, y, z = p
            return w*.52 + scale*(x - .45*y), h*.82 - scale*(z - .28*y)
        base = screen(points[0]); shoulder = screen(points[1]); elbow = screen(points[2]); wrist = screen(points[3]); tip = screen(points[5])
        c.create_line(25, h*.83, w-25, h*.83, fill='#c3c8ce', width=2)
        c.create_oval(base[0]-28, base[1]-8, base[0]+28, base[1]+8, fill='#d8dde2', outline='#919aa3')
        c.create_line(base[0], base[1], shoulder[0], shoulder[1], fill='#555f69', width=12, capstyle='round')
        c.create_line(shoulder[0], shoulder[1], elbow[0], elbow[1], fill='#e18a3b', width=14, capstyle='round')
        c.create_line(elbow[0], elbow[1], wrist[0], wrist[1], fill='#66798d', width=10, capstyle='round')
        c.create_line(wrist[0], wrist[1], tip[0], tip[1], fill='#9ba6b2', width=6, capstyle='round')
        for p, text in ((base, 'M1'), (shoulder, 'M2')):
            c.create_oval(p[0]-11, p[1]-11, p[0]+11, p[1]+11, fill='#263746', outline='white', width=2)
            c.create_text(p[0], p[1]-23, text=text, fill='#263746', font=('TkDefaultFont', 9, 'bold'))
        c.create_text(w-16, 20, anchor='ne', text=f'BASE  {self.angles[0]:+.0f}°\nSHOULDER  {self.angles[1]:+.0f}°',
                      fill='#263746', justify='right', font=('TkDefaultFont', 10))
        c.create_text(18, h-20, anchor='sw', text='Simplified pose · joints 3–5 held at zero', fill='#707780',
                      font=('TkDefaultFont', 9))


def main():
    root = tk.Tk()
    TwoMotorApp(root)
    root.mainloop()


if __name__ == '__main__':
    main()
