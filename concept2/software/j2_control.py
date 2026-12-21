"""ULNA shoulder and elbow jog panel for the shared STS3215 bus."""
import math
import time
import tkinter as tk
from concurrent.futures import ThreadPoolExecutor
from threading import Event
from tkinter import messagebox, ttk

from move_motor import SingleMotor

STEPS = (1, 10, 20, 50)
TICKS_PER_DEGREE = 4096 / 360
SPEEDS = (10, 20, 50, 60, 75, 100, 125, 150, 200, 250)
RANGE = 60
ARRIVAL_TOLERANCE = 4
JOINTS = {2: 'J2 Shoulder', 3: 'J3 Elbow'}


class RangeError(ValueError):
    pass


class JointMotor(SingleMotor):
    def __init__(self, port, sid, sdk=None, *, shared=None):
        if shared is None:
            super().__init__(port, sid, sdk=sdk)
        else:
            self.sdk, self.port, self.packet = shared.sdk, shared.port, shared.packet
            self.sid = sid
            self.saved = self.saved_mode_lock = None
            self.touched = False
            # The paced, retryable position-mode read also verifies the ID.
            if self.read(33) != 0:
                raise RuntimeError(f'J{sid} must be in position mode.')
            self.phase = self.read(18)
        try:
            self.zero = self.position()
            low, high = self.read(9, 2), self.read(11, 2)
            if not 0 <= low <= self.zero <= high <= 4095:
                raise RuntimeError(f'J{self.sid} encoder is outside its configured single-turn limits.')
            limit = round(RANGE * TICKS_PER_DEGREE)
            self.encoder_low, self.encoder_high = low, high
            self.low, self.high = max(low, self.zero - limit), min(high, self.zero + limit)
        except BaseException:
            if shared is None:
                self.close()
            raise

    def jog(self, degrees, up_direction, speed=SPEEDS[0]):
        if abs(degrees) not in STEPS or up_direction not in (-1, 1):
            raise ValueError('Choose a supported step and direction.')
        if speed not in SPEEDS:
            raise ValueError('Choose a supported jog speed.')
        actual = self.position()
        target = actual + round(degrees * up_direction * TICKS_PER_DEGREE)
        self.check_target(actual, target)
        final = self.move_to(actual, target, speed)
        return self.relative_angle(final, up_direction)

    def relative_angle(self, ticks, direction):
        return (ticks - self.zero) / TICKS_PER_DEGREE * direction

    def check_target(self, actual, target):
        if not self.low <= actual <= self.high:
            raise RangeError(f'J{self.sid} is outside this session’s range. Reconnect at a suitable starting pose.')
        if not self.low <= target <= self.high:
            raise RangeError(f'J{self.sid} target exceeds its current travel range.')

    def clamp_target(self, ticks):
        return max(self.low, min(self.high, ticks))

    def accepts_feedback(self, ticks, goal):
        # Match the existing arrival tolerance at a software endpoint. Servo
        # limits still apply to feedback and all commands stay inside the range.
        return self.encoder_low <= ticks <= self.encoder_high and (
            self.low <= ticks <= self.high or abs(ticks - goal) <= ARRIVAL_TOLERANCE
        )

    def wave(self, a, b, direction, speed, stop):
        if not all(math.isfinite(angle) and abs(angle) <= RANGE for angle in (a, b)):
            raise RangeError('Enter two positions between −60° and +60°.')
        if abs(a - b) < 1:
            raise RangeError('Set the two positions at least 1° apart.')
        if speed not in SPEEDS or direction not in (-1, 1):
            raise ValueError('Choose a supported speed and direction.')
        actual = self.position()
        targets = tuple(self.zero + round(angle * direction * TICKS_PER_DEGREE) for angle in (a, b))
        for target in targets:
            self.check_target(actual, target)
        index = 0
        while not stop.is_set():
            actual = self.move_to(actual, targets[index], speed, stop)
            index = 1 - index
        return self.relative_angle(actual, direction)

    def move_to(self, actual, target, speed, stop=None):
        if stop is not None and stop.is_set():
            return actual
        if not self.touched:
            self.saved = (self.read(41), self.read(46, 2))
            self.touched = True
            self.packet_target(actual, 1, speed)
        self.packet_target(target, 1, speed)
        deadline = time.monotonic() + abs(target - actual) / TICKS_PER_DEGREE / speed + 4
        while True:
            actual = self.position()
            if stop is not None and stop.is_set():
                if not self.low <= actual <= self.high:
                    raise RuntimeError(f'J{self.sid} left its configured travel range.')
                self.packet_target(actual, 1, speed)
                return actual
            if abs(actual - target) <= ARRIVAL_TOLERANCE:
                return actual
            if time.monotonic() >= deadline:
                raise RuntimeError(f'J{self.sid} did not reach the target.')
            if stop is None:
                time.sleep(.05)


class JointSession:
    def __init__(self, port, sdk=None):
        shoulder = JointMotor(port, 2, sdk=sdk)
        self.motors = {2: shoulder}
        self.elbow_error = None
        try:
            self.motors[3] = JointMotor(port, 3, shared=shoulder)
        except (RuntimeError, OSError) as exc:
            self.elbow_error = str(exc)

    def send_pair(self, targets, speeds):
        shoulder = self.motors[2]
        sdk = shoulder.sdk
        group = sdk.GroupSyncWrite(shoulder.port, shoulder.packet, 40, 8)
        for (sid, motor), target, speed in zip(self.motors.items(), targets, speeds, strict=True):
            if not group.addParam(sid, motor.target_data(target, 1, speed)):
                raise RuntimeError(f'Could not stage the J{sid} Snake target.')
        shoulder.pace()
        result = group.txPacket()
        if result != sdk.COMM_SUCCESS:
            raise RuntimeError(f'Snake bus write failed: {shoulder.packet.getTxRxResult(result)}')

    def snake(self, endpoints, directions, speed, stop):
        if tuple(self.motors) != (2, 3):
            raise RangeError('Connect J2 and J3 to start Snake.')
        motors = tuple(self.motors.values())
        actual = tuple(m.position() for m in motors)
        targets = []
        for motor, ticks, (a, b), direction in zip(motors, actual, endpoints, directions, strict=True):
            if not all(math.isfinite(angle) and abs(angle) <= RANGE for angle in (a, b)) or abs(a-b) < 1:
                raise RangeError(f'J{motor.sid} endpoints must be within ±60° and at least 1° apart.')
            pair = tuple(motor.zero + round(angle * direction * TICKS_PER_DEGREE) for angle in (a, b))
            for target in pair:
                motor.check_target(ticks, target)
            targets.append(pair)
        if not stop.is_set() and any(not m.touched for m in motors):
            for motor in motors:
                if not motor.touched:
                    motor.saved = (motor.read(41), motor.read(46, 2))
                    motor.touched = True
            self.send_pair(actual, (speed, speed))

        index = 0
        while not stop.is_set():
            goal = tuple(pair[index] for pair in targets)
            distances = tuple(abs(a-b) for a, b in zip(actual, goal))
            longest = max(distances)
            speeds = tuple(max(1, speed * distance / max(1, longest)) for distance in distances)
            self.send_pair(goal, speeds)
            deadline = time.monotonic() + longest / TICKS_PER_DEGREE / speed + 4
            while True:
                actual = tuple(m.position() for m in motors)
                exceeded = next(
                    ((m, ticks, target, direction)
                     for m, ticks, target, direction in zip(motors, actual, goal, directions)
                     if not m.accepts_feedback(ticks, target)),
                    None,
                )
                if exceeded:
                    motor, ticks, target, direction = exceeded
                    holds = tuple(m.clamp_target(value) for m, value in zip(motors, actual))
                    self.send_pair(holds, (SPEEDS[0], SPEEDS[0]))
                    angle = motor.relative_angle(ticks, direction)
                    end = motor.relative_angle(target, direction)
                    low, high = sorted(motor.relative_angle(bound, direction) for bound in (motor.low, motor.high))
                    raise RangeError(
                        f'Snake stopped. J{motor.sid} read {angle:+.1f}° heading to {end:+.1f}° '
                        f'(range {low:+.1f}° to {high:+.1f}°). Both joints were sent an in-range hold target.'
                    )
                if stop.is_set():
                    holds = tuple(m.clamp_target(value) for m, value in zip(motors, actual))
                    self.send_pair(holds, (speed, speed))
                    break
                if all(abs(a-b) <= ARRIVAL_TOLERANCE for a, b in zip(actual, goal)):
                    break
                if time.monotonic() >= deadline:
                    raise RuntimeError('J2 and J3 did not reach their Snake targets.')
            index = 1 - index
        return {m.sid: m.relative_angle(ticks, direction)
                for m, ticks, direction in zip(motors, actual, directions)}

    def close(self):
        try:
            if 3 in self.motors:
                self.motors[3].restore()
        finally:
            self.motors[2].close()


class JogPanel:
    def __init__(self, root):
        self.root = root
        self.session = None
        self.joint = tk.StringVar(value=JOINTS[2])
        self.angles = {}
        self.directions = {sid: False for sid in JOINTS}
        self.job = None
        self.wave_stop = None
        self.closed = False
        self.executor = ThreadPoolExecutor(max_workers=1)
        self.port = tk.StringVar()
        self.step = tk.IntVar(value=1)
        self.speed = tk.StringVar(value=str(SPEEDS[0]))
        self.reverse = tk.BooleanVar()
        self.position = tk.StringVar(value='—')
        self.status = tk.StringVar(value='Set the shoulder and elbow at their starting poses, then connect the USB adapter.')
        root.title('ULNA · Shoulder and Elbow')
        root.resizable(False, False)
        root.protocol('WM_DELETE_WINDOW', self.close)
        frame = ttk.Frame(root, padding=22)
        frame.pack(fill='both', expand=True)
        ttk.Label(frame, text='Shoulder and Elbow', font=('TkDefaultFont', 22, 'bold')).pack(anchor='w')
        ttk.Label(frame, text='Up to ±60° from each joint’s connection pose').pack(anchor='w', pady=(3, 15))
        connection = ttk.Frame(frame)
        connection.pack(fill='x')
        self.ports = ttk.Combobox(connection, textvariable=self.port, width=35)
        self.ports.pack(side='left', fill='x', expand=True)
        self.scan = ttk.Button(connection, text='Refresh', command=self.refresh_ports)
        self.scan.pack(side='left', padx=4)
        self.connect_button = ttk.Button(connection, text='Connect', command=self.connect)
        self.connect_button.pack(side='left')
        joint_row = ttk.Frame(frame)
        joint_row.pack(fill='x', pady=(12, 0))
        ttk.Label(joint_row, text='Joint').pack(side='left', padx=(0, 8))
        self.joint_box = ttk.Combobox(joint_row, textvariable=self.joint, width=16, state='disabled')
        self.joint_box.pack(side='left')
        self.joint_box.bind('<<ComboboxSelected>>', self.select_joint)
        ttk.Label(frame, textvariable=self.position, font=('TkDefaultFont', 32, 'bold')).pack(pady=(16, 0))
        ttk.Label(frame, text='Relative angle').pack()
        steps = ttk.Frame(frame)
        steps.pack(pady=12)
        for value in STEPS:
            ttk.Radiobutton(steps, text=f'{value}°', value=value, variable=self.step).pack(side='left', padx=5)
        speeds = ttk.Frame(frame)
        speeds.pack(pady=(0, 12))
        ttk.Label(speeds, text='Speed (°/s)').pack(side='left', padx=(0, 8))
        self.speed_box = ttk.Combobox(speeds, textvariable=self.speed, values=SPEEDS, width=5, state='readonly')
        self.speed_box.pack(side='left')
        jog = ttk.Frame(frame)
        jog.pack(fill='x')
        self.up = ttk.Button(jog, text='Up ↑', command=lambda: self.move(1))
        self.down = ttk.Button(jog, text='Down ↓', command=lambda: self.move(-1))
        self.up.pack(side='left', fill='x', expand=True, padx=(0, 4))
        self.down.pack(side='left', fill='x', expand=True)
        self.reverse_box = ttk.Checkbutton(frame, text='Reverse Up and Down', variable=self.reverse, command=self.flip_display)
        self.reverse_box.pack(anchor='w', pady=8)
        wave = ttk.LabelFrame(frame, text='Wave', padding=10)
        wave.pack(fill='x', pady=(2, 10))
        endpoints = ttk.Frame(wave)
        endpoints.pack(fill='x', pady=(0, 8))
        self.wave_positions = []
        self.wave_entries = []
        for label, initial in (('Position A (°)', '-10'), ('Position B (°)', '10')):
            value = tk.StringVar(value=initial)
            self.wave_positions.append(value)
            ttk.Label(endpoints, text=label).pack(side='left', padx=(0, 5))
            entry = ttk.Entry(endpoints, textvariable=value, width=7)
            entry.pack(side='left', padx=(0, 12))
            self.wave_entries.append(entry)
        self.wave_start = ttk.Button(wave, text='Start Wave', command=self.start_wave)
        self.wave_start.pack(side='left')
        snake = ttk.LabelFrame(frame, text='Snake · J2 and J3', padding=10)
        snake.pack(fill='x', pady=(2, 10))
        self.snake_positions = []
        self.snake_entries = []
        for label, defaults in (('J2', (-10, 10)), ('J3', (10, -10))):
            row = ttk.Frame(snake)
            row.pack(fill='x', pady=(0, 5))
            ttk.Label(row, text=label, width=4).pack(side='left')
            pair = tuple(tk.StringVar(value=str(value)) for value in defaults)
            self.snake_positions.append(pair)
            for name, value in zip(('A (°)', 'B (°)'), pair):
                ttk.Label(row, text=name).pack(side='left', padx=(4, 5))
                entry = ttk.Entry(row, textvariable=value, width=6)
                entry.pack(side='left', padx=(0, 10))
                self.snake_entries.append(entry)
        self.snake_start = ttk.Button(snake, text='Start Snake', command=self.start_snake)
        self.snake_start.pack(side='left')
        self.wave_end = ttk.Button(frame, text='Stop Wave / Snake', command=self.stop_wave)
        self.wave_end.pack(anchor='w', pady=(0, 7))
        ttk.Label(frame, textvariable=self.status, wraplength=460).pack(anchor='w')
        self.refresh_ports()
        self.update_controls()

    def refresh_ports(self):
        from serial.tools.list_ports import comports

        devices = [p.device for p in comports() if p.vid is not None or 'usb' in p.device.lower()]
        self.ports['values'] = devices
        if len(devices) == 1 and not self.port.get():
            self.port.set(devices[0])

    @property
    def selected_id(self):
        return 3 if self.joint.get() == JOINTS[3] else 2

    @property
    def motor(self):
        return self.session.motors[self.selected_id] if self.session else None

    def select_joint(self, _event=None):
        sid = self.selected_id
        self.reverse.set(self.directions[sid])
        self.position.set(f'{self.angles[sid]:+.1f}°')
        self.status.set(f'{JOINTS[sid]} selected.')

    def update_controls(self):
        busy = self.job is not None
        linked = self.session is not None
        self.joint_box.configure(state='readonly' if linked and not busy else 'disabled')
        for widget in (self.ports, self.scan):
            widget.configure(state='disabled' if busy or linked else 'normal')
        for widget in (self.up, self.down, self.wave_start):
            widget.configure(state='normal' if linked and not busy else 'disabled')
        for widget in self.wave_entries + self.snake_entries:
            widget.configure(state='disabled' if busy else 'normal')
        self.snake_start.configure(
            state='normal' if linked and 3 in self.session.motors and not busy else 'disabled'
        )
        self.wave_end.configure(state='normal' if self.wave_stop and not self.wave_stop.is_set() else 'disabled')
        self.reverse_box.configure(state='normal' if linked and not busy else 'disabled')
        self.speed_box.configure(state='disabled' if busy else 'readonly')
        self.connect_button.configure(text='Disconnect' if linked else 'Connect', state='disabled' if busy else 'normal')

    def run_job(self, work, done, failed):
        self.job = self.executor.submit(work)
        self.update_controls()

        def poll():
            if not self.job.done():
                self.root.after(40, poll)
                return
            job, self.job = self.job, None
            try:
                result = job.result()
            except Exception as exc:
                failed(exc)
            else:
                done(result)
            if not self.closed:
                self.update_controls()

        self.root.after(40, poll)

    def connect(self):
        if self.motor is not None:
            self.disconnect()
            return
        port = self.port.get().strip()
        if not port:
            self.status.set('Select or enter the USB adapter port.')
            return

        def connected(session):
            self.session = session
            self.angles = dict.fromkeys(session.motors, 0.0)
            self.joint_box['values'] = [JOINTS[sid] for sid in session.motors]
            self.joint.set(JOINTS[2])
            self.select_joint()
            if session.elbow_error:
                self.status.set(f'J2 connected. J3 unavailable: {session.elbow_error}')
            else:
                self.status.set('J2 and J3 connected. Select a joint and use a 1° step to check its direction.')

        self.status.set('Connecting to J2 and J3…')
        self.run_job(lambda: JointSession(port), connected, lambda exc: self.status.set(str(exc)))

    def flip_display(self):
        if self.motor:
            sid = self.selected_id
            self.directions[sid] = self.reverse.get()
            self.angles[sid] = -self.angles[sid]
            self.select_joint()

    def move(self, sign):
        motor = self.motor
        amount = self.step.get() * sign
        direction = -1 if self.reverse.get() else 1
        speed = int(self.speed.get())

        self.status.set(f'Moving J{motor.sid} {abs(amount)}° {"up" if amount > 0 else "down"} at {speed}°/s…')
        self.run_motion(lambda: motor.jog(amount, direction, speed))

    def start_wave(self):
        try:
            a, b = (float(value.get()) for value in self.wave_positions)
        except ValueError:
            self.status.set('Enter a number for each Wave position.')
            return
        motor = self.motor
        speed = int(self.speed.get())
        direction = -1 if self.reverse.get() else 1
        stop = self.wave_stop = Event()
        self.status.set(f'J{motor.sid} waving between {a:g}° and {b:g}° at {speed}°/s…')
        self.run_motion(lambda: motor.wave(a, b, direction, speed, stop))

    def start_snake(self):
        try:
            endpoints = [tuple(float(value.get()) for value in pair) for pair in self.snake_positions]
        except ValueError:
            self.status.set('Enter a number for each Snake endpoint.')
            return
        session = self.session
        directions = tuple(-1 if self.directions[sid] else 1 for sid in (2, 3))
        speed = int(self.speed.get())
        stop = self.wave_stop = Event()
        self.status.set(f'Snake running at up to {speed}°/s.')
        self.run_motion(lambda: session.snake(endpoints, directions, speed, stop), coordinated=True)

    def stop_wave(self):
        self.wave_stop.set()
        self.status.set('Stopping motion…')
        self.update_controls()

    def run_motion(self, work, coordinated=False):
        motor = self.motor
        session = self.session
        previous_position = self.position.get()

        def run():
            try:
                return work()
            except RangeError:
                raise
            except Exception:
                session.close()
                raise

        def done(angle):
            self.wave_stop = None
            self.angles.update(angle if coordinated else {motor.sid: angle})
            self.position.set(f'{self.angles[motor.sid]:+.1f}°')
            joint_label = 'J2 and J3 are' if coordinated else f'J{motor.sid} is'
            self.status.set(f'{joint_label} holding position. Support the arm before disconnecting.')

        def failed(exc):
            self.wave_stop = None
            if isinstance(exc, RangeError):
                self.position.set(previous_position)
            else:
                self.session = None
                self.position.set('—')
            self.status.set(str(exc))

        self.run_job(run, done, failed)

    def disconnect(self, exiting=False):
        session = self.session
        if any(motor.touched for motor in session.motors.values()) and not messagebox.askokcancel(
            'Release servo torque', 'Support the arm before releasing shoulder and elbow torque.'
        ):
            return

        def done(_):
            self.session = None
            self.position.set('—')
            self.status.set('Disconnected.')
            if exiting:
                self.exit_app()

        def failed(exc):
            self.session = None
            self.position.set('—')
            self.status.set(str(exc))

        self.run_job(session.close, done, failed)

    def close(self):
        if self.wave_stop is not None:
            self.stop_wave()
        elif self.job is not None:
            self.status.set('Wait for the current operation to finish before closing.')
        elif self.motor:
            self.disconnect(exiting=True)
        else:
            self.exit_app()

    def exit_app(self):
        self.closed = True
        self.executor.shutdown(wait=False)
        self.root.destroy()


if __name__ == '__main__':
    window = tk.Tk()
    JogPanel(window)
    window.mainloop()
