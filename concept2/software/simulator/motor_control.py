"""Shared motion planning and calibrated motor commands; no serial port access.

Transports implement write_positions(commands). SimulationBus records commands;
Feetech hardware support is in hardware.py. Active motors require verified calibration. Position
commands are nominal setpoints, never evidence of actual motor movement.
"""
from dataclasses import dataclass, asdict
from pathlib import Path
import csv
import json
import math
from typing import Protocol
import numpy as np
from arm_model import pose


@dataclass(frozen=True)
class MotorCalibration:
    servo_id: int
    zero: int = 2048
    direction: int = 1
    ticks_per_turn: int = 4096
    minimum: int = 0
    maximum: int = 4095
    verified: bool = False
    enabled: bool = True

    def __post_init__(self):
        for value in (self.servo_id, self.zero, self.direction, self.ticks_per_turn, self.minimum, self.maximum):
            if type(value) is not int:
                raise ValueError('Motor IDs, tick fields and direction must be integers.')
        if not 1 <= self.servo_id <= 253 or self.direction not in (-1, 1) or self.ticks_per_turn <= 0:
            raise ValueError('Invalid servo ID, direction or resolution.')
        if not 0 <= self.minimum <= self.zero <= self.maximum <= 4095 or type(self.verified) is not bool or type(self.enabled) is not bool:
            raise ValueError('Invalid single-turn calibration range or verification flag.')


def load_calibration(path):
    data = json.loads(Path(path).read_text())
    motors = [MotorCalibration(**row) for row in data['motors']]
    validate_calibration(motors)
    return motors


def validate_calibration(motors):
    if len(motors) != 5 or len({m.servo_id for m in motors}) != 5:
        raise ValueError('Exactly five distinct motor IDs are required, ordered J1..J5.')


def motor_commands(q, motors):
    q = pose(q)
    validate_calibration(motors)
    out = []
    for angle, m in zip(q, motors):
        if not m.enabled:
            if abs(angle) > 1e-8:
                raise ValueError(f'ID {m.servo_id} is absent; its joint must stay at zero.')
            continue
        ticks = round(m.zero + m.direction * angle * m.ticks_per_turn / 360)
        if not m.minimum <= ticks <= m.maximum:
            raise ValueError(f'ID {m.servo_id}: {ticks} exceeds calibrated tick range; command rejected.')
        out.append((m.servo_id, ticks))
    return out


class PositionBus(Protocol):
    def write_positions(self, commands: list[tuple[int, int]]) -> None: ...


class SimulationBus:
    def __init__(self):
        self.last_commands = []

    def write_positions(self, commands):
        self.last_commands = list(commands)


@dataclass
class Motion:
    start: np.ndarray
    goal: np.ndarray
    duration: float

    def sample(self, elapsed):
        if not math.isfinite(elapsed):
            raise ValueError('Time must be finite.')
        u = np.clip(elapsed / self.duration, 0, 1)
        s = 10 * u**3 - 15 * u**4 + 6 * u**5
        return self.start + (self.goal - self.start) * s


def plan(start, goal, speed=30., acceleration=60.):
    """Synchronized quintic, zero endpoint velocity/acceleration, deg/s and deg/s²."""
    start, goal = pose(start), pose(goal)
    if not np.isfinite([speed, acceleration]).all() or min(speed, acceleration) <= 0:
        raise ValueError('Speed and acceleration must be positive and finite.')
    distance = float(np.max(np.abs(goal - start)))
    duration = max(0.1, 1.875 * distance / speed, math.sqrt((10 / math.sqrt(3)) * distance / acceleration))
    return Motion(start.copy(), goal.copy(), duration)


class Controller:
    def __init__(self, bus, motors, initial=None):
        validate_calibration(motors)
        if not isinstance(bus, SimulationBus) and not all(m.verified for m in motors if m.enabled):
            raise ValueError('Real motor transport requires measured, verified calibration for every joint.')
        self.bus, self.motors = bus, motors
        self.q = pose(np.zeros(5) if initial is None else initial)
        self.motion = None
        self.pending = None
        self.started = 0.
        motor_commands(self.q, motors)

    def move(self, goal, now, speed=30., acceleration=60.):
        # Validate before changing the active plan or emitting any command.
        if not math.isfinite(now):
            raise ValueError('Time must be finite.')
        # Finish the active profile at rest before starting the newest target.
        # Replacing a running profile with a zero-velocity curve causes a jump
        # in velocity; queue instead so the acceleration bound remains useful.
        start = self.q if self.motion is None else self.motion.goal
        motion = plan(start, goal, speed, acceleration)
        motor_commands(motion.goal, self.motors)
        if self.motion is None:
            self.motion, self.started = motion, now
        else:
            self.pending = motion
        return motion

    def tick(self, now):
        if not math.isfinite(now):
            raise ValueError('Time must be finite.')
        if self.motion is not None and now >= self.started + self.motion.duration and self.pending is not None:
            self.started += self.motion.duration
            self.motion, self.pending = self.pending, None
        next_q = self.q if self.motion is None else self.motion.sample(now - self.started)
        commands = motor_commands(next_q, self.motors)
        self.bus.write_positions(commands)
        self.q = next_q.copy()
        if self.motion is not None and now - self.started >= self.motion.duration:
            self.motion = None
        return self.q.copy()

    def stop(self):
        """Hold the last simulated setpoint. Not a physical emergency stop."""
        self.motion = None
        self.pending = None


def export_motion(path, motion, motors, hz=50):
    if not math.isfinite(hz) or hz <= 0:
        raise ValueError('Sample rate must be positive and finite.')
    times = np.linspace(0, motion.duration, math.ceil(motion.duration * hz) + 1)
    rows = []
    for t in times:
        q = motion.sample(t)
        commands = motor_commands(q, motors)
        rows.append([float(t), *q.tolist(), *(value for _, value in commands)])
    with Path(path).open('w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['time_s', *[f'J{i}_deg' for i in range(1, 6)], *[f'ID{m.servo_id}_ticks' for m in motors if m.enabled]])
        writer.writerows(rows)
    return len(rows)


if __name__ == '__main__':
    print(json.dumps({'motors': [asdict(MotorCalibration(i)) for i in range(1, 6)]}, indent=2))
