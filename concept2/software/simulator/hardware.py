"""Three Feetech STS motors, IDs 1..3 = yaw/shoulder/elbow.

Connect/inspect are read-only. Bench zero is relative to current shaft positions,
not a calibration of the assembled arm. No EEPROM or ID writes are performed.
"""
import time
import numpy as np
from arm_model import LIMITS, pose
from motor_control import MotorCalibration, Controller, motor_commands


MAX_SPEED_DEG = 20.


class HardwareError(RuntimeError):
    pass


def usb_ports():
    try:
        from serial.tools import list_ports
    except ImportError:
        return []
    return [dict(device=p.device, description=p.description) for p in list_ports.comports()
            if p.vid is not None or 'usb' in p.device.lower()]


class FeetechPositionBus:
    IDS = (1, 2, 3)

    def __init__(self, device, sdk=None):
        if sdk is None:
            try:
                import scservo_sdk as sdk
            except ImportError:
                raise HardwareError('Motor SDK missing. Launch with the ULNA .venv Python or install requirements-hardware.txt.') from None
        self.sdk, self.device = sdk, device
        self.port = sdk.PortHandler(device)
        self.packet = sdk.PacketHandler(0)
        self.armed = False
        self.torque_may_be_on = False
        self.phase = {}
        self.last_sent = None
        try:
            if not self.port.openPort() or not self.port.setBaudRate(1_000_000):
                raise HardwareError(f'Cannot open {device} at 1 Mbps.')
            # No writes here, including torque, operating mode or stored IDs.
            for sid in self.IDS:
                self.check(self.packet.ping(self.port, sid), f'ID {sid} ping')
                if self.read(sid, 33) != 0:
                    raise HardwareError(f'ID {sid} is not in position mode. Connection refused; mode was not changed.')
                self.phase[sid] = self.read(sid, 18)
            self.feedback = self.read_feedback()
        except Exception:
            self.port.closePort()
            raise

    def check(self, result, label):
        *values, status, error = result
        if status != self.sdk.COMM_SUCCESS or error:
            raise HardwareError(f'{label}: {self.packet.getTxRxResult(status) if status != self.sdk.COMM_SUCCESS else self.packet.getRxPacketError(error)}')
        return values[0] if values else None

    def read(self, sid, address, size=1):
        method = self.packet.read1ByteTxRx if size == 1 else self.packet.read2ByteTxRx
        for attempt in range(2):
            self.port.ser.reset_input_buffer()
            try:
                return self.check(method(self.port, sid, address), f'ID {sid} read {address}')
            except (HardwareError, IndexError):
                if attempt:
                    raise HardwareError(f'ID {sid} feedback failed at register {address}.') from None
                time.sleep(.005)

    def write(self, sid, address, value):
        time.sleep(.02)
        self.port.ser.reset_input_buffer()
        self.check(self.packet.write1ByteTxRx(self.port, sid, address, value), f'ID {sid} write {address}')

    def read_feedback(self):
        rows = []
        for sid in self.IDS:
            raw = self.read(sid, 56, 2)
            signed = -(raw & 0x7fff) if raw & 0x8000 else raw
            position = signed % 4096
            voltage, temperature = self.read(sid, 62), self.read(sid, 63)
            if temperature >= 60:
                raise HardwareError(f'ID {sid} reached {temperature}°C; stop and let it cool.')
            rows.append(dict(id=sid, position=position, voltage=voltage / 10,
                             temperature=temperature, torque=self.read(sid, 40)))
        self.feedback = rows
        return rows

    def validate_commands(self, commands):
        if len(commands) != len(self.IDS) or {sid for sid, _ in commands} != set(self.IDS):
            raise ValueError('Exactly IDs 1, 2 and 3 are required; no other motor IDs are addressed.')
        if any(type(p) is not int or not 0 <= p <= 4095 for _, p in commands):
            raise ValueError('Motor positions must be integer single-turn ticks.')

    def _sync(self, commands, torque=1):
        self.validate_commands(commands)
        group = self.sdk.GroupSyncWrite(self.port, self.packet, 40, 8)
        try:
            for sid, position in commands:
                # Firmware phase bit 2 selects steps/s; otherwise speed uses 50-step units.
                # Round the firmware ceiling up to its 50-tick/s speed resolution.
                # The shared trajectory planner limits commanded motion to 20°/s.
                speed = 250 if self.phase[sid] & 4 else 5
                payload = [torque, 10, position & 255, position >> 8, 0, 0, speed & 255, speed >> 8]
                if not group.addParam(sid, payload):
                    raise HardwareError(f'Cannot stage ID {sid} in the synchronized write.')
            # Match servo_sequence.py: let the half-duplex bus settle, then
            # send torque + acceleration + target + speed in one transaction.
            time.sleep(.02)
            self.port.ser.reset_input_buffer()
            result = group.txPacket()
            if result != self.sdk.COMM_SUCCESS:
                raise HardwareError(f'Synchronous command failed: {self.packet.getTxRxResult(result)}')
        finally:
            group.clearParam()

    def arm_at_current(self, motors):
        feedback = self.read_feedback()
        if any(row['torque'] for row in feedback):
            raise HardwareError('Motors already have torque enabled. Release them before taking a bench zero.')
        for sid in self.IDS:
            if self.read(sid, 33) != 0:
                raise HardwareError(f'ID {sid} left position mode.')
        q = feedback_pose(feedback, motors)
        # Stage the measured position BEFORE enabling torque: no stale target jump.
        self._sync([(r['id'], r['position']) for r in feedback], torque=0)
        try:
            self.torque_may_be_on = True
            self._sync([(r['id'], r['position']) for r in feedback], torque=1)
            for sid in self.IDS:
                if self.read(sid, 40) != 1:
                    raise HardwareError(f'ID {sid} did not accept torque enable.')
            self.armed = True
            self.last_sent = tuple((r['id'], r['position']) for r in feedback)
        except Exception:
            self.release()
            raise
        return q

    def write_positions(self, commands):
        self.validate_commands(commands)
        if not self.armed:
            raise HardwareError('Motor output is not enabled.')
        if tuple(commands) != self.last_sent:
            self._sync(commands)
            self.last_sent = tuple(commands)

    def hold(self):
        feedback = self.read_feedback()
        self._sync([(r['id'], r['position']) for r in feedback])
        self.last_sent = tuple((r['id'], r['position']) for r in feedback)
        return feedback

    def release(self):
        errors = []
        for sid in self.IDS:
            try:
                self.write(sid, 40, 0)
            except Exception as e:
                errors.append(str(e))
        self.armed = False
        if errors:
            raise HardwareError('Torque release not confirmed: ' + '; '.join(errors))
        self.torque_may_be_on = False

    def close(self):
        try:
            if self.armed or self.torque_may_be_on:
                self.release()
        finally:
            self.port.closePort()


def bench_calibration(feedback):
    if [r['id'] for r in feedback] != [1, 2, 3]:
        raise ValueError('Three ordered motor feedback values for IDs 1–3 are required.')
    if any(r['torque'] for r in feedback):
        raise HardwareError('Release motor torque before capturing a bench zero.')
    # +/-60° bench envelope, clipped to the actual single-turn encoder range.
    motors = [MotorCalibration(r['id'], zero=r['position'], minimum=max(0, r['position']-682),
                               maximum=min(4095, r['position']+682), verified=True) for r in feedback]
    motors.extend((MotorCalibration(4, enabled=False), MotorCalibration(5, enabled=False)))
    return motors


def feedback_pose(feedback, motors):
    q = np.zeros(5)
    for i, row in enumerate(feedback):
        m = motors[i]
        if row['id'] != m.servo_id or not m.minimum <= row['position'] <= m.maximum:
            raise HardwareError(f'ID {row["id"]} feedback exceeded the bench envelope.')
        q[i] = (row['position']-m.zero) * 360 / (m.direction*m.ticks_per_turn)
    return pose(q)


def calibration_limits(motors):
    limits = LIMITS.copy()
    for i, m in enumerate(motors):
        if not m.enabled:
            limits[i] = (0, 0)
            continue
        ends = sorted((t-m.zero)*360/(m.direction*m.ticks_per_turn) for t in (m.minimum, m.maximum))
        limits[i] = (max(limits[i, 0], ends[0]), min(limits[i, 1], ends[1]))
    return limits


class HardwareSession:
    def __init__(self, factory=FeetechPositionBus):
        self.factory, self.bus, self.motors = factory, None, None
        self.controller = None
        self.feedback = []
        self.measured = None
        self.fault = None
        self.last_feedback = 0.
        self.last_browser = time.monotonic()
        self.watchdog_stopped = False
        self.following_since = None

    @property
    def live(self):
        return self.controller is not None and self.bus is not None and self.bus.armed

    def connect(self, device):
        if self.bus:
            raise HardwareError('Disconnect the existing motor connection first.')
        self.bus = self.factory(device)
        self.feedback = self.bus.feedback
        self.fault = None
        return self.status()

    def enable_bench(self):
        if not self.bus or self.live:
            raise HardwareError('Connect read-only first; motor output must be disabled.')
        feedback = self.bus.read_feedback()
        motors = bench_calibration(feedback)
        initial = self.bus.arm_at_current(motors)
        self.motors = motors
        self.controller = Controller(self.bus, motors, initial)
        self.measured = initial.copy()
        self.feedback = self.bus.feedback
        self.last_feedback = self.last_browser = time.monotonic()
        self.watchdog_stopped = False
        self.fault = None
        return self.controller

    def stop(self):
        if self.live:
            self.controller.stop()
            self.feedback = self.bus.hold()
            self.measured = feedback_pose(self.feedback, self.motors)
            self.controller.q = self.measured.copy()
            self.following_since = None
        self.watchdog_stopped = True

    def tick(self, now):
        if not self.bus or self.fault:
            return
        try:
            if self.live and now-self.last_browser > 1.5 and not self.watchdog_stopped:
                self.stop()
            if now-self.last_feedback >= .1:
                self.feedback = self.bus.read_feedback()
                self.last_feedback = now
                if self.motors:
                    self.measured = feedback_pose(self.feedback, self.motors)
                if self.live:
                    error = float(np.max(np.abs(self.controller.q-self.measured)))
                    if error > 12:
                        self.following_since = self.following_since or now
                        if now-self.following_since > .5:
                            raise HardwareError('Motor tracking error exceeded 12 degrees; output stopped.')
                    else:
                        self.following_since = None
            if self.live:
                self.controller.tick(now)
        except Exception as e:
            self.fail(str(e))

    def fail(self, reason):
        if self.controller:
            self.controller.stop()
        self.fault = reason
        try:
            if self.bus and self.bus.armed:
                self.bus.release()
        except Exception as e:
            self.fault += '; ' + str(e)

    def disconnect(self, release=False):
        bus, self.bus = self.bus, None
        self.controller = None
        self.motors = None
        self.measured = None
        self.feedback = []
        if bus:
            try:
                if release:
                    bus.release()
            finally:
                bus.close()

    def status(self):
        return dict(connected=self.bus is not None, live=self.live, mode='bench' if self.motors else 'monitor',
                    port=self.bus.device if self.bus else None, ids=list(FeetechPositionBus.IDS), feedback=self.feedback,
                    max_speed_deg=MAX_SPEED_DEG,
                    fault=self.fault, watchdog_stopped=self.watchdog_stopped,
                    limits=calibration_limits(self.motors).tolist() if self.motors else None)
