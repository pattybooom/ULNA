"""Bench test: IDs 1,2,3,4 turn in order, then reverse together.

Uses encoder feedback, temporary wheel mode, and a sync-write return command.
Keep motors detached from the arm. Return angles are approximate due to coast.
"""
import argparse
import time

from ulna_servo_test import FeetechBus

IDS = (1, 2, 3, 4)


class Sequence:
    def __init__(self, bus):
        self.bus = bus
        self.saved = {}

    def pace(self):
        time.sleep(0.02)
        self.bus.port.ser.reset_input_buffer()

    def checked(self, sid, result):
        *values, status, error = result
        if not self.bus.ok(status, error, sid, 'sequence'):
            raise RuntimeError(f'Servo {sid}: communication failed.')
        return values[0] if values else None

    def read(self, sid, address, size=1):
        method = self.bus.pk.read1ByteTxRx if size == 1 else self.bus.pk.read2ByteTxRx
        for _ in range(3):
            self.pace()
            try:
                result = method(self.bus.port, sid, address)
            except IndexError:
                continue
            if result[-2] == self.bus.sdk.COMM_SUCCESS:
                return self.checked(sid, result)
        raise RuntimeError(f'Servo {sid}: no usable feedback.')

    def write(self, sid, address, value, size=1):
        self.pace()
        method = self.bus.pk.write1ByteTxRx if size == 1 else self.bus.pk.write2ByteTxRx
        self.checked(sid, method(self.bus.port, sid, address, value))

    def position(self, sid):
        raw = self.read(sid, 56, 2)
        return (-(raw & 32767) if raw & 32768 else raw) % 4096

    def prepare(self):
        # Read every servo before changing any mode; missing IDs abort here.
        for sid in IDS:
            mode = self.read(sid, 33)
            if mode != 0:
                raise RuntimeError(f'Servo {sid} must be in normal position mode.')
            self.saved[sid] = dict(mode=mode, acc=self.read(sid, 41),
                                   speed=self.read(sid, 46, 2), lock=self.read(sid, 55),
                                   phase=self.read(sid, 18))
        for sid in IDS:
            self.write(sid, 40, 0)
            self.write(sid, 55, 1)
            self.write(sid, 33, 1)
            if self.read(sid, 33) != 1:
                raise RuntimeError(f'Servo {sid}: wheel mode was not accepted.')

    def start(self, ids, direction, steps_per_second):
        # One packet covers torque, acceleration, position/time zeros and speed.
        group = self.bus.sdk.GroupSyncWrite(self.bus.port, self.bus.pk, 40, 8)
        for sid in ids:
            speed = (steps_per_second if self.saved[sid]['phase'] & 4
                     else max(1, round(steps_per_second / 50)))
            if direction < 0:
                speed |= 32768
            if not group.addParam(sid, [1, 100, 0, 0, 0, 0, speed & 255, speed >> 8]):
                raise RuntimeError('Could not build simultaneous command.')
        self.pace()
        result = group.txPacket()
        if result != self.bus.sdk.COMM_SUCCESS:
            raise RuntimeError(self.bus.pk.getTxRxResult(result))

    def turn(self, ids, direction, speed, targets):
        previous = {sid: self.position(sid) for sid in ids}
        travel = {sid: 0 for sid in ids}
        active = set(ids)
        started = time.monotonic()
        self.start(ids, direction, speed)
        while active:
            for sid in ids:
                if sid not in active:
                    continue
                current = self.position(sid)
                travel[sid] += (current - previous[sid] + 2048) % 4096 - 2048
                previous[sid] = current
                elapsed = time.monotonic() - started
                if abs(travel[sid]) >= targets[sid]:
                    self.write(sid, 40, 0)
                    active.remove(sid)
                    print(f'  Servo {sid}: {abs(travel[sid]) * 360 / 4096:.1f} degrees', flush=True)
                elif elapsed > 2 and abs(travel[sid]) < 10:
                    raise RuntimeError(f'Servo {sid} did not start moving.')
                elif elapsed > max(10, max(targets.values()) / speed * 3 + 5):
                    raise RuntimeError(f'Servo {sid}: rotation timed out.')
        return travel

    def restore(self):
        failed = False
        # Stop every discovered motor first, before attempting mode restoration.
        for sid in self.saved:
            try:
                self.write(sid, 40, 0)
            except Exception as error:
                failed = True
                print(f'STOP FAILED for servo {sid}: {error}. Switch off servo power!', flush=True)
        for sid, saved in self.saved.items():
            for address, value, size in [(33, saved['mode'], 1), (41, saved['acc'], 1),
                                         (46, saved['speed'], 2), (55, saved['lock'], 1)]:
                try:
                    self.write(sid, address, value, size)
                except Exception as error:
                    failed = True
                    print(f'Servo {sid} restore failed: {error}', flush=True)
        return not failed


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', required=True)
    parser.add_argument('--degrees', type=float, default=360,
                        help='angle per servo, default 360; maximum 360')
    args = parser.parse_args()
    if not 1 <= args.degrees <= 360:
        parser.error('--degrees must be between 1 and 360')
    bus = FeetechBus(args.port)
    sequence = Sequence(bus)
    restored = False
    try:
        sequence.prepare()
        targets = {}
        for sid in IDS:
            print(f'Moving servo {sid}...', flush=True)
            moved = sequence.turn((sid,), 1, 1500, {sid: round(args.degrees * 4096 / 360)})
            targets[sid] = abs(moved[sid])
            time.sleep(0.5)
        print('Returning all four together...', flush=True)
        sequence.turn(IDS, -1, 300, targets)
    finally:
        try:
            restored = sequence.restore()
        finally:
            bus.port.closePort()
    if not restored:
        raise RuntimeError('Cleanup was incomplete; see messages above.')
    print('Done. Normal position mode restored; torque off.', flush=True)


if __name__ == '__main__':
    main()
