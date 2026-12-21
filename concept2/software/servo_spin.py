"""Bench-only STS servo test: one fast turn, then one slow reverse turn."""
import argparse
import time

from ulna_servo_test import FeetechBus


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', required=True)
    parser.add_argument('--id', type=int, default=1)
    args = parser.parse_args()
    bus = FeetechBus(args.port)
    sid = args.id

    def check(result):
        *values, status, error = result
        if not bus.ok(status, error, sid, 'spin'):
            raise RuntimeError('Communication failed; switch off servo power if still moving.')
        return values[0] if values else None

    def read(address, size=1):
        method = bus.pk.read1ByteTxRx if size == 1 else bus.pk.read2ByteTxRx
        for attempt in range(3):
            time.sleep(0.02)
            bus.port.ser.reset_input_buffer()
            try:
                result = method(bus.port, sid, address)
            except IndexError:
                if attempt == 2:
                    raise RuntimeError('Incomplete feedback reply.') from None
                continue
            if result[-2] == bus.sdk.COMM_SUCCESS:
                return check(result)
            time.sleep(0.02)
        return check(result)

    def write(address, value, size=1):
        time.sleep(0.02)
        bus.port.ser.reset_input_buffer()
        method = bus.pk.write1ByteTxRx if size == 1 else bus.pk.write2ByteTxRx
        check(method(bus.port, sid, address, value))

    def position():
        value = read(56, 2)
        signed = -(value & 0x7fff) if value & 0x8000 else value
        return signed % 4096

    original_mode = original_acc = original_speed = original_lock = None
    touched = False
    try:
        original_mode = read(33)
        original_acc = read(41)
        original_speed = read(46, 2)
        original_lock = read(55)
        phase = read(18)
        if original_mode != 0:
            raise RuntimeError('Expected position mode; no settings changed.')
        touched = True
        write(40, 0)
        # Keep EEPROM locked: mode changes are temporary, not saved across power cycles.
        write(55, 1)
        write(33, 1)
        if read(33) != 1:
            raise RuntimeError('Could not select continuous rotation mode.')
        write(41, 100)

        def turn(direction, steps_per_second, label):
            # ST speed units are selected by phase bit 2.
            magnitude = steps_per_second if phase & 4 else round(steps_per_second / 50)
            speed = magnitude | (0x8000 if direction < 0 else 0)
            previous = position()
            travel = 0
            deadline = time.monotonic() + 25
            print(label, flush=True)
            write(40, 1)
            # Match the manufacturer's WriteSpec: send acceleration, zero position/
            # time fields, and speed together. A speed-register write alone does
            # not trigger rotation reliably on this firmware.
            time.sleep(0.02)
            bus.port.ser.reset_input_buffer()
            check(bus.pk.writeTxRx(bus.port, sid, 41, 7,
                                   [100, 0, 0, 0, 0, speed & 255, speed >> 8]))
            try:
                motion_deadline = time.monotonic() + 2
                while abs(travel) < 4096:
                    if time.monotonic() > deadline:
                        raise RuntimeError('Rotation timed out.')
                    time.sleep(0.01)
                    current = position()
                    travel += (current - previous + 2048) % 4096 - 2048
                    previous = current
                    if time.monotonic() > motion_deadline and abs(travel) < 10:
                        raise RuntimeError('Servo did not start moving; stopped.')
            finally:
                # Torque off stops regardless of the configured meaning of speed zero.
                write(40, 0)
            print(f'Encoder travel: {abs(travel) * 360 / 4096:.1f} degrees', flush=True)
            time.sleep(0.5)

        turn(1, 1500, 'Fast turn...')
        turn(-1, 300, 'Slow reverse turn...')
    finally:
        if touched:
            # Attempt every restoration even if one communication operation fails.
            for address, value, size in [(40, 0, 1), (33, original_mode, 1),
                                         (41, original_acc, 1), (46, original_speed, 2),
                                         (55, original_lock, 1)]:
                try:
                    write(address, value, size)
                except Exception as error:
                    print(f'Restore failed: {error}', flush=True)
        bus.port.closePort()
    print('Done. Position mode restored; torque off.', flush=True)


if __name__ == '__main__':
    main()
