"""ULNA concept 2 rev B — first-power test for the 5 Feetech bus servos.

Runs on a Raspberry Pi (or the Linux side of an Arduino UNO Q, or a PC) with the
Waveshare Bus Servo Adapter (A) plugged in over USB.

    pip install feetech-servo-sdk numpy
    python3 ulna_servo_test.py --dry-run          # no hardware: prints what it would send
    python3 ulna_servo_test.py --scan             # find servos on the bus
    python3 ulna_servo_test.py --set-id 1         # with ONE servo connected: give it ID 1
    python3 ulna_servo_test.py --home             # all joints to 2048 (arm straight up)
    python3 ulna_servo_test.py --demo             # slow pick-and-place demo from ulna_kinematics

UNTESTED ON HARDWARE. The SDK calls follow Feetech's published Python examples
(sms_sts class); check them against the SDK version you install before the arm is assembled,
and run --home / --demo first with the servos on the bench, not in the arm.
"""
import argparse
import sys
import time

from ulna_kinematics import LIMITS, ik, lerp_path, to_steps

PORT = "/dev/ttyACM0"      # Pi: ls /dev/ttyACM* /dev/ttyUSB* after plugging the adapter in
BAUD = 1_000_000           # Feetech STS factory default
IDS = [1, 2, 3, 4, 5]      # J1..J5
SPEED, ACC = 600, 30       # steps/s and acceleration — keep slow for first runs
DIRECTION = [1, 1, 1, 1, 1]  # flip to -1 for any joint that moves the wrong way during --demo


class DryBus:
    def ping(self, sid):
        return sid in IDS

    def move(self, sid, pos):
        print(f"  ID {sid} -> {pos}")

    def read(self, sid):
        return None


# Feetech STS memory table (as used in Feetech's SDK examples)
ADDR_ID, ADDR_TORQUE, ADDR_ACC, ADDR_GOAL_POS, ADDR_GOAL_SPEED, ADDR_LOCK, ADDR_PRESENT_POS = 5, 40, 41, 42, 46, 55, 56


class FeetechBus:
    def __init__(self, port):
        import scservo_sdk as sdk  # from: pip install feetech-servo-sdk (v1.0.0 API)
        self.sdk = sdk
        self.port = sdk.PortHandler(port)
        self.pk = sdk.PacketHandler(0)  # 0 = STS/SMS byte order (SCS series would be 1)
        if not self.port.openPort() or not self.port.setBaudRate(BAUD):
            sys.exit(f"cannot open {port} at {BAUD}")

    def ok(self, res, err, sid, what):
        if res != self.sdk.COMM_SUCCESS:
            print(f"  ID {sid} {what}: {self.pk.getTxRxResult(res)}")
        elif err:
            print(f"  ID {sid} {what}: {self.pk.getRxPacketError(err)}")
        return res == self.sdk.COMM_SUCCESS and not err

    def ping(self, sid):
        _, res, err = self.pk.ping(self.port, sid)
        return res == self.sdk.COMM_SUCCESS and err == 0

    def move(self, sid, pos):
        self.ok(*self.pk.write1ByteTxRx(self.port, sid, ADDR_TORQUE, 1), sid, "torque on")
        self.ok(*self.pk.write1ByteTxRx(self.port, sid, ADDR_ACC, ACC), sid, "acc")
        self.ok(*self.pk.write2ByteTxRx(self.port, sid, ADDR_GOAL_SPEED, SPEED), sid, "speed")
        self.ok(*self.pk.write2ByteTxRx(self.port, sid, ADDR_GOAL_POS, pos), sid, "goal")

    def read(self, sid):
        pos, res, err = self.pk.read2ByteTxRx(self.port, sid, ADDR_PRESENT_POS)
        return pos if self.ok(res, err, sid, "read") else None

    def set_id(self, new_id):
        # works only with exactly one servo on the bus; ID lives in EEPROM (unlock -> write -> lock)
        found = [i for i in range(0, 253) if self.ping(i)]
        if len(found) != 1:
            sys.exit(f"connect exactly one servo (found {found})")
        old = found[0]
        self.pk.write1ByteTxRx(self.port, old, ADDR_LOCK, 0)
        self.pk.write1ByteTxRx(self.port, old, ADDR_ID, new_id)
        self.pk.write1ByteTxRx(self.port, new_id, ADDR_LOCK, 1)
        print(f"servo {old} -> ID {new_id}" if self.ping(new_id) else "ID change not confirmed — check wiring")


def send(bus, q):
    for lo_hi, a in zip(LIMITS.values(), q):
        assert lo_hi[0] <= a <= lo_hi[1], f"angle {a:.1f} outside limits {lo_hi}"
    for sid, d, pos in zip(IDS, DIRECTION, to_steps(q)):
        bus.move(sid, 2048 + d * (pos - 2048))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default=PORT)
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--mine", action="store_true", help="use YOUR fk/ik from my_kinematics.py")
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--scan", action="store_true")
    g.add_argument("--set-id", type=int)
    g.add_argument("--home", action="store_true")
    g.add_argument("--demo", action="store_true")
    a = ap.parse_args()
    if a.mine:
        global ik, to_steps, LIMITS
        import my_kinematics as mk
        ik, to_steps, LIMITS = mk.ik, mk.to_steps, mk.LIMITS
        print("using my_kinematics.py")
    bus = DryBus() if a.dry_run else FeetechBus(a.port)

    if a.scan:
        found = [i for i in range(1, 21) if bus.ping(i)]
        print("servos found:", found, "(expected", IDS, ")")
    elif a.set_id is not None:
        bus.set_id(a.set_id)
    elif a.home:
        print("homing (all 2048)")
        send(bus, (0, 0, 0, 0, 0))
    elif a.demo:
        home = (0, 0, 0, 0, 0)
        pts = [(180, -125, 110), (180, -125, 55), (180, -125, 110), (150, 160, 110), (150, 160, 55), (150, 160, 110)]
        wps = [home] + [next(ik(x, y, z, p) for p in range(175, 89, -5) if ik(x, y, z, p)) for x, y, z in pts] + [home]
        for q in lerp_path(wps, steps=10):
            print("pose", [round(v, 1) for v in q])
            send(bus, q)
            time.sleep(0 if a.dry_run else 0.08)


if __name__ == "__main__":
    main()
