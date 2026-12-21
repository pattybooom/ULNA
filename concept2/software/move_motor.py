"""Move one loose motor via direct USB (--port) or the simulator service.

    python concept2/software/move_motor.py --port /dev/cu.usbmodem5C940866191 --id 1 --degrees 20 --speed 20
    python concept2/software/move_motor.py --id 1 --degrees 20 --speed 20 --connect
    python concept2/software/move_motor.py --status

--connect explicitly permits reconnecting and capturing new bench zeros when
output is disabled. Without it, faults stop the command without re-enabling.
"""
import argparse
import json
import math
import time
import urllib.error
import urllib.request


class MotorClient:
    def __init__(self, url='http://127.0.0.1:8765'):
        self.url = url.rstrip('/')

    def request(self, path, data=None):
        request = urllib.request.Request(self.url + path, data=None if data is None else json.dumps(data).encode(),
                                         headers={} if data is None else {'Content-Type':'application/json'})
        try:
            with urllib.request.urlopen(request, timeout=5) as response:
                return json.load(response)
        except urllib.error.HTTPError as e:
            try:
                message = json.load(e).get('error', str(e))
            finally:
                e.close()
            raise RuntimeError(message) from None
        except urllib.error.URLError as e:
            raise RuntimeError('Cannot reach the simulator. Start Launch Simulator.command first: ' + str(e.reason)) from None

    def state(self):
        return self.request('/api/state')

    def command(self, action, **data):
        return self.request('/api/command', dict(action=action, **data))

    def ensure_live(self, allow_connect):
        state = self.state()
        hw = state['hardware']
        if hw['live'] and not hw['fault']:
            return state
        if not allow_connect:
            raise RuntimeError(hw['fault'] or 'Bench control is off. For loose motors, add --connect to reconnect and capture bench zeros.')
        if hw['connected']:
            try:
                self.command('hardware_disconnect')
            except RuntimeError:
                # A dead USB handle may reject release but the server still closes
                # it. Continue only after verifying that the handle is gone.
                if self.state()['hardware']['connected']:
                    raise
        state = self.command('hardware_connect')
        if any(row['torque'] for row in state['hardware']['feedback']):
            self.command('hardware_disconnect')  # explicit release using fresh USB handle
            self.command('hardware_connect')
        state = self.command('hardware_enable_bench')
        print('Connected. Current motor positions captured as new loose-motor bench zeros.', flush=True)
        return state

    def move(self, sid, degrees, speed=20, allow_connect=False):
        if sid not in (1, 2, 3, 4) or not math.isfinite(degrees) or not math.isfinite(speed) or not 0 < speed <= 20:
            raise ValueError('Use IDs 1–4, finite degrees and speed greater than 0 and at most 20°/s.')
        state = self.ensure_live(allow_connect)
        if state['moving']:
            raise RuntimeError('Another move is in progress. Wait for it to finish.')
        goal = list(state['q'])
        goal[sid-1] += degrees
        low, high = state['hardware']['limits'][sid-1]
        if not low <= goal[sid-1] <= high:
            raise RuntimeError(f'ID {sid}: target {goal[sid-1]:.2f}° exceeds the current bench range {low:.2f}…{high:.2f}°. Try a smaller angle or the opposite direction.')
        self.command('preview', q=goal, speed=speed)
        print(f'Motor {sid}: {degrees:+g}° relative move at up to {speed:g}°/s.', flush=True)
        deadline = time.monotonic() + 15 + abs(degrees)*3/speed
        try:
            while time.monotonic() < deadline:
                state = self.state()
                if state['hardware']['fault'] or not state['hardware']['live']:
                    raise RuntimeError(state['hardware']['fault'] or 'Motor output was disabled.')
                if not state['moving'] and abs(state['q'][sid-1]-goal[sid-1]) < .8:
                    self.command('stop')
                    print(f'Move finished. Reported motor angle: {state["q"][sid-1]:.2f}°.', flush=True)
                    return state
                time.sleep(.1)
            raise RuntimeError('Timed out waiting for motor feedback.')
        except BaseException:
            try:
                self.command('stop')
            except RuntimeError:
                pass
            raise



class ServoCommunicationError(RuntimeError):
    """Transport failure, distinct from a fault reported by the servo."""


class SingleMotor:
    """Position-mode control of one loose servo; other IDs are never addressed."""
    def __init__(self, port, sid, sdk=None):
        if sdk is None:
            try:
                import scservo_sdk as sdk
            except ImportError:
                raise RuntimeError('Use ULNA’s .venv Python, which has the motor SDK installed.') from None
        self.sdk, self.sid = sdk, sid
        self.port, self.packet = sdk.PortHandler(port), sdk.PacketHandler(0)
        self.saved = None
        self.saved_mode_lock = None
        self.touched = False
        try:
            # The SDK opens a one-megabaud port by default. Avoid reopening an
            # already-open adapter (and briefly dropping its exclusive lock).
            if not self.port.openPort() or (getattr(self.port,'getBaudRate',lambda:None)()!=1_000_000 and not self.port.setBaudRate(1_000_000)):
                raise RuntimeError('Cannot open the motor adapter.')
            self.port.ser.exclusive = True
            # The SDK's ping also immediately reads the model number. Use a
            # paced register read instead: it confirms the ID and retries a
            # transient missing reply without writing anything to the servo.
            if self.read(33) != 0:
                raise RuntimeError('Motor must be in position mode; no settings changed.')
            self.phase = self.read(18)
        except BaseException as exc:
            try:self.close_port()
            except Exception as cleanup:exc.add_note(f'USB cleanup failed: {cleanup}')
            raise

    def close_port(self):
        """SDK closePort assumes serial.Serial was successfully constructed."""
        if getattr(self.port,'ser',None) is not None:
            self.port.closePort()

    def pace(self):
        time.sleep(.02)
        self.port.ser.reset_input_buffer()

    def check(self, result):
        *values,status,error=result
        if status != self.sdk.COMM_SUCCESS:
            raise ServoCommunicationError(f'Motor {self.sid}: {self.packet.getTxRxResult(status)}')
        if error:
            raise RuntimeError(f'Motor {self.sid}: {self.packet.getRxPacketError(error)}')
        return values[0] if values else None

    def read(self,address,size=1):
        for attempt in range(3):
            self.pace()
            try:
                return self.check((self.packet.read1ByteTxRx if size==1 else self.packet.read2ByteTxRx)(self.port,self.sid,address))
            except (ServoCommunicationError,IndexError) as exc:
                if attempt==2:
                    raise ServoCommunicationError(f'Motor {self.sid}: no valid feedback at register {address} after 3 attempts. Check servo power, bus cable and motor ID. ({exc})') from exc
                time.sleep(.03*(attempt+1))

    def write(self,address,value,size=1):
        self.pace()
        self.check((self.packet.write1ByteTxRx if size==1 else self.packet.write2ByteTxRx)(self.port,self.sid,address,value))

    def position(self):
        raw=self.read(56,2)
        return (-(raw&32767) if raw&32768 else raw)%4096

    def target_data(self,position,torque,speed_degrees):
        steps_per_second=max(1,round(speed_degrees*4096/360))
        speed=steps_per_second if self.phase&4 else max(1,round(steps_per_second/50))
        acceleration=min(255,max(10,round(speed_degrees*2.55)))
        return [torque,acceleration,position&255,position>>8,0,0,speed&255,speed>>8]

    def packet_target(self,position,torque,speed_degrees=20):
        data=self.target_data(position,torque,speed_degrees)
        self.pace()
        self.check(self.packet.writeTxRx(self.port,self.sid,40,8,data))

    def move(self,degrees,speed):
        if not math.isfinite(degrees) or not math.isfinite(speed) or abs(degrees)>60 or not 0<speed<=100:
            raise ValueError('Use an angle between −60 and +60° and speed greater than zero and at most 100°/s.')
        start=self.position();goal=round(start+degrees*4096/360)
        low,high=self.read(9,2),self.read(11,2)
        if not 0<=low<=start<=high<=4095 or not low<=goal<=high:
            raise RuntimeError('Target crosses the motor’s single-turn limit. Try the opposite direction or a smaller angle.')
        self.saved=(self.read(41),self.read(46,2))
        self.touched=True
        try:
            self.packet_target(start,0,speed)
            self.packet_target(start,1,speed)
            acceleration=min(255,max(10,round(speed*2.55)))
            duration=max(.1,1.875*abs(degrees)/speed,math.sqrt((10/math.sqrt(3))*abs(degrees)/acceleration))
            began=time.monotonic()
            print(f'Motor {self.sid}: {degrees:+g}° at up to {speed:g}°/s. Other motor IDs are not addressed.',flush=True)
            while True:
                elapsed=time.monotonic()-began
                u=min(1,elapsed/duration);s=10*u**3-15*u**4+6*u**5
                self.packet_target(round(start+(goal-start)*s),1,speed)
                actual=self.position()
                if abs(actual-round(start+(goal-start)*s))>171:
                    raise RuntimeError('Motor tracking error exceeded 15°; stopped.')
                if u==1:break
            deadline=time.monotonic()+4
            while abs(self.position()-goal)>9:
                if time.monotonic()>deadline:raise RuntimeError('Timed out waiting for motor feedback.')
                time.sleep(.05)
            print(f'Finished. Reported encoder: {self.position()} ticks. Torque will be released.',flush=True)
        finally:
            self.restore()

    def wheel_packet(self,direction,degrees_per_second):
        steps_per_second=round(degrees_per_second*4096/360)
        speed=steps_per_second if self.phase&4 else max(1,round(steps_per_second/50))
        if direction<0:speed|=32768
        group=self.sdk.GroupSyncWrite(self.port,self.packet,40,8)
        try:
            if not group.addParam(self.sid,[1,100,0,0,0,0,speed&255,speed>>8]):
                raise RuntimeError('Cannot build the wheel-mode command.')
            self.pace()
            result=group.txPacket()
            if result!=self.sdk.COMM_SUCCESS:raise RuntimeError(self.packet.getTxRxResult(result))
        finally:group.clearParam()

    def turn(self,degrees,speed):
        """Bounded relative wheel-mode turn, based on servo_sequence.py."""
        if not math.isfinite(degrees) or not 1<=abs(degrees)<=360 or not math.isfinite(speed) or not 5<=speed<=50:
            raise ValueError('Full-turn bench mode supports ±1…360° at 5…50°/s.')
        mode=self.read(33)
        if mode!=0:raise RuntimeError('Expected position mode before starting the bench turn.')
        self.saved=(self.read(41),self.read(46,2))
        self.saved_mode_lock=(mode,self.read(55))
        self.touched=True
        try:
            self.write(40,0)
            self.write(55,1)  # mode change is temporary; do not persist EEPROM
            self.write(33,1)
            if self.read(33)!=1:raise RuntimeError('Motor did not accept temporary wheel mode.')
            previous=self.position();travel=0;target=round(abs(degrees)*4096/360)
            direction=1 if degrees>0 else -1
            began=time.monotonic();deadline=began+max(10,abs(degrees)/speed*3+5)
            print(f'Motor {self.sid}: {degrees:+g}° wheel-mode bench turn at up to {speed:g}°/s. Watch its output shaft.',flush=True)
            running_speed=speed
            self.wheel_packet(direction,running_speed)
            while direction*travel<target:
                current=self.position()
                travel+=(current-previous+2048)%4096-2048
                previous=current
                now=time.monotonic()
                if now>deadline:raise RuntimeError('Bench turn timed out.')
                if direction*travel < -57:raise RuntimeError('Encoder moved opposite to the requested direction.')
                if now-began>2 and abs(travel)<10:raise RuntimeError('No encoder movement detected; stopped.')
                remaining=max(0,(target-direction*travel)*360/4096)
                # Slow near the endpoint to reduce overshoot from read/write latency.
                desired=min(speed,max(5,remaining*3))
                if remaining>0 and abs(desired-running_speed)>1:
                    self.wheel_packet(direction,desired);running_speed=desired
            self.write(40,0)
            time.sleep(.1)
            final=self.position();travel+=(final-previous+2048)%4096-2048
            print(f'Reported encoder travel: {travel*360/4096:.1f}°. Restoring position mode; torque off.',flush=True)
            return travel*360/4096
        finally:
            self.restore()

    def restore(self):
        if not self.touched:return
        failures=[]
        settings=[(40,0,1)]
        if self.saved_mode_lock is not None:settings.append((33,self.saved_mode_lock[0],1))
        settings.extend([(41,self.saved[0],1),(46,self.saved[1],2)])
        if self.saved_mode_lock is not None:settings.append((55,self.saved_mode_lock[1],1))
        for address,value,size in settings:
            try:self.write(address,value,size)
            except Exception as e:failures.append(str(e))
        self.touched=False
        self.saved_mode_lock=None
        if failures:raise RuntimeError('Could not confirm stop/restoration; switch off servo power. '+'; '.join(failures))

    def close(self):
        try:self.restore()
        finally:self.close_port()


def release_simulator_port(port):
    client=MotorClient()
    try:
        state=client.state()
    except RuntimeError:
        return
    if state['hardware']['connected'] and state['hardware']['port']==port:
        try:client.command('hardware_disconnect')
        except RuntimeError:
            if client.state()['hardware']['connected']:raise
        print('Released the simulator connection before direct USB control.',flush=True)

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', help='Control one loose motor directly through this USB adapter; the simulator need not be enabled.')
    parser.add_argument('--id', type=int, choices=(1,2,3,4), default=1)
    parser.add_argument('--degrees', type=float)
    parser.add_argument('--speed', type=float, default=20, help='deg/s: up to 100 for direct position moves; up to 50 for loose-motor wheel turns with --port. Simulator arm moves remain limited to 20.')
    parser.add_argument('--connect', action='store_true', help='Reconnect and capture new relative bench zeros if needed. Loose motors only.')
    parser.add_argument('--status', action='store_true', help='Show connection state without moving or enabling motors.')
    args = parser.parse_args()
    client = MotorClient()
    try:
        if args.port:
            if not args.status and args.degrees is None:
                parser.error('Provide --degrees, for example --id 1 --degrees 20 --speed 20.')
            release_simulator_port(args.port)
            motor=SingleMotor(args.port,args.id)
            try:
                if args.status:
                    print(json.dumps({'id':args.id,'position':motor.position(),'torque':motor.read(40),'mode':motor.read(33)}))
                else:
                    if abs(args.degrees)>60:
                        motor.turn(args.degrees,args.speed)
                    else:
                        motor.move(args.degrees,args.speed)
            finally:
                motor.close()
        elif args.status:
            print(json.dumps(client.state()['hardware'], indent=2))
        elif args.degrees is None:
            parser.error('Provide --degrees, for example --id 1 --degrees 20 --speed 20 --connect.')
        else:
            client.move(args.id, args.degrees, args.speed, args.connect)
    except (RuntimeError, ValueError) as e:
        parser.exit(1, f'{e}\n')
    except KeyboardInterrupt:
        parser.exit(130, 'Interrupted; stop requested.\n')


if __name__ == '__main__':
    main()
