"""ULNA Compact four-axis controller for the open-base CAD assembly."""
import math
import errno
import json
import queue
import time
import tkinter as tk
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path
from threading import Event
from tkinter import filedialog, messagebox, ttk

import numpy as np

from j2_control import JointMotor, JOINTS as OLD_JOINTS, SPEEDS, STEPS, TICKS_PER_DEGREE, RangeError

JOINTS = ('J1 Base', OLD_JOINTS[2], OLD_JOINTS[3], 'J4 Wrist')
AXES = (1, 2, 3, 4)
SHOULDER = 100.0
LINKS = (62.0, 82.0, 44.0)
REACH = sum(LINKS)
VIEW_CENTRE = np.array([0, 0, 122])
DEFAULT_LIMITS = ((-90, 90), (-60, 60), (-60, 180), (-60, 60))
MESH_ROOT = Path(__file__).resolve().parents[2] / 'output' / 'compact'
CALIBRATION_FILE = Path(__file__).with_name('compact_calibration.json')
TEACH_DIR = Path(__file__).with_name('recordings')
TEACH_SECONDS = 120
TEACH_HZ = 25
ANIMATION_DIR = Path(__file__).with_name('animations')
ANIMATION_MAX_KEYS = 300


def adapter_ports(entries, device_paths=None):
    """Discover USB serial adapters, including ports without USB metadata."""
    tokens=('usb','uart','serial','wch','slab','ftdi','cp210','ch340','ch341','acm')
    excluded=('bluetooth','debug-console','beats')
    devices=set()
    for p in entries:
        name=p.device
        info=' '.join(str(getattr(p,key,'') or '') for key in ('device','description','manufacturer','hwid')).lower()
        if not any(t in name.lower() for t in excluded) and (getattr(p,'vid',None) is not None or any(t in info for t in tokens)):
            devices.add(name)
    if device_paths is None:
        device_paths=Path('/dev').glob('cu.*')
    for path in device_paths:
        name=str(path)
        if not any(t in name.lower() for t in excluded) and any(t in name.lower() for t in tokens):
            devices.add(name)
    # Prefer the outgoing /dev/cu device over its /dev/tty twin on macOS.
    return sorted(d for d in devices if not (d.startswith('/dev/tty.') and '/dev/cu.'+d[9:] in devices))


def usb_connection_lost(exc):
    """Recognise a detached serial device, including pySerial-wrapped errors."""
    seen=set()
    while exc is not None and id(exc) not in seen:
        seen.add(id(exc))
        message=str(exc).lower()
        if getattr(exc,'errno',None) in (errno.ENXIO,errno.ENODEV,errno.EBADF) or any(s in message for s in ('device not configured','[errno 6]','device disconnected','no such device')):
            return True
        exc=exc.__cause__ or exc.__context__
    return False


def diagnose_servo_bus(device,sdk=None,serial_factory=None):
    """Read-only ID discovery, independent of the four-joint connection."""
    if sdk is None:import scservo_sdk as sdk
    if serial_factory is None:
        from serial import Serial
        serial_factory=Serial
    port=sdk.PortHandler(device)
    replies={}
    failures={}
    try:
        # Acquire exclusive ownership before any packet is transmitted. Never
        # compete with an already-running motion controller for bus replies.
        port.ser=serial_factory(device,baudrate=1_000_000,timeout=0,exclusive=True)
        port.is_open=True
        port.baudrate=1_000_000
        port.tx_time_per_byte=.01
        packet=sdk.PacketHandler(0)
        for sid in range(1,17):
            for attempt in range(2):
                time.sleep(.03)
                port.ser.reset_input_buffer()
                try:mode,status,error=packet.read1ByteTxRx(port,sid,33)
                except IndexError:mode,status,error=None,getattr(sdk,'COMM_RX_CORRUPT',-7),0
                if status==sdk.COMM_SUCCESS:
                    replies[sid]=(mode,error)
                    break
                failures[sid]=packet.getTxRxResult(status)
        return replies,failures
    finally:
        if port.ser is not None:port.closePort()


def servo_diagnostic_message(replies,failures):
    found=', '.join(str(sid) for sid in sorted(replies)) or 'none'
    lines=['USB adapter opened at 1 Mbps. Read-only scan of IDs 1–16.',f'Responding IDs: {found}']
    for sid in AXES:
        if sid in replies:
            mode,error=replies[sid]
            lines.append(f'J{sid}: responded · mode {mode}'+(f' · servo error {error}' if error else ''))
        else:lines.append(f'J{sid}: no reply · {failures.get(sid,"unknown error")}')
    if not replies:lines.append('No servo replied. Check external servo power, ground, and the adapter-to-servo data connection.')
    elif 1 not in replies:lines.append('Other IDs respond but ID 1 does not. Check the base servo connection and its configured ID.')
    elif all(sid in replies for sid in AXES):lines.append('All four expected IDs replied. Try Connect again if the modes are 0 and there are no servo errors.')
    else:lines.append('Some IDs are missing. Check their cables, power and assigned IDs.')
    if any(sid not in AXES for sid in replies):lines.append('Unexpected IDs detected; no IDs were changed.')
    return '\n'.join(lines)


def mesh_samples():
    """Samples for a lightweight CAD silhouette preview."""
    paths = [(MESH_ROOT/'open_base'/name, 0, '#b94050', 0) for name in ('Chassis.stl','Support_Deck.stl')]
    for number in range(6,18):
        match = next((MESH_ROOT/'stl').glob(f'{number:02}_*.stl'),None)
        if match is None:
            return []
        link = 1 if number < 9 else 2 if number < 12 else 3 if number < 14 else 4
        paths.append((match,link,'#b94050' if '_BLACK_' in match.name else '#f9fafc',10))
    result = []
    dtype = np.dtype([('normal','<f4',3),('vertices','<f4',(3,3)),('attribute','<u2')])
    for path,link,color,drop in paths:
        try:
            faces=np.fromfile(path,dtype=dtype,offset=84)['vertices']
        except OSError:
            return []
        vertices=np.unique(faces.reshape(-1,3),axis=0)
        vertices[:,2]-=drop
        samples=vertices[::max(1,len(vertices)//220)]
        extrema=np.r_[np.argmin(vertices,axis=0),np.argmax(vertices,axis=0)]
        result.append((np.vstack((samples,vertices[extrema])),link,color))
    return result


def outline(vertices):
    ordered=sorted(map(tuple,vertices))
    def half(sequence):
        hull=[]
        for p in sequence:
            while len(hull)>=2:
                a,b=hull[-2:]
                if (b[0]-a[0])*(p[1]-a[1]) > (b[1]-a[1])*(p[0]-a[0]):break
                hull.pop()
            hull.append(p)
        return hull[:-1]
    return half(ordered)+half(reversed(ordered))


def link_transforms(angles):
    transforms=[(np.eye(3),np.zeros(3))]
    for i,(height,angle) in enumerate(zip((46,100,162,244),angles)):
        c,s=np.cos(np.deg2rad(angle)),np.sin(np.deg2rad(angle))
        joint=np.array([[c,-s,0],[s,c,0],[0,0,1]] if i==0 else [[c,0,s],[0,1,0],[-s,0,c]])
        r,t=transforms[-1]
        origin=np.array([0,0,height])
        transforms.append((r@joint,t+r@(origin-joint@origin)))
    return transforms


def points(angles):
    yaw = math.radians(angles[0])
    pitches = np.deg2rad(np.cumsum(angles[1:]))
    radial = np.cumsum(np.sin(pitches) * LINKS)
    heights = SHOULDER + np.cumsum(np.cos(pitches) * LINKS)
    return np.array([[0, 0, 46], [0, 0, SHOULDER],
                     *zip(radial * math.cos(yaw), radial * math.sin(yaw), heights)])


def tool_normal(angles):
    """Outward normal of the end flange in world coordinates."""
    yaw,pitch=np.deg2rad([angles[0],sum(angles[1:])])
    return np.array([np.cos(yaw)*np.sin(pitch),np.sin(yaw)*np.sin(pitch),np.cos(pitch)])


def solve_xyz(xyz, current, limits, normal=None):
    """Position IK with optional exact end-flange normal."""
    x, y, z = xyz
    if not all(math.isfinite(v) for v in xyz):
        raise RangeError('Enter finite X, Y and Z coordinates.')
    limits = np.asarray(limits)
    if normal is not None:
        normal=np.asarray(normal,float)
        if normal.shape!=(3,) or not np.isfinite(normal).all() or np.linalg.norm(normal)<1e-8:
            raise RangeError('Invalid tool face direction.')
        normal=normal/np.linalg.norm(normal)
    if np.all((limits[:,0] <= current) & (current <= limits[:,1])) and np.linalg.norm(points(current)[-1] - xyz) < 1e-6 and (normal is None or np.linalg.norm(tool_normal(current)-normal)<1e-7):
        return np.asarray(current, float)
    radius = math.hypot(x, y)
    yaw = math.degrees(math.atan2(y, x)) if radius > 1e-8 else np.clip(current[0], *limits[0])
    if radius<=1e-8 and normal is not None and np.linalg.norm(normal[:2])>1e-8:
        yaw=math.degrees(math.atan2(normal[1],normal[0]))
    a, b, c = LINKS
    pitch_low, pitch_high = limits[1:].sum(axis=0)
    free_pitch = np.unique(np.r_[np.linspace(pitch_low, pitch_high, max(2, math.ceil((pitch_high-pitch_low)*4)+1)),
                            *limits[1:].sum(axis=0), np.clip(sum(current[1:]), pitch_low, pitch_high)])
    best, best_cost = None, float('inf')
    for side in (1, -1):
        base = yaw if side == 1 or (radius <= 1e-8 and (normal is None or np.linalg.norm(normal[:2])<=1e-8)) else yaw + 180
        for turn in (-1, 0, 1):
            heading = base + turn * 360
            if not limits[0,0] <= heading <= limits[0,1]:
                continue
            pitch=free_pitch
            if normal is not None:
                angle=math.radians(heading)
                radial=np.array([math.cos(angle),math.sin(angle),0])
                lateral=np.array([-math.sin(angle),math.cos(angle),0])
                if abs(normal@lateral)>1e-7:continue
                p=math.degrees(math.atan2(normal@radial,normal[2]))
                pitch=np.array([p+360*k for k in range(-4,5) if pitch_low-1e-8<=p+360*k<=pitch_high+1e-8])
                if not len(pitch):continue
            radians=np.deg2rad(pitch)
            r, h = side * radius - c*np.sin(radians), z-SHOULDER - c*np.cos(radians)
            cos_elbow = (r*r+h*h-a*a-b*b)/(2*a*b)
            reachable = np.abs(cos_elbow) <= 1+1e-9
            for branch in (-1, 1):
                elbow = branch*np.arccos(np.clip(cos_elbow, -1, 1))
                shoulder = np.rad2deg(np.arctan2(r,h)-np.arctan2(b*np.sin(elbow),a+b*np.cos(elbow)))
                for wrap in (-360, 0, 360):
                    q2 = shoulder + wrap
                    q3 = np.rad2deg(elbow)
                    q4 = pitch-q2-q3
                    candidates = np.column_stack((np.full_like(q2, heading), q2, q3, q4))
                    allowed = reachable & np.all((limits[:,0]-1e-8 <= candidates) & (candidates <= limits[:,1]+1e-8),axis=1)
                    if not allowed.any():
                        continue
                    poses = candidates[allowed]
                    costs = np.sum((poses-np.asarray(current))**2,axis=1)
                    i = np.argmin(costs)
                    if costs[i] < best_cost:
                        best, best_cost = np.clip(poses[i], limits[:,0], limits[:,1]), costs[i]
    if best is None or np.linalg.norm(points(best)[-1]-xyz)>1e-5 or (normal is not None and np.linalg.norm(tool_normal(best)-normal)>1e-6):
        raise RangeError('This point cannot be reached with the requested face orientation and joint limits.' if normal is not None else 'This point is outside the current joint limits or reachable workspace.')
    return best


@lru_cache(maxsize=64)
def reach_bands(height, limits):
    """Sample radial reach at this height and sweep it through the allowed yaw."""
    radius = math.sqrt(max(0, REACH**2 - (height-SHOULDER)**2))
    if radius == 0:
        return ()
    edges = np.linspace(0, radius, 33)
    planar_limits = ((0,0), *limits[1:])
    reference = np.array([0, *(sum(bounds)/2 for bounds in limits[1:])])
    bands = []
    for side, offset in ((1, 0), (-1, 180)):
        first = None
        for i, (low, high) in enumerate(zip(edges, edges[1:])):
            try:
                solve_xyz((side*(low+high)/2, 0, height), reference, planar_limits)
            except RangeError:
                if first is not None:
                    bands.append((first, low, offset))
                    first = None
            else:
                if first is None:
                    first = low
        if first is not None:
            bands.append((first, edges[-1], offset))
    return tuple(bands)


@dataclass(frozen=True)
class Calibration:
    zero: int
    low: float
    high: float
    reversed: bool

    def ticks(self, angle):
        return round(self.zero + (-1 if self.reversed else 1)*angle*TICKS_PER_DEGREE)

    def angle(self, ticks):
        return (ticks-self.zero)/TICKS_PER_DEGREE*(-1 if self.reversed else 1)

    def native_angles(self, encoder_range):
        return tuple(sorted(self.angle(t) for t in encoder_range))

    def effective(self, encoder_range=None):
        if encoder_range is None:return self
        lo,hi=self.native_angles(encoder_range)
        return Calibration(self.zero,max(self.low,lo),min(self.high,hi),self.reversed)


def valid_calibration(c):
    return (type(c.zero) is int and 0<=c.zero<=4095 and type(c.reversed) is bool
            and all(map(math.isfinite,(c.low,c.high))) and -360<=c.low<c.high<=360)


def load_calibration(path=CALIBRATION_FILE):
    if not path.exists():return None
    data=json.loads(path.read_text())
    if not isinstance(data,dict) or data.get('version')!=1 or len(data.get('joints',[]))!=4:
        raise ValueError('Invalid saved calibration format.')
    result=tuple(Calibration(**entry) for entry in data['joints'])
    if not all(valid_calibration(c) for c in result):raise ValueError('Invalid saved joint calibration.')
    return result


def save_calibration(settings,path=CALIBRATION_FILE):
    if len(settings)!=4 or not all(valid_calibration(c) for c in settings):
        raise ValueError('Invalid joint calibration; previous saved values were not changed.')
    data={'version':1,'joints':[{'zero':c.zero,'low':c.low,'high':c.high,'reversed':c.reversed} for c in settings]}
    temp=path.with_suffix('.tmp')
    temp.write_text(json.dumps(data,indent=2)+'\n')
    temp.replace(path)


def limit_message(index, requested, effective, sign, encoder_range=None):
    limit=effective.high if sign>0 else effective.low
    requested_limit=requested.high if sign>0 else requested.low
    side='positive' if sign>0 else 'negative'
    if encoder_range is not None and abs(limit-requested_limit)>1e-8:
        lo,hi=requested.native_angles(encoder_range)
        return (f'J{index+1} {side} limit: {limit:+.2f}° (servo encoder range '
                f'{lo:+.2f}° to {hi:+.2f}°; requested {requested_limit:+g}°).')
    return f'J{index+1} {side} limit: {limit:+.2f}° (your calibration Min/Max).'


def jog_goal(angle, step, calibration):
    """Clamp the final jog increment rather than rejecting a whole large step."""
    if step>0:return min(calibration.high,angle+step)
    return max(calibration.low,angle+step)


class CompactBus:
    def __init__(self, port, sdk=None):
        leader = JointMotor(port, 1, sdk=sdk)
        self.motors = {1: leader}
        try:
            for sid in AXES[1:]:
                self.motors[sid] = JointMotor(port, sid, shared=leader)
        except BaseException:
            leader.close()
            raise
        self.leader = leader
        self.arm_stage=None

    def read(self):
        return tuple(m.position() for m in self.motors.values())

    @property
    def ranges(self):
        return [(m.encoder_low, m.encoder_high) for m in self.motors.values()]

    def send(self, commands, torque=1):
        group = self.leader.sdk.GroupSyncWrite(self.leader.port, self.leader.packet, 40, 8)
        try:
            for sid, ticks, speed in commands:
                motor = self.motors[sid]
                if not motor.encoder_low <= ticks <= motor.encoder_high:
                    raise RangeError(f'J{sid} encoder target is outside its servo limits.')
                if not group.addParam(sid, motor.target_data(ticks, torque, speed)):
                    raise RuntimeError(f'Could not stage J{sid}.')
            self.leader.pace()
            result = group.txPacket()
            if result != self.leader.sdk.COMM_SUCCESS:
                raise RuntimeError(self.leader.packet.getTxRxResult(result))
        finally:
            group.clearParam()

    def arm(self, raw):
        self.arm_stage='checking torque state'
        if any(m.read(40) for m in self.motors.values()):
            raise RangeError('A servo already has torque enabled. Release it in the other controller first.')
        self.arm_stage='reading servo settings'
        for motor in self.motors.values():
            if not motor.touched:motor.saved = (motor.read(41), motor.read(46, 2))
        for motor in self.motors.values():
            motor.touched = True
        commands = [(sid, ticks, 10) for sid, ticks in zip(AXES, raw)]
        self.arm_stage='preparing targets with torque off'
        self.send(commands, torque=0)
        self.arm_stage='enabling torque on four servos'
        self.send(commands)
        self.arm_stage='confirming torque enable'
        if any(m.read(40) != 1 for m in self.motors.values()):
            raise RuntimeError('A servo did not confirm torque enable.')
        self.arm_stage=None

    def release_torque(self):
        """Disable torque without writing any goal positions or closing USB."""
        self.arm_stage='releasing torque for teaching'
        try:
            group=self.leader.sdk.GroupSyncWrite(self.leader.port,self.leader.packet,40,1)
            try:
                for sid in self.motors:
                    if not group.addParam(sid,[0]):raise RuntimeError('Torque release staging failed.')
                self.leader.pace()
                if group.txPacket()!=self.leader.sdk.COMM_SUCCESS:raise RuntimeError('Torque release write failed.')
            finally:group.clearParam()
        except Exception:
            pass
        for motor in self.motors.values():
            try:motor.write(40,0)
            except Exception:pass
        errors=[]
        for sid,motor in self.motors.items():
            try:
                if motor.read(40)!=0:raise RuntimeError('Torque remains enabled.')
            except Exception as exc:errors.append(f'J{sid}: {exc}')
        if errors:raise RuntimeError('Torque release NOT confirmed. Support the arm and switch off servo power. '+'; '.join(errors))
        self.arm_stage=None

    def centre_servo(self,sid,calibration):
        """Use ST-series servo's documented centre calibration command (40=128).

        The arm must be supported and all torques confirmed off before this
        runs. Do not alter native angle-limit registers or command movement.
        """
        if sid not in self.motors:raise RangeError('Invalid servo ID.')
        motor=self.motors[sid]
        self.arm_stage=None
        if any(m.read(40)!=0 for m in self.motors.values()):
            raise RangeError('All four motors must have torque disabled before centring an encoder.')
        if motor.read(33)!=0:raise RangeError(f'J{sid} must be in position mode.')
        before=motor.position()
        time.sleep(.10)
        stable=motor.position()
        if abs(stable-before)>3:
            raise RangeError(f'J{sid} is moving. Support the arm and hold it stationary before centring.')
        before=stable
        delta=before-calibration.zero
        relative=calibration.angle(before)
        if not calibration.low-1/TICKS_PER_DEGREE<=relative<=calibration.high+1/TICKS_PER_DEGREE:
            raise RangeError(f'J{sid} is outside its saved calibrated limits. Verify its physical reference before centring.')
        # The hardware maps the CURRENT pose to 2048. Shift the saved software
        # zero by precisely the same amount to preserve the CAD reference.
        predicted_zero=2048-delta
        native=(motor.read(9,2),motor.read(11,2))
        predicted=Calibration(predicted_zero,calibration.low,calibration.high,calibration.reversed)
        predicted_low,predicted_high=predicted.native_angles(native)
        if not native[0]<=predicted_zero<=native[1] or predicted_low>calibration.low+.1 or predicted_high<calibration.high-.1:
            raise RangeError(f'J{sid} cannot gain the full requested range from this pose. Return it closer to the saved zero before centring.')
        self.arm_stage=f'centring J{sid} encoder'
        try:
            motor.write(40,128)
            time.sleep(.15)
        finally:
            motor.write(40,0)
        measured=motor.position()
        if motor.read(40)!=0 or abs(measured-2048)>8:
            raise RuntimeError(f'J{sid} centre calibration could not be verified (encoder {measured}). Do not enable torque; reconnect and check calibration.')
        low,high=motor.read(9,2),motor.read(11,2)
        if not 0<=low<=measured<=high<=4095:
            raise RuntimeError(f'J{sid} returned invalid native limits after centring.')
        motor.encoder_low,motor.encoder_high=low,high
        new_zero=measured-delta
        if not low<=new_zero<=high:
            raise RuntimeError(f'J{sid} saved zero could not be preserved within native encoder limits.')
        motor.zero=measured
        raw=self.read()
        if abs(raw[sid-1]-measured)>8:
            raise RuntimeError(f'J{sid} moved during centre calibration. Support the arm and verify its zero.')
        self.arm_stage=None
        return raw,new_zero

    def close(self):
        """Release every servo, even when this controller did not arm it."""
        release_errors=[]
        restore_errors=[]
        close_error=None
        try:
            # Turn off all four simultaneously before restoring any settings.
            # Only write the torque-enable register, not goal/acceleration.
            try:
                group=self.leader.sdk.GroupSyncWrite(self.leader.port,self.leader.packet,40,1)
                try:
                    for sid in self.motors:
                        if not group.addParam(sid,[0]):raise RuntimeError(f'Could not stage J{sid} torque release.')
                    self.leader.pace()
                    if group.txPacket()!=self.leader.sdk.COMM_SUCCESS:
                        raise RuntimeError('Group torque-off write failed.')
                finally:group.clearParam()
            except Exception:
                # The individual writes below still attempt every motor.
                pass
            for sid,motor in self.motors.items():
                try:motor.write(40,0)
                except Exception:pass  # final readback, not the write ACK, is authoritative
            for sid,motor in self.motors.items():
                try:motor.restore()
                except Exception as exc:restore_errors.append(f'J{sid}: {exc}')
            for sid,motor in self.motors.items():
                try:
                    if motor.read(40)!=0:
                        motor.write(40,0)
                        if motor.read(40)!=0:raise RuntimeError('Torque remains enabled.')
                except Exception as exc:release_errors.append(f'J{sid}: {exc}')
        finally:
            try:self.leader.close_port()
            except Exception as exc:close_error=exc
        if release_errors:
            raise RuntimeError('Torque release NOT confirmed; support the arm and switch off servo power. '+ '; '.join(release_errors))
        if restore_errors or close_error:
            raise RuntimeError('All four torques confirmed off, but cleanup failed: '+ '; '.join(restore_errors+([str(close_error)] if close_error else [])))


def check_tabletop(start, target):
    delta = np.asarray(target)-start
    for fraction in np.linspace(0, 1, max(2, math.ceil(np.max(np.abs(delta))/2)+1)):
        if np.min(points(start+delta*fraction)[1:,2]) < 0:
            raise RangeError('This move crosses the tabletop plane. Choose another pose or tighter limits.')


LINE_AXES = ('Horizontal X', 'Horizontal Y', 'Vertical Z')


def line_waypoints(origin, axis, distance):
    """An axis-aligned tool-centre path in world coordinates (millimetres)."""
    origin = np.asarray(origin, dtype=float)
    if origin.shape != (3,) or not np.isfinite(origin).all() or not math.isfinite(distance):
        raise RangeError('Enter finite line start coordinates and length.')
    if axis not in LINE_AXES or not 1 <= abs(distance) <= 2*REACH:
        raise RangeError(f'Choose an axis and a signed length between 1 and {2*REACH:g} mm.')
    end = origin.copy()
    end[LINE_AXES.index(axis)] += distance
    if min(origin[2], end[2]) < 0:
        raise RangeError('The line must stay above the tabletop.')
    return np.linspace(origin, end, math.ceil(abs(distance)/2)+1)


PATH_MAX_VERTICES = 250
PATH_MAX_LENGTH = 2000.0


def path_waypoints(vertices):
    """Densify a user-drawn 3D polyline, preserving bends and closed loops."""
    vertices=np.asarray(vertices,dtype=float)
    if vertices.ndim!=2 or vertices.shape[1]!=3 or not np.isfinite(vertices).all():
        raise RangeError('Draw at least two finite 3D points.')
    if len(vertices)>PATH_MAX_VERTICES:
        raise RangeError(f'Path exceeds {PATH_MAX_VERTICES} points.')
    if np.any(vertices[:,2]<0):
        raise RangeError('The path must stay above the tabletop.')
    lengths=np.linalg.norm(np.diff(vertices,axis=0),axis=1)
    if lengths.sum()<1:
        raise RangeError('Draw a path at least 1 mm long.')
    if lengths.sum()>PATH_MAX_LENGTH:
        raise RangeError(f'Path exceeds {PATH_MAX_LENGTH:g} mm in length.')
    samples=[vertices[:1]]
    for a,b,length in zip(vertices[:-1],vertices[1:],lengths):
        if length>1e-8:
            samples.append(np.linspace(a,b,math.ceil(length/2)+1)[1:])
    return np.concatenate(samples)


@lru_cache(maxsize=8)
def path_projection_seeds(limits):
    """Coarse workspace samples for finding the nearest reachable start."""
    q=np.stack(np.meshgrid(*(np.linspace(lo,hi,11) for lo,hi in limits),indexing='ij'),axis=-1).reshape(-1,4)
    pitch=np.deg2rad(np.cumsum(q[:,1:],axis=1))
    z=SHOULDER+np.cumsum(np.cos(pitch)*LINKS,axis=1)
    r=np.sum(np.sin(pitch)*LINKS,axis=1)
    yaw=np.deg2rad(q[:,0])
    xyz=np.column_stack((r*np.cos(yaw),r*np.sin(yaw),z[:,-1]))
    safe=np.min(z,axis=1)>=0
    return q[safe],xyz[safe]


def project_path_pose(target, seed, bounds, previous):
    """Bounded damped least squares; accept only tabletop-safe transitions."""
    q=np.clip(seed,*bounds.T)
    def safe(candidate):
        if np.min(points(candidate)[1:,2])<0:return False
        try:check_tabletop(previous,candidate)
        except RangeError:return False
        return True
    if not safe(q):return None
    for _ in range(24):
        tip=points(q)[-1]
        error=target-tip
        if np.linalg.norm(error)<.005:break
        # Jacobian in mm per degree, derived from the actual arm FK.
        yaw=math.radians(q[0])
        pitch=np.deg2rad(np.cumsum(q[1:]))
        dr=np.cumsum((np.cos(pitch)*LINKS)[::-1])[::-1]
        dz=-np.cumsum((np.sin(pitch)*LINKS)[::-1])[::-1]
        jac=np.array([[-tip[1],*(math.cos(yaw)*dr)],
                      [tip[0],*(math.sin(yaw)*dr)], [0.,*dz]])*math.pi/180
        gradient=jac.T@error
        free=~(((q<=bounds[:,0]+1e-7)&(gradient<0))|((q>=bounds[:,1]-1e-7)&(gradient>0)))
        if not free.any():break
        j=jac[:,free]
        step=np.zeros(4)
        step[free]=j.T@np.linalg.solve(j@j.T+np.eye(3)*.04,error)
        step=np.clip(step,-12,12)
        before=error@error
        for fraction in (1,.5,.25,.125,.0625):
            candidate=np.clip(q+fraction*step,*bounds.T)
            diff=target-points(candidate)[-1]
            if diff@diff<before-1e-8 and safe(candidate):
                q=candidate
                break
        else:break
    return q


def clip_drawn_path(vertices,current,limits,cancel=None):
    """Project every sampled point onto a connected, safe joint-space path."""
    if len(vertices)==1:
        requested=np.asarray(vertices,float)
    else:
        requested=path_waypoints(vertices)
    limits=tuple(tuple(x) for x in limits)
    bounds=np.asarray(limits,float)
    previous=np.asarray(current,float)
    poses=[]
    errors=[]
    for i,target in enumerate(requested):
        if cancel is not None and cancel.is_set():return None
        local=bounds if i==0 else np.column_stack((np.maximum(bounds[:,0],previous-8),np.minimum(bounds[:,1],previous+8)))
        try:
            exact=solve_xyz(target,previous,local)
            if np.any(exact<local[:,0]) or np.any(exact>local[:,1]):raise RangeError('Joint discontinuity')
            check_tabletop(previous,exact)
            q=exact
        except RangeError:
            seeds=[previous]
            if i==0:
                grid,xyz=path_projection_seeds(limits)
                if len(grid):
                    distances=np.sum((xyz-target)**2,axis=1)
                    seeds.extend(grid[np.argsort(distances)[:16]])
            candidates=[project_path_pose(target,seed,local,previous) for seed in seeds]
            candidates=[candidate for candidate in candidates if candidate is not None]
            if not candidates:raise RangeError('No safe approach to this path.')
            q=min(candidates,key=lambda candidate:np.linalg.norm(points(candidate)[-1]-target))
            if i and np.linalg.norm(points(q)[-1]-target)>.5:
                # Escape a fully extended singular posture where the first
                # derivative in the desired direction can be zero.
                for offset in (np.array([0,-3,6,-3]),np.array([0,3,-6,3])):
                    candidate=project_path_pose(target,previous+offset,local,previous)
                    if candidate is not None and np.linalg.norm(points(candidate)[-1]-target)<np.linalg.norm(points(q)[-1]-target):q=candidate
        poses.append(q)
        errors.append(float(np.linalg.norm(points(q)[-1]-target)))
        previous=q
    return np.array(poses),max(errors)


def plan_line(waypoints, current, limits, normal=None):
    """Preflight the approach and every Cartesian leg before sending any motion."""
    previous = np.asarray(current, float)
    poses = []
    def leg(a, b, start, depth=0):
        goal=solve_xyz(b,start,limits,normal)
        delta=goal-start
        # Refine more near singularities, where small Cartesian steps may
        # require relatively large joint movements.
        deviation=max(np.linalg.norm(points(start+delta*f)[-1]-(a*(1-f)+b*f))
                      for f in (.25,.5,.75))
        face_error=0 if normal is None else max(np.linalg.norm(tool_normal(start+delta*f)-normal) for f in (.25,.5,.75))
        if np.max(np.abs(delta)) > 12 or deviation > .5 or face_error>.001:
            if depth >= 7:
                raise RangeError('Cannot maintain a continuous straight path; choose another line.')
            middle=(a+b)/2
            first=leg(a,middle,start,depth+1)
            return first+leg(middle,b,first[-1],depth+1)
        check_tabletop(start,goal)
        return [goal]
    for i, point in enumerate(waypoints):
        try:
            if i:
                segment=leg(waypoints[i-1],point,previous)
            else:
                goal=solve_xyz(point,previous,limits,normal)
                check_tabletop(previous,goal)
                segment=[goal]
        except RangeError as exc:
            raise RangeError(f'Line point {i+1}/{len(waypoints)}: {exc}') from exc
        poses.extend(segment)
        previous=segment[-1]
    return poses


def face_line_plan(path,current,limits):
    """Choose a fixed flange normal and preflight the whole path."""
    direction=path[-1]-path[0]
    direction=direction/np.linalg.norm(direction)
    if abs(direction[2])<.5:
        # Flat flange parallel to a horizontal line, pointing up or down.
        candidates=[np.array([0.,0.,1.]),np.array([0.,0.,-1.])]
    else:
        # Vertical line: keep flange upright, facing radially in or out.
        radial=np.r_[path[0][:2],0.]
        if np.linalg.norm(radial)<1e-8:
            yaw=math.radians(current[0])
            radial=np.array([math.cos(yaw),math.sin(yaw),0])
        radial=radial/np.linalg.norm(radial)
        candidates=[radial,-radial]
    for normal in sorted(candidates,key=lambda n:np.linalg.norm(n-tool_normal(current))):
        try:return normal,plan_line(path,current,limits,normal)
        except RangeError:continue
    raise RangeError('Face mode: cannot keep the flange parallel along the whole line with the current joint limits. Try another start or shorter length.')


LINE_MAP_SPACING = 14.0


def sample_line_starts(height,axis,length,mode,current,limits,cancel=None,spacing=LINE_MAP_SPACING):
    """Return sampled XY starts whose entire configured line passes IK preflight.

    The map uses the current approach pose and effective limits, not merely
    endpoint reachability. This runs off the GUI thread without touching USB.
    """
    try:example=line_waypoints((0,0,height),axis,length)
    except RangeError:return ()
    delta=example[-1]-example[0]
    radius=math.sqrt(max(0,REACH**2-(height-SHOULDER)**2))
    count=math.floor(radius/spacing)
    grid=np.arange(-count,count+1)*spacing
    centre=np.array([0.,0.,SHOULDER])
    result=[]
    for x in grid:
        for y in grid:
            if cancel is not None and cancel.is_set():return ()
            start=np.array([x,y,height],float)
            end=start+delta
            if max(np.linalg.norm(start-centre),np.linalg.norm(end-centre))>REACH+1e-7:
                continue
            path=example+np.array([x,y,0.])
            try:
                if mode=='Face':
                    normal,poses=face_line_plan(path,current,limits)
                else:
                    # Quickly discard unreachable endpoints before the full
                    # multi-sample path and approach checks.
                    solve_xyz(end,current,limits)
                    poses=plan_line(path,current,limits)
                    normal=None
                LineTrajectory(poses,60,limits,normal)
            except RangeError:continue
            result.append(tuple(start))
    return tuple(result)


LINE_LOOKAHEAD = .20
ARRIVAL_TICKS = 4
SETTLED_TICKS = 10


def encoder_bounds(links, settings):
    bounds=[]
    for c,(encoder_low,encoder_high) in zip(settings,links.ranges):
        a,b=sorted(c.zero+(-1 if c.reversed else 1)*q*TICKS_PER_DEGREE for q in (c.low,c.high))
        bounds.append((max(encoder_low,math.ceil(a-1e-8)),min(encoder_high,math.floor(b+1e-8))))
    if any(lo>hi for lo,hi in bounds):
        raise RangeError('A joint has no valid encoder ticks within its limits.')
    return bounds


class ArrivalWatch:
    """Allow small settled residuals, but detect stalled joints and bound waits."""
    def __init__(self,goals,raw,now,duration,small_jog=False):
        self.goals=goals
        self.best={i:abs(raw[i]-g) for i,g in goals.items()}
        self.tolerance={i:max(ARRIVAL_TICKS,min(SETTLED_TICKS,e//4)) if small_jog else SETTLED_TICKS
                        for i,e in self.best.items()}
        self.progress={i:now for i in goals}
        self.near_since=None
        self.deadline=now+max(8,3*duration+5)

    def update(self,raw,now):
        errors={i:abs(raw[i]-g) for i,g in self.goals.items()}
        if all(e<=ARRIVAL_TICKS for e in errors.values()):return True
        if all(e<=self.tolerance[i] for i,e in errors.items()):
            if self.near_since is None:self.near_since=now
            elif now-self.near_since>=.35:return True
        else:self.near_since=None
        for i,error in errors.items():
            if error<=self.tolerance[i] or self.best[i]-error>=2:
                self.best[i]=min(error,self.best[i])
                self.progress[i]=now
            if error>self.tolerance[i] and now-self.progress[i]>=3:
                raise RangeError(self.detail(i,raw,'stalled (no progress for 3 s)'))
        if now>=self.deadline:
            i=max(errors,key=errors.get)
            raise RangeError(self.detail(i,raw,'timed out'))
        return False

    def detail(self,i,raw,reason):
        return (f'J{i+1} {reason}: encoder {raw[i]}, target {self.goals[i]}, '
                f'error {abs(raw[i]-self.goals[i])/TICKS_PER_DEGREE:.2f}°.')


class LineTrajectory:
    """Continuous joint spline through the preflighted Cartesian samples."""
    def __init__(self, poses, speed, limits, normal=None):
        self.normal=normal
        poses=np.asarray(poses,float)
        keep=np.r_[True,np.max(np.abs(np.diff(poses,axis=0)),axis=1)>1e-9]
        self.poses=poses[keep]
        if len(self.poses)<2:
            raise RangeError('The line has no joint motion.')
        delta=np.diff(self.poses,axis=0)
        h=np.max(np.abs(delta),axis=1)
        self.knots=np.r_[0,np.cumsum(h)]
        slopes=delta/h[:,None]
        tangents=np.zeros_like(self.poses)
        tangents[0],tangents[-1]=slopes[0],slopes[-1]
        # Monotone cubic interpolation: no joint overshoot or artificial pauses
        # at sample points. Parameterize by joint distance to bound joint speed.
        for i in range(1,len(self.poses)-1):
            a,b=slopes[i-1],slopes[i]
            same=a*b>0
            w1,w2=2*h[i]+h[i-1],h[i]+2*h[i-1]
            tangents[i,same]=(w1+w2)/(w1/a[same]+w2/b[same])
        controls=np.stack((self.poses[:-1],self.poses[:-1]+tangents[:-1]*h[:,None]/3,
                           self.poses[1:]-tangents[1:]*h[:,None]/3,self.poses[1:]),axis=1)
        if normal is not None:
            # Each cubic control pose must keep the same total pitch, otherwise
            # independent joint smoothing can tilt the flange between samples.
            pitch=np.sum(self.poses[:-1,1:],axis=1)[:,None]
            controls[:,:,3]=pitch-controls[:,:,1]-controls[:,:,2]
        # Only use the spline if its sampled tool centre continues to follow
        # the planned line. Fall back to continuous linear interpolation if not.
        centres=np.array([points(p)[-1] for p in self.poses])
        limits=np.asarray(limits)
        self.controls=controls
        for i, control in enumerate(controls):
            start,end=centres[i:i+2]
            direction=end-start
            length2=direction@direction
            if np.any(control<limits[:,0]-1e-8) or np.any(control>limits[:,1]+1e-8):
                self.controls=None
                break
            for f in np.linspace(0,1,13):
                q=self.segment(i,f)
                arm=points(q)
                nearest=start if length2<1e-12 else start+direction*np.clip((arm[-1]-start)@direction/length2,0,1)
                if np.linalg.norm(arm[-1]-nearest)>.5 or np.min(arm[1:,2])<0 or (normal is not None and np.linalg.norm(tool_normal(q)-normal)>.001):
                    self.controls=None
                    break
            if self.controls is None:break
        # A Bezier derivative lies within the convex hull of its derivative
        # control points. The quintic start/end easing peaks at 1.875.
        peak=1.0 if self.controls is None else np.max(np.abs(3*np.diff(controls,axis=1)/h[:,None,None]))
        self.duration=max(.10,1.875*self.knots[-1]*peak/speed)

    def segment(self,index,f):
        if self.controls is None:
            return (1-f)*self.poses[index]+f*self.poses[index+1]
        a,b,c,d=self.controls[index]
        return (1-f)**3*a+3*(1-f)**2*f*b+3*(1-f)*f*f*c+f**3*d

    def sample(self,elapsed):
        u=float(np.clip(elapsed/self.duration,0,1))
        s=(10*u**3-15*u**4+6*u**5)*self.knots[-1]
        i=int(np.clip(np.searchsorted(self.knots,s,side='right')-1,0,len(self.knots)-2))
        return self.segment(i,float(np.clip((s-self.knots[i])/(self.knots[i+1]-self.knots[i]),0,1)))


def teach_signature(settings):
    return [[c.zero,c.reversed] for c in settings]


def validate_teach(record):
    if not isinstance(record,dict) or record.get('version')!=1:
        raise RangeError('Unsupported recording format.')
    signature=record.get('calibration')
    if not isinstance(signature,list) or len(signature)!=4 or any(not isinstance(c,list) or len(c)!=2 or type(c[0]) is not int or not 0<=c[0]<=4095 or type(c[1]) is not bool for c in signature):
        raise RangeError('Recording has no valid calibration reference.')
    samples=np.asarray(record.get('samples'),float)
    if samples.ndim!=2 or samples.shape[1]!=5 or not 2<=len(samples)<=TEACH_SECONDS*TEACH_HZ+10 or not np.isfinite(samples).all():
        raise RangeError('Recording must contain timed positions for all four joints.')
    if samples[0,0]!=0 or samples[-1,0]>TEACH_SECONDS+2 or np.any(np.diff(samples[:,0])<=0) or np.any(np.abs(samples[:,1:])>360):
        raise RangeError('Recording contains invalid timestamps or angles.')
    if np.max(np.ptp(samples[:,1:],axis=0))<1/TICKS_PER_DEGREE:raise RangeError('No movement recorded.')
    return samples


def teach_extended_calibration(record,settings,native_ranges):
    """Widen software angles only to extrema witnessed in a live recording."""
    samples=validate_teach(record)[:,1:]
    if teach_signature(settings)!=record['calibration'] or len(native_ranges)!=4:
        raise RangeError('Recording calibration does not match the live arm.')
    result=[]
    for i,(c,native) in enumerate(zip(settings,native_ranges)):
        low,high=c.native_angles(native)
        observed_low,observed_high=float(samples[:,i].min()),float(samples[:,i].max())
        if observed_low<low or observed_high>high:
            raise RangeError(f'J{i+1} recording exceeds its native encoder range.')
        # No padding or rounding: retain the exact encoder-derived extrema.
        expanded=Calibration(c.zero,min(c.low,observed_low),max(c.high,observed_high),c.reversed)
        if not valid_calibration(expanded):raise RangeError(f'J{i+1} recording cannot be represented in the calibration.')
        result.append(expanded)
    return tuple(result)


def capture_teach(bus,settings,stop,publish,duration=TEACH_SECONDS):
    """Read only after verified torque release, using actual sample times."""
    bus.release_torque()
    native_ranges=tuple(bus.ranges)
    samples=[]
    origin=time.monotonic()
    first=None
    next_check=origin+1
    raw=None
    while not stop.is_set() and time.monotonic()-origin<=duration:
        started=time.monotonic()
        raw=bus.read()
        now=time.monotonic()
        if first is None:first=now
        # Hand-guided teaching may discover additional software travel, but
        # raw feedback must still be inside each servo's native encoder range.
        if len(raw)!=4 or len(native_ranges)!=4 or any(not lo<=tick<=hi for tick,(lo,hi) in zip(raw,native_ranges)):
            raise RangeError('Teaching stopped: encoder feedback passed a native servo limit. Torque remains off.')
        q=np.array([c.angle(t) for c,t in zip(settings,raw)])
        publish(q)
        if samples:
            prior=np.asarray(samples[-1][1:])
            gap=now-first-samples[-1][0]
            if gap>.5 or np.max(np.abs(q-prior))>max(12,360*gap):
                raise RangeError('Teaching stopped: encoder feedback jumped or was interrupted. Torque remains off.')
            check_tabletop(prior,q)
        elif np.min(points(q)[1:,2])<0:raise RangeError('Teaching stopped: pose crosses tabletop.')
        samples.append([now-first,*q.tolist()])
        if now>=next_check:
            if any(m.read(40)!=0 for m in bus.motors.values()):raise RuntimeError('Unexpected torque during teaching. Support the arm and switch off servo power.')
            next_check=now+1
        stop.wait(max(0,1/TEACH_HZ-(time.monotonic()-started)))
    if any(m.read(40)!=0 for m in bus.motors.values()):raise RuntimeError('Torque-off state no longer confirmed. Support the arm and switch off servo power.')
    return {'version':1,'calibration':teach_signature(settings),'samples':samples},raw


class TeachTrajectory:
    """Time-preserving monotone joint spline with a hard planned speed cap."""
    normal=None
    def __init__(self,samples,speed,rate,limits):
        samples=np.asarray(samples,float)
        self.poses=samples[:,1:].copy()
        self.knots=samples[:,0].copy()
        h=np.diff(self.knots)
        limits=np.asarray(limits)
        if np.any(self.poses<limits[:,0]) or np.any(self.poses>limits[:,1]):raise RangeError('Recording exceeds current joint limits.')
        if not math.isfinite(speed) or speed<=0 or not math.isfinite(rate) or rate<=0:raise RangeError('Choose a positive playback speed.')
        for a,b in zip(self.poses[:-1],self.poses[1:]):check_tabletop(a,b)
        slopes=np.diff(self.poses,axis=0)/h[:,None]
        tangents=np.zeros_like(self.poses)
        for i in range(1,len(self.poses)-1):
            a,b=slopes[i-1],slopes[i]
            same=a*b>0
            w1,w2=2*h[i]+h[i-1],h[i]+2*h[i-1]
            tangents[i,same]=(w1+w2)/(w1/a[same]+w2/b[same])
        self.controls=np.stack((self.poses[:-1],self.poses[:-1]+tangents[:-1]*h[:,None]/3,
                                self.poses[1:]-tangents[1:]*h[:,None]/3,self.poses[1:]),axis=1)
        # Check the actual interpolated joint curve and fall back to the
        # preflighted linear segment if this cubic is not safe.
        for i,c in enumerate(self.controls):
            if np.any(c<limits[:,0]-1e-9) or np.any(c>limits[:,1]+1e-9) or any(np.min(points(self.segment(i,f))[1:,2])<0 for f in np.linspace(0,1,17)):
                self.controls[i]=np.linspace(self.poses[i],self.poses[i+1],4)
        peak=np.max(np.abs(3*np.diff(self.controls,axis=1)/h[:,None,None]))
        self.stretch=max(1/rate,peak/speed)
        self.duration=self.knots[-1]*self.stretch

    def segment(self,i,f):
        a,b,c,d=self.controls[i]
        return (1-f)**3*a+3*(1-f)**2*f*b+3*(1-f)*f*f*c+f**3*d

    def sample(self,elapsed):
        t=np.clip(elapsed/self.stretch,0,self.knots[-1])
        i=int(np.clip(np.searchsorted(self.knots,t,side='right')-1,0,len(self.knots)-2))
        return self.segment(i,(t-self.knots[i])/(self.knots[i+1]-self.knots[i]))


def follow_line(links, settings, trajectory, speed, stop, publish, *, ignore_tracking_error=False):
    """Stream a look-ahead trajectory without stopping at intermediate poses."""
    pose=trajectory.poses[0].copy()
    if links is None:
        started=time.monotonic()
        while not stop.is_set():
            elapsed=time.monotonic()-started
            pose=trajectory.sample(elapsed)
            publish(pose)
            if elapsed>=trajectory.duration:break
            stop.wait(1/60)
        return pose

    # Round only to ticks inside both the calibration and native servo limits.
    bounds=encoder_bounds(links,settings)
    def ticks(q):
        return tuple(int(np.clip(c.ticks(angle),lo,hi)) for c,angle,(lo,hi) in zip(settings,q,bounds))
    def hold():
        links.send([(sid,t,10) for sid,t in zip(AXES,ticks(pose))])

    goal_ticks=ticks(trajectory.poses[-1])
    elapsed=0.
    prior=None
    last_goal=None
    settling=None
    try:
        while True:
            raw=links.read()
            pose=np.array([c.angle(t) for c,t in zip(settings,raw)])
            publish(pose)
            if any(t<lo-4 or t>hi+4 for t,(lo,hi) in zip(raw,bounds)):
                raise RangeError('A joint left its calibrated range during line motion.')
            if stop.is_set():
                hold()
                return pose
            now=time.monotonic()
            # Do not skip far ahead if USB latency spikes; slow the trajectory
            # clock instead, while continuing to check feedback every cycle.
            if prior is not None:
                elapsed=min(trajectory.duration,elapsed+min(.12,now-prior))
            prior=now
            expected=trajectory.sample(elapsed)
            if not ignore_tracking_error and np.max(np.abs(pose-expected))>7:
                raise RangeError('Line tracking error exceeded 7°. Motion held.')
            if trajectory.normal is not None and np.linalg.norm(tool_normal(pose)-trajectory.normal)>2*math.sin(math.radians(5)):
                raise RangeError('Face alignment error exceeded 10°. Motion held.')
            target_time=min(trajectory.duration,elapsed+LINE_LOOKAHEAD)
            target=trajectory.sample(target_time)
            check_tabletop(pose,target)
            command=ticks(target)
            if command!=last_goal:
                horizon=max(.02,target_time-elapsed)
                velocities=np.clip(np.abs(target-pose)/horizon,1,speed)
                links.send([(sid,t,float(v)) for sid,t,v in zip(AXES,command,velocities)])
                last_goal=command
            if elapsed>=trajectory.duration:
                if settling is None:settling=ArrivalWatch(dict(enumerate(goal_ticks)),raw,now,0)
                try:
                    if settling.update(raw,now):return pose
                except RangeError as exc:
                    raise RangeError(f'Line endpoint: {exc} Hold sent.') from exc
            stop.wait(.005)
    except Exception as exc:
        try:hold()
        except Exception as hold_error:
            raise RuntimeError(f'Line motion failed and hold write failed: {hold_error}') from exc
        raise


def trip(links, settings, start, goal, speed, indices, stop, publish):
    """Execute one leg. Publish encoder pose on hardware or interpolated pose in simulation."""
    raw = links.read() if links else None
    if raw is not None:
        start = np.array([c.angle(t) for c, t in zip(settings, raw)])
    target = list(start)
    for i in indices:
        target[i] = goal[i]
    def bounded(value, c):
        return max(c.low, min(c.high, value))
    limits = [(c.low, c.high) for c in settings]
    for i, (q, (lo, hi)) in enumerate(zip(target, limits)):
        if raw is not None and not lo-4/TICKS_PER_DEGREE <= start[i] <= hi+4/TICKS_PER_DEGREE:
            raise RangeError(f'J{i+1} is currently outside {lo:g}° to {hi:g}°. Check its calibrated limits.')
        # Allow uncommanded feedback within one encoder tick of a bound.
        epsilon = 0 if i in indices else 1/TICKS_PER_DEGREE
        if not lo-epsilon <= q <= hi+epsilon:
            raise RangeError(f'J{i+1} target {q:+.1f}° is outside {lo:g}° to {hi:g}°.')
    check_tabletop(start,target)
    delta = np.asarray(target)-start
    if stop.is_set():
        return np.asarray(start)
    if links is None:
        duration = np.max(np.abs(delta))/speed
        began = time.monotonic()
        pose=np.asarray(start)
        while not stop.is_set():
            fraction = min(1, (time.monotonic()-began)/max(duration, .001))
            pose = start+delta*fraction
            publish(pose)
            if fraction == 1 or stop.wait(1/60):
                return pose
        return pose

    bounds=encoder_bounds(links,settings)
    def bounded_ticks(i,angle):
        return int(np.clip(settings[i].ticks(angle),*bounds[i]))
    goals = {i: bounded_ticks(i,target[i]) for i in indices}
    distance = max(abs(goals[i]-raw[i]) for i in indices)
    duration = distance / TICKS_PER_DEGREE / speed
    def hold(joints):
        links.send([(sid,bounded_ticks(sid-1,bounded(pose[sid-1],settings[sid-1])),10) for sid in joints])
    pose=start
    if all(abs(raw[i]-value)<=ARRIVAL_TICKS for i,value in goals.items()):
        publish(pose)
        return pose
    links.send([(i+1, goals[i], max(1, speed*abs(goals[i]-raw[i])/max(1,distance))) for i in indices])
    arrival=ArrivalWatch(goals,raw,time.monotonic(),duration,small_jog=len(goals)<4)
    while True:
        try:
            raw = links.read()
        except Exception as exc:
            try:
                hold(AXES)
            except Exception:
                raise RuntimeError(f'Encoder feedback lost and hold write failed. {exc}') from exc
            raise RuntimeError(f'Encoder feedback lost. Sent hold using last readings. {exc}') from exc
        pose = np.array([c.angle(t) for c,t in zip(settings, raw)])
        publish(pose)
        exceeded = next((i for i,(q,c) in enumerate(zip(pose,settings))
                         if q < c.low-4/TICKS_PER_DEGREE or q > c.high+4/TICKS_PER_DEGREE),None)
        if exceeded is not None or stop.is_set():
            hold_indices = AXES if exceeded is not None else [i+1 for i in indices]
            hold(hold_indices)
            if exceeded is not None:
                raise RangeError(f'J{exceeded+1} read {pose[exceeded]:+.1f}° outside its calibrated limits. Hold sent.')
            return pose
        try:
            if arrival.update(raw,time.monotonic()):return pose
        except RangeError as exc:
            hold(AXES)
            raise RangeError(f'{exc} Hold sent at measured positions.') from exc
        stop.wait(.035)


# The controller chrome has its own palette. The CAD viewport uses its original
# colours and rendering code, independently of this theme.
UI_BG = '#17191d'
UI_PANEL = '#22252a'
UI_FIELD = '#191b20'
UI_BORDER = '#393d45'
UI_TEXT = '#f1f0ed'
UI_MUTED = '#a8adb5'
UI_ACCENT = '#b94050'
UI_DANGER = '#982e3c'
UI_FONT = 'Avenir Next'
UI_MONO = 'Menlo'


def install_ulna_theme(root):
    """Use a predictable cross-platform ttk theme, rather than Aqua overrides."""
    from tkinter import font
    families=set(font.families(root))
    family=UI_FONT if UI_FONT in families else font.nametofont('TkDefaultFont',root).actual('family')
    mono=UI_MONO if UI_MONO in families else font.nametofont('TkFixedFont',root).actual('family')
    style=ttk.Style(root)
    style.theme_use('clam')
    style.configure('.',background=UI_BG,foreground=UI_TEXT,font=(family,11),
                    bordercolor=UI_BORDER,lightcolor=UI_BORDER,darkcolor=UI_BORDER,
                    troughcolor=UI_FIELD,focuscolor=UI_ACCENT)
    root.configure(background=UI_BG)
    style.configure('TFrame',background=UI_BG)
    style.configure('Header.TFrame',background=UI_PANEL)
    style.configure('TLabel',background=UI_BG,foreground=UI_TEXT)
    style.configure('Muted.TLabel',foreground=UI_MUTED)
    style.configure('Brand.TLabel',background=UI_PANEL,foreground=UI_TEXT,font=(family,24,'bold'))
    style.configure('Header.TLabel',background=UI_PANEL,foreground=UI_MUTED,font=(family,11))
    style.configure('State.TLabel',background=UI_BG,foreground=UI_MUTED,font=(mono,10,'bold'))
    style.configure('Title.TLabel',font=(family,17,'bold'))
    style.configure('Data.TLabel',font=(mono,10),foreground=UI_TEXT)
    style.configure('TableHead.TLabel',font=(family,10,'bold'),foreground=UI_MUTED)
    style.configure('Warning.TLabel',foreground='#ee9c9e')
    style.configure('TLabelframe',background=UI_BG,borderwidth=1,relief='solid',bordercolor=UI_BORDER)
    style.configure('TLabelframe.Label',background=UI_BG,foreground=UI_TEXT,font=(family,12,'bold'))
    style.configure('TButton',background=UI_PANEL,foreground=UI_TEXT,borderwidth=1,
                    relief='flat',padding=(8,3),anchor='center')
    for name,bg,hover in [('TButton',UI_PANEL,'#363a42'),('Accent.TButton',UI_ACCENT,'#ce5262'),
                          ('Danger.TButton',UI_DANGER,'#bf3c4b')]:
        style.configure(name,background=bg,foreground=UI_TEXT,relief='flat')
        style.map(name,background=[('disabled','#23262b'),('pressed','#14161a'),('active',hover)],
                  foreground=[('disabled','#777d87'),('!disabled',UI_TEXT)],
                  bordercolor=[('focus','#ed8291'),('active',UI_MUTED)])
    style.configure('TEntry',fieldbackground=UI_FIELD,foreground=UI_TEXT,insertcolor=UI_TEXT,padding=(5,2))
    style.configure('TCombobox',fieldbackground=UI_FIELD,background=UI_PANEL,foreground=UI_TEXT,
                    arrowcolor=UI_MUTED,padding=(4,2),insertcolor=UI_TEXT)
    for name in ('TEntry','TCombobox'):
        style.map(name,fieldbackground=[('disabled',UI_PANEL),('readonly',UI_FIELD)],
                  foreground=[('disabled','#777d87'),('!disabled',UI_TEXT)],
                  bordercolor=[('focus','#ed8291')])
    root.option_add('*TCombobox*Listbox.background',UI_PANEL)
    root.option_add('*TCombobox*Listbox.foreground',UI_TEXT)
    root.option_add('*TCombobox*Listbox.selectBackground',UI_ACCENT)
    root.option_add('*TCombobox*Listbox.selectForeground',UI_TEXT)
    style.configure('TCheckbutton',background=UI_BG,indicatorbackground=UI_FIELD,
                    indicatordiameter=13,foreground=UI_TEXT)
    style.map('TCheckbutton',indicatorbackground=[('selected',UI_ACCENT)],
              foreground=[('disabled','#777d87')],background=[('active',UI_BG)])
    style.configure('TNotebook',background=UI_BG,borderwidth=0,tabmargins=(0,0,0,8))
    style.configure('TNotebook.Tab',background=UI_PANEL,foreground=UI_MUTED,padding=(15,10),borderwidth=1)
    style.map('TNotebook.Tab',background=[('selected',UI_ACCENT),('active','#363a42')],
              foreground=[('selected',UI_TEXT),('active',UI_TEXT)])
    style.configure('Treeview',background=UI_FIELD,fieldbackground=UI_FIELD,foreground=UI_TEXT,
                    rowheight=25,font=(mono,10))
    style.configure('Treeview.Heading',background=UI_PANEL,foreground=UI_MUTED,font=(family,10,'bold'))
    style.map('Treeview',background=[('selected',UI_ACCENT)],foreground=[('selected',UI_TEXT)])
    style.configure('TSeparator',background=UI_BORDER)
    return style


def style_slider(widget):
    widget.configure(background=UI_BG,foreground=UI_TEXT,troughcolor=UI_BORDER,
                     activebackground=UI_ACCENT,relief='flat',borderwidth=0,sliderrelief='flat')


class Panel:
    def __init__(self, root):
        self.root = root
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.line_map_pool=ThreadPoolExecutor(max_workers=1)
        self.line_map_cancel=Event()
        self.line_map_future=None
        self.line_map_key=None
        self.line_map_due=None
        self.line_map_points=()
        self.line_map_revision=0
        self.line_map_status=tk.StringVar(value='Checking line starts…')
        self.feedback = queue.SimpleQueue()
        self.job = None
        self.cancel = Event()
        self.bus = None
        self.armed = False
        self.torque_pending = False
        self.raw = (2048,)*4
        self.pose = np.zeros(4)
        self.target = None
        self.meshes = mesh_samples()
        self.last_view = None
        self.last_scene = None
        self.moving = False
        self.teaching=False
        self.teach_confirmed=False
        self.teach_record=None
        self.animation_editor=None
        self.teach_preview=None
        self.teach_revision=0
        self.teach_rate=tk.StringVar(value='1×')
        self.teach_repeat=tk.BooleanVar(value=False)
        self.teach_status=tk.StringVar(value='Connect USB to teach by hand.')
        self.settings = None
        self.azimuth, self.elevation = -35., 22.
        self.drag = None
        self.orbiting = False
        self.ports = tk.StringVar()
        self.speed = tk.StringVar(value='10')
        self.joint = tk.StringVar(value=JOINTS[1])
        self.step = tk.StringVar(value='1')
        self.xyz = [tk.StringVar(value=str(value)) for value in (100,0,220)]
        self.slice_height = tk.IntVar(value=200)
        self.line_axis = tk.StringVar(value=LINE_AXES[0])
        self.line_length = tk.StringVar(value='20')
        self.line_repeat = tk.BooleanVar(value=False)
        self.ignore_line_tracking_error = tk.BooleanVar(value=False)
        self.line_mode = tk.StringVar(value='Centre')
        self.line_path = None
        self.line_normal = None
        self.path_draw = tk.BooleanVar(value=False)
        self.path_repeat = tk.BooleanVar(value=False)
        self.path_vertices = []
        self.path_revision = 0
        self.path_pool=ThreadPoolExecutor(max_workers=1)
        self.path_cancel=Event()
        self.path_future=None
        self.path_due=None
        self.path_key=None
        self.path_poses=None
        self.path_preview=None
        self.path_status = tk.StringVar(value='Draw on the slice; change Z to add depth.')
        self.wave_ends = [tk.StringVar(value=value) for value in ('-10','10')]
        self.snake_ends = [tk.StringVar(value=value) for value in ('-10','10','10','-10')]
        self.status = tk.StringVar(value='Simulation ready. Connect USB to calibrate the physical arm.')
        self.entries = []
        try:
            saved=load_calibration()
            calibration_warning=None
        except (ValueError,TypeError,OSError) as exc:
            saved=None
            calibration_warning=f'Could not load saved calibration: {exc}. Check zeros before enabling torque.'
        self.locked = []
        root.title('ULNA Compact · Control Studio')
        root.geometry('1280x780')
        root.minsize(1160,720)
        root.protocol('WM_DELETE_WINDOW',self.close)
        install_ulna_theme(root)
        header=ttk.Frame(root,style='Header.TFrame',padding=(14,6))
        header.pack(fill='x')
        brand=ttk.Frame(header,style='Header.TFrame')
        brand.pack(side='left')
        ttk.Label(brand,text='ULNA',style='Brand.TLabel').pack(side='left')
        ttk.Label(brand,text='COMPACT / CONTROL STUDIO',style='Header.TLabel').pack(side='left',padx=(14,0))
        self.stop_button=self.button(header,'Stop and hold',self.stop,lock=False,style='Danger.TButton',side='right')
        self.arm_button=self.button(header,'Enable torque',self.enable,style='Accent.TButton',side='right')
        ttk.Separator(root).pack(fill='x')
        busrow=ttk.Frame(root,padding=(14,6))
        busrow.pack(fill='x')
        ttk.Label(busrow,text='USB adapter',style='Muted.TLabel').pack(side='left',padx=(0,8))
        self.port_box=ttk.Combobox(busrow,textvariable=self.ports,width=33)
        self.port_box.pack(side='left',padx=(0,4))
        self.button(busrow,'Scan',self.scan)
        self.connect_button=self.button(busrow,'Connect',self.connect,style='Accent.TButton')
        self.diagnose_button=self.button(busrow,'Diagnose',self.diagnose)
        self.mode_status=ttk.Label(busrow,text='SIMULATION',style='State.TLabel')
        self.mode_status.pack(side='right')
        ttk.Separator(root).pack(fill='x')
        statusbar=ttk.Frame(root,padding=(14,6))
        statusbar.pack(side='bottom',fill='x')
        ttk.Label(statusbar,text='STATUS',style='TableHead.TLabel').pack(side='left',padx=(0,12))
        status_label=ttk.Label(statusbar,textvariable=self.status,style='Muted.TLabel',wraplength=950)
        status_label.pack(side='left',fill='x',expand=True)
        statusbar.bind('<Configure>',lambda event:status_label.configure(wraplength=max(200,event.width-100)))
        ttk.Separator(root).pack(side='bottom',fill='x')
        body=ttk.Frame(root,padding=(14,8,14,6))
        body.pack(fill='both',expand=True)
        left=ttk.Frame(body)
        left.pack(side='left',fill='y',padx=(0,12))
        outer=ttk.Frame(body)
        outer.pack(side='left',fill='both',expand=True)
        cal = ttk.LabelFrame(left,text='Joint calibration · degrees from encoder zero',padding=5)
        cal.pack(fill='x',pady=(4,0))
        for column,label in enumerate(('Joint','Encoder','Zero','Min °','Max °','Rev.','','Usable °')):
            ttk.Label(cal,text=label,style='TableHead.TLabel').grid(row=0,column=column,padx=2)
        self.readouts=[]
        self.limit_readouts=[]
        for i,name in enumerate(JOINTS):
            ttk.Label(cal,text=name).grid(row=i+1,column=0,sticky='w')
            readout=tk.StringVar(value='2048')
            self.readouts.append(readout)
            ttk.Label(cal,textvariable=readout,style='Data.TLabel').grid(row=i+1,column=1)
            c=saved[i] if saved is not None else Calibration(2048,*DEFAULT_LIMITS[i],False)
            values=(tk.StringVar(value=str(c.zero)),tk.StringVar(value=str(c.low)),tk.StringVar(value=str(c.high)),tk.BooleanVar(value=c.reversed))
            self.entries.append(values)
            for col,value in enumerate(values[:3],2):
                entry=ttk.Entry(cal,textvariable=value,width=5)
                entry.grid(row=i+1,column=col,padx=2,pady=1)
                self.locked.append(entry)
            item=ttk.Checkbutton(cal,variable=values[3])
            item.grid(row=i+1,column=5)
            self.locked.append(item)
            item=ttk.Button(cal,text='Zero here',width=8,command=lambda i=i:self.zero(i))
            item.grid(row=i+1,column=6)
            self.locked.append(item)
            usable=tk.StringVar(value='')
            self.limit_readouts.append(usable)
            ttk.Label(cal,textvariable=usable,width=16,anchor='e',style='Data.TLabel').grid(row=i+1,column=7,padx=2)
        row=ttk.Frame(cal)
        row.grid(row=5,columnspan=8,sticky='w',pady=1)
        self.button(row,'Read positions',self.refresh)
        self.button(row,'Zero all here',lambda:self.zero(None))
        self.centre_button=self.button(row,'Centre J3 encoder',self.centre_j3)
        self.save_button=self.button(row,'Save calibration',self.save_current_calibration)
        ttk.Label(cal,text='Torque off only · hold stationary',style='Warning.TLabel').grid(row=7,columnspan=8,sticky='w',pady=(2,1))
        ttk.Label(cal,text='* Usable range limited by servo encoder bounds.',wraplength=470,style='Muted.TLabel').grid(row=8,columnspan=8,sticky='w')
        control=ttk.LabelFrame(left,text='Manual movement',padding=5)
        control.pack(fill='x',pady=(4,0))
        row=ttk.Frame(control)
        row.pack(fill='x',pady=1)
        ttk.Label(row,text='Speed (°/s)').pack(side='left')
        self.combo(row,self.speed,SPEEDS,5)
        self.button(row,'Move to zero',self.move_zero)
        row=ttk.Frame(control)
        row.pack(fill='x',pady=1)
        for axis,var in zip('XYZ',self.xyz):
            ttk.Label(row,text=axis).pack(side='left',padx=3)
            entry=ttk.Entry(row,textvariable=var,width=6)
            entry.pack(side='left')
            self.locked.append(entry)
        self.button(row,'Go to XYZ',self.cartesian,style='Accent.TButton')
        row=ttk.Frame(control)
        row.pack(fill='x',pady=1)
        self.combo(row,self.joint,JOINTS,11)
        self.combo(row,self.step,STEPS,4)
        self.button(row,'− Step',lambda:self.jog(-1))
        self.button(row,'+ Step',lambda:self.jog(1))
        row=ttk.Frame(control)
        row.pack(fill='x',pady=1)
        for label,var in zip(('Wave A °','Wave B °'),self.wave_ends):
            ttk.Label(row,text=label).pack(side='left',padx=3)
            entry=ttk.Entry(row,textvariable=var,width=6)
            entry.pack(side='left')
            self.locked.append(entry)
        self.button(row,'Start Wave',self.wave)
        row=ttk.Frame(control)
        row.pack(fill='x',pady=1)
        for label,a,b in zip(('Snake J2 A/B','J3 A/B'),self.snake_ends[::2],self.snake_ends[1::2]):
            ttk.Label(row,text=label).pack(side='left',padx=3)
            for value in (a,b):
                entry=ttk.Entry(row,textvariable=value,width=4)
                entry.pack(side='left')
                self.locked.append(entry)
        self.button(row,'Start Snake',self.snake)
        line = ttk.LabelFrame(left,text='Straight line',padding=5)
        line.pack(fill='x',pady=(5,0))
        row=ttk.Frame(line)
        row.pack(fill='x',pady=1)
        self.combo(row,self.line_axis,LINE_AXES,13)
        ttk.Label(row,text='Length (mm)').pack(side='left',padx=2)
        length_entry=ttk.Entry(row,textvariable=self.line_length,width=6)
        length_entry.pack(side='left')
        self.locked.append(length_entry)
        repeat=ttk.Checkbutton(row,text='Repeat',variable=self.line_repeat)
        repeat.pack(side='left',padx=4)
        self.locked.append(repeat)
        row=ttk.Frame(line)
        row.pack(fill='x',pady=1)
        ttk.Label(row,text='Mode').pack(side='left')
        self.combo(row,self.line_mode,('Centre','Face'),8)
        ttk.Label(row,text='Face keeps flange parallel to line').pack(side='left',padx=2)
        row=ttk.Frame(line)
        row.pack(fill='x',pady=1)
        self.button(row,'Use tool as start',self.line_from_tool)
        self.button(row,'Plot line',self.plot_line)
        self.run_line_button=self.button(row,'Run line',self.run_line,style='Accent.TButton')
        ignore_tracking=ttk.Checkbutton(line,text='Ignore 7° line tracking error',variable=self.ignore_line_tracking_error)
        ignore_tracking.pack(anchor='w',pady=(3,0))
        self.locked.append(ignore_tracking)
        ttk.Label(line,text='Start = XYZ above (or click the slice). Signed length sets direction.',wraplength=455,style='Muted.TLabel').pack(anchor='w',pady=(4,0))
        viewport=ttk.Frame(outer)
        tools=ttk.Frame(outer)
        tools.pack(side='bottom',fill='x')
        viewport.pack(fill='both',expand=True)
        self.canvas_hint=ttk.Label(viewport,style='Muted.TLabel',text='Drag to orbit · Click the slice or a red line-start marker')
        self.canvas_hint.pack(anchor='w',pady=(0,4))
        self.canvas=tk.Canvas(viewport,background='#f1f4f8',highlightthickness=0)
        self.canvas.pack(fill='both',expand=True)
        row=ttk.Frame(tools)
        row.pack(fill='x',pady=(6,0))
        ttk.Label(row,text='Target Z (mm)').pack(side='left')
        height_slider=tk.Scale(row,variable=self.slice_height,from_=0,to=SHOULDER+REACH,
                               orient='horizontal',resolution=1,highlightthickness=0)
        style_slider(height_slider)
        height_slider.pack(side='left',fill='x',expand=True,padx=8)
        self.locked.append(height_slider)
        self.pick_move=ttk.Button(row,text='Move here',command=self.cartesian,style='Accent.TButton')
        self.pick_move.pack(side='right')
        path=ttk.LabelFrame(tools,text='3D path',padding=5)
        path.pack(fill='x',pady=(4,0))
        row=ttk.Frame(path)
        row.pack(fill='x',pady=1)
        toggle=ttk.Checkbutton(row,text='Draw path',variable=self.path_draw,command=self.toggle_path)
        toggle.pack(side='left',padx=2)
        self.locked.append(toggle)
        self.button(row,'Start at tool',self.path_from_tool)
        self.undo_path_button=self.button(row,'Undo',self.undo_path)
        self.clear_path_button=self.button(row,'Clear',self.clear_path)
        self.run_path_button=self.button(row,'Run path',self.run_path,style='Accent.TButton')
        repeat=ttk.Checkbutton(row,text='Repeat',variable=self.path_repeat)
        repeat.pack(side='left',padx=4)
        self.locked.append(repeat)
        ttk.Label(path,textvariable=self.path_status,wraplength=455,style='Muted.TLabel').pack(anchor='w',pady=(6,0))
        teach=ttk.LabelFrame(tools,text='Teach & replay',padding=5)
        teach.pack(fill='x',pady=(5,0))
        row=ttk.Frame(teach)
        row.pack(fill='x',pady=1)
        self.teach_button=self.button(row,'Start teaching',self.start_teach,lock=False)
        self.play_teach_button=self.button(row,'Replay',self.replay_teach,style='Accent.TButton')
        self.save_teach_button=self.button(row,'Save…',self.save_teach)
        self.button(row,'Load…',self.load_teach)
        row=ttk.Frame(teach)
        row.pack(fill='x',pady=1)
        ttk.Label(row,text='Playback').pack(side='left')
        self.combo(row,self.teach_rate,('0.5×','1×','2×'),6)
        repeat=ttk.Checkbutton(row,text='Repeat ↔',variable=self.teach_repeat)
        repeat.pack(side='left',padx=4)
        self.locked.append(repeat)
        self.button(row,'Animations…',self.open_animations,lock=False)
        ttk.Label(teach,textvariable=self.teach_status,wraplength=455,style='Muted.TLabel').pack(anchor='w',pady=(6,0))
        ttk.Label(tools,text='Blue · maximum extension    Teal · estimated point reach',style='Muted.TLabel').pack(anchor='w',pady=(5,0))
        ttk.Label(tools,textvariable=self.line_map_status,style='Warning.TLabel').pack(anchor='w')
        self.coords=tk.StringVar()
        ttk.Label(tools,textvariable=self.coords,style='Data.TLabel').pack(anchor='w',pady=(6,0))
        self.canvas.bind('<Configure>',lambda _:self.draw())
        self.canvas.bind('<ButtonPress-1>',self.start_orbit)
        self.canvas.bind('<B1-Motion>',self.orbit)
        self.canvas.bind('<ButtonRelease-1>',self.pick_target)
        for value in self.xyz:
            value.trace_add('write',self.clear_preview)
        self.slice_height.trace_add('write',self.clear_target)
        for value in (self.line_axis,self.line_length,self.line_mode,*(v for entry in self.entries for v in entry)):
            value.trace_add('write',self.clear_line)
        self.scan()
        if calibration_warning:self.status.set(calibration_warning)
        elif saved is not None:self.status.set('Saved joint calibration loaded. Connect and verify the physical zero before enabling torque.')
        self.states()
        root.after(40,self.poll_feedback)

    def button(self, parent, label, command, lock=True, style='TButton', side='left'):
        widget=ttk.Button(parent,text=label,command=command,style=style)
        widget.pack(side=side,padx=2)
        if lock:self.locked.append(widget)
        return widget

    def combo(self,parent,var,choices,width):
        widget=ttk.Combobox(parent,textvariable=var,values=choices,width=width,state='readonly')
        widget.pack(side='left',padx=4)
        self.locked.append(widget)

    def scan(self):
        from serial.tools.list_ports import comports
        try:
            ports=adapter_ports(comports())
        except OSError as exc:
            self.status.set(f'USB scan failed: {exc}')
            return
        self.port_box['values']=ports
        if self.bus:return
        if self.ports.get() not in ports:self.ports.set('')
        if len(ports)==1:self.ports.set(ports[0])
        if not ports:
            self.status.set('No USB motor adapter detected by macOS. Reconnect its USB cable, then Scan again.')
        elif len(ports)==1:
            self.status.set(f'Found adapter: {ports[0]}. Press Connect.')
        else:
            self.status.set(f'Found {len(ports)} serial adapters. Select the ULNA adapter, then Connect.')

    def diagnose(self):
        if self.bus or self.job is not None:return
        device=self.ports.get().strip()
        if not device:self.status.set('Select a USB adapter before diagnosing.');return
        self.status.set('Read-only scan of servo IDs 1–16 at 1 Mbps…')
        def done(result):
            replies,failures=result
            report=servo_diagnostic_message(replies,failures)
            self.status.set('Servo IDs responding: '+(', '.join(str(sid) for sid in sorted(replies)) or 'none')+'. No motor settings changed.')
            messagebox.showinfo('ULNA bus diagnosis',report,parent=self.root)
        self.submit(lambda:diagnose_servo_bus(device),done)

    def states(self):
        busy=self.job is not None
        mode=('TORQUE UNCERTAIN' if self.torque_pending else 'TEACHING · TORQUE OFF' if self.teaching else
              'SIMULATION · MOVING' if not self.bus and self.moving else 'SIMULATION' if not self.bus else
              'HARDWARE · MOVING' if self.moving else 'HARDWARE · TORQUE ON' if self.armed else 'HARDWARE · TORQUE OFF')
        self.mode_status.configure(text=mode,style='Warning.TLabel' if self.torque_pending else 'State.TLabel')
        for widget in self.locked:
            normal='readonly' if isinstance(widget,ttk.Combobox) else 'normal'
            widget.configure(state='disabled' if busy else normal)
        self.port_box.configure(state='disabled' if busy or self.bus else 'normal')
        self.arm_button.configure(state='normal' if self.bus and not self.armed and not busy and not self.torque_pending else 'disabled')
        self.centre_button.configure(state='normal' if self.bus and not self.armed and not busy and not self.torque_pending else 'disabled')
        self.save_button.configure(state='normal' if not self.armed and not busy and not self.torque_pending else 'disabled')
        self.connect_button.configure(text='Disconnect' if self.bus else 'Connect')
        self.diagnose_button.configure(state='normal' if not busy and not self.bus else 'disabled')
        self.stop_button.configure(state='normal' if self.moving else 'disabled')
        self.teach_button.configure(text='Stop teaching' if self.teaching else 'Start teaching',state='normal' if self.teaching or (self.bus and not busy and not self.torque_pending) else 'disabled')
        self.play_teach_button.configure(state='normal' if self.teach_record is not None and not busy and not self.torque_pending and (not self.bus or self.armed) else 'disabled')
        self.save_teach_button.configure(state='normal' if self.teach_record is not None and not busy else 'disabled')
        self.pick_move.configure(state='normal' if self.target is not None and not busy and not self.path_draw.get() else 'disabled')
        self.run_line_button.configure(state='normal' if self.line_path is not None and not busy else 'disabled')
        self.run_path_button.configure(state='normal' if self.path_poses is not None and len(self.path_poses)>=2 and np.any(np.abs(np.diff(self.path_poses,axis=0))>1e-8) and not busy else 'disabled')
        for widget in (self.undo_path_button,self.clear_path_button):
            widget.configure(state='normal' if self.path_vertices and not busy else 'disabled')
        self.update_limit_readouts()
        if self.animation_editor is not None:self.animation_editor.refresh_run()

    def requested_calibration(self,index):
        zero,lo,hi,reverse=self.entries[index]
        c=Calibration(int(zero.get()),float(lo.get()),float(hi.get()),reverse.get())
        if not valid_calibration(c):
            raise RangeError(f'Check J{index+1} zero and min/max values.')
        return c

    def update_limit_readouts(self):
        for i,label in enumerate(self.limit_readouts):
            try:
                requested=self.requested_calibration(i)
                effective=requested.effective(self.bus.ranges[i] if self.bus else None)
                marker=' *' if effective!=requested else ''
                value=f'{effective.low:+.1f} to {effective.high:+.1f}{marker}' if effective.low<effective.high else 'No travel'
            except ValueError:value='—'
            if label.get()!=value:label.set(value)

    def describe_limit(self,index,calibration,sign):
        return limit_message(index,self.requested_calibration(index),calibration,sign,self.bus.ranges[index] if self.bus else None)

    def configure(self, raw=None):
        values=[]
        for i in range(len(self.entries)):
            c=self.requested_calibration(i)
            if self.bus:
                c=c.effective(self.bus.ranges[i])
                if c.low>=c.high:
                    raise RangeError(f'J{i+1} has no travel inside the requested limits.')
                if raw is not None and not c.low <= c.angle(raw[i]) <= c.high:
                    raise RangeError(f'J{i+1} is currently outside the requested range.')
            values.append(c)
        return tuple(values)

    def show_raw(self, raw):
        self.raw=raw
        for label,ticks in zip(self.readouts,raw):label.set(str(ticks))
        try:
            settings=self.configure()
        except ValueError:
            return
        if self.bus:
            self.pose=np.array([c.angle(t) for c,t in zip(settings,raw)])
        self.draw()

    def refresh(self):
        if self.bus:self.submit(self.bus.read,self.show_raw)

    def zero(self, index):
        if self.armed:
            self.status.set('Disconnect before changing the encoder zero.')
            return
        def apply(raw):
            for i in range(4) if index is None else [index]:
                self.entries[i][0].set(str(raw[i]))
            self.show_raw(raw)
            if self.bus:self.save_current_calibration('Zero captured and saved. Match the straight-up CAD reference before using XYZ.')
            else:self.status.set('Simulation zero captured; physical calibration was not saved.')
        if self.bus:self.submit(self.bus.read,apply)
        else:apply(self.raw)

    def save_current_calibration(self,message='Calibration saved. It will load automatically next launch.'):
        if self.armed or self.torque_pending:
            self.status.set('Release torque before saving calibration.');return
        try:save_calibration(tuple(self.requested_calibration(i) for i in range(4)))
        except (ValueError,OSError) as exc:
            self.status.set(f'Could not save calibration: {exc}');return
        self.status.set(message)

    def centre_j3(self):
        if not self.bus or self.armed or self.torque_pending:return
        try:calibration=self.requested_calibration(2)
        except ValueError as exc:
            self.status.set(str(exc));return
        if not messagebox.askokcancel('Centre J3 servo encoder',
                'Support the arm and keep J3 stationary. All motors must be torque-off. Keep the existing saved Zero value.\n\n'
                'This sets the current encoder position to 2048, shifts the saved zero by the same amount, and preserves the physical reference without commanding movement. Continue?'):
            return
        bus=self.bus
        def done(result):
            raw,new_zero=result
            self.entries[2][0].set(str(new_zero))
            self.entries[2][2].set('180')
            self.show_raw(raw)
            c=self.requested_calibration(2)
            low,high=c.native_angles(bus.ranges[2])
            self.save_current_calibration(f'J3 encoder centred. Saved physical zero {new_zero}. Native range {low:+.2f}° to {high:+.2f}°. Torque remains off.')
        def failed(exc):
            if bus.arm_stage is not None:
                self.torque_pending=True
                bus.arm_stage=None
            self.status.set(str(exc))
        self.submit(lambda:bus.centre_servo(3,calibration),done,failed)

    def connect(self):
        if self.bus:
            self.disconnect()
            return
        port=self.ports.get().strip()
        if not port:
            self.status.set('Select a USB port.')
            return
        def connected(bus):
            self.bus=bus
            self.show_raw(tuple(m.zero for m in bus.motors.values()))
            self.status.set('Four servos connected. Set zeros, direction and limits, then enable torque.')
        self.submit(lambda: CompactBus(port),connected)

    def enable(self):
        try:
            settings=self.configure(self.raw)
        except ValueError as exc:
            self.status.set(str(exc))
            return
        def arm():
            self.bus.arm_stage='reading encoder positions before torque enable'
            raw=self.bus.read()
            if any(not c.low <= c.angle(t) <= c.high for c,t in zip(settings,raw)):
                raise RangeError('A joint is outside its requested range. Read positions and check calibration.')
            self.bus.arm(raw)
            return raw
        def ready(raw):
            self.settings=settings
            self.torque_pending=False
            self.armed=True
            self.show_raw(raw)
            self.status.set('Torque enabled. The 3D arm follows encoder readings.')
        def failed(exc):
            self.torque_pending=any(m.touched for m in self.bus.motors.values())
            stage=self.bus.arm_stage
            self.bus.arm_stage=None
            self.status.set(f'{stage}: {exc}' if stage else str(exc))
        self.submit(arm,ready,failed)

    def disconnect(self, exiting=False):
        if not messagebox.askokcancel(
            'Release arm torque','Support the arm before releasing torque on all four joints.'
        ):return
        def disconnected(_):
            self.bus=None
            self.armed=False
            self.torque_pending=False
            self.settings=None
            if exiting:self.exit()
            else:self.status.set('Disconnected. Torque confirmed off on all four joints.')
        def failed(exc):
            self.bus=None
            self.armed=False
            self.torque_pending=False
            self.settings=None
            self.status.set(str(exc))
        self.submit(self.bus.close,disconnected,failed)

    def submit(self, work, done, failed=None):
        self.job=self.pool.submit(work)
        self.states()
        def finish():
            if not self.job.done():
                self.root.after(40,finish)
                return
            job,self.job=self.job,None
            try:
                result=job.result()
            except Exception as exc:
                if usb_connection_lost(exc):self.lost_usb(exc)
                elif failed:failed(exc)
                else:self.status.set(str(exc))
            else:
                done(result)
            if not getattr(self,'closed',False):self.states()
        self.root.after(40,finish)

    def lost_usb(self,exc):
        """Discard only a dead local handle; never assume torque was released."""
        bus=self.bus
        stage=bus.arm_stage if bus else None
        if bus:
            try:bus.leader.close_port()
            except Exception:pass
        self.bus=None
        self.armed=False
        self.torque_pending=False
        self.settings=None
        self.moving=False
        if self.teaching:self.teach_status.set('Teaching interrupted · USB lost')
        self.teaching=False
        self.cancel.set()
        self.scan()
        context=f' while {stage}' if stage else ''
        self.status.set(f'USB connection lost{context}. Torque state unknown. Support the arm, switch off servo power, reconnect USB, then Scan and Connect. ({exc})')

    def poll_feedback(self):
        changed=False
        try:
            while True:
                self.pose=self.feedback.get_nowait()
                changed=True
        except queue.Empty:
            pass
        if changed and self.bus and (self.armed or self.teaching) and self.settings:
            self.raw=tuple(c.ticks(q) for c,q in zip(self.settings,self.pose))
            for label,t in zip(self.readouts,self.raw):label.set(str(t))
            if self.teaching and not self.teach_confirmed:
                self.teach_confirmed=True
                self.status.set('Torque off confirmed. Support the arm and guide it by hand. Press Stop teaching when done.')
        self.update_line_map()
        self.update_path_preview()
        self.draw()
        self.root.after(16 if self.moving else 40,self.poll_feedback)

    def update_line_map(self):
        if self.path_draw.get():
            if self.line_map_key is not None:self.invalidate_line_map()
            self.line_map_status.set('Red line starts hidden while drawing a path.')
            return
        if self.moving:
            if self.line_map_key is not None:
                self.invalidate_line_map()
                self.line_map_status.set('Red line starts pause during motion.')
            return
        if self.job is not None:return
        try:
            limits=tuple((c.low,c.high) for c in self.configure())
            height=self.slice_height.get()
            axis=self.line_axis.get()
            length=float(self.line_length.get())
            mode=self.line_mode.get()
            line_waypoints((0,0,height),axis,length)
        except ValueError as exc:
            if self.line_map_key is not None:self.invalidate_line_map()
            self.line_map_status.set(f'Line starts unavailable: {exc}')
            return
        current=tuple(float(q) for q in self.pose)
        key=(height,axis,length,mode,limits,current)
        if key!=self.line_map_key:
            self.invalidate_line_map()
            self.line_map_key=key
            self.line_map_due=time.monotonic()+.18
            self.line_map_status.set(f'Checking {abs(length):g} mm line starts…')
        if self.line_map_due is not None and time.monotonic()>=self.line_map_due:
            self.line_map_due=None
            self.line_map_future=self.line_map_pool.submit(sample_line_starts,height,axis,length,mode,current,limits,self.line_map_cancel)
        if self.line_map_future is not None and self.line_map_future.done():
            future,self.line_map_future=self.line_map_future,None
            try:self.line_map_points=future.result()
            except Exception as exc:
                self.line_map_status.set(f'Line start scan failed: {exc}')
                return
            self.line_map_revision+=1
            if self.line_map_points:
                self.line_map_status.set(f'Red · valid {abs(length):g} mm line starts at Z={height} mm (sampled)')
            else:
                self.line_map_status.set(f'No valid {abs(length):g} mm starts sampled at Z={height} mm.')

    def invalidate_line_map(self):
        self.line_map_cancel.set()
        if self.line_map_future is not None:self.line_map_future.cancel()
        self.line_map_cancel=Event()
        self.line_map_future=None
        self.line_map_due=None
        self.line_map_key=None
        self.line_map_points=()
        self.line_map_revision+=1

    def motion(self, make_targets, indices, repeating=False, line=False, normal=None, completion=None, trajectory_name='Line',trajectory_factory=None,*,ignore_tracking_error=False):
        if self.job is not None:
            self.status.set('Stop the current movement before starting another.')
            return
        if self.torque_pending:
            self.status.set('Reconnect and check the servos before moving again.')
            return
        if self.bus and not self.armed:
            self.status.set('Enable torque after calibrating before moving the physical arm.')
            return
        try:
            calibration=self.configure(self.raw if self.bus and not self.armed else None)
            if self.bus and any((c.zero,c.reversed)!=(s.zero,s.reversed)
                                for c,s in zip(calibration,self.settings)):
                raise RangeError('Encoder zero or direction changed. Reconnect before moving again.')
            speed=float(self.speed.get())
            if not math.isfinite(speed) or speed<=0:
                raise RangeError('Choose a positive speed.')
            start=self.pose.copy()
            targets=make_targets(start,calibration)
            for target in targets:
                for i in indices:
                    if not calibration[i].low <= target[i] <= calibration[i].high:
                        raise RangeError(self.describe_limit(i,calibration[i],1 if target[i]>calibration[i].high else -1))
        except ValueError as exc:
            self.status.set(str(exc))
            return
        self.cancel=Event()
        self.moving=True
        stop=self.cancel
        bus=self.bus
        line_speed=speed
        self.status.set(f'Following {trajectory_name.lower()} · up to {speed:g}°/s (approaching start first).' if line else 'Wave running.' if repeating else 'Moving to target.')
        def run():
            pose=start
            run_targets=targets
            if line and bus:
                # Revalidate against fresh encoder feedback before the first command.
                pose=np.array([c.angle(t) for c,t in zip(calibration,bus.read())])
                run_targets=make_targets(pose,calibration)
            if line:
                limits=[(c.low,c.high) for c in calibration]
                forward=trajectory_factory(run_targets,line_speed,limits,False) if trajectory_factory else LineTrajectory(run_targets,line_speed,limits,normal)
                reverse=(trajectory_factory(run_targets[::-1],line_speed,limits,True) if trajectory_factory else LineTrajectory(run_targets[::-1],line_speed,limits,normal)) if repeating else None
                if stop.is_set():return pose
                try:
                    pose=trip(bus,calibration,pose,forward.poses[0],line_speed,indices,stop,self.feedback.put)
                except RangeError as exc:
                    raise RangeError(f'Approaching {trajectory_name.lower()} start: {exc}') from exc
                while not stop.is_set():
                    pose=follow_line(bus,calibration,forward,line_speed,stop,self.feedback.put,
                                     ignore_tracking_error=ignore_tracking_error)
                    if not repeating or stop.is_set():break
                    pose=follow_line(bus,calibration,reverse,line_speed,stop,self.feedback.put,
                                     ignore_tracking_error=ignore_tracking_error)
                return pose
            while not stop.is_set():
                for target in run_targets:
                    if stop.is_set():break
                    pose=trip(bus,calibration,pose,target,speed,indices,stop,self.feedback.put)
                if not repeating:break
                stop.wait(.06)
            return pose
        def done(pose):
            self.moving=False
            self.pose=pose
            self.draw()
            self.status.set('Stopped.' if stop.is_set() else completion(pose,calibration) if completion else f'{trajectory_name} complete.' if line else 'Target reached.')
        def failed(exc):
            self.moving=False
            if bus and not isinstance(exc,RangeError):
                self.torque_pending=True
            self.status.set(str(exc))
        self.submit(run,done,failed)

    def cartesian(self):
        def make_targets(start,settings):
            target=self.target if self.target is not None else np.array([float(v.get()) for v in self.xyz])
            goal=solve_xyz(target,start,[(c.low,c.high) for c in settings])
            self.target=target
            return [goal]
        self.motion(make_targets,range(4))

    def move_zero(self):
        self.target=None
        self.motion(lambda start,settings:[np.zeros(4)],range(4),
                    completion=lambda pose,settings:'Returned to calibrated zero.')

    def line_from_tool(self):
        origin=points(self.pose)[-1]
        for var, coordinate in zip(self.xyz, origin):
            var.set(f'{coordinate:.6f}')
        self.target=origin
        self.states()
        self.status.set('Tool centre set as line start. Choose an axis and length, then Plot line.')

    def clear_line(self,*_):
        self.line_path=None
        self.line_normal=None
        self.states()

    def plot_line(self):
        self.clear_line()
        try:
            origin=self.target if self.target is not None else [float(v.get()) for v in self.xyz]
            path=line_waypoints(origin,self.line_axis.get(),float(self.line_length.get()))
            settings=self.configure()
            limits=[(c.low,c.high) for c in settings]
            normal=None
            if self.line_mode.get()=='Face':
                normal,poses=face_line_plan(path,self.pose,limits)
            else:
                poses=plan_line(path,self.pose,limits)
            LineTrajectory(poses,float(self.speed.get()),limits,normal)
        except ValueError as exc:
            self.status.set(str(exc))
            self.draw()
            return
        self.line_path=path
        self.line_normal=normal
        self.status.set(f'{self.line_mode.get()} line ready · {abs(float(self.line_length.get())):g} mm · Run line to approach A, then follow to B.')
        self.states()
        self.draw()

    def run_line(self):
        if self.line_path is None:return
        path=self.line_path.copy()
        normal=None if self.line_normal is None else self.line_normal.copy()
        repeating=self.line_repeat.get()
        ignore_tracking_error=self.ignore_line_tracking_error.get()
        if self.bus and self.armed and self.job is None and ignore_tracking_error and not messagebox.askokcancel(
            'Run without line tracking check?',
            'The arm will not stop just because it falls more than 7° behind the planned line. '
            'Clear the workspace and keep Stop and hold within reach.',
        ):return
        def make_targets(start,settings):
            return plan_line(path,start,[(c.low,c.high) for c in settings],normal)
        self.motion(make_targets,range(4),repeating=repeating,line=True,normal=normal,
                    ignore_tracking_error=ignore_tracking_error)

    def set_teach_record(self,record,name='New recording'):
        samples=validate_teach(record)
        self.teach_record=record
        self.teach_preview=np.array([points(q)[-1] for q in samples[:,1:]])
        self.teach_revision+=1
        self.teach_status.set(f'{name} · {samples[-1,0]:.1f} s · {len(samples)} samples')
        self.states()
        self.draw()

    def start_teach(self):
        if self.teaching:
            self.cancel.set()
            self.status.set('Finishing recording · torque stays off.')
            return
        if not self.bus or self.job is not None or self.torque_pending:return
        try:
            settings=self.configure()
            requested=tuple(self.requested_calibration(i) for i in range(4))
        except ValueError as exc:self.status.set(str(exc));return
        if not messagebox.askokcancel('Teach ULNA — release torque',
              'All four joints will become unpowered and the arm may fall under its own weight. Support the arm before continuing. Move it gently by hand without forcing joints.\n\nA successful recording extends software limits to the observed positions, but native servo limits remain unchanged. Stop teaching leaves torque off. Enable torque manually before replay.'):
            return
        bus=self.bus
        self.cancel=Event()
        stop=self.cancel
        self.teaching=True
        self.teach_confirmed=False
        # Do not mistake queued feedback from a prior move for a confirmed
        # torque-off recording sample.
        while True:
            try:self.feedback.get_nowait()
            except queue.Empty:break
        self.armed=False
        self.torque_pending=True
        self.settings=settings
        self.invalidate_line_map()
        self.status.set('Teaching: releasing torque, then reading encoders. Support the arm.')
        self.teach_status.set('Recording · max 120 s · Stop teaching to finish')
        def done(result):
            record,raw=result
            self.teaching=False
            self.torque_pending=False
            self.settings=None
            if raw is not None:self.show_raw(raw)
            try:
                expanded=teach_extended_calibration(record,requested,bus.ranges)
                self.set_teach_record(record)
            except (ValueError,TypeError) as exc:
                self.teach_status.set('Previous recording retained.' if self.teach_record else 'No movement recorded.')
                self.status.set(f'{exc} Torque remains off.')
                return
            changed=[]
            for i,(old,new) in enumerate(zip(requested,expanded)):
                if old!=new:
                    self.entries[i][1].set(str(new.low))
                    self.entries[i][2].set(str(new.high))
                    changed.append(f'J{i+1} {new.low:+.2f}° to {new.high:+.2f}°')
            if changed:
                message='Bounds extended: '+', '.join(changed)+'. Support arm, enable torque before Replay.'
                try:save_calibration(expanded)
                except (OSError,ValueError) as exc:message+=f' (Session only; save failed: {exc})'
                self.status.set(message)
            else:self.status.set('Teaching finished. Support the arm, press Enable torque before Replay.')
        def failed(exc):
            self.teaching=False
            self.settings=None
            self.torque_pending=not isinstance(exc,RangeError) or bus.arm_stage is not None
            self.teach_status.set('Recording stopped · previous recording retained' if self.teach_record else 'Recording stopped')
            self.status.set(str(exc)+(' Torque state uncertain; support the arm and reconnect.' if self.torque_pending else ' Torque remains off.'))
        self.submit(lambda:capture_teach(bus,settings,stop,self.feedback.put),done,failed)

    def save_teach(self):
        if self.teach_record is None:return
        try:
            TEACH_DIR.mkdir(exist_ok=True)
            filename=filedialog.asksaveasfilename(title='Save taught movement',initialdir=TEACH_DIR,initialfile='movement.json',defaultextension='.json',filetypes=[('ULNA recording','*.json')])
            if not filename:return
            Path(filename).write_text(json.dumps(self.teach_record,indent=2))
            self.set_teach_record(self.teach_record,Path(filename).stem)
            self.status.set(f'Saved {Path(filename).name}.')
        except (OSError,ValueError,TypeError) as exc:self.status.set(f'Could not save recording: {exc}')

    def load_teach(self):
        filename=filedialog.askopenfilename(title='Load taught movement',initialdir=TEACH_DIR if TEACH_DIR.exists() else CALIBRATION_FILE.parent,filetypes=[('ULNA recording','*.json')])
        if not filename:return
        try:
            path=Path(filename)
            if path.stat().st_size>2_000_000:raise RangeError('Recording file is too large.')
            self.set_teach_record(json.loads(path.read_text()),path.stem)
            self.status.set('Recording loaded. Enable torque before physical replay.')
        except (OSError,ValueError,TypeError,OverflowError) as exc:self.status.set(f'Could not load recording: {exc}')

    def replay_teach(self):
        if self.teach_record is None:return
        record=self.teach_record
        try:
            samples=validate_teach(record)
            rate=float(self.teach_rate.get().rstrip('×'))
        except (ValueError,TypeError) as exc:self.status.set(str(exc));return
        def make_targets(start,settings):
            if teach_signature(settings)!=record['calibration']:
                raise RangeError('Recording calibration differs from current zeros or directions. Restore its calibration or teach again.')
            check_tabletop(start,samples[0,1:])
            return samples[:,1:].copy()
        def factory(poses,speed,limits,reverse):
            times=samples[-1,0]-samples[::-1,0] if reverse else samples[:,0]
            return TeachTrajectory(np.column_stack((times,poses)),speed,rate,limits)
        self.motion(make_targets,range(4),repeating=self.teach_repeat.get(),line=True,trajectory_name='Recording',trajectory_factory=factory)

    def open_animations(self):
        if self.animation_editor is None:
            try:self.animation_editor=AnimationEditor(self)
            except ValueError as exc:self.status.set(str(exc));return
        else:
            self.animation_editor.window.deiconify()
            self.animation_editor.window.lift()
        self.animation_editor.refresh_run()

    def toggle_path(self):
        drawing=self.path_draw.get()
        self.drag=None
        self.canvas_hint.configure(text='Click or drag to draw · Change Z for another height' if drawing else
                                   'Drag to orbit · Click the slice or a red line-start marker')
        self.canvas.configure(cursor='crosshair' if drawing else '')
        if drawing:
            self.invalidate_line_map()
            self.clear_preview()
        self.update_line_map()
        self.states()
        self.draw()

    def path_edited(self):
        self.path_revision+=1
        self.invalidate_path_preview()
        self.states()
        self.draw()

    def invalidate_path_preview(self):
        self.path_cancel.set()
        if self.path_future is not None:self.path_future.cancel()
        self.path_cancel=Event()
        self.path_future=None
        self.path_key=None
        self.path_due=None
        self.path_preview=None
        self.path_poses=None
        self.path_status.set('Clipping to reachable path…' if self.path_vertices else 'Draw on the slice; change Z to add depth.')

    def update_path_preview(self):
        if self.job is not None or not self.path_vertices:return
        try:limits=tuple((c.low,c.high) for c in self.configure())
        except ValueError:
            if self.path_key is not None:
                self.invalidate_path_preview()
                self.path_revision+=1
                self.states()
            return
        key=(tuple(tuple(p) for p in self.path_vertices),limits)
        if key!=self.path_key:
            self.invalidate_path_preview()
            self.path_key=key
            self.path_due=time.monotonic()+.12
            self.path_revision+=1
            self.states()
        if self.path_due is not None and time.monotonic()>=self.path_due:
            self.path_due=None
            self.path_future=self.path_pool.submit(clip_drawn_path,key[0],self.pose.copy(),limits,self.path_cancel)
        if self.path_future is not None and self.path_future.done():
            future,self.path_future=self.path_future,None
            try:
                result=future.result()
                if result is None:return
                self.path_poses,error=result
                self.path_preview=np.array([points(q)[-1] for q in self.path_poses])
                distance=np.linalg.norm(np.diff(self.path_preview,axis=0),axis=1).sum()
                self.path_status.set(f'{distance:.1f} mm · '+(f'Clipped up to {error:.1f} mm' if error>.1 else 'Reachable as drawn'))
            except Exception as exc:self.path_status.set(f'Path unavailable: {exc}')
            self.path_revision+=1
            self.states()

    def append_path(self,point,spacing=1):
        if self.job is not None:return
        point=np.asarray(point,float)
        if not np.isfinite(point).all():return
        if self.path_vertices and np.linalg.norm(point-self.path_vertices[-1])<spacing:return
        if len(self.path_vertices)>=PATH_MAX_VERTICES:
            self.path_status.set(f'Path limit reached ({PATH_MAX_VERTICES} points). Undo or clear.')
            return
        self.path_vertices.append(point.copy())
        self.path_edited()

    def path_from_tool(self):
        point=points(self.pose)[-1]
        if self.path_vertices and np.linalg.norm(point-self.path_vertices[0])<1:return
        if len(self.path_vertices)>=PATH_MAX_VERTICES:
            self.path_status.set('Undo a point before adding the tool start.')
            return
        self.path_vertices.insert(0,point)
        self.path_edited()

    def undo_path(self):
        if self.path_vertices:
            self.path_vertices.pop()
            self.path_edited()

    def clear_path(self):
        self.path_vertices.clear()
        self.path_edited()

    def run_path(self):
        if self.path_poses is None or len(self.path_poses)<2:return
        path=self.path_poses.copy()
        def make_targets(start,settings):
            limits=np.array([(c.low,c.high) for c in settings])
            if np.any(path<limits[:,0]) or np.any(path>limits[:,1]):raise RangeError('Path limits changed; redraw the path.')
            previous=start
            for target in path:
                check_tabletop(previous,target)
                previous=target
            return path
        self.motion(make_targets,range(4),repeating=self.path_repeat.get(),line=True,trajectory_name='Path')

    def jog(self, sign):
        index=JOINTS.index(self.joint.get())
        def make_targets(start,settings):
            goal=start.copy()
            c=settings[index]
            goal[index]=jog_goal(start[index],sign*int(self.step.get()),c)
            if sign*(goal[index]-start[index])<=1/TICKS_PER_DEGREE:
                raise RangeError(self.describe_limit(index,c,sign))
            return [goal]
        def completion(pose,settings):
            c=settings[index]
            boundary=c.high if sign>0 else c.low
            if abs(pose[index]-boundary)<=SETTLED_TICKS/TICKS_PER_DEGREE:
                return self.describe_limit(index,c,sign)
            return f'J{index+1} at {pose[index]:+.2f}°.'
        self.target=None
        self.motion(make_targets,[index],completion=completion)

    def wave(self):
        index=JOINTS.index(self.joint.get())
        def make_targets(start,settings):
            values=[float(v.get()) for v in self.wave_ends]
            if abs(values[0]-values[1])<1:
                raise RangeError('Wave endpoints must be at least 1° apart.')
            results=[]
            for value in values:
                goal=start.copy()
                goal[index]=value
                results.append(goal)
            return results
        self.target=None
        self.motion(make_targets,[index],repeating=True)

    def snake(self):
        def make_targets(start, settings):
            j2a,j2b,j3a,j3b=(float(v.get()) for v in self.snake_ends)
            if min(abs(j2a-j2b),abs(j3a-j3b))<1:
                raise RangeError('Each joint’s Snake endpoints must be at least 1° apart.')
            a,b=start.copy(),start.copy()
            a[1:3]=(j2a,j3a)
            b[1:3]=(j2b,j3b)
            return [a,b]
        self.target=None
        self.motion(make_targets,[1,2],repeating=True)

    def stop(self):
        self.cancel.set()
        self.status.set('Stopping…')

    def close(self):
        if self.job is not None:self.stop()
        elif self.bus:self.disconnect(exiting=True)
        else:self.exit()

    def exit(self):
        self.closed=True
        self.line_map_cancel.set()
        self.line_map_pool.shutdown(wait=False,cancel_futures=True)
        self.path_cancel.set()
        self.path_pool.shutdown(wait=False,cancel_futures=True)
        self.pool.shutdown(wait=False)
        self.root.destroy()

    def clear_preview(self,*_):
        self.line_path=None
        self.line_normal=None
        self.clear_target()

    def clear_target(self,*_):
        self.target=None
        self.states()

    def start_orbit(self,event):
        if self.path_draw.get():
            if self.job is None:self.append_path(self.slice_point(event))
            return
        self.drag=(event.x,event.y)
        self.orbiting=False

    def orbit(self,event):
        if self.path_draw.get():
            if self.job is None:self.append_path(self.slice_point(event),spacing=5)
            return
        if self.drag is None:return
        x,y=self.drag
        if not self.orbiting and math.hypot(event.x-x,event.y-y)<5:return
        self.orbiting=True
        self.azimuth+=(event.x-x)*.55
        self.elevation=max(12,min(80,self.elevation+(event.y-y)*.5))
        self.drag=(event.x,event.y)
        self.draw()

    def camera(self):
        az,el=np.deg2rad([self.azimuth,self.elevation])
        right=np.array([math.cos(az),math.sin(az),0])
        up=np.array([-math.sin(az)*math.sin(el),math.cos(az)*math.sin(el),math.cos(el)])
        size=np.array([self.canvas.winfo_width(),self.canvas.winfo_height()])
        return right,up,size*.5,min(size)/460

    def slice_point(self,event):
        right,up,centre,scale=self.camera()
        x,y=(np.array([event.x,event.y])-centre)/scale
        height=self.slice_height.get()
        xy=np.linalg.solve([right[:2],up[:2]],[x,-y-(height-VIEW_CENTRE[2])*up[2]])
        return np.r_[xy,height]

    def pick_target(self,event):
        if self.path_draw.get():
            if self.job is None:self.append_path(self.slice_point(event))
            return
        press, self.drag = self.drag, None
        if press is None or self.orbiting or self.job is not None or math.hypot(event.x-press[0],event.y-press[1])>=5:
            return
        right,up,centre,scale=self.camera()
        height=self.slice_height.get()
        target=self.slice_point(event)
        snapped=False
        if self.line_map_points and self.line_map_key and self.line_map_key[0]==height:
            candidates=np.asarray(self.line_map_points)
            relative=candidates-VIEW_CENTRE
            screen=centre+scale*np.column_stack((relative@right,-relative@up))
            distances=np.linalg.norm(screen-np.array([event.x,event.y]),axis=1)
            nearest=int(np.argmin(distances))
            if distances[nearest]<=7:
                target=candidates[nearest].copy()
                snapped=True
        try:
            settings=self.configure()
            limits=[(c.low,c.high) for c in settings]
            if snapped:
                path=line_waypoints(target,self.line_axis.get(),float(self.line_length.get()))
                if self.line_mode.get()=='Face':face_line_plan(path,self.pose,limits)
                else:plan_line(path,self.pose,limits)
            else:
                goal=solve_xyz(target,self.pose,limits)
                check_tabletop(self.pose,goal)
        except ValueError as exc:
            self.clear_preview()
            self.status.set(str(exc))
            self.draw()
            return
        for value,coordinate in zip(self.xyz,target):
            value.set(f'{coordinate:.3f}')
        self.target=target
        self.status.set('Valid line start. Press Plot line to preview the configured path.' if snapped else 'Target preview. Press Move here to move the arm.')
        self.states()
        self.draw()

    def draw_workspace(self,project,scale,height,limits):
        c=self.canvas
        a,b=project((0,0,SHOULDER))
        extent=REACH*scale
        c.create_oval(a-extent,b-extent,a+extent,b+extent,fill='#a7c4e7',
                      stipple='gray25',outline='#a2bad8')

        def arc(radius,z,angles):
            return [coord for angle in angles for coord in project((radius*math.cos(angle),radius*math.sin(angle),z))]

        for angle in (0, math.pi/2, self.azimuth*math.pi/180):
            meridian=[coord for t in np.linspace(0,2*math.pi,73)
                      for coord in project((REACH*math.cos(t)*math.cos(angle),REACH*math.cos(t)*math.sin(angle),
                                            SHOULDER+REACH*math.sin(t)))]
            c.create_line(*meridian,fill='#a3bddb',dash=(3,5))

        circle=np.linspace(0,2*math.pi,73)
        c.create_line(*arc(REACH,SHOULDER,circle),fill='#a3bddb',dash=(3,5))
        radius=math.sqrt(max(0,REACH**2-(height-SHOULDER)**2))
        if radius:
            c.create_line(*arc(radius,height,circle),fill='#608398',dash=(4,5))
        if limits is not None:
            for low,high,offset in reach_bands(height,limits):
                yaw_low,yaw_high=limits[0]
                angles=np.deg2rad(np.linspace(yaw_low+offset,min(yaw_low+360,yaw_high)+offset,73))
                c.create_polygon(*arc(high,height,angles),*arc(low,height,angles[::-1]),
                                 fill='#85c9ba',outline='#358a7d')

    def draw(self):
        c=self.canvas
        width,height=c.winfo_width(),c.winfo_height()
        if width<5 or height<5:return
        height_mm=self.slice_height.get()
        try:
            limits=tuple((c.low,c.high) for c in self.configure())
        except ValueError:
            limits=None
        view=(width,height,self.azimuth,self.elevation,*self.pose,
              repr(self.target),id(self.line_path),self.bus is not None,height_mm,limits,self.line_map_revision,self.path_revision,self.teach_revision)
        if view==self.last_view:return
        self.last_view=view
        right,up,centre,scale=self.camera()
        depth=np.cross(right,up)
        def project(p):
            p=np.asarray(p)-VIEW_CENTRE
            return centre+scale*np.array([p@right,-p@up])
        scene=(width,height,self.azimuth,self.elevation,height_mm,limits,self.line_map_revision)
        if scene!=self.last_scene:
            self.last_scene=scene
            c.delete('all')
            self.draw_workspace(project,scale,height_mm,limits)
            for k in range(-160,161,40):
                c.create_line(*project((k,-160,0)),*project((k,160,0)),fill='#dce3ec')
                c.create_line(*project((-160,k,0)),*project((160,k,0)),fill='#dce3ec')
            for p,label,col in [((60,0,0),'X','#c54c56'),((0,60,0),'Y','#538067'),((0,0,58),'Z','#607ca5')]:
                c.create_line(*project((0,0,0)),*project(p),fill=col,width=2)
                c.create_text(*project(p),text=label,fill=col,anchor='sw')
            marker=max(2.5,min(5,LINE_MAP_SPACING*scale*.35))
            for point in self.line_map_points:
                a,b=project(point)
                c.create_oval(a-marker,b-marker,a+marker,b+marker,fill='#d83443',outline='#962738',width=.6)
            c.addtag_all('scene')
        else:
            c.delete('dynamic')
        pose=points(self.pose)
        if self.meshes:
            shapes=[]
            transforms=link_transforms(self.pose)
            for vertices,link,color in self.meshes:
                rotation,offset=transforms[link]
                world=vertices@rotation.T+offset-VIEW_CENTRE
                polygon=outline(np.column_stack((width*.5+scale*(world@right),height*.5-scale*(world@up))))
                shapes.append((np.mean(world@depth),polygon,color))
            for _,polygon,color in sorted(shapes,key=lambda shape:shape[0]):
                c.create_polygon(*(coordinate for p in polygon for coordinate in p),fill=color,outline='#293d53',width=1.4)
        else:
            for i,(begin,end) in enumerate(zip(pose,pose[1:])):
                c.create_line(*project(begin),*project(end),fill=('#bd4052' if i%2==0 else '#fbfcfd'),
                              width=max(6,round(scale*25)),capstyle='round')
        for i,p in enumerate(pose[:-1],1):
            a,b=project(p)
            c.create_oval(a-7,b-7,a+7,b+7,fill='#edf2f8',outline='#283d54',width=2)
            c.create_text(a+11,b-8,text=f'J{i}',anchor='w',fill='#283d54')
        a,b=project(pose[-1])
        c.create_oval(a-5,b-5,a+5,b+5,fill='#c62f4a',outline='')
        if self.target is not None and np.isfinite(self.target).all():
            a,b=project(self.target)
            c.create_oval(a-8,b-8,a+8,b+8,outline='#187f72',width=2)
        if self.line_path is not None:
            start,end=map(project,(self.line_path[0],self.line_path[-1]))
            c.create_line(*start,*end,fill='#d56d13',width=3,arrow='last')
            if self.line_normal is not None:
                normal=self.line_normal
                ref=np.array([0.,0.,1.]) if abs(normal[2])<.9 else np.array([1.,0.,0.])
                side=np.cross(normal,ref)
                side=side/np.linalg.norm(side)*10
                up_side=np.cross(normal,side)
                for p in (self.line_path[0],self.line_path[-1]):
                    corners=(p-side-up_side,p+side-up_side,p+side+up_side,p-side+up_side)
                    c.create_polygon(*(coord for corner in corners for coord in project(corner)),fill='',outline='#6e40ae',width=2)
                    c.create_line(*project(p),*project(p+normal*24),fill='#6e40ae',width=2,arrow='last')
                c.create_line(*project(pose[-1]),*project(pose[-1]+tool_normal(self.pose)*24),fill='#6e40ae',width=2,arrow='last')
            for position,label in ((start,'A · Start'),(end,'B · End')):
                a,b=position
                c.create_oval(a-5,b-5,a+5,b+5,fill='#fff4e6',outline='#b55408',width=2)
                c.create_text(a+9,b-10,text=label,fill='#914500',anchor='w')
        if self.path_vertices:
            draft=[project(p) for p in self.path_vertices]
            if len(draft)>1:
                c.create_line(*(v for p in draft for v in p),fill='#8992a1',width=2,dash=(4,4))
            elif self.path_preview is None:
                a,b=draft[0]
                c.create_oval(a-3,b-3,a+3,b+3,fill='#8992a1',outline='')
            projected=[project(p) for p in self.path_preview] if self.path_preview is not None else []
            if len(projected)>1:
                c.create_line(*(v for p in projected for v in p),fill='#7943c7',width=3,joinstyle='round',capstyle='round',arrow='last')
            for a,b in projected:
                c.create_oval(a-1,b-1,a+1,b+1,fill='#7943c7',outline='')
            for (a,b),label in ((projected[0],'Start'),(projected[-1],'End')) if len(projected)>1 else ((projected[0],'Start'),) if projected else ():
                c.create_oval(a-5,b-5,a+5,b+5,fill='#f1e9ff',outline='#7943c7',width=2)
                c.create_text(a+8,b-8,text=label,fill='#57319b',anchor='w')
        if self.teach_preview is not None and len(self.teach_preview)>1:
            c.create_line(*(v for p in self.teach_preview for v in project(p)),fill='#1d8b9a',width=2,arrow='last')
        c.addtag_all('dynamic')
        c.dtag('scene','dynamic')
        x,y,z=pose[-1]
        self.coords.set(f'Tool centre  X {x:+.1f}   Y {y:+.1f}   Z {z:+.1f} mm   ·   '+('Encoder feedback' if self.bus else 'Simulation'))


def animation_samples(record):
    if not isinstance(record,dict) or record.get('version')!=1 or record.get('kind')!='ulna-animation':
        raise RangeError('Not a ULNA animation file.')
    signature=record.get('calibration')
    if not isinstance(signature,list) or len(signature)!=4 or any(not isinstance(c,list) or len(c)!=2 or type(c[0]) is not int or not 0<=c[0]<=4095 or type(c[1]) is not bool for c in signature):
        raise RangeError('Invalid animation calibration reference.')
    samples=np.asarray(record.get('keyframes'),float)
    if samples.ndim!=2 or samples.shape[1]!=5 or not 1<=len(samples)<=ANIMATION_MAX_KEYS or not np.isfinite(samples).all():
        raise RangeError('Invalid animation keyframes.')
    if samples[0,0]!=0 or samples[-1,0]>TEACH_SECONDS or np.any(np.diff(samples[:,0])<.0099) or np.any(np.abs(samples[:,1:])>360):
        raise RangeError('Animation must start at 0 s and have unique, increasing times up to 120 s.')
    return samples


class AnimationEditor:
    """Independent keyframe preview; only Run invokes the physical controller."""
    COLORS=('#e56a79','#56b6a6','#64a4e8','#c19aef')

    def __init__(self,panel):
        self.panel=panel
        settings=panel.configure()
        self.signature=teach_signature(settings)
        self.keys={0.:panel.pose.copy()}
        self.limits=np.array([(c.low,c.high) for c in settings])
        self.trajectory=None
        self.curve=None
        self.setting_pose=False
        self.play_id=None
        self.playhead=0.
        self.preview_pose=panel.pose.copy()
        self.duration=0.
        self.window=tk.Toplevel(panel.root)
        self.window.title('ULNA · Animation editor')
        self.window.configure(background=UI_BG)
        self.window.geometry('1050x740')
        self.window.minsize(900,710)
        self.window.protocol('WM_DELETE_WINDOW',self.hide)
        self.name=tk.StringVar(value='Untitled animation')
        self.time_value=tk.StringVar(value='0.00')
        self.status=tk.StringVar(value='Add keyframes to create a movement.')
        self.preview_status=tk.StringVar(value='Preview only · no hardware commands')
        self.loop=tk.BooleanVar(value=False)
        self.joints=[tk.DoubleVar(value=float(q)) for q in panel.pose]
        outer=ttk.Frame(self.window,padding=12)
        outer.pack(fill='both',expand=True)
        header=ttk.Frame(outer)
        header.pack(fill='x',pady=(0,8))
        ttk.Entry(header,textvariable=self.name,width=25).pack(side='left',padx=(0,8))
        for label,command in (('New',self.new),('Save…',self.save),('Load…',self.load),('Import teaching',self.import_teach)):
            ttk.Button(header,text=label,command=command).pack(side='left',padx=2)
        self.run_button=ttk.Button(header,text='Run on ULNA',command=self.run,style='Accent.TButton')
        self.run_button.pack(side='right',padx=2)
        self.stop_button=ttk.Button(header,text='Stop motion',command=panel.stop,style='Danger.TButton')
        self.stop_button.pack(side='right',padx=2)
        body=ttk.Frame(outer)
        body.pack(fill='both',expand=True)
        view=ttk.Frame(body)
        view.pack(side='left',fill='both',expand=True,padx=(0,10))
        self.preview=tk.Canvas(view,bg='#f1f4f8',highlightthickness=0,height=260)
        self.preview.pack(fill='both',expand=True)
        self.preview.bind('<Configure>',lambda _:self.draw_pose())
        ttk.Label(view,textvariable=self.preview_status).pack(anchor='w',pady=(3,0))
        pose=ttk.LabelFrame(body,text='Keyframe pose',padding=8)
        pose.pack(side='right',fill='y')
        self.sliders=[]
        for i,var in enumerate(self.joints):
            row=ttk.Frame(pose)
            row.pack(fill='x')
            ttk.Label(row,text=JOINTS[i],width=13).pack(side='left')
            slider=tk.Scale(row,variable=var,from_=self.limits[i,0],to=self.limits[i,1],resolution=.1,orient='horizontal',length=185,highlightthickness=0,command=self.pose_changed)
            style_slider(slider)
            slider.pack(side='left',fill='x',expand=True)
            self.sliders.append(slider)
        row=ttk.Frame(pose)
        row.pack(fill='x',pady=4)
        ttk.Label(row,text='Time (s)').pack(side='left')
        time_entry=ttk.Entry(row,textvariable=self.time_value,width=7)
        time_entry.pack(side='left',padx=4)
        time_entry.bind('<Return>',lambda _:self.jump())
        ttk.Button(row,text='Go',width=5,command=self.jump).pack(side='left')
        ttk.Button(row,text='Set keyframe',command=self.set_key,style='Accent.TButton').pack(side='right')
        row=ttk.Frame(pose)
        row.pack(fill='x',pady=3)
        ttk.Button(row,text='Capture current arm',command=self.capture).pack(side='left')
        ttk.Button(row,text='Retime',command=self.retime).pack(side='left',padx=3)
        ttk.Button(row,text='Delete',command=self.delete).pack(side='right')
        self.table=ttk.Treeview(pose,columns=('time','j1','j2','j3','j4'),show='headings',height=4,selectmode='browse')
        for column,label in zip(self.table['columns'],('Time','J1°','J2°','J3°','J4°')):
            self.table.heading(column,text=label)
            self.table.column(column,width=56,anchor='e',stretch=False)
        self.table.pack(fill='x',pady=(4,0))
        self.table.bind('<<TreeviewSelect>>',self.select_key)
        controls=ttk.Frame(outer)
        controls.pack(fill='x',pady=(8,3))
        self.play_button=ttk.Button(controls,text='▶ Preview',command=self.toggle_play,style='Accent.TButton')
        self.play_button.pack(side='left')
        ttk.Button(controls,text='⏮ Start',command=lambda:self.scrub(0)).pack(side='left',padx=4)
        ttk.Checkbutton(controls,text='Repeat ↔',variable=self.loop).pack(side='left',padx=4)
        ttk.Label(controls,text='Click or drag timeline to scrub · Enter time to extend').pack(side='right')
        self.timeline=tk.Canvas(outer,bg='#22252c',height=168,highlightthickness=0)
        self.timeline.pack(fill='x')
        self.timeline.bind('<Configure>',lambda _:self.draw_timeline())
        self.timeline.bind('<Button-1>',self.timeline_scrub)
        self.timeline.bind('<B1-Motion>',self.timeline_scrub)
        ttk.Label(outer,textvariable=self.status,wraplength=850).pack(anchor='w',pady=(5,0))
        ttk.Label(outer,textvariable=panel.status,wraplength=850).pack(anchor='w')
        self.rebuild()

    def record(self):
        return {'version':1,'kind':'ulna-animation','calibration':self.signature,
                'keyframes':[[t,*q.tolist()] for t,q in sorted(self.keys.items())]}

    def current_limits(self):
        settings=self.panel.configure()
        if teach_signature(settings)!=self.signature:raise RangeError('Animation calibration differs from current zeros/directions. Start a new animation or restore its calibration.')
        return np.array([(c.low,c.high) for c in settings])

    def rebuild(self):
        self.stop_preview()
        for row in self.table.get_children():self.table.delete(row)
        for t,q in sorted(self.keys.items()):self.table.insert('', 'end',iid=f'{t:.2f}',values=(f'{t:.2f}',*(f'{v:.1f}' for v in q)))
        self.trajectory=None
        self.curve=None
        self.duration=max(self.keys)
        try:
            samples=animation_samples(self.record())
            limits=self.current_limits()
            if len(samples)>1:
                self.trajectory=TeachTrajectory(samples,float(self.panel.speed.get()),1,limits)
                ts=np.linspace(0,self.duration,min(400,max(2,int(self.duration*30))))
                self.curve=np.column_stack((ts,[self.trajectory.sample(t*self.trajectory.stretch) for t in ts]))
                self.status.set(f'{len(samples)} keyframes · {self.duration:.2f} s timeline · {self.trajectory.duration:.2f} s at current speed cap')
            else:self.status.set('Set another keyframe at a later time to animate.')
        except (ValueError,TypeError) as exc:self.status.set(str(exc))
        self.refresh_run()
        self.draw_timeline()
        self.draw_pose()

    def refresh_run(self):
        p=self.panel
        allowed=self.trajectory is not None and p.job is None and not p.torque_pending and (not p.bus or p.armed)
        self.run_button.configure(text='Run on ULNA' if p.bus else 'Run in simulation',state='normal' if allowed else 'disabled')
        self.stop_button.configure(state='normal' if p.moving else 'disabled')
        self.play_button.configure(state='normal' if self.trajectory is not None else 'disabled')

    def get_time(self):
        value=float(self.time_value.get())
        if not math.isfinite(value) or not 0<=value<=TEACH_SECONDS:raise RangeError('Choose a time from 0 to 120 s.')
        return round(value,2)

    def set_key(self):
        try:
            t=self.get_time()
            q=np.array([v.get() for v in self.joints])
            limits=self.current_limits()
            if not np.isfinite(q).all() or np.any(q<limits[:,0]) or np.any(q>limits[:,1]):raise RangeError('Pose exceeds current joint limits.')
            if np.min(points(q)[1:,2])<0:raise RangeError('Pose crosses the tabletop.')
            if t not in self.keys and len(self.keys)>=ANIMATION_MAX_KEYS:raise RangeError('Maximum 300 keyframes.')
            self.keys[t]=q
            self.playhead=t
            self.preview_pose=q.copy()
            self.rebuild()
        except (ValueError,tk.TclError) as exc:self.status.set(str(exc))

    def capture(self):
        if self.panel.job is not None:
            self.status.set('Wait until the current motion finishes before capturing a pose.');return
        try:t=self.get_time()
        except ValueError as exc:self.status.set(str(exc));return
        def commit():
            self.time_value.set(f'{t:.2f}')
            self.set_joint_vars(self.panel.pose)
            self.set_key()
        if self.panel.bus:
            def done(raw):self.panel.show_raw(raw);commit()
            self.panel.submit(self.panel.bus.read,done)
        else:commit()

    def delete(self):
        try:t=self.get_time()
        except ValueError as exc:self.status.set(str(exc));return
        if t==0:self.status.set('The initial 0 s keyframe is required. Replace it instead.');return
        if t in self.keys:del self.keys[t];self.rebuild();self.scrub(min(t,self.duration))

    def retime(self):
        rows=self.table.selection()
        if not rows:self.status.set('Select a keyframe in the list, enter its new time, then Retime.');return
        try:t=self.get_time()
        except ValueError as exc:self.status.set(str(exc));return
        old=float(rows[0])
        if old==0:self.status.set('The initial keyframe must stay at 0 s.');return
        if t==old:return
        if t in self.keys:self.status.set('Another keyframe already exists at that time.');return
        self.keys[t]=self.keys.pop(old)
        self.rebuild();self.scrub(t)

    def select_key(self,_=None):
        rows=self.table.selection()
        if rows:self.scrub(float(rows[0]))

    def pose_changed(self,_=None):
        if self.setting_pose or not hasattr(self,'play_button'):return
        self.stop_preview()
        self.preview_pose=np.array([v.get() for v in self.joints])
        self.preview_status.set('Draft pose · press Set keyframe to commit')
        self.draw_pose()

    def set_joint_vars(self,q):
        self.setting_pose=True
        try:
            for var,value in zip(self.joints,q):var.set(float(value))
        finally:self.setting_pose=False

    def jump(self):
        try:self.scrub(self.get_time())
        except ValueError as exc:self.status.set(str(exc))

    def scrub(self,t,stop=True):
        if stop:self.stop_preview()
        self.playhead=float(np.clip(t,0,TEACH_SECONDS))
        self.time_value.set(f'{self.playhead:.2f}')
        if self.playhead in self.keys:q=self.keys[self.playhead]
        elif self.trajectory is not None:q=self.trajectory.sample(min(self.playhead,self.duration)*self.trajectory.stretch)
        else:q=self.keys[max(k for k in self.keys if k<=self.playhead)]
        self.preview_pose=q.copy()
        self.set_joint_vars(q)
        self.preview_status.set(f'Preview only · {self.playhead:.2f} s')
        self.draw_pose();self.draw_timeline()

    def timeline_scrub(self,event):
        width=max(1,self.timeline.winfo_width()-90-16)
        span=self.timeline_span()
        t=round(float(np.clip((event.x-90)/width,0,1)*span),2)
        nearest=min(self.keys,key=lambda k:abs(k-t))
        if abs(nearest-t)*width/span<=6:t=nearest
        self.scrub(t)

    def timeline_span(self):return max(5.,math.ceil(max(self.duration,self.playhead)))

    def draw_timeline(self):
        c=self.timeline;w=c.winfo_width();h=c.winfo_height()
        if w<110 or h<50:return
        c.delete('all');span=self.timeline_span();x0=90;dx=(w-x0-16)/span
        step=1 if span<=12 else 5 if span<=45 else 10
        for t in np.arange(0,span+.001,step):
            x=x0+t*dx;c.create_line(x,20,x,h,fill='#373b45');c.create_text(x,10,text=f'{t:g}s',fill='#b5bac3')
        rowh=(h-22)/4
        for i,color in enumerate(self.COLORS):
            top=22+i*rowh
            c.create_rectangle(0,top,w,top+rowh,outline='',fill='#292d35' if i%2==0 else '#252830')
            for t in np.arange(0,span+.001,step):
                x=x0+t*dx;c.create_line(x,top,x,top+rowh,fill='#373b45')
            c.create_text(12,top+rowh/2,anchor='w',text=JOINTS[i],fill=color)
            lo,hi=self.limits[i]
            def y(q):return top+rowh-5-(np.clip(q,lo,hi)-lo)/max(hi-lo,1e-9)*(rowh-10)
            vertices=[(x0+t*dx,y(q[i])) for t,q in sorted(self.keys.items())]
            if self.curve is not None:
                curve=[(x0+row[0]*dx,y(row[i+1])) for row in self.curve]
                c.create_line(*(v for point in curve for v in point),fill=color,width=2)
            elif len(vertices)>1:c.create_line(*(v for point in vertices for v in point),fill=color,dash=(3,3))
            for x,z in vertices:c.create_polygon(x,z-4,x+4,z,x,z+4,x-4,z,fill=color,outline='')
        x=x0+self.playhead*dx;c.create_line(x,0,x,h,fill='#ffffff',width=2)

    def draw_pose(self):
        c=self.preview;w=c.winfo_width();h=c.winfo_height()
        if w<5 or h<5:return
        c.delete('all')
        az,el=np.deg2rad([-35,22]);right=np.array([np.cos(az),np.sin(az),0]);up=np.array([-np.sin(az)*np.sin(el),np.cos(az)*np.sin(el),np.cos(el)])
        centre=np.array([w*.5,h*.5]);scale=min(w,h)/360;depth=np.cross(right,up)
        def project(p):
            p=np.asarray(p)-VIEW_CENTRE
            return centre+scale*np.array([p@right,-p@up])
        for k in range(-160,161,40):
            c.create_line(*project((k,-160,0)),*project((k,160,0)),fill='#dce3ec')
            c.create_line(*project((-160,k,0)),*project((160,k,0)),fill='#dce3ec')
        arm=points(self.preview_pose)
        if self.panel.meshes:
            shapes=[];transforms=link_transforms(self.preview_pose)
            for vertices,link,color in self.panel.meshes:
                rotation,offset=transforms[link];world=vertices@rotation.T+offset-VIEW_CENTRE
                polygon=outline(np.column_stack((centre[0]+scale*(world@right),centre[1]-scale*(world@up))))
                shapes.append((np.mean(world@depth),polygon,color))
            for _,polygon,color in sorted(shapes,key=lambda s:s[0]):c.create_polygon(*(v for p in polygon for v in p),fill=color,outline='#293d53')
        else:
            for a,b in zip(arm[:-1],arm[1:]):c.create_line(*project(a),*project(b),fill='#bd4052',width=max(5,scale*17),capstyle='round')
        for i,p in enumerate(arm[:-1],1):
            x,y=project(p);c.create_oval(x-5,y-5,x+5,y+5,fill='#edf2f8',outline='#283d54');c.create_text(x+9,y-7,text=f'J{i}',anchor='w',fill='#283d54')
        x,y=project(arm[-1]);c.create_oval(x-4,y-4,x+4,y+4,fill='#c62f4a',outline='')
        c.create_text(12,12,anchor='nw',text='SIMULATION',fill='#526579',font=('TkDefaultFont',10,'bold'))

    def toggle_play(self):
        if self.play_id is not None:self.stop_preview();return
        self.rebuild()
        if self.trajectory is None:return
        started=time.monotonic();offset=self.playhead if self.playhead<self.duration else 0
        self.play_button.configure(text='Ⅱ Pause')
        def tick():
            elapsed=offset+(time.monotonic()-started)/self.trajectory.stretch
            if self.loop.get():
                elapsed=elapsed%(2*self.duration)
                if elapsed>self.duration:elapsed=2*self.duration-elapsed
            elif elapsed>=self.duration:
                self.play_id=None;self.scrub(self.duration,stop=False);self.play_button.configure(text='▶ Preview');return
            self.scrub(elapsed,stop=False)
            self.play_id=self.window.after(33,tick)
        tick()

    def stop_preview(self):
        if self.play_id is not None:self.window.after_cancel(self.play_id);self.play_id=None
        self.play_button.configure(text='▶ Preview')

    def hide(self):self.stop_preview();self.window.withdraw()

    def new(self):
        try:settings=self.panel.configure()
        except ValueError as exc:self.status.set(str(exc));return
        self.signature=teach_signature(settings);self.limits=np.array([(c.low,c.high) for c in settings]);self.keys={0.:self.panel.pose.copy()}
        for i,slider in enumerate(self.sliders):slider.configure(from_=self.limits[i,0],to=self.limits[i,1])
        self.name.set('Untitled animation');self.rebuild();self.scrub(0)

    def save(self):
        try:
            ANIMATION_DIR.mkdir(exist_ok=True)
            filename=filedialog.asksaveasfilename(parent=self.window,initialdir=ANIMATION_DIR,initialfile=self.name.get()+'.json',defaultextension='.json',filetypes=[('ULNA animation','*.json')])
            if not filename:return
            record=self.record();animation_samples(record);Path(filename).write_text(json.dumps(record,indent=2));self.name.set(Path(filename).stem);self.status.set(f'Saved {Path(filename).name}')
        except (OSError,ValueError,TypeError) as exc:self.status.set(str(exc))

    def load(self):
        filename=filedialog.askopenfilename(parent=self.window,initialdir=ANIMATION_DIR if ANIMATION_DIR.exists() else CALIBRATION_FILE.parent,filetypes=[('ULNA animation','*.json')])
        if not filename:return
        try:
            path=Path(filename)
            if path.stat().st_size>2_000_000:raise RangeError('Animation file too large.')
            record=json.loads(path.read_text());samples=animation_samples(record)
            self.signature=record['calibration'];self.keys={float(row[0]):row[1:].copy() for row in samples};self.name.set(path.stem)
            self.rebuild();self.scrub(0)
        except (OSError,ValueError,TypeError,OverflowError) as exc:self.status.set(str(exc))

    def import_teach(self):
        try:
            record=self.panel.teach_record
            if record is None:raise RangeError('Record or load a taught movement first in the main window.')
            samples=validate_teach(record)
            count=min(ANIMATION_MAX_KEYS,len(samples),max(2,math.ceil(samples[-1,0]*5)+1))
            indices=np.unique(np.round(np.linspace(0,len(samples)-1,count)).astype(int))
            self.signature=record['calibration'];self.keys={round(float(samples[i,0]),2):samples[i,1:].copy() for i in indices};self.name.set('Imported teaching')
            self.rebuild();self.scrub(0)
            if self.trajectory:self.status.set(f'Imported as {len(self.keys)} editable keyframes (simplified).')
        except (ValueError,TypeError) as exc:self.status.set(str(exc))

    def run(self):
        self.rebuild()
        if self.trajectory is None or self.panel.job is not None:return
        samples=animation_samples(self.record());signature=self.signature
        if self.panel.bus and not messagebox.askokcancel('Run animation','ULNA will move to the first keyframe, then perform the animation. Make sure the workspace is clear.',parent=self.window):return
        def targets(start,settings):
            if teach_signature(settings)!=signature:raise RangeError('Animation calibration differs from current zeros/directions.')
            check_tabletop(start,samples[0,1:]);return samples[:,1:].copy()
        def factory(poses,speed,limits,reverse):
            times=samples[-1,0]-samples[::-1,0] if reverse else samples[:,0]
            return TeachTrajectory(np.column_stack((times,poses)),speed,1,limits)
        self.panel.motion(targets,range(4),repeating=self.loop.get(),line=True,trajectory_name='Animation',trajectory_factory=factory)


if __name__=='__main__':
    window=tk.Tk()
    Panel(window)
    window.mainloop()
