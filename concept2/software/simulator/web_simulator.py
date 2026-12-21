"""Local Python simulation service; persistent meshes are rendered by WebGL.

Local GPU drawing and an optional, explicit four-motor Feetech bench connection.
"""
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import threading
import time
import webbrowser
import numpy as np
from arm_model import LIMITS, NAMES, fk, ik, ik_position, pose
from hardware import HardwareSession, HardwareError, usb_ports, calibration_limits, MAX_SPEED_DEG
from mesh_model import MeshModel
from motor_control import Controller, SimulationBus, plan, motor_commands, export_motion

HERE = Path(__file__).parent


class Simulation:
    def __init__(self, motors):
        self.sim_motors = motors
        self.hardware = HardwareSession()
        self.hardware_active = False
        self.stop_worker = threading.Event()
        self.worker = None
        self.controller = Controller(SimulationBus(), motors)
        self.last_plan = plan(np.zeros(5), np.zeros(5))
        self.lock = threading.Lock()
        self.revision = 0
        self.target = None
        self.message = 'Move X, Y or Z to steer the head. The arm solves its joints automatically.'
        mesh = MeshModel()
        chunks, self.parts, offset = [], [], 0
        for name, link, triangles in mesh.parts:
            normals = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
            normals /= np.maximum(np.linalg.norm(normals, axis=1, keepdims=True), 1e-12)
            vertices = np.concatenate((triangles, np.repeat(normals[:, None, :], 3, axis=1)), axis=2).reshape(-1, 6)
            chunks.append(vertices.astype('<f4').tobytes())
            color = MeshModel.color(name, link).lstrip('#')
            self.parts.append(dict(name=name, link=link, first=offset, count=len(vertices), color=[int(color[i:i+2], 16)/255 for i in (0, 2, 4)]))
            offset += len(vertices)
        self.geometry = b''.join(chunks)

    def start(self):
        if self.worker:
            return
        def work():
            while not self.stop_worker.wait(.02):
                with self.lock:
                    self.hardware.tick(time.monotonic())
        self.worker = threading.Thread(target=work, daemon=True, name='ULNA-motor-loop')
        self.worker.start()

    def close(self):
        self.stop_worker.set()
        if self.worker:
            self.worker.join(timeout=2)
        with self.lock:
            self.hardware.disconnect()

    def state(self):
        self.hardware.last_browser = time.monotonic()
        if not self.hardware_active:
            self.controller.tick(time.monotonic())
        self.revision += 1
        q = self.hardware.measured if self.hardware_active and self.hardware.measured is not None else self.controller.q
        return dict(revision=self.revision, q=q.tolist(), grip=fk(q)[-1].tolist(),
                    motors=motor_commands(q, self.controller.motors), moving=self.controller.motion is not None,
                    target=self.target, message=self.message, hardware=self.hardware.status(),
                    commanded_q=self.controller.q.tolist())

    def command(self, data):
        action = data.get('action')
        speed = float(data.get('speed', 30))
        self.hardware.last_browser = time.monotonic()
        if action == 'hardware_connect':
            device = data.get('device')
            ports = usb_ports()
            if not device and len(ports) == 1:
                device = ports[0]['device']
            if device not in [p['device'] for p in ports]:
                raise HardwareError('Choose a connected USB servo adapter, then connect again.')
            self.hardware.connect(device)
            self.message = 'Three motors connected read-only. No motor positions or torque were changed.'
            return self.state()
        if action == 'hardware_enable_bench':
            self.controller = self.hardware.enable_bench()
            self.hardware_active = True
            self.last_plan = plan(self.controller.q, self.controller.q)
            self.target = None
            self.message = 'Three-motor bench control enabled. Current shaft positions are zero; joints 4 and 5 are fixed.'
            return self.state()
        if action == 'hardware_disconnect':
            current = self.controller.q.copy()
            try:
                self.hardware.disconnect(release=True)
            finally:
                self.hardware_active = False
                self.controller = Controller(SimulationBus(), self.sim_motors, current)
            self.message = 'Motors released and disconnected. Simulation controls restored.'
            return self.state()
        c = self.controller
        if self.hardware_active:
            if not self.hardware.live or self.hardware.fault:
                raise HardwareError('Motor output stopped: ' + (self.hardware.fault or 'release and reconnect to continue.'))
            limits = calibration_limits(c.motors)
            speed = min(speed, MAX_SPEED_DEG)
        else:
            limits = None
            c.tick(time.monotonic())
        if action in ('move', 'home', 'solve', 'preview', 'position_preview', 'jog'):
            if action == 'home':
                goal = np.zeros(5)
            elif action == 'jog':
                joint = data.get('joint')
                delta = float(data.get('delta', 0))
                if type(joint) is not int or joint not in (0, 1, 2) or not np.isfinite(delta) or not 0 < abs(delta) <= 10:
                    raise ValueError('Choose motor 1, 2 or 3 and a step from 1° to 10°.')
                goal = c.q.copy()
                goal[joint] += delta
            elif action == 'position_preview':
                target = np.asarray(data['target'], dtype=float)
                result = ik_position(target, c.q, limits)
                if result.best is None:
                    raise ValueError(result.reason)
                goal = result.best
            elif action == 'solve':
                target = np.asarray(data['target'], dtype=float)
                result = ik(target, float(data['pitch']), float(data['roll']), c.q, limits)
                if result.best is None:
                    raise ValueError(result.reason)
                goal = result.best
            else:
                goal = pose(data['q'])
            # Validate every command before modifying a plan or preview pose.
            if self.hardware_active and (abs(goal[3]) > 1e-8 or abs(goal[4]) > 1e-8):
                raise ValueError('Only three motors are connected. Wrist pitch and roll stay at zero.')
            motor_commands(goal, c.motors)
            candidate = plan(c.q, goal, speed)
            if action in ('preview', 'position_preview', 'jog') and not self.hardware_active:
                c.stop()
                c.q = goal.copy()
                c.tick(time.monotonic())
                self.last_plan = candidate
                self.message = (f'J{joint+1} stepped {delta:+g}°. Simulation preview.' if action == 'jog'
                                else 'Joint preview. Solve + move uses a timed motor trajectory.')
                if action == 'position_preview':
                    self.target = target.tolist()
                    self.message = 'Head position solved. The arm follows X / Y / Z automatically.'
                elif action == 'jog':
                    self.target = None
            else:
                self.last_plan = c.move(goal, time.monotonic(), speed, acceleration=20. if self.hardware_active else 60.)
                if self.hardware_active:
                    self.hardware.watchdog_stopped = False
                if action in ('solve', 'position_preview'):
                    self.target = target.tolist()
                if action == 'jog':
                    self.target = None
                    self.message = f'J{joint+1} stepped {delta:+g}°. Timed motor move scheduled.'
                else:
                    self.message = f'Target scheduled: {self.last_plan.duration:.2f}s segment. Joint-space motion.'
        elif action == 'stop':
            if self.hardware_active:
                self.hardware.stop()
                self.message = 'Physical motors stopped and holding the measured positions.'
            else:
                c.stop()
                self.message = 'Stopped. Holding the current simulated pose.'
        elif action == 'export':
            output = HERE / 'outputs' / 'motion.csv'
            output.parent.mkdir(exist_ok=True)
            rows = export_motion(output, self.last_plan, c.motors)
            self.message = f'Exported {rows} samples to outputs/motion.csv.'
        else:
            raise ValueError('Unknown simulator action.')
        return self.state()


def make_server(simulation, port=8765):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def log_message(self, *args):
            pass

        def reply(self, body, mime='application/json', status=200):
            if not isinstance(body, bytes):
                body = json.dumps(body, allow_nan=False).encode()
            self.send_response(status)
            self.send_header('Content-Type', mime)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.send_header('X-Content-Type-Options', 'nosniff')
            self.end_headers()
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def do_GET(self):
            route = self.path.split('?')[0]
            if route == '/api/state':
                with simulation.lock:
                    self.reply(simulation.state())
            elif route == '/api/ports':
                self.reply(dict(ports=usb_ports()))
            elif route == '/api/model':
                self.reply(dict(parts=simulation.parts, limits=LIMITS.tolist(), names=NAMES))
            elif route == '/geometry.bin':
                self.reply(simulation.geometry, 'application/octet-stream')
            elif route in ('/', '/viewer.js', '/math.js'):
                filename = {'/': 'index.html', '/viewer.js': 'viewer.js', '/math.js': 'math.js'}[route]
                self.reply((HERE/'viewer'/filename).read_bytes(), 'text/html; charset=utf-8' if route == '/' else 'text/javascript; charset=utf-8')
            else:
                self.reply({'error': 'Not found'}, status=404)

        def do_POST(self):
            origin = self.headers.get('Origin')
            expected = f'http://127.0.0.1:{self.server.server_port}'
            if self.path != '/api/command' or origin not in (None, expected) or self.headers.get_content_type() != 'application/json':
                self.close_connection = True
                self.reply({'error': 'Invalid request'}, status=403)
                return
            try:
                size = int(self.headers.get('Content-Length', 0))
                if not 0 < size <= 4096:
                    raise ValueError('Invalid request size.')
                data = json.loads(self.rfile.read(size))
                if not isinstance(data, dict):
                    raise ValueError('Expected an object.')
                with simulation.lock:
                    self.reply(simulation.command(data))
            except (ValueError, KeyError, TypeError, OSError, HardwareError) as e:
                self.reply({'error': str(e)}, status=400)

    return ThreadingHTTPServer(('127.0.0.1', port), Handler)


def run(motors, initial_target=None, port=8765, open_browser=True):
    simulation = Simulation(motors)
    if initial_target is not None:
        simulation.command(dict(action='move', q=initial_target.tolist()))
    server = make_server(simulation, port)
    simulation.start()
    url = f'http://127.0.0.1:{server.server_port}'
    print(f'ULNA Lite GPU simulator: {url}\nKeep this process open. Ctrl+C stops the local service.', flush=True)
    if open_browser:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        simulation.close()
