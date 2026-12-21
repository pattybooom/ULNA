#!/usr/bin/env python3
"""Interactive Python STL simulator. Run without flags for the desktop window."""
import argparse
from pathlib import Path
import time
import numpy as np
from arm_model import NAMES, LIMITS, fk, ik
from mesh_model import MeshModel
from motor_control import Controller, SimulationBus, load_calibration, plan, export_motion, motor_commands

HERE = Path(__file__).parent


class Simulator:
    def __init__(self, motors):
        import matplotlib.pyplot as plt
        from matplotlib.widgets import Slider, Button, TextBox
        from mpl_toolkits.mplot3d.art3d import Poly3DCollection
        self.plt = plt
        self.mesh = MeshModel()
        self.controller = Controller(SimulationBus(), motors)
        self.last_plan = plan(np.zeros(5), np.zeros(5))
        self.updating = False
        self.trail = []
        self.fig = plt.figure(figsize=(14, 9), facecolor='#f0f2f3')
        self.fig.canvas.manager.set_window_title('ULNA Lite | Motor Studio')
        self.ax = self.fig.add_axes([.025, .22, .62, .70], projection='3d', facecolor='#f0f2f3')
        self.ax.set(xlim=(-230, 370), ylim=(-250, 250), zlim=(-30, 460), xlabel='X / mm', ylabel='Y / mm', zlabel='Z / mm')
        self.ax.set_box_aspect((600, 500, 490))
        self.ax.view_init(22, -57)
        self.ax.set_title('ULNA / LITE', loc='left', fontsize=22, fontweight='bold', pad=25)
        self.fig.text(.045, .91, 'STL motion study     •     5 axes     •     millimetres', color='#667079')
        floor = np.array([[[-400, -400, 0], [400, -400, 0], [400, 400, 0], [-400, 400, 0]]])
        self.ax.add_collection3d(Poly3DCollection(floor, facecolor='#ced3d7', alpha=.16, edgecolor='#9aa3ab'))
        self.artists = []
        for name, link, triangles in self.mesh.posed(np.zeros(5)):
            artist = Poly3DCollection(triangles, facecolors=self.mesh.color(name, link), edgecolors='none', zsort='average')
            self.ax.add_collection3d(artist)
            self.artists.append(artist)
        self.skeleton, = self.ax.plot([], [], [], color='#d34c3d', linewidth=1.1, marker='o', markersize=3, alpha=.7)
        self.target_artist, = self.ax.plot([], [], [], marker='+', markersize=14, color='#16847c', linestyle='none')
        self.trail_artist, = self.ax.plot([], [], [], color='#16847c', linewidth=1, alpha=.7)
        self.fig.text(.70, .93, 'JOINT CONTROL', fontsize=12, weight='bold', color='#303b43')
        self.sliders = []
        for i, (name, (lo, hi)) in enumerate(zip(NAMES, LIMITS)):
            slider = Slider(self.fig.add_axes([.72, .85 - i * .065, .21, .023]), name.split(' ', 1)[0], lo, hi, valinit=0, valfmt='%0.1f°', color='#16847c')
            slider.label.set_fontsize(10)
            slider.on_changed(self.on_joint)
            self.sliders.append(slider)
            self.fig.text(.72, .885 - i * .065, name.split(' ', 1)[1], fontsize=9, color='#667079')
        self.fig.text(.70, .555, 'GRIP TARGET / INVERSE KINEMATICS', fontsize=11, weight='bold', color='#303b43')
        self.boxes = []
        for i, (label, value) in enumerate(zip(('X mm', 'Y mm', 'Z mm', 'Pitch °', 'Roll °'), ('220', '80', '220', '90', '0'))):
            col, row = i % 3, i // 3
            box = TextBox(self.fig.add_axes([.72 + col * .085, .49 - row * .067, .066, .032]), '', initial=value, color='white', hovercolor='#e5edec')
            self.fig.text(.72 + col * .085, .531 - row * .067, label, fontsize=9, color='#667079')
            self.boxes.append(box)
        self.buttons = []
        def button(rect, label, callback):
            b = Button(self.fig.add_axes(rect), label, color='#e0e6e8', hovercolor='#c5dcd8')
            b.on_clicked(callback)
            self.buttons.append(b)
        button([.70, .365, .12, .04], 'Solve + move', self.on_solve)
        button([.84, .365, .12, .04], 'Home', self.on_home)
        button([.70, .31, .12, .04], 'Stop / hold', self.on_stop)
        button([.84, .31, .12, .04], 'Export CSV', self.on_export)
        self.speed = Slider(self.fig.add_axes([.73, .255, .20, .02]), '°/s', 5, 60, valinit=30, color='#16847c')
        self.readout = self.fig.text(.70, .22, '', fontsize=9, family='monospace', va='top', color='#303b43')
        self.status = self.fig.text(.04, .135, 'Ready. Drag a joint or enter a grip target.', fontsize=11, color='#16847c', va='top', wrap=True)
        self.fig.text(.04, .055, 'SIMULATION ONLY  /  Nominal geometry and limits; no collision or load physics.\nFixed jaws in supplied STL. Motor zeros, directions and IDs need physical calibration.', fontsize=9, color='#667079')
        self.timer = self.fig.canvas.new_timer(interval=50)
        self.timer.add_callback(self.tick)
        self.timer.start()
        self.draw()

    def message(self, text, error=False):
        self.status.set_text(text)
        self.status.set_color('#ae4135' if error else '#16847c')
        self.fig.canvas.draw_idle()

    def move(self, goal):
        self.last_plan = self.controller.move(goal, time.monotonic(), speed=self.speed.val)
        self.trail = []
        return self.last_plan.duration

    def on_joint(self, _):
        if self.updating:
            return
        try:
            duration = self.move([s.val for s in self.sliders])
            self.message(f'Target scheduled • {duration:.2f}s segment. Active move finishes before the next target.')
        except ValueError as e:
            self.message(str(e), True)

    def on_solve(self, _):
        try:
            x, y, z, pitch, roll = [float(box.text) for box in self.boxes]
            result = ik((x, y, z), pitch, roll, self.controller.q)
            self.target_artist.set_data_3d([x], [y], [z])
            if result.best is None:
                self.message(result.reason, True)
                return
            self.set_sliders(result.best)
            duration = self.move(result.best)
            self.message(f'{result.reason}\nGrip move: {duration:.2f}s. Joint-space path; clearance is not checked.')
        except ValueError as e:
            self.message(str(e), True)

    def set_sliders(self, q):
        self.updating = True
        try:
            for slider, angle in zip(self.sliders, q):
                slider.drawon = False
                slider.set_val(angle)
                slider.drawon = True
        finally:
            self.updating = False

    def on_home(self, _):
        try:
            self.set_sliders(np.zeros(5))
            duration = self.move(np.zeros(5))
            self.message(f'Home scheduled • {duration:.2f}s segment.')
        except ValueError as e:
            self.message(str(e), True)

    def on_stop(self, _):
        self.controller.stop()
        self.set_sliders(self.controller.q)
        self.message('Motion stopped. Holding the current simulated pose.')

    def on_export(self, _):
        try:
            path = HERE / 'outputs' / 'motion.csv'
            path.parent.mkdir(exist_ok=True)
            count = export_motion(path, self.last_plan, self.controller.motors)
            self.message(f'Exported last planned move: {count} rows at ≤20ms spacing.\n{path}')
        except (OSError, ValueError) as e:
            self.message(str(e), True)

    def tick(self):
        if self.controller.motion is not None:
            try:
                self.controller.tick(time.monotonic())
                self.draw()
            except Exception as e:
                self.controller.stop()
                self.message(f'Motion halted: {e}', True)

    def draw(self):
        q = self.controller.q
        for artist, (name, link, triangles) in zip(self.artists, self.mesh.posed(q)):
            artist.set_verts(triangles)
            from matplotlib.colors import to_rgb
            normals = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
            normals /= np.maximum(np.linalg.norm(normals, axis=1, keepdims=True), 1e-12)
            light = .55 + .45 * np.abs(normals @ np.array([.3, -.4, .8660254]))
            artist.set_facecolor(light[:, None] * np.array(to_rgb(self.mesh.color(name, link))))
        points = fk(q)
        self.skeleton.set_data_3d(points[:, 0], points[:, 1], points[:, 2])
        self.trail.append(points[-1])
        self.trail = self.trail[-600:]
        trail = np.array(self.trail)
        self.trail_artist.set_data_3d(trail[:, 0], trail[:, 1], trail[:, 2])
        grip = points[-1]
        cmds = motor_commands(q, self.controller.motors)
        self.readout.set_text('ACTUAL SIMULATED POSE\n' + '  '.join(f'{a:7.1f}' for a in grip) + ' mm\n' + '\n'.join(f'J{i+1}: {angle:7.2f}°  ID{sid}: {ticks:4d}' for i, (angle, (sid, ticks)) in enumerate(zip(q, cmds))))
        self.fig.canvas.draw_idle()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--no-browser', action='store_true', help='Start the GPU viewer service without opening a browser.')
    parser.add_argument('--port', type=int, default=8765, help='Local GPU viewer port.')
    parser.add_argument('--calibration', type=Path, default=HERE / 'calibration.json')
    parser.add_argument('--target', nargs=3, type=float, metavar=('X', 'Y', 'Z'))
    parser.add_argument('--pitch', type=float, default=90.)
    parser.add_argument('--roll', type=float, default=0.)
    parser.add_argument('--snapshot', type=Path, help='Render a PNG without opening a window.')
    parser.add_argument('--export', type=Path, help='Export a home-to-target motor trajectory without a window.')
    args = parser.parse_args()
    if args.snapshot or args.export:
        import matplotlib
        matplotlib.use('Agg')
    motors = load_calibration(args.calibration)
    goal = np.zeros(5)
    if args.target:
        result = ik(args.target, args.pitch, args.roll)
        if result.best is None:
            parser.error(result.reason)
        goal = result.best
        print(result.reason)
        print('Joint angles / deg:', np.round(goal, 4).tolist())
        print('FK grip / mm:', np.round(fk(goal)[-1], 5).tolist())
        print('Motor targets:', motor_commands(goal, motors))
    if args.export:
        args.export.parent.mkdir(parents=True, exist_ok=True)
        count = export_motion(args.export, plan(np.zeros(5), goal), motors)
        print(f'Wrote {count} samples to {args.export}')
        if not args.snapshot:
            return
    if not args.snapshot:
        from web_simulator import run
        run(motors, goal if args.target else None, args.port, not args.no_browser)
        return
    app = Simulator(motors)
    if args.target:
        app.set_sliders(goal)
        if not args.snapshot:
            app.move(goal)
    if args.snapshot:
        app.timer.stop()
        app.controller.q = goal
        app.trail = []
        if args.target:
            app.target_artist.set_data_3d([args.target[0]], [args.target[1]], [args.target[2]])
        app.draw()
        app.message('Preview pose • nominal geometry • simulation only')
        args.snapshot.parent.mkdir(parents=True, exist_ok=True)
        app.fig.savefig(args.snapshot, dpi=140)
        app.plt.close(app.fig)
        print(f'Wrote {args.snapshot}')
    else:
        app.plt.show()


if __name__ == '__main__':
    main()
