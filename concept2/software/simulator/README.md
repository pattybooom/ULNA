# ULNA Lite motor simulator

A Python simulator with a local GPU browser viewer, using the **actual supplied STL**, with articulated servo cases, horns, plates, links and fixed jaws. It can also connect to four Feetech STS motors for the loose-motor bench setup described below. Startup remains simulation-only until a motor connection is explicitly enabled.

## Open it

Double-click **Launch Simulator.command** on macOS, or from the ULNA folder:

```sh
python3 -m pip install -r concept2/software/simulator/requirements.txt
python3 concept2/software/simulator/ulna_simulator.py
```

Requires Python 3.10+ and NumPy. The interactive viewer opens in your browser at `http://127.0.0.1:8765`; keep the launcher running. No network connection, CDN, Qt or JavaScript package installation is needed. WebGL must be available. Matplotlib is used only for offline `--snapshot` images; it no longer draws the interactive arm.

For a terminal-only launch, use `--no-browser` and open the printed local URL yourself. Change the port with `--port 8766` if necessary. The launcher prefers the project's existing `.venv` Python when available.

The old Matplotlib view rebuilt/sorted 17,524 triangle polygons on every redraw. The interactive viewer uploads all mesh positions/normals once, then changes only six small link transforms per animation frame. The camera and drawing run independently of Python requests. Python remains authoritative for IK, joint limits, motion planning, calibration and motor commands. Camera/view drawing pauses while the tab is hidden and the GPU stops redrawing when idle.

- **Head position** is the main control. Drag X/Y/Z sliders or type coordinates in millimetres; Python automatically solves the body joints as you edit. The head coordinate is the grip centre between the fixed jaws. Tool pitch adjusts automatically while roll is preserved. Unreachable targets show a red marker/message and hold the last valid pose. At the fully extended home position, lower Z first to make room for sideways motion. **Use current head position** resets the requested coordinates to the actual pose.
- **Individual joints** expands the manual J1–J5 controls. Drag J1–J5 sliders for immediate joint preview. This cancels playback and previews the new pose directly; preview scrubbing is not a speed/acceleration-limited trajectory. Its most recent change can still be exported as a timed segment.
- For an explicit tool angle, use **Move with a fixed tool angle**, enter X/Y/Z, pitch and roll, then **Solve + move**. Unreachable targets are rejected. The nearest valid IK branch to the current pose is selected.
- Drag the 3D plot to orbit; scroll to zoom, or use **Reset view** to restore the camera.
- The speed slider sets the next **Solve + move** or **Home** move's maximum joint speed. Each move uses a synchronized quintic curve, with a default maximum acceleration of 60°/s². Retargeting queues the newest target after the active segment ends at rest.
- **Stop / hold** immediately holds the simulated pose and discards the queue. It is not a physical emergency stop or a deceleration model.
- **Export CSV** writes the last planned segment, including exact endpoints, joint angles and calibrated motor-position setpoints, into `outputs/motion.csv`. This exports the complete planned segment, even if playback was stopped; it is not a feedback log. Rows are spaced at most 20 ms apart. No commands are sent to motors.

Example without a window:

```sh
python3 concept2/software/simulator/ulna_simulator.py \
  --target 220 80 220 --pitch 90 --roll 0 \
  --snapshot concept2/software/simulator/outputs/preview.png \
  --export concept2/software/simulator/outputs/example_motion.csv
```

## Geometry and coordinate convention

The STL was copied byte-for-byte from `ULNA Concept 2 - Lite.stl`. It contains 17,524 triangles and 22 connected shells. STL has no joint information or units: the rig uses millimetres and the zero-pose assembly from `concept2/source/fusion/lite.py`, checked against the shell bounds. The asset hash is checked before loading, so substituting another mesh requires a deliberate rig update. Shells stay rigid; they are not sliced across a joint.

| Joint | Axis in home pose | Location / mm | Nominal angle range |
|---|---|---|---|
| J1 base yaw | +Z | (0, 0, 44) | −150…150° |
| J2 shoulder | +Y | (0, 0, 70) | −100…100° |
| J3 elbow | +Y | (0, 0, 210) | −85…85° |
| J4 wrist pitch | +Y | (0, 0, 330) | −70…70° |
| J5 wrist roll | local +Z | (0, 0, 396.5) | −150…150° |

At zero angles the arm is vertical. Upper arm = 140 mm, forearm = 120 mm, wrist-to-grip-centre = 97 mm. The grip centre is (0, 0, 427) at home; the jaw tips extend to Z=437. Positive shoulder, elbow and wrist pitch lean toward +X at zero base yaw. Positive yaw turns +X toward +Y. Positive roll rotates local +X toward local +Y.

The nominal limits come from the existing `ulna_kinematics.py`, not new collision testing of Lite. The servo cases stay on parent links and each horn moves with its child link. J5 rotates the end effector and its horn, leaving the J5 case on the wrist.

## Inverse kinematics

`arm_model.ik(target, pitch, roll, seed)` returns every valid branch found and ranks by joint-angle distance from the seed. `result.best` is the closest branch, or `None` with a reason. Millimetres and degrees throughout.

Tool pitch is measured **from vertical toward the outward radial direction of the target**: 0° points up, 90° outward/horizontal, 180° down. At X=Y=0, the current base yaw defines the radial direction. Roll is a rotation about the tool axis and does not change the centre grip position. Five motors cannot satisfy an arbitrary six-axis position/orientation request; tool direction is constrained to the arm's radial plane.

For a target `(x,y,z)` and pitch `φ`, first take `r = hypot(x,y)` and `J1 = atan2(y,x)`. Remove the tool offset to find the wrist:

```
rw = r − 97 sin(φ)
zw = z − 70 − 97 cos(φ)
c3 = (rw² + zw² − 140² − 120²) / (2 × 140 × 120)
J3 = ± acos(c3)
J2 = atan2(rw, zw) − atan2(120 sin(J3), 140 + 120 cos(J3))
J4 = φ − J2 − J3
J5 = requested roll
```

The solver also tries base yaw +180° with signed radius `−r` and pitch `−φ`, equivalent full-turn representations, both elbow branches, and joint limits. It clamps only floating-point roundoff at the workspace boundary. Every accepted solution is checked by forward kinematics. The base-axis singularity uses the seed yaw; fully extended elbows have coincident branches.

Example: `(220,80,220)` mm, pitch 90°, roll 0°, starting from home:

```
J1 = 19.9831°   J2 = 7.2260°   J3 = 77.4609°   J4 = 5.3132°   J5 = 0°
Default motor targets: ID1=2275, ID2=2130, ID3=2929, ID4=2108, ID5=2048
```

## Three real motors: loose-motor bench control

The connected setup uses IDs **1 = base yaw, 2 = shoulder, 3 = elbow**. Wrist pitch and wrist roll stay at zero; no packets address IDs 4 or 5.

1. Plug in the USB Bus Servo Adapter and power the three servos. Use the existing launcher, which selects ULNA's `.venv` Python and its installed servo SDK. Other environments need `python -m pip install -r requirements-hardware.txt`.
2. Under **Three motors**, select the adapter and click **Connect read-only**. This pings exactly IDs 1–3, verifies position mode, and reads encoders, voltage, temperature and torque. It does not change IDs, operating mode, EEPROM, torque or targets. Missing IDs or wrong operating mode reject the connection.
3. With all three motors **loose, unobstructed and torque off**, click **Enable bench control**. Their current encoder positions become this session's zero angles, and increasing encoder counts is the positive bench direction. This is a relative bench mapping, not calibration of an assembled arm. Exact measured positions are staged before enabling torque so the motors do not jump to the old simulated pose.
4. Use the new **Three-motor step controls** to jog each joint forward/back in 1°, 5° or 10° increments. The 3D model updates on every click. Head X/Y/Z steering remains available; with only three live joints, wrist pitch and roll stay fixed. Live moves use timed trajectories at up to 20°/s and each motor stays inside ±60° of its captured zero (further restricted by the encoder's 0–4095 range and nominal arm limits).
5. **Stop / hold** cancels both active and pending motion, reads actual encoders, and commands those positions while retaining torque. **Release / disconnect** disables torque on all three and closes the serial port. Release is intended for the loose bench setup.

The view displays **encoder-derived** joint angles in live mode; the grip coordinate is an FK estimate from those angles. Encoders have finite resolution and servo deadband, so targets and measurements will not match perfectly. No motor measures the Cartesian grip point directly. The pose shown after a communication fault is the last valid feedback, not proof of current physical position.

Motor output runs in its own Python loop, independently of drawing. A browser heartbeat timeout of 1.5 seconds holds the current encoder positions and clears the queue. Feedback failure, command failure, excessive temperature (60°C), or a sustained tracking error (>12° for 0.5 seconds) stops the plan and attempts torque release; the UI reports a fault and requires release/reconnection. These are host-side checks, not a physical emergency stop, and cannot run after a process crash or power/USB loss. Never use the bench setup as assembled-arm calibration or unattended control.

`hardware.py` uses the installed `feetech-servo-sdk` 1.0.0, 1 Mbps and STS byte order. Motion is an atomic eight-byte grouped write starting at register 40: torque, acceleration, position, zero time, speed. This matches the packet boundary and pacing used by the working `servo_sequence.py` bench script. Startup stages current positions with torque zero, then enables torque with those same targets in one packet; position mode remains unchanged. It handles the speed-unit phase bit. Grouped transmission has no per-motor acknowledgement; periodic individual encoder replies provide feedback. See [Waveshare's Python instructions](https://docs.waveshare.com/ST3215_Servo/Python-Use) and [servo documentation](https://www.waveshare.com/wiki/ST3215_Servo).

`motor_control.py` shares the planner and mapping with simulation. Motor calibration remains ordered J1…J5; `enabled: false` omits a motor from commands and CSV and requires its joint angle to stay zero. Bench zeros exist only for the connected session. Connecting again captures new relative zeros only when explicitly enabled; it does not modify `calibration.json`. Assembled-arm operation will require measured mounting zeros, directions, and collision clearances.

This remains a kinematic arm model: no torque/load, gravity, backlash, cable routing, self-collision or table collision model. A valid target is not proof of path clearance. The jaws in the STL are fixed.

A slow 20° base-only move and return has been visually confirmed by the user. Full-workspace behaviour and assembled-arm operation remain unverified.

## Verification

```sh
python3 -m unittest discover -s concept2/software/simulator/tests -v
```

Tests cover 1,000 random FK→IK→FK position/tool-direction round trips, home and single-axis geometry, singular and unreachable targets, invalid values, all shell ownership and rigid transforms, calibration rejection, motion speed/acceleration limits, hold behaviour and exact CSV endpoints. HTTP service checks and browser interaction checks complement the numerical tests. GPU frame rate is shown in the viewer during motion; idle views stop drawing. Numerical and mocked transport tests pass. The base-only physical check is confirmed; full-workspace and assembled-arm behaviour remain unverified.

## Interactive rendering performance

On the development Mac, the replacement WebGL viewer displayed **60 fps during motion** with the full 17,524-triangle STL. The previous software renderer took roughly 0.4 seconds per unprofiled frame (about 2.5 fps); instrumented profiling showed most time in triangle projection/sorting. Local Python state requests measured a 0.39 ms median over 40 requests. These are local measurements, not a frame-rate guarantee for every browser or computer.

Position-only steering uses `arm_model.ik_position(target, seed)`: it searches the redundant tool pitch with the analytic solver, ranks valid poses by distance from the current joint angles and refines near the best pitch. Accepted head positions are checked by FK and motor calibration before the pose changes. The bounded pitch search is not an exhaustive reachability proof. Direct coordinate steering is a simulation preview, not acceleration-limited physical motor streaming; the last change can be exported as a timed joint segment.

## Terminal control of one motor

From the ULNA folder with `.venv` active:

```sh
python concept2/software/move_motor.py --port /dev/cu.usbmodem5C940866191 --id 1 --degrees 20 --speed 20
```

This directly moves only motor 1 by +20°; use `--degrees -20` to reverse. It works when only that motor is connected. It releases a simulator connection to the same port first, retains position mode, uses an atomic torque/target command, runs a timed trajectory, and releases torque/restores acceleration and speed afterward. Loose-motor bench use only. It rejects targets outside single-turn limits. Use `--status` instead of `--degrees` to read without enabling torque or moving.

Without `--port`, the command uses the simulator's three-motor service. Add `--connect` in that mode to explicitly permit reconnecting and capturing fresh bench zeros; IDs 1–3 must respond. Faults otherwise stop the command without automatically re-enabling output.

## Simple two-motor window

Double-click `concept2/software/Launch Two Motor Control.command`, or run `python concept2/software/two_motor_control.py` from the ULNA folder. Simulation is selected by default; the drawing follows both joint sliders immediately. In **Real motors (bench)** mode, release a slider to move that motor toward its target. Set the requested speed from 1 to 100°/s; actual speed depends on the motor and load. The USB connection stays open between commands and torque releases at the target. Only ID 1 or ID 2 is addressed per move. Choose the USB adapter first. This is intended for loose bench motors, not the assembled arm.
