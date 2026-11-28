#!/usr/bin/env python3
"""JETANK control: joystick (/dev/input/js0) and/or Jupyter keyboard. No camera.

Run on the Jetson. Stop old control programs (restart the notebook kernel) first.

CLI (joystick only):
    python3 jetank_control.py

Jupyter (from your laptop's browser, kernel running on the Jetson):
    import jetank_control as jc
    ctl = jc.Controller(); ctl.start()
    jc.keyboard_ui(ctl)          # click inside the box, then use keys
    jc.start_joystick(ctl)       # optional: joystick at the same time
    ...
    ctl.close()                  # always call when finished

Keyboard: a tiny web page served from the Jetson (port KEY_PORT), shown in the
notebook as an iframe. No Jupyter extension needed; the port must be reachable.
Servo wiring (official): 1 = pan, 2/3 = arm, 4 = gripper, 5 = wrist/camera tilt.
Limits assume the official mechanical assembly; calibrate for yours.
"""
import array
import os
import select
import struct
import sys
import threading
import time
from fcntl import ioctl

base = os.path.dirname(os.path.abspath(__file__)) if '__file__' in globals() else os.getcwd()
for path in (base, '/workspace'):
    if path not in sys.path:
        sys.path.insert(0, path)

# ---------------------------------------------------------------- settings
JOYSTICK = '/dev/input/js0'
JOINT_ID, ARM2_ID, ARM_ID, GRIPPER_ID, WRIST_ID = 1, 2, 3, 4, 5
SERVO_IDS = (JOINT_ID, ARM2_ID, ARM_ID, GRIPPER_ID, WRIST_ID)

JOINT_LIMITS = (-80.0, 80.0)
GRIPPER_CLOSED_ANGLE = -90.0
GRIPPER_OPEN_ANGLE = 0.0
GRIPPER_LIMITS = (GRIPPER_CLOSED_ANGLE, GRIPPER_OPEN_ANGLE)
GRIPPER_CLOSE_SIGN = -1
# Servos 2, 3, 5: window around the measured start angle, NOT verified limits.
TRAVEL_FROM_START = {ARM2_ID: 45.0, ARM_ID: 45.0, WRIST_ID: 45.0}

RATES = {JOINT_ID: 48.0, ARM2_ID: 24.0, ARM_ID: 24.0,
         GRIPPER_ID: 40.0, WRIST_ID: 24.0}           # deg/s
# Inputs are "up = +1" (D-pad up, R/T/Y keys); same physical direction as the old code.
SIGNS = {JOINT_ID: 1, ARM2_ID: 1, ARM_ID: 1,
         GRIPPER_ID: GRIPPER_CLOSE_SIGN, WRIST_ID: 1}  # reverse if needed

FINE_SCALE = 0.25
SERVO_SPEED = 400              # SDK speed units, NOT degrees per second
TICK = 0.05                    # 20 Hz
DRIVE_MAX = 0.35
WHEEL_MIN = 0.06               # per-wheel commands below this are sent as 0
DRIVE_REFRESH = 0.5            # s; re-send the current wheel command this often
KEY_TURN = 0.6                 # keyboard turn strength (0..1)
TURN_SIGN = 1
DEADZONE = 0.15
KEY_TIMEOUT = 0.7              # s; keyboard input dropped if page stops sending
KEY_PORT = 8899                # keyboard web page port on the Jetson
DEBUG_BUTTONS = True

HOME_DEG_PER_SEC = 5.0
HOME_SERVO_SPEED = 100
HOME_TOLERANCE = 4.0           # gripper/arm can rest ~3 deg off under load
HOME_TIMEOUT = 20.0
HOME_ANGLES = {1: 0.0, 2: 0.0, 3: 0.0, 4: 0.0, 5: 0.0}

# Joystick mapping
AXIS_NAMES = {0x00: 'x', 0x01: 'y', 0x02: 'z', 0x03: 'rx',
              0x04: 'ry', 0x05: 'rz', 0x10: 'lr', 0x11: 'fb'}
BUTTON_NAMES = {0x130: 'a', 0x131: 'b', 0x133: 'x', 0x134: 'y',
                0x136: 'tl', 0x137: 'tr', 0x13a: 'select', 0x13b: 'start'}
DRIVE_AXIS, TURN_AXIS, DPAD_AXIS = 'y', 'x', 'fb'
JOINT_PLUS, JOINT_MINUS = 'a', 'b'
GRIP_CLOSE, GRIP_OPEN = 'x', 'y'
FINE_BUTTON, STOP_BUTTON = 'tl', 'start'
ARM2_MODE_BUTTON = 'tr'        # R held: D-pad -> servo 2
WRIST_MODE_BUTTON = 'select'   # SELECT held: D-pad -> servo 5 (optional)
HOME_BUTTON = 'button_13c'

# Keyboard mapping: event.code (physical key, works with Korean IME too)
# value = (servo id, direction) or special names
KEYMAP = {
    'KeyQ': (JOINT_ID, 1),   'KeyE': (JOINT_ID, -1),
    'KeyR': (ARM2_ID, 1),    'KeyF': (ARM2_ID, -1),
    'KeyT': (ARM_ID, 1),     'KeyG': (ARM_ID, -1),
    'KeyY': (WRIST_ID, 1),   'KeyH': (WRIST_ID, -1),
    'KeyZ': (GRIPPER_ID, 1), 'KeyX': (GRIPPER_ID, -1),   # Z close, X open
}
DRIVE_KEYS = {'KeyW': (1, 0), 'KeyS': (-1, 0), 'KeyA': (0, -1), 'KeyD': (0, 1),
              'ArrowUp': (1, 0), 'ArrowDown': (-1, 0),
              'ArrowLeft': (0, -1), 'ArrowRight': (0, 1)}
HOME_KEY, ESTOP_KEY = 'KeyP', 'Space'
KEY_HELP = ('W/S/A/D or arrows: drive | Q/E: servo1 pan | R/F: servo2 | '
            'T/G: servo3 | Y/H: servo5 | Z/X: gripper close/open | '
            'Shift: fine | P: HOME | Space: STOP')


# ---------------------------------------------------------------- helpers
def stick_value(value):
    if abs(value) <= DEADZONE:
        return 0.0
    magnitude = (min(abs(value), 1.0) - DEADZONE) / (1.0 - DEADZONE)
    return (1 if value > 0 else -1) * magnitude ** 2


def drive_mix(forward, turn, maximum):
    left, right = forward + turn, forward - turn
    divisor = max(1.0, abs(left), abs(right))
    return left / divisor * maximum, right / divisor * maximum


def step_angle(angle, direction, rate, dt, limits):
    """If outside limits, allow gradual movement back, never jump to a limit."""
    delta = direction * rate * dt
    low, high = limits
    if delta > 0:
        return min(high, angle + delta) if angle < high else angle
    if delta < 0:
        return max(low, angle + delta) if angle > low else angle
    return angle


def clamp1(v):
    return max(-1.0, min(1.0, v))


def joystick_maps(device):
    count = array.array('B', [0])
    ioctl(device, 0x80016a11, count)
    axes = array.array('B', [0] * 64)
    ioctl(device, 0x80406a32, axes)
    axis_map = [AXIS_NAMES.get(v, 'axis_{:x}'.format(v)) for v in axes[:count[0]]]
    ioctl(device, 0x80016a12, count)
    buttons = array.array('H', [0] * 200)
    ioctl(device, 0x80406a34, buttons)
    button_map = [BUTTON_NAMES.get(v, 'button_{:x}'.format(v)) for v in buttons[:count[0]]]
    return axis_map, button_map


class ServoBus:
    def __init__(self, ttl):
        self.ttl = ttl
        self.packet = ttl.packetHandler
        self.port = ttl.portHandler
        self.ratio = ttl.servoInputRange / ttl.servoAngleRange

    def check(self, servo_id, result, error):
        if result != self.ttl.COMM_SUCCESS or error:
            raise RuntimeError('Servo {}: comm={}, error={}'.format(servo_id, result, error))

    def read_position(self, servo_id):
        raw, result, error = self.packet.read2ByteTxRx(
            self.port, servo_id, self.ttl.ADDR_SCS_PRESENT_POSITION)
        self.check(servo_id, result, error)
        if not 0 <= raw <= 1023:
            raise RuntimeError('Unexpected position {} for servo {}'.format(raw, servo_id))
        return raw

    def angle(self, servo_id):
        return (self.read_position(servo_id) - self.ttl.servoInit[servo_id]) / self.ratio

    def write(self, servo_id, address, value):
        result, error = self.packet.write2ByteTxRx(self.port, servo_id, address, value)
        self.check(servo_id, result, error)

    def move(self, servo_id, angle):
        raw = self.ttl.servoInit[servo_id] + int(self.ratio * angle)
        if not 0 <= raw <= 1023:
            raise RuntimeError('Target out of hardware range: {}'.format(raw))
        self.write(servo_id, self.ttl.ADDR_STS_GOAL_POSITION, raw)

    def hold(self, servo_id):
        raw = self.read_position(servo_id)
        self.write(servo_id, self.ttl.ADDR_STS_GOAL_POSITION, raw)
        return (raw - self.ttl.servoInit[servo_id]) / self.ratio


# ---------------------------------------------------------------- controller
class Controller:
    """Owns servos + wheels. Input sources (joystick, keyboard) only set state;
    one 20 Hz thread does all hardware I/O."""

    def __init__(self):
        from SCSCtrl import TTLServo
        self.ttl = TTLServo
        self.bus = ServoBus(TTLServo)
        serial_port = getattr(self.bus.port, 'ser', None)
        if serial_port is None or not serial_port.is_open:
            if not self.bus.port.openPort():
                raise RuntimeError('Could not open servo port: {}'.format(TTLServo.DEVICENAME))
        if not self.bus.port.setBaudRate(TTLServo.BAUDRATE):
            raise RuntimeError('Could not set servo baud rate: {}'.format(TTLServo.BAUDRATE))
        self.bus.port.is_using = False
        print('Servo port ready: {} @ {}'.format(TTLServo.DEVICENAME, TTLServo.BAUDRATE), flush=True)

        self.robot = None
        try:
            from jetbot import Robot      # motors only; camera is never opened
            self.robot = Robot()
            self._stop_wheels()
        except ImportError as exc:
            print('Drive unavailable; servo-only mode:', exc, flush=True)

        self.angles = {sid: self.bus.angle(sid) for sid in SERVO_IDS}
        print('Measured starting angles:', self.angles, flush=True)
        self.limits = {JOINT_ID: JOINT_LIMITS, GRIPPER_ID: GRIPPER_LIMITS}
        self._set_relative_limits(self.angles)
        for sid in SERVO_IDS:
            self.bus.write(sid, TTLServo.ADDR_STS_GOAL_SPEED, SERVO_SPEED)

        self.input_lock = threading.Lock()
        self.sources = {}          # name -> dict(dirs, forward, turn, fine, active, stamp, timeout)
        self.home_requested = False
        self.estop_requested = False
        self.moving = set()
        self.limit_reported = set()
        self.homing = False
        self.wait_neutral = False
        self.wait_notice = False
        self.last_drive = None
        self.last_drive_sent = 0.0
        self.running = False
        self.thread = None
        self.servers = []          # keyboard web servers, shut down in close()
        self.closed = False

    def _set_relative_limits(self, center):
        for sid, travel in TRAVEL_FROM_START.items():
            lim = (max(-100.0, center[sid] - travel), min(100.0, center[sid] + travel))
            if not lim[0] <= center[sid] <= lim[1]:
                raise RuntimeError('Servo {} outside trial range; inspect assembly.'.format(sid))
            self.limits[sid] = lim
        print('Limits:', self.limits, flush=True)

    # ---- called by input sources (any thread)
    def set_input(self, source, dirs=None, forward=0.0, turn=0.0, fine=False,
                  active=None, timeout=None):
        dirs = dict(dirs or {})
        if active is None:
            active = bool(any(dirs.values()) or forward or turn)
        with self.input_lock:
            self.sources[source] = dict(dirs=dirs, forward=forward, turn=turn, fine=fine,
                                        active=active, stamp=time.monotonic(),
                                        timeout=timeout)

    def clear_input(self, source):
        with self.input_lock:
            self.sources.pop(source, None)

    def request_home(self):
        self.home_requested = True

    def emergency_stop(self):
        with self.input_lock:
            self.sources.clear()
        self.estop_requested = True
        self._stop_wheels()

    def _merged(self):
        now = time.monotonic()
        dirs = {sid: 0.0 for sid in SERVO_IDS}
        forward = turn = 0.0
        fine = active = False
        with self.input_lock:
            for name, s in list(self.sources.items()):
                if s['timeout'] is not None and now - s['stamp'] > s['timeout']:
                    del self.sources[name]
                    continue
                for sid, d in s['dirs'].items():
                    dirs[sid] += d
                forward += s['forward']
                turn += s['turn']
                fine = fine or s['fine']
                active = active or s['active']
        dirs = {sid: clamp1(d) for sid, d in dirs.items()}
        return dirs, clamp1(forward), clamp1(turn), fine, active

    # ---- control loop
    def start(self):
        if self.running:
            return
        self.running = True
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()
        print('Controller running.', flush=True)

    def _loop(self):
        last = time.monotonic()
        try:
            while self.running:
                time.sleep(max(0.0, last + TICK - time.monotonic()))
                now = time.monotonic()
                elapsed, last = now - last, now
                self._tick(min(elapsed, TICK * 2), elapsed)
        except Exception as exc:
            print('Control loop error, stopping:', repr(exc), flush=True)
            self.running = False
            self._safe_stop()

    def _drive(self, speeds):
        # Tiny values only make one wheel creep; treat them as zero.
        speeds = tuple(0.0 if abs(s) < WHEEL_MIN else s for s in speeds)
        now = time.monotonic()
        # Also re-send periodically so a stale motor value (old Robot instance,
        # lost write) can never keep a wheel turning.
        if self.robot is not None and (speeds != self.last_drive or
                                       now - self.last_drive_sent >= DRIVE_REFRESH):
            self._write_motor(self.robot.left_motor, speeds[0])
            self._write_motor(self.robot.right_motor, speeds[1])
            self.last_drive_sent = now
        self.last_drive = speeds

    def _stop_wheels(self):
        if self.robot is not None:
            self._write_motor(self.robot.left_motor, 0.0)
            self._write_motor(self.robot.right_motor, 0.0)

    @staticmethod
    def _write_motor(motor, value):
        # jetbot Motor.value is a traitlet: assigning the SAME value is a no-op, so
        # robot.stop() never re-sends 0 to hardware. Write to the driver directly.
        motor.value = value
        if hasattr(motor, '_write_value'):
            motor._write_value(value)
        if value == 0.0 and hasattr(motor, '_release'):
            motor._release()            # PWM off / coast: nothing can keep it creeping

    def _hold_all_moving(self):
        for sid in tuple(self.moving):
            self.angles[sid] = self.bus.hold(sid)
        self.moving.clear()

    def _tick(self, dt, elapsed):
        if self.estop_requested:
            self.estop_requested = False
            self.home_requested = False
            self._drive((0.0, 0.0))
            if self.homing:
                self._finish_home(complete=False)
            self._hold_all_moving()
            print('STOP.', flush=True)
            return
        if self.home_requested and not self.homing:
            self.home_requested = False
            self._begin_home()
        dirs, forward, turn, fine, active = self._merged()
        moving_input = any(dirs.values()) or forward or turn
        if self.homing:
            if not moving_input:
                self._home_step(elapsed)
                return
            # Any move command (joystick or keyboard) cancels HOME immediately.
            print('HOME cancelled by manual input.', flush=True)
            self._finish_home(complete=False)
            self.wait_neutral = False

        if self.wait_neutral:
            if active:
                if not self.wait_notice:
                    with self.input_lock:
                        busy = [n for n, s in self.sources.items() if s['active']]
                    print('Input ignored until all controls are released (active: {}).'.format(
                        busy), flush=True)
                    self.wait_notice = True
                return
            self.wait_neutral = False
            self.wait_notice = False
            print('Manual control resumed.', flush=True)
            return

        scale = FINE_SCALE if fine else 1.0
        for sid in SERVO_IDS:
            direction = SIGNS[sid] * dirs[sid]
            limits = self.limits[sid]
            if not direction:
                self.limit_reported.discard(sid)
                if sid in self.moving:
                    self.angles[sid] = self.bus.hold(sid)
                    self.moving.remove(sid)
                continue
            if sid not in self.moving:
                self.angles[sid] = self.bus.angle(sid)
                self.moving.add(sid)
            target = step_angle(self.angles[sid], direction, RATES[sid] * scale, dt, limits)
            if target != self.angles[sid]:
                self.limit_reported.discard(sid)
                self.bus.move(sid, target)
                self.angles[sid] = target
            elif sid not in self.limit_reported:
                print('Servo {} software limit: target={:.1f}, limits={}'.format(
                    sid, self.angles[sid], limits), flush=True)
                self.limit_reported.add(sid)

        self._drive(drive_mix(forward, TURN_SIGN * turn, DRIVE_MAX * scale))

    # ---- HOME
    def _begin_home(self):
        self._drive((0.0, 0.0))
        self.moving.update(HOME_ANGLES)
        for sid in HOME_ANGLES:
            self.angles[sid] = self.bus.hold(sid)
            self.bus.write(sid, self.ttl.ADDR_STS_GOAL_SPEED, HOME_SERVO_SPEED)
        self.homing = True
        self.home_started = self.home_last_report = time.monotonic()
        print('HOME: returning servos 1..5 to zero... (STOP cancels)', flush=True)

    def _finish_home(self, complete):
        if not complete:
            for sid in HOME_ANGLES:
                self.angles[sid] = self.bus.hold(sid)
        for sid in SERVO_IDS:
            self.bus.write(sid, self.ttl.ADDR_STS_GOAL_SPEED, SERVO_SPEED)
        self.moving.clear()
        self.homing = False
        self.wait_neutral = True
        if complete:
            self._set_relative_limits(HOME_ANGLES)
            print('ready!\nHOME complete. Release all controls to resume.', flush=True)

    def _home_step(self, elapsed):
        now = time.monotonic()
        actual = {sid: self.bus.angle(sid) for sid in HOME_ANGLES}
        report = {sid: (round(actual[sid], 1), HOME_ANGLES[sid]) for sid in HOME_ANGLES}
        if now - self.home_last_report >= 5.0:
            print('HOME actual/goal:', report, flush=True)
            self.home_last_report = now
        if now - self.home_started > HOME_TIMEOUT:
            print('HOME timeout; holding current pose. Actual/goal:', report, flush=True)
            print('Release all controls to resume manual control.', flush=True)
            self._finish_home(complete=False)
            return
        done = True
        home_dt = min(elapsed, 0.25)
        for sid, goal in HOME_ANGLES.items():
            remaining = goal - self.angles[sid]
            step = HOME_DEG_PER_SEC * home_dt
            self.angles[sid] += max(-step, min(step, remaining))
            self.bus.move(sid, self.angles[sid])
            if abs(remaining) > 1e-6 or abs(actual[sid] - goal) > HOME_TOLERANCE:
                done = False
        if done:
            self._finish_home(complete=True)

    # ---- shutdown
    def _safe_stop(self):
        if self.robot is not None:
            try:
                self._stop_wheels()
            except Exception as exc:
                print('Drive stop failed:', exc, flush=True)
        for sid in tuple(self.moving):
            try:
                self.bus.hold(sid)
            except Exception as exc:
                print('Servo hold failed:', exc, flush=True)
        self.moving.clear()

    def close(self):
        if self.closed:
            return
        self.running = False
        for server in self.servers:
            try:
                server.shutdown()
                server.server_close()
            except Exception as exc:
                print('Keyboard server close failed:', exc, flush=True)
        self.servers = []
        if self.thread is not None and self.thread is not threading.current_thread():
            self.thread.join(timeout=2.0)
        self._safe_stop()
        try:
            self.ttl.portClose()
        except Exception as exc:
            print('Servo port close failed:', exc, flush=True)
        self.closed = True
        print('Controller closed.', flush=True)


# ---------------------------------------------------------------- joystick
def joystick_loop(ctl, stop_event=None):
    """Blocking. Returns when START is pressed, stop_event is set, or on error."""
    stop_event = stop_event or threading.Event()
    try:
        with open(JOYSTICK, 'rb', buffering=0) as device:
            axis_map, button_map = joystick_maps(device)
            print('Axes:', list(enumerate(axis_map)), flush=True)
            print('Buttons:', list(enumerate(button_map)), flush=True)
            required = {JOINT_PLUS, JOINT_MINUS, GRIP_CLOSE, GRIP_OPEN, FINE_BUTTON,
                        STOP_BUTTON, HOME_BUTTON, ARM2_MODE_BUTTON}
            if not required.issubset(button_map):
                raise RuntimeError('Missing buttons: {}'.format(required - set(button_map)))
            if not {DRIVE_AXIS, TURN_AXIS, DPAD_AXIS}.issubset(axis_map):
                raise RuntimeError('Missing axes')
            if WRIST_MODE_BUTTON not in button_map:
                print('No {} button: servo 5 via joystick disabled.'.format(WRIST_MODE_BUTTON))
            print('A/B: pan | X/Y: grip close/open | D-pad: servo3 | R+D-pad: servo2 | '
                  'SELECT+D-pad: servo5 | L: fine | stick: drive | HOME | START: exit',
                  flush=True)

            pressed, axes, blocked = {}, {}, set()
            while not stop_event.is_set() and ctl.running:
                ready, _, _ = select.select([device], [], [], 0.1)
                if not ready:
                    continue
                event = device.read(8)
                if len(event) != 8:
                    raise RuntimeError('Joystick disconnected')
                _, value, kind, number = struct.unpack('=IhBB', event)
                initial = bool(kind & 0x80)
                kind &= 0x7f
                if kind == 1 and number < len(button_map):
                    name = button_map[number]
                    was = pressed.get(name, False)
                    if initial and value:
                        blocked.add(name)
                    if not value:
                        blocked.discard(name)
                    pressed[name] = bool(value) and name not in blocked
                    if (name in (ARM2_MODE_BUTTON, WRIST_MODE_BUTTON) and not initial
                            and pressed[name] != was and abs(axes.get(DPAD_AXIS, 0.0)) >= DEADZONE):
                        blocked.add(DPAD_AXIS)   # never transfer a held D-pad to another joint
                        axes[DPAD_AXIS] = 0.0
                    if not initial and DEBUG_BUTTONS:
                        print('Button {} [{}]: {}'.format(number, name, value), flush=True)
                    if pressed.get(STOP_BUTTON):
                        ctl.emergency_stop()
                        break
                    if name == HOME_BUTTON and not initial and pressed[name] and not was:
                        ctl.request_home()
                elif kind == 2 and number < len(axis_map):
                    name = axis_map[number]
                    norm = max(-1.0, min(1.0, value / 32767.0))
                    if initial and abs(norm) >= DEADZONE:
                        blocked.add(name)
                    if abs(norm) < DEADZONE:
                        blocked.discard(name)
                        norm = 0.0
                    axes[name] = 0.0 if name in blocked else norm

                dpad = -axes.get(DPAD_AXIS, 0.0)   # up = +
                if pressed.get(WRIST_MODE_BUTTON):
                    dpad_sid = WRIST_ID
                elif pressed.get(ARM2_MODE_BUTTON):
                    dpad_sid = ARM2_ID
                else:
                    dpad_sid = ARM_ID
                dirs = {
                    JOINT_ID: int(pressed.get(JOINT_PLUS, False)) - int(pressed.get(JOINT_MINUS, False)),
                    GRIPPER_ID: int(pressed.get(GRIP_CLOSE, False)) - int(pressed.get(GRIP_OPEN, False)),
                    dpad_sid: dpad,
                }
                forward = -stick_value(axes.get(DRIVE_AXIS, 0.0))
                turn = stick_value(axes.get(TURN_AXIS, 0.0))
                # Only axes we use; triggers (z/rz) can rest at -1 and would block forever.
                active = (any(pressed.values()) or
                          any(abs(axes.get(a, 0.0)) >= DEADZONE
                              for a in (DRIVE_AXIS, TURN_AXIS, DPAD_AXIS)))
                ctl.set_input('joystick', dirs, forward, turn,
                              fine=pressed.get(FINE_BUTTON, False), active=active)
    except Exception as exc:
        print('Joystick stopped:', repr(exc), flush=True)
    finally:
        ctl.clear_input('joystick')


def start_joystick(ctl):
    """Run the joystick in a background thread (for Jupyter). Returns stop Event."""
    stop_event = threading.Event()
    threading.Thread(target=joystick_loop, args=(ctl, stop_event), daemon=True).start()
    return stop_event


# ---------------------------------------------------------------- keyboard (web page)
KEY_PAGE = r'''<!doctype html><html><head><meta charset="utf-8"><title>JETANK keys</title>
<style>body{font-family:sans-serif;margin:0;padding:12px;background:#f4f4f4}
#pad{padding:18px;border:3px dashed #888;border-radius:8px;text-align:center;background:#fff;outline:none}
#pad:focus{border-color:#1a7f37;background:#effaf1}
button{font-size:16px;margin:8px 4px;padding:6px 18px}#st{font-family:monospace}</style></head>
<body><div id="pad" tabindex="0"><b>여기를 클릭한 뒤 키보드로 조작 (초록 테두리 = 입력 가능)</b><br>__HELP__</div>
<button id="stop" style="background:#d33;color:#fff">STOP</button>
<button id="home" style="background:#e9a400">HOME</button>
<div id="st">keys: -</div>
<script>
const CODES = __CODES__;
const held = new Set(); let shift = false;
const st = document.getElementById('st'), pad = document.getElementById('pad');
function send(cmd) {
  fetch('/key', {method: 'POST', headers: {'Content-Type': 'application/json'},
    body: JSON.stringify({keys: Array.from(held), shift: shift, cmd: cmd || null})})
    .then(r => { st.textContent = 'keys: ' + (Array.from(held).join(' ') || '-') + (shift ? ' (fine)' : '') + (cmd ? ' [' + cmd + ']' : ''); })
    .catch(e => { st.textContent = '연결 실패: ' + e; });
}
document.addEventListener('keydown', e => {
  shift = e.shiftKey;
  if (e.code === 'Space') { e.preventDefault(); held.clear(); send('stop'); return; }
  if (e.code === 'KeyP') { e.preventDefault(); if (!e.repeat) send('home'); return; }
  if (CODES.indexOf(e.code) >= 0) { e.preventDefault(); if (!held.has(e.code)) { held.add(e.code); send(); } }
  else if (e.key === 'Shift') send();
});
document.addEventListener('keyup', e => {
  shift = e.shiftKey;
  if (held.delete(e.code) || e.key === 'Shift') send();
});
window.addEventListener('blur', () => { held.clear(); send(); });
setInterval(() => { if (held.size) send(); }, 200);   // keep-alive while keys are held
document.getElementById('stop').onclick = () => { held.clear(); send('stop'); pad.focus(); };
document.getElementById('home').onclick = () => { send('home'); pad.focus(); };
pad.focus();
</script></body></html>'''


def _apply_keys(ctl, data):
    cmd = data.get('cmd')
    if cmd == 'stop':
        ctl.emergency_stop()
        return
    if cmd == 'home':
        ctl.request_home()
        return
    dirs = {}
    forward = turn = 0.0
    for code in data.get('keys') or []:
        if code in KEYMAP:
            sid, d = KEYMAP[code]
            dirs[sid] = dirs.get(sid, 0) + d
        elif code in DRIVE_KEYS:
            f, t = DRIVE_KEYS[code]
            forward += f
            turn += t * KEY_TURN
    if not dirs and not forward and not turn:
        ctl.clear_input('keyboard')
        return
    # The page resends every 200 ms while keys are held; silence -> stop after KEY_TIMEOUT.
    ctl.set_input('keyboard', dirs, clamp1(forward), clamp1(turn),
                  fine=bool(data.get('shift')), timeout=KEY_TIMEOUT)


def start_keyboard_server(ctl, port=KEY_PORT):
    import json
    from http.server import BaseHTTPRequestHandler, HTTPServer
    from socketserver import ThreadingMixIn

    page = (KEY_PAGE.replace('__HELP__', KEY_HELP)
            .replace('__CODES__', json.dumps(sorted(set(KEYMAP) | set(DRIVE_KEYS))))
            .encode('utf-8'))

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def do_GET(self):
            self.send_response(200)
            self.send_header('Content-Type', 'text/html; charset=utf-8')
            self.send_header('Content-Length', str(len(page)))
            self.end_headers()
            self.wfile.write(page)

        def do_POST(self):
            length = int(self.headers.get('Content-Length') or 0)
            try:
                _apply_keys(ctl, json.loads(self.rfile.read(length).decode('utf-8') or '{}'))
                self.send_response(204)
            except Exception as exc:
                print('Keyboard input error:', repr(exc), flush=True)
                self.send_response(400)
            self.end_headers()

    class Server(ThreadingMixIn, HTTPServer):
        daemon_threads = True
        allow_reuse_address = True

    server = Server(('0.0.0.0', port), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    ctl.servers.append(server)
    return server


def _local_ips():
    import socket
    ips = set()
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(('8.8.8.8', 80))
        ips.add(s.getsockname()[0])
        s.close()
    except OSError:
        pass
    return sorted(ips)


def keyboard_ui(ctl, port=KEY_PORT):
    """Start the key server and show it in the notebook. Click inside, then press keys."""
    from IPython.display import HTML, display
    if not ctl.servers:
        start_keyboard_server(ctl, port)
    frame_id = 'jetank_keys_{}'.format(int(time.time() * 1000))
    display(HTML(
        '<iframe id="{0}" style="width:100%;height:230px;border:1px solid #aaa"></iframe>'
        '<script>document.getElementById("{0}").src='
        '"http://" + window.location.hostname + ":{1}/";</script>'.format(frame_id, port)))
    for ip in _local_ips():
        print('키 박스가 안 보이면 노트북 브라우저 새 탭에서 열기: http://{}:{}/'.format(ip, port),
              flush=True)


# ---------------------------------------------------------------- CLI
def main():
    ctl = Controller()
    try:
        ctl.start()
        joystick_loop(ctl)
    except KeyboardInterrupt:
        print('Interrupted.', flush=True)
    finally:
        ctl.close()


if __name__ == '__main__':
    main()
