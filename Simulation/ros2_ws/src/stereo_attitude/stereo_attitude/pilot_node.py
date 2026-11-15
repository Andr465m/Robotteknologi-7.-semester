"""Pilot: flies the PX4 plane from ROS over MAVLink, by attitude or on an auto pattern.

Attitude flight uses PX4's fixed-wing STABILIZED mode: the stick sets the roll and
pitch angles and PX4's attitude controller holds them (coordinated turns). The
throttle is not on a stick: a discrete PI controller with integral action and
anti-windup (Robot Mobility lectures 3 and 5) holds the airspeed setpoint.

    sub  /pilot/stick   geometry_msgs/Twist  Foxglove Teleop d-pad: angular.x = roll right (+),
                        angular.y = pitch up (+). Moves the attitude setpoint while held;
                        the setpoint stays where it is left (/pilot/level centres it).
                        Pitch is relative to level flight (pitch_trim_deg).
    sub  /pilot/speed   geometry_msgs/Twist  second d-pad: linear.x = airspeed setpoint up/down,
                        angular.z = rudder (only while held)
    sub  /joy           sensor_msgs/Joy      gamepad / on-screen joystick (absolute, centred
                        when released); axes and signs in params.yaml
    sub  /pilot/attitude_setpoint  geometry_msgs/Vector3  x = roll, y = pitch [rad] (absolute,
                        for scripts such as scenario_node)
    sub  /pilot/altitude  std_msgs/Float64  height setpoint above home [m] (Foxglove Publish panel;
                        also the parameter `altitude`). Take off, Circle, Line and Hold fly at it;
                        a new value during one of them sends the plane up/down to it at once.
    srv  /pilot/takeoff, /pilot/circle, /pilot/line, /pilot/survey, /pilot/hold,
         /pilot/attitude (attitude flight), /pilot/level        std_srvs/Trigger
    pub  /pilot/setpoint  geometry_msgs/Vector3Stamped  roll, pitch setpoint [rad] (absolute, incl. the
                          trim), throttle [0-1]
    pub  /pilot/airspeed  geometry_msgs/Vector3Stamped  airspeed, its setpoint [m/s], height
                          above home [m]
    pub  /pilot/height    geometry_msgs/Vector3Stamped  x = height above home, y = its setpoint [m]
    pub  /pilot/status    std_msgs/String

Take off: PX4's Takeoff mode to `takeoff_altitude`, then the plane circles over home
and climbs to the height setpoint (default 3000 m).

Survey: a "lawnmower" centred on home for the experiment flights (experiment_node):
east-west legs of `survey_width`, `survey_spacing` apart from south to north, repeated.

Safety: in attitude flight below `min_altitude` the plane is sent up again (Hold at
the height setpoint), and below the minimum airspeed the pitch setpoint is limited to
nose-down. Stick input while an auto pattern is flown switches to attitude flight.
PX4 itself keeps flying on its own (clean) sensors and GPS.
"""
import math
import os
import queue
import threading
import time

import rclpy
from geometry_msgs.msg import Twist, Vector3, Vector3Stamped
from pymavlink import mavutil
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import Float64, String
from std_srvs.srv import Trigger

M = mavutil.mavlink
STABILIZED, AUTO = 7, 4                       # PX4 custom main modes
AUTO_SUB = {2: 'TAKEOFF', 3: 'HOLD', 4: 'MISSION', 5: 'RETURN', 6: 'LAND'}
MAIN = {1: 'MANUAL', 2: 'ALTITUDE', 3: 'POSITION', 5: 'ACRO', 6: 'OFFBOARD', 7: 'ATTITUDE'}


def offset(home, north, east):
    """lat/lon of a point north/east [m] of home (flat earth is fine here)."""
    lat, lon, _ = home
    return lat + north / 111_320.0, lon + east / (111_320.0 * math.cos(math.radians(lat)))


class AirspeedPI:
    """u = u_trim + Kp e + Ki x_I with e = V_ref - V (discrete time, step Ts).

    Anti-windup as in the industrial version of lecture 5: the integral state
    only accumulates while the throttle is inside its limits."""

    def __init__(self, kp, ki, u_trim, u_min, u_max):
        self.kp, self.ki, self.u_trim, self.u_min, self.u_max = kp, ki, u_trim, u_min, u_max
        self.x_i = 0.0

    def reset(self):
        self.x_i = 0.0

    def step(self, v_ref, v, ts):
        e = v_ref - v
        u = self.u_trim + self.kp * e + self.ki * self.x_i
        if self.u_min <= u <= self.u_max:
            self.x_i += e * ts
        return min(max(u, self.u_min), self.u_max)


class PilotNode(Node):
    def __init__(self):
        super().__init__('pilot')
        s = float(os.environ.get('PLANE_SPAN') or 4.8)   # plane size (scripts/make_plane.py)
        par = self.declare_parameter
        self.url = par('url', 'udpin:0.0.0.0:14540').value
        self.takeoff_alt = par('takeoff_altitude', 30.0 * s).value   # PX4 Takeoff mode, then climb
        self.altitude = par('altitude', 3000.0).value                # height setpoint above home
        self.radius = par('circle_radius', 80.0 * s).value
        self.length = par('line_length', 800.0 * s).value
        self.survey_width = par('survey_width', 8000.0).value       # [m], absolute like the altitude
        self.survey_spacing = par('survey_spacing', 1000.0).value
        self.min_alt = par('min_altitude', 15.0 * s).value
        self.max_roll = math.radians(par('max_roll_deg', 45.0).value)
        self.max_pitch = math.radians(par('max_pitch_deg', 25.0).value)
        # Body pitch of level flight at the trim airspeed: the stick's pitch is
        # relative to it, so a centred stick flies level (measured: about -3 deg)
        self.pitch_trim = math.radians(par('pitch_trim_deg', -3.0).value)
        self.roll_rate = math.radians(par('stick_roll_rate_deg', 30.0).value)
        self.pitch_rate = math.radians(par('stick_pitch_rate_deg', 10.0).value)
        self.speed_rate = par('stick_speed_rate', 2.0).value * math.sqrt(s)
        kp = par('airspeed_kp', 0.08).value / math.sqrt(s)
        ki = par('airspeed_ki', 0.03).value / s
        thr_min = par('throttle_min', 0.05).value
        thr_max = par('throttle_max', 1.0).value
        self.joy_axes = {k: (par(f'joy_{k}_axis', a).value, par(f'joy_{k}_sign', g).value)
                         for k, a, g in [('roll', 2, -1.0), ('pitch', 3, -1.0), ('yaw', 0, -1.0),
                                         ('speed', 1, 1.0)]}
        self.joy_deadzone = par('joy_deadzone', 0.05).value
        self.rate = par('send_rate', 25.0).value

        self.lock = threading.Lock()
        self.jobs = queue.Queue()
        self.mav = None
        self.home = None
        self.hb = None                # PX4's latest HEARTBEAT
        self.alt = math.nan           # height above home [m]
        self.lat_lon = None
        self.airspeed = math.nan
        self.v_trim = 15.0 * math.sqrt(s)
        self.v_min = 10.0 * math.sqrt(s)
        self.v_ref = self.v_trim
        self.pi = AirspeedPI(kp, ki, 0.6, thr_min, thr_max)
        self.sp = [0.0, 0.0]          # roll, pitch setpoint [rad]
        self.throttle = 0.0
        self.rudder = 0.0
        self.t_rudder = 0.0
        self.joy = None               # (time, roll, pitch, yaw) from /joy
        self.t_takeover = 0.0
        self.recovering = False
        self.want_attitude = False    # attitude flight requested (PX4's heartbeat is only 1 Hz)
        self.t_attitude = 0.0
        self.pattern = None           # auto pattern flown: circle, hold, line, survey (re-flown at a new height)
        self.centre = None            # (lat, lon) of the circle / hold

        self.create_subscription(Twist, 'pilot/stick', self.on_stick, 10)
        self.create_subscription(Twist, 'pilot/speed', self.on_speed, 10)
        self.create_subscription(Joy, 'joy', self.on_joy, 10)
        self.create_subscription(Vector3, 'pilot/attitude_setpoint', self.on_setpoint, 10)
        self.create_subscription(Float64, 'pilot/altitude', lambda m: self.set_altitude(m.data), 10)
        for name in ('takeoff', 'circle', 'line', 'survey', 'hold', 'attitude', 'level'):
            self.create_service(Trigger, f'pilot/{name}', self.service(name))
        self.pub_sp = self.create_publisher(Vector3Stamped, 'pilot/setpoint', 10)
        self.pub_speed = self.create_publisher(Vector3Stamped, 'pilot/airspeed', 10)
        self.pub_height = self.create_publisher(Vector3Stamped, 'pilot/height', 10)
        self.pub_status = self.create_publisher(String, 'pilot/status', 10)
        self.create_timer(0.1, self.publish)
        self.add_on_set_parameters_callback(self.on_params)

        self.running = True
        threading.Thread(target=self.worker, daemon=True).start()
        threading.Thread(target=self.sender, daemon=True).start()

    # ============================================================ ROS inputs
    def on_params(self, params):
        """Pattern sizes can be changed while flying (ros2 run stereo_attitude fly ...)."""
        fields = {'takeoff_altitude': 'takeoff_alt', 'circle_radius': 'radius', 'line_length': 'length',
                  'survey_width': 'survey_width', 'survey_spacing': 'survey_spacing',
                  'min_altitude': 'min_alt'}
        for p in params:
            if p.name in fields:
                setattr(self, fields[p.name], float(p.value))
            elif p.name == 'altitude':
                self.set_altitude(p.value)
        return SetParametersResult(successful=True)

    def set_altitude(self, height):
        """New height setpoint: the auto pattern being flown is flown again at it."""
        height = float(height)
        if not math.isfinite(height) or height < self.min_alt:
            self.get_logger().warn(f'height setpoint {height:.0f} m ignored (minimum {self.min_alt:.0f} m)')
            return
        self.altitude = height
        self.get_logger().info(f'height setpoint {height:.0f} m')
        if self.airborne() and self.pattern is not None:
            self.jobs.put('altitude')

    def service(self, name):
        def callback(_request, response):
            if name == 'level':
                with self.lock:
                    self.sp = [0.0, 0.0]
                response.success, response.message = True, 'wings level, pitch 0'
            elif self.mav is None or self.home is None:
                response.success, response.message = False, 'not connected to PX4 yet'
            else:
                self.jobs.put(name)
                response.success, response.message = True, f'{name}: queued'
            self.get_logger().info(f'/pilot/{name}: {response.message}')
            return response
        return callback

    def airborne(self):
        return self.alt > 5.0

    def take_over(self):
        """Stick input during an auto pattern: switch to attitude flight."""
        if self.airborne() and self.mode() not in ('ATTITUDE', 'TAKEOFF') \
                and time.monotonic() - self.t_takeover > 3.0:
            self.t_takeover = time.monotonic()
            self.jobs.put('attitude')

    def on_stick(self, msg):
        dt = 1.0 / 20.0                      # Teleop publish rate (layout)
        with self.lock:
            self.sp[0] = max(-self.max_roll, min(self.max_roll, self.sp[0] + msg.angular.x * self.roll_rate * dt))
            self.sp[1] = max(-self.max_pitch, min(self.max_pitch, self.sp[1] + msg.angular.y * self.pitch_rate * dt))
        if msg.angular.x or msg.angular.y:
            self.take_over()

    def on_setpoint(self, msg):
        with self.lock:
            self.sp = [max(-self.max_roll, min(self.max_roll, msg.x)),
                       max(-self.max_pitch, min(self.max_pitch, msg.y))]

    def on_speed(self, msg):
        with self.lock:
            self.v_ref = max(self.v_min, min(2.0 * self.v_trim, self.v_ref + msg.linear.x * self.speed_rate / 20.0))
            self.rudder, self.t_rudder = max(-1.0, min(1.0, msg.angular.z)), time.monotonic()

    def on_joy(self, msg):
        def axis(name):
            i, sign = self.joy_axes[name]
            v = sign * msg.axes[i] if 0 <= i < len(msg.axes) else 0.0
            return 0.0 if abs(v) < self.joy_deadzone else max(-1.0, min(1.0, v))
        roll, pitch, yaw, speed = axis('roll'), axis('pitch'), axis('yaw'), axis('speed')
        with self.lock:
            self.joy = (time.monotonic(), roll, pitch, yaw)
            self.v_ref = max(self.v_min, min(2.0 * self.v_trim, self.v_ref + speed * self.speed_rate / 20.0))
        if max(abs(roll), abs(pitch)) > 0.2:
            self.take_over()

    # ======================================================== MAVLink side
    def mode(self):
        if self.hb is None:
            return 'unknown'
        main, sub = (self.hb.custom_mode >> 16) & 0xFF, (self.hb.custom_mode >> 24) & 0xFF
        return AUTO_SUB.get(sub, f'AUTO {sub}') if main == AUTO else MAIN.get(main, f'mode {main}')

    def armed(self):
        return self.hb is not None and bool(self.hb.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED)

    def on_message(self, _mav, msg):
        """mavutil hook: called for every received message."""
        kind = msg.get_type()
        if kind == 'HEARTBEAT' and msg.autopilot == M.MAV_AUTOPILOT_PX4:
            self.hb = msg
        elif kind == 'GLOBAL_POSITION_INT':
            self.alt, self.lat_lon = msg.relative_alt * 1e-3, (msg.lat * 1e-7, msg.lon * 1e-7)
        elif kind == 'VFR_HUD':
            self.airspeed = msg.airspeed
        elif kind == 'STATUSTEXT' and msg.severity <= M.MAV_SEVERITY_WARNING:
            self.get_logger().warn(f'PX4: {msg.text}')

    def connect(self):
        self.get_logger().info(f'connecting to PX4 on {self.url} ...')
        mav = mavutil.mavlink_connection(self.url, source_system=245)
        mav.message_hooks.append(self.on_message)
        while self.running:          # PX4's own heartbeat (not QGC's, if it is forwarded)
            hb = mav.recv_match(type='HEARTBEAT', blocking=True, timeout=1)
            if hb is not None and hb.autopilot == M.MAV_AUTOPILOT_PX4:
                mav.target_system, mav.target_component = hb.get_srcSystem(), hb.get_srcComponent()
                break
        self.mav = mav
        for msg_id, hz in [(M.MAVLINK_MSG_ID_VFR_HUD, 10), (M.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 10)]:
            self.command(M.MAV_CMD_SET_MESSAGE_INTERVAL, msg_id, 1e6 / hz)
        # Stick scaling of STABILIZED mode: roll = y * FW_MAN_R_MAX, pitch = -x * FW_MAN_P_MAX
        self.set_param('FW_MAN_R_MAX', math.degrees(self.max_roll))
        self.set_param('FW_MAN_P_MAX', math.degrees(self.max_pitch))
        self.v_trim = self.get_param('FW_AIRSPD_TRIM', self.v_trim)
        self.v_min = self.get_param('FW_AIRSPD_MIN', self.v_min)
        self.pi.u_trim = self.get_param('FW_THR_TRIM', self.pi.u_trim)
        self.v_ref = self.v_trim
        self.get_logger().info('waiting for the home position (PX4 estimator ready) ...')
        while self.running and self.home is None:
            self.command(M.MAV_CMD_REQUEST_MESSAGE, M.MAVLINK_MSG_ID_HOME_POSITION, timeout=1)
            msg = mav.recv_match(type='HOME_POSITION', blocking=True, timeout=2)
            if msg is not None:
                self.home = (msg.latitude * 1e-7, msg.longitude * 1e-7, msg.altitude * 1e-3)
        self.get_logger().info(f'connected: trim airspeed {self.v_trim:.1f} m/s, trim throttle '
                               f'{self.pi.u_trim:.2f}. Ready: /pilot/takeoff')

    def command(self, cmd, *params, timeout=3.0):
        """COMMAND_LONG -> ACK result (None on timeout)."""
        p = list(params) + [0.0] * (7 - len(params))
        self.mav.mav.command_long_send(self.mav.target_system, self.mav.target_component, cmd, 0, *p)
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            ack = self.mav.recv_match(type='COMMAND_ACK', blocking=True, timeout=0.5)
            if ack is not None and ack.command == cmd:
                return ack.result
        return None

    def set_param(self, name, value):
        self.mav.mav.param_set_send(self.mav.target_system, self.mav.target_component, name.encode(),
                                    float(value), M.MAV_PARAM_TYPE_REAL32)
        self.mav.recv_match(type='PARAM_VALUE', blocking=True, timeout=2)

    def get_param(self, name, default):
        for _ in range(3):
            self.mav.mav.param_request_read_send(self.mav.target_system, self.mav.target_component,
                                                 name.encode(), -1)
            end = time.monotonic() + 1.0
            while time.monotonic() < end:
                msg = self.mav.recv_match(type='PARAM_VALUE', blocking=True, timeout=0.5)
                if msg is not None and msg.param_id == name:
                    return msg.param_value
        self.get_logger().warn(f'could not read {name}, using {default:.2f}')
        return default

    def set_mode(self, main, sub=0):
        return self.command(M.MAV_CMD_DO_SET_MODE, M.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, main, sub)

    def reposition(self, lat, lon, alt, radius):
        """Fly to (lat, lon) and loiter there (Hold) at alt above home."""
        for _ in range(5):
            self.mav.mav.command_int_send(
                self.mav.target_system, self.mav.target_component, M.MAV_FRAME_GLOBAL,
                M.MAV_CMD_DO_REPOSITION, 0, 0, -1, M.MAV_DO_REPOSITION_FLAGS_CHANGE_MODE, radius,
                math.nan, int(lat * 1e7), int(lon * 1e7), self.home[2] + alt)
            ack = self.mav.recv_match(type='COMMAND_ACK', blocking=True, timeout=2)
            if ack is not None and ack.result == M.MAV_RESULT_ACCEPTED:
                return True
        return False

    # ------------------------------------------------------------ the jobs
    def climb_out(self):
        """Arm and take off (PX4 Takeoff mode) to takeoff_altitude, if still on the ground."""
        if self.airborne():
            return
        self.set_param('MIS_TAKEOFF_ALT', self.takeoff_alt)
        for _ in range(30):        # Takeoff mode at MIS_TAKEOFF_ALT (NaN = here), then arm
            if self.command(M.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, math.nan, math.nan, math.nan,
                            math.nan) == M.MAV_RESULT_ACCEPTED \
                    and self.command(M.MAV_CMD_COMPONENT_ARM_DISARM, 1) == M.MAV_RESULT_ACCEPTED:
                break
            self.get_logger().warn('take-off/arm rejected (still initialising?), retrying in 2 s')
            time.sleep(2)
        else:
            raise RuntimeError('PX4 does not accept the take-off')
        self.get_logger().info(f'taking off to {self.takeoff_alt:.0f} m ...')
        end = time.monotonic() + 240
        while self.alt < 0.9 * self.takeoff_alt:
            if time.monotonic() > end or self.mode() == 'RETURN':
                raise RuntimeError(f'take-off did not finish (mode {self.mode()})')
            self.mav.recv_match(blocking=True, timeout=0.2)
        self.get_logger().info(f'take-off done at {self.alt:.0f} m')

    def loiter(self, lat, lon, pattern):
        """Circle around (lat, lon) at the height setpoint (PX4 Hold)."""
        self.set_param('NAV_LOITER_RAD', self.radius)
        if not self.reposition(lat, lon, self.altitude, self.radius):
            raise RuntimeError(f'PX4 rejected the {pattern}')
        self.pattern, self.centre = pattern, (lat, lon)
        self.get_logger().info(f'{pattern}: radius {self.radius:.0f} m, flying to {self.altitude:.0f} m '
                               f'(now {self.alt:.0f} m)')

    def job_takeoff(self):
        """Take off, then circle over home while climbing to the height setpoint."""
        self.climb_out()
        self.loiter(*offset(self.home, 0, 0), 'circle')

    def job_circle(self):
        self.job_takeoff()

    def job_altitude(self):
        """Fly the current auto pattern again at the new height setpoint."""
        if self.pattern == 'line':
            self.job_line()
        elif self.pattern == 'survey':
            self.job_survey()
        elif self.pattern in ('circle', 'hold'):
            self.loiter(*self.centre, self.pattern)

    def job_line(self):
        """Mission A -> B -> jump to A (repeated), east-west through home."""
        self.climb_out()
        self.fly_mission([offset(self.home, 0, -self.length / 2), offset(self.home, 0, self.length / 2)])
        self.pattern = 'line'
        self.get_logger().info(f'line: {self.length:.0f} m east-west legs at {self.altitude:.0f} m')

    def job_survey(self):
        """Lawnmower centred on home: east-west legs from south to north, repeated."""
        self.climb_out()
        w, gap = self.survey_width, self.survey_spacing
        legs = int(round(w / gap)) + 1
        points = []
        for i in range(legs):
            north = -w / 2 + i * gap
            for east in ((-w / 2, w / 2) if i % 2 == 0 else (w / 2, -w / 2)):
                points.append(offset(self.home, north, east))
        self.fly_mission(points)
        self.pattern = 'survey'
        self.get_logger().info(f'survey: {legs} legs of {w / 1000:.1f} km, {gap:.0f} m apart '
                               f'({(legs * w + (legs - 1) * gap) / 1000:.0f} km per round) at '
                               f'{self.altitude:.0f} m')

    def fly_mission(self, points):
        """Upload waypoints (lat, lon) at the height setpoint plus a jump back to the
        first one (repeated), and start the mission."""
        alt = self.altitude
        items = [(M.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, M.MAV_CMD_NAV_WAYPOINT, (0, 0, 0, math.nan), p, alt)
                 for p in points]
        items.append((M.MAV_FRAME_MISSION, M.MAV_CMD_DO_JUMP, (0, 1000, 0, 0), (0, 0), 0))
        self.mav.mav.mission_count_send(self.mav.target_system, self.mav.target_component, len(items),
                                        M.MAV_MISSION_TYPE_MISSION)
        while True:
            msg = self.mav.recv_match(type=['MISSION_REQUEST_INT', 'MISSION_REQUEST', 'MISSION_ACK'],
                                      blocking=True, timeout=5)
            if msg is None:
                raise RuntimeError('mission upload timed out')
            if msg.get_type() == 'MISSION_ACK':
                if msg.type != M.MAV_MISSION_ACCEPTED:
                    raise RuntimeError(f'PX4 rejected the mission upload (MAV_MISSION_RESULT {msg.type})')
                break
            frame, cmd, (p1, p2, p3, p4), (lat, lon), z = items[msg.seq]
            self.mav.mav.mission_item_int_send(
                self.mav.target_system, self.mav.target_component, msg.seq, frame, cmd, 0, 1,
                p1, p2, p3, p4, int(lat * 1e7), int(lon * 1e7), z, M.MAV_MISSION_TYPE_MISSION)
        # PX4 checks a new mission in the background: a start right after the upload
        # is denied ("No valid mission") until that check is done
        for _ in range(10):
            time.sleep(0.5)
            if self.command(M.MAV_CMD_MISSION_START, 0, 0) == M.MAV_RESULT_ACCEPTED:
                break
        else:
            raise RuntimeError('PX4 rejected the mission start')

    def job_hold(self):
        if not self.airborne() or self.lat_lon is None:
            raise RuntimeError('not flying')
        self.loiter(*self.lat_lon, 'hold')

    def job_attitude(self):
        if not self.airborne():
            raise RuntimeError('take off first (/pilot/takeoff): attitude flight starts in the air')
        self.pattern = None           # the stick flies now (pitch sets the climb)
        with self.lock:
            self.sp = [0.0, 0.0]
            self.pi.reset()
            self.throttle = self.pi.u_trim
            self.want_attitude, self.t_attitude = True, time.monotonic()
        if self.set_mode(STABILIZED) != M.MAV_RESULT_ACCEPTED:
            self.want_attitude = False
            raise RuntimeError('PX4 rejected attitude (Stabilized) mode')
        self.get_logger().info('attitude flight: the stick sets roll and pitch, the airspeed is held')

    def worker(self):
        """Owns the MAVLink connection: runs the queued jobs, else reads messages."""
        self.connect()
        while self.running:
            try:
                job = self.jobs.get(timeout=0.05)
            except queue.Empty:
                while self.mav.recv_match(blocking=False) is not None:
                    pass
                continue
            if job != 'attitude':
                self.want_attitude = False
            try:
                getattr(self, f'job_{job}')()
            except Exception as e:   # noqa: BLE001  (report and carry on)
                self.get_logger().error(f'{job} failed: {e}')
            finally:
                self.recovering = False

    def sender(self):
        """MANUAL_CONTROL at a steady rate (PX4 needs it continuously as its 'RC')."""
        ts = 1.0 / self.rate
        while self.running:
            time.sleep(ts)
            if self.mav is None:
                continue
            now = time.monotonic()
            with self.lock:
                if self.joy is not None and now - self.joy[0] < 0.5:
                    self.sp = [self.joy[1] * self.max_roll, self.joy[2] * self.max_pitch]
                    yaw = self.joy[3]
                elif self.joy is not None:           # joystick gone: centre the sticks once
                    self.sp, self.joy, yaw = [0.0, 0.0], None, 0.0
                else:
                    yaw = self.rudder if now - self.t_rudder < 0.3 else 0.0
                roll, pitch = self.sp
                attitude = self.want_attitude and (self.mode() == 'ATTITUDE' or now - self.t_attitude < 3.0)
                if attitude and self.airspeed < self.v_min:
                    pitch = min(pitch, 0.0)          # stall protection: no nose-up when slow
                pitch += self.pitch_trim             # stick 0 = level flight
                if attitude and not math.isnan(self.airspeed):
                    self.throttle = self.pi.step(self.v_ref, self.airspeed, ts)
            if attitude and self.alt < self.min_alt and not self.recovering:
                self.recovering = True
                self.get_logger().warn(f'below {self.min_alt:.0f} m: climbing back (Hold)')
                self.jobs.put('hold')
            x = -1000.0 * pitch / self.max_pitch
            y = 1000.0 * roll / self.max_roll
            self.mav.mav.manual_control_send(self.mav.target_system, int(max(-1000, min(1000, x))),
                                             int(max(-1000, min(1000, y))), int(1000 * self.throttle),
                                             int(1000 * max(-1.0, min(1.0, yaw))), 0)

    # --------------------------------------------------------------- outputs
    def publish(self):
        stamp = self.get_clock().now().to_msg()
        sp = Vector3Stamped()
        sp.header.stamp = stamp
        # absolute attitude setpoint (what PX4 holds), comparable with the true attitude
        sp.vector.x, sp.vector.y = float(self.sp[0]), float(self.sp[1] + self.pitch_trim)
        sp.vector.z = float(self.throttle)
        self.pub_sp.publish(sp)
        speed = Vector3Stamped()
        speed.header.stamp = stamp
        speed.vector.x, speed.vector.y, speed.vector.z = float(self.airspeed), float(self.v_ref), float(self.alt)
        self.pub_speed.publish(speed)
        height = Vector3Stamped()
        height.header.stamp = stamp
        height.vector.x, height.vector.y = float(self.alt), float(self.altitude)
        self.pub_height.publish(height)
        if self.mav is None:
            text = 'connecting to PX4 ...'
        elif self.home is None:
            text = 'waiting for the PX4 estimator (home position) ...'
        else:
            text = (f'{self.mode()} {"armed" if self.armed() else "disarmed"} | height {self.alt:.0f} m '
                    f'(set {self.altitude:.0f}) | '
                    f'airspeed {self.airspeed:.1f} (set {self.v_ref:.1f}) m/s | stick roll '
                    f'{math.degrees(self.sp[0]):+.0f} pitch {math.degrees(self.sp[1]):+.0f} deg | '
                    f'throttle {self.throttle:.2f} | queue {self.jobs.qsize()}')
        self.pub_status.publish(String(data=text))

    def destroy_node(self):
        self.running = False
        super().destroy_node()


def main():
    rclpy.init()
    node = PilotNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()


if __name__ == '__main__':
    main()
