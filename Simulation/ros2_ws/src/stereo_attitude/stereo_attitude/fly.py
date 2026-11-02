"""Make the PX4 Cessna take off and fly a steady pattern (MAVLink, no ROS).

    ros2 run stereo_attitude fly --pattern circle            # loiter circle over home
    ros2 run stereo_attitude fly --pattern line              # straight legs back and forth

circle : constant bank angle, roll ~ atan(v^2 / (g * radius)) (about 15 deg at 80 m)
line   : a racetrack mission, wings level on the long straight legs

PX4 itself still uses GPS and its own (clean) IMU to fly; the drifting IMU
only goes into our estimator.
"""
import argparse
import math
import os
import time

from pymavlink import mavutil

M = mavutil.mavlink


def connect(url):
    print(f'connecting to PX4 on {url} ...')
    mav = mavutil.mavlink_connection(url, source_system=245)
    # Wait for PX4's own heartbeat: with QGC connected, its heartbeats are
    # forwarded here too and must not be taken for the autopilot
    while True:
        hb = mav.recv_match(type='HEARTBEAT', blocking=True)
        if hb.autopilot == M.MAV_AUTOPILOT_PX4:
            mav.target_system, mav.target_component = hb.get_srcSystem(), hb.get_srcComponent()
            break
    print(f'connected to system {mav.target_system}')
    return mav


def last_px4_message(mav):
    """PX4's latest text message (it explains rejected commands)."""
    end = time.time() + 1.0
    while time.time() < end:   # it may arrive just after the ACK
        mav.recv_match(type='STATUSTEXT', blocking=True, timeout=0.2)
    msg = mav.messages.get('STATUSTEXT')
    return msg.text if msg is not None else 'no message'


def command(mav, cmd, *params, timeout=3.0):
    """Send COMMAND_LONG and return the ACK result (None on timeout)."""
    p = list(params) + [0.0] * (7 - len(params))
    mav.mav.command_long_send(mav.target_system, mav.target_component, cmd, 0, *p)
    end = time.time() + timeout
    while time.time() < end:
        ack = mav.recv_match(type='COMMAND_ACK', blocking=True, timeout=0.5)
        if ack is not None and ack.command == cmd:
            return ack.result
    return None


def set_param(mav, name, value):
    """Set a float parameter."""
    mav.mav.param_set_send(mav.target_system, mav.target_component, name.encode(),
                           float(value), M.MAV_PARAM_TYPE_REAL32)
    mav.recv_match(type='PARAM_VALUE', blocking=True, timeout=2)


def get_home(mav):
    """Home position (lat, lon [deg], alt AMSL [m]); available once GPS is good."""
    print('waiting for home position (GPS + estimator ready) ...')
    while True:
        command(mav, M.MAV_CMD_REQUEST_MESSAGE, M.MAVLINK_MSG_ID_HOME_POSITION, timeout=1)
        msg = mav.recv_match(type='HOME_POSITION', blocking=True, timeout=2)
        if msg is not None:
            return msg.latitude * 1e-7, msg.longitude * 1e-7, msg.altitude * 1e-3


def offset(home, north, east):
    """lat/lon of a point north/east [m] of home (flat earth is fine here)."""
    lat, lon, _ = home
    return (lat + north / 111_320.0,
            lon + east / (111_320.0 * math.cos(math.radians(lat))))


def take_off(mav, altitude):
    # Already in the air (e.g. switching from circle to line): a take-off command
    # would put PX4 in Takeoff mode, from which it denies the next pattern
    pos = mav.recv_match(type='GLOBAL_POSITION_INT', blocking=True, timeout=3)
    if pos is not None and pos.relative_alt * 1e-3 > 5.0:
        print(f'already flying at {pos.relative_alt * 1e-3:.0f} m, skipping take-off')
        return

    set_param(mav, 'MIS_TAKEOFF_ALT', altitude)
    print('arming and taking off ...')
    while True:
        # Switch to Takeoff mode (NaN = here, at MIS_TAKEOFF_ALT), then arm
        takeoff = command(mav, M.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, math.nan, math.nan, math.nan, math.nan)
        if takeoff == M.MAV_RESULT_ACCEPTED:
            if command(mav, M.MAV_CMD_COMPONENT_ARM_DISARM, 1) == M.MAV_RESULT_ACCEPTED:
                break
        print('  takeoff/arm rejected (still initialising?), retrying in 2 s')
        time.sleep(2)

    while True:
        msg = mav.recv_match(type=['GLOBAL_POSITION_INT', 'STATUSTEXT'], blocking=True, timeout=2)
        if msg is None:
            continue
        if msg.get_type() == 'STATUSTEXT':
            # PX4 warnings, e.g. a failsafe that aborts the climb
            if msg.severity <= M.MAV_SEVERITY_WARNING:
                print(f'\n  PX4: {msg.text}')
                if 'Return' in msg.text or 'failsafe' in msg.text.lower():
                    raise RuntimeError('PX4 left the take-off (failsafe), see the PX4 terminal')
            continue
        alt = msg.relative_alt * 1e-3
        print(f'\r  altitude {alt:5.1f} m', end='')
        if alt > 0.9 * altitude:
            print()
            return


def fly_circle(mav, home, altitude, radius):
    """Loiter (Hold mode) around home with the given radius."""
    set_param(mav, 'NAV_LOITER_RAD', radius)
    lat, lon = offset(home, 0, 0)
    result = None
    for _ in range(5):
        mav.mav.command_int_send(
            mav.target_system, mav.target_component, M.MAV_FRAME_GLOBAL,
            M.MAV_CMD_DO_REPOSITION, 0, 0,
            -1, M.MAV_DO_REPOSITION_FLAGS_CHANGE_MODE, radius, math.nan,
            int(lat * 1e7), int(lon * 1e7), home[2] + altitude)
        ack = mav.recv_match(type='COMMAND_ACK', blocking=True, timeout=2)
        result = None if ack is None else ack.result
        if result == M.MAV_RESULT_ACCEPTED:
            break
    if result != M.MAV_RESULT_ACCEPTED:
        raise RuntimeError(f'PX4 rejected the circle (ack {result}): {last_px4_message(mav)}')
    print(f'circle: radius {radius} m at {altitude} m around home')


def fly_line(mav, home, altitude, length):
    """Upload and start a mission A -> B -> jump to A (repeated), along east-west."""
    # (needs MIS_TKO_LAND_REQ = 0, set in the airframe, as there is no landing)
    a = offset(home, 0, -length / 2)
    b = offset(home, 0, +length / 2)
    items = [
        (M.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, M.MAV_CMD_NAV_WAYPOINT, (0, 0, 0, math.nan), a, altitude),
        (M.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, M.MAV_CMD_NAV_WAYPOINT, (0, 0, 0, math.nan), b, altitude),
        (M.MAV_FRAME_MISSION, M.MAV_CMD_DO_JUMP, (0, 1000, 0, 0), (0, 0), 0),   # back to item 0
    ]
    mav.mav.mission_count_send(mav.target_system, mav.target_component, len(items),
                               M.MAV_MISSION_TYPE_MISSION)
    while True:
        msg = mav.recv_match(type=['MISSION_REQUEST_INT', 'MISSION_REQUEST', 'MISSION_ACK'],
                             blocking=True, timeout=5)
        if msg is None:
            raise RuntimeError('mission upload timed out')
        if msg.get_type() == 'MISSION_ACK':
            break
        frame, cmd, (p1, p2, p3, p4), (lat, lon), alt = items[msg.seq]
        mav.mav.mission_item_int_send(
            mav.target_system, mav.target_component, msg.seq, frame, cmd, 0, 1,
            p1, p2, p3, p4, int(lat * 1e7), int(lon * 1e7), alt, M.MAV_MISSION_TYPE_MISSION)
    print(f'mission uploaded (ack {msg.type}), starting')
    result = command(mav, M.MAV_CMD_MISSION_START, 0, 0)
    if result != M.MAV_RESULT_ACCEPTED:
        raise RuntimeError(f'PX4 rejected the mission start (ack {result}): {last_px4_message(mav)}')
    print(f'line: {length} m east-west legs at {altitude} m')


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    # Defaults grow with the plane (PLANE_SPAN, scripts/make_plane.py): the
    # same bank angle and the same disparity as the 1 m plane at 30 m
    s = float(os.environ.get('PLANE_SPAN') or 1.0)
    parser.add_argument('--pattern', choices=['circle', 'line'], default='circle')
    parser.add_argument('--altitude', type=float, default=30.0 * s, help='above home [m]')
    parser.add_argument('--radius', type=float, default=80.0 * s, help='circle radius [m]')
    parser.add_argument('--length', type=float, default=800.0 * s, help='line leg length [m]')
    parser.add_argument('--url', default='udpin:0.0.0.0:14540', help='PX4 onboard MAVLink port')
    args = parser.parse_args()

    mav = connect(args.url)
    home = get_home(mav)
    print(f'home: {home[0]:.6f}, {home[1]:.6f}, {home[2]:.1f} m AMSL')

    take_off(mav, args.altitude)
    if args.pattern == 'circle':
        fly_circle(mav, home, args.altitude, args.radius)
    else:
        fly_line(mav, home, args.altitude, args.length)
    print('done - PX4 keeps flying the pattern. Switch the IMU drift on with:\n'
          '  ros2 service call /imu_drift/enable std_srvs/srv/SetBool "{data: true}"')


if __name__ == '__main__':
    main()
