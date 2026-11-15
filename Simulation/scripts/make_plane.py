#!/usr/bin/env python3
"""Scale the rc_cessna_stereo plane to another wing span.

A bigger plane can carry the two cameras further apart. Disparity is
f B / Z, so a longer baseline B gives the same disparity, and the same
plane-fit accuracy, at a proportionally larger height.

Froude scaling with s = span / 1 m (the RC Cessna's span):
  length x s, time x sqrt(s), speed x sqrt(s), mass x s^3, force x s^3,
  inertia x s^5, angular rate / sqrt(s); gravity unchanged.
The gz LiftDrag coefficients do not depend on the Reynolds number, so the
scaled plane flies exactly like the small one in slow motion: the same bank
and pitch angles and the same trim throttle. The PX4 tuning is scaled the
same way (speeds, distances, time constants, rate limits, rate-controller
gains), so it carries over without re-tuning.
  s = 1:  1.5 kg, trim 15 m/s     s = 4: 96 kg, 30 m/s
  s = 11: 2 t, 50 m/s (about a real Cessna 172)

Writes (setup.sh runs it at every start, from PLANE_SPAN / PLANE_BASELINE):
  models/rc_cessna_stereo_scaled/model.sdf   scaled copy of models/rc_cessna_stereo
  models/rc_cessna_stereo_scaled/plane.env   PX4 parameters (PX4_PARAM_*) and the
                                             spawn height, read by start.sh
  ros2_ws/src/stereo_attitude/config/plane.yaml
                                             baseline and vision reference height
                                             for the estimator (estimation.launch.py)

Usage: make_plane.py [--span 4.8] [--baseline <0.96 x span>]
(default: the span of the RQ-21A Blackjack, cameras under the wing tips)
"""
import argparse
import math
import re
import xml.etree.ElementTree as ET
from pathlib import Path

SIM = Path(__file__).resolve().parent.parent      # the Simulation folder
BASE_SPAN = 1.0           # [m], wings of models/rc_cessna_stereo
BASE_BASELINE = 0.96      # [m], its cameras at y = +-0.48 (under the wing tips)
# vision_ref_altitude in params.yaml was measured at 30 m with a 0.7 m baseline and
# f = 320 px (640 px, 90 deg): (height [m], baseline [m], focal length [px])
VISION_REF = (30.0, 0.7, 320.0)
AIRFRAME = SIM / 'airframes' / '40031_gz_rc_cessna_stereo'

# PX4 parameters that carry a unit, with their exponent of s and the PX4
# default (the airframe's value is used instead where it sets one).
# Dimensionless ones (angles, throttles, damping ratios, I gains of the
# rate controllers) stay the same.
SPEED, LENGTH, TIME, RATE = 0.5, 1.0, 0.5, -0.5
PX4_PARAMS = {
    # speeds [m/s]
    'FW_AIRSPD_STALL': (SPEED, 7.0), 'FW_AIRSPD_MIN': (SPEED, 10.0),
    'FW_AIRSPD_TRIM': (SPEED, 15.0), 'FW_AIRSPD_MAX': (SPEED, 20.0),
    'FW_T_CLMB_MAX': (SPEED, 5.0), 'FW_T_SINK_MAX': (SPEED, 5.0), 'FW_T_SINK_MIN': (SPEED, 2.0),
    'FW_T_CLMB_R_SP': (SPEED, 3.0), 'FW_T_SINK_R_SP': (SPEED, 2.0), 'FW_GND_SPD_MIN': (SPEED, 5.0),
    'EKF2_ARSP_THR': (SPEED, 8.0), 'ASPD_FS_INNOV': (SPEED, 5.0),
    'LNDFW_AIRSPD_MAX': (SPEED, 6.0), 'LNDFW_VEL_XY_MAX': (SPEED, 5.0), 'LNDFW_VEL_Z_MAX': (SPEED, 1.0),
    # energy rate [m^2/s^3] = speed x acceleration
    'FW_T_RLL2THR': (SPEED, 15.0),
    # distances [m]
    'NAV_ACC_RAD': (LENGTH, 10.0), 'NAV_FW_ALT_RAD': (LENGTH, 10.0), 'NAV_LOITER_RAD': (LENGTH, 80.0),
    'MIS_TAKEOFF_ALT': (LENGTH, 10.0), 'ASPD_FS_INTEG': (LENGTH, 10.0),
    # time constants [s]
    'FW_R_TC': (TIME, 0.4), 'FW_P_TC': (TIME, 0.4), 'NPFG_PERIOD': (TIME, 10.0),
    'NPFG_ROLL_TC': (TIME, 0.5), 'FW_T_ALT_TC': (TIME, 5.0), 'FW_T_TAS_TC': (TIME, 5.0),
    'FW_T_STE_R_TC': (TIME, 0.4), 'RWTO_RAMP_TIME': (TIME, 2.0), 'RWTO_ROT_TIME': (TIME, 1.0),
    'LNDFW_TRIG_TIME': (TIME, 2.0),
    # angular rates [deg/s]
    'FW_R_RMAX': (RATE, 70.0), 'FW_P_RMAX_POS': (RATE, 60.0), 'FW_P_RMAX_NEG': (RATE, 60.0),
    'FW_Y_RMAX': (RATE, 50.0), 'FW_PN_R_SLEW_MAX': (RATE, 90.0), 'LNDFW_ROT_MAX': (RATE, 0.5),
    # rate controllers: deflection = P e + FF rate_sp + I integral(e). The plane
    # turns 1/s as fast per deflection, so P and FF x sqrt(s); I is unchanged.
    'FW_RR_P': (0.5, 0.05), 'FW_RR_FF': (0.5, 0.5), 'FW_PR_P': (0.5, 0.08), 'FW_PR_FF': (0.5, 0.5),
    'FW_YR_P': (0.5, 0.05), 'FW_YR_FF': (0.5, 0.3), 'FW_WR_P': (0.5, 0.5), 'FW_WR_FF': (0.5, 0.2),
    # TECS integrator gains [1/s] (TECS.cpp: integrated over dt)
    'FW_T_I_GAIN_PIT': (-0.5, 0.1), 'FW_T_THR_INTEG': (-0.5, 0.02),
}


def airframe_defaults():
    """{name: value} of the `param set-default` lines in our airframe."""
    text = AIRFRAME.read_text()
    return {m[1]: float(m[2]) for m in re.finditer(r'^param set-default (\w+) ([-\d.e]+)', text, re.M)}


def numbers(text):
    return [float(v) for v in text.split()]


def fmt(values):
    return ' '.join(f'{v:.10g}' for v in values)


def scale_model(root, s, baseline):
    """Scale model.sdf in place (Froude scaling, see the module docstring)."""
    for el in root.iter():
        if el.tag == 'pose':                                   # positions x s, angles stay
            v = numbers(el.text)
            el.text = fmt([x * s for x in v[:3]] + v[3:])
        elif el.tag in ('size', 'scale', 'cp'):                # boxes, mesh scale, LiftDrag centre
            el.text = fmt(x * s for x in numbers(el.text))
        elif el.tag in ('radius', 'length', 'far'):            # cylinders, camera clip
            el.text = fmt([float(el.text) * s])

    for inertial in root.iter('inertial'):
        mass = inertial.find('mass')
        if float(mass.text) < 1e-6:                            # massless control-surface links:
            continue                                           # keep, so the servos stay as fast
        mass.text = fmt([float(mass.text) * s ** 3])
        for el in inertial.find('inertia'):
            el.text = fmt([float(el.text) * s ** 5])

    for dyn in root.iter('dynamics'):                          # wheel bearing friction [N m]
        friction = dyn.find('friction')
        if friction is not None:
            friction.text = fmt([float(friction.text) * s ** 4])

    # Per plugin: exponent of s for each value
    plugin_scaling = {
        'LiftDrag': {'area': 2},
        'MulticopterMotorModel': {
            'motorConstant': 3,               # thrust = k w^2, same w range -> thrust x s^3
            'momentConstant': 1,              # torque / thrust [m]
            'rotorDragCoefficient': 2.5,      # force / (w v)
            'rollingMomentCoefficient': 3.5,  # moment / (w v)
            'timeConstantUp': 0.5, 'timeConstantDown': 0.5},
    }
    for plugin in root.iter('plugin'):
        for kind, values in plugin_scaling.items():
            if plugin.get('name', '').endswith(kind):
                for tag, exponent in values.items():
                    el = plugin.find(tag)
                    el.text = fmt([float(el.text) * s ** exponent])

    for side, y in (('left', 0.5), ('right', -0.5)):           # cameras at +-baseline/2
        pose = root.find(f".//link[@name='{side}_camera_link']/pose")
        v = numbers(pose.text)
        v[1] = y * baseline
        pose.text = fmt(v)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--span', type=float, default=4.8, help='wing span [m], default 4.8 (RQ-21A)')
    parser.add_argument('--baseline', type=float, help='camera baseline [m], default 0.96 x span (wing tips)')
    args = parser.parse_args()

    s = args.span / BASE_SPAN
    baseline = args.baseline or BASE_BASELINE * s
    if not 0 < baseline <= args.span:
        parser.error(f'the baseline must be between 0 and the span ({args.span} m)')

    tree = ET.parse(SIM / 'models/rc_cessna_stereo/model.sdf',
                    ET.XMLParser(target=ET.TreeBuilder(insert_comments=True)))
    root = tree.getroot()
    scale_model(root, s, baseline)
    spawn_z = numbers(root.find('model/pose').text)[2]
    out = SIM / 'models/rc_cessna_stereo_scaled'
    out.mkdir(exist_ok=True)
    root.insert(0, ET.Comment(f' Generated by scripts/make_plane.py: rc_cessna_stereo scaled to '
                              f'{args.span:g} m span (s = {s:g}), camera baseline {baseline:g} m '))
    tree.write(out / 'model.sdf', encoding='unicode', xml_declaration=True)
    (out / 'model.config').write_text(
        '<?xml version="1.0"?>\n<model>\n  <name>rc_cessna_stereo_scaled</name>\n'
        '  <version>1.0</version>\n  <sdf version="1.9">model.sdf</sdf>\n'
        f'  <description>rc_cessna_stereo at {args.span:g} m span (scripts/make_plane.py)</description>\n'
        '</model>\n')

    defaults = airframe_defaults()
    lines = [f'# Generated by scripts/make_plane.py: {args.span:g} m span (s = {s:g}), read by start.sh',
             f'export PLANE_SPAWN_Z={spawn_z:.4g}']
    for name, (exponent, default) in PX4_PARAMS.items():
        value = defaults.get(name, default) * s ** exponent
        lines.append(f'export PX4_PARAM_{name}={value:.4g}')
    lines.append(f'export PX4_PARAM_FW_WING_SPAN={args.span:.4g}')
    (out / 'plane.env').write_text('\n'.join(lines) + '\n')

    camera = root.find(".//sensor[@name='left_camera']/camera")
    focal = float(camera.find('image/width').text) / 2 / math.tan(float(camera.find('horizontal_fov').text) / 2)
    vision_alt = VISION_REF[0] * baseline / VISION_REF[1] * focal / VISION_REF[2]   # same disparity f B / h
    (SIM / 'ros2_ws/src/stereo_attitude/config/plane.yaml').write_text(
        f'# Generated by scripts/make_plane.py ({args.span:g} m span). estimation.launch.py\n'
        f'# loads it after params.yaml.\n'
        # float(): ROS 2 rejects "120" (an integer) for a double parameter
        f'stereo_vision:\n  ros__parameters:\n    baseline: {float(f"{baseline:.4g}")}\n'
        f'attitude_ekf:\n  ros__parameters:\n'
        f'    # same disparity as {VISION_REF[0]:g} m with a {VISION_REF[1]} m baseline and '
        f'f = {VISION_REF[2]:g} px (now {focal:.0f} px)\n'
        f'    vision_ref_altitude: {float(f"{vision_alt:.4g}")}\n')

    trim = defaults.get('FW_AIRSPD_TRIM', 15.0) * math.sqrt(s)
    print(f'plane: span {args.span:g} m, mass {1.5 * s ** 3:.4g} kg, trim airspeed {trim:.3g} m/s, '
          f'baseline {baseline:g} m, vision reference height {vision_alt:.3g} m')


if __name__ == '__main__':
    main()
