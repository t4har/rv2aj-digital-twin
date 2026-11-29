"""Checks the RV-2AJ URDF against the real controller and the Mitsubishi spec.

Run from the package directory:
    python3 -m pytest test/      (or)   python3 test/test_kinematics.py
"""
import math
import os
import subprocess
import tempfile

import numpy as np
from urdf_parser_py.urdf import URDF

PKG_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
XACRO_FILE = os.path.join(PKG_DIR, 'urdf', 'rv2aj.urdf.xacro')


def load_robot(gripper=False):
    # Point the include at this source tree so the test works with or without `colcon build`.
    src = open(XACRO_FILE).read().replace('$(find rv2aj_description)', PKG_DIR)
    with tempfile.NamedTemporaryFile('w', suffix='.xacro') as tmp:
        tmp.write(src)
        tmp.flush()
        xml = subprocess.run(['xacro', tmp.name, f'gripper:={str(gripper).lower()}'],
                             check=True, capture_output=True, text=True)
    return URDF.from_xml_string(xml.stdout)


def gripper_config():
    import yaml
    with open(os.path.join(PKG_DIR, 'config', 'gripper.yaml')) as f:
        return yaml.safe_load(f)


def _rot(axis, angle):
    x, y, z = np.asarray(axis, float) / np.linalg.norm(axis)
    c, s, C = math.cos(angle), math.sin(angle), 1 - math.cos(angle)
    return np.array([[c + x*x*C, x*y*C - z*s, x*z*C + y*s],
                     [y*x*C + z*s, c + y*y*C, y*z*C - x*s],
                     [z*x*C - y*s, z*y*C + x*s, c + z*z*C]])


def _origin(joint):
    T = np.eye(4)
    if joint.origin is not None:
        r, p, yw = joint.origin.rpy or [0, 0, 0]
        T[:3, :3] = _rot([0, 0, 1], yw) @ _rot([0, 1, 0], p) @ _rot([1, 0, 0], r)
        T[:3, 3] = joint.origin.xyz or [0, 0, 0]
    return T


def fk(robot, q_deg, tip='tool0'):
    """Pose of `tip` in base_link for MELFA joint angles {name: degrees}."""
    chain = robot.get_chain(robot.get_root(), tip, links=False)
    T = np.eye(4)
    for name in chain:
        j = robot.joint_map[name]
        T = T @ _origin(j)
        if j.type == 'revolute':
            R = np.eye(4)
            R[:3, :3] = _rot(j.axis, math.radians(q_deg.get(name, 0.0)))
            T = T @ R
    return T


def test_matches_real_controller_reading():
    # Real CR1 replies (from alexandremstf/ros_mitsubishi):
    #   JPOSF -> J1 0.00, J2 21.19, J3 72.78, J5 86.03, J6 0.00
    #   PPOSF -> X 250.00, Y 0.00, Z 450.00, A 0.00, B 180.00
    T = fk(load_robot(), {'j1': 0.0, 'j2': 21.19, 'j3': 72.78, 'j5': 86.03, 'j6': 0.0})
    np.testing.assert_allclose(T[:3, 3], [0.250, 0.0, 0.450], atol=5e-4)
    # B = 180: tool z axis points straight down
    np.testing.assert_allclose(T[:3, 2], [0, 0, -1], atol=1e-3)


def test_zero_pose_points_straight_up():
    T = fk(load_robot(), {})
    np.testing.assert_allclose(T[:3, 3], [0.0, 0.0, 0.782], atol=1e-9)


def test_joint_limits_match_spec():
    spec = {  # degrees: lower, upper, max speed (deg/s)
        'j1': (-150, 150, 180), 'j2': (-60, 120, 90), 'j3': (-110, 120, 135),
        'j5': (-90, 90, 180), 'j6': (-200, 200, 210)}
    robot = load_robot()
    movable = [j.name for j in robot.joints if j.type != 'fixed']
    assert movable == list(spec), movable  # 5 axes, no J4
    for name, (lo, hi, vel) in spec.items():
        lim = robot.joint_map[name].limit
        assert math.isclose(math.degrees(lim.lower), lo, abs_tol=1e-9)
        assert math.isclose(math.degrees(lim.upper), hi, abs_tol=1e-9)
        assert math.isclose(math.degrees(lim.velocity), vel, abs_tol=1e-9)


def test_total_mass_is_spec_value():
    total = sum(link.inertial.mass for link in load_robot().links if link.inertial)
    assert abs(total - 17.0) < 0.01, total


def test_gripper_tcp_and_stroke():
    g = gripper_config()
    robot = load_robot(gripper=True)
    # tcp sits on the tool axis, below the fingertips by tcp_from_tip
    expected = 0.782 + g['adapter']['thickness'] + g['body']['z'] + g['finger']['z'] - g['tcp_from_tip']
    np.testing.assert_allclose(fk(robot, {}, tip='tcp')[:3, 3], [0, 0, expected], atol=1e-9)
    # arm joints unchanged; one driven finger + one mimic finger
    movable = [j.name for j in robot.joints if j.type != 'fixed']
    assert movable[:5] == ['j1', 'j2', 'j3', 'j5', 'j6']
    finger = robot.joint_map['gripper_finger_joint']
    assert finger.type == 'prismatic' and finger.limit.lower == 0 and finger.limit.upper == g['stroke']
    assert robot.joint_map['gripper_finger_right_joint'].mimic.joint == 'gripper_finger_joint'


def test_mesh_files_exist():
    robot = load_robot(gripper=True)
    for link in robot.links:
        for geom in [v.geometry for v in link.visuals] + [c.geometry for c in link.collisions]:
            if not hasattr(geom, 'filename'):
                continue  # boxes/cylinders (gripper)
            path = geom.filename.replace('package://rv2aj_description', PKG_DIR)
            assert os.path.isfile(path), path


if __name__ == '__main__':
    for name, func in list(globals().items()):
        if name.startswith('test_'):
            func()
            print('PASS', name)
