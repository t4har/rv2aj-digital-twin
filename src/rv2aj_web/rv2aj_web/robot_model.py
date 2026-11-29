"""Robot geometry for the browser: visuals from the URDF and link poses for any joint values."""
import math

import numpy as np
from urdf_parser_py.urdf import URDF


def _rpy_matrix(rpy):
    r, p, y = rpy or (0.0, 0.0, 0.0)
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _origin(o):
    T = np.eye(4)
    if o is not None:
        T[:3, :3] = _rpy_matrix(o.rpy)
        T[:3, 3] = o.xyz or (0.0, 0.0, 0.0)
    return T


def _axis_rotation(axis, angle):
    x, y, z = np.asarray(axis, float) / np.linalg.norm(axis)
    c, s, C = math.cos(angle), math.sin(angle), 1 - math.cos(angle)
    return np.array([[c + x * x * C, x * y * C - z * s, x * z * C + y * s],
                     [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
                     [z * x * C - y * s, z * y * C + x * s, c + z * z * C]])


def _quat(R):
    t = np.trace(R)
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        return ((R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s)
    i = int(np.argmax(np.diag(R)))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = math.sqrt(1.0 + R[i, i] - R[j, j] - R[k, k]) * 2
    q = [0.0, 0.0, 0.0, 0.0]
    q[i] = 0.25 * s
    q[j] = (R[j, i] + R[i, j]) / s
    q[k] = (R[k, i] + R[i, k]) / s
    q[3] = (R[k, j] - R[j, k]) / s
    return tuple(q)


class RobotModel:
    def __init__(self, urdf_xml):
        self.robot = URDF.from_xml_string(urdf_xml)
        self.root = self.robot.get_root()
        self.children = {}
        for j in self.robot.joints:
            self.children.setdefault(j.parent, []).append(j)
        self.joints = {j.name: j for j in self.robot.joints}

    # ---- for the browser -----------------------------------------------------------------
    def visuals(self):
        """[{link, type, url|size|radius..., origin:{xyz,rpy}, color}] for every visual."""
        materials = {m.name: m for m in self.robot.materials}
        out = []
        for link in self.robot.links:
            for v in link.visuals:
                g = v.geometry
                item = {'link': link.name,
                        'origin': {'xyz': list(v.origin.xyz) if v.origin else [0, 0, 0],
                                   'rpy': list(v.origin.rpy) if v.origin else [0, 0, 0]}}
                kind = type(g).__name__
                if kind == 'Mesh':
                    item.update(type='mesh', url=g.filename, scale=list(g.scale) if g.scale else [1, 1, 1])
                elif kind == 'Box':
                    item.update(type='box', size=list(g.size))
                elif kind == 'Cylinder':
                    item.update(type='cylinder', radius=g.radius, length=g.length)
                elif kind == 'Sphere':
                    item.update(type='sphere', radius=g.radius)
                else:
                    continue
                color = None
                if v.material is not None:
                    mat = v.material if v.material.color is not None else materials.get(v.material.name)
                    if mat is not None and mat.color is not None:
                        color = list(mat.color.rgba)
                item['color'] = color or [0.8, 0.8, 0.8, 1.0]
                out.append(item)
        return out

    def joint_info(self):
        out = []
        for j in self.robot.joints:
            if j.type in ('revolute', 'prismatic', 'continuous') and j.mimic is None:
                out.append({'name': j.name, 'type': j.type,
                            'lower': j.limit.lower if j.limit else None,
                            'upper': j.limit.upper if j.limit else None})
        return out

    # ---- kinematics ----------------------------------------------------------------------
    def link_poses(self, positions):
        """{link: [x, y, z, qx, qy, qz, qw]} in the root frame for joint positions {name: value}."""
        poses = {}
        stack = [(self.root, np.eye(4))]
        while stack:
            link, T = stack.pop()
            q = _quat(T[:3, :3])
            poses[link] = [float(T[0, 3]), float(T[1, 3]), float(T[2, 3]), *map(float, q)]
            for j in self.children.get(link, []):
                Tj = T @ _origin(j.origin)
                value = self._value(j, positions)
                if j.type in ('revolute', 'continuous'):
                    M = np.eye(4)
                    M[:3, :3] = _axis_rotation(j.axis or (1, 0, 0), value)
                    Tj = Tj @ M
                elif j.type == 'prismatic':
                    M = np.eye(4)
                    M[:3, 3] = np.asarray(j.axis or (1, 0, 0), float) * value
                    Tj = Tj @ M
                stack.append((j.child, Tj))
        return poses

    def _value(self, j, positions):
        if j.mimic is not None:
            src = positions.get(j.mimic.joint, 0.0)
            return src * (j.mimic.multiplier if j.mimic.multiplier is not None else 1.0) + (j.mimic.offset or 0.0)
        return positions.get(j.name, 0.0)
