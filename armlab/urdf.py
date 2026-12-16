"""The arm as a URDF, so the geometry can be loaded in a real tool.

Every joint here is a pure translation followed by a rotation about one of the parent frame's axes,
which is what `robot.frames` builds; URDF expresses the same thing as an origin xyz plus a joint
axis, so the conversion is a table rather than a derivation. The point of the file is that the
geometry leaves this repository in a format other software can read, and the point of
`chain` is that the URDF is checked against `robot.forward` instead of being trusted: if the two
ever disagree, the exported file is wrong and the test says so.

Nothing here is measured. It is the same assumed geometry, mass-free (no inertials), with the
package's own joint limits, torque limits and speed limits carried into the file so a loader sees a
joint it can drive rather than one with a zero effort and a zero velocity.
"""
import math
import xml.etree.ElementTree as ET

import numpy as np

from . import dynamics, robot, timing

#: joint name, parent link, child link, origin xyz, axis
JOINTS = [
    ("base", "base_link", "link1", (0.0, 0.0, 0.0), (0.0, 0.0, 1.0)),
    ("shoulder", "link1", "link2", (0.0, 0.0, robot.L1), (0.0, 1.0, 0.0)),
    ("elbow", "link2", "link3", (robot.L2, 0.0, 0.0), (0.0, 1.0, 0.0)),
    ("wrist_roll", "link3", "link4", (robot.L3, 0.0, 0.0), (0.0, 0.0, 1.0)),
    ("wrist_pitch", "link4", "link5", (0.0, 0.0, 0.0), (0.0, 1.0, 0.0)),
    ("wrist_roll_2", "link5", "link6", (0.0, 0.0, 0.0), (0.0, 0.0, 1.0)),
]

#: the flange is a fixed offset from the last link, not a joint
TOOL = ("tool", "link6", "tool_link", (0.0, 0.0, robot.L6))


def to_urdf(name="armlab"):
    """The whole arm as a URDF string."""
    lines = ['<?xml version="1.0"?>',
             '<robot name="%s">' % name,
             '  <link name="base_link"/>']
    for k in range(1, 7):
        lines.append('  <link name="link%d"/>' % k)
    lines.append('  <link name="tool_link"/>')
    for (jname, parent, child, xyz, axis), lim, effort, vmax in zip(JOINTS, robot.LIMITS,
                                                                   dynamics.TORQUE_LIMITS,
                                                                   timing.VMAX):
        lines.append('  <joint name="%s" type="revolute">' % jname)
        lines.append('    <parent link="%s"/>' % parent)
        lines.append('    <child link="%s"/>' % child)
        lines.append('    <origin xyz="%.6f %.6f %.6f" rpy="0 0 0"/>' % xyz)
        lines.append('    <axis xyz="%.0f %.0f %.0f"/>' % axis)
        # effort and velocity are the package's own assumed torque and speed limits, not zeros: a
        # loader reads a zero effort as a joint that cannot be driven at all
        lines.append('    <limit lower="%.12g" upper="%.12g" effort="%.12g" velocity="%.12g"/>'
                     % (lim[0], lim[1], effort, vmax))
        lines.append('  </joint>')
    lines.append('  <joint name="%s" type="fixed">' % TOOL[0])
    lines.append('    <parent link="%s"/>' % TOOL[1])
    lines.append('    <child link="%s"/>' % TOOL[2])
    lines.append('    <origin xyz="%.6f %.6f %.6f" rpy="0 0 0"/>' % TOOL[3])
    lines.append('  </joint>')
    lines.append('</robot>')
    return "\n".join(lines) + "\n"


def _axis_rotation(axis, theta):
    x, y, z = axis
    if abs(z) > 0.5:
        return robot.rz(theta)
    if abs(y) > 0.5:
        return robot.ry(theta)
    c, s = math.cos(theta), math.sin(theta)
    return np.array([[1.0, 0.0, 0.0, 0.0], [0.0, c, -s, 0.0],
                     [0.0, s, c, 0.0], [0.0, 0.0, 0.0, 1.0]])


def chain(text, q):
    """Tool pose from the URDF text itself, composing the joints in document order.

    This is the check that the export is the same robot: it reads the file rather than the model.
    """
    q = np.asarray(q, dtype=float)
    root = ET.fromstring(text)
    joints = {}
    for j in root.findall("joint"):
        parent = j.find("parent").get("link")
        joints[parent] = j
    T = np.eye(4)
    link = "base_link"
    angles = list(q)
    while link in joints:
        j = joints[link]
        origin = [float(v) for v in j.find("origin").get("xyz").split()]
        S = np.eye(4)
        S[:3, 3] = origin
        T = T @ S
        if j.get("type") == "revolute":
            axis = [float(v) for v in j.find("axis").get("xyz").split()]
            T = T @ _axis_rotation(axis, angles.pop(0))
        link = j.find("child").get("link")
    return T
