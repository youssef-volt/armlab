"""The arm as a URDF, so the geometry can be loaded in a real tool.

Every joint here is a pure translation followed by a rotation about one of the parent frame's axes,
which is what `robot.frames` builds; URDF expresses the same thing as an origin xyz plus a joint
axis, so the conversion is a table rather than a derivation. The point of the file is that the
geometry leaves this repository in a format other software can read, and the point of
`chain` is that the URDF is checked against `robot.forward` instead of being trusted: if the two
ever disagree, the exported file is wrong and the test says so.

Nothing here is measured. It is the same assumed geometry, the same assumed masses and centres of
mass as `dynamics`, and the package's own joint limits, torque limits and speed limits carried into
the file so a loader sees a joint it can drive rather than one with a zero effort and a zero
velocity. The one place the file is not the model is the moment about each long link's own axis,
which the model leaves at zero and the file fills with a cylinder's, because a singular inertia
tensor is rejected by most loaders.
"""
import math
import xml.etree.ElementTree as ET

import numpy as np

from . import collision, dynamics, robot, timing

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


#: each link as a body: which link it is, the mass from dynamics.MASSES, the centre of mass in that
#: link's own frame, and the length and radius the package already assumes for it (length from
#: robot.L*, radius from collision.RADII). The centre of mass offsets are the ones `dynamics.com_points`
#: produces, measured in the link frame rather than typed in.
BODIES = [
    # link, mass index, com xyz, length, radius, axis of the body ("x", "z" or "lump")
    ("link1", 0, (0.0, 0.0, robot.L1 * 0.5), robot.L1, collision.RADII[0], "z"),
    ("link2", 1, (robot.L2 * 0.5, 0.0, 0.0), robot.L2, collision.RADII[1], "x"),
    ("link3", 2, (robot.L3 * 0.5, 0.0, 0.0), robot.L3, collision.RADII[2], "x"),
    ("link4", 3, (0.0, 0.0, 0.0), 0.04, collision.RADII[3], "lump"),
    ("link6", 4, (0.0, 0.0, robot.L6), 0.02, collision.RADII[4], "lump"),
]


def inertia_diagonal(mass, length, radius, axis):
    """The tensor this package's own dynamics uses, with the one zero moment filled in.

    ``dynamics._link_inertia`` makes each long link a slender rod: m L^2 / 12 across it and **zero**
    about its own axis. A zero principal moment is a singular tensor, and most loaders reject it, so
    the file gives that axis the value a cylinder of the same mass and the radius the collision model
    already uses would have, 0.5 m r^2. The two wrist bodies are lumps in both places, 0.4 m r^2 on
    all three axes.
    """
    if axis == "lump":
        i = 0.4 * mass * radius * radius
        return (i, i, i)
    across = mass * length * length / 12.0
    axial = 0.5 * mass * radius * radius
    return (axial, across, across) if axis == "x" else (across, across, axial)


def to_urdf(name="armlab", friction=None):
    """The whole arm as a URDF string.

    ``friction`` is the same dict ``timing --torque --friction`` takes: a Coulomb coefficient and a
    viscous one, each as a fraction of the joint's own torque limit. URDF carries those two as a
    joint's <dynamics friction= damping=>, in N*m and N*m*s/rad, so the file can describe the arm
    this package models rather than a frictionless one. Off by default, which leaves the file
    exactly as it was.
    """
    bodies = {link: (dynamics.MASSES[idx], com,
                     inertia_diagonal(dynamics.MASSES[idx], length, radius, axis))
              for link, idx, com, length, radius, axis in BODIES}
    lines = ['<?xml version="1.0"?>',
             '<robot name="%s">' % name,
             '  <link name="base_link"/>']
    for k in range(1, 7):
        link = 'link%d' % k
        if link in bodies:
            mass, com, (ixx, iyy, izz) = bodies[link]
            lines.append('  <link name="%s">' % link)
            lines.append('    <inertial>')
            lines.append('      <origin xyz="%.12g %.12g %.12g" rpy="0 0 0"/>' % com)
            lines.append('      <mass value="%.12g"/>' % mass)
            lines.append('      <inertia ixx="%.12g" ixy="0" ixz="0" iyy="%.12g" iyz="0" izz="%.12g"/>'
                         % (ixx, iyy, izz))
            lines.append('    </inertial>')
            lines.append('  </link>')
        else:
            lines.append('  <link name="%s"/>' % link)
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
        if friction is not None:
            # the two numbers URDF has a place for, in its own units: N*m of Coulomb friction and
            # N*m per rad/s of damping, both taken from the fraction of this joint's own limit
            lines.append('    <dynamics damping="%.12g" friction="%.12g"/>'
                         % (friction.get("viscous_frac_per_rad_s", 0.0) * effort,
                            friction.get("coulomb_frac", 0.0) * effort))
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
