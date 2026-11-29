"""Industrial workcell, robot state and physical object setup."""

import math

import numpy as np
import pybullet as p
import pybullet_data

from config import (
    ARM_JOINTS, FINGER_JOINTS, GRIPPER_OPEN, HOME, PICK_1, PICK_2,
    PLACE_1, PLACE_2, TABLE_TOP, TCP_LINK, TIME_STEP,
)

# Panda semantic collision exclusions, supplemented by URDF parent-child pairs.
SEMANTIC_PAIRS = {
    "panda_link0": ["panda_link1", "panda_link2", "panda_link3", "panda_link4"],
    "panda_link1": ["panda_link2", "panda_link3", "panda_link4"],
    "panda_link2": ["panda_link3", "panda_link4", "panda_link6"],
    "panda_link3": ["panda_link4", "panda_link5", "panda_link6", "panda_link7"],
    "panda_link4": ["panda_link5", "panda_link6", "panda_link7"],
    "panda_link5": ["panda_link6"],
    "panda_link6": ["panda_link7"],
    "panda_hand": ["panda_leftfinger", "panda_rightfinger", "panda_link3",
                   "panda_link4", "panda_link6", "panda_link7"],
    "panda_leftfinger": ["panda_rightfinger", "panda_link3", "panda_link4",
                         "panda_link6", "panda_link7"],
    "panda_rightfinger": ["panda_link3", "panda_link4", "panda_link6", "panda_link7"],
}


def create_box(center, half_extents, color, collision=True, orientation=(0, 0, 0, 1)):
    visual = p.createVisualShape(p.GEOM_BOX, halfExtents=half_extents, rgbaColor=color)
    shape = p.createCollisionShape(p.GEOM_BOX, halfExtents=half_extents) if collision else -1
    return p.createMultiBody(baseMass=0, baseCollisionShapeIndex=shape,
                             baseVisualShapeIndex=visual, basePosition=center,
                             baseOrientation=orientation)


def create_column(xy, height):
    x, y = xy
    bottom = 0.665
    column = create_box([x, y, bottom + height / 2], [0.03, 0.03, height / 2],
                        [0.15, 0.17, 0.20, 1])
    create_box([x, y, bottom - 0.012], [0.052, 0.052, 0.012],
               [0.05, 0.06, 0.07, 1], collision=False)
    create_box([x, y, bottom + height - 0.018], [0.034, 0.034, 0.018],
               [0.95, 0.70, 0.02, 1], collision=False)
    return column


def create_portal(a, b, height, rail_z):
    columns = [create_column(a, height), create_column(b, height)]
    dx, dy = b[0] - a[0], b[1] - a[1]
    center = [(a[0] + b[0]) / 2, (a[1] + b[1]) / 2, rail_z]
    half_length = math.sqrt(dx**2 + dy**2) / 2 + 0.035
    orientation = p.getQuaternionFromEuler([0, 0, math.atan2(dy, dx)])
    rail = create_box(center, [half_length, 0.025, 0.025],
                      [0.92, 0.55, 0.02, 1], orientation=orientation)
    return columns + [rail]


def configure_collision_filters(robot):
    names = {p.getBodyInfo(robot)[0].decode(): -1}
    disabled = set()
    for joint in range(p.getNumJoints(robot)):
        info = p.getJointInfo(robot, joint)
        names[info[12].decode()] = joint
        disabled.add(tuple(sorted((joint, info[16]))))
    for name, others in SEMANTIC_PAIRS.items():
        for other in others:
            if name in names and other in names:
                disabled.add(tuple(sorted((names[name], names[other]))))
    for a, b in disabled:
        p.setCollisionFilterPair(robot, robot, a, b, enableCollision=0)
    return disabled


class Scene:
    """Own the robot, obstacles and two physical cubes in one simulation."""

    def __init__(self, gui=True):
        self.gui = gui
        p.setAdditionalSearchPath(pybullet_data.getDataPath())
        p.setGravity(0, 0, -9.81)
        p.setTimeStep(TIME_STEP)
        p.setPhysicsEngineParameter(numSolverIterations=150)
        p.loadURDF("plane.urdf")
        self.table = p.loadURDF("table/table.urdf", [0.5, 0, 0], useFixedBase=True)
        if gui:
            p.resetDebugVisualizerCamera(1.78, 50, -36, [0.50, -0.02, 0.78])
        self.robot = p.loadURDF("franka_panda/panda.urdf", [0, 0, 0.625],
                                useFixedBase=True, flags=p.URDF_USE_SELF_COLLISION)
        self.disabled_pairs = configure_collision_filters(self.robot)
        info = [p.getJointInfo(self.robot, j) for j in ARM_JOINTS]
        self.lower_limits = [item[8] for item in info]
        self.upper_limits = [item[9] for item in info]
        self.joint_ranges = [high - low for low, high in zip(self.lower_limits, self.upper_limits)]
        movable = [(p.getJointInfo(self.robot, j)[3], j)
                   for j in range(p.getNumJoints(self.robot))]
        self.movable_joints = [j for index, j in sorted(movable) if index >= 0]
        self.arm_dofs = [self.movable_joints.index(j) for j in ARM_JOINTS]

        # Four visual station markers, two walls and two industrial portals.
        for xy, color in [(PICK_1, [1, 0.55, 0, 0.18]), (PLACE_1, [0, 0.8, 0.2, 0.18]),
                          (PICK_2, [1, 0.25, 0, 0.75]), (PLACE_2, [0, 0.95, 0.25, 0.75])]:
            create_box([*xy, TABLE_TOP + 0.005], [0.065, 0.065, 0.003], color, collision=False)
        self.obstacles = [
            create_box([0.34, -0.20, TABLE_TOP + 0.15], [0.23, 0.03, 0.15], [0.26, 0.28, 0.31, 1]),
            create_box([0.65, 0.0, TABLE_TOP + 0.10], [0.05, 0.01, 0.10], [0.26, 0.28, 0.31, 1]),
            *create_portal([0.94, -0.02], [0.82, 0.10], 0.42, 1.10),
            *create_portal([0.09, 0.16], [0.35, 0.16], 0.24, 0.92),
        ]
        self.cubes = [p.loadURDF("cube_small.urdf", [*xy, 0.66]) for xy in (PICK_1, PICK_2)]
        # Preserve the original URDF contact properties and settle the cubes.
        self.reset_robot()
        for _ in range(int(1.5 / TIME_STEP)):
            p.stepSimulation()
        self.initial_poses = {cube: p.getBasePositionAndOrientation(cube) for cube in self.cubes}

    def set_configuration(self, q):
        for joint, value in zip(ARM_JOINTS, q):
            p.resetJointState(self.robot, joint, value)
        p.performCollisionDetection()

    def arm_state(self):
        states = p.getJointStates(self.robot, ARM_JOINTS)
        return np.array([s[0] for s in states]), np.array([s[1] for s in states])

    def tcp_pose(self):
        state = p.getLinkState(self.robot, TCP_LINK, computeForwardKinematics=True)
        return state[4], state[5]

    def tcp_position(self):
        return self.tcp_pose()[0]

    def reset_robot(self):
        self.set_configuration(HOME)
        for joint in FINGER_JOINTS:
            p.resetJointState(self.robot, joint, GRIPPER_OPEN)

    @staticmethod
    def set_object_pose(cube, position, orientation):
        p.resetBasePositionAndOrientation(cube, position, orientation)
        p.resetBaseVelocity(cube, [0, 0, 0], [0, 0, 0])

    def set_object_at_xy(self, cube, xy):
        position, orientation = self.initial_poses[cube]
        self.set_object_pose(cube, [*xy, position[2]], orientation)
        p.performCollisionDetection()

    def restore_initial_state(self):
        for cube, pose in self.initial_poses.items():
            self.set_object_pose(cube, *pose)
        self.reset_robot()
        p.performCollisionDetection()
