import math

import numpy as np
import pybullet as p
import pybullet_data


def create_box(
    position,
    half_extents,
    color,
    collision=True,
    orientation=(0, 0, 0, 1)
):
    """Create a static box."""

    visual = p.createVisualShape(
        p.GEOM_BOX,
        halfExtents=half_extents,
        rgbaColor=color
    )

    collision_shape = p.createCollisionShape(
        p.GEOM_BOX,
        halfExtents=half_extents
    ) if collision else -1

    return p.createMultiBody(
        baseMass=0,
        baseCollisionShapeIndex=collision_shape,
        baseVisualShapeIndex=visual,
        basePosition=position,
        baseOrientation=orientation
    )


def create_column(x, y):
    """Create an industrial support column."""

    column_id = create_box(
        [x, y, 0.875],
        [0.03, 0.03, 0.21],
        [0.15, 0.17, 0.20, 1]
    )

    # Base plate
    create_box(
        [x, y, 0.653],
        [0.052, 0.052, 0.012],
        [0.05, 0.06, 0.07, 1],
        collision=False
    )

    # Column cap
    create_box(
        [x, y, 1.067],
        [0.034, 0.034, 0.018],
        [0.95, 0.70, 0.02, 1],
        collision=False
    )

    return column_id


def create_rail():
    """Create the horizontal industrial rail."""

    column_a = np.array([0.62, -0.06])
    column_b = np.array([0.50, 0.06])

    center = (column_a + column_b) / 2
    direction = column_b - column_a

    half_length = np.linalg.norm(direction) / 2 + 0.035
    yaw = math.atan2(direction[1], direction[0])

    return create_box(
        [center[0], center[1], 1.10],
        [half_length, 0.025, 0.025],
        [0.92, 0.55, 0.02, 1],
        orientation=p.getQuaternionFromEuler([0, 0, yaw])
    )


def create_scene(return_object=False):
    """Create the robot workcell."""

    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.setGravity(0, 0, -9.81)
    p.setTimeStep(1 / 240)

    p.loadURDF("plane.urdf")

    table_id = p.loadURDF(
        "table/table.urdf",
        basePosition=[0.5, 0, 0],
        useFixedBase=True
    )

    robot_id = p.loadURDF(
        "franka_panda/panda.urdf",
        basePosition=[0, 0, 0.625],
        useFixedBase=True,
        flags=p.URDF_USE_SELF_COLLISION
    )

    p.resetDebugVisualizerCamera(
        1.5, 48, -34, [0.52, 0, 0.84]
    )

    # Industrial structure
    obstacle_ids = [
        create_column(0.62, -0.06),
        create_column(0.50, 0.06),
        create_rail()
    ]

    # Pick zone
    create_box(
        [0.55, -0.25, 0.63],
        [0.08, 0.08, 0.003],
        [1, 0.55, 0, 0.55],
        collision=False
    )

    # Place zone
    create_box(
        [0.55, 0.25, 0.63],
        [0.08, 0.08, 0.003],
        [0, 0.8, 0.2, 0.55],
        collision=False
    )

    # Manipulated object
    object_id = p.loadURDF(
        "cube_small.urdf",
        basePosition=[0.55, -0.25, 0.66]
    )

    # Workspace labels
    p.addUserDebugText(
        "PICK",
        [0.55, -0.25, 0.69],
        textColorRGB=[1, 0.55, 0],
        textSize=1.4
    )

    p.addUserDebugText(
        "PLACE",
        [0.55, 0.25, 0.69],
        textColorRGB=[0, 0.9, 0.2],
        textSize=1.4
    )

    if return_object:
        return robot_id, table_id, obstacle_ids, object_id

    return robot_id, table_id, obstacle_ids


def set_configuration(robot_id, q):
    """Set the robot arm configuration."""

    for joint, position in enumerate(q):
        p.resetJointState(robot_id, joint, position)


def get_configurations(robot_id):
    """Return the reference home and pick configurations."""

    q_home = np.array([
        0.0,
        -0.785,
        0.0,
        -2.356,
        0.0,
        1.571,
        0.785
    ])

    q_pick = np.array([
        -0.16380085953665022,
        0.4022307384206819,
        -0.27301628192870514,
        -2.0096703921981995,
        0.15562094819752442,
        2.3924235594053593,
        0.25504000782919295
    ])

    set_configuration(robot_id, q_home)

    return q_home, q_pick


def get_place_configuration(robot_id, q_home):
    """Return the reference place configuration."""

    return np.array([
        0.1636757383159658,
        0.4022449217796861,
        0.2731467855541213,
        -2.009668196262715,
        -0.15569807928342208,
        2.3924163165176204,
        1.3158075330500207
    ])


if __name__ == "__main__":
    p.connect(p.GUI)

    try:
        robot_id, table_id, obstacle_ids = create_scene()
        q_home, q_pick = get_configurations(robot_id)

        set_configuration(robot_id, q_pick)

        input("Press Enter to exit...")

    finally:
        p.disconnect()
