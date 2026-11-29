import pybullet as p

from scene import (
    create_scene,
    get_configurations,
    get_place_configuration,
    set_configuration
)

from collision import CollisionChecker


p.connect(p.GUI)

try:
    robot_id, table_id, obstacle_ids = create_scene()

    q_home, q_pick = get_configurations(robot_id)
    q_place = get_place_configuration(robot_id, q_home)

    checker = CollisionChecker(
        robot_id, table_id, obstacle_ids
    )

    print("Disabled collision pairs:", len(checker.disabled_pairs))

    print("Home valid:", checker.configuration_free(q_home))
    print("Pick valid:", checker.configuration_free(q_pick))
    print("Place valid:", checker.configuration_free(q_place))

    print(
        "Direct PICK -> PLACE path valid:",
        checker.edge_free(q_pick, q_place)
    )

    set_configuration(robot_id, q_pick)

    input("Press Enter to exit...")

finally:
    p.disconnect()
