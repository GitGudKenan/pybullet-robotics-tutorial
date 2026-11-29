"""Final project: two industrial pick-and-place tasks with PID + gravity."""

import argparse

import pybullet as p

from config import GRIPPER_OPEN, HOME, PICK_2, PLACE_1, PLACE_2, PLANNER_SEED
from pid_control import PIDController
from pick_and_place import execute_task, execute_trajectory, plan_home, plan_task
from scene import Scene


def main(gui=True):
    client = p.connect(p.GUI if gui else p.DIRECT)
    if client < 0:
        raise RuntimeError("Could not connect to PyBullet.")
    try:
        scene = Scene(gui=gui)
        controller = PIDController(scene)
        cube1, cube2 = scene.cubes

        print("Franka Panda dual pick-and-place", flush=True)
        print("Planning all paths before execution...", flush=True)
        scene.restore_initial_state()

        task1 = plan_task(scene, 1, cube1, cube2, PLACE_1)
        scene.set_object_at_xy(cube1, PLACE_1)
        # Use the predicted post-task scene for all subsequent plans.
        scene.set_object_at_xy(cube2, PICK_2)
        return_home = plan_home(scene, task1, PLANNER_SEED + 50)
        print("Task 1 and home return: VALID", flush=True)

        scene.set_configuration(HOME)
        task2 = plan_task(scene, 2, cube2, cube1, PLACE_2)
        scene.set_object_at_xy(cube1, PLACE_1)
        scene.set_object_at_xy(cube2, PLACE_2)
        final_home = plan_home(scene, task2, PLANNER_SEED + 80)
        print("Task 2 and final home: VALID", flush=True)

        # Restore the real initial state; no robot or cube teleportation follows.
        scene.restore_initial_state()
        for task in (task1, task2):
            p.removeBody(task.checker.proxy)
        p.performCollisionDetection()

        print("Execution started.", flush=True)
        task1_ok = execute_task(controller, task1)
        if task1_ok:
            execute_trajectory(controller, return_home, GRIPPER_OPEN)
            controller.hold(HOME, 0.4, GRIPPER_OPEN)
        task2_ok = execute_task(controller, task2) if task1_ok else False
        if task2_ok:
            execute_trajectory(controller, final_home, GRIPPER_OPEN)
            controller.hold(HOME, 0.8, GRIPPER_OPEN)

        success = task1_ok and task2_ok
        print("Overall:", "OK" if success else "FAILED", flush=True)
        if gui:
            input("Press Enter to exit...")
        return success
    except RuntimeError as error:
        print(f"Project stopped: {error}", flush=True)
        return False
    except KeyboardInterrupt:
        return False
    finally:
        if p.isConnected(client):
            p.disconnect(client)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--no-gui", action="store_true", help="Run without visualization.")
    args = parser.parse_args()
    raise SystemExit(0 if main(gui=not args.no_gui) else 1)
