#!/usr/bin/env python3
from __future__ import annotations

import os
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from geometry_msgs.msg import PoseStamped
from pathlib import Path
from importlib.util import module_from_spec, spec_from_file_location

# ── Make RC-DS root importable ────────────────────────────────────────────────
PROJECT_ROOT = Path(__file__).resolve().parent.parent

if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from utils.dls_velocity_commander import DLSVelocityCommander


# ══════════════════════════════════════════════════════════════════════════════
#  GRIPPER
# ══════════════════════════════════════════════════════════════════════════════


GRIPPER_MODULE_PATH = Path(
    "/home/iitgn-robotics/Saikrishna/BM_wk/src/bm_pick_place/utils/gripper_commands/heal_dynamixel_gripper.py"
)

def load_gripper_controller():
    spec   = spec_from_file_location("heal_dynamixel_gripper", GRIPPER_MODULE_PATH)
    module = module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.GripperController


# ══════════════════════════════════════════════════════════════════════════════
#  CONFIGURATION  — edit these values
# ══════════════════════════════════════════════════════════════════════════════

# End-effector orientation used for all pick waypoints (pre-grasp, grasp, lift)
# These are the working quaternions from your original pick and place code
PICK_QUAT  = [0.727939247203165,  -0.6849382033155285, -0.005092393819851136, 0.030629684055973768]

# Fixed place position and orientation — change to your real target
PLACE_POS  = [-0.44087194082830894,  0.34293539724811356,  0.5215884800674981]
PLACE_QUAT = [0.5471120347714512, -0.455080977814638, -0.466398879457691, 0.5253968122097102]

# Vertical offsets (metres)
PRE_GRASP_Z_OFFSET = 0.05    # hover above object before descending
LIFT_Z_OFFSET      = 0.18    # lift height after grasping

# Safety floor — robot never targets below this Z in robot base frame
SAFE_Z_MIN = 0.03

# Convergence — how long to wait for each waypoint (seconds)
WAYPOINT_TIMEOUT = 40.0

# ArUco marker IDs that trigger the pick
VALID_IDS = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10}


# ══════════════════════════════════════════════════════════════════════════════
#  ARUCO POSE LISTENER
#  Subscribes to /aruco/id{N}/pose — already in robot base frame
#  (ArUco detector node handles the camera→robot transform)
# ══════════════════════════════════════════════════════════════════════════════

class PoseListener(Node):

    def __init__(self):
        super().__init__('pick_place_pose_listener')
        self.received    = False
        self.pos_robot   = None
        self.quat_robot  = None
        self.detected_id = None

        for mid in VALID_IDS:
            self.create_subscription(
                PoseStamped,
                f'/aruco/id{mid}/pose',
                lambda msg, m=mid: self._cb(msg, m),
                10
            )
        self.get_logger().info(f"Waiting for marker from IDs: {VALID_IDS}")

    def _cb(self, msg: PoseStamped, marker_id: int):
        if self.received:
            return   # latch on first detection

        self.pos_robot  = [msg.pose.position.x,
                           msg.pose.position.y,
                           msg.pose.position.z]
        self.quat_robot = [msg.pose.orientation.x,
                           msg.pose.orientation.y,
                           msg.pose.orientation.z,
                           msg.pose.orientation.w]
        self.detected_id = marker_id
        self.received    = True

        self.get_logger().info(
            f"ID {marker_id} | robot base | "
            f"x={self.pos_robot[0]:.3f}  "
            f"y={self.pos_robot[1]:.3f}  "
            f"z={self.pos_robot[2]:.3f}"
        )


# ══════════════════════════════════════════════════════════════════════════════
#  MOVE HELPER
#  Blocks until goal_reached() or timeout
# ══════════════════════════════════════════════════════════════════════════════

def move_to(robot: DLSVelocityCommander,
            executor: MultiThreadedExecutor,
            pos: list,
            quat: list,
            label: str = ""):
    """
    Update robot target and spin until goal_reached() or WAYPOINT_TIMEOUT.
    Returns True on success, False on timeout.
    """
    print(f"\n  → [{label}]  pos={[round(v,4) for v in pos]}")

    robot.set_target(pos, quat)

    start   = time.time()
    last_print = 0.0

    while True:
        executor.spin_once(timeout_sec=0.02)

        elapsed = time.time() - start

        # Print status every 2 seconds
        if elapsed - last_print >= 2.0:
            dq = robot._last_dq_norm
            dq_str = f"{dq:.4f}" if dq is not None else "n/a"
            print(f"    {elapsed:.0f}s — |dq|={dq_str}  "
                  f"goal_reached={robot.goal_reached()}")
            last_print = elapsed

        if robot.goal_reached():
            print(f"  ✓ [{label}] converged in {elapsed:.1f}s")
            return True

        if elapsed > WAYPOINT_TIMEOUT:
            print(f"  ✗ [{label}] timeout after {elapsed:.1f}s — continuing anyway")
            robot.publish_zero_velocity()
            time.sleep(0.5)
            return False


# ══════════════════════════════════════════════════════════════════════════════
#  MAIN
# ══════════════════════════════════════════════════════════════════════════════

def main(args=None):
    rclpy.init(args=args)

    # ── Step 1: get object pose from ArUco ───────────────────────────────────
    listener = PoseListener()
    print("\nSpinning — place marker in camera view ...")

    while rclpy.ok() and not listener.received:
        rclpy.spin_once(listener, timeout_sec=0.1)

    if not listener.received:
        print("No ArUco pose received. Exiting.")
        listener.destroy_node()
        rclpy.shutdown()
        return

    obj_pos  = listener.pos_robot
    detected = listener.detected_id
    listener.destroy_node()

    # ── Step 2: compute waypoints ─────────────────────────────────────────────
    grasp_z     = max(obj_pos[2], SAFE_Z_MIN)
    pre_grasp_z = grasp_z + PRE_GRASP_Z_OFFSET
    lift_z      = grasp_z + LIFT_Z_OFFSET

    pre_grasp_pos = [obj_pos[0], obj_pos[1], pre_grasp_z]
    grasp_pos     = [obj_pos[0], obj_pos[1], grasp_z]
    lift_pos      = [obj_pos[0], obj_pos[1], lift_z]

    print(f"\nObject (ID {detected}) in robot base frame:")
    print(f"  detected : x={obj_pos[0]:.4f}  y={obj_pos[1]:.4f}  z={obj_pos[2]:.4f}")
    print(f"  pre_grasp: {pre_grasp_pos}")
    print(f"  grasp    : {grasp_pos}")
    print(f"  lift     : {lift_pos}")
    print(f"  place    : {PLACE_POS}")

    # ── Step 3: load gripper ──────────────────────────────────────────────────
    GripperController = load_gripper_controller()
    gripper = GripperController(
        workspace_path="/home/iitgn-robotics/Debojit_WS/addverb_ws",
        verbose=True,
    )

    # ── Step 4: create robot node starting at pre_grasp ──────────────────────
    robot = DLSVelocityCommander(
        robot_id="robotA",
        base_link="base_link",
        tip_link="rq_tool_tip",
        joint_names=["joint1", "joint2", "joint3",
                     "joint4", "joint5", "joint6"],
        target_pos=pre_grasp_pos,        # first target = pre_grasp
        target_quat=PICK_QUAT,
        joint_state_topic="/joint_states",
        velocity_command_topic="/velocity_controller/commands",
        robot_description_topic="/robot_description",
        ee_pose_topic=None,
        ee_pose_is_stamped=False,
        max_cartesian_vel=0.05,
        max_angular_vel=0.15,
        dt=0.01,
        damping=0.1,
    )

    executor = MultiThreadedExecutor()
    executor.add_node(robot)

    # Wait until KDL is ready before starting sequence
    print("\nWaiting for KDL and joint states...")
    while rclpy.ok() and not robot._kdl_ready:
        executor.spin_once(timeout_sec=0.1)
    print("KDL ready — starting sequence\n")

    # ── Step 5: pick and place sequence ──────────────────────────────────────
    print("========== PICK & PLACE SEQUENCE ==========")

    # [1] Open gripper
    print("\n[1] Opening gripper...")
    gripper.open_gripper()
    time.sleep(2)

    # [2] Move to pre-grasp (hover above object)
    print("\n[2] Moving to pre-grasp...")
    move_to(robot, executor, pre_grasp_pos, PICK_QUAT, "pre-grasp")
    time.sleep(0.5)

    # [3] Descend to grasp
    print("\n[3] Descending to grasp...")
    move_to(robot, executor, grasp_pos, PICK_QUAT, "grasp")
    time.sleep(0.5)

    # [4] Close gripper
    print("\n[4] Closing gripper...")
    gripper.close_gripper()
    time.sleep(2)

    # [5] Lift straight up
    print("\n[5] Lifting object...")
    move_to(robot, executor, lift_pos, PICK_QUAT, "lift")
    time.sleep(1)

    # [6] Move to place
    print("\n[6] Moving to place position...")
    move_to(robot, executor, PLACE_POS, PLACE_QUAT, "place")
    time.sleep(0.5)

    # [7] Open gripper to release
    #print("\n[7] Releasing object...")
    #gripper.open_gripper()
    #time.sleep(2)

    print("\n========== DONE ==========")

    # ── Cleanup ───────────────────────────────────────────────────────────────
    try:
        robot.publish_zero_velocity()
    except Exception:
        pass

    robot.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()