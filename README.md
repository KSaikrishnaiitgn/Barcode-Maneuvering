# bm_pick_place(Barcode Maneuvering)

ArUco-marker-guided pick and place system for the **HEAL robot (robotA)** using ROS2 Humble. A fixed overhead RealSense camera detects an ArUco marker attached to the target object, transforms the detected pose into the robot's base frame, and commands the robot to pick the object and deliver it to a predefined place position.

---

## Repository structure

```
bm_pick_place/
├── scripts/
│   ├── aruco_detector.py          # Camera subscriber + pose transformer + publisher
│   └── pick_and_place_aruco1.py   # ArUco-guided pick and place sequencer
│
├── utils/
│   ├── dls_velocity_commander.py  # DLS Cartesian velocity controller (ROS2 node)
│   └── gripper_commands/
│       └── heal_dynamixel_gripper.py  # Dynamixel gripper open/close interface
│
├── README.md
└── .gitignore
```

---

## System overview

```
Camera PC                        Robot PC (your machine)
─────────────────                ──────────────────────────────────────────────
RealSense ROS2 node              Terminal 1: aruco_detector.py
  publishes:                       subscribes to camera topics over ROS2 network
  /camera/camera/color/image_raw   detects ArUco marker in image
  /camera/camera/color/camera_info applies HEAL-specific transform chain
                    ─────────────► publishes pose in robot base frame
                                   on /aruco/id{N}/pose (frame_id = "base_link")

                                 Terminal 2: pick_and_place_aruco1.py
                                   reads pose from /aruco/id{N}/pose
                                   computes pre-grasp, grasp, lift waypoints
                                   commands robot via DLSVelocityCommander
                                   controls gripper (open → grasp → release)
                                   delivers object to fixed PLACE_POS
```

---

## Prerequisites

### Both PCs
- ROS2 Humble
- Same `ROS_DOMAIN_ID` set on both machines
- Both on the same network subnet

```bash
echo "export ROS_DOMAIN_ID=42" >> ~/.bashrc
echo "export ROS_IP=<this_machine_ip>" >> ~/.bashrc
source ~/.bashrc
```

### Robot PC only
```bash
pip install scipy numpy opencv-contrib-python --break-system-packages
```

Python packages used:
- `rclpy` — ROS2 Python client
- `cv2` (opencv-contrib) — ArUco detection and pose estimation
- `numpy` — matrix math and transform chain
- `scipy` — rotation utilities (`Rotation.from_matrix`, `as_quat`)
- `cv_bridge` — converts ROS2 Image messages to OpenCV frames
- `urdf_parser_py`, `kdl_parser_py`, `PyKDL` — used internally by `DLSVelocityCommander`

---

## Script details

### `scripts/aruco_detector.py`

**Purpose:** Subscribes to the RealSense camera node running on the camera PC, detects ArUco markers in each frame, transforms their pose from the camera optical frame into the HEAL robot's base frame, and publishes the result as a `PoseStamped` message.

**Key design decisions:**

**Network subscription** — The script subscribes to topics published by the RealSense node on the camera PC. No local camera is required on the robot PC. ROS2's DDS layer handles cross-machine topic discovery automatically as long as both machines share `ROS_DOMAIN_ID` and are on the same subnet.

Topics subscribed:
```
/camera/camera/color/image_raw        # color image stream
/camera/camera/color/camera_info      # intrinsic calibration (K matrix, distortion)
```

**Camera intrinsics** — The node reads `K` (3×3 camera matrix) and distortion coefficients directly from the `/camera_info` topic. No hardcoded calibration file is needed.

**ArUco dictionary** — Uses `DICT_4X4_50`. Marker physical size is set to `0.045 m`. All detected marker IDs are tracked; a separate publisher is created dynamically for each new ID seen.

**HEAL-specific transform chain** — The camera is mounted at a fixed overhead position relative to the robot. The pose detected by ArUco is in the camera optical frame. Two transforms are applied in sequence to express the pose in the robot's base frame:

```
T_base_object = T_BASE_LINK  @  T_LINK_OPTICAL  @  T_optical_object
```

- `T_BASE_LINK` — calibrated 4×4 homogeneous transform from camera link frame to robot base frame. Obtained from hand-eye calibration.
- `T_LINK_OPTICAL` — fixed 4×4 rotation-only transform that corrects the axis mismatch between the camera's physical link frame and its optical frame (RealSense convention: optical frame has Z forward, X right, Y down):

```python
T_LINK_OPTICAL = np.array([
    [ 0,  0,  1,  0],
    [-1,  0,  0,  0],
    [ 0, -1,  0,  0],
    [ 0,  0,  0,  1]
])
```

Both position and orientation of the marker are transformed. The published `PoseStamped` has `frame_id = "base_link"`.

**Publisher naming** — Each detected marker ID gets its own topic:
```
/aruco/id0/pose
/aruco/id6/pose
/aruco/id7/pose   ... etc.
```

**Display** — A live OpenCV window shows the camera feed with detected marker axes drawn and the robot-frame `x, y, z` values overlaid on the image.

**Run:**
```bash
python3 scripts/aruco_detector.py
```

Expected output after camera topics are received:
```
[INFO] [aruco_detector]: ArUco detector started — publishing in ROBOT BASE frame
[INFO] [aruco_detector]: Camera intrinsics received.
[INFO] [aruco_detector]: New marker seen — created publisher for ID 6
[INFO] [aruco_detector]: ID 6 | cam: x=0.422 y=-0.272 z=1.279 | robot: x=0.108 y=0.541 z=0.223
```

---

### `scripts/pick_and_place_aruco1.py`

**Purpose:** Waits for a single ArUco pose message (already in robot base frame), computes pick waypoints from it, and executes the full pick and place sequence using the HEAL robot.

**How it takes robot frame values** — The `PoseListener` node subscribes to `/aruco/id{N}/pose`. Because `aruco_detector.py` already publishes in `base_link` frame, **no transform is performed inside this script**. The `x, y, z` values from the message are used directly as robot Cartesian targets.

**Waypoint computation** — From the detected object position `[x, y, z]`:

```
pre_grasp = [x,  y,  max(z, SAFE_Z_MIN) + 0.05]   # hover 5 cm above
grasp     = [x,  y,  max(z, SAFE_Z_MIN)        ]   # descend to object
lift      = [x,  y,  max(z, SAFE_Z_MIN) + 0.18 ]   # lift 18 cm after grasp
place     = PLACE_POS                               # fixed, defined at top of script
```

A `SAFE_Z_MIN = 0.03 m` floor prevents the robot from targeting positions below the table.

**Fixed gripper orientation** — The end-effector orientation is kept constant for all pick waypoints (pre-grasp, grasp, lift). This is intentional: the gripper always approaches the object from the same angle regardless of where the object is on the table. Only the XY position and Z height change. The place position has its own fixed orientation.

```python
PICK_QUAT  = [-0.6425,  0.7662, -0.0063,  0.0024]  # pick orientation [x,y,z,w]
PLACE_QUAT = [-0.6261,  0.7794, -0.0071, -0.0184]  # place orientation [x,y,z,w]
```

**Robot control — `DLSVelocityCommander`** — Each waypoint is sent via `robot.set_target(pos, quat)`. The `DLSVelocityCommander` node runs a Damped Least Squares (DLS) IK loop internally, publishing joint velocity commands at 100 Hz on `/velocity_controller/commands`. Convergence is detected when both position error and `|dq|` (joint velocity norm) drop below their thresholds for 10 consecutive ticks.

**Gripper** — Uses `heal_dynamixel_gripper.GripperController` loaded dynamically from `utils/gripper_commands/`. The gripper is called via ROS2 service calls to `/gripper_controller/command`. No subprocess is spawned — the gripper interface is loaded as a Python module directly.

**Sequence:**
```
1. open_gripper()
2. move → pre_grasp     (hover above object)
3. move → grasp         (descend to object)
4. close_gripper()
5. move → lift          (straight up)
6. move → PLACE_POS     (fixed destination)
7. open_gripper()       (release object)
```

**Important imports note** — The script uses a dynamic `sys.path` insertion to make `utils/` importable:

```python
PROJECT_ROOT = os.path.dirname(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
)
if PROJECT_ROOT not in sys.path:
    sys.path.insert(0, PROJECT_ROOT)

from utils.dls_velocity_commander import DLSVelocityCommander
```

This means the script **must be run from within the workspace** or with the correct working directory. The path resolves three levels up from `scripts/` to find `utils/`. If you move the script or restructure the directory, update the `os.path.dirname` chain accordingly.

Similarly, the gripper module is loaded from an **absolute path**:
```python
GRIPPER_MODULE_PATH = Path(
    "/home/iitgn-robotics/Debojit_WS/RC-DS/utils/gripper_commands/heal_dynamixel_gripper.py"
)
```
Update this path if the workspace location changes.

**Run:**
```bash
python3 scripts/pick_and_place_aruco1.py
```

Expected output:
```
Spinning — place marker in camera view ...
[INFO] [pick_place_pose_listener]: ID 6 | robot base | x=0.108  y=0.541  z=0.223

Object (ID 6) in robot base frame:
  detected : x=0.1080  y=0.5410  z=0.2230
  pre_grasp: [0.108, 0.541, 0.273]
  grasp    : [0.108, 0.541, 0.223]
  lift     : [0.108, 0.541, 0.403]
  place    : [0.2918, 0.3815, 0.2216]

========== PICK & PLACE SEQUENCE ==========
[1] Opening gripper...
[2] Moving to pre-grasp...
  ✓ [pre-grasp] converged in 6.2s
[3] Descending to grasp...
  ✓ [grasp] converged in 3.1s
[4] Closing gripper...
[5] Lifting object...
  ✓ [lift] converged in 4.8s
[6] Moving to place position...
  ✓ [place] converged in 7.3s
[7] Releasing object...

========== DONE ==========
```

---

## Running the full system

### Step 1 — Camera PC: start the RealSense node
```bash
export ROS_DOMAIN_ID=42
export ROS_IP=10.0.58.122        # camera PC IP
ros2 launch realsense2_camera rs_launch.py align_depth.enable:=true
```

### Step 2 — Robot PC: verify camera topics are visible
```bash
ros2 topic list | grep camera
ros2 topic hz /camera/camera/color/image_raw   # should show ~30 Hz
```

### Step 3 — Robot PC, Terminal 1: start ArUco detector
```bash
source ~/.bashrc
python3 scripts/aruco_detector.py
```
Wait for `Camera intrinsics received.` and confirm the marker is detected in the OpenCV window with robot-frame values shown.

### Step 4 — Robot PC, Terminal 2: run pick and place
```bash
source ~/.bashrc
python3 scripts/pick_and_place_aruco1.py
```
Hold the marker in front of the camera. The robot will begin moving as soon as one stable detection is received.

---

## Configuration

All tunable parameters are at the top of each script.

### `aruco_detector.py`
| Parameter | Default | Description |
|---|---|---|
| `marker_size` | `0.045` m | Physical side length of the ArUco marker |
| `aruco_dict` | `DICT_4X4_50` | ArUco dictionary — must match printed markers |
| `T_BASE_LINK` | (4×4 matrix) | Camera-to-robot calibrated transform |
| `T_LINK_OPTICAL` | (4×4 matrix) | Optical frame axis correction — do not change |

### `pick_and_place_aruco1.py`
| Parameter | Default | Description |
|---|---|---|
| `PICK_QUAT` | `[-0.6425, 0.7662, -0.0063, 0.0024]` | Fixed gripper orientation for all pick waypoints |
| `PLACE_POS` | `[0.2918, 0.3815, 0.2216]` | Fixed place destination in robot base frame |
| `PLACE_QUAT` | `[-0.6261, 0.7794, -0.0071, -0.0184]` | Gripper orientation at place position |
| `PRE_GRASP_Z_OFFSET` | `0.05` m | Hover height above detected object |
| `LIFT_Z_OFFSET` | `0.18` m | Lift height after grasping |
| `SAFE_Z_MIN` | `0.03` m | Minimum Z target — prevents going below table |
| `WAYPOINT_TIMEOUT` | `40.0` s | Max time allowed per waypoint before moving on |
| `VALID_IDS` | `{0..10}` | Set of marker IDs that trigger the pick |

---

## Common issues

| Symptom | Cause | Fix |
|---|---|---|
| `ros2 topic list` shows no camera topics | Different `ROS_DOMAIN_ID` or different subnet | Set same `ROS_DOMAIN_ID` on both PCs; check IPs are on same subnet |
| `Camera intrinsics received` never prints | Camera node not running or topics not flowing | Run `ros2 topic hz /camera/camera/color/image_raw` to verify |
| `RTPS_TRANSPORT_SHM Error` on startup | Stale FastDDS shared memory lock files | `sudo rm -rf /dev/shm/fastrtps_*` |
| Robot Z target is negative | Transform calibration error | Adjust `T_BASE_LINK` translation or add `SAFE_Z_MIN` floor |
| `Multiple publishers on /velocity/command` | Stale IK process still running | `pkill -f heal_dls_ik.py` before restarting |
| SciPy NumPy version warning | System scipy vs pip numpy version mismatch | Safe to ignore — does not affect functionality |

---

## Notes

- The pick and place script latches on the **first** ArUco detection. To pick a different object, restart the script.
- The gripper orientation (`PICK_QUAT`) is fixed for all pick positions. If the object requires a different approach angle, update this quaternion.
- `DLSVelocityCommander` uses `pos_thresh = 0.003 m` and `dq_stop_thresh = 0.01 rad/s` for convergence. For faster (less precise) motion, increase `pos_thresh`.
- Do not run `aruco_detector.py` and `pick_and_place_aruco1.py` in the same terminal. They must be separate processes so both can spin their ROS2 executors independently.