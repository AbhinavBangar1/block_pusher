# block_pusher — ROS2 Humble + Gazebo Grid Simulation

A minimal simulation of a differential-drive robot pushing a block
to a target on a 10 × 10 grid.

```
Grid layout (cell size = 1 m)
  (0,0) ── (1,0) ── … ── (10,0)
    │                        │
  (0,1)                   (10,1)
    │                        │
   …                         …
    │                        │
  (0,10) ─ … ──────── (10,10)

Robot starts : (1, 1)
Block starts : (3, 3)   ← orange box
Target       : (7, 7)   ← green circle
```

---

## Prerequisites

| Software | Version |
|----------|---------|
| Ubuntu   | 22.04   |
| ROS 2    | Humble  |
| Gazebo   | 11 (Classic, ships with Humble) |

Install dependencies (if needed):

```bash
sudo apt install ros-humble-gazebo-ros-pkgs \
                 ros-humble-robot-state-publisher \
                 ros-humble-gazebo-ros2-control   # optional
```

---

## 1 — Build the package

```bash
# Create / navigate to your workspace
mkdir -p ~/ros2_ws/src
cp -r block_pusher ~/ros2_ws/src/

cd ~/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select block_pusher
source install/setup.bash
```

---

## 2 — Run the simulation

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash

ros2 launch block_pusher block_pusher.launch.py
```

Gazebo opens, the robot spawns at (1,1), and after a 5-second warm-up
the planner node starts automatically.

---

## What you will see

1. **Navigate to push position** — robot drives to (2, 3),
   one cell behind the block along the dominant push axis.
2. **Align** — robot rotates to face (+X direction initially).
3. **Push** — robot drives forward, physically pushing the block
   along the grid until the block reaches (7, 7).

Terminal output from the planner node shows each step.

---

## Tweaking positions

Edit the top of `scripts/push_planner.py`:

```python
BLOCK_START = (3, 3)   # must match .world file block pose
TARGET      = (7, 7)   # must match .world file target pose
```

Edit `worlds/grid_world.world` to move the block/target models to
match (change the `<pose>` tag).

---

## File structure

```
block_pusher/
├── CMakeLists.txt
├── package.xml
├── launch/
│   └── block_pusher.launch.py
├── scripts/
│   └── push_planner.py          ← all planning logic lives here
├── urdf/
│   └── robot.urdf               ← 4-wheel diff-drive robot
└── worlds/
    └── grid_world.world         ← 10×10 grid + block + target
```
