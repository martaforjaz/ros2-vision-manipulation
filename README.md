# Vision-guided robotics with ROS 2

I started this project at university to guide a robot's grasp from camera images. I extended it into a simulated parcel workcell using ROS 2, OpenCV and MuJoCo. The robot has to locate the parcel, move it by gripping it with two fingers and decide from a new image whether it landed within 2 mm of the target.

## Faster verified transfers under variable lighting

When the camera saw a dark or uncertain scene, I let it take a second exposure. I also shortened the robot's movements and used contact and encoder signals to decide when it could move on. Together these changes raised verified placements within 2 mm from **96.8% to 99.3%** and increased the number of verified transfers per simulated hour by **16.1%**.

| Controller | Verified placements / 1,296 | Verified per simulated hour | Accepted faults / 1,152 |
| --- | ---: | ---: | ---: |
| Stabilized baseline | 1,254 | 832 | 0 |
| Adaptive exposure only | **1,290** | 810 | 0 |
| Faster motion only | 1,252 | **999** | 0 |
| Both changes | **1,287** | **966** | 0 |

All four policies ran on the same simulated scenes with varied lighting, mass, box dimensions and friction. The rate includes camera time and refusals on task requests. It excludes scene resets, recovery labor and real hardware latency. The ROS 2 station still defaults to the stabilized baseline. The [benchmark](adaptive_benchmark.py) runs all four policies.

[Four-way comparison and reproduction](evidence/adaptive/README.md) · [All 9,792 new trials](evidence/adaptive/test/trials.csv) · [Controller](vision_grasp/commission.py)

### What happens close to the 2 mm boundary?

In a separate stress test with small commanded offsets, the combined controller incorrectly confirmed **18 of 1,322** completed placements that fell outside 2 mm. A second camera vetoed all 18 in an offline comparison on the same trajectories. It also rejected 137 additional in-tolerance placements. This is a trade-off for settings where an incorrect confirmation costs more than a manual review.

[Boundary test, denominators and trade-offs](evidence/boundary/README.md) · [Paired outcomes](evidence/boundary/trials.csv)

## Parcel transfer under camera drift

I built a second workcell to answer two questions. Can the gripper still move a parcel after the camera shifts? When should the robot refuse to confirm the transfer?

Using OpenCV and MuJoCo, I recalibrated the camera from fixed landmarks, retried a missing or stale observation once and stabilized the wrist during transport. Two moving fingers hold a free parcel by friction. A second image checks its final position.

**540 of 540 feasible transfers** passed an independent 2 mm check across nine simulated conditions. Wrist control and a slower carry added 37 successful placements over the previous policy, with median cycle time rising from 3.65 to 4.24 simulated seconds. The controller declined all 480 persistent fault cases. In a separate mass sweep it verified 716 of 720 transfers.

![Measured gripper and parcel height, alongside four policies on the same 540 tasks.](figures/commission.png)

[Read the experiment and reproduce the ROS 2 restart test](deploy/README.md) · [Inspect all 4,080 paired runs](evidence/commission/test/trials.csv)

## Chess and marker demos

![Original illustration of a robot arm reaching across a chessboard.](figures/chess-illustration.png)

I built a simulated workcell that reads ArUco tags, moves a chess piece with MuJoCo, and checks the board through a second camera observation before updating the game.

![Animated MuJoCo end-effector trace for e2 to e4 alongside the synthetic ArUco camera before and after verification.](figures/chess-simulation.gif)

The replay shows the sampled MuJoCo trajectory for the opening move **e2 → e4**, paired with the actual synthetic camera frames before motion and after verification. [Explore the interactive match replay](https://martaforjaz.github.io/#robotics).

To regenerate both visuals, run `python -m pip install -r requirements.txt Pillow==12.2.0`, then `python readme_visuals.py`.

## Pick-and-place benchmark

I use ArUco marker detection, camera pose estimation, and planar inverse kinematics to execute the resulting targets in MuJoCo. ROS 2 carries the synthetic camera image and publishes the simulation result.

![Four phases from the ROS 2 camera topic to marker pose, planning and MuJoCo execution.](figures/paper-workflow.svg)
The vector figures are available as PDF in [figures/](figures/). With Python, NumPy and Matplotlib installed, run `python paper_figures.py` to regenerate them. The visual conventions follow [figures4papers](https://github.com/ChenLiu-1996/figures4papers).

## Results

The reachable marker produced a target about **0.303 m** from the arm base. MuJoCo brought the end effector to the pick location and transferred the payload to **(0.20, 0.22) m**, within the demo's **2 mm** tolerance at both stages. A marker at about **0.610 m** was rejected as unreachable. A blank image produced no motion plan.

![Actual simulated end-effector trajectory, with approach and transfer in navy and plum.](figures/paper-results.svg)

Panel a shows the end-effector path. Panel b shows position over simulation time. The dashed line marks the transition from approach to transfer.

[Scenario results](evidence/scenarios.json) · [Sampled simulator trajectory](evidence/trajectory.csv)

## Vision-verified chess

The table-top workcell reads individually tagged pieces from a synthetic overhead image. It checks each legal move, runs one transfer in MuJoCo or two transfers for a capture, maps the simulated payload endpoint to a board square, and reacquires the camera frame before committing the resulting FEN.

The scripted run completed **10 plies**, including **two captures** and **one recovered camera occlusion**. A separate injected wrong-square placement was rejected without updating the game. The Stockfish run completed another ten plies. [Scripted trace](evidence/chess-scripted.json) · [Stockfish trace](evidence/chess-stockfish.json) · [Interactive replay](https://martaforjaz.github.io/#robotics)

```bash
python chess_demo.py
python chess_demo.py --stockfish /path/to/stockfish
```

After building the ROS package, run `ros2 run vision_grasp chess_demo`. Publish a UCI move such as `e2e4` to `/chess/move` as a `std_msgs/msg/String`, then inspect `/chess/result`. Pass `--ros-args -p stockfish_path:=/path/to/stockfish` to request an engine reply after each accepted move.

The portfolio replay pairs the board with a video rendered from the sampled MuJoCo arm positions. To regenerate the video and verified-move timestamps:

```bash
python -m pip install imageio imageio-ffmpeg Pillow
python render_chess_video.py evidence/chess-scripted.json chess-arm.mp4 chess-arm-times.json
```

The board uses fixed synthetic calibration and ArUco identifiers. Each transfer uses an idealized grasp, with no collision-aware planning. Castling and promotion are explicitly unavailable in this demo.

## Live browser simulator

[Open the MuJoCo WebAssembly simulator](https://martaforjaz.github.io/web/) · [Watch the synchronized replay and video](https://martaforjaz.github.io/#robotics-replay)

Run the recorded ten moves live, step through one move at a time, switch to a top view, or control the two actuated joints manually. The browser integrates the same MuJoCo model and checks placement tolerance. Full ROS 2 and ArUco verification are reproduced by the Python/ROS workflow below.

To regenerate the browser files and serve them locally after installing the project dependencies:

```bash
python export_browser_sim.py
python -m http.server 8000
```

Open `http://localhost:8000/web/`. The page loads the pinned MuJoCo WebAssembly runtime from jsDelivr.

## Run the simulation

```bash
python -m pip install -r requirements.txt
python check_demo.py
python figures.py
```

For ROS 2 Jazzy on Ubuntu 24.04, install ROS 2 and colcon, then clone the repository into the `src/` directory of a ROS workspace. Make the Python requirements available to the same Python interpreter that loads ROS 2. From the workspace root:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select vision_grasp
source install/setup.bash
ros2 run vision_grasp demo --ros-args -p scene:=reachable
```

In another sourced terminal, run `ros2 topic echo /simulated_grasp/plan --once`. Change `scene` to `unreachable` or `missing` to exercise the refusal paths.

## Scope of the original chess and marker demos

The offline runner verifies OpenCV, inverse kinematics and MuJoCo without requiring ROS to be installed. This reconstruction uses a synthetic camera with known intrinsics, a planar two-link arm, and an idealized grasp: the payload follows the end effector after arrival. It does not model contact or collision avoidance and sends no commands to real hardware.

The staged design is inspired by [MoveIt's public pick-and-place tutorial](https://moveit.picknik.ai/main/doc/tutorials/pick_and_place_with_moveit_task_constructor/pick_and_place_with_moveit_task_constructor.html). The implementation uses its own lightweight planner and simulation and is separate from the earlier university project.
