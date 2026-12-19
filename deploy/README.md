# Commissioning a simulated parcel workcell

I tested how a change in camera pose affects a pick-and-place cycle. Each trial starts with a new synthetic image. A two-finger gripper has to carry a 45 g parcel over a 50 mm divider and confirm its release from a second image. The controller can decline a task when it lacks enough evidence.

## Paired results

I [fixed the policies and seeds](https://github.com/martaforjaz/ros2-vision-manipulation/commit/3d3e159) before running the evaluation. Development used 12 layouts per condition starting at seed 47000. Evaluation used 60 other layouts per condition starting at 804000. All four policies ran on each of the 1,020 test layouts, with the execution order rotated. The conditions have equal weight by design.

| Cumulative changes | Verified within 2 mm / 540 | Movements / 540 | p95 final XY error after motion | Median simulated time¹ | Persistent faults accepted / 480 |
|---|---:|---:|---:|---:|---:|
| Fixed calibration | 87 | 420 | 12.60 mm | 3.65 s | 5 |
| Recalibrate from landmarks | 335 | 420 | 1.89 mm | 3.65 s | 0 |
| Allow one camera retry per stage | 503 | 540 | 1.82 mm | 3.65 s | 0 |
| Stabilize wrist and adapt carry time | **540** | 540 | **1.29 mm** | 4.24 s | 0 |

¹ Median across all 540 feasible requests, including early refusals. Error percentiles include all attempts that started motion, including failures. The first two policies moved on fewer layouts. The last two give the closest paired comparison. Stabilizing the wrist and slowing the carry cost an additional 0.59 simulated seconds for 37 more verified transfers. The benchmark records wall time separately.

[Development](../evidence/commission/development/summary.json) · [Held-out results by condition](../evidence/commission/test/summary.json) · [Trial records](../evidence/commission/test/trials.csv) · [Sample trajectory](../evidence/commission/example.json)

## What counts as a successful transfer?

* The controller estimates positions from synthetic ArUco images on a calibrated plane. It fits a homography with RANSAC using up to eight landmarks. It rejects an unreliable fit. The retry handles a missing tag or an image older than 150 ms by acquiring one more frame. A motion command is never retried by this mechanism.
* The arm uses two planar joints, wrist yaw, a vertical lift and two actuated fingers. The parcel is a free body moved through contact and friction. The final controller compensates wrist yaw using joint positions and velocities and varies the carry duration with joint travel.
* After release, visual verification requires an estimated error of at most 1.65 mm. A separate scorer checks the actual final XY position against a 2 mm tolerance, verifies that the parcel centre rose above 90 mm and checks for forbidden contacts. The simulator uses ground truth to set the scene and score the outcome. Target selection uses images.
* The nine feasible conditions cover nominal operation, translation, perspective changes, a displaced landmark, partial visibility, dim blurred images, temporary occlusion before and after motion, and a stale initial frame.
* Five persistent faults require refusal before motion. They cover a missing or duplicate parcel, a stale stream, insufficient landmarks and an unreachable target. The remaining three exercise loss of grip, a 9 mm release offset and loss of visibility after placement. These can result in movement before refusal. Any accepted fault counts against the policy, even if the parcel lands on target.

## Where it still fails

On 180 further layouts I varied parcel mass across 25, 45, 75 and 100 g with fixed geometry. The final controller verified **179/180 at each mass**. All four refusals occurred on the same dim, blurry layout, seed 943068. The camera estimated 1.72 mm of error, above the 1.65 mm cutoff, while the simulated placement was about 1.09 mm from target. [Mass sweep records](../evidence/commission/mass/trials.csv)

The trials use a known planar fixture, consistent tag sizes, synthetic noise, simulated contacts and a fixed obstacle. They do not measure real camera latency, depth errors, hardware wear or field failure rates. This controller has no hardware interface. The older chess demo uses a separate idealized grasp.

## Reproduce locally

From the repository root, with Python 3.11, run the following commands. The scripts regenerate the corresponding evidence files. The recorded runs used Windows, NumPy 2.2.6, OpenCV 4.12.0 and MuJoCo 3.3.7. Wall times vary by host.

```bash
python -m pip install -r requirements.txt
python -m unittest -v test_commission
python commission_benchmark.py --jobs 4
python commission_benchmark.py --test --jobs 4
python parcel_sweep.py
# Optional chart
python -m pip install matplotlib
python commission_plot.py
```

## ROS 2 Jazzy and restart recovery

```bash
docker build -f deploy/Dockerfile -t vision-commission .
docker run --rm --network none --cpus 2 --memory 3g -e ROS_DOMAIN_ID=61 vision-commission
```

The [integration test](../check_commission_ros.py) sends requests over ROS 2, checks result and observation topics, restarts the node and replays a completed request. To run interactively in a sourced workspace, use `ros2 run vision_grasp commission`. Publish a JSON string such as `{"id":"A","case":"occluded_pick","seed":702}` on `/workcell/request` using `std_msgs/msg/String`. Results use the same message type on `/workcell/result`. Diagnostic frames are published after simulation on `/workcell/observation` as `sensor_msgs/msg/Image`.

The SQLite journal at `~/.ros/vision_commission.sqlite3` reserves a request ID before motion. The same ID and payload return the cached result with zero new motions. Changed payloads cause an ID conflict. If interrupted between reservation and completion, the station returns `reconcile` and waits for human review. Recovery depends on retaining the journal. A new container needs a persistent volume to reuse prior state.

## Design references

I drew on [MoveIt Task Constructor](https://moveit.picknik.ai/main/doc/tutorials/pick_and_place_with_moveit_task_constructor/pick_and_place_with_moveit_task_constructor.html) for staged motion, [Nav2 recovery](https://docs.nav2.org/rolling/configuration_and_development/configuration_guide/core_servers/bt_plugins/controls/RecoveryNode/) for bounded retries, [OpenCV](https://docs.opencv.org/4.x/d9/dab/tutorial_homography.html) for planar mapping and [Ravens](https://github.com/google-research/ravens) for repeatable visual manipulation tasks. The planner and benchmark here are independent implementations.
