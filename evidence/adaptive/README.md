# Exposure and motion under changing parcel conditions

The [earlier policy](../../deploy/README.md) passed a fixed 45 g transfer benchmark but missed four requests when parcel mass varied. All four came from a single low-light layout. Slowing down the robot had also increased median cycle time. This experiment separates the benefit of a second exposure from the effect of shortening dwell and travel.

## New test results

| Controller | Verified within 2 mm / 1,296 | Verified per simulated hour | p95 cycle (s) | p95 error after motion (mm) | Accepted faults / 1,152 |
|---|---:|---:|---:|---:|---:|
| Stabilized | 1,254 | 831.93 | 4.719 | 1.293 | 0 |
| Exposure only | **1,290** | 810.40 | 4.916 | **1.281** | 0 |
| Motion only | 1,252 | **999.10** | **3.954** | 1.367 | 0 |
| Both | 1,287 | 965.52 | 4.170 | 1.362 | 0 |

The combined controller recovered 38 baseline failures and lost five previously successful placements. It verified 99.3% of requests, up from 96.8%, and delivered 16.1% more correct placements per simulated hour. The higher speed increased p95 error by 0.07 mm. Each policy recorded zero accepted placements outside tolerance. The exposure-only controller recovered 39 failures and lost three. Higher completion and higher speed favor different settings.

Of the nine remaining refusals with both changes, seven occurred under dim, blurry imaging. Three tasks stopped before motion. The other six physically met the 2 mm target but failed the stricter 1.65 mm image-based check or the two-frame consistency test. Across all conditions, exposure control raised verified transfers in dim, blurry scenes from 103 to 139 of 144 by itself and to 137 with both changes.

The original four refusals at seed 943068 were physically within tolerance at every mass. With exposure control the camera's reported error fell from 1.720 to 1.385 mm, recovering all four verifications. The combined controller's true error rose from about 1.09 to 1.27 mm. This was a correction to verification on one known layout, not an improvement to its physical accuracy.

On the earlier reference benchmark, the combined controller verified 539 of 540 requests versus 540 for the baseline, with zero accepted persistent faults out of 480 for both. Its single refusal was physically within tolerance. The rate rose from 842 to 1,008 correct transfers per simulated hour. The baseline reproduced the original archived outcomes and simulated times for all 1,020 requests.

[Complete results by condition](test/summary.json) · [Paired records](test/trials.csv)

## Matched conditions

Each scene runs four times. The original stabilized controller is the baseline. The second controller changes the camera policy only. The third changes motion timing only. The fourth combines both changes. All four receive the same initial observation and physical setup per scene. Order rotates by seed and MuJoCo resets every trajectory.

| Split | Scenes | Purpose |
|---|---:|---|
| [Development](development/summary.json) | 272 | Select policy settings, including recapture after lost landmarks in poor light |
| [Replay](replay/trials.csv) | 4 | Revisit the one troublesome layout at four masses |
| [Reference](reference/summary.json) | 1,020 | Repeat all previously published test scenes and check the baseline against the archive |
| [New test](test/summary.json) | 2,448 | One new layout per combination of condition, parcel, grip and illumination |

The new test crosses each of the [17 camera and motion conditions](../../deploy/README.md) with the following settings.

- **Mass in grams** at 25, 45, 75 and 100.
- **Box footprint in millimetres** of 32 × 32, 29 × 39, 36 × 30 and 35 × 40. Height stays at 30 mm. The same planar tag fits all four footprints. MuJoCo compiles geometry and inertia before the run.
- **Finger-to-parcel sliding friction** at 0.60, 0.95 and 1.50. Both finger pads and the box are configured to produce the intended MuJoCo contact coefficient.
- **Relative illumination** at 18%, 50% and 100%. The dim and blurred condition adds its original optical blur, black offset and variable attenuation on top of these levels.

The nine task conditions yield 1,296 transfer requests. The eight persistent faults yield 1,152 requests that must be rejected. The new seeds start at 1500000. They do not repeat the development, replay or reference layouts. The distribution is deliberately balanced rather than estimated from a warehouse.

## Camera and motion rules

[Exposure](../../vision_grasp/commission.py) uses a sparse estimate of background intensity. After a valid detection, it requests a second frame if this estimate is below 165 on the 8-bit image, landmark residual exceeds 0.45 mm or the observed release error is within 0.45 mm of the 1.65 mm decision threshold. Weak anchors in dim light can trigger a retry. The original missing-tag and stale-frame retry stays in place. Each stage gets at most two frames and a request can cause at most one move.

The second exposure targets a background of 220 at one to four times the normal integration time. The simulator applies the gain before independent read noise and charges 40 to 160 ms for the capture. Both policies use the same seeded optics per capture index. A fresh frame must pass the original geometry checks. When two valid observations disagree by more than 1 mm in either target, the controller refuses the request. Otherwise the second observation replaces the first.

[Motion](../../vision_grasp/contact.py) reduces unloaded stroke times by 15%. It can finish the usual 90 ms dwell early after eight consecutive settled 2 ms samples from encoders and contact switches. It keeps the requirement for at least 50 ms of bilateral contact during closing. It shortens the carry by 10% only if measured joint speeds after lifting are below 0.003 in their respective units. The contact monitor remains active. Neither rule sees the scene label, parcel mass, friction, lighting parameter or simulator's true parcel coordinates. The simulated plant uses these to create observations, simulate the task and inject failures.

## Scoring and limitations

The release decision threshold remains 1.65 mm. A separate scorer requires an accepted release within 2 mm of the intended target, a peak parcel height above 90 mm and zero forbidden contacts. A physically good placement can still be refused. Any acceptance on a persistent fault counts as a failure even if the parcel landed on target. Use the `faults.accepted` field to count such cases.

The rate is 3,600 times correct verified tasks divided by **all** simulated task seconds, including camera time and failures. Persistent faults are reported separately. Cycle percentiles include all task requests. Position error percentiles include only tasks that moved. A refusal before motion consumes little simulated time. Compare rate alongside completion and fault counts. A new request resets to the home pose with a fresh parcel. Reset, recovery labor, inference compute time and hardware latency are excluded. These are normalized simulated rates, not measured warehouse throughput.

The camera uses synthetic planar images, discrete marker pixels, fixed tag size and additive read noise. It does not model depth, real exposure controls, shot noise, wear or moving conveyor belts. The four shapes are rectangular boxes. In particular, changing friction and mass does not validate a physical robot. The original ROS 2 station still uses the stabilized controller by default.

## Reproduction

From the repository root with Python 3.11, run the commands below. The tests verify the saved evidence, including the paired configurations, rate and original baseline. The benchmark commands regenerate each split on CPU. Simulator versions are included in the summary. Wall times vary by machine.

```bash
python -m pip install -r requirements.txt numpy==2.2.6
python -m unittest -v test_commission test_adaptive
python adaptive_benchmark.py development --jobs 5
python adaptive_benchmark.py replay --jobs 4
python adaptive_benchmark.py reference --jobs 5
python adaptive_benchmark.py test --jobs 5
```

[Benchmark code](../../adaptive_benchmark.py) · [Test trials](test/trials.csv) · [Reference trials](reference/trials.csv) · [Development trials](development/trials.csv)
