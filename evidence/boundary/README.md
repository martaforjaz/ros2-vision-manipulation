# Can a camera certify a placement close to 2 mm?

The [adaptive benchmark](../adaptive/README.md) includes persistent faults, among them a large 9 mm release command offset. Rejecting those does not establish that placements near the tolerance boundary can be verified reliably. This separate stress test keeps the 1.65 mm decision threshold and independently checks the final position against the original 2 mm tolerance.

## Results with perturbations

| Policy | Completed outside 2 mm | Wrongly confirmed | Completed within 2 mm | Correctly confirmed | Incomplete |
|---|---:|---:|---:|---:|---:|
| Stabilized | 1,262 | 29 (2.30%) | 789 | 360 (45.63%) | 109 |
| Combined | 1,322 | 18 (1.36%) | 819 | 401 (48.96%) | 19 |
| Combined with second view | 1,322 | 0 (0% observed) | 819 | 264 (32.23%) | 19 |

For each policy, filter the CSV to positive offsets. Each row represents a distinct request. Exclude incomplete motions when computing the two conditional rates.

1. Divide accepted placements **outside** tolerance by all completed placements outside tolerance. The baseline denominator is 2,160 minus 109 incomplete motions minus 789 within tolerance, giving 1,262. Both combined variants have 2,160 minus 19 minus 819, giving 1,322.
2. Divide accepted placements **inside** tolerance by all completed placements inside tolerance, including refusals. The baseline denominator is 360 + 429 = 789. The combined denominators are 401 + 418 = 264 + 555 = 819.

A different question asks how many **of the confirmations** were wrong. Those fractions were 29/389 (7.46%), 18/419 (4.30%) and 0/264. The denominator here is the number of accepted requests.

All completed motions in these runs passed the lift and contact checks. The original and combined controllers can reach different positions on the same scene, so their conditional rates refer to different subsets. Only the two combined variants share exactly the same physical outcomes. An incomplete request cannot count as a verification.

The second camera checked 349 of the combined controller's 419 approvals. Of the 18 incorrect approvals it blocked, 12 had a conflicting measurement and six lacked a usable second view. It also blocked **137 correct approvals**. Zero observed errors does not establish a zero error probability. The camera acts as a conservative veto, not a general improvement to completion rate.

## Controls without an injected offset

| Policy | Correctly confirmed / 432 | Confirmed outside tolerance | Incomplete | Correct transfers per simulated hour |
|---|---:|---:|---:|---:|
| Stabilized | 394 | 0 | 23 | 815.02 |
| Combined | 425 | 0 | 4 | 962.83 |
| Combined with second view | 404 | 0 | 4 | 912.08 |

For general operation the combined controller completed the most verified control requests. The second view deserves consideration when a false confirmation is particularly costly and a rejected placement can be independently inspected. No thresholds were adjusted after these trials.

## Design

- **432 control scenes** without an injected offset and **2,160 perturbed scenes** at 1.80, 1.95, 2.05, 2.25 and 2.50 mm. Each magnitude uses an independent layout for each combination of mass, friction, footprint, lighting and imaging condition. Angles are sampled uniformly. The task conditions are nominal, perspective drift and dim blur. New seeds begin at 2100000.
- Both physical simulation runs per scene use the same layout and perturbation. The disturbance shifts the commanded release point, not the camera's target. The achieved error is measured separately with the simulator. A perturbed release can land **inside** tolerance. The denominator for false confirmations is the number of completed motions that actually finished outside 2 mm.
- The third policy reuses the combined controller's physical trajectory. If the primary camera accepts a release with an observed error of at least 1.00 mm, it asks for an additional check. A separate synthetic camera uses a different optical centre and scale, camera drift and read noise. Both images are independently rasterized, including a buffered pre-motion view of the target. The verifier receives only pixels. It must also see an error of at most 1.65 mm. If the second view is unavailable or disagrees, the request is refused. It cannot rescue a refusal or trigger another movement.
- This is an offline paired ablation. The rate estimate charges an extra 80 ms per requested pair and excludes camera processing, buffering, setup and physical reset costs. The two views share the same planar assumptions and detector. Correlated errors remain possible. The challenge deliberately overrepresents difficult placements and cannot estimate a field failure rate.

## Reproduction

Run from the repository root with the dependencies in [the previous study](../adaptive/README.md).

```bash
python boundary_benchmark.py
python -m unittest -v test_boundary test_adaptive test_commission
```

[Code](../../boundary_benchmark.py) · [Per-offset summaries](summary.json) · [Paired outcomes](trials.csv)
