> **TL;DR** KISS-ICP builds LiDAR odometry from the oldest tool in the box, point-to-point ICP, and adds only four well-reasoned pieces around it: motion prediction with deskewing, voxel subsampling, an adaptive matching threshold and a robust kernel. With 7 parameters, no IMU and one fixed configuration it reaches 0.50% translational error on KITTI, on par with systems that have 30 to 107 parameters, and it runs unchanged on cars, drones, segways and handheld LiDARs.

> **Why it is a classic:** It reset the baseline. Since this paper, a new LiDAR odometry method is expected to beat a simple, open-source, untuned ICP, and KISS-ICP is the usual baseline for that comparison.

| At a glance | |
|---|---|
| **Task** | LiDAR odometry: estimate the sensor's motion scan by scan, with no IMU, no loop closure and no per-sensor tuning |
| **Input → output** | A stream of LiDAR scans (with per-point timestamps if the scan is to be deskewed) → a 6-DoF pose per scan and a local voxel map |
| **Core idea** | Treat registration as "how far did the real motion deviate from the predicted motion", and let the size of past deviations set the matching threshold and the kernel scale |
| **Tested on** | KITTI and MulRan (cars), Newer College (handheld), NCLT (segway); also shown on a drone and a Livox LiDAR. Same 7 parameters everywhere |
| **Headline result** | KITTI seq. 00–10: 0.50% relative translational error, best in the table; MulRan: best on every sequence; 38 Hz on raw KITTI scans |
| **Code** | Open source: github.com/PRBonn/kiss-icp |

## Why this paper

Suppose you mount a LiDAR on a new car and want odometry by tonight. Every well-known method (LOAM-style features, surfels, meshes, continuous-time trajectories) comes with a config file tuned for one sensor and one dataset. On your car the edge detector finds too few edges, the 1 m matching threshold is wrong for your speed, and the motion compensation wants an IMU you have not calibrated.

KISS-ICP asks how much of that machinery is really needed. The answer is "very little, if the basics are done right". For a planning person moving into SLAM it is the best first LiDAR paper, because every design choice is argued from how a vehicle moves and how a scanner records, not from tuning.

![Figure 1. Maps built with the same parameter set on four platforms: a car (MulRan dataset), a drone, a segway (NCLT dataset) and a handheld Livox LiDAR. Blue is the map, yellow is the latest scan. Look at how different the yellow scans are: dense rings for the car, sparse rings for the segway. (From the paper.)](fig1.jpg)

Figure 1 is the paper's claim in one picture. The four panels are enlarged one by one further down.

## Before you read

- **LiDAR odometry.** Estimating how the sensor moved by aligning each new scan with what was seen before. Aligning against a small map of recent scans (scan-to-map) is more stable than against the previous scan only. There is no loop closure, so errors add up slowly: this is drift.
- **ICP.** Iterative Closest Point. Pair every point of the new scan with its nearest map point, compute the rigid motion that brings the pairs together, apply it, and repeat until nothing changes. **Point-to-point** ICP minimizes the distance between the paired points. **Point-to-plane** ICP minimizes the distance to the local surface, which needs a surface normal for every point. Normals have to be estimated from neighbouring points, and that estimate has its own parameters.
- **Rigid transform, rotation and Exp/Log.** A pose T = (R, t) is a rotation R plus a translation t. A small rotation can also be written as a 3-vector: its direction is the rotation axis, its length the angle. `Log` turns a rotation matrix into that vector and `Exp` turns it back. This is what lets us say "half of this rotation": halve the vector, then apply `Exp`.
- **Motion distortion and deskewing.** A spinning LiDAR needs 0.05 to 0.1 s for one sweep. If the car moves during the sweep, the first and last points are measured from different places and the scan is bent. Deskewing moves every point to where it would have been if the sensor had stood still.
- **Outliers, threshold and robust kernel.** Some pairs are wrong: a moving car, a point with no true partner. Two standard defences exist. A distance threshold discards pairs that are too far apart. A robust kernel (an M-estimator, here Geman-McClure) lets the influence of a pair fade as its distance grows.
- **Constant velocity model.** The simplest motion prediction: in the next 0.1 s the robot moves exactly as it did in the last 0.1 s. The only thing that makes it wrong is acceleration.

## The problem

Each family of LiDAR odometry carries assumptions that stop it from working out of the box on another robot.

| Approach | How it works | Where it fails |
|---|---|---|
| Features (LOAM, LeGO-LOAM, F-LOAM) | Extract edge and plane points, register those | The extraction is hand-tuned to sensor resolution and scene structure |
| Point-to-plane on a surface model (SuMa, IMLS-SLAM, meshes) | Align to surfels, implicit surfaces or triangles | Needs normals, which add parameters and are unreliable with sparse or noisy scans |
| Multi-metric (MULLS) | Combines several feature types and metrics | Good results, but many parameters tuned per run |
| Continuous time (CT-ICP) | Estimates the motion inside the sweep during registration | More complex, and the motion profile of the robot must be known in advance |

On top of this, almost every ICP uses a **fixed** matching threshold (often 1 m or 2 m) and a fixed cap on the number of iterations. The right threshold depends on how wrong the initial guess can be, on how many things move in the scene and, to some degree, on sensor noise, so it differs between a highway and a campus.

The authors count the entries in the config files: 107 parameters in MULLS, 49 in SuMa, 30 in CT-ICP. To their knowledge, no existing 3D LiDAR odometry works out of the box across sensors, motion profiles and robot types.

## Key idea

Do not think of registration as "align two arbitrary point clouds". For a moving robot it is **"how much did the real motion differ from the motion I predicted?"**

A vehicle does not teleport. Over 0.1 s it does almost what it did in the previous 0.1 s, and the only thing that can make the prediction wrong is acceleration. So:

1. The prediction gives a strong initial guess, and it is good enough to deskew the scan without an IMU.
2. The corrections ICP had to apply in the past show how wrong the prediction usually is. That number sets how far to search for a matching point and how hard to suppress outliers. Nothing is tuned by hand.

**An analogy.** A ship's navigator predicts the next position from speed and heading (dead reckoning), then corrects it with a sighting of the coast. In calm water the corrections are tiny, so the navigator only looks for the lighthouse close to where it should be and ignores a light far off. After a storm has pushed the ship around, the corrections were large, and the navigator searches a wider area. KISS-ICP sets its search radius the same way.

| | Typical pipeline | KISS-ICP |
|---|---|---|
| What is registered | Features or points with normals | Raw point coordinates |
| Deskewing | IMU or continuous-time optimization | Constant velocity model |
| Matching threshold | Fixed, tuned per dataset | 3σ of past prediction errors |
| Kernel scale | Fixed | σ/3, from the same statistic |
| Stop criterion | Iteration cap | Only "correction smaller than γ" |
| Parameters | 30 to 107 | 7 |

## How it works

```flow
1. Predict | The constant velocity model turns the last two poses into a velocity and a predicted pose.
2. Deskew | Every point is moved according to its timestamp inside the sweep.
3. Subsample twice | Voxel size 0.5·v for the map update, then 1.5·v for registration; one original point per voxel.
4. Match with adaptive threshold | Nearest neighbors in the local map, accepted only if closer than τ = 3σ.
5. Robust point-to-point ICP | Minimize kernel-weighted distances; iterate until the correction is below γ.
6. Update | Add the scan to the voxel map, drop voxels beyond r_max, and record how large the correction was.
```

The paper has no pipeline figure, so the flow above is the map of this section. The loop runs once per scan.

### Step 1: Predict

**In:** the last two poses T_{t−1} = (R_{t−1}, t_{t−1}) and T_{t−2}. **Out:** a predicted motion T_pred, a linear velocity v and an angular velocity ω.

```
T_pred = ( R_{t−2}ᵀ R_{t−1} ,  R_{t−2}ᵀ (t_{t−1} − t_{t−2}) )

v = R_{t−2}ᵀ (t_{t−1} − t_{t−2}) / Δt
ω = Log( R_{t−2}ᵀ R_{t−1} ) / Δt
```

In words: T_pred is the motion the sensor made between the last two scans, written in the sensor's own frame (that is what multiplying by R_{t−2}ᵀ does). The prediction is "the same motion once more". Dividing by the sweep time Δt (0.05 or 0.1 s) turns it into velocities.

Example: between the last two scans the car moved 1.0 m forward and turned 1° to the left, at 10 Hz. Then v = 10 m/s forward and ω = 10°/s about the vertical axis. The predicted pose of the new scan is another 1.0 m forward and another 1° left.

Why constant velocity? The paper gives two reasons. It needs no extra sensor and no time synchronization, so it works on any platform. And at 10–20 Hz the deviation caused by acceleration within one sweep is "fairly small", which the experiments confirm. The paper notes that wheel odometry or an IMU can supply v and ω instead, and nothing else changes.

### Step 2: Deskew

**In:** the raw scan, with a relative timestamp s_i ∈ [0, Δt] for every point, and (v, ω). **Out:** the corrected scan P*.

```
p*_i = Exp(s_i · ω) · p_i + s_i · v
```

In words: a point measured s seconds after the sweep started is rotated by the angle the sensor turned in s seconds and shifted by the distance it travelled in s seconds. After this, all points are expressed as if they had been measured at one instant.

Continue the example (v = 10 m/s, ω = 10°/s, Δt = 0.1 s). A point measured halfway through the sweep, s = 0.05 s, is rotated by 0.5° and shifted by 0.5 m. A point measured at the very end is shifted by a full metre. So without deskewing, a scan taken at 36 km/h is bent by up to 1 m between its first and last point, far more than the accuracy we want from ICP.

There is no IMU, no time synchronization between sensors and no bias to estimate. The paper adds one condition: this works "as long the motion between the start and end of the sweep is small".

### Step 3: Subsample twice

**In:** the deskewed scan P*. **Out:** two thinned clouds, P*_merge for the map and P̂* for registration.

No keypoints are extracted, because keypoint extraction needs parameters that depend on the environment. The scan is only thinned with a voxel grid, an idea the paper takes from CT-ICP ("double downsampling").

- First with voxel size α·v = 0.5·v. This cloud, P*_merge, is added to the map after registration.
- Then P*_merge is thinned again with β·v = 1.5·v. This smaller cloud, P̂*, is the one ICP works on, which keeps ICP fast.

Here v is the voxel size of the map (Step 6), v = 0.01·r_max. For a sensor with r_max = 100 m that is 1 m, so the merge cloud has at most one point per 0.5 m cube and the registration cloud one point per 1.5 m cube.

One detail matters: each voxel keeps one **original** point (the first one inserted), not the voxel center. Most libraries return the center. A center is a made-up point that no laser beam measured, and using it adds discretization error. So the reduced cloud is a true subset of the scan.

![Figure 1, top-left panel (automotive, MulRan). Blue is the local map, yellow is the latest scan. The scan is a set of dense rings on the road, closest together near the car. Voxel subsampling thins exactly these over-sampled nearby rings while keeping the sparse far points. (From the paper.)](fig4.jpg)

Look at the yellow rings in the car panel. Near the sensor the rings almost touch, so thousands of points describe a few square metres of road. One point per voxel removes that redundancy and leaves a roughly uniform density, without any rule that knows what a "ring" is.

### Step 4: Match with adaptive threshold

**In:** the registration cloud, the local map, and the history of past ICP corrections. **Out:** point pairs (s, q) with distance below τ.

This is the heart of the paper. The scan is aligned to a **local map** (Step 6), not to the previous scan, because frame-to-map is "more reliable and robust". Every point looks up its nearest neighbour in the map's voxel grid. A pair is kept only if the two points are closer than a threshold τ.

How should τ be chosen? The paper's argument: the scan has already been moved by the prediction. If the prediction were perfect, static points would land exactly on the map. So the distance a correct pair can have is bounded by **how wrong the prediction can be**. And we can measure that from the past: after each scan, the ICP correction ΔT = (ΔR, Δt) is exactly the prediction error of that scan.

How far can a correction ΔT move a point?

![Figure 2. A point p at the maximum range r_max. A rotation error ΔR by angle θ moves it along an arc with chord δ_rot; a translation error Δt moves it by δ_trans. The sum δ(ΔT) is the farthest any point can be from where the prediction put it. (From the paper.)](fig2.jpg)

```
δ_rot(ΔR)   = 2 · r_max · sin(θ / 2),    θ = arccos( (tr(ΔR) − 1) / 2 )
δ_trans(Δt) = ‖Δt‖
δ(ΔT)       = δ_rot + δ_trans
```

In words, following Figure 2: θ is the angle of the rotation error. A point at range r turned by θ moves along a chord of length 2·r·sin(θ/2). The paper takes the worst case, a point at the maximum range r_max. The translation error moves every point by ‖Δt‖. By the triangle inequality the true displacement of any point is at most the sum, so δ is an upper bound for the whole scan.

The paper also tried using each point's own range instead of r_max. The results did not change and the run time tripled, so r_max stays.

Then the past values of δ are summarised by one number:

```
σ_t = sqrt( (1 / |M_t|) · Σ_{i ∈ M_t} δ(ΔT_i)² ),     M_t = { i < t : δ(ΔT_i) > δ_min }

τ_t = 3 · σ_t          (matching threshold)
κ_t = σ_t / 3          (kernel scale, used in Step 5)
```

In words: σ is the root mean square of all past deviations that were larger than δ_min = 0.1 m. The paper treats δ as Gaussian with standard deviation σ and takes the three-sigma bound as the threshold. The δ_min filter is there because a robot that stands still or drives at constant speed for a long time produces a long run of δ ≈ 0, which would shrink σ toward zero and make the threshold uselessly tight.

Before any history exists, τ starts at τ₀ = 2 m. Smooth driving gives a tight threshold that rejects moving objects. Hard braking and sharp turns widen it automatically. The worked example below runs the numbers.

### Step 5: Robust point-to-point ICP

**In:** the registration cloud P̂*, the prediction, the map, τ and κ. **Out:** the pose T_t of the new scan.

First the cloud is moved to where the prediction says it is, in the global frame:

```
S = { s_i = T_{t−1} · T_pred · p  :  p ∈ P̂* }
```

Then ICP iterates. In iteration j, every s finds its nearest map point q within τ, and the solver computes the correction

```
ΔT_est,j = argmin_T  Σ_{(s,q)}  ρ( ‖T·s − q‖ )

ρ(e) = (e² / 2) / (κ + e²)
```

In words: find the rigid motion T that brings the paired points together, where each pair's distance e is passed through the Geman-McClure kernel ρ. For small e, ρ grows like e² (ordinary least squares). For large e it flattens toward the constant 1/2, so moving a far-off pair a little closer gains almost nothing, and the solver stops caring about it. The scale κ = σ/3 decides where "large" begins, and it follows the same σ as the threshold.

A feel for the kernel: with κ = 0.13, a pair 0.05 m apart has 96% of the weight of a perfect match, a pair 0.36 m apart about 25%, and a pair 0.9 m apart about 2% (our arithmetic from the kernel formula, using the weight κ²/(κ + e²)²).

After each iteration the points are updated, s ← ΔT_est,j · s, and the pairs are searched again. The paper does not spell out the solver for the inner minimisation; the open-source code is the reference.

**Stop criterion.** Iterations stop when the applied correction is smaller than γ = 10⁻⁴. There is no cap on the number of iterations, because the authors found that a cap "does not allow the algorithm to always find a good solution".

**The final pose** stacks the three parts:

```
T_t = ΔT_icp · T_{t−1} · T_pred ,      ΔT_icp = product of all ΔT_est,j
```

In words: start from the last pose, apply the predicted motion in the sensor frame, then apply the total ICP correction in the global frame. The correction is done in the global frame for speed: the points need to be transformed only once per iteration.

One small step is easy to miss when reimplementing. The threshold in Step 4 needs the deviation in the **local** frame, so the global correction is converted first:

```
ΔT_t = (T_{t−1} · T_pred)⁻¹ · ΔT_icp · (T_{t−1} · T_pred)
```

This ΔT_t goes into δ(ΔT) and then into σ for the next scan.

### Step 6: Update the local map

**In:** P*_merge and the new pose T_t. **Out:** the updated map.

The map is a voxel grid stored in a hash table (a 3D array would waste memory on empty space). A voxel has side v = 0.01·r_max and holds at most N_max = 20 points.

- The points of P*_merge are transformed by T_t and inserted.
- A voxel that already holds 20 points is not updated.
- Voxels farther than r_max from the current pose are deleted.

So memory stays bounded however long the drive is, and the map always covers roughly what the sensor can currently see. Keeping up to 20 real points per voxel is what makes point-to-point matching work: the nearest neighbour of a scan point is usually a real surface point a few centimetres to decimetres away, not a coarse voxel center (the last half-sentence is our reading). The paper notes that the hash table could be replaced by a VDB, an octree or a k-d tree.

**All seven parameters**, the same in every experiment:

| Parameter | Value | Used in |
|---|---|---|
| Initial threshold τ₀ | 2 m | Step 4 |
| Minimum deviation δ_min | 0.1 m | Step 4 |
| Max points per voxel N_max | 20 | Step 6 |
| Map voxel size v | 0.01·r_max | Steps 3, 6 |
| Merge factor α | 0.5 | Step 3 |
| Registration factor β | 1.5 | Step 3 |
| ICP convergence γ | 10⁻⁴ | Step 5 |

The maximum range r_max is a property of the sensor and is not counted as a parameter. The paper admits it "might also be adapted to the specific environment", for example to ignore far, less accurate measurements.

## Worked example

**Part 1. One scan of a car, by hand.** Toy numbers for illustration, not from the paper. Take r_max = 100 m, so the map voxel is 1 m, the merge cloud uses 0.5 m and the registration cloud 1.5 m. The LiDAR runs at 10 Hz.

*How large is δ?* The car enters a curve and ICP corrects the prediction by 0.2° of yaw and 2 cm. Then δ_rot = 2 × 100 × sin(0.1°) ≈ 0.35 m and δ = 0.37 m. A tiny angle error moves far points a lot, which is why rotation dominates the bound.

*The threshold.* Suppose the past deviations above 0.1 m were 0.37, 0.50, 0.25 and 0.40 m. Their root mean square is σ = 0.39 m, so τ = 1.17 m and κ = 0.13.

*What happens to three points of the next scan:*

| Point | Distance to nearest map point | Result |
|---|---|---|
| On a building wall | 0.05 m | Matched, relative weight 0.96 |
| On a slowly moving pedestrian | 0.9 m | Matched, relative weight 0.02 |
| On a car driving past | 1.5 m | Beyond τ, not matched |

The weights follow from the kernel formula, scaled so that a perfect match has weight 1. The threshold removes the gross outlier, and the kernel takes care of the borderline one.

*Then the driver brakes hard* and the next correction gives δ = 0.9 m. The root mean square over the five values is 0.53 m, so τ grows to 1.60 m for the following scan. Nobody touched a parameter.

*And on a straight road at constant speed?* The corrections give δ of a few centimetres, below δ_min = 0.1 m. They are not added to the history, so σ and τ stay where they were instead of collapsing.

**Part 2. The paper's own test of this.** The authors pick the two KITTI sequences with the largest (00) and smallest (04) average acceleration and compare fixed thresholds with the adaptive one. Values are relative translational error in %, lower is better.

| Threshold τ | Seq. 00 | Seq. 04 | Avg. 00–10 |
|---|---|---|---|
| Fixed 0.3 m | 0.54 | 0.39 | 0.53 |
| Fixed 0.5 m | 0.51 | 0.41 | 0.51 |
| Fixed 1.0 m | 0.53 | 0.37 | 0.51 |
| Fixed 2.0 m | 0.55 | 0.39 | 0.53 |
| **Adaptive** | **0.51** | **0.36** | **0.50** |

The best fixed value is 0.5 m for sequence 00 and 1.0 m for sequence 04, and each is worse on the other sequence. The adaptive threshold matches or beats the best fixed value on both without knowing which sequence it is on. Note how small the differences are: 0.50 against 0.51–0.53 on average. The adaptive threshold does not buy accuracy so much as it removes a number you would otherwise have to tune.

## Results

**Setup.** One configuration for everything. Datasets: KITTI (car), MulRan (car in Korea, a different LiDAR), Newer College (handheld) and NCLT (segway). Baselines: SuMa, F-LOAM, IMLS-SLAM, MULLS and CT-ICP. Two metrics:

- **Relative translational error** (the KITTI metric): drift as a percentage of distance travelled, averaged over many sub-segments of the trajectory. 0.50% means about 0.5 m of error per 100 m. The relative rotational error is the same idea for heading.
- **ATE** (absolute trajectory error): the average distance between the estimated and the true trajectory. It grows with the length of the route when there is no loop closure.

**KITTI benchmark** (scans already deskewed by the dataset, so deskewing is switched off for KISS-ICP and CT-ICP). Relative translational error in %:

| Method | Pose-graph SLAM | Seq. 00–10 | Seq. 11–21 (test) |
|---|---|---|---|
| SuMa++ | yes | 0.70 | 1.06 |
| MULLS | yes | 0.52 | not reported |
| CT-ICP | yes | 0.53 | 0.59 |
| IMLS-SLAM | no | 0.55 | 0.69 |
| MULLS | no | 0.55 | 0.65 |
| F-LOAM | no | 0.84 | 1.87 |
| SuMa | no | 0.80 | 1.39 |
| **KISS-ICP** | no | **0.50** | 0.61 |

**MulRan**, averaged over the three runs of each sequence. The relative errors use the KITTI metric (translation in %, then rotation); the ATE is given as translation in m, then rotation in rad. The paper lists no SuMa result for Sejong.

| Sequence, method | Rel. error: trans. / rot. | ATE: trans. / rot. |
|---|---|---|
| KAIST, **KISS-ICP** | **2.28 / 0.68** | **17.40 / 0.06** |
| KAIST, MULLS | 2.94 / 0.86 | 37.24 / 0.11 |
| KAIST, F-LOAM | 3.43 / 0.99 | 46.17 / 0.15 |
| KAIST, SuMa | 5.59 / 1.73 | 43.61 / 0.14 |
| DCC, **KISS-ICP** | **2.34 / 0.64** | **15.16 / 0.05** |
| DCC, MULLS | 2.96 / 0.98 | 38.35 / 0.12 |
| DCC, F-LOAM | 3.83 / 1.14 | 42.70 / 0.13 |
| DCC, SuMa | 5.20 / 1.71 | 36.22 / 0.11 |
| Riverside, **KISS-ICP** | **2.89 / 0.64** | **49.02 / 0.08** |
| Riverside, MULLS | 5.42 / 2.21 | 91.16 / 0.16 |
| Riverside, F-LOAM | 5.47 / 1.18 | 138.09 / 0.22 |
| Riverside, SuMa | 13.86 / 2.13 | 227.24 / 0.38 |
| Sejong, **KISS-ICP** | **4.69 / 0.70** | **1369.54 / 0.33** |
| Sejong, MULLS | 5.93 / 0.84 | 2151.00 / 0.49 |
| Sejong, F-LOAM | 7.87 / 1.20 | 3448.97 / 0.82 |

**Handheld and segway.** Relative translational error in %:

| Method | Newer College 01-short | Newer College 02-long | NCLT 2012-01-08 |
|---|---|---|---|
| MULLS | 0.82 | 1.23 | not reported |
| F-LOAM | 2.02 | fails | not reported |
| CT-ICP | **0.48** | **0.58** | **1.17** (from its paper) |
| KISS-ICP | 0.51 | 0.96 | 1.27 |

![Figure 1, top-right panel (drone, Voxgraph dataset). The yellow scan fans out over the ground between the buildings, a different viewpoint and sensor orientation from the car's. The paper names the drone as a platform with a high-acceleration motion profile. (From the paper.)](fig5.jpg)

![Figure 1, bottom-left panel (segway, NCLT dataset). The yellow scan has only a few widely spaced rings: a much sparser sensor than the car's. The paper names the segway, too, as a high-acceleration platform. The map in blue is still sharp: trees, poles and parked cars are recognisable. (From the paper.)](fig6.jpg)

![Figure 1, bottom-right panel. The handheld Livox LiDAR. The yellow scan is a rosette, not rings: the paper stresses that this sensor has a completely different shooting pattern from a rotating LiDAR. Raw points in a voxel grid do not care about the pattern. (From the paper.)](fig3.jpg)

The three panels above are the qualitative evidence for "one configuration". Compare the yellow scans: a fan (drone), a handful of rings (segway), a flower-like rosette (Livox). A feature extractor written for the rings of a car LiDAR would need a different rule for each. Voxel subsampling and nearest-neighbour matching treat all three as "a set of 3D points". The drone and Livox results are shown as maps only; the paper gives no error numbers for them.

**Deskewing ablation** on raw KITTI scans (the benchmark scans are already compensated, so the raw recordings are used):

| Variant | Rel. trans. error % | Rel. rot. error | Speed |
|---|---|---|---|
| KISS-ICP, no deskewing | 0.91 | 0.27 | 51 Hz |
| KISS-ICP, velocity from the IMU | 0.51 | 0.19 | 38 Hz |
| KISS-ICP, constant velocity | **0.49** | **0.16** | 38 Hz |
| CT-ICP (continuous time) | 0.55 | not reported | 15 Hz |
| IMLS-SLAM | 0.71 | not reported | 1 Hz |
| MULLS | 1.41 | not reported | 12 Hz |

**Kernel ablation.** Without the robust kernel the average KITTI error is 0.67% in translation and 0.25% in rotation. The paper reports only this average.

How to read these numbers:

- **KITTI.** On the public benchmark KISS-ICP ranked second among open-source methods, behind CT-ICP, and ninth overall. CT-ICP is slightly better on the hidden test set (0.59 vs 0.61), and it is a full SLAM system with loop closure. KISS-ICP's numbers are open-loop.
- **MulRan is the strongest result.** KISS-ICP is best on every sequence in every metric. On Riverside the relative error is nearly halved against MULLS (2.89 vs 5.42). CT-ICP is absent because it does not support this dataset. The absolute level (2–5%) is much higher than on KITTI for every method; the paper does not discuss why.
- **Sejong shows what "odometry only" means.** Even the best method has an ATE of 1.4 km on this long drive. Without loop closure, drift accumulates.
- **Newer College.** Short sequence: 0.51% vs 0.48% for CT-ICP, a tie in practice. Long sequence: 0.96% vs 0.58%, a gap the authors attribute to CT-ICP's loop closing. F-LOAM fails outright on the long one.
- **NCLT with a grain of salt.** The CT-ICP number is copied from its paper because the authors could not reproduce it. They also found misaligned ground-truth poses and missing frames, and they advise against using NCLT for odometry evaluation.
- **Deskewing matters, the IMU does not.** Without deskewing the error nearly doubles (0.91% vs 0.49%). Taking the velocity from the IMU gives no gain over constant velocity (0.51% vs 0.49%). The simple one-shot correction also beats CT-ICP's continuous-time formulation here (0.49% vs 0.55%) at more than twice the speed.
- **The kernel matters too.** Without it the error rises from 0.50% to 0.67%, a larger effect than any choice of threshold in the table of Part 2.
- **Speed.** 38 Hz with deskewing on a 10 Hz sensor. The paper states that the system runs faster than the sensor frame rate on all datasets, but leaves per-sequence timings and the hardware to the project page.

## Limitations

- **Odometry only.** No loop closure and no global map. On long routes a full SLAM system wins (Newer College long, Sejong). The authors call pose-graph optimization "orthogonal" and easy to add.
- **"On par", not "better".** On the KITTI test set and on Newer College, CT-ICP is ahead. The claim of the paper is simplicity at equal accuracy.
- **Geometry only, and no degeneracy check.** In a tunnel or a long corridor, point-to-point ICP can slide along the direction that the scene does not constrain. The paper neither tests such scenes nor detects the case. (Our observation.)
- **Constant velocity has limits.** The authors say it works as long as the motion within one sweep is small. Aggressive motion, a dropped frame or a low scan rate break the prediction. (The last two are our reading.)
- **r_max is a hidden knob.** It is not counted among the seven parameters, yet the voxel size and the rotation bound both scale with it, and the paper admits it may be adapted to the environment.
- **The threshold remembers everything.** σ is computed over all past deviations of the run. Our reading: after one violent event the threshold stays wide for a long time, and late in a long run it reacts slowly.
- **3σ and σ/3 are not derived.** The three-sigma bound is a convention, and the paper gives no argument for dividing by three in the kernel scale. Both work in the experiments; neither is ablated.
- **Thin ablations.** The kernel ablation is one averaged number, the subsampling factors and N_max are not ablated, and run-time details are on the project page, not in the paper.

## Questions you might have

**Q. Everyone moved to point-to-plane years ago. Why does point-to-point work here?**
The paper's argument is about robustness, not accuracy: normals are extra parameters, and with sparse or noisy scans they are unreliable, so a method without normals transfers better between sensors. Why it is also *accurate* is not analysed. Our reading is that the local map does the work: with up to 20 real points per voxel accumulated over many scans, the nearest map point lies almost on the same surface as the scan point, so a point-to-point residual behaves much like a point-to-plane one.

**Q. How can deskewing without an IMU be as good as with one?**
A sweep lasts 0.05–0.1 s, and over that time a vehicle's velocity changes little. The velocity estimated from the last two poses is therefore close to the true velocity during the sweep. In the paper's test on raw KITTI scans, constant velocity gives 0.49% and IMU-based velocity 0.51%. KITTI is a car; the paper does not repeat this comparison on the drone or handheld data, where accelerations are larger.

**Q. Why is the threshold tied to acceleration and not to speed?**
Because the scan is first moved by the prediction. At constant speed the prediction is right whether the car drives 10 or 100 km/h, and correct pairs land close together. Only a *change* of motion (braking, steering) makes the prediction wrong, and the size of the ICP correction measures exactly that.

**Q. What happens when the robot stands still for a minute?**
All corrections are near zero, below δ_min = 0.1 m, so they are left out of the statistic. σ and τ keep their last values. Without this filter the threshold would shrink to almost nothing, and the first real acceleration afterwards would find no correspondences.

**Q. How is this different from CT-ICP, which it borrows from?**
KISS-ICP takes the double downsampling and the voxel hash map from CT-ICP. The difference is the motion model: CT-ICP makes the motion inside the sweep part of the optimization (an "elastic" scan) and is a full SLAM system with loop closure. KISS-ICP deskews once with the predicted velocity and then runs a rigid ICP. In the paper's raw-KITTI comparison the simpler version is slightly more accurate and runs at 38 Hz against 15 Hz.

**Q. Is this SLAM? Can I build a garage map with it?**
It is odometry. It gives a locally consistent trajectory and a sliding local map, with no loop closure, no global optimization and no relocalization. For a mapped garage you would put a pose graph with loop closures on top, which the authors say is straightforward but do not show.

**Q. What do I need to run it on my own data?**
A sequence of 3D scans in the sensor frame, the sensor's maximum range, and per-point timestamps if you want deskewing. No IMU, no calibration between sensors, no feature tuning. The code is at github.com/PRBonn/kiss-icp and, according to the paper, follows the description exactly.

## Practical lens

**Where it fits a parking stack.** KISS-ICP is the LiDAR odometry baseline to run first on a real car, before anything more complex. Its motion-prediction slot is where a vehicle belongs: the paper says wheel odometry can replace the constant velocity model with no other change, and a car has wheel odometry. Its framing, "registration estimates the deviation from the motion prior", is also the cleanest bridge from vehicle dynamics into SLAM.

**What would break on a real car.**

- **Parking maneuvers.** Stop, reverse, turn the wheel at standstill: this is where constant velocity is weakest. Speeds are low, so the errors stay small in metres, but they are the motions that matter most for parking.
- **Degenerate aisles.** A long aisle with identical pillars and parked cars is the textbook case where ICP slides along the aisle. KISS-ICP will not notice.
- **r_max indoors.** Useful ranges in a garage are short. With r_max = 30 m the map voxel is 0.3 m and the registration voxel 0.45 m (our arithmetic from the paper's rule). Too large an r_max gives voxels too coarse for pillars and curbs. It also inflates δ_rot, and with it the threshold.
- **Cars that leave.** The threshold and kernel should reject a car driving past. A parked car that is gone on the next visit is a map-level change, which an odometry method does not handle.
- **Ramps between floors.** Without loop closure, height drift between levels is never corrected.

**What you could try in a week.** Record one garage loop that starts and ends in the same slot. Run the open-source code three times: with constant velocity, with wheel-odometry prediction, and with IMU prediction. Report the end-point error for each. Plot τ over time to see where the car "surprised" the model, and plot the smallest eigenvalue of the ICP Hessian along the route to see where the aisles go degenerate.

**Paper opportunity.** A degeneracy-aware KISS-ICP for garages: keep the simple ICP, detect the weak direction per scan (as X-ICP does), and fill that direction from wheel odometry or from AVM parking-line features. A second thought concerns weighted GICP for AVM SLAM (Sensors 2023), which uses a richer metric. This paper is a reminder to report the plain point-to-point baseline next to it, and its adaptive threshold could be driven by the wheel-odometry deviation in the same way.

**What a 2026 reader should take from it.** Run the simple baseline first and know exactly why it fails before adding a module. Treat registration as a correction to a motion prediction, not as a search from scratch. And derive thresholds from the physics of the platform where you can, because a derived threshold travels to the next robot and a tuned one does not.

## Key terms

- **ICP (Iterative Closest Point)**: alternate between nearest-neighbor matching and solving for the best rigid transform.
- **Point-to-point / point-to-plane**: the residual is the distance to the matched point / to the plane through it (needs normals).
- **Deskewing**: moving each point of a sweep to where it would be if the sensor had not moved during the sweep.
- **Constant velocity model**: predict the next motion as a repeat of the last one.
- **Adaptive threshold (τ)**: the matching cutoff, set to three times the RMS of past prediction errors expressed as point displacement.
- **Robust kernel (Geman-McClure)**: a loss that flattens for large residuals, so outliers barely count.
- **Voxel hash map**: a grid of cubes stored in a hash table; here each cube keeps up to 20 original points.
- **Relative translational error**: the KITTI drift metric, in % of distance travelled.
