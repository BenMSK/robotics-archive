> **TL;DR** Kinematic-ICP is a LiDAR odometry for wheeled robots on flat floors. It starts from the wheel odometry and lets ICP change it only in the two ways a unicycle can move, forward/backward and turning, so the estimate can never hop sideways or upwards. A regularizer, tuned automatically from how well the wheel odometry already fits the scan, keeps the wheels' translation in featureless aisles. It has the lowest relative error on all seven test sequences (0.39–0.53% in three warehouses, where the best fusion baseline per site gets 0.61–0.85%) and runs at 100 Hz on one CPU core.

| At a glance | |
|---|---|
| **Task** | Odometry for a wheeled robot with a 3D LiDAR and wheel encoders moving on a planar surface |
| **Input → output** | LiDAR scan + relative wheel odometry + LiDAR-to-base calibration → planar robot pose in the odometry frame |
| **Core idea** | Solve ICP for two "control" corrections (Δx, Δθ) of a unicycle model instead of a free 6-DoF pose, and penalize Δx by 1/β, where β is the scan mismatch at the wheel-odometry guess |
| **Tested on** | Dexory warehouse robot in 3 warehouses (464 m, 4,120 m, 9,500 m) and a Clearpath Husky on 3 campus runs and 1 park run |
| **Headline result** | Best RPE on 7 of 7 sequences and best ATE on 4 of 7; Warehouse Small: RPE 0.53%, ATE 0.26 m vs 0.61%, 0.40 m for Fuse |
| **Code** | Open source: github.com/PRBonn/kinematic-icp (results reproducible with tag v0.0.1) |

## Why this paper

A 12 m tall, 500 kg inventory robot rolls down a warehouse aisle. On both sides are racks, identical for a hundred metres. Its wheel encoders say exactly how far it rolled, but its heading drifts a little with every floor joint, and by the end of a long run the wheel-odometry track of a neat back-and-forth route looks like a ball of wool (Figure 1, left). A LiDAR odometry should fix this. Yet the standard ones do worse here: the racks look the same everywhere, so scan matching slides along the aisle, and it also reports small motions that a heavy wheeled robot cannot make, such as a centimetre sideways or a jump along z.

![Figure 1 (lower half). Left: the raw wheel odometry of a warehouse run. It is locally smooth, but the heading drift turns the route into a tangle. Middle: Kinematic-ICP takes the LiDAR scans and a unicycle model with two unknowns, Δx and Δθ. Right: the corrected trajectory of roughly 10 km, where the back-and-forth passes along the aisles are clearly visible. (From the paper.)](fig1.jpg)

The swap of "underground garage" for "warehouse" is almost free: a flat floor, long repetitive aisles, wheel encoders on board, and a vehicle that cannot move sideways. This paper from the KISS-ICP group in Bonn, with the warehouse-robot company Dexory, shows the smallest change to ICP that uses all of that. There is no factor graph, no IMU and no filter. The change is a few lines of math in the ICP update, and it is deployed on a production fleet. It is a good paper for learning how a motion model can be put *inside* scan matching instead of beside it.

## Before you read

- **Wheel odometry.** Counting wheel rotations gives the distance each wheel rolled; from the left and right distances you get forward motion and turning. It is smooth and available at high rate, but small errors (slip, wheel wear, bumps) add up, most of all in heading. A heading error of 1° turns into 1.7 m of sideways error after 100 m.
- **Point-to-point ICP and KISS-ICP.** ICP aligns a new scan to a map by repeating: match each scan point to its nearest map point, then move the scan to shrink the distances. KISS-ICP is a minimal LiDAR odometry built on this: it removes motion distortion from the scan (de-skewing), thins it with a voxel grid, aligns it to a local map kept in a voxel grid, and adds the aligned scan to that map. It normally estimates a free 6-DoF pose.
- **Unicycle model.** The simplest model of a wheeled robot: it can drive forward or backward along its heading and it can turn, and nothing else. It cannot slip sideways. Two numbers describe one step: the distance Δx and the turn Δθ. Differential-drive robots follow it, and many other platforms are close to it.
- **Nonholonomic constraint.** The technical name for "cannot move sideways". The robot can still reach any pose on the floor, but only through sequences of forward and turning motions, like a car parking.
- **Degeneracy and regularization.** In a featureless corridor the scan does not say how far the robot moved along the corridor; the optimization is flat in that direction, and noise decides the answer. A regularizer is an extra penalty term that pulls the answer toward a trusted default when the data has nothing to say.

![Figure 1 (upper half). The two test platforms. Left: a Clearpath Husky A200, a four-wheeled skid-steer robot with a Hesai XT32 LiDAR. Right: the Dexory warehouse robot with its extendable tower between the racks. (From the paper.)](fig2.jpg)

## The problem

The paper's starting observation is that ICP was invented to register static 3D shapes. It knows nothing about the machine that carries the sensor. For a wheeled robot this causes two kinds of harm: motion that is physically impossible, and no defence when the geometry is ambiguous.

| Approach | How it works | Where it fails |
|---|---|---|
| Wheel odometry alone | Integrate encoder readings | Smooth and kinematically valid, but drifts: 108.11 m absolute error on the largest warehouse run |
| LiDAR-only ICP (KISS-ICP) | Free 6-DoF scan-to-map alignment | Ignores kinematics; in repetitive, featureless aisles with a sparse sensor it breaks down (59.70% relative error on Warehouse Small) |
| ICP with wheel odometry as initial guess (WO + 3D or 2D KISS-ICP) | Same ICP, better starting point; the 2D variant restricts the pose to the plane | The optimizer is still free to slide and to jitter; trajectories bend and are not smooth |
| Fuse LiDAR odometry with wheel odometry afterwards (EKF, fixed-lag smoother) | Two estimators, then a third block that merges them | Works well, but it is a second stage: more CPU, memory and latency (the paper measures Fuse at about 10 Hz) |
| Planar assumption via ground segmentation (LeGO-LOAM and successors) | Extract the ground, estimate ground alignment and planar motion in turn | Models the planar *environment*; the estimated motion is still not tied to what the platform can do |

There is one more requirement behind the design. In the usual robot software convention (REP-105, which the paper cites), the pose in the odometry frame may drift, but it must evolve smoothly, without jumps, because controllers consume it. An ICP that occasionally shifts the pose a few centimetres sideways violates that expectation.

## Key idea

**Do not let ICP move the pose. Let it move the controls.** Standard ICP asks "which 6-DoF correction makes the scan fit best?". Kinematic-ICP asks "which extra bit of driving, a little more forward and a little more turning, makes the scan fit best?". Whatever the answer, the corrected pose is one the robot could have driven to.

Two more choices complete the method:

1. **Start from the wheels.** The wheel odometry gives the initial guess for every scan. ICP only has to find a small correction.
2. **Trust the wheels for distance, the LiDAR for heading.** The correction's forward part Δx is penalized, and the strength of the penalty is set automatically for every scan from how well the wheel-odometry guess already fits the map.

**An analogy.** You are cleaning up a recorded drive. One way is to grab the car icon on the map with the mouse and drag it wherever the picture looks better. You can then put the car sideways into a wall or float it above the road. The other way is to replay the drive and nudge the pedal and the steering wheel. Every result of the second method is a drive that could have happened. Kinematic-ICP edits the drive with the pedal and the wheel.

| | Standard ICP odometry | Kinematic-ICP |
|---|---|---|
| Unknowns per scan | 6 (3D translation and rotation) | 2 (Δx forward, Δθ turn) |
| Initial guess | Constant-velocity guess or none | Wheel odometry |
| Sideways or vertical correction | Allowed | Impossible by construction |
| In a featureless aisle | Slides along the aisle | Keeps the wheels' distance, fixes the heading |
| Combining with wheel odometry | A separate fusion stage (EKF, smoother) | Inside the ICP update itself |

## How it works

```flow
1. Prepare the scan | De-skew, voxel-downsample, and move the points into the robot's body frame with the LiDAR-to-base calibration.
2. Predict with the wheels | Initial guess = previous pose composed with the relative wheel odometry.
3. Match points and measure the cost | Each scan point is paired with its nearest neighbour in the local voxel-grid map; the cost is the mean squared distance.
4. Solve for a unicycle correction | Least squares in two unknowns (Δx, Δθ); the result is applied as a short arc in the body frame.
5. Regularize with an automatic weight | The penalty Δx² / β is added, where β is the cost at the wheel-odometry guess, computed for every scan.
6. Iterate and update the map | Repeat matching and solving until convergence, then add the downsampled registered scan to the map.
```

### Step 1: Prepare the scan

The incoming point cloud P is in the sensor frame. As in KISS-ICP it is de-skewed (points are moved to where they would be if the whole scan had been taken at one instant) and voxel-downsampled. Then it is transformed by the extrinsic calibration C, the fixed pose of the LiDAR relative to the robot body, into a point cloud S in the **body frame**.

This last step matters more here than in ordinary LiDAR odometry. A sensor-centric method can estimate the motion of the LiDAR and never care where the wheels are. Kinematic-ICP estimates the motion of the *robot base*, because that is the frame in which "forward" and "turn" mean something. The paper says explicitly that the LiDAR-to-base calibration is essential.

### Step 2: Predict with the wheels

```
T̂_t = T_(t−1) · O_t          (Eq. 1)
```

T_(t−1) is the previous pose estimate, O_t is the relative motion reported by the wheel odometry since then, and T̂_t is the initial guess for the new pose. Over one scan interval (0.1 s at 10 Hz) wheel odometry is very good, so the guess is already close.

### Step 3: Match points and measure the cost

For a scan point s (body frame) matched to a map point q, the residual at pose T is the remaining 3D offset, and the cost is the mean of its squared length over all matches:

```
r(T) = T·s − q                                     (Eq. 2)
χ(T̂_t) = (1 / |C|) · Σ over matches ‖ r(T̂_t) ‖²      (Eq. 3)
```

C is the set of nearest-neighbour matches and |C| their number. In words: put the scan at the guessed pose and measure the average squared distance between each point and its partner in the map. ICP looks for the small correction Δu that reduces this cost (Eq. 4), re-matches, and repeats.

### Step 4: Solve for a unicycle correction

This is where the paper departs from KISS-ICP. A correction Δu is applied as

```
T̂_t ⊞ Δu = T̂_t · Exp( f(Δu) )          (Eq. 5)
```

`f` is the **integrated kinematic model**: it converts N "integrated control inputs" into a 6-DoF motion, and Exp turns that motion vector into a rigid transform. Because the transform is multiplied on the right, the correction is expressed in the robot's own frame at the guessed pose: "from where the wheels think you are, drive this much more".

For the unicycle, Δu = (Δx, Δθ), a linear and an angular displacement, and

```
f(Δu) = ( Δx · sin(Δθ) / (Δθ + ε),
          Δx · (1 − cos(Δθ)) / (Δθ + ε),
          0, 0, 0,
          Δθ )                              (Eq. 6)
```

The first two entries are where you end up after driving an arc of length Δx while turning by Δθ: forward by Δx·sin(Δθ)/Δθ and sideways by Δx·(1 − cos(Δθ))/Δθ. The three zeros are z, roll and pitch: never corrected. The last entry is the yaw. ε is a tiny constant that avoids dividing by zero when Δθ = 0; in that limit the arc becomes a straight segment of length Δx.

A numeric check: Δx = 0.10 m and Δθ = 0.2 rad (11.5°) give 0.10 × 0.1987 / 0.2 = 0.0993 m forward and 0.10 × 0.0199 / 0.2 = 0.0100 m to the side. That is a gentle left arc. The sideways centimetre is not a free parameter; it is the consequence of turning while driving.

Two remarks from the paper are worth keeping.

- **The model describes the correction, not the robot.** The actual motion between two scans comes from the wheel odometry. `f` only shapes the fix on top of it. So the kinematic model in `f` may differ from the physical drive: the same unicycle correction is used on the differential-drive Dexory robot and on the skid-steer Husky. The authors add that it applies widely, to most wheeled robots, humanoids and even boats.
- **Other models fit the same slot.** The framework takes any `f` from N controls to a 6-DoF motion. Only the unicycle is implemented and tested in the paper.

**The Jacobian.** Least squares needs to know how each residual changes with Δu. By the chain rule it is a product of two parts:

```
J = J_icp · J_kinematic
J_icp = R̂_t · [ I   −[s]× ]          (3 × 6)
J_kinematic = ∂f/∂Δu at Δu = 0        (6 × 2)   (Eq. 7, 8)
```

J_icp is the ordinary ICP Jacobian: R̂_t is the rotation of the guessed pose, I the identity (translation moves the point one-to-one), and [s]× the skew-symmetric matrix of the point (rotation moves the point in proportion to its distance). J_kinematic for the unicycle is a 6 × 2 matrix whose first column is (1, 0, 0, 0, 0, 0) and second column (0, 0, 0, 0, 0, 1): Δx feeds only the forward direction and Δθ only the yaw.

Multiplying them out for one point s = (s_x, s_y, s_z), with the robot heading along the map x-axis for simplicity: the Δx column is (1, 0, 0) and the Δθ column is (−s_y, s_x, 0). For a point 10 m ahead and 2 m to the left, a turn of 0.01 rad moves it by (−0.02, 0.10, 0) m, while a forward correction of 0.05 m moves it by (0.05, 0, 0) m. Distant points react strongly to yaw; that is why LiDAR is so good at fixing heading.

The practical consequence: every match contributes three equations in **two** unknowns, and the system to solve at each iteration is 2 × 2 instead of 6 × 6.

### Step 5: Regularize with an automatic weight

The paper states an asymmetry about wheeled robots: encoders "often provide reliable translation estimates but tend to be less reliable for rotation", because of slip, wear and uneven floors. So the LiDAR correction should work mainly on rotation and leave the wheels' translation alone, above all in degenerate scenes such as "a straight featureless corridor or entering through a narrow passage into a previously unseen part of the environment".

The ideal cost adds a penalty on how far the estimate's translation departs from the wheel-odometry guess:

```
S(T̂_t) = χ(T̂_t) + (1/β_t) · ‖ Log_t( T_(t−1) · O_t · T̂_t⁻¹ ) ‖²          (Eq. 9)
```

The product inside is the deviation D_t between the wheel-odometry guess and the current estimate, and Log_t takes its translation part. This is highly non-linear, so the paper replaces it with a penalty on the forward part of the correction itself:

```
G(T̂_t ⊞ Δu) = χ(T̂_t ⊞ Δu) + (1/β_t) · Δx²          (Eq. 10)
```

In words: fit the scan, but pay for every bit of forward/backward correction. Δθ is not penalized at all. β_t sets the price: small β means an expensive Δx (trust the wheels), large β means a cheap Δx (trust the LiDAR).

Instead of hand-tuning β, the paper computes it for every scan:

```
β_t = χ( T_(t−1) · O_t )          (Eq. 11)
```

That is Eq. 3 evaluated at the wheel-odometry guess, before any correction. It measures how consistent the wheel odometry is with the LiDAR data.

- Wheels and LiDAR agree (the scan placed at the guess already fits the map): β is small, 1/β is large, Δx is held near zero.
- They disagree (wheel slip, a bump): β is large, the penalty fades, LiDAR may correct the translation.

With numbers: an RMS point distance of 5 cm at the guess gives β = 0.05² = 0.0025 and a penalty weight of 400. An RMS distance of 30 cm gives β = 0.09 and a weight of about 11, some 36 times weaker.

Two readings of ours, not statements of the paper. First, the penalty in Eq. 10 acts on each iteration's step, so it behaves like a damper on forward motion, not like a hard tie to the wheel value; if the scan insists over several iterations, the estimate can still move. Second, β does not *detect* a corridor. It works there for a simpler reason: when the data cannot say anything about Δx, any penalty at all is enough to keep Δx at zero, and a small β supplies a large one.

### Step 6: Iterate and update the map

Matching and solving repeat until convergence, which gives the new pose T_t. The map is then updated with a downsampled version of the registered scan. The paper reports that the whole system runs at 100 Hz on a single CPU core with a 10 Hz sensor, and notes that it uses less CPU and memory than computing a LiDAR odometry and fusing it afterwards.

## Worked example

**Part 1. One scan in an aisle.** Toy numbers for illustration, not from the paper. The robot drives straight between two racks. Between two scans the wheel odometry reports 0.100 m forward and no turn. In truth the robot also yawed by 0.004 rad at a floor joint.

| Step | What happens | Numbers |
|---|---|---|
| Predict | Guess = last pose moved 0.100 m straight ahead | Heading is off by 0.004 rad |
| Measure β | Scan placed at the guess; RMS distance to the map is 8 cm | β = 0.0064, penalty weight 1/β ≈ 156 |
| Match | A rack upright 15 m ahead appears shifted sideways | 15 × 0.004 = 0.06 m |
| Solve for Δθ | No penalty on Δθ, and distant points give it a long lever | Δθ ≈ 0.004 rad |
| Solve for Δx, no regularizer | Along the aisle the cost is nearly flat (curvature 0.002) and its slope is noise (0.0004) | Δx = 0.0004 / 0.002 = 0.20 m, a spurious jump twice the true motion |
| Solve for Δx, with regularizer | The penalty adds 156 to the curvature | Δx = 0.0004 / 156.002 ≈ 0.000003 m |
| Apply | Guess · arc(Δx ≈ 0, Δθ = 0.004) | Distance from the wheels, heading from the LiDAR, no sideways or vertical change |

**Part 2. A real run: Warehouse Small.** A site of 70 m × 50 m, 22 minutes, about 13,000 scans, 464 m of driving between racks, with forklifts and operators moving around. The robot is known to have driven along straight racks, so straight, parallel passes are what a correct trajectory looks like.

![Figure 3 (panel "Wheel Odometry"). The grey bars are the racks, the red line is the estimated trajectory. Wheel odometry is smooth, but the heading drift tilts every pass, so the path cuts diagonally through the racks. (From the paper.)](fig3.jpg)

![Figure 3 (panel "WO + 3D KISS-ICP"). KISS-ICP with wheel odometry as the initial guess, estimating a full 6-DoF pose. The passes are straighter, but the estimate slides along the aisles: three passes shoot out past the right wall of the building, and the line is jittery. (From the paper.)](fig4.jpg)

![Figure 3 (panel "WO + 2D KISS-ICP"). The same, restricted to planar motion. The racks become recognisable, but the passes still bend and some run slightly past the right wall. (From the paper.)](fig5.jpg)

![Figure 3 (panel "Kinematic-ICP"). The passes are straight, parallel to the racks, and stop inside the building. The line is smooth, as the motion of a heavy robot must be. (From the paper.)](fig6.jpg)

The numbers for the same run, from the paper's Tables II and III:

| Method | RPE % | ATE m |
|---|---|---|
| Wheel odometry | 2.35 | 1.74 |
| KISS-ICP (LiDAR only) | 59.70 | 7.36 |
| WO + 3D KISS-ICP | 5.32 | 5.40 |
| WO + 2D KISS-ICP | 2.02 | 1.01 |
| EKF fusion | 0.87 | 0.86 |
| Fuse (fixed-lag smoother) | 0.61 | 0.40 |
| Kinematic-ICP without regularization | 3.77 | 1.59 |
| **Kinematic-ICP** | **0.53** | **0.26** |

Reading the table as a story: LiDAR alone is much worse than the wheels here. The paper says the public KISS-ICP implementation fails on this sequence because the sensor is so sparse. Giving ICP the wheel guess helps, restricting it to the plane helps more, and a separate fusion stage helps again. The unicycle constraint *without* the regularizer (3.77%, 1.59 m) is no better than the wheels alone on relative error. The two ideas need each other: the constraint removes impossible motions, the regularizer removes the sliding along the aisle.

## Results

**Setup.** Two platforms. (1) The Dexory robot: differential drive with caster wheels front and back, an extendable 12 m tower, and a RoboSense Bpearl, a hemispherical 32-beam LiDAR (90° × 360°) at 10 Hz. It was recorded in three warehouses in normal operation, so the data contains forklifts and people. No motion capture is possible at that scale, so the reference trajectory comes from the Cartographer SLAM system. (2) A Clearpath Husky A200, four wheels with skid steering, with a Hesai XT32 at 10 Hz, driven on flat campus pavement (Campus 0, 1, 2) and in a park in front of Poppelsdorf Palace in Bonn (Palace), on grass and kerbs, which deliberately violates the flat-floor assumption. Its reference is a Leica Nova MS60 total station tracking a prism on the robot, with 0.0003° angular and 3 mm or better range accuracy.

| Warehouse run | Scans | Duration | Area | Path length |
|---|---|---|---|---|
| Small | 13K | 22 min | 70 m × 50 m | 464 m |
| Mid | 50K | 80 min | 210 m × 110 m | 4,120 m |
| Large | 110K | 180 min | 450 m × 210 m | 9,500 m |

![Figure 2. The reference system for the outdoor runs: a Leica MS60 total station (on the yellow tripod) tracks a prism mounted on the Husky next to the Hesai LiDAR. (From the paper.)](fig7.jpg)

**Metrics.** RPE is the KITTI average relative translation error in percent, here computed over short segments of 1, 2, 5, 10, 20, 50 and 100 m, because the usual KITTI segment lengths are too long for a small robot. It measures local drift. ATE is the root-mean-square absolute translation error in metres after aligning the trajectories. It measures global drift.

**Baselines.** KISS-ICP as published; WO + 3D KISS-ICP and WO + 2D KISS-ICP (wheel odometry as initial guess, free 6-DoF or planar); and two fusion pipelines common in industry, each fed with the best KISS-ICP variant (WO + 2D) and the wheel odometry: an extended Kalman filter (the robot_localization package) and Fuse, a fixed-lag smoother over a pose graph with kinematic constraints.

**RPE in % (the paper's Table II)**

| Method | Campus 0 / 1 / 2 | Palace | Warehouse Small / Mid / Large |
|---|---|---|---|
| Wheel odometry | 4.93 / 4.71 / 2.63 | 2.98 | 2.35 / 0.89 / 4.86 |
| KISS-ICP | 4.90 / 5.37 / 8.82 | 3.75 | 59.70 / 18.99 / 164.78 |
| WO + 3D KISS-ICP | 4.64 / 3.82 / 5.97 | 4.14 | 5.32 / 5.85 / 1.48 |
| WO + 2D KISS-ICP | 4.43 / 3.94 / 6.77 | 4.63 | 2.02 / 1.01 / 1.13 |
| EKF | 6.28 / 5.84 / 6.13 | 4.98 | 0.87 / 0.90 / 0.85 |
| Fuse | 4.16 / 6.69 / 3.92 | 3.23 | 0.61 / 0.69 / 1.36 |
| **Kinematic-ICP** | **2.97 / 2.93 / 2.13** | **2.38** | **0.53 / 0.46 / 0.39** |

**ATE in m (the paper's Table II)**

| Method | Campus 0 / 1 / 2 | Palace | Warehouse Small / Mid / Large |
|---|---|---|---|
| Wheel odometry | 3.25 / 6.52 / 1.87 | 4.66 | 1.74 / 16.62 / 108.11 |
| KISS-ICP | 0.31 / 0.50 / 0.29 | 0.69 | 7.36 / 54.70 / 23.50 |
| WO + 3D KISS-ICP | 0.34 / 0.32 / 0.31 | 0.29 | 5.40 / 28.71 / 17.52 |
| WO + 2D KISS-ICP | 0.32 / 0.26 / 0.25 | 0.29 | 1.01 / 6.48 / 4.11 |
| EKF | 0.47 / 1.61 / 0.38 | 0.78 | 0.86 / 9.53 / 13.85 |
| Fuse | 0.30 / 0.85 / 0.30 | 0.69 | 0.40 / 9.18 / 4.99 |
| **Kinematic-ICP** | 0.28 / 0.42 / 0.22 | 1.56 | 0.26 / 4.44 / 4.42 |

**Ablation of the regularizer (the paper's Table III)**

| Regularization | Palace: RPE % / ATE m | Warehouse Small: RPE % / ATE m |
|---|---|---|
| Fixed β = 0.01 | 2.39 / 1.70 | 0.39 / 0.20 |
| Fixed β = 0.1 | 1.79 / 1.41 | 1.81 / 0.59 |
| Fixed β = 1.0 | 2.56 / 0.44 | 3.00 / 0.62 |
| Fixed β = 10.0 | 3.71 / 0.33 | 3.03 / 1.75 |
| Fixed β = 100.0 | 3.99 / 0.31 | 4.36 / 1.30 |
| No regularization | 3.72 / 0.34 | 3.77 / 1.59 |
| **Adaptive β (Kinematic-ICP)** | 2.38 / 1.56 | 0.53 / 0.26 |

How to read these numbers:

- **Local accuracy is the clear win.** Kinematic-ICP has the lowest RPE on all seven sequences. In the warehouses it is 0.39–0.53%, and the gap grows with the size of the site: on Warehouse Large 0.39% against 0.85% for the EKF and 1.13% for WO + 2D KISS-ICP.
- **Global accuracy is good but not uniformly best.** ATE is the lowest on four of seven sequences (Campus 0, Campus 2, Warehouse Small, Warehouse Mid). On Campus 1 it is third (0.42 m; WO + 2D KISS-ICP has 0.26 m), on Warehouse Large second (4.42 m against 4.11 m), and on Palace second to last (1.56 m; the KISS-ICP variants have 0.29 m).
- **The text claims a little more than the table shows.** It says the method is better than KISS-ICP "on all sequences" and "consistently outperforms" EKF and Fuse in both metrics. The Palace ATE (1.56 m, against 0.69 m for KISS-ICP and Fuse and 0.78 m for the EKF) is an exception to both statements, and the paper itself discusses Palace as the weak case a paragraph later.
- **LiDAR-only odometry collapses indoors.** KISS-ICP is fine outdoors (ATE 0.29–0.69 m) and unusable in the warehouses (RPE 19–165%). The paper attributes this to the ambiguity of LiDAR-only measurements in featureless, repetitive corridors.
- **Wheel odometry is locally excellent and globally hopeless.** On Warehouse Mid its RPE (0.89%) beats every KISS-ICP variant, while its ATE is 16.62 m. This is exactly the asymmetry the method exploits.
- **Regularization matters most where the scene is ambiguous.** On Warehouse Small, removing it takes RPE from 0.53% to 3.77% and ATE from 0.26 m to 1.59 m, which the paper calls nearly an order of magnitude.
- **Adaptive β is competitive, not optimal.** A fixed β = 0.01 is better on Warehouse Small (0.39%, 0.20 m), and β = 0.1 has a better RPE on Palace (1.79%). The value of the adaptive rule is that nothing has to be tuned per site. The adaptive results sit close to the β = 0.01 row in both columns, which suggests that the computed β is usually small (our inference).
- **What Palace really shows.** In the ablation, Palace ATE is 0.31–0.34 m with weak or no regularization and 1.41–1.70 m with strong or adaptive regularization, while RPE moves the other way. So on grass, most of the global error comes from trusting the wheels' translation, not from the unicycle constraint as such (our reading of Table III; the paper names wheel slippage, rolling and pitching together).
- **Speed.** 100 Hz on one core, against about 10 Hz for Fuse.

## Limitations

- **Flat floors only, by design.** The estimate is purely planar: z, roll and pitch are never corrected. The authors show the cost on Palace and say the model cannot account for slippage, rolling or pitching. A ramp between two floors is outside the model.
- **Wheel slip along a corridor is invisible.** β rises only when the scan disagrees with the wheel guess. If the wheels slip while the robot is in a featureless aisle, the scan still fits the walls, β stays small, and the wrong distance is kept. This is our observation; the paper has no experiment on it.
- **The warehouse reference is another SLAM system.** Cartographer is a sensible choice at that scale, but the errors are measured against an estimate, not against ground truth.
- **Baselines stay within one family.** Every LiDAR baseline is KISS-ICP or built on it. There is no comparison with a LiDAR-inertial odometry or with the tightly coupled LiDAR-IMU-wheel methods cited in the related work.
- **One scalar decides the trust.** χ at the wheel guess also grows with moving objects, sparse returns or a coarse map, none of which mean that the wheels are wrong. The paper does not analyse how β behaves over time.
- **The adaptive rule approximates the intended cost.** Eq. 10 penalizes each step, not the total deviation from the wheel odometry of Eq. 9.
- **Only the unicycle is tested.** The framework admits other models, but no Ackermann or skid-steer `f` is evaluated. The lengths of the campus runs, the hardware behind the 100 Hz figure, and the voxel and convergence settings are not given in the paper (the code is public).
- **Odometry only.** There is no loop closure. After 4–9.5 km, ATE is still about 4.4 m.

## Questions you might have

**Q. WO + 2D KISS-ICP already uses the wheel guess and stays in the plane. What does the unicycle add?**
A planar pose has three degrees of freedom: x, y and yaw. That still lets the optimizer push the robot sideways, which a wheeled base cannot do, and gives it one more direction in which to follow noise. Kinematic-ICP has two unknowns, and both are things the robot can do. On Warehouse Small this, together with the regularizer, takes the error from 2.02% and 1.01 m to 0.53% and 0.26 m.

**Q. A skid-steer Husky does slide sideways when it turns. Is the unicycle not simply wrong for it?**
The model is applied to the *correction*, not to the motion. The Husky's real motion, sideways slip included as far as the encoders see it, enters through the wheel-odometry guess. What the unicycle restricts is how ICP may fix that guess. A lateral error cannot be removed in one step, but it can be removed over several scans by small turn-and-drive corrections, the way a car corrects its lateral offset in a lane (our reading). The campus results on the Husky support that this is good enough on pavement.

**Q. Why is only the translation regularized?**
Because the two sensors have opposite strengths. Encoders measure rolled distance well and heading poorly. LiDAR measures heading very well, since a small yaw moves distant points a lot, but it cannot measure distance along a featureless aisle. Penalizing Δx and leaving Δθ free gives each quantity to the sensor that is good at it.

**Q. Where does the speed come from?**
From three things the paper names or implies: a good initial guess, so few iterations are needed; a 2 × 2 system instead of a 6 × 6 one; and no second estimator, since wheel odometry and LiDAR are combined in the same update instead of in an EKF or smoother afterwards. The paper gives the totals (100 Hz against about 10 Hz for Fuse) but no breakdown.

**Q. Why not use an IMU for the heading instead?**
The paper does not use one and does not compare against LiDAR-inertial systems. A gyroscope would help heading between scans, but it does nothing for the unobservable distance along an aisle, and it adds a sensor, a calibration and bias states. The design goal here is visibly the opposite: the fewest parts that work on a fleet. Whether a gyro on top would help is an open question.

**Q. What do I need to run it?**
A 3D LiDAR, a wheel odometry that delivers relative motion between scans, and the calibration between LiDAR and robot base. The code is at github.com/PRBonn/kinematic-icp, and the paper's reproducibility certificate names the tag v0.0.1 for the published results. The floor has to be close to flat.

## Practical lens

**Where it fits a parking stack.** A car in a parking garage is this paper's robot with a different steering mechanism: flat floor, long aisles, wheel encoders, no sideways motion. The method would sit at the odometry layer, below map-based localization, and its output is smooth by construction, which is what a path-tracking controller wants. There is also a pleasing symmetry with nonholonomic parking planners. Planners such as TargetTree-RRT\* (T-ASE 2022) only generate paths a car can drive; Kinematic-ICP only generates pose corrections a wheeled robot can drive. It is the same nonholonomic constraint, used on the estimation side.

**What would break on a real car.**

- **Ramps.** A multi-storey garage has ramps, and the estimate has no z or pitch. Each floor would need its own planar segment, with something else handling the transition.
- **Low-speed slip and tyre scrub.** Parking manoeuvres are full of tight turns at full lock, where the "distance from the wheels" assumption is weakest. That is the Palace effect in a milder form.
- **Dynamic and changing scenes.** Cars pulling out and pedestrians raise χ at the wheel guess, which lowers the trust in the wheels exactly when the LiDAR is disturbed.
- **Ackermann geometry.** The unicycle correction is probably acceptable (it is a correction model), but nobody has tested it on a car, and the car's base frame convention (rear axle) would have to match the calibration.

**What you could try in a week.** Run the open-source code on existing garage logs, with wheel odometry from the vehicle bus, against the current LiDAR odometry. Look first at long aisles and at ramp entries. Then repeat the paper's Table III on car data: fixed β values against the adaptive one, to see whether the adaptive rule holds on a car. Logging β over time next to the manoeuvre type would show at once when the wheels are being trusted wrongly.

**Paper opportunity.** Two gaps are visible. (1) A car-specific `f`: a bicycle-model correction, possibly with a slip term for full-lock manoeuvres, evaluated on parking data, which this paper does not attempt. (2) A regularizer that knows *directions*. β is one scalar derived from the overall residual; it cannot tell "the wheels slipped" from "the aisle is featureless". Replacing it with a per-direction observability measure computed from the scan, as SuperLoc (also in this archive) does, would regularize Δx only as much as the LiDAR cannot see it. "Kinematically constrained, observability-weighted LiDAR-wheel odometry for parking" is a concrete robust-SLAM topic that builds on vehicle modelling.

## Key terms

- **Kinematic model**: the rule that says which motions a platform can make from given control inputs.
- **Unicycle model**: a model with two controls, forward displacement and turning; no sideways motion.
- **Integrated kinematic model (f)**: the function that turns integrated controls (Δx, Δθ) into a 6-DoF motion, here a planar arc.
- **Correction vector (Δu)**: what ICP solves for at each iteration; here two numbers instead of six.
- **Body frame**: the coordinate frame fixed to the robot base, in which "forward" and "turn" are defined.
- **Regularization**: a penalty that keeps an under-determined quantity near a trusted value; here Δx² / β.
- **β**: the mean squared point-to-point residual at the wheel-odometry guess; small when wheels and LiDAR agree.
- **RPE / ATE**: relative error over short segments in percent (local drift) / RMS absolute position error in metres after alignment (global drift).
