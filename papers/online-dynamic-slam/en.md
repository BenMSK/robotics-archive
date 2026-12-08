> **TL;DR** The DynoSAM authors make Dynamic SLAM run online. A new "Hybrid" factor graph keeps the accurate world-frame object motion but stores each object point only once, in a fixed object frame, so the incremental solver iSAM2 can update it cheaply. Splitting the graph into one static smoother and one smoother per object ("Parallel-Hybrid") finishes all 24 test sequences at 1–5 Hz, about 5× faster than the incremental baseline, for a small loss of accuracy.

| At a glance | |
|---|---|
| **Task** | Solve Dynamic SLAM incrementally, frame by frame: camera pose, static map and the motion of every moving object |
| **Input → output** | Static and per-object 3D point tracks from DynoSAM's front-end (RGB-D, instance masks, optical flow) → camera pose, object motion since first sighting, object pose and velocity, a growing point map per object |
| **Core idea** | Hybrid: world-frame motion, but each object point stored once in a fixed "embedded" object frame, so points become leaves of the graph. Parallel-Hybrid: one iSAM2 for the static scene and one per object, linked only by camera-pose priors |
| **Tested on** | 24 sequences: KITTI tracking (9), Outdoor Cluster (4), OMD S4U (1) for accuracy; VIODE (6) and TartanAir Shibuya (4) added for timing. Intel Core i9-9900, 32 GB RAM |
| **Headline result** | Parallel-Hybrid finishes all 24 sequences at 75–1,332 ms per update; the incremental baseline finishes 4 of 24. Rotation motion error is worse than the batch baseline on 12 of 14 sequences |
| **Code** | Built inside the open-source DynoSAM framework (GTSAM 4.2.0). The paper gives no separate link or release statement for the new back-ends |

## Why this paper

A car creeps through a parking garage. Another car backs out ahead. To react, the planner needs that car's pose and velocity now, not after the drive. DynoSAM (also in this list) estimates exactly this inside the SLAM factor graph, and does it accurately, but its back-end is a batch optimization that takes 80–700 s per sequence according to the DynoSAM paper.

This paper is the "make it online" sequel by the same group. It is also a lesson in factor-graph engineering that carries over to any SLAM back-end: the same physics, written as a different graph, decides whether an incremental solver runs smoothly or runs out of memory.

The authors state it is, to their knowledge, the first work to apply incremental optimization to Dynamic SLAM.

## Before you read

- **World-centric object motion (from DynoSAM).** A rigid object's movement between two times A and B is written as one SE(3) transform ᵂH(A→B) in the world frame. Applying it to any point of the object at time A gives that point at time B, and applying it to the object's pose gives the pose at B. No object "center" is needed. Earlier work only used consecutive frames (k−1→k). This paper uses it between any two times.
- **Variable elimination and fill-in.** A factor graph is solved by eliminating variables one at a time. When a variable is eliminated, all its neighbors become connected to each other. A variable with two neighbors adds one link. A variable with ten neighbors adds up to 45. In a sparse graph this stays cheap. In a densely connected graph the new connections pile up ("fill-in") and the work explodes.
- **Bayes tree and cliques.** The result of elimination can be stored as a tree. Each node is a **clique**, a group of variables that depend on each other and must be solved together. Small cliques mean a sparse, cheap problem. One huge clique means a dense matrix: the cost of solving a clique grows roughly with the cube of its size.
- **iSAM2.** An incremental solver built on the Bayes tree. When a new measurement arrives, it recomputes only the cliques that the measurement touches and leaves the rest alone. It keeps recently changed variables near the root, so the work stays at the top of the tree. This is why static SLAM runs in real time. It only pays off when cliques are small.
- **Relinearization.** The problem is nonlinear, so iSAM2 sometimes recomputes the linear approximation around a variable's new value, which also lets it reorder variables. The setting `relinearizeSkip` (λrs here) says how many steps to wait between checks: 1 means every step (better ordering, more time), 10 means every tenth.

## The problem

The two existing ways to write Dynamic SLAM each have one good property.

| Formulation | Object points | Strength | Weakness |
|---|---|---|---|
| Object-centric (DynaSLAM II) | One constant variable per point, in the object's body frame | Few variables | Rigid-body kinematics are only implicit, and reported motion accuracy is limited |
| World-centric (DynoSAM) | A new world-frame variable per point at every frame | Explicit rigid-body motion, accurate | A dense graph with very many variables |

With the world-centric graph, incremental solving goes wrong for three reasons that add up.

- Every point on a moving object is a new variable at every frame, and consecutive copies are chained together through motion factors.
- Each object motion connects to all of that object's points at two frames.
- All objects connect to the same camera poses.

When iSAM2 eliminates variables, these connections fill in. Cliques grow until they hold variables from all objects at once.

![Figure 2. A Bayes tree from the world-centric formulation for a toy scene with 3 objects seen over 4 frames. The cliques outlined in red, enlarged on the right, each contain variables from all three objects: motions H, camera pose X and many points m. Every update has to re-solve these big groups. (From the paper.)](fig4.jpg)

In Figure 2, read the labels inside the red cliques: they mix H variables with different object indices, the camera pose and many points. A new measurement of any one object forces the solver to redo a group that contains all of them.

On real sequences the incremental baseline does not just get slow. Variable elimination eventually exceeds system memory and the program fails. The paper notes that multi-robot SLAM has a similar problem.

## Key idea

Take the good half of each formulation.

- **From world-centric methods**: the object motion is a world-frame rigid transform, which enforces rigid-body kinematics exactly.
- **From object-centric methods**: each object point is a **single constant variable** in an object frame.

The piece that joins them is a fixed **embedded frame** L_e, created the first time the object is seen (time e). The state for each later frame k is not the frame-to-frame motion but the motion ᵂH(e→k), which carries the embedded frame, and every point attached to it, from time e to time k. A point's world position at time k is

```
ᵂm(k) = ᵂH(e→k) · L_e · m
```

In words: take the point's fixed coordinate m in the embedded frame, place it in the world where the object was first seen (L_e), then move it with the object's accumulated motion.

![Figure 3. The Hybrid representation, with one object seen at three frames. The embedded frame {L_e} is defined at the first sighting (top left). Each point m is stored once in that frame. The motions ᵂH(e→k−1) and ᵂH(e→k) carry the frame and all its points to the later positions, and each camera X measures the points it sees (z₃D). (From the paper.)](fig1.jpg)

In Figure 3, both motion arrows start from the same place, the embedded frame at the first sighting. That is the change from DynoSAM, where each arrow would start where the previous one ended.

**An analogy.** Think of a tour bus in city traffic. The world-centric way writes down every passenger's street address again at every traffic light. The Hybrid way draws the seating chart once and then only tracks where the bus is. Any passenger's street address can still be computed at any moment: bus position plus seat. And when a new passenger boards, you add one seat to the chart, not a new address at every light.

| | DynoSAM (world-centric) | This paper (Hybrid) |
|---|---|---|
| Point variable | New at every frame | One per point, for good |
| Motion variable | Frame to frame, H(k−1→k) | From first sighting, H(e→k) |
| Object pose | Chain all motions from a first pose | One product: H(e→k) · L_e |
| Object map | Separate cloud per frame | Grows in one frame as new parts appear |
| Smoothing prior | In the world frame | In the object's body frame |
| Solver | Batch, Levenberg–Marquardt | Incremental, iSAM2 |

The second idea, **Parallel-Hybrid**, cuts the remaining link. Even in the Hybrid graph all objects share the camera poses. So the graph is split into one static problem and one small problem per object, each with its own iSAM2.

## How it works

```flow
1. Front-end | DynoSAM's front-end turns RGB-D, instance masks and optical flow into static and per-object 3D point tracks.
2. Create the embedded frame | At an object's first sighting, L_e is placed at the centroid of its first points with identity rotation.
3. Build hybrid factors | One motion factor per measured object point, one body-frame smoothing factor per three consecutive motions.
4. Split the graph | Cut along the motion factors: one static graph and one graph per object, each with its own iSAM2.
5. Update the smoothers | Static first. Its camera pose and covariance become a prior inside every object smoother.
6. Read out | Pose = H(e→k) · L_e. Velocity from consecutive poses. Object map = all points moved to time k.
```

The paper evaluates three variants. **Hybrid** uses steps 1–3 and solves the whole graph in batch. **iHybrid** uses steps 1–3 and solves the whole graph with one iSAM2. **Parallel-Hybrid** adds steps 4–5.

Notation, all in the world frame unless said otherwise: `X(k)` is the camera pose at frame k, `L(k)` an object's pose, `H(A→B)` an object's motion from time A to time B, `m` a point stored in the embedded frame, and `z` a 3D point measurement in the camera frame.

### Step 1: Front-end

**In:** RGB-D frames. **Out:** at every frame k, a set of static 3D point measurements and, for each tracked object j, a set of 3D point measurements with track ids.

Nothing is new here. The paper reuses DynoSAM's front-end: instance masks and dense optical flow give per-object point tracks, depth turns pixels into 3D points, and PnP with RANSAC gives initial camera poses and object motions. This paper is about the back-end only, and its timing numbers cover the back-end only.

### Step 2: Create the embedded frame

**In:** the first measurements of a new object at time e. **Out:** a fixed pose L_e in the world.

L_e is placed at the centroid of the object's first point measurements, with identity rotation. It never changes afterwards and it is **not** a variable.

Why is an arbitrary choice acceptable? Because the motion is a world-frame motion. It moves the whole rigid body, so it moves any frame attached to that body correctly, wherever the frame sits. The whole object trajectory does depend on L_e in the sense that every pose is anchored to it:

```
L(k) = H(e→k) · L_e
```

In words: the object's pose at time k is the embedded frame carried along by the motion since first sighting. A different L_e (the true center of the car, say) would shift every pose by the same rigid offset and leave the estimation unchanged. The paper notes that a learned prior or a known model could be used to set L_e instead.

### Step 3: Build hybrid factors

**In:** new measurements at frame k. **Out:** new factors and, where needed, new variables.

The variables are the camera poses X(k), the static points, one motion H(e→k) per object per frame, and one point m per tracked object point.

**(1) The hybrid motion factor.** For each measured 3D point z on an object:

```
r = z − X(k)⁻¹ · H(e→k) · L_e · m
```

Read the product right to left: the stored point m, placed in the world at first sighting (L_e), moved to where the object is now (H), then seen from the current camera (X(k)⁻¹). The residual compares that prediction with the depth camera's measurement. The factor links three variables: the camera pose X(k), the object's motion at k, and the point. L_e is a fixed constant.

Compare with DynoSAM, where the same measurement needed two factors (a point measurement factor and a motion factor) and a fresh point variable for frame k.

**(2) Initialising a new point.** A point first seen at a later frame k has to be written in the embedded frame, which lives at time e:

```
m = L_e⁻¹ · H(k→e) · X(k) · z
```

Right to left: put the measurement in the world (X(k) · z), move it back from time k to time e with the object, then express it in the embedded frame. The paper writes the backward motion H(k→e) with a longer formula and remarks that it is not the same as inverting H(e→k). Our algebra: substituting L(k) = H(e→k) · L_e into the paper's formula gives L_e · L(k)⁻¹, which is the matrix inverse of H(e→k). So for a reimplementation the plain inverse works.

**(3) The smoothing factor.** Consecutive motions of an object should describe a constant motion. First get the body-frame motion between two frames from the poses:

```
B(k−1→k) = L(k−1)⁻¹ · L(k),      with L(k) = H(e→k) · L_e
```

B is the motion as seen from the object itself; roughly, its velocity times the frame interval. The factor asks two consecutive body-frame motions to be equal:

```
r_smooth = log( B(k−2→k−1)⁻¹ · B(k−1→k) )
```

The log turns the SE(3) "difference" into six numbers that are zero when the two motions match. Because B needs two poses, the factor joins three motion variables: H(e→k−2), H(e→k−1) and H(e→k). With evenly spaced frames this is a constant-velocity prior.

A two-line example with toy numbers: a car moves 0.5 m forward in one frame and 0.3 m in the next. The residual is 0.2 m of translation, and it is the same 0.2 m whether the car is 5 m or 500 m from the world origin.

That last point is the reason for the body frame. DynoSAM computed this residual in the world frame, where it "scales with the object's distance from the origin" and so over-weights far objects. The authors add that class-specific motion models are more naturally written in the body frame.

![Figure 4. The full Hybrid factor graph for three frames and two objects (dashed boxes). Each object has one point (orange) and three motions (green). Pink factors are hybrid motion factors, each joining a point, a motion and a camera pose (grey). Blue factors smooth three consecutive motions. Note that each orange point hangs off the graph as a leaf, and that the two objects meet only through the camera poses. (From the paper.)](fig5.jpg)

**Why the solver likes it.** In Figure 4, look at the orange points. Each one is a leaf: it touches motions and cameras but no other point and no copy of itself. Eliminating a leaf only links the motion and the camera it was attached to, and those are few. In the world-centric graph the per-frame copies of a point form long chains through the motion factors, and chains are what build big cliques.

**What is still coupled.** Follow the pink factors in Figure 4 down to the grey camera poses: both objects attach to the same three cameras. The camera poses are the only separators between the static and the dynamic part, and through them cliques with variables from all recently seen objects still form. The computation still scales with the number of object variables. iHybrid stops here.

### Step 4: Split the graph

The Hybrid graph is "cut" along the motion factors.

![Figure 5. Parallel-Hybrid. (a) The static factor graph (SFG). (b) One dynamic object factor graph (DOFG) per object. Each contains copies of the camera poses (grey), held in place by prior factors φ₀ (black squares). (c) The architecture: the static smoother's pose and covariance are passed to the object smoothers. (From the paper.)](fig2.jpg)

- **One static factor graph (SFG)**, panel (a) of Figure 5: camera poses, static points and odometry, as in ordinary visual SLAM.
- **N dynamic object factor graphs (DOFGs)**, panel (b): one per object, holding that object's motions, its points and its smoothing factors.

Each graph has its own iSAM2 instance and its own Bayes tree. The DOFGs share nothing with each other or with the static points, so they can be solved independently and in parallel.

An object still has to be tied to the world somehow, because its measurements are taken from the camera. So each DOFG keeps **copies of the camera poses as variables**. In Figure 5(b) they are the grey circles with black squares on top.

### Step 5: Update the smoothers

For each new frame:

1. **Static first.** The SFG is updated with the static measurements. It returns the best camera pose X*(k) and its **marginal covariance** Σ*(k). The marginal covariance is a 6×6 matrix that says how uncertain that one pose is after everything else has been taken into account.
2. **Then every object.** Each DOFG gets the new hybrid motion factors and smoothing factor for its object, plus a **prior factor** on its copy of X(k) with mean X*(k) and covariance Σ*(k). In words: "the camera is here, give or take this much".
3. **Keep the copies in sync.** Later static updates can move an old camera pose. Because the trees are separate, that change does not reach the DOFGs by itself. When a camera pose is relinearized significantly in the SFG (detected with iSAM2's own "fluid relinearization" test), the mean and covariance of the matching priors in the DOFGs are updated by hand. The authors say this detection "could be refined".

Why keep the camera pose as a variable at all, instead of plugging in a fixed number? Because a variable with a prior can be updated. When the prior changes, the change propagates through the object's Bayes tree to its points and motions in the normal incremental way.

The price is stated by the authors: information flows only from static to dynamic. A well-tracked object cannot help the camera pose.

### Step 6: Read out

Nothing has to be chained or re-estimated to get the outputs.

| Output | Formula | Meaning |
|---|---|---|
| Object pose at k | L(k) = H(e→k) · L_e | One product, no recursion |
| Body-frame motion | B(k−1→k) = L(k−1)⁻¹ · L(k) | Gives linear and angular velocity |
| Object map at k | H(e→k) · L_e · m for every stored m | All points ever seen on the object, placed where the object is now |

The third row is a real gain over DynoSAM. There, each frame had its own cloud of points. Here the object has one map that grows as new sides come into view, and it can be moved to any time step.

**Settings.** Everything runs inside the DynoSAM framework with GTSAM 4.2.0, on an Intel Core i9-9900 CPU with 32 GB of RAM and 2 GB of swap. iSAM2 is run with `relinearizeSkip` λrs = 10 and λrs = 1. No system uses loop closure. Factor covariances are not listed.

## Worked example

**Part 1. One point on one car.** Toy numbers for illustration, not from the paper. Work in 2D. A car is first seen at frame e. Its embedded frame L_e is placed at (10, 5) m with no rotation. A door handle is stored as m = (1, 0.5) in that frame. By frame k the car has driven 3 m straight along the aisle, so ᵂH(e→k) is a pure translation of (3, 0).

| Quantity | Computation | Result |
|---|---|---|
| Door handle in the world at k | H · L_e · m = (10 + 1 + 3, 5 + 0.5) | (14, 5.5) |
| Car pose at k | H · L_e | (13, 5), no rotation |
| Body-frame motion per frame | from consecutive poses | gives speed and turn rate |

The camera at frame k measures the handle. The hybrid motion factor compares that measurement with (14, 5.5) seen from the camera.

Now a mirror is seen for the first time at frame k, measured at world position (14.2, 4.1). To store it, undo the motion and then the embedded frame: (14.2 − 3 − 10, 4.1 − 5) = (1.2, −0.9). From now on the mirror is one more constant in the car's map.

Now count variables. Suppose 100 points are tracked on the car for 50 frames.

| | World-centric | Hybrid |
|---|---|---|
| Point variables | 100 × 50 = 5,000 | 100 |
| Motion variables | 49 | about 50 |

The measurements are the same in both cases. Only the bookkeeping changed, and it is the bookkeeping that the solver has to eliminate.

**Part 2. What happens on KITTI 20.** This is a real sequence from the paper, long and with many cars. The numbers marked "about" are read from Figures 6 and 8.

| Method | What happens |
|---|---|
| iBaseline, λrs = 10 | Average clique size jumps above 125 variables and the program runs out of memory at about frame 7 |
| iBaseline, λrs = 1 | Lasts until about frame 17. Before failing, the variables re-eliminated per frame climb steadily toward 5,000 |
| iHybrid | Average clique size stays below about 50 and it re-eliminates roughly 1,000–3,500 variables per frame, without a growing trend. In the full sequence it still fails at about frame 400 |
| Parallel-Hybrid | Finishes all of the roughly 830 frames, at 1,252 ms per update on average |

![Figure 6, left column. Bayes tree statistics on the first 65 frames of KITTI 20. Orange: iBaseline. Blue: iHybrid. Dashed lines use λrs = 1, solid lines λrs = 10. Red crosses mark the frame where a method fails. Top: average clique size. Bottom: update time on a log axis. (From the paper.)](fig6.jpg)

In the top panel of Figure 6, the solid orange line shoots straight up and ends in a red cross after a few frames. The dashed orange line climbs for longer and also ends in a cross. Both blue lines stay low and flat. The bottom panel shows that the update time of iHybrid settles around one second and does not keep growing over these frames.

![Figure 6, right column. Top: variables re-eliminated per frame. Bottom: size of the largest clique. Same colors and line styles as the left column. (From the paper.)](fig9.jpg)

The top panel here is the clearest sign of trouble. For the baseline (orange), the number of variables that must be re-eliminated rises every frame. The paper calls this "an indication that increasingly large portions of the Bayes Tree are being recomputed, which undermines the goal of incremental inference". The bottom panel shows why λrs matters for iHybrid: with λrs = 10 (solid blue) its largest clique reaches about 1,400 variables, with λrs = 1 (dashed blue) it stays around 250, because frequent relinearization lets iSAM2 reorder the variables.

![Figure 8. Per-frame iSAM2 update time, log scale, on (a) KITTI 20 and (b) VIODE Parking Lot (Mid). Red dashed lines mark where the Baseline (orange) and Hybrid (blue) fail. Parallel-Hybrid (green) runs to the end. The grey bands show how many objects are tracked at each frame. (From the paper.)](fig3.jpg)

Figure 8 shows the whole sequences. In panel (a), the orange baseline is barely visible at the far left because it fails almost at once. The blue iHybrid runs to about frame 400 and stops. Green runs to the end. Compare the green curve with the grey bands: its cost goes up when more objects are in view, and around frames 520–640 it rises to about 10 s per update before falling back. In panel (b), the parking-lot sequence, the baseline fails at about frame 120 and iHybrid at about frame 880.

## Results

**Setup.** The baseline is the world-centric formulation as implemented in DynoSAM. The prefix "i" means solved with iSAM2. Without it, the method is solved in full batch with Levenberg–Marquardt. Parallel-Hybrid is always incremental. Accuracy is measured on KITTI tracking, Outdoor Cluster and OMD S4U, which have object ground truth. TartanAir Shibuya and VIODE are added for timing, 24 sequences in total. Metrics are ATE and RPE for the camera and Motion Error (ME) for objects. ME is the error of the estimated object motion measured in the ground-truth object frame, so it does not depend on how a system defines its object frame. All are RMSE; ME is averaged over the objects in a sequence.

**Timing: average iSAM2 update per frame in ms (× = failure). For iHybrid and iBaseline the two numbers are λrs = 10 / λrs = 1.**

| Sequence | Parallel-Hybrid | iHybrid | iBaseline |
|---|---|---|---|
| KITTI 00 | 247 | 601 / 4771 | × / 2632 |
| KITTI 01 | 232 | 611 / 1683 | × / 2340 |
| KITTI 02 | 250 | 648 / 2146 | × / × |
| KITTI 03 | 333 | 665 / 2202 | × / 1502 |
| KITTI 04 | 133 | 733 / 2287 | × / 3252 |
| KITTI 05 | 332 | 550 / 2931 | × / 3130 |
| KITTI 06 | 420 | 1013 / 1527 | × / × |
| KITTI 18 | 397 | × / 8359 | × / 7166 |
| KITTI 20 | 1252 | × / × | × / × |
| OMD S4U | 494 | × / × | × / × |
| Outdoor Cluster L1 | 453 | 1268 / 2105 | × / 3100 |
| Outdoor Cluster L2 | 486 | 930 / 1823 | 1119 / 2158 |
| Outdoor Cluster S1 | 124 | 322 / 862 | 330 / 868 |
| Outdoor Cluster S2 | 78 | 244 / 589 | 361 / 518 |
| VIODE City Day (Mid) | 1332 | × / 15822 | × / × |
| VIODE City Day (High) | 881 | 2536 / 16262 | × / × |
| VIODE City Night (Mid) | 1164 | × / × | × / × |
| VIODE City Night (High) | 1046 | 2881 / 9325 | × / × |
| VIODE Parking Lot (Mid) | 791 | × / 3648 | × / × |
| VIODE Parking Lot (High) | 838 | 1947 / 4085 | × / × |
| TartanAir Shibuya IV | 426 | × / 3286 | × / × |
| TartanAir Shibuya V | 276 | 760 / 1673 | × / 1031 |
| TartanAir Shibuya VI | 149 | 360 / 663 | × / 835 |
| TartanAir Shibuya VII | 75 | 142 / 476 | 146 / 342 |

**Sequences completed out of 24 (our count from the table above)**

| Method | λrs = 10 | λrs = 1 |
|---|---|---|
| iBaseline | 4 | 13 |
| iHybrid | 17 | 21 |
| Parallel-Hybrid | 24 | not reported |

**Object motion error in rotation (ME, °). Baseline value, then the change for each method: positive = better than baseline, negative = worse.**

| Sequence | Baseline (batch) | Hybrid (batch) / iHybrid | Parallel-Hybrid |
|---|---|---|---|
| KITTI 00 | 1.11 | −0.23 / +0.12 | −0.06 |
| KITTI 01 | 1.04 | −0.06 / +0.08 | −0.41 |
| KITTI 02 | 0.97 | +0.10 / −0.35 | −1.29 |
| KITTI 03 | 0.26 | +0.01 / −0.03 | −0.12 |
| KITTI 04 | 1.24 | +0.15 / +0.71 | −0.23 |
| KITTI 05 | 0.85 | +0.30 / −0.10 | −0.27 |
| KITTI 06 | 0.39 | +0.19 / +0.07 | −0.09 |
| KITTI 18 | 0.57 | +0.27 / +0.24 | −0.34 |
| KITTI 20 | 0.52 | −0.30 / × | −0.14 |
| Outdoor Cluster L1 | 0.82 | −0.34 / −0.46 | −0.25 |
| Outdoor Cluster L2 | 0.70 | +0.19 / −0.40 | −0.18 |
| Outdoor Cluster S1 | 0.69 | +0.16 / +0.30 | −0.06 |
| Outdoor Cluster S2 | 2.36 | +0.03 / +0.71 | +0.30 |
| OMD S4U | 0.67 | +0.08 / × | +0.07 |

**Object motion error in translation (ME, m), same layout**

| Sequence | Baseline (batch) | Hybrid (batch) / iHybrid | Parallel-Hybrid |
|---|---|---|---|
| KITTI 00 | 0.15 | −0.08 / −0.08 | +0.01 |
| KITTI 01 | 0.32 | −0.05 / −0.08 | −0.06 |
| KITTI 02 | 0.51 | 0.0 / +0.06 | 0.0 |
| KITTI 03 | 0.11 | 0.0 / −0.01 | 0.0 |
| KITTI 04 | 0.12 | 0.0 / −0.18 | −0.04 |
| KITTI 05 | 0.27 | −0.16 / −0.16 | −0.09 |
| KITTI 06 | 0.09 | −0.02 / −0.11 | +0.01 |
| KITTI 18 | 0.11 | +0.03 / −0.01 | −0.04 |
| KITTI 20 | 0.11 | 0.0 / × | 0.0 |
| Outdoor Cluster L1 | 0.08 | −0.04 / −0.04 | +0.02 |
| Outdoor Cluster L2 | 0.06 | −0.04 / −0.05 | −0.01 |
| Outdoor Cluster S1 | 0.04 | 0.0 / 0.0 | −0.02 |
| Outdoor Cluster S2 | 0.15 | +0.11 / +0.09 | −0.04 |
| OMD S4U | 0.02 | 0.0 / × | 0.0 |

**Camera trajectory error (ATE, m), same layout**

| Sequence | Baseline (batch) | Hybrid (batch) / iHybrid | Parallel-Hybrid |
|---|---|---|---|
| KITTI 00 | 1.54 | 0.0 / −0.01 | −0.01 |
| KITTI 01 | 2.10 | 0.0 / 0.0 | 0.0 |
| KITTI 02 | 0.74 | 0.0 / 0.0 | 0.0 |
| KITTI 03 | 1.64 | −0.02 / −0.19 | −0.03 |
| KITTI 04 | 1.28 | −0.01 / −0.02 | −0.04 |
| KITTI 05 | 2.01 | 0.0 / +0.01 | +0.01 |
| KITTI 06 | 0.41 | 0.0 / −0.01 | −0.02 |
| KITTI 18 | 2.30 | 0.0 / −0.06 | −0.1 |
| KITTI 20 | 2.30 | 0.0 / × | −0.12 |
| Outdoor Cluster L1 | 0.62 | 0.0 / −0.02 | +0.16 |
| Outdoor Cluster L2 | 0.52 | 0.0 / −0.03 | −0.23 |
| Outdoor Cluster S1 | 0.09 | −0.06 / −0.05 | −0.02 |
| Outdoor Cluster S2 | 1.08 | +0.81 / +0.46 | −0.3 |
| OMD S4U | 0.10 | 0.0 / × | 0.0 |

Camera RPE of the baseline is 0.01–0.07° and 0.01–0.08 m on the driving sequences (0.66° on the hand-held OMD), and the other methods change it by 0.02 or less almost everywhere.

How to read these numbers:

- **Speed.** The paper summarizes: Parallel-Hybrid is 2× more efficient than iHybrid and 5× faster than iBaseline, with an optimization rate between 1 and 5 Hz. In the table, Parallel-Hybrid's averages run from 75 ms to 1,332 ms, so from about 13 Hz down to 0.75 Hz; four sequences (KITTI 20 and three VIODE city sequences) are slower than 1 Hz. The paper does not say how the 2× and 5× are averaged. Our arithmetic: against iHybrid at λrs = 10 the ratio is 1.7–5.5× per sequence, and on the four sequences where iBaseline finishes at λrs = 10 it is 1.9–4.6×.
- **λrs = 1 is not a fix.** Relinearizing every step lets iHybrid and iBaseline finish more sequences, but the paper says the average time rises by at least 200%, and neither finishes everything. Per sequence the slowdown ranges from about 1.4× (iBaseline, Outdoor Cluster S2: 361 → 518 ms) to 7.9× (iHybrid, KITTI 00: 601 → 4,771 ms).
- **Where the baseline survives.** At λrs = 10 iBaseline only finishes three Outdoor Cluster sequences, which the paper says have fewer frames with several objects, and TartanAir VII, where tracks on each object are short. Short tracks and few objects mean short chains.
- **The Hybrid formulation itself does not cost accuracy.** Solved in batch, its object errors are sometimes better and sometimes worse than the baseline, and its camera errors are almost identical on KITTI.
- **Incremental solving costs a little.** iHybrid is generally a bit worse than batch Hybrid in ATE and ME. The paper calls this expected: iSAM2 makes approximations such as partial state updates.
- **Decoupling costs more.** Parallel-Hybrid's rotation ME is worse than the baseline on 12 of 14 sequences, mostly by 0.06–0.41° but by 1.29° on KITTI 02, which more than doubles the error there. The authors read this as evidence that solving camera and objects jointly helps both, the objects included.
- **Text versus table.** The text says ATE deviates by at most 0.19 m and RPE by at most 0.02 m and 0.01°. Table I has larger entries on Outdoor Cluster (for example Parallel-Hybrid ATE −0.23 m on L2 and −0.30 m on S2, and Hybrid +0.81 m on S2). The stated ME limits, 1.29° and 0.18 m, do match the table. The table also lists RPE rotation "improvements" of 0.1° and 0.2° on KITTI 03, where the baseline error is only 0.07°; those two entries cannot be right as printed.
- **The baseline is not the DynoSAM paper's baseline.** The same method on the same sequences has different numbers in the DynoSAM paper (KITTI 00 camera ATE 0.82 m there, 1.54 m here). The paper does not explain the difference, so compare methods within this table only.

**What Parallel-Hybrid does over time (OMD S4U).** This sequence is special: all four cubes stay in view the whole time, which is the worst case for connectivity.

![Figure 7, left column. Parallel-Hybrid on OMD S4U, one curve per cube. Top: iSAM2 update time per object on a log axis. Bottom: number of landmark variables involved in each update. Cubes 1 (blue) and 3 (green) need more work than cubes 2 and 4. (From the paper.)](fig8.jpg)

![Figure 7, right column. Top: average clique size of each cube's Bayes tree. Bottom: number of landmarks in each cube's map, which grows steadily to about 2,000. (From the paper.)](fig10.jpg)

Three things to see in Figure 7.

- **Cubes 1 and 3 (blue, green) have larger cliques**, about 70–80 variables against about 50–55 for cubes 2 and 4 (read from the plot). The paper's explanation: these two cubes rotate less relative to the camera, so the same faces stay visible, the point tracks get longer, and more landmarks are involved in each update. The structure of the problem depends on how objects move relative to the camera, not only on how the camera moves.
- **The map of each cube keeps growing**, roughly linearly, to about 2,000 landmarks by frame 300.
- **The update time keeps creeping up.** The paper describes it as bounded. On the log axis it rises from a few tens of ms to roughly 300 ms per object by frame 300 (our reading of the plot). Nothing is ever removed from a tree, so some growth is expected.

The authors compare this case with following a car on a highway, and with a robot that stays in one small room in static SLAM. There the best strategy is to eliminate all landmarks last (the Schur complement), and they plan to try that.

**Real world.**

![Figure 1. Output on two indoor sequences recorded with an Intel RealSense D415. Left: camera images with tracked features (green) and person masks (colors). Right: the map, with the camera trajectory (red), static points (black) and one colored trajectory per person. (From the paper.)](fig7.jpg)

In Figure 1, each colored ribbon in the map is one walking person's estimated trajectory; the dashed arrows link two of them to their masks in the images. People are not rigid, and the method still returns plausible paths. With at most 100 features per object, iSAM2 updates stayed under 150 ms, with up to 9 dynamic objects in the scene. This is shown qualitatively, without ground truth.

## Limitations

- **1–5 Hz is the back-end alone**, on a desktop i9. Front-end time is not included, and in the DynoSAM paper the front-end's motion refinement took about 250 ms per object.
- **The average hides spikes.** In Figure 8(a), Parallel-Hybrid's update time rises to about 10 s for a stretch of KITTI 20 (read from the plot).
- **One-way information flow.** Objects cannot correct the ego pose. The accuracy table shows the cost, and the authors list two-way exchange as future work.
- **iHybrid alone is not enough.** It still fails on long sequences with many objects (KITTI 18 and 20 with λrs = 10).
- **Failure means out of memory.** The paper does not discuss removing old variables (marginalization or a fixed lag), so every Bayes tree keeps growing, as Figure 7 shows. This is our observation.
- **How the time is counted is not stated.** The object graphs can be solved in parallel, but the paper does not say whether the reported update time is the sum or the maximum over objects.
- **Inherited assumptions.** RGB-D input, rigid bodies in the model, a constant-velocity prior and no loop closure.
- **Thin real-world evidence.** The RealSense test is qualitative and uses a reduced feature count.
- **The abstract is stronger than the tables.** It claims accuracy "equal to or better than state-of-the-art"; the only comparison is against the authors' own baseline, and Parallel-Hybrid is slightly worse than it on most sequences.

## Questions you might have

**Q. Why not simply run iSAM2 on the DynoSAM graph?**
That is the iBaseline, and it is the paper's negative result. At λrs = 10 it finishes 4 of 24 sequences; on KITTI 20 it runs out of memory after about 7 frames. The per-frame copies of each point form long chains, the chains fill in, and cliques end up holding variables from every object.

**Q. How is the Hybrid different from the object-centric formulation of DynaSLAM II? Both store points once in an object frame.**
The points are stored the same way. The difference is what moves them. In the object-centric form the variable is the object's pose at each frame, and a motion prior links poses. In the Hybrid form the variable is a world-frame rigid motion from first sighting, and the object frame L_e is a fixed constant. The authors' earlier work attributes the weaker accuracy of object-centric methods to the missing explicit rigid-body kinematics; the Hybrid keeps those through the world-frame motion.

**Q. The motion H(e→k) spans a longer and longer time. Does that hurt?**
The paper does not study it. In batch the Hybrid is as accurate as the per-frame formulation, so the long motion is not a problem in itself. Our reading: H(e→k) is really "the object's pose relative to its first pose", and consecutive poses are still tied together by the smoothing factor and by shared points, so nothing has to be integrated over a long chain.

**Q. Where does the speed-up come from?**
From two separate things. The Hybrid graph makes points leaves, which keeps cliques small (average clique below about 50 instead of above 125 on KITTI 20). The split then removes the camera poses as a bridge between objects, so one object's update never touches another object's tree. The paper's conclusion is that the first is "essential to achieve small cliques" and the second is "necessary for long-term and efficient operation".

**Q. What do I lose with Parallel-Hybrid?**
Joint estimation. The camera pose comes from static points only, and each object is estimated given that pose. The tables show slightly worse object rotation on 12 of 14 sequences and worse camera ATE on several. If your scene has few static features and well-behaved moving objects, this is the wrong trade.

**Q. Is this real time?**
Not at camera rate. The back-end update averages 75–1,332 ms depending on the sequence, and the front-end is extra. It is real time in the sense that the estimate is available while driving, with a delay of a fraction of a second to about a second, and that it does not fall over on long sequences.

**Q. What would I need to run it?**
The DynoSAM framework with GTSAM 4.2.0, an RGB-D or stereo camera, and a desktop-class CPU (the paper uses an i9-9900 with 32 GB of RAM). The paper does not link a separate release for the Hybrid back-ends.

## Practical lens

**Where it fits a parking stack.** This is the version of Dynamic SLAM that could feed a planner. It gives each moving object's pose, velocity and accumulated shape every 0.2–1 s. For a parking stack, think of it as a slower "map of movers" beside the planner. It does not need to run at control rate if the planner already does fast reactive collision checks.

**What would break on a real car.**

- **Parked cars.** Rows of parked cars on both sides of an aisle are the "same face visible for a long time" case that grows cliques, except that they do not move. They must be classified as static early, or they cost compute for nothing.
- **One-way flow in a full lot.** When moving cars and pillars cover much of the view, the static smoother has few points, and the objects are not allowed to help.
- **Input.** It needs depth aligned with a camera (stereo, or LiDAR projected into the image). AVM images do not provide that.
- **Compute.** The numbers come from a desktop i9 with 32 GB of RAM and exclude the front-end.

**What you could try in a week.** Run Parallel-Hybrid inside DynoSAM on the two VIODE Parking Lot sequences. Log the per-update latency and the object count together, as in Figure 8. The question is whether latency stays bounded as cars enter and leave, which tells you if the "map of movers" idea is realistic.

**Paper opportunity.** The authors moved the smoothing prior into the body frame and say class-specific models belong there. A car in a parking aisle cannot slide sideways and turns with bounded curvature. Write a kinematic bicycle (nonholonomic) prior as that factor, and add the missing direction: let well-constrained, slow car tracks send information back to the ego pose in a crowded garage. Measure both ego drift and the quality of the planner's collision checks. This is where a planning background is a real advantage.

## Key terms

- **iSAM2**: an incremental smoother that updates only the part of the solution affected by new measurements.
- **Bayes tree**: the tree of cliques that iSAM2 maintains. Small cliques mean fast updates.
- **Clique**: a group of variables that must be solved together.
- **Embedded frame (L_e)**: a fixed object frame created when an object is first seen. All its points and motions are anchored to it.
- **Hybrid formulation**: world-frame object motion plus constant object points stored in the embedded frame.
- **Hybrid motion factor**: the residual z − X(k)⁻¹ · H(e→k) · L_e · m, one per measured object point.
- **Parallel-Hybrid**: one static smoother plus one smoother per object, linked by camera-pose priors.
- **SFG / DOFG**: the static factor graph and the dynamic object factor graphs of Parallel-Hybrid.
- **relinearizeSkip (λrs)**: how many updates iSAM2 waits between relinearization checks.
