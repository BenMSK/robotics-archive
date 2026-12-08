> **TL;DR** This paper removes odometry drift with nothing but the lane centerlines of OpenStreetMap. It keeps a sliding window of recent poses, matches each pose to a lane that runs in the same direction, and fits one 2D rigid transform that slides the window back onto the road. It does not care where the poses come from: on KITTI it brings KISS-ICP from 3.74 m to 1.39 m mean position error, on KITTI-360 from 82.73 m to 12.17 m, and it runs at about 51 Hz in Python on a CPU.

| At a glance | |
|---|---|
| **Task** | Online correction of long-term drift for any odometry source, on public roads |
| **Input → output** | A stream of odometry poses (already placed in the map frame) + OSM lane centerlines → corrected 2D poses (x, y, yaw) |
| **Core idea** | Treat the recent trajectory as a curve and register it to lane centerlines with trimmed ICP in SE(2), using only lanes that point the way the car is driving |
| **Tested on** | KITTI Odometry and KITTI-360, with four backends: KISS-ICP, LiODOM, ORB-SLAM3, Basalt |
| **Headline result** | KISS-ICP mean APE-2D on KITTI 3.74 m → 1.39 m (prior OSM method of Kurda et al.: 2.18 m); 19.5 ms per pose |
| **Code** | Released: github.com/Joaquinecc/icp_trajectory_alignment_osm |

## Why this paper

Every odometry drifts. A LiDAR or camera pipeline adds up small motions, so small errors add up too, and after a few kilometres without a loop closure the car believes it is on the next street. GNSS would fix this, but it is unreliable between buildings. HD maps would fix it, but they are expensive to build and to keep current.

OpenStreetMap (OSM) is free, covers the world, and contains the layout of the roads. A car on a public road is almost always in a lane. So the shape of the last few hundred metres of trajectory should look like some piece of the lane network, and if the odometry has drifted, the trajectory is that same shape, shifted and slightly rotated. This paper turns that observation into about fifty lines of pseudocode.

Two things make it worth reading. First, it is a clean example of a **loosely coupled** corrector: it sees only poses, never sensor data, so it can be bolted onto any odometry. Second, the paper is honest about what a centerline prior cannot do, and the results tables show those limits clearly if you read past the averages.

## Before you read

- **Odometry and drift.** Odometry estimates how the vehicle moved between consecutive sensor frames and chains those motions together. Over a short stretch it is very accurate. Over a long stretch the chained errors grow without bound, which is called drift. The important property for this paper: a drifted trajectory still has the right *local shape*.
- **OSM, Lanelet2 and centerlines.** OSM stores roads as polylines with tags (number of lanes, one-way and so on). Lanelet2 is a lane-level map format that represents each lane by its left and right boundary, knows its driving direction, and can derive the centerline between the boundaries. The paper converts OSM roads into Lanelet2 and uses only the centerlines, expressed in metres in a local UTM (Universal Transverse Mercator) frame.
- **SE(2).** A rigid motion in the plane: a rotation by one angle and a shift in x and y, three numbers in total. Applying an SE(2) transform to a trajectory moves and turns it without bending it.
- **ICP and trimmed ICP.** Iterative Closest Point aligns one point set to another: pair each point with a point of the other set, then compute the rigid transform that minimizes the squared distances of the pairs. Trimmed ICP first throws away a fixed fraction of the pairs with the largest distances, so that a few wrong pairs cannot drag the result.
- **KD-tree.** A search structure over points that returns the N nearest points to a query without scanning the whole set. It is what makes "find the lanes near this pose" cheap in a map of a whole city.

## The problem

Using a map to stop drift is an old idea. The paper sorts earlier work by what kind of map content it matches against, and each group has a cost.

| Approach | What it needs | Where it falls short |
|---|---|---|
| HD-map localization | A surveyed, lane-accurate 3D map | Expensive to acquire and maintain; heavy preprocessing |
| Matching LiDAR to OSM buildings (Kurda et al., Li et al., OSM-SLAM, OpenLiDARMap) | LiDAR, building footprints, often semantic segmentation or descriptors | Depends on buildings being present and well mapped; weak in rural or open areas; tied to LiDAR |
| Global matching of the trajectory to the road graph (OpenStreetSLAM, Brubaker et al., O-SNAP, Cheng and Song) | A road graph and a search over candidate paths, often Monte Carlo localization | Brute-force or global search becomes expensive as the map grows |
| Local road association with a filter or pose graph (TOM-Odometry, Xu et al.) | Road geometry, closest-point association | Needs low initial drift; nearest-road association picks the wrong road in dense networks or after large drift |
| Weighting particles by drivable area (Przewodowski et al.) | OSM road areas | Does not align to lane geometry; ambiguous on wide or parallel roads |

The paper also lists why the "simple" version of its own idea is not trivial:

1. The lane map is imperfect. Figure 1 shows OSM lanes and KITTI ground truth disagreeing by a visible margin.
2. Roads have parallel lanes and intersections, so the nearest lane is often the wrong one.
3. Drift can be large, which makes association harder still.
4. The map covers a large area, so lookups must be fast.

![Figure 1. KITTI sequence 00, a zoomed-in bend. Blue: the ground-truth trajectory. Grey: the OSM-derived lane centerlines (two parallel lines). The blue line runs beside the grey lines instead of on one of them, so the two data sources disagree. (From the paper.)](fig1.jpg)

Figure 1 matters for everything that follows. The method pulls the trajectory onto the grey lines, and the evaluation measures the distance to the blue line. Where the two differ, a perfect correction still shows an error. Our reading is that this sets a floor under the numbers in the results that no correction can go below; the paper shows the mismatch but does not quantify it.

## Key idea

Do not match sensor data to the map. Match the **trajectory itself** to the lane centerlines, a short piece at a time, and keep the result as one running correction.

1. Keep the most recent poses in a sliding window.
2. For each pose, shoot a line sideways (perpendicular to the direction of travel) and take the first nearby lane that this line crosses **and** that points in the direction of travel. That crossing point is where the pose "should" be.
3. Fit one rotation and shift that brings the window poses onto their crossing points, ignoring the worst 10% of pairs.
4. If the fit is good, multiply it into an accumulated correction that is applied to every future pose. If not, discard it and try again with a different window.

**An analogy.** Draw your drive on tracing paper from memory: the turns and the distances are right, but you are not sure where on the city map the drawing belongs. Lay the tracing paper on a street map near where you think you are and slide and rotate it until the line sits on streets, and on the correct side of the street for the direction you drove. You never redraw the line. You only move the paper. Every few seconds you check the fit again and nudge the paper. The accumulated correction in this method is the position of the paper.

Robotics readers will recognize the structure. The accumulated correction plays the role of the `map → odom` transform that a localizer publishes in a ROS navigation stack: odometry stays smooth and local, and a slowly changing transform places it in the map. That comparison is ours, not the paper's.

| | Earlier OSM correctors | This paper |
|---|---|---|
| What is matched | LiDAR scans to buildings, or the trajectory to a road graph by global search | Recent poses to nearby lane centerline points |
| Sensor dependence | Mostly LiDAR-specific | None: poses in, poses out |
| Map preprocessing | Descriptors, building models, road graphs | Centerline points, 3 m apart, in a KD-tree |
| Solver | Particle filters, pose graphs, Kalman filters | Closed-form 2D rigid fit on trimmed pairs |
| Initialization | Often a dedicated global step | None beyond the trajectory starting in the map frame |

## How it works

```flow
1. Build the lane map | Offline: OSM roads become Lanelet2 centerlines in a metric frame, thinned to 3 m spacing and indexed in a KD-tree.
2. Apply the running correction | Each new odometry pose is moved by the accumulated SE(2) transform and appended to the sliding window.
3. Match poses to lanes | For every window pose, the nearest lane segment that points along the direction of travel and is crossed by the pose's normal gives one target point.
4. Fit with trimmed ICP | If at least half of the poses found a target, the worst 10% of pairs are dropped and one 2D rigid transform is fitted.
5. Accept or reject | A small mean residual updates the accumulated correction; otherwise the window is shortened, and restarted after too many failures.
```

### Step 1: Build the lane map

This happens once, offline.

- Road elements are pulled from OSM with Overpass, a query service for OSM data, and everything unrelated to driving is filtered out.
- The road geometry is converted to Lanelet2 with CommonRoad tools. Lanelet2 gives lane boundaries, lane direction and derived centerlines.
- The map is projected into a local UTM frame so that coordinates are metres.
- Centerlines are precomputed. The authors use centerlines rather than lane boundaries because a centerline "better approximates typical vehicle trajectories".
- Points along each centerline are thinned so that consecutive points are at least **3 m** apart. Curves in OSM are densely sampled, and without thinning the nearest-neighbour search would return many near-duplicates.

The result is a set of segments S = {(a_j, b_j)}, each joining two consecutive centerline points, each with a unit direction vector. A 2D KD-tree is built over the points. Building it takes 39 ms for KITTI and 30 ms for KITTI-360.

The 3 m spacing is a trade-off the paper states plainly: denser points follow curves better but mean more candidates and more queries; sparser points are faster but less accurate.

### Step 2: Apply the running correction

The method keeps one transform, ΔT_acc, in SE(2). It starts as the identity. For each incoming odometry pose p_i:

```
p_i_corr = ΔT_acc · p_i
```

In words: move the raw pose by everything we have learned so far about where the odometry frame sits relative to the map. The corrected pose is appended to the sliding window W.

Three numbers control the window.

- **M_max**: if the window holds more poses than this, the oldest is dropped. Long windows fit more robustly, but old poses carry old noise and cost time.
- **M_min** and **L_min**: no alignment is tried until the window has at least M_min poses and its path length is at least L_min = 10 m. Before that, the corrected pose is simply output.

M_min is 150 for three of the four backends. KITTI sensors run at 10 Hz, so that is 15 seconds of driving before the first correction (our arithmetic).

### Step 3: Match poses to lanes

This is the part that does the real work. A plain nearest-point match fails for two reasons: centerline points are sparse (3 m apart), and at an intersection the nearest lane often belongs to a different road. So each pose is matched with two tests. Figure 2 shows the idea.

![Figure 2. Lane matching at a junction. Red: the trajectory, driving toward the bottom right. Yellow dot: the pose being matched. Blue line: its normal, perpendicular to the direction of travel. Cyan dots A, B, C, D: where the normal crosses nearby lanes; the small black arrows give each lane's direction. A is the closest crossing, but its lane points straight down. Only C's lane runs the same way as the trajectory, so C is chosen. (From the paper.)](fig2.jpg)

For a window pose with position x_i, the N nearest lane segments are fetched from the KD-tree, sorted by distance. They are checked in that order, and the first one that passes both tests is the match.

**Test 1: direction.** The direction of travel comes from consecutive poses, and the lane direction from the segment end points:

```
d_traj = (x_{i+1} − x_i) / ‖x_{i+1} − x_i‖
d_lane = (b_j − a_j) / ‖b_j − a_j‖
s = d_traj · d_lane          accept only if s ≥ τ = 0.95
```

s is the cosine of the angle between the two directions. s ≥ 0.95 means the lane and the motion differ by at most about 18°. This removes cross streets (s ≈ 0), the oncoming lane (s ≈ −1), and merging ramps at an angle. In Figure 2 it removes A, B and D. For the last pose in the window, which has no successor, the difference to the previous pose is used.

**Test 2: normal projection.** Turn the direction of travel by 90° to get the normal, and intersect the line through the pose along that normal with the lane segment:

```
n_i = ( −d_traj,y , d_traj,x )
t = ( (x_i − a_j) × n_i ) / ( (b_j − a_j) × n_i )
q = a_j + t · (b_j − a_j)        valid only if the denominator ≠ 0 and 0 ≤ t ≤ 1
```

× is the 2D cross product, u × v = u_x·v_y − u_y·v_x. The number t says where along the segment the normal crosses it: 0 is the start point a_j, 1 is the end point b_j. If t falls outside 0 to 1, the normal misses this segment and the candidate is skipped. q is the crossing point, and (pose, q) becomes a correspondence.

A two-line example (toy numbers for illustration, not from the paper). The pose is at (0, 0) driving east, so d_traj = (1, 0) and n = (0, 1). A candidate segment runs from a = (−1, −1.9) to b = (2, −2.2). Its direction is (0.995, −0.100), so s = 0.995 and it passes the direction test. Then (x − a) × n = 1 and (b − a) × n = 3, so t = 1/3 and q = (0, −2.0). The pose should be 2.0 m to its right.

Why project along the normal instead of taking the closest map point? Because the map points are 3 m apart, the closest point can be up to 1.5 m ahead of or behind the pose, and that along-road offset is an artefact of the sampling. The normal crossing always lies exactly abeam of the pose. The consequence, which the paper does not spell out but which explains several results, is that **each pair measures only the sideways error**. Errors along the road become visible only when the window contains a turn. That is our reading.

If no candidate among the N passes both tests, the pose gets no correspondence. N is 10 to 100 depending on the backend.

One detail: the text presents the projection test first and the direction test second, while Algorithm 1 in the paper checks direction first and projects only the survivors. The selected match is the same either way.

### Step 4: Fit with trimmed ICP

Let C be the set of pairs found for the window. Two guards come first.

- **Enough pairs.** If fewer than η = 50% of the window poses found a match, the alignment is rejected outright.
- **Trimming.** The fraction ρ = 0.1 of pairs with the largest distances is discarded.

Then one 2D rigid transform ΔT (a rotation R and a shift t) is estimated that best maps the remaining poses onto their targets. The paper cites the trimmed ICP algorithm of Chetverikov et al. and does not print the solver. The standard least-squares solution for pairs (p_k, q_k) is closed-form: subtract the two centroids, get the angle from the summed cross and dot products of the centred pairs, and set t so that the rotated pose centroid lands on the target centroid. The step returns ΔT and e, the mean Euclidean distance of the retained pairs.

Why trim? A toy case (toy numbers for illustration, not from the paper). Ten poses; nine are 2.0 m left of their lane, and one, at a junction, was paired with a different lane 9 m away. A plain least-squares shift is the mean, (9 × 2.0 + 9) / 10 = 2.7 m, which overshoots by 0.7 m. With ρ = 0.1 the worst pair is dropped and the shift is 2.0 m.

The fit takes 0.33 ms on average. The matching in Step 3 takes 19.1 ms, so nearly all the time goes into the KD-tree queries and candidate tests.

### Step 5: Accept or reject

The decision uses one threshold ε (1.0 to 2.0 m, per backend).

**If e < ε**, the correction is accepted:

```
ΔT_acc ← ΔT · ΔT_acc
W ← ΔT · W
```

The new transform is applied on top of the old one, and the poses already in the window are moved as well, so the next match starts from corrected positions. A failure counter E is set to zero. Example: if ΔT_acc was "shift 3 m south" and the new ΔT is "shift 0.5 m east", the accumulated correction becomes "3 m south and 0.5 m east", and every later raw pose is moved by that.

**If e ≥ ε** (or there were too few pairs), nothing is applied. The oldest pose is removed from the window and E is increased by one. The reasoning: if the window does not fit, the oldest part is the most likely to be stale, so the next attempt leans on more recent motion.

**If E exceeds E_max**, the window is cut down to its most recent M_min − 1 poses and E is reset. This is the restart. With the next pose the window holds exactly M_min poses, the shortest window allowed, so matching starts again from recent motion only. It lets the method recover from a stretch where the map is wrong or the association has locked onto the wrong lane.

Either way the current corrected pose is appended to the output. The method is online: a pose is output once and never revised. When a correction is accepted, the output jumps by ΔT at that pose.

The paper is not explicit on one point: whether e is the distance before or after applying ΔT. We read it as the quality of the fit; in both readings it is a sanity gate that blocks implausible corrections.

**Settings.** Fixed for all backends: τ = 0.95, ρ = 0.1, η = 0.5, L_min = 10 m, map spacing 3 m. Chosen per backend by "a bounded parameter sweep":

| Parameter | LiODOM | Basalt | KISS-ICP | ORB-SLAM3 |
|---|---|---|---|---|
| M_min (poses) | 50 | 150 | 150 | 150 |
| M_max (poses) | 3000 | 3000 | 1000 | 1000 |
| N (lane candidates) | 100 | 10 | 100 | 50 |
| E_max (failures before restart) | 50 | 10 | 1000 | 100 |
| ε (m) | 2.0 | 1.0 | 1.5 | 1.5 |

The implementation is Python with NumPy/SciPy, no GPU, on a desktop machine with an Intel Core i7-14650HX and 32 GB of RAM.

## Worked example

**Part 1. Why a turn matters.** Toy numbers for illustration, not from the paper. A car drives 100 m east along a lane, turns left, and drives north. Its odometry has drifted so that every pose is 4 m too far east and 2 m too far south. There is no rotation error, to keep the arithmetic simple.

| Moment | What the window contains | What matching sees | Correction |
|---|---|---|---|
| On the eastbound leg | Poses heading east | Normals point north–south. Each pose finds its lane 2 m to the north. The 4 m error along the road is invisible: sliding east or west along a straight lane changes nothing. | Shift 2 m north. Accepted, e is near zero. |
| Just after the turn | Mostly eastbound poses, a few northbound | The northbound poses are 4 m east of their lane, and their normals point east–west, so they find targets 4 m to the west. | A partial shift west: the many eastbound pairs have zero residual and resist. |
| A few seconds later | A growing share of northbound poses | After each accepted shift the eastbound poses are re-matched abeam and are happy again; the northbound residual shrinks. | The remaining error along the first road is removed over a few updates. |

The last two rows are our reading of how a point-to-point fit behaves when matching is repeated at every pose; the paper does not describe this transient. The conclusion does not depend on the details: **a straight road fixes only the sideways error and the heading, and a turn is needed to fix the position along the road**. This is why a window of 150 poses or more is used, and why highways are the hard case.

**Part 2. KITTI sequences 02, 07 and 01 with KISS-ICP** (numbers from Table I of the paper).

| Sequence | Raw KISS-ICP | Corrected | What happens |
|---|---|---|---|
| 02, a long route | 12.95 m | 2.23 m | The drift is much larger than the map error, and the correction removes 83% of the error. Kurda et al. reach 8.05 m here. |
| 07, a short urban loop | 0.38 m | 1.10 m | The odometry is already better than the map. Pulling it onto OSM centerlines makes it **worse**. |
| 01, highway | 2.97 m | 2.81 m | Almost no gain. The paper blames long, nearly straight stretches and frequent lane changes: weak constraints and ambiguous parallel lanes. |

Sequence 07 is the case to remember. A centerline prior has an accuracy of its own, set by OSM quality, lane width and where in the lane the driver sits. When the odometry error is below that, the correction adds error.

**Part 3. Severe drift, from Figure 3.**

![Figure 3, left panel. KITTI-360 sequence 07 with LiODOM. Grey: OSM road centerlines. Red: raw odometry, which leaves the road network and runs hundreds of metres south of the true route (scale bar: 200 m). Green: ground truth. Blue: corrected output, which lies on top of the green line. (From the paper.)](fig3.jpg)

In the left panel of Figure 3, the raw LiODOM trajectory (red) bends away from the true route and runs far from any road. The corrected trajectory (blue) stays on the ground-truth line (green) all the way. The red curve would be impossible to match to the map as a whole after the fact; the method never lets the error grow that far, because it corrects every time the window fits.

![Figure 3, right panel. KITTI-360 sequence 02 with Basalt. A residential area with many loops (scale bar: 50 m). The raw visual odometry (red) has the right shape but is visibly displaced from the ground truth (green) in places. The corrected output (blue) coincides with the green line. (From the paper.)](fig4.jpg)

The right panel shows the other regime: the odometry is "locally smooth but globally displaced", in the paper's words. The shape is right and only the placement is off, which is exactly what one rigid transform can fix.

## Results

**Setup.** KITTI Odometry (sequence 03 excluded) and KITTI-360 (sequence 08 excluded); both exclusions are because GPS data, "required to initialize and align the OSM map", is missing. Four odometry backends are run with their public code and default settings: KISS-ICP and LiODOM (LiDAR), ORB-SLAM3 and Basalt (visual). LiODOM is included on purpose as a backend with heavy drift.

**Metric.** APE-2D: the mean distance in the horizontal plane between each estimated position and its ground-truth position, **without** first aligning the two trajectories. APE is often computed after such an alignment, which hides a global offset; here the whole point is to be right in the map frame. The paper also gives the translational RMSE, a lateral RMSE and a heading error. It deliberately does not use relative pose error, because the discrete corrections create local jumps.

**Against LiDAR–OSM correctors, KISS-ICP input** (APE-2D in metres, KITTI).

| Seq. | KISS-ICP | Kurda et al. | Li et al. | Ours |
|---|---|---|---|---|
| 00 | 3.54 | 1.46 | 2.97 | **1.31** |
| 01 | 2.97 | **1.57** | – | 2.81 |
| 02 | 12.95 | 8.05 | – | **2.23** |
| 04 | 0.47 | 0.43 | – | **0.37** |
| 05 | 1.45 | 1.06 | 1.21 | **0.89** |
| 06 | 1.57 | **0.76** | 1.20 | 1.20 |
| 07 | **0.38** | 0.62 | 0.84 | 1.10 |
| 08 | 10.51 | 4.88 | **1.80** | 2.10 |
| 09 | 1.79 | 2.31 | **0.96** | 1.04 |
| 10 | 1.79 | **0.68** | – | 0.85 |
| Mean, 10 sequences | 3.74 | 2.18 | – | **1.39** |
| Mean, 6 sequences of Li et al. | – | – | 1.50 | **1.27** |

**Against TOM-Odometry, ORB-SLAM3 input** (APE-2D in metres, KITTI).

| Seq. | ORB-SLAM3 | TOM-Odometry | Ours |
|---|---|---|---|
| 00 | 5.28 | 1.30 | 1.29 |
| 02 | 5.97 | 1.70 | 1.70 |
| 05 | 1.40 | 2.30 | **1.23** |
| 08 | 7.79 | 2.30 | 2.29 |
| 09 | 3.14 | 3.10 | **2.42** |
| Mean | 4.72 | 2.14 | **1.79** |

**All backends, mean error and RMSE** (metres, raw → corrected).

| Dataset, backend | Mean APE-2D | RMSE |
|---|---|---|
| KITTI, LiODOM | 104.61 → 59.84 | 121.25 → 68.06 |
| KITTI, Basalt | 19.46 → 16.38 | 23.64 → 20.33 |
| KITTI, KISS-ICP | 3.74 → 1.39 | 9.40 → 1.99 |
| KITTI, ORB-SLAM3 | 5.34 → 3.32 | 8.39 → 5.77 |
| KITTI-360, LiODOM | 334.33 → 19.24 | 432.45 → 29.66 |
| KITTI-360, Basalt | 30.87 → 17.60 | 41.57 → 25.76 |
| KITTI-360, KISS-ICP | 82.73 → 12.17 | 164.95 → 14.41 |
| KITTI-360, ORB-SLAM3 | 22.90 → 12.21 | 36.89 → 25.15 |

**All backends, lateral and heading error** (raw → corrected).

| Dataset, backend | Lateral (m) | Heading (°) |
|---|---|---|
| KITTI, LiODOM | 99.64 → 54.94 | 6.9 → 7.2 |
| KITTI, Basalt | 12.49 → 9.67 | 4.7 → 5.6 |
| KITTI, KISS-ICP | 6.06 → 1.51 | 2.1 → 2.0 |
| KITTI, ORB-SLAM3 | 5.34 → 3.12 | 1.8 → 2.4 |
| KITTI-360, LiODOM | 327.42 → 20.91 | 45.9 → 8.8 |
| KITTI-360, Basalt | 28.25 → 16.01 | 5.7 → 6.5 |
| KITTI-360, KISS-ICP | 111.77 → 11.06 | 14.4 → 4.3 |
| KITTI-360, ORB-SLAM3 | 29.16 → 23.99 | 8.9 → 8.8 |

**Runtime.** 19.5 ms per pose on average (51 Hz): 19.1 ms for lane matching and 0.33 ms for trimmed ICP. Across dataset and backend combinations the total ranges from 14.2 to 27.7 ms (36–70 Hz). That is faster than 10 Hz LiDAR odometry and 10–30 Hz camera odometry produce poses.

How to read these numbers:

- **The mean error falls for every backend on both datasets.** The reduction ranges from 16% (Basalt on KITTI) to 94% (LiODOM on KITTI-360); the percentages are our arithmetic from the table. The claim "odometer-agnostic" holds in the sense that the same code helps all four.
- **The biggest gains come where the drift is biggest.** KITTI-360 has longer routes: KISS-ICP improves by 85% and LiODOM by 94%. On KITTI, where KISS-ICP drifts only a few metres, the gain is 63%.
- **Corrected does not mean lane-accurate.** After correction the KITTI-360 means are still 12 to 19 m, and LiODOM on KITTI is still at 59.84 m. The method bounds the drift; on these runs it does not deliver lane-level position on average. The paper does not break these numbers down per sequence, so we cannot tell whether a few lost stretches or a uniform offset is responsible.
- **Against Kurda et al., two sequences decide the mean.** The method wins four of ten sequences (00, 02, 04, 05), Kurda et al. win three (01, 06, 10), Li et al. two (08, 09), and raw KISS-ICP wins 07. The 10-sequence mean of 1.39 m vs 2.18 m comes mostly from 02 (2.23 vs 8.05) and 08 (2.10 vs 4.88). Without those two, our arithmetic gives 1.20 m for this method and 1.11 m for Kurda et al.
- **Against TOM-Odometry it is a tie on three sequences and a win on two.** 00, 02 and 08 agree to within 0.01 m; the mean gain comes from 05 and 09.
- **Heading does not always improve.** It gets worse in four of the eight rows (for example ORB-SLAM3 on KITTI, 1.8° → 2.4°) and improves strongly only where raw heading was poor (LiODOM and KISS-ICP on KITTI-360). The paper does not comment on this.
- **Baseline numbers are the authors' own runs.** They state that their KISS-ICP and ORB-SLAM3 results may differ from the original papers. The numbers for the competing correctors are taken from those papers, where the raw input may have differed slightly.

## Limitations

The authors name four.

- **Lane changes and aggressive driving** break the assumption that the car follows one centerline. The failure counter and restart help reject bad fits but do not model lane changes.
- **Stacked roads.** Bridges and tunnels with similar 2D geometry and direction on different levels are ambiguous, because the method has no elevation.
- **OSM is not an HD map.** Missing lane counts, wrong lane widths and shifted geometry go straight into the correspondences.
- **The output jumps.** Corrections are discrete SE(2) updates, so the trajectory has local discontinuities. The paper says that control or local planning "may therefore need an additional filtering or smoothing stage".

What we would add:

- **It can make good odometry worse.** KITTI 07 goes from 0.38 m to 1.10 m. There is no mechanism that decides the odometry is already more accurate than the map.
- **The start pose is assumed known.** The trajectory must already be in the map frame; sequences without GPS for this were excluded. "No dedicated initialization stage" therefore means none in the algorithm, not that a global pose comes for free.
- **Parameters are swept per backend, and the paper does not mention a held-out split.** Five of the ten parameters differ between backends, with E_max ranging from 10 to 1000. If they were chosen on the evaluation sequences, the table is optimistic for a new backend. This is our concern; the paper only says "a bounded parameter sweep".
- **No ablation.** There is no run without the direction test, without trimming, with a different map spacing, or with different window sizes, so we cannot tell which part earns the result.
- **One city.** KITTI and KITTI-360 were both recorded in and around Karlsruhe, where OSM is well maintained (the street in Figure 2 is in Karlsruhe). OSM lane data elsewhere may be much poorer. This is our observation.
- **Straight roads.** A long straight road constrains only the sideways position, as the highway sequence 01 shows.

## Questions you might have

**Q. Why not simply snap every pose to the nearest lane, as a phone navigation app does?**
Snapping moves each point on its own, so it bends the trajectory to fit the map and jumps between roads at junctions. This method moves a whole window of poses with a single rigid transform, so the locally accurate shape from odometry is kept, and a transform is accepted only if the whole window fits. The direction test also prevents snapping to an oncoming lane or a cross street.

**Q. How is this different from TOM-Odometry?**
Both correct odometry with OSM road geometry. TOM-Odometry first initializes the pose by road-shape matching and then fuses closest-point and B-spline associations through a Kalman filter. This paper has no initialization stage and no filter: it fits a rigid transform to a sliding window and gates it with a threshold. On the five sequences TOM-Odometry reports, the mean APE-2D is 1.79 m vs 2.14 m, with three of the five essentially tied.

**Q. What happens when the car is not on a mapped lane, for example in a car park or on a road missing from OSM?**
Poses find no lane that passes both tests, the share of matched poses falls below 50%, and alignments are rejected. The accumulated correction is frozen at its last value and the raw odometry carries on from there, drifting as usual, until matching succeeds again. The paper does not evaluate such stretches separately.

**Q. Where does the accuracy limit come from?**
From three things, on our reading. OSM centerlines are offset from the true lanes by an unknown amount (Figure 1). The car does not drive exactly on the centerline. And on a straight road only the sideways error is observable. Together these explain why sequences with small raw error (04, 07) gain little or lose.

**Q. Does it need LiDAR, a camera, or a GPU?**
None of them. The input is a sequence of 2D poses. The paper mentions wheel-IMU odometry as a possible source but tests only LiDAR and visual backends. The whole corrector is Python on one CPU and takes 19.5 ms per pose.

**Q. Can I feed the corrected poses to a controller?**
Not directly. Each accepted correction moves the pose discontinuously. For control or local planning the authors recommend an extra smoothing stage. A common pattern, which is our suggestion and not the paper's, is to keep the controller on raw odometry and use the correction only as the slowly varying transform between the map and odometry frames.

**Q. What would I need to run it somewhere else?**
An OSM extract of the area, the Overpass, CommonRoad and Lanelet2 tool chain to turn it into centerlines, the released Python code, a start pose in the map frame, and a parameter sweep for your odometry source, since the paper tunes five parameters per backend.

## Practical lens

**Where it fits a parking stack.** This is a method for the road part of the drive, not for the garage. On roads among buildings, where GNSS can be unreliable near buildings, it could bound the drift of a LiDAR or visual odometry at almost no cost, since it only needs poses. There is also a link to global planning that visits parking roads with the Rural Postman Problem (ITSC 2019): that kind of planner already needs a graph of the roads to be driven, and a road graph with directions is exactly the prior this corrector consumes. One map could serve both.

**What would break on a real car.**

- **Indoor garages.** OSM has no lane centerlines for garage aisles, and without GNSS there is no start pose in the map frame. The centerline map would have to be drawn by hand and the pose initialized some other way.
- **Parking maneuvers.** The method assumes the car follows a lane in its driving direction. During a parking maneuver the car leaves the aisle centerline, reverses, and turns sharply. The direction test (cosine ≥ 0.95) would reject most of those poses, which at least means corrections stop rather than go wrong.
- **Parallel aisles.** Parking aisles run in parallel a few metres apart with the same direction. Once sideways drift is comparable to half the aisle spacing, the nearest valid lane is the wrong aisle, and nothing in the method can tell.
- **Accuracy.** The best results are around 1 m on KITTI. That bounds drift on a road but is far from what a parking planner needs.
- **Jumps.** A discontinuous pose is a problem for a tracking controller in a narrow space.

**What you could try in a week.** Take one outdoor log with a loop of a few kilometres, run KISS-ICP, export OSM for the area, and run the released code. Measure APE-2D against a GNSS/RTK reference if one is available. Then repeat with a hand-drawn centerline graph of an outdoor parking lot, with the direction test relaxed for two-way aisles, to see how quickly parallel-aisle ambiguity appears. Log how often the correction makes the pose worse, which the paper reports only through one sequence.

**Paper opportunity.** Two gaps are visible. First, the correction is applied as a jump, while the natural form is a soft constraint: a "pose lies near a centerline, sideways only" factor in a sliding-window smoother, weighted by how much the odometry is trusted, would avoid both the jumps and the "worse than raw" case of sequence 07. Second, the authors themselves point to camera lane detection as a complement. An AVM camera sees lane and parking-line markings directly, so the assumption "the car is on the centerline" could be replaced by a measured offset to the marking. A centerline prior combined with marking-based sideways measurements, evaluated in a parking lot, would connect this idea to AVM-based SLAM.

## Key terms

- **Drift**: the unbounded growth of position error when small motion estimates are chained together.
- **Lane centerline**: the line midway between the two boundaries of a lane; here derived by Lanelet2 from OSM roads.
- **SE(2)**: the set of rigid motions in the plane, a rotation plus a 2D shift.
- **Normal shooting**: finding a match by intersecting the line perpendicular to the direction of travel with a map segment.
- **Direction test**: accepting a lane only if the cosine between lane direction and travel direction is at least τ = 0.95.
- **Trimmed ICP**: ICP that discards a fixed fraction (here 10%) of the pairs with the largest residuals before fitting.
- **Accumulated correction (ΔT_acc)**: the product of all accepted transforms, applied to every incoming odometry pose.
- **APE-2D (no alignment)**: mean horizontal distance between estimated and ground-truth positions, measured in the map frame without aligning the trajectories first.
