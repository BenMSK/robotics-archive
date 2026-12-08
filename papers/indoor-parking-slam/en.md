> **TL;DR** This paper builds a map of an underground parking lot in which every parking slot is its own object, using only cameras, an IMU and wheel encoders. The trick is to put the slots into the SLAM factor graph and tie them together with two rules a garage obeys: neighbouring slots touch edge to edge, and rows are parallel or perpendicular to each other. On two real garages (379 m and 438 m drives) the trajectory error is 1.8 m and 2.3 m, against 4.3 m and 6.4 m for the best open-source baseline. A second, lighter system then localizes in the saved map on later visits.

| At a glance | |
|---|---|
| **Task** | Map an indoor parking lot slot by slot on the first visit (GCSLAM), then localize in that map on later visits (SF-Loc) |
| **Input → output** | 4 surround-view fisheye cameras + front camera + IMU + wheel encoder → 3-DoF car pose and a global map of slots and ground markings |
| **Core idea** | Slots are nodes in the factor graph; "adjacent slots share an edge" and "slots follow one global direction" become error terms, and slots seen too rarely are deleted |
| **Tested on** | Two underground lots of about 100 m × 80 m, drives of 379 m and 438 m, on an NVIDIA Jetson AGX Xavier |
| **Headline result** | ATE RMSE 1.846 m / 2.286 m, vs 4.342 m / 6.387 m for Ground-Fusion and 4.926 m / 12.04 m for the VIW odometry it starts from |
| **Code** | Not released; the paper gives no link |

## Why this paper

This is the autonomous-parking localization problem, stated almost word for word. A car enters an underground garage. GNSS is gone. The pillars, the lamps and the painted lines look the same in every aisle, so feature-based visual SLAM either loses track or matches the wrong place. The product constraint is "cameras, IMU and wheel encoders only", because that is what a production car has.

What the car needs is not a generic point cloud. For automated valet parking (AVP) it needs a map that says "slot 37 is here, facing this way, and it is 2.5 m wide", because that is what a parking planner takes as its goal. The paper builds exactly that kind of map and shows what happens to it when the odometry drifts over a few hundred metres: rows of slots bend, neighbouring slots overlap or drift apart, and false detections leave ghost slots.

You will get three things from this post: a clear picture of how to put parking slots into a factor graph, the four error terms and what each one buys, and an honest reading of numbers that look good in the tables but are still far from "park within 10 cm".

## Before you read

- **Factor graph.** A way of writing an estimation problem as a graph. **Nodes** are the unknowns (here: car poses and slot positions). **Edges**, also called factors or error terms, are measurements that say how the unknowns should relate ("pose 2 is 0.5 m ahead of pose 1"). The optimizer moves all nodes at once until the sum of squared errors is as small as possible. Adding a new kind of knowledge means adding a new kind of edge.
- **BEV image from surround-view cameras.** Four fisheye cameras look down and outward. With known calibration and the assumption that the ground is flat, their images are warped into one top-down picture, the bird's-eye view (BEV), also called an around-view monitor (AVM) image. Painted lines keep their true shape in it, which is why parking perception likes it. Anything that is not on the flat ground (a speed bump, a tilted car body) is drawn in the wrong place.
- **Odometry and drift.** Odometry adds up small motions from wheels, IMU and camera. Each step has a small error and the errors add up, so after 400 m the estimated position can be several metres off and, worse for a map, the heading can be a few degrees off. A heading error turns a straight row of slots into a slanted one.
- **3-DoF pose.** The paper assumes a flat garage floor, so a car pose is only (x, y, θ): position on the floor and heading. This is the group SE(2). A relative motion between two poses is written T_a⁻¹ · T_b, "pose b as seen from pose a".
- **ICP (iterative closest point).** A way to align two point sets: pair every point with its nearest point in the other set, compute the rigid motion that best overlays the pairs, repeat until nothing changes. It needs a good initial guess and enough structure in the points. *Semantic* ICP only pairs points of the same class (a slot-line point with a slot-line point).

## The problem

Generic visual SLAM does badly in garages, and the earlier parking-specific systems each leave a gap. This is how the paper describes them.

| Approach | How it works | Where it falls short (per the paper) |
|---|---|---|
| ORB-SLAM, DSO, VINS-Mono, DM-VIO and similar | Track image features or photometric patches, optionally with an IMU | Few distinctive features and difficult lighting indoors; a single camera cannot recover scale |
| AVP-SLAM | Segments ground markings in the BEV image, accumulates them as a semantic point cloud, localizes by registering against it | The map is only a point cloud. Slots are not stored one by one, so there is no position or angle per slot |
| Zhao et al. | Detects slot entry points and uses them with odometry as localization factors | No overall slot map is maintained; the map only assists localization |
| VISSLAM, MOFISSLAM | Adds constraints between slots and a slot management step (MOFISSLAM adds sliding-window optimization) | Sensitive to perception noise; in large lots the map shows misalignment and distortion |

The paper adds two general complaints. First, earlier systems were tested in simple scenes with only a few rows of slots, while a real lot is dense and needs a long drive. Second, none of them handles noisy or false slot detections well, and a wrong slot in the map hurts both the map and the localization that uses it.

So the target is a system that (a) keeps the map straight over a long drive in a repetitive garage, (b) stores each slot as an object with position and direction, and (c) survives a noisy detector.

## Key idea

A garage is not an arbitrary scene. It is built on a grid. The paper turns that into mathematics in three ways.

1. **Slots are variables.** Each slot is a node in the factor graph, next to the car poses. Observing the same slot from several poses ties those poses together, the way landmarks do in any SLAM system.
2. **Slots constrain each other.** Two slots seen side by side must touch with no gap or overlap (the Adjacent Error Term), and the line between them must be parallel or perpendicular to one global direction fixed at the start of the drive (the Global Vertical Error Term).
3. **A slot must earn its place.** A new detection becomes a "stable" map slot only after it has been seen in at least 10 keyframes, and it is deleted if that has not happened by 31 keyframes after its creation. Every observation is weighted by how trustworthy it is.

**An analogy.** Think of laying floor tiles along a chalk line. You snap a chalk line once at the start of the job, when nothing has gone wrong yet. Every new tile must sit flush against its neighbour, and every row must follow the chalk line or cross it at a right angle. Without these two habits, a tiny angle error in each tile adds up, and after twenty tiles the row is curving across the room. That curving row is what Figure 7 shows for the baseline.

| | Before (per the paper) | This paper |
|---|---|---|
| Map content | Semantic point cloud, or slots without global constraints | Every slot is a node with a 3-DoF pose |
| What fights drift | Odometry plus registration against the map being built | Slot observations, slot-to-slot adjacency, one global direction |
| False detections | Go into the map | Filtered by observation count |
| Later visits | Same pipeline, or pure registration | A separate, lighter factor graph: odometry + semantic ICP every 10 frames |

## How it works

```flow
1. Sense and run odometry | Four fisheye images become one BEV image; a visual-inertial-wheel odometry (VIW) gives a first pose for each keyframe.
2. Perceive the BEV image | One network outputs ground-marking segmentation and slot entry edges (two endpoints and a direction).
3. Associate and filter slots | Each detection is matched to the nearest map slot, created as new, or discarded; slots seen too rarely are deleted.
4. Optimize the factor graph | Pose nodes and slot nodes, tied by odometry, registration, adjacent and global vertical error terms.
5. Update the slots | After poses move, every slot is recomputed as a weighted average of its observations.
6. Localize on later visits | SF-Loc aligns the current BEV points to a 30 m × 30 m piece of the saved map and fuses that with odometry.
```

![Figure 2. The whole system. Left (pink box): Global Slot Management turns fisheye images into a BEV image, runs BEV perception, then associates and updates slots. Middle: the GCSLAM factor graph takes the odometry term and the semantic terms and outputs the pose and the global map. Right (green box): SF-Loc crops a local map, aligns the current frame to it with semantic ICP, and fuses the ICP term with the odometry term in a second factor graph. (From the paper.)](fig2.jpg)

In Figure 2, follow the blue arrows: they carry semantic information from perception into the map. The two green boxes are the two factor graphs. GCSLAM (first visit) and SF-Loc (later visits) never run at the same time.

### Step 1: Sense and run odometry

![Figure 1. Top left: the car with its sensors (1: four surround-view fisheye cameras, 2: front camera, 3: IMU, 4: wheel encoders). Top right: a finished global map, with slots as cyan rectangles and the driven path as a green line. Bottom: the four fisheye images and the BEV perception output, the front camera view, and the IMU and wheel encoder. (From the paper.)](fig1.jpg)

The sensor set is shown in Figure 1.

| Sensor | Rate | Resolution |
|---|---|---|
| 4 surround-view fisheye cameras | 30 Hz | 960 × 540 each |
| Front-view camera | 30 Hz | 1920 × 1080 |
| IMU | 200 Hz | |
| Wheel encoder | 400 Hz | |

The test car also carries a LiDAR, but only to produce ground truth. All sensors are calibrated offline, and everything runs on an NVIDIA Jetson AGX Xavier.

The odometry module is VIW-Fusion, an open-source visual-inertial-wheel odometry. It runs in its own thread and is **loosely coupled**: GCSLAM only consumes its pose output, so it can be swapped for another odometry. This matters for reading the results, because VIW alone is also one of the baselines.

A **keyframe** is created whenever the car has moved a certain distance according to odometry. The paper does not give that distance.

### Step 2: Perceive the BEV image

The four fisheye images are stitched into a BEV image. A multi-task network (the paper says it is based on PP-LiteSeg, YOLOX and Ultralytics YOLO) has one shared backbone and two heads:

- **Semantic segmentation** of ground markings (lines, arrows and so on, visible as coloured pixels in Figure 1).
- **Slot detection**: for each visible slot, the two endpoints of its **entry edge** (the open side facing the aisle) and its direction, in pixel coordinates.

Why the entry edge and not the whole rectangle? Our reading: in a garage full of parked cars, the entry edge is the part of a slot that stays visible from the aisle. The paper does not argue this point; it simply defines a slot by the midpoint of its entry edge.

The paper gives no accuracy numbers for this network and no training details. Everything downstream is designed around the fact that it makes mistakes.

### Step 3: Associate and filter slots

**From pixels to the world.** For keyframe i, the system first needs a current best pose. It takes the last optimized pose and adds the motion that odometry has measured since then:

```
T_i = T_node(i−1) · T_odo(i−1)⁻¹ · T_odo(i)
```

`T_node(i−1)` is the optimized pose of the previous keyframe, and `T_odo(i−1)⁻¹ · T_odo(i)` is the step from i−1 to i according to odometry. In words: trust the optimizer for where we were, trust odometry only for the last small step. Example: the optimizer says the previous keyframe was at x = 10.0 m; raw odometry says 10.4 m then and 10.9 m now; the new pose is 10.0 + 0.5 = 10.5 m, not 10.9 m.

With T_i and the virtual intrinsics K of the BEV image, the midpoint of the detected entry edge is moved into world coordinates. Call it `S_obs`.

**Three outcomes.** A kd-tree (a search structure for nearest-neighbour queries) returns the map slot nearest to `S_obs`. The distance d between the two midpoints decides what happens.

![Figure 4. What happens to a new slot observation S_obs (blue) given its nearest map slot S_k (green). (a) Almost on top of it: the same slot. (b) A full slot away: a new slot. (c) Half overlapping: impossible in a real lot, so it is a false detection. (d) Two slots S_p and S_k are adjacent; the yellow arrows w_p and w_k are their entry edges and the red arrow is the vector between their midpoints. (From the paper.)](fig4.jpg)

| Distance d to nearest map slot | Decision | Why it makes sense |
|---|---|---|
| d ≤ 1 | Associate with that slot | It is the same slot seen again |
| 1 < d < 2 | Discard as a false detection | Two real slots cannot half overlap (Figure 4c) |
| d ≥ 2 | Create a new map slot | It is about one slot width away or more |

Figure 4 gives these numbers without a unit. They are metres by context, since the adjacency threshold in the text is 2.5 m. The "why" column is our reading of Figure 4; the paper only shows the pictures.

**The unstable-slot filter.** A newly created slot starts as *unstable*. Two counters are kept for each unstable slot k: `c_E`, the number of keyframes since it was created, and `c_O`, the number of keyframes in which it was observed. At every keyframe:

```
for each unstable slot k:
    c_E ← c_E + 1
    if slot k was observed in this keyframe:  c_O ← c_O + 1
    if c_O > 9:        mark slot k as stable
    else if c_E > 30:  delete slot k
```

In words: a slot must be seen in at least 10 keyframes, and it has 31 keyframes to do so. A real slot is seen again and again as the car drives past it. A detector hallucination shows up once or twice and is gone. Example: a ghost slot detected in keyframes 1, 2 and 5 has c_O = 3 when c_E reaches 31, so it is deleted. A real slot seen in 10 of its first 12 keyframes becomes stable at keyframe 12. The paper says the thresholds come from "comprehensive experimental data" and does not show that data.

### Step 4: Optimize the semantic-constrained factor graph

![Figure 3. The GCSLAM factor graph. Orange circles T are car poses, green circles S are slots. Blue squares: odometry between consecutive poses. Dark green squares: a pose observed a slot (registration). Light green squares: two slots are adjacent. Yellow squares: the global vertical term on the same pair of slots. The grey prior factor pins the first pose. (From the paper.)](fig3.jpg)

Figure 3 shows the graph. There are two kinds of nodes.

- **Pose node** `T_node(i)`: the 3-DoF pose (x, y, θ) of keyframe i in the world, initialized from odometry.
- **Slot node** `S_k`: the 3-DoF pose of the midpoint of slot k's entry edge in the world.

A prior factor fixes the first pose. Four kinds of edges do the work.

**1. Odometry Error Term (OET)**, between two pose nodes i and j:

```
E_odo(i, j) = [ T_node(i)⁻¹ · T_node(j) ]  −  [ T_odo(i)⁻¹ · T_odo(j) ]
```

In words: the relative motion between the two optimized poses should equal the relative motion odometry measured. This keeps the trajectory locally smooth. Note that the paper prints the first bracket as `T_node(i)⁻¹ · T_node(j)⁻¹`; we read the second inverse as a typo, because only the form above compares like with like.

**2. Registration Error Term (RET)**, between pose i and slot k:

```
E_reg(k, i) = T_i · O(i, k)  −  S_k
```

`O(i, k)` is where slot k's midpoint was seen in the car frame of keyframe i. In words: if I put that observation into the world using the car pose, it should land on the slot node. This is the standard landmark factor. Because one slot is seen from many poses, it pulls those poses into agreement. Example: the car pose says the observation lands at (20.3, 5.1) and the slot node sits at (20.0, 5.0); the residual (0.3, 0.1) pushes the pose back and the slot forward until they meet.

**3. Adjacent Error Term (AET)**, between two slots k and p. When a keyframe arrives, every pair of slots observed in it is checked. If the distance between the two observations is under 2.5 m, the slots are neighbours. (Figure 4's caption says "adjacent if 2 ≤ d ≤ 2.5", slightly narrower than the text's "less than 2.5 m".)

```
E_adj(k, p) = (w_k + w_p) / 2  −  [ S_k(x, y) − S_p(x, y) ]
```

`w_k` is the entry-edge vector of slot k (the yellow arrow in Figure 4d: its length is the slot width, its direction runs along the row). In words: the step from one slot's midpoint to the next must equal one average slot width, pointing along the entry edges. If the step is longer there is a gap; if shorter the slots overlap; if it points elsewhere the slots are skewed. Example: both entry edges are (2.5, 0), so the expected step is (2.5, 0). The map currently has the midpoints (2.62, 0.10) apart. The residual is (2.5, 0) − (2.62, 0.10) = (−0.12, −0.10): close a 12 cm gap and remove a 10 cm sideways offset.

**4. Global Vertical Error Term (GVET)**, on the same adjacent pairs. First a **global slot direction** `d_global` is defined as the average entry-edge vector of the first five slots observed. The first five are used because, in the paper's words, SLAM is relatively accurate at the beginning, with no accumulated drift.

```
E_vert(k, p) = min(  | [S_k(x, y) − S_p(x, y)] · d_global | ,
                     | [S_k(x, y) − S_p(x, y)] · d_global⊥ |  )
```

`d_global⊥` is `d_global` rotated by 90°, and `·` is the dot product. In words: the vector between two neighbouring slots should be either exactly along the global direction or exactly across it. A dot product with the perpendicular is zero when two vectors are parallel, so one of the two values is zero for a correctly oriented pair, and `min` picks whichever case applies. Example, taking `d_global` = (1, 0) for simplicity (the paper does not say whether it is normalized): a pair with midpoint step (2.5, 0.2) gives |2.5| and |0.2|, so the error is 0.2 and the optimizer rotates the pair until the 0.2 is gone. A pair in a row at right angles, with step (0.1, 2.5), gives 0.1 from the other branch.

Why only adjacent pairs? The paper notes that some lots have inclined slots that are not parallel to the rest, and that such slots tend to be isolated, so a global rule on every slot would be wrong.

The division of labour, in the paper's words: GVET "significantly mitigates issues such as tilting and twisting during long-distance straight driving", and AET "effectively corrects the accumulated drift of odometry".

The paper does not give the noise weights of the four terms, the optimizer or library, or whether the graph is optimized in full or in a window.

### Step 5: Update the slots

Each time the optimizer moves the poses, the slot positions that were computed from those poses are stale. So each slot is kept as a weighted average of its observations, and every observation i of slot k gets a weight made of three parts.

- `conf_bev`: the detection confidence from the perception network.
- `dist_IC`: the distance from the slot to the image centre in pixels. The paper explains that a slot nearer the centre is nearer the camera and seen more clearly.
- `w_rp`: an angle weight for moments when the flat-ground assumption fails, such as driving over a speed bump:

```
w_rp = exp( −10 · (|roll| + |pitch|) / 2 )
```

In words: the more the car is tilted, the less this BEV image can be trusted. On flat ground w_rp = 1. With an average tilt of 0.04 rad (about 2.3°), w_rp = exp(−0.4) ≈ 0.67. The paper does not state the unit; radians are our assumption, since degrees would make the weight vanish at 1°. It also does not say where roll and pitch come from; presumably the odometry, since the graph itself is 3-DoF.

The three parts are combined with weights the paper says were found experimentally:

```
w(i, k) = 0.2 · conf_bev + 0.5 · dist_IC + 0.3 · w_rp
```

As printed, a *larger* distance from the image centre *raises* the weight, which contradicts the explanation above it. Our reading is that `dist_IC` here is a score that has already been inverted and normalized (near the centre → close to 1), but the paper does not say so.

The slot and its running weight are then updated:

```
S_k′ = [ S_k · w_k · (c_O − 1) + S_obs · w(i, k) ]  /  [ w_k · (c_O − 1) + w(i, k) ]
w_k′ = [ w_k · (c_O − 1) + w(i, k) ]  /  c_O
```

In words: a weighted average of the old estimate (which stands for the c_O − 1 earlier observations with mean weight w_k) and the new observation. Example: a slot at x = 12.00 m from 3 earlier observations with mean weight 0.8, plus a new one at 12.10 m with weight 0.4 because it was seen at the image edge. The new x is (12.00 · 2.4 + 12.10 · 0.4) / 2.8 ≈ 12.014 m. The far-off observation moves the slot by 1.4 cm instead of the 2.5 cm a plain average would give. The new mean weight is 2.8 / 4 = 0.7.

At the end of the drive, the slots and the other semantic information are converted into point clouds and saved as the global map.

### Step 6: Localize on later visits with SF-Loc

Once a lot has a map, GCSLAM is switched off and SF-Loc takes over. It no longer estimates slots, only poses.

![Figure 5. The SF-Loc factor graph. Only pose nodes remain. Blue squares are odometry terms between consecutive poses. Green squares are ICP terms: each one attaches a single pose to the absolute pose found by semantic ICP. Not every pose has one (T2 does not). (From the paper.)](fig5.jpg)

**Semantic ICP.** A 30 m × 30 m local map is cut out of the global map around the previous pose. The current BEV segmentation is turned into a point cloud. For every current point, a kd-tree finds the nearest map point *with the same semantic label*, the rigid transform that best aligns the pairs is computed, and this repeats until convergence. The result is an absolute pose `T_ICP(i)` in the map.

**The graph** (Figure 5) has pose nodes, the same OET as before, and a unary ICP term:

```
E_ICP(i) = T_ICP(i) − T_node(i)
```

In words: this pose should be where the map registration says it is. "Unary" means the edge touches one node only, like a GNSS fix would outdoors.

**Two safeguards.** The paper says unary edges are strong constraints and segmentation is noisy, so it limits their influence:

- An ICP term is added only **every 10 frames**.
- **Jump detection**: if the ICP result is more than **2 m** from the previous ICP result, it is judged inaccurate and no term is added for that frame.

The roles are complementary: ICP corrects the slow drift of odometry, and odometry smooths over the sudden jumps of ICP.

## Worked example

**Part 1. One keyframe in an aisle.** Toy numbers for illustration, not from the paper. The car drives along a row of slots that are 2.5 m wide. The map already contains slots A and B, both stable.

| What happens at this keyframe | Result |
|---|---|
| Pose prediction: last optimized x = 10.0 m, odometry step 0.5 m | T_i at x = 10.5 m |
| Detection 1 lands 0.3 m from slot B | d ≤ 1: associated with B, c_O of B goes up, B is re-averaged (Step 5) |
| Detection 2 lands 2.45 m from B, the nearest slot | d ≥ 2: new unstable slot C, c_E = 1, c_O = 1 |
| Detection 3 (a reflection on the wet floor) lands 1.4 m from A | 1 < d < 2: discarded |
| B and C were observed 2.45 m apart in this frame | Under 2.5 m: adjacent. An AET and a GVET are added between B and C |
| Optimization | AET pulls C to exactly one slot width from B; GVET keeps the B→C step on the global direction; RETs pull the pose so both observations fit |
| Nine keyframes later C has c_O = 10 | C becomes stable |

Had detection 3 landed 2.2 m from every slot instead, it would have become an unstable slot, been seen perhaps twice more, and been deleted at c_E = 31.

**Part 2. The real maps.** Figure 7 shows the paper's own before-and-after on both garages.

![Figure 7. Global maps of the two garages. Left column: GCSLAM. Right column: MOFISSLAM*, the authors' own re-implementation with wheel constraints added. Top row: Dataset 1 (square loop). Bottom row: Dataset 2 (free drive). Cyan rectangles are slots. Look at the bottom right: the rows fan out and the whole map is rotated and squeezed; on the left the same rows are straight and at right angles. (From the paper.)](fig7.jpg)

- **Dataset 1** is a square loop of 379 m that returns to the start. In the MOFISSLAM\* map the left and right columns of slots lean and the rows are not parallel. In the GCSLAM map all four sides are straight.
- **Dataset 2** is a 438 m free drive that does not return to the start. Here the baseline map is visibly twisted: rows that should be parallel fan out, and slots pile up in the middle. This is heading drift made visible. The GCSLAM map keeps a rectangular layout.

The matching numbers are in the mapping table below: on Dataset 2 the adjacent error falls from 4.279 cm to 0.776 cm.

## Results

**Setup.** Two underground lots of about 100 m × 80 m, recorded with the authors' own car (Figure 6). Ground truth comes from LeGO-LOAM, a LiDAR odometry, because there is no GNSS underground. The earlier parking SLAM systems are not open source, so tracking is compared against general open-source systems: DM-VIO (visual-inertial), ORB-SLAM3, VIW (the visual-inertial-wheel odometry that GCSLAM itself uses as input) and Ground-Fusion (a ground-vehicle SLAM with wheel fusion). The paper says learning-based SLAM was left out because the Jetson could not run it.

![Figure 6. Left: the test car, with the LiDAR on the roof used only for ground truth. Right: the garage as the front camera sees it, with identical pillars and reflective floor; the inset shows where the front camera is mounted. (From the paper.)](fig6.jpg)

**Metrics.** *ATE RMSE* is the root-mean-square position error of the whole trajectory against ground truth, in metres. *NEES* in this paper means RMSE divided by trajectory length, as a percentage, so it is a drift rate. (Elsewhere NEES usually means a covariance consistency test; that is not what is meant here.)

**Tracking on the first visit (paper's Table I)**

| Method | Dataset 1 (379 m): RMSE m / NEES % | Dataset 2 (438 m): RMSE m / NEES % |
|---|---|---|
| DM-VIO | fail | fail |
| ORB-SLAM3 | 13.130 / 3.462 | fail |
| VIW | 4.926 / 1.299 | 12.04 / 2.747 |
| Ground-Fusion | 4.342 / 1.145 | 6.387 / 1.457 |
| **GCSLAM** | **1.846 / 0.487** | **2.286 / 0.522** |

**Mapping (paper's Table II).** *Slot Width Error (SWE)* is the difference between the average slot width in the map and the real slot width. *Adjacent Error (AE)* is listed as a metric but not defined in the text; by its name it measures the gap or overlap between neighbouring slots.

| Method | Dataset 1: SWE cm / AE cm | Dataset 2: SWE cm / AE cm |
|---|---|---|
| MOFISSLAM\* | 0.703 / 4.224 | 1.729 / 4.279 |
| **GCSLAM** | **0.044 / 2.146** | **0.492 / 0.776** |

**Localization in the saved map (paper's Table III).** Here the ground truth is the GCSLAM trajectory, not LiDAR.

| Method | Dataset 1: RMSE m / NEES % | Dataset 2: RMSE m / NEES % |
|---|---|---|
| ICP (no semantics) | 2.593 / 0.688 | fail |
| Semantic ICP | 2.055 / 0.545 | 2.124 / 0.498 |
| **SF-Loc** | **2.013 / 0.534** | **1.925 / 0.451** |

**Ablation (qualitative only).**

![Figure 8. Each column removes one module; top row without it, bottom row with it. (a) Without the Adjacent Error Term, slots overlap and lean against each other. (b) Without the unstable-slot filter, extra overlapping slots appear. (c) Without the Global Vertical Error Term, a long row slowly tilts and splits into two slanted rows. (From the paper.)](fig8.jpg)

How to read these numbers:

- **The fair comparison is GCSLAM against VIW.** GCSLAM takes VIW poses and adds the slot graph on top. That step cuts the error from 4.926 m to 1.846 m (63% lower) on Dataset 1 and from 12.04 m to 2.286 m (81% lower) on Dataset 2. This is what the semantic constraints buy.
- **Against the best other system**, Ground-Fusion, the error is 57% and 64% lower.
- **DM-VIO fails on both and ORB-SLAM3 on one.** The paper explains DM-VIO's failure by the missing wheel encoder: indoors the cameras are unreliable, while wheels are accurate on a flat floor with little slip.
- **A naming slip.** The text lists ORB-SLAM2 among the baselines, but Table I and the discussion say ORB-SLAM3.
- **The AVP-SLAM comparison is indirect.** The paper sets its 0.487% against the 1.33% that AVP-SLAM reported, but that number comes from AVP-SLAM's own paper and a different garage.
- **Mapping numbers are in centimetres and small.** An average slot width off by 0.044 cm says the map's *scale* is right. It does not say every slot is within a millimetre; individual slots can be off in both directions and still average out.
- **SF-Loc's gain over semantic ICP is modest**: 2.055 → 2.013 m (2%) and 2.124 → 1.925 m (9%). The big step is from plain ICP to semantic ICP, which turns a failure on Dataset 2 into 2.124 m. The paper attributes plain ICP's failure to non-convergence in sparse parts of the map.
- **A small arithmetic mismatch.** Dividing the Table III RMSE values by 379 m and 438 m does not give the printed NEES values (for example 1.925 / 438 = 0.44%, printed 0.451%). The printed values fit lengths of roughly 377 m and 427 m, so the localization runs seem to cover a slightly different length. The paper does not explain this.
- **The ablation has no numbers.** Figure 8 shows clearly what each module does to the map, but there is no table of ATE or AE with one term removed.

## Limitations

The paper has no limitations section. These are ours.

- **Metre-level, not parking-level.** An RMSE of 1.8–2.3 m is good against the baselines, but a car needs roughly a tenth of that to enter a slot. The same holds for SF-Loc's 2 m.
- **The ground truth is itself an odometry.** LeGO-LOAM also drifts in a garage. The paper does not say how accurate it is or whether its loop closure was on.
- **SF-Loc is graded against GCSLAM.** With the GCSLAM trajectory as ground truth, and no statement on whether localization used a separate drive, Table III measures agreement with the mapping run more than accuracy in the world. A 2 m disagreement with the trajectory that built the map is surprisingly large and is not discussed.
- **No explicit loop closure.** Nothing in the method detects that the car is back at a known place. "Globally consistent" comes from the slot constraints. Re-observing an old slot only helps if drift is under 1 m; between 1 m and 2 m the observation is thrown away, and above 2 m a duplicate slot is created (our reading of the association rule).
- **Two garages, two drives.** Both lots are about the same size, there is one run each, and there is no repeat with a different lighting or occupancy.
- **Hand-set thresholds.** 1 m, 2 m, 2.5 m, 10 observations, 31 keyframes, the 0.2 / 0.5 / 0.3 weights and the factor 10 in the angle weight are all tuned by hand, and tied to this lot's slot size and this detector.
- **Flat, single-floor world.** Poses are 3-DoF. Ramps between floors and multi-level maps are outside the model.
- **Layout assumption.** GVET assumes rows are parallel or perpendicular to the first five slots. A lot with curved rows or two wings at an odd angle would be pulled the wrong way.
- **Missing details.** No factor weights, no optimizer, no keyframe spacing, no perception accuracy, and no timing numbers behind the "real-time" claim. No code.

## Questions you might have

**Q. What makes the map "globally consistent" if there is no loop closure?**
The paper uses the phrase for a map whose slots are aligned and undistorted across the whole lot. It gets there through the AET and GVET, which act on every adjacent pair of slots, with the global direction as a shared reference for heading. That fixes the *shape* of the map: rows stay straight and at right angles. It does not by itself remove a position error along an aisle, which is one reason the remaining error is still around 2 m. This is our reading; the paper does not separate the two kinds of error.

**Q. Why does a direction taken from only five slots help so much?**
Because heading drift is what bends maps. A 2° heading error is harmless locally but moves a point 3.5 m sideways after 100 m. The global direction is measured once, at the start, when the paper argues drift has not yet accumulated, and every adjacent pair is then compared with it. In effect it is a compass for the map, made out of paint. The risk is equally clear: if those first five slots are poorly detected, the whole map inherits the error.

**Q. Why discard an observation that is 1–2 m from a known slot instead of using it?**
With slots around 2.5 m wide, a detection whose midpoint is 1.5 m from the nearest slot's midpoint would overlap that slot by almost half (Figure 4c). No real slot can be there, so either the detector or the current pose is wrong, and neither should enter the map. The cost is that when the pose has drifted by 1–2 m, correct detections are discarded too.

**Q. Why are GCSLAM and SF-Loc two separate systems?**
Mapping and localization have different unknowns. On the first visit the slots are unknown, so they must be nodes. On later visits the map is fixed, so the graph only needs poses, with registration against the map as an absolute measurement. The paper says the second system is typically more accurate and faster because it uses prior knowledge of the scene. It does not report the speed of either.

**Q. Why add ICP results only every 10 frames, when more measurements should help?**
A unary edge pins a pose to an absolute position, so a wrong one drags the trajectory with it, and semantic segmentation is noisy. Using ICP sparsely, and rejecting results that jump more than 2 m, lets odometry carry the short-term motion while ICP removes long-term drift. The trade-off was not studied: there is no experiment with other intervals.

**Q. What would I need to reimplement this?**
A calibrated surround-view rig with BEV stitching, a network that outputs ground-marking segmentation and slot entry edges, any odometry that gives a pose per keyframe, and a factor-graph library. The four error terms and the slot bookkeeping are simple to code from this post. What you would have to find yourself are the noise weights for each term, the keyframe spacing, and the real definition of `dist_IC`.

**Q. Does it work when the lot is full of parked cars?**
The test images show occupied slots, and the method uses only the entry edge of a slot, which is the part a parked car leaves visible. But the paper does not report occupancy or split the results by it, so there is no direct evidence.

## Practical lens

**Where it fits a parking stack.** This is the mapping and localization layer under an AVP planner, with the sensor set of a production car. Its output is the thing a parking planner needs as input: a target-tree planner such as TargetTree-RRT\* (T-ASE 2022) builds its target tree backwards from a goal pose, and that goal pose is a slot's position and direction in a map. A map that stores "slot k: midpoint, direction, width" could feed it directly, and a Rural Postman tour over parking roads could be the drive that builds the map on the first visit. It also sits next to AVM visual SLAM with weighted GICP (Sensors 2023). There, as its title says, AVM distortion error is handled with weighted GICP at the point level. Here distortion is handled at the slot level, with a weight from image-centre distance and roll/pitch. The two are the same concern at two scales and could be combined.

**What would break on a real car.**

- **Accuracy for the last metre.** 1.8–2.3 m RMSE gets the car to the right aisle, not into the slot. The final approach would still have to rely on direct slot detection relative to the car, not on the map pose.
- **No loop closure.** In real garages the car circles the same aisles. Without a place-recognition step, a drift above 2 m when returning creates duplicate slots. Repetitive pillars and lines are exactly where this needs care.
- **Ramps and several floors.** A 3-DoF, single-plane map cannot represent B1 and B2. The angle weight only *down-weights* observations on a slope; it does not model them.
- **Slot sizes.** The 2–2.5 m adjacency window is tied to one slot width. A wider slot (accessible or family slots) next to a normal one falls outside the window and gets no AET or GVET.
- **Worn paint and wet floors.** Everything depends on the BEV detector, whose accuracy the paper never reports.
- **Dynamic objects.** Moving cars and pedestrians are not mentioned. They matter less for ground markings than for image features, but they occlude the markings.

**What you could try in a week.** Take a garage log with AVM images, wheel odometry and LiDAR ground truth. Run an existing slot detector, then build a small pose graph with a factor-graph library: odometry factors, slot registration factors, and the AET and GVET as written above. Report ATE plus slot width error and adjacent error for four settings: odometry only, + RET, + AET, + GVET. That gives the numeric ablation this paper lacks. Then check how wrong `d_global` becomes if the first five slots are noisy.

**Paper opportunity.** Three gaps stand out. (1) **Slot-level loop closure in a repetitive lot**: associating a re-observed row of slots after several metres of drift, where nearest-neighbour matching fails and a neighbouring row looks identical. Robust or certifiable association over slot patterns would be a real contribution. (2) **A principled observation model for AVM slots**: replace the hand-tuned 0.2 / 0.5 / 0.3 weights with a covariance derived from the BEV projection geometry, which is where weighted-GICP-style distortion weighting applies. (3) **Map error that a planner can tolerate**: measure how slot-map error (SWE, AE, heading) turns into final parking error when a continuous-curvature planner uses the map as its goal. That connects SLAM and planning, and no paper in this line reports it.

## Key terms

- **AVP (automated valet parking)**: the car drives itself from the entrance of a lot to a slot and parks.
- **BEV / AVM image**: a top-down image stitched from surround-view fisheye cameras, valid for points on flat ground.
- **Entry edge**: the open side of a parking slot facing the aisle; the paper represents a slot by the midpoint and direction of this edge.
- **Slot node**: a factor-graph variable holding the 3-DoF pose of one slot's entry-edge midpoint.
- **RET (Registration Error Term)**: an observed slot, moved into the world by the car pose, should land on its slot node.
- **AET (Adjacent Error Term)**: the step between two neighbouring slots should equal one average entry-edge vector.
- **GVET (Global Vertical Error Term)**: the step between two neighbouring slots should be parallel or perpendicular to the global slot direction.
- **Semantic ICP**: ICP in which a point may only be paired with a point of the same semantic class.
