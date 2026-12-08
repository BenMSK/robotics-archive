> **TL;DR** SG-SLAM is a LiDAR-only SLAM system that keeps, next to the usual point cloud, a small graph of objects (parked vehicles, poles, tree trunks). The graph does three jobs: it recovers the pose when scan registration goes wrong, it detects loop closures, and it is itself a compact map. Given per-point semantic labels, the system runs online at more than 10 Hz on a CPU and reaches a mean ATE of 1.10 m on KITTI, 4.59 m on MulRAN and 0.43 m on Apollo. When 10 consecutive scans are dropped every 200, relocalization keeps the odometry error at 3.43% where the same odometry without it has 10.39%.

| At a glance | |
|---|---|
| **Task** | LiDAR-only SLAM that survives odometry failures and outputs a semantic map |
| **Input → output** | LiDAR scans with a semantic label per point (from an external segmentation network) → poses, a semantic point cloud map and an object-level graph map |
| **Core idea** | Make objects, not points, the unit of semantics. Match object nodes between the scan and the map to relocalize, close loops and keep the map free of duplicates; inside ICP use labels only as soft weights |
| **Tested on** | KITTI (11 sequences), MulRAN (9), Apollo (5 sequences, 6,600 scans); timing on an AMD Ryzen 3960X CPU |
| **Headline result** | Mean ATE 1.10 m on KITTI (next best 1.17 m), 4.59 m on MulRAN (next best 5.41 m), 0.43 m on Apollo (next best 0.55 m) |
| **Code** | Released: github.com/nubot-nudt/SG-SLAM |

## Why this paper

LiDAR odometry works by aligning each new scan to a map built from the previous ones. It is accurate as long as every alignment succeeds. But a real system sometimes loses a few scans (a busy processor, a sensor hiccup), and then the next alignment starts from a bad guess and may lock onto the wrong place. From that moment every later scan is added to the map in the wrong position, and a plain odometry pipeline has no way to notice or to repair it.

Semantic labels ("this point is a pole, that one is a car") look like the natural help. Earlier semantic SLAM systems used them point by point: two points may only be matched if their labels agree. That makes the system depend on the segmentation network being right. In a new city or with a different LiDAR, the network gets worse and the SLAM system gets worse with it.

This paper is worth reading for the way it uses semantics more carefully. Labels are grouped into *objects*, objects into a *graph*, and the graph is used where a coarse, robust description is exactly what is needed: finding the pose again without any initial guess. It is also an open-source system that builds on the simple KISS-ICP style of odometry, so it is a realistic starting point for experiments.

## Before you read

- **ICP odometry (the KISS-ICP style).** ICP (Iterative Closest Point) aligns a scan to a map. For every scan point it finds the nearest map point, computes the rigid motion that makes those pairs coincide as well as possible, applies it, and repeats until the correction is tiny. It only finds the right answer if it starts close to it. The starting guess usually comes from the **constant-velocity model**: assume the vehicle moved exactly as it did in the previous step.
- **Deskewing and voxel maps.** A spinning LiDAR needs about 0.1 s for one sweep, and the vehicle moves during that time, which bends the scan. Deskewing undoes that. For speed, the scan is thinned so that each small cube of space (a voxel) keeps one point, and the map is stored as a hash table of voxels so that nearest-neighbour search is fast.
- **Semantic segmentation of LiDAR points.** A neural network assigns each point a class such as car, pole, trunk, road or building. Networks of this kind are trained on one dataset (here SemanticKITTI) and lose accuracy on a different sensor or place.
- **Semantic graph.** Points of the same class that lie close together are clustered into an **instance** (one car, one pole). Each instance becomes a **node** with a position and a bounding box. **Edges** connect nodes, and each node gets a **descriptor**, a vector that summarizes its neighbourhood in the graph. A scan with 100,000 points becomes a graph with a few dozen nodes.
- **Rigid alignment from matched points (SVD) and RANSAC.** If you know that 3D point a₁ corresponds to b₁, a₂ to b₂ and so on, the rotation and translation that best map one set onto the other can be computed in closed form with a singular value decomposition (SVD). No initial guess is needed. RANSAC makes this robust to wrong matches: it tries many small random subsets, computes the transform for each, and keeps the one that the most matches agree with.
- **Pose graph and loop closure.** The trajectory is stored as a graph whose nodes are poses. Each registered scan adds an "odometry factor" (how the vehicle moved since the last scan). When the vehicle returns to a known place, a "loop factor" ties the current pose to the old one, and an optimizer (here iSAM2 from the gtsam library) redistributes the accumulated drift over the whole trajectory.

## The problem

The paper names three weaknesses of existing semantic LiDAR SLAM.

| Approach | How it works | Where it fails |
|---|---|---|
| Geometry-only SLAM (LOAM family, MULLS, CT-ICP, KISS-ICP) | Align points or geometric features, no semantics | The map is only points. No recovery when a registration fails |
| Point-wise semantic SLAM with a label consistency check (SuMa++) | A pair of matched points is rejected when their labels differ | When segmentation degrades in a new environment, many correct pairs are rejected too. On MulRAN, SuMa++ fails on three sequences |
| Semantic-aided odometry (SAGE-ICP) | A voxel map that adapts to semantics and preserves rare but important classes | Odometry only. Its error rises from 0.49% on KITTI to 3.69% on MulRAN |
| SA-LOAM | Semantics in LOAM plus a learned graph-based loop detector | The deep-learning loop detector is hard to run online. Objects are not fused over several observations, so the map contains duplicates |
| Semantic point cloud or surfel maps | Every point or surfel carries a label | Large storage, and not directly usable for navigation or task planning |

On top of this, none of these systems has a recovery mechanism for an occasional tracking failure, and the paper notes that open-source, robust semantic LiDAR SLAM systems are rare.

## Key idea

Use semantics at the level of **objects**, and use them softly.

1. **Soft weights instead of a hard check.** In ICP every correspondence is kept. Points on pole-like objects simply count a little more (weight 1.2 against 1). A wrong label then costs a small change in weight, not a discarded measurement.
2. **A graph of objects for relocalization.** Each scan is turned into a semantic graph. Its nodes are matched to the nodes of a local graph map by their descriptors. If the odometry result looks implausible, the matched node positions give the pose directly through RANSAC and SVD, with no initial guess. Dense ICP then refines it.
3. **The same graph for loop closing and for the map.** Loop closures are detected with the authors' earlier graph-based method (SGLC). Nodes are tracked over time and merged, so each real object appears once in the final graph map.

**An analogy.** You are walking through a large parking area while looking at your phone, and when you look up you no longer know where you are. You do not compare every crack in the asphalt with your memory. You look for a handful of landmarks: a lamp post, two trees, a white van beside them. The arrangement of those few things tells you at once where you stand, and only then do you use the fine details to walk to the exact spot. The point cloud is the asphalt. The semantic graph is the set of landmarks.

| | Point-wise semantic SLAM | SG-SLAM |
|---|---|---|
| Unit of semantics | The label of each point | An object instance (a graph node) |
| Labels inside ICP | Hard rule: reject pairs with different labels | Soft rule: weight 1.2 for pole-like points, 1 for the rest |
| When odometry fails | Nothing; the system breaks down | Detect it from the motion model, relocalize with the graph |
| Map | Labelled points or surfels | Labelled point cloud plus a graph of objects |
| Segmentation network | Part of the system | External and replaceable; labels are an input |

![Figure 1. The two maps SG-SLAM produces for one KITTI area. The coloured points are the semantic point cloud map (magenta road, yellow buildings, green vegetation). The zoomed circle shows the semantic graph map drawn on top: blue dots are vehicle nodes, brown dots trunk nodes, pale yellow dots pole nodes, and grey lines are edges. (From the paper.)](fig1.jpg)

Figure 1 shows how different the two representations are in size. The zoomed region contains thousands of points but only about twenty nodes.

## How it works

The system has two threads. The front-end thread handles each scan as it arrives (Steps 1–5). The back-end thread closes loops, optimizes the pose graph and maintains the global map (Steps 6–7).

```flow
1. Label the scan, build its graph | A segmentation network labels every point. Vehicles, poles and trunks are clustered into instances and become graph nodes with descriptors.
2. Register with weighted ICP | Deskew, downsample to 0.5 m voxels, predict the pose with constant velocity, then run point-to-point ICP in which pole-like points weigh 1.2.
3. Track the object nodes | Match the scan's nodes to the local graph map with a KD-tree over descriptors, then prune wrong matches.
4. Detect failure and relocalize | If ICP and the motion model disagree by more than 0.12 or 0.01, compute the pose from the node matches with RANSAC + SVD and refine with ICP.
5. Update the local maps | Add the scan to the voxel map. Update tracked nodes, insert new ones, recompute descriptors.
6. Close loops on keyframes | Every 5th scan queries a descriptor database. Candidates pass geometric verification before a loop factor is added.
7. Optimize and maintain the map | iSAM2 refines all poses. The global graph map merges repeated observations of the same object.
```

![Figure 2. The whole framework. Left (blue): preprocessing turns a raw scan into a semantic graph. Centre top (green): the odometry chain; the arrow labelled "Failed" leads to graph-based relocalization. Centre: every registered scan adds an odometry factor to the pose graph, and loop closing (orange, bottom) adds loop factors. Right: the two output maps. (From the paper.)](fig2.jpg)

### Step 1: Label the scan, build its graph

**In:** a raw LiDAR scan. **Out:** the same scan with a label per point, and a semantic graph G = {V, E}, where V is the set of instance nodes and E the set of edges.

![Figure 2, left part. Preprocessing. From top to bottom: the raw scan, the scan after semantic segmentation (colours are classes), and the resulting graph, in which each dot is one object and the lines are edges. (From the paper.)](fig3.jpg)

The paper treats the segmentation network as outside the system: "we assume semantic labels are obtainable from existing segmentation methods". This is a deliberate choice, to keep the SLAM code light and to let any segmentation front end be plugged in. In the experiments the labels come from SegNet4D, pretrained on SemanticKITTI, and in one comparison from RangeNet++.

The graph is built with the authors' earlier work, SGLC. This paper does not repeat the construction, so only the outline is given here. Labelled points are clustered into instances (the "Instance Cluster" box in the figure above). Mainly three classes are used as nodes: **static vehicles, poles and trunks**. Every node carries its 3D coordinates, its bounding box, its label, and a descriptor used for matching. The descriptor is computed from the node's adjacency relationships, that is, from which other nodes it is connected to. For the exact descriptor and the edge rule you need the SGLC paper or the code.

Why these three classes? Poles and trunks are thin, vertical and fixed, so their centres are well defined from any viewpoint. Parked vehicles are numerous in streets. (This is our reading; the paper only states the choice.)

### Step 2: Register with weighted ICP

**In:** the labelled scan and the local point cloud map. **Out:** the pose T_t of the scan.

First the scan is deskewed and downsampled with a voxel size v = 0.5 m. Each remaining point is p = [x, y, z, l], three coordinates and a label l.

Then the scan is moved to where the vehicle is expected to be:

```
T_p,t = T_{t−2}⁻¹ · T_{t−1}
p′ = T_{t−1} · T_p,t · p        for every point p of the scan
```

`T_{t−1}` and `T_{t−2}` are the last two poses. `T_p,t` is the motion between them, and it is applied once more on top of `T_{t−1}`. In words: assume the vehicle repeated its last step. If it was at 10.0 m and then at 11.0 m along the road, the scan is placed as if it were taken at 12.0 m.

Now ICP corrects this guess against the local map Q_p:

```
T_t = argmin over T of   Σ over pairs (p′, q) in C   w(l) · ‖ T · p′ − q ‖²
```

`C` is the set of correspondences: each predicted scan point p′ paired with its nearest map point q. `T` is the correction being solved for, and `w(l)` is a weight that depends only on the label. In words: find the small extra motion that pulls the scan points onto their nearest map points, where some classes pull harder. The paper sets w(pole-like) = 1.2 and w(everything else) = 1. The step is repeated (new nearest neighbours, new T) until the correction falls below γ = 0.0001.

A two-line example. A pole point and a road point are each 0.10 m from their partners. The road point contributes 1 × 0.10² = 0.010 to the sum and the pole point 1.2 × 0.10² = 0.012. The pole pulls 20% harder, and no point is thrown away.

Why not the label consistency check of SuMa++? That check deletes a pair when the two labels differ. With good segmentation it removes wrong matches. With poor segmentation, labels flip between scans, and a large number of perfectly good pairs are deleted, which can starve the registration. A weight is a soft constraint: a wrong label changes a weight from 1.2 to 1 and nothing else.

### Step 3: Track the object nodes

**In:** the graph G_t of the current scan and the local graph map Q_g. **Out:** a list of matches M = {(v_c1, v_g1), …, (v_cm, v_gm)}, where v_c is the position of a node in the current scan and v_g the position of the matching node in the map.

The local graph map contains every instance node in the local mapping region and the edges between them. To find which of the scan's nodes are already in the map, the system builds a KD-tree (a search structure for fast nearest-neighbour queries) over the descriptors of all map nodes. Each scan node's descriptor is used as a query and retrieves similar candidates. Because similar descriptors do not guarantee a correct match, an outlier pruning algorithm from SGLC removes inconsistent pairs.

Two things should be noted. First, this matching uses descriptors, not positions, so it does not depend on the pose from Step 2 being right. Second, the result is used twice: for relocalization (Step 4) and for updating the map (Step 5).

### Step 4: Detect failure and relocalize

**In:** the ICP pose T_t, the motion-model prediction, and the node matches M. **Out:** either the confirmed T_t, or a corrected pose.

![Figure 2, centre. Top: the odometry chain; when registration is judged to have failed, the scan goes to graph-based relocalization. In the relocalization box, the upper dots are nodes of the current scan, the lower dots are nodes of the local graph map, and each green line is a match. Right: the pose graph with odometry factors (green) and a loop factor (orange). Bottom: loop closing on keyframes. (From the paper.)](fig4.jpg)

**Detecting the failure.** A vehicle cannot change its motion much within one scan interval. So if ICP ends far from where the constant-velocity model put the scan, something is wrong. The paper measures that gap as

```
T_error = ( T_{t−1} · T_p,t )⁻¹ · T_t   =  ( R_error , t_error )
```

`T_{t−1} · T_p,t` is the predicted pose, `T_t` the registered pose, and `T_error` the motion between the two, split into a rotation `R_error` and a translation `t_error`. In words: how far did ICP have to move the scan away from the prediction? The odometry is declared inaccurate when the length of `t_error` exceeds t_o = 0.12 or the angle of `R_error` exceeds r_o = 0.01. The paper gives no units; metres and radians are the natural reading.

A two-line example with toy numbers. The prediction says 12.00 m along the road and ICP says 12.05 m: the gap is 0.05 < 0.12, fine. If ICP says 12.60 m, the gap of 0.60 would mean the vehicle changed its speed by 6 m/s within one 0.1 s scan interval, which no car does. Relocalization is triggered.

**Relocalizing.** The matches M from Step 3 are pairs of 3D positions. RANSAC with SVD computes the rigid transform T_r that best maps the scan's node positions onto the map's node positions. Then the system checks how many matches agree with it:

```
I = (1/m) · Σ over (v_c, v_g) in M   𝟙( ‖ T_r · v_c − v_g ‖ < τ )
```

`m` is the number of matches, `τ` = 0.2 is the inlier distance threshold, and 𝟙(·) is 1 when the condition holds and 0 otherwise. In words: I is the fraction of matched objects that land within 0.2 of their partner after applying T_r. Relocalization counts as successful when I exceeds I_r = 0.43.

Example with toy numbers: 14 nodes are matched, and after applying T_r, 8 of them are within 0.2 m of their partner. I = 8/14 = 0.57 > 0.43, success. With only 5 inside, I = 0.36 and the attempt is rejected.

On success, T_r is used as the starting value of a dense point-based ICP, which gives the precise pose, and tracking resumes. The paper measures about 12.5 ms for a relocalization.

Why this works where ICP failed: ICP needs a starting pose near the truth. The graph alignment needs none, because the pairs come from descriptors and the transform comes in closed form. And with a few dozen nodes instead of tens of thousands of points, RANSAC is cheap. The graph gets the pose roughly right and ICP makes it exact.

The paper does not say what the system does when the inlier ratio stays below I_r.

### Step 5: Update the local maps

**In:** the final pose and the scan. **Out:** an updated local point cloud map Q_p and local graph map Q_g.

There are two local maps with different purposes.

- **The point cloud map** is what ICP registers against. The scan is transformed with its pose and added. Points are stored in voxels held in a hash table. Each voxel keeps at most N_max = 20 points, and voxels farther than d_max = 100 m from the current position are freed. Each point keeps its label.
- **The graph map** is used for relocalization and is the source of the global graph map. Unlike points, nodes have to be *tracked*: the system must know that the pole seen now is the pole seen a second ago. For every matched node (Step 3) the attributes are updated: 3D coordinates and bounding box. A scan node with no match is inserted as a new node. Then the descriptor of every node in Q_g is recomputed from the new adjacency relationships, ready for the next scan.

Updating attributes over many observations matters because a single view of a car shows only one side of it. As the vehicle drives past, the bounding box and the centre become more complete.

### Step 6: Close loops on keyframes

**In:** a keyframe (every n = 5th scan). **Out:** possibly a loop factor: "the current pose and that old pose are related by this transform".

This is the authors' SGLC method, run in the back-end thread. Each past keyframe is encoded as one descriptor vector, and all of them are stored in a database managed by a KD-tree. The current keyframe's descriptor is the query.

1. **Retrieve.** Find the closest stored descriptors. Only if the Euclidean distance between the query and a retrieved descriptor is below l_v = 0.1 does the candidate go to the next stage.
2. **Verify geometrically.** Compare the two frames in detail. The similarity of their semantic graphs must exceed l_g = 0.5 and the similarity of their background points must exceed l_b = 0.58.
3. **Add the loop.** If both tests pass, the relative transform between the two frames is estimated and added to the pose graph as a loop factor.

Using every fifth scan instead of all scans avoids redundant work; the paper notes that any other keyframe rule (for example by distance travelled or angle turned) could be used instead.

### Step 7: Optimize and maintain the map

**In:** odometry factors and loop factors. **Out:** refined poses for all scans, a global graph map and a global point cloud map.

The pose graph is built with gtsam. After every registered scan an odometry factor is added, a relative pose constraint between consecutive poses. A scan whose pose came from relocalization is still added as an ordinary odometry factor. When a loop is detected its factor is added, and iSAM2, an incremental solver that only reworks the affected part of the problem, refines all poses.

The two global maps are treated differently.

- **Global point cloud map.** To save memory it is not updated online. It is generated once at the end, after all poses are final.
- **Global graph map.** It stores each instance node's coordinates, label and edges. A node that was not tracked in the local map is inserted as new; tracked nodes have their attributes updated. At a loop closure, nodes of the current scan that match nodes of the loop scan are **not** inserted again. That is what keeps each real object as one node when the vehicle passes it a second time.

All parameters, as listed in the paper's Table I:

| Parameter | Value | Meaning |
|---|---|---|
| v | 0.5 | Voxel size for downsampling |
| N_max | 20 | Maximum points per map voxel |
| d_max | 100 | Range of the local map |
| γ | 0.0001 | ICP convergence threshold |
| t_o / r_o | 0.12 / 0.01 | Distance / angle threshold that triggers relocalization |
| τ | 0.2 | Inlier distance threshold in relocalization |
| I_r | 0.43 | Inlier ratio needed for a successful relocalization |
| l_v | 0.1 | Descriptor distance below which geometric verification runs |
| l_g / l_b | 0.5 / 0.58 | Graph / background similarity thresholds for a loop |
| n | 5 | Keyframe interval |

The table gives no units. Lengths are evidently in metres, which is how they are written in the steps above; the angle threshold is presumably in radians. KITTI and Apollo use the same settings. For MulRAN the loop parameters are changed to l_v = 0.18 and l_b = 0.3, and vehicles are left out of the graph because segmentation is worse there.

## Worked example

**Part 1. Five lost scans on a campus road.** Toy numbers for illustration, not from the paper.

A car drives at 10 m/s along a tree-lined road with parked cars. The LiDAR runs at 10 Hz, so the car moves 1.0 m per scan. Then five scans are lost.

| Moment | What happens | Numbers |
|---|---|---|
| Last two good scans | Poses along the road | 100.0 m, then 101.0 m |
| Next scan that arrives | It is really six steps later | True position 107.0 m |
| Constant-velocity guess | Assumes one normal step | 102.0 m, which is 5.0 m short |
| ICP (Step 2) | Starts 5 m off on a road that looks the same every few metres, and settles on a wrong alignment | 103.1 m |
| Failure check (Step 4) | Gap between ICP and prediction | 1.1 m > 0.12, so the odometry is flagged |
| Node matching (Step 3) | The scan's graph has 9 nodes (4 poles, 3 trunks, 2 parked cars); after pruning, 7 are matched to map nodes | m = 7 |
| RANSAC + SVD | Rigid transform from the 7 pairs | Car at 106.9 m |
| Inlier ratio | 6 of the 7 nodes land within 0.2 m of their partners | I = 0.86 > 0.43, accepted |
| Dense ICP from T_r | Now starts 0.1 m from the truth and converges | 107.0 m |

Without Step 4 the scan would be written into the map at 103.1 m, four metres from where it belongs, and every later scan would be registered against a corrupted map.

**Part 2. The paper's own test.** On KITTI sequence 00 the authors remove r_n consecutive scans every r_m = 200 scans, to imitate a processor stall or a sensor failure, and report the relative translational error of the odometry.

| Scans removed per 200 | KISS-ICP | SG-SLAM without relocalization | SG-SLAM |
|---|---|---|---|
| 0 (full data) | 0.52% | 0.51% | 0.51% |
| 2 | 0.78% | 0.75% | 0.67% |
| 5 | 3.31% | 3.37% | 1.45% |
| 10 | 10.52% | 10.39% | 3.43% |

Losing two scans hardly matters: the constant-velocity guess is still close enough for ICP. Losing five multiplies the error by more than six for both systems that have no recovery, and losing ten makes them, in the paper's words, barely function. With relocalization the error at ten lost scans is 3.43%, about a third of the 10.39% without it.

## Results

**Setup.** Three driving datasets with different sensors. KITTI odometry (Velodyne HDL-64, urban, country and highway, 11 sequences). MulRAN (Ouster OS1-64, around the KAIST campus, the Daejeon Convention Center and a riverside road, 9 sequences); here other sensors block nearly 70° of the LiDAR's field of view, and the sequences are longer. Apollo (Velodyne HDL-64, southern San Francisco Bay; a subset of 5 sequences with 6,600 scans). For KITTI the segmentation network is cross-validated so that it has never seen the test sequence.

**Metrics.** ATE (Absolute Trajectory Error) is the RMSE, in metres, of the position difference between the estimated and the true trajectory; it measures global accuracy after loop closing. For odometry alone the paper reports the relative translational error in percent: drift as a fraction of the distance travelled. Lower is better for both.

**Baselines.** Geometry-based: MULLS, CT-ICP, BALM2, SLIM, HBA. Semantic-aided: SuMa++, SA-LOAM, SELVO. Because online semantic SLAM baselines are scarce, the authors also build one themselves: SAGE-ICP odometry plus their SGLC loop closing in an *offline* pose graph optimization, called SAGE-ICP-SGLC. All of them use loop closure. (HBA is named among the baselines but appears only in the MulRAN table.)

**KITTI, sequences with loops, ATE RMSE (m).**

| Method | 00 / 02 / 05 / 06 / 07 / 08 / 09 | Mean |
|---|---|---|
| MULLS | 1.09 / 5.42 / 0.97 / 0.31 / 0.44 / 2.93 / 2.12 | 1.90 |
| CT-ICP | 1.68 / 4.06 / 0.76 / 0.34 / 0.40 / 2.52 / 0.91 | 1.52 |
| BALM2 | 0.84 / 5.06 / 0.62 / 0.21 / 0.30 / 2.59 / 1.48 | 1.59 |
| SLIM | 0.95 / 1.99 / 0.61 / 0.24 / 0.33 / 2.31 / 3.12 | 1.36 |
| SuMa++ | 1.19 / 8.99 / 0.63 / 0.49 / 0.37 / 2.68 / 1.27 | 2.23 |
| SA-LOAM | 0.99 / 9.24 / 0.75 / 0.64 / 0.36 / 3.24 / 1.20 | 2.34 |
| SELVO | 1.06 / 4.03 / 0.44 / 0.63 / 0.38 / 2.75 / 1.13 | 1.49 |
| SAGE-ICP-SGLC (offline) | 0.82 / 2.27 / 0.28 / 0.28 / 0.29 / 2.00 / 1.84 | 1.11 |
| SG-SLAM (RangeNet++ labels) | 0.80 / 1.78 / 0.27 / 0.27 / 0.28 / 2.00 / 1.55 | 0.99 |
| **SG-SLAM (SegNet4D labels)** | 0.79 / 1.83 / 0.27 / 0.26 / 0.27 / 1.98 / 1.50 | **0.99** |

**KITTI, sequences without loops, and the mean over all 11.** SA-LOAM and SELVO report no numbers here.

| Method | 01 / 03 / 04 / 10 | Mean of all 11 |
|---|---|---|
| MULLS | 1.96 / 0.74 / 0.89 / 1.13 | 1.64 |
| CT-ICP | 2.25 / 0.67 / 0.67 / 0.83 | 1.37 |
| BALM2 | 1.83 / 0.57 / 0.64 / 0.78 | 1.36 |
| SLIM | 3.72 / 0.79 / 0.28 / 1.07 | 1.40 |
| SuMa++ | 14.25 / 0.99 / 0.31 / 1.32 | 2.95 |
| SAGE-ICP-SGLC (offline) | 3.58 / 0.48 / 0.26 / 0.82 | 1.17 |
| SG-SLAM (RangeNet++ labels) | 3.70 / 0.43 / 0.27 / 0.82 | 1.11 |
| **SG-SLAM (SegNet4D labels)** | 3.72 / 0.43 / 0.27 / 0.81 | **1.10** |

![Figure 3, left panel. KITTI sequence 00 in 3D. Dark grey is the ground truth, green SuMa++, blue SAGE-ICP-SGLC, red SG-SLAM. In the zoomed box the red and blue lines run together, close to the grey one, and the green line is offset from them. (From the paper.)](fig5.jpg)

**MulRAN, ATE RMSE (m).** All sequences contain loops. The mean is in brackets.

| Method (mean) | KAIST 01 / 02 / 03 | DCC 01 / 02 / 03 | Riverside 01 / 02 / 03 |
|---|---|---|---|
| MULLS (22.74) | 19.72 / 15.26 / 6.93 | 14.95 / 11.31 / 6.00 | 41.25 / 45.05 / 44.18 |
| HBA (5.41) | 3.36 / 3.75 / 3.53 | 5.19 / 3.20 / 2.54 | 8.92 / 7.94 / 10.26 |
| SuMa++ (32.41) | 48.20 / 29.14 / 40.41 | 29.22 / 22.11 / 25.37 | Failed / Failed / Failed |
| SAGE-ICP-SGLC (8.62) | 4.93 / 4.70 / 3.42 | 5.92 / 3.93 / 2.97 | 14.23 / 19.28 / 18.24 |
| **SG-SLAM (4.59)** | 2.68 / 2.77 / 2.64 | 5.48 / 2.85 / 2.19 | 6.28 / 8.52 / 7.90 |

![Figure 3, middle panel. MulRAN sequence KA01. Same colours: grey ground truth, green SuMa++, blue SAGE-ICP-SGLC, red SG-SLAM. The green trajectory leaves the true path by a wide margin. In the zoomed box the red line stays on the grey one while the blue line runs outside it. (From the paper.)](fig6.jpg)

**Apollo, ATE RMSE (m).** Sequences 00, 01 and 04 contain loops.

| Method | 00 / 01 / 02 / 03 / 04 | Mean |
|---|---|---|
| SuMa++ | 0.33 / 0.13 / 3.37 / 0.35 / 0.36 | 0.91 |
| SAGE-ICP-SGLC | 0.41 / 0.19 / 1.65 / 0.24 / 0.26 | 0.55 |
| **SG-SLAM** | 0.35 / 0.16 / 1.22 / 0.19 / 0.22 | **0.43** |

![Figure 3, right panel. Apollo sequence 00. All three estimates (green, blue, red) lie almost on top of each other, and the zoom shows all of them offset from the grey ground truth in height (note that the Z axis spans only ±20 m). (From the paper.)](fig7.jpg)

**Odometry only** (loop closing and pose graph optimization switched off, "LO"), relative translational error in %.

| Method | KITTI | MulRAN | Apollo |
|---|---|---|---|
| KISS-ICP (geometry only) | 0.50 | 2.50 | 0.60 |
| SuMa++ | 0.70 | 6.81 | 0.79 |
| SA-LOAM-LO | 0.76 | – | – |
| SELVO-LO | 0.75 | – | – |
| SAGE-ICP | 0.49 | 3.69 | 0.69 |
| **SG-SLAM-LO** | 0.50 | 2.49 | 0.58 |

**Runtime** (AMD Ryzen 3960X, segmentation not included).

![Figure 4. Runtime per frame on (a) KITTI 00, (b) MulRAN KA01 and (c) Apollo 00. Blue is the odometry thread, orange loop closing, green pose graph optimization and map update. The dashed grey line marks 100 ms, the budget of a 10 Hz LiDAR. Blue stays far below the line everywhere. Green rises late in the long sequences and has spikes above the line in (a) and (b). (From the paper.)](fig8.jpg)

The odometry thread is stable at about 30 ms on average. Loop closing costs little because, as the paper puts it, it is only triggered when a loop closure is detected. Pose graph optimization and map update grow as poses accumulate, but their average stays well below 100 ms. In Figure 4 the green spikes reach roughly 120 ms near the end of KITTI 00 and 200 ms or more late in MulRAN KA01, where the plot's axis ends at 200 (values read off the plot). They are in the back-end thread, so they do not delay the odometry.

How to read these numbers:

- **Best on average, not on every sequence.** On KITTI, BALM2 is better on sequence 01 (1.83 vs 3.72 m), 06 and 10, and CT-ICP on 09 (0.91 vs 1.50 m). On MulRAN, HBA is better on DCC 01 and Riverside 02. On Apollo, SuMa++ is better on 00 and 01. The paper's text says "consistently"; the tables say "on most sequences and on every mean".
- **The margin over the closest baseline on KITTI is small.** SAGE-ICP-SGLC has 1.17 m against 1.10 m. It uses the same segmentation labels and the same loop closing method, so the comparison mainly isolates the odometry and the fact that SG-SLAM runs online.
- **MulRAN is where the design pays off.** With a different sensor and a blocked field of view, segmentation degrades. SuMa++, with its hard label check, fails on all three Riverside sequences and its odometry error is 6.81%. SAGE-ICP's odometry error rises to 3.69%. SG-SLAM stays at 2.49%.
- **The semantic weighting itself adds almost nothing to accuracy.** SG-SLAM's odometry and KISS-ICP differ by at most 0.02 percentage points (0.50 vs 0.50, 2.49 vs 2.50, 0.58 vs 0.60). The paper calls this a "performance enhancement". We would call it "does no harm". The accuracy of the full system comes from loop closing and pose graph optimization, and the robustness from relocalization.
- **The label source hardly matters on KITTI.** RangeNet++ labels give 1.11 m and SegNet4D labels 1.10 m. Both networks were trained on SemanticKITTI, so this does not yet show robustness to truly poor labels; MulRAN is the better evidence for that.
- **Sequence 01 is the weak spot.** At 3.72 m it is the largest error of SG-SLAM on KITTI and twice that of BALM2. KITTI 01 is the highway sequence, where vehicles move and poles and trunks are sparse, so the graph has little to offer (our reading; the paper does not comment).
- **Two caption slips.** Table V's caption says "on the KITTI dataset" although it covers all three datasets. And the SuMa++ mean on MulRAN (32.41 m) is an average over the six sequences it did not fail on.

## Limitations

The paper has no limitations section. These are the points we notice.

- **Semantic labels are assumed, and their cost is not counted.** The claim "real time on a CPU at more than 10 Hz" is for the SLAM threads. The segmentation network that produces the labels is outside the timing, and nothing is said about its speed or hardware.
- **It needs the right kind of objects.** Nodes are static vehicles, poles and trunks. A highway, a tunnel or any scene with few of these gives a sparse graph, and relocalization and loop closing then have little to work with. There is no experiment on how many nodes are needed.
- **Per-dataset adjustment.** On MulRAN two loop thresholds were changed and the vehicle class was removed from the graph because segmentation was poor. So the system is robust to degraded labels only after someone has noticed the degradation and switched a class off.
- **The failure detector is a simple heuristic.** It compares ICP with a constant-velocity guess against fixed thresholds without stated units. It catches failures in which ICP moves far from the guess. If ICP gets stuck *near* a wrong guess, the gap is small and nothing is flagged (our reading). The paper reports no statistics on how often relocalization triggered, succeeded or was rejected, and does not say what happens after a rejection.
- **The relocalization test is synthetic and on one sequence.** Scans are removed from KITTI 00. Even with relocalization, the error at ten lost scans (3.43%) is almost seven times the error with full data (0.51%).
- **No ablation of the weights.** The value 1.2 for pole-like points is not varied, and the odometry numbers are indistinguishable from KISS-ICP.
- **The benefits of the graph map are claimed, not measured.** Storage size is not reported, and no navigation or planning task is run on the graph.
- **Outdoor driving only.** Three datasets, all 64-beam LiDARs on cars in streets. No indoor, off-road or low-resolution LiDAR test, and no IMU.

## Questions you might have

**Q. Why not simply reject point pairs whose labels differ, as SuMa++ does?**
Because the rule is only as good as the labels. When the segmentation network is used on a new sensor or city, labels become noisy, the rule rejects many correct pairs, and registration loses the measurements it needs. On MulRAN, SuMa++'s odometry error is 6.81% and it fails on three sequences. SG-SLAM keeps every pair and only changes weights, and stays at 2.49%.

**Q. How can relocalization work without an initial pose, when ICP cannot?**
ICP pairs points by nearness, which is only meaningful when the scan is already almost aligned. The graph pairs objects by descriptor, which describes an object's neighbourhood and does not depend on where the scan is placed. Once objects are paired, the rigid transform follows in closed form from SVD, and RANSAC removes wrong pairs. The result is rough (object centres, 0.2 threshold), which is why dense ICP runs afterwards.

**Q. Relocalization and loop closing both match graphs. What is the difference?**
Relocalization compares the current scan with the *local* graph map, the objects seen in the last moments, and its purpose is to repair one bad odometry step; the repaired pose enters the pose graph as a normal odometry factor. Loop closing compares a keyframe with the database of *all* earlier keyframes, and its purpose is to remove drift accumulated over a long drive by adding a loop factor. They run in different threads.

**Q. Where does the accuracy gain really come from?**
Not from the weighted ICP: the odometry alone matches KISS-ICP to within 0.02 percentage points. The ATE gain comes from loop closing with SGLC plus pose graph optimization, and on difficult data from not breaking down when the labels degrade. Relocalization adds robustness to lost scans, which the standard benchmarks do not test.

**Q. What happens in a place with few poles, trees or parked cars?**
The paper does not test this directly. Our reading is that the graph becomes too sparse for reliable node matching, so relocalization would rarely pass the inlier test and loop detection would lean on the background-point similarity. The system would then behave like its KISS-ICP-style odometry. The weak result on KITTI 01 points in this direction.

**Q. Does it really run in real time on a CPU?**
The SLAM part does: about 30 ms per scan for odometry, about 12.5 ms for a relocalization, and a back end that averages well under 100 ms. But the per-point labels have to come from somewhere, and the paper does not count that. In practice the segmentation network sets the hardware requirement.

**Q. What would I need to run it myself?**
The released code (github.com/nubot-nudt/SG-SLAM), LiDAR scans, and per-point semantic predictions in the SemanticKITTI class set from a network such as SegNet4D or RangeNet++. The graph construction and the loop closing come from SGLC. The paper lists all thresholds in its Table I, including the changes for MulRAN.

## Practical lens

**Where it fits a parking stack.** For a LiDAR-equipped car on campus roads this is close to a drop-in robustness layer: keep a KISS-ICP-style odometry, add the failure check of Step 4, and add an object graph for recovery. The node classes fit this setting well. Parking lots and campus roads are full of pole-like objects, trees and parked cars. The graph map is not what a parking planner needs as an obstacle map (planners such as TargetTree-RRT\* and LA3T\* need free space and exact obstacle outlines), so here the graph is a localization aid, not a planning map.

**What would break on a real car.**

- **Indoor garages.** The segmentation network is trained on outdoor streets. Whether it labels concrete pillars as "pole" is not something the paper tells us, and there are no trunks indoors.
- **Repetitive structure.** Pillars at a regular spacing and rows of similar parked cars give many nodes with nearly identical neighbourhoods. A descriptor built from adjacency could match a node to its twin one bay away, and RANSAC could then find a consistent but shifted pose with a high inlier ratio. This is our concern; the paper has no such scene.
- **Parked cars as landmarks.** "Static vehicle" is static for now. Between two visits the cars change, so a graph map made of parked cars goes stale. The authors themselves drop the vehicle class on MulRAN.
- **Partial views.** The inlier test compares object centres with a 0.2 threshold. A car seen from one side has a different centre than the same car seen from the other side. In tight aisles this may reject correct matches (our reading).
- **Compute.** The SLAM threads are light, but the segmentation network needs its own budget on the onboard computer.

**What you could try in a week.** (1) Run the released code on KITTI to confirm the numbers, then on a campus-road LiDAR log (recording one if needed) with labels from a pretrained segmentation network. (2) Repeat the scan-removal test of Table VI on that log: drop 2, 5 and 10 scans every 200 and compare with plain KISS-ICP. (3) In a garage log, count nodes per scan and check how often node matches jump by one pillar bay. That single number shows whether the graph idea survives indoors.

**Paper opportunity.** A semantic graph for parking garages. Replace "pole, trunk, vehicle" by what a garage reliably has: pillars, wall corners, and parking-slot markings from the AVM image, which connects to AVM-based visual SLAM (Sensors 2023). The research question is the aliasing problem above: how to make graph matching unambiguous when the environment is a regular grid. A second direction is a long-lived graph map in which parked-car nodes carry a probability of still being there, so that the map can be reused across days.

## Key terms

- **Semantic graph**: a graph whose nodes are object instances (here static vehicles, poles and trunks) and whose edges link nodes; each node has a descriptor built from its neighbours.
- **Instance node**: one object in the graph, with coordinates, bounding box, label and descriptor.
- **Label consistency check**: the rule of point-wise semantic SLAM that rejects a point pair when the two labels differ; replaced here by label-dependent weights.
- **Constant-velocity model**: the prediction that the vehicle repeats its last motion; used as the ICP starting pose and as the reference for failure detection.
- **Relocalization**: recomputing the pose without an initial guess after odometry is judged to have failed, here from matched graph nodes with RANSAC and SVD.
- **Inlier ratio**: the fraction of matched nodes that lie within τ = 0.2 of their partner after the estimated transform; above 0.43 counts as success.
- **Pose graph optimization**: adjusting all poses so that odometry factors and loop factors agree as well as possible; done here incrementally with iSAM2.
- **ATE / relative translational error**: global position error of the trajectory in metres / odometry drift as a percentage of distance travelled.
