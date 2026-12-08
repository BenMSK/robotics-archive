> **TL;DR** A single forward-looking 4D radar sees only an 80° slice of the world, so recognising a place while driving back through it the other way is hard. This paper accumulates radar points into submaps, searches for loops separately for same-direction and opposite-direction revisits, and lets a small logistic-regression classifier check every candidate before it enters the pose graph. With the loops, the absolute trajectory error on a snowy campus drops from 14.14 m to 2.50 m (82%), and most false matches in a self-similar mine tunnel are flagged as low confidence instead of being accepted.

| At a glance | |
|---|---|
| **Task** | Detect and verify loop closures for 3D SLAM with one narrow-FOV 4D imaging radar, including revisits in the opposite direction |
| **Input → output** | Radar point clouds (with Doppler and intensity) + IMU → verified loop-closure edges for a pose graph, and the optimised trajectory |
| **Core idea** | Submaps + a Cartesian descriptor that can be "double-flipped" for the reverse view, odometry-aware and sequence-aware retrieval, then a classifier on alignment quality that rejects doubtful loops |
| **Tested on** | Mine and Forest (Mine-and-Forest-radar-dataset) and two campus runs; Sensrad Hugin A3 radar, Xsens MTi-30 IMU |
| **Headline result** | ATE with loops vs odometry only: Mine 2.995 vs 6.541 m, Campus1 2.503 vs 14.14 m, Forest 0.433 vs 5.440 m |
| **Code** | Not stated; the paper prints no code link |

## Why this paper

A robot drives down a mine tunnel, turns around at the end, and drives back. To a human it is obviously the same tunnel. To a forward-looking radar it is not: on the way back the sensor looks at the opposite half of the scene, and the two views barely overlap. If the SLAM system cannot connect the two passes, drift accumulates and the map shows two tunnels where there is one.

The second danger is the opposite mistake. The tunnel has evenly spaced side tunnels that all look the same. A loop detector can easily "recognise" the wrong one, and one wrong loop closure bends the whole map.

This paper deals with both: finding loops from the reverse direction with a narrow sensor, and refusing loops it is not sure about. The second part is what "introspective" means: the system inspects the quality of its own result before trusting it. For parking, the mine is a stand-in for a garage: aisles driven in both directions, repeated pillars, and a strong need not to accept a wrong loop.

![Figure 1. Left: one 4D radar scan (coloured points) laid over a lidar scan (white) of the same moment. The radar covers only a wedge in front of the vehicle and is far sparser. Right: the map of the Campus environment built by the method from such scans; roads appear once, not doubled. (From the paper.)](fig1.jpg)

Figure 1 shows the starting point and the goal. The left panel is all the sensor gives at one instant. The right panel is what a consistent trajectory makes of thousands of them.

## Before you read

- **4D imaging radar.** A solid-state radar that returns a point cloud: each point has range, azimuth, elevation and a Doppler velocity (the "fourth dimension"), plus an intensity. Compared with a spinning 2D radar or a lidar it is small and works through dust, fog and snow, but the points are few (up to about 10,000 per scan), noisy, and limited to a narrow field of view, here 80° × 30°.
- **Loop closure and the pose graph.** Odometry chains poses together and drifts. A pose graph stores the poses as nodes and the relative motions as edges. When the robot recognises a place it has been before, it adds a loop-closure edge between two distant nodes, and optimisation spreads the accumulated error over the loop. A correct loop edge fixes drift. A wrong one pulls two different places together and can ruin the map.
- **Place descriptors.** Comparing every pair of point clouds directly is too slow. So each place is compressed into a small fixed-size array, a descriptor, and descriptors are compared with a cheap distance. ScanContext is the classic one for 360° lidars: a polar grid around the sensor. CartContext is the Cartesian version: a rectangular grid.
- **Precision and recall.** Precision: of the loops the system reported, what fraction were correct. Recall: of the loops that existed, what fraction it found. Raising the acceptance threshold trades recall for precision; a precision-recall curve shows the whole trade-off.
- **Logistic regression.** The simplest classifier. It takes a weighted sum of a few input numbers and squashes it through 1 / (1 + e^(−x)) into a score between 0 and 1. Training finds the weights from labelled examples.

## The problem

The paper reviews how existing 4D radar SLAM systems find loops and why that is not enough.

| Approach | How it works | Where it fails |
|---|---|---|
| ScanContext on single radar scans (used by earlier 4D radar SLAM systems) | A polar descriptor designed for sensors with 360° coverage | With a narrow FOV only part of the descriptor is filled, so only loops with small viewpoint change are found |
| Search restricted by odometry and a barometer (4DRadarSLAM) | Shrinks the search space with prior position | Limited to viewpoint changes of up to 20° |
| Learned place recognition for automotive radar | CNN or transformer descriptors | The available methods do not support the radar's height dimension, the paper says |
| SOLiD (for solid-state lidar) | Exploits a large vertical FOV | A 4D radar's vertical opening angle is much smaller |
| Any retrieval without a check | Accept the best-matching place | Self-similar places such as tunnels produce confident wrong matches |

Three properties of the sensor are behind all of this.

- **Narrow FOV.** Two scans of the same spot from different headings share little. From opposite headings they share almost nothing.
- **Sparse and noisy points.** One scan is a poor picture of a place. The measured height is especially noisy.
- **Self-similar environments.** In the mine both failure modes meet: little overlap and many look-alike places.

The authors state that, to their knowledge, this is the first work that specifically addresses opposite-direction loop closure with 4D radar.

## Key idea

1. **Describe a place by a submap, not a scan.** Points from many consecutive scans are accumulated around the robot. The submap is denser and also contains what is now behind the robot, so a later pass in the opposite direction has something to overlap with.
2. **Search twice.** Once for "I am here again, facing the same way" and once for "I am here again, facing the other way". For the second search the descriptor is flipped along both axes, which is a 180° rotation. Each search has its own distance matrix.
3. **Use what else you know.** Odometry says roughly where the robot is, so candidates that are implausibly far away are penalised. And a real revisit lasts for a while, so a true match must be supported by its neighbours in the sequence.
4. **Do not trust the winner blindly.** After registering the two submaps, the system collects numbers that describe how good the alignment looks and gives them, with the retrieval distances, to a classifier. Only loops with a high score enter the pose graph.

**An analogy.** You walk through a hotel corridor and later come back the other way. To recognise where you are, you (1) remember stretches of corridor, not single glances, (2) mentally turn your memory around, (3) rule out floors you cannot possibly be on given how far you walked, (4) check that the next few doors also match, not only this one, and (5) if the doors all look alike and you are still unsure, you do not write "I am at room 512" in your notebook. Step 5 is the introspective part.

| | Earlier 4D radar SLAM | This paper |
|---|---|---|
| Place representation | Single scan (or a few scans) | Voxel-grid submap around each keyframe |
| Descriptor | Polar ScanContext | Cartesian CartContext with summed intensity |
| Viewpoints | Similar only (up to about 20°) | Similar and opposing, searched separately |
| Use of odometry | Hard gate on the search space, or none | Soft Gaussian penalty on position and heading |
| Check before accepting | Registration fitness, if anything | Classifier on odometry, descriptor and alignment measures |

## How it works

```flow
1. Odometry and submaps | Doppler + IMU odometry. Static points go into a 1 m voxel grid around the robot; a submap is saved every 3 m.
2. Describe each submap | A 20 × 20 grid over 30 m × 30 m, each cell the summed intensity. Double-flip it to get the opposing-view version.
3. Score all earlier keyframes | Joint distance = 0.5 × cosine distance + odometry penalty, stored in two matrices (similar and opposing).
4. Filter by sequence | Average the joint distance along a diagonal of w keyframes. Keep the k best candidates overall.
5. Register the candidates | Align candidate and query submaps with a point-to-distribution cost. Record three alignment quality numbers.
6. Verify and close the loop | Logistic regression on five features. The best candidate above the threshold becomes a pose-graph edge.
```

![Figure 2. The pipeline from left to right. A submap (red points) is turned into a descriptor (top) and its double-flipped version (bottom). Each is matched against all earlier keyframes, giving two distance matrices: top row for similar viewpoints, bottom row for opposing ones. Sequence filtering makes true matches stand out (the small blue marks). The selected candidates c1 to c3 are registered to the query (red and blue clouds overlaid) and verified; here c1 and c2 are rejected and c3 becomes the loop closure. (From the paper.)](fig2.jpg)

Figure 2 is the map for this section. The method follows TBV SLAM, an earlier system from the same group for spinning radar that focuses on careful verification of loop closures, and adapts it to the harder 4D radar data.

### Step 1: Odometry and submaps

**Odometry.** The paper uses the "Doppler + IMU" method from the group's earlier comparison of radar odometry approaches. Every radar point comes with a Doppler velocity: how fast that point moves toward or away from the sensor. For a static point this is purely the sensor's own motion seen along that direction. Three static points in different directions therefore determine the sensor's 3D velocity. Since some points belong to moving objects or are noise, a three-point RANSAC is used: pick three points, compute a velocity, count how many other points agree, repeat, keep the best. The IMU gives the orientation, which rotates the velocity into the world frame, and integrating the velocity gives the pose. No scan matching is involved. The paper notes that this method outperforms scan-matching odometry on the Mine-and-Forest dataset.

**Submaps.** The points RANSAC found to be static are accumulated in a voxel grid that moves with the robot:

| Setting | Value | Why |
|---|---|---|
| Voxel size ν | 1 m | Resolution of the accumulated cloud |
| Points kept per voxel | at most 20 | Keeps density uniform however long the robot lingers |
| Radius r_a | 50 m | Points farther away are dropped, for run time |
| Keyframe spacing s | 3 m | A new keyframe every 3 m of travel |

At each keyframe the current accumulated cloud, expressed around the robot, is stored. That stored cloud is the **submap**. Using only RANSAC inliers also means moving objects are mostly left out.

Why this matters for reverse revisits: a single scan contains only the 80° wedge ahead. A submap also contains the stretch the robot has just driven through. When the robot later returns in the other direction, its forward wedge looks at exactly that stretch.

### Step 2: Describe each submap

The submap is compressed into a **CartContext** descriptor I. Take all points inside a rectangle of r_lo × r_la = 30 m × 30 m and divide it into n_lo × n_la = 20 × 20 cells, so each cell is 1.5 m × 1.5 m. Each cell gets one number. The question is which number.

| Cell value | Problem with this radar |
|---|---|
| Maximum height (original CartContext) | Radar height measurements are very noisy |
| Maximum intensity | The radar often returns ground points as bright as real obstacles, so free space in front of the sensor would look occupied |
| **Sum of intensities ÷ 1000** (used here, from TBV SLAM) | – |

The sum works because a wall or a tree puts many points into one cell, stacked vertically, while the ground puts in few. Summing therefore emphasises vertical structures, which are the stable landmarks. Empty cells are set to −1, so "nothing here" is different from "weak return here". The division by 1000 is a fixed weight that balances occupancy against intensity.

**The double flip.** To match a place seen from the opposite direction, the descriptor is flipped along both axes. For a small 2 × 3 example:

```
I_sv = | a b c |        I_ov = | f e d |
       | d e f |               | c b a |
```

Flipping both rows and columns is the same as rotating the grid by 180°. I_sv is used when searching for similar-viewpoint (sv) matches, I_ov for opposing-viewpoint (ov) matches. This costs nothing, and it is possible only because the grid is Cartesian and the submap covers the area around the robot. The paper does not say exactly how the rectangle is placed relative to the robot.

### Step 3: Score all earlier keyframes

For a query keyframe q and every earlier candidate keyframe c the method computes one number:

```
d_joint(q, c) = 0.5 · d_cc(I_q, I_c) + d_odom(q, c)
```

d_cc is the cosine distance between the two descriptors, treated as long vectors. It is 0 when they point the same way and can go up to 2, so the factor 0.5 brings it into [0, 1]. d_odom is a penalty, also in [0, 1], for candidates that odometry considers implausible. The paper says the 0.5 can be adjusted to how much the odometry is trusted.

The odometry penalty is one minus a likelihood:

```
d_odom = 1 − p
p = exp( −t_err² / (2 σ_trans²) ) · exp( −θ_err² / (2 σ_rot²) )
```

Two Gaussian bells multiplied: one for position, one for heading. p is 1 when odometry fully agrees that q and c could be the same place, and falls toward 0 as they disagree.

**Position term.**

```
t_err = max( ‖t_q − t_c‖ − ε_trans , 0 ) / dist(c → q)
```

‖t_q − t_c‖ is how far apart odometry believes the two keyframes are. ε_trans = 5 m is slack: anything within 5 m counts as zero error. dist(c → q) is the path length driven between the two keyframes. Dividing by it turns the gap into a drift *rate*, which is compared with σ_trans = 0.04, a deliberately conservative assumption of 4% drift.

Our own numbers, to see the effect:

| Odometry says the gap is | Path driven since | t_err | Position factor |
|---|---|---|---|
| 15 m | 500 m | 10 / 500 = 0.02 | exp(−0.125) = 0.88 |
| 45 m | 500 m | 40 / 500 = 0.08 | exp(−2) = 0.14 |
| 15 m | 100 m | 10 / 100 = 0.10 | exp(−3.1) = 0.04 |

A 15 m gap is believable after 500 m of driving (odometry may have drifted that much) and not believable after 100 m. The gate widens as drift has had time to grow.

**Heading term.** This is the paper's addition to the TBV SLAM measure. The expected relative rotation ΔR is a yaw of 0° for a similar-viewpoint match and 180° for an opposing one. The deviation from that expectation is

```
Δθ = arccos( 0.5 · ( tr( R_q⁻¹ · R_c · ΔR ) − 1 ) )
θ_err = max( Δθ − ε_rot , 0 )
```

The arccos-of-trace expression is the standard way to get "the angle of a rotation matrix": it is 0 when R_q⁻¹ R_c ΔR is the identity. ε_rot = 5° of slack is allowed, and σ_rot = 3° (set heuristically) controls how fast the penalty grows. Example with our numbers: searching for an opposing match, odometry says the two headings differ by 172°. Then Δθ = 8°, θ_err = 3°, and the heading factor is exp(−9 / 18) = 0.61. Combined with the first row of the table: p = 0.88 × 0.61 = 0.54, so d_odom = 0.46.

All values go into **two distance matrices**, one computed with I_sv and ΔR = 0°, one with I_ov and ΔR = 180°. Entry (q, c) is the joint distance between keyframes q and c.

### Step 4: Filter by sequence

A single low entry in a distance matrix can be a coincidence: two places that happen to look alike. A true revisit is not a single entry. Because keyframes are spaced evenly (3 m), driving along a stretch you drove before produces a run of good matches: q with c, q−1 with c−1, and so on. In the matrix that is a diagonal line. Driving it the other way gives the opposite diagonal: q−1 matches c+1.

The filtered distance averages along the appropriate diagonal:

```
d_filtered,sv(q, c) = (1/w) · Σ for i = 0 … w−1 of  d_joint(q − i, c − i)
d_filtered,ov(q, c) = (1/w) · Σ for i = 0 … w−1 of  d_joint(q − i, c + i)
```

w is the sequence length: 15 keyframes for Mine and 6 for the other sequences, which is about 45 m and 18 m of path. The paper says w can be tuned to how long the overlapping stretches are expected to be.

Toy numbers for illustration, not from the paper, with w = 6:

| Candidate | d_joint along the diagonal | Average |
|---|---|---|
| A look-alike | 0.20, 0.80, 0.90, 0.70, 0.85, 0.90 | 0.73 |
| The real revisit | 0.30, 0.25, 0.20, 0.30, 0.25, 0.20 | 0.25 |

On its own the look-alike has the best single score (0.20). After filtering, the real revisit wins clearly. This idea is taken from SPOT, a stereo-camera method.

Both filtered matrices are then searched together for the k candidates with the lowest filtered distance. The full system uses k = 3. Because a candidate comes from either the sv or the ov matrix, it already carries a rough relative orientation: 0° or 180°.

### Step 5: Register the candidates

Each candidate submap is registered to the query submap: find the rigid transform that minimises a sum of point-to-distribution distances. Each local patch of one cloud is summarised as a small distribution, and points of the other cloud are pulled toward the matching patch, which tolerates sparse and noisy points better than point-to-point matching. The registration starts from the orientation guess of Step 4, which is essential for opposing views: without the 180° hint the optimiser would start from the wrong side.

From the last iteration three numbers are kept as **alignment quality measures**:

- **C_f**: the final registration cost. High means the clouds do not fit well.
- **C_a**: the average size of the registered point sets.
- **C_o**: the number of correspondences. Few correspondences means little overlap.

The paper names these three and gives no formulas for them.

### Step 6: Verify and close the loop

The final decision uses a feature vector with five numbers and a constant:

```
X = [ d_odom , d_cc , C_f , C_a , C_o , 1 ]ᵀ
y = 1 / ( 1 + e^(−Θ·X) )          accept if y > y_th
```

Θ is the vector of learned weights; the trailing 1 lets it learn an offset. y is a confidence between 0 and 1. Toy numbers for illustration, not from the paper: if Θ·X = 2.0 then y = 0.88; if Θ·X = −1.5 then y = 0.18.

**Training.** The retrieved loop candidates themselves are the training examples. A candidate is labelled positive if its registration error against ground truth is below 4 m and 2.5°, and negative otherwise. The classifier is then fitted on these labels.

**A design note from the paper.** In the authors' earlier systems, the alignment check was a separate classifier trained without supervision from odometry. Here the alignment measures are fed directly into the one classifier. The stated reason: in that unsupervised training all positive examples had a similar viewpoint, while this system must also judge alignments across opposite viewpoints.

Of the k candidates, the one with the highest y above the threshold y_th is added to the pose graph as a loop edge. The pose graph, with odometry edges and the accepted loop edges, is then optimised.

## Worked example

**Part 1. A reverse pass in a garage aisle.** Toy numbers for illustration, not from the paper. A car drives west to east along an aisle, leaves, and 400 m of driving later comes back along the same aisle from east to west. Keyframes 40–50 were created on the first pass and the current query is keyframe 180.

| Stage | What happens |
|---|---|
| Submap | The submap of keyframe 180 contains the aisle section the car just drove, seen while heading west. |
| Descriptors | I_sv(180) looks nothing like I(45): pillars that were on the left are now on the right. The flipped I_ov(180) matches I(45), cosine distance 0.2. |
| Odometry | Odometry says the two poses are 9 m apart after 400 m of driving: t_err = 4 / 400 = 0.01, position factor 0.97. Headings differ by 177°, within the 5° slack of 180°: heading factor 1. d_odom = 0.03. |
| Joint distance | In the ov matrix: 0.5 × 0.2 + 0.03 = 0.13. In the sv matrix the heading term alone makes d_odom close to 1. |
| Sequence | 180 ↔ 45, 179 ↔ 46, 178 ↔ 47 … all score around 0.15, so the filtered ov distance stays low. Keyframe 45 is among the 3 best. |
| Registration | Starts with a 180° yaw, converges, many correspondences, low cost. |
| Verification | y is high, above y_th: a loop edge 180–45 is added. |

**Part 2. The mine corridor in the paper.** The Mine sequence has a long straight corridor with side tunnels spaced evenly on both sides. The walls of the side tunnels are the strongest features in the descriptor.

![Figure 5(a). A correct alignment in the corridor, seen from above: the query submap (green) sits on the candidate submap (blue), and the side-tunnel walls sticking out above and below the corridor coincide. (From the paper.)](fig6.jpg)

![Figure 5(b). A wrong alignment at the same kind of place: the query submap (red) has locked onto the opposing walls of the side tunnels in the candidate (blue). The corridor itself overlaps perfectly, and only the stubs are offset. (From the paper.)](fig7.jpg)

In Figures 5(a) and 5(b), look at the short stubs leaving the corridor. When the corridor is revisited from the other direction, the radar sees the *other* face of each side-tunnel wall. In the descriptor the two faces get matched to each other, and in the registration nothing constrains the submaps along the direction of travel: sliding by one wall still gives a good-looking fit. The paper reports that most loops in this corridor are missed for this reason. What matters is what happens next: these wrong candidates mostly receive a low classifier score and are not added to the pose graph.

![Figure 4. All loop candidates with the full pipeline, for Mine (left) and Campus1 (right). The trajectory is drawn so that later passes float above earlier ones (our reading of the drawing), and each vertical line joins a query to its candidate. Green: correct loop, high confidence. Blue: correct loop, low confidence. Orange: false loop, low confidence. Red: false loop, high confidence, the dangerous case. In Mine, the long corridor is almost entirely orange, and the lower loop is green. (From the paper.)](fig5.jpg)

Figure 4 shows the outcome for every candidate, with the threshold y_th chosen to maximise the F1 score (the harmonic mean of precision and recall). Orange and blue are "safe failures": a missed opportunity, no damage. Red is the only dangerous colour, and there is little of it.

## Results

**Setup.** Four sequences. *Mine* and *Forest* come from the public Mine-and-Forest-radar-dataset: Forest is a large loop driven twice in the same direction, and Mine also contains passes in the reverse direction. *Campus1* and *Campus2* are new recordings of the same route on a snowy campus, where most loops have opposing viewpoints. Campus1 uses the same short-range radar setting as the dataset (maximum range 42 m); Campus2 uses a longer range (78 m) with lower range resolution. Ground truth is a lidar SLAM trajectory (HDL-graph-slam), because RTK-GNSS is noisy under the treetops and in an underpass.

**What counts as correct.** A detected loop is a true positive if its registration error is under 4 m and 2.5°. A loop is considered to have existed when two keyframes are within 6 m of each other.

**No baselines.** The authors argue that a fair comparison is hardly possible: the only open-source 4D radar SLAM is limited to 20° viewpoint change, and the available place recognition methods do not use the height dimension. So the evaluation is an ablation of their own components plus a comparison with odometry alone.

**Ablation.** Six configurations, each adding one component:

| # | Configuration |
|---|---|
| 1 | CartContext from a single scan (plus its double flip) |
| 2 | CartContext from the submap |
| 3 | + sequence filtering |
| 4 | + odometry similarity, position only |
| 5 | + odometry similarity, position and heading |
| 6 | + top 3 candidates, pick the one with the best classifier score |

![Figure 3(a). Precision-recall curves on Mine for configurations 1 to 6. Each curve ends where no more loops can be found. Curves 1 to 3 end before recall 0.2, curves 4 and 5 reach just under 0.4, and curve 6 (brown) reaches about 0.55. (From the paper.)](fig3.jpg)

![Figure 3(b). The same on Campus1. Here the first steps matter more: curve 1 (blue) ends near recall 0.03, curve 2 near 0.1, curve 3 near 0.25, curves 4 and 5 near 0.45 and curve 6 near 0.5. Curve 6 starts at zero precision because its very highest-scoring candidate is a false positive. (From the paper.)](fig4.jpg)

Maximum recall of each configuration, read off the plots in Figures 3(a) and 3(b), so approximate:

| # | Mine | Campus1 |
|---|---|---|
| 1 Single scan | 0.13 | 0.03 |
| 2 Submap | 0.16 | 0.10 |
| 3 + sequence | 0.18 | 0.25 |
| 4 + odometry (position) | 0.37 | 0.44 |
| 5 + odometry (heading) | 0.38 | 0.45 |
| 6 + top 3 | 0.54 | 0.50 |

**Trajectory accuracy.** t_rel and r_rel are the KITTI relative errors: average drift over segments of 100 to 800 m, in percent of distance and in degrees per 100 m. ATE (absolute trajectory error) is the root-mean-square distance between estimated and ground-truth positions over the whole run.

*Radar odometry only*

| Sequence | t_rel % | r_rel °/100 m | ATE m |
|---|---|---|---|
| Mine | 1.04 | 0.313 | 6.541 |
| Campus1 | 3.94 | 1.281 | 14.14 |
| Campus2 | 4.93 | 1.227 | 27.27 |
| Forest | 1.24 | 0.625 | 5.440 |

*Full SLAM with the proposed loop closures*

| Sequence | t_rel % | r_rel °/100 m | ATE m |
|---|---|---|---|
| Mine | 0.71 | 0.264 | 2.995 |
| Campus1 | 2.70 | 1.566 | 2.503 |
| Campus2 | 3.77 | 1.494 | 10.24 |
| Forest | 0.40 | 0.266 | 0.433 |

Mine and Campus1 are what the paper calls "training sequences": our reading is that each is evaluated with a classifier trained on that same sequence. For Campus2 and Forest the classifier trained on Campus1 is used unchanged.

![Figure 6. Trajectories on the two training sequences, in 3D. Black dashes: lidar SLAM reference. Blue: SLAM with loop closures. Purple: odometry only. On Campus1 (right) the purple odometry path sinks below the reference on the later laps; the blue SLAM path stays on it. (From the paper.)](fig8.jpg)

![Figure 7. Trajectories with the classifier trained on Campus1 and applied elsewhere. Left: Campus2, where SLAM (blue) is closer to the reference than odometry (purple) but still separates from it in the lower part. Right: Forest, where SLAM and reference coincide. (From the paper.)](fig9.jpg)

**Run time** (Mine sequence, AMD Ryzen 9 7950X CPU)

| Step | Time |
|---|---|
| Surface normals | 28 ms per keyframe |
| Descriptor generation | 0.8 ms per keyframe |
| Loop retrieval | 8 ms per keyframe |
| Registration | 13 ms per candidate |
| Verification | 2 ms per candidate |
| Whole loop closure, k = 3 | 86 ms |
| Pose graph optimisation, 1369 keyframes | 111 ms |

How to read these numbers:

- **Odometry is the single most useful cue for retrieval.** Adding the position prior roughly doubles the reachable recall on both sequences (0.18 → 0.37 on Mine, 0.25 → 0.44 on Campus1, plot readings).
- **Submaps and sequence filtering matter on the campus, less in the mine.** The authors' explanation: in the geometrically uniform mine, more points hardly add new structure to the descriptor.
- **The heading prior adds almost nothing** (curves 4 and 5 nearly coincide). The paper concludes that the choice between same and opposing viewpoint can be made without a prior orientation guess; the two descriptors already separate them.
- **Top 3 buys recall and adds risk.** Recall rises to about 0.5, but on Campus1 the highest-scoring candidate of all is a false positive, and the authors warn that retrieving several candidates may increase false positives.
- **Recall tops out near one half.** About half the possible loops are never found, mainly at corners (the heading difference is neither 0° nor 180°) and in the mine corridor.
- **ATE improves on all four sequences.** In our arithmetic the reductions are 54% (Mine), 82% (Campus1), 62% (Campus2) and 92% (Forest). The paper's text and abstract say "up to 82%", which is the Campus1 figure; its own table gives a larger relative gain on Forest. On Campus1 the gain comes mostly from removing vertical (z) drift, visible in Figure 6.
- **Rotation drift does not always improve.** r_rel gets worse on Campus1 (1.281 → 1.566) and Campus2 (1.227 → 1.494). The paper only claims improvements in translational drift and ATE.
- **Transfer is partial.** With the Campus1 classifier, Forest works very well but Campus2, recorded with a different radar setting, misses some loops and keeps an ATE of 10.24 m. The authors conclude that the classifier transfers across environments but needs retraining when the point cloud characteristics change.
- **Speed is not an issue.** 86 ms per loop-closure attempt every 3 m of travel is fine for a background thread.

## Limitations

What the authors state:

- **Only two viewpoints.** The design assumes revisits at about 0° or 180°. Loops at corners, where the heading differs by something in between, are frequently missed. Rotation-invariant descriptors are named as future work.
- **Self-similar corridors still defeat retrieval and registration.** The classifier catches most of the resulting wrong loops, but the loops themselves are lost.
- **The classifier depends on the sensor configuration** (the Campus2 result).
- **No comparison with other methods.**

What we notice:

- **Results on training sequences.** The precision-recall curves, Figure 4 and the Mine and Campus1 rows of the trajectory table are computed on the sequences the classifier was trained on (the paper calls them "training sequences"). Only Campus2 and Forest are held out, and they have no precision-recall curves.
- **The threshold in Figure 4 is chosen with ground truth** (maximum F1). The paper does not say which threshold produced the trajectory table.
- **Dangerous failures are reduced, not eliminated.** Figure 4 still contains a few red lines, and one false loop is the highest-scoring candidate on Campus1.
- **Loose correctness thresholds.** 4 m and 2.5° count as a correct loop. That may be fine in a mine, but it is coarse for precise manoeuvring.
- **Hand-set parameters.** The sequence length differs per environment (15 vs 6), σ_rot is heuristic, and the 4% drift assumption needs odometry of at least that quality. The effect of these choices is not studied.
- **Labels need ground truth.** Training requires a reference trajectory (here lidar SLAM), so the method is not self-supervised.
- **Details are thin.** C_f, C_a and C_o are named and not defined, the placement of the descriptor rectangle is not given, and the text describes the sequence filter once with k and "sum" while the formula uses w and an average.
- **Small evaluation.** Four sequences, one radar model.

## Questions you might have

**Q. What exactly is "introspective" about this?**
The system judges its own output using signals it already has: how well the registration converged, how many correspondences it found, how far the match is from what odometry expects. No external reference is consulted at run time. The point is a calibrated "I am not sure", so that a doubtful loop is dropped instead of corrupting the map.

**Q. Why is a double flip enough? What about a 90° revisit?**
A double flip handles exactly a 180° change of heading, and the unflipped descriptor handles about 0°. Anything else is not covered. The paper is open about it: loops at corners are frequently missed, and this is called "a drawback of our design decision". It works in practice because robots on roads and in tunnels mostly revisit a place along the same line, in one direction or the other.

**Q. Is it not circular to use odometry to find loops that are meant to fix odometry?**
It would be if the gate were tight. It is soft and it scales with distance travelled: the tolerance is 5 m plus a share of the path length, with 4% drift as one standard deviation. After a kilometre, a 45 m disagreement is still within one standard deviation. Odometry is used to rule out the impossible, not to pinpoint the match.

**Q. Why does summed intensity work better than the usual maximum height?**
Radar height is very noisy, and this radar often returns ground points as bright as real obstacles. A sum over a cell rewards cells where many points pile up, which is what walls, trunks and other vertical structures produce. The paper adopts this encoding from TBV SLAM and does not ablate it here.

**Q. Why logistic regression and not a neural network?**
The paper does not discuss the choice. Our reading: there are five features and at most a few thousand labelled candidates per sequence, so a linear model is enough, cheap (2 ms per candidate) and hard to overfit. The same choice was made in TBV SLAM.

**Q. How much of the gain is retrieval and how much is verification?**
The ablation mixes them: odometry similarity enters both the retrieval distance and the classifier. There is no row with retrieval only and no row with verification removed. What can be said is that, at the best-F1 threshold, most false candidates are in the "low confidence" group in Figure 4, so verification is doing real work in the mine corridor.

**Q. What would I need to reproduce it?**
A 4D imaging radar with Doppler and intensity per point, an IMU, the Doppler + IMU odometry of the group's earlier work, a point-to-distribution registration, and a reference trajectory to label training candidates. The paper prints all main parameters (Table I) but no code link.

## Practical lens

**Where it fits a parking stack.** This is the loop-closure layer of a SLAM back end, and the situation it targets is an everyday one in parking: an aisle driven once in each direction, with a sensor suite whose useful overlap between the two passes is small, in a place full of repeated pillars and lines. Three pieces are independent of radar and could sit on top of any registration-based SLAM, including an AVM-based one: (1) the double-flipped Cartesian descriptor for reverse passes, (2) the soft odometry gate that widens with distance, and (3) the classifier that turns registration statistics into an accept or reject decision.

**What would break on a real car.**

- **The sensor and odometry.** The pipeline assumes a 4D radar with per-point Doppler. Without it, Step 1 has to be replaced by whatever odometry the car has, and the 4% drift assumption must be re-checked for it.
- **Corners.** A parking lot is full of 90° turns into and out of aisles. The method only looks for 0° and 180°, and the paper shows corners being missed.
- **Scale.** The slack is 5 m, the keyframes are 3 m apart and a loop within 4 m counts as correct. That is coarse next to the width of a parking slot, so the gates would have to shrink, and it is unknown how the method behaves then.
- **Aliasing.** Evenly spaced side tunnels defeated retrieval and registration in the mine. Evenly spaced pillars are the same problem. Expect many lost loops and rely on the classifier to keep the wrong ones out.
- **Retraining.** The classifier did not transfer cleanly between two settings of the same radar. A different sensor will certainly need its own labels, which needs a reference trajectory.

**What you could try in a week.** Take logged runs from a garage with a reference trajectory. For every loop candidate the current SLAM system proposes, record d_odom (using their formula with the car's odometry), the descriptor distance, and the registration's final cost and number of correspondences. Label each candidate by its error against the reference, fit a logistic regression, and draw the precision-recall curve next to the one from a plain threshold on registration fitness. Train on one run and test on another, which this paper does not do for its precision-recall curves. Separately, add a double-flipped descriptor and count how many reverse-pass loops appear.

**Paper opportunity.** Two gaps are visible. First, the corridor failure is a degeneracy problem: the registration is unconstrained along the direction of travel, and the paper detects this only indirectly through cost and correspondence counts. Adding an explicit degeneracy measure (for example the smallest eigenvalue of the registration Hessian) as a classifier feature, and showing that it removes the remaining red cases, would be a clean contribution. Second, nobody has evaluated introspective loop verification in multi-level parking structures, where look-alike places are stacked vertically and odometry in z is weakest. A held-out evaluation there, with thresholds at parking-slot scale, would stand on its own.

## Key terms

- **4D imaging radar**: a solid-state radar giving a point cloud with range, azimuth, elevation and Doppler velocity per point, in a narrow field of view.
- **Submap**: here, the static radar points accumulated in a 1 m voxel grid within 50 m of the robot, saved at a keyframe every 3 m.
- **CartContext**: a place descriptor made of a Cartesian grid around the sensor with one value per cell; here 20 × 20 cells of summed intensity.
- **Double flip**: reversing the descriptor along both axes, equal to a 180° rotation, to match a place seen from the opposite direction.
- **Joint distance**: half the cosine distance between descriptors plus an odometry-based penalty; low means "probably the same place".
- **Sequence filtering**: averaging the joint distance over w consecutive keyframe pairs along a diagonal of the distance matrix, so that isolated look-alikes are suppressed.
- **Introspective verification**: deciding whether to trust a loop closure from the system's own quality measures (registration cost, correspondences, agreement with odometry).
- **ATE**: absolute trajectory error, the root-mean-square distance between the estimated and the reference trajectory.
