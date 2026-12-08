> **TL;DR** ORB-SLAM3 is one open-source library that does visual and visual-inertial SLAM with monocular, stereo and RGB-D cameras, pinhole or fisheye. It adds two things to ORB-SLAM2: an IMU initialization that gets the scale within 5% in 2 s, and Atlas, a multi-map system that starts a new map when tracking is lost and merges it back later. On the EuRoC drone dataset its stereo-inertial mode averages 3.5 cm error, against 5.1–13.8 cm for the other stereo-inertial systems in the comparison.

> **Why it is a classic:** It is the reference feature-based visual SLAM system. Its four kinds of data association (short-term, mid-term, long-term, multi-map) explain why SLAM is more accurate than visual odometry, and its code is the baseline that most visual and visual-inertial SLAM papers since 2021 compare against.

| At a glance | |
|---|---|
| **Task** | Real-time camera SLAM, with or without an IMU, that survives tracking loss and reuses maps across sessions |
| **Input → output** | Images (monocular, stereo or RGB-D; pinhole or fisheye), optionally IMU readings → camera pose per frame, and an Atlas of sparse 3D point maps |
| **Core idea** | Reuse everything ever mapped at every stage (four kinds of data association); initialize the IMU by MAP estimation; when lost, start a new map and merge it later |
| **Tested on** | EuRoC (11 drone sequences) and TUM-VI (28 hand-held fisheye sequences), on an Intel Core i7-7700 CPU with no GPU |
| **Headline result** | Stereo-inertial: 3.5 cm average RMS ATE on EuRoC, 9 mm in the TUM-VI room sequences |
| **Code** | Open source: https://github.com/UZ-SLAMLab/ORB_SLAM3 |

## Why this paper

A parking car typically carries four AVM fisheye cameras, and an indoor garage has no GNSS. Before designing camera SLAM for that setting, it pays to know what the strongest classical system does, why it is accurate, and where it stops working.

ORB-SLAM3 is that system. The paper is also unusually clear about its failure cases, and one of them is exactly the parking case: it says that for "a car in a flat area" the IMU can be hard to initialize.

The authors call it "essentially a system paper": the main contribution is the library. So the value for a reader is not one new equation but the full recipe of a working SLAM system, with the thresholds and timings that make it work.

## Before you read

- **Features and keyframes.** A feature-based system does not use every pixel. It detects about a thousand corner-like points per image (here ORB features, each with a binary descriptor, compared by counting differing bits, the Hamming distance) and matches them across images. Only selected frames, the keyframes, are kept in the map. A 3D point that has been triangulated from several keyframes is a **map point**.
- **Bundle adjustment (BA).** The optimization at the heart of visual SLAM. It moves the camera poses and the 3D points together until each point, projected into each image that saw it, lands on the pixel where it was detected. The leftover distance is the reprojection error. A cheaper relative is **pose-graph optimization**, which moves only the poses, using relative-pose constraints between them, and leaves the points out.
- **Covisibility.** Two keyframes are covisible when they observe some of the same map points. ORB-SLAM stores this as a covisibility graph, and uses it everywhere to answer "which keyframes are near this one?" without relying on time order.
- **Scale and the IMU.** A single camera cannot tell a small room nearby from a large room far away, so a monocular map has an unknown scale. An IMU measures acceleration and rotation rate. It fixes the scale and the direction of gravity, but its readings have slowly changing offsets (biases) that must be estimated as well.
- **Bag-of-words place recognition (DBoW2).** Each keyframe is summarized as a histogram of "visual words". Finding similar keyframes then becomes a fast database lookup that needs no guess of the camera pose. Its quality is measured by precision (of the loops accepted, how many were real) and recall (of the real loops, how many were found). A false loop can wreck a map, so SLAM systems demand 100% precision and take whatever recall is left.

## The problem

By 2020 visual SLAM had good parts, but no single system used all of them.

| Approach | How it works | Where it fails |
|---|---|---|
| Visual(-inertial) odometry: DSO, SVO, OKVIS, ROVIO | Matches only what was seen in the last few seconds | Forgets the scene once it leaves the view, so it drifts even when the camera stays in one room |
| Odometry plus loop closing: VINS-Mono, Kimera, BASALT | Adds place recognition and corrects the trajectory | The local map is still not reused, so accuracy between loops does not improve |
| ORB-SLAM2, ORB-SLAM-VI | Reuses the map at every stage | After losing track it can only try to relocalize, IMU initialization is slow, pinhole cameras only |

The paper's Table I rates the main systems. A shortened version follows. The accuracy and robustness words are the authors' own qualitative ratings, based on their experiments.

| System | Type | Loop closing | Accuracy / robustness |
|---|---|---|---|
| ORB-SLAM2 | SLAM | DBoW2, then pose graph + BA | Excellent / very good |
| DSO | VO | None | Fair / very good |
| DSM | SLAM | None | Very good / very good |
| OKVIS, ROVIO | VO | None | Good / very good |
| VINS-Fusion | VO | DBoW2, then pose graph | Good / excellent |
| VI-DSO | VO | None | Very good / excellent |
| BASALT | VO | ORB matching, then BA | Very good / excellent |
| Kimera | VO | DBoW2, then pose graph | Good / excellent |
| ORB-SLAM3 | SLAM | DBoW2, then pose graph + BA | Excellent / excellent |

Three specific weak points motivate the paper.

- **IMU initialization was slow or careless.** ORB-SLAM-VI needed 15 s for a first scale estimate. VI-DSO starts with a large scale error and needs 20–30 s to reach 1%. Faster closed-form methods ignore sensor noise and minimize the 3D error of points instead of the reprojection error, which gives "large unpredictable errors".
- **Place recognition fired late.** Raw DBoW2 queries have precision and recall of only 50–80%. To be safe, DBoW2 accepts a loop only after three consecutive keyframes agree. That gives 100% precision but only 30–40% recall, and a delay of at least three keyframes. In a multi-map system this delay left duplicated areas in the maps.
- **Fisheye was treated as pinhole.** Rectifying a lens with a field of view near 180° enlarges the edges, lowers the resolution in the center, and forces cropping, which throws away the reason for using a fisheye: faster mapping and better robustness to occlusion.

## Key idea

**Reuse everything you have ever mapped, at every stage.** The paper names four kinds of data association, that is, four ways of deciding that a new observation is a 3D point already in a map.

| Type | What is matched | What it buys |
|---|---|---|
| Short-term | Points seen in the last few seconds | Odometry. Most VO systems stop here. |
| Mid-term | Map points near the camera whose drift is still small | Zero drift while moving inside a mapped area |
| Long-term | Places visited long ago, found by place recognition | Loop closure and relocalization: the drift is reset |
| Multi-map | Points in a different map, from an earlier session or from before tracking was lost | Map merging and multi-session SLAM |

The vocabulary extends the short-term / long-term split of the Cadena et al. survey with "mid-term". The earlier ORB-SLAM systems already used the first three; the fourth is new here. The authors' claim is that using all four matters more for accuracy than the usual design debates, such as features against direct methods, or how old keyframes are marginalized.

Mid-term is the one people overlook. Short-term and mid-term matches are used in the same way, by projecting a map point into the image and looking for it within a few pixels. The difference is which points are tried: an odometry system only tries points from its recent window, while ORB-SLAM tries every map point near the camera, even one created ten minutes ago. If the camera returns to a mapped room, it localizes against the old points and adds no new drift.

**An analogy.** You walk around a hospital you do not know. Short-term: you remember the last few doors. Mid-term: you keep recognizing the ward you are in, so you do not get more lost while you stay there. Long-term: after a long detour you see the main entrance again and correct your whole mental map. Multi-map: the lights go out, you start a new sketch on a blank page, and when you later recognize the entrance you tape the two pages together. Atlas is the folder of pages.

| | ORB-SLAM2 / ORB-SLAM-VI | ORB-SLAM3 |
|---|---|---|
| Tracking lost | Relocalize or fail | Start a new map, merge later |
| IMU initialization | 15 s to a first scale | 5% scale error in 2 s, 1% in 15 s |
| Loop detection | Waits for 3 consecutive keyframes | Verifies with keyframes already in the map |
| Cameras | Pinhole | Any model: pinhole and fisheye provided |
| Stereo | Rectified pairs only | Two cameras with a fixed relative pose; no rectification |

## How it works

```flow
1. Camera model and features | Extract ORB features. All camera-specific math sits in one module, so pinhole and fisheye lenses use the same pipeline.
2. Tracking | Predict the pose (with the IMU if present), match against the active map, optimize the pose. Decide if the frame becomes a keyframe. If lost, start a new map.
3. Local mapping | Insert the keyframe, create new points, remove redundant ones, run local BA on a window of keyframes.
4. IMU initialization | Vision-only map first, then inertial-only MAP for scale, gravity, biases and velocities, then joint refinement.
5. Place recognition | For every new keyframe, query one DBoW2 database that covers all maps and verify candidates geometrically.
6. Map merging or loop closing | Different map: weld the two maps into one. Same map: close the loop.
7. Full BA | After a loop, refine the whole map in a separate thread.
```

![Figure 1. The system. Top grey box: the tracking thread, left to right. Right grey box: local mapping, top to bottom. Bottom grey box: loop and map merging, with place recognition on the right and the two possible outcomes (loop correction, map merging) on the left. Center (blue dashed box): the Atlas, with one active map, a stack of non-active maps, and a single DBoW2 keyframe database for all of them. (From the paper.)](fig1.jpg)

Figure 1 is the map of this section. Three threads run in parallel. Tracking runs at frame rate. Local mapping and loop-and-map-merging run at keyframe rate. A full BA takes seconds, so it gets a fourth thread of its own. Everything reads and writes the **Atlas** in the middle: a set of disconnected maps, of which exactly one is the **active map**. Each map holds its keyframes, its map points, a covisibility graph, and a spanning tree that connects all its keyframes.

### Step 1: Camera model and features

**In:** an image. **Out:** ORB keypoints with descriptors, in a form that does not depend on the lens.

ORB-SLAM2 assumed a pinhole camera in every component. ORB-SLAM3 moves everything that depends on the camera (projection of a 3D point to a pixel, unprojection of a pixel to a ray, and the Jacobian) into a separate module. A new camera model only has to provide these functions. The library ships a pinhole model and the Kannala-Brandt fisheye model.

Two parts of the pipeline had to change to make this work.

- **Relocalization.** ORB-SLAM used the ePnP solver to compute a camera pose from 2D-3D matches, and ePnP assumes a calibrated pinhole camera. ORB-SLAM3 uses MLPnP (Maximum Likelihood Perspective-n-Point), which takes rays as input, so any model with an unprojection function works.
- **Stereo without rectification.** Most stereo systems first warp both images so that a point lies on the same row in both. For a fisheye pair or a diverging pair this needs severe cropping. ORB-SLAM3 instead treats a stereo rig as two monocular cameras with (1) a constant relative SE(3) transformation and (2) optionally an overlapping region. A point seen in the overlap is triangulated at true scale the first time it is seen. A point outside the overlap is triangulated from several views over time, as in monocular SLAM. The system estimates one 6-DoF body pose (located in a camera or in the IMU) and expresses the cameras relative to it.

Settings from the experiments: 1000 ORB features per image for monocular modes and 1200 for stereo modes on EuRoC (752×480 images at 20 Hz); 1500 per image for monocular-inertial and 1000 for stereo-inertial on TUM-VI, after CLAHE contrast equalization to cope with under- and over-exposed images.

### Step 2: Tracking

**In:** the features of the current frame, and IMU readings since the last frame. **Out:** the pose of the frame in the active map, and a decision on whether it becomes a keyframe.

The steps, following the top box of Figure 1:

1. **Initial pose.** Predict where the camera is: from the previous frame's motion, or by integrating the IMU when there is one.
2. **Track the local map.** Project the map points near the predicted pose into the image and search for each within a window of "just a few pixels". This is where short-term and mid-term association happen.
3. **Optimize the pose** by minimizing the reprojection error of the matched points. In visual-inertial mode the optimization also contains the inertial residuals, and it estimates the body velocity and the IMU biases. For speed, only the states of the last two frames are optimized and the map points stay fixed.
4. **Keyframe decision.**

**The reprojection error (the paper's equation 3).**

```
r_ij = u_ij − Π( T_CB · T_i⁻¹ ⊕ x_j )
```

`x_j` is the 3D position of point j in the world. `T_i` is the pose of the body (the IMU) at frame i, so `T_i⁻¹` brings the point into the body frame. `T_CB` is the fixed transformation from body to camera, known from calibration. `Π` is the projection function of the camera model from Step 1, and `u_ij` is the pixel where the feature was detected. In words: where the point should appear, minus where it was seen. For example, if a point is predicted at pixel (322, 239) and detected at (320, 240), the residual is (−2, 1), a distance of about 2.2 pixels.

**When tracking is lost.** The tracking thread first tries to relocalize the frame in all maps of the Atlas. In the visual-inertial system, loss is handled in two stages. The system is "visually lost" when fewer than 15 map points are tracked.

| Stage | When | What happens |
|---|---|---|
| Short-term lost | Immediately | The pose is predicted from the IMU alone. Map points are projected with that pose and searched in a large image window. Any matches go into the visual-inertial optimization. In most cases this recovers tracking. |
| Long-term lost | After 5 s without recovery | A new visual-inertial map is initialized and becomes the active map. The old one stays in the Atlas as a non-active map. |

One more rule: if the system gets lost within 15 s after IMU initialization, the map is discarded, so the Atlas does not fill up with inaccurate fragments.

Why this design? In ORB-SLAM2, a lost camera could only wait until it saw a known place again. On the hard EuRoC sequences that was not enough. With the Atlas, the system keeps working in a fresh map and connects it to the old one later (Step 6).

### Step 3: Local mapping

**In:** a new keyframe. **Out:** an updated active map near the camera.

Following the right-hand box of Figure 1: the keyframe is inserted; recently created map points that turned out unreliable are culled; new points are triangulated; a **local BA** runs; redundant keyframes are culled. In inertial mode this thread also runs the IMU initialization and scale refinement of Step 4.

**The visual-inertial state (equation 1).** Pure visual SLAM estimates only a camera pose per keyframe. With an IMU each keyframe i has a larger state:

```
S_i = { T_i, v_i, b_g_i, b_a_i }
```

`T_i = [R_i, p_i]` is the body pose (rotation and position), `v_i` the velocity in the world frame, and `b_g_i`, `b_a_i` the gyroscope and accelerometer biases. The biases are assumed to wander slowly (a random walk).

**IMU preintegration.** The IMU is much faster than the camera (200 Hz against 20 Hz in EuRoC), so there are many IMU readings between two frames, and tens between two keyframes. Instead of adding a state for each, the readings between keyframes i and i+1 are integrated once into three numbers: a rotation change ΔR, a velocity change Δv and a position change Δp, with one covariance matrix for the three together. They behave like a single measurement: "between i and i+1 the IMU says you rotated by ΔR, your velocity changed by Δv and you moved by Δp".

**The inertial residual (equation 2)** compares that measurement with what the two states say.

```
r_ΔR = Log( ΔRᵀ · R_iᵀ · R_i+1 )
r_Δv = R_iᵀ · ( v_i+1 − v_i − g·Δt ) − Δv
r_Δp = R_iᵀ · ( p_i+1 − p_i − v_i·Δt − ½·g·Δt² ) − Δp
```

Each line has the same pattern: (change according to the states) minus (change according to the IMU). `R_iᵀ` rotates world quantities into the body frame of keyframe i, where the IMU measured them. `g` is the gravity vector and Δt the time between the keyframes. `Log` turns a small rotation matrix into a 3-vector of angles. Gravity has to be subtracted explicitly because an accelerometer cannot tell gravity from acceleration.

A numeric example of the velocity line (toy numbers, not from the paper). Keyframes are 0.25 s apart, the body is not rotated, the states say the velocity went from (1.0, 0, 0) to (1.2, 0, 0) m/s, and gravity is 9.81 m/s² downward.

- From the states: v_i+1 − v_i − g·Δt = (0.2, 0, 0) − (0, 0, −9.81 × 0.25) = (0.2, 0, 2.45).
- The IMU's preintegrated Δv is (0.21, 0, 2.45). The residual is (−0.01, 0, 0): the states and the IMU disagree by 1 cm/s.

Notice the 2.45 m/s in the vertical component. In a quarter of a second gravity contributes twelve times more than the real motion. If the gravity direction is wrong by a few degrees, part of that 2.45 leaks into the horizontal axes and swamps the true 0.2. This is why gravity and biases must be initialized well (Step 4).

**The visual-inertial cost (equation 4).**

```
min   Σ_i ‖ r_I(i−1, i) ‖²_Σ⁻¹   +   Σ_j Σ_i∈K_j  ρ_Hub( ‖ r_ij ‖_Σ⁻¹ )
```

The first sum runs over consecutive keyframes and holds the inertial residuals, each weighted by the inverse of its preintegration covariance. The second sum runs over every 3D point j and every keyframe i in `K_j`, the set of keyframes that observe it, and holds the reprojection errors. In words: consecutive keyframes must move the way the IMU says, and every 3D point must project where it was seen. `ρ_Hub` is the Huber function: quadratic for small errors and linear for large ones, so a wrong match cannot dominate. The inertial terms have no Huber function because, as the paper puts it, mis-associations do not exist for an IMU: a reading cannot be matched to the wrong thing.

![Figure 2, panels (a) and (b). Factor graphs of two optimizations. Circles are variables: red T is a keyframe pose, green v a velocity, purple b the biases, the blue ellipse all map points. Small squares are residuals: pink for reprojection, yellow for inertial (it links the poses and velocities of two consecutive keyframes and a bias), purple for the bias random walk between consecutive biases. (a) The full visual-inertial problem of equation 4. (b) Visual-only BA: no velocities, no biases, no inertial links. (From the paper.)](fig3.jpg)

Panel (a) of Figure 2 is equation 4 as a picture. Each yellow square is one inertial residual. It is connected to the poses and velocities of keyframes i and i+1 and to a bias node, exactly the variables that appear in equation 2. The purple squares tie each bias to the next one, which is the "biases wander slowly" assumption. Each pink square is one reprojection error between a pose and the map points.

Solving equation 4 over the whole map would be intractable for large maps. Local BA therefore optimizes a sliding window of keyframes and their points. Covisible keyframes outside the window that observe the same points are included too, but with their poses fixed, so the window stays anchored to the rest of the map.

### Step 4: IMU initialization

**In:** the first 2 s of images and IMU readings. **Out:** metric scale, gravity direction, IMU biases and keyframe velocities, good enough to start equation 4.

Equation 4 is nonconvex. It converges to the right answer only from a good starting point, and the inertial variables have none at start-up. Some systems (VI-DSO) simply run visual-inertial BA from scratch and wait up to 30 s for convergence. ORB-SLAM3 builds its method on three observations:

1. Monocular SLAM alone already gives a very accurate map; its only problem is the unknown scale. So solve the vision part first.
2. Scale converges much faster when it is an explicit optimization variable than when it is left implicit in BA.
3. Ignoring sensor uncertainty during initialization produces large unpredictable errors. So every step is a proper MAP estimation.

```flow
1. Vision-only MAP | Monocular SLAM for 2 s with keyframes at 4 Hz: 10 poses and hundreds of points, accurate but up to scale.
2. Inertial-only MAP | Keep the trajectory fixed. Estimate scale, gravity direction, biases and velocities from the IMU alone.
3. Visual-inertial MAP | Joint BA over everything, starting from these values. Repeated 5 s and 15 s later.
4. Scale and gravity refinement | Every 10 s, a cheap optimization of scale and gravity only, until 100 keyframes or 75 s.
```

![Figure 2, panels (c) and (d), with the legend. (c) Inertial-only optimization: the up-to-scale poses T̄ are inside a dashed box, meaning fixed. Only the velocities v̄ and one shared node holding the biases b, the scale s and the gravity direction are estimated. The small green square is the prior that keeps the biases near zero. (d) Scale-and-gravity refinement: poses, velocities and biases are all fixed, and only s and the gravity direction move. (From the paper.)](fig6.jpg)

**Stage 1, vision only.** Monocular SLAM runs for 2 s, inserting keyframes at 4 Hz. Visual-only BA (Figure 2b) gives k = 10 camera poses and hundreds of points. They are converted to body poses. Everything is "up to scale": the shape is right, the size is unknown. The paper marks such quantities with a bar, T̄.

**Stage 2, inertial only.** The unknowns are collected in one vector (equation 5):

```
Y_k = { s, R_wg, b, v̄_0:k }
```

- `s` is the scale factor: multiply the visual map by s to get meters.
- `R_wg` is a rotation that encodes the gravity direction: gravity in the world frame is `g = R_wg · (0, 0, G)ᵀ`, where G is the known magnitude of gravity.
- `b = (b_a, b_g)` are the accelerometer and gyroscope biases, assumed constant during these 2 s.
- `v̄_0:k` are the up-to-scale velocities of the keyframes.

The poses T̄ are **not** in the list. They are taken from stage 1 and held constant (the dashed box in Figure 2c).

The MAP problem (equations 6–8) is

```
Y* = argmax  p(Y) · Π_i p( I_i−1,i | s, R_wg, b, v̄_i−1, v̄_i )

   = argmin  ‖ b ‖²_Σb⁻¹  +  Σ_i ‖ r_I(i−1, i) ‖²_Σ⁻¹
```

The first line says: find the inertial parameters that make the IMU measurements `I` between consecutive keyframes most probable, times a prior. The second line is the same thing after taking the negative logarithm with Gaussian errors. It has two parts. The sum is the inertial residual of equation 2 for each pair of keyframes. The term `‖b‖²` is the prior: it pulls the biases toward zero, and `Σ_b` says how large a bias can plausibly be. There are no reprojection terms at all. Compared with equation 4, the vision has been frozen.

How does the scale get in? The idea is that the visual trajectory gives the shape of the motion and the IMU gives its size (our summary; the algebra is in the authors' earlier ICRA 2020 paper). A toy example, not from the paper: vision says the camera moved 1.0 map unit between two keyframes. The IMU, after gravity and bias are accounted for, says 0.5 m. The only way to make the residual small is s ≈ 0.5.

Two small tricks keep the optimization well behaved.

```
R_wg ← R_wg · Exp(δα, δβ, 0)          (equation 9)
s    ← s · exp(δs)                     (equation 10)
```

Gravity is updated with two angles only, because rotating about the gravity axis itself does not change gravity; a third angle would be a free, unobservable direction. Scale is updated by multiplying with an exponential, which can never make it negative: from s = 0.5, a step δs = −0.1 gives 0.5 × e^−0.1 ≈ 0.45.

When stage 2 finishes, keyframe poses, velocities and map points are multiplied by s and rotated so that the z axis is aligned with gravity. The biases are updated and the IMU preintegration is recomputed with them.

**Stage 3, joint visual-inertial BA.** Now that both parts have good values, a joint optimization (Figure 2a, but with one common bias for all keyframes and the same bias prior) refines them together.

The paper reports a 5% scale error after these 2 s. Visual-inertial BA is repeated 5 s and 15 s after initialization, converging to about 1% scale error. After these, the map is called **mature**: scale, IMU parameters and gravity are considered accurately estimated. The word "mature" matters later, because place recognition and merging behave differently for immature maps.

**Stage 4, scale and gravity refinement.** When motion is slow, the inertial parameters are poorly observable and 15 s may not be enough. So every 10 s the local mapping thread runs a very cheap optimization over all inserted keyframes in which only the scale and the gravity direction are estimated (Figure 2d). The biases are not assumed constant here; they are fixed to the values local BA has estimated. This repeats until the map has more than 100 keyframes or more than 75 s have passed since initialization.

**Stereo-inertial** uses the same procedure with the scale fixed to one and removed from the variables, which makes convergence easier.

### Step 5: Place recognition

**In:** a new keyframe Ka in the active map. **Out:** either nothing, or a matching keyframe Km somewhere in the Atlas with the transformation T_am that aligns the two.

Unlike tracking, place recognition has no initial guess of the pose. The paper's method raises recall by changing what is used for verification. All its geometric checks are built from one elementary operation: look for an ORB keypoint inside an image window whose descriptor matches the descriptor of a map point (Hamming distance below a threshold), and if several keypoints qualify, keep the match only if the best is clearly better than the second best (the ratio test).

1. **DBoW2 candidates.** Query the Atlas database with Ka and retrieve the three most similar keyframes, excluding those covisible with Ka (they are neighbors, not loops). Each candidate is a Km.
2. **Local window.** For each Km, gather Km, its best covisible keyframes, and all map points they observe. DBoW2 gives putative 2D-2D matches between keypoints of Ka and of these keyframes, and since each keypoint is attached to a map point, each one is also a 3D-3D match.
3. **3D aligning transformation.** Use RANSAC to find the transformation T_am that best aligns the two sets of map points. Each hypothesis is computed by the Horn algorithm from a minimal set of three 3D-3D matches. A match votes for a hypothesis if, after applying it, the point's reprojection error in Ka is below a threshold. The hypothesis with the most votes wins if it has enough.
4. **Guided matching refinement.** Transform all map points of the local window with T_am and search for more matches in Ka; also search the other way, Ka's points in the window's keyframes. Refine T_am by nonlinear optimization of the reprojection error in both directions, with a Huber function. If enough inliers remain, repeat once with a smaller search window.
5. **Verification in three covisible keyframes.** Search the active map for two keyframes covisible with Ka that also have enough matches with the points of the local window. If they are not found, try the next incoming keyframes, without requiring the bag-of-words to fire again. Accept when three keyframes verify T_am; give up when two consecutive new keyframes fail.
6. **Gravity check (visual-inertial only).** If the active map is mature, both maps are already aligned with gravity, so the pitch and roll angles of T_am must be below a threshold.

**SE(3) or Sim(3)?** SE(3) is a rotation plus a translation, six degrees of freedom. Sim(3) adds a scale factor, seven degrees. If the scales of the two maps may differ (pure monocular, or monocular-inertial with a map that is not yet mature), T_am is computed in Sim(3). Otherwise it is computed in SE(3).

Step 5 is the key change. DBoW2 waited for the future: three consecutive keyframes had to fire. ORB-SLAM3 uses the paper's "crucial insight" that most of the time the information needed for verification is already in the map, in the keyframes covisible with Ka. So a loop can be confirmed at the first keyframe that sees it. The cost is "a slightly higher computational cost".

### Step 6: Map merging or loop closing

**In:** Ka, Km and T_am. **Out:** one consistent map.

**If Km is in a different map: merge.** Call the active map Ma and the stored map Mm. The goal is that tracking can start reusing Mm as soon as possible, so Ma is brought into the reference frame of Mm, and the work is split into a fast local part and a slower global part.

1. **Welding window.** Take Ka and its covisible keyframes, Km and its covisible keyframes, and all map points they observe. The Ma side is first transformed by T_ma.
2. **Merge the maps.** Ma and Mm become one map, the new active map. Duplicated points are searched actively: for each Ma point that matches a point seen in the Mm keyframes, the Ma point is removed and the Mm point inherits its observations. These new shared points add edges between Ma and Mm keyframes in the covisibility graph and in the essential graph (a sparse subset of the covisibility graph that ORB-SLAM uses for pose-graph optimization).
3. **Welding BA.** A local BA optimizes all keyframes of the welding window and the map points they see (Figure 3a).
4. **Essential-graph optimization.** A pose-graph optimization over the essential graph of the whole merged map, with the welding window held fixed, spreads the correction to the rest.

![Figure 3(a). Visual welding BA. Top row of red T circles: keyframes of the stored map Mm around Km. Bottom row: keyframes of the active map Ma around Ka. Blue squares are reprojection errors to one shared set of map points. The dashed box on the left holds keyframes of Mm that see the same points but are outside the window; the ground symbol under it means their poses are fixed. (From the paper.)](fig5.jpg)

Why the fixed keyframes in Figure 3(a)? BA has a "gauge freedom": the whole window could slide or rotate as a block without changing any reprojection error. Fixing some Mm keyframes that see the same points pins the window to the stored map. Once this BA finishes, every keyframe in the welding area can be used for tracking, which is the "fast reuse" the design is after.

**With an IMU** the same steps apply with two changes. The alignment uses T_ma in SE(3) if the active map is mature and in Sim(3) if not. And the welding BA becomes visual-inertial (Figure 3b).

![Figure 3(b). Visual-inertial welding BA. Each keyframe now has a pose T (red), a velocity v (green) and biases b (purple), chained in time by IMU preintegration terms (yellow squares) and bias random-walk terms (purple squares). Top: the stored map around Km. Bottom: the active map around Ka. The dashed boxes mark what is fixed: the whole first keyframe on the stored side, but only velocity and biases on the active side. (From the paper.)](fig7.jpg)

In Figure 3(b), the optimizable variables are the poses, velocities and biases of Ka and Km and of their five previous keyframes in time. On the Mm side, the keyframe just before this window is included but fixed. On the Ma side, the corresponding keyframe is included and its pose remains optimizable (our reading: because Ma is the map being moved into Mm's frame). Poses of the covisible keyframes of Km and Ka are optimized too, linked by reprojection errors only.

**If Km is in the active map: close the loop.** The procedure is analogous. A welding window is assembled from the two matched keyframes, duplicated points are fused (which adds links to the covisibility and essential graphs), and a pose-graph optimization spreads the correction over the map.

### Step 7: Full BA

**In:** the map after a loop closure. **Out:** the MAP estimate of the whole map.

After a loop correction, a global BA over all keyframes and points finds the best estimate given the new mid-term and long-term matches. It runs in its own thread so that tracking and mapping are not interrupted. In visual-inertial mode the global BA is only run if the number of keyframes is below a threshold, to avoid a huge computational cost.

## Worked example

**Part 1. The first 15 seconds with an IMU** (numbers from the paper).

| Time | What happens | Scale error |
|---|---|---|
| 0–2 s | Monocular SLAM builds 10 keyframes (4 Hz) and hundreds of points | Scale unknown |
| 2 s | Inertial-only MAP for s, gravity, biases, velocities; map rescaled and aligned with gravity; then joint visual-inertial BA | About 5% |
| 5 s later | Visual-inertial BA again | |
| 15 s later | Visual-inertial BA again. The map is now "mature" | About 1% |
| Every 10 s | Scale-and-gravity refinement, until 100 keyframes or 75 s | |

For comparison, the paper's numbers for others: ORB-SLAM-VI needed 15 s for a first scale estimate, and VI-DSO 20–30 s to reach 1%.

**Part 2. A blackout in a garage.** Toy scenario for illustration, not from the paper. The thresholds are the paper's.

| Moment | Event | What ORB-SLAM3 does |
|---|---|---|
| t = 40 s | The car turns toward a blank wall and headlight glare. Tracked map points drop below 15. | Declares "visually lost". Predicts the pose from the IMU and searches a large window (short-term lost). |
| t = 45 s | Still no matches after 5 s. | Long-term lost. Stores map A as non-active. Starts map B and initializes its IMU again, which takes 2 s of good images. |
| t = 62 s | Map B is 15 s past its IMU initialization. | B is now mature and safe from being discarded. |
| t = 70 s | The car re-enters the first aisle. A new keyframe Ka is created. | DBoW2 returns three candidates. One of them, Km, belongs to map A. |
| | | RANSAC with the Horn algorithm finds T_am in SE(3), since B is mature. Guided matching refines it. Two keyframes covisible with Ka confirm it. Roll and pitch are small. |
| | | B is transformed into A's frame. Duplicated points are fused. Welding BA joins the two around Ka and Km. Essential-graph optimization corrects the rest. One map again, and it is the active one. |

ORB-SLAM2 at t = 45 s would only keep trying to relocalize. If the blackout had come within 15 s of the IMU initialization of map B, map B would have been thrown away.

**Part 3. One real sequence: EuRoC V203,** the hardest one, with fast motion and missing frames in one camera (RMS ATE from Table II).

| System | V203 |
|---|---|
| ORB-SLAM (monocular), ORB-SLAM2 (stereo) | Fail |
| ORB-SLAM3 monocular | Fails |
| ORB-SLAM3 stereo | 0.521 m |
| BASALT (stereo-inertial) | Fails |
| VINS-Mono (monocular-inertial) | 0.244 m |
| ORB-SLAM3 monocular-inertial | 0.027 m |
| ORB-SLAM3 stereo-inertial | 0.024 m |

Read it against the steps above. Pure monocular has neither stereo depth nor an IMU, so fast motion breaks it. Stereo survives by starting new maps and merging them (the paper says it is solved "in most executions"; the V203 column of Figure 4 below shows how much the runs vary). With an IMU, the short-term-lost mechanism bridges the bad frames, and both inertial modes finish at 2–3 cm.

## Results

Accuracy is RMS absolute trajectory error (ATE): the estimated trajectory is aligned with ground truth, and the remaining position error is averaged. Monocular results are aligned with a Sim(3) transformation (free scale), the others with SE(3). Scale error is |1 − s|, where s is the scale of a Sim(3) alignment. Everything runs on an Intel Core i7-7700 CPU at 3.6 GHz with 32 GB of memory and no GPU. ORB-SLAM3 numbers are medians of 10 runs on EuRoC, 3 on TUM-VI and 5 in the multi-session tests.

**EuRoC (11 drone sequences), average RMS ATE**

| Sensors | ORB-SLAM3 | Others |
|---|---|---|
| Monocular | 0.041 m (V203 fails) | ORB-SLAM 0.047 (V103, V203 fail), DSM 0.126, SVO 0.294 (V103 fails), DSO 0.601 |
| Stereo | 0.084 m | ORB-SLAM2 0.044 (V203 fails), SVO 0.159, VINS-Fusion 0.424 (V103, V203 fail) |
| Monocular-inertial | 0.043 m | ORB-SLAM-VI 0.075 (V103 fails), VI-DSO 0.089, VINS-Mono 0.110, ROVIO 0.224, OKVIS 0.231, MSCKF 0.414 |
| Stereo-inertial | 0.035 m | BASALT 0.051 (V203 fails), Kimera 0.119, VINS-Fusion 0.138 |

**EuRoC, ORB-SLAM3 per sequence (RMS ATE in m)**

| Sequence | Monocular / stereo | Mono-inertial / stereo-inertial |
|---|---|---|
| MH01 | 0.016 / 0.029 | 0.062 / 0.036 |
| MH02 | 0.027 / 0.019 | 0.037 / 0.033 |
| MH03 | 0.028 / 0.024 | 0.046 / 0.035 |
| MH04 | 0.138 / 0.085 | 0.075 / 0.051 |
| MH05 | 0.072 / 0.052 | 0.057 / 0.082 |
| V101 | 0.033 / 0.035 | 0.049 / 0.038 |
| V102 | 0.015 / 0.025 | 0.015 / 0.014 |
| V103 | 0.033 / 0.061 | 0.037 / 0.024 |
| V201 | 0.023 / 0.041 | 0.042 / 0.032 |
| V202 | 0.029 / 0.028 | 0.021 / 0.014 |
| V203 | fail / 0.521 | 0.027 / 0.024 |
| Average | 0.041 / 0.084 | 0.043 / 0.035 |

The average scale error is 0.9% for monocular-inertial and 0.6% for stereo-inertial (VI-DSO: 0.7%, ORB-SLAM-VI: 1.1%).

![Figure 4. Robustness on EuRoC. Each small square is the RMS ATE of one of ten runs (rows) on one sequence (columns). Dark blue is near 0, dark red is 0.5 m or more. Top left, monocular: the V203 column is red in every run, and V103 has two red runs. Bottom left, stereo: the V203 column goes from blue to dark red depending on the run. Right, the two inertial modes: blue everywhere. (From the paper.)](fig4.jpg)

**TUM-VI (hand-held fisheye stereo-inertial rig, 28 sequences), range of RMS ATE in m**

| Environment (length) | VINS-Mono / ORB-SLAM3 mono-inertial | BASALT / ORB-SLAM3 stereo-inertial |
|---|---|---|
| Room, 6 seq. (67–146 m) | 0.04–0.20 / 0.01–0.04 | 0.02–0.13 / 0.01 in all six |
| Corridor, 5 seq. (114–322 m) | 0.25–1.56 / 0.02–0.31 | 0.21–0.42 / 0.01–0.21 |
| Magistrale, 6 seq. (458–918 m) | 0.40–5.12 / 0.13–4.89 | 0.60–3.23 / 0.16–1.86 |
| Outdoors, 8 seq. (928–2656 m) | 16.5–133.6 / 7.6–70.8 | 4.1–255.0 / 4.6–54.8 |
| Slides, 3 seq. (289–383 m) | 0.68–0.84 / 0.69–1.06 | 0.32–0.89 / 0.41–0.49 |

Ground truth in TUM-VI exists only at the start and the end of most sequences, so for everything except the room sequences this number is the accumulated drift over the whole path. The values for other systems are taken from the TUM-VI benchmark paper (its March 2020 arXiv version).

**TUM-VI room sequences, all four configurations (average RMS ATE)**

| Monocular | Stereo | Mono-inertial | Stereo-inertial |
|---|---|---|---|
| 0.039 m | 0.068 m | 0.011 m | 0.009 m |

**Multi-session on EuRoC (RMS ATE in m over all sessions of one environment)**

| Configuration | MH01–03 / MH01–05 | V101–103 / V201–203 |
|---|---|---|
| ORB-SLAM3 monocular | 0.030 / 0.058 | 0.058 / 0.284 |
| ORB-SLAM3 stereo | 0.028 / 0.040 | 0.027 / 0.163 |
| ORB-SLAM3 mono-inertial | 0.037 / 0.065 | 0.040 / 0.048 |
| ORB-SLAM3 stereo-inertial | 0.041 / 0.047 | 0.031 / 0.046 |
| CCM-SLAM monocular | 0.077 / not reported | not reported |
| VINS-Mono mono-inertial | not reported / 0.210 | not reported |

![Figure 5. Multi-session stereo-inertial result on TUM-VI: four sequences recorded inside the same building (room1, magistrale1, magistrale5, slides1) end up in one map. Three views of the same result are drawn in one plot (the caption says front, side and top). Look at how the blue, purple and red trajectories lie on top of each other in the corridors: they were recorded separately and merged by the Atlas. (From the paper.)](fig8.jpg)

![Figure 6. TUM-VI outdoors1 from above, drawn on an aerial image. Red: stereo-inertial single-session result, with about 60 m of drift (the red path wanders off the roads). Blue: the same sequence processed after magistrale2 in a multi-session run. (From the paper.)](fig2.jpg)

**Running time on EuRoC V202 (mean, ms)**

| | Monocular / stereo | Mono-inertial / stereo-inertial |
|---|---|---|
| ORB extraction | 12.4 / 15.7 | 12.0 / 15.2 |
| Pose prediction | 1.87 / 2.69 | 0.09 / 0.15 |
| Tracking, total per frame | 21.5 / 31.5 | 23.2 / 33.1 |
| Local BA | 217 / 135 | 121 / 153 |
| Mapping, total per keyframe | 267 / 159 | 192 / 197 |

**Loop and merge time, multi-session V201–V203 (mean, ms)**

| Operation | Monocular / stereo | Mono-inertial / stereo-inertial |
|---|---|---|
| Place recognition per keyframe | 3.9 / 5.3 | 3.5 / 5.9 |
| Map merging, total | 222 / 121 | 287 / 188 |
| Loop closing without full BA | 570 / 119 | no loop / 125 |
| Full BA after a loop | 4135 / 1132 | no loop / 1530 |
| Merges detected | 5 / 4 | 2 / 2 |

How to read these numbers:

- **The stereo average is misleading.** ORB-SLAM3 stereo completes V203 with 0.521 m, and that one value lifts its average to 0.084 m. ORB-SLAM2 fails V203, so its 0.044 m covers ten sequences. On those ten, ORB-SLAM3 averages 0.040 m (our calculation from Table II). The margin over ORB-SLAM2 is real but thin.
- **The EuRoC table mixes protocols.** Its footnotes say that the ORB-SLAM and ORB-SLAM-VI numbers use raw ground truth and the keyframe trajectory, BASALT uses the keyframe trajectory, the VINS-Mono and stereo-inertial VINS-Fusion numbers were produced by the ORB-SLAM3 authors with default settings, and MSCKF, OKVIS and ROVIO come from a third paper. The large gaps are safe; a gap of a few millimeters is not.
- **Mid-term association shows without loops.** The monocular-inertial result is 2.6 times better than VINS-Mono in single sessions (0.043 vs 0.110 m) and 3.2 times better in multi-session (0.065 vs 0.210 m).
- **The IMU buys robustness more than accuracy.** Figure 4 shows it: with an IMU, no run of any sequence turns red. In average accuracy, monocular (0.041 m, with one failure) and monocular-inertial (0.043 m) are nearly the same.
- **A small inconsistency.** The text says stereo-inertial is less accurate than monocular-inertial "for two Machine Hall sequences". In Table II we find only one, MH05 (0.082 vs 0.057 m). The authors' guess at the cause is that the deeper scene makes stereo triangulation, and so the scale, less precise.
- **Monocular beating stereo in the room is an artifact.** In the room table monocular (0.039 m) looks better than stereo (0.068 m). The paper explains that monocular is aligned with seven degrees of freedom (scale is free) and stereo with six, so the monocular number hides its scale error.
- **Outdoors is still odometry.** With few nearby features, scale and accelerometer bias drift, and errors reach 10–70 m. The authors also had to discard points beyond 20 m outdoors, because clouds seen by the fisheye move slowly and cause drift. The text calls ORB-SLAM3 "the best performing system in the outdoor sequences"; in Table III its stereo-inertial mode is best in five of the eight (BASALT is better on outdoors5 and outdoors7, and OKVIS, ROVIO and BASALT are all better on outdoors3).
- **Multi-session helps most there.** Processing outdoors1 after magistrale2 greatly reduces a drift of about 60 m (Figure 6). On EuRoC, pure visual modes can process the hard V103 and V203 once an earlier session's map exists. In Figure 5 the small room sequence provides the loop closures that the long sequences lacked.
- **Speed.** Tracking takes 22–33 ms per frame (30–40 frames per second) and mapping handles 3–6 keyframes per second. The IMU makes pose prediction almost free (0.09 ms against 1.87 ms). Place recognition averages 3.5–5.9 ms per keyframe in Table VII (the text rounds this to "10 ms"), a merge 120–290 ms, and a full BA after a loop 1–4 s in its own thread. With an IMU the system needed only the two merges that join three sequences, while the visual modes needed four or five because they also lost tracking.

## Limitations

- **Low texture is the main failure case,** in the authors' words. Blank walls and dark scenes leave too few ORB features. Systems that track with Lucas-Kanade (VINS-Mono, BASALT) did better on two of the three dark TUM-VI slides sequences.
- **Slow, flat motion.** "In applications with slow motions, or without roll and pitch rotations, such as a car in a flat area, IMU sensors can be difficult to initialize." Their advice is to use stereo.
- **Pure rotation** during exploration gives no depth in monocular-inertial mode.
- **Static world.** Nothing handles moving objects beyond robust outlier rejection (our observation).
- **Evaluation.** Drone and hand-held data only. No car, no rig of more than two cameras. There is no ablation that isolates the gain of the new place recognition (no precision or recall is measured for it), and running time is not compared with other systems; the authors say that would be beyond the scope of the work.
- **Thresholds are not given.** The paper says "a threshold" for the Hamming distance, the number of RANSAC votes, the inlier counts, the roll and pitch check and the keyframe limit for full BA, without values. They are in the code.
- **Scale of the map.** In visual-inertial mode the full BA after a loop is skipped above a keyframe threshold, so very large maps rely on pose-graph optimization.
- **The initialization evidence is elsewhere.** The 5%-in-2-s claim rests on experiments in the authors' earlier paper; this paper only reports final scale errors.

## Questions you might have

**Q. VINS-Mono also closes loops. Why is ORB-SLAM3 more accurate even on sequences without loops?**
Because of mid-term data association. VINS-Mono, like BASALT and Kimera, is visual-inertial odometry with loop closing added: between loop events it only uses points from its recent window. ORB-SLAM3 matches every frame against all map points near the camera, however old, and includes those observations in BA. The paper names this, together with the fast initialization, as "the key of the better accuracy". It is the authors' explanation; there is no ablation that switches mid-term matching off.

**Q. Why does making the scale an explicit variable help?**
The paper cites earlier work for the fact that scale converges much faster when represented explicitly, and does not explain further. Our reading: in ordinary BA the scale is spread over every pose and every point, so changing it means moving thousands of variables in a coordinated way, and the solver gets there slowly. With the trajectory frozen and a single number s, the IMU residuals pull directly on that number.

**Q. Why is the IMU hard to initialize on a car driving on flat ground?**
The paper states the fact ("slow motions, or without roll and pitch rotations") but not the reason. Our reading: scale comes from comparing accelerations seen by the IMU with accelerations of the visual trajectory, so driving at constant speed gives almost no information. And separating accelerometer bias from gravity needs the sensor to tilt, which a car on a flat floor does not do. The paper's own remedies are the 10-second scale-and-gravity refinement and, if possible, stereo.

**Q. If the new place recognition accepts loops earlier, how does it keep precision at 100%?**
By stacking geometric checks: a RANSAC alignment that needs enough votes, guided matching with a second, tighter pass, agreement of three covisible keyframes, and with an IMU a check that roll and pitch are small. The paper says these are meant to "achieve 100% precision" but does not report a measured precision or recall for the new method. In a repetitive place such as a garage that claim would have to be tested.

**Q. When a new map is started, is the old one wasted?**
No. It stays in the Atlas as a non-active map, and its keyframes stay in the shared DBoW2 database. Every new keyframe of the active map is checked against all maps. When a match is found, the active map is transformed into the old map's frame and the two are merged. The same mechanism handles a map from yesterday's session.

**Q. Which sensor configuration should I use?**
The paper is direct: "stereo-inertial SLAM provides the most robust and accurate solution", and the IMU also gives a pose at IMU rate. If a stereo camera is too bulky or costly, monocular-inertial loses little. With slow or flat motion, prefer stereo. For pure monocular with true scale, the authors point to single-image depth networks as promising, in environments like those the network was trained on.

**Q. What do I need to run it?**
A calibrated camera (pinhole or Kannala-Brandt fisheye), for inertial modes an IMU with a known camera-IMU transformation and noise parameters, the ORB vocabulary for DBoW2, and a desktop-class CPU. No GPU is used. At 752×480 the tracking thread needs 22–33 ms per frame on the paper's machine.

## Practical lens

**Where it fits a parking stack.** It is the camera-side baseline for garage localization, and Atlas matches automated valet parking well: map the garage once, save it, and on every later visit relocalize and merge. A reusable map with the car's pose in it is also the input a parking planner such as TargetTree-RRT\* needs.

**What would break on a real car.**

- **IMU initialization on a flat floor.** The paper names this case. Wheel odometry gives metric scale from the first meter and could replace the inertial-only step.
- **Four AVM fisheyes.** Raw fisheye images are supported, and "two cameras with a known transform" points toward multi-camera rigs. But four outward cameras with little overlap are not supported as shipped, and SLAM on the stitched top view is a different problem, the one the weighted GICP AVM SLAM paper (Sensors 2023) works on.
- **Repetitive pillars and lines.** DBoW2 candidates will look alike. The geometric and gravity checks help, but 100% precision in a garage is unproven. The gravity check in particular is weak here: two aisles of a flat garage have the same roll and pitch.
- **Dim light and blank walls.** This is the main failure case, and a garage has plenty of both.
- **Moving cars and pedestrians** are treated as outliers at best.

**What you could try in a week.** Run monocular-inertial ORB-SLAM3 on the raw front fisheye plus IMU over two garage loops. Log the time to IMU initialization, the scale error against wheel odometry, the number of tracking losses and the number of false place recognitions. Then run the second loop as a second session and check whether Atlas merges it.

**Paper opportunity.** Wheel-aided initialization plus multi-session Atlas for AVM fisheyes in garages: metric scale from the wheels on day one, map merging across visits, evaluated by parking accuracy with a parking planner in the loop. In the paper's own structure, this replaces the unknown s of the inertial-only step with a wheel-odometry factor.

**What a 2026 reader should take from it.** Two ideas outlived the code. Mid-term data association is the difference between SLAM and odometry. And "when lost, start a new map and merge later" is the right way to survive failure. Learned systems such as DROID-SLAM beat it on robustness, but usually with a GPU, while ORB-SLAM3 runs on a CPU. It is still the baseline to beat.

## Key terms

- **Bundle adjustment (BA)**: joint optimization of camera poses and 3D points that minimizes reprojection error.
- **Data association**: deciding which observations are the same 3D point, over seconds (short-term), the local map (mid-term), revisits (long-term) or other maps (multi-map).
- **Atlas**: ORB-SLAM3's set of disconnected maps, one active, merged when a common area is found.
- **IMU preintegration**: summarizing all IMU readings between two keyframes as one relative-motion measurement.
- **Mature map**: a visual-inertial map whose scale, gravity and IMU parameters are considered accurate, after the BAs at 5 s and 15 s.
- **Sim(3) / SE(3)**: a rigid transformation with / without an extra scale factor (7 / 6 degrees of freedom).
- **Welding BA**: the local BA over the keyframes on both sides of a merge or loop.
- **RMS ATE**: root-mean-square position error after aligning the estimated trajectory with ground truth.
