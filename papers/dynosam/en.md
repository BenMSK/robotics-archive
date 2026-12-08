> **TL;DR** DynoSAM is an open-source factor-graph framework for Dynamic SLAM. It does not throw away points on moving objects. It tracks them and estimates every object's motion together with the camera trajectory and the static map. It adds a new formulation that estimates object poses directly, and a fairer error metric for object motion. Against VDO-SLAM, the only open-source competitor, its object motion error is on average 28% lower in rotation and 9% lower in translation, but the back-end is far from real time (80–700 s per sequence).

| At a glance | |
|---|---|
| **Task** | Estimate the camera trajectory, the static map, and the SE(3) motion and pose of every moving rigid object, in one optimization |
| **Input → output** | Per frame: RGB, dense depth (RGB-D or stereo), instance masks, dense optical flow, optionally IMU → camera poses, static points, one motion per object per frame, object poses, a point cloud per object |
| **Core idea** | Describe each object by one world-frame rigid motion H that moves all of its points, and build the factors on it: either estimate H itself (WCME) or estimate object poses tied by H = L(k) · L(k−1)⁻¹ (WCPE). Score with a Motion Error that does not depend on where the object frame sits |
| **Tested on** | KITTI tracking (9 sequences), Outdoor Cluster (4), OMD S4U (1) with object ground truth; TartanAir Shibuya (7) and VIODE (6) for the camera only |
| **Headline result** | Object Motion Error 28% (rotation) and 9% (translation) lower than VDO-SLAM on average; full-batch back-end takes 80–700 s |
| **Code** | Open source, C++ with ROS 2 and GTSAM 4.2: github.com/ACFR-RPG/DynOSAM |

## Why this paper

A car is driving down a parking aisle while another car backs out of a slot ahead and a pedestrian crosses. Most SLAM systems treat the backing car and the pedestrian as noise. Points that do not fit the static world are marked as outliers and dropped. The ego pose stays clean, but the information a planner needs most is gone: where the other car is, how fast it moves, and which way it is turning.

Dynamic SLAM keeps those points. It estimates the ego trajectory, the static map and every moving object's trajectory in one optimization. DynoSAM is the most complete open implementation of that idea so far. Read it for a clean explanation of how to write "a rigid object moved" as a factor, a benchmark of where Dynamic SLAM stands, and a code base you can run.

The paper uses the term narrowly. "Dynamic SLAM" here means a system that **optimizes object motions or poses** along with the robot and the map. A system that only removes moving things to protect its own pose (ORB-SLAM3, DynaVINS) is "SLAM in dynamic environments", not Dynamic SLAM.

## Before you read

- **Pose versus motion.** A **pose** says where a frame is: a position and an orientation, written as an SE(3) transform (a 4×4 matrix holding a 3×3 rotation and a 3-vector translation). A **motion** says how a pose changed between two times, and it is also an SE(3) transform. The same physical movement gives different numbers in different reference frames. Most of this paper is about choosing that frame well.
- **The order of multiplication matters.** With SE(3) matrices, A · B is not B · A. If a change is described in the moving frame itself, it multiplies on the **right**: new pose = old pose · change. If it is described in a fixed outside frame, it multiplies on the **left**: new pose = change · old pose. The paper's two kinds of motion differ in exactly this way.
- **Factor graph.** **Variables** are the unknowns (camera poses, 3D points). **Factors** are measurements that tie a few variables together, each with a residual that should be near zero. Solving the graph means finding the values that make all residuals small at once, a nonlinear least-squares problem. "Smoothing and mapping" (the SAM in DynoSAM and GTSAM) means optimizing the whole trajectory, not only the latest pose.
- **The image-level inputs.** **Instance segmentation** gives a mask per object ("these pixels are car #3"). **Optical flow** says where each pixel moved to in the next image. With **depth**, a pixel becomes a 3D point, and the 3D displacement of that point between frames is called **scene flow**.
- **PnP and RANSAC.** Perspective-n-Point (PnP) answers: "I know these 3D points and where each one appears in my image; where is my camera?" RANSAC makes it robust: solve from a few random matches, count how many other matches agree, repeat, and keep the answer with the most agreement. Matches that never agree are outliers.
- **ATE and RPE.** Absolute Trajectory Error measures how far the whole estimated trajectory is from the true one (drift). Relative Pose Error, as used here, compares frame-to-frame relative transforms, so it measures local accuracy.

## The problem

Earlier systems handle moving objects in a few different ways.

| Approach | How it works | Where it fails |
|---|---|---|
| Reject dynamics (ORB-SLAM3, DynaVINS) | Moving points are outliers and are removed | Robust ego pose, but no information about the objects |
| Object pose, object-centric points (DynaSLAM II) | Each object has a pose. Its points are constants in the body frame. A constant-motion prior links poses | Fewer variables, but rigid-body kinematics are not modeled explicitly. The authors' earlier study found poor motion accuracy even with dense points |
| Shape primitives or learned priors (CubeSLAM, DSP-SLAM, TwistSLAM) | Objects are cuboids, quadrics, learned shapes, or bodies with joint constraints | Tied to object classes or to restricted motion; not a general SE(3) motion estimate |
| World-centric motion (VDO-SLAM) | One world-frame motion per object per frame | Accurate motion, but no direct pose, and never formally published |

So there is no agreement on what to estimate: pose or motion, in the object's body frame ("object-centric") or in the world frame ("world-centric"). The authors' earlier work showed that this choice changes both accuracy and convergence, and that the world-centric choice wins "despite requiring more variables".

Comparisons are also unfair. Of the Dynamic SLAM systems compared here, only VDO-SLAM is open-source. Every system places the object's body frame somewhere different, for example at the centroid of the first observed points, and the usual object metric, RPE, changes with that arbitrary choice.

## Key idea

Describe each object's movement with **one rigid-body motion expressed in the world frame**, written ᵂH(k−1→k). The paper calls it the observed motion, or absolute motion. Its key property is that this single transform moves every point of the rigid object from time k−1 to time k:

```
ᵂm(k) = ᵂH(k−1→k) · ᵂm(k−1)
```

In words: take any point on the object at the previous frame, apply H, and you get the same point at the current frame. The equation never mentions where the object's "center" is, so it does not matter where a system puts the body frame.

![Figure 2. A rigid body moves from timestep 1 (left) to timestep 2 (right). Two body frames {A} (green) and {B} (blue) are attached to it, and each has its own, different local motion (green and blue arrows). The red arrow is the observed motion seen from the fixed frame {O}: one transform valid for every point of the body. Bottom right: applying A's local motion to B's pose gives a wrong pose B̂₂. (From the paper.)](fig4.jpg)

Figure 2 is the whole argument in one picture. The green arrow (how frame A moved, seen from A) and the blue arrow (how frame B moved, seen from B) are different transforms, although A and B are bolted to the same body. If you take A's local motion and apply it to B, you get the dashed pose B̂₂, which is not where B really went. The red arrow has no such problem.

**An analogy.** Two children ride a merry-go-round, one near the edge and one near the middle. Ask each child how they moved and you get two different stories: the outer child travelled several metres, the inner one barely moved. A parent standing outside sees one thing: the whole platform turned by a quarter. That description applies to both children and to every bolt on the platform. The children's stories are local motions. The parent's is the observed motion.

On this foundation the paper builds two back-ends and one metric.

| | What is a variable | How you get the other |
|---|---|---|
| **WCME** (World-Centric Motion Estimator, from VDO-SLAM) | The motion H for every object and frame | Pose: chain the motions from a first pose, which can be placed anywhere (e.g. the centroid of the first observed points) |
| **WCPE** (World-Centric Pose Estimator, new here) | The object pose L for every object and frame | Motion: H = L(k) · L(k−1)⁻¹ |

Both keep every dynamic point in the **world** frame, with a new variable per frame. That is the difference from DynaSLAM II-style pose estimators, and it is what keeps the rigid-body model explicit.

| | Before (object-centric pose) | This paper (world-centric) |
|---|---|---|
| Object points | One constant per point, in the body frame | One variable per point **per frame**, in the world frame |
| Link between frames | A motion prior between poses | The rigid-body equation itself, one factor per tracked point |
| Depends on where the body frame is | Yes | No |
| Graph size | Small | Large and dense |

The metric is **Motion Error (ME)**. Take the estimated world-frame motion, re-express it in the **ground-truth** object frame, and compare it there with the ground-truth motion. Every system is then judged in the same frame, wherever it placed its own. Object RPE does not have this property, and an error measured directly in the world frame grows with the object's distance from the origin.

## How it works

```flow
1. Preprocess four images | RGB and dense depth (RGB-D or stereo), YOLOv8 instance masks, RAFT dense optical flow.
2. Track features | Static: at least 800 sparse keypoints. Dynamic: about 800 points inside the mask of each moving object.
3. Estimate frame-to-frame motion | PnP + RANSAC gives the camera pose from static points and each object's motion from its own points.
4. Refine per object | Joint optical-flow refinement, then a 3D motion-only refinement, one thread per object.
5. Build the factor graph | Camera poses, static points, dynamic points at every frame, and object motions (WCME) or poses (WCPE).
6. Optimize and output | Levenberg–Marquardt in GTSAM 4.2, full batch or sliding window; then convert to poses, motions and maps.
```

![Figure 5. The system diagram, cropped to the front-end and back-end. Left: the four inputs. Middle: static tracking (green) and dynamic tracking (blue) feed motion estimation, where PnP + RANSAC is followed by two refinement steps. Right: the back-end builds the factor graph of either formulation and optimizes it. (From the paper.)](fig5.jpg)

Steps 1–4 are the **front-end**: it runs per frame, produces measurements and a first guess. Steps 5–6 are the **back-end**: it takes all of that and makes it globally consistent. The paper's contribution is mainly the back-end, and its formulations work with any front-end that delivers tracked 3D points with object labels.

Notation used below, all in the world frame unless said otherwise: `X(k)` is the camera pose at frame k, `L(k)` an object's pose, `H(k−1→k)` an object's motion, `m(k)` a 3D point at frame k (a static point has no k), and `z` a measurement.

### Step 1: Preprocess four images

**In:** a raw RGB frame plus depth. **Out:** four aligned images per time step.

- **RGB**, undistorted and aligned with the depth image.
- **Dense depth**, from an RGB-D camera or from stereo.
- **Instance segmentation**, where background pixels are 0 and object pixels are 1 … n. The paper uses YOLOv8.
- **Dense optical flow**, one 2D vector per pixel. The paper uses RAFT.

Flow and masks are computed online as part of the pipeline. The paper says depth and flow can come from classical or learned methods, as long as they are dense.

Depth turns every tracked pixel into a 3D measurement in the camera frame:

```
z3D = π⁻¹(z2D, d)
```

Here z2D is the pixel, d its depth, and π⁻¹ the back-projection of the camera model (pinhole). In words: shoot a ray through the pixel and stop at distance d. This is why the whole method works on 3D points and needs depth at every frame.

### Step 2: Track features

**In:** the four images. **Out:** two sets of tracked points per frame, static and dynamic, each with a 2D pixel, a 3D point and a track id that stays the same across frames.

**Static tracking.** Sparse keypoints (Shi-Tomasi corners indoors, ORB outdoors) are tracked with the Lucas-Kanade tracker, then checked geometrically. Adaptive non-maximal suppression (ANMS) removes weak keypoints and spreads the rest evenly over the image, while keeping at least 800. When the number of inlier tracks drops below that, new keypoints are detected.

**Dynamic tracking.** Three things happen here.

- Segmentation networks do not keep the same label for the same object over time, so the masks are tracked first (with a multi-object tracker, ByteTrack) and relabeled with one consistent id j per object.
- A mask says "this is a car", not "this car is moving". A scene-flow test (from the VDO-SLAM line of work) separates moving objects from standing ones, and only moving objects are tracked. The threshold is not given in this paper.
- Inside each moving mask, keypoints are sampled uniformly and followed with the dense optical flow, about 800 per object where possible. Dense coverage of the visible object is needed for a stable motion estimate. Only points that were inliers in the previous frame are carried on.

**Why two different trackers?** The static world is large and textured, so a few hundred good corners are enough. An object may cover a small patch of the image with little texture, so the method takes many points on it and trusts the dense flow to match them.

All features start as inliers. The next two steps mark some of them as outliers.

### Step 3: Estimate frame-to-frame motion

**In:** tracked points of frame k−1 (in 3D) and frame k (as pixels). **Out:** a first camera pose X(k) and a first motion H(k−1→k) for every moving object.

**Camera pose.** The solver looks for the pose that makes static 3D points land on their tracked pixels:

```
r = z2D(k) − π( X(k)⁻¹ · m )
```

m is a static point in the world, X(k)⁻¹ · m is that point seen from the camera, π projects it to a pixel, and z2D(k) is where the tracker found it. The residual r is the reprojection error in pixels. A P3P solver inside RANSAC (the OpenGV implementation) gives X(k) and rejects bad tracks.

**Object motion.** For a point on a moving object, the point itself moved between the frames. Its predicted pixel is

```
r = z2D(k) − π( X(k)⁻¹ · H(k−1→k) · m(k−1) )
  = z2D(k) − π( G · m(k−1) ),     with G = X(k)⁻¹ · H(k−1→k)
```

Read the first line right to left: take the point at k−1, move it with the object (H), bring it into the camera at k (X(k)⁻¹), project it. The second line is the trick. The product G is a single unknown SE(3) transform, so the equation has the same form as the camera equation. The same PnP + RANSAC code solves for G from one object's points, and the motion follows from the already known camera pose:

```
H(k−1→k) = X(k) · G
```

In words: to a PnP solver, a moving object seen by a known camera looks like a static object seen by a "virtual camera". Solve for the virtual camera, then remove the real camera's pose. RANSAC again marks tracks that do not fit the object's motion as outliers, for example points that slid onto the background.

### Step 4: Refine per object

The PnP result is a minimal-solver estimate. Two refinements follow, and each one updates the inlier set. Objects are assumed to move independently, so each object runs in its own thread.

**4a. Joint optical-flow refinement** (taken from VDO-SLAM). The match in frame k came from optical flow, and flow has errors. So the flow is made a variable too:

```
r_flow  = z2D(k−1) + f − π( θ · m(k−1) )
minimise  Σ_i ρ(‖r_flow‖²)  +  Σ_i ‖f − f_measured‖²
```

f is the flow vector of point i, so z2D(k−1) + f is "where the point is in frame k". θ is the transform being refined: X(k)⁻¹ for static points, G for an object's points. ρ is a robust cost. The second sum is a prior that keeps each flow vector near its measured value. In words: let each match shift a little if that makes all matches agree with one rigid transform, but not far from what the flow network said. Points with a large reprojection error are removed.

**4b. Motion-only refinement** (new in this paper). Steps 3 and 4a minimise pixel errors. This step uses the 3D rigid-body equation directly. A small factor graph is built for one object and two frames.

![Figure 6. The motion-only refinement graph for one object between frames k−1 and k. Grey: the two camera poses, each pinned by a strong prior (black squares). Orange: the object's points at k−1 (left) and at k (right); only two of n tracks are drawn. Green: the single motion H being refined. Purple squares: one 3D motion factor per tracked point, all attached to the same H. (From the paper.)](fig8.jpg)

In Figure 6, follow one row: point at k−1, purple factor, point at k. Every row connects to the same green H in the middle. That is "all points share one motion" drawn as a graph. The cost has three parts:

```
minimise   ‖prior on X(k−1)‖² + ‖prior on X(k)‖²          (camera poses nearly fixed)
         + Σ_points ‖ z2D − π( X⁻¹ · m ) ‖²                (each point agrees with its pixel)
         + Σ_points ‖ m(k) − H · m(k−1) ‖²                 (each pair agrees with one H)
```

The camera priors use σ = 0.0001, so in practice the cameras do not move and only H and the object's points adjust. The solver is Levenberg–Marquardt. The authors report that this 3D step "significantly enhances estimation accuracy" and finds outliers the 2D steps missed; they give no ablation table for it. (The paper's equation uses the 2D reprojection residual for the white factors, while the figure labels them φ3D,R. We follow the equation.)

**Why refine at all, when a back-end follows?** Two reasons, both our reading of the design. A nonlinear back-end needs a good starting point, and outliers are much cheaper to remove per object and per frame than inside a graph with tens of thousands of variables.

### Step 5: Build the factor graph

**In:** per frame, the camera pose, the object motions and all inlier measurements from the front-end. **Out:** one nonlinear least-squares problem.

Every factor has a residual r and a covariance Σ. Under Gaussian noise the most likely state is the one that minimises the sum of ‖r‖²_Σ over all factors, where ‖r‖²_Σ = rᵀ Σ⁻¹ r means "the squared error, measured in units of the expected noise". A residual of 0.1 m counts four times as much with σ = 0.05 m as with σ = 0.1 m.

![Figure 3. The WCME factor graph over three frames. Grey: camera poses X. Blue: static points. Orange: one point on a moving object, with a separate variable at each frame. Green: object motions H. The pink factors tie two consecutive positions of the point to the motion between them. The blue factor on top smooths consecutive motions. (From the paper.)](fig2.jpg)

Read Figure 3 from the bottom up. The blue static points are single variables seen from several cameras, as in any SLAM system. The orange dynamic point appears three times, once per frame, because it is somewhere else in the world at each frame. The pink factors between consecutive copies are where the object motion enters.

**WCME variables:** every camera pose X(k), every object motion H(k−1→k), every static point, and every dynamic point at every frame. Four kinds of factor connect them.

**(1) Point measurement factor**, for static and dynamic points alike:

```
r_point = z3D(k) − X(k)⁻¹ · m(k)
```

z3D(k) is the measured 3D point in the camera frame, and X(k)⁻¹ · m(k) is the world point brought into the camera frame. In words: the point in the map, seen from the camera, should be where the depth camera measured it. A static point is initialised as m = X(k) · z3D(k) the first time it is seen. A dynamic point is initialised that way at every frame.

**(2) Odometry factor** between consecutive camera poses:

```
r_odom = log( T(k−1→k)⁻¹ · X(k−1)⁻¹ · X(k) )
```

X(k−1)⁻¹ · X(k) is the relative camera motion according to the current estimate, and T is the relative motion measured by the front-end (or by IMU preintegration). Their "difference" is a transform that should be the identity. The log maps it to six numbers, three for rotation and three for translation, which are zero at identity.

**(3) Object motion factor**, one per tracked point per pair of frames. It joins three variables (two points and one motion), which is why the paper calls it ternary:

```
r_motion = m(k) − H(k−1→k) · m(k−1)
```

This is the key equation turned into a residual. A two-line example with the numbers of the worked example below: if H predicts that a door handle moves from (11, 6) to (9, 6) and the point variable at k sits at (9.05, 5.98), the residual is (0.05, −0.02) m. With 800 tracked points on a car, 800 such factors vote on the same six numbers of H.

**(4) Object smoothing factor**, between consecutive motions of the same object:

```
r_smooth = log( H(k−2→k−1)⁻¹ · H(k−1→k) )
```

In words: the motion from k−1 to k should equal the motion from k−2 to k−1. This is a constant-motion prior, and it stops the estimated motion from jumping between frames. If a car advanced 0.5 m in the last frame and 0.3 m in this one, the factor reports a 0.2 m residual and pulls the two motions together; the 800 motion factors pull the other way. (Toy numbers for illustration, not from the paper.)

Is a constant-motion prior valid in the world frame? Appendix B shows that if an object's motion is constant in its own body frame, its world-frame motion is constant too, so the factor is consistent. It also shows the catch. When the body-frame motion **changes** by a small transform Δ, the change seen in the world frame is L · Δ · L⁻¹, where L is the object's pose. The further the object is from the world origin, the larger that looks. The authors therefore set the covariance of the smoothing factor "to a sufficiently large value" for their smaller-scale experiments. The paper does not list the covariance values of any factor.

**The full WCME cost** adds everything up:

```
minimise   ‖prior on X(0)‖²  +  Σ ‖r_odom‖²
         + Σ_static points  ρ(‖r_point‖²)
         + Σ_dynamic points ρ(‖r_point‖²)
         + Σ_objects Σ_points ρ(‖r_motion‖²)
         + Σ_objects ‖r_smooth‖²
```

ρ is the Huber function: quadratic for small residuals and linear for large ones, so a bad track that survived the front-end cannot dominate. The prior on the first camera pose fixes the world frame.

**WCPE: the same graph with poses.**

![Figure 4. The WCPE factor graph over the same three frames. The only change from Figure 3 is the top: the green motions are replaced by yellow object poses L, one per frame. Each pink factor now touches two poses and two copies of the point, and the blue smoothing factor touches three poses. (From the paper.)](fig7.jpg)

Compare Figure 4 with Figure 3: only the top row changed. WCPE makes the object pose L(k) the variable and substitutes H = L(k) · L(k−1)⁻¹ into factors (3) and (4):

```
r_motion,LL = m(k) − L(k) · L(k−1)⁻¹ · m(k−1)
r_smooth,LL = log( ( L(k−1) · L(k−2)⁻¹ )⁻¹ · ( L(k) · L(k−1)⁻¹ ) )
```

The first is the same motion residual, now joining four variables (quaternary). The second is the same constant-motion prior, now joining three consecutive poses. The points stay in the world frame, which is the difference from DynaSLAM II. Because the absolute motion does not care where the body frame is, L can be initialised anywhere on the object. DynoSAM initialises it at each time step from the centroid of the points seen in that frame, which turns out to be WCPE's weak spot (see Results).

**Cost of the design.** Every dynamic point gets a new variable at every frame. Our arithmetic, not the paper's: one object with 800 tracked points over 100 frames gives up to 80,000 point variables, against 800 in an object-centric formulation. The graph is much bigger and denser than in static SLAM, with ternary and quaternary factors.

### Step 6: Optimize and output

All problems are solved with Levenberg–Marquardt in GTSAM 4.2. There are two modes.

- **Full batch.** All frames of the sequence in one optimization. All results use this unless stated.
- **Sliding window.** A smaller batch problem is solved every w frames, and estimates from the previous window initialise the overlapping variables. The paper uses a window of 20.

Whatever the formulation estimates, a final step converts it to a common output: camera poses, object motions, object poses and the map. For WCME the poses are not variables, so they are recovered by chaining motions from a first pose:

```
L(k) = H(k−1→k) · … · H(s→s+1) · L(s)
```

s is the first frame in which the object was seen. The first pose L(s) only anchors the trajectory and can be put anywhere; by default it is the centroid of the first observed points with identity orientation. For the evaluation the authors set L(s) from the ground truth, so that estimated and true trajectories start in the same frame. For WCPE the motions are computed from the poses with H = L(k) · L(k−1)⁻¹.

For the VIODE experiments an IMU is added to the back-end with the standard preintegration factor. There is no loop closure. The paper does not state the computer used for the timings.

## Worked example

**Part 1. Why the frame matters.** Toy numbers for illustration, not from the paper. Work in 2D. A car's center is at (10, 5) m in the world. Between two frames it turns 90° to the left on the spot. System A puts the body frame at the car's center. System B puts it at the front bumper, 2 m ahead.

| Description | Rotation | Translation |
|---|---|---|
| Local motion, system A (center) | 90° | 0 m |
| Local motion, system B (bumper) | 90° | 2.83 m, from (12, 5) to (10, 7) |
| Observed motion ᵂH, any system | 90° | (15, −5) m |

Both systems are correct, yet one reports "0 m" and the other "2.83 m". That is the RPE problem. The observed motion is the same for both. Check it on three points with H·p = R·p + t, where R is the 90° rotation and t = (15, −5):

| Point on the car | Before | After applying H |
|---|---|---|
| Center | (10, 5) | (−5, 10) + t = (10, 5) |
| Front bumper | (12, 5) | (−5, 12) + t = (10, 7) |
| A door handle | (11, 6) | (−6, 11) + t = (9, 6) |

One transform moves all three correctly. Each tracked point gives one motion factor, so 800 points on the car vote for the same H.

Notice the translation part of ᵂH: (15, −5) m, although the car's center did not move at all. In the world frame, the numbers in H depend on how far the object is from the origin. This is why ME moves H into the ground-truth object frame before measuring the error.

**Part 2. The same car, scored three ways.** Still toy numbers. Suppose a system estimates a 91° turn about the car's center instead of 90°. The true mistake is 1° of rotation and nothing else.

| Where the error is measured | Rotation error | Translation error |
|---|---|---|
| World frame, car at (10, 5), 11.2 m from the origin | 1° | 0.20 m |
| World frame, same car at (100, 50), 112 m from the origin | 1° | 1.95 m |
| Ground-truth object frame (ME) | 1° | 0 m |

The world-frame translation error is 2 · sin(0.5°) times the distance to the origin: the 1° mistake swings the whole lever arm. The same estimate looks ten times worse just because the car is ten times further away. ME removes the lever arm by first moving the estimated motion into the ground-truth object frame (the formula is in Results), and it reports what actually went wrong.

**Part 3. A real object from the paper: the cyclist in KITTI 00.** A cyclist ("object 2") is not rigid: the legs move. The paper follows it through the whole pipeline.

| Stage | What happens | What the paper shows |
|---|---|---|
| Front-end | Points in the cyclist's mask are tracked. PnP and two refinements give one H per frame | Noisy ME: rotation spikes beyond ±5°, translation errors up to about 0.3 m (read from Figure 8a) |
| Back-end (WCME) | Motion and smoothing factors over all frames are optimized together | Errors shrink to roughly ±2° and ±0.1 m (Figure 8b) |
| Pose recovery | Motions are chained from the first pose | A smooth trajectory along the ground truth (Figure 8c) |
| Prediction | Poses and velocities go into Trajectron++ | Figure 12, under Results |

![Figure 8, panels (a) and (b). Per-frame Motion Error of the cyclist on KITTI 00. Top row: rotation error. Bottom row: translation error. Left: front-end estimates before optimization, with large spikes. Right: after back-end optimization, much smaller and smoother. (From the paper.)](fig6.jpg)

In Figure 8, compare the left column with the right one at the same vertical scale. The spikes on the left are single frames where the front-end's motion was off. On the right the smoothing factor and the longer point tracks have removed them. (The paper's caption says translation is on top, but the axes show rotation on top.)

The authors' hypothesis is that an object does not have to be perfectly rigid. If it has one predominant motion and enough points can be tracked, the method recovers its overall trajectory.

## Results

**Setup.** Object ground truth exists for three datasets: KITTI tracking (9 driving sequences), Outdoor Cluster (4 simulated driving sequences) and OMD "swinging 4 unconstrained" (S4U: four cubes swinging freely, hand-held camera, Vicon ground truth). Two more have camera ground truth only: TartanAir Shibuya (over 30 walking people) and VIODE (a UAV in a city and a parking lot, with full occlusions and low light).

![Figure 7, panels (a)–(c). The three datasets with object ground truth. (a) KITTI tracking: real driving. (b) OMD: four numbered cubes swinging in a room. (c) Outdoor Cluster: simulated driving. (From the paper.)](fig9.jpg)

![Figure 7, panels (d)–(e). The two camera-only datasets. (d) TartanAir Shibuya: many walking people. (e) VIODE: a truck fills almost the whole image, so there are nearly no static features left. (From the paper.)](fig11.jpg)

Panel (e) of Figure 7 is worth a second look: this is what "full occlusion by a dynamic object" means, and it explains the VIODE numbers below.

Object baselines are VDO-SLAM (run by the authors on the same preprocessed data), MVO (results for two sequences supplied by its authors), ClusterSLAM and DynaSLAM II (numbers from their papers). Camera baselines add AirDOS, ORB-SLAM3 and DynaVINS.

**How errors are computed.** For an error transform E(k) at each frame, the paper reports the root-mean-square over the sequence, separately for the translation part (its length in m) and the rotation part (its angle in °).

```
ATE(k) = M_gt(k)⁻¹ · M(k)
RPE(k) = ( M_gt(k−1)⁻¹ · M_gt(k) )⁻¹ · ( M(k−1)⁻¹ · M(k) )
ME(k)  = H_gt,local(k)⁻¹ · ( L_gt(k−1)⁻¹ · H(k−1→k) · L_gt(k−1) )
```

- **ATE** compares the estimated pose M with the true pose at the same time. Used for the camera only.
- **RPE** compares the frame-to-frame relative pose of the estimate with that of the ground truth. For objects it compares two local motions that live in two different body frames, the system's and the ground truth's, which is the flaw.
- **ME** takes the estimated world-frame motion H, moves it into the ground-truth object frame with L_gt(k−1), and compares it with the ground-truth local motion. Only ground-truth poses are needed for the conversion, so any system that can output a world-frame motion can be scored.

Estimated trajectories are aligned to the ground truth with Umeyama's method, only objects seen in at least 3 consecutive frames are counted, and errors are averaged over all objects in a sequence.

![Figure 1. DynoSAM's output on OMD S4U. (a) Camera trajectory (green), static map (black) and a separate point cloud for each of the four cubes. (b) Tracked features in the image. (c) The dynamic map seen from the camera, with each cube's trajectory. (From the paper.)](fig1.jpg)

**Object motion on KITTI (ME, rotation ° / translation m, lower is better)**

| Sequence | VDO-SLAM | WCPE | WCME |
|---|---|---|---|
| 00 | 1.38 / 0.11 | 1.23 / 0.09 | 1.29 / 0.15 |
| 01 | 2.15 / 0.35 | 0.91 / 0.40 | 0.86 / 0.34 |
| 02 | 1.68 / 0.43 | 0.95 / 0.73 | 1.06 / 0.4 |
| 03 | 0.39 / 0.15 | 0.27 / 0.15 | 0.26 / 0.15 |
| 04 | 2.8 / 0.38 | 0.76 / 0.1 | 1.01 / 0.09 |
| 05 | 0.48 / 0.19 | 0.56 / 0.14 | 0.49 / 0.13 |
| 06 | 2.8 / 0.11 | 2.8 / 0.22 | 0.39 / 0.11 |
| 18 | 0.36 / 0.16 | 1.15 / 0.31 | 0.6 / 0.20 |
| 20 | 0.47 / 0.57 | 0.39 / 0.39 | 0.33 / 0.05 |

MVO on KITTI 00: 3.36° / 0.27 m.

**Object motion on Outdoor Cluster and OMD (ME, ° / m)**

| Sequence | VDO-SLAM | WCPE | WCME |
|---|---|---|---|
| Outdoor Cluster L1 | – | 0.86 / 0.07 | 0.82 / 0.08 |
| Outdoor Cluster L2 | – | 0.74 / 0.08 | 0.70 / 0.06 |
| Outdoor Cluster S1 | – | 0.68 / 0.03 | 0.69 / 0.04 |
| Outdoor Cluster S2 | – | 2.40 / 0.13 | 2.36 / 0.15 |
| Outdoor Cluster average | – | 1.17 / 0.08 | 1.14 / 0.08 |
| OMD S4U | 0.96 / 0.02 | 1.6 / 0.07 | 0.71 / 0.02 |

MVO on OMD S4U: 1.1° / 0.03 m.

**Per-cube ME on OMD S4U (WCME; cubes 1–4 are top left, top right, bottom left, bottom right)**

| Cube | VDO-SLAM | MVO | DynoSAM |
|---|---|---|---|
| 1 | 1.256° / 0.0243 m | 0.542° / 0.0169 m | 1.138° / 0.0214 m |
| 2 | 0.770° / 0.0234 m | 0.843° / 0.0269 m | 0.544° / 0.0233 m |
| 3 | 0.907° / 0.0148 m | 1.648° / 0.0232 m | 0.443° / 0.0086 m |
| 4 | 0.927° / 0.0293 m | 0.854° / 0.0309 m | 0.474° / 0.0291 m |

**Object pose (RPE, rotation ° / translation m)**

| Sequence | VDO-SLAM | WCPE | WCME |
|---|---|---|---|
| KITTI 00 | 1.40 / 0.28 | 1.27 / 0.43 | 1.38 / 0.27 |
| KITTI 01 | 1.25 / 0.34 | 0.89 / 1.18 | 0.80 / 0.32 |
| KITTI 02 | 1.34 / 0.30 | 1.02 / 2.0 | 1.06 / 0.79 |
| KITTI 03 | 0.32 / 0.20 | 0.27 / 0.67 | 0.27 / 0.19 |
| KITTI 04 | 1.04 / 0.94 | 0.74 / 1.28 | 1.04 / 0.92 |
| KITTI 05 | 0.64 / 0.17 | 0.6 / 2.6 | 0.62 / 0.16 |
| KITTI 06 | 1.49 / 0.46 | 3.00 / 1.84 | 2.74 / 0.48 |
| KITTI 18 | 0.38 / 0.13 | 1.38 / 2.17 | 1.16 / 0.2 |
| KITTI 20 | 0.47 / 0.09 | 0.37 / 0.09 | 0.33 / 0.12 |
| Outdoor Cluster average | – | 1.68 / 1.33 | 1.56 / 1.27 |
| OMD S4U | 3.3 / 0.06 | 4.1 / 0.06 | 3.2 / 0.04 |

Other systems: MVO has 2.7° / 0.28 m on KITTI 00 and 3.1° / 0.05 m on OMD. ClusterSLAM's Outdoor Cluster average is 10.3° / 8.65 m.

**The paper's own summary: average improvement of WCME over each system**

| Metric | vs VDO-SLAM | vs ClusterSLAM | vs MVO |
|---|---|---|---|
| ME rotation | +28% | – | +49% |
| ME translation | +9% | – | +39% |
| RPE rotation | −9% | +660% | −9% |
| RPE translation | +4% | +681% | +12% |

**Camera trajectory on KITTI (ATE in m, lower is better)**

| Sequence | DynaSLAM II | VDO-SLAM | DynoSAM |
|---|---|---|---|
| 00 | 1.29 | 3.37 | 0.82 |
| 01 | 2.31 | 6.74 | 2.00 |
| 02 | 0.91 | 2.47 | 0.73 |
| 03 | 0.69 | 2.12 | 0.82 |
| 04 | 1.42 | 4.53 | 2.01 |
| 05 | 1.34 | 3.8 | 1.58 |
| 06 | 0.19 | 0.45 | 0.31 |
| 18 | 1.09 | 9.94 | 1.84 |
| 20 | 1.36 | 7.82 | 1.26 |

WCME and WCPE have the same camera ATE on every KITTI, Outdoor Cluster and OMD sequence, so one column is shown. MVO has 1.53 m on KITTI 00.

**Camera trajectory elsewhere (ATE in m)**

| Dataset | DynoSAM | Others |
|---|---|---|
| Outdoor Cluster L1 / L2 / S1 / S2 | 0.61 / 0.52 / 0.09 / 0.13 (average 0.34) | ClusterSLAM average 0.53 |
| OMD S4U | 0.11 | MVO 0.05, VDO-SLAM 0.19, DynaSLAM II 0.21 |

**TartanAir Shibuya (camera ATE in m)**

| Sequence | AirDOS | VDO-SLAM | DynoSAM WCPE / WCME |
|---|---|---|---|
| Standing Human I | 0.06 | 0.10 | 0.03 / 0.02 |
| Standing Human II | 0.02 | 0.61 | 0.03 / 0.04 |
| Road Crossing (Easy) III | 0.10 | 0.38 | 0.02 / 0.02 |
| Road Crossing (Easy) IV | 0.03 | 0.39 | 0.02 / 0.02 |
| Road Crossing (Easy) V | 0.02 | 0.22 | 0.03 / 0.04 |
| Road Crossing (Hard) VI | 0.22 | 0.24 | 0.04 / 0.03 |
| Road Crossing (Hard) VII | 0.56 | 0.66 | 0.18 / 0.19 |

**VIODE, with IMU (camera ATE in m; † = DynoSAM diverges without the IMU)**

| Sequence | DynaVINS | ORB-SLAM3 | DynoSAM |
|---|---|---|---|
| City Day, Mid | 0.104 | 0.217 | 2.515 |
| City Day, High † | 0.150 | fails | 2.128 |
| City Night, Mid | 0.194 | 1.693 | 1.360 |
| City Night, High † | 0.147 | 3.006 | 2.560 |
| Parking Lot, Mid † | 0.056 | fails | 1.377 |
| Parking Lot, High † | 0.065 | fails | 0.764 |

On the same six sequences DynoSAM's frame-to-frame RPE is 0.005–0.020 m and 0.036–0.190°, against 0.015–0.027 m and 0.087–0.126° for DynaVINS. DynoSAM is better in translation on all six and in rotation on four.

How to read these numbers:

- **Object motion is the strong point.** Averaged over sequences, WCME's ME is 28% (rotation) and 9% (translation) better than VDO-SLAM, and 49% and 39% better than MVO. The paper highlights OMD, the sequence with the hardest dynamics (34% and 21%). On the four cubes, DynoSAM beats VDO-SLAM on every cube and MVO on three of four in rotation.
- **But not everywhere.** The text says VDO-SLAM is still better on KITTI 05, 06 and 18, and promises to look at tracking quality. In the table this holds for 18 on both metrics and for 05 marginally. For 06 it holds only for RPE (1.49° versus 2.74°); by ME the table gives WCME 0.39° and VDO-SLAM 2.8°. Text and table do not fully agree here.
- **RPE and ME tell different stories.** Object RPE rotation is 9% worse than both VDO-SLAM and MVO on average. The authors argue ME is the fairer metric and report both.
- **VDO-SLAM shares the same motion formulation.** The gap comes from the solver (GTSAM versus g2o), the front-end and the tracking. Errors are averaged over all objects, so on sequences with many objects (KITTI 18) which objects get tracked changes the average a lot.
- **ClusterSLAM and DynaSLAM II.** ClusterSLAM's average object RPE on Outdoor Cluster is 10.3° and 8.65 m, against 1.56° and 1.27 m for WCME. The "+660%" and "+681%" in the summary table equal these ratios (6.6× and 6.8×) written as percentages; the text says "upwards of 6 times". Against DynaSLAM II's published numbers, object pose errors are 91% (rotation) and 36% (translation) lower, and on the four OMD cubes the per-object ATE is 0.09 / 0.21 / 0.08 / 0.15 m against 0.41 / 0.37 / 1.09 / 0.28 m.
- **WCME versus WCPE.** The paper says the average difference is 0.06 m and 0.11°, with only three sequences (KITTI 03, 06, 20) clearly different. The reason given is initialization: each new pose starts from the centroid of the points seen at that frame, which jumps when only part of the object is visible. Our reading of the tables: the "comparable" claim fits ME, but WCPE's object RPE translation is much worse on KITTI (2.6 m against 0.16 m on sequence 05, 2.17 m against 0.2 m on 18), which the text does not discuss. If you need object poses, check this before choosing WCPE.
- **Camera accuracy is comparable, not better.** DynoSAM has the lowest ATE on KITTI 00, 01, 02 and 20; DynaSLAM II is lower on 03, 04, 05, 06 and 18. The authors blame their conservative motion segmentation, which leaves fewer static tracks in scenes with many objects. For frame-to-frame RPE the paper says that where DynoSAM is worse than another system, the gap is at most 0.02° and 0.02 m. That fits WCME on KITTI, Outdoor Cluster and OMD; on two VIODE sequences the rotation gap to DynaVINS is larger (0.190° against 0.096° on City Night High).
- **VIODE shows the limit.** With IMU preintegration DynoSAM finishes all six sequences (ORB-SLAM3 fails on three), but without the IMU it diverges on four of them. DynaVINS has 7 to 25 times lower ATE because it survives the moments of full occlusion (Figure 7e) better. DynoSAM's local accuracy (RPE) is fine; the drift comes from those moments.
- **Downstream use is qualitative.** The estimates feed DynORecon (a mesh of each cube) and Trajectron++ (Figure 12), without numbers.

**Full batch versus sliding window (average object ME, WCME)**

| Sequence | Full batch | Sliding window (20 frames) |
|---|---|---|
| KITTI 00 | 1.11° / 0.072 m | 1.039° / 0.065 m |
| OMD S4U | 0.729° / 0.022 m | 0.659° / 0.021 m |

The sliding window is marginally better on average. The authors' explanation is that an object's motion far in the past says little about its motion now, so optimizing over the whole trajectory may be unnecessary. The per-frame plot (the paper's Figure 9) shows full batch is slightly more consistent: on KITTI 00 the sliding window has a larger error between frames 70 and 85, at a window overlap. Note that these full-batch numbers differ from the main table for the same sequences (1.29° / 0.15 m and 0.71° / 0.02 m). The paper does not explain it; this table averages per-frame errors while the main table is an RMSE, which is likely the reason (our reading).

**Runtime.**

![Figure 10. Front-end runtime per frame. (a) Feature tracking: the whole tracker stays mostly under 50 ms. (b) Motion estimation on a log axis: PnP takes about a millisecond, the optical-flow refinement tens of milliseconds, and the motion refinement (right, green) hundreds of milliseconds with a tail above one second. (From the paper.)](fig10.jpg)

Look at panel (b) of Figure 10 and remember that the axis is logarithmic: each box is roughly ten times slower than the one to its left.

| Stage | Time |
|---|---|
| Feature tracking (detection, matching, verification) | under 50 ms per frame |
| Motion estimation (camera and all objects) | about 100 ms per frame on average |
| Motion refinement (Step 4b) | about 250 ms **per object**, varying with the number of points |
| Back-end, full batch | 80–700 s per sequence |
| Back-end, sliding window of 20 | about 16 s per solve |

![Figure 12. Trajectron++ predictions for the cyclist on KITTI 00, trained on DynoSAM's poses and velocities. Orange dot: current position. Purple dot: true position 30 steps later. Red dot: predicted position 30 steps later. (a) With only 1 observed state the prediction goes straight and misses the curve. (b) With 4 observed states it lands close to the true future. (From the paper.)](fig3.jpg)

In Figure 12, compare the red and purple dots in the two panels. The predictor (trained from scratch on DynoSAM's output for KITTI tracking) needs a few frames of pose and velocity history before its forecast bends with the road. The two snapshots are frames 67 and 103 of the cyclist's track.

## Limitations

- **Far from real time.** Motion refinement alone costs about 250 ms per object, and the back-end takes seconds to minutes. The follow-up paper (Online Dynamic SLAM with Incremental Smoothing and Mapping) addresses exactly this.
- **The constant-motion prior is a constant-velocity model.** The authors admit it cannot capture accelerating objects well. A car that brakes, stops and reverses is the worst case, and that is what parking looks like.
- **The smoothing factor lives in the world frame.** Its residual scales with the object's distance from the origin (Appendix B). The fix in the paper is a loose covariance, hand-set and not reported.
- **Rigid bodies only.** The cyclist works because one motion dominates. Pedestrians appear in TartanAir, but there only the camera is evaluated.
- **Heavy inputs.** Dense depth, dense optical flow and instance masks are needed at every frame. Robustness to bad depth or masks is declared out of scope.
- **Uneven comparison.** Most competitors are closed-source, so many rows use numbers from other papers on a few sequences. The first object pose is also taken from ground truth in the evaluation.
- **Missing ablations and details.** There is no table for the effect of the motion-only refinement, no run with and without objects to show what they do to the camera pose, and no factor covariances or hardware specification.
- **Small inconsistencies.** The KITTI 06 claim, the WCPE object RPE and the two different full-batch numbers noted above.
- **No loop closure, and the prediction result is preliminary**: one object, two snapshots, no numbers.

## Questions you might have

**Q. Why not simply give each object a pose and keep its points fixed in the body frame, as DynaSLAM II does?**
That needs far fewer variables, and it is the intuitive choice. The authors' earlier study found that it does not encode the rigid-body kinematics explicitly: the only link between consecutive poses is a motion prior, and accuracy was poor even with dense points. In the world-centric form every tracked point adds a factor that directly constrains the motion. The earlier study also found better convergence and often shorter computation despite the larger graph.

**Q. If WCME is VDO-SLAM's formulation, what is actually new?**
Three things. WCPE, which gives object poses directly while keeping the rigid-body factor. The Motion Error metric. And the system: a 3D motion-only refinement in the front-end, multi-threaded per-object tracking, GTSAM instead of g2o, sliding-window support, an IMU option and an evaluation suite, all open source. The measured gain over VDO-SLAM (28% and 9% in ME) therefore comes from engineering and the front-end, not from a new motion model.

**Q. Why does every dynamic point need a new variable at every frame?**
Because in the world frame a point on a moving object really is at a different place at each frame. The motion factor needs both positions as variables to say "the second is H times the first". The price is graph size, and it is the main reason the back-end takes minutes. The follow-up paper attacks exactly this cost.

**Q. Does tracking the objects make the camera pose better?**
The paper does not test it. WCME and WCPE give the same camera ATE on every KITTI, Outdoor Cluster and OMD sequence, and the authors say this is expected because both share the same visual odometry formulation. DynaSLAM II still has lower ATE on five of nine KITTI sequences. There is no run with the object factors switched off, so the paper cannot say whether objects help or hurt the camera estimate. The paper cites AirDOS for the claim that they can help.

**Q. What happens with a pedestrian or anything else that is not rigid?**
The model assumes one rigid motion per object. The cyclist example shows it still works when one motion dominates and enough points are tracked. A walking person's arms and legs break the assumption; RANSAC and the Huber cost will treat them as outliers and fit the torso, or the estimate will be noisy. The paper gives no object-level numbers for pedestrians.

**Q. Can I compute ME for my own system?**
Yes, if your system can output a world-frame motion per object per frame, or object poses, from which H = L(k) · L(k−1)⁻¹. You also need ground-truth object poses, because the motion is moved into the ground-truth object frame before the comparison. The evaluation code is part of the release and is based on the evo package.

**Q. What do I need to run DynoSAM?**
An RGB-D or stereo camera with dense depth, a GPU for RAFT and YOLOv8, ROS 2 and GTSAM 4.2. For anything like online use you would run the sliding-window back-end, which still takes about 16 s per solve in the paper's experiments.

## Practical lens

**Where it fits a parking stack.** In a parking lot the "outliers" are the interesting part. A robust SLAM front-end such as AVM SLAM with weighted GICP (Sensors 2023) down-weights such measurements and moves on. DynoSAM keeps them in the same factor graph and returns each object's SE(3) pose, per-frame motion (so velocity) and accumulated point cloud. That is what a sampling-based planner needs for a dynamic obstacle: a pose, a velocity and a footprint.

**What would break on a real car.**

- **Input.** AVM images are top-down composites, not a stereo pair. It would need a front stereo or RGB-D camera, or LiDAR depth projected into a camera, plus a GPU for RAFT and YOLOv8.
- **Motion model.** The prior is a free 6-DoF constant motion. A car in an aisle is nonholonomic, slow, and often changes direction. The generic prior is too loose (it allows sideways sliding) and wrong at every gear change.
- **Parked cars.** The scene-flow test tracks only objects that already move. The moment a parked car starts to pull out is the dangerous one, and it is exactly when this pipeline has no track yet.
- **Time and occlusion.** Refinement costs about 250 ms per moving object before any back-end solve, and on VIODE the system needs the IMU to survive full occlusions, which pillars and passing cars cause all the time.

**What you could try in a week.** Run the open-source code on KITTI tracking and on VIODE Parking Lot, both from the paper's setup. Feed the object poses and velocities to a constant-velocity predictor and replay a parking planner's collision check offline. Count how often the planned trajectory changes compared with treating the same cars as static obstacles.

**Paper opportunity.** Replace the generic smoothing factor with a **nonholonomic vehicle motion factor** (no lateral slip, bounded curvature, an explicit gear change) for objects classified as cars, and evaluate with ME in a parking lot with reversing cars. This joins planning and robust SLAM: the motion models used in planning become priors in SLAM, and the SLAM output feeds the planner.

## Key terms

- **Dynamic SLAM**: SLAM that also estimates the poses or motions of moving objects, not only the robot and the static map.
- **Local motion**: the change of a body frame's pose as seen from that frame itself. It depends on where the frame sits on the object, and it multiplies a pose on the right.
- **Observed (absolute) motion**: one SE(3) transform in a fixed frame, here the world, that moves every point of a rigid object between two time steps. It multiplies a pose on the left.
- **World-centric / object-centric**: object points and motions are stored in the world frame / in the object's own body frame.
- **WCME / WCPE**: the two back-ends. One estimates the world-frame motion H per frame, the other the object pose L per frame with H = L(k) · L(k−1)⁻¹ inside the factors.
- **Motion factor**: the residual m(k) − H · m(k−1) for one tracked point; the rigid-body model as a factor.
- **Smoothing factor**: a factor that asks consecutive motions of an object to be equal (a constant-velocity prior).
- **Motion Error (ME)**: object motion error measured in the ground-truth object frame, so it does not depend on where a system places its object frame.
