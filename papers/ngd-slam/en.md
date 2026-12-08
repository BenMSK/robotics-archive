> **TL;DR** NGD-SLAM ("No GPU Dynamic SLAM") is an RGB-D visual SLAM system for scenes with moving people that runs on a laptop CPU alone. The camera tracker never waits for the neural network: YOLO runs in a side thread, and the tracker takes the network's last, slightly old mask and moves it to the current frame with optical flow in about 8 ms. Together with a cheap optical-flow tracker for non-keyframes, it averages 16.72 ms per frame (about 60 FPS) while keeping an ATE of 0.007–0.034 m on the TUM walking sequences, where ORB-SLAM3 drifts by 0.10–0.64 m.

| At a glance | |
|---|---|
| **Task** | Estimate the camera pose in real time while people walk through the image, with no GPU |
| **Input → output** | RGB-D frames at 30 Hz → camera pose for every frame, plus the ORB-SLAM3 map |
| **Core idea** | Do not wait for the detector. Move its last mask to the current frame with optical flow, and extract ORB features only on keyframes |
| **Tested on** | 4 TUM "walking" sequences and 9 BONN sequences, on an AMD Ryzen 7 4800H laptop CPU |
| **Headline result** | 16.72 ms per frame (≈ 60 FPS), 0.84× the tracking time of ORB-SLAM2, with ATE within 0.001–0.007 m of the best (non-real-time) method on TUM |
| **Code** | Released: github.com/yuhaozhang7/NGD-SLAM |

## Why this paper

A car creeping through a parking garage sees other cars pulling out and people walking to the elevator. A visual SLAM system that assumes a frozen world will happily attach landmarks to a walking person, and then conclude that the *camera* moved when in fact the person did.

The standard fix is to run a neural network on every image, mask out the people, and only then track the camera. It works, but the tracker now runs at the speed of the network. On a GPU that is tolerable. On the kind of onboard computer where the GPU is absent, or already busy with perception, the SLAM front end falls below the camera rate.

This paper is worth reading for two reasons. First, it shows a simple engineering pattern that applies well beyond this system: let the slow network run at its own pace, and bridge the gap with cheap classical image processing. Second, it makes a point about evaluation that most dynamic SLAM papers skip: a method that is not real-time must drop frames in practice, and its published accuracy does not include that cost.

## Before you read

- **Feature-based visual SLAM (ORB-SLAM3).** The system picks distinctive corners in each image (keypoints) and describes each with a short binary code (an ORB descriptor). Matching descriptors between an image and the 3D points already in the map ("map points") tells where each known 3D point now appears in the image. The camera pose is the one that makes all those 3D points project onto their observed pixels. ORB-SLAM3 does this for every frame, and extracting ORB features is an expensive part of its tracking.
- **Keyframes.** Not every frame is stored. A frame becomes a *keyframe* when the view has changed enough that new map points are needed. Only keyframes go to the mapping thread, which refines the map in the background. The frames in between ("non-keyframes") only need a pose.
- **Why moving objects hurt.** The pose computation assumes every map point stands still. If 30% of the keypoints sit on a person walking left, the solver explains part of that motion as the camera moving right. The paper's ablation shows how bad this gets: ORB-SLAM3 has an error of 0.390 m on a sequence where the masked system has 0.015 m.
- **Detection versus segmentation.** An object detector such as YOLO returns a *bounding box* per object. A segmentation network such as Mask R-CNN returns a *pixel mask*, which is what SLAM wants (throw away keypoints on the person, keep the ones beside them), but costs much more. Even the cheaper YOLO needs 30–40 ms per image on the paper's CPU, which already exceeds the 33.3 ms between two frames of a 30 Hz camera.
- **Lucas-Kanade (LK) optical flow.** A classical way to follow a point from one image to the next. It assumes the point keeps its brightness and moves only a little, and it finds the small shift that best lines up the image patches. It needs no descriptor and costs very little per point, but it loses points when lighting changes or the motion is large.
- **PnP and RANSAC.** PnP (Perspective-n-Point) computes the camera pose from n pairs of "3D point, pixel where it is seen". EPnP is a fast variant. RANSAC repeats the computation on random subsets and keeps the pose most pairs agree with, so that a few wrong pairs (outliers) do not spoil the result.

## The problem

Deep-learning masks make dynamic SLAM accurate. The trouble is where the network sits in the pipeline. The paper compares methods by a **tracking time ratio**: the method's tracking time per frame divided by that of ORB-SLAM2 on the same machine, as reported in each method's own paper. ORB-SLAM2 takes about 20 ms on the authors' laptop, so a ratio under 1.65 means 30 FPS.

| Approach | How it works | Where it fails |
|---|---|---|
| Mask every frame, then track (DynaSLAM with Mask R-CNN) | The tracker waits for a pixel mask of each frame | Ratio 15.94 even with a GPU. Far from real time |
| Semantic thread in parallel with feature extraction (DS-SLAM, CFP-SLAM) | The network runs beside ORB extraction, but the tracker still needs the mask of *this* frame before it can finish | Ratios 2.07 and 1.72. The paper says the gain is limited because the dependency between tracking and the network remains |
| Network on keyframes only (RDS-SLAM, TRS-SLAM, Detect-SLAM) | Skip the network on most frames | Much lower average time (TRS-SLAM: 1.06) but accuracy drops, because non-keyframes have no up-to-date mask |
| Large segmentation models and heavy optimization (USD-SLAM, DFS-SLAM) | SAM and SegGPT, or deep fusion of semantics with extra static-point optimization | Best accuracy (DFS-SLAM), but ratios of 2.77 and 3.13 with a GPU |
| Geometry only | Reject points that violate epipolar or multi-view constraints, no network | Cited as clearly less accurate than semantic masks |

Every row except the last used a GPU. The paper's target is the opposite corner: real time, CPU only, and accuracy close to the best.

There is also a hidden cost in the table. A method with a ratio of 3 cannot process a 30 Hz stream live. Either its pose output falls further and further behind the camera, or it has to skip frames. Published accuracies are usually computed by feeding every frame, however long that takes, so they describe a system that could not run on a robot as is.

## Key idea

Two ideas, both about not spending time where it is not needed.

1. **Mask propagation.** The detector runs in its own thread on whichever frame is newest when it becomes free. The tracker does not wait. It takes the most recent finished mask, which belongs to a frame n steps in the past, and moves it to the current frame: sample points on the old mask, follow them with LK optical flow, and regrow the mask around where they land. This takes a few milliseconds.
2. **Hybrid tracking.** ORB extraction and matching are kept only for keyframes, where the map needs descriptors. All other frames are tracked with LK optical flow on the static keypoints of the previous frame, followed by EPnP with RANSAC.

**An analogy.** You are driving and your passenger is reading the road for you, but slowly. They say "cyclist on the right" about a second after the cyclist appears. You do not stop the car at every moment to wait for the next announcement. Once the cyclist has been pointed out, you keep track of them yourself in the corner of your eye, which is easy. The passenger's job is to notice *what* is there. Your job is to keep following it between announcements. YOLO is the passenger and optical flow is the corner of your eye.

| | Before | NGD-SLAM |
|---|---|---|
| When is the mask for frame i made? | By the network, on frame i | By propagation, from the mask of frame i − n |
| Does the tracker wait for the network? | Yes, every frame (or every keyframe) | Never |
| Cost of the mask inside the tracker | One network forward pass | 7.92 ms of classical image processing |
| Non-keyframe tracking | ORB extraction + matching | LK optical flow + EPnP/RANSAC, 3.04 ms |
| Hardware | CPU + GPU | CPU |

## How it works

The system is ORB-SLAM3 in RGB-D mode with one extra thread (the semantic thread) and a rewritten tracking front end.

```flow
1. Detect and segment in a side thread | YOLO finds boxes on the newest frame, and depth turns each box into a pixel mask. Takes 30–40 ms and never blocks tracking.
2. Sample points on the old mask | A 15×15-pixel grid picks one FAST corner (or a random pixel) per masked cell of frame i − n.
3. Track the points to the current frame | Lucas-Kanade optical flow follows each sampled point into frame i.
4. Cluster and regrow the mask | DBSCAN groups the tracked points per object and drops strays. Depth grows each cluster back into a full mask.
5. Track the camera with optical flow | Static keypoints of the last frame are followed by LK, and EPnP + RANSAC gives the pose.
6. On keyframes, track with ORB | Extract ORB, discard features inside the mask, match map points and minimize reprojection error.
```

![Figure 1. The tracking pipeline. Blue boxes are the tracking thread, orange boxes the semantic thread. Follow the solid arrows from left to right: every frame after the first goes through mask propagation and optical flow tracking, and only if a keyframe is needed does it also go through ORB extraction and keyframe tracking. The dashed arrows are the only contact with the network: frames go into the input buffer, masks come out of the output buffer. (From the paper.)](fig1.jpg)

In Figure 1, notice that there is no arrow that makes "Mask Propagation" wait for "Detection and Segmentation". The dashed arrow from the output buffer only says "use whatever is there".

Steps 2–4 together are what the paper calls the mask propagation function:

```
M_i = f_prop( I_i , I_{i−n} , D_{i−n} , M_{i−n} ),   n > 0
```

Here `I_i` is the current image, and `I_{i−n}`, `D_{i−n}` and `M_{i−n}` are the image, depth image and mask of the frame n steps back. In words: the mask for now is computed from the picture now plus everything known about an older frame. A smaller n makes the function faster, because the points have less distance to travel.

![Figure 2. Mask propagation in six stages. Top row (previous frame): YOLO boxes, the depth-based mask, and the points sampled on it. Bottom row (current frame, read right to left): the same points after optical flow tracking, the points grouped into clusters, and the predicted mask. The two frames look alike but are different images. (From the paper.)](fig2.jpg)

### Step 1: Detect and segment in a side thread

**In:** an RGB image and its depth image. **Out:** a pixel mask of the dynamic objects in that image.

The semantic thread has two one-slot buffers. The tracking thread drops each new frame (image and depth) into the **input buffer**. When the network is free it takes whatever frame is in the buffer, so it always works on the most recent one and no queue can build up. The result (image and mask) goes into the **output buffer**, where the tracker can pick it up.

Inside the thread two things happen.

- **Detection.** A "relatively lightweight" YOLO model returns bounding boxes. The paper does not say which YOLO version or size. A light model matters twice: it loads the CPU less, and it keeps n small, so the old frame and the current frame still look alike.
- **Segmentation from depth.** A box is not a mask: the corners of a box around a standing person show the wall behind them. The paper turns the box into a mask with the depth image, under one assumption: the box is tight, so the detected object occupies most of it. Pixels in the box that share the object's depth are kept. Then **connected component labeling** (finding groups of touching pixels) removes regions that have a similar depth but are not attached to the main object, for example a chair at the same distance as the person. Finally the mask is **dilated**, that is, grown outward by a small margin, so that the unreliable pixels on the object's outline are covered too.

The paper gives no thresholds for the depth test or the dilation size. Our reading is that "share the object's depth" means close to the dominant depth inside the box; the released code is the place to check.

Why a detector plus depth instead of a segmentation network? Because the detector is much cheaper, and an RGB-D camera delivers depth for free. The price is that the method needs a depth image.

### Step 2: Sample points on the old mask

**In:** the mask `M_{i−n}` and image `I_{i−n}` from the output buffer. **Out:** a set of "dynamic keypoints" spread over each masked object.

The image is divided into cells of 15×15 pixels. In every cell, the masked pixels are tested with the FAST corner detector (FAST looks at a ring of pixels around a candidate and calls it a corner when a long arc of the ring is clearly brighter or darker than the centre). The threshold is the one ORB-SLAM3 uses. The pixel with the highest corner score in the cell is selected. If no masked pixel in the cell passes the test, a random pixel of that cell is taken instead.

Why this design:

- The **grid** spreads the points evenly over the object, so the whole silhouette is represented, not only the textured shirt.
- **Corners** sit on strong image gradients, and that is exactly what LK optical flow needs to track a point reliably.
- The **random fallback** keeps plain regions (a single-coloured coat) from having no points at all.

A sense of scale (our arithmetic): TUM images are 640×480, so the grid has about 42 × 32 cells. A person covering 150 × 300 pixels spans about 10 × 20 cells, so at most about 200 points are tracked for that person. That is very little work.

### Step 3: Track the points to the current frame

**In:** the sampled points in `I_{i−n}`. **Out:** their positions in `I_i`.

Each point is followed with Lucas-Kanade optical flow. It starts from the brightness constancy assumption:

```
I(x + dx, y + dy, t + dt) = I(x, y, t)
```

`I(x, y, t)` is the grey value at pixel (x, y) at time t. In words: the point looks the same after it has moved by (dx, dy). Expanding the left side to first order gives

```
I(x + dx, y + dy, t + dt) ≈ I(x, y, t) + (∂I/∂x)·dx + (∂I/∂y)·dy + (∂I/∂t)·dt
```

Combining the two lines, the three added terms must sum to zero: `(∂I/∂x)·dx + (∂I/∂y)·dy = −(∂I/∂t)·dt`. In words: the brightness change you see at a fixed pixel over time is explained by the image gradient sliding past that pixel.

A two-line example with toy numbers. Suppose the image gets brighter by 10 grey levels per pixel to the right (∂I/∂x = 10), is flat vertically (∂I/∂y = 0), and the pixel got 20 levels darker between the two frames. Then 10·dx = 20, so the patch moved 2 pixels to the right. Note that dy cannot be determined from this pixel alone. One pixel gives one equation for two unknowns.

That is why LK assumes all pixels in a small window move together. Every pixel of the window contributes one such equation, and (dx, dy) is the least-squares solution that minimizes the total grey-value error over the window. The window needs gradients in more than one direction, which is why Step 2 prefers corners.

LK only works for small motions. So when n is large, the points are not tracked in one jump from frame i − n to frame i. They are tracked through the intermediate frames one by one.

### Step 4: Cluster and regrow the mask

**In:** tracked points in the current frame. **Out:** the predicted mask `M_i`.

**Clustering.** The tracked points are grouped with DBSCAN, a clustering method that puts points into the same group when they have enough neighbours nearby, and labels isolated points as noise. This does two jobs. It separates points that belong to different people, and it throws away points that were tracked badly and ended up far from the rest. The paper does not give the DBSCAN radius or minimum point count.

**Prediction.** Each cluster tells the system where one dynamic object now is. The depth of the points in the cluster is then used to recover a mask "with precise shape" of that object, in the same spirit as the depth segmentation of Step 1. The paper does not spell this step out further. The formula for f_prop lists only the older depth image `D_{i−n}`, yet growing a mask in the current image needs depth for the current image; our reading is that the cluster points select a depth range and the current frame's pixels in that range around the cluster become the mask. Treat this as an interpretation.

**When the network has nothing to offer.** Sometimes there is no network mask to start from. The paper's example is YOLO failing to detect a person because the camera is rotated. Then the system propagates its own previous prediction:

```
M^p_i = f_prop( I_i , I_{i−1} , D_{i−1} , M^p_{i−1} )   if the output buffer is empty
M^p_i = f_prop( I_i , I_{i−n} , D_{i−n} , M^s_{i−n} )   otherwise
```

The superscript p marks a mask predicted by propagation, s a mask produced by the segmentation step of the semantic thread. In words: prefer a network mask when one exists; otherwise carry the last predicted mask forward by one frame. This can be repeated frame after frame, so a dynamic object stays masked until it leaves the image, even if the detector stays blind.

One detail matters for robustness. At every frame the points are sampled **again** from the newest mask (Step 2). The system does not keep following the same points for many frames. Points that drifted or were occluded simply disappear from the next round, so errors do not pile up.

![Figure 3. Four frames from a stretch of 60 frames in which the camera is rolled so far that YOLO detects nothing. The green mask still follows the person, because each mask is propagated from the previous predicted mask. (From the paper.)](fig3.jpg)

Figure 3 shows this fallback at work: 60 frames is two seconds at 30 Hz, and the mask keeps its shape throughout.

### Step 5: Track the camera with optical flow

**In:** the keypoints of the last frame that lie outside the mask and have a 3D map point. **Out:** the camera pose of the current frame, `T_flow`.

ORB-SLAM3 extracts fresh ORB features in every frame and matches them to map points by descriptor. NGD-SLAM does not do this for non-keyframes. It takes the static keypoints of the last frame, follows them into the current frame with the same LK method, and now has pairs of "3D map point, 2D pixel in the current frame". EPnP computes the pose from these pairs, wrapped in RANSAC and iterated, so pairs that do not agree with the majority are removed. Removed outliers are also dropped from future tracking.

The paper gives two reasons for this design.

1. **Robustness when the mask is incomplete.** Mask propagation can only move a mask that exists. A person who walks into view *between* two network results is in the current frame but not in the old mask, so nothing covers them. If the system extracted new ORB features now, some would land on that person and could be matched to map points (red boxes in Figure 4). Optical flow tracking does not create new points. It only follows points that were static in the last frame, so the newcomer contributes nothing.
2. **Speed.** ORB extraction is the expensive part of tracking and is skipped entirely. Optical flow tracking takes 3.04 ms.

![Figure 4. Four consecutive moments as a person enters from the right. Top row: extracting new ORB features in each frame and matching them to map points puts matches on the person (red boxes in the third and fourth image). Bottom row: optical flow keeps following the same static points, and none of them is on the person. (From the paper.)](fig4.jpg)

### Step 6: On keyframes, track with ORB

**In:** the current frame, the mask, and an initial pose. **Out:** a refined pose, new map points, and a keyframe for the mapping thread.

After Step 5 the system decides whether a new keyframe is needed. The paper does not restate the criterion; it is presumably the one inherited from ORB-SLAM3. If the answer is no, the pose from optical flow is the output and the frame is done. If yes:

1. ORB features are extracted from the current frame, and every feature inside the mask is discarded.
2. Map points are projected into the image with an initial pose to find matches:

```
T_init = T_flow                         if optical flow tracking succeeded
T_init = (T_{t−1} · T_{t−2}⁻¹) · T_{t−1}   otherwise
```

The second line is a constant-velocity guess: `T_{t−1} · T_{t−2}⁻¹` is the motion between the last two frames, and it is applied once more. If the camera moved 2 cm forward between the last two frames, the guess is another 2 cm forward.

3. The pose is refined by minimizing the reprojection error with the Levenberg-Marquardt method, starting from `T_init`:

```
e = ½ · Σ_i ‖ u_i − (1/s_i) · K · T · P_i ‖²
```

`P_i` is a 3D map point, `T` the camera pose being solved for, `K` the camera intrinsics (focal lengths and principal point), `s_i` the depth of the point in the camera frame, and `u_i` the pixel where the point was really observed. In words: move the camera until every map point, projected into the image, lands on the pixel where its feature was found.

A two-line example with toy numbers. A map point sits 2.0 m in front of the camera and 0.5 m to the right. With a focal length of 525 pixels and the principal point at column 320, it projects to column 525 · 0.5 / 2.0 + 320 = 451.25. If the matching ORB feature is at column 453, the residual is 1.75 pixels, and the optimizer nudges the pose to shrink it together with all the others.

Keeping ORB on keyframes has three purposes. It lets ORB-SLAM3's covisibility graph and local map keep working, since those link keyframes through shared ORB features. It adds new map points, which optical flow alone cannot do. And it is the **backup tracker**: when optical flow fails, for example under motion blur or a lighting change, ORB matching with the constant-velocity guess takes over, because ORB descriptors tolerate those conditions better. As in ORB-SLAM3, the keyframe then goes to the local mapping thread for further optimization.

## Worked example

**Part 1. One second on the clock.** The times below are the paper's averages (Tables IV and V); the scheduling around them is our arithmetic.

The camera delivers a frame every 33.3 ms. Suppose frame 100 arrives, and the output buffer holds the mask of frame 98 (n = 2).

| Time after frame 100 arrives | What the tracking thread does |
|---|---|
| 0 ms | Puts frame 100 into the input buffer for YOLO. Takes the mask of frame 98 from the output buffer |
| 0 → 7.92 ms | Mask propagation: sample on mask 98, track through frame 99 to frame 100, cluster, regrow |
| 7.92 → 10.96 ms | Optical flow tracking of static keypoints, EPnP + RANSAC. Pose is ready |
| 10.96 ms | No keyframe needed: output the pose. About 22 ms of slack before frame 101 |

Now suppose frame 101 needs a keyframe.

| Time after frame 101 arrives | What the tracking thread does |
|---|---|
| 0 → 10.96 ms | Mask propagation and optical flow tracking, as above |
| 10.96 → 30.69 ms | ORB extraction, drop masked features, match map points, optimize: 19.73 ms |
| 30.69 ms | Output the pose. Still inside the 33.3 ms budget |

Meanwhile YOLO needs 30–40 ms per image, in its own thread. Whatever it finishes is simply the mask the tracker will pick up next.

Compare with the "wait for the network" design, which the ablation measures at 54 ms per frame. In one second the camera delivers 30 frames, but only 1000 / 54 ≈ 18.5 can be processed. Either 11 or 12 frames per second are dropped, or the output lags 0.62 s further behind for every second of driving.

The reported overall average is 16.72 ms. If a non-keyframe costs roughly 10.96 ms and a keyframe 30.69 ms, that average corresponds to about 29% of frames being keyframes ((16.72 − 10.96) / 19.73). This is our back-of-the-envelope estimate, not a number from the paper, and it ignores any other per-frame overhead.

**Part 2. Two cases the paper shows.**

- **The detector goes blind (Figure 3).** The camera rolls, YOLO stops detecting the person, and the output buffer stays empty. For 60 frames the mask of frame i is made from the predicted mask of frame i − 1. The person stays masked for the whole two seconds.
- **A person walks in (Figure 4).** The newcomer is not in the old mask, so mask propagation cannot cover them yet. On non-keyframes this does no harm, because optical flow tracking only follows points that were already static in the last frame. A tracker that extracted new ORB features in these frames would match some on the person.

## Results

**Setup.** Two RGB-D datasets, both recorded at 30 Hz. From TUM, all four highly dynamic "walking" sequences: two people walk around a desk, one in a richly textured plaid shirt. The sequence names describe the camera motion: translation along the axes (xyz), rotation in roll-pitch-yaw (rpy), a half-sphere path (half), and a nearly still camera (static). From BONN, nine sequences with crowds, a person moving an object, people walking side by side, and a camera following a walking person.

**Metrics.** ATE (Absolute Trajectory Error) is the RMSE of the position difference between the estimated and true trajectories after alignment, in metres; it measures global consistency. RPE (Relative Pose Error) measures drift over a fixed interval, here 1 second (30 frames), so translation is in m/s and rotation in °/s. Lower is better for all. Speed is tracking time per frame, shown as the ratio to ORB-SLAM2 explained above.

All runs process every frame, also for methods that are not real-time. The machine is a laptop with an AMD Ryzen 7 4800H CPU and an RTX 2060 GPU; NGD-SLAM does not use the GPU.

**TUM, ATE RMSE (m).** "Real-time" follows the paper's Table III.

| Method | ATE m (xyz / rpy / half / static) | Real-time? |
|---|---|---|
| DynaSLAM | 0.015 / 0.036 / 0.027 / 0.007 | No |
| DS-SLAM | 0.025 / 0.444 / 0.030 / 0.008 | No |
| RDS-SLAM | 0.057 / 0.160 / 0.081 / 0.008 | No |
| TRS-SLAM | 0.019 / 0.037 / 0.029 / 0.011 | Yes |
| CFP-SLAM | 0.015 / 0.041 / 0.023 / 0.007 | Near |
| USD-SLAM | 0.035 / 0.035 / 0.020 / – | No |
| DFS-SLAM | 0.013 / 0.027 / 0.018 / 0.006 | No |
| **NGD-SLAM** | 0.015 / 0.034 / 0.024 / 0.007 | Yes, CPU only |

**TUM, RPE RMSE** (USD-SLAM and DFS-SLAM report no RPE).

| Method | Translation m/s (xyz / rpy / half / static) | Rotation °/s (xyz / rpy / half / static) |
|---|---|---|
| DynaSLAM | 0.021 / 0.045 / 0.028 / 0.008 | 0.452 / 0.902 / 0.737 / 0.258 |
| DS-SLAM | 0.033 / 0.150 / 0.030 / 0.010 | 0.826 / 3.004 / 0.814 / 0.269 |
| RDS-SLAM | 0.042 / 0.132 / 0.048 / 0.022 | 0.922 / 13.169 / 1.883 / 0.494 |
| TRS-SLAM | 0.023 / 0.047 / 0.042 / 0.011 | 0.636 / 1.058 / 0.965 / 0.287 |
| CFP-SLAM | 0.019 / 0.054 / 0.027 / 0.009 | 0.620 / 1.052 / 0.785 / 0.254 |
| **NGD-SLAM** | 0.020 / 0.044 / 0.025 / 0.009 | 0.470 / 0.889 / 0.695 / 0.262 |

**BONN, ATE RMSE (m).** ACEFusion is the only other (near) real-time method here, and it uses a GPU. "–" means not reported.

| Sequence | DynaSLAM / ReFusion / ACEFusion / USD-SLAM | NGD-SLAM |
|---|---|---|
| crowd | 0.016 / 0.204 / 0.016 / – | 0.024 |
| crowd2 | 0.031 / 0.155 / 0.027 / 0.028 | **0.025** |
| crowd3 | 0.038 / 0.137 / 0.023 / 0.026 | 0.033 |
| mov_no_box | 0.232 / 0.071 / 0.070 / – | **0.016** |
| mov_no_box2 | 0.039 / 0.179 / 0.029 / 0.178 | 0.036 |
| person_track | 0.061 / 0.289 / 0.070 / 0.028 | 0.046 |
| person_track2 | 0.078 / 0.463 / 0.071 / 0.041 | 0.062 |
| synchronous | 0.015 / 0.441 / 0.014 / – | 0.028 |
| synchronous2 | 0.009 / 0.022 / 0.010 / – | **0.009** |

**Tracking time ratio** (tracking time ÷ ORB-SLAM2 tracking time; below 1.65 is 30 FPS).

| Method | Ratio | Real-time | Device |
|---|---|---|---|
| ORB-SLAM2 (static scenes) | 1.00 | Yes | CPU |
| ORB-SLAM3 (static scenes) | 0.98 | Yes | CPU |
| DynaSLAM | 15.94 | No | CPU + GPU |
| DS-SLAM | 2.07 | No | CPU + GPU |
| RDS-SLAM | 2.00 | No | CPU + GPU |
| TRS-SLAM | 1.06 | Yes | CPU + GPU |
| CFP-SLAM | 1.72 | Near | CPU + GPU |
| USD-SLAM | 2.77 | No | CPU + GPU |
| DFS-SLAM | 3.13 | No | CPU + GPU |
| **NGD-SLAM** | **0.84** | Yes | CPU |

![Figure 5. Tracking time ratio per method. The red dashed line at 1.65 is the real-time limit (30 FPS). Only TRS-SLAM and NGD-SLAM (orange, the only CPU-only bar) are clearly under it; CFP-SLAM sits just above. The DynaSLAM bar is cut off at the top of the plot: its real value is 15.94. (From the paper.)](fig5.jpg)

**Time per keyframe** (ms), the worst case, since only a keyframe runs every component.

| Mask propagation | Optical flow tracking | ORB tracking | Total |
|---|---|---|---|
| 7.92 | 3.04 | 19.73 | 30.69 |

**Ablation, ATE RMSE (m) and time per frame.** MP = mask propagation, HS = hybrid tracking strategy. "Improvement" compares the full system with ORB-SLAM3.

| Configuration | ATE m (xyz / rpy / half / static) | Time per frame |
|---|---|---|
| ORB-SLAM3 | 0.390 / 0.639 / 0.431 / 0.096 | 20 ms |
| + YOLO (tracker waits) | 0.014 / 0.041 / 0.023 / 0.007 | 54 ms |
| + MP | 0.014 / 0.037 / 0.028 / 0.007 | 28 ms |
| + MP + HS (full system) | 0.015 / 0.034 / 0.024 / 0.007 | 17 ms |
| Improvement over ORB-SLAM3 | 96% / 95% / 94% / 93% | 15% |

How to read these numbers:

- **Masking is what fixes accuracy; the two contributions are about speed.** Adding YOLO masks cuts the error from 0.10–0.64 m to 0.007–0.041 m. Mask propagation and hybrid tracking then leave accuracy roughly where it was (differences of at most 0.007 m, in either direction) and cut the time from 54 ms to 17 ms.
- **Each contribution has a visible share of the speed-up.** Removing the wait for the network takes 54 ms down to 28 ms. Skipping ORB extraction on non-keyframes takes 28 ms down to 17 ms, which is below ORB-SLAM3 itself (20 ms).
- **Propagated masks are not free of error.** On the half sequence, + MP is worse than waiting for YOLO (0.028 vs 0.023 m), and the hybrid strategy recovers most of it (0.024 m). On rpy the order is reversed: each step helps (0.041 → 0.037 → 0.034 m). The paper does not discuss these small differences, and no run-to-run variance is given, so we would not read much into them.
- **"Best among real-time methods" is close, not sweeping.** On TUM ATE, NGD-SLAM ties CFP-SLAM on xyz and static, beats it on rpy (0.034 vs 0.041 m) and loses on half (0.024 vs 0.023 m). The paper explains CFP-SLAM's weakness on rpy by its epipolar constraints, which are less effective under rotation. DFS-SLAM is best on all four sequences, by 0.001–0.007 m, at 3.13× the time of ORB-SLAM2 and with a GPU.
- **BONN is mixed.** NGD-SLAM has the lowest error on three of nine sequences (one of them a tie with DynaSLAM). It is clearly best on mov_no_box (0.016 m vs 0.070 m for the next method), where a person moves an object; the paper credits the depth segmentation and connected-component step. It is clearly behind on synchronous (0.028 m vs 0.014–0.015 m) and crowd (0.024 vs 0.016 m).
- **The ratios compare different machines.** Each ratio comes from that method's own paper and its own hardware. The normalization by ORB-SLAM2 helps, but the comparison is still approximate; the paper itself calls it "relatively fair".

**Why real time matters for accuracy too.** The authors rerun DynaSLAM on three TUM sequences with frames dropped to imitate a slower system.

![Figure 6. DynaSLAM's ATE when the input frame rate is reduced from 30 to 15 FPS. Blue (xyz) and green (half) barely change. Orange (rpy, fast camera rotation) rises steadily as frames are dropped, and the red crosses at 20 and 15 FPS mark runs that contain tracking failures. (From the paper.)](fig6.jpg)

In Figure 6, the xyz and half curves stay nearly flat. On rpy the error rises from about 0.036 m at 30 FPS to about 0.044 m at 20 FPS and about 0.052 m at 15 FPS (values read off the plot), and tracking failures appear at both lower rates. The gaps between frames become too large for matching when the camera rotates fast. DynaSLAM's real rate is far below 15 FPS (ratio 15.94), so its true live performance would be worse than any point on this plot. The authors could not run the same test on DFS-SLAM or USD-SLAM, which are closed-source, and say it is "very likely" they would degrade similarly.

## Limitations

What the authors state:

- **RGB-D only.** Both the box-to-mask step and the mask regrowing step need depth. For monocular or stereo input they suggest using a segmentation network directly, or adding a learned depth estimator. Either one adds back computation that the method was designed to avoid.
- **Known classes only.** Objects outside the detector's classes are not handled, and neither are "static objects that are movable", such as a chair someone pushes. There is no motion check: an object is masked because of its class, not because it moves.

What we notice:

- **Small, indoor, people-only evaluation.** Four TUM and nine BONN sequences, all room-scale with people as the moving objects. No vehicles, no outdoor scenes, no large spaces.
- **A laptop CPU is not an embedded board.** The motivation is low-power embedded hardware, but all timing is on a Ryzen 7 4800H. A keyframe already takes 30.69 ms of the 33.3 ms budget there. On a slower processor keyframes would miss the budget first.
- **The speed comparison is indirect.** Ratios are taken from other papers and other machines, and most baselines were not rerun.
- **Missing parameters and variance.** The YOLO version, depth thresholds, dilation size and DBSCAN settings are not in the paper, and results are single numbers with no spread, although ORB-SLAM-based systems vary from run to run. The code is public, which softens this.
- **The newly-appearing-object gap is handled only between keyframes.** Optical flow tracking protects non-keyframes. If a keyframe is created while a new person is still unmasked, ORB features are extracted on that person. The paper does not measure how often this happens.
- **The frame-drop experiment covers one baseline.** Figure 6 uses DynaSLAM only. NGD-SLAM itself is not tested at higher camera rates, although the conclusion suggests it would benefit from them.
- **Depth segmentation assumes a tight box and a clear depth gap.** A person leaning on a wall, or two objects at the same distance touching each other, would challenge the connected-component step. The paper shows no failure cases.

## Questions you might have

**Q. Why not simply run YOLO on a GPU and wait for it?**
The paper's target is hardware where a GPU is unavailable or too costly in weight, power and heat. But the idea is useful even with a GPU: as long as the tracker waits for the network, the tracking rate is tied to the network rate. With mask propagation the tracker runs at camera rate regardless, and a faster network only makes n smaller.

**Q. The mask is n frames old. Does that not put keypoints on moving people?**
The mask is not used as is. Its points are tracked to the current frame and the mask is regrown there, so it follows the person. The ablation supports this: with propagated masks the ATE is 0.014 / 0.037 / 0.028 / 0.007 m, against 0.014 / 0.041 / 0.023 / 0.007 m when waiting for YOLO on every frame. The real gap is an object that was not in the old frame at all, and Step 5 is designed to cover that.

**Q. How is this different from running the network only on keyframes, as TRS-SLAM does?**
Keyframe-only methods use the network less often and leave the frames in between without an up-to-date mask. NGD-SLAM gives every frame a mask by propagating the latest one. In the paper's tables, TRS-SLAM has a ratio of 1.06 with a GPU and ATEs of 0.019 / 0.037 / 0.029 / 0.011 m; NGD-SLAM has 0.84 on a CPU and 0.015 / 0.034 / 0.024 / 0.007 m.

**Q. Where does the speed really come from?**
From two places, and the ablation separates them. Decoupling the tracker from YOLO removes the wait: 54 ms to 28 ms. Replacing ORB extraction by optical flow on non-keyframes saves the rest: 28 ms to 17 ms. Mask propagation itself is not free (7.92 ms, more than the 3.04 ms of optical flow tracking), but it is far cheaper than the 30–40 ms of a YOLO pass.

**Q. Why keep ORB at all if optical flow is faster and more robust to unmasked newcomers?**
Optical flow can only follow points it already has. It cannot create map points with descriptors, recognize a place seen earlier, or recover after it loses track. ORB features on keyframes keep the ORB-SLAM3 map, covisibility graph and local mapping working, and serve as the fallback tracker when optical flow fails under blur or lighting change.

**Q. If another method has a lower ATE, why should I care that it is not real-time?**
Because that ATE was measured with every frame fed to the system, however long each took. On a robot the system must drop frames or fall behind. Figure 6 shows what dropping frames does to DynaSLAM under fast rotation: higher error and tracking failures. The paper's argument is that accuracy tables should be read together with the frame rate.

**Q. What would I need to run this myself?**
An RGB-D camera, a multi-core CPU, and the released code (github.com/yuhaozhang7/NGD-SLAM), which builds on ORB-SLAM3. No GPU. The paper does not list software dependencies or the YOLO weights it uses, so those have to be taken from the repository.

## Practical lens

**Where it fits a parking stack.** The system itself is an indoor RGB-D SLAM, which is not a typical parking-car sensor setup. What transfers is the pattern. Any stack with a fast geometric tracker and a slow perception network faces the same choice: wait for the network, or use its last answer and move it forward cheaply. For a camera-based parking SLAM, such as an AVM + weighted GICP system, a network that marks moving cars and pedestrians could run at its own rate while the tracker propagates the mask. The second transferable point is the evaluation rule: report accuracy at the frame rate the onboard computer can really sustain.

**What would break on a real car.**

- **Depth.** Both mask steps need a dense depth image. AVM and fisheye cameras do not give one, and the paper's own suggested fixes (a segmentation network, or learned depth) bring the cost back.
- **Parked versus moving cars.** The method masks by class. In a garage nearly every car is parked, and parked cars are a large part of what there is to see. Masking the whole "car" class would remove much of the useful scene. The paper explicitly leaves "static but movable" objects unsolved.
- **Brightness constancy.** LK optical flow assumes a point keeps its grey value. Headlights, reflections on a wet floor, and the jump from dark aisle to bright entrance violate that. The ORB fallback exists for this, but it is the slow path.
- **Distortion and scale.** The experiments are room-scale with a pinhole RGB-D camera. Nothing is said about fisheye distortion or about objects 20 m away.
- **Compute headroom.** A keyframe uses 30.69 ms of 33.3 ms on a laptop CPU. An onboard computer shared with planning and control has less to give.

**What you could try in a week.** Two small experiments. (1) Repeat Figure 6 on the SLAM you already run: measure its real per-frame time on the car's computer, drop frames in a recorded garage sequence to match that rate, and see how much the trajectory error grows in the tight turns. This tells you whether real-time capability is already costing accuracy. (2) Run the released NGD-SLAM with an RGB-D camera in the garage while people walk past, next to plain ORB-SLAM3, and note where the depth-based mask fails (people near pillars, people beside cars).

**Paper opportunity.** Mask propagation with a motion test for parking lots. Detect cars with a slow network, propagate the masks cheaply, but decide per object whether it is actually moving, for example from the mismatch between its tracked points and the camera motion, and keep parked cars as landmarks. "Dynamic SLAM where most movable objects are standing still" is the garage case, and this paper names it as open. A second, smaller contribution would be a real-time-aware benchmark protocol: every method evaluated at the frame rate it can sustain on a fixed onboard computer.

## Key terms

- **Dynamic SLAM**: SLAM that stays accurate when part of the scene moves, usually by finding and ignoring the moving parts.
- **Mask propagation**: producing the mask of the current frame from the mask of an earlier frame, here with sampled points, optical flow, clustering and depth.
- **Semantic thread**: the separate thread that runs YOLO and depth segmentation, with one-slot input and output buffers.
- **Lucas-Kanade optical flow**: a classical method that follows a point between two images by assuming constant brightness and small, locally uniform motion.
- **Keyframe / non-keyframe**: a frame that is stored and used to extend the map / a frame that only needs a pose.
- **Hybrid tracking strategy**: optical flow tracking on non-keyframes, ORB feature tracking on keyframes.
- **Tracking time ratio**: a method's tracking time per frame divided by ORB-SLAM2's on the same machine; below 1.65 is 30 FPS on the paper's laptop.
- **ATE / RPE**: absolute trajectory error (global position error after alignment) / relative pose error (drift over a fixed interval, here 1 s).
