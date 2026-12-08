> **TL;DR** DINO-VO estimates camera motion from two consecutive images of a single camera. It picks one sharp keypoint inside each DINOv2 patch, describes it with a frozen DINOv2 feature plus a pixel-level feature from a small CNN, matches the keypoints with a transformer, and solves the pose with a confidence-weighted eight-point algorithm. Trained only on the synthetic TartanAir dataset, it cuts the KITTI translation drift of the best earlier general frame-to-frame method by 54% (1.70% vs 3.74%) and runs at 72 FPS with under 1 GB of GPU memory. The length of each translation comes from ground truth, so this is a front end and not yet a full odometry system.

| At a glance | |
|---|---|
| **Task** | Monocular visual odometry: the relative camera pose between two consecutive frames |
| **Input → output** | Two RGB frames → rotation R and translation direction t (no metric scale) |
| **Core idea** | One keypoint per 14 × 14 DINOv2 patch, described by frozen DINOv2 (robust) plus a small CNN (pixel-accurate), matched by a transformer, with the pose solved by a differentiable weighted eight-point layer |
| **Tested on** | TartanAir MH (8 sequences), EuRoC (11), KITTI odometry (00–10). Trained on TartanAir only |
| **Headline result** | KITTI t_rel 1.70% vs 3.74% for DiffPoseNet; 13.8 ms per frame pair (72 FPS) and 0.96 GB on an RTX 4090 |
| **Code** | Not stated. The paper prints no code link |

## Why this paper

A camera is the cheapest sensor on a car, and in an indoor garage with no GNSS it is often the sensor left to fall back on. Visual odometry (VO) turns a video into a motion estimate. The classical way (ORB features, as in ORB-SLAM3) breaks when the image is dark, blurred or low in texture, or when a large moving car fills the view. Learned VO is more robust, but the strong systems (DROID-SLAM, DPVO) carry dense feature maps and need several gigabytes of GPU memory.

Meanwhile "visual foundation models" such as DINOv2 produce features that hold up across lighting, weather and domains without any fine-tuning. The obvious idea is to match DINOv2 features between frames. The catch: DINOv2 gives one feature per 14 × 14 pixel patch, and odometry needs matches that are accurate to about a pixel.

This paper is a clean answer to that mismatch. Reading it gives you three reusable pieces: a keypoint detector with no learned parameters that fits a patch-based backbone, a recipe for mixing a coarse foundation feature with a fine CNN feature, and a pose layer that lets the network learn which matches to trust.

## Before you read

- **Visual odometry, frame-to-frame vs multi-frame.** VO estimates how the camera moved between images and chains those motions into a trajectory. A **frame-to-frame** method looks at two images at a time and never revisits its answer. A **multi-frame** method (DSO, DROID-VO, DPVO) keeps a window of recent frames and optimizes their poses together (bundle adjustment), which is more accurate and more expensive. SLAM adds loop closure on top.
- **Monocular scale ambiguity.** From one camera you cannot tell a small scene close by from a large scene far away. Two views give the rotation and the *direction* of the translation, but not its length. Something else has to provide the scale: a second camera, an IMU, wheel odometry, or (in benchmarks) the ground truth.
- **Detector, descriptor, matcher.** A feature-based pipeline has three parts. The **detector** picks a few hundred distinctive pixels (keypoints). The **descriptor** gives each keypoint a vector that should look the same when the same 3D point is seen in another image. The **matcher** pairs keypoints across the two images. SuperPoint is a well-known network that does detection and description together. LightGlue is a transformer that does the matching.
- **DINOv2 and patches.** DINOv2 is a Vision Transformer (ViT) trained on a large image collection without labels. A ViT cuts the image into square patches (here 14 × 14 pixels) and outputs one vector per patch (384 numbers for the small model, ViT-S). So a 476 × 630 image becomes a 34 × 45 grid of features. The features carry meaning ("this is part of a car wheel") and are robust, but every pixel inside one patch shares the same vector.
- **Essential matrix and the eight-point algorithm.** If a 3D point appears at x_i in the first image and x_j in the second, the two positions satisfy one equation, x_jᵀ E x_i = 0, where the 3 × 3 **essential matrix** E encodes the rotation and translation direction between the cameras. Each match gives one linear equation in the nine entries of E, so eight or more matches are enough to solve for E with linear algebra. E is then split back into R and t.

## The problem

| Approach | How it works | Where it fails |
|---|---|---|
| Classical feature VO/SLAM (ORB-SLAM3, SVO, DSO) | Hand-designed features or raw pixel intensities, then geometry | Low texture, changing light, dynamic objects |
| Learned detector-descriptor (SuperPoint) | A CNN trained to detect and describe keypoints | Less robust in hard scenes (fog, darkness, blur, large moving objects), as the paper's ablation shows |
| End-to-end dense learned VO (DROID-SLAM, DPVO, DPV-SLAM) | Dense optical flow with iterative updates, then bundle adjustment | Memory and compute. Even the "sparse patch" variants must store a dense feature map |
| Flow-based frame-to-frame VO (TartanVO, DiffPoseNet) | Predict optical flow, regress or solve the pose | Limited accuracy and generalization (the baselines this paper beats) |
| DINOv2 used directly for matching | One feature per 14 px patch | Too coarse for pixel-level accuracy. Earlier work adds a second, dense refinement stage (RoMa), which is too slow for real-time VO |

The paper also cites a specific failure reported by OmniGlue: pairing SuperPoint keypoints with DINOv2 features does not work well in sparse matching. Our reading of why: SuperPoint puts keypoints wherever it likes, so several can fall into one patch and receive the same DINOv2 vector, while other patches get none.

So the goal is narrow and concrete: use DINOv2 features **directly, in one stage, with sparse keypoints**, and still get pixel-accurate matches in real time.

![Figure 1. The idea in five panels. (a) Detected keypoints (green dots). (b) DINOv2 features: blocky, one colour per patch, but consistent across the scene. (c) FinerCNN features: thin edge-like detail at pixel resolution. (d) Matches between two frames; the paper draws the 20 most and 20 least confident ones in two colours. (e) The estimated trajectory on TartanAir MH000 (orange) against ground truth (black dashes). (From the paper.)](fig1.jpg)

Panels (b) and (c) of Figure 1 are the whole argument in two pictures. The DINOv2 map is made of large blocks. The CNN map is sharp but has no notion of what it is looking at. The method uses both.

## Key idea

Three choices carry the paper.

1. **Put exactly one keypoint in each DINOv2 patch.** Divide the image into the same 14 × 14 grid that DINOv2 uses, and in each cell keep the pixel with the strongest image gradient. Every keypoint now owns a different DINOv2 feature, and the keypoint itself sits on a sharp, well-localized pixel.
2. **Describe each keypoint twice.** Take the DINOv2 vector of its patch (what it is) and the vector of a small CNN at its exact pixel (where exactly it is), and fuse them.
3. **Learn which matches to trust.** A transformer matches the keypoints and outputs a confidence for every match. A differentiable eight-point solver uses these confidences as weights, and a loss on the resulting pose teaches the network to give low weight to matches that hurt the pose.

**An analogy.** You have to find the same spot in two photos of a city. DINOv2 is a friend who tells you the neighbourhood: "it is on the brick wall next to the bridge". That is hard to fool, but it only narrows things down to a block. FinerCNN is a magnifying glass: "it is the corner of this exact brick". The glass alone would confuse one brick corner with another on the far side of town. Together they give a unique address. The grid-aligned detector is the rule "name one spot per block", so that no two spots share the same neighbourhood description.

| | Before (SuperPoint + learned matcher) | This paper |
|---|---|---|
| Where keypoints go | Wherever the detector network fires | One per DINOv2 patch, at the strongest gradient |
| Descriptor | One CNN feature | Frozen DINOv2 (384-D) + FinerCNN (64-D), fused to 192-D |
| Bad matches | Removed later, e.g. by RANSAC | Down-weighted by a learned confidence inside the pose solver |
| What the training signal is | Correct matches | Correct matches, then also the accuracy of the pose |

## How it works

```flow
1. Detect grid-aligned keypoints | Gradient map, one maximum per 14 × 14 cell, NMS, threshold, keep the top 512.
2. Describe each keypoint | Frozen DINOv2 patch feature (384-D) + FinerCNN pixel feature (64-D) → one 192-D vector.
3. Match with a transformer | 12 LightGlue layers of self- and cross-attention give an assignment matrix and a confidence per match.
4. Solve the pose | A confidence-weighted eight-point algorithm returns R and the direction of t.
5. Train with two losses | Matching loss for 4 epochs, then matching + pose loss for 10 more, on TartanAir only.
6. Run as odometry | Each frame is matched against the latest keyframe; a new keyframe is set when matches move more than 24 px on average.
```

![Figure 2. The full architecture. An image pair enters on the left. Top: the keypoint detector (Gaussian → Sobel → MaxPooling → NMS), which has no learned parameters. Blue box: DINOv2 (frozen, snowflake) and FinerCNN each produce a feature map, the keypoints query both, and the two features are concatenated. Orange box: self- and cross-attention repeated L times, then the assignment matrix and the confidence MLP. Green box: the weighted eight-point algorithm outputs the relative pose. The dashed arrows along the bottom show that gradients of both losses flow back into the matcher and the descriptor. (From the paper.)](fig2.jpg)

### Step 1: Detect grid-aligned keypoints

**In:** one image. **Out:** up to 512 pixel positions.

The detector is a few classical image operations with nothing to train.

1. Smooth the image with a Gaussian filter (kernel size 5, standard deviation 2.0) and apply a Sobel filter. This gives a **gradient map**: a large value where brightness changes sharply (edges, corners), a small value on flat surfaces.
2. Cut the gradient map into cells of r_P = 14 pixels, the DINOv2 patch size. A max-pooling operation with kernel 14 and stride 14 keeps the single strongest pixel in every cell.
3. Winners of neighbouring cells often sit right on the shared border, a few pixels apart. Non-maximum suppression (NMS) with radius r_NMS = 8 removes the weaker of two close points.
4. Drop points whose gradient magnitude is below 0.01 (blank wall, sky), then keep the 512 strongest.

![Figure 3. The detector step by step. Left: input image. Middle: the gradient map with the 14-pixel grid (dashed lines) and the strongest pixel of each cell (blue). Right: what happens to those candidates. Red points are removed by NMS, orange by the gradient threshold, black by the top-k cut; green points are the final keypoints. Note that the orange and black points are in the sky and on smooth surfaces. (From the paper.)](fig3.jpg)

A quick count for a TartanAir image of 476 × 630 pixels: 476 / 14 = 34 and 630 / 14 = 45, so there are 34 × 45 = 1,530 cells and at most 1,530 candidates. After NMS and the threshold, the best 512 remain, about one cell in three.

Why this design? In Step 2 a keypoint looks up its DINOv2 feature by integer division of its coordinates by 14. Two keypoints in the same cell would get the identical 384 numbers. One winner per cell means the semantic part of every descriptor is different. The paper states the goal as "aligning keypoints with DINOv2 coarse features"; the explanation in terms of identical vectors is our reading. The paper names two more benefits: a large NMS radius spreads keypoints over the whole image, which makes pose estimation better conditioned, and the detector is 6× faster than SIFT and 4× faster than the SuperPoint detector.

### Step 2: Describe each keypoint

**In:** the image and the keypoint positions. **Out:** one 192-D vector per keypoint.

![Figure 4. The two encoders. Top (orange): the DINOv2 ViT turns the image into a coarse map F_DINO of size H/14 × W/14 with 384 channels. Bottom (green): FinerCNN goes down a pyramid from full resolution to 1/16, then fuses the levels back up, first at 1/4 and then at full resolution, giving F_FINE of size H × W with 64 channels. (From the paper.)](fig4.jpg)

Figure 4 shows the two branches.

- **DINOv2 (ViT-S, frozen).** Output F_DINO has size H/14 × W/14 × 384. Its weights are never updated.
- **FinerCNN (trained).** A light CNN built from the "basic layer" blocks of XFeat, a fast matching network. It downsamples step by step to H/16 × W/16 so that each feature sees a wide area, then fuses the intermediate maps at H/4 × W/4 and again at H × W. Output F_FINE has size H × W × 64: one vector for every pixel.

For keypoint i at position (x_i, y_i):

```
f_FINE  = F_FINE( x_i, y_i )                      64 numbers, exact pixel
f_DINO  = F_DINO( floor(x_i / 14), floor(y_i / 14) )   384 numbers, the patch it lies in
f_i     = Linear( [ f_DINO , f_FINE ] )           448 numbers → 192
```

In words: read the fine feature at the pixel, read the coarse feature of the patch around it, glue them end to end and compress with one linear layer. Example: a keypoint at row 207, column 333 lies in patch (floor(207/14), floor(333/14)) = (14, 23), because 14 × 14 = 196 ≤ 207 < 210 and 23 × 14 = 322 ≤ 333 < 336.

Why both? The ablation later shows it directly. DINOv2 alone matches less precisely, and FinerCNN alone is about as good as SuperPoint. The gain appears only when the two are combined.

### Step 3: Match with a transformer

**In:** K = 512 descriptors and positions from each image. **Out:** a list of matches (i, j), each with a confidence weight.

The matcher is LightGlue with L = 12 layers, 3 attention heads and 64 dimensions per head (3 × 64 = 192). Each layer updates every descriptor twice, once with self-attention and once with cross-attention:

```
f_i  ←  f_i + MLP( [ f_i , m_i ] )
m_i  =  Σ_j  Softmax_j( a_ij ) · v_j
```

Here m_i is a "message": a weighted average of the value vectors v_j of other keypoints, where the weight of keypoint j is the attention score a_ij passed through a softmax. The descriptor is updated by adding a small network's output computed from itself and the message.

The score a_ij is computed in two ways.

- **Self-attention** (j in the same image): `a_ij = q_iᵀ · R(x_j − x_i) · k_j`. q and k are the query and key vectors (linear projections of the descriptors). R is a rotary positional encoding that depends only on the *offset* between the two keypoints. This lets a keypoint ask "what is 40 pixels to my left?" and build up context: I am the corner of a window with a pillar beside it.
- **Cross-attention** (j in the other image): `a_ij = k_iᵀ · k_j`. No positions, only similarity. It is symmetric, so it is computed once and used in both directions. This lets a keypoint look for its candidates in the other image.

After the layers, three small heads turn the descriptors into matches.

```
S_ij = Linear(f_i)ᵀ · Linear(f_j)          similarity of i (image t) and j (image t+1)
σ_i  = Sigmoid( Linear(f_i) )               matchability of i, between 0 and 1
P_ij = σ_i · σ_j · Softmax_k(S_kj)_i · Softmax_k(S_ik)_j
```

P is the **soft assignment matrix**. The first softmax asks "among all points of image t, how much does j prefer i?" and the second asks "among all points of image t+1, how much does i prefer j?". The matchability σ says whether a point has a partner at all; a point that is occluded or has left the view should get σ near 0. A small example: σ_i = 0.9, σ_j = 0.8 and the two softmax values 0.7 and 0.9 give P_ij = 0.9 × 0.8 × 0.7 × 0.9 ≈ 0.45. If j is on an object that vanished (σ_j = 0.05), P_ij cannot exceed 0.05.

A pair becomes a match when both points are predicted as matchable and each is the other's best partner. Finally, for every accepted match a confidence is computed from the two final descriptors:

```
w_ij = ConfMLP( [ f_i , f_j ] )
```

This weight is separate from P. P decides *whether* i and j correspond. w decides *how much the pose solver should listen* to that match.

### Step 4: Solve the pose

**In:** the matches and their weights. **Out:** R and the direction of t.

Each match gives the epipolar equation from the primer, with image coordinates normalized to [0, 1]:

```
x_jᵀ · E · x_i = 0          x_i = [x_i, y_i, 1]ᵀ,  x_j = [x_j, y_j, 1]ᵀ
```

Multiplying it out gives one linear equation in the nine entries of E. Stack one such row per match into a matrix Φ, write E as a 9-vector flat(E), and scale each row by its confidence:

```
diag(w) · Φ · flat(E) = 0
```

With noisy matches no E satisfies all rows, so the solver takes the flat(E) that makes the left side as small as possible. This is the last singular vector from a singular value decomposition (SVD) of diag(w)·Φ. E is then forced to rank 2, which a valid essential matrix must have. Splitting E gives several candidate (R, t) pairs. The **cheirality** test keeps the one that puts the triangulated points in front of both cameras.

What the weight does: the quantity being minimized is a sum of squares, so a match with w = 0.1 counts 0.1² = 1/100 as much as a match with w = 1. A keypoint on a moving car violates the epipolar equation of the static scene. If the network gives it a small w, the solver nearly ignores it. No RANSAC loop is needed, and every operation (weighting, SVD) is differentiable, so a loss on the output pose can send gradients back into w.

Two small slips in the paper's text here: the printed row of Φ drops two subscripts, and the minimized quantity is printed as ‖diag(w) flat(E)‖² without Φ. The meaning is clear from the equation above. The paper calls E the essential matrix but does not spell out how the camera intrinsics enter the coordinates.

### Step 5: Train with two losses

**Matching loss L_m.** It is the LightGlue loss. Ground-truth matches come from TartanAir's true relative pose and per-pixel depth: project a keypoint of frame t into frame t+1 and see which keypoint it lands on, if any.

```
L_m = − average over the L layers of [
          mean over true matches (i, j) of        log P_ij
        + ½ · mean over unmatchable points of t    log(1 − σ_i)
        + ½ · mean over unmatchable points of t+1  log(1 − σ_j)  ]
```

In words: make P large for true pairs, and make σ small for points that have no partner. The loss is applied to the assignment predicted after every layer, not only the last, which gives each layer a direct training signal.

**Pose loss L_p.** It compares the pose from Step 4, (R̂, t̂), with the ground truth (R, t):

```
L_p = λ_t · ‖ t̂ / max(‖t̂‖, ε)  −  t / max(‖t‖, ε) ‖  +  λ_r · ‖ Log(R̂) − Log(R) ‖
```

Both translations are first divided by their own length (ε = 1e-6 only prevents division by zero), so only the *direction* is compared. That is how the loss respects the scale ambiguity. Log(·) turns a rotation matrix into a 3-vector (axis times angle), and the second term is the distance between those vectors. Weights are λ_t = 400 and λ_r = 180. Example: if the predicted direction is 2° off, the two unit vectors differ by 2·sin(1°) ≈ 0.035, and the translation term is 400 × 0.035 ≈ 14.

**Total loss.**

```
L_t = (1 − λ_p) · L_m + λ_p · L_p
```

The schedule matters. For the first 4 epochs only L_m is used (λ_p = 0): the matcher must produce sensible matches before a pose can be computed from them. From epoch 5, λ_p grows by 1.5 × 10⁻⁴ per training step until it reaches 0.9, which takes 0.9 / 0.00015 = 6,000 steps. Training continues with L_t for 10 epochs. By the end, 90% of the loss is about pose accuracy. The paper says this is what "guides the matching layer to down-weight matches that are detrimental to pose accuracy".

Training data is TartanAir only (synthetic). Hardware is one RTX 4090 with an Intel i9-12900K, and training takes about 3 days. DINOv2 stays frozen and the detector has nothing to learn, so the trained parts are FinerCNN, the linear projector, the matcher and the confidence MLP. Batch size, learning rate and whether the matcher starts from pretrained LightGlue weights are not given.

### Step 6: Run as odometry

- **Keyframes.** Each new frame is matched against the latest **keyframe**, not the previous frame. When the mean pixel displacement of the matches exceeds 24 px, the current frame becomes the new keyframe. This guarantees enough parallax. With almost no translation or pure rotation, the eight-point algorithm is unstable. For example (toy numbers), at 10 px of average motion per frame the displacement reaches 30 px at the third frame, so every third frame becomes a keyframe.
- **Frame skipping.** On EuRoC and KITTI only every second frame is processed. On TartanAir MH every frame is used, because the camera motion there is already large.
- **Scale.** The network outputs only the direction of t. Following TartanVO, the predicted translation is scaled with the ground truth. Our reading is that each relative translation gets its true length.
- **Resolution.** 476 × 630 for TartanAir, 476 × 742 for EuRoC and 364 × 1008 for KITTI. All are multiples of 14.
- **Speed.** Half-precision (FP16) inference in PyTorch.

Every frame's pose is stored relative to its keyframe, and chaining these gives the full trajectory. There is no bundle adjustment, no map and no loop closure.

## Worked example

**Part 1. One keypoint through the pipeline.** Toy numbers for illustration, not from the paper. A car drives down a garage aisle. The image is 476 × 630.

| Stage | What happens to our keypoint |
|---|---|
| Detect | The corner where a yellow pillar guard meets the floor is the strongest gradient in its cell, at row 207, column 333. Its neighbour-cell rival 5 px away is weaker and is removed by NMS (5 < 8). |
| Describe | DINOv2 patch (14, 23) gives 384 numbers that say roughly "base of a pillar". FinerCNN at the pixel gives 64 numbers that say "this exact corner". Fused: 192 numbers. |
| Match | The garage has ten identical pillars. Self-attention adds context (a parked white car is to the right, a sign above). Cross-attention finds the corner in the keyframe with the same context. P = 0.45, mutual best, accepted. |
| Weigh | The match is on a static, sharp corner: w ≈ 0.9. A match on a car that is backing out of a slot gets w ≈ 0.1. |
| Solve | In the weighted eight-point system the moving-car match counts 0.1² / 0.9² ≈ 1/80 as much as the pillar match. R and the direction of t come out of the SVD. |
| Scale | The length of t is taken from an external source (ground truth in the paper). |

**Part 2. A real case from the paper: KITTI sequence 07.** This is a real urban drive that the model has never seen (training was synthetic). In the zoomed section a car close to the camera fills a large part of the image; the paper labels it "large unseen dynamic object".

![Figure 6, panels (d) and (e). Top: trajectories on KITTI 06 and 07 for three configurations. Black dashes are ground truth, orange is DINO-VO, blue uses SuperPoint for detection and description (SP / SP), green uses SuperPoint keypoints with DINOv2 features only (SP / D). Middle: frame-to-frame translation error in metres inside the red square. Bottom: the image at that moment. On KITTI 06 the green path drifts far away. On KITTI 07, with a car crossing, blue and green spike while orange stays low. (From the paper.)](fig7.jpg)

Read the right column of the figure from top to bottom.

| What | Reading |
|---|---|
| Scene | A dark car close in front of the camera covers a large part of the image. |
| SP / SP (blue) | The frame-to-frame translation error jumps to about 0.5–0.7 m, with one peak leaving the plot above 0.8 m (read off the plot). |
| SP / D (green) | One spike of about 0.55 m (read off the plot). |
| DINO-VO (orange) | Stays below about 0.15 m through the same frames (read off the plot). |
| Whole sequence | DINO-VO: t_rel 2.57%, r_rel 3.31°/100 m, ATE 7.39 m (Tables III and IV of the paper). |

No motion segmentation and no explicit outlier filter is involved. The paper credits the learned weights. Note the less flattering number in the last row: 3.31°/100 m is DINO-VO's worst rotation result, and three of the four general baselines do better on this sequence.

The left column (KITTI 06) shows the other lesson. With DINOv2 features alone (green), the path bends away from the ground truth and never recovers, although nothing unusual happens in the scene (the paper labels it only "unseen outdoor scene"). Our reading: coarse features give matches that are a few pixels off, and frame-to-frame odometry accumulates that as drift.

## Results

**Setup.** Training uses TartanAir only. Tests are on TartanAir MH (hard synthetic sequences with fog, rain, dynamic objects and lighting changes), EuRoC (a real drone indoors, with dark scenes and aggressive motion) and KITTI (real driving). Metrics:

- **ATE** (absolute trajectory error, metres): how far the estimated trajectory is from the true one overall.
- **t_rel** (%) and **r_rel** (°/100 m): KITTI drift, averaged over segments of 100–800 m. t_rel = 1.70% means about 1.7 m of position error per 100 m driven.
- **MMA @ N px** (mean matching accuracy): the share of predicted matches that are correct within N pixels. **Recall** (at 5 px): the share of true matches that were found.

The fair comparison is against other frame-to-frame methods. Multi-frame methods are listed for reference.

**TartanAir MH, ATE in metres (frame-to-frame methods)**

| Sequence | TartanVO | DiffPoseNet | DINO-VO |
|---|---|---|---|
| MH000 | 4.88 | 2.56 | **0.87** |
| MH001 | 0.26 | 0.31 | **0.19** |
| MH002 | 2.00 | 1.57 | **0.28** |
| MH003 | 0.94 | 0.72 | **0.25** |
| MH004 | 1.07 | **0.82** | 1.19 |
| MH005 | 3.19 | 1.83 | **0.92** |
| MH006 | 1.00 | 1.32 | **0.23** |
| MH007 | 2.04 | 1.24 | **0.73** |
| Average | 1.92 | 1.29 | **0.58** |

Multi-frame methods on the same sequences, average ATE: DeepV2D 5.03, DROID-VO 0.52, DPVO 0.17. SVO and DSO fail on MH004 and have no average; on the other sequences their errors are 1.17–19.2 m and 0.35–12.58 m.

**EuRoC, ATE in metres (frame-to-frame methods; ∓ = stereo)**

| Sequence | TartanVO | iSLAM-VO∓ | MAC-VO∓ | DINO-VO |
|---|---|---|---|---|
| MH01 | 0.693 | 0.320 | 0.240 | **0.150** |
| MH02 | 0.325 | 0.462 | 0.256 | **0.118** |
| MH03 | 0.550 | 0.380 | 0.260 | **0.254** |
| MH04 | 1.153 | 0.962 | **0.496** | 0.982 |
| MH05 | 1.021 | 0.500 | 0.560 | **0.454** |
| V101 | 0.447 | 0.366 | **0.197** | 0.298 |
| V102 | 0.389 | 0.414 | **0.096** | 0.260 |
| V103 | 0.622 | 0.313 | **0.198** | 0.559 |
| V201 | 0.433 | 0.478 | **0.145** | 0.334 |
| V202 | 0.749 | 0.424 | **0.270** | 0.278 |
| V203 | 1.152 | 1.176 | **0.425** | 0.763 |
| Average | 0.680 | 0.527 | **0.286** | 0.404 |

(The paper's table prints "V102" and "V202" twice each; we read the second ones as V103 and V203.) Multi-frame averages: DSO 0.601, DeepV2D 1.173, DROID-VO 0.186, DPVO 0.105.

**KITTI drift, general frame-to-frame methods (sequences 06 / 07 / 09 / 10 / average)**

| Method | t_rel % | r_rel °/100 m |
|---|---|---|
| TartanVO | 4.72 / 4.32 / 6.00 / 6.89 / 5.48 | 2.95 / 3.41 / 3.11 / 2.73 / 3.05 |
| DiffPoseNet | 2.93 / 4.06 / 4.02 / 3.95 / 3.74 | 1.76 / 2.35 / 0.51 / 1.23 / 1.46 |
| iSLAM-VO∓ | 4.30 / 3.23 / 4.22 / 4.63 / 4.09 | 1.16 / 1.75 / 1.41 / 1.40 / 1.43 |
| MAC-VO∓ | 2.91 / 3.56 / 6.89 / 8.03 / 5.34 | 1.74 / 2.58 / 2.69 / 3.82 / 2.70 |
| **DINO-VO** | **1.65 / 2.57 / 1.64 / 0.96 / 1.70** | 0.82 / 3.31 / 0.93 / 0.71 / 1.44 |

**KITTI drift, methods trained or designed for driving** ("–" = not reported)

| Method | t_rel % (06 / 07 / 09 / 10) | r_rel °/100 m (06 / 07 / 09 / 10) |
|---|---|---|
| DeepVO | 5.42 / 3.91 / – / 8.11 | 5.82 / 4.60 / – / 8.83 |
| DFVO | – / – / 2.47 / 1.96 | – / – / 0.30 / 0.31 |
| HDVO∓ | – / – / 1.97 / 1.89 | – / – / 0.71 / 0.56 |
| XVO | 3.92 / 5.96 / – / 3.31 | 1.46 / 3.96 / – / 1.52 |
| DualRefine | – / – / 3.43 / 6.80 | – / – / 1.04 / 1.13 |
| ALH-VO∓ | 3.64 / 2.53 / 2.01 / 2.01 (avg 2.55) | 1.88 / 1.46 / 1.35 / 1.32 (avg 1.50) |

**KITTI ATE in metres, against SLAM systems (which can close loops)**

| Seq | ORB-SLAM3 | LDSO | DPV-SLAM++ | MambaVO++ | DINO-VO |
|---|---|---|---|---|---|
| 00 | 6.77 | 9.32 | 8.30 | **6.19** | 39.8 |
| 01 | X | 11.68 | 11.3 | **8.04** | 24.8 |
| 02 | 30.5 | 31.98 | 39.6 | **27.73** | 42.6 |
| 03 | **1.04** | 2.85 | 2.50 | 1.94 | 1.51 |
| 04 | 0.93 | 1.22 | 0.78 | 0.59 | **0.35** |
| 05 | 5.54 | 5.1 | 5.74 | **3.05** | 15.4 |
| 06 | 16.6 | 13.55 | 11.6 | 11.79 | **3.91** |
| 07 | 9.70 | 2.96 | **1.52** | 1.7 | 7.39 |
| 08 | 60.7 | 129.0 | 110.9 | 105.4 | **21.6** |
| 09 | 7.89 | 21.64 | 76.7 | 63.24 | **7.16** |
| 10 | 8.65 | 17.36 | 13.7 | 10.51 | **1.31** |
| Avg | X | 22.42 | 25.7 | 21.84 | **15.1** |

**KITTI ATE in metres, against multi-frame VO (no loop closure)**

| Seq | DSO | DROID-VO | DPVO | MambaVO | DINO-VO |
|---|---|---|---|---|---|
| 00 | 126.7 | 98.4 | 113.2 | 112.4 | **39.8** |
| 01 | 165.0 | 84.2 | 12.7 | **8.16** | 24.8 |
| 02 | 138.7 | 108.8 | 123.4 | 93.78 | **42.6** |
| 03 | 4.77 | 2.58 | 2.09 | 1.80 | **1.51** |
| 04 | 1.08 | 0.93 | 0.68 | 0.66 | **0.35** |
| 05 | 49.5 | 59.2 | 58.9 | 56.51 | **15.4** |
| 06 | 113.6 | 64.4 | 54.8 | 57.19 | **3.91** |
| 07 | 27.9 | 24.2 | 19.2 | 17.9 | **7.39** |
| 08 | 120.2 | 64.5 | 115.9 | 116.0 | **21.6** |
| 09 | 74.3 | 71.8 | 75.1 | 73.56 | **7.16** |
| 10 | 16.3 | 16.9 | 13.6 | 14.37 | **1.31** |
| Avg | 76.3 | 54.2 | 53.6 | 50.21 | **15.1** |

SVO completes only sequence 04 (58.4 m). The numbers of the other methods in these two tables are taken from the DPV-SLAM paper, not rerun by the authors.

**Ablation (Table VI of the paper).** "Det / Desc" names the detector and descriptor. SP = SuperPoint, D = DINOv2, F = FinerCNN, SAL = the salient detector of Step 1, "-A" = with grid alignment. The last row is DINO-VO.

| Det / Desc | Recall | MMA @ 1 / 3 / 5 / 10 px | ATE m: TartanAir / EuRoC / KITTI |
|---|---|---|---|
| SP / SP | 92.7 | 36.8 / 70.4 / 78.3 / 83.3 | 1.14 / 0.616 / 28.2 |
| SP / D | 89.1 | 36.4 / 69.1 / 76.4 / 80.7 | 1.03 / 0.630 / 56.1 |
| SP / F | 92.6 | 36.7 / 71.0 / 78.6 / 83.3 | 1.11 / 0.634 / 30.3 |
| SP / D+F | 92.2 | 38.0 / 73.0 / 80.9 / 84.6 | 0.68 / 0.420 / 20.1 |
| SP-A / D+F | 92.6 | 36.9 / 71.3 / 80.1 / 83.3 | 0.71 / 0.460 / 28.1 |
| SIFT / D+F | 83.4 | 33.8 / 67.0 / 75.1 / 77.3 | 1.14 / 0.584 / 25.9 |
| SIFT-A / D+F | 88.7 | 31.8 / 65.6 / 78.6 / 83.7 | 0.92 / 0.565 / 18.2 |
| SAL / D+F | 88.3 | 33.9 / 71.6 / 82.2 / 83.6 | 0.78 / 0.528 / 19.8 |
| **SAL-A / D+F** | 91.0 | 33.1 / 68.5 / 82.8 / 87.0 | **0.58 / 0.404 / 15.1** |

**Runtime and memory** (EuRoC, 476 × 742, FP16, RTX 4090 + i9-12900K)

| Detector | FinerCNN | DINOv2 | Matching | Pose | Total |
|---|---|---|---|---|---|
| 0.65 ms | 1.10 ms | 4.05 ms | 3.85 ms | 4.15 ms | 13.8 ms |

![Figure 5. Inference time (horizontal, ms) against GPU memory (vertical, GB) on EuRoC. DINO-VO is the orange star in the bottom-left corner. TartanVO and iSLAM-VO are close in memory but slower; DPVO, DROID-VO and MAC-VO need several GB. (From the paper.)](fig5.jpg)

How to read these numbers:

- **TartanAir.** DINO-VO wins 7 of 8 sequences among frame-to-frame methods, and its average error is 70% below TartanVO and 55% below DiffPoseNet. It even comes close to multi-frame DROID-VO (0.58 vs 0.52), but DPVO (0.17) is still far ahead. This is the training domain, so it is the easiest case.
- **EuRoC is the weak spot.** DINO-VO is 40% better than TartanVO and 23% better than iSLAM-VO, and it finishes all sequences. It wins 4 of 11 sequences, all in the Machine Hall. In the six Vicon-room sequences the stereo MAC-VO wins every time, and on average MAC-VO is clearly better (0.286 vs 0.404). The paper's counterpoint is cost: MAC-VO needs a stereo camera, about 6× the GPU memory and 13× the time. Multi-frame DPVO (0.105) is about four times more accurate.
- **KITTI drift is the headline.** Average t_rel is 1.70%, 54% below the next best general method, DiffPoseNet (3.74%). Average r_rel is 1.44, practically tied with iSLAM-VO (1.43). The paper's text says DINO-VO has the lowest t_rel "on 3 out of 4 sequences" among general methods. By its own table it is lowest on all four; "3 of 4" holds only if the driving-specific ALH-VO (2.53 on sequence 07) is included.
- **KITTI vs SLAM.** DINO-VO has the lowest ATE on 5 of 11 sequences (04, 06, 08, 09, 10) and the lowest average, 15.1 m. On 00, 02, 05 and 07 the SLAM systems close loops and win by a wide margin (6.19 vs 39.8 on sequence 00). See Limitations for why the scale handling makes this comparison generous to DINO-VO.
- **Ablation, descriptors.** DINOv2 alone (SP / D) is slightly better than SuperPoint on TartanAir (1.03 vs 1.14) but collapses on KITTI (56.1 vs 28.2). The authors suspect the matcher learns to exploit DINOv2 quirks specific to TartanAir. FinerCNN alone (SP / F) equals SuperPoint and is 2.4× faster. Only D+F improves everything: ATE drops 40%, 32% and 29% on the three datasets against SP / SP.
- **Ablation, detector.** Grid alignment is what makes the salient detector work: SAL → SAL-A improves ATE from 0.78 / 0.528 / 19.8 to 0.58 / 0.404 / 15.1. Without alignment SAL is worse than SuperPoint keypoints on TartanAir and EuRoC (and marginally better on KITTI, 19.8 vs 20.1). Alignment also helps SIFT but slightly hurts SuperPoint.
- **Match accuracy is not pose accuracy.** The final system has *lower* MMA at 1 and 3 px (33.1 / 68.5) than SP / D+F (38.0 / 73.0), yet the best trajectories. It is better at 5 and 10 px, and the paper points to keypoints that are spread more evenly over the image. For pose estimation, well-distributed and reliable matches matter more than a few extra sub-pixel ones.
- **Speed.** 13.8 ms is 72 FPS. The detector and FinerCNN cost 5% and 8% of the time. The pose layer (4.15 ms) is the largest single item, slightly ahead of DINOv2 itself. From Figure 5 (read off the plot): TartanVO about 29 ms and 1.1 GB, iSLAM-VO about 46 ms and 1.4 GB, DPVO about 37 ms and 4.9 GB, DROID-VO about 90 ms and 8.7 GB, MAC-VO about 188 ms and 6.2 GB. The paper summarizes this as up to 9× less memory and 13.5× faster.

![Figure 6, panels (a) to (c). Same layout as the earlier crop: trajectory, zoomed translation error, and the image. (a) TartanAir MH007 with rain, fog and changing light. (b) EuRoC MH04 in near darkness. (c) EuRoC V203 with motion blur and exposure changes. In all three the orange curve (DINO-VO) is the lowest in the error plots. In (c) all three trajectories still differ visibly from the ground truth. (From the paper.)](fig6.jpg)

## Limitations

- **Frame-to-frame only (the authors' own point).** No bundle adjustment, no map, no loop closure, so it drifts more than multi-frame methods. The authors plan to add bundle adjustment and mention metric depth from Depth Anything, which also uses a DINOv2 encoder.
- **Scale comes from ground truth.** The system predicts only the translation direction. In all experiments the length is taken from ground truth, so a real robot needs another source (wheel odometry, IMU, stereo, metric depth).
- **The KITTI ATE comparison is not like for like (our reading).** A monocular SLAM or multi-frame VO system is normally aligned to the ground truth with one global scale, so its scale drift over a multi-kilometre drive counts as error. DINO-VO gets the true length at every step and has no scale drift by construction. This probably explains much of the gap to DSO, DROID-VO, DPVO and MambaVO (50–76 m on average). The t_rel comparison with TartanVO, which uses the same convention, is fairer.
- **Rotation on KITTI 07.** r_rel is 3.31°/100 m, worse than DiffPoseNet, iSLAM-VO and MAC-VO on that sequence. The paper does not discuss it.
- **Missing ablations.** There is no test without the pose loss or without the confidence MLP, so the central claim (learned weights handle dynamic objects) rests on aggregate numbers and one figure. The number of keypoints, the NMS radius, the 24 px keyframe threshold and the DINOv2 model size are not varied.
- **Hand-set per-dataset choices.** Frame skipping on EuRoC and KITTI but not on TartanAir, and a different resolution for each dataset.
- **The timing comparison is not uniform.** DINO-VO runs in FP16 and the other methods in their default settings, all on a desktop RTX 4090. There are no numbers for an embedded GPU.
- **Geometry limits of the eight-point algorithm.** It needs parallax, hence the keyframe rule. It is also known to be degenerate when all points lie on one plane (general knowledge, not discussed in the paper).
- **Only pinhole images.** Fisheye or strongly distorted cameras are not tested.
- **Code.** The paper gives no code or weights link.

## Questions you might have

**Q. SuperPoint and LightGlue already exist. Why not just use them?**
The paper tests exactly that inside its own framework: the SP / SP row uses SuperPoint for detection and description with the same matcher and pose layer. It gets ATE 1.14 / 0.616 / 28.2 m on TartanAir / EuRoC / KITTI, against 0.58 / 0.404 / 15.1 m for DINO-VO. Figure 6 shows where the difference comes from: fog, darkness, blur and a large moving car.

**Q. Why not match DINOv2 features alone, since they are so robust?**
Because one feature covers 14 × 14 pixels. In the ablation, DINOv2-only descriptors have the lowest recall and accuracy of the SuperPoint-keypoint group, and on KITTI their ATE doubles (56.1 vs 28.2 m). The authors suspect the matcher overfits to DINOv2 patterns specific to the training data. Adding the 64-D FinerCNN feature fixes both the precision and the generalization.

**Q. Is one keypoint per patch not a waste of detail?**
There are 1,530 to 1,872 patches at the resolutions used, and only 512 keypoints are kept, so the cap is not binding. The benefit is that no two keypoints share a DINOv2 vector, and the points cover the whole image. The ablation supports this: the same salient detector without alignment (SAL) is clearly worse than with it (SAL-A).

**Q. How does it cope with moving cars without a segmentation mask?**
Through the weights w. During training the pose loss punishes any match that pulls the eight-point solution away from the true pose, whatever the reason: a moving object, a reflection, a slightly wrong location. The confidence MLP learns to give such matches a low weight, and DINOv2's semantic features probably help it recognize what kind of object a point is on (the paper says semantics help "down-weight unfavorable matches"). There is no ablation that isolates this effect.

**Q. Is beating ORB-SLAM3 on average KITTI ATE a fair result?**
Only partly. ORB-SLAM3 fails on sequence 01, so it has no average, and where loops exist (00, 02, 05, 07) the SLAM systems are far better. DINO-VO also receives the true length of every translation, which removes scale drift, the main error source of monocular methods on KITTI (our reading). Read the table as "the relative rotations and translation directions are good", not as "this replaces SLAM".

**Q. Where does the speed come from?**
From working on 512 points instead of a dense field. There is no correlation volume and no iterative update as in DROID or DPVO, the backbone is the smallest DINOv2 (ViT-S), the detector is three filters, and inference is in FP16. The whole thing is 13.8 ms, of which the two proposed parts cost under 2 ms.

**Q. What would I need to run this myself?**
The paper links no code, so you would rebuild it from public parts: DINOv2 ViT-S, LightGlue, XFeat-style layers for FinerCNN, and a weighted eight-point layer. The detector is a few lines. Training needs TartanAir (with depth and poses) and about 3 days on an RTX 4090. At run time you also need a scale source and the camera intrinsics.

## Practical lens

**Where it fits a parking stack.** This is a candidate front end for camera odometry in a GNSS-denied garage: the place where ORB-style features suffer from dim light, glossy floors and motion blur. On a car the missing scale is not a problem, because wheel odometry provides the length of each step, and DINO-VO would supply rotation and translation direction. The idea of *weighting* correspondences instead of rejecting them is the same idea as in an AVM visual SLAM method that uses weighted GICP against AVM distortion error (Sensors 2023). There the weighting targets AVM distortion. Here the weights are learned from a pose loss.

**What would break on a real car.**

- **AVM and fisheye.** The method is trained and tested on pinhole images. AVM images are warped onto the ground plane, and DINOv2 has not seen much of that. A top-down view is also almost entirely one plane, which is a degenerate case for the eight-point algorithm.
- **Repetitive structure.** Pillars and parking lines look alike everywhere. Between consecutive frames the motion is small, so wrong matches are less likely than in loop closure, but the paper has no test in such a scene.
- **Slow driving.** Parking speeds give tiny parallax. The 24 px keyframe rule helps, but while the car waits or creeps, frames pile up against one old keyframe.
- **Compute.** 72 FPS is on an RTX 4090. There is no timing on an onboard computer.
- **Gradient-based keypoints.** Bright parking lines on dark asphalt will attract most of the 512 points. A point on a straight line is poorly localized along the line (the aperture problem).

**What you could try in a week.** Without the trained weights the full system cannot be run, but two of the claims can be checked cheaply on garage logs. (1) Implement the SAL-A detector (Gaussian, Sobel, 14 px max-pooling, NMS 8) and look at where its points land on front-camera and AVM images, compared with ORB or SuperPoint. (2) Take pretrained DINOv2 ViT-S, extract patch features in two frames a second apart, and measure how often nearest-neighbour patch matching confuses one pillar with another. That tells you whether the semantic half of the descriptor carries useful information in a repetitive garage before investing three days of training.

**Paper opportunity.** A wheel-odometry-scaled DINO-VO for parking: wheel speed gives the scale and a motion prior, the learned confidences become measurement weights in a small sliding-window factor graph, and the test is a repetitive, dim garage with moving cars. A second angle links directly to that weighted GICP work: learn the correspondence weights for AVM images from a pose loss, and compare them with the weighting used in that paper.

## Key terms

- **Visual odometry (VO)**: estimating camera motion from images and chaining the motions into a trajectory.
- **Frame-to-frame VO**: VO that uses only two images at a time, with no joint optimization over several frames.
- **DINOv2**: a Vision Transformer trained without labels whose patch features are robust across domains; here the small model with 14 px patches and 384-D features.
- **Keypoint / descriptor**: a distinctive pixel, and the vector used to recognize it in another image.
- **Essential matrix**: the 3 × 3 matrix E with x_jᵀ E x_i = 0 for every correct match; it encodes rotation and translation direction.
- **Weighted eight-point algorithm**: solving for E from eight or more matches by SVD, with each match's equation scaled by a confidence weight.
- **Cheirality**: the requirement that triangulated points lie in front of both cameras; it picks the right (R, t) among the candidates.
- **ATE, t_rel, r_rel**: overall trajectory error in metres; translational drift in % of distance; rotational drift in degrees per 100 m.
