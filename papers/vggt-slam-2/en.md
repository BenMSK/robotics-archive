> **TL;DR** VGGT-SLAM 2.0 builds dense 3D maps from an uncalibrated RGB camera. It runs the VGGT foundation model on short chunks of video and joins the resulting submaps with a factor graph. A new graph design removes the warping drift of version 1 and its failure on flat scenes, and one attention layer inside VGGT turns out to be a training-free check against false loop closures. It reaches 4.1 cm ATE on TUM RGB-D, about 23% lower than VGGT-SLAM, and runs online on a Jetson Thor.

| At a glance | |
|---|---|
| **Task** | Dense 3D mapping and camera tracking from one RGB camera whose calibration is unknown |
| **Input → output** | RGB keyframes, processed in chunks of 4–32 → pose and calibration for every keyframe plus a dense colored point cloud, correct up to one global scale |
| **Core idea** | Two submaps share one image, so that camera's pose and calibration must be equal in both and only a scale is estimated; loop candidates are checked with VGGT's own layer-22 attention |
| **Tested on** | TUM RGB-D (9 sequences), Clio scenes, LaMAR HGE; shown on a barn, an apartment, KITTI 05 and a Jackal robot with a Jetson Thor |
| **Headline result** | 4.1 cm average ATE on TUM against 5.3 cm for VGGT-SLAM, best among methods that are not given the calibration |
| **Code** | Promised "upon publication"; no link in the paper. The SL(4) solver it uses is in the official GTSAM release |

## Why this paper

In visual SLAM, one large network now does a job that used to be a hand-built pipeline. This paper shows clearly which parts the network replaces and which parts are still classical SLAM: submaps, a factor graph, loop closures.

It also touches three things that hurt in a parking garage. Scenes that repeat cause false loop closures, and their office cubicles are a garage's pillars. Flat floors and walls make some geometric fits degenerate. And the camera calibration you were given may be wrong.

Figure 1 shows what comes out: a dense colored map of a whole apartment, built from an iPhone video with no calibration file, which can afterwards be searched with text.

![Figure 1. A map of an apartment (living room, kitchen, bedroom, two bathrooms, closet) built from uncalibrated iPhone images, seen from above. The eight numbered insets are text queries such as "pan on stove" or "tennis ball"; the red boxes are the 3D bounding boxes the system returned. Look at how straight the walls are: no calibration was given. (From the paper.)](fig6.jpg)

## Before you read

- **Feed-forward reconstruction.** A classical front end in the style of ORB-SLAM detects keypoints, matches them, estimates camera motion with a calibration measured offline, triangulates points, and refines everything with bundle adjustment. A geometric foundation model such as DUSt3R, MASt3R or VGGT replaces all of that with one pass of a large transformer. For every input image VGGT returns a camera calibration `K`, a camera pose `T`, a dense depth map `D` and a confidence map `C`.
- **Calibration matrix and back-projection.** `K` is a 3×3 matrix holding the focal lengths, the principal point and a skew term, 5 numbers in total. It turns a 3D point in the camera frame into a pixel. Back-projection is the reverse: pixel (u, v) with depth d becomes the 3D point `d · K⁻¹ · (u, v, 1)`. If `K` is wrong, every back-projected point moves sideways, so the whole cloud is stretched.
- **Submaps, factor graphs, loop closures.** A long video is cut into chunks, and each chunk is reconstructed on its own as a submap. A factor graph holds one variable per node and one measured relation per edge, and an optimizer finds the node values that agree best with all edges. A loop closure is an extra edge added when the camera returns to a place it saw before. It is what cancels accumulated drift, and a false one bends the whole map.
- **Projective ambiguity and SL(4).** With unknown calibration, a reconstruction can have the right "shape" and still be stretched or skewed. Mathematically it is defined only up to a 4×4 matrix acting on homogeneous points (x, y, z, 1), called a homography, with 15 degrees of freedom. Rigid motions, SE(3), and motions with scale, Sim(3), are small subsets of these matrices. SL(4) is the set of 4×4 matrices with determinant 1, a convenient way to store homographies.
- **Attention, queries and keys.** A transformer cuts each image into patches called tokens. In an attention layer every token produces a query vector ("what am I looking for") and a key vector ("what do I offer"). The attention from token a to token b is the dot product of a's query with b's key, passed through a softmax. The result is a table that says how strongly each token "looks at" each other token, including tokens of the other image.

## The problem

VGGT cannot do SLAM alone. It fits about 60 frames on an RTX 4090 with 24 GB, and a SLAM run has thousands. So a back end is still needed: split the video into submaps, align consecutive submaps, find loop closures, optimize. The question is how to align.

| Approach | How submaps are aligned | Where it fails |
|---|---|---|
| VGGT alone | Not needed, all frames in one pass | About 60 frames at most |
| VGGT-SLAM, Sim(3) | Rotation, translation and scale (7 DoF) | Cannot undo the projective distortion of an uncalibrated submap |
| VGGT-SLAM, SL(4) | A full 15-DoF homography, fitted to the 3D points of the frame two submaps share | See below |

The 15 degrees of freedom are 3 for rotation, 3 for translation, 1 for scale, 5 for calibration and 3 projective ones. Version 1 estimated all of them at every submap boundary, and the paper lists three resulting weaknesses.

1. **High-dimensional drift.** Small errors pile up in 15 dimensions. The map bends and warps before a loop closure arrives (Figure 2), and a loop closure cannot always repair it.
2. **Planar degeneracy.** If the shared frame sees only a wall or a flat floor, the 15-DoF fit has no unique answer and the map can diverge. On KITTI, version 1 diverges for both reasons: long distances between loop closures, and most reconstructed points lying on a flat road.
3. **Blind loop closures.** The graph only estimated one homography between submaps, so rotation and translation errors of individual keyframes were never corrected. And loop candidates came from a separate retrieval network (SALAD) with nothing to check them.

![Figure 2. An office loop, seen from above. Left: VGGT-SLAM 1.0 before the loop closure, badly warped by 15-DoF drift. Middle: VGGT-SLAM 2.0 before the loop closure, already close to the true rectangle. Right: 2.0 after the loop closure; the orange box marks the place where the loop closes. Each color is one submap. (From the paper.)](fig1.jpg)

Why is a flat scene a problem for the 15-DoF fit? A background note, not from the paper: a homography of 3D space is pinned down by matched points that are spread in all three directions. If every point lies on one plane, many different matrices move the plane's points correctly and disagree about everything off the plane. The fit picks one of them more or less at random, and the next submap inherits the error.

## Key idea

**1. Enforce what you know, estimate only what you do not.** Consecutive submaps share one image. The two submaps each contain their own estimate of that frame, but it is the same camera at the same instant. So its position, rotation and calibration must be identical in both. The relative rotation and translation are therefore set to zero, the calibrations are forced to agree, and the only quantity estimated from 3D points is one scale factor.

**2. Ask VGGT whether it sees overlap.** When two images overlap, layer 22 of VGGT's attention shows a sharp "spotlight" on the matching location in the other image. When they do not, it shows almost nothing. Turned into a score, this is a free check on loop-closure candidates.

**An analogy.** Two model makers each build a scale model of part of a building, and both worked from one common photo of the same doorway. Version 1 tries every rotation, shift, stretch and skew of model B until its doorway points fit model A's. If the doorway is a flat wall, many warps fit equally well. Version 2 reasons differently: the common photo was taken by one camera, standing in one place, with one lens. So in both models that camera must sit in the same spot. The only thing the two makers can disagree on is the size of their models, and that is one number.

| | VGGT-SLAM | VGGT-SLAM 2.0 |
|---|---|---|
| Unknowns at a submap boundary | 15, fitted to 3D points | 1 scale from 3D points. Calibration comes from VGGT. |
| Graph nodes | One per submap | One per keyframe |
| Loop closure | Retrieved frames are added to the current submap | A separate two-frame submap |
| Loop verification | None. SALAD threshold 0.80 | Attention score at least 0.85. SALAD relaxed to 0.95 |
| Input | Offline images | Live camera stream |

## How it works

```flow
1. Select keyframes | A frame becomes a keyframe when the disparity to the last one reaches 50 pixels.
2. Run VGGT on a submap | n keyframes go in. Calibration, pose, depth and confidence come out. The first image is the last image of the previous submap.
3. Add nodes and intra edges | Every keyframe becomes a node. Edges inside a submap carry the relative pose from VGGT.
4. Add an inter edge | The two copies of the shared frame are linked with zero relative pose, a calibration correction and one scale.
5. Verify loop candidates | SALAD proposes an old frame. VGGT runs on the pair. The layer-22 match score decides if the overlap is real.
6. Close loops and optimize | An accepted pair becomes a two-frame submap. GTSAM optimizes all nodes on SL(4), then poses and points are recovered.
7. Query the map (optional) | A text query finds a keyframe with CLIP, SAM 3 segments the object, and its 3D points get a bounding box.
```

Figure 3 is the picture to keep in mind for steps 3 to 6.

![Figure 3. The factor graph. Blue circles are keyframes. Dashed orange boxes are submaps. Orange intra edges carry rotation and translation. Black inter edges join two copies of the same image, such as H3 and H4, and carry only calibration ("affine") and scale. The pink box is a loop-closure submap (H14, H15) that ties the query frame H12 to the old frame H3. (From the paper.)](fig2.jpg)

### Step 1: Select keyframes

Not every camera frame is used. A frame becomes a keyframe when its disparity (how far the image content has shifted in pixels) from the previous keyframe reaches 50 pixels. This is the value version 1 used; the paper does not describe here how the disparity is measured. Keyframes are collected until there are n of them. n is the submap size: 32 for the TUM benchmark, 16 for the timing tests and the barn, 4 on the Jetson.

Why skip frames? VGGT needs some baseline between views to recover geometry, and every frame costs GPU memory and time.

### Step 2: Run VGGT on a submap

The n keyframes go through VGGT once. The first image of a new submap is the last image of the previous one, so two neighbouring submaps each hold their own estimate of that shared image. The paper calls these two estimates the **overlapping frames**.

**Points in their own camera frame.** VGGT defines 3D points relative to the first camera of a submap. This paper does something different: it back-projects each depth map with its own calibration, using only `K_i⁻¹` and `D_i`. So the points `X_i` of keyframe i live in keyframe i's own camera frame. This small change is what later lets scale be separated from everything else.

**What can be wrong with a submap.** Two reconstructions of the same thing, a and b, are related by a 4×4 homography (Eq. 1 of the paper):

```
X_i^a = H · X_j^b          (points in homogeneous coordinates)
```

and the general homography (Eq. 2) has four blocks:

```
H = [ K·R   t ]
    [ vᵀ    s ]
```

- `R` (3 DoF) and `t` (3 DoF) are rotation and translation.
- `s` (1 DoF) is scale. In homogeneous coordinates the last entry divides the others, so changing `s` shrinks or grows everything.
- `K` (5 DoF) is the affine part, the effect of a wrong calibration: stretch and shear.
- `v` (3 DoF) is the projective part. It makes the last coordinate depend on where the point is, so parallel lines stop being parallel and a box turns into a truncated pyramid.

That is 3 + 3 + 1 + 5 + 3 = 15. The matrix has 16 entries, and one is lost because multiplying all 16 by the same number changes nothing for homogeneous points. SL(4) removes that freedom by scaling every matrix to determinant 1. Example: diag(2, 2, 2, 2) has determinant 16; dividing by 16^(1/4) = 2 gives the identity, which is what it really was.

### Step 3: Add nodes and intra edges

**Nodes.** Every keyframe i gets a node `H_i`, a 4×4 matrix that takes its local, possibly distorted reconstruction into the global map. Version 1 had one node per submap. The nodes live on SL(4) because both edge types below are subsets of it.

**Intra edges** connect consecutive keyframes inside one submap (orange in Figure 3). The measurement is simply the relative pose VGGT reported (Eq. 3):

```
H_ij = T_i⁻¹ · T_j
```

`T_i` and `T_j` are the VGGT poses of keyframes i and j. In words: go from keyframe j's camera frame to the submap frame, then into keyframe i's camera frame. It is a pure rotation and translation. No calibration term is needed, because the projective distortion is the same throughout a submap, so there is nothing to correct between two of its keyframes.

Why have these edges at all? Because they make VGGT's own rotations and translations adjustable. When a loop closure arrives, the optimizer can spread the correction over every keyframe, which version 1 could not do.

### Step 4: Add an inter edge

Inter edges (black in Figure 3) join the two overlapping frames, for example H3 from the first submap and H4 from the second. Both are the same photograph. So the paper sets `R` to identity, `t` to zero and `v` to zero in the general homography, and what is left (Eq. 4) is

```
H_ij = [ K_i⁻¹·K_j   0 ]
       [ 0ᵀ          s ]
```

`K_i` and `K_j` are VGGT's two calibration estimates for the shared image, one from each submap. In words: no rotation, no translation, a factor that converts one calibration estimate into the other, and a scale.

**The calibration block.** A point back-projected with `K_j` is `d · K_j⁻¹ · p`. Multiply it by `K_i⁻¹·K_j` and you get `d · K_i⁻¹ · p`, the point you would have had with `K_i` (our derivation; it follows from the back-projection formula). Small example: if submap A says the focal length is 500 px and submap B says 520 px, with the same principal point, then `K_A⁻¹·K_B` = diag(1.04, 1.04, 1). B's points are widened sideways by 4% and keep their depth. Both `K` may be wrong. The edge does not claim to know the true calibration, only that the two must match.

**The scale.** This is the only place where VGGT's 3D points are used directly, and two facts make it easy.

- The two frames are the same image, so correspondences are free: pixel (u, v) in one is pixel (u, v) in the other.
- Points are stored in their own camera frame (Step 2), so the two clouds share an origin and viewing direction. After the calibration warp, matching points lie on the same ray and differ only in how far along it they are.

So `s` is the median, over all pixels with sufficient depth confidence, of the ratio between the two distances. The confidence threshold is 25%, the same setting as version 1. The median means a few bad depth pixels do not matter. The paper does not say which distance goes on top of the ratio; that is only a convention.

Our reading of why this cures the planar case: a ratio of distances can be measured on a blank wall just as well as on a cluttered desk, whereas a 15-DoF fit needs points spread in depth.

### Step 5: Verify loop candidates

**Proposing.** As in version 1, the SALAD place-recognition network compares frames of the current submap with frames of all earlier submaps, skipping the one directly before (it always overlaps). A pair that passes the SALAD threshold is a candidate.

**Checking.** VGGT is run on just the two images, the query and the retrieved frame. The authors looked at the attention tables inside VGGT and found that layer 22 behaves like a correspondence detector. Figure 4 shows it.

![Figure 4, panel (a). Attention toward one key token (black star, on a plain wall) in layers 21, 22 and 23. Top row: attention from tokens of the same image. Bottom row: attention from tokens of the other image. Only layer 22 (orange frame) shows a clean spot, and in the other image the spot sits where the same piece of wall appears. (From the paper.)](fig4.jpg)

![Figure 4, panel (c). The same test in the Clio office scene with the key token on the floor. Columns from left: the two images, layer 21, layer 22 (orange frame), layer 23. Layer 22 again finds the matching floor patch in the second image (bottom row), although the floor has little texture. (From the paper.)](fig7.jpg)

The spotlight also appears on low-texture regions such as the plain wall in panel (a). The paper says the effect holds for any number of input frames, but only two are needed here.

**The score.** For each key token t of image 1, Eq. 5 forms a ratio:

```
γ_t =  max over query tokens q of image 2 of  Softmax(Q2 · K1ᵀ)[q, t]
      ─────────────────────────────────────────────────────────────
       max over query tokens q of image 1 of  Softmax(Q1 · K1ᵀ)[q, t]
```

`Q1` and `K1` are the query and key vectors of all tokens of image 1 in layer 22, averaged over the attention heads, and `Q2` are the query vectors of image 2. The numerator is the strongest attention this spot of image 1 receives from anywhere in image 2. The denominator is the strongest attention it receives from image 1 itself, which is normally the spot looking at itself. So γ_t near 1 means "image 2 finds this spot as clearly as image 1 does", and γ_t near 0 means "nothing in image 2 looks here".

Then Eq. 6 averages only the best quarter:

```
α_match = mean of the top 25% of all γ_t
```

Only the top quarter is used because even a correct pair overlaps only partly. A candidate is accepted when α_match ≥ 0.85.

A small example. Toy numbers for illustration, not from the paper. Suppose image 1 had only 8 tokens, with γ = 1.05, 0.98, 0.30, 0.25, 0.20, 0.15, 0.10, 0.05. The top 25% are the first two, so α_match = (1.05 + 0.98) / 2 ≈ 1.02 and the pair is accepted. The plain mean would be 0.385, a rejection, although a quarter of the image clearly matches. In a non-overlapping pair all eight values are low, and no choice of subset lifts the score.

Because false matches are now caught, the SALAD threshold is relaxed from 0.80 (version 1) to 0.95, which lets more candidates through.

### Step 6: Close loops and optimize

**The loop-closure submap.** Version 1 added the retrieved old frame into the current submap, so VGGT could not run until retrieval was done. Here an accepted pair becomes its own tiny submap of two frames, and VGGT's output on the pair gives two new nodes. In Figure 3 these are H14 and H15, joined by an intra edge. Each of them is the same image as an existing node, so each gets an inter edge of the Step 4 kind: H14 to the query frame H12, H15 to the old frame H3. No new edge type is needed.

**Optimization.** GTSAM optimizes all nodes on the SL(4) manifold, following version 1, and without robust losses. So every edge counts fully, including a wrong one. The SL(4) solver is now part of the official GTSAM release.

**Recovering the map.** After optimization each keyframe has a global homography `H_i` (the paper writes `H_i^w`, w for world). Eq. 7 turns it into a projection matrix:

```
P_i = K_i · H_i⁻¹        (K_i padded with a zero column to 3×4)
```

In words: `H_i⁻¹` takes a global point into keyframe i's local frame, and `K_i` projects it into the image. Decomposing `P_i` into a calibration and a pose gives the corrected global calibration and camera pose. Global 3D points are simply `H_i · X_i`. Because points were defined in each camera's own frame, no VGGT pose appears in this formula, unlike in version 1.

The result is correct up to a similarity transform: the true scale of the scene is not estimated.

### Step 7: Query the map (optional)

During mapping, a CLIP image embedding (from the Perception Encoder model) is stored for every keyframe. Figure 6 shows the query path. The text query is embedded with CLIP, and the keyframe with the highest cosine similarity is fetched from disk. That image and the text go to SAM 3, which segments the object in 2D. The 3D points behind the mask are collected, and a minimum oriented bounding box is fitted around them. A query takes about 0.36 s on an RTX 3090.

![Figure 6. Open-set object detection for the query "backpack". Top: the text embedding is compared with the stored keyframe embeddings and the best keyframe is retrieved. Right and bottom: SAM 3 segments the backpack in that image. Bottom left: the masked pixels are lifted to 3D and boxed. (From the paper.)](fig8.jpg)

## Worked example

**Part 1. One submap boundary.** Toy numbers for illustration, not from the paper. Submap A ends with image 16, and submap B starts with the same image. VGGT ran twice and disagrees with itself.

| Quantity for image 16 | In submap A | In submap B |
|---|---|---|
| Focal length from VGGT | 500 px | 520 px |
| Distance of the pixel on a pillar | 4.0 | 2.0 |
| Distance of the pixel on the floor | 2.0 | 1.05 |
| Distance of the pixel on a far wall | 9.0 | 4.5 |

The distances are taken after B's points have been warped by diag(1.04, 1.04, 1), so that each pair lies on one ray.

| Step | Version 1 | Version 2.0 |
|---|---|---|
| Rotation, translation | Fitted | Set to zero: it is the same camera |
| Calibration | Fitted | Made equal with K_A⁻¹ K_B = diag(1.04, 1.04, 1) |
| Scale | Fitted jointly with the rest | Ratios 2.0, 1.9, 2.0, so the median gives a factor of 2.0 |
| Projective part | Fitted | Not needed between copies of one frame |

If image 16 showed only the garage floor, version 1 would have a 15-parameter fit on a plane. Version 2.0 would still have clean ratios, one per pixel.

**Part 2. Three real candidates, from Figure 5.**

![Figure 5. Layer-22 attention for one key token (black star) in three image pairs. In each pair the left column shows the two images and the right column the attention from the same image (top) and from the other image (bottom). (a) The pair overlaps: a bright spot in the second image, score 1.026. (b) No overlap: no response, score 0.491. (c) Two different cubicles that look alike, which SALAD matched with high confidence: no response, score 0.550. (From the paper.)](fig3.jpg)

| Pair | What SALAD says | α_match | Decision at 0.85 |
|---|---|---|---|
| (a) Same corridor, overlapping views | Match | 1.026 | Loop closure added |
| (b) Two corridors, no overlap | Not stated | 0.491 | Rejected |
| (c) Two look-alike cubicles | Match, high confidence | 0.550 | Rejected |

Pair (c) is the case that matters. An appearance-based retrieval network sees two white desks with monitors and calls them the same place. VGGT, asked to actually relate the pixels, finds nothing to relate.

**Part 3. The accepted pair in the graph.** In Figure 3 terms, an accepted pair plays out like this. Query frame H12 is matched to old frame H3. VGGT runs on the two images and produces H14 and H15, joined by an intra edge. One inter edge ties H14 to H12 and another ties H15 to H3. The loop is now closed through three edges, each of the simple kinds already described. In Figure 2 this is the moment between the middle and the right picture: the small gap near the orange box disappears, and the correction is shared by all keyframes around the loop.

## Results

All quantitative experiments use the same parameters. Pose accuracy is the RMSE of the absolute trajectory error (ATE): after aligning the estimated trajectory to the ground truth, how far off the camera positions are, in meters. It is measured on 9 TUM RGB-D sequences (handheld camera, small indoor rooms), with 32-frame submaps as in version 1.

**Methods that are not given the calibration, ATE in meters (part 1)**

| Sequence | DROID-SLAM | MASt3R-SLAM | ViSTA-SLAM |
|---|---|---|---|
| 360 | 0.202 | 0.070 | 0.104 |
| desk | 0.032 | 0.035 | 0.030 |
| desk2 | 0.091 | 0.055 | 0.030 |
| floor | 0.064 | 0.056 | 0.070 |
| plant | 0.045 | 0.035 | 0.052 |
| room | 0.918 | 0.118 | 0.067 |
| rpy | 0.056 | 0.041 | 0.023 |
| teddy | 0.045 | 0.114 | 0.080 |
| xyz | 0.012 | 0.020 | 0.015 |
| **Average** | 0.158 | 0.060 | 0.052 |

**Methods that are not given the calibration, ATE in meters (part 2)**

| Sequence | VGGT-SLAM Sim(3) | VGGT-SLAM SL(4) | VGGT-SLAM 2.0 |
|---|---|---|---|
| 360 | 0.123 | 0.071 | **0.050** |
| desk | 0.040 | 0.025 | **0.025** |
| desk2 | 0.055 | 0.040 | **0.029** |
| floor | 0.254 | 0.141 | 0.102 |
| plant | 0.022 | 0.023 | 0.026 |
| room | 0.088 | 0.102 | **0.063** |
| rpy | 0.041 | 0.030 | 0.026 |
| teddy | 0.032 | 0.034 | 0.038 |
| xyz | 0.016 | 0.014 | 0.014 |
| **Average** | 0.074 | 0.053 | **0.041** |

Bold marks a sequence where 2.0 is the best (or tied best) of the six uncalibrated methods.

**Methods that are given the calibration, average ATE**

| Method | Average ATE |
|---|---|
| ORB-SLAM3 | Fails on 5 of 9 sequences, no average |
| DeepV2D | 0.375 m |
| DeepFactors | 0.233 m |
| DPV-SLAM | 0.076 m |
| DPV-SLAM++ | 0.054 m |
| DROID-SLAM | 0.038 m |
| GO-SLAM | 0.035 m |
| MASt3R-SLAM | 0.030 m |

**Loop closures found on the Clio datasets**

| Scene | SALAD 0.80, no verification | SALAD 0.95 with verification |
|---|---|---|
| Cubicle | 2 | 5 |
| Apartment | 0 | 9 |
| Office | False positives, map diverges | 4, none false |

**Retrieval on the LaMAR HGE phone scene, Recall@1.** A retrieved frame counts as correct if it lies within 25 m of the query. With verification, the top five retrieved frames are scored with α_match and the best one is returned.

| Retrieval method | Alone | Reranked |
|---|---|---|
| SALAD | 88.45 | 90.13 |
| NetVLAD | 85.92 | 89.08 |

How to read these numbers:

- **Best average among methods that do not know the calibration.** The paper says about 23% lower than VGGT-SLAM and 22% lower than ViSTA-SLAM. From the rounded table values we get 23% and 21%. Systems that are given the calibration are still a little better (0.030–0.038 m for the top three).
- **The gain is not uniform.** 2.0 is best or tied on 4 of the 9 sequences. Against version 1 SL(4) the big gains are on floor (0.141 → 0.102), room (0.102 → 0.063) and 360 (0.071 → 0.050), and it is slightly worse on plant and teddy.
- **Floor is still the weak spot.** 0.102 m is its worst sequence, behind MASt3R-SLAM (0.056), uncalibrated DROID-SLAM (0.064) and ViSTA-SLAM (0.070). The improvement over version 1 on this flat scene fits the planar-degeneracy story, but that link is our reading; the paper does not discuss single sequences.
- **Verification pays twice.** It removes the false positives that broke the office scene even at the strict 0.80 threshold, and it allows a looser retrieval threshold, which finds more true loops (2 → 5, 0 → 9).
- **Reranking helps a weaker retriever more:** +3.16 points for NetVLAD, +1.68 for SALAD.
- **No ablation on accuracy.** The paper does not report TUM numbers with the new graph but without verification, or the reverse, so the 23% cannot be split between the two ideas.

**Large scenes are shown, not measured.** Three qualitative results come with no error number.

![Figure 7. Open-set queries on the Clio cubicle scene (RealSense D455). Top: the map with eight 3D boxes. Bottom: the SAM 3 masks on the retrieved keyframes. The queries are 1 rock, 2 mouse, 3 sticky notes, 4 glasses, 5 drill, 6 hat, 7 backpack, 8 plane. (From the paper.)](fig10.jpg)

![Figure 8. A 4,200 square foot barn (about 390 m², our conversion) reconstructed from iPhone images with 34 submaps of 16 frames. Top and middle: outside views. Bottom: an inside view with the 3D box returned for the query "large tractor". (From the paper.)](fig9.jpg)

![Figure 9. KITTI sequence 05, reconstructed over more than 2.2 km of driving. Right: the whole map from above. Left: a close-up of one intersection. Version 1 diverges on this dataset. (From the paper.)](fig5.jpg)

The barn and KITTI are both larger than the largest scene in the version 1 paper, which had 22 submaps of 16 frames. The authors say the system is designed mainly for indoor or small outdoor scenes, and KITTI is included to show robustness on a long sequence.

**Speed.** With 16-frame submaps on an RTX 3090 the system runs at 8.4 frames per second, or 6.3 with open-set features. The rate counts only the unique frames of a submap, not the overlapping one. On the same machine MASt3R-SLAM runs at 7.2 and VGGT-SLAM at 6.9.

| Stage | Time per submap |
|---|---|
| VGGT inference | 1248 ms |
| Keyframe detection | 176 ms |
| Loop closure detection | 128 ms |
| Back-end optimization | 8 ms |
| Semantics (optional) | 368 ms |

VGGT takes 1248 of the 1560 ms listed without semantics, and the factor graph takes 8 ms. Any speed-up has to come from a faster network. On a Jackal robot with a Jetson Thor and a RealSense D455, the whole system runs onboard at 3.5 frames per second with 4-frame submaps.

## Limitations

- **When VGGT fails, the SLAM fails.** In an empty four-bedroom house, keyframes that saw only a plain white wall broke the VGGT reconstruction, and the map diverged. There is no lost-tracking recovery.
- **Poses only.** The back end optimizes poses and not points, so misaligned 3D points can leave artifacts and, in the authors' words, some "potentially preventable failure modes".
- **The first frame of a submap counts too much.** VGGT reconstructs everything relative to it, and it also sets the scale of the submap.
- **No robust loss.** A false match that passes the 0.85 threshold enters a plain least-squares problem. The threshold comes from the authors' experiments, and how it behaves in other environments is not studied (our observation).
- **No metric scale and no other sensor.** RGB only.
- **A thin evaluation.** Accuracy is measured only in small TUM rooms. The verification study covers three Clio scenes and one LaMAR scene. There is no ablation that separates the graph redesign from the verification. The KITTI figure says 42 submaps and the text says 44.
- **Layer 22 is an observation, not a theory.** The paper shows that it works on the released VGGT weights and does not explain why this layer and not its neighbours.
- **"Real-time" means a few frames per second.** The rate counts the frames in a submap, which are keyframes (our reading), so the camera itself can run faster.

## Questions you might have

**Q. If only a scale is estimated between submaps, is this not just Sim(3) alignment again?**
No. A Sim(3) edge would assume both submaps have a correct calibration. Here the inter edge also carries `K_i⁻¹·K_j`, which is an affine correction and not a similarity, so two submaps that disagree about the focal length are still made consistent. That is why the nodes stay on SL(4). What 2.0 drops, compared with version 1, is fitting rotation, translation and the projective part to 3D points.

**Q. How can the match score be larger than 1, as in 1.026?**
γ_t is a ratio of two attention values, not a probability. If the best-matching token of image 2 attends to the key token slightly more strongly than image 1's own best token does, the ratio exceeds 1. The score only needs to be compared with the 0.85 threshold.

**Q. Why layer 22?**
The paper found it by looking: layer 22 shows a spotlight on the corresponding location, and layers 21 and 23 do not (Figure 4). No explanation is offered. Our reading is that this ties the method to the specific VGGT weights. The authors say lighter or more robust VGGT variants "can easily be plugged in", but for a retrained network the useful layer would have to be found again.

**Q. Why is a SALAD threshold of 0.95 "more relaxed" than 0.80?**
The paper states only the direction: 0.95 lets more candidates through than 0.80. So the threshold must act on a distance-like quantity where smaller means more similar. That is our reading; the paper does not define it.

**Q. What happens if a false loop closure still gets through?**
It becomes a normal edge in a least-squares problem with no robust loss, so it pulls on the whole map. The office scene without verification shows the outcome: the reconstruction diverges. With verification the paper reports no false positives in its three Clio scenes, which is a small sample.

**Q. What if VGGT's two depth maps of the shared image differ by more than one scale factor?**
The method assumes they do not, and the median over all confident pixels hides small local differences. Whatever is left stays in the map as slightly misaligned points, because the back end never moves points. We read the authors' "artifacts from misaligned 3D points" limitation as partly this.

**Q. What would I need to run this myself?**
The public VGGT weights, SALAD for retrieval, GTSAM with the SL(4) solver (a pip install), and a GPU: an RTX 3090 for 16-frame submaps or a Jetson Thor for 4-frame ones. For queries, also the Perception Encoder CLIP model and SAM 3. No training and no calibration are needed. The authors' own code was not yet released when the paper was written.

## Practical lens

**Where it fits a parking stack.** VGGT is a dense front end that needs no calibration, and the paper's contribution is a careful back end around it. Two pieces can be lifted out on their own.

- **Attention-based loop verification.** A garage with identical pillars and parking lines is perceptual aliasing at its worst, as their cubicles are. A training-free α_match on top of whatever place recognition is in use is cheap to test.
- **"Same frame, same pose" constraints.** Do not fit a high-DoF transform between overlapping chunks. Fix what must be equal and estimate only what is uncertain. Garages have the flat-floor problem that broke version 1 on KITTI.

**What would break on a real car.**

- **AVM and fisheye images.** VGGT estimates a pinhole-like calibration, and strongly distorted fisheye views are probably outside its training distribution. AVM distortion error was serious enough to motivate a weighted-GICP AVM SLAM paper (Sensors 2023). A front pinhole camera is the safer first test.
- **Metric scale and rate.** A parking planner needs meters and more than a few frames per second. Wheel odometry would have to enter the SL(4) graph as extra factors.
- **Blank walls.** The failure the authors report in an empty house is the normal state of a garage wall.
- **Moving objects.** Nothing handles cars or pedestrians moving inside a submap.

**What you could try in a week.** VGGT is public. Take a recorded garage sequence and hand-label 50 true and 50 false loop pairs, the false ones being look-alike pillars in different rows. Compute α_match for each. If it separates them better than the current place-recognition score, it is useful on its own, without the full SLAM code.

**Paper opportunity.** Robust feed-forward SLAM for garages: attention-based verification, a robust back end (M-estimators or graduated non-convexity) for what verification misses, and wheel-odometry factors for metric scale, evaluated in repetitive, planar, GNSS-denied parking structures that neither VGGT-SLAM paper tests. It sits between AVM SLAM and robust SLAM.

## Key terms

- **Feed-forward reconstruction**: a network that outputs camera poses, calibration and dense depth from images in one pass.
- **VGGT**: Visual Geometry Grounded Transformer, a geometric foundation model that handles many images at once, about 60 on a 24 GB GPU.
- **Submap**: the reconstruction of one short chunk of video. Here 4 to 32 keyframes.
- **Overlapping frames**: the two estimates of the one image that neighbouring submaps share.
- **Projective ambiguity**: with unknown calibration, a reconstruction is determined only up to a 15-DoF 4×4 homography.
- **SL(4)**: the 4×4 matrices with determinant 1. It contains SE(3) and Sim(3).
- **Intra / inter edge**: an edge between keyframes of one submap (rotation and translation) / between two copies of the shared image (calibration and scale).
- **Retrieval verification**: checking that a place-recognition match really overlaps before a loop closure is added.
