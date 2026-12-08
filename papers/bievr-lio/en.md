> **TL;DR** Most LiDAR-inertial odometry (LIO) maps describe the surface inside each voxel as one plane, which throws away the small bumps that are often the only clue in a "featureless" tunnel or field. BIEVR-LIO stores a height image with 5 cm pixels on each voxel's plane, registers scan points directly against these images, and spends its points where the images are bumpy. With one fixed parameter set it keeps 0.26 m error over a straight 700 m metro tunnel where every baseline diverges.

| At a glance | |
|---|---|
| **Task** | LiDAR-inertial odometry in places with very little geometric structure (straight tunnels, fields, runways) |
| **Input → output** | LiDAR scans + IMU → 6-DoF pose per scan, plus a voxel map with a 5 cm height image in every voxel |
| **Core idea** | Keep one plane per 0.5 m voxel but store the surface's deviation from it as an image; register against that image so its gradient constrains sliding along the plane; sample densely only where the image is bumpy |
| **Tested on** | Newer College, ENWIDE, GEODE, MARS-LVIG, GrandTour (four LiDAR types; handheld, UGV, UAV, quadruped), one parameter set, Intel i7-11800H CPU |
| **Headline result** | Shield1 (700 m straight metro tunnel): ATE 0.256 m, while all seven compared methods fail with 44–524% relative error |
| **Code** | Open source: github.com/ethz-asl/bievr-lio |

## Why this paper

Picture a car in a long, straight aisle of an underground garage, or a robot in a metro tunnel. The walls, floor and ceiling look the same every metre. Scan matching can tell how far the sensor is from the walls, but not how far it has moved *along* the corridor, so the estimate slides.

The usual answer is "detect the weak direction and stop updating along it" (see the "Informed, Constrained, Aligned" entry, which shares an author). That needs another sensor to fill the gap.

BIEVR-LIO takes the opposite bet: **real places are rarely degenerate in the strict sense; our maps just look at them too coarsely**. A tunnel wall has cutouts, a track bed has sleepers, a field has furrows. If the map keeps that detail, the "missing" direction comes back with no extra sensor. Garages are full of such detail.

![Figure 1. Inside the metro tunnel. The two coloured patches are bump images: each small square is one 5 cm pixel, coloured by height above the voxel plane. Top right: a wall cutout shows up as a blue hole. Bottom left: the track bed is a mosaic of heights. (From the paper.)](fig4.jpg)

Figure 1 is the whole paper in one picture. The grey point cloud is what every LIO system sees. The coloured patches are what BIEVR-LIO additionally remembers: the wall is not flat, and the places where it is not flat tell you where you are along the tunnel.

After this post you should be able to explain what a bump image is, why its gradient gives constraints that point-to-plane cannot, how the method decides which scan points to keep, and where it stops working.

## Before you read

- **LIO and scan-to-map registration.** A LiDAR-inertial odometry system estimates the sensor's motion from LiDAR scans and an IMU (accelerometer + gyroscope). The IMU gives a quick guess of the new pose. Registration then nudges that guess until the new scan lines up with the map built from earlier scans.
- **Point-to-plane residual.** The standard measure of "how well does it line up". For each scan point, find the local plane in the map and take the point's distance to it. Sliding a point *along* a plane does not change the distance, so one plane only tells you about motion along its normal.
- **Voxel map.** Space is cut into small cubes (voxels). Each voxel stores a summary of its points, typically a mean and a covariance, from which a plane and its normal follow. Finding a point's voxel is a constant-time hash lookup, which is much cheaper than a nearest-neighbour search in a kd-tree.
- **Degeneracy.** A direction of motion that no residual can see. In a perfectly straight tunnel every plane normal points across the tunnel, so the along-tunnel direction is unobserved.
- **Jacobian.** It says how a residual changes when the pose moves a little in each direction. The optimizer can only correct the pose in directions where some residual has a non-zero Jacobian. In a degenerate direction *all* Jacobians are zero. Adding information means adding residuals whose Jacobians are non-zero there.
- **Tight vs. loose coupling.** In a tightly coupled LIO, IMU terms and LiDAR terms sit in the same optimization and are weighted against each other by noise parameters. In a loosely coupled one, each sensor does its own job and they only exchange results. BIEVR-LIO is loose: the pose comes from the LiDAR alone.
- **Photometric alignment.** In visual odometry, "direct" methods move the camera pose until pixel brightness matches a reference image; the brightness gradient tells the optimizer which way to slide. BIEVR-LIO does the same thing with images whose "brightness" is height.

## The problem

Three habits of fast LIO systems each remove the fine detail that could have saved the tunnel.

| Habit | Why it is done | What it costs |
|---|---|---|
| One plane (or Gaussian) per voxel, as in FAST-LIO2 and iG-LIO | Cheap, stable residuals | Constrains only the normal direction. A 5 cm cutout becomes noise. |
| Downsampling the scan on a fixed grid | Real-time registration | The few points on an informative bump are thinned with everything else. |
| Tight coupling with the IMU | The IMU bridges short gaps | In long low-structure stretches the authors saw inertial residuals swamp subtle registration cues. It also needs per-sensor noise tuning. |

**The resolution dilemma.** Why not simply use smaller voxels? Because a plane fitted to the handful of noisy points in a small voxel wobbles, while a large voxel gives a stable plane that erases detail. The paper's words: "large support regions suppress geometric detail, while small regions lead to unstable plane estimates."

**Why the scan alone cannot pick the good points.** At range a LiDAR is too sparse to show a 5 cm bump in a single scan. The detail only appears in the *map*, after many scans have been merged. A sampler that looks only at the current scan cannot know which points matter.

The other existing routes each have a catch too.

| Route | Example | Catch |
|---|---|---|
| Detect degeneracy and freeze the weak direction | X-ICP, LODESTAR | Needs odometry from another sensor, or only bridges short degenerate sections |
| Use LiDAR intensity as extra texture | COIN-LIO, RI-LIO | Needs dense, regular LiDARs; does not work with sparse or irregular scan patterns such as Livox |
| Sample points by the Hessian of the registration problem | X-ICP, greedy feature selection | Correspondences and residuals must be built first, which is expensive, so the scan is coarsely downsampled *before* scoring, and the detail is already gone |
| Compress each voxel's surface into a smooth function | CURL-SLAM (spherical harmonics) | Fitting is expensive, so the map is not updated at LiDAR rate, and the fit smooths away sharp details |

## Key idea

Two changes, both about resolution.

1. **BIEVR map (Bump-Image-Enhanced Voxel Representation).** Keep one plane per 0.5 m voxel, but do not pretend it explains the surface. Use it as an *image plane*: at 5 cm pixels, store how far the real surface sticks out above or below the plane. Then register scan points directly against these height images.
2. **Map-informed sampling.** Score each voxel by how bumpy its image is. Keep dense points only in the bumpiest voxels and thin the scan everywhere else.

The split of work is the trick. The plane is estimated from *all* points in a 0.5 m cube, so it is stable. The detail is stored as *one number per pixel* (a height), which needs no fitting at all, only averaging. This sidesteps the resolution dilemma: stable where stability matters, fine where detail matters.

**An analogy.** Think of reading Braille. A smooth sheet tells your fingertip nothing about where on the page it is. The raised dots do. A plane per voxel is the smooth sheet; the bump image keeps the dots. Map-informed sampling puts your fingertips on the dots instead of spreading them over blank paper.

| | Plane-per-voxel LIO | BIEVR-LIO |
|---|---|---|
| A voxel stores | Mean, covariance, normal | The same, plus a height image and a bumpiness score |
| One residual constrains | Motion along the normal | Also sideways motion, where the image has a gradient |
| Scan points kept | Uniform grid | Dense in the 300 bumpiest voxels, sparse elsewhere |
| Points written into the map | Usually the downsampled scan | The full undistorted scan |
| Role of the IMU | Residuals inside the pose estimate | Undistortion and initial guess only |

## How it works

Every LiDAR scan goes through the same loop. We describe the map first (Steps 1 and 2), because every other step reads it. In the running system the map update happens at the *end* of each frame, with the pose that Step 5 has just produced.

```flow
1. Track a plane per voxel | Hash points into 0.5 m voxels; running sums give mean, covariance and the plane normal.
2. Paint the bump image | Project each point onto the plane and average its height into a 5 cm pixel; update the voxel's MID score.
3. Predict with the IMU | Integrate IMU readings to undistort the new scan and guess its pose.
4. Sample with the map | Downsample at 0.1 m, keep all points in the 300 voxels with the highest MID, thin the rest to 0.5 m.
5. Register against the images | Minimize point height minus pixel height over the sampled points (Levenberg–Marquardt, Huber loss).
6. Inertial optimization | With poses fixed, a 10 s window estimates velocity, gravity and IMU biases; then the full scan updates the map (back to 1).
```

![Figure 2. The whole system. Grey: preprocessing (IMU integration and sampling). Blue: mapping. Orange: state estimation. Dotted lines carry information before the state update, dashed lines during it, solid lines after it. (From the paper.)](fig5.jpg)

Figure 2 is the paper's overview; its right half is enlarged below because the labels are small.

![Figure 2, right half. Blue box: the three map updates (plane, pixel, MID). Orange box: the pose leaves "Registration" as the "Updated Pose" before the "Inertial Optimization" block touches anything. That arrow is the loose coupling. (From the paper.)](fig10.jpg)

The fixed settings, used for every dataset and sensor in the paper:

| Parameter | Value |
|---|---|
| Voxel side length l | 0.5 m |
| Bump-image pixel size r | 0.05 m |
| Downsampling, coarse / fine | 0.5 m / 0.1 m |
| Number of fine-resolution voxels | 300 |
| Huber loss δ | 0.1 m |
| IMU optimization window | 10 s |
| Computer | Intel i7-11800H CPU (no GPU is mentioned) |

### Step 1: Track a plane per voxel

**In:** the undistorted points of a scan, placed in the world frame with the pose just estimated. **Out:** for every touched voxel, a mean, a covariance, a normal and a local coordinate frame.

Points are grouped into voxels with 0.5 m sides by a spatial hash. Each voxel keeps three running totals and never stores the points themselves:

```
s ← s + Σ pᵢ            (sum of the points)
C ← C + Σ pᵢ pᵢᵀ        (sum of their outer products, a 3×3 matrix)
n ← n + (number of new points)
```

From these the mean and covariance follow at any time:

```
μ = s / n
Σ = (C − s μᵀ) / (n + 1)
```

In words: μ is the centre of all points ever seen in the voxel, and Σ describes how they spread around it. (The divisor n + 1 is as printed in the paper; the divisor only scales Σ and does not change its directions.) This is the incremental update scheme of iG-LIO. Adding a scan costs a few additions per point, and all voxels update in parallel.

The **plane normal** is the eigenvector of Σ with the smallest eigenvalue, that is, the direction in which the points are spread the least. A wall patch is wide in two directions and thin in the third; the thin direction is the normal.

The voxel then gets its own coordinate frame: origin at μ, z-axis along the normal. In this frame "height above the plane" is simply the z coordinate.

Why 0.5 m? It is large enough that hundreds of points define the plane, so the normal is stable. The price, lost detail, is paid back in Step 2.

### Step 2: Paint the bump image

**In:** the same points, and the voxel's plane. **Out:** a small image per voxel whose pixels hold the surface height above or below the plane, plus one bumpiness score.

![Figure 3. One voxel. (a) Points coloured by distance to the fitted plane (the grey sheet); the grid on the sheet is the image. (b) The points turned into pixels that store height above the plane: red is high, blue is low. (c) Registration, explained in Step 5. C is the image frame, W the world frame. (From the paper.)](fig1.jpg)

**Image size.** A voxel is initialized once it holds at least four points. Its eight corners are projected onto the plane, and the image is made just large enough to cover them (panel (a) of Figure 3):

```
W = (x_max − x_min) / r        H = (y_max − y_min) / r        r = 0.05 m
```

x_min … y_max are the extremes of the projected corners. For a plane parallel to a voxel face this gives 0.5 / 0.05 = 10 × 10 pixels. For a tilted plane the projected cube is wider, at most the cube's diagonal (0.87 m), so up to about 17 pixels per side (our arithmetic). The image frame C has the plane's orientation and its origin at the corner (x_min, y_min).

**Writing a point into the image.** Each point is transformed into the image frame and split into a pixel position and a height:

```
u = x / r        v = y / r        z = height above the plane
```

The pixel then takes a weighted running average of all heights it has seen:

```
I(u, v) ← ( W(u, v) · I(u, v) + w · z ) / ( W(u, v) + w )
W(u, v) ← W(u, v) + w
w = min(0.5, 1 / range)
```

I is the image, W is a second image of accumulated weights, and `range` is the point's distance from the LiDAR in metres. In words: near points count more. The reason given in the paper is that a small orientation error moves a far point more than a near one, so far points more often land in the wrong 5 cm pixel. The cap of 0.5 means every point closer than 2 m gets the same weight.

A numeric example. A pixel currently stores I = 2.0 cm with weight W = 0.3. A new point at 5 m range (w = 1/5 = 0.2) arrives with height 4.0 cm.

- New value: (0.3 × 2.0 + 0.2 × 4.0) / (0.3 + 0.2) = 1.4 / 0.5 = 2.8 cm. New weight: 0.5.
- The same point at 50 m (w = 0.02) would give (0.6 + 0.08) / 0.32 = 2.1 cm. The far point barely moves the pixel.

After the update a Gaussian filter with a 1-pixel radius smooths pixel noise.

**When the plane moves.** As more points arrive the plane estimate changes. If the normal has turned by more than 3°, the old image is re-projected: each old pixel is turned back into a 3D point (u·r, v·r, I(u, v)), moved into the new plane's frame, and its new z is written into the pixel it now falls on. Below 3° the image is left alone.

**The score: Mean Image Distance (MID).** The image itself says how non-planar the voxel is:

```
MID = average of |I(u, v)| over the observed pixels (those with W > 0)
```

Near zero for a flat wall, large for a voxel with a cutout, a rail or a corner. A small example (toy numbers): a voxel sits half on the wall and half over a 5 cm deep cutout. The fitted plane settles in between, so half the pixels read about +2.5 cm and half −2.5 cm, and MID ≈ 2.5 cm. A flat wall with ±0.5 cm of sensor noise scores about 0.5 cm. MID is updated together with the image, so Step 4 gets it for free.

**What a voxel stores.** The transform into its image frame, the image I, the weights W, the sums s and C, the count n, and its MID. Voxels live in a hash map keyed by a Morton code (a way to turn a 3D grid index into one integer), which gives constant-time lookup on average. A least-recently-used cache bounds memory: when the number of voxels exceeds a configured capacity (the value is not given), the voxels that have gone longest without an update are dropped.

**Why the full scan goes in.** Because all of this is a few additions per point and runs in parallel over voxels, BIEVR-LIO writes the *full* undistorted scan into the map, not a downsampled one. This is what fills 5 cm pixels fast enough to be useful.

### Step 3: Predict with the IMU

**In:** IMU readings between the previous scan and this one, and the previous state. **Out:** an undistorted scan and an initial pose guess.

The state the system tracks is

```
x = [ R, t, v, b_a, b_g, g ]
```

rotation R and position t of the IMU in the world, velocity v, accelerometer bias b_a, gyroscope bias b_g, and the gravity direction g.

A LiDAR scan is not a snapshot: the sensor moves while the scan is being collected, so each point was measured from a slightly different pose. The IMU readings are integrated (preintegration, with a piecewise-linear continuous-time model) into a rotation increment ΔR and a translation increment Δp between the two scan times. These do three jobs:

1. **Undistortion.** Every point is moved to where it would have been seen at the time of the latest point in the scan.
2. **Initial guess.** The previous pose plus the increments gives the predicted pose from which registration starts.
3. **Inertial residuals** for Step 6.

That is all the IMU does for the pose. Everything it knows enters as a starting point, not as a constraint.

### Step 4: Sample with the map

**In:** the undistorted scan, the predicted pose, the map with its MID scores. **Out:** a reduced set of points for registration.

Two passes:

1. Downsample the scan on a 0.1 m grid (fine). Place the points in the world with the predicted pose and look up the voxel each one falls in. Among those voxels, pick the **300 with the highest MID** and keep all their fine points.
2. Downsample the points of all other voxels again on a 0.5 m grid (coarse).

Registration uses the union of both sets.

![Figure 4. Sampling at the entrance of the Shield1 tunnel (photo on the left). Orange: dense points in high-MID voxels such as the entrance corners and the track bed. Green: sparse points on the plain ceiling and floor. Grey: the accumulated map. (From the paper.)](fig2.jpg)

In Figure 4, look at where the orange points are: on the portal edges, the rails and the track bed. The smooth tunnel lining gets only scattered green points.

Why not simply sample everything at 0.1 m? Two reasons from the paper. It costs time (registration time grows with the number of points). And it "introduces noise from uninformative regions": thousands of flat-wall residuals carry sensor noise but no along-tunnel information, and they dilute the few residuals that do. Why not let the scan decide? Because, as said above, the detail is visible in the map, not in one scan. Why MID and not a proper information measure? Because MID is already there; a Hessian-based score would need residuals, which is exactly the cost the sampler is supposed to save.

### Step 5: Register against the images

**In:** the sampled points, the predicted pose, the map. **Out:** the pose of this scan. This is the core of the method.

![Figure 3, panel (c), enlarged. Grey scan points hover over the bump image. Each one carries arrows in three directions: one along the plane normal (toward or away from the image) and two inside the plane. The in-plane arrows are what a plain point-to-plane residual lacks. (From the paper.)](fig9.jpg)

**The residual.** Each sampled point is placed in the world with the current pose guess and hashed to its voxel. Then

```
r = z − I(u, v)
```

z is the point's height above the voxel plane and I(u, v) is the stored height where the point lands, read by bilinear interpolation between the four surrounding pixels. In words: "how much higher is this point than the surface the map remembers at this spot?" A point for which all four surrounding pixels are unobserved is skipped.

The full form shows where the pose enters:

```
(x, y, z) = T_CG · T_GI · Exp(ξ) · p
```

p is the point in the IMU frame, T_GI is the current pose guess, T_CG moves a world point into the voxel's image frame, and ξ is the small 6-DoF correction (three translations, three rotations) the optimizer is looking for. Changing ξ moves the point, which changes both z and the pixel (u, v) it lands on.

**The Jacobian has two parts.** This is the equation to remember:

```
∂r/∂ξ = ∂z/∂ξ  −  ∂I(u, v)/∂ξ
          (I)         (II)
```

- **Part I, the normal part.** Moving the point toward or away from the plane changes its height. This is exactly what point-to-plane has.
- **Part II, the in-plane part.** Moving the point sideways makes it land on neighbouring pixels with a different stored height. The image gradient gives two extra directions, both parallel to the plane.

The appendix expands this with the chain rule. Written for the point's position in the image frame, the residual changes by

```
dr = 1 · dz  −  (g_u / r) · dx  −  (g_v / r) · dy
```

g_u and g_v are the image gradients (height change per pixel) and r is the pixel size, so g/r is the surface slope in metres per metre. A numeric example: at the edge of a cutout the image drops 5 cm from one pixel to the next, so g_u = −0.05 m and g_u / r = −1. Then dr = dz + dx: sliding the point 1 cm along the wall changes the residual by 1 cm, exactly as much as moving it 1 cm along the normal. On a flat wall g_u = g_v = 0 and dr = dz: nothing but point-to-plane.

Our reading of this formula: the vector (−g_u/r, −g_v/r, 1) is the normal of the *actual small surface* stored in the image. So BIEVR registration behaves like point-to-surface alignment where the surface is the 5 cm height field, without ever fitting a small plane to noisy points. The slope comes from differences of averaged pixel values.

**Solving.** All residuals go into one robust least-squares problem,

```
ξ* = argmin Σ ρ( rᵢ(ξ) )
```

where ρ is the Huber loss with δ = 0.1 m: residuals below 10 cm count quadratically, larger ones only linearly, so a point that lands on a wrong pixel or a moving object cannot dominate. Levenberg–Marquardt solves it iteratively. The result is the pose T_GI. No IMU term and no covariance appear anywhere in this problem.

The paper credits CURL-SLAM for the registration idea (point height against a height image). The difference is that CURL-SLAM reconstructs a smooth image from spherical-harmonic coefficients on an axis-aligned plane, while BIEVR stores the raw high-resolution image on the voxel's own plane and keeps sharp edges.

### Step 6: Inertial optimization, then map update

**In:** the poses of the last 10 s (now fixed) and the IMU preintegration between them. **Out:** velocities, gravity direction, IMU biases.

```
minimize over  v_(k−n) … v_k,  g,  b_a,  b_g :
    Σ ‖ r_IMU( vᵢ, vᵢ₊₁, g, b_a, b_g ;  Tᵢ, Tᵢ₊₁ fixed ) ‖²
```

In words: find the per-frame velocities, one gravity direction and one pair of biases that make the IMU measurements consistent with the poses that registration has already decided. The IMU residual is the standard preintegration residual (as in VINS-Mono). Gravity and biases change slowly, so one value each is used for the whole window.

Why this design? The biases still have to be estimated, or Step 3's prediction and undistortion would degrade. But because the poses are fixed anchors, nothing weighs LiDAR against IMU, so there is no noise ratio to tune per sensor, and inertial terms can never override a subtle registration cue. The cost is equally clear: the IMU cannot carry the pose through a stretch where registration has nothing to hold (see Limitations).

Finally the full undistorted scan is written into the map with the new pose (Steps 1 and 2), and the loop starts again.

**Run time.** Figure 6 of the paper breaks down the time per frame.

![Figure 6. Time per frame for four sequences, stacked by component. Blue: registration. Orange: map update. Purple: undistortion. Green: inertial update. Red: sampling. Cloister (128-beam LiDAR, tall buildings) is the most expensive; LEE-1 (32-beam LiDAR) the cheapest. (From the paper.)](fig7.jpg)

Read off the plot (our reading, about ±0.3 ms): on Shield1 registration takes about 5 ms, map update about 2.3 ms, undistortion about 2 ms, the inertial update about 2.2 ms and sampling about 1.2 ms, 12.8 ms in total. On Cloister the total is 22.6 ms, with registration and map update at about 6 ms each. The inertial update is nearly constant across sequences because it depends only on the 10 s window. Map update and undistortion run on *all* input points, so they grow with LiDAR resolution.

## Worked example

**Part 1. Why the image gradient helps.** Toy numbers for illustration, not from the paper. A voxel on a tunnel wall holds the edge of a cutout 5 cm deep. Along the tunnel direction, one row of its bump image reads (smoothing ignored):

| Pixel (5 cm each) | 4 | 5 | 6 | 7 |
|---|---|---|---|---|
| Stored height | 0 cm | 0 cm | −5 cm | −5 cm |

The robot has really moved 2.5 cm further along the tunnel than the IMU predicted. A scan point that hit the bottom of the cutout (height −5 cm), and that belongs over the centre of pixel 6, is therefore placed halfway between the centres of pixels 5 and 6. Bilinear interpolation reads I = −2.5 cm there.

| | Voxel plane (point-to-plane) | Pixel as a tiny plane (no gradient) | BIEVR residual |
|---|---|---|---|
| Residual | −5 cm from the plane | −5 − (−2.5) = −2.5 cm | −5 − (−2.5) = −2.5 cm |
| What the Jacobian offers | Only "move along the normal" | Only "move along the normal" | Also "slide along the wall": the image drops 5 cm over 5 cm, so slope −1 |
| What the optimizer does | Would have to push the pose into the wall; the flat-wall points around it veto that. The residual acts as noise. | The same, with a smaller residual | Slides the pose 2.5 cm along the tunnel. The point now sits over pixel 6, I = −5 cm, residual 0. |

The middle column is the ablation row "bump image without gradient" in the Results: the fine map alone is not enough, the optimizer must be told that sliding helps. One point is not enough either, but a tunnel with cutouts and sleepers provides many such points per scan, if the sampler keeps them.

**Part 2. One frame in the real tunnel.** Sequence Shield1 of the GEODE dataset: a handheld Livox Avia carried 700 m through a straight metro tunnel. The numbers are the paper's averages for this sequence.

| Stage | What happens | Number |
|---|---|---|
| IMU prediction | Scan undistorted, pose predicted | about 2 ms for undistortion (read off Figure 6) |
| Sampling | The 300 highest-MID voxels (track bed, wall cutouts, entrance corners) keep all their 0.1 m points; the rest is thinned to 0.5 m | 5,039 points remain, against 13,907 with uniform 0.1 m sampling |
| Registration | Wall and ceiling fix the cross-tunnel position; bump-image gradients fix the along-tunnel position | about 5 ms (read off Figure 6) |
| Inertial window | Velocities, gravity and biases refreshed with poses fixed | about 2 ms (read off Figure 6) |
| Map update | The full scan updates planes, pixels and MID | whole frame: 12.8 ms |

After 700 m the trajectory error is 0.256 m (relative error 2.1%). The seven baselines in the paper's table all fail here, with relative errors between 44% and 524%.

![Figure 5. Maps built by BIEVR-LIO. Top: inside Shield1; the sleepers and the round wall cutouts are sharp. Middle: the whole 700 m tunnel with the trajectory in green; it stays straight, with no visible drift. Bottom: a loop on an airfield (RunwayS); the painted ground numbers in the zoomed box stay crisp. (From the paper.)](fig3.jpg)

In the top panel of Figure 5, the small marks scattered over the tunnel lining are the cutouts. They are small, but there are hundreds of them, and each one is a place where the image gradient is not zero.

## Results

**Setup.** Five public datasets, eight LiDAR(-inertial) odometry baselines (KISS-ICP, GenZ-ICP, Traj-LO, FAST-LIO2, DLIO, iG-LIO, RESPLE, RKO-LIO), plus intensity-aided COIN-LIO on the dense-LiDAR datasets and CURL-SLAM numbers copied from its paper. BIEVR-LIO uses the same parameters everywhere; baselines use sensor-specific configurations when available, otherwise their defaults.

**Metrics.** **ATE** (absolute trajectory error, RMSE in metres) measures global accuracy after aligning the trajectory to ground truth. **RE** (relative error, %) measures drift over 10 m segments: 2% means about 20 cm of error per 10 m travelled. A run with RE above 20% counts as a failure (×) and gets no ATE, because such a trajectory cannot be aligned meaningfully.

| Dataset | Sensor and platform | Why it is there |
|---|---|---|
| Newer College | Ouster OS0-128, handheld | Rich geometry, aggressive motion |
| ENWIDE | Ouster OS0-128, handheld | Weak geometry outdoors; S = smooth, D = dynamic motion |
| GEODE | Livox Avia, handheld and UGV | Weak geometry: metro tunnel (Shield), mine (Tunneling), grass field (Offroad) |
| MARS-LVIG | Livox Avia pointing down, UAV | Flights at about 80 m altitude, up to 6 m/s and 4.9 km |
| GrandTour | Hesai XT32, quadruped | A 32-beam LiDAR and shaky legged motion |

**GEODE, ATE in m**

| Method | Offroad 4 / 5 | Tunneling 1 / 2 | Shield 1 / 4 / 5 |
|---|---|---|---|
| GenZ-ICP | × / × | 3.61 / 2.775 | × / × / × |
| Traj-LO | 0.241 / × | 0.339 / 2.793 | × / × / × |
| FAST-LIO2 | 0.138 / 0.142 | 0.339 / 0.576 | × / × / × |
| DLIO | 2.188 / 13.507 | 2.542 / × | × / × / × |
| iG-LIO | 1.648 / 0.156 | 0.345 / × | × / × / × |
| RESPLE | × / × | 0.45 / 0.28 | × / × / × |
| RKO-LIO | 2.142 / 0.204 | 0.342 / 0.23 | × / × / × |
| **BIEVR-LIO** | **0.085 / 0.116** | 0.34 / **0.096** | **0.256 / 0.275 / 0.146** |

KISS-ICP degenerates on every GEODE sequence and is left out of the paper's table. How badly the others fail in the metro tunnel shows in the relative error:

| Method | RE % on Shield 1 / 4 / 5 |
|---|---|
| GenZ-ICP | 44.2 / 37.5 / 47.9 |
| Traj-LO | 524.4 / 406.8 / 173.2 |
| FAST-LIO2 | 93.0 / 78.8 / 88.3 |
| DLIO | 68.5 / 95.2 / 63.9 |
| iG-LIO | 66.3 / 66.1 / 396.4 |
| RESPLE | 393.1 / 176.0 / 147.2 |
| RKO-LIO | 64.8 / 54.1 / 63.7 |
| **BIEVR-LIO** | **2.1 / 2.4 / 1.3** |

Shield1 is the 700 m run, Shield4 has fast rotation, and in Shield5 the sensor faces the wall. Tunneling2 contains a short stretch where the LiDAR looks straight at the mine wall; the paper says BIEVR-LIO uses "high-resolution irregularities of the stone surface" there.

**ENWIDE, ATE in m**

| Method | Intersection S / D | Runway S / D |
|---|---|---|
| FAST-LIO2 | 12.473 / 23.8 | × / × |
| DLIO | 0.177 / 3.394 | × / × |
| COIN-LIO (uses intensity) | 0.466 / 1.912 | 1.033 / **2.437** |
| **BIEVR-LIO** | 0.231 / **0.404** | **0.44** / 4.35 |

| Method | Field S / D | Katzensee S / D |
|---|---|---|
| FAST-LIO2 | 0.163 / 9.209 | 1.122 / 1.02 |
| DLIO | 0.17 / 0.617 | 0.188 / 0.328 |
| COIN-LIO (uses intensity) | 0.232 / 0.581 | 0.412 / 0.592 |
| **BIEVR-LIO** | **0.159 / 0.174** | 0.194 / **0.243** |

KISS-ICP, GenZ-ICP, Traj-LO, RESPLE and RKO-LIO diverge on every ENWIDE sequence. iG-LIO gives a result only on KatzenseeD (2.13 m). BIEVR-LIO's relative error is 0.3–0.8% on six sequences, 2.2% on RunwayS and 10.8% on RunwayD.

**Newer College (rich geometry), ATE in m**

| Method | QuadHard / Cloister | Stairs / Park |
|---|---|---|
| KISS-ICP | 0.324 / 0.297 | × / 2.871 |
| GenZ-ICP | × / 0.137 | 0.948 / 0.718 |
| Traj-LO | 0.133 / 0.151 | 2.043 / 0.503 |
| CURL-SLAM (from its paper) | – / 0.212 | 0.169 / 0.271 |
| FAST-LIO2 | 0.049 / 0.078 | × / 0.31 |
| DLIO | 0.14 / 0.162 | 0.122 / 0.335 |
| iG-LIO | 0.079 / × | × / **0.201** |
| RESPLE | 0.06 / 0.104 | 0.194 / 0.994 |
| RKO-LIO | 1.111 / 1.03 | 4.477 / 0.889 |
| COIN-LIO | **0.046** / 0.078 | 0.102 / 0.287 |
| **BIEVR-LIO** | 0.051 / **0.053** | **0.056** / 0.798 |

**MARS-LVIG (UAV), ATE in m / RE in %**

| Method | AMtown02 | HKislandGNSS02 | FeaturelessGNSS02 |
|---|---|---|---|
| FAST-LIO2 | 3.471 / 1.3 | 0.884 / 1.4 | × / 32.1 |
| iG-LIO | 2.155 / 1.7 | 0.2 / 0.4 | × / 25.6 |
| BIEVR-LIO | 4.0 / 1.2 | 0.809 / 0.4 | 4.93 / 12.9 |

The other methods failed during take-off, where the LiDAR sees too few points, and are not listed.

**GrandTour (quadruped, 32-beam LiDAR), ATE in m**

| Method | ARC-4 / LEE-1 | LEICA-2 / TRIM-1 |
|---|---|---|
| FAST-LIO2 | 0.872 / 2.949 | 0.027 / 0.019 |
| DLIO | 0.052 / 0.059 | 0.058 / 0.053 |
| iG-LIO | × / × | 0.051 / 0.023 |
| RESPLE | 0.067 / 0.107 | 0.049 / 0.038 |
| RKO-LIO | 0.582 / 0.048 | 0.032 / 0.031 |
| **BIEVR-LIO** | 0.051 / 0.024 | 0.015 / 0.028 |

**Ablation, ATE in m.** "Dense" means uniform 0.1 m sampling (HR in the paper).

| Configuration | Shield1 | FieldS | Cloister |
|---|---|---|---|
| Plane per voxel, dense sampling | × | 0.192 | 0.051 |
| Bump image as tiny planes (no image gradient), dense | × | 0.17 | 0.058 |
| Bump image with gradient, dense | 0.401 | 0.163 | 0.059 |
| Same, 300 random dense voxels (RD) | 0.604 | 0.218 | 0.113 |
| Same, map-informed (ID, the full method) | **0.256** | **0.159** | 0.053 |

| Sampling | Shield1: ms / points | FieldS: ms / points | Cloister: ms / points |
|---|---|---|---|
| Dense (HR) | 15.7 / 13,907 | 17.2 / 20,423 | 29.8 / 33,320 |
| Map-informed (ID) | 12.8 / 5,039 | 12.3 / 5,187 | 22.6 / 7,574 |

![Figure 8 (appendix). Registration time (blue) and sampling time (red) per frame, map-informed (ID) vs. dense (HR). The two-pass sampler costs slightly more than plain downsampling (taller red block), but registration shrinks by much more. The gain is largest on Cloister and smallest on LEE-1. (From the paper.)](fig8.jpg)

**Parameter study (appendix), ATE in m, map-informed / dense sampling**

| Pixel r, voxel l | Shield1 | FieldS | Cloister |
|---|---|---|---|
| 0.05 m, 0.5 m (default) | 0.256 / 0.401 | 0.159 / 0.163 | 0.053 / 0.059 |
| 0.05 m, 1.0 m | 0.232 / 0.354 | 0.168 / 0.163 | 0.055 / 0.048 |
| 0.10 m, 0.5 m | × / 0.893 | 0.161 / 0.166 | 0.057 / 0.057 |
| 0.10 m, 1.0 m | 0.409 / 0.815 | 0.164 / 0.168 | 0.064 / 0.047 |
| 0.15 m, 0.5 m | × / × | 0.172 / 0.167 | 0.066 / 0.053 |
| 0.15 m, 1.0 m | × / × | 0.165 / 0.174 | 0.092 / 0.048 |

How to read these numbers:

- **The tunnel is the headline.** On the three Shield sequences every baseline fails and BIEVR-LIO stays at 0.15–0.28 m with 1.3–2.4% relative error. This is a real tunnel with real cutouts, not a strictly degenerate one.
- **The image gradient is what saves it.** A fine image used as tiny planes still fails on Shield1. Only the in-plane Jacobian (Part II in Step 5) gets the run through. In rich geometry (Cloister) all three map variants are within 1 cm of each other.
- **Pixel size matters exactly where it should.** With 15 cm pixels Shield1 diverges under both sampling schemes; with 10 cm it survives only with dense sampling or 1 m voxels, and with three times the error. FieldS and Cloister hardly care. The fine detail is the signal in the tunnel, and only there.
- **Sampling matters too.** Random dense voxels are the worst option on all three sequences, worse than dense sampling everywhere: spending the dense budget on the wrong places is worse than not having a budget. Among the bump-image variants, map-informed sampling is the most accurate on all three and the cheapest.
- **Cost.** Map-informed sampling saves 2.9 ms per frame on Shield1 and 7.2 ms on Cloister. The text says registration points drop "by approximately a factor of four"; the table gives 2.8× on Shield1, 3.9× on FieldS and 4.4× on Cloister. Figure 8 shows the gain is marginal on the 32-beam LEE-1, because sparse scans rarely have several points per voxel to begin with.
- **Against intensity.** BIEVR-LIO has a lower ATE than COIN-LIO on seven of eight ENWIDE sequences, without using intensity. The exception is RunwayD, where the gyroscope saturates for several frames and causes a rotational jump.
- **Rich geometry (Newer College).** Close to the best on QuadHard (0.051 m; COIN-LIO 0.046 m, FAST-LIO2 0.049 m) and the best on Cloister and the narrow Stairs (where FAST-LIO2 and iG-LIO fail). But on Park it is clearly behind (0.798 m against 0.201 m for iG-LIO), and the paper does not comment on it. Its relative error on Park is 0.6%, in line with the others (0.5–1.1%), so the local motion is fine and the gap is accumulated global drift (our reading).
- **UAV.** On the two ordinary MARS-LVIG flights BIEVR-LIO is comparable but not better (4.0 m vs 2.155 m for iG-LIO on AMtown02). On FeaturelessGNSS02, a low flight over flat terrain, it is the only one that does not diverge, but 4.93 m ATE with 12.9% RE is survival, not accuracy.
- **Two table entries break the paper's own rule.** FAST-LIO2 on IntersectionS and IntersectionD has RE of 29.3% and 28.1%, above the 20% failure line, yet an ATE is printed. RKO-LIO on KatzenseeS is marked × with an RE of 19.1%, below the line. Neither changes the conclusions.

**Bonus: the map doubles as an elevation map.** A quadruped with a Livox Mid-360 mounted at its front ran BIEVR-LIO on its onboard computer and exported a 4 × 4 m height map around the robot in about 1 ms. Its locomotion policy, which normally uses an elevation map from depth cameras, used this one to step over stacked pallets and (in the video) climb stairs.

![Figure 7. The quadruped crossing a stack of pallets. The coloured grid is the elevation map exported from the BIEVR map; the pallet edges are visible in it. (From the paper.)](fig6.jpg)

## Limitations

What the authors admit:

- **Pixels must be filled.** There is no infilling, and empty pixels cannot be used. Very low-resolution LiDARs or high sensor speeds leave holes.
- **The initial pose must be reasonably good**, or the point lands on the wrong pixel and its residual is meaningless. The authors suggest multi-scale image pyramids for both issues, but do not implement them.
- **Geometry only.** In a strictly degenerate place, such as the Tunnel sequence of ENWIDE, there are no bumps to use. Intensity-based COIN-LIO still works there. Adding intensity is the stated future work.
- **No degeneracy detection.** The method reduces degeneracy but does not notice when it happens. The authors suggest combining it with a mitigation strategy such as LA-LIO.
- **No dynamic objects.** Moving things are written into the map like everything else, which the authors note mainly as a limit for the elevation-mapping use.

What we notice:

- **Nothing holds the pose when the bumps run out.** Since the pose comes from registration alone, the IMU cannot slow the slide in a truly flat stretch, and the system has no signal that this is happening. RunwayD (10.8% RE after a gyroscope saturation) and FeaturelessGNSS02 (12.9% RE) show what "barely holding" looks like.
- **MID is a proxy.** It measures mean absolute height, not gradient. A voxel holding two parallel surfaces, or a plane fitted slightly wrong, could score high without constraining anything sideways. The paper compares MID only against random selection, not against a gradient-based score.
- **The number 300 is not studied.** The appendix varies pixel and voxel size, but not the count of dense voxels or the two sampling resolutions.
- **The appendix text is kinder than its table.** It says a 10 cm pixel "remains stable but with larger drift" on Shield1; with the default 0.5 m voxel and the proposed sampling, the table shows a failure. In the same table 1 m voxels are slightly better than the default on Shield1 (0.232 vs 0.256 m), so the default is a reasonable choice, not an optimum.
- **Park is unexplained.** The worst result in rich geometry gets no discussion.
- **No memory figures.** A 10 × 10 (or larger) image plus a weight image per voxel is far more than a mean and a covariance. The LRU cache bounds it, but neither the capacity nor the memory use is reported.

## Questions you might have

**Q. Why not just make the voxels 5 cm and keep point-to-plane?**
A 5 cm voxel holds only a handful of noisy points, so its plane and normal are unstable, and the hash map would hold far more voxels than at 0.5 m. BIEVR separates the two jobs: the plane comes from all points in a 0.5 m cube and is stable, and the detail is a single averaged height per pixel, which needs no fitting. The ablation row "bump image as tiny planes" also shows that fine resolution alone does not help in the tunnel; the in-plane gradient is the essential part.

**Q. How is this different from registering against a distance field or a mesh?**
The idea is related: all of them register against the actual surface instead of a coarse primitive. The difference is cost and sharpness. A bump-image lookup is one hash plus one bilinear interpolation, the update is a weighted average per point, and no neighbourhood query or function fitting is involved, so the full scan can be integrated at LiDAR rate. CURL-SLAM, the closest relative, fits smooth spherical harmonics and cannot update at LiDAR rate; the paper compares with its published numbers on Newer College (0.053 vs 0.212 m on Cloister).

**Q. Tight coupling is supposed to be more robust. Why throw the IMU out of the pose?**
In short degenerate stretches the IMU does help a tightly coupled system. The authors observed that in *long* low-structure stretches the inertial residuals dominate the optimization and drown the subtle registration cues the method lives on. Tight coupling also needs noise parameters per sensor, which conflicts with the "one parameter set for everything" goal. The price is that BIEVR-LIO has no fallback when geometry truly disappears. The paper does not include a tightly coupled variant of itself, so the size of this trade-off is not measured.

**Q. Where does the robustness really come from: the map, the Jacobian or the sampling?**
From the ablation on Shield1: the plane map fails, the bump map without the image gradient fails, the bump map with gradient works (0.401 m), and map-informed sampling improves it further (0.256 m). So the gradient term is necessary, and the sampling is a refinement that also saves time. The fine map is necessary too: at 15 cm pixels the same pipeline diverges.

**Q. Does storing all this detail make it slow?**
No. A frame takes 12–23 ms on a laptop-class CPU in the four sequences measured, including writing the full scan into the map. Lookups are constant time, updates are parallel over voxels, and the sampler cuts registration points by a factor of about 3 to 4. The paper does not compare its run time with the baselines', and reports no memory use.

**Q. What happens if the wall really is flat?**
Then every image gradient is zero, Part II of the Jacobian vanishes, and the method is an ordinary point-to-plane LIO without IMU support in the pose. It will drift along the flat direction and will not report it. The authors name the ENWIDE Tunnel sequence as such a case, where intensity-based COIN-LIO still works.

**Q. What would I need to run it?**
A LiDAR with an IMU and their extrinsic calibration, and a CPU. The code is public and the paper uses the same six parameters for Ouster OS0-128, Livox Avia, Livox Mid-360 and Hesai XT32. The LiDAR must be dense enough, and the motion slow enough, to fill 5 cm pixels.

## Practical lens

**Where it fits a parking stack.** A garage is bumpy at 5 cm: floor drains, expansion joints, wheel stoppers, speed bumps, curbs, ramp edges, pillar bases, and ceilings full of pipes and ducts. BIEVR's bet is that such details carry the along-aisle direction that wall and floor planes leave weak. Parking speeds suit the method, since a slow car lets the LiDAR fill the pixels densely. Two parts are useful separately: the MID score is a free diagnostic of which garage structures actually hold the registration, and map-informed sampling ("decide where to spend points from the map, not from the current scan") fits any voxel-based registration. There is also a link to AVM SLAM with weighted GICP against AVM distortion (Sensors 2023): BIEVR aligns a virtual top-down image whose pixels are heights, while AVM SLAM aligns real top-down images of the floor, where the signal is paint.

**What would break on a real car.**

- **Parked cars.** They are excellent bumps within one session and gone in the next. BIEVR has no dynamic or semi-static handling, so a reused map would carry ghost cars, and many of the 300 "best" voxels would sit on them.
- **No place for wheel odometry.** The loose coupling deliberately keeps everything but registration out of the pose. On a car, wheel odometry is the best fallback when geometry runs out, and there is no slot for it.
- **Smooth floors.** A polished garage floor with painted lines is flat in height. Its voxels add nothing in-plane, which is exactly where paint could help.
- **Initial guess at low speed is fine, at ramps less so.** The method needs the IMU prediction to land points within a pixel or two. Pitch changes on ramp entries are where to check this first.

**What you could try in a week.** The code is open. Record a garage log with LiDAR and IMU that includes one long straight aisle and one ramp. Run BIEVR-LIO and FAST-LIO2 with default settings, compare end-point drift on a closed loop, and colour the map by MID to see which structures the registration relies on. Repeat after the parked cars have changed and count how many top-MID voxels were cars.

**Paper opportunity.** "Height-and-paint voxel images for garage SLAM." Keep the BIEVR map but give each floor pixel a second channel with AVM intensity. Paint supplies the in-plane gradient where the floor is flat; height takes over where paint is worn or the AVM image is distorted, the failure weighted-GICP AVM SLAM targets. Add wheel odometry for stretches where both channels are flat, and a degeneracy check on the image-gradient part of the Hessian so the system knows when to lean on it.

## Key terms

- **Bump image**: a small image on a voxel's plane whose pixels store the surface height above or below that plane.
- **BIEVR map**: a hashed voxel map (0.5 m voxels) in which every voxel holds a plane, a bump image (5 cm pixels), pixel weights and a MID score.
- **Mean Image Distance (MID)**: the average absolute height over a voxel's observed pixels; how non-planar the voxel is.
- **Map-informed sampling**: choosing which scan points to keep from how informative the map is at their location, not from the scan alone.
- **Image-gradient Jacobian (Part II)**: the part of the residual's derivative that comes from the point landing on neighbouring pixels; it constrains motion parallel to the voxel plane.
- **Loosely coupled LIO**: the pose comes from LiDAR registration alone; the IMU only undistorts, predicts, and feeds a separate bias estimate.
- **Degeneracy**: a motion direction the registration cannot observe.
- **ATE / RE**: absolute trajectory error (global accuracy, m) / relative error over 10 m segments (local drift, %).
