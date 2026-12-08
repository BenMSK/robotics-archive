> **TL;DR** SAL is a test bench for visual SLAM. It takes a clean dataset and adds fog, rain, night, lens soiling, a cracked lens, motion blur, video compression or frame drops, with severity set in real-world units (fog visibility in meters, rain in mm/h). It then runs any of seven SLAM systems on the result and uses bisection to find the severity at which a system fails. Example: ORB-SLAM3 on KITTI in night-time fog goes from 0.30 m to 28 m trajectory error when visibility drops from 24 m to 21 m, and the search found that edge in 8 runs where a plain sweep would have needed 37.

| At a glance | |
|---|---|
| **Task** | Find under which adverse conditions, and at what severity, a visual SLAM system stops working |
| **Input → output** | A clean dataset sequence + a YAML experiment file → degraded copies of the sequence, trajectory error per SLAM system, and the severity interval where pass turns into fail |
| **Core idea** | Every condition is a plug-in module whose severity is a physical quantity; bisection over that quantity locates the failure boundary |
| **Tested on** | KITTI 07 (200 frames), TUM fr1/xyz, EuRoC V1_01 (500 frames); 7 SLAM systems; averages of 3 runs |
| **Headline result** | ORB-SLAM3, KITTI, night + fog: 0.304 m error at 24 m visibility, 28.255 m at 21 m, located in 8 trials instead of 37 |
| **Code** | Open source: github.com/sfu-rsl/SLAMAdversarialLab |

## Why this paper

Most SLAM papers ask how accurate a system is on a clean benchmark. A product team asks a different question: under which conditions does it stop working? For automated parking the answer becomes a line in a spec sheet. A garage has low light, headlight glare, dirt on low-mounted cameras, and video that may be compressed or dropped on its way to the computer.

Recording a new dataset for every combination and every severity is not possible. SAL makes the conditions from clean data, one dial at a time, and reports where each system breaks.

The paper is not a new SLAM method. It is tooling, worth reading for the way it sets up robustness testing and for some sobering numbers on how abruptly today's systems fail. After this post you should be able to write an experiment file for it, explain what each perturbation does to a pixel, and say what the boundary search can and cannot tell you.

## Before you read

- **What visual SLAM needs from an image.** A visual SLAM system finds the same points or pixels in consecutive frames and computes camera motion from how they move. That only works if a point looks about the same in both frames and enough points are visible. Fog removes contrast, rain and dirt hide parts of the image, blur smears corners, and dropped frames make the motion between frames too large.
- **ATE RMSE.** Absolute trajectory error: align the estimated trajectory with the ground truth and take the root-mean-square distance between them. One number per run, in meters. If the system loses tracking and returns no usable trajectory, the paper marks the run as a failure (×).
- **Depth map.** An image in which each pixel stores the distance to the scene. Fog, rain and motion blur all depend on distance, so a realistic effect needs depth for every frame.
- **Bisection.** To find where a pass turns into a fail, test the middle and keep the half that still contains the switch. Each test halves the interval, so the number of tests grows with the logarithm of the range.
- **Corruption levels versus physical units.** Many robustness benchmarks label severity as "level 3 of 5". Nobody can check that against a weather report. "Visibility 50 m" or "50 mm/h of rain" can be checked.
- **Feature tracks.** A classical front end detects corners (ORB) or learned keypoints (SuperPoint) and matches them from frame to frame. A track is one point followed over several frames. Short tracks mean the system keeps losing its points.

## The problem

There are two common ways to test robustness, plus a few existing frameworks. Each leaves a gap.

| Approach | How it works | Where it fails |
|---|---|---|
| Record adverse-condition datasets (Oxford RobotCar, 4Seasons, SubT-MRS) | Record in real rain, night, snow or underground | You get the conditions of that day at one severity, often mixed with other effects. No sweep, no isolating one cause |
| One-off perturbation code | A script for one dataset and one SLAM system | Tied to that dataset's file layout and that system's output format. Reuse means rewriting |
| Execution frameworks (SLAMBench, VSLAM-LAB) | Standard way to run and score SLAM | Not built for controlled adverse conditions |
| SLAMFuse | Perturbs datasets and diagnoses failures | Basic image manipulations (brightness, contrast, blur), and new effects need changes to the core |
| Robust-Ego3D | Renders perturbed benchmarks from 3D scenes | Indoor RGB-D on rendered Replica scenes |

And none of these says where a system breaks. "Fine in light fog, lost in heavy fog" leaves everything in between unknown.

The authors turn this into three requirements:

1. **Operational interpretability.** Severity in real-world units, not "corruption severity 3/5" or "noise scale 50%".
2. **Modular extensibility.** Datasets, perturbations and SLAM systems plug in independently, so adding one does not touch the others.
3. **Failure-boundary localization.** The user states a failure rule (for example ATE above 1.5 m) and the tool finds the severity at which it is first violated.

## Key idea

Treat every adverse condition as a **perturbation module**: a function that turns a clean sequence into a degraded copy, controlled by a parameter in physical units. Put datasets, perturbations and SLAM systems behind three standard interfaces so that any combination runs without glue code. Then search over the severity parameter by bisection.

![Figure 2, left three columns. One KITTI scene under six settings. Top: the original frame, heavy fog, severe rain. Bottom: severe motion blur, a heavily cracked lens, heavy soiling combined with rain. Fog and rain thin out with distance because they use depth. (From the paper.)](fig1.jpg)

Figure 2 shows what the modules produce. In the fog panel the near road is still visible and everything far away is white, because the effect is computed from depth. In the motion-blur panel the center of the image stays fairly sharp and the edges smear outward.

**An analogy.** Car makers do not wait for a cold winter to learn whether an engine starts at −20 °C. They put the car in a climate chamber and turn the dial until the engine no longer starts. SAL is a climate chamber for visual SLAM, and the bisection search is the technician who finds the last temperature that still works in as few tries as possible.

| | Usual practice | SAL |
|---|---|---|
| Severity | "Level 3 of 5", or whatever was recorded | Meters of visibility, mm/h, km/h, Mbps, % of frames |
| Combinations | Whatever co-occurred | Any modules chained in order |
| New dataset or SLAM | Rewrite the script | Write one adapter or one wrapper |
| Outcome | Error at a few fixed levels | The interval in which the system switches from pass to fail |

## How it works

```flow
1. Describe the experiment | A YAML file names the dataset, the sequence and the perturbations with their parameters.
2. Load the data | A dataset adapter tells SAL where the images are, how frames are ordered and where depth is.
3. Get depth | Use the dataset's depth, else stereo depth, else monocular depth. Cache it per sequence.
4. Generate perturbed copies | Each module transforms every frame. Composite modules apply several effects in order.
5. Run and score SLAM | A wrapper runs each system on clean and perturbed data. evo computes ATE and RPE.
6. Diagnose feature tracking | PySLAM tracks ORB or SuperPoint features on the same data and reports track length.
7. Search the boundary | Bisection over one parameter until the pass/fail interval is narrower than a tolerance.
```

![Figure 1. The four pipelines. The experiment config and the dataset adapter feed the perturbation pipeline (blue). Its output goes to the SLAM and trajectory pipeline (green) and to the odometry and feature-tracking pipeline (orange). The robustness boundary pipeline (purple) calls the first two repeatedly. (From the paper.)](fig2.jpg)

Figure 1 is the map for this section. The user runs the four colored pipelines separately. Steps 1–4 below are the blue box, Step 5 the green one, Step 6 the orange one and Step 7 the purple one.

### Step 1: Describe the experiment

An experiment is one YAML file. This is the paper's example (Listing 2), slightly shortened:

```
experiment:
  name: kitti_fog_rain_soiling
dataset:
  type: kitti
  sequence: "07"
  max_frames: 200
  load_stereo: true          # perturb left and right images
perturbations:
  - name: fog_example        # outputs one foggy sequence
    type: fog
    parameters:
      visibility_m: 100.0
  - name: soiling_rain       # outputs one sequence with both effects
    type: composite
    parameters:
      modules:
        - type: lens_soiling
          parameters: { num_particles: 80 }
        - type: rain
          parameters: { intensity: 100 }
```

Each entry under `perturbations` produces one degraded copy of the sequence. A `composite` entry lists several modules that are applied to each frame in the given order. Nothing in the file mentions a SLAM system: the perturbed data is generated once, and any number of systems and feature extractors are later run on identical inputs.

### Step 2: Load the data through an adapter

A **dataset adapter** answers three questions for the rest of the framework: where the images of a sequence are, how frames are ordered in time, and where depth maps are if the dataset has them.

- The KITTI adapter points to the `image_2/` and `image_3/` folders for the stereo pair and orders frames by the index in the file name.
- The TUM adapter points to `rgb/`, orders frames by timestamp, and exposes the dataset's own RGB-D depth maps.

Frame order matters because several effects must stay consistent over time (the same dirt spots in every frame, the correct frames removed by frame drop). Because the adapter hides these details, a perturbation module never needs to know which dataset it is working on. Supporting a new dataset means writing one adapter.

### Step 3: Get depth

Fog, rain and motion blur need a distance for every pixel. SAL takes it from the best source available, in this order:

| Situation | Depth source |
|---|---|
| The dataset ships depth (RGB-D, as in TUM) | Use it as is |
| No depth, but a calibrated stereo pair | FoundationStereo computes disparity, which the calibration converts to metric depth |
| A single camera only | Depth Anything V2 estimates depth from one image |

Depth is computed once per sequence, cached, and reused by every module. Without the cache, each fog level and each rain level would run the depth network again over the whole sequence.

### Step 4: Generate perturbed copies

Every **perturbation module** implements three methods. `setup()` receives the dataset path and the total frame count and prepares resources, for example depth maps for the whole sequence. `apply()` receives one frame's image, depth map, frame index and camera stream (left or right) and returns the perturbed image. `cleanup()` frees what the module allocated.

The authors use existing techniques for all eight built-in modules; they say the purpose is to show the interface, not to invent new effects. The modules fall into three groups.

**Weather and light**

*Fog* uses the Koschmieder scattering model. Two formulas define it:

```
β = 3.912 / V
I_fog(x) = J(x) · t(x) + A · (1 − t(x)),     t(x) = exp(−β · d(x))
```

V is the meteorological visibility in meters, the one parameter the user sets. β is the extinction coefficient (per meter): how fast light is lost per meter of fog. For a pixel x, J(x) is its clean color, d(x) its depth in meters, A the "atmospheric light" (the color of the fog itself), and t(x) the **transmission**, the share of the original light that still reaches the camera. The second formula is a blend: a pixel keeps a fraction t of its own color and takes the rest from the fog color.

A two-line example with V = 50 m, so β = 3.912 / 50 = 0.078 per meter:

- An object at d = 10 m: t = exp(−0.78) = 0.46. It keeps 46% of its own color.
- An object at d = 50 m: t = exp(−3.91) = 0.02. Only 2% is left, so it has blended into the fog.

The constant 3.912 is ln(50), which makes t exactly 2% at d = V. That is what a "visibility of V meters" means here (the paper gives the constant without this remark). The module can also vary β over the image with procedural noise to make patchy fog. The paper does not give the value of A.

*Rain* is set by the rainfall rate in mm/h. A physics-based particle renderer produces two layers. Distant drops are smaller than a pixel, so they are rendered as a fog-like haze. Near drops are rendered as streaks: a particle simulator places them using the camera calibration, each streak is drawn from a template of the Garg and Nayar rain-streak database, its brightness is scaled by an environment map estimated from the input image, and it is blurred according to depth of field.

*Day-to-night* runs CycleGAN-Turbo, a one-step image-to-image translation network, on each frame separately. It has no severity parameter. Because frames are translated independently, the authors note that some flicker between frames may occur, while the spatial layout is largely preserved.

**Camera**

*Lens soiling* draws a chosen number of dark spots that stand for mud, dust or droplets on the lens. Each spot has a radius in pixels, an opacity and a color, with a Gaussian falloff (dark center, soft edge). Where spots overlap, the higher opacity wins, which avoids unrealistically black blobs. The pattern is the same in every frame, as real dirt would be.

*Cracked lens* simulates a fracture on a graph of randomly sampled points. An impact point and an impact force (in N) set the initial stress, which spreads to points within a radius. Edges whose stress exceeds a break threshold (in N) become cracks, and a minimum spanning tree over the stressed points adds secondary crack lines. So a larger force and a lower threshold give more cracks. The texture is generated once per sequence, and the image is blurred locally around the cracks to imitate out-of-focus edges.

*Motion blur* models a camera driving straight ahead. Its key formula is the distance the camera travels while the shutter is open:

```
ΔZ = (s / 3.6) · (e / 1000)        [meters]
```

s is the speed in km/h (dividing by 3.6 gives m/s) and e the exposure time in ms. The module back-projects each pixel to 3D with its depth, moves the camera forward by ΔZ, re-projects the point, and blurs the pixel along the line between its old and new image position. Blur therefore grows away from the focus of expansion (the point near the image center that everything appears to flow out from) and for nearby objects.

A numeric example at the moderate level, 50 km/h and 50 ms: ΔZ = 13.9 m/s × 0.05 s = 0.69 m. With a pinhole camera, a point at depth Z and r pixels from the center moves to r · Z / (Z − ΔZ) pixels (our arithmetic from the model the paper describes).

- A point 200 px from the center at Z = 10 m moves to 215 px: a 15 px streak.
- The same pixel position at Z = 40 m moves to 203.5 px: a 3.5 px streak.

The module assumes pure forward translation, a static scene and a global-shutter camera. Turning and moving objects are not modeled.

**Video transport**

*Bandwidth compression* re-encodes the sequence as H.264 video with FFmpeg under constant-bitrate control. Three numbers define it: the target bitrate, a maximum bitrate, and the VBV buffer size, which is how much short-term variation around the target is allowed. When the scene needs more bits than the budget, the encoder compresses harder, which produces blocks and smearing over time (panel (e) of Figure 2).

*Frame drop* removes frames either at random with a set probability or every N-th frame. It also deletes the matching rows from the dataset's metadata (for EuRoC, the timestamp rows in the camera's `data.csv`), so the SLAM system sees a real gap in time.

![Figure 2, right two columns. Top: day-to-night translation and severe bandwidth compression (note the blocky smear). Bottom: night combined with moderate fog, and heavy rain combined with motion blur. (From the paper.)](fig3.jpg)

**Why composites matter.** Real conditions arrive together: rain with dirt, night with fog. A composite module applies its parts in order to the same frame. The lower row of the figure above shows two of them. The user can then compare each effect alone with the combination on the same sequence.

**The severity levels used in the paper** (Table I). L, M, H, S stand for light, moderate, heavy and severe.

| Single perturbation (parameter) | L / M / H / S | Dataset |
|---|---|---|
| Rain (mm/h) | 3 / 10 / 50 / 200 | KITTI |
| Soiling (particles) | 15 / 40 / 80 / 150 | KITTI, TUM |
| Cracked lens (force N / threshold N) | 300/400, 400/350, 500/300, 600/250 | TUM |
| Bandwidth (target = max Mbps; buffer is twice that) | 5 / 3 / 1 / 0.3 | EuRoC |
| Frame drop (random, %) | 10 / 20 / 30 / 50 | EuRoC |

| Composite perturbation | L / M / H / S | Dataset |
|---|---|---|
| Rain + soiling | Rain and soiling at the same level as above | KITTI |
| Night + fog (visibility, m) | 200 / 50 / 20 / 10 | KITTI |
| Rain + motion blur (speed km/h, exposure ms; rain as above) | 30 at 33, 50 at 50, 80 at 66, 120 at 100 | KITTI |
| Soiling + crack | Soiling and crack at the same level as above | TUM |

With the blur formula, the four blur levels correspond to a forward travel of 0.28 m, 0.69 m, 1.47 m and 3.33 m during one exposure (our arithmetic).

### Step 5: Run and score SLAM

A **SLAM wrapper** does four things for one system: it arranges the data in the folder layout the system expects, picks the settings file for that dataset and sequence, runs the system, and converts the estimated trajectory to the TUM text format. The paper's example is ORB-SLAM3. Its wrapper maps KITTI sequence "04" to the settings file `KITTI04-12.yaml`, makes the image folders appear under the names ORB-SLAM3 expects by symlinks (`image_2` becomes `image_0`), and runs it. ORB-SLAM3 already writes TUM format. S3PO-GS writes poses as JSON, so its wrapper converts them. Each system runs in its own runtime environment, which keeps seven sets of conflicting dependencies apart.

Seven systems are wrapped: ORB-SLAM3 (classical, feature-based), and the learned or neural systems S3PO-GS, GigaSLAM, MASt3R-SLAM, DROID-SLAM, VGGT-SLAM and Photo-SLAM.

The pipeline runs each system on the clean sequence and on every perturbed copy, then calls the evo package to compute ATE and RPE (relative pose error, the error of the motion over short intervals, which measures drift). It can repeat each run N times and aggregate. The paper's tables report ATE RMSE only. In its standard form (the paper relies on evo and does not print it):

```
ATE RMSE = sqrt( (1/N) · Σ_i ‖ p_est,i − p_gt,i ‖² )      after aligning the two trajectories
```

p_est,i and p_gt,i are the estimated and true camera positions at frame i, and N is the number of frames. Because of the square, a few large errors dominate. A trajectory that is right for 150 frames and 60 m off for 50 frames has an ATE RMSE of 30 m. The paper does not say how monocular trajectories, which have no absolute scale, are aligned.

### Step 6: Diagnose feature tracking

A separate pipeline, built on PySLAM, runs feature tracking alone on the same clean and perturbed sequences with a chosen extractor (ORB or SuperPoint). For each setting it reports the **mean track length** (the average number of frames over which a feature keeps being matched), statistics of detections and matches per frame, and survival curves (the percentage of tracks that last at least t frames). It is a way to look inside a failure: an ATE number says that a system broke, track statistics hint at why.

### Step 7: Search the boundary

The user adds one block to the same YAML file (the paper's Listing 4):

```
robustness_boundary:
  target_perturbation: fog_example
  parameter: visibility_m
  lower_bound: 10        # meters
  upper_bound: 200       # meters
  tolerance: 5           # stop when the interval is at most 5 m wide
  max_iters: 10
  ate_rmse_fail: 1.5     # meters
```

The rule for one trial is simple: generate the perturbed sequence at the tested value, run SLAM, and mark the trial **fail** if ATE RMSE exceeds `ate_rmse_fail`, otherwise **pass**. All other parameters stay fixed. The search then proceeds as follows.

1. Evaluate both ends of the range.
2. Test the midpoint between the current fail value and the current pass value.
3. Replace whichever end has the same verdict as the midpoint.
4. Stop when the two values are at most `tolerance` apart, or after `max_iters`.

The paper walks through an illustrative case (these numbers are its example, not a measurement): range 10–20 m, tolerance 2 m, failure above 1.5 m.

| Trial | Visibility | ATE | Verdict | Fail / pass pair after it |
|---|---|---|---|---|
| 1 | 10 m | 2.3 m | Fail | |
| 2 | 20 m | 0.8 m | Pass | 10 / 20 |
| 3 | 15 m | 1.1 m | Pass | 10 / 15 |
| 4 | 12 m | 1.4 m | Pass | 10 / 12 |

After trial 4 the pair is 2 m apart, so the search stops and reports the boundary interval [10 m, 12 m]. Note that the midpoint of 10 and 15 is 12.5 and the example tests 12: values are rounded to whole numbers.

How many trials does this cost? Two for the ends, then one per halving. Reaching a width of `tolerance` from a range R takes about log2(R / tolerance) halvings, rounded up. For 10–200 m at 5 m that is 2 + 6 = 8 trials. A step-by-step sweep grows in proportion to R instead. (The formula is our arithmetic; the paper says "from linear in range size to logarithmic".)

**Making new modules searchable.** A module lists the parameters the search may vary in a `SEARCHABLE_PARAMS` map. Each entry can carry a `canonicalize` function that converts the number the search works with into the format the module wants. The paper's example is the bandwidth module, where the search uses the integer 5 and the module receives the string "5M":

```
SEARCHABLE_PARAMS = {
    "target_bitrate": BoundaryParamSpec(
        domain="integer",
        canonicalize=lambda v: f"{int(v)}M")
}
```

With that declaration the boundary pipeline can search the parameter with no search code inside the module.

## Worked example

**Part 1. One frame through the fog module.** Toy numbers for illustration, not from the paper. A campus road, visibility set to 50 m. A white lane marking has brightness 220 and the asphalt next to it 80, a difference of 140. A feature detector lives on such differences. The fog formula says the difference between two neighboring pixels at the same depth shrinks by exactly t, whatever the fog color A is, because the A term cancels.

| Where | Depth d | t = exp(−0.078·d) | Brightness difference left |
|---|---|---|---|
| Marking just ahead | 5 m | 0.68 | 95 |
| Marking further on | 10 m | 0.46 | 64 |
| Parked car | 25 m | 0.14 | 20 |
| Building at the end | 50 m | 0.02 | 3 |

So with 50 m visibility the near markings still give strong corners, the parked car is marginal, and the building contributes nothing. The system has to live on features within about 10–20 m.

**Part 2. A real search from the paper: ORB-SLAM3, KITTI, night + fog.** The settings are a range of 10–200 m visibility, a tolerance of 5 m, at most 10 iterations, and failure above 1.5 m ATE RMSE. The paper reports that the search took 8 trials and ended on the pair 21 m (fail) and 24 m (pass). It does not list the eight values. Bisection with whole-number midpoints, as in the paper's own illustration, gives exactly eight trials and ends on the reported pair, so the sequence below is our reconstruction.

| Trial | Visibility tested | Verdict | Fail / pass pair after it |
|---|---|---|---|
| 1 | 10 m | Fail (tracking lost at 10 m in Table II) | |
| 2 | 200 m | Pass (0.193 m in Table II) | 10 / 200 |
| 3 | 105 m | Pass (inferred) | 10 / 105 |
| 4 | 57 m | Pass (inferred) | 10 / 57 |
| 5 | 33 m | Pass (inferred) | 10 / 33 |
| 6 | 21 m | Fail, 28.255 m (reported) | 21 / 33 |
| 7 | 27 m | Pass (inferred) | 21 / 27 |
| 8 | 24 m | Pass, 0.304 m (reported) | 21 / 24 |

The pair is now 3 m apart, within the 5 m tolerance, so the search stops. Put together with the fixed levels of Table II, the visibility axis looks like this:

| Visibility | ATE RMSE | Verdict | Source |
|---|---|---|---|
| Clean daytime | 0.133 m | Pass | Table II |
| 200 m (light) | 0.193 m | Pass | Table II |
| 50 m (moderate) | 0.208 m | Pass | Table II |
| 24 m | 0.304 m | Pass | Boundary search |
| 21 m | 28.255 m | Fail | Boundary search |
| 20 m (heavy) | 30.26 m | Fail | Table II |
| 10 m (severe) | Tracking lost | Fail | Table II |

The four fixed levels alone say only that the system breaks somewhere between 50 m and 20 m. The search narrows this to 21–24 m.

Look at what the table says about the system. From clear daylight down to 24 m of night-time fog the error only doubles, from 0.13 m to 0.30 m. Three meters of visibility later it is 93 times larger. There is no gradual warning. In terms of the fog formula, the light surviving from an object 10 m away falls from 20% at V = 24 m to 16% at V = 21 m (our arithmetic). A small change in the image moves the system from tracking to lost.

**Part 3. The second search: Photo-SLAM, EuRoC, frame drop.** Range 10–50%, tolerance 3 percentage points. The same reconstruction gives 10% (pass), 50% (fail), 30% (pass), 40% (pass), 45% (pass, 0.219 m reported) and 47% (tracking lost, reported): six trials, as the paper states.

## Results

**Setup.** Three short sequences: KITTI 07 (200 frames, outdoor), TUM fr1/xyz (all frames, indoor) and EuRoC V1_01 (500 frames, indoor). Seven SLAM systems in monocular, stereo or RGB-D mode. All numbers are averages over 3 runs on a workstation with an Intel Core i7-12700K, an NVIDIA RTX 3090 and 64 GB of RAM. The metric is ATE RMSE in meters. Δ% is the change from clean to severe, or to heavy when the severe run failed. × means tracking failure.

**KITTI 07 (outdoor).** ORB-SLAM3 runs in stereo, S3PO-GS and GigaSLAM in monocular mode. Clean ATE: ORB-SLAM3 0.1326, S3PO-GS 1.0965, GigaSLAM 0.2749.

| System, perturbation | ATE at L / M / H / S | Δ% |
|---|---|---|
| ORB-SLAM3, rain | 0.1376 / 0.1514 / 0.1687 / 0.1738 | +31 |
| ORB-SLAM3, soiling | 0.1432 / 0.1419 / 0.1422 / 0.1339 | +1 |
| ORB-SLAM3, rain + soiling | 0.1562 / 0.1526 / 0.1473 / 0.1923 | +45 |
| ORB-SLAM3, night + fog | 0.1933 / 0.2081 / 30.26 / × | +22k |
| ORB-SLAM3, rain + blur | 0.1586 / 0.1763 / 0.2326 / 0.3623 | +173 |
| S3PO-GS, rain | 0.9923 / 1.1151 / 1.1805 / 1.3516 | +23 |
| S3PO-GS, soiling | 0.9978 / 0.9329 / 1.3266 / 1.4623 | +33 |
| S3PO-GS, rain + soiling | 1.0204 / 1.0883 / 1.5027 / 3.7615 | +243 |
| S3PO-GS, night + fog | 8.9032 / 9.1806 / 11.638 / 8.5446 | +679 |
| S3PO-GS, rain + blur | 1.0442 / 1.2916 / 1.6603 / 3.5059 | +220 |
| GigaSLAM, rain | 0.2361 / 0.2589 / 0.3268 / 0.7949 | +189 |
| GigaSLAM, soiling | 0.2572 / 0.2799 / 0.2674 / 0.2803 | +2 |
| GigaSLAM, rain + soiling | 0.3085 / 0.2713 / 0.3285 / 1.0529 | +283 |
| GigaSLAM, night + fog | 1.0334 / 1.4437 / 3.1060 / 3.1501 | +1046 |
| GigaSLAM, rain + blur | 0.3486 / 0.3204 / 0.4258 / 8.1855 | +2878 |

![Figure 3, left three columns. Estimated KITTI trajectories from above for rain, soiling and rain + soiling. Rows from top: ORB-SLAM3, S3PO-GS, GigaSLAM. Colors: green is the clean baseline, blue light, yellow moderate, orange heavy, red severe. Almost every panel shows a single L-shaped line because all five curves lie on top of each other. The exception is S3PO-GS under rain + soiling (middle right), where the curves separate. (From the paper.)](fig6.jpg)

Figure 3 shows the trajectories behind these rows. The route is an L of roughly 85 m by 50 m (read off the axes). In the single-perturbation panels the curves overlap, so a 30% change of a 0.13 m error is invisible at this scale. The next crop shows the two composites where it is not.

![Figure 3, right two columns. Estimated KITTI trajectories from above for night + fog (left) and rain + blur (right). Rows from top: ORB-SLAM3, S3PO-GS, GigaSLAM. Colors: green is the clean baseline, blue light, yellow moderate, orange heavy, red severe. Where the curves overlap the system is unaffected. Top left: ORB-SLAM3 follows the route at moderate and collapses at heavy. Bottom right: GigaSLAM leaves the route at severe. (From the paper.)](fig4.jpg)

**TUM fr1/xyz (indoor, lens damage).** ORB-SLAM3 runs in RGB-D, MASt3R-SLAM and DROID-SLAM in monocular mode. Clean ATE: ORB-SLAM3 0.0103, MASt3R-SLAM 0.0165, DROID-SLAM 0.1143.

| System, perturbation | ATE at L / M / H / S | Δ% |
|---|---|---|
| ORB-SLAM3, soiling | 0.0104 / 0.0105 / 0.0116 / 0.0602 | +484 |
| ORB-SLAM3, crack | 0.0103 / 0.0811 / 0.1394 / 0.1714 | +1564 |
| ORB-SLAM3, soiling + crack | 0.0104 / 0.1759 / 0.1701 / 0.1772 | +1620 |
| MASt3R-SLAM, soiling | 0.0179 / 0.0175 / 0.0312 / 0.0224 | +36 |
| MASt3R-SLAM, crack | 0.0194 / 0.0460 / 0.0799 / 0.0877 | +432 |
| MASt3R-SLAM, soiling + crack | 0.0240 / 0.0450 / 0.0850 / 0.1045 | +533 |
| DROID-SLAM, soiling | 0.1208 / 0.1285 / 0.0963 / 0.1211 | +6 |
| DROID-SLAM, crack | 0.1193 / 0.1021 / 0.0989 / 0.1087 | −5 |
| DROID-SLAM, soiling + crack | 0.1127 / 0.0914 / 0.1209 / 0.0969 | −15 |

![Figure 4, left half. TUM fr1/xyz trajectories under soiling, crack and soiling + crack for ORB-SLAM3, MASt3R-SLAM and DROID-SLAM, same colors as above. The camera in this sequence moves back and forth within less than a meter (read off the axes), so the plots are zoomed in far more than the KITTI ones. Top row: ORB-SLAM3 draws clean crossing lines at the low levels. Middle row: MASt3R-SLAM shows long straight jumps at the higher levels. Bottom row: DROID-SLAM is ragged at every level, the clean baseline included. (From the paper.)](fig7.jpg)

**EuRoC V1_01 (indoor, video transport).** ORB-SLAM3 and Photo-SLAM run in stereo, VGGT-SLAM in monocular mode. Clean ATE: ORB-SLAM3 0.0723, VGGT-SLAM 0.1762, Photo-SLAM 0.0725.

| System, perturbation | ATE at L / M / H / S | Δ% |
|---|---|---|
| ORB-SLAM3, bandwidth | 0.0752 / 0.0745 / 0.0777 / 0.0775 | +7 |
| ORB-SLAM3, frame drop | 0.0772 / 0.1208 / 0.0740 / 0.0985 | +36 |
| VGGT-SLAM, bandwidth | 0.1619 / 0.1660 / 0.1630 / 0.2087 | +18 |
| VGGT-SLAM, frame drop | 0.1830 / 0.1780 / 0.1738 / 0.1944 | +10 |
| Photo-SLAM, bandwidth | 0.0724 / 0.0724 / 0.0723 / 0.0722 | 0 |
| Photo-SLAM, frame drop | 0.0793 / 0.0824 / 0.1607 / × | +122 |

![Figure 4, right half. EuRoC trajectories under bandwidth compression (left column) and frame drop (right column) for ORB-SLAM3, VGGT-SLAM and Photo-SLAM, same colors as above. Bandwidth barely moves any curve. Bottom right: Photo-SLAM drifts off under heavy frame drop, and has no severe curve because tracking failed. (From the paper.)](fig5.jpg)

**Feature tracking** (Table III: mean track length in frames; × means feature matching failed)

| Dataset, feature, perturbation | Clean | L / M / H / S | Δ% |
|---|---|---|---|
| KITTI, ORB, rain | 8.24 | 8.30 / 8.44 / 8.07 / × | −2 |
| KITTI, SuperPoint, rain | 7.85 | 7.71 / 7.56 / 7.24 / 5.19 | −34 |
| TUM, ORB, soiling | 106.23 | 112.74 / 120.42 / 121.93 / 120.73 | +14 |
| TUM, SuperPoint, soiling | 53.35 | 65.82 / 110.82 / 86.53 / 58.78 | +10 |
| EuRoC, ORB, bandwidth | 20.74 | 17.58 / 15.73 / 18.91 / × | −9 |
| EuRoC, SuperPoint, bandwidth | 16.95 | 16.79 / 15.89 / 15.80 / 16.34 | −4 |

**Boundary search** (Table IV; failure is ATE RMSE above 1.5 m)

| Case | Range searched | Last pass → first fail | Trials (sweep) |
|---|---|---|---|
| ORB-SLAM3, KITTI, night + fog | 10–200 m | 24 m (0.304 m) → 21 m (28.255 m) | 8 (37) |
| Photo-SLAM, EuRoC, frame drop | 10–50% | 45% (0.219 m) → 47% (tracking lost) | 6 (14) |

How to read these numbers:

- **Combinations hurt more than their parts.** Night + fog gives large errors for every outdoor system. At the severe level, rain + soiling is worse than rain alone and soiling alone for all three.
- **No system wins everywhere.** ORB-SLAM3 is the most stable outdoors until night + fog, where it collapses. DROID-SLAM hardly reacts to soiling or cracks, but its clean error is about 10 times ORB-SLAM3's. Percentages hide this, so always read them next to the clean ATE. In absolute terms, under a severely cracked lens MASt3R-SLAM (0.088 m) and DROID-SLAM (0.109 m) end up ahead of ORB-SLAM3 (0.171 m).
- **Some systems break at the first step.** S3PO-GS in night + fog is already at 8.9 m at the light level (200 m visibility), eight times its clean error, and stays there. Our reading is that the night translation does most of the damage, not the thickening fog. The paper has no night-only row to confirm this.
- **Cracks matter more than dirt.** On TUM, soiling + crack is about as bad as the crack alone for ORB-SLAM3 and MASt3R-SLAM. For ORB-SLAM3 the jump comes between the light and moderate crack levels (0.010 m to 0.081 m).
- **Compression is nearly harmless here, dropped frames are not.** Down to 0.3 Mbps, ORB-SLAM3 and Photo-SLAM barely change. VGGT-SLAM changes more under compression (+18%) than under frame drop (+10%).
- **Failure is abrupt at the feature level too.** The mean ORB track length on KITTI is 8.24 frames clean and 8.07 in heavy rain (50 mm/h), and matching fails completely at 200 mm/h. SuperPoint survives severe rain (7.85 → 5.19 frames) and severe compression where ORB fails, but ORB has longer tracks on clean data.
- **Track length can mislead.** On TUM, ORB tracks get longer under soiling (106 → 121 frames) while the mean number of matched features falls from 207 to 115. The authors suspect the dirt happens to cover the weaker features.
- **The search saves runs.** 8 trials against 37 and 6 against 14, which the paper reports as 4.6× and 2.3× less runtime.

## Limitations

- **Short sequences.** 200 to 500 frames and one sequence per dataset. That is too short for loop closure or long-term drift to play a role.
- **Realism is not validated.** There is no comparison with real fog or rain recorded at a known visibility or rain rate, so "24 m" is a property of the model. Day-to-night is a learned per-frame translation with some flicker. Motion blur assumes pure forward motion, a static scene and a global shutter.
- **Estimated depth.** For monocular data, the depth that drives fog and rain is itself a network estimate. The paper does not study how its errors affect the result. This is our observation.
- **Bisection assumes one switch point.** The paper's own table has non-monotonic cases: ORB-SLAM3 under frame drop is worse at moderate (0.121 m) than at heavy (0.074 m), and S3PO-GS in night + fog is worse at heavy (11.6 m) than at severe (8.5 m). Bisection finds a switch, not necessarily the first one.
- **A hard threshold on a 3-run average.** Run-to-run spread is not reported, and near the boundary it may decide between pass and fail.
- **ATE is the only failure signal.** It needs ground truth and summarizes a whole run.
- **The feature diagnostics and the SLAM results do not always agree.** ORB matching fails at 200 mm/h rain and at 0.3 Mbps in Table III, yet ORB-SLAM3 runs through both in Table II (+31% and +7%). The paper does not comment on this. This is our observation.
- **Only two boundary searches** are shown, both on cases already known to fail.
- **Cameras only.** No fisheye or surround-view model, no LiDAR, no IMU. And "adversarial" here means adverse conditions, not inputs optimized to attack a system.

## Questions you might have

**Q. Why not simply sweep the severity in small steps?**
Every trial means generating a perturbed copy of the sequence and running a full SLAM system on it, so trials are the cost. The paper counts 37 trials for an incremental sweep on night + fog against 8 for bisection, and 14 against 6 for frame drop. It does not explain how the sweep is counted. Both numbers match a sweep that starts at the passing end, moves in steps equal to the tolerance and stops at the first failure (200, 195, …, 20 m is 37 values; 10, 13, …, 49% is 14), which is our reading.

**Q. What if a system fails, recovers at a higher severity, and fails again?**
Then bisection can report the wrong interval. It only keeps one fail value and one pass value and assumes everything beyond the fail value also fails. Table II shows that error is not always monotonic in severity, as listed under Limitations. A cautious user would follow the search with a short sweep around the reported interval. The paper does not discuss this case.

**Q. How do I know that "visibility 24 m" in SAL equals 24 m in real fog?**
You do not. The fog and rain models are physically based and the parameters are tied to meteorological definitions, but the paper never compares SLAM behavior on synthetic fog with real fog of measured visibility. The numbers are best used to compare systems with each other and to find which condition a system is most sensitive to, not as a certified operating limit.

**Q. Is "adversarial" here the same as an adversarial attack on a neural network?**
No. Nothing is optimized against a particular system. The perturbations are natural conditions (weather, dirt, transport problems) whose severity is turned up until the system fails. The search over severity is a one-dimensional bisection, not a search for a worst-case image.

**Q. ORB feature matching fails in severe rain, so why does ORB-SLAM3 still work there?**
The paper does not address it. Table III comes from a separate PySLAM feature-tracking pipeline, and Table II from the full ORB-SLAM3 system running in stereo, with its own extraction settings, a local map and stereo matches. Our reading is that the diagnostic pipeline is a stricter, simpler tracker, so its failures are a hint about the image quality and not a prediction for a specific SLAM system.

**Q. Why does DROID-SLAM get better (−15%) with a dirty, cracked lens?**
Most likely it does not. Its error moves between 0.09 m and 0.13 m across all levels with no trend, and the clean value of 0.114 m sits in the middle of that band. The paper's own words are that its errors stay "close to its baseline throughout". We read the −15% as run-to-run noise on a system whose error on this sequence is already ten times that of ORB-SLAM3.

**Q. What would I need to write to test my own system on my own data?**
Three small pieces at most. A dataset adapter (where the images are, frame order, depth location), a SLAM wrapper (stage the data, choose the config, run, convert the trajectory to TUM format), and, if you need an effect that is not built in, a perturbation module with `setup()`, `apply()` and `cleanup()` plus a `SEARCHABLE_PARAMS` entry. You also need ground-truth poses, because the failure rule is an ATE threshold.

## Practical lens

**Where it fits a parking stack.** Before deployment, not on the car. Online methods tell you how far to trust the estimate at this moment. SAL tells you the operating envelope in advance. For parking, a boundary search could produce statements such as "this AVM SLAM keeps the final slot error under 10 cm up to N soiling particles and down to X% dropped frames". That is a number a vehicle team can write into a requirement. The paper itself points to this use: the boundary indicates when a fallback such as slowing down or a controlled stop may be needed.

**What would break on a real car.**

- **Camera model.** The modules are built for forward-facing pinhole cameras. AVM uses fisheye cameras near the ground whose images are stitched into a bird's-eye view. A perturbation has to be applied to the raw fisheye images before stitching to be realistic, and soiling looks different on a fisheye lens.
- **Garage-specific effects are missing.** Glare from ceiling lights and headlights, reflections on a wet floor, and flicker are not among the modules.
- **The failure rule.** ATE over a whole trajectory is the wrong criterion for parking. What matters is the pose error at the slot.
- **Depth.** Fog and rain need depth, which a bird's-eye image does not carry. Indoors this matters less, since soiling, light and transport effects need no depth.
- **Motion model of the blur.** The blur module assumes straight forward driving. Parking is mostly turning and reversing at low speed, where blur comes from rotation.

**What you could try in a week.** Write a dataset adapter for a garage log and wrappers for ORB-SLAM3 and for an AVM SLAM with weighted GICP. Run soiling, day-to-night and frame drop at four levels. Then run the boundary search with a parking rule such as "pose error at the slot above 0.2 m". Comparing the two systems' boundaries is already a useful internal result.

**Paper opportunity.** An AVM-specific perturbation suite (fisheye soiling, calibration error that distorts the bird's-eye projection, wet-floor reflections, headlight glare) with a slot-error boundary search for automated valet parking. A second angle: sweep severity with SAL and check whether an online uncertainty estimate rises before the failure boundary is reached. Given how abrupt the failures in this paper are, an estimate that warns ahead of the edge is exactly what a parking go/no-go decision needs.

## Key terms

- **Perturbation module**: a plug-in that turns clean images into degraded ones, with severity set by a real-world parameter.
- **Koschmieder model**: fog as a depth-dependent blend of the scene and the fog brightness; visibility V sets the extinction β = 3.912 / V.
- **Transmission t**: the share of an object's light that survives the fog, exp(−β · depth).
- **Composite perturbation**: several perturbations applied in order, such as rain + soiling.
- **Dataset adapter / SLAM wrapper**: the interfaces that hide a dataset's file layout and a SLAM system's input and output formats.
- **Robustness boundary**: the severity interval in which a SLAM run switches from pass to fail under a chosen metric threshold.
- **ATE RMSE**: root-mean-square absolute trajectory error against ground truth.
- **Mean track length**: the average number of frames over which a feature keeps being matched.
