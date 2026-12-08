> **TL;DR** A self-driving car that localizes with LiDAR can be pushed off its lane by a roadside laser that overwrites the LiDAR scan. This paper's contribution is not the laser but the targeting: a Scan Matching Vulnerability Score (SMVS) that reads the localization Hessian to find the one spot along a route where a single attacker does the most damage. Aiming with SMVS instead of guessing produced 12.6–15.4× larger position errors in simulation, and a real roadside attack moved three popular LiDAR localizers (KISS-ICP, A-LOAM, hdl-localization) by 4.2 m to 8.4 m, wider than a lane.

| At a glance | |
|---|---|
| **Task** | Find where, and show that, a LiDAR-localizing vehicle can be spoofed off its lane |
| **Input → output** | A point-cloud map of the victim's route → the best roadside spot to place one spoofing laser |
| **Core idea** | Score each point by how much it props up the weakest-constrained direction of scan matching (from the Hessian), then find the route frame and roadside location where those critical points cluster inside one laser's reach |
| **Tested on** | CARLA-style simulation of 3 localizers × 3 attack models, plus a real ground vehicle with a Velodyne VLP-32c and a tracking laser |
| **Headline result** | SMVS targeting gives 12.6–15.4× the error of random placement; real-world error ≥4.2 m on all three localizers |
| **Code** | Released: github.com/Keio-CSG/slamspoof |

## Why this paper

Any team running real cars in parking garages and on campus roads builds its whole AVP and robust-SLAM effort on one assumption: that the pose coming out of the localizer is honest. This paper attacks that assumption directly. It shows that a cheap laser at the roadside can feed a LiDAR fake geometry, and that the localizer will believe it and steer the car into the next lane.

What makes the paper worth reading is not the gadget. Lasers that inject or erase LiDAR points already exist. The new idea is a way to measure, before any attack, which stretch of a route is fragile, using the same math (the scan-matching Hessian) that SLAM degeneracy analysis uses. For a defender that math is double-edged: the exact metric an attacker uses to find a weak spot is the metric you would use to detect that your own localizer is about to become unreliable. Reading this as a defender teaches you where LiDAR localization is thin.

## Before you read

- **LiDAR and point clouds.** A LiDAR spins laser beams and times the reflections, producing a cloud of 3D points on the surfaces around it. Localization reads that cloud each frame.
- **Scan matching.** To find the vehicle's pose, the system aligns the current scan to a reference (a prior map, or the previous scans). It searches for the rotation and translation that make the two clouds overlap best. ICP, NDT and feature matching are three ways to do this.
- **LiDAR spoofing.** An attacker shines a laser, timed to the victim LiDAR's pulses, with more power than the real returns. An **injection** attack adds fake points (a wall that is not there); a **removal** attack hides real points (erasing a pedestrian). Prior work has shown both on real sensors, one attack covering up to ~80° of the horizontal field.
- **The Hessian and degeneracy.** When scan matching solves for pose, it builds a 6×6 matrix H (the Hessian) that says how sharply the alignment error rises as you nudge the pose in each direction. A direction with a large eigenvalue is well constrained (the geometry pins it down); a direction with a tiny eigenvalue is **degenerate** (a long straight tunnel does not tell you where you are along it). The eigenvector of the smallest eigenvalue is the weakest direction. This is standard SLAM degeneracy analysis; the paper turns it into an attack guide.
- **APE and RPE.** Absolute Pose Error is how far the estimated trajectory is from the true one overall; Relative Pose Error is the error over a short segment. Both are standard trajectory metrics.

## The problem

LiDAR localization is the only technology that reaches the centimetre accuracy self-driving needs, and that makes it a single point of failure. But past attempts to attack it had not worked on a moving car.

| Prior attempt | What it did | Why it falls short here |
|---|---|---|
| Injection/removal lasers (Cao, Sato et al.) | Proved you can add or erase LiDAR points on real sensors | Aimed at object *detection* (making a car miss a pedestrian), not at *localization* |
| Yoshida et al. | Showed 2D-LiDAR SLAM can be manipulated | Only 2D LiDAR, lab scenario, does not say how to realize the manipulation; 2D LiDAR cannot drive a car |
| Fukunaga et al. | Random spoofing to corrupt a prior map | Attacks map-building offline, not online localization while driving; admits random attacks barely move the x/y position |

The common failure is in that last row: **random spoofing does not work**, because localization is built to shrug off partial occlusion. If you tamper with a random slice of the scan, the rest of the geometry still pins the pose down. To move the car you must tamper with the *specific* points that hold up the pose, and from one roadside laser you can only reach a limited angular wedge of the scan at once. So the attacker's real problem is a search problem: along a whole route, where are the fragile points, and are enough of them bunched into one wedge that a single laser can hit them together? No prior work answered that, and that is the gap SLAMSpoof fills.

![Figure 2. The effect of spoofing on a LiDAR scan. Top-left: the camera view, with pedestrians, the spoofer and the LiDAR. Bottom-left: the clean scan (the two white boxes are the pedestrians). Top-right: an injection attack paints a dense false wall (red points) into the scan. Bottom-right: a removal attack buries the pedestrians' points in noise (dashed boxes), erasing them. (From the paper.)](fig2.jpg)

## Key idea

Score every point by how much it would hurt the pose estimate to corrupt it, then find the place on the route where the high-scoring points line up inside one laser's wedge.

The score is the **Scan Matching Vulnerability Score (SMVS)**, and it comes in two layers:

- **Point-wise SMVS** asks, for each point: does this point hold up the weakest-constrained direction of the pose? A point that does is "load-bearing" for the part of the pose that is already shaky, and corrupting it collapses that direction.
- **Frame-wise SMVS** asks, for each moment on the route: are the load-bearing points clustered into one angular wedge (reachable by a single laser), or spread all around (so one laser can only get a few)?

**An analogy.** Think of the pose as a table held up by legs pointing in many directions. Scan matching is already wobbly in one direction (the degenerate direction). A smart saboteur does not kick a random leg; they find the one leg bracing the wobbly side and kick that. Point-wise SMVS finds that leg. Frame-wise SMVS checks that the braces you want to kick are all on the same side of the table, where you can reach them with one foot.

| | Random spoofing (prior work) | SLAMSpoof |
|---|---|---|
| Where to attack | Anywhere the victim passes | The frame and roadside spot with the highest frame-wise SMVS |
| What it targets | A random angular slice | The points bracing the weakest pose direction |
| Result on x/y position | Barely moves (robust to partial tampering) | 4.2–8.4 m in the real world |

## How it works

```flow
1. Replicate the route | The attacker drives the victim's route once and records a point-cloud map.
2. Point-wise SMVS | For every point, score how strongly it braces the weakest-constrained pose direction, from the scan-matching Hessian.
3. Frame-wise SMVS | Bin each frame's points by angle; reward scores inside one laser's wedge, penalize scores outside it.
4. Pick the attack frames | Keep the frames with the highest frame-wise SMVS along the trajectory.
5. Find the critical objects | Shoot half-lines along the critical directions of those frames; their intersections mark the real objects that matter.
6. Place the spoofer | Fit a line to the trajectory, drop a perpendicular through the critical-object box, and put the laser 10-15 m off the route.
```

![Figure 3. The three stages. Left: drive the route and compute point-wise SMVS over the map (red line is the trajectory). Middle: the frame-wise SMVS along the trajectory, colored low (blue, robust) to high (red, vulnerable). Right: from high-SMVS frames, half-lines in the critical directions intersect at the important object, which fixes where to place the spoofer. (From the paper.)](fig3.jpg)

### Step 1: Replicate the route and get the map

The threat model is "spoofer placed in the environment": the attacker cannot touch the car, but can put a laser at the roadside where the victim will pass. The attacker is assumed to know the fixed route (think of an autonomous shuttle) and which LiDAR model the victim uses (from its looks or its spec sheet), but **not** which localization algorithm runs inside. So the attacker first drives the route once with their own LiDAR and records a point-cloud map to analyze offline.

### Step 2: Point-wise SMVS, which points hold up the weak direction

This is the mathematical core. Scan matching estimates the pose T that minimizes the alignment residual e(T·pᵢ) between each source point pᵢ and its nearest target point. The optimizer uses Gauss-Newton:

```
Jᵢ = ∂/∂T  e(T·pᵢ)                 (how the residual of point i changes with the pose)
H_global = Σᵢ Jᵢᵀ Jᵢ                (the full Hessian, summed over all points)
b_global = Σᵢ Jᵢᵀ e(T·pᵢ)
δT = H_global⁻¹ · b_global          (the pose update)
```

- **Jᵢ** is the Jacobian of point i's residual: it points in the pose direction that this one point constrains.
- **H_global** is the 6×6 Hessian (for 3D pose). Each point contributes a rank-one piece JᵢᵀJᵢ.
- **δT** is the step. The key line is the last one: the update needs H_global⁻¹. If H_global has a near-zero eigenvalue, its inverse blows up and the pose update **diverges** in that direction. That near-zero direction is exactly where the geometry fails to constrain the pose, and exactly where an attacker wants to push.

So the attack plan is: find the frame's weakest direction, then find the points that are propping it up. Two eigen-computations do this (Algorithm 1 in the paper):

```
x_min_global = eigenvector of the smallest eigenvalue of H_global   (frame's weakest pose direction)
for each point pᵢ:
    i_H_local = Jᵢᵀ Jᵢ                                              (that point's own Hessian)
    x_max_pi  = eigenvector of its largest eigenvalue                (the direction pᵢ constrains most)
    I_pi = | x_min_global · x_max_pi |                               (point-wise SMVS)
```

In words: **I_pi is large when the direction a point constrains most (x_max_pi) lines up with the direction the whole frame constrains least (x_min_global).** Such a point is single-handedly holding up the shaky direction, so erasing or displacing it is the cheapest way to make the pose diverge. The absolute value is taken because a direction and its opposite are the same axis.

A caution on reading the formula. The paper's inline text writes this as `I_pi = |x_max_global · x_min_pi|`, with the superscripts swapped relative to Algorithm 1 (`|x_min_global · x_max_pi|`). The two are not the same, and the prose that surrounds both ("the eigenvector of the minimum eigenvalue of H_global indicates the weakest constraint direction... the eigenvector of each point's maximum eigenvalue shows its strongest constraint") matches **Algorithm 1**. We read the inline equation as a typo and use Algorithm 1's version.

A tiny worked feel. Toy numbers for illustration, not from the paper. Say the frame's weakest direction is the x axis, x_min_global = (1, 0, 0). A point on a wall facing along x constrains x strongly, so x_max_pi ≈ (1, 0, 0) and I_pi ≈ |1| = 1: load-bearing, high score. A point on a wall facing along y has x_max_pi ≈ (0, 1, 0) and I_pi ≈ 0: it braces a direction that was already fine, so corrupting it does nothing.

The paper notes the specific residual depends on the method, and uses the distribution-to-distribution form of Generalized ICP (GICP) as a representative; it assumes the other methods behave similarly because all match local geometry.

### Step 3: Frame-wise SMVS, is the weakness reachable by one laser?

A single roadside laser can only overwrite one angular wedge of the scan at a time. So even a frame full of high-scoring points is hard to attack if those points are scattered all around the vehicle. Frame-wise SMVS rewards frames where the critical points are packed into one wedge.

First, each point is placed in an angular bin by its horizontal azimuth:

```
θ_pi = arctan( y_pi / x_pi )
```

The 360° around the car is cut into n wedges R_k. The paper uses n = 72, so each wedge spans 5°. Each wedge gets the sum of the point-wise scores inside it:

```
score_Rk = Σ (I_pm for points pm in wedge R_k)
```

The wedge with the highest score is the natural aim point; call its index k_center. For every other wedge, the angular distance from the aim is d_k = |k_center − k| (mod n). A laser reaches roughly ±40° around its aim, which is 8 wedges each way, so the paper sets a threshold d_th = 8 and defines a feasibility weight:

```
f(d_k) = −d_k + d_th          ( = d_th − d_k )
```

This weight is positive for wedges within reach (d_k < 8), zero at the edge, and negative beyond it. The frame-wise score multiplies each wedge's weight by its feasibility and sums:

```
Frame-wise SMVS = Σ_k  score_Rk · f(d_k)
```

- A wedge that is both important (high score_Rk) and reachable (d_k small, f positive) adds a lot.
- An important wedge that is out of reach (d_k large, f negative) subtracts, because that score belongs to points the laser cannot touch, and the untouched points will keep correcting the pose.

The result is that **open, one-sided scenes score high (vulnerable) and enclosed, all-around scenes score low (robust).** The reported scores are negative numbers (e.g. −20 for a vulnerable frame, −9975 for a robust one): the more negative, the more of the important geometry sits outside one laser's wedge.

![Figure 4. Left: the angular polar plot of point-wise scores (score_Rk) for one frame; the colored lobe is where critical points concentrate. Right: the feasibility idea. If the vulnerable lobe falls inside the attack wedge (green, Ang < Ang_th) its score is rewarded; if it falls outside (blue) it is penalized. Frame-wise SMVS sums score_Rk × (Ang − Ang_th) over the wedges. (From the paper.)](fig4.jpg)

![Figure 5. Two frames. Left, SMVS = −9975 (robust): the point cloud spreads across many directions, so points outside the attack wedge still fix the pose. Right, SMVS = −20 (vulnerable): the geometry is one-sided (an open area), so one laser can tamper with almost all the load-bearing points. (From the paper.)](fig5.jpg)

Figure 5 makes the two extremes concrete. On the left the scan wraps all the way around the car (points in every direction), so whatever one wedge you corrupt, the rest still localizes the car: very negative SMVS, robust. On the right the useful geometry is bunched to one side, so one laser covers it: SMVS near zero, vulnerable.

### Step 4-5: Pick frames and find the critical objects

Walking the trajectory and reading frame-wise SMVS gives the fragile stretches. For the high-SMVS frames, the attacker estimates the direction of the critical point cluster in each. Drawing a half-line along that direction from each frame's position and intersecting the half-lines across frames points back to the **physical object** (a particular wall, pole or building) that all those frames depend on. Tampering with that object's returns hurts many frames at once.

### Step 6: Place the spoofer

To turn the critical object into a laser position: discard intersection outliers (keep points within ±2σ of the mean), take the bounding box of the remaining intersections, and fit the trajectory with a line f(x) = m·x + n by least squares on the top-SMVS points. The spoofer is placed on the perpendicular through the box center (C_x, C_y):

```
g(x) = (−1/m)·x + (−m·C_x + C_y)
```

In practice the laser sits 10-15 m off the route, a compromise: close enough to be effective, far enough to keep the victim inside the beam long enough. Using the box center keeps a wide central region covered, which gives slack for real-world placement.

## Worked example

**A real route from the paper.** Figure 1 shows the outdoor demo. The victim, a ground vehicle with a Velodyne VLP-32c, drives from "start" to "goal" along the white benign trajectory. The attacker had scored the route with SMVS and placed one tracking laser at the marked "Spoofer" position, where the frame-wise SMVS peaks.

![Figure 1. The real-world demo. The white line is the clean trajectory from start to goal. The dotted red lines are the trajectories under attack, one per localizer. The single spoofer (marked) sits at the high-SMVS roadside spot. The inset table gives the induced error (APE) for the HFR attack: 8.379 m for KISS-ICP, 6.127 m for A-LOAM, 4.217 m for hdl-localization. (From the paper.)](fig1.jpg)

| Stage | What happens |
|---|---|
| Recon | The attacker drives the route, builds the map, computes SMVS, and finds that one open stretch has near-zero (vulnerable) frame-wise SMVS. |
| Aim | Half-lines from the vulnerable frames intersect at a roadside object; the laser is placed 10-15 m off the route on the perpendicular. |
| Attack | As the victim enters the stretch, the laser overwrites the critical wedge of each scan. |
| Effect | Each localizer's pose drifts along its weak direction. KISS-ICP ends 8.4 m off, A-LOAM 6.1 m, hdl-localization 4.2 m, all past the lane line. |

The attacker never knew which algorithm the victim ran, yet all three broke, because they share the same geometric weakness that SMVS measures. That is the paper's punchline: the vulnerability is a property of the *scene geometry and the scan-matching principle*, not of one implementation.

**The hardware.** Figure 6 shows the rig: a laser diode (SPL PL90_3) on an EPC 9126HC board, collimated by a 2-inch f = 50 mm plano-convex lens, aimed by a tracker with an IR camera on a servo turntable that follows the moving victim up to 50 m away.

![Figure 6. (a) The outdoor setup: spoofer and victim up to 50 m apart. (b) The laser board: a laser diode of the victim LiDAR's wavelength, collimated by a lens. (c) The tracker: an IR camera finds the victim LiDAR and a servo table keeps the beam on it. (d) The victim, a Whill CR2 wheelchair-type vehicle carrying the VLP-32c. (From the paper.)](fig6.jpg)

## Results

**Setup.** Three studies. (1) Does SMVS predict vulnerability? Sixteen spoofer placements were simulated along a Figure-1-like course, 10 runs each, measuring APE (whole-trajectory error) and the peak RPE (short-segment error). (2) Does the placement method beat baselines? It was compared with 200 random single-spoofer placements and with simply picking the top-10 SMVS frames. (3) Does it work for real? The outdoor rig above was run on the ground vehicle. Three localizers were tested: KISS-ICP (ICP on a local map), A-LOAM (edge/plane features), hdl-localization (NDT against a prior map, built by running A-LOAM first). Three attack models from prior work were simulated: HFR removal leaving salt-and-pepper noise, HFR removal with the noise cleaned away, and an 80° injected wall. SMVS used n = 72 wedges (5° each) and d_th = 8 (±40° reach), with point importance from GICP.

**SMVS vs. induced error** (Table I; APE in metres, mean ± sd, binned by SMVS; the top bin is the most vulnerable)

| SMVS range | KISS-ICP, injection | A-LOAM, injection | hdl, injection |
|---|---|---|---|
| −10000 < S < −6000 | 0.623 ± 0.182 | 0.124 ± 0.069 | 0.328 ± 0.159 |
| −6000 < S < −3000 | 0.946 ± 0.069 | 0.089 ± 0.014 | 0.394 ± 0.017 |
| −3000 < S < −1000 | 7.732 ± 0.947 | 0.357 ± 0.080 | 0.346 ± 0.115 |
| −1000 < S (most vulnerable) | 16.74 ± 2.071 | 4.094 ± 3.595 | 2.954 ± 5.132 |

The same jump appears for the HFR attacks. For KISS-ICP, HFR-with-noise goes from 0.19 m (very negative SMVS) to 8.80 m (S > −1000); HFR-no-noise from 0.16 m to 1.32 m.

**Placement method** (Table II; APE in metres, course like Figure 1)

| Attack | Random | Top-10 SMVS | SLAMSpoof |
|---|---|---|---|
| HFR (noise) | 1.122 ± 3.029 | 0.375 ± 0.190 | 14.13 ± 3.684 |
| Injection | 0.714 ± 1.759 | 0.401 ± 0.164 | 11.00 ± 3.684 |

**Real world** (Table III; induced position error, metres)

| Attack | KISS-ICP | A-LOAM | hdl-localization |
|---|---|---|---|
| HFR | 8.379 | 6.127 | 4.217 |
| Injection | 4.781 | 4.075 | 2.777 |

How to read these numbers:

- **SMVS sorts vulnerability.** Below −1000 the error stays sub-metre; cross −1000 and it jumps to several metres and the rotational error explodes (for KISS-ICP injection, 1.8° → 30.8°). The threshold −1000 is the practical danger line, and the paper itself suggests adding other sensors when a site scores above it.
- **Targeting is the whole story.** SLAMSpoof's placement beat random by 12.6× (HFR) and 15.4× (injection). Random spoofing barely moved the car (≈1 m), which is exactly why prior attacks failed.
- **Top-10 alone is not enough.** Picking high-SMVS *frames* without the intersection/geometry step (Top-10 SMVS) gave only ~0.4 m. You must convert fragile frames into a physical laser position (Steps 5-6) for the attack to land.
- **Injection beats removal in simulation, removal beats injection in reality.** In sim, a solid false wall is harder for SLAM to reject than missing points (which occlusion handling already tolerates). In the real demo the ranking flipped, because synchronizing enough injected points is hard: only 8-10 of the LiDAR's 32 layers could be injected, which weakened injection in practice.
- **Keeping the salt-and-pepper noise helped.** For KISS-ICP and hdl, leaving the HFR noise in (rather than modelling it as cleanly removed) caused more damage, so a good denoising front-end is itself a partial defence.
- **All three localizers broke** by 4.2-8.4 m despite spanning three different matching principles (ICP, features, NDT) and two schemes (local map, prior map). The weakness is shared.

## Limitations

- **Fixed, known route.** The whole method assumes the attacker has the victim's route in advance and can map it. It fits a scheduled shuttle, not an arbitrary car.
- **LiDAR-only victim, no fusion.** The threat model assumes the victim relies on LiDAR alone, with no IMU or GNSS. The paper's own recommended defence, IMU/GNSS fusion, would blunt the attack; it does not measure how much.
- **One real course, one vehicle.** The physical demo is a single outdoor route on a slow wheelchair-type platform at ≤50 m, not a car at road speed. The simulation carries most of the generality.
- **Injection is hard to realize.** Only 8-10 of 32 layers could be injected, so the strongest simulated attack is the weakest in practice. The real threat is the removal/noise attack.
- **A formula inconsistency.** Point-wise SMVS is written two different ways (Algorithm 1 vs. the inline equation, superscripts swapped). The released code would settle which was run; we followed Algorithm 1.
- **Metric assumes GICP-like behaviour.** Point importance is computed with a GICP residual and assumed to transfer to A-LOAM's feature matching and hdl's NDT. The results support the assumption, but the Hessian an attacker computes is not the victim's exact one.
- **Thresholds are hand-set.** n = 72, the ±40° reach, d_th = 8 and the 10-15 m standoff come from the specific laser; another device needs them re-tuned.
- **Defences are discussed, not tested.** Pulse-signature LiDAR and IMU fusion are named as countermeasures but not evaluated.

## Questions you might have

**Q. Why does a random laser fail when a targeted one works?**
Because localization is deliberately robust to partial occlusion: lose a random slice of the scan and the remaining geometry still fixes the pose. To move the pose you must corrupt the particular points that constrain its weakest direction, and those are a small, specific set. SMVS finds them; random spraying mostly hits points that do not matter, which is why prior random attacks barely moved x/y (Table II, ≈1 m vs. 11-14 m).

**Q. How can one attacker break three different algorithms without knowing which is running?**
Because all three solve the same kind of problem (align local geometry) and therefore share the same degenerate directions in a given scene. SMVS measures a property of the *scene geometry* through a representative (GICP) Hessian, and that property predicts failure for ICP, feature and NDT methods alike (Table I). The attacker exploits the scene, not the code.

**Q. Is SMVS just SLAM degeneracy analysis under a new name?**
It is built on the same object, the smallest eigenvalue/eigenvector of the scan-matching Hessian, which degeneracy detection already uses to flag unreliable directions. SMVS adds two things: a per-point score for which points brace that weak direction, and a per-frame score for whether those points sit in one laser-reachable wedge. The second is attack-specific; the first is close to existing observability work.

**Q. What is the difference between point-wise and frame-wise SMVS, in one line each?**
Point-wise: *which points* matter most to the shaky pose direction. Frame-wise: *which moment on the route* has those points bunched where one laser can hit them. You need both: important points that are scattered all around (Figure 5 left) are safe from a single spoofer.

**Q. If I defend a car, what does this tell me to do?**
Three things. Run SMVS over your operating sites and treat any stretch above −1000 as high-risk (the paper's own advice). Fuse IMU and GNSS so a corrupted LiDAR direction is cross-checked by dead reckoning. And keep a denoising front-end, since the salt-and-pepper variant did more damage when the noise was left in.

**Q. Would AVM or camera-based localization be safer?**
Against *this* laser, partly: the attack overwrites LiDAR returns specifically. But the deeper lesson is geometric degeneracy, not the sensor. A camera or AVM system in the same open, one-sided scene has its own weak directions (few features, repeated texture). The safe answer is redundancy across sensors whose weak directions do not coincide, not swapping one single sensor for another.

## Practical lens

**Where it fits a parking stack.** This is a direct stress test of the localization layer that AVP and robust SLAM depend on. The SMVS Hessian analysis is the same observability math used to detect degeneracy in LiDAR SLAM, so it plugs straight into an online "is my pose trustworthy right now?" monitor, attack or no attack. A parking garage is close to Figure 5's vulnerable case: long repeated pillar rows give one-sided, low-information geometry, so a garage would likely score as vulnerable even without an adversary.

**What would break on a real car.** Indoor parking cars often lean toward LiDAR plus AVM, and the AVM path is where this bites. AVM-based localization in a garage sees repetitive painted lines and identical pillars, the exact degenerate geometry SMVS rewards; it would not take a laser, just a bad aisle, to push the pose along the weak (aisle) direction. If a car runs LiDAR-only indoors, SLAMSpoof says a single reflective surface in the wrong spot is enough to make localization unreliable. AVM SLAM with weighted GICP (Sensors 2023) is a natural place to test whether the AVM channel holds when the LiDAR direction degenerates.

**What you could try in a week.** Port the released SMVS code to your own garage logs and compute frame-wise SMVS along a recorded AVP route. No laser needed: just flag the frames that score above −1000 and check them against where the localizer's covariance actually spikes. If SMVS predicts the localizer's own degeneracy hot-spots, you have a free, principled "low-confidence zone" detector that tells the planner to slow down or lean on wheel odometry exactly where LiDAR/AVM thins out.

**Paper opportunity.** The paper attacks; the defence side is wide open. A "SMVS-driven adaptive sensor-weighting" scheme, down-weighting LiDAR and up-weighting IMU/wheel odometry/AVM precisely in high-SMVS frames, is a clean robust-localization contribution, and it connects AVM-GICP SLAM to a real safety story. Measuring, not just asserting, how much IMU/GNSS fusion reduces SMVS-predicted error is a second open question the authors leave on the table.

## Key terms

- **Scan matching**: estimating the vehicle's pose by aligning the current LiDAR scan to a map or previous scans.
- **LiDAR spoofing (injection / removal)**: a laser that adds fake points to, or erases real points from, the victim's scan.
- **Hessian (in scan matching)**: the 6×6 matrix whose eigenvalues say how well each pose direction is constrained; a near-zero eigenvalue means a degenerate, unconstrained direction.
- **Degeneracy**: geometry that fails to pin down the pose in some direction (a straight tunnel along its axis).
- **Point-wise SMVS**: a per-point score for how strongly a point braces the frame's weakest-constrained pose direction.
- **Frame-wise SMVS**: a per-frame score for whether the high-scoring points fall inside one laser's angular reach.
- **APE / RPE**: absolute pose error over the whole trajectory / relative pose error over a short segment.
- **Spoofer-in-environment threat model**: the attacker places a device at the roadside on the victim's known route but never touches the vehicle.
