> **TL;DR** The authors take the simplest odometry there is, wheel-encoder distance plus a yaw gyroscope integrated step by step (they call it OG odometry), and benchmark it against state-of-the-art radar and lidar odometry. On the public Boreas leaderboard it ranks first with 0.20% translation drift, against 0.26% for the best radar method, while running in under 1 ms per frame. It only falls behind when the car really slides: in handbrake drifts on snow its error grows to 1–2%, while radar and lidar stay near 0.1–0.3%. Their conclusion: for normal driving, odometry is close to solved, and research effort should move to slip detection, localization in prior maps, and harder datasets.

| At a glance | |
|---|---|
| **Task** | Planar (SE(2)) ego-motion estimation for a car, i.e. odometry without a map |
| **Input → output** | Rear-wheel encoder ticks + yaw-rate gyroscope → 2D position and heading over time |
| **Core idea** | No new method: show that naive wheel + gyro integration, with a good wheel-radius calibration and gyro-bias handling, already matches radar and lidar odometry |
| **Tested on** | Boreas leaderboard (13 test sequences, one year of weather) and 15 new February 2025 sequences in Toronto, including deliberate handbrake drifts in a snowstorm |
| **Headline result** | 0.20% / 0.03°/100 m on Boreas (first place; next best 0.26% / 0.05°/100 m), at under 1 ms per frame versus 110–201 ms for the baselines |
| **Code** | Not released. The authors plan to release the new slip dataset as future work. Short paper from the ICRA 2025 Workshop on Field Robotics |

## Why this paper

Picture a car crawling through an underground garage. There is no GNSS. The camera sees the same pillar and the same white line every eight metres. The LiDAR sees concrete walls in every direction. Every SLAM paper we read tries to squeeze a few more centimetres of accuracy out of these exteroceptive sensors (sensors that look at the outside world), usually with a heavier front end, a GPU, or a new robust loss.

Meanwhile every car already carries two sensors that do not care about pillars, lines or lighting at all: wheel encoders and a yaw-rate gyroscope. This paper asks an uncomfortable question. If you simply integrate those two signals, how far behind the fancy methods are you? The answer, on a well-known autonomous driving benchmark, is: you are not behind at all. You are in first place.

The paper is useful in three ways. It gives an honest baseline that any odometry or SLAM result on a car should be compared against. It shows exactly where that baseline breaks (wheel slip) and how large the damage is, with numbers. And its discussion section argues where SLAM research for driving should go next, which matters to anyone working across planning and robust SLAM.

Note on the venue: this is a six-page paper presented at the 2025 IEEE ICRA Workshop on Field Robotics, not a main-conference ICRA paper. It is short and opinionated, and that is part of its value.

## Before you read

- **Odometry vs. SLAM vs. localization.** Odometry estimates how the vehicle moved from one moment to the next and chains those steps together. It has no memory of places, so its error (drift) only grows. SLAM (simultaneous localization and mapping) additionally builds a map and can correct drift when it recognises a place (loop closure). Localization means finding the vehicle's pose inside a map that already exists. The paper argues that driving mostly needs the third one.
- **Proprioceptive vs. exteroceptive sensors.** Proprioceptive sensors measure the vehicle itself: wheel encoders count wheel rotation, a gyroscope measures rotation rate. Exteroceptive sensors measure the world: camera, LiDAR, radar. Proprioceptive odometry needs no data association (no matching of features between frames), so it is immune to moving cars, fog or repetitive structure. Its weakness is that it only "knows" what the wheel did, not what the car did.
- **The no-slip assumption.** A wheel encoder gives distance travelled by the car only if the tyre rolls without slipping and the car does not slide sideways. Slip comes in two flavours: longitudinal (wheel spins or locks, so wheel speed differs from car speed) and lateral or side slip (the car moves sideways while the wheel points forward, as in a drift). Any slip becomes an error the encoder can never undo.
- **Gyroscope bias.** A gyroscope reports the angular rate plus a small, slowly changing offset called the bias. Integrating the rate to get heading also integrates the bias, so an uncorrected bias of only 0.01°/s becomes 1° of heading error after 100 s, and a heading error turns every metre driven afterwards into a sideways position error.
- **The KITTI odometry metric.** The standard way to score odometry on cars. Take many sub-segments of the trajectory with lengths 100, 200, …, 800 m. For each one, align the estimate and the ground truth at the segment start and measure the end-point error. Translation error is that error divided by segment length, in %. Rotation error is the heading error per distance, in degrees per 100 m. So 0.20% means 20 cm of drift per 100 m driven.

## The problem

Odometry for cars has become a race on benchmarks such as KITTI and Boreas, and the methods have grown more complex with each round. The paper's related-work section sorts radar and lidar odometry roughly as follows.

| Approach | How it works | Where it hurts |
|---|---|---|
| Feature-based radar odometry (CFEAR, STEAM-RIO, Radar-DG) | Extract a point cloud from the radar image, register it to the previous scans with ICP in a sliding window | Data association: wrong point matches, especially on moving vehicles, need robust losses |
| Direct radar odometry (DRO) | Register the raw radar intensity against a local map, with a continuous-time trajectory | Still struggles when most of the radar return comes from moving cars; needs a GPU here |
| Lidar(-inertial) odometry (continuous-time ICP) | Register 3D lidar scans with a motion prior and gyro/IMU help | Most accurate, but the heaviest; lidar degrades in heavy rain, snow and dust |
| Wheel + gyro dead reckoning (OG) | Integrate wheel distance and yaw rate | Breaks when the wheels slip; widely assumed to be "a thing of the past" or "unreliable" |

Two facts make the comparison overdue. First, almost no public driving dataset records both a wheel encoder and an IMU, so the simplest baseline has rarely been measured. Boreas is the exception. Second, on the Boreas leaderboard the competition rules allowed encoder data, yet none of the listed methods used it.

The second problem the paper raises is about benchmarks themselves. No large public driving dataset contains trajectories that violate the no-slip assumption, so the one condition where wheel odometry fails is never tested. A benchmark that a wheel and a gyro can already solve does not measure progress on hard state estimation.

## Key idea

There is no new algorithm. The contribution is an experiment and an argument.

1. Implement the most naive planar odometry possible: rear-wheel distance from encoder ticks, heading from a yaw gyroscope, integrated along circular arcs.
2. Do the two boring things carefully: calibrate the wheel radius precisely, and remove the gyro bias whenever the car stands still.
3. Benchmark it fairly against the best radar odometry, and one lidar method, on public data and on new data that deliberately breaks its key assumption (handbrake drifts in a snowstorm).
4. Draw the conclusion: in nominal driving it is already state of the art; only real slip separates it from the exteroceptive methods.

**An analogy.** Think of a hiker with a step counter and a compass versus a hiker with a laser rangefinder who maps every rock. On a dry trail the step counter plus compass ends up in nearly the same place, for no effort. Only on ice, when the hiker slides without taking steps, does the rangefinder clearly win. The paper says the field has spent years improving the rangefinder on dry trails.

| | The usual odometry paper | This paper |
|---|---|---|
| Question | How do we get more accurate with lidar or radar? | Does the simplest proprioceptive baseline already do the job? |
| Sensors | Lidar or radar, often plus IMU | One wheel encoder and one yaw gyroscope |
| Compute | 100–200 ms per frame on CPU, or a GPU | Under 1 ms per frame in "naive Python" |
| Test data | Nominal driving, possibly in bad weather | Nominal driving, plus deliberate slip and drift |
| Takeaway | A new method | Move research toward slip detection, localization in prior maps, and harder datasets |

## How it works

The whole method fits in five equations and two practical tricks.

```flow
1. Calibrate once | Fit the wheel radius and the wheel-to-GNSS/INS extrinsics by least squares on RTK-GNSS/INS velocities.
2. Read the sensors | Encoder count c_i on a non-steered rear wheel and yaw rate ω_i from a gyroscope at the same timestamps.
3. Remove gyro bias | Average 2 s of gyro data while the encoder shows no motion, then track slow drift with a low-pass filter.
4. Ticks to distance | d_i = 2πr/N · (c_(i+1) − c_i) gives the distance the wheel centre rolled.
5. Heading change | Δθ is the trapezoidal integral of the two yaw-rate samples over the time step.
6. Arc step | Move d_i along a circular arc that turns by Δθ, rotate it into the world frame, add it to the pose.
```

![Figure 1, panel (a). The data the authors collected for this paper: the Boreas test car photographed several times during one deliberate drift on a snow-covered campus lot. This is the kind of motion the wheel encoder cannot see. (From the paper.)](fig1.jpg)

### Step 1: Calibrate once

**What goes in.** Recorded drives where an independent RTK-GNSS/INS (a high-grade satellite plus inertial navigation unit) gives ground-truth velocities in the body frame: linear velocity v_GT and yaw rate ω_GT at each time t_i. And the encoder distances d_i from the same drives.

**Why it matters.** The paper puts it bluntly: the accuracy of OG odometry is linearly tied to the accuracy of the wheel radius r. Every distance the encoder reports is proportional to r, so a radius that is 1% too large makes every distance, and therefore the translation error, about 1% worse. To land at 0.20% drift, the effective radius must be right to roughly a part in a thousand. For a wheel of 0.35 m (toy number, the paper does not give r), that is under half a millimetre. Nobody gets that from a tyre catalogue; it has to be estimated from data.

**What happens.** From the encoder, the wheel's body-frame velocity is ṽ_w = [d_i / (t_(i+1) − t_i), 0]ᵀ: forward speed, zero sideways speed (this is the no-slip assumption written down). The wheel sits somewhere else on the car than the GNSS/INS reference point, so its velocity is not the same vector. The rigid-body relation is

```
ṽ_GT = R_w^GT · ṽ_w + [ 0  −ω_GT ; ω_GT  0 ] · p_w^GT          (Eq. 6)
```

- `R_w^GT` is the rotation from the wheel frame to the GNSS/INS frame, and `p_w^GT` the position of the wheel centre in that frame. Together they are the extrinsic calibration.
- The second term is the lever-arm effect: when the car turns at rate ω, two points on the same rigid body move at different velocities, and the difference is ω times their offset, rotated by 90°.

In words: "if I know where the wheel is mounted and how fast the car turns, I can predict what the GNSS/INS should have measured from what the encoder measured." The unknowns are then fitted by non-linear least squares over all time steps:

```
r*, p_w^GT*, R_w^GT* = argmin over (r, p_w^GT, R_w^GT) of  Σ_i ‖ v_GT(t_i) − ṽ_GT(t_i) ‖²          (Eq. 7)
```

r enters through d_i, so the optimiser stretches or shrinks the wheel until the predicted velocities match the measured ones best. The extrinsics are estimated rather than taken from a CAD drawing, and the paper notes they are needed anyway for evaluation, because the ground truth describes the GNSS/INS pose, not the wheel centre.

**The settings the paper uses.** Two calibration sets, to test how stale a calibration can be:

- **OG21**: the 14 public Boreas sequences that have ground truth, recorded December 2020 to November 2021. These parameters are also the ones used on the Boreas leaderboard.
- **OG24**: 6 sequences recorded in December 2024 in suburban, highway, tunnel and skyway environments.

Both are then tested on data recorded in February 2025, so OG21 is a calibration more than three years old.

### Step 2: Read the sensors

The vehicle has an encoder on a **non-steering wheel** (the back wheel of a normal car) and a heading (yaw) gyroscope. The paper assumes, without loss of generality, that both are synchronised and sampled at the same times t_i.

- The encoder gives a cumulative count c_i: the total number of ticks since start. N is the number of ticks per wheel revolution.
- The gyroscope gives the yaw rate ω_i in rad/s.

Why the rear wheel? On a front-steered car the rear wheels point along the car body, so the wheel-centre velocity is along the car's forward axis in normal driving. That is exactly what ṽ_w = [d, 0] assumes. A steered front wheel would add its steering angle to the model.

The estimated state is the 2D pose of the wheel centre in a world frame W: position p_W ∈ R² and heading θ_W ∈ R, both starting at zero.

### Step 3: Remove the gyroscope bias

The measured yaw rate is modelled as ω̃_i = ω_i + b_i, where b_i is a slowly varying additive bias.

The trick is a heuristic every car offers for free: **when the car is not moving, its true yaw rate is zero.** The encoder tells us when the car is still (c_i = c_(i+1)). So:

1. **Initialise** b by averaging the raw gyro readings over 2 seconds of data in which the encoder shows no motion.
2. **Update** b afterwards with a first-order low-pass filter, so it can follow the slow drift of the bias over time (temperature, ageing). The paper does not give the filter constant; our reading is that the filter is fed only during standstill, since that is when the heuristic holds.

Why it is needed. Toy numbers for illustration, not from the paper: a residual bias of 0.01°/s is a tiny number for an automotive gyro. Over a 15-minute drive (900 s) it accumulates to 9° of heading error. A 9° heading error means every 100 m driven afterwards lands about 16 m off sideways. Bias removal is the difference between "state of the art" and "useless".

The paper also notes a limitation it plans to fix: this needs the car to stop now and then. With a continuously calibrated version (Step 1 idea, using ordinary GPS), the bias could be tracked without stopping.

### Step 4: Ticks to distance

The distance travelled by the wheel centre between t_i and t_(i+1) is

```
d_i = (2πr / N) · (c_(i+1) − c_i)          (Eq. 1)
```

- `2πr` is the wheel circumference, `N` the ticks per revolution, so `2πr / N` is metres per tick.
- `c_(i+1) − c_i` is how many ticks happened in this time step.

Toy numbers, not from the paper: r = 0.35 m and N = 1,000 ticks per revolution give 2.2 mm per tick. If 50 ticks pass in a 20 ms step, the wheel rolled 0.11 m, i.e. the car drives at 5.5 m/s. With a radius that is 3 mm too large (0.353 m), the same 50 ticks read as 0.111 m: a 0.9% distance error, which on its own is already four times the leaderboard error. This is why Step 1 exists.

### Step 5: Heading change

The heading change over the step is the trapezoidal integral of the bias-corrected yaw rate:

```
Δθ = (ω_i + ω_(i+1)) · (t_(i+1) − t_i) / 2          (Eq. 5)
```

In words: average the yaw rate at the start and at the end of the step, multiply by the step duration. Toy example: ω_i = 0.10 rad/s, ω_(i+1) = 0.12 rad/s, Δt = 0.02 s gives Δθ = 0.0022 rad (0.126°).

Note what is **not** used: steering angle, a vehicle model, or the difference between left and right wheel speeds (differential odometry). Heading comes only from the gyro. This matters in the results: when the car slides, the gyro still measures the true rotation of the body, so heading stays good even when distance goes wrong.

### Step 6: The arc step

Now combine distance and heading change into a pose update. The paper assumes the wheel moves along a circular arc during the step: constant turn rate, constant speed. The displacement in the wheel's own frame at the start of the step is

```
Δp = [ d_i ; 0 ]                                     if Δθ ≈ 0
Δp = (d_i / Δθ) · [ sin(Δθ) ; 1 − cos(Δθ) ]          otherwise          (Eq. 4)
```

- `d_i / Δθ` is the arc radius (distance divided by angle turned).
- `[sin Δθ, 1 − cos Δθ]` is where you end up on a unit circle after turning Δθ: mostly forward, a little sideways toward the inside of the turn.
- The straight-line case avoids dividing by zero.

Then rotate into the world frame and accumulate:

```
p_W(t_(i+1)) = p_W(t_i) + R(θ_W(t_i)) · Δp          (Eq. 2, see note)
θ_W(t_(i+1)) = θ_W(t_i) + Δθ                          (Eq. 3)
```

where R(θ) is the 2×2 rotation matrix [cos θ, −sin θ; sin θ, cos θ].

**A note on Eq. 2.** As printed in the paper, Eq. 2 reads p_W(t_(i+1)) = R(θ_W(t_i)) · Δp, without the previous position. That would reset the position to a single step every time, so it is clearly a typo; the intended update adds the rotated step to the previous position, as written above and as the text ("the odometry process") implies.

Toy example of why the arc matters, not from the paper. Take a large step to make the effect visible: d = 1.0 m and Δθ = 0.1 rad (5.7°). The arc model gives Δp = 10 · [sin 0.1, 1 − cos 0.1] = [0.998, 0.050] m. A naive "go straight, then turn" model would give [1.0, 0] m, 5 cm off sideways in a single metre. At real sensor rates the steps are much smaller and the difference shrinks, but the arc model costs nothing extra.

**Run time.** That is the entire algorithm: a few multiplications, one sine and one cosine per step. The paper's "naive Python implementation" takes under 1 ms per output frame (Table V below). Because encoders and gyros sample faster than radar (4 Hz here) or lidar (10 Hz), OG poses can also be produced at a much higher rate, with essentially no lag.

## Worked example

**Part 1. Three steps of OG odometry.** Toy numbers for illustration, not from the paper. The car leaves a parking bay, drives forward at 4 m/s and starts a gentle left turn. Calibrated r = 0.35 m and N = 1,000, so 2.2 mm per tick. Steps are 0.25 s long (large, so the numbers are readable). The gyro bias, estimated during the 2 s standstill before departure, is 0.004 rad/s and has already been subtracted.

| Step | Ticks Δc | d (m) | ω at start → end (rad/s) | Δθ (rad) | Δp in car frame (m) | Pose after step (x, y, θ) |
|---|---|---|---|---|---|---|
| 0 | | | | | | (0, 0, 0) |
| 1 | 455 | 1.00 | 0.00 → 0.00 | 0 | (1.00, 0) | (1.00, 0.00, 0.000) |
| 2 | 455 | 1.00 | 0.00 → 0.08 | 0.010 | (1.000, 0.005) | (2.00, 0.005, 0.010) |
| 3 | 455 | 1.00 | 0.08 → 0.16 | 0.030 | (1.000, 0.015) | (3.00, 0.030, 0.040) |

In step 3 the car-frame step (1.000, 0.015) is rotated by the heading at the start of the step, 0.010 rad, before being added, which adds about 1 cm of y. That is all the method does, thousands of times per drive.

Now break the assumption. In step 3 the rear wheels lock on ice for a moment and the car slides 0.3 m to the right while turning. The encoder counts only the rolling distance, so OG still adds (1.000, 0.015). The gyro still measures the true rotation, so θ stays correct. The 0.3 m sideways slide is simply missing, forever. No later measurement can bring it back, because nothing in the method looks outside the car.

**Part 2. A real drift sequence from the paper.** Figure 3 shows one of the Campus drift sequences: two loops between two parking lots, with the colour giving the slip magnitude.

![Figure 3. Slip magnitude along one Campus drift sequence, defined as the difference between the encoder's forward velocity and the ground-truth GNSS/INS velocity at the wheel. Top: the whole route is dark blue (almost no slip) except at the tight turns. Bottom: zooms of the two turnaround areas, where yellow and red mark slips of 3–7 m/s during handbrake turns. (From the paper.)](fig4.jpg)

The slip is concentrated in a few seconds at the two turnaround points (Zoom A on the left of the route, Zoom B on the right). Everywhere else the car drives normally. Figure 1 (b) and (c) show what that does to the whole trajectory.

![Figure 1, panels (b) and (c). OG estimate (blue) against ground truth (red dotted) on the campus loop, starting at the black square. (b) A no-slip run: the two curves are indistinguishable at this scale. (c) A high-slip (Campus drift) run: every drift at a turnaround shifts the rest of the blue loop, so the repeated loops fan out by tens of metres. (From the paper.)](fig2.jpg)

In panel (c) notice that the blue loops keep their shape. Each drift adds a sudden offset, and from then on the estimate is the right shape in the wrong place. Figure 4 shows the same thing over time, for a normal campus run on the left and the Campus drift 4 run on the right.

![Figure 4, left half. Campus no-slip 1. Top: wheel lateral velocity; the ground truth (blue) wiggles within about ±0.5 m/s from noise and body roll, while the encoder (orange) assumes zero. Middle: forward velocity; encoder and ground truth lie on top of each other. Bottom: KITTI relative translation error for 100–400 m segments, staying below about 0.4% the whole time. (From the paper.)](fig5.jpg)

![Figure 4, right half. Campus drift 4. Top: four lateral-velocity spikes of about 1.5–4 m/s in the ground truth, one per handbrake drift, which the encoder cannot see. Middle: during each drift the encoder's forward speed (orange) drops sharply, in places close to zero, while the car keeps moving. Bottom: each drift makes the relative error jump, to about 17% for 100 m segments around 250 s, and the error stays high until the affected segments have passed. (From the paper.)](fig6.jpg)

Two details are worth seeing in that middle panel (our reading). Pulling the handbrake locks the rear wheels, and the method puts the encoder on a non-steered (rear) wheel, so during a drift the encoder reports far less distance than the car covers. And the slide itself is sideways, which the encoder cannot measure at all. Both errors land in the same few seconds.

Reading the two plots side by side (values read off the plot):

| | Campus no-slip 1 (left) | Campus drift 4 (right) |
|---|---|---|
| Lateral velocity, ground truth | Noise within ±0.5 m/s | Four spikes of roughly 1.5, 3, 4 and 3 m/s |
| Forward velocity, encoder vs. truth | Overlapping | Overlapping except sharp encoder dips during drifts |
| Relative error, 100 m segments | Mostly 0.05–0.4% | Jumps to about 8%, 13% and 17%, plus a fourth jump partly hidden by the legend |
| Sequence average (Table IV) | Campus no-slip average 0.18% | 1.95% |

The shape of the error curve is the lesson. The error is not a slow, growing drift. It is a step: each drift injects a fixed position error, and every segment that contains that moment inherits it. Between drifts the method is as good as before.

## Results

**Setup.** Two experiments. (A) The public Boreas leaderboard: 44 sequences recorded over a year on one route in Toronto with a 3D lidar, a 2D spinning radar, a camera and an RTK-GNSS/INS/encoder ground-truth system. 13 sequences have hidden ground truth and form the test set; they span sunny days to heavy snowfall, but no significant slip. (B) 15 new sequences recorded in February 2025 with the same car, specifically to break the no-slip assumption. All errors are KITTI metrics: translation error in % and rotation error in °/100 m.

### A. Boreas leaderboard (nominal conditions)

| Method | Translation error (%) | Rotation error (°/100 m) |
|---|---|---|
| **OG odometry** | **0.20** | **0.03** |
| DRO-G | 0.26 | 0.05 |
| CFEAR++ | 0.51 | 0.14 |
| CFEAR | 0.61 | 0.21 |
| STEAM-RIO++ | 0.62 | 0.18 |

The baselines are the four best radar pipelines on the leaderboard. All except DRO-G extract a point cloud from the radar and run ICP scan registration in a sliding window; DRO-G registers raw radar intensity against a local map. All except CFEAR use the IMU of the ground-truth INS.

Per sequence (paper Table II), the OG errors are:

| Sequence | Weather (from the table's icons) | Trans. % / Rot. °/100 m |
|---|---|---|
| 2020-12-04-14-00 | Overcast, snow coverage | 0.24 / 0.05 |
| 2021-01-26-10-59 | Snowing, high snow coverage | 0.37 / 0.01 |
| 2021-02-09-12-55 | Snow coverage | 0.20 / 0.02 |
| 2021-03-09-14-23 | Sun | 0.14 / 0.02 |
| 2021-04-22-15-00 | Snowing | 0.12 / 0.02 |
| 2021-06-29-18-53 | Rain | 0.11 / 0.02 |
| 2021-06-29-20-43 | Dusk | 0.13 / 0.02 |
| 2021-09-08-21-00 | Night | 0.14 / 0.02 |
| 2021-09-09-15-28 | Sun | 0.34 / 0.06 |
| 2021-10-05-15-35 | Overcast | 0.14 / 0.03 |
| 2021-10-26-12-35 | Rain | 0.13 / 0.02 |
| 2021-11-06-18-55 | Night | 0.26 / 0.05 |
| 2021-11-28-09-18 | Snowing, high snow coverage | 0.32 / 0.04 |

### B. New data with deliberate slip

The new sequences use the Boreas car with three changes: radar firmware that allows Doppler velocity, a stand-alone 6-DoF IMU (Silicon Sensing DMU41) not coupled to the GNSS/INS, and ground truth generated **without** the wheel encoder. That last change removes the possible bias in experiment A.

- **Suburbs no-slip**: 3 sequences on the Boreas route in good road conditions, about 7.9 km and 15 minutes each.
- **Suburbs slip**: 2 sequences on the same route during a snowstorm. The first has no voluntary slip; the second has a handbrake-induced slip in a curve near the start.
- **Campus no-slip**: 5 sequences, each driving a loop between two parking lots twice, about 7 minutes and 2.7 km.
- **Campus drift**: 5 sequences of the same loop in a snowstorm, pulling the handbrake in sharp turns and holding the slide for increasing durations, with slip up to 7 m/s.

![Figure 2. Front-camera views of the new data. Left column: no-slip runs on clear roads. Right column: the slip and drift runs during the snowstorm, at the same places (two suburban poses and the campus). (From the paper.)](fig3.jpg)

Baselines: **Radar-DG** (the best method of an earlier study by the same group: ICP on extracted radar points, a Gaussian-process continuous-time trajectory, gyro preintegration and Doppler velocity), **DRO-G** (direct radar odometry with gyro), and **Lidar-G** (continuous-time ICP on lidar with gyro constraints).

**Average errors per sequence type** (paper Table III; translation % / rotation °/100 m). The table is split in two to fit a phone.

| Sequence type (length; avg / max speed) | Radar-DG | DRO-G | Lidar-G |
|---|---|---|---|
| Suburbs no-slip (3 × 7.9 km; 6.9 / 16.3 m/s) | 0.32 / 0.04 | 0.18 / 0.02 | **0.15** / 0.05 |
| Suburbs slip (2 × 7.9 km; 6.8 / 16.3 m/s) | 0.30 / 0.04 | 0.24 / 0.03 | **0.12** / 0.04 |
| Campus no-slip (5 × 2.7 km; 6.4 / 12.2 m/s) | 0.21 / 0.04 | 0.17 / 0.05 | **0.11** / 0.03 |
| Campus drift (5 × 2.7 km; 6.2 / 10.9 m/s) | 0.21 / 0.05 | 0.16 / 0.04 | **0.13** / 0.02 |

| Sequence type | OG21 (2021 calibration) | OG24 (2024 calibration) |
|---|---|---|
| Suburbs no-slip | 0.30 / 0.03 | 0.24 / 0.03 |
| Suburbs slip | 0.44 / 0.07 | 0.50 / 0.07 |
| Campus no-slip | 0.20 / 0.06 | 0.18 / 0.06 |
| Campus drift | 1.00 / 0.07 | 1.03 / 0.07 |

**Per sequence, with the measured slip** (paper Table IV). RMS side slip and RMS forward slip are in m/s; errors as above.

| Sequence | RMS side slip | RMS forward slip | OG24 |
|---|---|---|---|
| Suburbs no-slip avg. | 0.060 | 0.047 | 0.24 / 0.03 |
| Suburbs slip 1 | 0.067 | 0.054 | 0.50 / 0.09 |
| Suburbs slip 2 | 0.179 | 0.084 | 0.50 / 0.05 |
| Campus no-slip avg. | 0.101 | 0.095 | 0.18 / 0.06 |
| Campus drift 1 | 0.108 | 0.104 | 0.28 / 0.05 |
| Campus drift 2 | 0.222 | 0.173 | 0.50 / 0.05 |
| Campus drift 3 | 0.422 | 0.218 | 1.09 / 0.15 |
| Campus drift 4 | 0.652 | 0.437 | 1.95 / 0.04 |
| Campus drift 5 | 0.520 | 0.325 | 1.32 / 0.06 |

| Sequence | Radar-DG | DRO-G | Lidar-G |
|---|---|---|---|
| Suburbs no-slip avg. | 0.32 / 0.04 | 0.18 / 0.02 | 0.15 / 0.05 |
| Suburbs slip 1 | 0.27 / 0.04 | 0.18 / 0.02 | 0.11 / 0.04 |
| Suburbs slip 2 | 0.32 / 0.04 | 0.30 / 0.05 | 0.13 / 0.04 |
| Campus no-slip avg. | 0.21 / 0.04 | 0.17 / 0.05 | 0.11 / 0.03 |
| Campus drift 1 | 0.21 / 0.04 | 0.17 / 0.03 | 0.11 / 0.02 |
| Campus drift 2 | 0.17 / 0.03 | 0.16 / 0.04 | 0.11 / 0.02 |
| Campus drift 3 | 0.19 / 0.04 | 0.17 / 0.05 | 0.13 / 0.02 |
| Campus drift 4 | 0.22 / 0.05 | 0.17 / 0.04 | 0.16 / 0.02 |
| Campus drift 5 | 0.27 / 0.08 | 0.15 / 0.07 | 0.14 / 0.02 |

![Figure 5. Slip along the route for one Suburbs no-slip run (blue) and Suburbs slip 1 (red), over normalised distance. Top: lateral slip, nearly identical for both (RMSE 0.065 vs 0.067 m/s). Bottom: longitudinal slip, slightly higher in the snowstorm (0.045 vs 0.054 m/s); the extra spikes sit in the "thick snow" stretches marked below the axis, not in the "slush" stretches. (From the paper.)](fig7.jpg)

**Computation per frame** (paper Table V). DRO-G runs on an Nvidia RTX 5000 (Mobile) GPU; all others on a single core of an Intel i7-12800H CPU.

| Method | Data span per frame | Execution time |
|---|---|---|
| Radar-DG | 250 ms | 110 ms |
| DRO-G | 250 ms (GPU) | 115 ms |
| OG | 250 ms (output at radar rate) | < 1 ms |
| Lidar-G | 100 ms | 201 ms |

How to read these numbers:

- **On Boreas, OG is first by a clear margin**: 0.20% vs 0.26% for DRO-G and 0.51–0.62% for the ICP-based radar pipelines. The authors flag a possible positive bias: the Boreas ground truth weakly uses the wheel encoder. They also point out that the other methods use the INS's own IMU, which biases them too.
- **On the new, unbiased data, "on par" is the honest word, not "better".** In the no-slip runs OG24 (0.24%, 0.18%) beats Radar-DG (0.32%, 0.21%) but trails DRO-G (0.18%, 0.17%) and Lidar-G (0.15%, 0.11%). The abstract's "outperform state-of-the-art radar-inertial odometry in most scenarios" rests mainly on the leaderboard and on Radar-DG; the conclusion itself says more carefully that OG "outperforms some of the exteroceptive baselines".
- **Slip hurts translation, not rotation.** OG's rotation error stays at 0.03–0.09°/100 m in every run except Campus drift 3 (0.15), while translation grows from 0.18% to as much as 1.95%. Our reading: the gyro measures the body's true rotation regardless of slip; only the distance and "no sideways motion" assumptions break.
- **Error tracks slip.** Across the five Campus drift runs, OG24 translation error rises with RMS side slip: 0.28% at 0.108 m/s, 0.50% at 0.222, 1.09% at 0.422, and 1.32% and 1.95% for the two worst runs (0.520 and 0.652 m/s). The exteroceptive methods barely notice: DRO-G stays at 0.15–0.17%.
- **Normal winter driving is mild.** Suburbs slip 1, a normal drive in a snowstorm, doubles OG's error to 0.50%, which is still about equal to CFEAR++ (0.51%) on the Boreas leaderboard. Figure 5 explains why: lateral slip is nearly unchanged (2 mm/s RMSE difference), and longitudinal slip differs by almost 1 cm/s, about 0.14% of the 6.8 m/s average speed, the same order as the extra odometry error. The extra slip comes from thick-snow stretches, not slush.
- **An intentional slip near the start does not matter much.** Suburbs slip 2 (handbrake in a curve) ends at the same 0.50% as Suburbs slip 1.
- **Old calibration is fine.** The three-year-old OG21 parameters lose only a little in nominal conditions (0.30% vs 0.24% in suburbs, 0.20% vs 0.18% on campus), and in the slip runs OG21 is even slightly better (0.44% vs 0.50%). The authors read this as: no regular recalibration needed for fleet use.
- **Speed.** OG needs under 1 ms per frame. Radar methods need 110–115 ms per 250 ms frame; Lidar-G needs 201 ms per 100 ms frame, so it would not keep up in real time on that single core (our reading of Table V). The abstract's "three orders of magnitude" for lidar vs OG is consistent with the table, which only bounds OG at "< 1 ms".

Two small inconsistencies in the paper. Table II's title spells the dataset "Boeras". And the text says Fig. 3 shows that longitudinal slip differs mainly in specific route segments, but that is what Fig. 5 shows (Fig. 3 is the Campus drift slip map). Figure 5's caption calls the plotted runs the "best" Suburbs no-slip and slip sequences, while the text calls them the "first"; the slip-run numbers (0.067 and 0.054 m/s) match Suburbs slip 1 in Table IV.

## Limitations

What the authors say themselves:

- **Slip is the method's one big weakness**, and in the Campus drift runs OG is clearly the worst method. Any slip is an unrecoverable error.
- The Boreas result **may be slightly biased** in OG's favour, because the ground truth weakly uses the encoder.
- The ground-truth lateral velocity is noisy and body roll is not modelled, so even no-slip runs show nonzero side slip.
- General odometry remains relevant where wheels are not available (drones, handheld devices) or slip is large (off-road).

What we notice:

- **Planar only.** OG is SE(2). Ramps, multi-storey garages and road banking are outside the model. On a slope the encoder measures distance along the ramp, not its horizontal projection, and nothing estimates height. The authors list a 3D version with a three-axis gyro as future work.
- **One car, one city.** All data comes from one all-wheel-drive SUV in Toronto. The authors argue an AWD car should slip more than a front-wheel-drive one, since engine torque reaches the encoder wheel, which makes their test conservative. But tyre type, encoder resolution and gyro grade are not reported, so we cannot tell how much of the result depends on high-grade hardware. The paper never states r, N, the gyro model used for OG, or the sensor rates.
- **Calibration needs RTK-GNSS/INS ground truth**, which most deployments do not have. The authors suggest that consumer GPS could do it continuously, but do not test it.
- **Bias estimation needs standstills.** A long highway drive without stops would rely on the low-pass filter's old estimate.
- **Low speed and reversing are not studied.** The average speeds are 6–7 m/s. Parking manoeuvres, full-lock turns (where tyres scrub sideways) and frequent direction changes are not in the data.
- **Odometry only.** The comparison is about drift over 100–800 m segments. Nothing here says how OG behaves as a motion prior inside a SLAM system, or for loop closure and relocalization.
- **Small sample.** Two Suburbs slip runs and five drift runs; there are no error bars or repeated trials.

## Questions you might have

**Q. If wheel odometry is this good, why did the field move to lidar and radar?**
Partly because most public driving datasets (KITTI and many others) do not include both an encoder and an IMU, so the baseline was simply not available to benchmark. Partly because the slip failure is real and visible, which earned wheel odometry a reputation as "unreliable". And exteroceptive sensors are needed anyway for mapping and localization, so improving their odometry looked like free progress. The paper's point is that, on the benchmarks people actually use, that progress is no longer measurable against the simplest baseline.

**Q. Isn't the Boreas result unfair, since the ground truth partly uses the encoder?**
That is why the authors recorded new data with ground truth built without the encoder. On that data OG is still within the range of the radar methods in nominal driving (0.18–0.24% vs 0.17–0.32%), but it is no longer clearly first: DRO-G and Lidar-G are better. So "state of the art" holds in the sense of "same league", which is still the surprising result.

**Q. Why does the rotation error stay small even in drifts?**
Heading comes only from the gyroscope, which measures the true rotation rate of the car body whatever the tyres do. Slip violates the translation model (distance equals wheel rotation, zero sideways velocity), not the rotation model. In the drift runs the gyro keeps OG's rotation error at 0.04–0.06°/100 m in four of five runs (Campus drift 3 is the exception at 0.15), about as low as the radar methods.

**Q. Would a car's built-in wheel-speed sensors and yaw-rate sensor be enough?**
The paper uses the Boreas platform's encoder and a gyroscope it does not fully specify, so it does not answer this. The method needs signed distance (direction of travel), enough resolution at low speed, and a yaw rate with a stable bias. Production ABS wheel-speed and ESC yaw-rate signals are designed for vehicle dynamics control, not odometry; whether they reach 0.2% is an open question that a week of logging would answer. This is our reading, not the paper's.

**Q. What exactly would I need to run this myself?**
A wheel encoder on a non-steered wheel, a yaw gyroscope, synchronised timestamps, and one calibration drive with a reference (RTK-GNSS/INS) to fit the wheel radius and the mounting offset by least squares (Eq. 7). The integration itself is about twenty lines of code. The paper's results also show that the calibration can be years old in nominal conditions.

**Q. Does this mean SLAM research for cars is pointless?**
No, and the paper does not say that. It says odometry in nominal driving is no longer the bottleneck. The open problems it names are slip detection (knowing when the wheels lie, cheaply), localization in a prior map, multi-session localization, and updating maps when the world changes. It also calls for datasets with off-nominal driving, because current benchmarks cannot reveal progress on those.

**Q. How would slip detection work?**
The paper only sketches it as future work: add a three-axis accelerometer to the gyroscope and compare the acceleration implied by the wheels with the measured one. A sideways acceleration that the wheel model cannot explain, or a wheel speed that changes faster than the measured deceleration, signals slip. Our reading: an exteroceptive odometry running at low rate could also serve as the check, and OG would be trusted only when the two agree.

## Practical lens

**Where it fits a parking stack.** Automated parking is the setting this paper does not test but helps the most: low-speed driving in GNSS-denied indoor garages with repetitive pillars and parking lines, where camera and LiDAR registration are at their weakest and wheels slip very little. In a repetitive scene any registration-based method, including AVM visual SLAM like weighted GICP (Sensors 2023), risks locking onto the wrong line or pillar. An OG estimate is the natural motion prior and sanity check for that registration: it is independent of the scene, nearly free to compute, and, if the paper's numbers carry over, good to a few tenths of a percent. On the planning side, a planner such as TargetTree-RRT\* or LA3T\* replans from the current pose, and the tracking controller below it wants a smooth pose at control rate between SLAM updates; OG delivers that at sensor rate.

**What would break on a real car.**

- **Parking manoeuvres are not the paper's driving.** Full-lock steering, frequent forward/reverse switches and very low speed mean tyre scrub, few encoder ticks per step, and a need for a correctly signed distance. None of this is tested.
- **Ramps and multiple levels.** Garage ramps break the SE(2) model, and planar OG cannot tell which floor the car is on.
- **Calibration without RTK.** The paper fits r with RTK-GNSS/INS ground truth. Indoors there is none, so calibrate outdoors once, or fit r against the SLAM trajectory over a long loop; tyre pressure and load also change r.
- **Sensor access.** Whether a given car exposes raw encoder ticks and a yaw-rate signal with a known timestamp is something to check; this page does not assume it.
- **Wet or painted garage floors.** Epoxy floors and painted lines can be slippery when wet; any slip becomes permanent error, exactly as in the drift runs.

**What you could try in a week.** Log wheel ticks (or wheel speeds) and yaw rate together with the usual sensors on a few laps of an outdoor parking lot and one indoor garage, including real parking manoeuvres. Fit r and the bias as in Steps 1 and 3, run OG (twenty lines of Python), and compute KITTI-style drift per 100 m against the best available SLAM trajectory. Then score separately the cruising segments and the parking manoeuvres. If OG is within a factor of two of the SLAM in the garage, it becomes the default motion prior; if the manoeuvre segments are much worse, that tells you exactly where slip or scrub matters.

**Paper opportunity.** A garage-specific version of this paper's question: "Do we still need visual odometry for automated valet parking?" Benchmark OG against AVM visual SLAM and LiDAR odometry in multi-level garages, including ramps and full parking manoeuvres, and release the data, which the paper explicitly calls for. A stronger follow-up is a cheap slip and scrub detector for parking, combining OG with AVM-based registration: trust OG by default, switch to the exteroceptive estimate when the two disagree. That links narrow-space parking planning (which needs a reliable pose) with robust SLAM.

## Key terms

- **OG odometry (Odometer-Gyroscope)**: planar dead reckoning from one wheel encoder and one yaw gyroscope, integrated along circular arcs.
- **No-slip assumption**: the tyre rolls without slipping and the car does not slide sideways, so wheel rotation equals distance travelled along the heading.
- **Gyroscope bias**: a slowly varying offset added to every gyro reading; integrated, it turns into heading drift.
- **Wheel radius calibration**: estimating the effective rolling radius from data; translation accuracy scales linearly with its error.
- **Extrinsic calibration**: the position and orientation of one sensor (here the wheel centre) relative to another (the GNSS/INS).
- **KITTI odometry metric**: average end-point drift over 100–800 m sub-segments, as % of distance and °/100 m.
- **Boreas**: a multi-season autonomous driving dataset from Toronto with lidar, radar, camera, RTK-GNSS/INS and wheel encoder, with a public leaderboard.
- **Direct vs. feature-based radar odometry**: registering raw radar intensity (direct) versus registering points extracted from it with ICP (feature-based).
