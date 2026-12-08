> **TL;DR** DRO estimates how a vehicle moves from a spinning radar without extracting a single point. It slides the whole radar intensity image over a slowly updated local map and keeps the motion that overlaps best. If the radar alternates up-chirps and down-chirps, the Doppler shift between the two gives the velocity directly, even in a featureless tunnel. With a yaw gyroscope it reaches 0.26% translation error on the Boreas leaderboard (next best radar method: 0.51%), and 0.34% in tunnels where a lidar baseline gets 3.35%.

| At a glance | |
|---|---|
| **Task** | 2D (SE(2)) odometry from a spinning FMCW radar, helped by a yaw gyroscope |
| **Input → output** | One polar radar intensity image per scan (4 Hz) + gyro angular rate → the continuous pose and body velocity during that scan |
| **Core idea** | Skip feature extraction: maximise the cross-correlation between the motion- and Doppler-corrected scan and a local map, plus a second correlation between up-chirp and down-chirp images that makes velocity observable |
| **Tested on** | Own car dataset (16 sequences, about 121 km, triangular-chirp radar), Boreas, MulRan, and 16 off-road robot sequences |
| **Headline result** | Boreas leaderboard: 0.26% / 0.05°/100 m vs 0.51% / 0.14 for CFEAR++. Tunnel: 0.34% vs 0.70% for the best radar baseline |
| **Code** | Released: https://github.com/utiasASRL/dro (Python + PyTorch, GPU) |

## Why this paper

Picture a car driving through a long road tunnel. The walls on both sides are smooth and parallel. A lidar or a radar sees exactly the same picture whether the car is 100 m or 300 m into the tunnel, so matching the current scan to the previous one cannot tell how far the car has moved forward. This is a textbook **degenerate** case, and it is the same thing that happens to a car in a long garage aisle with identical pillars.

Radar has one thing other sensors lack: it can measure speed directly through the Doppler effect. This paper builds an odometry method around that. It also throws away the usual "detect points, then match points" front end, and uses every pixel of the radar image instead.

![Figure 1. The two extremes the method is tested on. Left: the authors' car in a road tunnel, and below it the estimated (blue) and ground-truth (red dotted) paths over about 1500 m. Right: a Clearpath Warthog robot in the woods and its 65 m wide loop. In both, the two lines almost coincide. (From the paper.)](fig1.jpg)

Figure 1 shows the range of the evaluation: a tunnel with almost no usable geometry, and woods with no man-made structure at all. For a reader moving from planning into robust SLAM, the paper is useful for three reasons. It is a clean example of a direct (feature-free) method, it shows a principled way out of geometric degeneracy, and the whole estimator has only two unknowns per scan, so it is easy to understand completely.

## Before you read

Five ideas are enough.

- **Spinning FMCW radar.** The sensor rotates a narrow radio beam around the vertical axis, like a lighthouse. FMCW (frequency-modulated continuous-wave) means it does not send pulses; it sends a tone whose frequency ramps linearly (a **chirp**) and compares the echo with what it is sending now. The frequency difference tells the distance. For each beam direction (**azimuth**) it returns a reflection intensity for every **range bin** out to several hundred metres. One full turn is one scan: an image with one row per azimuth and one column per range. The radars here turn at 4 Hz (one scan every 250 ms) with 0.9° between beams, so a scan has about 2 million intensity values.
- **Doppler effect.** If the radar and a reflector approach each other, the echo comes back at a slightly higher frequency; if they separate, slightly lower. Since an FMCW radar reads distance from frequency, this frequency shift looks like a range error. The error is proportional to the **radial velocity**: the part of the relative velocity that points along the beam.
- **Direct vs. feature-based registration.** Registration means finding the motion that aligns two scans. A feature-based (indirect) method first picks points (strong returns), then matches points between scans, then minimises distances between matched points. A direct method skips the points: it moves one image over the other and scores how well the raw intensities overlap. The score used here is the **cross-correlation**: multiply the two images pixel by pixel and add everything up. Bright on bright gives a large sum.
- **Motion distortion.** One scan takes 250 ms. At 20 m/s the car moves 5 m during that time, so the first and the last beam of a scan are taken from places 5 m apart. Treating the scan as a snapshot smears the image. The fix is a **continuous-time trajectory**: a pose for every beam timestamp, not one pose per scan.
- **Gaussian process (GP) regression.** A principled way to interpolate. Given noisy samples of a signal, it predicts the value at a new location as a weighted average of the samples, where the weights come from a **kernel** that says how strongly nearby values are related. Here it is used only to fill in missing rows of an image.

Figure 2 puts the first two ideas together.

![Figure 2. Top: frequency over time for a sawtooth pattern (every chirp ramps up with slope s) and a triangular pattern (up-chirp with slope s, then down-chirp with slope −s). Bottom: what a moving radar (blue arrow = velocity) sees of a straight wall (red dashes). With sawtooth, all beams are shifted the same way, so the wall is smoothly displaced. With triangular, every other beam is shifted the opposite way, and the wall becomes a zigzag. (From the paper.)](fig2.jpg)

## The problem

Radar odometry over the last decade has mostly been feature-based. The paper lists what is wrong with each family.

| Approach | How it works | Where it fails |
|---|---|---|
| Point-based (CFEAR, CFAR or K-strongest detectors + ICP) | Keep the strongest returns on each azimuth as points, match them to earlier scans | Costly data association, parameters that need careful tuning, and most of the measured data is thrown away |
| Earlier direct methods (dense correlation, Fourier-Mellin, Fast-MbyM) | Correlate whole images, searching over sampled rotations or estimating rotation and translation separately | The search space is discretised, motion and Doppler distortion are ignored, and some need a learned pre-processing network that may not transfer to new places |
| Doppler-only velocity (DG) | Extract one radial velocity per azimuth from neighbouring up/down chirps, reject outliers with RANSAC, integrate with a gyro | Treats neighbouring beams as if they saw the same object (as the paper implies); uses no geometry, so it is less accurate where structure is rich (0.60% vs 0.18% in Suburbs) |
| Lidar ICP + gyro (CT-LG) | Continuous-time point cloud registration | Very accurate in towns, but fails in tunnels and on bridges (3.35% and 16.98% in the paper's tests) |

Two failure environments drive the paper.

- **Tunnel.** Geometry exists but is degenerate: the walls fix the sideways position and the heading, and say nothing about motion along the tunnel.
- **Skyway** (an elevated highway). For a couple of kilometres the radar sees almost nothing static except sparse lamp posts and weak returns from low side barriers. Most of what it sees is other vehicles, which move.

In both, the paper says, only Doppler information gives usable odometry.

## Key idea

Three decisions make the method.

1. **Use every pixel, and no features.** The current scan is warped by a candidate motion and laid over a local map. The better the candidate, the more bright pixels land on bright pixels. No detection threshold, no point matching.
2. **Put the physics of the sensor inside the warp.** The warp moves each beam by the pose at that beam's own timestamp (motion distortion) and shifts its ranges by the Doppler error that the candidate velocity would cause. A wrong velocity therefore produces a blurrier overlap and a lower score.
3. **Let the radar measure velocity by comparing itself with itself.** With a triangular chirp pattern, up-chirp beams are shifted outward and down-chirp beams inward (or the reverse) by an amount proportional to radial velocity. Build one image from the up-chirp beams and one from the down-chirp beams, and find the velocity that makes them line up. This needs reflectors, not distinctive shapes, so a bare tunnel wall is enough.

There is a fourth, quieter decision: **the heading is not estimated at all.** It is integrated from the gyroscope. With that, the only unknown per scan is a 2D velocity.

**An analogy.** Think of two transparencies of the same street map on a light table. A feature-based method marks the corners on each sheet and measures between the marks. A direct method just slides one sheet over the other until the lines look sharpest. Now suppose the sheet was printed by a printer whose odd and even lines are offset by an amount that grows with how fast the printer was moving. Measuring that offset tells you the speed without looking at the map content at all. That is the Doppler part.

| | Before | This paper |
|---|---|---|
| Data used | A few hundred or thousand detected points | All intensity values, zeros skipped |
| Matching | Explicit point-to-point or point-to-distribution association | None; a correlation score |
| Search | Discretised rotations and translations (earlier direct methods) | Gradient ascent on a continuous state |
| Doppler | Ignored, or one velocity per beam pair | Corrected in the warp, and used as its own objective |
| Heading | Estimated from radar | Integrated from the gyro |

## How it works

```flow
1. Describe the motion with two numbers | Heading comes from integrating the gyro. The only unknown is a constant body velocity (vx, vy) for the 250 ms scan.
2. Split the scan by chirp | Up-chirp rows and down-chirp rows become two images. GP regression fills each image's missing rows. (Triangular radars only.)
3. Score velocity with Doppler | O_d: shift the up image by the Doppler offset a candidate velocity predicts, and correlate with the down image.
4. Score motion against the map | O_ψ: undo motion and Doppler distortion of the scan with the candidate, then correlate with the local map.
5. Climb to the best velocity | Normalised gradient ascent on O_ψ + O_d, 13.5 iterations on average. Re-run with robust weights if the result jumps.
6. Update map and biases | Blend the corrected scan into the local map (10% new, 90% old). Update the gyro bias and the lateral velocity bias.
```

![Figure 3. The pipeline. Red boxes are the inputs: the polar radar image and the yaw gyroscope. The gyro gives the rotation (SO(2)). The radar image feeds two objectives inside the large box: the Doppler velocity constraint O_d (after the GP infill) and the direct intensity registration O_ψ (against the local map). The estimated trajectory is used to undistort the scan, which is blended into the local map with weight γ. (From the paper.)](fig3.jpg)

The whole estimator is one line:

```
S* = argmax over S of  ( O_ψ + O_d )
```

S is the set of state variables for the current scan. O_ψ is the registration score and O_d the Doppler score. Both are cross-correlations, so "better" means "larger", and the problem is a maximisation. Follow Figure 3 while reading the steps.

### Step 1: Describe the motion with two numbers

A scan has N beams. Beam n has an azimuth α_n and a timestamp t_n, and holds intensities ψ_nm at M ranges r̂_m. The method needs the radar's rotation R(t), position p(t) and velocity v(t) at every beam time. It gets them from very few numbers.

**Rotation.** Heading during the scan is a single angle θ(t), added to the heading at the start of the scan. There are two options.

- *No gyro:* assume a constant angular rate ω during the scan, so θ(t) = ω · (t − t₁). Then ω is an unknown.
- *With a gyro:* integrate the gyro samples, interpolating linearly between them, so θ(t) is known for every beam time. The rotational state is empty. This is what the paper uses everywhere except one ablation row.

The paper prints the piece-wise linear model as

```
θ(t) = θ(t_i) + (ω_{i+1} + ω_i)(t − t_i) / (2 (t_{i+1} − t_i)) + ω_i (t − t_i)        for t between gyro samples i and i+1
```

Here ω_i is gyro sample i minus the bias b. As printed, the middle term does not have the units of an angle. The integral of a linearly interpolated rate would be ω_i (t − t_i) + (ω_{i+1} − ω_i)(t − t_i)² / (2 (t_{i+1} − t_i)). Our reading is that the printed formula has a typo and the intent is exactly this: the angle is the area under the straight line joining two gyro samples.

**Translation.** The body-centric velocity v_b = (vx, vy), the velocity expressed in the radar's own frame, is assumed constant during the scan. The position follows by integration:

```
p(t) = p(t₁) + ( ∫ from t₁ to t of R(s) ds ) · v_b
```

In words: the car keeps the same speed "in its own forward and sideways directions", and as it turns, the world direction of that speed turns with it. A small example with our own numbers: v_b = (10, 0) m/s and a constant turn rate of 0.2 rad/s. After 0.25 s the heading has changed by 0.05 rad (2.9°), and the car has moved 2.50 m forward and 0.06 m sideways. Without the integral you would get 2.50 m and 0 m, and the last beams of the scan would be placed 6 cm off.

So with a gyro the whole state is S = {vx, vy}. Two numbers per scan. Everything else in the pipeline exists to score a candidate (vx, vy).

**Why not estimate the gyro bias in the state?** The paper explains: the biases it met range from about 5e−5 to 4e−3, which is at most 0.057° of drift during one 250 ms scan. The radar's angular resolution is 0.9°. A scan-to-scan method cannot see an effect that small. The bias is handled outside the optimiser (Step 6).

### Step 2: Split the scan by chirp and fill the gaps

This step only applies to radars with a triangular pattern. First, where the Doppler range error comes from.

An FMCW radar converts a frequency difference Δf into range:

```
r̃ = c · Δf / (2s)
```

c is the speed of light and s the slope of the chirp (how fast the frequency ramps). The 2 is there because the wave travels out and back. With relative motion, Δf contains an extra Doppler term Δf_d = 2u / λ, where u is the radial velocity and λ the wavelength. The measured range becomes

```
r̃ = r + r_d(u)
```

the true range plus an error that depends on u. With a sawtooth pattern you cannot separate the two terms. With a triangular pattern the slope is +s on an up-chirp and −s on a down-chirp, so the Doppler error flips sign while the true range does not. Subtracting the two measurements of the same reflector cancels the true range:

```
r̃↑ − r̃↓ = 2uc / (sλ) = β · u
```

β is a constant of the radar. The difference between the up-chirp range and the down-chirp range is simply proportional to radial velocity. Toy numbers for illustration, not from the paper: if β were 0.05 m per m/s, a wall approached at u = 20 m/s would appear 1.0 m further on up-chirp beams than on down-chirp beams, each shifted 0.5 m from the truth in opposite directions. (The paper does not print β; it was tuned on an extra sequence of each type.)

The catch is the phrase "the same reflector". The radar alternates chirp direction from one beam to the next, and neighbouring beams point 0.9° apart and are taken at different times. If a wall is seen at an oblique angle, its range changes from beam to beam anyway. Subtracting neighbouring beams mixes this geometric change with the Doppler shift.

The paper's answer is the **GP infill**. Figure 4 shows it on a toy scene with two walls; it is split into two images here so it stays readable.

![Figure 4, left half. Left: raw data from a triangular-pattern radar looking at two walls (red dashes), in polar form: rows are azimuths, columns are ranges. The dark blobs zigzag because every other row is shifted the opposite way. Right: the up image I↑ is built from the up-chirp rows only; the rows in between are interpolated by GP regression. The zigzag is gone and the wall is a smooth line, slightly displaced from the true wall. (From the paper.)](fig4.jpg)

![Figure 4, right half. Left: the down image I↓, built the same way from the down-chirp rows; the wall is displaced to the other side. Right: the difference I↑ − I↓ (blue positive, red negative). Each wall shows up as a blue stripe next to a red stripe. The gap between the stripes is the Doppler shift β·u, and it changes along the wall because the radial velocity changes with azimuth. (From the paper.)](fig5.jpg)

The scan is split into two images by chirp direction. Each has every second row missing. GP regression fills the missing rows from the neighbouring rows of the *same* chirp direction. After that, row n of the up image I↑ and row n of the down image I↓ describe the same azimuth, one measured and one interpolated. No assumption that two consecutive raw beams see the same thing is needed.

The GP prediction formula is

```
ĥ(x*) = k(x*, X) · ( K(X, X) + σ² I )⁻¹ · y
```

y are the known intensities, X their locations, x* the location to fill, k and K the kernel values between locations, and σ² the assumed noise. In words: the filled value is a weighted sum of known values, and the weights depend only on where the samples are relative to x*. That last part is what makes it fast. A naive GP over 2 million points is impossible, because the matrix inverse costs the cube of the number of points. But the data sits on a regular grid, so if only a U × V window around each pixel is used, the weights `k · (K + σ²I)⁻¹` are identical for every pixel. They are computed once, and the infill becomes an ordinary image convolution on the GPU. The paper does not give the kernel, U or V.

Each row of the two images is then cleaned up, to suppress multipath echoes and speckle:

1. Compute the standard deviation of the row and set every bin below twice that value to zero.
2. Scale the row so its maximum is 1.
3. Blur along the row with a Gaussian to smooth the edges the threshold created.
4. Cube every value to increase contrast.

### Step 3: Score a velocity with the Doppler objective

For beam n, the Doppler range shift predicted by a candidate velocity is

```
Δr_n = β · [cos α_n, sin α_n] · v_body(t_n)
```

The dot product picks out the part of the body velocity that points along beam n. That is the radial velocity for anything static that the beam hits. Example with the same toy β = 0.05: the car drives forward at 20 m/s. A beam pointing 30° off the driving direction has radial velocity 20 · cos 30° = 17.3 m/s and a shift of 0.87 m. A beam pointing straight sideways (90°) has zero radial velocity and zero shift.

The Doppler objective is

```
O_d = Σ over n, m of   ψ↓_nm · Γ_L( I↑, α_n, r̂_m + Δr_n )
```

ψ↓_nm is the down image at azimuth n and range bin m. Γ_L reads the up image on the same row at a shifted range, with linear interpolation between bins. In words: slide every row of the up image along the range axis by the amount the candidate velocity predicts, multiply with the down image, and add up. When the candidate velocity is right, the two images coincide and the sum is at its maximum.

Why this fixes both vx and vy: each beam measures only one mix of the two, cos α · vx + sin α · vy. Beams at different azimuths give different mixes, so reflectors in a few different directions pin down both. Tunnel walls are seen ahead, beside and behind the car, which is plenty. No map and no previous scan are involved, which is why this term works when registration cannot.

![Figure 5. Real data. Top row: the vehicle is static. Bottom row: it moves (blue arrow). Left: raw scan, shown in Cartesian form. Middle: the filtered up image I↑. Right: I↑ − I↓. When static, the difference is faint noise. When moving, the structures get a clear blue/red double edge: the up and down images no longer coincide. (From the paper.)](fig6.jpg)

Figure 5 is the evidence that the signal is there. The double edges in the bottom right panel are what O_d tries to bring into register.

### Step 4: Score a motion against the local map

Assume there is a **local map** M: an image in Cartesian coordinates (x, y), expressed in the radar frame at the start of the current scan, t₁. The next step explains where it comes from.

Each cell (n, m) of the incoming scan is placed in that frame:

```
[x̃, ỹ] = R(t_n → t₁) · ( r̂_m ± Δr_n / 2 ) · [cos α_n, sin α_n]  +  p(t_n → t₁)
```

Read it from the inside out. `r̂_m ± Δr_n / 2` is the range with the Doppler error removed: half of β·u, with the sign given by the chirp direction of that beam. Multiplying by [cos α_n, sin α_n] turns polar into Cartesian in the radar frame at the beam's own time t_n. R and p then carry the point back to where the radar was at t₁, which undoes motion distortion. For a sawtooth radar the same formula holds with the same sign on every beam, so this correction does not need a triangular pattern.

The registration objective is the correlation with the map:

```
O_ψ = Σ over n, m of   ψ_nm · Γ_B( M, x̃_nm, ỹ_nm )
```

Γ_B reads the map at a non-integer position with bilinear interpolation. In words: for every pixel of the scan, look up the map at the place where the candidate motion says that pixel belongs, multiply the two intensities, and sum. Bright scan pixels landing on bright map pixels raise the score.

Two details matter. First, the candidate velocity enters twice: through p (where the beams are placed) and through Δr (how their ranges are corrected). Second, since everything is a product of intensities, any pixel with intensity zero contributes nothing and is skipped, which saves most of the computation.

### Step 5: Climb to the best velocity

The sum O_ψ + O_d is maximised by gradient ascent with a normalised step:

```
S ← S + c · ∇(O_d + O_ψ) / ‖∇(O_d + O_ψ)‖
```

Only the direction of the gradient is used; the step length is c. It starts at c = 0.1 and is halved every time a step fails to increase the objective. The Jacobians are derived by hand, not by PyTorch's automatic differentiation. With gyro and Doppler the solver takes 13.5 iterations on average. The paper does not state the initial guess or the stopping rule; starting from the previous scan's velocity is the natural choice (our reading).

Nothing is discretised: the velocity is a continuous variable, unlike earlier direct methods that test a grid of rotations.

**Robust re-run.** The correlations are naturally tolerant of a few moving cars, because those pixels do not line up consistently. In 2 frames out of 42k in the car experiments, that was not enough.

![Figure 6. The hard case on the Skyway. Top left: raw scan, about 400 m across, with almost no static structure. Top right: I↑ − I↓ with vehicles circled: magenta for the opposite lane, green for the same lane. Bottom: the camera view and the bridge from the ground. A line of oncoming vehicles is a large, mutually consistent set of outliers. (From the paper.)](fig7.jpg)

In Figure 6, the oncoming vehicles all have about the same wrong radial velocity, so together they outvote the lamp posts. The velocity estimate jumps. The method detects this with a threshold on the acceleration between consecutive scans (value not given) and re-runs the optimisation with a weight on each term:

```
ρ_nm = ( |ψ_nm − Γ(…)| − 1 )⁶
```

Intensities are scaled to [0, 1], so the difference inside the bars is between 0 and 1. If the two intensities being multiplied are equal, ρ = 1. If they differ by 0.1, ρ = 0.9⁶ ≈ 0.53. If they differ by 0.5, ρ = 0.5⁶ ≈ 0.016. Pairs that disagree in brightness are almost removed.

### Step 6: Update the local map and the biases

**Local map.** After convergence the scan is corrected with the final estimate, this time into the frame of the first beam of the *next* scan, and resampled into a Cartesian image Ĩ. The map is then blended:

```
M ← (1 − γ) · M + γ · Ĩ          γ = 0.1
```

A per-pixel low-pass filter. Our arithmetic: a wall seen in every scan reaches 65% of its intensity after 10 scans (1 − 0.9¹⁰) and 90% after 22. A car seen once at a pixel enters at 10% and fades by 10% per scan. Static structure accumulates and moving objects wash out, which is the paper's stated reason for using a map and not just the previous scan. The very first scan initialises the map directly. The sensitivity plot in the paper (its Figure 8) tries γ = 0.05, 0.1, 0.2, 0.5 and 1.0. All four routes stay between roughly 0.2% and 0.5% translation error, with the lowest values around γ = 0.1–0.2 (read off the plot). γ = 1.0 means "the map is just the previous scan".

**Gyro bias.** A simple rule: when the vehicle is not moving, the true angular rate is zero, so whatever the gyro reads is bias. The bias is initialised by averaging the first Q raw samples taken while the estimated speed is under 5 cm/s, and updated with a low-pass filter whenever the speed is under 5 cm/s again. Q is not given.

**Lateral velocity bias.** The authors observe, as earlier work did, that Doppler-only velocity is biased, mostly sideways. Their explanation: the model assumes a row of the image is taken at one azimuth and one instant, while the real antenna sweeps continuously. They correct it online with a car's no-side-slip property. The Doppler-only velocity is projected to the rear axle, where the sideways velocity of a car should be zero; whatever sideways component remains is fed to a low-pass filter; the filter output is subtracted when computing the Doppler shifts. Because of the filter, short real side slips are not suppressed.

![Figure 10. The estimated lateral velocity bias along each route, one coloured line per repeat of the route. The bias sits near 0.1 m/s and its ups and downs repeat at the same places on every repeat, most clearly on the Skyway, where it swings between about −0.08 and 0.2 m/s (read off the plot). So it depends on the place, not on chance. (From the paper.)](fig10.jpg)

Figure 10 supports the claim that the bias depends on the environment. The authors verified the radar-to-axle calibration and say the physical cause still needs work.

## Worked example

**Part 1. One beam in a tunnel.** Toy numbers for illustration, not from the paper. The car drives through a straight tunnel at 20 m/s with zero turn rate. Assume β = 0.05 m per m/s.

| Beam direction | What it hits | Radial velocity | Up/down range difference |
|---|---|---|---|
| 0° (straight ahead) | Nothing, the tunnel is open | – | – |
| 30° | Wall, obliquely | 17.3 m/s | 0.87 m |
| 60° | Wall | 10.0 m/s | 0.50 m |
| 90° (sideways) | Wall, head on | 0 m/s | 0 m |
| 150° (behind) | Wall, moving away | −17.3 m/s | −0.87 m |

Registration (O_ψ) looks at this scene and finds that sliding the scan 1 m forward along the wall changes almost nothing: the wall is the same everywhere. Its score is flat in the driving direction. The Doppler score is not flat: only a forward speed of 20 m/s makes the 0.87 m, 0.50 m and −0.87 m differences vanish all at once. If the candidate is 18 m/s, the 30° rows are still 0.09 m apart and the correlation is lower.

**Part 2. The real tunnel result.** The Tunnel route is 1.9 km, driven four times, at 8.9 m/s on average and up to 28.2 m/s.

![Figure 7(c). One Tunnel run seen from above. Red dashes: ground truth. Blue (DRO-GD) lies on top of it all the way. Orange (DRO-G, registration only) follows until the long straight section, then comes out short and bends away near the end. Grey (CT-R, point-based radar ICP) loses about half the distance. Green (CT-RDG) is close but ends offset. (From the paper.)](fig8.jpg)

| Method | What it uses | Tunnel error (translation % / rotation °/100 m) |
|---|---|---|
| CT-R | Radar points, ICP | 35.90 / 0.96 |
| CT-LG | Lidar ICP + gyro | 3.35 / 0.11 |
| DRO-G | O_ψ + gyro | 7.12 / 0.02 |
| DRO-D | O_d + gyro | 0.54 / 0.02 |
| DRO-GD | O_ψ + O_d + gyro | 0.34 / 0.02 |

In Figure 7(c), the grey and orange lines are too short: with nothing to hold the along-tunnel direction, registration underestimates the distance. Adding O_d fixes that. In our arithmetic, on an 800 m segment 0.34% is about 2.7 m of error and 7.12% is about 57 m. The paper notes that DRO-G does not fail on every run: 3 of the 4 Tunnel runs stay under 2.5%, and the average is pulled up by the fourth.

## Results

**Setup.** The main test uses the authors' car: a Navtech RAS6 radar with a triangular pattern, a Silicon Sensing DMU41 IMU, a Velodyne Alpha Prime lidar, and Applanix RTK-GNSS/INS ground truth. Four routes, each driven four times: Suburbs (7.9 km, 8.1 m/s average, 18.6 max), Highway (9.3 km, 11.1 / 27.0), Tunnel (1.9 km, 8.9 / 28.2) and Skyway (11.1 km, 18.2 / 31.7).

**Metric.** The KITTI relative error: over segments of 100 to 800 m, how far the end of the estimated segment is from the true end, as a percentage of the segment length (translation) and in degrees per 100 m (rotation). Lower is better. Off-road, where no orientation ground truth exists, the paper uses a relative position error (RPE) over 50 to 200 m segments, also in percent.

**Baselines.** CT-R: continuous-time ICP on radar points. DG: Doppler velocity per azimuth + gyro. CT-RDG: CT-R with DG's velocities and the gyro added. CT-LG: lidar continuous-time ICP + gyro. DRO-D, DRO-G and DRO-GD use only O_d, only O_ψ, or both; all three use the gyro.

**Own car dataset, radar baselines** (translation % / rotation °/100 m)

| Route | CT-R | DG | CT-RDG |
|---|---|---|---|
| Suburbs | 1.22 / 0.37 | 0.60 / 0.04 | 0.32 / 0.04 |
| Highway | 1.92 / 0.47 | 0.74 / 0.04 | 0.49 / 0.04 |
| Tunnel | 35.90 / 0.96 | 1.35 / 0.04 | 0.70 / 0.04 |
| Skyway | 35.24 / 1.77 | 1.17 / 0.02 | 0.86 / 0.02 |

**Own car dataset, DRO variants**

| Route | DRO-D | DRO-G | DRO-GD |
|---|---|---|---|
| Suburbs | 0.72 / 0.02 | 0.18 / 0.02 | 0.19 / 0.02 |
| Highway | 0.84 / 0.02 | 0.16 / 0.02 | 0.24 / 0.02 |
| Tunnel | 0.54 / 0.02 | 7.12 / 0.02 | 0.34 / 0.02 |
| Skyway | 0.71 / 0.01 | 45.76 / 0.01 | 0.40 / 0.01 |

**Own car dataset, lidar baseline**

| Route | CT-LG |
|---|---|
| Suburbs | 0.15 / 0.07 |
| Highway | 0.19 / 0.06 |
| Tunnel | 3.35 / 0.11 |
| Skyway | 16.98 / 0.24 |

![Figure 7(d). One Skyway run, about 5 km end to end. Blue (DRO-GD) follows the red ground truth. Orange (DRO-G) collapses to a fraction of the true length once the static structure disappears. Grey (CT-R) wanders off. Green (CT-RDG) stays close but drifts in heading near the far end. (From the paper.)](fig9.jpg)

**Ablation of DRO-GD** (Skyway left out by the authors)

| Variant | Suburbs | Highway | Tunnel |
|---|---|---|---|
| DRO-GD (full) | 0.19 / 0.02 | 0.24 / 0.02 | 0.34 / 0.02 |
| No gyro bias estimation | 0.27 / 0.03 | 0.31 / 0.04 | 0.42 / 0.04 |
| No lateral velocity bias | 0.22 / 0.02 | 0.29 / 0.02 | 0.31 / 0.02 |
| No local map (previous scan only) | 0.35 / 0.02 | 0.43 / 0.02 | 0.40 / 0.02 |
| No gyroscope | 1.00 / 0.24 | 1.56 / 0.38 | 2.92 / 0.99 |

The average velocity RMSE for the five rows is 0.119, 0.119, 0.120, 0.107 and 0.132 m/s. The no-gyroscope row already includes a calibrated angular velocity correction (0.034°/s for Suburbs and Highway, 0.057°/s for Tunnel); without it the translation errors are 1.37%, 1.61% and 3.67%.

**Boreas leaderboard** (sawtooth radar, so DRO-G; 13 sequences over a year of weather)

| Method | Translation % | Rotation °/100 m |
|---|---|---|
| DRO-G | 0.26 | 0.05 |
| CFEAR++ | 0.51 | 0.14 |
| CFEAR | 0.61 | 0.21 |
| STEAM-RIO++ | 0.62 | 0.18 |

Per sequence, DRO-G ranges from 0.10% to 0.53% in translation and from 0.01 to 0.19 °/100 m in rotation (appendix table).

**MulRan** (sawtooth radar, low-grade IMU; translation % / rotation °/100 m)

| Sequences | CFEAR-3 | CFEAR-3-50 | DRO-G |
|---|---|---|---|
| KAIST | 1.65 / 0.70 | 1.53 / 0.68 | 1.44 / 0.42 |
| DCC | 1.75 / 0.49 | 1.58 / 0.50 | 1.54 / 0.41 |
| Riverside | 1.46 / 0.51 | 1.39 / 0.50 | 1.38 / 0.31 |
| Average | 1.62 / 0.57 | 1.50 / 0.56 | 1.45 / 0.38 |

**Off-road robot** (Warthog, at most about 1.2 m/s, Navtech RAS3; RPE in %)

| Environment | CT-RG | DRO-G |
|---|---|---|
| Parking (4 × 368 m) | 1.03 | 1.04 |
| Industrial (4 × 390 m) | 0.77 | 0.62 |
| Grass (4 × 175 m) | 1.05 | 0.67 |
| Woods (4 × 421 m) | 1.30 | 0.71 |

Without gyro bias estimation both get much worse: CT-RG 3.45 / 3.63 / 5.63 / 4.70 and DRO-G 3.44 / 3.57 / 5.29 / 3.42 for the four environments.

**Compute time** (laptop: Intel i7-13850HX, Nvidia RTX 5000 Mobile)

| Configuration | Time per scan |
|---|---|
| DRO-GD, GPU, own car data | 89 ms |
| DRO-D, GPU | 34 ms |
| DRO-GD, CPU | 738 ms |
| DRO-D, CPU | 59 ms |
| DRO-G, GPU, Boreas / MulRan / off-road | 79 / 95 / 134 ms |

How to read these numbers:

- **The Doppler term is what makes degenerate places work.** DRO-G is the best method in Suburbs and Highway but falls apart in Tunnel (7.12%) and Skyway (45.76%). Adding O_d brings those to 0.34% and 0.40%.
- **The two terms complement each other.** DRO-D alone is steady everywhere (0.54–0.84%) but four to five times worse than DRO-G where geometry is good (0.72% vs 0.18%, 0.84% vs 0.16%). Combined, they are good everywhere.
- **Combining is not free in easy places.** In Highway, DRO-GD (0.24%) is worse than DRO-G (0.16%); in Suburbs they are 0.19% vs 0.18%. The paper's text says DRO-GD "significantly outperforms every other radar method"; the table says its own registration-only variant is slightly better on the two easy routes. Likewise, the abstract's "0.18%" matches DRO-G on Suburbs, and DRO-GD there is 0.19%.
- **Against the best radar baseline,** CT-RDG, DRO-GD has roughly half the translation error on every route (0.19 vs 0.32, 0.24 vs 0.49, 0.34 vs 0.70, 0.40 vs 0.86).
- **Lidar still wins narrowly in town** (0.15% vs 0.19% in Suburbs) and loses badly in Tunnel and Skyway.
- **The gyro is the biggest single ingredient.** Removing it multiplies the error by five or more. And the gyro-only heading is better than what the inertial-aided point methods estimate: 0.05 vs 0.14 and 0.18 °/100 m on Boreas. The authors conclude that the radar constraints in those methods make their heading worse.
- **Similar KITTI numbers can hide different trajectories.** CT-RDG and DRO-GD look close in the table, but over a whole route CT-RDG's small heading drift becomes a visible position error (Figures 7(c) and 7(d)). The metric only looks at segments up to 800 m.
- **The local map matters most where geometry is good:** without it Suburbs goes from 0.19% to 0.35%.
- **MulRan numbers are several times worse than Boreas for every method** (DRO-G: 1.45% vs 0.26%). The authors blame the dataset: pose-graph ground truth, IMU timestamps that jitter by ±35% around the 10 ms period, and a constant time offset. They shift IMU timestamps by 50 ms and rotate the radar heading by 0.172°. Without the heading fix the result is 1.46% / 0.38; without gyro bias estimation it is 6.00% / 1.57. They say no strong conclusion should be drawn except that a cheap gyro is enough.
- **Real time needs the GPU.** The radar period is 250 ms. DRO-GD takes 89 ms on the GPU and 738 ms on the CPU.

## Limitations

What the authors state:

- **Total dependence on the gyro.** Heading is pure integration. Saturation, long dropouts or bad measurements would be "catastrophic" for the estimate.
- **Bias estimation needs stops.** The gyro bias is only updated when the vehicle is nearly stationary. A principled estimator is left to future work.
- **Spinning FMCW radars only.** They believe the idea carries to phased-array and 3D radars that expose intensity data, but note that most off-the-shelf automotive radars do not expose it, and that 3D data would raise the compute load.
- **Odometry only.** No loop closure; that is future work.
- **The lateral velocity bias is not understood,** only compensated.

What we notice:

- **The objectives are not probabilistic.** The paper says so itself when explaining why the gyro bias is not in the state. A correlation score gives no covariance, so the output cannot be weighted properly inside a factor graph or fused with other sensors without extra work.
- **Planar, car-like motion is assumed.** The estimate is SE(2), and the lateral bias correction relies on no side slip at the rear axle. The off-road runs do not use the Doppler term, so that correction was never tested on a skid-steer robot.
- **Two frames in 42k needed a special case,** and the special case is a hand-set acceleration threshold whose value is not given.
- **Parameters are missing from the paper:** β, the GP kernel and window, Q, the map resolution and size, the solver's stopping rule. The code is the reference.
- **Baselines were re-implemented and tuned by the authors** on their own dataset (one extra sequence per route type). The Boreas leaderboard result does not have this caveat.
- **Small inconsistencies.** The gyro formula as printed (Step 1). The legend of Figure 7 attaches the citations of CT-R and CT-RDG the other way round from Table I. The text once writes "DRO-DG" for DRO-GD. The off-road text says each loop was driven "three or four times" while the table says 4 × for all.

## Questions you might have

**Q. Why does a tunnel break registration but not the Doppler term?**
Registration compares shapes. A smooth wall has the same shape wherever you are along it, so every forward shift scores the same. The Doppler term compares two images taken in the same scan, and what differs between them is the range offset caused by speed. A wall does not need to be distinctive to reflect; it only needs to be there, at a few different azimuths.

**Q. Why not simply subtract neighbouring up and down beams? Why the GP?**
Because neighbouring beams point in different directions and are taken at different times. An oblique wall changes range from beam to beam, and that change would be read as velocity. The GP builds, for each azimuth, an up-chirp value and a down-chirp value, one measured and one interpolated from same-chirp neighbours. The paper lists this as its second contribution: velocity from Doppler "without assuming that consecutive radar beams correspond to the same objects".

**Q. Heading from the gyro alone sounds like guaranteed drift. Why is it better?**
A spinning radar is a poor angle sensor: 0.9° between beams, a 1.8° beam width, and one scan every 250 ms. A decent gyro drifts far less than that over the distances the metric measures, once its bias is removed. The numbers back this up: 0.05 °/100 m on Boreas against 0.14–0.21 for methods that estimate heading from radar. But it is still open-loop integration, and it relies on the vehicle stopping now and then for bias updates.

**Q. Do I need a special radar?**
For the registration part, no. DRO-G runs on the sawtooth radars of Boreas and MulRan and already beats the point-based methods. For the Doppler term you need a triangular modulation pattern. The paper says that depending on the radar model the pattern may or may not be changeable in firmware.

**Q. How is this different from CFEAR?**
CFEAR keeps a filtered set of surface points per scan and registers them to several keyframes with point-to-distribution costs. DRO keeps all intensities, has no association step, corrects motion and Doppler distortion inside the cost, and takes heading from the gyro. On Boreas the gap is 0.26% vs 0.61% (CFEAR) and 0.51% (CFEAR++, which also uses an IMU).

**Q. Does the method output an uncertainty?**
No. Both objectives are plain correlation scores, which the paper calls "not probabilistic". Our reading is that the sharpness of the correlation peak could be turned into a covariance, but the paper does not do it.

**Q. What would I need to run it?**
The released code, a spinning radar that gives raw polar intensity data with per-beam timestamps and chirp direction, a yaw gyro synchronised to it, and a GPU. You also need β for your radar, which the authors tuned on held-out sequences, and the radar-to-rear-axle extrinsics if you use the Doppler term on a car.

## Practical lens

**Where it fits a parking stack.** This is an odometry front end, the layer below the planner. Its value for a parking stack is less the sensor and more two ideas. First, direct scan-to-local-map correlation with heading taken from a gyro reduces the estimator to a 2D velocity search. Second, a velocity measurement that does not depend on geometry is the cleanest cure for degeneracy. A long garage aisle with identical pillars and parking lines is the parking version of the tunnel. The paper's off-road "Parking" sequences (a parking lot, robot speed up to about 1.2 m/s) are the closest test to a parking setting: DRO-G gets 1.04% there, equal to the point-based baseline at 1.03%.

**What would break on a real car.**

- **The sensor.** The method needs a spinning FMCW radar with raw intensity output. That is a sensor most parking cars would have to add, and the paper itself notes that most off-the-shelf automotive radars do not expose intensity data.
- **Low speed.** The Doppler shift is β times radial velocity. At parking speeds of 1–2 m/s it is ten to twenty times smaller than at 20 m/s, and may fall below one range bin. The paper never runs the Doppler term below road speeds, so whether O_d helps in a garage is unknown.
- **Non-planar motion.** The model is SE(2). Ramps between garage levels are outside it.
- **Compute.** 89 ms per scan on a laptop RTX GPU, 738 ms on the CPU. An onboard computer without a strong GPU cannot run DRO-GD in real time as released.
- **No covariance.** Its output cannot be dropped into a factor graph with honest weights.
- **Indoor multipath.** A concrete garage with metal cars everywhere is a harder multipath environment than a road. The paper has no indoor test.

**What you could try in a week.** Run the released code on MulRan, which is recorded in Daejeon and Sejong, and reproduce the DRO-G row for one sequence. Then port only the registration half to data a parking car already records: take AVM bird's-eye images as the "scan", keep a low-pass-filtered local map with γ = 0.1, take yaw from the gyro, and search only (vx, vy) by gradient ascent on the correlation. Compare the result with wheel odometry in an indoor garage. This tests whether "direct + local map + gyro heading" is a useful alternative to the point registration in AVM SLAM with weighted GICP against AVM distortion error (Sensors 2023).

**Paper opportunity.** Two gaps. (1) A probabilistic version: derive a covariance from the curvature of the correlation peak, feed it to a pose graph with loop closures, and show it stays honest in degenerate aisles. The authors list SLAM as future work, and the non-probabilistic objective is the obstacle. (2) Doppler at parking speed: characterise how slow the vehicle can go before the up/down shift is unusable, and whether a longer integration over several scans recovers it. "Degeneracy-free odometry in indoor garages from radar Doppler" is not covered by this paper.

## Key terms

- **FMCW radar**: a radar that transmits a continuous frequency ramp and reads range from the frequency difference between what it sends and what returns.
- **Chirp (up / down)**: one frequency ramp; rising in an up-chirp, falling in a down-chirp. A triangular pattern alternates them, a sawtooth pattern uses only one kind.
- **Radial velocity**: the part of the relative velocity that points along the radar beam; the only part the Doppler effect reveals.
- **Direct method**: registration that scores raw intensities, with no point or feature extraction and no data association.
- **Cross-correlation**: the sum of pixel-by-pixel products of two images; large when bright areas coincide.
- **Local map**: here, a Cartesian intensity image that is a running average of past corrected scans (weight γ = 0.1 for the newest).
- **Body-centric velocity**: velocity expressed in the sensor's own frame (forward, sideways), assumed constant during one scan.
- **KITTI relative error**: end-point error of 100–800 m trajectory segments, in % of length (translation) and °/100 m (rotation).
