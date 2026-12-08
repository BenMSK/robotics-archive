> **TL;DR** A robot boat carries six sensors but rarely needs all of them at once. B-COD is a diffusion planner that looks at an image of the robot's own pose uncertainty plus the current on/off state of the sensors and, in one forward pass of about 10 ms, returns the next eight waypoints together with a single number that forecasts how large the localization error will get. A small constrained-SAC policy reads that number and switches sensors on and off. On a real lake it reaches 97.9% of its goals while using 42.3% of the sensing energy of an always-on system.

| At a glance | |
|---|---|
| **Task** | Navigate to goals in a mapped area while powering only the sensors needed to keep localization error within a budget |
| **Input → output** | 64×64 belief image (5 channels) + map crop (3 channels) + goal mask + sensor on/off mask → 8 body-frame waypoints, a variance per waypoint, one risk scalar; then a new on/off mask |
| **Core idea** | Condition a diffusion planner on the pose belief and the sensor mask, give it a variance head, distill it to one step, and let the worst-case variance drive a sensor-scheduling policy |
| **Tested on** | A real autonomous surface vehicle (SeaRobotics Surveyor) on a lake unseen in training, 50 laps, against 10 baselines; extra ablations in a Unity simulator |
| **Headline result** | 97.9% goal-reach and 0.9% collisions with 42.3% of always-on sensing energy; about 10 ms planner latency, flat from 25 m to 100 m maps |
| **Code** | Code at https://github.com/bcod-diffusion/bcod, dataset (a subset so far) at https://github.com/bcod-diffusion/dataset, project page https://bcod-diffusion.github.io |

## Why this paper

Planning papers usually assume the robot knows where it is. Localization papers usually assume the robot will drive wherever the planner says. In a real system the two are tied together: a path along a featureless wall makes the pose estimate drift, and a drifting pose estimate makes a tight path unsafe.

This paper puts that tie inside one network. The planner is told how uncertain the pose currently is and which sensors are running, and it answers two questions at once: where to go next, and how bad localization will become on the way. The second answer is then used to decide which sensors deserve power.

The energy angle is specific to a small battery-powered boat. The general lesson is not. A planner that takes the estimator's uncertainty as an input, and reports a risk number that an outer loop can act on, is useful wherever localization quality varies from place to place. A parking garage without GNSS is such a place.

## Before you read

- **Belief and particle filter.** The robot never knows its pose (x, y, heading ψ) exactly. It keeps a **belief**: a probability distribution over poses. A particle filter stores that belief as a cloud of weighted guesses (here 500 particles). A tight cloud means good localization. A wide, banana-shaped or split cloud means trouble.
- **Diffusion planner and one-step distillation.** A diffusion planner starts from noise and denoises it into a trajectory over many network passes (here 100), which is too slow for an embedded control loop. **Distillation** trains a second, smaller "student" network to jump from the noise to the teacher's final answer in a single pass.
- **A variance head (aleatoric uncertainty).** Besides its prediction, a network can output how much the correct answer scatters around that prediction. It is trained with the Gaussian negative log-likelihood, which punishes both overconfidence and underconfidence. "Aleatoric" means noise that is in the data itself, such as sensor noise, as opposed to ignorance of the model.
- **CVaR (conditional value at risk).** The average of the worst cases. CVaR-95 of a set of numbers is the mean of its largest 5%. It is used when one bad value matters more than many good ones.
- **Constrained MDP and Lagrange multiplier.** Ordinary RL maximizes a reward. A constrained MDP adds "…while a second quantity stays below a limit on average". The standard trick is to add the constraint to the reward with a weight λ, and to raise λ whenever the limit is broken and lower it otherwise.

## The problem

The paper states the problem precisely. A robot moves in a known 2D workspace with a coarse static map. It has N sensors, and at every step a binary vector a_t says which are powered. Each sensor has an energy cost c_n. The task is:

```
minimise   Σ_t  cᵀ a_t
subject to Pr[ σ(b_t) > η ] ≤ ε,   never hit an obstacle,   end in the goal set
```

Here b_t is the pose belief, σ(b_t) = √(trace of the pose covariance) is one number for "how spread out is the belief", η is the risk budget and ε is how often the budget may be exceeded. In words: spend as little sensing energy as possible, while the localization uncertainty stays under η almost all the time and the robot still gets there.

Existing methods each solve half of this.

| Approach | How it works | Where it fails |
|---|---|---|
| Classical belief-space planning | Propagates a linearized pose covariance along candidate paths | Assumes all sensors stay on, and needs a covariance rollout at every node, which is expensive |
| Sensor scheduling as optimization | Treats each measurement as an action with a cost, searches a decision tree | The belief is continuous and high-dimensional, so the tree grows exponentially; practical versions fall back on greedy heuristics that ignore long-term value |
| RL with sensor bits in the action | A policy learns when to toggle sensors | Needs millions of episodes and careful reward tuning, still needs a safety shield, and leaves path generation to a separate planner |
| Diffusion planners | Learn multi-modal trajectories from demonstrations | Trained as if the pose were always known exactly and every sensor always on |

The gap is the question in the paper's title: which minimal set of sensors must be on, at each place, so that uncertainty stays *just* low enough?

## Key idea

A diffusion planner models a *distribution* of trajectories, not one path. The authors' intuition is that this distribution should get wider when localization is poor and narrower when it is good. If so, the planner already contains a signal for "how much sensing is enough". Three steps turn the intuition into a system (Figure 1).

1. **Show the planner the belief.** Render the particle cloud as a five-channel image, the *belief raster*, and feed it to the denoiser together with the map, the goal and the sensor on/off mask.
2. **Make the planner state its own uncertainty.** Each waypoint is predicted as a Gaussian: a mean displacement and a variance. Distill the whole thing to one step, so that both arrive in a single pass. Squeeze the eight variances into one tail statistic, u_CVaR.
3. **Let a small policy act on that number.** A constrained SAC turns sensors on or off to minimise power while keeping u_CVaR under the budget.

![Figure 1. Overview. Left: the onboard estimators turn the readings of the six sensors (red-boxed icons are switched off) into a five-channel belief raster. Centre: the raster, the semantic map with the goal, and the sensor mask condition a 100-step teacher diffusion model; a one-step student is distilled from it and outputs a trajectory plus a spread per waypoint in about 10 ms. Right: the CVaR-95 of that spread goes to a Soft Actor-Critic policy that selects sensors, and an MPC tracks the trajectory. (From the paper.)](fig1.jpg)

**An analogy.** You are hiking at dusk with a headlamp, a phone with GPS and a paper map, and all batteries are low. On a wide meadow you switch the phone off: you may drift twenty metres from the trail and nothing happens. On a ridge with a drop on one side you turn everything on. The decision depends on how lost you could get with what is switched on *and* on what the terrain around you looks like. B-COD's risk number is the hiker's feeling of "how lost will I be in the next minute", and the SAC policy is the hand on the switches.

| | Before | This paper |
|---|---|---|
| Planner input | A pose assumed exact | A belief image + which sensors are on |
| Uncertainty forecast | Analytic covariance rollouts, per candidate path | One scalar from the planner's own variance head, same forward pass |
| Sensor choice | Heuristics, or RL that also has to learn to steer | Small RL policy that only flips switches, fed the planner's scalar |
| Latency | Grows with map size (up to seconds) | About 10 ms, independent of map size |

## How it works

```flow
1. Rasterize the belief | 500 weighted particles become a 64×64 image with 5 channels, centred on the belief mean.
2. Generate training snippets | An A\* + MPC oracle drives in 90 simulated harbour scenes; every run is replayed 16 times under forced sensor subsets and noise, giving 8.3M snippets.
3. Train the diffusion teacher | A conditional UNet learns to denoise 8-waypoint trajectories and to predict a log-variance per waypoint.
4. Distill a one-step student | A half-width UNet maps one noise sample directly to the teacher's trajectory and variances.
5. Compress to one risk scalar | CVaR-95 of the waypoint standard deviations gives u_CVaR.
6. Train the sensor scheduler | A constrained SAC, in simulation only, learns on/off bits that minimise power while u_CVaR stays under 2 m.
7. Run on the boat | Every second: raster, student, risk scalar, SAC, new sensor mask; an MPC tracks the waypoints.
```

### Step 1: Rasterize the belief

A neural network needs an input of fixed shape, but a particle cloud can swell, bend or split. The fix is to draw the cloud as an image (Figures 2 and 6).

![Figure 2. A belief raster from the experiments, with its five channels merged into one picture for display. The square on the left map is the window around the boat; the inset is the 64×64×5 raster. Brightness shows probability mass (the teal core is the most likely pose), the grey rim is the growing 3σ uncertainty, and black means zero belief. (From the paper.)](fig2.jpg)

![Figure 6. The rasterization procedure as a flowchart. Top: from the particle set compute the weighted mean and the 2×2 position covariance, then choose a square window around the mean. Bottom left: the five statistics stored per cell. Middle right: windows larger than 64 cells are average-pooled down to 64×64. (From the paper.)](fig3.jpg)

The procedure, from appendix A.1:

1. Take the P = 500 weighted particles, each with a position, a yaw and (if the EKF supplies it) a 2×2 position covariance.
2. Compute the weighted mean position and the sample covariance; get the principal standard deviations σx and σy.
3. Centre a square window on the mean with side `l = clip(⌈3 · max(σx, σy)⌉, 32, 96)`. In words: three standard deviations wide, but never smaller than 32 or larger than 96. The paper says this window held at least 99.7% of the probability mass in all lake trials.
4. Bin the particles into the grid. If the window is larger than 64 cells, average-pool it down, so the network always sees 64×64 and the runtime does not depend on how far the uncertainty has spread.

Each cell (u, v) stores five numbers, all scaled to [0, 1]:

| Channel | Formula | What it tells the planner |
|---|---|---|
| Mass | m = Σ of particle weights in the cell | How likely the robot is here |
| Mean sine of yaw | s = Σ w·sin ψ / Σ w, then 0.5·s + 0.5 | Heading (with the next channel) |
| Mean cosine of yaw | c = Σ w·cos ψ / Σ w, then 0.5·c + 0.5 | Heading, without a jump at ±π |
| Log-determinant | λ = log det Σxy(cell), clipped to [−6, 0], then (λ + 6)/6 | How spread out the position is locally |
| Circular variance | v = 1 − √(s² + c²) | How ambiguous the heading is |

Two of these deserve a small example (our numbers).

- **Circular variance.** If every particle in the cell faces 90°, then s = 1, c = 0 and v = 1 − 1 = 0: the heading is certain. If half face 0° and half face 180°, then s = 0, c = 0 and v = 1: the heading is completely ambiguous.
- **Log-determinant.** A cell whose particles have a position covariance of diag(0.25, 0.25) m² has det = 0.0625, log det = −2.77, stored as (−2.77 + 6)/6 = 0.54. A very tight cell with diag(0.04, 0.01) m² has log det = −7.8, which is clipped to −6 and stored as 0.

Empty cells get (0, 0.5, 0.5, 0, 0), so the background is neutral. The whole step is linear in the number of particles and takes 0.93 ms on one core of a Jetson Orin NX.

Why these five? The appendix ablation (see Results) removes each in turn and shows that safety drops, and adds extra moments and shows that nothing improves.

### Step 2: Generate training snippets

Diffusion planners learn from demonstrations. Here the demonstrations must also show what happens when sensing is poor.

- A custom Unity simulator builds 90 procedurally varied harbour scenes (the paper gives their size as "≈200 m²"). Each is rasterized at 0.25 m resolution into three semantic layers: obstacle occupancy, ambient lighting and sensor visibility.
- An oracle, A\* plus MPC, drives from random starts to six-metre goal disks. It sees the ground-truth pose.
- Every oracle trajectory is **replayed 16 times under forced sensor subsets and noise**. This yields 8.3 million short-horizon snippets that cover both nominal and failure behaviour.

Each snippet pairs a belief raster, a map slice, a goal mask and a sensor mask with a ground-truth trajectory of H = 8 body-frame increments (Δx, Δy, Δψ). Using increments in the robot's own frame, not global coordinates, makes the manoeuvres translation-invariant. The planner is called again every second, so the short segments chain into a global path.

The replay is what makes the rest possible. Our reading: when sensors are forced off, the replayed motion scatters more around the oracle's intent, and that scatter is what the variance head in Step 3 learns to predict from the raster and the mask. The paper does not describe the replay in more detail.

### Step 3: Train the diffusion teacher

**Network.** A conditional UNet (Figure 7).

![Figure 7. The teacher network. Left: the three inputs. The semantic map with goal, the belief raster and the sensor mask are fused (the pink plus) into one 64×64 tensor. Centre: a UNet with residual blocks and self-attention goes down to 8×8 and back up, with skip connections (dashed blue). Right: after global average pooling, two linear heads output the mean trajectory (H×3 numbers) and the log-variances. (From the paper.)](fig4.jpg)

- **Spatial input.** Belief (5 channels) + map (3) + goal (1) are stacked into a 64×64×9 tensor and projected by a 3×3 convolution to 128 channels.
- **Sensor mask.** The binary mask is turned into a 32-dimensional learned embedding, broadcast over the image and merged by a 1×1 convolution. From then on every layer knows which sensors are on.
- **Diffusion step.** The step index t is embedded and injected into every residual block by FiLM: `F ← F ⊙ (1 + γ_t) + β_t`, a per-channel scale and shift.
- **Body.** A four-stage encoder (128 → 256 → 512 channels, down to 8×8), a bottleneck with eight-head self-attention at 1,024 channels, and a mirrored decoder.
- **Heads.** Global average pooling, then two linear layers: a mean head with H×3 outputs (Δx, Δy, Δψ per waypoint) and a log-variance head with H outputs, called σ̂_1 … σ̂_H. H = 8 everywhere.

**Forward process.** Noise is added with the cosine schedule:

```
τ̃_t = √ᾱ_t · τ + √(1 − ᾱ_t) · ε,     ε ~ N(0, I),     ᾱ_t = cos²(π t / 2T),   T = 1000
```

In words: the noisy trajectory is a blend of the clean one and Gaussian noise, and ᾱ_t sets the mix. At t = 100, ᾱ = 0.976, so the sample is still 98.8% signal in amplitude. At t = 500, ᾱ = 0.5, an even blend. The paper chooses the cosine schedule because it keeps the signal-to-noise ratio high in the early steps.

**Loss (Eq. 2).**

```
L_teach = ‖ ε_θ(τ̃_t, B, M, g, a, t) − ε ‖²
        + β · Σ_{k=1..H} [ ‖τ_k − μ̂_k‖² / exp(σ̂_k) + σ̂_k ]          β = 0.05
```

- The first line is the usual diffusion loss: given the noisy trajectory and all the conditions (belief B, map M, goal g, sensor mask a), predict the noise that was added.
- The second line is a Gaussian negative log-likelihood for each waypoint k. τ_k is the demonstrated waypoint, μ̂_k the predicted mean, and exp(σ̂_k) the predicted variance (σ̂_k is a *log*-variance).

The second line is what makes the variance honest. Suppose the prediction misses a waypoint by 0.2 m, so the squared error is 0.04.

| Variance the network claims | Its value of error²/variance + log variance |
|---|---|
| 0.0025 (std 5 cm, overconfident) | 16 − 5.99 = 10.0 |
| 0.04 (std 20 cm, correct) | 1 − 3.22 = −2.22 |
| 1.0 (std 1 m, underconfident) | 0.04 + 0 = 0.04 |

The loss is lowest when the claimed variance matches the real squared error. Averaged over 8.3 million snippets, the head learns how much demonstrations scatter in each situation, including "LiDAR off, inside a GPS-denied zone".

**Training.** AdamW, learning rate 2×10⁻⁴ with cosine decay over 300,000 iterations after a 1,000-step warm-up, batches of 256 on eight A100 GPUs, 45 hours. The final teacher is an exponential moving average of the weights (decay 0.9999).

### Step 4: Distill a one-step student

A hundred denoising passes cannot run in an embedded control loop. Instead of simply using fewer steps, which the paper says degrades sample quality, the whole reverse chain is compressed into one network by consistency distillation.

For each training step, draw a noise sample ξ, run the frozen teacher from ξ to get a reference trajectory τ_ref and reference log-variances σ̂_ref, and train the student g_ψ to produce both directly from ξ (Eq. 3):

```
L_stu = ‖ g_ψ^μ(ξ) − τ_ref ‖²  +  λ · KL( N(g_ψ^μ, Σ_ψ) ‖ N(τ_ref, Σ_ref) ),      Σ = diag(exp(σ̂))
```

- The first term makes the student's trajectory equal the teacher's.
- The second term is the KL divergence between two diagonal Gaussians: the student's (its mean and its variances) and the teacher's. It is zero only if means *and* variances match. This is how the teacher's calibrated variances survive the compression.
- λ is ramped linearly from 0 to 0.5 over the first 50,000 iterations and then held. The student first learns the path and only then the spread. The paper says this prevents the early variance collapse that single-step models can suffer from.

The appendix adds a third term, an MSE on the predicted noise.

The student is a smaller UNet: half the channel width (64 → 128 → 256 → 128 → 64), two downsampling stages, attention only at 32×32 and 16×16. It trains for 200,000 iterations with batches of 1,024 on four A100 GPUs in 13 hours. It is exported through ONNX to TensorRT (FP16) for the Jetson Orin NX.

Drawing a different ξ gives a different, equally plausible plan at no extra cost, so the one-step model keeps the multi-modality that makes diffusion attractive.

### Step 5: Compress to one risk scalar

The student returns eight log-variances. Giving all eight to the scheduler would enlarge its state. Averaging them would hide the one waypoint where the error spikes. The paper takes a tail statistic:

```
u_CVaR = ( 1 / (0.05 · H) ) · Σ_{k in the top 5%}  √exp(σ̂_k)
```

√exp(σ̂_k) is the predicted standard deviation at waypoint k, in metres. u_CVaR is the average of the largest 5% of them: "how bad is the worst part of the next segment". The paper states that, on the training distribution, the one-sided 95th-percentile localization error at each waypoint does not exceed u_CVaR, and that correlation between waypoints can only make the number more conservative.

One thing does not add up, and the paper does not address it. With H = 8, "the top 5%" is 0.4 of a waypoint. Our reading is that in practice the statistic is the largest of the eight standard deviations (or very close to it). The appendix nevertheless reports different results for CVaR-90, CVaR-95 and CVaR-99, so the implementation must compute the tail over something finer than eight values. The paper does not say what.

The key property is cost. The number comes out of the variance head the student already has. No extra samples and no covariance rollout are needed.

### Step 6: Train the sensor scheduler

The scheduler is posed as a constrained MDP (Eq. 4).

- **State**: the belief raster B_t, the risk scalar u_t, the distance d_t from the belief mean to the goal, and the previous sensor mask a_{t−1}. A three-layer CNN turns the raster into 64 features; with u_t, d_t and the 5 mask bits this gives a 71-dimensional vector. u_t is divided by η_max and d_t by the world radius (100 m).
- **Action**: one on/off bit per switchable sensor. The actor is an MLP (71 → 128 → 128 → N) that outputs a logit per sensor; in training each bit is sampled from a Bernoulli, at run time it is thresholded at 0.5. The IMU is forced on.
- **Cost**: the instantaneous power draw cᵀa_t, with c taken from the sensors' factory current draw.
- **Constraint**: g_t = 1 if u_t > η_max, else 0, and the long-run average of g_t must stay below ε.

The solver is a constrained Soft Actor-Critic with twin critics. It optimises the Lagrangian

```
L = E[ r_t + λ · g_t + α · ( −log π(a_t | s_t) ) ],        r_t = −cᵀ a_t
λ ← max( 0, λ + β_λ · ( E[g_t] − ε ) ),                   β_λ = 0.05
```

In words: power use and budget violations are traded against each other through λ, plus SAC's usual entropy bonus with weight α. The second line is the automatic tuning of λ. With ε = 0.02: if the policy currently breaks the budget in 5% of steps, λ rises by 0.05 × (0.05 − 0.02) = 0.0015 and violations become more expensive. If it breaks it in 0.5% of steps, λ falls by 0.05 × 0.015 = 0.00075 and the policy is allowed to save more energy. (The signs in the paper's formulas are not consistent: it defines r_t = −cᵀa_t and then writes "min" over it. The intent, minimise power, is clear.)

The only numbers the user sets are η_max = 2 m and ε = 0.02.

Training is in simulation only: 2.0 million environment steps, about 20 CPU-hours on an 8-core desktop, with a replay buffer of one million transitions, batch 256, γ = 0.99. Domain randomisation covers wind drag (±30%), ambient light (0–60 kLux), sensor dropout intervals (exponential, mean 45 s) and sensor noise (scaled to twice the variance measured on the lake). The paper calls this sweep essential for zero-shot transfer to night-time hardware runs.

### Step 7: Run on the boat

Every second: rasterize the belief, run the student once, compute u_CVaR, run the SAC actor, apply the new sensor mask. A linear MPC with a 2 s horizon tracks the eight-waypoint segment, with a mean cross-track error of at most 6 cm. A mode flag tells the estimator which configuration to use for the sensors that are now powered. The neural networks run exactly as trained; only the sensor-noise covariances are rescaled from factory calibration data.

## Worked example

**Part 1. From eight variances to a decision.** Toy numbers for illustration, not from the paper. The student returns these predicted standard deviations for the next eight waypoints, in metres, in two situations.

| Waypoint | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 |
|---|---|---|---|---|---|---|---|---|
| Open water, IMU only | 0.3 | 0.4 | 0.5 | 0.7 | 0.9 | 1.1 | 1.3 | 1.5 |
| Entering a corridor, IMU only | 0.3 | 0.3 | 0.4 | 0.4 | 0.5 | 0.6 | 0.9 | 2.4 |

- Mean of the row: 0.84 m and 0.73 m. By the average, the corridor looks *safer*.
- Worst value (our reading of what CVaR-95 amounts to for H = 8): 1.5 m and 2.4 m. Against a budget of 2 m, open water passes and the corridor does not.

In the first case the scheduler can keep running on the IMU. In the second, g_t = 1, and a trained policy would already have powered a camera or the LiDAR before this point, because it has learned that corridors after long dead-reckoning stretches end like this. This is the reason for a tail statistic, and it matches the paper's ablation: with the plain average as input (σ-Mean), the risk budget is breached 9.1% of the time instead of 0.5%.

**Part 2. A forced LiDAR failure on the lake.** This case is from the paper (Key Finding #4 and Figure 5).

![Figure 5. The risk proxy in metres (blue curve, y-axis) over time in seconds during a daytime lap in which the LiDAR was switched off by hand (first red dashed line). The icons under the curve show which sensors the scheduler powered. The second red dashed line marks the moment the boat is clear of the obstacle; after it the scheduler is back to the IMU alone. (From the paper.)](fig9.jpg)

| Moment | What happens | Risk proxy |
|---|---|---|
| Before | Daytime lap, heading for a narrow fountain corridor that normally needs sub-metre localization | 0.6 m |
| LiDAR disabled by hand, 30 s before the corridor | Range data disappear from the belief | Jumps to 1.8 m |
| Next cycle | The scheduler turns on both cameras and the EXO2 sonde and accepts the energy cost | Falls to 0.8 m |
| Clear of the obstacle | The proxy drops by itself; the extra sensors are shut off | Low again, IMU only |

Nobody wrote a rule "if the LiDAR dies, use cameras". The sensor mask is an input of the planner, so the missing LiDAR shows up as a larger predicted variance, and the policy has learned which other sensors bring that number down. (In the figure the curve peaks slightly higher than the 1.8 m quoted in the text, at about 2.0 m by our reading.)

## Results

**Setup.** The platform is a SeaRobotics Surveyor autonomous surface vehicle with differential thrust (Figure 8). The lake was not seen in training and has wind, waves, fountains and floating buoys. The risk budget is 2 m. The main table is over 50 laps.

![Figure 8. Left: the boat and its sensors (GPS, LiDAR, day camera, night camera, EXO2 water-quality sonde, IMU). Right: the test lake with fountains and floating buoys, which serve as obstacles and disturbances. (From the paper.)](fig5.jpg)

The six sensors differ enormously in power, which is why scheduling pays:

| Sensor | Rate | Peak power |
|---|---|---|
| Spinning LiDAR, 32 lines | 10 Hz | 16.0 W |
| NIR-augmented mono camera (night) | 20 Hz | 5.0 W |
| Global-shutter RGB camera (day) | 20 Hz | 3.0 W |
| EXO2 conductivity/temperature sonde | 2 Hz | 1.2 W |
| RTK-capable GNSS receiver | 5 Hz | 0.2 W |
| 6-axis MEMS IMU (always on) | 200 Hz | 0.1 W |

The LiDAR alone is 16.0 of 25.5 W, about 63% of the total (our sum). "Energy" in the results counts sensors only, not compute or thrust.

**Metrics.** *Goal-reach*: share of attempts that reach the goal. *Collision*: share that hit something. *CVaR violations*: share of steps in which the risk proxy exceeds the 2 m budget (the target is at most 2%). *Mean #sensors*: average number of switchable sensors powered. *Energy vs AON*: sensing energy as a percentage of Always-ON.

**Baselines**, in three groups. All use the same low-level controller.

- *Other schedulers, B-COD planner frozen.* **Always-ON**. **Greedy-OFF**: hand-tuned rules (day camera off below 10 lux, night camera off above, LiDAR on only if the last sweep had a return within 15 m, GPS and IMU always on). **InfoGain-Greedy**: each second, power the one sensor whose analytic model promises the largest drop in belief entropy. **Random-1 / Random-2**: one or two random sensors each step.
- *Same SAC, different risk input.* **σ-Mean**: the average waypoint standard deviation instead of CVaR. **Sample-Spread**: no variance head; risk from the spread of 20 sampled trajectories.
- *Other planners.* **No-Belief Raster**: the diffusion model without the belief statistics. **Pure-RL**: one constrained SAC learns motion primitives and sensor bits together, trained for 50 million steps. **DESPOT-Lite**: online POMDP tree search with 5,000 particles.

**Table 1 of the paper, task performance (50 laps)**

| Method | Goal-reach % ↑ | Collision % ↓ | CVaR violations % ↓ |
|---|---|---|---|
| Always-ON | 100.0 | 0.5 | 0.1 |
| Greedy-OFF | 47.3 | 22.3 | 15.8 |
| InfoGain-Greedy | 89.9 | 6.1 | 4.3 |
| Random-1 | 18.5 | 34.5 | 28.6 |
| Random-2 | 29.1 | 30.1 | 22.8 |
| σ-Mean | 79.6 | 12.4 | 9.1 |
| Sample-Spread | 94.3 | 4.7 | 5.2 |
| No-Belief Raster | 67.8 | 17.4 | 13.2 |
| Pure-RL | 54.8 | 22.1 | 18.3 |
| DESPOT-Lite | 87.9 | 4.2 | 1.9 |
| **B-COD** | **97.9** | **0.9** | **0.5** |

**Table 1 of the paper, cost**

| Method | Mean sensors on / energy vs Always-ON % | Runtime ms / peak RAM MB |
|---|---|---|
| Always-ON | 5.0 / 100.0 | 14.9 / 305 |
| Greedy-OFF | 3.19 / 61.2 | 14.7 / 282 |
| InfoGain-Greedy | 2.65 / 49.8 | 26.8 / 403 |
| Random-1 | 1.0 / 24.2 | 13.6 / 277 |
| Random-2 | 2.0 / 38.9 | 13.7 / 281 |
| σ-Mean | 2.99 / 60.1 | 14.4 / 287 |
| Sample-Spread | 2.56 / 91.2 | 84.1 / 674 |
| No-Belief Raster | 4.05 / 68.2 | 14.1 / 279 |
| Pure-RL | 3.48 / 67.5 | 12.1 / 299 |
| DESPOT-Lite | 5.0 / 100 | 565.3 / 731 |
| **B-COD** | **2.08 / 42.3** | **14.3 / 284** |

**Table 2 of the paper: latency against workspace radius (average of 5 runs)**

| Radius r | InfoGain-Greedy | DESPOT-Lite | B-COD |
|---|---|---|---|
| 25 m | 7.5 ms | 565 ms | 9.8 ms |
| 40 m | 10.9 ms | 1,446 ms | 9.7 ms |
| 55 m | 14.6 ms | 2,737 ms | 9.6 ms |
| 70 m | 18.2 ms | 4,430 ms | 10.7 ms |
| 85 m | 18.7 ms | 6,536 ms | 10.4 ms |
| 100 m | 23.3 ms | 9,040 ms | 10.9 ms |

**Is the risk number calibrated?** Figure 4 compares predicted and measured error.

![Figure 4. Reliability diagram. x-axis: B-COD's predicted 1-σ error in metres. y-axis: the measured planar error. Points are 20 bins from a day run (blue crosses) and a night run (pink circles); the dashed diagonal is perfect calibration. The points follow the diagonal. Call-out A is a daytime moment with only the IMU on; call-out B is a night-time moment near a fountain with camera, LiDAR and GPS on. (From the paper.)](fig8.jpg)

The paper reports a mean calibration error of 6%. It discusses two moments. At call-out B (night, obstacle corridor with a fountain and a buoy) the scheduler powers LiDAR, night camera and IMU, and the predicted bound shrinks to 0.45 m against a true drift of 0.46 m. At call-out A (day, tens of metres from any hazard, IMU only) the bound widens to 1.85 m against a true error of 2.0 m.

Figure 3 shows the same behaviour along one lap.

![Figure 3, top. The lap seen from the shore. The white dashed line is the route; red circles are obstacles (fountains and buoys); the teal outlines mark a zone with high-quality EXO2 signal (left) and a GPS-denied zone (right). The boat is shown at t = 30, 68, 92 and 107 s. (From the paper.)](fig6.jpg)

![Figure 3, bottom. Predicted localization error in metres (blue) over the lap, with icons for the sensors that are powered at selected moments. Around 25 s, in open water, only the IMU runs and the error is allowed to grow toward 1 m. Around 62 s, in the GPS-denied zone, the prediction spikes and the scheduler switches sensors. Around 67–75 s, near obstacles, a camera comes on and the error drops to about 0.5 m. Around 90 s the EXO2 sonde is used. After 105 s, near the fountains with the camera occluded, the LiDAR is added. The annotations are the authors' interpretation. (From the paper.)](fig7.jpg)

**Which raster channels matter (appendix, 500 laps, 64×64 raster)**

| Variant | Goal-reach % | Collisions % / CVaR violations % | Sensor energy % |
|---|---|---|---|
| Full raster (5 channels) | 97.9 | 0.9 / 0.5 | 42 |
| Without log-determinant | 95.2 | 3.5 / 3.0 | 46 |
| Without circular variance | 94.8 | 4.7 / 3.8 | 47 |
| Without sine/cosine of yaw | 91.6 | 7.3 / 5.4 | 52 |
| Plus full covariance (8 channels) | 97.8 | 0.8 / 0.6 | 42 |
| Plus heading skew (6 channels) | 97.8 | 0.9 / 0.5 | 43 |
| Plus particle count (6 channels) | 98.0 | 0.9 / 0.6 | 43 |

**Which tail level (appendix, Unity simulator, all weights frozen)**

| | CVaR-90 | CVaR-95 | CVaR-99 |
|---|---|---|---|
| Goal-reach | 96.81% | 98.14% | 97.69% |
| Risk violations | 1.61% | 0.57% | 0.43% |
| Sensor energy vs Always-ON | 41.07% | 44.01% | 48.11% |

How to read these numbers:

- **The headline trade.** B-COD gives up 2.1 points of goal-reach against Always-ON (97.9 vs 100.0) and 0.4 points of collisions (0.9 vs 0.5) and saves 57.7% of the sensing energy. It averages 2.08 sensors on out of 5 switchable ones.
- **Fewer sensors is not the point; the right sensors is.** Random-2 uses almost the same number of sensors (2.0) and less energy (38.9%), and reaches 29.1% of goals.
- **Simple rules fail.** Greedy-OFF saves less energy (61.2%) and reaches under half the goals. InfoGain-Greedy, a principled one-step heuristic, gets to 89.9% but breaks the risk budget 4.3% of the time, about eight times more often than B-COD.
- **The tail statistic matters.** Feeding SAC the mean instead of CVaR costs 18 points of goal-reach and makes the policy keep about three sensors on (60.1% energy) while still violating the budget 9.1% of the time.
- **The variance head replaces sampling.** Sample-Spread estimates risk the literal way, from 20 sampled trajectories. It is nearly as successful (94.3%) but takes 84.1 ms instead of 14.3 ms, and its energy use is 91.2%.
- **RL alone does not get there.** Pure-RL, after 50 million steps, reaches 54.8% of goals with 22.1% collisions. The paper's explanation is that the joint action space makes exploration sparse.
- **Tree search plans well but too slowly.** DESPOT-Lite reaches 87.9% at 565 ms per decision, and its time grows to 9 s at a 100 m radius. B-COD stays between 9.6 and 10.9 ms because the belief crop is always resampled to the same size.
- **Runtime in Table 1 is the whole loop.** B-COD's 14.3 ms is rasterization + student + SAC. The appendix splits it as about 10.4 ms for diffusion plus rasterization and about 4.1 ms for SAC.

## Limitations

The authors list four.

- **Retraining for any sensor change.** The sensor mask is a learned embedding with fixed size and meaning. Adding a sensor, or swapping a LiDAR for a radar, requires new demonstrations and fine-tuning the whole model.
- **A static, pre-loaded semantic map.** Obstacle occupancy and GNSS visibility are given in advance. If the world changes, the planner may route through stale free space.
- **Binary sensors.** Each sensor is fully on or fully off. Reduced scan rates, lower resolution and duty cycling are not modelled.
- **Calibration holds only on the training distribution.** In conditions absent from the data, u_CVaR may understate the true error.

What we notice in addition.

- **One lake, 50 laps.** One lap is worth 2 points. The gap between 97.9% and Always-ON's 100.0% is a single lap, and so is most of the gap to Sample-Spread.
- **The risk statistic is under-specified.** As discussed in Step 5, a top-5% average over 8 waypoints is not well defined, and the paper does not explain how CVaR-90/95/99 differ in practice.
- **The proxy measures predicted, not actual, risk.** "CVaR violations" count how often the network's own forecast exceeds 2 m. The actual localization error is only checked through the reliability diagram. In call-out A the true error (2.0 m) is larger than the predicted bound (1.85 m) and sits exactly at the budget.
- **Why variance equals localization error is not derived.** The variance head is trained on the scatter of demonstration waypoints. That this scatter matches localization error rests on how the 16 replays were generated, which the paper describes in one sentence.
- **Energy excludes compute and thrust.** The paper says the IMU's 0.1 W "is dwarfed by the thrust module". So are, presumably, the other sensors; total mission energy saved is not reported.
- **The EXO2 sonde.** It is a water-quality probe. The paper treats it as a sensor that helps in "EXO2-rich zones" but does not explain how conductivity or temperature readings reduce pose uncertainty.
- **Numbers that disagree inside the paper.**
  - Latency: the main text gives about 10 ms for the student and 15 ms for the loop, and Table 1 gives 14.3 ms. Appendix A.2.2 gives 5.7 ms for the forward pass and 9.9 ms for the loop and says this matches Table 1. It does not.
  - The No-Belief ablation: the text says collisions "triple", but Table 1 shows 0.9% → 17.4%.
  - Sample size: the main text says Table 1 is over 50 laps; the appendix ablation repeats the same B-COD row and says 500 laps.
  - Sensor mask size: called 8-bit in A.2.1, N = 5 in A.3, "5-bit" in the dataset description; the boat has six sensors of which five are switchable.
  - InfoGain-Greedy is described as keeping every sensor off except one, yet its mean sensor count is 2.65.
  - Call-out A in Figure 4 points at roughly 1.45 m on both axes (our reading), while the text quotes 1.85 m and 2.0 m.
  - The appendix raster description mixes window sizes in cells and in metres (a 16 m window is mentioned, but the window is clipped to at least 32).
  - The student is "two orders of magnitude" faster than the teacher in the main text and "an order of magnitude" in the appendix.

## Questions you might have

**Q. A trajectory generator predicts where to go. Why would its variance say anything about localization error?**
Because of how the data were made. Each oracle drive was replayed 16 times with different sensors forced off and with noise, and the network sees the belief raster and the sensor mask as inputs. When sensing is poor, the demonstrated waypoints scatter more, and the Gaussian likelihood term forces the variance head to report that scatter. The paper then checks the result empirically (Figure 4, 6% mean error). It gives no derivation, so treat the link as learned and validated on this data, not guaranteed.

**Q. The abstract says "the spread of its denoising trajectories". Is the risk computed from many samples?**
No. That is the Sample-Spread baseline, which needs 20 samples and 84.1 ms. B-COD reads the spread from a variance head in the same single pass that produces the trajectory. The "spread" is predicted, not measured.

**Q. Why distill to one step instead of running the teacher with fewer steps?**
The paper's argument is that pruning steps heuristically degrades sample quality, while distillation with the KL term keeps both the path and the calibrated variances. The target is hard: under 10 ms on a Jetson Orin NX. The paper does not show the teacher run with, say, 5 or 10 steps, so the size of the quality loss is not quantified.

**Q. Why not let reinforcement learning choose both the motion and the sensors?**
The Pure-RL baseline does exactly that with the same 71-dimensional state, a 16-heading motion lattice and the sensor bits. After 50 million steps (about 6 days on 32 vCPUs) it reaches 54.8% of goals. B-COD's scheduler only has to learn N on/off bits from a compact risk signal, and trains in 2 million steps, about 20 CPU-hours.

**Q. What happens when a sensor fails or enters a denied zone?**
The mask and the belief are inputs, so the predicted variance rises as soon as the belief degrades. In the forced LiDAR outage the proxy went from 0.6 m to 1.8 m and the scheduler answered on the next cycle with both cameras and the sonde. The training randomised sensor dropouts (mean interval 45 s), so such events were inside the training distribution. A fault of a kind never simulated is the case the authors warn about.

**Q. Does the 2% violation target mean the boat is lost 2% of the time?**
No. It means the *predicted* risk may exceed 2 m in at most 2% of steps on average. B-COD measured 0.5%. Whether the real error exceeded 2 m is a separate question that the paper answers only through the calibration plot.

**Q. What would I need to reproduce this on my robot?**
A particle filter (or any estimator you can render as the five-channel raster), a prior map with obstacle, lighting and sensor-visibility layers, a simulator able to replay drives under forced sensor subsets, and per-sensor power figures. Training used eight A100 GPUs for 45 hours (teacher) and four for 13 hours (student). Inference runs on a Jetson Orin NX.

## Practical lens

**Where it fits a parking stack.** The useful part for parking is not the energy saving. It is the interface: the planner receives the localizer's uncertainty as an image and returns a short path plus a forecast of how that uncertainty will evolve. In a GNSS-denied garage the car's pose comes from SLAM whose quality changes along the route. It is good near distinctive structure and poor along rows of identical pillars and parking lines. A belief raster built from the SLAM covariance (or from several pose hypotheses when place recognition is ambiguous) could be one more input channel of a learned sampler. There is also a real kinship with the learned-sampling parking planner LA3T\* (T-ASE 2025): there, the network's confidence sets the share of learned samples; here, the network's predicted variance sets how much sensing is bought. Both let a learned self-assessment adjust a classical component.

**What would break on a real car.**

- **The objective.** A car's sensors draw little compared with the drivetrain, and safety practice keeps them on. The "switch" that matters on a car is compute: which perception or relocalization modules to run, or when to slow down. That needs a different cost vector and probably non-binary actions.
- **The prior map.** B-COD needs a surveyed map with a sensor-visibility layer. That layer would have to be built for every garage.
- **Aliasing.** Repetitive pillars give multi-modal beliefs with distant modes. The raster can show mass in two places, but it is clipped to 96 cells and three standard deviations, and the calibration claim only covers the training distribution.
- **The motion model.** Eight body-frame increments per second for a boat at up to 1 m/s is not a parking manoeuvre with gear changes and curvature limits.
- **Safety level.** 0.9% of laps end in a collision. With water around, that is acceptable. Between parked cars, it is not.

**What you could try in a week.** Skip diffusion and test the central claim on real logs. From recorded garage runs, build the five-channel raster from the SLAM covariance each second, add a map crop and a flag for which estimator inputs were active (AVM, LiDAR, wheel odometry). Train a small CNN with the Gaussian negative log-likelihood to predict the localization error one second ahead against a reference trajectory. Draw the reliability diagram of Figure 4. If the forecast is calibrated, it is a ready-made input for a planner.

**Paper opportunity.** Belief-conditioned sampling for parking. Feed the forecast risk to LA3T\* in two places: bias samples toward regions where localization is predicted to stay good, and inflate the collision margin with the predicted error instead of a fixed constant. The claim to test would be fewer scrapes and aborted manoeuvres under realistic SLAM drift, with weighted-GICP AVM SLAM as the localizer. It joins planning and SLAM, and this paper shows that reviewers accept a learned variance as the bridge when a reliability diagram backs it.

## Key terms

- **Belief**: the probability distribution over the robot's pose, given all past measurements and sensor choices.
- **Belief raster**: a 64×64×5 image of the belief around its mean: mass, sine and cosine of heading, log-determinant of position covariance, circular variance.
- **Sensor mask**: the binary vector a_t saying which sensors are powered.
- **Aleatoric variance**: the scatter in the data itself, predicted here per waypoint by a log-variance head.
- **Consistency distillation**: training a one-step student to reproduce the output of a multi-step diffusion teacher.
- **CVaR-95**: the mean of the worst 5% of values; here applied to the predicted waypoint standard deviations to get u_CVaR.
- **Constrained MDP**: a decision problem that minimises one cost while keeping the average of another below a limit.
- **Just-enough sensing**: powering the smallest sensor subset that keeps localization uncertainty low enough for the task.
