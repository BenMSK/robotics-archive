> **TL;DR** A diffusion model, conditioned directly on obstacle point clouds, generates a whole start-to-goal trajectory in 5 denoising steps. In the last steps a classical artificial potential field pushes waypoints away from the nearest obstacle points. When a moving pursuer appears, the planner does not start over: it adds a little noise to its current plan and denoises it again for a few steps with the pursuer added to the potential field. In mazes with 10 unseen obstacles the potential field raises success from 92.80% to 99.85%, and in pursuit-evasion the full method scores 84.2% against 70.0% for an SAC policy.

| At a glance | |
|---|---|
| **Task** | Plan a trajectory to a goal among static obstacles while evading a moving pursuer that is only seen at close range |
| **Input → output** | Obstacle point clouds (64 points per obstacle) + start + goal → a 48-waypoint trajectory of positions and velocities, refined at every control iteration |
| **Core idea** | Let a learned energy-based diffusion model propose the global route, let a potential field correct it locally in the final denoising steps, and replan by partially re-noising the current plan |
| **Tested on** | Maze2D with 6 and 10 obstacles, composed 3D scenes, a simulated pursuit-evasion task, and one demonstration with two 1/10-scale QCars |
| **Headline result** | Maze2D-10obs: 99.85% success vs 59.90% for MPD and 92.80% without the potential field. Pursuit-evasion score 84.2% vs 70.0% for SAC |
| **Code** | The paper points to https://github.com/wondmgezahu/RAMP for extra experiments and videos; it does not explicitly say the code is released |

## Why this paper

A planner on a real vehicle rarely gets a clean map and a static world. It gets a cloud of range points from a LiDAR or a depth camera, and something in the scene moves: a pedestrian stepping out between parked cars, another car backing out of a slot. The planner has to produce a sensible route from the points alone and then keep adjusting it, several times a second, as the moving thing gets closer.

Learned planners and classical reactive methods fail in opposite ways here. A diffusion planner knows what good routes look like but is slow to sample and only approximately respects obstacles it has not seen before. An artificial potential field reacts instantly to whatever is nearby but has no idea where the goal lies beyond the next obstacle. This paper bolts the second onto the first, at a very specific place: inside the last denoising steps.

Read it for two tricks that carry over to any diffusion planner: a cheap, gradient-free obstacle correction during sampling, and warm-started replanning by partial re-noising.

## Before you read

- **Diffusion planner.** A trajectory is treated like an image: a 48 × d array of waypoints. Training adds Gaussian noise to good trajectories and teaches a network to predict that noise. At test time the planner starts from pure noise and removes the predicted noise step by step until a clean trajectory is left. Start and goal are enforced by overwriting the first and last waypoint after every step.
- **Energy-based parameterisation.** Normally the network outputs the noise vector directly. Here it outputs one scalar, an **energy** E, and the noise prediction is the gradient of E with respect to the trajectory. Low energy means "this looks like a good trajectory". The benefit: energies from several models or several conditions can simply be added, and the gradient of the sum is the sum of the gradients. The cost: one extra backward pass per step.
- **Classifier-free guidance (CFG).** Train one network both with its condition (the obstacles) and, some of the time, with the condition blanked out. At test time compute both predictions and extrapolate away from the unconditional one. This exaggerates whatever the condition changes, here "bend the path because of these obstacles".
- **Artificial potential field (APF).** A classical reactive method. Obstacles exert a repulsive force that grows as you approach them, the goal attracts, and the robot follows the net force. It is fast and needs no map beyond the nearest obstacle, but on its own it gets stuck in local minima, for example in front of a U-shaped obstacle.
- **Pursuit-evasion.** An **evader** must reach a goal. A **pursuer** chases it. Here the evader is the robot being planned for, it is always faster than the pursuer, and it only detects the pursuer inside a radius r_detect.

## The problem

| Approach | How it works | Where it fails (as the paper argues) |
|---|---|---|
| Sampling-based planners (RRT-Connect, BIT\*) | Grow a tree or graph of random collision-free samples | Jerky paths that need post-processing; sampling becomes inefficient |
| Optimization-based planners (CHOMP, GPMP) | Improve a trajectory with gradients | Only locally optimal |
| Diffusion planners (Diffuser, MPD) | Denoise a whole trajectory from a learned distribution | Iterative sampling is slow for real-time use; in this paper's tests MPD often collides in unseen obstacle layouts |
| Potential-based diffusion planning (the closest prior work) | Learn separate energy functions that can be composed at test time | Needs explicit knowledge of obstacle locations, not raw points |
| Artificial potential fields | Follow repulsive and attractive forces | No global plan; local minima |
| Deep RL policies (SAC, DQN) | Learn a reactive policy by trial and error | Poor generalization to new scenes, overfitting |

The paper's target is the gap between the third and fifth rows: keep the global, multi-route knowledge of a diffusion model, and add the reflexes of a potential field, with obstacles given only as points.

## Key idea

Three pieces, each small.

1. **Condition on points.** Each obstacle is a little cloud of points. An encoder turns the whole scene into a latent vector, and the diffusion model attends to it. No occupancy grid, no signed distance field, no list of obstacle shapes.
2. **Push in the last steps.** During the final denoising steps, after the network has proposed a nearly clean trajectory, every waypoint is nudged directly away from its nearest obstacle point. The nudge decays exponentially with distance, so waypoints in the open are left alone.
3. **Refine, do not restart.** When the pursuer comes within detection range, add a small amount of noise to the current plan, run a few denoising steps with the pursuer added as one more repulsive point, pick the best of a batch, execute one step, repeat.

**An analogy.** Think of a taxi driver with parking sensors. The driver's experience (the diffusion model) supplies the route: which aisle, which side of the pillar. The parking sensors (the potential field) know nothing about routes; they only beep louder as something gets close, and the driver shifts a few centimetres away. When a cyclist cuts in, the driver does not replan the trip from the hotel. They wobble the next stretch of the route in their head, settle on a version that leaves room for the cyclist, and carry on.

| | Before | This paper |
|---|---|---|
| Obstacle input | Known geometry or a map | Raw point clouds, 64 points per obstacle |
| Obstacle avoidance at sampling time | Whatever the network learned, or gradient guidance | Learned energy plus an explicit repulsive push in the last steps |
| Reaction to a moving agent | Full resampling, or a separate reactive policy | A few denoising steps from a slightly noised copy of the current plan |

![Figure 1. The three phases in one picture. Light blue blobs are obstacles (high potential), dark purple is free space. The green star is the evader, the light dotted line its history, the orange dotted line its planned path, the red disc the pursuer. (1) The high-level plan runs close to the pursuer. (2) Small noise is added to the remaining path. (3) Denoising with the potential field gives a path that swings away from the pursuer. (From the paper.)](fig1.jpg)

In Figure 1, compare the orange path in panel 1 and panel 3 just to the right of the green star. In panel 1 it passes right beside the red pursuer. In panel 3 it first steps away from the pursuer and then rejoins the old route. Panel 2 is the intermediate state: the same path with noise sprinkled on it.

## How it works

```flow
1. Encode the obstacles | A PointNet-style encoder with set-transformer blocks turns the obstacle points into a 320-dimensional latent.
2. Train the energy model | A temporal U-Net learns an energy whose gradient predicts the noise, with the obstacle condition dropped 20% of the time.
3. Sample a global trajectory | 5 DDIM steps with classifier-free guidance (scale 2.0) from pure noise, for a batch of candidates.
4. Push with the potential field | In the final steps each waypoint is moved away from its nearest obstacle point.
5. Compose obstacle sets | For scenes larger than the training ones, add the guidance terms of several obstacle sets.
6. Refine against the pursuer | Add small noise to the current plan and denoise a few steps, with the pursuer in the potential field when it is within r_detect.
7. Smooth, select, execute | Velocity-limited smoothing, pick the cheapest collision-free candidate, move one step, repeat.
```

![Figure 2. The pipeline. Stage I (top): obstacle point clouds go through the point cloud encoder; the diffusion model, conditioned on the encoded features by cross-attention, outputs B candidate trajectories. Stage II (bottom): the best trajectory gets small noise added, is denoised again, pushed by the APF, and the best candidate becomes the new plan; the evader moves one step, the pursuer moves, and the loop repeats. (From the paper.)](fig2.jpg)

Figure 2 has two rows. The top row runs once and produces the first full plan. The bottom row is a loop that runs at every iteration while the evader is moving.

### Step 1: Encode the obstacles

Each obstacle is represented by 64 points sampled from its surface and interior, in 2D or 3D. A scene with N obstacles is therefore an array of size N × 64 × D with D = 2 or 3.

The encoder first extracts per-point features in the style of PointNet (the same small network applied to every point, so the order of the points does not matter), then passes them through set-transformer blocks, which let the points and obstacles attend to each other. The output is a 320-dimensional latent that the paper describes as a multi-scale scene representation.

This latent enters the trajectory network through **cross-attention** layers at several resolutions of a temporal U-Net. In cross-attention the trajectory features ask "which parts of the scene matter for this stretch of path?", and the obstacle features answer.

The encoder is not pretrained separately. According to the implementation section it is trained end to end with the diffusion model. (The caption of the paper's Figure 2 calls it "pre-trained", meaning already trained by the time of planning.)

### Step 2: Train the energy model

The training objective is

```
L = ‖ ε − ∇_τ E_θ( τ_t , t , z ) ‖²
```

`τ_t` is a demonstration trajectory with noise `ε` added at noise level `t`. `z` is the obstacle latent. `E_θ` is the scalar energy the U-Net outputs. `∇_τ` is the gradient with respect to the trajectory. In words: the gradient of the energy should equal the noise that was added. So walking against the energy gradient removes noise.

During training, obstacle points are randomly dropped with probability 0.2 (conditional dropout). This is what makes classifier-free guidance possible later: the same network learns the distribution of trajectories given the obstacles and the unconditional "what do trajectories look like at all" prior.

**Data.** Following MPD, demonstrations come from a classical pipeline: RRT-Connect finds a path, a B-spline smooths it, and GPMP optimises it. The training set has 2,000 obstacle configurations, each with 20 start-goal pairs and 25 different trajectories per pair, which is 1,000,000 trajectories by our multiplication. Each trajectory has 48 timesteps of dimension d = 4 in 2D (position and velocity) or d = 6 in 3D.

**Training settings.** 100 diffusion steps, batch size 128, learning rate 1e-4, on one NVIDIA RTX 2080 Ti. The U-Net follows MPD and potential-based diffusion planning, with residual temporal blocks.

### Step 3: Sample a global trajectory

Sampling starts from Gaussian noise τ_N and repeats the following for each step t. First, two gradients are computed and combined:

```
e_cond   = ∇_τ E_θ( τ_t , t , z )       with the obstacles
e_uncond = ∇_τ E_θ( τ_t , t , 0 )       with the obstacles blanked
e_comb   = (1 + w) · e_cond − w · e_uncond
```

`w` is the guidance scale. The paper uses w = 2.0, so e_comb = 3·e_cond − 2·e_uncond. A one-number example for a single coordinate: if e_cond = 0.4 and e_uncond = 0.1, the obstacles changed the prediction by 0.3, and e_comb = 1.2 − 0.2 = 1.0. That equals the unconditional 0.1 plus three times the obstacle-induced change. Guidance amplifies what the obstacles ask for.

Then the denoised mean and the next sample are

```
μ_t     = ( τ_t − (1 − α_t) / √(1 − ᾱ_t) · e_comb ) / √α_t
τ_{t−1} = μ_t + σ_t · ξ ,      ξ ~ N(0, I)
```

`α_t` and `ᾱ_t` (the running product of the α's) come from the noise schedule, and `σ_t` is the step's noise level. This is the standard update of a denoising diffusion model: subtract the predicted noise, rescale, add back a smaller amount of fresh noise (none in the last step). After every step the first waypoint is overwritten with the start state and the last with the goal state.

The algorithm in the paper is written in this DDPM form, while the implementation section says sampling uses DDIM with 5 steps. A whole batch of B trajectories is sampled in parallel. The paper does not give B.

### Step 4: Push with the potential field

In the final denoising stages, when t < N_apf, a repulsive force is added to the denoised mean before the noise is added:

```
d = x − NP(x, O)                         vector from the nearest obstacle point to the waypoint
F(x, O) = γ · exp( −‖d‖ / d_thresh ) · d / ‖d‖
τ_{t−1} = μ_t + F( μ_t , O ) + σ_t · ξ
```

`x` is one waypoint of μ_t. `NP(x, O)` is the nearest point in the obstacle cloud O, found with a KD-tree. `d / ‖d‖` is the unit direction pointing away from that point. `γ` sets the strength and `d_thresh` the range. The force is largest at the obstacle and falls off exponentially.

Toy numbers for illustration, not from the paper: γ = 0.05 and d_thresh = 0.1 in a workspace that spans −1 to 1.

| Distance to nearest obstacle point | Size of the push |
|---|---|
| 0.05 | 0.05 × e^(−0.5) ≈ 0.030 |
| 0.10 | 0.05 × e^(−1) ≈ 0.018 |
| 0.20 | 0.05 × e^(−2) ≈ 0.007 |
| 0.50 | 0.05 × e^(−5) ≈ 0.0003 |

So a waypoint at (0.30, 0.10) whose nearest obstacle point is at (0.30, 0.05) moves to (0.30, 0.13). A waypoint half a workspace away from everything does not move in any visible way.

Three design choices are worth spelling out.

- **Why only the last steps?** Early in denoising the trajectory is mostly noise, and pushing noise away from obstacles means nothing. The paper's stated aim is to guide the proposals away from obstacles "with minimal interference to the overall trajectory distribution".
- **Why does the local-minimum problem of APF not bite?** There is no attractive force and no gradient descent on the potential. The route comes from the diffusion model. The APF is a one-shot nudge per step on a trajectory that already reaches the goal.
- **Why is it cheap?** It needs a nearest-neighbour query per waypoint and no gradient through any network. It works on the same raw points the encoder sees.

The paper does not give γ, d_thresh or N_apf.

### Step 5: Compose obstacle sets

Because the model is energy-based, several conditions can be combined by adding their guidance terms:

```
e_comb = e_uncond + Σ_i  w_i · ( e_cond^i − e_uncond )
```

`e_cond^i` is the conditional gradient for the i-th set of obstacles and `w_i` its guidance scale. Each bracket is "what obstacle set i wants to change", and the changes are summed. With a single set and w_1 = 1 + w this is exactly the formula of Step 3 (our check).

This is how the paper handles scenes bigger than anything in training. The 3D model was trained on 10-obstacle scenes only. At test time a 20-obstacle scene is split into two 10-obstacle sets, each is encoded separately, and the two guidance terms are added.

![Figure 4. A 3D scene with box and sphere obstacles, 20 in total, made by composing two 10-obstacle configurations. The orange line is the planned trajectory from the green start to the purple goal. (From the paper.)](fig4.jpg)

Figure 4 shows such a composed scene. The paper's appendix repeats this with 25 obstacles, and also shows 2D scenes with L-shaped obstacles.

![Figure 8. Two 2D scenes with concave, L-shaped obstacles (blue). The orange trajectory runs from the green start to the purple goal and bends around the inner corners. (From the paper's appendix.)](fig10.jpg)

Figure 8 matters because concave obstacles are the textbook failure case of potential fields. The two examples show the combined planner going around the L-shapes. The paper gives no numbers for these scenes.

### Step 6: Refine against the pursuer

The pursuer is a sphere of radius r_P that moves straight toward the evader:

```
p_{t+1} = p_t + Δt · v · k_p · ( s_t − p_t ) / ‖ s_t − p_t ‖
```

`p_t` and `s_t` are the pursuer and evader positions, `v` the pursuer speed and `k_p` a pursuit-strength gain. The evader must keep ‖τ(t) − p(t)‖ > r_safe, and it only sees the pursuer within r_detect.

The paper first names the obvious solution: at every time step, run the full sampler of Steps 3–5 with the pursuer's present and predicted positions as one more composed obstacle set. It rejects this as "relatively slow". The proposed loop (the paper's Algorithm 2) does this instead at every iteration t:

1. Move the pursuer.
2. Take the current plan τ_high and add small Gaussian noise: τ_M = τ_high + σ·ξ.
3. Copy it B times to get a batch of candidates.
4. Run M denoising steps (the same guided update as Step 3). In the last ones, apply the APF: against the static obstacles always, and against the pursuer too if it is within r_detect of the evader's current waypoint.
5. Smooth, select the best candidate and execute one step (Step 7).

In the paper's words this "amounts to running just a few denoising steps, starting from the current trajectory, as opposed to a complete reverse diffusion". The small noise is what lets the plan change: it turns the current trajectory into a slightly blurred one, and the denoiser then pulls it back to a *nearby* clean trajectory, which may pass on the other side of the pursuer. The values of σ, M and B are not given.

### Step 7: Smooth, select, execute

**Smoothing.** Where the already executed states meet the newly planned ones, there can be a jump. Algorithm 3 replaces a short window of n steps (the experiments use 2 or 3) by a straight, velocity-limited segment:

```
v_tar  = ( pos_2 − pos_1 ) / ( n · Δt )
v_base = v_tar                         if ‖v_tar‖ ≤ v_max
v_base = v_max · direction of v_tar    otherwise
w_k    = pos_1 + k · Δt · v_base ,     k = 1 … n
```

The waypoints `w_k` and the constant velocity `v_base` replace that window. Toy numbers for illustration, not from the paper: the two positions are 0.3 apart, n = 3, Δt = 0.1, v_max = 0.8. Then v_tar = 1.0 is too fast, v_base is clamped to 0.8, and the three new waypoints are 0.08, 0.16 and 0.24 along the line. The planned jump is cut down to what the robot can actually do.

**Selection.** Candidates that collide are discarded. Among the rest, the one with the lowest cost is chosen:

```
cost(τ) = w_l · L(τ) + w_s · S(τ)
```

`L` is path length, `S` a smoothness measure, and `w_l`, `w_s` their weights (not given).

**Execution and history.** The evader moves to the next state of the chosen trajectory. That state is appended to a history H. In the next iteration the beginning of the trajectory is overwritten with H and the end with the goal, the same hard conditioning as in Step 3, so the denoiser only reshapes the future. The loop ends when the evader is within ε of the goal.

## Worked example

**Part 1. One waypoint through one refinement.** Toy numbers for illustration, not from the paper. The current plan has a waypoint at (0.00, 0.20). The pursuer has just come into detection range and sits at (0.00, 0.12), and a pillar's nearest point is at (0.30, 0.20).

| Stage | What happens to this waypoint |
|---|---|
| Add small noise | It lands at (0.02, 0.19). |
| Guided denoising steps | The network pulls it back toward a clean path. It knows the pillar through the point cloud, but it does not know the pursuer. Say it returns to (0.01, 0.20). |
| APF, static obstacles | Nearest obstacle point is 0.29 away: push ≈ 0.05 × e^(−2.9) ≈ 0.003 to the left. Negligible. |
| APF, pursuer | The pursuer is 0.08 below: push ≈ 0.05 × e^(−0.8) ≈ 0.022 upward. The waypoint moves to about (0.01, 0.22). |
| Next iteration | The pushed plan is the new starting point, so the pushes accumulate over iterations while the pursuer stays close. |

The pursuer never goes through the network. It exists only as one more point in the potential field, which is why this step is cheap.

**Part 2. The paper's simulated chase.**

![Figure 5, panel (a): our method. Five snapshots from left to right. Grey squares are obstacles. The evader starts at the green dot (top left) and must reach the purple dot inside the light green safe zone. The red disc is the pursuer with its pale yellow detection zone; the dark red curve is the pursuer's path so far. The thin orange line is the evader's current plan. (From the paper.)](fig5.jpg)

Read Figure 5(a) from left to right (the description is read off the figure). In the first frame the plan is the direct route, and it runs straight through the pursuer's zone, because the pursuer is not yet detected. In frames 2 and 3 the pursuer has moved up toward the evader, and the plan has bent to pass on its right. In frames 4 and 5 the evader continues down the right side while the pursuer curls after it, and the evader reaches the safe zone.

![Figure 5, panel (b): the SAC policy in the same scene. The evader leaves the start, runs along the top edge and ends near the top-right obstacle while the pursuer closes in. It never turns toward the goal. (From the paper.)](fig6.jpg)

Figure 5(b) is the SAC baseline in the same layout, which the paper describes as an unseen obstacle configuration. The policy moves along the top wall and stalls near the upper-right obstacle. The paper's summary is that SAC "struggles in unseen configurations".

**Part 3. The hardware run.**

![Figure 7. Top: executed trajectories on the real robots. The evader (blue) drives from the upper right to the safe zone at the lower left; the pursuer (red) loops after it. Grey squares are the 4 known obstacles, dark red squares the 2 unseen ones. Bottom: the lab, with traffic cones as obstacles. (From the paper.)](fig9.jpg)

Two Quanser QCars (1/10-scale cars with an IMU, an RGB-D camera, a LiDAR and motion-capture markers) play evader and pursuer in a 6 m × 6 m area with 6 obstacles, 4 of them known and 2 unseen. In Figure 7 the blue evader path passes to the right of both unseen obstacles and curves into the safe zone. With an NVIDIA RTX 3080 Ti connected to the car, one iteration takes 0.15 s.

## Results

**Static setup.** Maze2D with 6 or 10 obstacles. Evaluation uses 100 obstacle configurations not seen in training, each with 20 start-goal pairs. Baselines: **RRTC-GPMP** (the classical pipeline that produced the training data), **BIT\*** (an asymptotically optimal sampling-based planner), **MPD** (Motion Planning Diffusion), and **Diff-base**, the paper's model without the APF. **Diff-APF** is the full method.

**Metrics.**

- **Success rate**: share of planning problems for which at least one trajectory in the sampled batch is collision-free.
- **Collision intensity**: share of waypoints that are in collision.
- **Waypoint variance**: how different the trajectories in a batch are. Higher means more diverse routes.
- **Path length** and **computation time** (average sampling time).

**Maze2D, 6 obstacles**

| Method | Success % / collision intensity % | Waypoint variance / path length | Time (s) |
|---|---|---|---|
| RRTC-GPMP | 100.00 ± 0.00 / 0.00 ± 0.00 | 1.89 ± 0.27 / 1.78 ± 0.07 | 3.4 ± 0.02 |
| BIT\* | 99.55 ± 1.43 / 0.52 ± 0.13 | 0.28 ± 0.05 / 1.46 ± 0.06 | 0.32 ± 0.01 |
| MPD | 78.8 ± 9.06 / 7.94 ± 2.06 | 0.26 ± 0.08 / 1.58 ± 0.07 | 2.11 ± 0.03 |
| Diff-base | 99.80 ± 1.21 / 1.94 ± 1.17 | 1.56 ± 0.31 / 1.84 ± 0.08 | 0.29 ± 0.01 |
| Diff-APF | 100.00 ± 0.00 / 0.35 ± 0.19 | 1.75 ± 0.29 / 1.90 ± 0.09 | 0.47 ± 0.03 |

**Maze2D, 10 obstacles**

| Method | Success % / collision intensity % | Waypoint variance / path length | Time (s) |
|---|---|---|---|
| RRTC-GPMP | 100.00 ± 0.00 / 0.00 ± 0.00 | 2.40 ± 0.37 / 1.87 ± 0.08 | 3.43 ± 0.03 |
| BIT\* | 99.80 ± 1.21 / 0.79 ± 0.16 | 0.50 ± 0.09 / 1.55 ± 0.08 | 0.32 ± 0.01 |
| MPD | 59.90 ± 13.35 / 11.57 ± 2.25 | 0.31 ± 0.19 / 1.58 ± 0.09 | 2.11 ± 0.02 |
| Diff-base | 92.80 ± 5.84 / 7.00 ± 1.63 | 1.02 ± 0.30 / 1.78 ± 0.10 | 0.3 ± 0.01 |
| Diff-APF | 99.85 ± 0.85 / 2.90 ± 1.07 | 1.94 ± 0.60 / 2.10 ± 0.22 | 0.6 ± 0.05 |

![Figure 3. A Maze2D scene with grey training-style obstacles and a diagonal band of red obstacles that were not in training. Left: the MPD trajectory (black) cuts straight through the red band. Right: this paper's trajectory (orange) goes around it. (From the paper.)](fig3.jpg)

Figure 3 is the qualitative version of the MPD rows. Both planners connect the same start (top left) and goal (bottom right). MPD's path ignores the new red obstacles; the proposed planner routes around their upper end.

**Pursuit-evasion.** One unseen environment with a moving pursuer, 5 runs of 100 start-goal pairs each. **SAC** is a Soft Actor-Critic policy. **Diff-SAPF** applies the APF to static obstacles only, not to the pursuer. The **Score** combines reaching the goal and avoiding collisions (with obstacles or the pursuer); the paper does not give its formula. **PL** is path length.

| Method | Score % | Path length |
|---|---|---|
| SAC | 70.0 | 3.20 |
| Diff-base | 30.6 | 1.54 |
| Diff-SAPF | 57.6 | 1.65 |
| Diff-APF | 84.2 | 1.69 |

**Sampling steps.** The ablation varies the number of DDIM steps (5, 10, 20, 50).

![Figure 6, panels (a) and (b). Left: success rate. Right: collision intensity. Horizontal axis: number of DDIM sampling steps. Green = Diff-base on 6 obstacles, blue = Diff-APF on 6 obstacles, yellow = Diff-base on 10 obstacles, purple = Diff-APF on 10 obstacles. Look at the yellow bars against the purple ones. (From the paper.)](fig7.jpg)

![Figure 6, panel (c). Sampling time in seconds against the number of DDIM steps, same colours. The purple bar (Diff-APF, 10 obstacles) reaches about 6.7 s at 50 steps. (From the paper.)](fig8.jpg)

In Figure 6 the yellow bars (no APF, 10 obstacles) stay near 93% success and 6–7% collision intensity however many steps are used, while the purple bars (with APF) stay near 100% and 2–3%. The values below are read off the plot and are approximate.

| DDIM steps | Collision intensity %: base / APF (10 obstacles) | Sampling time s: base / APF (10 obstacles) |
|---|---|---|
| 5 | 7.0 / 2.9 | 0.3 / 0.6 |
| 10 | 6.3 / 2.3 | 0.6 / 1.2 |
| 20 | 6.1 / 2.2 | 1.2 / 2.5 |
| 50 | 6.0 / 2.25 | 2.95 / 6.7 |

**Timing on the robot.** 0.15 s per iteration for this method, against 0.73 s for MPD and 0.3 s for BIT\*. SAC takes 0.0004 s per action, but it outputs one action, not a trajectory.

How to read these numbers:

- **The APF is what fixes unseen layouts.** On 10 obstacles it lifts success from 92.80% to 99.85% and cuts collision intensity from 7.00% to 2.90%. More denoising steps do not do the same job: the base model's collision intensity only moves from about 7.0% to 6.0% between 5 and 50 steps (read off the plot).
- **The APF also increases diversity.** Waypoint variance rises from 1.02 to 1.94 on 10 obstacles. Our reading: without the push, many of the diverse candidates clip an obstacle, and the ones that survive are similar to each other.
- **It is not free.** Sampling time goes from 0.29 to 0.47 s and from 0.3 to 0.6 s, and paths get longer (1.84 → 1.90 and 1.78 → 2.10).
- **Against classical planners the picture is mixed.** RRTC-GPMP is perfect but takes 3.4 s. BIT\* is as successful as Diff-APF (99.55% and 99.80%), faster (0.32 s), gives shorter paths (1.46 and 1.55) and, on 10 obstacles, has lower collision intensity (0.79% vs 2.90%). What Diff-APF offers over BIT\* in these tables is diversity (1.75 vs 0.28) and the fast replanning mode.
- **"Success" is per batch.** A problem counts as solved if one trajectory of the batch is collision-free. A collision intensity of 2.90% says that individual trajectories still touch obstacles.
- **For the chase, the pursuer term is essential.** Without any APF the score is 30.6%. APF on static obstacles alone gives 57.6%, still below SAC's 70.0%. Only with the pursuer in the field does it reach 84.2%. SAC's paths are about twice as long (3.20 vs 1.69).
- **More steps mostly cost time.** The paper says collision intensity stabilises after 20 steps and sampling time grows about 9× from 5 to 50 steps. Read off the plot, the 9× holds for the base model; with APF on 10 obstacles it is closer to 11×.
- **Small inconsistencies.** The conclusion calls the 84.2% a "success rate", while the table calls it a score. Timing differs between sections (MPD 2.11 s in the table, 0.73 s on the robot; this method 0.47–0.6 s for a full sample, 0.15 s per refinement iteration), presumably because of different hardware and because a refinement iteration is shorter than a full sample. The caption of Figure 3 writes "MDP" for MPD.

## Limitations

What the authors state as future work:

- **Scalability of pursuit-evasion** as the number of obstacles increases.
- **APF parameters are set by hand.** They plan to learn them.

What we notice:

- **A point robot.** The trajectory is positions and velocities of a point. There is no heading, no curvature limit and no vehicle footprint, although the hardware is a car-like robot. The only dynamic constraint is the velocity clamp in the smoothing step.
- **Small, sparse worlds.** 6 to 10 box obstacles in a square workspace, and a 6 m × 6 m lab with 6 cones. Nothing resembles a narrow passage.
- **Not collision-free.** 2.90% of waypoints still collide on 10 obstacles, and collision is checked at waypoints.
- **The push is applied after the network.** Moving waypoints sideways can break the smoothness and the position-velocity consistency the network produced. The paper does not measure this.
- **Nearest point only.** A waypoint between two obstacles is pushed away from the nearer one, possibly toward the other. With points sampled from the interior as well as the surface, the push direction for a waypoint already inside an obstacle is not obviously outward. This is our reading; the paper does not discuss it.
- **A simple adversary.** The pursuer heads straight for the evader and is always slower. One environment is tested. The SAC baseline's training setup is not described.
- **Missing numbers.** γ, d_thresh, N_apf, B, M, the refinement noise σ, r_detect, r_safe, the cost weights and the score formula are not in the paper. There is no ablation of any of them. The hardware result is a single run.

## Questions you might have

**Q. The diffusion model already sees the obstacles. Why does it need a potential field?**
Because a learned model only approximately respects obstacles in layouts it has not seen. On 10 unseen obstacles the model alone leaves 7.00% of waypoints in collision. The potential field is a deterministic correction that uses the true obstacle points at test time, and it brings that to 2.90% and the success rate from 92.80% to 99.85%.

**Q. Potential fields are known for local minima. Why not here?**
The classical failure happens when the robot follows the field to find its way and attraction and repulsion cancel. Here the field does not find the way. The diffusion model supplies a complete start-to-goal trajectory, with both ends pinned, and the field only displaces waypoints that are close to an obstacle. The appendix shows two scenes with L-shaped obstacles handled correctly, without numbers.

**Q. Why an energy-based model instead of the usual noise-prediction network?**
For composition. With energies, the guidance terms of several obstacle sets can be added, which lets a model trained on 10-obstacle scenes plan in a 20- or 25-obstacle scene. The price is an extra backward pass through the network at each step to get the gradient of the energy.

**Q. How can it replan in 0.15 s when a full sample takes about half a second?**
It does not sample from scratch. It perturbs the plan it already has with a small noise and runs only a few denoising steps, so most of the work of finding a route is reused. The pursuer is handled by the potential field alone, which costs a nearest-neighbour query. The paper does not say how many refinement steps are used.

**Q. Why is the score without APF only 30.6%, far below SAC?**
The diffusion model was trained on static obstacles and has no input for the pursuer. Without the APF, nothing in the loop reacts to the pursuer at all, so the evader follows its static plan and gets caught. This is our reading of the ablation; the paper only reports the numbers.

**Q. Is this better than just running BIT\* again and again?**
The paper's own tables do not show that for static scenes: BIT\* is as reliable, faster and shorter. On the robot, the per-iteration time is 0.15 s vs 0.3 s. A replanning BIT\* is not evaluated in the pursuit-evasion task, so the comparison that would answer this question is missing.

**Q. What would I need to reproduce it?**
An MPD-style data pipeline (RRT-Connect, B-spline, GPMP) to generate about a million trajectories over 2,000 obstacle layouts, one RTX 2080 Ti for training, and guesses for the unlisted hyperparameters. The paper links a GitHub repository for additional experiments and videos.

## Practical lens

**Where it fits a parking stack.** The structure is the same split used by learned-sampling parking planners: something learned supplies the global shape, something classical handles the tight local part. In a learned committed trajectory distribution planner (IROS 2023) and in LA3T\* (T-ASE 2025) the learned part is a sampling distribution and the classical part is RRT\* with a target tree. Here the learned part emits whole trajectories and the classical part is a potential field. Two elements could plug in directly. The point-cloud conditioning means obstacle input straight from LiDAR returns, with no map-building step in between. And refinement by partial re-noising is a replanning scheme for moving cars and pedestrians in an aisle that reuses the previous plan instead of discarding it.

**What would break on a real car.**

- **Nonholonomic constraints.** The planner moves a point. A sideways push on a waypoint is a motion a car cannot make. Continuous curvature, the reason continuous-curvature target-tree planners exist, is not represented anywhere.
- **Narrow spaces.** Parking is the regime where clearance on both sides is tens of centimetres. A nearest-point repulsion with an exponential tail will either be too weak to matter or push the path into the opposite car.
- **Collision rate.** 2.90% colliding waypoints, with success defined as one clean trajectory in a batch, is not a number anyone could put on a vehicle without a verified checker behind it.
- **Compute.** 0.15 s per iteration is measured with an RTX 3080 Ti connected to a 1/10-scale car, not on an onboard computer.
- **Scale of the scene.** Training scenes have 6–10 compact obstacles. A parking level has hundreds of cars and pillars; composition by adding guidance terms has only been shown up to 25.

**What you could try in a week.** Test the partial re-noising idea in isolation, since it does not depend on the potential field. Take any trajectory diffusion model trained on a sampling-based planner's output in a 2D lot. Insert a moving obstacle into an aisle and compare two replanning modes at equal network evaluations: full resampling from noise, and "add small noise, denoise k steps". Measure how far the plan jumps between consecutive cycles and how often it stays feasible. Then replace the paper's point push by a collision checker used as a selection filter on the batch, which keeps the kinematics the model learned.

**Paper opportunity.** A curvature-aware version of the last-step correction. Instead of displacing waypoints one by one, project the nearly denoised trajectory onto the set of continuous-curvature paths, or hand its final stretch to a target tree, so the output is drivable by construction. "Diffusion for the route, target tree for the slot, re-noising for dynamic agents" would be a concrete hybrid, evaluated in narrow parking where this paper's point model does not apply. The authors' own open item, learning the APF parameters, is a second, smaller direction.

## Key terms

- **Energy-based diffusion model**: a diffusion model whose network outputs a scalar energy; the noise prediction is the gradient of that energy with respect to the sample.
- **Classifier-free guidance (CFG)**: sampling with an extrapolation between conditional and unconditional predictions of one network, to strengthen the effect of the condition.
- **Artificial potential field (APF)**: a reactive planning method in which obstacles repel and goals attract; here only an exponential repulsion is used.
- **Compositional sampling**: adding the guidance terms of several conditions (here obstacle sets) so that the sample respects all of them.
- **Hard conditioning**: overwriting chosen waypoints (start, goal, executed history) with their known values after every denoising step.
- **Collision intensity**: the share of waypoints that lie inside obstacles.
- **Pursuit-evasion**: a task in which an evader must reach a goal while a pursuer tries to catch it.
- **DDIM**: a sampler that reaches a clean sample in far fewer steps than the diffusion model was trained with (here 5 instead of 100).
