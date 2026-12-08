> **TL;DR** SanD-Planner is a mapless local planner. It looks at four depth images and a goal point, and a diffusion model generates eight B-spline control points instead of a list of waypoints. A hand-written distance-field critic then picks the safest of the sampled curves. Trained on only 500 expert runs, 0.25% of what the NavDP baseline used, it reaches 90.1% success in a cluttered benchmark and 72.0% in photorealistic indoor scenes (NavDP: 89.8% and 65.7%), and it runs on a real quadruped without fine-tuning.

| At a glance | |
|---|---|
| **Task** | Mapless local navigation: reach a point goal a few metres away through clutter, using depth only |
| **Input → output** | 4 depth frames + relative goal (x, y, z) + previous heading → 8 control points of a clamped cubic B-spline (about 6 m of path) |
| **Core idea** | Let diffusion generate B-spline control points, which are smooth by construction and keep far-field errors local, and let an analytic ESDF critic choose among K samples |
| **Tested on** | InternNav benchmark (ClutteredEnv 2,020 episodes, InternScenes 4,040 episodes); zero-shot on a Unitree Go2 |
| **Headline result** | 90.1% / 72.0% success with 500 demonstrations, vs 89.8% / 65.7% for NavDP with 200k |
| **Code** | Not released yet. Framework, dataset and pretrained models are promised "upon the acceptance"; no link in the paper |

## Why this paper

Learned planners usually win with data. NavDP, the main baseline here, was trained on 200,000 trajectories with 32 A100 GPUs for a day. A university lab cannot produce or train on that for every new vehicle and sensor setup.

This paper asks the opposite question: how far can a few hundred demonstrations go if the **output representation** is chosen well? Its answer has two parts that carry over to any learned planner, including ones for cars. First, let the network predict the parameters of a smooth curve, not raw points. Second, do not ask the network to judge safety; check it with explicit geometry.
## Before you read

- **Local planning and receding horizon.** The robot has no map. From what it sees now and a goal a few metres away, it plans a short path, drives only the first part, then plans again from the new position. Errors in the far part of a plan are harmless as long as the next plan fixes them, but an error in the near part is driven immediately.
- **Imitation learning (IL).** A network learns to map observations to paths by copying an expert planner. It is simple to train, but its quality normally follows the number and variety of demonstrations, and it has no built-in idea of what a collision is.
- **Diffusion policy.** A diffusion model is trained to remove noise. At run time it starts from pure random numbers and removes noise step by step, guided by the observation, until a path remains. Sampling it several times gives several different plausible paths, for example one around the left of a pillar and one around the right. Several valid answers for one input is called **multi-modality**.
- **B-spline.** A smooth curve shaped by a few **control points**. The curve is pulled toward the control points but does not pass through the inner ones. "Cubic" means it is built from third-degree polynomial pieces; "clamped" means it starts exactly at the first control point and ends exactly at the last. An **interpolating** cubic spline is different: it is forced through every given point.
- **ESDF.** A Euclidean signed distance field is a 3D grid in which every cell stores the distance to the nearest obstacle surface, positive in free space and negative inside obstacles. Clearance along a path can be read from it directly: look up the cells the path passes through.

## The problem

| Design choice in earlier learned planners | What it does | Where it fails |
|---|---|---|
| Output = list of waypoints | 8 points at 0.2 m spacing | Looks only 1.4 m ahead, so the robot is short-sighted; a longer look-ahead needs more output dimensions; smoothness has to be learned from data |
| Output = interpolating cubic spline | A curve through 8 sparse points, about 6 m long | Globally coupled: an error in a far point, where depth is noisy or occluded, bends the whole curve, including the part driven next |
| Learned critic ranks the candidates | A second network scores safety | Needs extensive training and, the authors argue, often fails under distribution shift |
| More data | Hundreds of thousands of demonstrations | Compute and data collection that few groups can afford |

The common thread: the network is asked to learn things that could be given to it for free. Smoothness, robustness to far-field noise and collision checking do not have to come from data.

The whole paper rests on the far-field point. A depth camera sees the next metre well and the area five metres away badly: it is noisy and partly hidden behind obstacles. So the far end of any predicted path is a guess, and the question is whether that guess may disturb the part of the path the robot drives next.

## Key idea

**Generate in B-spline control-point space, and leave safety to an explicit geometric critic.**

A clamped cubic B-spline gives the learner three properties by construction.

1. **Compact.** Eight control points describe a path of about 6 m. The horizon grows without growing the output.
2. **Smooth.** A cubic B-spline is C² continuous: position, velocity and acceleration are all continuous. The network cannot output a jagged path even when trained on little or noisy data.
3. **Errors stay local and bounded.** Each piece of the curve depends on only four neighboring control points (**local support**). A badly predicted far control point cannot move the piece the robot is about to drive. And the curve always lies inside the convex hull of its control points, so if every control point is wrong by at most δ, no point of the curve is wrong by more than δ.

**An analogy.** Lay a garden hose on the lawn and tie it with elastic bands to a row of pegs. Move a far peg and only the far end of the hose shifts; the hose never leaves the area fenced by the pegs. That is a B-spline. An interpolating spline is a stiff wire threaded through nails: nudge one nail and the wire wiggles along its whole length.

![Figure 3. Why the representation matters, on a toy path. (a) Eight waypoints at 0.2 m spacing (orange) cover only the start of the grey A\* path. (c) An interpolating cubic spline and (d) a B-spline fitted to the same path with eight points each; the last four points are then randomly moved within 1 m (thin curves). The red curves swing widely and overshoot, the blue ones keep their shape. The insets zoom into the first stretch near the start. (From the paper.)](fig2.jpg)

Look at the two insets at the bottom of Figure 3: the part a robot would actually drive before replanning. In (c) the thin red curves spread apart there, even though only far points were moved. In (d) the thin blue curves lie on top of each other.

| | Typical learned local planner | SanD-Planner |
|---|---|---|
| Network output | Waypoints or an interpolating spline | 8 B-spline control points |
| Smoothness | Learned | Built in |
| Far-field error | Spreads to the near path | Stays in the far part |
| Safety check | Learned value or critic network | Analytic ESDF cost |
| Demonstrations | Up to 200k trajectories | 500 episodes |

## How it works

```flow
1. Represent the path | A clamped cubic B-spline with eight control points in the robot frame, about 6 m long.
2. Build the training set | 500 expert episodes are cut into sub-trajectories, each fitted with eight control points; depth is corrupted to look like a real camera.
3. Encode the observation | Four depth frames, the relative goal and the previous heading become tokens and are fused by a 2-layer Transformer.
4. Generate control points | A diffusion model denoises K sets of eight control points, conditioned on the fused context.
5. Score with the critic | An ESDF built from the current depth image scores every curve for clearance, length and goal distance.
6. Execute and feed back | The cheapest curve is tracked, and its initial heading becomes the next "velocity token".
```

![Figure 2. The pipeline at run time. Left: four depth frames pass through the perception encoder and become depth tokens; the goal and the previous initial velocity each become one token. Middle: a 2-layer Transformer fuses them into the context C_t, which conditions the diffusion module. Right: the diffusion module outputs control points Q0–Q7, and the critic picks the top trajectory (green) among the candidates (white). The arrow along the bottom feeds its heading back to the velocity encoder. (From the paper.)](fig1.jpg)

Figure 2 shows steps 3 to 6. Steps 1 and 2 are the design and training choices that make the rest work, so we start there.

### Step 1: Represent the path

The planner's output at planning step t is a set of N = 8 control points Q_0 … Q_7, each a 3D point in the robot's own frame. They define the path through the paper's Eq. (1):

```
τ(u) = Σ_i  B_i,p(u) · Q_i        i = 0 … N−1,   u ∈ [u_p, u_N]
```

- `τ(u)` is the point on the path at curve parameter u. As u runs from start to end, τ(u) traces the curve.
- `Q_i` are the control points.
- `B_i,p(u)` are the **basis functions** of degree p = 3. They are fixed, bump-shaped weight functions; nothing about them is learned. Their shape is set by a list of numbers called the knot vector (u_0 … u_{N+p}), which the paper takes to be uniform and clamped at both ends.

In words: every point of the curve is a **weighted average of control points**. The weights are never negative, they always add up to 1, and at any u at most four of them are non-zero.

A two-line numeric example (standard B-spline values, not from the paper). At the joint between two middle pieces the weights of three neighboring control points are 1/6, 2/3 and 1/6. If those points have y = 0.0, 0.3 and 0.9 m, the curve is at y = 0·(1/6) + 0.3·(2/3) + 0.9·(1/6) = 0.35 m. The curve passes near the middle point, not through it.

Three consequences matter for the planner.

**Clamping.** The curve starts exactly at Q_0 and ends exactly at Q_7. Because everything is in the robot frame and the path starts at the robot, Q_0 is always the origin.

**Local support.** A piece of the curve depends on only p + 1 = 4 control points. With eight control points there are 8 − 3 = 5 pieces (this count follows from the definition; the paper does not print it). The first piece uses Q_0–Q_3, the second Q_1–Q_4, and so on up to Q_4–Q_7. So moving Q_4 … Q_7, which is exactly the experiment in Figure 3(d), leaves the first piece mathematically untouched.

**Convex hull and the error bound.** Because each curve point is an average with non-negative weights summing to 1, it lies inside the convex hull of the control points. The paper turns this into Eq. (2). Suppose the network predicts Q′_i = Q_i + ΔQ_i instead of the right control points. Then

```
max over u of ‖τ′(u) − τ(u)‖  ≤  max over i of ‖ΔQ_i‖
```

In words: the worst deviation anywhere on the curve is never larger than the worst control-point error. The reason is one line: the curve error is the same weighted average applied to the errors ΔQ_i, and an average cannot exceed its largest member.

Toy numbers for illustration, not from the paper. Three neighboring control points are off sideways by +0.30, −0.20 and +0.10 m. With weights 1/6, 2/3, 1/6 the curve is off by 0.05 − 0.133 + 0.017 = −0.07 m. The bound says "at most 0.30 m"; the real error is usually far smaller, because errors of opposite sign cancel.

An interpolating spline has neither property. To pass through all eight points it solves one coupled system of equations, so every point influences every piece. It can also overshoot between the points, which the paper relates to Runge's phenomenon: small errors at the nodes cause disproportionately large swings in between.

![Figure 3, panel (b). Mean displacement of the curve against distance along the path, when the last four points are perturbed (ten random perturbations; thin lines are single runs). Red: interpolating cubic spline. Teal: B-spline. The red curve is already disturbed in the first metre; the teal curve stays at zero until well past 1.5 m. (From the paper.)](fig7.jpg)

Figure 3(b) measures this. Read off the plot: the cubic-spline mean has bumps of roughly 0.5 cm and 1.3 cm inside the first 1.8 m and climbs to about 8 cm at 2.6 m; the B-spline mean is flat near zero over the first 1.5 m (the paper states this) and reaches about 5 cm at 2.6 m. The flat part is the first piece of the curve doing what local support promises.

### Step 2: Build the training set

**Expert data.** 500 navigation episodes are recorded in simulation in 10 environments: two photorealistic Matterport3D scenes and eight Gazebo worlds with tunnels and indoor layouts. Stairs and low-clearance obstacles are included on purpose, so the planner learns 3D paths. The expert is the PCT-planner, a classical planner that produces collision-free 3D trajectories; the robot's depth stream is logged along the way.

**Resampling.** One episode is turned into many training pairs. A pair is made by picking a random start pose on the expert path and a later waypoint on the same path. The stretch between them is fitted with a clamped cubic B-spline with eight control points, and those control points are the label. The paper does not say how many pairs this gives or how the fit is done (a least-squares fit is the usual way; that is our reading).

Why resample? A single long episode contains many "from here, go there" problems. Using all of them gives the network far more labels than 500 without any new simulation.

**Making simulated depth look real.** A simulated depth image is perfect, and a real one is not. The paper corrupts the training images in two ways.

- **Sensor noise** modeled on the Intel RealSense D435: noise along the viewing ray that grows with the square of the distance, random pixel dropouts (probability 0.1), a band on the left edge where the stereo pair cannot see the same surface, and spatially correlated speckle.
- **Latency**: with probability 0.1 the four-frame buffer is frozen to the latest frame, or single frames are replaced by their predecessors. This imitates compute delays, lost frames and cold starts.

![Figure 4. Depth images. (a) A real RealSense capture: ragged holes and noisy patches. (b) A clean simulated depth image: perfectly sharp silhouettes. (c) The same simulated frame after domain randomization: speckle, holes along edges, a noisy background. Training on (c) is what lets the planner run on (a) without fine-tuning. (From the paper.)](fig8.jpg)

Figure 4 shows why this matters: the clean image (b) looks nothing like the real one (a), while the randomized one (c) has the same kind of holes and speckle.

**Compute.** Training takes about 5 hours on one desktop RTX 4080.

### Step 3: Encode the observation

At every planning step the network receives three things.

- **Four depth frames** D_{t−3} … D_t. Each goes through a lightweight ResNet-18. Features are taken from an intermediate layer, not the last one, to keep fine geometry such as obstacle edges and stair steps. The feature map (H × W cells, D channels) is flattened into H × W tokens. Each token gets a 2D positional embedding (where in the image) and a learnable temporal embedding (which of the four frames).
- **The goal** g_t = (x, y, z) in the robot frame, passed through a small MLP to become one token.
- **The previous heading** v_prev, also through an MLP, as one "velocity token". At the very first step there is no previous plan, so a learned "null" token is used.

All tokens are concatenated and passed through a two-layer Transformer encoder. Its output is the context C_t. The paper does not give H, W or the token dimension D.

Why four frames and not one? The paper's reason is that a short history captures how the scene is changing.

### Step 4: Generate control points

**What is being generated.** Stack the eight expert control points into one vector x_0 (8 × 3 = 24 numbers). The diffusion model learns the distribution of x_0 given the context C_t.

**Forward process, Eq. (3).** Training samples are made by mixing the clean vector with Gaussian noise ε:

```
x_s = α_s · x_0 + σ_s · ε        with α_s² + σ_s² = 1,   s = 1 … S
```

s is the noise level. At small s, α is near 1 and x_s is almost the clean control points. At s = S it is almost pure noise.

**What the network predicts.** The paper uses the "v-prediction" form. The target is

```
v_s = α_s · ε − σ_s · x_0
```

and the loss, Eq. (4), is the squared error between this target and the network output v̂(x_s, C_t, s), averaged over data, noise and noise levels.

In words: v is a fixed mix of "the noise that was added" and "the clean answer". Knowing v and x_s is the same as knowing the clean control points, because x_0 = α_s · x_s − σ_s · v (a standard identity, not printed in the paper). Predicting v instead of ε is a common choice that keeps the target well scaled at every noise level.

Toy numbers for illustration, not from the paper. Take one coordinate: x_0 = 1.0 m, ε = −0.5, α = 0.8, σ = 0.6. Then x_s = 0.8 − 0.3 = 0.5 and v = −0.4 − 0.6 = −1.0. Recovering: 0.8 · 0.5 − 0.6 · (−1.0) = 1.0 m. A network that predicts v correctly has, in effect, found the clean control point.

**The denoiser** is a 1D U-Net that runs along the sequence of eight control points. The noise level s is injected into every block, and cross-attention layers read the context C_t.

**Sampling.** At run time the model starts from Gaussian noise and runs the reverse steps to produce K different control-point sets in parallel. The paper uses the deterministic DPM-Solver++, a fast solver that needs few steps, and reports an operating frequency of about 8 Hz. Figure 2 is drawn with "5 denoising steps". On the real robot the schedule has 10 steps and K = 16 (details in Results). K in simulation is not given.

Each control-point set is then turned into a curve with Eq. (1). This step is deterministic and costs almost nothing.

### Step 5: Score with the critic

Diffusion samples look like expert paths, but nothing guarantees they are collision-free. So the planner generates several and selects one, Eq. (5):

```
τ* = the candidate τ among the K with the smallest cost J(τ)
```

To compute J, each candidate curve is sampled at M points x_0 … x_{M−1}, equally spaced along its length. An ESDF grid E(·), centered on the robot, is built from the **current** depth image D_t. Three costs follow.

**Safety, Eq. (6).**

```
J_esdf = ( Σ_j γ^j · max(0, d_safe − E(x_j)) ) / ( Σ_j γ^j )        j = 0 … M−1
```

- `E(x_j)` is the distance from point j to the nearest obstacle.
- `d_safe` is the desired margin. `max(0, d_safe − E)` is zero when the point has enough clearance and grows linearly as it gets closer.
- `γ` is a discount between 0 and 1. Point j gets weight γ^j, so early points count more.

In words: a discounted average of "how far inside the safety margin is each point". The discount is there because of the receding horizon: only the near part will be driven before the next replan, so a violation 5 m away matters less than one 0.5 m away.

Toy numbers for illustration, not from the paper. M = 4 points, γ = 0.8, d_safe = 0.4 m. The weights are 1, 0.8, 0.64, 0.512 (sum 2.952). If the *first* point has clearance 0.15 m and the rest are safe, J_esdf = 0.25 / 2.952 = 0.085. If the same violation happens at the *last* point, J_esdf = 0.25 · 0.512 / 2.952 = 0.043. The near violation costs about twice as much.

**Length and goal, Eq. (7).**

```
J_len  = Σ_j ‖x_{j+1} − x_j‖          (path length)
J_goal = ‖x_{M−1} − g_t‖              (distance from the end of the curve to the goal)
```

J_len penalizes detours. J_goal rewards curves that end near the goal. They need each other: length alone would favor a curve that stops short.

**Total, Eq. (8).**

```
J = λ1 · J_safe + λ2 · J_len + λ3 · J_goal
```

J_safe here is the J_esdf of Eq. (6); the paper uses both names. The weights λ are positive. The paper gives no values for λ1–λ3, γ, d_safe or M.

The critic has no trainable parameter. It works on the sensor data of this very moment, so there is no training distribution for it to fall out of. That is the authors' argument against the learned critic used by NavDP.

### Step 6: Execute and feed back

The winning curve is handed to a tracking controller (an MPC on the real robot). The robot drives its first part, and the cycle starts again.

One more thing is carried over: the **velocity token**. In front of a pillar, passing left and passing right are both valid, and a diffusion model samples both. If the critic picks left in one cycle and right in the next, the robot weaves and finally hits the pillar. So each cycle is conditioned on the heading of the previously chosen plan.

For a clamped cubic B-spline the initial direction of the curve is proportional to Q_1 − Q_0. With Q_0 at the origin this gives

```
v_prev(t) = Q*_1(t−1) / ‖Q*_1(t−1)‖
```

where Q*_1(t−1) is the second control point of the plan chosen at the previous step. In words: a unit vector that says "last time we set off in this direction".

During training there is no previous plan, so the token is computed from the expert's own control points (the paper calls this privileged information). The text writes the index of that control point as 2 where the formula above uses 1; we read both as "the second control point".

## Worked example

**Part 1. How the critic chooses.** Toy numbers for illustration, not from the paper. A robot faces a pillar 2 m ahead in a corridor; the goal is 5 m ahead. The margin is d_safe = 0.4 m, the discount γ = 0.9, each curve is checked at M = 5 points, and the weights are λ1 = 20, λ2 = 0.2, λ3 = 1. The diffusion model has produced three candidates.

| Candidate | Clearance at the 5 points (m) | Length, end-to-goal |
|---|---|---|
| A: cuts close on the left | 0.8, 0.15, 0.3, 0.6, 0.9 | 5.1 m, 0.2 m |
| B: wide on the left | all ≥ 0.4 | 5.6 m, 0.3 m |
| C: wide on the right, ends short | all ≥ 0.4 | 4.4 m, 1.5 m |

The discount weights are 1, 0.9, 0.81, 0.729, 0.656 (sum 4.095). Candidate A violates the margin by 0.25 m at point 1 and by 0.1 m at point 2, so J_esdf = (0.9 · 0.25 + 0.81 · 0.1) / 4.095 = 0.075.

| Candidate | λ1 · J_safe | λ2 · J_len | λ3 · J_goal | Total J |
|---|---|---|---|---|
| A | 1.49 | 1.02 | 0.20 | 2.71 |
| B | 0 | 1.12 | 0.30 | **1.42** |
| C | 0 | 0.88 | 1.50 | 2.38 |

A reaches the goal most directly but violates the margin close to the robot. C is safe and short but stops far from the goal. B wins. In the next cycle the velocity token says "we set off to the left", so the new candidates cluster on the left and the choice stays stable.

Now suppose the two farthest control points of B are each wrong by 0.3 m because the far end of the corridor is occluded. The convex-hull bound says no point of the curve moves by more than 0.3 m, and local support says the first piece, which depends only on Q_0–Q_3, does not move at all. The robot drives that first piece, replans, and by then it can see further.

**Part 2. The pillar case from the paper.** Figure 8 shows six consecutive planning steps in front of a green cylinder.

![Figure 8. Top row: without the velocity token. The sampled candidates (blue) spread to both sides, the chosen heading (arrows below the images) swings from step to step, and at t = 6 the robot collides. Bottom row: with the token. The candidates stay bundled on one side, the heading is steady, and the robot passes. Right: 3D reconstructions with the robot's path in cyan. (From the paper.)](fig3.jpg)

| | Without the token | With the token |
|---|---|---|
| Candidates at each step | Wide fan covering both sides | Tight bundle on one side |
| Heading over t = 1…6 (read off the arrows) | Changes between left and straight | Nearly constant |
| Robot path in the 3D view | Runs up to the cylinder | One smooth S-curve around it |
| Outcome | Collision at t = 6 | Safe bypass |

The critic is identical in both rows. What changes is what it is offered. Without the token each cycle is an independent draw from a two-sided distribution, and the critic, which judges each cycle alone, has no reason to stay on one side.

## Results

**Setup.** The benchmark is InternNav point-goal navigation, with two suites: ClutteredEnv (fields of geometric obstacles, 2,020 episodes) and InternScenes (photorealistic indoor rooms, 4,040 episodes). Baselines are iPlanner (depth), ViPlanner (depth and semantics) and NavDP (diffusion policy with waypoints and a learned critic); their numbers are taken from the NavDP paper. **SR** is the success rate. **SPL**, success weighted by path length, also rewards short paths: each success is multiplied by (shortest path length / length actually driven), so a success on a path twice the shortest length counts as half.

![Figure 5. The two benchmark suites. Left: ClutteredEnv, an open field densely covered with spheres, cylinders and boxes. Right: InternScenes, a furnished apartment seen from above; the robot has to get through doorways and around furniture. (From the paper.)](fig9.jpg)

| Method | ClutteredEnv SR / SPL | InternScenes SR / SPL |
|---|---|---|
| iPlanner | 84.8 / 83.6 | 48.8 / 46.7 |
| ViPlanner | 72.4 / 72.3 | 54.3 / 52.5 |
| NavDP | 89.8 / **87.7** | 65.7 / 60.7 |
| **SanD-Planner** | **90.1** / 84.0 | **72.0 / 63.7** |

| Method | Training data | Training compute |
|---|---|---|
| iPlanner | 30k depth images | 1 × RTX 3090 Ti, about 20 h |
| ViPlanner | 80k start–goal pairs | 1 × RTX 3090, about 6 h |
| NavDP | 200k trajectories | 32 × A100, 24 h |
| **SanD-Planner** | 0.5k trajectories | 1 × RTX 4080, about 5 h |

The paper notes that iPlanner and ViPlanner are trained differently (they learn through differentiable cost maps from sampled images, not from expert trajectories), so NavDP is the direct comparison.

**Does the representation matter?** Same pipeline, eight output points each, averaged over two scenes per suite.

| Output representation | ClutteredEnv SR / SPL | InternScenes SR / SPL |
|---|---|---|
| Waypoints (0.2 m apart, 1.4 m ahead) | 75.5 / 65.8 | 75.5 / 67.8 |
| Interpolating cubic spline (about 6 m) | 75.0 / 70.6 | 72.0 / 65.8 |
| **B-spline** (about 6 m) | **93.0 / 83.8** | **83.5 / 72.1** |

![Figure 6. Ten sampled candidates for the same start and goal, in the camera view and in a top view (black panels). Top right: the scene with start and goal. Waypoints (top left) are short and tangled. Cubic splines (bottom left) reach far but fan out widely, already near the robot. B-splines (bottom right) form a tight, smooth bundle. (From the paper.)](fig4.jpg)

Figure 6 is the same comparison as Figure 3, but with real network outputs. In the top views, the cubic-spline candidates have spread over the width of the room by mid-path, while the B-spline candidates stay in one band.

**Does the velocity token matter?** Two ClutteredEnv scenes.

| Scene | SR without → with token | SPL without → with token |
|---|---|---|
| Scene 1 | 79.0 → 87.0 | 0.73 → 0.78 |
| Scene 2 | 93.0 → 99.0 | 0.86 → 0.89 |
| Average | 86.0 → 93.0 | 0.80 → 0.84 |

(SPL is printed as a fraction in this table of the paper, and in percent elsewhere.)

**How much data?** ClutteredEnv, training on parts of the 500 episodes.

| Episodes | SR | SPL |
|---|---|---|
| 50 (10%) | 55.5% | 49.6% |
| 150 (30%) | 58% (bar label) | 51.7% |
| 250 (50%) | 65.0% | 56.9% |
| 400 (80%) | 76% (bar label) | 71.2% |
| 500 (100%) | 86% (bar label) | 78.9% |

![Figure 7. Success rate (dark blue) and SPL (light blue) against the number of training episodes. Both rise steadily, and neither has flattened at 500. (From the paper.)](fig5.jpg)

How to read these numbers:

- **Against NavDP the result is a match, not a rout.** SR is 0.3 points higher in ClutteredEnv and 6.3 points higher in InternScenes. SPL is 3.0 points higher in InternScenes but 3.7 points lower in ClutteredEnv. The claim that holds is "the same level with 400 times fewer trajectories".
- **Why the SPL gap in ClutteredEnv?** The authors give two reasons: the B-spline leans toward safer but more conservative detours, and the gap comes from the small dataset, since SPL is still climbing in Figure 7.
- **The B-spline is worth 8 to 17.5 points of SR** over the better of the other two representations, with the same network and data. This is the cleanest result in the paper.
- **A longer horizon alone is not enough.** The cubic spline also looks about 6 m ahead, yet it does no better than waypoints in SR (75.0 vs 75.5 in ClutteredEnv, 72.0 vs 75.5 in InternScenes). It only gains SPL in ClutteredEnv (70.6 vs 65.8), where episodes are longer than 20 m and short-sighted waypoints detour. The authors attribute the rest to global coupling: errors in occluded far regions reach back to the near segment.
- **Small data teaches "do not crash", more data teaches "do not detour".** SPL climbs from 49.6% to 78.9% across the data range. The paper says 250 episodes recover 76% of the peak SR, which puts the peak at about 85.5%, consistent with the bar labeled 86.
- **The velocity token adds 7 points.** Failures without it concentrate around symmetric obstacles such as pillars. The "with token" average (93.0, 0.84) equals the B-spline row of the representation table (93.0, 83.8), so both ablations very likely use the same two scenes (our reading).
- **Semantics can hurt.** ViPlanner beats iPlanner by 5.5 points in InternScenes but loses 12.4 points in ClutteredEnv, where primitive shapes have no semantic class. SanD-Planner beats ViPlanner on both suites with depth alone.

**Real robot.** The planner runs zero-shot on a Unitree Go2 with a RealSense D435 (with an IR-pass filter), on a tethered laptop with an RTX 4090, at about 10 Hz. Each cycle samples K = 16 candidates. To save time it warm-starts: the previous solution is used as the starting point and only the last part of the denoising is run, from step 6 of 10. That leaves five steps, which matches the "5 denoising steps" in Figure 2 (our reading). An onboard MPC controller tracks the chosen path.

![Figure 1. Real-world runs. Top: the Go2 weaves between foam blocks and a cone, and squeezes under a low bridge of blocks. Bottom: an office with tight clearances, a staircase, and a narrow outdoor passage. (From the paper.)](fig6.jpg)

![Figure 9. Four unseen environments: a narrow outdoor passage in low light, a staircase, a person standing in the way, and a lab. Each inset shows the depth image the planner sees, the sampled candidates (grey) and the selected one (green). The cyan arrow is the direction the robot then takes. (From the paper.)](fig10.jpg)

Figure 9 is the most informative real-world picture: the insets show the actual depth input, which is as ragged as Figure 4(a), with the bundle of candidates drawn on it. The tests cover narrow mazes, a cluttered office, outdoor scenes with changing light, pedestrians and stairs. No success rate, run count or failure case is reported for any of them.

## Limitations

- **Depth only.** Small, thin or specular objects are hard for the sensor; the authors state this themselves.
- **The critic sees only the current frame.** The ESDF is built from the current depth image, so an obstacle that has left the field of view no longer exists for the safety check.
- **Ranking is not a guarantee.** The critic picks the best of K candidates. If all of them violate the margin, the least bad one is still returned; the paper describes no fallback. This is our observation.
- **The critic itself is never ablated.** There is no run with a learned critic, without the critic, with a different K, or with different weights. The claim that an analytic critic is more robust than a learned one is argued, not measured.
- **The benchmark is static**, although the abstract speaks of dynamic environments. Pedestrians appear only in the real-world demonstrations, which have no success rates.
- **Baselines are copied numbers**, and SanD-Planner trains in its own 10 environments, so training distributions differ between methods.
- **Three different scores for the full model on ClutteredEnv.** Table I reports 90.1% SR / 84.0% SPL on all 2,020 episodes, the two-scene ablations report 93.0% / 83.8%, and the data-scaling study ends at about 86% / 78.9% with all 500 episodes. The paper does not say which scenes the scaling study uses.
- **Small ablation sets.** The representation and token ablations use two scenes per suite; the number of episodes per scene is not stated.
- **Missing settings.** The critic weights, γ, d_safe, M, K in simulation, the number of diffusion steps in simulation and the network sizes are not given. Reimplementing it means tuning these yourself until the code is released.
- **A train/test gap in the velocity token.** In training it comes from expert control points, at run time from the planner's own previous choice.

## Questions you might have

**Q. Why not simply space the eight waypoints further apart to see 6 m ahead?**
Then the points are about 0.85 m apart and something has to connect them. If you connect them with an interpolating spline, you have built the "cubic spline" variant of the ablation, which scored 75.0% SR against 93.0% for the B-spline in ClutteredEnv. If you connect them with straight lines, the path has corners and smoothness is again left to the data. The paper's point is that how you connect the points is what matters.

**Q. Both splines are smooth and both cover 6 m. Where does the 17.5-point gap really come from?**
From what happens to a far-field error. In the interpolating spline every point affects every piece and the curve can overshoot between points, so a bad guess in an occluded region shakes the segment the robot drives next. In the B-spline that guess stays in the last pieces and is bounded by Eq. (2). Figures 3(b) and 6 show the effect; the ablation table puts a number on it. The paper offers no experiment that separates local support from the convex-hull bound.

**Q. Does the convex-hull property make the path collision-free?**
No. Eq. (2) bounds how far the curve moves when the control points are wrong; it says nothing about obstacles. Safety comes only from the critic, and the critic ranks candidates, it does not certify them. (Classical B-spline planners do use the convex hull for collision checking, by keeping the hull of each group of four control points in free space. This paper does not do that.)

**Q. Is "500 against 200,000" a fair comparison?**
Partly. The 500 episodes are cut into many sub-trajectories, so the number of training pairs is much larger than 500, and the paper does not report it or the total distance covered. The baselines were trained on other data, and their scores are copied from the NavDP paper. What is solid: the same benchmark, similar scores, about 5 GPU-hours on one consumer card against 32 A100s for a day.

**Q. The velocity token and the warm start both use the previous plan. Are they the same thing?**
No. The velocity token is an input to the network: one unit vector, the heading of the last chosen curve. The warm start is a sampling trick used on the real robot: denoising begins from the previous solution, partly noised, not from pure noise. Both pull the new candidates toward the old plan. Only the token is ablated (in simulation), and the paper does not say whether the warm start is also used in simulation.

**Q. What would I need to run this myself?**
A depth camera, a goal expressed in the robot frame at every step (so some odometry to keep the goal updated; the paper does not describe this part), a tracking controller, and a GPU: the paper reports about 8 Hz in its simulation setup and about 10 Hz with warm start on an RTX 4090 laptop. Training needs an expert planner in simulation and about 5 hours on one RTX 4080. The code, data and models are promised but not yet public, and the critic parameters would have to be tuned by hand.

## Practical lens

**Where it fits a parking stack.** The structure is generate-and-select: a learned model proposes candidates, and a hand-written geometric cost decides. That is a close relative of learned-sampling frameworks such as the committed-trajectory distribution planner (IROS 2023), where a network shapes the sampling distribution and the sampling-based planner does the checking. What is new here is the lesson about representation. Changing the output from waypoints to B-spline control points, with nothing else touched, gave 8 to 17.5 points of success. The ESDF critic would be even easier on a car: an occupancy grid from LiDAR or AVM gives the distance field directly, with no need to build it from a single forward depth image, and it also keeps obstacles that have left the camera's view.

**What would break on a real car.**

- **Curvature.** A cubic B-spline is smooth, but nothing bounds its curvature. A car needs curvature below 1/R_min, and continuous-curvature parking as in TargetTree-RRT\* needs a bounded curvature rate as well. A quadruped can turn on the spot; a car cannot.
- **Gear changes.** A parking maneuver with direction switches has cusps. One clamped B-spline cannot represent a cusp, so each forward or reverse segment would need its own spline plus a gear flag.
- **Final accuracy.** Success here means reaching a point goal. Parking needs a pose inside a slot within centimetres, and the last control point of a sampled curve will not land there by itself.
- **No hard safety.** The critic lowers risk but proves nothing. A fallback planner has to stay behind it.
- **Compute.** The reported 8–10 Hz relies on RTX 4080/4090-class GPUs. The paper gives no timing on an embedded computer.

**What you could try in a week.** Generate 500 parking episodes with an existing parking planner in simulation. Fit each forward or reverse segment with eight B-spline control points and train a small diffusion model conditioned on a bird's-eye occupancy image and the slot pose. Then repeat their representation ablation in a parking setting: waypoints against B-spline control points, with an ESDF critic on the occupancy grid plus a curvature penalty. If the gap is anything like 8 to 17 points, that alone is worth knowing.

**Paper opportunity.** A nonholonomic version: diffusion over per-segment B-spline control points with a gear token, and a critic that bounds curvature through the control polygon (the convex-hull property gives conservative bounds). A second route follows the learned-sampling line: use the diffusion samples not as final paths but as the sampling distribution for RRT\*, which restores the guarantees a pure learned planner lacks. The velocity-token idea, conditioning the generator on its previous choice so that consecutive plans do not flip sides around a pillar, can be copied as it is.

## Key terms

- **Clamped cubic B-spline**: a C²-smooth curve defined by control points that starts and ends exactly at the first and last control points.
- **Local support**: each piece of a B-spline depends on only a few neighboring control points (four for a cubic), so local errors stay local.
- **Convex hull property**: the curve lies inside the convex hull of its control points, so control-point error bounds the curve error.
- **Interpolating cubic spline**: a curve forced through all given points; a change in one point affects the whole curve.
- **Diffusion policy**: a generative model that turns noise into an action or path by repeated denoising, conditioned on observations.
- **v-prediction**: a way to train a diffusion model in which the network predicts a fixed mix of the added noise and the clean sample.
- **ESDF**: a grid storing the signed distance to the nearest obstacle surface at every cell.
- **SPL**: success weighted by path length; success discounted by how much longer the path is than the shortest one.
- **Velocity token**: the heading of the previously selected plan, given to the generator to keep consecutive plans consistent.
