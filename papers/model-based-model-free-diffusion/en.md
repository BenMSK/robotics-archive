> **TL;DR** A learned diffusion planner and a model-based safety filter are usually run one after the other: plan first, fix afterwards. JM2D runs them together. While the plan is being denoised, the method keeps looking ahead to finished candidate plans, asks the safety module which of them it could actually protect, and steers the denoising toward those. It needs no retraining and no gradients. In a point-maze test with a deliberately weak backup controller, safe success is 0.76 vs 0.62 for the sequential baseline RAIL, with the filter stepping in on 40% of timesteps instead of 61%.

| At a glance | |
|---|---|
| **Task** | Make a pretrained diffusion planner and a model-based optimization module (here a safety filter) produce outputs that fit each other |
| **Input → output** | Pretrained diffusion planner + optimizer objective and constraints, both as black boxes → a plan x and a matching optimizer output k, sampled together |
| **Core idea** | Diffuse over the pair (x, k). At every denoising step, fully denoise a batch of candidate plans, score every (plan, backup) pair with an "interaction potential", and move toward the weighted average |
| **Tested on** | D4RL PointMaze with padded walls, a Franka mug pick-up with unseen obstacles, a 2D donut toy, D3IL Avoiding with test-time obstacles |
| **Headline result** | PointMaze at padding 0.20: safe success 0.94 and intervention rate 0.24, vs 0.90 and 0.52 for RAIL. Avoiding-Cluttered: 0.75 safe success where DPCC, SafeDiffuser and MPD get 0.00–0.02 |
| **Code** | Project page https://jm2d-corl25.github.io/; the paper does not state a code release |

## Why this paper

A learned planner is good at producing natural, task-completing motion, and bad at promising anything. A model-based safety module is the opposite: it can certify that a short plan has an emergency stop available, but it has no idea what the task is. Real robots, and real cars, end up with both, bolted together.

The usual bolt is a **safety filter**: the learned planner proposes, the filter checks, and if the check fails the filter overrides with its own backup action. This is safe. It is also frustrating to watch. The planner keeps proposing things the filter has to veto, the robot keeps braking, and the task takes longer or never finishes. The two modules were never told about each other.

This paper asks what happens if the learned planner is told, *while it is still generating*, what the safety module can and cannot rescue. It is the same question learned-sampling planners raise: a network proposes, a model-based planner disposes, and performance depends on how well the proposals match what the model-based part can use.

## Before you read

- **Diffusion planner at inference time.** A diffusion model generates a trajectory by starting from pure Gaussian noise and removing a little noise at each of I steps. Index i counts down from I (pure noise) to 0 (clean). The network supplies the direction of each step.
- **Score and the Tweedie formula.** The **score** of a noisy sample is the direction in which the noisy sample becomes more probable. If you knew which clean sample x₀ the noisy x_i came from, the score would simply point from x_i back toward (a scaled copy of) x₀: s = −(x_i − √α_i · x₀) / (1 − α_i), where α_i ∈ (0, 1] is the noise schedule (α near 1 means little noise). So "knowing the score" and "having a good guess of the clean sample" are the same thing.
- **Safety filter with a backup plan.** A reachability-based filter (the paper uses RTD, as in the authors' earlier RAIL system) accepts a plan only if, along it, a **failsafe backup maneuver** exists, for example braking to a stop without hitting anything. If no backup exists, the filter replaces the planner's action with its own. Each such replacement is an **intervention**.
- **Importance sampling.** You want an average under a distribution p that you cannot sample, but you can sample from another distribution q. Draw samples from q, weight each by p/q, and divide by the sum of the weights. Samples that p likes more than q does get upweighted.
- **Guidance by gradient or by projection.** Two common ways to make a diffusion model respect a constraint at test time. Gradient guidance nudges each noisy sample down the gradient of a cost. Projection snaps each noisy sample onto the feasible set. Both act on *noisy* samples, and both need something extra: a differentiable cost, or a projection operator.

## The problem

| Approach | How it works | Where it fails |
|---|---|---|
| Sequential: plan, then filter (RAIL, predictive safety filters) | Sample a plan from the diffusion model, then let the model-based module correct it minimally | The plan may leave no feasible correction. The filter overrides, the two modules pull against each other, and the overrides can push the robot to states the planner never trained on. |
| Gibbs sampling | Alternate: sample a plan given the backup, then a backup given the plan | For many plans no compatible backup exists, so the conditional distribution is not even defined. |
| Soft guidance by gradients (MPD and others) | Add the gradient of a cost during denoising | Needs a differentiable cost, gives no strict guarantee, and its corrections on noisy samples can push the result off the training distribution. |
| Hard guidance by projection (SafeDiffuser, DPCC, projected diffusion) | Project noisy samples onto the feasible set at each step | Limited to simple (convex) sets or approximate dynamics. Ignores the data distribution, so it can land on feasible but implausible plans. |

The paper's summary of what all of these share: they are **one-directional**. Information flows from the planner to the model-based module, or from a constraint into the planner, never both ways.

![Figure 2. A toy version of the problem. The grey donut is where the learned planner puts start-goal pairs. The red discs are obstacles added at test time. A model-based module must connect each start (dot) to its goal (star) with a collision-free path. Blue pairs are compatible (V > 0), red pairs are not (V = 0). Left: sequential sampling. Middle: Gibbs sampling. Right: JM2D. (From the paper.)](fig2.jpg)

Figure 2 shows the failure in a toy world. Each panel has 16 samples. With sequential sampling (left) the planner picks start-goal pairs without knowing about the obstacles, and most pairs turn red: no collision-free connection exists. Gibbs sampling (middle) is better but still leaves many red pairs. JM2D (right) is almost entirely blue: its samples cluster where a connection is possible. The counts are read off the figure; the paper gives no numbers for it.

## Key idea

Treat "plan x" and "optimizer output k" as **one sample**, and define the distribution you want over that pair directly:

```
p(x, k)  ∝  p_θ(x) · p(k) · V(x, k)
```

`p_θ(x)` is what the pretrained planner likes. `p(k)` is a prior over the model-based output. `V(x, k) ≥ 0` is the **interaction potential**: large when x and k fit together, zero when they do not. Then run one diffusion process over the pair.

The difficulty is that V is a black box (an optimizer, a collision checker) and only makes sense for clean, finished plans. The trick is to never differentiate V and never evaluate it on noise. Instead, at each denoising step the method looks ahead: it finishes denoising several candidate plans, draws several candidate backups, evaluates V on every pair, and moves the current noisy sample toward the V-weighted average of the candidates.

**An analogy.** A learner driver sits next to an instructor with a second brake pedal. In the sequential setup the learner picks any line through the car park, and the instructor stamps on the brake whenever the line gets too close to something. The drive is safe and jerky. In the joint setup, before committing, the learner imagines a handful of complete lines, and for each one the instructor says "I could stop us in time on that one" or "I could not". The learner leans toward the lines the instructor is comfortable with. The second pedal is still there. It is just used far less.

| | Sequential filtering | JM2D |
|---|---|---|
| When the model-based module is consulted | After the plan is finished | At every denoising step |
| What the planner knows about the module | Nothing | Which candidate plans have a feasible backup |
| Requirement on the module | Can correct a plan | Can be *evaluated* on a (plan, backup) pair |
| Training | None | None |
| Hard guarantee | From the filter | Still from the filter, as a last step |

## How it works

```flow
1. Define the pieces | A pretrained diffusion planner p_θ(x), an optimizer with objective J and constraint g, and the potential V(x, k) built from them.
2. Start from joint noise | Draw the plan part x and the backup part k together from a standard Gaussian.
3. Look ahead to clean candidates | Fully denoise N copies of the current noisy plan and draw N_K Gaussian candidates for the backup.
4. Weigh every pair | Evaluate V times the prior p(k) on all N × N_K clean pairs.
5. Estimate the joint score | Average the "direction to this candidate" over all pairs with those weights.
6. Take one reverse step | A DDIM step for x and a model-based-diffusion step for k, then go back to step 3 until i = 0.
7. Backstop | If the final pair is still infeasible, run the model-based optimizer once to guarantee the constraint.
```

![Figure 1. Overview. Left (blue box): the two frozen modules, a model-free diffusion planner p_θ(x) and a model-based optimizer that minimally corrects an unsafe plan. Centre: the interaction potential V(x, k) combines both with the runtime constraints, and its score drives two diffusion processes at once, one along the x axis and one along the k axis. Right: joint sampling lands on a compatible pair (green box); sequential sampling picks a plan the optimizer cannot fix (purple box). (From the paper.)](fig1.jpg)

Figure 1 is drawn for a specific case: the diffusion policy was trained on goal-reaching paths skewed to the right, and the model-based module can only push a plan to the right. Sequential sampling picks a plan that would need a push to the left, which the module cannot give (purple box, red cross). Joint sampling finds a plan whose correction the module can actually perform (green box).

### Step 1: Define the pieces

**The plan.** x = [x_t, …, x_{t+H}] is a horizon of H future actions (or states and actions), generated by a diffusion planner conditioned on the observation. In the maze experiment x is 32 two-dimensional actions, so x ∈ R⁶⁴.

**The model-based output.** k is whatever the optimizer produces for that plan: a low-level control, a safety correction. It is defined by an optimization problem that depends on x:

```
k* = argmin over k of  J(k | x)     subject to   g(k | x) ≤ 0
```

`J` is the objective (how good k is for this plan) and `g` the constraint (for a safety filter: the backup must not collide). In the maze experiment k is a failsafe backup action in R².

**The interaction potential.**

```
V(x, k) = exp( −J(k | x) / λ ) · 1( g(k | x) ≤ 0 )
```

The indicator 1(·) is 1 when the constraint holds and 0 otherwise, so an infeasible pair gets weight exactly zero. Among feasible pairs, lower cost J means higher weight. The temperature λ > 0 sets how sharply: small λ keeps almost only the best pair, large λ treats all feasible pairs alike. The paper does not report the λ it used.

Two numbers make it concrete. With λ = 1, a feasible pair with J = 0.5 gets V = e^(−0.5) ≈ 0.61 and one with J = 2 gets e^(−2) ≈ 0.14. A pair whose backup collides gets 0 whatever its cost.

Nothing here needs a gradient. V only has to be *evaluated*. That is what lets the model-based module be a non-convex optimizer or a reachability check.

### Step 2: Start from joint noise

Stack the two variables: y = [x; k]. Define a forward noising process on y, exactly as for an ordinary diffusion model but with two schedules:

```
y_i  ~  N( √α_i · y_0 ,  (1 − α_i) · I ),      α_i = [ α_i^x ; α_i^k ]
```

`α^x` is the schedule the planner was trained with and is not touched. `α^k` is a new schedule for k that the user is free to choose. The paper calls this a "pseudo-forward" process because nobody ever trains on noisy k; it exists only so that a reverse process over k can be written down. In the real-robot setup α^x is a cosine schedule and α^k a linear one, the latter borrowed from model-based diffusion.

Sampling starts at i = I with y_I = [x_I; k_I] drawn from N(0, I).

### Step 3: Look ahead to clean candidates

To take a reverse step the method needs the **joint score** ∇ log p_i(y_i). The paper starts from an identity that holds for any diffusion:

```
∇ log p_i(y_i)  =  ∫ s(y_0 | y_i) · p(y_0 | y_i) dy_0
s(y_0 | y_i)    =  −( y_i − √α_i · y_0 ) / ( 1 − α_i )
```

In words: the score is the average, over all clean samples y_0 that could have produced the current noisy y_i, of "the direction from y_i back to that clean sample". A one-line example for the x part: with x_i = 0.8, α_i = 0.64 and a candidate x̂_0 = 1.2, s = −(0.8 − 0.8 × 1.2) / 0.36 ≈ +0.44. The arrow points right, toward the candidate.

The posterior p(y_0 | y_i) cannot be sampled directly, because it involves V. So the method samples from a **proposal** q that it *can* sample, and corrects with importance weights:

```
q(y_0 | y_i) = p_θ(x_0 | x_i) · q_k(k_0 | k_i)
q_k(k_0 | k_i) = N( k_i / √α_i^k ,  (1/α_i^k − 1) · I )
```

- **Plan candidates.** p_θ(x_0 | x_i) is the pretrained planner itself. Take the current noisy plan x_i and run the planner's ordinary reverse steps from i all the way down to 0, N times with different noise. That gives N clean candidate plans x̂_0. This is the paper's Algorithm 2.
- **Backup candidates.** There is no learned model for k, so q_k is a Gaussian centred on the rescaled current k_i. Draw N_K candidates k̂_0 from it. Example: with k_i = 0.6 and α^k = 0.36, the centre is 0.6 / 0.6 = 1.0 and the standard deviation is √(1/0.36 − 1) ≈ 1.33: early on, the search over backups is wide. With α^k = 0.9 the centre is 0.63 and the standard deviation 0.33: late in the process the search has narrowed.

Why denoise all the way? Because V only means something for a finished plan. A cheaper guess would be the one-step Tweedie estimate that most guidance methods use, or the noisy sample itself. The ablation in *Results* shows what those shortcuts cost.

### Step 4: Weigh every pair

The paper's main theorem says what the importance weight of a candidate pair is under this proposal:

```
w(x̂_0, k̂_0)  ∝  V(x̂_0, k̂_0) · p(k̂_0)
```

Everything else cancels. The planner's own density p_θ cancels because the plan candidates were drawn from the planner. The Gaussian terms cancel because q_k was chosen to match the forward kernel for k. What is left is exactly the part the proposal ignored: do the two fit together (V), and is this backup plausible a priori (p(k)).

All N × N_K combinations are evaluated. Toy numbers for illustration, not from the paper: N = 3 plans (A swerves left, B goes straight, C swerves right), N_K = 2 backups, uniform p(k), λ = 1.

| Pair | Feasible? | J | Weight V |
|---|---|---|---|
| A, k₁ | No | – | 0 |
| A, k₂ | No | – | 0 |
| B, k₁ | Yes | 2.0 | 0.135 |
| B, k₂ | No | – | 0 |
| C, k₁ | Yes | 0.5 | 0.607 |
| C, k₂ | Yes | 1.0 | 0.368 |

The weights sum to 1.110. Plan A has total weight 0, plan B 0.135 / 1.110 = 12%, plan C 0.975 / 1.110 = 88%. Backup k₁ has 67% and k₂ 33%.

### Step 5: Estimate the joint score

```
∇ log p_i(y_i)  ≈  Σ over pairs [ s(ŷ_0 | y_i) · V(x̂_0, k̂_0) · p(k̂_0) ]  /  Σ over pairs [ V(x̂_0, k̂_0) · p(k̂_0) ]
```

This is the identity of Step 3 with the integral replaced by a weighted sum over the candidates. Because s is linear in the candidate, the formula has a simple reading (our simplification, it follows directly from the definition of s): the score points from the current noisy sample toward the **weighted mean of the clean candidates**.

Continuing the toy example, say the three plans differ in a lateral offset of −1, 0 and +1 m. The weighted mean is 0.12 × 0 + 0.88 × 1 = 0.88 m. The noisy plan is pulled toward a right swerve, and the noisy backup is pulled toward k₁, because that is the combination the model-based module can support. Nobody computed a gradient of the collision checker.

Two properties are worth noticing.

- **Fidelity to the planner.** Every candidate plan came out of the pretrained planner, so the weighted mean stays where the planner's own samples are. The paper stresses this as "minimally perturbing the model-free score". A projection, by contrast, can move a sample anywhere.
- **It goes both ways.** The x part of the score is weighted by which backups exist, and the k part by which plans are being considered. That is the "mutual compatibility" in the paper's title.

### Step 6: Take one reverse step

With the joint score in hand, the update is a standard one for each half (Algorithm 1):

```
y_{i−1} = √(α_{i−1}/α_i) · ( y_i + (1 − α_i) · score )  +  [ extra DDIM terms for x ;  0 ]
```

The first term rescales the current estimate of the clean sample to the next noise level. For x, the extra terms are the usual DDIM noise-direction term plus optional fresh noise σ_i·z. For k there are none: k follows the update rule of Model-Based Diffusion (MBD). Then i decreases by one and Steps 3–5 are repeated.

A small inconsistency in the paper: Equation 2 writes the DDIM noise-direction term with a minus sign, which is the standard form, while Algorithm 1 prints it with a plus sign.

**Cost.** Because each of the I steps contains a full look-ahead denoising, one JM2D sample needs I(I + 1)/2 evaluations of the score network instead of I. With I = 25, as on the real robot, that is 325 instead of 25. On top of that the batch grows with N for the network and with N × N_K for the potential. The real-robot settings are I = 25 DDPM steps, N = 128, N_K = 128.

**Special case.** If V splits into a part that only depends on x and a part that only depends on k, and p(k) is uniform, the joint process falls apart into two independent ones (the paper's Corollary 3): conditional generation of x guided by a non-differentiable rule, and model-based diffusion over k. The paper uses the first of these, with no k at all, to compare against constrained diffusion planners.

### Step 7: Backstop

The potential encourages feasible pairs. It does not guarantee one. So if the final sample has V(x_0, k_0) = 0, the method runs a single model-based optimization step, which in the safety setting means the ordinary safety filter. The hard guarantee therefore comes from the same place as in the sequential baseline. The claim of the paper is that the filter has much less to do, because the plan it receives was already shaped around it.

## Worked example

**Part 1. One denoising step in a parking aisle.** Toy numbers for illustration, not from the paper. A diffusion planner trained on open-aisle driving proposes a path past a row of parked cars. At test time a trolley stands on the left of the aisle. The safety module's backup is "brake in a straight line", and it can certify a plan only if the braking corridor stays clear.

| Stage | What happens |
|---|---|
| Current state | Step i = 15 of 25. The noisy plan is still a blur around the aisle centre. |
| Look ahead | The planner finishes denoising 3 copies: A passes left (through the trolley), B goes down the middle, C keeps right. |
| Backup candidates | k₁ = brake hard, k₂ = brake gently. |
| Evaluate V | A has no clear braking corridor: weight 0 for both. B is clear only with hard braking. C is clear with both. The weights are those of the table in Step 4. |
| Weighted mean | 88% on C, 12% on B: a path 0.88 m right of centre, paired mostly with k₁. |
| Reverse step | The noisy plan moves toward that mean and loses some noise. At i = 14 the look-ahead candidates already lean right. |

After a few such steps the "pass left" mode has died out. Nothing forbade it explicitly. It simply never received any weight. A sequential filter would instead have let the planner pick A a good fraction of the time and then braked.

**Part 2. A real row of the paper's results.** In the maze experiment the authors cripple the backup controller on purpose: variant "x+y+" may only accelerate in the positive x and y directions. This is the situation of Figure 1 made measurable. Over 50 roll-outs with wall padding w = 0.20:

| | RAIL (sequential) | JM2D |
|---|---|---|
| Safe success rate | 0.62 | 0.76 |
| Intervention rate | 0.61 | 0.40 |
| Task horizon | 417.3 | 259.7 |

RAIL's planner does not know the backup can only push one way, so it keeps proposing plans that the weak backup cannot protect, and the filter overrides on 61% of timesteps. JM2D's planner has in effect been shown, at every denoising step, which plans that weak backup can protect, and proposes those.

## Results

The paper has four experiments. The first two test the full joint method (plan + backup). The last two drop k and test only the constrained-generation half against published constrained diffusion planners.

### Joint sampling in PointMaze

**Setup.** D4RL PointMaze: a point robot with state in R⁴ (position, velocity) and action in R² (force) must reach a goal without touching the walls. The planner is a pretrained Diffusion Policy with horizon H = 32. The model-based module is a reachability-based safety policy (RTD) that computes a failsafe backup action k ∈ R². At test time the walls are **padded** by a width w that the planner never saw in training, so more and more of its habitual paths become unsafe.

![Figure 3. The PointMaze task. The robot (red dot) must reach the goal (green dot). At test time every wall is thickened by a padding w; w = 0 is the maze the policy was trained on. Right: a close-up of the padding. (From the paper.)](fig3.jpg)

Figure 3 shows the same maze at w = 0, 0.15 and 0.25. At 0.25 the corridors are visibly narrower.

**Baselines.** **Diffusion Policy** alone, with no filter. **RAIL**: the same policy and the same safety filter, applied sequentially. **Gibbs**: alternate sampling of plan and backup.

**Metrics.** **Safe success rate**: share of trials that reach the goal with no collision. **Intervention rate**: share of timesteps on which the external safety filter had to override. **Task horizon**: time to finish.

![Figure 4 (left and middle panels). Left: safe success rate against wall padding. Right: intervention rate against wall padding. Blue solid = JM2D, green dash-dot = Gibbs, orange dashed = RAIL, red dotted = Diffusion Policy with no filter. (From the paper.)](fig4.jpg)

The paper gives Figure 4 only as plots. The values below are read off the plot and are approximate.

| Padding w | Safe success: DP alone | Intervention: RAIL / Gibbs / JM2D |
|---|---|---|
| 0.00 | 0.90 | 0.39 / 0.18 / 0.15 |
| 0.05 | 0.89 | 0.40 / 0.22 / 0.16 |
| 0.15 | 0.77 | 0.43 / 0.26 / 0.21 |
| 0.20 | 0.61 | 0.52 / 0.34 / 0.28 |
| 0.25 | 0.27 | 0.61 / 0.47 / 0.37 |

All three filtered methods keep safe success between about 0.91 and 1.0 at every padding (left panel). In the third panel, not shown here, the task horizon read off the plot rises from about 2.7 s to 3.9 s for JM2D, from 3.1 s to 4.6 s for Gibbs and from 3.3 s to 4.9 s for RAIL, while unfiltered Diffusion Policy stays near 2.4 s.

**Backup quality** (50 roll-outs, w = 0.20). "High quality" is an accelerate-then-brake maneuver (accelerate for 0.5 s, then decelerate to rest). The two low-quality variants may only accelerate in +x, +y or only in −x, −y.

| Backup | RAIL: success / horizon / intervention | JM2D: success / horizon / intervention |
|---|---|---|
| High quality | 0.90 / 351.7 / 0.52 | 0.94 / 297.7 / 0.24 |
| Low quality (x+y+) | 0.62 / 417.3 / 0.61 | 0.76 / 259.7 / 0.40 |
| Low quality (x−y−) | 0.60 / 367.7 / 0.72 | 0.88 / 366.3 / 0.47 |

**Number of Monte Carlo samples.** Intervention rate of JM2D for different N (plan candidates) and N_K (backup candidates):

| N_K | N = 4 | N = 8 | N = 16 |
|---|---|---|---|
| 16 | 0.300 | 0.286 | 0.268 |
| 32 | 0.305 | 0.280 | 0.244 |
| 64 | 0.280 | 0.264 | 0.220 |
| 128 | 0.296 | 0.252 | 0.225 |
| 256 | 0.270 | 0.255 | 0.226 |

![Figure 5. The same numbers as a heat map: intervention rate for each combination of N (horizontal) and N_K (vertical). Lighter is better. The right-hand column (N = 16) is the lightest. (From the paper.)](fig5.jpg)

### Real robot

A Franka arm picks up a mug. The diffusion policy was trained on 100 teleoperated demonstrations, takes the mug's SE(3) pose (from ArUco markers) and the robot's proprioception, and outputs absolute end-effector poses. At test time, obstacles that were never in the demonstrations are placed in the workspace.

![Figure 7. Top row: the plain diffusion policy reaches for the mug, hits the unseen obstacle (the red box on the small shelf) and knocks it off. Bottom row: the same policy combined with a reachability-based safety filter through JM2D goes around the obstacle and grasps the mug. (From the paper.)](fig6.jpg)

Figure 7 is the whole real-robot result: one failure sequence for the plain policy and one success sequence for JM2D. The detail that the red box ends up on the floor is read off the photos. The paper reports no success rates, trial counts or timings for the robot.

### Constrained generation on the donut

Here k is removed, and the task is only: sample from the planner's distribution (the donut) restricted to a small feasible region. The baseline projects noisy samples onto the feasible set at every denoising step.

![Figure 9, panels (a) and (b). The grey ring is the training distribution. The red area is forbidden at test time, so only the thin slice of the ring on the right, and the empty area on the far left, are feasible. Left: JM2D samples sit on the right-hand slice of the ring. Right: projection puts many samples on the far left, feasible but nowhere near the data. (From the paper.)](fig7.jpg)

In Figure 9, JM2D produces 60 of 64 samples that are valid and inside the distribution. Projection produces valid samples, but 31 of 64 lie far outside the data distribution: they were noise that happened to be on the left early on, and the projection locked them there.

### Constrained generation of robot motion plans

**Setup.** D3IL Avoiding: the end effector of a 7-DOF arm must reach a green line while passing between red obstacles. State in R⁴ (current and desired end-effector position), action in R² (Cartesian velocity), episodes capped at 200 timesteps. The planner is Diffuser-style over state-action pairs with horizon H = 8 (x ∈ R⁴⁸). At test time blue obstacles are added. 5 seeds, 100 trials each.

![Figure 10, panel (b). Top-down view of the four test scenarios. Red dots are the training obstacles, the green line is the goal, and the blue areas are the constraints added at test time. From left to right: Top Left, Top Right, Both, Cluttered. (From the paper.)](fig8.jpg)

Figure 10 shows the four scenarios. The first three come from the DPCC benchmark. Cluttered is new in this paper and leaves only narrow gaps.

**Baselines.** **SafeDiffuser** projects each state separately, without a dynamics model. **DPCC** projects whole trajectories onto a feasible set under approximate linear dynamics, with padded safety margins. **MPD** steers with cost gradients evaluated on noisy samples. **#Vio** is the number of constraint violations (lower is better).

| Algorithm | Top Left: success / #Vio | Top Right: success / #Vio |
|---|---|---|
| DPCC | 0.87 ± 0.04 / 0.02 | 0.72 ± 0.06 / 0.77 |
| SafeDiffuser | 0.15 ± 0.12 / 13.18 | 0.07 ± 0.02 / 18.27 |
| MPD | 0.13 ± 0.13 / 11.97 | 0.08 ± 0.06 / 14.85 |
| JM2D | 0.77 ± 0.10 / 1.13 | 0.83 ± 0.15 / 0.29 |

| Algorithm | Both: success / #Vio | Cluttered: success / #Vio |
|---|---|---|
| DPCC | 0.66 ± 0.15 / 1.46 | 0.0 ± 0.0 / 6.52 |
| SafeDiffuser | 0.01 ± 0.01 / 11.66 | 0.01 ± 0.01 / 22.92 |
| MPD | 0.03 ± 0.03 / 10.80 | 0.02 ± 0.02 / 12.71 |
| JM2D | 0.84 ± 0.10 / 0.37 | 0.75 ± 0.01 / 0.32 |

![Figure 11. Planned paths in the Cluttered scenario, start at the bottom, goal line at the top. Left: SafeDiffuser. Middle: DPCC. Right: JM2D. The left paths loop and stall, the middle ones are jagged and never get through, the right ones are smooth and pass the gaps. (From the paper.)](fig9.jpg)

Figure 11 shows why Cluttered separates the methods. SafeDiffuser (left) gets caught in local traps. DPCC (middle) pads the obstacles to cover its model error, and with the padding the gaps close. JM2D (right) produces smooth paths through the gaps without a dynamics model, because the smoothness comes from the planner's own samples.

**How good must the look-ahead be?** The ablation replaces the full look-ahead denoising by u denoising steps followed by a one-step Tweedie estimate. u = 0 means evaluating V on the one-step estimate directly (our reading of the paper's four schemes).

| u | Top Left: success / #Vio | Top Right: success / #Vio |
|---|---|---|
| 0 | 0.13 ± 0.15 / 12.92 | 0.06 ± 0.07 / 18.34 |
| 1 | 0.47 ± 0.24 / 3.54 | 0.33 ± 0.23 / 5.24 |
| 2 | 0.50 ± 0.30 / 3.14 | 0.45 ± 0.17 / 2.80 |
| 5 | 0.68 ± 0.23 / 1.83 | 0.65 ± 0.19 / 1.15 |
| 10 | 0.70 ± 0.22 / 1.6 | 0.81 ± 0.19 / 0.41 |

| u | Both: success / #Vio | Cluttered: success / #Vio |
|---|---|---|
| 0 | 0.0 ± 0.02 / 12.98 | 0.01 ± 0.02 / 23.19 |
| 1 | 0.32 ± 0.18 / 5.76 | 0.34 ± 0.12 / 1.35 |
| 2 | 0.50 ± 0.16 / 3.48 | 0.39 ± 0.15 / 1.11 |
| 5 | 0.82 ± 0.09 / 0.59 | 0.63 ± 0.12 / 0.65 |
| 10 | 0.84 ± 0.07 / 0.38 | 0.73 ± 0.09 / 0.49 |

![Figure 12. Left: on the donut, a radar plot of data fidelity (DF), constraint alignment (CA) and objective alignment (OA) for look-aheads of 0, 1, 10, 50 steps and full denoising; a larger triangle is better. Middle: mean success (OA) on Avoiding against u. Right: the paper's "Mean CA" on Avoiding against u. (From the paper.)](fig10.jpg)

In Figure 12 the triangle grows with every extra look-ahead step and is largest for full denoising. One thing to know when reading the right-hand bar chart: its bars *rise* with u, although the violation counts in the table fall. The bar heights match the reciprocal of the mean violation count across the four scenarios (for u = 10: 1 / 0.72 ≈ 1.39). So taller is better there; this is our reading, the paper does not say how the bar is computed.

How to read these numbers:

- **Safety is equal; the difference is how often the filter acts.** RAIL, Gibbs and JM2D all use the same external filter, and the paper states that none of them violates safety. JM2D's intervention rate is the lowest at every padding, roughly 0.15 against 0.39 at w = 0 and 0.37 against 0.61 at w = 0.25 (read off the plot).
- **"Roughly halves" is true for the good backup, less so for the weak ones.** 0.24 vs 0.52 is a bit under half. 0.40 vs 0.61 and 0.47 vs 0.72 are about two thirds.
- **The benefit grows when the backup is weak.** With the high-quality backup, success is 0.94 vs 0.90. With the crippled ones it is 0.76 vs 0.62 and 0.88 vs 0.60. This is the paper's strongest evidence that the planner has learned to respect what the backup can do.
- **More plan candidates help more than more backup candidates.** In the N / N_K table every row improves from N = 4 to N = 16. Down the columns the trend is weak and not monotone (for N = 4: 0.300, 0.305, 0.280, 0.296, 0.270).
- **JM2D is not best everywhere.** On Top Left, DPCC has higher success (0.87 vs 0.77) and far fewer violations (0.02 vs 1.13). The appendix sentence that JM2D "consistently achieves higher success rates and fewer constraint violations" than projection baselines does not hold for that column. JM2D's advantage is on the harder layouts, and on Cluttered it is the only method that works at all.
- **The look-ahead is where the method's quality comes from.** With u = 0 JM2D is as bad as MPD and SafeDiffuser (0.0–0.13 success). Most of the gain arrives by u = 5 to 10.
- **Small mismatches.** The Figure 4 caption says 80 trials for each of 5 seeds; the text says 100 simulations per seed. The main-table JM2D numbers (0.77 / 0.83 / 0.84 / 0.75) are slightly above the u = 10 row (0.70 / 0.81 / 0.84 / 0.73); presumably the main table uses a longer look-ahead, but the paper does not say. "CA" is called constraint alignment (share of valid samples) in one section and constraint adherence (violation count) in another.

## Limitations

What the authors state:

- **Compute.** Alignment is bought with a full denoising inside every denoising step. When that extra cost is worth paying is left open.
- **The planner must already cover the feasible region.** The method only reweights what the planner can generate. If the planner has one mode and that mode is infeasible, there is nothing to reweight. In the authors' words, effectiveness "fades when the learned policy becomes less multimodal".
- **No hard guarantee from JM2D itself.** A separate backup optimization is still needed.

What we notice:

- **No wall-clock numbers anywhere.** With I(I + 1)/2 network evaluations, N = 128 and N × N_K potential evaluations per step, the planning rate on the real robot matters a great deal, and it is not reported.
- **No equal-compute baseline.** The obvious cheap alternative, sampling many plans from the plain planner and keeping the first one the filter accepts, is not compared at the same budget of network and filter evaluations.
- **The real-robot result is one qualitative sequence.**
- **Low-dimensional model-based variables.** k is in R² in the only experiment that uses it. Exploring k with an isotropic Gaussian will get harder as k grows.
- **Missing settings.** λ, the prior p(k), and I, N, N_K for the simulated experiments (apart from the ablation grid) are not given. The unit of the task horizon in the backup table is not stated. The real-robot settings list "rejection sampling" as the sample selection strategy without explaining it.

## Questions you might have

**Q. Why not just sample many plans and keep one the safety filter accepts?**
That is sequential sampling with rejection, and it works when feasible plans are common. The paper's argument is that with tight constraints many plans have no compatible backup at all, so most samples are wasted, and that steering during denoising finds compatible pairs more efficiently. Figure 2 illustrates this. What the paper does not give is a comparison at equal compute, so how large the advantage is per network evaluation remains open; that is our observation, not the paper's.

**Q. Where does the safety guarantee come from?**
From the model-based safety filter, exactly as in RAIL. JM2D's potential only makes feasible pairs likely. If the final pair is infeasible, the filter's backup is applied. So JM2D does not make the system safer than the filter does; it makes the filter interrupt less.

**Q. Why evaluate V on fully denoised candidates and not on the noisy sample?**
A collision checker or a reachability analysis applied to a noisy trajectory answers a meaningless question, and the one-step Tweedie estimate at high noise is a blurry average of many plans. The ablation shows the consequence: with u = 0, success on Avoiding is 0.0–0.13, and it climbs to 0.70–0.84 by u = 10.

**Q. How is this different from classifier guidance or MPD?**
Three ways. It needs no gradient of the cost, only evaluations. It evaluates the cost on clean look-ahead samples drawn from the planner, so the correction stays on the planner's distribution. And it denoises a second variable, the model-based output, alongside the plan. With a factorised potential and no k it reduces to rule-guided conditional generation, which the paper notes explicitly.

**Q. Why does k need its own diffusion? Could the optimizer not just solve for k for each candidate plan?**
It could, when the optimization is cheap and always has a solution. The paper's setting is the opposite: for many plans no feasible k exists, and the optimizer may be non-convex. Sampling k from a Gaussian that narrows over the denoising steps turns "solve an optimization for every candidate" into "evaluate J and g on N × N_K pairs", and it lets the surviving backups tell the plan where to go.

**Q. What would I need to try it?**
A pretrained diffusion planner you can run from an arbitrary intermediate step, and a model-based module for which you can evaluate cost and feasibility of a (plan, output) pair. No training. The authors list the libraries they build on: Diffusers, Robomimic and Zonopy. The paper points to a project page and does not say whether code is released.

## Practical lens

**Where it fits a parking stack.** The structure is a familiar one in learned-sampling planning: a learned module proposes and a model-based module decides. In learned-sampling parking planners such as the committed trajectory distribution planner (IROS 2023) and LA3T\* (T-ASE 2025) the network proposes where to sample and the sampling-based planner builds the trajectory; LA3T\*'s adaptive biasing ratio sets the share of learned samples from the network's confidence, which is one answer to "how much should the planner trust the learned part right now". JM2D gives the reverse channel: let the learned part see, during generation, what the model-based part can do with each proposal. For a parking stack, x could be a diffusion planner's trajectory and k an emergency-stop or pull-back maneuver, with V a collision check of both against the current occupancy map.

**What would break on a real car.**

- **Real time.** 325 network evaluations for I = 25, times a batch of 128, plus a collision check on every pair, at every replanning cycle. The paper gives no timing, and an onboard computer is not a lab workstation.
- **Coverage.** In a narrow slot the feasible set is tiny and may not overlap what the planner learned at all. JM2D cannot create a multi-point turn the planner has never produced.
- **The backup for a car.** For a point mass, "brake to rest" is always available. For a nonholonomic car wedged between pillars, a certified backup is harder to define, and V is zero much more often.
- **The guarantee is only as good as the filter.** The reachability filter assumes a correct map and localization, which is exactly what cannot be assumed in a garage.

**What you could try in a week.** The conditional-generation special case, with no k, is small enough. Train a small diffusion planner on trajectories from a sampling-based parking planner in a 2D parking map. At test time add obstacles and use an existing collision checker as V (1 if the whole trajectory is free, 0 otherwise). Implement the look-ahead with u = 5 or 10 steps. Then run the comparison the paper skips: JM2D against plain rejection sampling at the same number of network evaluations, reporting the share of feasible, in-distribution plans.

**Paper opportunity.** Make the model-based variable k something from a sampling-based parking planner. One candidate is the choice of branch in a target tree, or the parameters of the committed trajectory, with V equal to "can the sampling-based planner connect to it within the time budget". That would be joint generation of a learned proposal and the classical planner's completion, with a potential doing the job the adaptive biasing ratio does now. Whether the look-ahead can be made cheap enough for a replanning loop (fewer steps, a distilled sampler) is the open technical question, and the authors name the same one.

## Key terms

- **Model-free / model-based**: here, a learned generative planner with no explicit dynamics or constraint model vs a module that solves an explicit optimization.
- **Interaction potential V(x, k)**: a non-negative score of how well a plan x and a model-based output k fit; zero when the constraint is violated.
- **Joint sampling**: generating x and k together from p_θ(x)·p(k)·V(x, k), as opposed to x first and k afterwards.
- **Score**: the gradient of the log-density of noisy samples; the direction a denoising step moves in.
- **Tweedie score**: the score written in terms of a clean sample, −(x_i − √α_i·x_0)/(1 − α_i).
- **Self-normalised importance sampling**: estimating an average under one distribution from samples of another by weighting and dividing by the sum of weights.
- **Safety filter / intervention**: a module that overrides the planner's action with a certified backup when needed; each override is an intervention.
- **Model-Based Diffusion (MBD)**: diffusion-style sampling over an optimization variable with no learned model, using only evaluations of the objective.
