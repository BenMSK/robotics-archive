> **TL;DR** A sampling-based MPC such as MPPI only checks safety inside its short prediction horizon, so it can drive into a state from which no control can avoid a crash. This paper learns a neural network that says "from this state, is safety still recoverable?" and makes MPPI obey it at every step. It also fixes the side effect, that most random samples now break the rule and are wasted, by rewiring bad samples onto good ones during the rollout, as a particle filter does. On a simulated 1/5-scale race car with only 30 samples the crash rate is 0.04 against 0.46 for Shield-MPPI, at 73 Hz.

| At a glance | |
|---|---|
| **Task** | Keep a sampling-based MPC (MPPI, CEM) safe for all future time, not only inside its prediction horizon |
| **Input → output** | Current state, a dynamics simulator, a cost, and a function h(x) marking unsafe states → the next control command |
| **Core idea** | Learn an approximate discrete-time control barrier function from rollouts of a nominal policy, enforce it at every rollout step, and resample rule-breaking samples onto surviving ones |
| **Tested on** | AutoRally 1/5-scale car (simulation and a real dirt track), a planar drone with ground effect, a Dubins car |
| **Headline result** | Crash rate 0.04 vs 0.46 (Shield-MPPI), 0.98 (MPPI) and 1.00 (CEM) with 30 samples and horizon 15; the same collision rate with about 5× fewer samples |
| **Code** | Project website https://mit-realm.github.io/ns-vimpc/ ; the paper itself does not say whether code is released |

## Why this paper

Picture a car entering a parking garage ramp with a planner that looks 1.5 seconds ahead. Inside those 1.5 seconds nothing is in the way, so the planner happily keeps its speed. One step later the wall at the end of the ramp enters the horizon, and by then the car cannot brake or turn hard enough. Every plan inside the horizon was collision-free, and the car still crashed.

This is the "safety beyond the horizon" problem. The textbook cures are a longer horizon or a terminal constraint that forces the plan to end in a state known to be safe forever. Both are hard to use for a nonlinear vehicle, and the paper notes that practitioners rarely do.

The paper is worth reading for two reasons. First, it gives a practical recipe to bolt a learned "is this state still recoverable?" function onto MPPI, the sampling-based controller many labs already use. Second, it contains a sampling trick (resampling during the rollout) that is useful on its own, with or without the learned function, whenever random samples are thrown away because they violate a constraint. That situation is familiar to anyone who has run a sampling-based planner in a narrow space.

## Before you read

- **MPC and the prediction horizon.** Model predictive control (MPC) plans a short sequence of K future controls using a model of the vehicle, applies only the first one, then replans from the new state. K steps is the *prediction horizon*. Everything after step K is invisible to the planner.
- **MPPI and CEM (sampling-based MPC).** Instead of solving the K-step problem with gradients, these methods draw N random control sequences around the previous solution, simulate each one (a *rollout*), score it with the cost, and return a weighted average of the samples. MPPI (Model Predictive Path Integral) gives each sample a weight that shrinks exponentially with its cost. CEM (Cross-Entropy Method) averages the k cheapest samples. They need no gradients, so the dynamics can be a black-box simulator.
- **Importance sampling.** A way to estimate an average under a distribution you cannot sample from: sample from another one you can, and correct with weights. If almost all the weight lands on one or two samples, the estimate is noisy. The *effective sample size* (ESS) measures how many samples really count.
- **Control-invariant set and recursive feasibility.** A set of states is control-invariant if, from any state inside, some allowed control keeps you inside at the next step, and so forever. An MPC is recursively feasible if finding a safe plan now guarantees a safe plan exists at the next step too. Ending every plan inside a control-invariant set gives exactly that.
- **Control barrier function (CBF).** A scalar function B(x) whose sign marks such a set: here B(x) ≤ 0 means "safe and recoverable" and B(x) > 0 on every unsafe state. The barrier condition limits how fast B may rise toward zero in one step. A controller that always satisfies it never leaves the safe set.
- **Particle filter resampling.** A particle filter tracks many hypotheses ("particles"). After each measurement, particles that disagree with it get low weight and are replaced by copies of particles that agree. The paper borrows exactly this step, with "the state is safe" playing the role of the measurement.

## The problem

The paper works with discrete-time dynamics `x_{k+1} = f(x_k, u_k)`, a cost J over K-step control sequences, and an **avoid set** A = {x : h(x) > 0}. The function h is something simple the user writes down, such as "distance past the track edge". The goal is low cost while x_k stays outside A for **all** k ≥ 0, not only for k ≤ K.

| Approach | How it handles safety | Where it fails |
|---|---|---|
| MPPI or CEM with a collision cost | Adds a large penalty C for every rollout state inside A | Looks only K steps ahead. A state can be collision-free now and doomed one step later. |
| Longer horizon | Sees further | More computation per step, and the variance of the sampled estimate grows exponentially with K (shown later). |
| Terminal control-invariant set | Forces the plan to end in a set that is safe forever | Such sets are hard to find for nonlinear systems. Bounding the dynamics gives over-conservative sets. Grid-based Hamilton-Jacobi (HJ) reachability scales exponentially with state dimension and is impractical beyond about 5 state variables. |
| Shield-MPPI (S-MPPI) | Uses h itself as a barrier function and penalises violations of the barrier condition | A distance-like h marks the unsafe states but ignores input limits: the car may be unable to steer or brake hard enough to satisfy the condition, so the guarantee does not hold. |
| Any hard state constraint in sampling-based MPC | Samples that violate it get weight near zero | With a strict constraint most samples violate it, the estimate rests on a handful of survivors, and the computation spent on the rest is wasted. |

So there are two separate problems. One is **where to get a good barrier function** for a nonlinear system with bounded inputs. The other is **how to sample efficiently** once a strict constraint is in place.

## Key idea

The paper answers each problem with one component and calls the combination **Neural Shield VIMPC (NS-VIMPC)**. VIMPC, variational inference MPC, is the family that contains MPPI and CEM. The version built on MPPI is **NS-MPPI**.

1. **A learned barrier (DPNCBF).** Pick any existing controller π, for example Shield-MPPI. Define V(x) as the worst value of h the system will ever reach if it starts at x and follows π forever. If V(x) ≤ 0, then π never enters the avoid set from x, so x is provably recoverable (π itself is the proof). The paper shows this V is a valid discrete-time control barrier function, and trains a neural network to approximate it. The name is Discrete-time Policy Neural Control Barrier Function.
2. **Resampling-Based Rollouts (RBR).** While rolling out the N samples step by step, check the barrier condition for every sample at every step. Any sample that breaks it is replaced on the spot by a copy of a sample that has not, and then continues with its own remaining controls. No rollout is wasted.

**An analogy.** Driving at night, your headlights reach 40 m. "Nothing within 40 m" does not make you safe: at 100 km/h you need more than 40 m to stop. An experienced driver carries a second rule that is not about what is visible: "at this speed, on this road, could I still stop or turn if something appeared?" That rule is the barrier function. It was learned from many past drives, it is cheap to evaluate, and obeying it keeps you safe beyond what the headlights show.

For RBR, think of a team of scouts exploring a cave. When one scout hits a dead end, you do not send them home. You move them next to a scout who is still in an open passage and let them explore from there.

Figure 1 shows the effect of RBR. Both panels have the same car (blue dot), the same black obstacles and the same number of samples (green).

![Figure 1. Left ("Standard"): Gaussian samples fan out, most pass through the black obstacles or leave the track, and only a few are useful. Right ("Ours"): with resampling-based rollouts every sample is rewired to stay in the safe corridor, so all of them describe the narrow gap between the obstacles. The orange line is the resulting control estimate. (From the paper.)](fig1.jpg)

| | Shield-MPPI (before) | NS-MPPI (this paper) |
|---|---|---|
| Barrier function | The hand-written h itself | A network trained to predict the worst future h under a policy, so input limits are built in |
| Safety check covers | States where h says "unsafe" | States that are still collision-free but no longer recoverable |
| Samples that violate the constraint | Get near-zero weight and are wasted | Are rewired onto surviving samples during the rollout |
| Samples for the same collision rate (AutoRally) | 190 | 40 once resampling is added, even with the hand-written barrier |

## How it works

```flow
1. Mark the unsafe set | The user writes h(x), positive on states to avoid (off the track, inside an obstacle).
2. Learn the barrier offline | Roll out a nominal policy (Shield-MPPI) and train a network B_θ to predict the worst h it will ever reach.
3. Sample control sequences | Draw N Gaussian control sequences around the previous solution, as MPPI does.
4. Roll out with resampling | At each step check the barrier condition and rewire violating samples onto surviving ones.
5. Weight and average | Turn cost plus barrier penalty into importance weights and take the weighted mean.
6. Execute and repeat | Apply the first control, reuse the solution as the next sampling centre, and start again from the new state.
```

Figure 2 is the paper's own overview. The purple box on the left is step 2 (offline). The two green boxes are steps 3–5 (online).

![Figure 2. Overview. Left: states collected from driving are turned into a learned barrier B_θ (blue = safe region, orange band = unsafe). Middle: during the rollout, red sample branches that leave the safe region are resampled onto blue ones before propagating to the next step, up to step K. Right: the surviving samples are averaged with weights (green = low weight, blue = high weight) to give the control u*. (From the paper.)](fig2.jpg)

### Step 1: Mark the unsafe set

The user supplies the avoid set through one function:

```
A = { x : h(x) > 0 }
```

In words: h is positive exactly on the states we must never visit. For the AutoRally car the state has 8 numbers (longitudinal and lateral velocity, yaw rate, front and rear wheel speeds, heading error, lateral offset e_y from the track centreline, and position s along the track). The controls are steering and throttle/brake. The base h depends on e_y and the half track width w_I = 1.5 m, and changes sign at the track edge.

For training, the paper reshapes h (Appendix C) so it **jumps** at the edge instead of crossing zero smoothly: the base value minus 0.3 inside the track, plus 0.2 between the edge and the "crash width" w_O, and a constant 2.8 beyond w_O. The reason is practical. A network never fits a function exactly, and if h crosses zero gently, a small fitting error moves the learned boundary a long way. A jump of 0.5 at the edge leaves room for that error.

A note on the paper: equation (C.1) prints the base function as `w_I² − e_y²`, which is positive *inside* the track. That contradicts the avoid-set convention, and the paper's own plot (its Figure 19, not reproduced here) shows the opposite sign, negative at the centre and zero at ±1.5 m. We read the intended function as `e_y² − w_I²`.

### Step 2: Learn the barrier offline

**What a barrier must satisfy.** A discrete-time control barrier function (DCBF) for the avoid set A is a function B with two properties:

```
(a)  B(x) > 0                                  for every x in A
(b)  if B(x) ≤ 0, some allowed control u gives   B(f(x, u)) − B(x) ≤ −a · B(x)
```

Here a is a constant between 0 and 1. Property (a) says B flags every unsafe state. Property (b) is the barrier condition. Rearranged, it reads `B(next) ≤ (1 − a) · B(now)`.

A numeric example with a = 0.5. If B(now) = −2, the next value must be at most −1. If B(now) = −1, the next must be at most −0.5. B may creep up toward zero, but each step it can close at most half of the remaining gap, so it never crosses zero. That is Theorem 1 (from the Shield-MPPI paper): any controller that satisfies the condition at every step keeps the set {B ≤ 0} forward-invariant, meaning the system never leaves it.

The words "some **allowed** control" in (b) are the hard part. Writing a function with property (a) is easy (h itself works). Property (b) must hold with the real, bounded steering and braking. The paper stresses that in discrete time with nonlinear dynamics this does not come for free, and that many works which plug a CBF into MPC only have (a).

**The construction.** Take a policy π and define its *policy value function*:

```
V(x0) = max over k ≥ 0 of  h(x_k)        where x_0, x_1, x_2, … follow π from x0
```

In words: the worst (largest) h the system ever reaches from x0 if it follows π forever. Theorem 2 says V is a DCBF, and the argument is short.

- V(x) ≥ h(x), because the maximum includes k = 0. So V > 0 wherever h > 0. That is property (a).
- V(next state under π) ≤ V(x), because the worst over the rest of a trajectory cannot exceed the worst over the whole trajectory. So when V(x) ≤ 0, the change V(next) − V(x) is ≤ 0, and 0 ≤ −a · V(x). That is property (b), and the control that achieves it is π(x), which respects the input limits by definition.

So the value function of **any** policy is a valid barrier. A better π gives a larger safe set; a clumsy π gives a small but still valid one.

**Training.** V is defined over an infinite future, so it cannot be computed directly. The paper writes it recursively, as in reinforcement learning, with a discount factor γ between 0 and 1:

```
V(x_k) = max{ h(x_k),  (1 − γ) · h(x_k) + γ · V(x_{k+1}) }
```

In words: the value now is the larger of "how bad it is now" and a blend of now and the value one step later. A network V_θ is trained by minimising the squared difference between V_θ(x_k) and this right-hand side computed with V_θ(x_{k+1}).

A numeric example. Say h(x_k) = −1.0 (comfortably on the track), but V_θ(x_{k+1}) = 0.5 (the policy will leave the track later), and γ = 0.99. The target is max{−1.0, 0.01 · (−1.0) + 0.99 · 0.5} = max{−1.0, 0.485} = 0.485. The state is labelled unsafe now, although h says it is fine. This is how information about a future crash travels backwards to the states that cause it.

Why the discount? Without it the recursion has more than one solution. For example, a constant equal to an upper bound of h satisfies the undiscounted equation everywhere but tells you nothing. The discount removes that ambiguity. The paper does not give the value of γ, the value of a, the network size or the amount of training data.

**One last safeguard.** The controller does not use V_θ directly. It uses

```
B_θ(x) = max{ h(x), V_θ(x) }
```

In words: never report a state as safer than h says. Even if the network is wrong somewhere, the safe set of B_θ is contained in the safe set of h, so the original collision constraint is still enforced inside the horizon.

Figure 21 (from the paper's appendix) shows the data and the result for the AutoRally track.

![Figure 21. Left: the states collected in simulation (orange dots); dots outside the blue track lines are runs where the car left the track. Right: the learned barrier over the track, drawn with the other state dimensions fixed at their dataset means. Blue is B ≤ 0 (safe), red is B > 0 (unsafe). Look at the red patches just before the sharp turns: there the car is still on the track but no longer recoverable. (From the paper.)](fig21.jpg)

The data come from rolling out Shield-MPPI in simulation, including runs where it leaves the track. The paper states the goal plainly (Remark 5): a **good approximation** of a DCBF, not a verified one. Checking a neural network against condition (b) is intractable in general.

### Step 3: Sample control sequences

Online, the method is MPPI with two changes. First, the MPPI part, in the paper's "control as inference" language.

Treat "this control sequence is optimal" as a random event o with probability

```
p(o = 1 | u) ∝ exp(−J(u))
```

In words: cheaper sequences are exponentially more likely to be called optimal. With a prior p0(u) over control sequences, Bayes' rule gives the posterior `p(u | o = 1) ∝ exp(−J(u)) · p0(u)`. This is the distribution we would like to draw the control from, but we cannot sample it directly.

So approximate it with a Gaussian of mean v and fixed covariance Σ, choosing v to minimise the KL divergence from the posterior to the Gaussian. The best mean turns out to be simply the posterior mean, `v* = E[u]` under p(u | o = 1). That mean is estimated by importance sampling: draw u_1 … u_N from a proposal r(u) that is easy to sample, and compute

```
v̂ = Σ_i  w_i · u_i ,      w_i = ω(u_i) / Σ_j ω(u_j) ,      ω(u) = exp(−J(u)) · p0(u) / r(u)
```

In words: the control estimate is a weighted average of the samples, where a sample's weight is high if its cost is low, corrected for the fact that it was drawn from r rather than from the prior. Dividing by the sum of the weights makes them add up to 1 and removes an unknown constant. The paper points out that this "self-normalised" estimator is slightly biased for finite N, a detail many MPPI papers skip.

MPPI is the special case where the prior is a zero-mean Gaussian and the proposal is a Gaussian centred on the previous solution v̄. Then `ω(u) ∝ exp(−[J(u) + uᵀ Σ⁻¹ v̄])`.

A numeric example, ignoring the correction term. Three samples with costs 1, 2 and 5 have exp(−J) = 0.368, 0.135 and 0.0067, so the weights are 0.72, 0.27 and 0.01. Now give the third sample a constraint penalty C = 1000: its weight becomes zero for all practical purposes. That is how hard constraints are normally added, `J_new(u) = J(u) + C · Σ_k 1[x_k ∈ A]`, and it is exactly what wastes samples.

### Step 4: Roll out with resampling

This is the second contribution. Let the penalty C go to infinity. The constraint part of the posterior becomes a product of 0/1 factors, one per time step:

```
p(u | o = 1) ∝ exp(−J(u)) · p(u) · Π_k 1[x_k is safe]
```

In words: a control sequence has zero probability as soon as one of its states is unsafe. The product over time steps is the key. It has the same shape as a particle filter, where each time step brings a "measurement" that particles either agree with or not. So the paper treats each sampled control sequence as a particle with weight

```
ŵ_k = ŵ_{k−1} · 1[x_k is safe]
```

and resamples at every step of the rollout. Because the weights are only 0 or 1, resampling means: every particle that has just become unsafe is replaced by a copy of a randomly chosen particle that is still safe. "Safe" here means the barrier condition of Step 2 holds with B_θ.

Figure 3 shows one resampling step with three particles.

![Figure 3. Left: three particles a, b, c start from x_0. After the first control, state x_1^a (red) violates the constraint while x_1^b and x_1^c (green) do not. Right: particle a is rewired. Its state and its first control are replaced by those of particle c, but it keeps its own next control u_1^a, now applied from x_1^c. All three particles reach t = 2. (From the paper.)](fig3.jpg)

Three details matter.

- **What is copied.** The state and the control *prefix* (the controls already applied) come from the surviving particle. The remaining controls stay the rewired particle's own. So after rewiring the two particles share a past and then split again, which keeps the samples diverse.
- **Cost of the check.** Every particle is checked at every step except the last: N · (K − 1) evaluations of the barrier per rollout. Each one is a network evaluation, which is our reading of why NS-MPPI runs somewhat slower than MPPI for the same N.
- **If every particle violates.** Nothing is resampled. The barrier penalty in the cost (Step 5) still ranks the samples, so the least-violating ones dominate.

**Is the estimate still correct?** Theorem 3 says yes. Take a sample a drawn from the safe part of a distribution, and an independent sample b from the whole distribution. Define b̃ = b if b is safe, otherwise a. Then b̃ is distributed exactly like a safe sample. Rewiring does not distort the distribution, so averages computed from rewired samples are unbiased (Corollary 1).

**How much does it help?** Theorem 4 works out a toy problem. Each of the K controls lies in [−1, 1], and a sequence is safe only if every control is in [0, 1]. Samples are uniform. Without resampling, the variance of the estimate of each control is

```
Var = (1/N) · (2^K / 3 − 1/4)
```

In words: the variance doubles with every extra step of horizon. With N = 50 and K = 1 it is 0.0083. With N = 50 and K = 10 it is 6.8, a standard deviation of 2.6 for a quantity whose true value is 0.5 and which lives in [−1, 1]. The cause is simple: a random sequence is safe at all 10 steps with probability 1/1024, so with 50 samples you usually have none.

With resampling, about half the particles fail at each step and are rewired, so all 50 stay alive. The paper's bound is of order `(1 / (1 − 2^(−N)))^K + (1 − 2^(−N))^K`. The base is still raised to the power K, but it is within 2^(−N) of 1, so for any realistic N the variance is essentially constant in K.

The second measure is the estimated effective sample size:

```
ESS = 1 / Σ_n w_n²         (w_n are the normalised weights)
```

In words: how many equally weighted samples the weighted set is worth. Four samples with weights (1, 0, 0, 0) give ESS = 1. Weights (0.25, 0.25, 0.25, 0.25) give ESS = 4. Theorem 5 shows that giving the previously zero-weight samples a non-zero weight through rewiring never lowers this number, as long as the rewired samples' weights are not drastically larger than the original ones (the paper gives the exact bound).

### Step 5: Weight and average

Each rewired control sequence is scored with the task cost plus a barrier penalty summed over the K steps:

```
J_new(u) = J(u) + C · Σ_k  max{ 0,  B(x_{k+1}) − B(x_k) + a · B(x_k) }
```

In words: the bracket is how far a step is from satisfying the barrier condition. It is zero when the condition holds and grows with the size of the violation, so when no fully safe sample exists the least-bad one still wins. In the experiments the task cost is a quadratic penalty on the deviation from a target state (in practice a target speed). Plain MPPI additionally gets a collision cost for leaving the track. Shield-MPPI and NS-MPPI get the barrier penalty instead and no explicit collision cost.

The weights and the weighted mean v̂ are then computed as in Step 3.

One caveat the paper raises itself (Remark 4). Even if every sample is safe, their **average** may not be. If half the safe samples pass an obstacle on the left and half on the right, the mean goes straight through it. The paper can only prove the mean is safe when the set of safe control sequences is convex, which obstacle avoidance is not. It reports that the method works well anyway, and suggests replacing an unsafe mean with one of the safe rollouts as a possible fix. This is not part of the tested method.

### Step 6: Execute and repeat

Only the first control of v̂ is sent to the vehicle. v̂ then becomes the centre of the sampling distribution for the next cycle. With N = 30 samples and K = 15 steps on AutoRally, NS-MPPI runs at 73.64 Hz, against 107.31 Hz for Shield-MPPI and 130.05 Hz for MPPI (Table II).

## Worked example

**Part 1. A wall beyond the horizon.** Toy numbers for illustration, not from the paper. A car drives down a garage aisle at v = 10 m/s toward a wall d = 20 m ahead. It can brake at most 3 m/s². The MPC step is 0.1 s and the horizon is K = 10 steps, so it sees 1 s, or 10 m at this speed. The cost only asks to hold 10 m/s.

The naive unsafe function is h = −d: unsafe only on contact. A true barrier for this simple system is "stopping distance minus distance to the wall":

```
B(x) = v² / (2 · 3) − d
```

Take a = 0.5, so each step needs `B(next) ≤ 0.5 · B(now)`.

| Time | State if speed is held | B | Barrier condition | What happens |
|---|---|---|---|---|
| 0.0 s | d = 20, v = 10 | −3.33 | | Start |
| 0.1 s | d = 19, v = 10 | −2.33 | needs ≤ −1.67: holds | Keep speed |
| 0.2 s | d = 18, v = 10 | −1.33 | needs ≤ −1.17: holds | Keep speed |
| 0.3 s | d = 17, v = 10 | −0.33 | needs ≤ −0.67: **violated** | "Keep speed" is rejected at d = 18 |
| 0.3 s | d = 17.02, v = 9.7 (full brake) | −1.33 | needs ≤ −0.67: holds | Braking starts |

The barrier forces braking 18 m from the wall, while the wall is still 8 m beyond what the horizon can see. An MPC with the plain collision cost keeps 10 m/s until the wall enters the horizon at d = 10 m. There the stopping distance is 16.7 m, and nothing can prevent the crash.

Now the sampling side. Suppose N = 4 control sequences are rolled out from d = 18 m. Two happen to brake at this step and two hold the speed.

| | Without RBR | With RBR |
|---|---|---|
| The two "hold speed" samples | Violate the condition, get weight ≈ 0 | Are replaced by copies of the two braking samples, then continue with their own later controls |
| Samples that shape the answer | 2 of 4 | 4 of 4 |
| After 10 such steps | Almost no sample has survived every check | All 4 are still alive |

**Part 2. The paper's drone.** The Drone task is a planar quadrotor that must fly as fast as possible through a low, narrow corridor near the ground, with ground-effect aerodynamics. Figure 7 compares NS-MPPI and Shield-MPPI with a short horizon of K = 10.

![Figure 7. Top (NS-MPPI): the green sampled rollouts already point downward, and the blue flown path dives under the large black obstacle and passes through the gap. Bottom (S-MPPI): the samples point straight ahead, and the path ends at the face of the obstacle. Orange is the estimated optimal trajectory. (From the paper.)](fig7.jpg)

| Moment | NS-MPPI | Shield-MPPI |
|---|---|---|
| Far from the obstacle | No sampled trajectory touches anything within 10 steps. The learned barrier is already rising, so samples that keep flying level violate the condition and are rewired onto descending ones (our reading of the mechanism). | No sampled trajectory touches anything, so nothing discourages flying level. It keeps accelerating to the right. |
| Obstacle enters the horizon | Already low enough to slip under it. | Too fast and too high to descend in time. |
| Outcome | Passes through the corridor. | Hits the obstacle. |

The paper's summary of this figure: NS-MPPI starts descending "even before any of the original collision constraints are violated", while S-MPPI "is unaware of the obstacles beyond the prediction horizon".

## Results

**Setup.** Three simulated systems: AutoRally (a 1/5-scale rally car, 8 states, on a closed track with nine turns), Drone (planar quadrotor with ground effect, 6 states), and a Dubins car (constant speed, the heading rate is the control). Baselines are MPPI, CEM and Shield-MPPI (S-MPPI). The S-MPPI used here has its gradient-based "local repair" step removed so that it stays gradient-free. The barrier is always trained on rollouts of S-MPPI.

**Metrics.** On AutoRally a *collision* is contact with the track boundary after which the car can still drive, and a *crash* is contact after which it cannot continue. On Drone the paper does not define *success*; we read it as getting through the corridor.

**Speed and safety with very few samples** (AutoRally, target speed 12 m/s, K = 15, N = 30; Table II)

| Controller | Crash rate | Collision rate | Control rate (Hz) |
|---|---|---|---|
| **NS-MPPI** | **0.04** | **0.06** | 73.64 |
| S-MPPI | 0.46 | 0.70 | 107.31 |
| MPPI | 0.98 | 1.00 | 130.05 |
| CEM | 1.00 | 1.00 | 88.17 |

**A harder track with obstacles** (AutoRally, 50 trials, N = 100; Figure 10)

| Controller | Crash rate | Collision rate |
|---|---|---|
| S-MPPI | 0.90 | 1.00 |
| S-MPPI + RBR (hand-written barrier, resampling added) | 0.28 | 0.28 |
| **NS-MPPI** (learned barrier + RBR) | **0.04** | **0.18** |

![Figure 10. Left: driven paths on the track with black obstacles; orange (S-MPPI) paths end at obstacles and walls, green (NS-MPPI) paths cover the whole lap. Right: crash and collision rates with error bars for the three controllers in the table above. (From the paper.)](fig10.jpg)

**Short horizons on Drone** (N = 500, read off the plot in Figure 6)

| Horizon K | NS-MPPI success / crash | Best baseline success / lowest baseline crash |
|---|---|---|
| 10 | ≈ 1.0 / 0 | ≈ 0.6 (CEM) / ≈ 0.4 (CEM) |
| 20 | ≈ 1.0 / 0 | ≈ 0 / ≈ 0.5 |
| 30 | ≈ 0.2 / 0 | ≈ 0 / ≈ 0.95 |
| 50 | ≈ 0 / 0 | ≈ 0 / ≈ 1.0 |

![Figure 6. Success rate (left) and crash rate (right) on Drone against the control horizon, with 500 samples. The green NS-MPPI line stays at crash rate 0 for every horizon and at success 1.0 for horizons 10 and 20. All three baselines (blue MPPI, red dashed CEM, orange S-MPPI) crash in roughly 40% of the runs or more at every horizon. (From the paper.)](fig6.jpg)

**Target speed sweep on AutoRally** (20 trials per point, read off the plot in Figure 5)

| Target speed | Deterministic crash rate: MPPI / S-MPPI / NS-MPPI | Stochastic crash rate: MPPI / S-MPPI / NS-MPPI |
|---|---|---|
| 6 m/s | 0 / 0 / 0 | ≈ 0.4 / 0 / 0 |
| 10 m/s | ≈ 0.6 / 0 / 0 | ≈ 0.8 / ≈ 0.1 / 0 |
| 14 m/s | 1.0 / ≈ 0.1 / 0 | 1.0 / ≈ 0.6 / ≈ 0.3 |
| 18 m/s | 1.0 / ≈ 0.3 / 0 | 1.0 / ≈ 0.9 / ≈ 0.4 |
| 22 m/s | 1.0 / 1.0 / 0 | 1.0 / 1.0 / ≈ 0.2 |

![Figure 5. Rows: crash rate, collision rate, average speed. Columns: deterministic and stochastic dynamics. Green (NS-MPPI) stays at zero crashes and collisions in the deterministic column while orange (S-MPPI) climbs to 1 at 22 m/s. In the stochastic column every method collides almost always, and the green crash-rate line rises to about 0.3–0.4 in the middle of the range. (From the paper.)](fig5.jpg)

**Sample efficiency of RBR alone** (AutoRally, 100 trials, S-MPPI with and without RBR)

![Figure 8. Collision rate against the number of sampled trajectories per time step. Blue (Shield-MPPI) needs 190 samples to reach the collision rate marked by the horizontal dashed line. Orange (Shield-MPPI with RBR) reaches it at 40 samples, the red dot. (From the paper.)](fig8.jpg)

How to read these numbers:

- **The headline is safety at tiny sample counts.** With 30 samples, S-MPPI crashes 11 times as often as NS-MPPI (0.46 vs 0.04). The price is control rate: 73.64 Hz against 107.31 Hz, which the paper calls "slightly lower" and still enough for most robots.
- **RBR and the learned barrier both matter, and RBR is the bigger part.** On the obstacle track, adding RBR alone to S-MPPI cuts the crash rate from 0.90 to 0.28. The learned barrier takes it from 0.28 to 0.04. The paper attributes 72% of the total reduction to RBR, which matches (0.90 − 0.28) / (0.90 − 0.04). The same caption says NS-MPPI has "85% fewer crashes" and that RBR "fixes 62%" of S-MPPI's crashes. Those two figures match the absolute drops (0.86 and 0.62), not relative ones: by the bars, the relative reduction from 0.90 to 0.04 is about 96%.
- **5× fewer samples.** In Figure 8, RBR reaches S-MPPI's 190-sample collision rate with 40 samples. The caption also states a 74% lower collision rate at 50 samples.
- **Longer horizons are not a free fix.** In Figure 6 every baseline gets *worse* as the horizon grows from 10 to 50, at a fixed 500 samples. The Dubins experiment isolates the reason. Both controllers use a valid, exact barrier and N = 50. Without RBR, S-MPPI is safe at short horizons and crashes from K ≥ 7 (near 1.0 at K = 10, read off the plot), because 50 samples no longer contain one that satisfies the barrier at every step. With RBR the crash rate stays at 0 for every horizon up to 20. This is Theorem 4 in action.
- **NS-MPPI's success also drops at long horizons on Drone** (about 0.2 at K = 30), although it never crashes. The paper does not comment on this. Our reading is that it stops making progress rather than failing unsafely.
- **The stochastic claim is stronger in the text than in the plot.** The caption of Figure 5 says NS-MPPI "achieves a crash rate of near 0" under stochastic dynamics. Read off the plot, it is near 0 only at 6 and 10 m/s and about 0.2–0.4 above that. It is still the lowest of all methods.
- **"Target speed" is a stress knob, not an achieved speed.** In the bottom row of Figure 5 the average speed of every method stays between about 5.5 and 6.7 m/s, even for a 22 m/s target (read off the plot). A higher target mainly makes the cost push harder against safety.
- **ESS.** On AutoRally the ESS of MPPI and S-MPPI is concentrated near 1: one sample decides the control. For NS-MPPI it is spread over much larger values (the paper's Figure 9, not reproduced here).

**Why not use an existing reachability solver for the barrier?** Two side experiments answer this. On Drone, a barrier from a grid-based HJ solver gives much lower success at longer horizons, because a grid over 6 states is too coarse to represent the thin corridor and marks it unsafe. On Dubins, the concurrent DualGuard-MPPI method, which filters rollouts with a continuous-time HJ value function, crashes with both a small and a large safety margin: with the small margin the filter acts too late, with the large one it overshoots and violates a heading limit, because the continuous-time optimal control is held constant over a discrete step.

**Hardware.** The real AutoRally car ran on a dirt track bounded by drainage pipes, with all computation on board (Intel i7-6700 CPU and Nvidia GTX-750ti GPU). Two tests:

- **Adversarial cost.** The cost *rewards* unsafe states. MPPI steers into the nearest boundary immediately. S-MPPI crashes at the first turn. NS-MPPI completes 10 laps without a collision, though the car visibly oscillates. The paper reads this as the cost still pulling it toward the boundary.
- **Unsafe user input.** The target speed is set far too high. MPPI crashes at the second turn, S-MPPI at the seventh, NS-MPPI completes the track without an accident (Figure 16).

![Figure 16. Top: photos of the real car in the three runs. Bottom: simulated trajectories for the same setting. Blue (MPPI) ends at turn T2, orange (S-MPPI) ends at turn T7, green (NS-MPPI) covers the whole track. The panel labels give the target speeds the controllers were asked to track. (From the paper.)](fig16.jpg)

## Limitations

- **The barrier is an approximation with no guarantee.** The authors say so directly: the usual DCBF safety guarantee does not hold unless the network happens to be a true DCBF, and verifying that is intractable.
- **The executed control is an average.** As noted in Step 5, the mean of safe samples can be unsafe when the safe set is not convex. The paper proves safety only under convexity and leaves the general case to future work.
- **The barrier is learned for one environment.** Its input is the vehicle state, including the position along the track. Nothing describes the surroundings. A new track, or a moved obstacle, means collecting data and training again. The paper does not say how the barrier was trained for the obstacle variant of the track, and it contains no moving obstacles.
- **Missing training details.** The network architecture, γ, a, the penalty C, the dataset size and the training time are not given. Reproducing the results would need the project code.
- **The safe set is only as good as the nominal policy.** The barrier certifies states from which Shield-MPPI stays safe. Where Shield-MPPI is weak, the learned safe set shrinks and the controller becomes conservative (our reading; the paper does not measure this).
- **RBR improves safety, not task performance.** The conclusion says this explicitly. On Drone the success rate of NS-MPPI still falls at long horizons.
- **Small trial counts and no hardware numbers.** Simulation results use 20 to 100 trials per setting. The hardware section reports which turn each baseline crashed at, with no repeated runs or rates.
- **"Real-time on a CPU".** The abstract claims CPU real-time planning, and Table II gives 73.64 Hz, but the paper does not say which machine produced that table. The hardware section says the on-board CPU and GPU were both used.
- **Weaker baseline.** S-MPPI is run without its local repair step.

## Questions you might have

**Q. Why not simply use a longer horizon?**
It costs more per cycle, and for sampling-based MPC it backfires. The chance that a random control sequence satisfies a constraint at every step shrinks geometrically with the horizon, so the weighted average rests on fewer and fewer samples. Theorem 4 puts this as a variance that doubles with every extra step, and the Dubins experiment shows a controller with a perfect barrier starting to crash at K ≥ 7 with 50 samples. A barrier lets you keep the horizon short and still be safe.

**Q. How is this different from Shield-MPPI?**
Shield-MPPI uses the hand-written h as its barrier and adds the barrier violation to the cost. That h flags unsafe states but does not account for limited steering and braking, so satisfying the condition may be impossible. NS-MPPI swaps h for a learned policy value function, which builds the input limits in, and adds resampling so that samples violating the condition are reused. Shield-MPPI is also the policy whose rollouts the barrier is trained on.

**Q. Why learn the value function of some policy instead of the optimal safe value function?**
Because the value function of any policy is already a valid barrier (Theorem 2), and, in our reading, evaluating a fixed policy is much easier than optimising over all controls. You only need rollouts and a regression loss. The cost is conservatism: the certified safe set contains only states that this particular policy can keep safe.

**Q. Does rewiring samples bias the control estimate?**
No. Theorem 3 shows that a rewired sample has exactly the distribution of a sample drawn from the safe region, so the Monte Carlo average stays unbiased. The remaining bias is the usual one from normalising the weights, which standard MPPI has as well. And when no sample at all is safe at some step, there is nothing to copy: resampling is skipped and only the barrier penalty in the cost acts. The paper has no fallback controller for that case.

**Q. Can the barrier be trusted under model error?**
The paper gives evidence, not proof. The barrier is trained on states collected in simulation, and the paper mentions no separate training on real data, so our reading is that the same network ran on the real car. There it keeps the car on the track under an adversarial cost and an unsafe speed target. In simulation with added Gaussian disturbances the crash rate rises to roughly 0.2–0.4 at high target speeds (read off the plot), so the protection is clearly not absolute.

## Practical lens

**Where it fits a parking stack.** This is a controller-level method, below the path planner. In a parking stack it would sit where a tracking MPC sits: given a reference from a sampling-based parking planner such as TargetTree-RRT\*, an MPPI-style controller follows it, and the barrier says when the car is about to enter a state it cannot recover from. MPC with a non-uniform horizon (IEEE Access 2021) deals with the horizon itself; this paper keeps the horizon short and adds a learned safety check that reaches past it. RBR is close in spirit to learned-sampling planners: both exist because uniform or Gaussian samples are wasted in narrow spaces. Those planners learn where to sample. RBR repairs samples after the fact, with no learning.

**What would break on a real car.**

- **The barrier knows one track.** Its input is the vehicle state in track coordinates. A parking lot has a different obstacle layout every time, so the barrier would need the local map (an occupancy grid, or free-space distances) as input. The paper does not show that.
- **Other cars and pedestrians.** Everything in the paper is static. A value function that predicts "the worst future h" would also need the motion of other agents.
- **Low speed, tight space.** The experiments are high-speed racing, where the danger is momentum. In a parking aisle the danger is geometry: a nonholonomic car that has turned into a dead end. A barrier could in principle capture this too ("from here no manoeuvre gets out"), but forward-only rollouts of a tracking policy would not teach it gear changes.
- **Averaging across both sides of a pillar.** The non-convex case from Remark 4 is the normal case in a parking lot.

**What you could try in a week.** RBR alone needs no training. Take an MPPI path tracker in a simulated narrow aisle, use the plain collision check as the 0/1 constraint, and add the per-step rewiring. Measure collision rate and ESS against the number of samples, as in the paper's Figures 8 and 9. If 40 samples do what 190 did, that is a direct saving on an on-board computer.

**Paper opportunity.** A map-conditioned barrier for parking: train the policy value function of an existing planner-plus-tracker over many randomly generated lots, with the local occupancy grid as input, and use it both as a terminal constraint for the controller and as a rejection test for planner samples. "A learned recoverability function for nonholonomic vehicles in unseen narrow spaces" is something this paper does not attempt. A second, smaller idea is to apply rollout resampling inside a sampling-based planner's steering function and study it together with learned sampling.

## Key terms

- **Prediction horizon (K)**: the number of future steps the MPC simulates in each cycle.
- **Recursive feasibility**: if a safe plan exists now, one is guaranteed to exist at the next step as well.
- **Control-invariant set**: a set of states from which some allowed control always keeps the system inside.
- **Discrete-time control barrier function (DCBF)**: a function B, positive on unsafe states, with a condition `B(next) ≤ (1 − a) · B(now)` that keeps the system in {B ≤ 0}.
- **Policy value function**: the worst value of h ever reached from a state when following a fixed policy; a valid DCBF by Theorem 2.
- **DPNCBF**: the neural network approximation of that policy value function.
- **Resampling-Based Rollout (RBR)**: during the rollout, samples that violate the constraint are replaced by copies of samples that do not.
- **Effective sample size (ESS)**: 1 / Σ w², the number of equally weighted samples a weighted set is worth.
