> **TL;DR** Diffusion and flow-matching planners have millions of parameters, far too many for formal verification tools. SaGe-MP does not verify the planner. It verifies a tiny neural tracking controller (two hidden layers of 8 or 16 neurons) that follows one sampled plan, and proves that the robot stays collision-free and reaches the goal from every start state in a set, under bounded disturbances. In a unicycle test where naively tracked VLM plans were safe in 16% of 50 trials, the whole start set is certified safe.

| At a glance | |
|---|---|
| **Task** | Prove that a robot following a generative planner's plan never leaves the safe set and ends in the goal set |
| **Input → output** | One sampled reference (K states) + a box of start states + a disturbance bound → one guaranteed box per time step and a pass/fail certificate; at run time, the certified reference to track |
| **Core idea** | Do not verify the planner. Verify the small closed loop "dynamics + tiny tracking controller" around each sampled plan, and keep a library of the plans that pass |
| **Tested on** | Unicycle, planar quadcopter (6D) and 3D quadcopter (12D) in simulation with K = 100 steps; a real differential-drive robot; diffusion, CFM, neural ODE and Gemini 2.5 Pro as planners |
| **Headline result** | The whole start set is certified where tracking without a certificate was safe for 94.4% (diffusion), 81.5% (CFM) and 16% (VLM) of samples |
| **Code** | Not stated; the paper gives no link |

## Why this paper

More and more planners let a diffusion model output the trajectory itself. Anyone who has tested on a real car asks the same thing: how do you know that this output is safe, and that the car can follow it? A diffusion model can draw a smooth path that clips a pillar, or one with a curvature the steering cannot produce.

The usual answers are statistical. Run many simulations, count collisions, report a rate. That says little about the one rare start pose that ends in the pillar.

This paper gives an answer with a hard guarantee: for every start state in a box and every disturbance within a bound, the closed-loop robot stays in the safe set. It reaches that guarantee without touching the planner, which is why it works for diffusion, flow matching, neural ODEs and even a vision-language model. After reading this post you should be able to say what exactly is proven, what is not, and what you would need to try it on a car model.

## Before you read

- **Generative motion planner (GMP).** A network that turns a start, a goal and some context (an image, a text prompt) into a reference trajectory: a list of K states. Diffusion models, conditional flow matching (CFM), neural ODEs and vision-language models (VLMs) are all used this way. A GMP is usually multimodal: for the same task it may propose "pass above the obstacle" or "pass below".
- **Open loop, closed loop, tracking controller.** Executing a plan open loop means trusting it blindly. Closed loop means a controller looks at the current state at every step and corrects the error. A **tracking controller** is a controller whose only job is to stay near a given reference.
- **Reachable set and its over-approximation (RSOA).** The reachable set at time k is the set of all states the system can be in at that time, over all allowed start states and disturbances. If it never touches an obstacle, no trajectory does. For a nonlinear system with a network in the loop it cannot be computed exactly, so one computes a simple shape, here a box, that is guaranteed to contain it. If the box is safe, the true set is safe. The cost is conservatism: the box can be much bigger than the truth.
- **Neural network verification (NNV).** Tools such as CROWN, and the library auto_LiRPA built on it, take a box of inputs and return guaranteed bounds on the network's output. They work by replacing every nonlinear unit (a ReLU, a sine) by a pair of straight lines that enclose it over the range of inputs it can see. Every replacement adds some slack, so the bounds get looser as the network grows. In practice this works up to a few hundred neurons.
- **Computational graph.** Any chain of operations (a network, a dynamics formula, or both one after the other) written as a graph that a tool can walk through. auto_LiRPA bounds computational graphs, not only networks. That is what lets the paper bound "dynamics and controller, repeated K times" as one object.

## The problem

A GMP's output has two weak points. It may be **unsafe** (it leaves the safe set), and it may be **dynamically infeasible** (the GMP outputs states, not controls, so the robot may be unable to follow them). The paper lists what people do about it.

| Approach | How it works | Where it fails |
|---|---|---|
| Verify the GMP with NNV | Bound the planner's outputs directly | A GMP has millions of neurons. The bounds become useless. |
| Statistical checks (conformal prediction, simulation) | Estimate reachable sets from samples | Only probabilistic. Conformal prediction assumes training and test data are exchangeable, which feedback control often breaks. The number of samples needed grows quickly with the horizon. |
| Control barrier function (CBF) filters | Override unsafe commands | CBF corrections often assume simplified dynamics such as a single integrator. Neural CBFs enforce their condition only at sampled states. |
| Predict action sequences instead of states | The plan is a list of controls, so it is feasible by construction | The outputs are discontinuous, and GMPs predict them poorly. |
| Project the plan onto feasible trajectories | Correct the GMP output toward the dynamics | No guarantee of feasibility, and expensive replanning under model error. |

So there is a trade-off: large, expressive models with no hard guarantee, or small verifiable models that cannot plan complex behavior.

The paper states the goal as two problems. **Design**: train a controller whose closed-loop trajectories resemble the planner's plans while being safe and feasible. **Verification**: prove that from every start state in the set X_I the system stays in the safe set S for all K steps and is in the goal set X_G at step K. Nothing is assumed about the planner. It may be random, learned or classical.

## Key idea

**Keep the big planner as an open-loop idea generator, and put every guarantee on a small controller that tracks its output.**

Once a reference τ has been sampled, it is a fixed list of numbers. The system "robot dynamics + small tracking controller following τ" is a small computational graph, however large the network that produced τ. NNV tools can handle that graph. The question changes from "is the diffusion model safe?", which nobody can answer, to "can this specific plan be tracked safely from every start state in a box?", which can be computed.

**An analogy.** An architect sketches a building. Nobody can audit the architect's imagination, and nobody needs to. A structural engineer checks the specific drawing with conservative load margins and stamps it. If a drawing fails, the architect draws another one. The approved drawings go into a folder, and only drawings from that folder get built.

| | Verifying the planner | SaGe-MP |
|---|---|---|
| What is verified | A network with millions of neurons | Dynamics plus a controller with at most about 100 neurons |
| Role of the planner | Must be safe by itself | Only proposes references |
| Guarantee | Not computable today | Hard, for a set of start states and bounded disturbances |
| Dynamic feasibility | Hoped for | Enforced, because the certified trajectory is a rollout of the real dynamics |
| Retraining the planner | Often needed | Not needed |

## How it works

```flow
1. Train one small controller | An MLP with at most about 100 neurons learns to track references. It sees the errors to the next N reference points.
2. Sample a reference | The GMP outputs τ = [p_1, …, p_K]. From here on τ is a constant.
3. Unroll the closed loop | Dynamics and controller are chained for K steps into one graph, the T-NFL.
4. Bound the graph | auto_LiRPA returns a box for the state at every step: the RSOA.
5. Check the boxes | Every box must lie in the safe set, and the last box in the goal set.
6. Build a library offline | Repeat steps 2–5 and keep C certified pairs of reference and RSOA.
7. Run | Sample a fresh GMP plan, pick the nearest library reference, track it.
```

![Figure 1. Top: the GMP turns an image and a prompt into a reference τ. Middle: the controller π_θ receives the errors e_k to the next N reference points and outputs u_k; the dynamics f, with disturbance w_k, give the next state. This loop is repeated K times. Bottom: one-shot reachability gives the RSOA (colored boxes along the path), and certified pairs go into the library. (From the paper.)](fig1.jpg)

Everything is built on one model of the robot:

```
x_(k+1) = f(x_k, u_k, w_k)
```

x_k is the state at step k (for a unicycle: position, heading, speed), u_k is the control, and w_k is a disturbance that nobody controls. The only thing assumed about w_k is a bound: each component lies within ±w̄, and w̄ is known in advance. The paper notes that such bounds can also be estimated from data.

### Step 1: Train one small controller

**Input.** The controller π_θ does not see the state or the reference directly. It sees the errors to the next N reference points:

```
e_k = [ p_(k+1) − x_k,  p_(k+2) − x_k,  …,  p_(k+N) − x_k ]
```

p_(k+1), …, p_(k+N) are the next N points of the reference and x_k is the current state. A one-dimensional example with N = 3 (toy numbers): the robot is at 2.0 and the next reference points are 2.1, 2.3 and 2.6, so e_k = [0.1, 0.3, 0.6]. The growing gaps tell the controller that the reference is speeding up, before it happens. The paper does not give the value of N.

**Why this input.** Looking at errors, not at absolute positions, means the controller only has to answer "how do I close this gap?". Where to go is the planner's job. The paper's point is that this division of labor is what allows π_θ to stay under about 100 neurons. One controller is trained for all references. It is not retrained per plan.

**Network.** A multi-layer perceptron (MLP) with leaky-ReLU activations. In the experiments it has two hidden layers of 8 neurons each, or 16 each for the planar quadcopter with learned dynamics.

**Loss.** Three terms, weighted by λ1, λ2, λ3 (values not given):

```
L = λ1 · L_track + λ2 · L_state + λ3 · L_ctrl

L_track = mean over the next N steps of ‖x_(j+1) − p_(j+1)‖²
L_state = mean of  softplus(x_(j+1) − x_U) + softplus(x_L − x_(j+1))
L_ctrl  = mean of  softplus(u_j − u_U)     + softplus(u_L − u_j)
```

- L_track is the squared distance between where the robot actually is (x) and where the reference says it should be (p).
- L_state and L_ctrl punish leaving the allowed box of states [x_L, x_U] and controls [u_L, u_U]. softplus(z) = log(1 + e^z) is a smooth version of max(0, z). Three values make it concrete: a control 2 units over its limit costs softplus(2) ≈ 2.13; a control 2 units inside costs softplus(−2) ≈ 0.13; one 5 units inside costs about 0.007. So the penalty is close to zero well inside the limits and grows linearly outside.

The x in these formulas are closed-loop states: the controller is rolled out for N steps through the dynamics f and the gradient flows back through that rollout. This requires f to be differentiable. It also means the controller is trained on the trajectories it produces itself, and never on the reference alone.

### Step 2: Sample a reference

The GMP is called once: P(start, goal, context) → τ = [p_1, …, p_K], a list of K states. The four planner types used in the paper produce τ in different ways.

| Planner | How it produces τ |
|---|---|
| Neural ODE (NODE) | A learned vector field is integrated forward from the start state |
| Conditional flow matching (CFM) | A learned ODE carries a random sample to a trajectory |
| Diffusion | A random trajectory is denoised step by step |
| VLM (Gemini 2.5 Pro) | Returns position waypoints from an image and a prompt; they are linearly interpolated |

From this moment τ is a constant. This is the step that removes the planner from the proof: whatever happened inside the diffusion model, the verifier only sees K fixed points.

### Step 3: Unroll the closed loop (T-NFL)

One closed-loop step is "compute the errors, run the controller, apply the dynamics":

```
x_(k+1) = f( x_k,  π_θ(p_(k+1) − x_k, …, p_(k+N) − x_k),  w_k )
```

The **Tracking Neural Feedback Loop (T-NFL)**, written Γ, is this step applied K times and stored as one computational graph:

```
Γ(x_I, τ, w) = [x_1, …, x_K]
```

Its inputs are the start state x_I, the fixed reference τ and the disturbance sequence w = (w_1, …, w_K). Its output is the whole closed-loop trajectory. Near the end of the plan fewer than N future points remain, so the reference is padded with copies of its last point p_K until it has K + N points.

Why build one big graph instead of checking step by step? That question is answered in the next step. For now note the size. With a 2 × 8 controller and K = 100, the graph contains the controller 100 times: 1,600 neuron evaluations (our arithmetic). That is small enough for NNV. A planner with millions of neurons, unrolled the same way, would not be.

### Step 4: Bound the graph

The uncertain inputs are given as boxes:

```
X_I = { x : ‖x − x_I‖∞ ≤ ε }        start states
W   = { w : ‖w‖∞ ≤ w̄ }              disturbance at each step
```

‖·‖∞ is the largest absolute component, so these are boxes with half-width ε and w̄. The reference τ is passed as a constant.

auto_LiRPA then returns, for every step k, two **affine** (straight-line) functions of the inputs that enclose the true state:

```
Γ_low_k(x_I, w)  ≤  Γ_k(x_I, τ, w)  ≤  Γ_up_k(x_I, w)        for all x_I in X_I, all w in W
```

The RSOA at step k is the box from the smallest value of the lower function to the largest value of the upper function:

```
R̂_k = [ min Γ_low_k ,  max Γ_up_k ]        min and max over x_I in X_I and w in W
```

Finding the minimum of a straight-line function over a box is trivial: go to the right corner. A toy example in one dimension (not from the paper): suppose the tool returns lower = 0.3·x_I + 2.0 and upper = 0.4·x_I + 2.3 for the position at step k, and x_I lies in [−0.1, 0.1]. The lower function is smallest at x_I = −0.1, giving 1.97. The upper function is largest at x_I = 0.1, giving 2.34. The box at step k is [1.97, 2.34]. Every real trajectory is inside it.

Two choices keep the boxes tight.

- **One shot, not one step.** The obvious method bounds step 1, draws a box, uses that box as the input set for step 2, and so on. Every new box throws away the shape of the set and forgets how its coordinates are correlated, so the error compounds. The classic picture (ours, not the paper's): rotate a square by 45° and draw an axis-aligned box around it. The box is √2 times wider, although nothing grew. Bounding the whole K-step graph at once keeps everything as a function of the original inputs and avoids this per-step loss. The paper uses the full K-step version, called one-shot reachability.
- **Partitioning.** X_I can be split into smaller boxes that are bounded separately. Smaller input ranges give tighter straight-line replacements. The experiments use 4 or 25 parts. Both tricks cost computation time.

**Why the controller must be small.** This is where the 100-neuron limit comes from, and the paper shows it with two baselines.

![Figure 3. Bigger controller, looser guarantee. Blue line (left axis): the imitation error of the baseline falls as the network grows from 8 to 512 neurons. Red dashed line (right axis, log scale): the volume of the computed RSOA rises by about three orders of magnitude over the same range. The two single dots at 16 neurons are SaGe-MP: low error and a small volume at the same time. (From the paper.)](fig7.jpg)

In Figure 3 the baseline's error falls from about 0.20 to about 0.08 as the network grows from 8 to 512 neurons, and the RSOA volume rises from below 10⁻⁶ to above 10⁻⁴ (both read off the plot). The true reachable set shrinks with a better controller, but the computed box grows, because every extra neuron adds slack. SaGe-MP's dots at 16 neurons sit at an error of roughly 0.02 and a volume of roughly 10⁻⁶ (read off the plot). The paper does not describe the baseline network in detail. Our reading is that it has to reproduce the expert trajectories by itself, while SaGe-MP's controller gets the plan from the GMP and only corrects errors, which is why 16 neurons are enough.

![Figure 4. What happens when a large network is put in the loop. The black curve is the reference from start (green dot) to end (red cross). The boxes are the RSOA: tight and red at the start, then exploding until they are larger than the plot. Inset: RSOA volume against time step on a log scale. (From the paper.)](fig8.jpg)

Figure 4 is the extreme case: a neural ODE planner with three hidden layers of width 256 in the loop. The real trajectories stay bounded, but the RSOA volume climbs from far below 10⁻⁵ to above 10⁶ within 80 steps (read off the inset). A box like that certifies nothing. (The caption says "756 neurons"; three layers of 256 would be 768.)

### Step 5: Check the boxes

The plan is certified if two set inclusions hold:

```
R̂_k ⊆ S      for every k = 1, …, K        (always safe)
R̂_K ⊆ X_G                                 (ends in the goal set)
```

S is the safe set (free space, plus any task constraint) and X_G the goal set. Both checks are box-against-geometry tests. If they pass, the statement proven is: for **every** start state in X_I and **every** disturbance sequence within the bound, the closed-loop robot avoids the obstacles and ends in the goal. The set of start states for which this holds is called the certified **region of attraction (ROA)**.

Feasibility comes for free. The boxes enclose rollouts of the real dynamics f under real controls, so what is certified is something the robot can do, even when the reference itself is jagged.

![Figure 2 (3D view only). A 12-state quadcopter tracks a diffusion plan over a red sphere of radius 1 m. The dashed purple line is the jagged reference, the black line the nominal closed-loop trajectory, and the wire boxes the RSOA at each step, from red at the start to dark blue at the end. No box touches the sphere. (From the paper.)](fig10.jpg)

Figure 2 shows the largest system in the paper. The diffusion reference zigzags, the tracked trajectory is smooth, and the certificate covers the smooth one.

### Step 6: Build a library offline

Tracking one certified reference is safe, but it collapses the GMP's variety into a single mode. So Algorithm 2 collects several:

```
library = empty
while the library has fewer than C entries:
    τ = sample from the GMP
    if τ itself leaves S or misses X_G:       skip
    compute the RSOA of tracking τ from X_I
    if the computation fails:                 skip
    if any box leaves S, or the last box is not in X_G:   skip
    add (τ, RSOA) to the library
```

There are three ways to be rejected: the reference collides, the bound computation fails, or the reference is fine but its boxes are not. The paper notes that this loop can be run in parallel on the GPU for several references.

![Figure 10. Planar quadcopter and a round obstacle. (A) and (C): orange lines are raw samples of a diffusion and a CFM planner, the box tube is one certified RSOA. (B): a library holding one reference above and one below the obstacle. (D): the imitation error falls sharply once the library holds two references. (From the paper.)](fig5.jpg)

In Figure 10(A) the diffusion planner's samples (orange) split into two families, above and below the obstacle. A library with one entry forces every run below. Panel (B) shows a library with one entry per family.

**How large must the library be?** Theorem 1 gives a bound. First two definitions.

- The **imitation error** compares two closed-loop trajectories from the same start: the one that tracks the chosen library reference τ_i*, and the one that would have tracked the fresh sample τ_samp: E = ‖Γ(x_I, τ_i*) − Γ(x_I, τ_samp)‖.
- p_samp is the probability that one draw from the GMP lands within a small ball (radius δ = ε / L) around τ_samp, where L is the Lipschitz constant of the T-NFL with respect to the reference. L says how much the closed-loop trajectory can move when the reference moves by one unit.

The theorem: after C independent draws,

```
Pr( E ≤ ε )  ≥  1 − exp(−p_samp · C)        so   C ≥ log(1/α) / p_samp   gives confidence 1 − α
```

In words: if the planner has a decent chance of producing a plan close to the one it wants now, a handful of draws is enough to have a close one in the library. With p_samp = 0.3 and α = 0.05 (our numbers), C ≥ log(20) / 0.3 ≈ 10. With p_samp = 0.03 it would be 100. A planner with two tight modes needs few entries, and a planner that spreads its samples widely needs many.

The assumptions matter. The dynamics are deterministic (no w), dynamics and controller are Lipschitz, draws are independent, and every reference in the ball around τ_samp can itself be certified. The theorem counts draws, and Algorithm 2 counts certified entries. Since the algorithm draws at least C times to collect C entries, the bound still applies (our reading).

**Large start regions.** Around a single reference, a large X_I makes the boxes blow up. So X_I is cut into a grid of small cells. Each cell gets its own GMP reference, sampled from the cell center, and its own RSOA. At run time the robot looks up the cell it is in and tracks that cell's reference.

![Figure 12. Certifying a large start region for the planar quadcopter. Each small square on the left is one cell of start positions with its own neural ODE reference. Green cells are certified, orange cells have an RSOA that hits the red obstacle, and the one magenta cell is where the bound computation failed. The tubes on the right are the certified RSOAs, passing above or below the obstacle into the purple goal box. (From the paper.)](fig9.jpg)

In Figure 12 the orange band sits level with the obstacle: from there the plan has to swerve hard, and the boxes do not clear the obstacle. The cells above and below it are certified.

### Step 7: Run

Online, the GMP is sampled as usual from the measured start state, giving τ_samp. Algorithm 3 picks the library entry closest to it:

```
i* = argmin over i of   Σ_k ‖τ_i[k] − τ_samp[k]‖²
```

This is the summed squared distance between the two references, point by point. A toy example: the library holds one reference above the obstacle and one below. The fresh sample passes above. Its summed squared distance to the "above" entry is 0.4 and to the "below" entry 85, so the robot tracks the "above" entry. The small controller then tracks τ_i*, and the robot stays inside that entry's boxes.

So the robot does what the GMP wanted whenever a certified plan is close to it. When none is close, it does something certified instead of something risky. The run-time cost is one nearest-neighbor search and one tiny MLP per control step. All the verification was done offline.

## Worked example

**Part 1. Why a collision-free plan can still be rejected.** Toy numbers for illustration, not from the paper. A car drives past a pillar. Localization is good to ±10 cm, so the start box is ±10 cm wide. The GMP proposes two paths.

| | Plan A | Plan B |
|---|---|---|
| Closest distance from the reference to the pillar | 60 cm | 20 cm |
| Does the reference itself collide? | No | No |
| Half-width of the RSOA box at that point | 25 cm | 25 cm |
| Margin left: distance − half-width | 35 cm | −5 cm |
| Result | Certified, added to the library | Discarded: the RSOA collides |

Plan B does not collide in any nominal simulation. It is rejected because some start state in the ±10 cm box, combined with some disturbance, might reach the pillar, and the box says so. It may also be rejected only because the box is loose. The method cannot tell these two cases apart, and that is the price of a hard guarantee.

**Part 2. The VLM experiment in the paper.** Unicycle dynamics, three round obstacles, and Gemini 2.5 Pro as the planner. The workspace is normalized to x from −1 to 1 and y from −1 to 0. The start box is ±0.05 in both position coordinates, and the disturbance bound is ±0.01 on the two positions and ±0.05 on the heading, per step (appendix Table I).

![Figure 11. (A) Building the library. Thin red lines: VLM references that collide. Purple: references whose RSOA collides. Green: certified references, drawn with their box tubes from the start set (left) to the goal set (right). (B) Rollouts of VLM plans that are tracked without certification, starting from the green set X_I. (From the paper.)](fig3.jpg)

| Step | What happens |
|---|---|
| 1 | The VLM gets an image of the scene with the start as a green dot, the goal as a red dot and the obstacles as blue circles. The prompt asks for a JSON list of [x, y] waypoints that avoid the blue circles. |
| 2 | The waypoints are linearly interpolated into a reference τ. A polyline has corners, so it is not something a unicycle can follow exactly. |
| 3 | τ is checked for collision. Colliding references are dropped (thin red lines in Figure 11A). The prompt forbids them, and the VLM produces them anyway. |
| 4 | The T-NFL is unrolled with τ, and auto_LiRPA computes the RSOA from the start box X_I. |
| 5 | If any box touches an obstacle, τ is dropped (purple). Otherwise (τ, RSOA) joins the library (green). Figure 11(A) shows three certified references, taking different gaps between the obstacles. |
| 6 | At run time a new VLM plan is sampled, the nearest library reference is chosen, and the small controller tracks it. |

Tracking VLM plans directly, without the library, stayed safe in only 16% of 50 trials (Figure 11B, where most of the red rollouts cut through the large obstacle). With the library, every start state in X_I is covered by a certificate.

## Results

The simulation experiments use K = 100 steps and run on a desktop with an Intel i9-14900K and an RTX 4090. Training data for the learned planners comes from trajectory optimization. The VLM is used as it is.

**Setups** (appendix Tables I and II; the paper does not state units for these numbers)

| System | Start box X_I (half-width) | Disturbance bound per step |
|---|---|---|
| Unicycle, analytical or learned dynamics | 1.5 in both positions | 0.05 on both positions, 0.025 on the last state |
| Unicycle with VLM | 0.05 in both positions | 0.01 on both positions, 0.05 on the third state (heading) |
| Planar quadcopter, analytical | 0.15 in both positions | 0.25 on three states. Only five values are printed for six states; by analogy with the learned case these are probably the three velocities (our reading) |
| Planar quadcopter, learned | 0.05 in both positions | 0.01 on the three velocity states |
| 3D quadcopter | 0.1 in all three positions | 0.1 on the last six states |

In every case the start box is uncertain in position only. The other states (heading, velocities) start exactly known.

**Why these design choices** (three baseline comparisons)

| Question | Baseline | What happened |
|---|---|---|
| Why a small controller? | Larger networks in the loop | Tracking error falls, but the computed RSOA volume grows (Figure 3). For a neural ODE with three hidden layers of width 256, the RSOA grows without bound although the real trajectories stay bounded (Figure 4). |
| Why not just simulate? | 10⁶ random rollouts, planar quadcopter | Only 7 collisions found. One RSOA intersects the obstacle and flags the risk at once. |
| Why not a learned safety filter? | Neural CBF, unicycle | 46.4% of 1,000 rollouts stay safe. SaGe-MP certifies the whole start set. |

![Figure 5. A planar quadcopter tracks the dashed reference past the red obstacle. Of 10⁶ simulated rollouts (green band), only seven touch the obstacle (red lines in the zoomed inset). The RSOA boxes overlap the obstacle, so the method reports a possible collision without any sampling. (From the paper.)](fig4.jpg)

Figure 5 is the argument against "we simulated it a lot". Seven failures in a million is a rate you would probably never see in testing, and it is still a failure.

**Systems and verification time** (one reference)

| System (time step) | Planner, dynamics, controller | RSOA time |
|---|---|---|
| Unicycle (0.1 s) | Neural ODE, analytical, 2 × 8 | 100.78 s |
| Unicycle (0.1 s) | Neural ODE, learned MLP dynamics (3 layers, 64 neurons), 2 × 8 | 51.95 s |
| Planar quadcopter, 6D (0.05 s) | Diffusion, CFM, neural ODE; analytical, 2 × 8; 4 partitions | 123.21 s on average |
| Planar quadcopter, 6D (0.05 s) | Neural ODE, learned dynamics (3 × 64), 2 × 16; 25 partitions | 59.85 s |
| 3D quadcopter, 12D (0.05 s) | Diffusion, analytical, 2 × 8; 4 partitions | 2153.45 s |

![Figure 9. Certified RSOAs for the planar quadcopter: colored boxes around the nominal closed-loop trajectory (solid), with the GMP reference dashed. (A) diffusion, (B) CFM, (C) neural ODE with learned dynamics, (D) neural ODE with analytical dynamics. No box touches the red obstacle. The dashed references in (A) and (B) are visibly jagged, and the tracked trajectory is smooth. (From the paper.)](fig2.jpg)

**Safety rate from a fixed start set**

| Planner | GMP plan as it is | Tracked by π_θ, no certificate | SaGe-MP |
|---|---|---|---|
| Diffusion, planar quadcopter (126 samples) | 78.5% | 94.4% | Whole X_I certified |
| CFM, planar quadcopter (108 samples) | 68.5% | 81.5% | Whole X_I certified |
| VLM, unicycle (50 trials) | not reported | 16% | Whole X_I certified |

How to read these numbers:

- **"100%" is a certificate, not a success count.** The authors call the comparison a surrogate. The baseline percentages are counted over samples. The SaGe-MP entry means the chosen X_I lies inside the certified region.
- **The controller alone already helps.** Tracking raises diffusion from 78.5% to 94.4%, because the controller smooths the jagged references into trajectories the dynamics can follow.
- **Verification takes minutes.** About 1–2 minutes for the unicycle and the planar quadcopter, and about 36 minutes for one reference of the 12D quadcopter. The learned-dynamics cases are faster than the analytical ones. The paper does not say why, and the start boxes and partition counts differ, so the times are not directly comparable.
- **A small library is enough in the test shown.** With a diffusion planner that passes above or below the obstacle, five references were certified. The imitation error in Figure 10(D) drops by more than a factor of ten from one to two references (read from the plot), and then flattens.
- **One controller, many planners.** The unicycle controller was trained only on neural ODE references. It also tracks VLM references, in simulation and on a real differential-drive robot, which stayed inside the computed RSOA.
- **Reuse after the scene changes.** The boxes depend on the reference, the start set and the disturbance bound, not on the obstacles. With RSOAs precomputed on a grid of start cells (Figure 12), checking which cells are still safe for a new obstacle layout takes 0.122 ± 0.003 s.

![Figure 8. The real differential-drive robot. A VLM produced the reference (dashed) from an image and a prompt: (A) reach the goal without collision, (B) reach it while driving over one food item and avoiding the others. The executed path stays inside the colored RSOA tube. (From the paper.)](fig6.jpg)

In the hardware test of Figure 8 the obstacles are food and drink items on the floor. Prompt (B) adds one sentence: every item is an obstacle except the burger, and the path must go over the burger. The safe set changes with the sentence, and the same controller and the same verification handle both.

## Limitations

- **Offline only.** Minutes per reference, 36 minutes in 12D. The authors name faster reachability as future work, needed before the method can handle environments that change.
- **Conservatism.** The paper itself shows how fast the boxes loosen with network size. A safe plan can be rejected only because its box is loose, and nothing reports how often that happens. Tighter relaxations (branch-and-bound) are named as future work.
- **The guarantee is only as good as the model.** It holds for the given f and the given disturbance bound. With learned dynamics it certifies the learned model, not the robot, unless the model error is put into the disturbance set. The appendix lists the start boxes and disturbance bounds, but not how they were chosen.
- **Start uncertainty in position only.** Every experiment starts with exactly known heading and velocity. A real state estimate is uncertain in all of them.
- **Simple scenes.** One to three round obstacles, static and known. No moving agents.
- **Start sets are small boxes.** Larger regions need a grid, and the authors note that gridding works best in low dimensions.
- **p_samp in the theorem is not known in practice.** The bound explains why libraries work, but it does not tell you C for your planner. It also assumes no disturbance.
- **No statistics on the library.** We are not told how many samples were thrown away to collect the certified ones, or how long building a library takes.
- **Small evaluation and small paper slips.** 126, 108 and 50 samples for the safety rates, and two hardware runs. The lookahead N and the loss weights are not given. The text points to "Fig. 10c" for the diffusion planner's two modes, while the caption says panel (A) is diffusion and (C) is CFM.

## Questions you might have

**Q. The diffusion model is never verified. So what exactly is guaranteed?**
Nothing about the planner, and that is the point. The guarantee is about one fixed reference: if the robot starts anywhere in X_I, the disturbance stays within its bound and the dynamics model is right, then tracking this reference with this controller never leaves the safe set and ends in the goal set. A bad plan from the GMP is simply never executed, because only library references are tracked.

**Q. Why does a bigger controller give worse boxes when it tracks better?**
The true reachable set does shrink with a better controller. But the verifier replaces every nonlinear unit by enclosing lines, and each replacement adds slack. In the unrolled graph the controller appears K = 100 times, so the slack of every neuron is paid 100 times and feeds into the next step. Figure 3 shows the two curves crossing: error down, computed volume up.

**Q. Why a neural tracking controller and not LQR or pure pursuit?**
The paper does not compare against a classical tracker. Our reading: the method only needs a controller that can be written into the computational graph and trained through the dynamics, so a classical law would fit the same framework. The learned MLP has one practical advantage shown in the paper, which is that the same recipe worked for a unicycle, a 6D and a 12D quadcopter, and for learned dynamics where no model-based design is at hand.

**Q. How is this different from a CBF safety filter?**
A CBF filter watches the commands at run time and overrides the ones that would violate a barrier condition. It needs a valid barrier function, which is hard to find for nonlinear dynamics; learned ones are only checked at sampled states (46.4% of rollouts safe in the paper's test). SaGe-MP does no run-time filtering. It proves the whole trajectory tube in advance and then only executes plans that already have a proof.

**Q. What happens if the robot starts outside X_I, or the disturbance is larger than assumed?**
Then no certificate applies and the paper offers no fallback. X_I and w̄ are inputs you must choose honestly. Larger values make the claim stronger and the boxes bigger, so fewer plans pass. The paper says the bounds can be estimated from data but does not do it in the experiments.

**Q. Does the certificate survive a change of scene?**
The boxes do, the verdict does not. An RSOA depends on the reference, the start set and the disturbance bound. Obstacles only enter in the final check. So after the obstacles move, the stored boxes can be re-checked against the new layout in about 0.12 s, and entries that now collide are disabled. If too few entries survive, new references must be sampled and verified, which takes minutes each.

**Q. What would I need to run this myself?**
A differentiable dynamics model f (analytical or a small MLP), state and control limits, a disturbance bound, a start box, and the safe and goal sets as geometry. Then train the small MLP by rolling out through f, write the K-step rollout as one PyTorch module, and hand it to auto_LiRPA. The paper used an RTX 4090 and needed one to two minutes per reference for low-dimensional systems. No code is linked.

## Practical lens

**Where it fits a parking stack.** This is the missing piece if a generative model is ever allowed to propose parking trajectories. Sampling-based parking planners (for example TargetTree-RRT\*, T-ASE 2022, or a narrow-space planner) are trusted because every edge is checked for collision and curvature. A diffusion planner has no such story. SaGe-MP keeps the generator and executes only references whose closed-loop tracking is certified. For a car that means a kinematic bicycle model as f, a small tracking controller, a start box sized by the localization error, and a disturbance bound for slip and actuator delay. The idea is planner-agnostic, and the paper says so ("both learned and traditional planners"), so the references could just as well come from such a target-tree planner.

**What would break on a real car.**

- **Gear changes.** A parking path with a cusp switches from forward to reverse. A small error-tracking MLP may handle that poorly, and the paper has no such case.
- **Tight clearances.** Axis-aligned boxes in (x, y, heading) inflate quickly with heading uncertainty, and the paper never starts with an uncertain heading. A 30 cm margin to a pillar may be impossible to certify even when it is perfectly drivable.
- **Changing scenes.** Verification is offline. A garage is mostly static, so a library per lot or per slot is conceivable, and the 0.12 s re-check against a new obstacle layout helps when a parked car appears. A walking pedestrian is not covered.
- **Model truth.** A real car is not exactly a kinematic bicycle. The disturbance bound has to absorb that, and a bound large enough to be honest may make the boxes useless.

**What you could try in a week.** Take a kinematic bicycle model, train a two-layer, 8-neuron tracking MLP on target-tree planner paths, and compute RSOAs with auto_LiRPA for one forward-only parking segment from a start box of ±10 cm and ±2°. The result to look for is one number: how wide the box is at the slot entrance. That tells you whether certified tracking is realistic for car-like dynamics in tight spaces before investing more.

**Paper opportunity.** Let X_I come from SLAM. Size the start box from the localization covariance (for example from an AVM + weighted GICP SLAM) and certify only plans whose RSOA stays clear under that uncertainty. "Certified parking under localization uncertainty" joins planning and robust SLAM. The library also fits a learned sampler such as a learned committed trajectory distribution planner (IROS 2023): it proposes the candidates, and the certificate filters them.

## Key terms

- **Generative motion planner (GMP)**: a network (diffusion, flow matching, neural ODE, VLM) that outputs reference trajectories from a start, a goal and context.
- **Neural network verification (NNV)**: tools that compute guaranteed output bounds of a network for a whole box of inputs.
- **Reachable set over-approximation (RSOA)**: a set, here one box per time step, guaranteed to contain every state the closed-loop system can reach.
- **T-NFL (Tracking Neural Feedback Loop)**: the K-step rollout of dynamics plus tracking controller, written as one computational graph.
- **One-shot reachability**: bounding the whole K-step graph at once instead of step by step, which gives tighter sets.
- **Certified region of attraction (ROA)**: the set of start states for which every RSOA box is safe and the last one lies in the goal set.
- **Imitation error**: the distance between the closed-loop trajectory that tracks the chosen library reference and the one that would have tracked the fresh GMP sample.
- **Softplus**: log(1 + e^z), a smooth stand-in for max(0, z), used here to penalize leaving state and control limits.
