> **TL;DR** Diffusion Planner generates the next 8 seconds of trajectories for the ego car and its 10 nearest neighbors together, with a small diffusion transformer. Differentiable costs (collision, staying on the road, comfort, target speed) steer the generation at run time with no retraining. With no rule-based post-processing it scores 89.87 on nuPlan Val14 (closed loop, non-reactive), against 84.27 for PlanTF, and plans in about 0.05 s.

> **Why it is a classic:** It showed that a diffusion model with the right architecture can drive closed-loop on nuPlan without hand-written refinement rules, and that guidance is a practical way to add safety and preferences after training. It is the reference design for "diffusion model learns the behavior, cost functions steer it".

| At a glance | |
|---|---|
| **Task** | Closed-loop motion planning for urban driving |
| **Input → output** | Vectorized scene within 100 m (neighbors' last 2 s, lanes, static objects, route) → 8 s trajectories at 10 Hz for the ego car and its 10 nearest neighbors |
| **Core idea** | One diffusion transformer generates everyone's future jointly; differentiable energy functions steer the sampling at run time without retraining |
| **Tested on** | nuPlan closed-loop simulation (Val14, Test14, Test14-hard) and a new 200-hour delivery-vehicle dataset |
| **Headline result** | Val14 non-reactive 89.87 with no rules (PlanTF 84.27); 94.26 with a borrowed refinement module; about 20 Hz on one A6000 |
| **Code** | Project page: zhengyinan-air.github.io/Diffusion-Planner. The paper says the delivery-vehicle dataset will be open-sourced. |

## Why this paper

Diffusion Policy showed that generating a chunk of future actions works for robot arms. This paper carries the idea to car motion planning and tests it in **closed loop**: the planner really drives in simulation, and its own mistakes change what it sees next.

For a planning lab the best part is guidance. It is the place where classical planning knowledge, written as cost functions, enters a learned planner. Signed distance to obstacles, distance outside the drivable area, jerk limits: all of these are things a classical planner already computes.

It is also a compact lesson in the continuous-time view of diffusion (a score, an ODE, a fast solver), which is the form most driving and robotics papers now use, and a good bridge to flow matching.

## Before you read

- **nuPlan and its closed-loop score.** nuPlan is a planning benchmark built from real driving logs. In closed-loop simulation the planner controls the ego car for a whole scenario and gets a score from 0 to 100 that combines collisions, staying in the drivable area, progress, comfort and similar terms. In **non-reactive** (NR) mode the other vehicles replay their logs. In **reactive** (R) mode they respond to the ego car.
- **Rule-based, learned and hybrid planners.** A rule-based planner (IDM, PDM-Closed) follows the lane centerline with hand-written rules. A learned planner imitates human logs. A hybrid planner lets a network propose trajectories and then refines or selects them with rules ("refinement").
- **Diffusion in continuous time.** Earlier papers count noise levels 1, 2, …, N. This one uses a continuous "diffusion time" t from 0 (clean data) to 1 (pure noise). Noising is a fixed formula. Generation runs the other way, from t = 1 to t = 0, and can be written as an ordinary differential equation (ODE): at every t, a rule says in which direction the sample should move next.
- **Score.** The one unknown in that rule is the **score**: the direction in which a noisy sample should move to become more likely under the data. The network supplies it. Knowing the score at every noise level is enough to turn noise into data.
- **Classifier guidance.** At each denoising step, subtract the gradient of a cost (here called an **energy**) from the score. The sample drifts toward low cost while it stays close to the data. The classic version needs an extra network trained on noisy samples.
- **Vectorized scene.** The input is not an image. Each lane is a polyline of points, and each vehicle is a short sequence of past states. This comes from an HD map and a perception stack.
- **LQR tracker.** nuPlan does not execute a trajectory directly. A linear-quadratic regulator turns the planned poses into steering and acceleration for the simulated car, so the car may not follow the plan exactly.

## The problem

The paper names three recurring weaknesses of learned planners.

- **Multimodal behavior.** At an intersection a human may turn left, go straight or turn right. Behavior cloning with a regression loss has no guarantee of fitting such data, even with a large transformer or several output candidates.
- **Dependence on rules.** Out of distribution, the raw network output is often poor. Strong methods therefore refine or filter trajectories with rules, and inherit the limits of rules. The paper remarks that this "has failed their initial purpose of using learning to replace pre-defined rules".
- **Rigid objectives.** Adding safety as an extra training loss conflicts with the imitation loss, and a trained model cannot easily change style afterwards (slower, smoother).

| Approach | How it works | Where it fails |
|---|---|---|
| Rule-based (IDM, PDM-Closed) | Follow the centerline, apply hand-written rules | Hard to adapt to new situations. Every change is engineering work. |
| Learned (PlanTF, PLUTO without refinement) | Transformer imitates human trajectories, sometimes with several candidates | Many candidates are of low quality, and errors accumulate in closed loop. |
| Hybrid (PDM-Hybrid, GameFormer, PLUTO) | Network proposes, rules refine or select | The rules do much of the driving. GameFormer drops from 79.94 to 13.32 on Val14 without its refinement. |
| Earlier diffusion planners (Diffusion-ES, STR) | A diffusion loss on an existing framework or a very large model | They rely on an LLM or on refinement, and are slow (0.5 s to over 11 s per plan). |

Figure 3 shows what "low quality" means in practice.

![Figure 3. One frame of a narrow-road turn in closed loop, for four learned planners without refinement. Blue is the ego plan, green the predicted neighbor trajectories. Diffusion Planner gives one smooth plan. GameFormer's is less smooth. PlanTF and PLUTO draw several candidates (grey), most of them poor. (From the paper.)](fig4.jpg)

## Key idea

Two ideas carry the paper.

1. **Generate everyone's future together.** Stack the future trajectories of the ego car and its M nearest neighbors into one array and generate it with one diffusion model. Prediction and planning become a single task, so the ego plan is consistent with what the model expects the others to do. No extra prediction loss is needed.
2. **Steer with gradients at inference.** Write what you want as a differentiable energy on the trajectory (no collision, stay in the drivable area, limited jerk, a target speed range). During denoising, push the sample down the energy gradient. No retraining, and energies can be added together.

**An analogy.** The diffusion model is a driver who has watched a great many hours of human driving and can sketch a natural trajectory for the whole scene. Guidance is a driving instructor in the passenger seat. While the sketch is still rough, the instructor says "a bit more to the left" or "slower", and the driver adjusts within what still feels like normal driving. The instructor can be replaced without retraining the driver.

| | Typical learned planner | Diffusion Planner |
|---|---|---|
| Output | Ego trajectory, sometimes several candidates | Ego plus M = 10 neighbor trajectories, generated jointly |
| Neighbor prediction | A separate module or an extra loss | The same diffusion loss |
| Safety | Extra training loss or rule-based refinement | Energy guidance at inference (optional) |
| Changing style after training | Retrain | Change the energy |

## How it works

```flow
1. Build the scene tokens | Neighbors, lanes and static objects within 100 m are encoded by MLP-Mixers and fused by a small transformer.
2. Stack everyone's future | The target is one array: the ego car and its 10 nearest neighbors, 8 s at 10 Hz, each state (x, y, cos θ, sin θ).
3. Train to denoise | Add noise to the true futures; a diffusion transformer learns to output the clean futures, given the scene and the route.
4. Sample in 10 steps | Start from noise and follow the diffusion ODE with DPM-Solver++, using low-temperature sampling.
5. Guide with energies (optional) | Evaluate costs on the model's clean-trajectory estimate and subtract their gradients from the score.
6. Track and replan | An LQR controller follows the ego trajectory. Plan again at the next cycle.
```

![Figure 1. The whole model. Top: neighbors, lanes and static objects are encoded and fused by self-attention. Bottom: one decoder block. Right: the trajectories at four denoising steps, from scattered points (top) to clean lines (bottom); the yellow box is the ego car. (From the paper.)](fig1.jpg)

### Step 1: Build the scene tokens

**Input:** everything within 100 m of the ego car, in the vectorized form nuPlan provides. **Output:** a set of scene tokens Q_f that the decoder will read.

| Input | Size | Content |
|---|---|---|
| Neighbors | Up to 32, with 21 past timestamps (2 s), 11 numbers each | Position, heading, velocity, size, category |
| Lanes | 70 polylines of 20 points, 12 numbers each | Coordinates, traffic light state, speed limit |
| Static objects | – | Position, heading, size, category |
| Route (navigation) | 25 route lanes | Coordinates only |

Each type is padded to a fixed size, and attention masks hide the padding.

Lanes and neighbors each go through their own **MLP-Mixer**. One mixing layer is

```
S = S + MLP(Sᵀ)ᵀ          mix along the points (or timestamps)
S = S + MLP(S)            mix along the features
```

S is the table for one lane (20 points × 12 features) or one neighbor (21 timestamps × 11 features). In words: first let the points of a polyline exchange information, then let the features of each point exchange information, and repeat. After a few layers the table is pooled into one token per lane or per vehicle.

Why this step? The paper's reason: raw vectors are "information-sparse" (one lane point says very little), and fusing them directly made training hard. The mixer compresses each polyline into one dense token first. Static objects go through a plain MLP. A vanilla transformer encoder then lets all tokens attend to each other and produces Q_f.

### Step 2: Stack everyone's future

**Input:** the logged futures of all vehicles. **Output:** the array x(0) that the diffusion model learns to generate.

```
x(0) = [ ego:        x¹  x²  …  x^τ ]
       [ neighbor 1: x¹  x²  …  x^τ ]
       [ …                           ]
       [ neighbor M: x¹  x²  …  x^τ ]
```

- One row per vehicle: the ego car and the M = 10 nearest neighbors.
- One column per future timestep: τ = 80 (8 s at 10 Hz).
- Each entry is (x, y, cos θ, sin θ). The paper keeps only what "the downstream LQR controller" needs.
- The number in parentheses, as in x(0) or x(t), is the diffusion time. The plain superscript is time along the trajectory.

Why predict the neighbors at all, if only the ego trajectory is executed? Because a good ego plan depends on what the others will do, and earlier work found that supervising the neighbors' futures helps closed-loop planning. Usual designs add a separate prediction module or an extra loss. Here the neighbors are simply more rows of the same sample, trained by the same loss. Their predictions are also what the collision energy in Step 5 uses.

Two details of how the array enters the network matter a lot (the ablations in Results quantify them).

- **The current state is attached.** Each row is concatenated with that vehicle's current state, "providing a clear starting point". The model does not have to guess where each trajectory begins.
- **Ego velocity and acceleration are left out.** With them, the model learns a shortcut: it extrapolates its current motion and stops looking at the scene.

### Step 3: Train to denoise

**Forward noising.** For a diffusion time t between 0 and 1:

```
x(t) = α_t · x(0) + σ_t · ε,      ε ~ N(0, I),      α_t = √(1 − σ_t²)
```

- σ_t is the noise level; it grows from about 0 at t = 0 to about 1 at t = 1.
- α_t is how much of the data survives. With this choice x(t) becomes pure standard Gaussian noise as t → 1.

In words: shrink the true futures and add Gaussian noise. A numeric example for one normalized coordinate with true value 1.0, at a time where σ_t = 0.6 (so α_t = 0.8), with ε = −0.5: x(t) = 0.8 × 1.0 + 0.6 × (−0.5) = 0.5.

**The loss.** The network μ_θ is asked for the clean array directly:

```
L = E over x(0), t ~ U(0, 1), noise  of  ‖ μ_θ(x(t), t, C) − x(0) ‖²
```

In words: "given noisy futures for all vehicles, the noise level and the scene C, output the true futures". C holds the current states, the scene tokens and the route. (Diffuser and Diffusion Policy predict the noise instead; the two are interchangeable, as the next formula shows.)

**From the prediction to the score.** Sampling needs the score, and it follows from the prediction in one line:

```
s_θ = ( α_t · μ_θ − x(t) ) / σ_t²
```

In words: the score points from the current noisy sample toward the (shrunk) clean estimate, and is larger when the noise level is small. Continuing the example: the network sees 0.5 and predicts 1.0, so s = (0.8 × 1.0 − 0.5) / 0.36 = +0.83, "move up".

**The decoder (a diffusion transformer, DiT).**

![Figure 1, decoder block (enlarged). The noisy array x(t) enters on the left (blue: ego, green: neighbors, with the "current state" strip in front). First pink block: multi-head self-attention between vehicles. Second pink block: cross-attention, with the scene tokens ("Scenario Condition") as keys and values. The route ("Navigation Condition") is added to the diffusion-time embedding t at the top and sets the scale and shift of every layer norm (LN). The block is repeated N times, and a final layer outputs the denoised array. (From the paper.)](fig6.jpg)

Read Figure 1's decoder from left to right.

- **Self-attention** mixes information between the 11 vehicles, which is how the ego row and a neighbor row agree on who goes first.
- **Cross-attention** reads the scene: x = x + MHCA(x, Q_f), then x = x + FFN(x). MHCA is multi-head cross-attention and FFN a feed-forward layer.
- **Route and diffusion time** enter differently. The route embedding (from its own MLP-Mixer) is added to the time embedding, and the sum sets the scale and shift of the layer norms ("adaptive layer norm"). That way the route influences every token in every block, not only the tokens that happen to attend to it.

The network is small: 3 encoder and 3 decoder blocks, hidden size 192, 6 attention heads.

**Data handling.** The paper lists three steps and the ablations show they matter as much as the architecture.

- **Augmentation.** Perturb the ego's current state (x, y, heading, speed, acceleration) by a small uniform random amount, keeping the speed positive. Then replace the start of the logged future by a quintic polynomial that leads from the perturbed state back to the logged trajectory (rejoining it at the 2 s point, by our reading of the notation). The model learns to recover from drift, which is what closed-loop driving demands. The perturbation sizes are not given.
- **Ego-centric coordinates.** Everything is expressed in the ego car's frame.
- **Z-score normalization.** Cars travel much further forward than sideways, so x is normalized as (x − 10) / 20 and y as y / 20. A point 50 m ahead and 2 m to the left becomes (2.0, 0.1).

| Training setting | Value |
|---|---|
| Data | 1 million scenarios sampled from nuPlan |
| Hardware | 8 NVIDIA A100 80 GB GPUs |
| Batch size / epochs | 2048 / 500, with a 5-epoch warm-up |
| Optimizer | AdamW, learning rate 5e-4 |
| Noise schedule | Variance-preserving, linear, β from 0.1 to 20 |

### Step 4: Sample in 10 steps

**Input:** the scene and a noise array. **Output:** x(0), clean trajectories for 11 vehicles.

Generation follows the **diffusion ODE**:

```
dx(t) = [ f(t) · x(t)  −  ½ · g(t)² · ∇ log q_t(x(t)) ] dt
```

- f(t) and g(t) are fixed functions computed from the noise schedule.
- ∇ log q_t(x(t)) is the score, supplied by the network through the formula in Step 3.

In words: at every diffusion time the sample has a velocity; integrating that velocity from t = 1 back to t = 0 carries noise to data along a smooth, deterministic path. All randomness is in the starting noise.

Because it is an ODE, a numerical solver can take large steps. The paper uses **DPM-Solver++**, a high-order solver, with 10 steps. Diffuser and Diffusion Policy needed 20 to 100 steps with the basic sampler.

**Low-temperature sampling.** The sampling noise is scaled down by a "temperature" (0.5 here; 0.1 when a refinement module follows). Smaller noise means samples closer to the center of the distribution, so repeated plans from the same scene are nearly identical. A planner that jumps between modes from one cycle to the next would swerve. The paper gives the values and not the formula.

![Figure 7. Val14 score for each combination of denoising steps (rows, 5 to 25) and temperature (columns, 0.1 to 1.0). Darker is better. All 25 cells lie between 89.29 and 89.87, and the best cell is 10 steps at temperature 0.5. (From the paper.)](fig8.jpg)

Figure 7 shows how insensitive the result is: the whole grid spans 0.6 points. Five steps already give 89.5 to 89.8. The right-hand columns (temperature 0.8 and 1.0) are slightly lighter, so full-temperature sampling costs a little.

**Speed.** The paper reports about 20 Hz on one A6000 GPU, that is, 0.05 s for all 11 trajectories.

### Step 5: Guide with energies (optional)

**Input:** a trained model and one or more differentiable cost functions. **Output:** samples biased toward low cost. Nothing is retrained.

The goal is to sample from a tilted distribution:

```
p₀(x(0)) ∝ q₀(x(0)) · exp( −E(x(0)) )
```

q₀ is what the model learned (human-like driving) and E is the energy, low for what we want. In words: trajectories that are both human-like and low-cost. This is the same product form as in Diffuser.

Classifier guidance modifies the score:

```
s̃ = s_θ − ∇E
```

The difficulty: E is defined on clean trajectories, but during sampling we only have a noisy x(t). The classic fix is to train a second network on noisy data. This paper uses **diffusion posterior sampling** instead:

```
∇ log p_t(x(t)) ≈ ∇ log q_t(x(t)) − ∇_x(t) E( μ_θ(x(t), t, C) )
```

In words: ask the model for its current best guess of the clean trajectories, μ_θ, evaluate the cost on that guess, and differentiate through the network back to the noisy sample. Any differentiable cost can be plugged in as it is, and several costs are simply added.

The four energies of the paper:

| Energy | What is computed | Shape |
|---|---|---|
| Collision avoidance | Signed distance D between the ego box and each predicted neighbor box, at every timestep | Penalty Ψ(ω · max(1 − D / r, 0)), averaged over the pairs that contribute |
| Drivable area | How far the ego is outside the lane, from a signed distance field M of the map | Penalty Ψ(ω · M), averaged over the points outside |
| Comfort | Longitudinal jerk (third derivative of position) | Squared excess over a limit j_max |
| Target speed | Average planned speed | Squared distance outside the range [v_low, v_high] |

Ψ(x) = eˣ − x is the penalty shape, and r is the "collision-sensitive distance". A worked example for the collision term with toy values r = 2 m and ω = 1 (the paper does not give its values):

- Gap D = 3 m: max(1 − 1.5, 0) = 0, so Ψ = 1 and its slope eˣ − 1 is 0. No push.
- Gap D = 1 m: the argument is 0.5, Ψ = 1.15, slope 0.65. A gentle push apart.
- Overlap D = −0.5 m: the argument is 1.25, Ψ = 2.24, slope 2.49. A strong push.

So the gradient is exactly zero beyond r, starts smoothly and grows fast as the boxes approach. This follows the paper's own advice on designing energies, which is worth copying:

- **Smooth, continuous gradients** give stable trajectories.
- **Sparse gradients**: the energy should produce a gradient only when something is wrong (a collision is near).
- **Guide derivatives indirectly**: to control speed, guide the trajectory length (positions), not the velocity.
- **Consistent magnitude**: average the cost over the number of points that contribute, so that one near-miss and ten near-misses give gradients of similar size.

For target speed, with the range 10 to 14 m/s: an average planned speed of 7 m/s gives E = (10 − 7)² = 9, and 12 m/s gives 0. (As printed, the paper's equations for the speed and comfort energies have the two terms of each difference in the opposite order, which would penalize being inside the limits. We give the form that matches the paper's text and Figure 4.)

### Step 6: Track and replan

The ego row of x(0) is handed to nuPlan's LQR controller, which produces the actual steering and acceleration. The neighbors' rows are predictions only. At the next planning cycle everything is recomputed from the new scene.

## Worked example

**Part 1. One waypoint under guidance.** Toy numbers for illustration, not from the paper. Look at a single ego waypoint 3 s ahead and only at its lateral position y (positive is left). The lane edge is at y = +1.5 m. A faster car approaches from behind in the same lane.

| Setting | y at 3 s | Gap to the other car | Inside the lane? |
|---|---|---|---|
| No guidance | 0.0 m | 0.4 m | Yes |
| Collision energy only | +2.3 m | 2.7 m | No, 0.8 m outside |
| Collision + drivable-area energy | +1.2 m | 1.6 m | Yes |

The collision energy only knows "move away from the other box", so it pushes the waypoint sideways until its gradient vanishes, wherever that is. Adding the drivable-area energy creates a second gradient that grows as the waypoint leaves the lane. The sample settles where the two balance and where the diffusion model still finds the trajectory plausible.

**Part 2. The same thing in the paper.**

![Figure 2. Closed-loop runs from the same start. The yellow box is the ego car, dark boxes are other vehicles, green is the drivable area. Dash-dotted red: with collision guidance only, the ego leaves the road to escape a car approaching from behind. Solid red: with drivable-area guidance added, it stays on the road and is still safe. (From the paper.)](fig2.jpg)

Figure 2 is this situation in nuPlan. With collision guidance alone the ego veers off the road to avoid a vehicle approaching from the rear. With both energies it stays on the road and remains safe.

The appendix shows twelve more cases, one energy at a time.

![Figure 9. Twelve closed-loop cases. Top two rows: collision guidance. Bottom row: drivable-area guidance. In each panel the dashed line is the run without guidance and a hollow yellow box marks where a safety incident occurred; the solid line is the run with guidance and the solid yellow box is where the ego ended. (From the paper.)](fig10.jpg)

In each panel of Figure 9, find the hollow box first: that is where the unguided run collided or left the road. Then follow the solid line: the guided run passes the same spot with a small lateral shift or a different speed and continues. The corrections are small, which is the point. Guidance bends a plan the model already finds plausible.

**Part 3. Changing speed and comfort at run time.**

![Figure 4 (right-hand plots). Top: ego speed over 15 s. The red dashed lines are the target range of 10 to 14 m/s. Dark blue (speed guidance on) stays inside it. Light blue (off) falls to roughly 6 to 8 m/s. Bottom: longitudinal jerk. The dashed curve (no guidance) starts below the red limit line. With collision plus comfort guidance (dark) it stays above it. (From the paper; values are read off the plot.)](fig5.jpg)

| Step | What the authors did | What happened |
|---|---|---|
| 1 | Masked all lane speed-limit inputs, so the model has no speed hint | Without guidance the car slows down |
| 2 | Turned on the target-speed energy with a range of 10 to 14 m/s | The speed stays inside the range, with smooth transitions |
| 3 | In another scene, turned on collision guidance, then added comfort guidance | The jerk stays within the limit, and the two energies work at the same time |

**Part 4. Several futures from one scene.**

![Figure 5. An intersection. Light blue: repeated sampling without the navigation input gives three clearly separated groups, a left turn, straight ahead and a right turn. Dark blue: with the route given, the plan follows it. (From the paper.)](fig3.jpg)

Sampling many times from the same start, without low-temperature sampling and without the route, gives three distinct behaviors. With the route, the model follows it. The model has learned the whole distribution, and the condition selects the mode.

## Results

**Setup.** nuPlan closed-loop simulation on three scenario sets: Val14, Test14 and Test14-hard. The score is the average over scenarios, 0 to 100. Each cell below is non-reactive / reactive. Most baselines are checkpoints from the official codebases; GameFormer was retrained. "Diffusion Planner + refinement" bolts on an existing refinement module (from STR2, which offsets the output and scores all candidates) with no parameter tuning.

**Learned planners, no rules.**

| Planner | Val14 | Test14-hard | Test14 |
|---|---|---|---|
| PDM-Open\* | 53.53 / 54.24 | 33.51 / 35.83 | 52.81 / 57.23 |
| UrbanDriver | 68.57 / 64.11 | 50.40 / 49.95 | 51.83 / 67.15 |
| GameFormer without refinement | 13.32 / 8.69 | 7.08 / 6.69 | 11.36 / 9.31 |
| PlanTF | 84.27 / 76.95 | 69.70 / 61.61 | 85.62 / 79.58 |
| PLUTO without refinement\* | 88.89 / 78.11 | 70.03 / 59.74 | **89.90** / 78.62 |
| **Diffusion Planner** | **89.87 / 82.80** | **75.99 / 69.22** | 89.19 / **82.93** |

\* These use pre-searched reference lines as input, which the paper marks as prior knowledge that makes planning easier.

**Rule-based and hybrid planners, and the human log.**

| Planner | Val14 | Test14-hard | Test14 |
|---|---|---|---|
| Human log replay | 93.53 / 80.32 | 85.96 / 68.80 | 94.03 / 75.86 |
| IDM (rules) | 75.60 / 77.33 | 56.15 / 62.26 | 70.39 / 74.42 |
| PDM-Closed (rules) | 92.84 / 92.12 | 65.08 / 75.19 | 90.05 / 91.63 |
| PDM-Hybrid | 92.77 / 92.11 | 65.99 / 76.07 | 90.10 / 91.28 |
| GameFormer (hybrid) | 79.94 / 79.78 | 68.70 / 67.05 | 83.88 / 82.05 |
| PLUTO (hybrid) | 92.88 / 76.88 | **80.08** / 76.88 | 92.23 / 90.29 |
| **Diffusion Planner + refinement** | **94.26 / 92.90** | 78.87 / **82.00** | **94.80 / 91.75** |

![Figure 8 (one of four scenarios). A closed-loop run at an intersection, shown at 0, 5, 10 and 15 s from left to right. The yellow box is the ego car, the blue line its current plan, green lines the predicted neighbor trajectories, dark boxes other vehicles. The plan is short while the ego waits (first two frames) and extends through the turn once the way is clear. (From the paper; the description of the behavior is our reading of the picture.)](fig9.jpg)

**A different vehicle.** The authors collected about 200 hours with a small autonomous delivery vehicle from Haomo.AI. It is much smaller than the nuPlan car, drives slowly, uses bike lanes and meets many pedestrians and cyclists. All methods were retrained on it and evaluated with the nuPlan metrics.

| | Delivery vehicle | nuPlan vehicle |
|---|---|---|
| Width / length | 1.03 m / 2.34 m | 2.30 m / 5.18 m |
| Height / wheelbase | 1.65 m / 1.20 m | 1.78 m / 3.09 m |

| Planner | Score | Collisions / TTC | Drivable / Comfort / Progress |
|---|---|---|---|
| IDM (rules) | 75.38 | 86.00 / 79.43 | 99.43 / 89.14 / 95.43 |
| PDM-Closed (rules) | 80.95 | 86.51 / 80.00 | 100.0 / 97.21 / 97.47 |
| PDM-Hybrid | 80.72 | 86.50 / 77.00 | 100.0 / 92.50 / 99.00 |
| GameFormer (hybrid) | 51.35 | 82.50 / 72.50 | 65.00 / 98.00 / 90.00 |
| PLUTO (hybrid) | 83.49 | 88.95 / 85.64 | 99.45 / 94.47 / 97.79 |
| PDM-Open | 64.84 | 75.75 / 70.50 | 93.50 / 98.50 / 95.00 |
| GameFormer without refinement | 22.41 | 62.00 / 57.50 | 33.00 / 98.50 / 77.00 |
| PlanTF | 90.89 | 95.00 / 90.50 | 99.50 / 96.00 / 99.50 |
| PLUTO without refinement | 87.77 | 92.69 / 87.64 | 99.44 / 97.19 / 98.88 |
| **Diffusion Planner** | **92.08** | **96.00 / 91.00** | 100.0 / 94.00 / 100.0 |

All columns are scores where higher is better. TTC is time-to-collision.

**Ablations (Test14, non-reactive).**

| Variant | Score |
|---|---|
| Full model | 89.19 |
| No z-score normalization | 85.02 |
| No interpolation after the perturbation | 83.78 |
| State dropout encoder for the ego state, instead of removing it | 82.90 |
| No current state in the decoder | 81.11 |
| Ego velocity, acceleration and yaw rate kept as input | 78.65 |
| No augmentation at all | 76.53 |

![Figure 6. Test14 score against the number M of neighbors whose futures are generated (5, 10, 15, 32). The dashed line is PlanTF (85.62). The curve peaks at M = 10 (89.19), is about 88 at 5 and 15, and falls to about 84.4 at 32, below PlanTF. (From the paper; values other than 89.19 and 85.62 are read off the plot.)](fig7.jpg)

**Against other diffusion planners (non-reactive).**

| Planner | Val14 | Test14-hard | Time per plan |
|---|---|---|---|
| Diffusion-ES without LLM | 50 | – | – |
| Diffusion-ES with LLM | 92 | – | 0.5 s |
| STR-16M | 45.06 | 27.59 | – |
| STR2-CPKS-800M without refinement | 65.16 | 52.57 | more than 11 s |
| **Diffusion Planner** | 89.87 | 75.99 | 0.04 s |

How to read these numbers:

- **As a pure learned planner it leads 5 of the 6 columns.** PLUTO without refinement is ahead on Test14 non-reactive (89.90 against 89.19), and it receives pre-searched reference lines as input.
- **The reactive columns show the largest gain.** Val14 reactive: 82.80 against 78.11 and 76.95.
- **Refinement is still worth 3 to 13 points.** Compare the two Diffusion Planner rows: 89.87 → 94.26 on Val14 non-reactive, 69.22 → 82.00 on Test14-hard reactive. "No rules needed" is true for a strong result, not for the best one.
- **With refinement it beats the human log** on Val14 non-reactive (94.26 against 93.53). A log cannot react, so this says as much about the metric as about the planner. PLUTO keeps Test14-hard non-reactive (80.08).
- **Rule-heavy planners transfer worst.** On the delivery vehicle, PLUTO with its nuPlan-tuned refinement scores lower (83.49) than without it (87.77), and GameFormer falls to 51.35.
- **Comfort is its weakest column on the delivery vehicle.** 94.00, below PlanTF (96.00) and PLUTO without refinement (97.19).
- **Data handling is worth more than 10 points.** Dropping augmentation costs 12.7 points, and keeping the ego state costs 10.5. A state dropout encoder, the fix used by PlanTF, recovers only part of it (82.90).
- **More neighbors is not better.** Generating 32 neighbor futures instead of 10 costs almost 5 points (Figure 6). The paper's explanation is that too many neighbors add noise for the ego.
- **A small inconsistency.** The diffusion-planner table lists 0.04 s per plan. The text says about 20 Hz, and the appendix says 0.05 s. Also, PLUTO's reactive score is printed as 76.88 on both Val14 and Test14-hard.

## Limitations

- **Not sensor-to-plan.** The authors state that the method relies on a vectorized map and detected neighbors. nuPlan provides both without error.
- **Lateral maneuvers.** The authors report that large lane changes and avoidance maneuvers remain hard, mostly because the data is dominated by straight driving. Augmentation helps only somewhat. They note that rule-based methods do better here because they are given a reference trajectory.
- **Controller gap.** The model outputs poses, not throttle and steering, so the tracker can drift from the plan.
- **Guidance is soft.** It nudges samples. It does not guarantee a collision-free or dynamically feasible plan, and the paper shows it only through case studies. There is no benchmark number for guidance on or off, and no timing for a guided step, which needs a backward pass through the network.
- **Hand-made energies.** The authors say their energy functions were chosen to show that guidance works and may not be optimal. Their weights (ω, r, j_max) are not given.
- **Simulation only.** The delivery-vehicle data is real, but the evaluation is closed-loop simulation in the nuPlan framework.
- **Training scale.** 8 A100 GPUs for 1 million scenarios.
- **Sign slips in the appendix.** The printed formulas for the target-speed and comfort energies contradict the surrounding text (see Step 5).

## Questions you might have

**Q. This is called classifier guidance, but where is the classifier?**
There is none. In classic classifier guidance (and in Diffuser's return guide) a second network is trained on noisy samples so that its gradient is meaningful at every noise level. Here the cost is evaluated on the diffusion model's own clean estimate μ_θ and differentiated back through the model, a technique called diffusion posterior sampling. The benefit is that any differentiable cost works with no training. The cost is a backward pass through the model at each guided step; the paper does not report how much that slows planning.

**Q. Does Table 1 use guidance?**
The paper does not say so explicitly. It describes the main results as "directly using the model's output without any additional post-processing" and presents guidance separately as case studies. Our reading is that the benchmark numbers are without guidance. A table with guidance on and off would have been the natural experiment, and it is missing.

**Q. Why does removing the ego's velocity help? Surely the planner needs to know how fast it is going.**
The ablation is clear: with velocity, acceleration and yaw rate as inputs the score drops from 89.19 to 78.65. The explanation, shared with PlanTF and with work on open-loop planning, is a learned shortcut: in logged data the future is almost a smooth continuation of the current motion, so the network learns to extrapolate and ignores the scene. In closed loop that amplifies its own errors. How the model then judges its speed is not discussed; our reading is that the lane geometry, speed limits and the neighbors' motion carry enough of it, and the LQR tracker handles the actual vehicle state.

**Q. Why do 10 sampling steps suffice here, when Diffusion Policy trained with 100?**
Two reasons. The sampler is a high-order ODE solver (DPM-Solver++), which takes much larger steps than the basic sampler for the same accuracy. And low-temperature sampling asks only for a typical sample, not for full diversity. Figure 7 shows that even 5 steps lose at most a few tenths of a point.

**Q. If the model needs no rules, why add a refinement module at all?**
To compare on equal terms with hybrid planners, and because it helps: plus 4.4 points on Val14 non-reactive and plus 12.8 on Test14-hard reactive. Our reading is that the diffusion model fixes the quality of the proposal, while the rule-based scorer still catches rare bad plans that an imitation model cannot know are bad. The delivery-vehicle result shows the other side: refinement tuned for one vehicle can hurt on another.

**Q. How is this different from Diffuser, which also guides a trajectory diffusion model?**
Diffuser generates states and actions for one agent in a fixed environment and guides with a trained return predictor. Diffusion Planner conditions on a new scene every cycle (map, neighbors, route), generates trajectories for several agents jointly, predicts the clean sample, samples with an ODE solver in 10 steps, and guides with analytic costs that need no training. The product form "prior times exp(−cost)" is the same idea.

**Q. What would I need to run it on my own data?**
A vectorized map (lane polylines with speed limits and traffic-light states), tracked neighbors with 2 s of history, a route as a set of lanes, and logged ego trajectories for training. The delivery-vehicle experiment shows the recipe: convert the logs to the nuPlan format, change the vehicle parameters, retrain. The model is small, but the paper's training run used 8 A100 GPUs for 1 million scenarios, and a smaller dataset is untested.

## Practical lens

**Where it fits a parking stack.** The (x, y, cos θ, sin θ) trajectory format can represent reverse segments, so nothing in the architecture blocks parking. The training data can come from classical planners: a target-tree planner such as TargetTree-RRT\* (T-ASE 2022) and a narrow-space planner can generate thousands of feasible maneuvers per lot. The energies are ones a classical parking planner already has: signed distance from the car footprint to parked cars and pillars, final pose error to the slot, a curvature penalty. Joint ego-neighbor generation also fits an aisle with an oncoming car.

**What would break on a real car.**

- **Soft guidance in tight space.** A slot leaves a few tens of centimeters on each side. "Mostly collision-free" is not enough, and guidance guarantees neither continuous curvature nor a feasible gear change.
- **The augmentation forbids reversing.** Speed is kept positive during perturbation "to prevent the vehicle from learning to move in reverse". For parking this step has to be redesigned.
- **Perfect inputs.** The planner assumes exact lanes and tracked boxes. In a GNSS-denied garage both come from SLAM and perception, with drift.
- **Lateral weakness.** Parking is almost entirely lateral and heading change, the regime where the authors say the model is weakest.

**What you could try in a week.** In CARLA or another simulator, train the small model (3 blocks, hidden 192) on planner-generated parking maneuvers. Compare success rate and minimum clearance with and without collision plus slot-alignment guidance, and the planning time against the target-tree planner alone. A single-lot dataset is far smaller than nuPlan, so lab hardware should be enough (our expectation, not tested in the paper).

**Paper opportunity.** Guidance that respects nonholonomic constraints (curvature, cusps), followed by a sampling-based repair step: a diffusion parking planner with a feasibility guarantee. In tight spaces the samples can serve as seeds for RRT\* (the learned-sampler idea of the committed trajectory distribution planner, IROS 2023) or as an MPC warm start, and let the classical part give the guarantee.

**What a 2026 reader should take from it.** The split: a diffusion model learns human-like behavior, and guidance adds the objectives. Also the less glamorous lesson of the ablation table, that state perturbation, normalization and removing the ego-velocity shortcut are worth more than the choice of generative model. For a planning lab, designing good energies and constraints is classical planning work in a new place.

## Key terms

- **Score**: the gradient of the log-density of noisy data; the direction that makes a noisy sample more likely.
- **Diffusion ODE**: the deterministic differential equation that carries noise to data; its only learned part is the score.
- **Classifier guidance**: changing the score with the gradient of a cost (energy) at sampling time to bias the output.
- **Diffusion posterior sampling**: evaluating that cost on the model's own clean estimate, so no extra classifier has to be trained.
- **Energy function**: a differentiable cost on a trajectory, low for preferred behavior.
- **Closed loop vs. open loop**: the planner drives and sees the results of its own actions, or is only compared with a recorded log.
- **Non-reactive / reactive**: other vehicles replay their logs, or respond to the ego car.
- **DiT (diffusion transformer)**: a transformer used as the denoising network, conditioned through adaptive layer norm.
- **DPM-Solver++**: a high-order solver that samples a diffusion model in few steps (10 here).
- **Low-temperature sampling**: scaling down the sampling noise to get more repeatable samples.
- **Refinement**: rule-based post-processing that offsets, scores and selects trajectories.
