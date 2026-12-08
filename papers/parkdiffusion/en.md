> **TL;DR** ParkDiffusion predicts where every car and pedestrian around the ego vehicle will be over the next 4 s in a parking lot, and gives six alternative futures per agent with a probability each. It reads the map in two passes (crossable markings first, solid obstacles second), tells the network whether an agent is a car or a person, and produces accelerations that a simple motion model integrates into a trajectory before a few diffusion steps polish it. On the Dragon Lake Parking dataset its best-of-six average error is 0.16 m, against 0.41 m for the strongest baseline, QCNet. It is the base model of ParkDiffusion++, which is already in this archive.

| At a glance | |
|---|---|
| **Task** | Predict several possible futures for all vehicles and pedestrians near the ego car in a parking lot |
| **Input → output** | Past tracks of all agents within 20 m + map polylines (soft markings, hard obstacles) + agent type → 6 trajectories per agent (10 steps × 0.4 s = 4 s) with probabilities |
| **Core idea** | A leapfrog diffusion predictor with a two-pass map encoder, an agent-type modulation, and a motion model between the network and the trajectory |
| **Tested on** | Dragon Lake Parking (DLP, drone view of a parking lot) and inD (drone view of intersections) |
| **Headline result** | DLP, all agents: minADE 0.16 m / minFDE 0.30 m / miss rate 0.5%, vs 0.41 m / 0.67 m / 2.1% for QCNet |
| **Code** | No code link in the paper; a supplementary video is at https://youtu.be/tF3pd2DsOs4 |

## Why this paper

Typical sampling-based parking planners treat the world as static. That is fine in an empty garage and wrong in a busy one. A car that is reversing out of a slot two spaces ahead, or a person walking down the middle of the aisle with a shopping cart, will not be where the last scan saw them by the time the ego car gets there.

Prediction for *roads* is a mature field. Prediction for *parking lots* is not, and the paper explains why the road recipes do not carry over: there are no lanes to follow, cars drive against the painted arrows, cars reverse, cars park outside marked slots, and pedestrians share the same asphalt with no pavement or crossing (Figure 1).

![Figure 1. Two drone views of a parking lot with the difficulties labelled. Top: pedestrians and cars share the space (orange), cars park outside marked slots (red), and a car drives against the painted arrow (green). Bottom: one car (blue box) has several plausible futures (green arrows): pull into a slot on either side or continue. Cyan is the observed past. (From the paper.)](fig1.jpg)

This paper is the first one, by its own claim, to predict both vehicles and pedestrians in parking scenes with a diffusion model. Reading it gives you three things: a clear picture of how a few-step diffusion predictor is assembled, a look at what "kinematically feasible" means here (less than you might hope), and the starting point for understanding ParkDiffusion++.

## Before you read

- **Trajectory prediction and "multi-modal".** Given the last few seconds of an agent's motion, predict the next few. The future is not unique: a car in an aisle may go straight or turn into a slot. A *multi-modal* predictor outputs K different trajectories (here K = 6) with a probability each, instead of one average that would point between the options at nothing.
- **Marginal prediction.** Each agent gets its own set of K futures. The model looks at all agents while predicting, but nothing forces agent A's future number 3 to be compatible with agent B's future number 3. This paper is marginal; its successor is not.
- **Diffusion model, at inference.** A diffusion model learns to remove noise. To generate a sample you start from pure noise and apply the denoiser many times (tens to hundreds of steps), each time getting something a little more like real data. It represents multi-modal distributions well and is slow.
- **Leapfrog diffusion (LED).** A fix for the slowness, from an earlier paper by Mao et al. A small network called the *initializer* jumps directly to what the samples would look like after most of the denoising steps. Only the last few steps are then actually run. ParkDiffusion is built on this skeleton.
- **Vectorized map and polylines.** Instead of an image, the map is a list of line segments (polylines): slot markings, boundaries, outlines of parked cars. Each polyline is encoded into a feature vector.
- **Cross-attention.** A way for one feature (the *query*, here an agent) to pick out the relevant items from a list (the *keys and values*, here the polylines). It computes a similarity score for each item, turns the scores into weights that sum to 1, and returns the weighted sum.

## The problem

| Approach | How it works | Where it fails in a parking lot (per the paper) |
|---|---|---|
| Extended Kalman Filter | Extrapolates the current motion with a physical model | No intent, no map, no interaction |
| Road predictors (MultiPath++, SceneTransformer, QCNet, SIMPL) | Learned, multi-modal, built around lanes and traffic rules | Designed for generic urban traffic; parking lots have no opposing lanes, wrong-way driving, abrupt turns and reversing |
| Pedestrian-only predictors | Model crowds on open ground | No vehicles |
| ParkPredict, ParkPredict+ | Parking-specific; first infer the parking intent, then forecast | Sequential intent-then-motion design; single-modal, vehicles only, low accuracy |

The paper's target has three parts, stated in its introduction: **heterogeneous** agents (cars and pedestrians behave differently), **multi-agent** forecasting (everyone at once, with interactions), and **multi-modal** output (several futures with probabilities, so a planner can reason about risk).

There is a fourth, quieter problem. A neural network that outputs raw (x, y) points can produce motion no real agent could perform, such as a jump between two steps. The paper wants outputs that respect basic physics.

## Key idea

Take a fast diffusion predictor and give it three pieces of parking knowledge.

1. **Not all map lines are equal.** A painted slot line is a suggestion: cars cross it all the time. A parked car is a wall. The model encodes the two kinds separately and reads them in that order: first the soft context, then the hard constraints.
2. **A person is not a small car.** The agent's type rescales and shifts its features, so the same network behaves differently for a vehicle and a pedestrian.
3. **Predict the cause, not the effect.** The network outputs control signals (accelerations), and a motion model integrates them into positions. For vehicles, the size of the acceleration is capped.

**An analogy.** A weather forecaster does not issue one "average" forecast; they run a handful of scenarios. A slow forecaster simulates each scenario from scratch. A leapfrog forecaster has an experienced colleague who sketches six plausible scenarios immediately, and only the final clean-up is simulated. ParkDiffusion's additions make the sketches better: the colleague knows which lines on the map are walls and which are paint, knows whether they are forecasting a car or a walker, and sketches by saying "brake, then swing left" rather than by drawing dots.

| | Earlier parking predictors (ParkPredict+) | ParkDiffusion |
|---|---|---|
| Who is predicted | Vehicles | Vehicles and pedestrians, all agents in the scene at once |
| Number of futures | One | Six, with probabilities |
| Map input | Bird's-eye-view image through a CNN | Polylines, split into soft and hard |
| Structure | Intent first, then trajectory | One model, no separate intent stage |
| Output type | Positions | Controls, integrated by a motion model, then denoised |

## How it works

At run time:

```flow
1. Build an ego-centric scene | Collect all agents and polylines within 20 m of the ego car and express them in the ego frame.
2. Encode each agent's history | A transformer and a convolution + GRU encoder turn the past track into one feature vector.
3. Read the map in two passes | The agent feature attends to soft polylines, then to hard polylines.
4. Inject the agent type | A learned scale and shift make the feature vehicle-specific or pedestrian-specific.
5. Propose controls | The LED initializer outputs 6 control sequences per agent, plus a probability for each.
6. Integrate a motion model | A point mass for vehicles, a small neural ODE for pedestrians, stepped 10 times at 0.4 s.
7. Denoise | A pretrained diffusion denoiser refines the 6 trajectories using the scene context.
```

![Figure 2. The full pipeline. Left (blue box): inputs. Middle (dashed green box): encoding, ending in control signals and kinematic refinement. Right: the pretrained denoiser turns the "noisy trajectory" into the denoised one; at inference that is the prediction, in training it is compared with the ground truth. (From the paper.)](fig2.jpg)

Figure 2 is wide, so the next two figures show its two halves enlarged.

### Step 1: Build an ego-centric scene

Everything within a **20 m radius** of the ego vehicle is collected and transformed into the ego vehicle's coordinate frame. The set of agents is the ego plus all other cars and pedestrians in range.

Each agent at each past time step is described by 12 numbers:

```
(x, y, h, v, a_x, a_y,   x_rel, y_rel, h_rel, v_rel, a_x_rel, a_y_rel)
```

Position, heading h, speed v and the two acceleration components, followed by the same six quantities relative to the ego vehicle. One detail matters for parking: **speed is signed**. A reversing car has negative v. With an unsigned speed, a car backing out of a slot and a car driving into it would look the same.

The task in symbols: each agent a has a past track X_a of T_p steps and the model must output future tracks Y_a of T_f = 10 steps at 0.4 s spacing, K = 6 of them. The paper does not state T_p. (The ParkDiffusion++ paper uses 10 past steps; that is probably the value here too, but this paper does not say.)

### Step 2: Encode each agent's history

![Figure 2, left half. Inputs and encoders. The agent history goes into the Agent Encoder (cyan). Soft and hard constraint polylines go into the two branches of the Dual Map Encoder (yellow). The first red block lets agent features (Q) attend to soft features (K, V); the second lets the result attend to hard features. The agent type enters at the bottom through the Agent Type Embedding (green). (From the paper.)](fig3.jpg)

The agent encoder (cyan box in the figure above) has two parallel parts.

- A linear projection followed by **two transformer encoder layers** with self-attention and a residual connection.
- A **spatiotemporal (ST) encoder**: a convolution layer extracts local patterns along the track, then a GRU (a recurrent network) summarizes them over time.

The two outputs are concatenated into the agent feature `e_a`. The paper does not give feature dimensions.

### Step 3: Read the map in two passes

The map M is split into two sets of polylines.

- **Soft constraints** `P_soft`: map data such as lane and slot markings "that could be crossed".
- **Hard constraints** `P_hard`: static objects such as vehicles parked in slots "that need to be avoided".

Each set goes through its own two-layer MLP, giving feature lists `f_soft` and `f_hard`. Then the agent feature attends to them in two steps.

```
e_soft = softmax( e_a · f_softᵀ / √d ) · f_soft
```

`e_a · f_softᵀ` is one similarity score per soft polyline, d is the feature dimension (dividing by √d keeps the scores in a reasonable range), and softmax turns the scores into weights that sum to 1. In words: build a summary of the soft map that is weighted toward the polylines relevant to this agent. Example with three polylines whose scaled scores are 2, 0 and −1: the weights are about 0.84, 0.11 and 0.04, so the summary is dominated by the first polyline, say the slot marking right in front of the car.

```
e_map = e_soft + softmax( e_soft · f_hardᵀ / √d ) · f_hard
```

In words: now use that soft-aware feature as the query over the hard obstacles, and *add* the result. The second pass is conditioned on the first, so the question it asks is roughly "given the slot I seem to be heading for, which parked cars are in my way?".

Why two passes instead of one mixed list? The paper's argument is that the two kinds of line mean different things: one is semantic context, the other is geometry that cannot be violated. The ablation below shows the map encoder is the single most useful addition. A note on the first formula: as printed it has no `e_a +` term, so the agent's own feature would be replaced by a mix of polyline features; only the second step is written as a residual. Whether the code keeps the agent feature in step one is not stated.

### Step 4: Inject the agent type

Each agent carries a type label (vehicle or pedestrian). The label is mapped to a learnable embedding, and an MLP turns that into two vectors, γ and β, of the same size as the feature.

```
f_c = e_map · (1 + γ) + β
```

The multiplication is element-wise. In words: scale each feature channel up or down and shift it, depending on the type. This is the pattern known as FiLM (feature-wise modulation). Toy example for one channel with value 0.5: a vehicle with γ = 0.2, β = −0.1 gets 0.5; a pedestrian with γ = −0.4, β = 0.3 gets 0.6. Across hundreds of channels this lets one network emphasise "heading and slot geometry" for cars and something else for people. The paper contrasts this with "a simple lookup", meaning adding a fixed type vector.

`f_c` is called the combined feature. Everything after this point consumes it.

### Step 5: Propose controls

![Figure 2, right half. The LED Initializer (dark grey) turns combined features into control signals. The Kinematic Refinement box (light grey) integrates them: vehicles have state derivative (v_x, v_y, u_x, u_y), pedestrians a learned function of position and control. The result is called the noisy trajectory. The pretrained denoiser, given the context C, outputs the denoised trajectory, which is the prediction at inference (green box) and is compared with the ground truth in training (red box). (From the paper.)](fig4.jpg)

The **LED initializer** takes `f_c` and outputs, for each agent, K = 6 sequences of control inputs `u_a(t) = (u_x(t), u_y(t))`, one 2-D control per future step. In the original leapfrog method this module outputs trajectories directly; the change here is that it outputs controls.

A **probability branch**, described as a simple MLP layer on `f_c`, is attached inside the initializer and outputs one probability per candidate.

For the internals of the initializer the paper refers the reader to the leapfrog paper and gives no further detail.

### Step 6: Integrate a motion model

This is the "kinematic refinement" module. It is different for the two agent types.

**Vehicles: a point mass.** The state is position and velocity, `z = (p, v)`, and the control is an acceleration:

```
dp/dt = v        dv/dt = u        with ‖u‖ ≤ μ · g
```

μ = 0.7 is the road adhesion coefficient and g = 9.81 m/s², so the acceleration magnitude is capped at about 6.9 m/s². In words: velocity changes position, the network's output changes velocity, and the output cannot be larger than what tyres can deliver. The effect is smoothness. Positions can no longer jump, because they are the integral of an integral of a bounded signal.

**Pedestrians: a learned first-order model.** The state is position only, and

```
dp/dt = f_a( p, u )
```

where `f_a` is a neural network (a "neural ordinary differential equation"). In words: for people the paper does not trust a simple physical law, because, as it says, their motion patterns are more complex. The network learns how the control signal maps to a walking velocity.

**Integration by Heun's method.** With F(z, u) the time derivative above and Δt the step:

```
z_Euler(t + Δt) = z(t) + Δt · F( z(t), u(t) )
z(t + Δt)       = z(t) + (Δt / 2) · [ F( z(t), u(t) ) + F( z_Euler(t + Δt), u(t) ) ]
```

In words: take a trial step with the slope at the start, look at the slope where you landed, and redo the step with the average of the two slopes. It is more accurate than the trial step alone. Example for a vehicle moving along x at v = 2 m/s that brakes with u = −1 m/s², Δt = 0.4 s. Trial step: position 0.80 m, velocity 1.6 m/s. Average of the two velocities: (2 + 1.6) / 2 = 1.8 m/s. Final step: position 0.72 m, velocity 1.6 m/s. For a point mass this equals the exact formula p + v·Δt + ½·u·Δt² = 0.8 − 0.08 = 0.72 m, whereas the trial step alone is off by 8 cm after one step.

Repeating this for the 10 future steps and keeping the positions gives the candidate trajectories Ỹ.

How the acceleration cap is enforced (clipping, scaling, a squashing function) is not stated.

### Step 7: Denoise

The candidates from Step 6 are treated as trajectories that still contain diffusion noise; Figure 2 labels them "noisy trajectory". A denoiser network ε_θ estimates that noise given a context vector C, which is derived from the agent encoding, the dual map encoder and the type embedding. One reverse diffusion update is:

```
Ŷ = (1 / √α_β) · ( Ỹ − (1 − α_β) / √(1 − ᾱ_β) · ε_θ( Ỹ, β, C ) ) + σ_β · z
```

β is the diffusion step index, α_β, ᾱ_β and σ_β are fixed numbers from the noise schedule, and z is fresh Gaussian noise. In words: subtract the right fraction of the estimated noise, rescale, and add back a small amount of new randomness. This is the standard update of a denoising diffusion model. Applied over the remaining steps it yields the final trajectory Ŷ, one of the K candidates for that agent.

The paper does not say how many denoising steps are run, nor how long inference takes. Its text in this section also says Gaussian noise "is first added" to the candidate before denoising, while Figure 2 and the leapfrog design treat the kinematic output itself as the noisy sample. Our reading is that the added-noise sentence describes training of the denoiser.

### Training in two stages

```flow
1. Pretrain the denoiser | Add noise to ground-truth futures and train the denoiser to predict that noise.
2. Freeze the denoiser | Its weights no longer change.
3. Train everything before it | Encoders, type embedding, initializer and pedestrian model learn through the frozen denoiser with a best-of-6 loss.
4. Train the probabilities | The candidate with the lowest error is the correct class for a cross-entropy loss.
```

**Stage 1.** The loss is the mean squared error between the noise that was added and the noise the network estimates:

```
L_denoiser = ‖ ε − ε_θ( Ỹ, β, C ) ‖²
```

Here Ỹ is a ground-truth future with noise ε added at step β. In words: learn to tell exactly what noise was mixed into a real trajectory.

**Stage 2.** With the denoiser frozen, the rest of the model is trained with

```
L_diffuser = (1 / number of agents) · Σ over agents a of   min over k = 1..6 of   ‖ Y_a^k − Y_a^GT ‖²_W
```

In words: for each agent only the *closest* of its six candidates is pulled toward the ground truth; the other five are left free. This "winner takes all" form is what keeps the six candidates different from one another. If all six were penalized they would collapse onto the average. `‖·‖_W` is a weighted L2 norm; the weights are not given.

The probability branch is trained with a cross-entropy loss whose target is the index of the lowest-error candidate.

Training setup: two NVIDIA RTX A6000 GPUs, 20 epochs, for ParkDiffusion and for all retrained baselines.

## Worked example

**Part 1. One agent through the pipeline.** Toy numbers for illustration, not from the paper. The ego car creeps along an aisle. Eight metres ahead a car starts backing out of a slot on the right. A pedestrian walks along the left side.

| Stage | What happens for the reversing car |
|---|---|
| Scene | Its last track points, each with 12 values. Its speed is −0.8 m/s: negative because it reverses |
| History encoding | Transformer and GRU summarize "slow, reversing, starting to turn" |
| Soft pass | Highest attention on the two lines of its own slot and on the aisle markings behind it |
| Hard pass | Highest attention on the parked cars on both sides and the row behind it |
| Type | "Vehicle" scales and shifts the feature |
| Controls | Six acceleration sequences. One keeps reversing and swings the tail left, one swings right, one stops after 1 m, and so on |
| Motion model | Each is integrated from position and velocity (−0.8 m/s) in ten 0.4 s steps; no acceleration exceeds 6.9 m/s² |
| Denoiser | Small corrections to each of the six paths |
| Output | Six 4 s trajectories with probabilities such as 0.41, 0.27, 0.14, 0.09, 0.06, 0.03 |

How this is scored. Suppose the true end point is 0.25 m from candidate 2's end point, and the other candidates are 1 to 3 m away. minFDE for this agent is 0.25 m, because the metric takes the best of six no matter which one the model thought most likely. It counts as a miss only if *all six* end more than 2.0 m away.

**Part 2. A case from the paper.** The paper singles out one scene from the inD intersections as its hardest example: the left panel of the figure below.

![Figure 3, bottom row, left two panels (inD intersections; top three predictions per agent). Blue is the observed past, red the true future, green the predictions; the black box is the ego. The left panel is the scene the paper calls its most challenging: one of the cars is reversing in the junction and moving into a different lane. (From the paper.)](fig7.jpg)

In the paper's own description, a car is reversing in the intersection and switching to a new lane. Of the three candidates shown, one has a slight error in direction but gets the speed right. The other two get the change of direction right but underestimate the speed. So no single candidate is perfect, and together they bracket the truth. This is the honest picture of what multi-modal output buys: coverage, not certainty.

## Results

**Setup.** Both datasets are drone recordings, so tracks and maps are clean. *DLP* (Dragon Lake Parking) is a parking lot with vehicle classes (car, medium vehicle, bus) and pedestrians; there is no official split, so the authors follow ParkPredict+ and use 51,750 samples for training and 5,750 for validation. *inD* is four German intersections; the authors merge two of them (Bendplatz and Frankenburg, chosen for their many pedestrians), giving 34,014 training and 4,859 validation samples. All numbers are on the validation splits.

**Baselines.** EKF, MultiPath++, SceneTransformer, QCNet and SIMPL are re-implemented in the authors' preprocessing pipeline and retrained. ParkPredict+ could not be reproduced in this setting (it takes bird's-eye-view images), so its row is copied from its own paper.

**Metrics**, all with K = 6 and a 4 s horizon: *minADE* is the mean distance in metres between the true future and the best of the six predictions, averaged over the 10 steps. *minFDE* is the same at the final step only. *Miss rate (MR)* is the percentage of agents whose best final error is over 2.0 m. Lower is better for all three.

**Dragon Lake Parking (paper's Table I).** Each cell is minADE m / minFDE m / MR %.

| Method | Vehicles | Pedestrians | All |
|---|---|---|---|
| EKF | 1.30 / 2.90 / 53.0 | 0.53 / 1.10 / 15.0 | 0.75 / 1.60 / 25.8 |
| ParkPredict+ (published numbers) | 0.80 / 2.10 / 46.0 | not reported | not reported |
| MultiPath++ | 0.93 / 1.75 / 31.0 | 0.60 / 0.92 / 7.5 | 0.67 / 1.10 / 13.0 |
| SceneTransformer | 0.85 / 1.64 / 28.0 | 0.92 / 1.29 / 26.4 | 0.90 / 1.39 / 26.9 |
| QCNet | 0.33 / 0.57 / 1.1 | 0.44 / 0.71 / 2.5 | 0.41 / 0.67 / 2.1 |
| SIMPL | 0.29 / 0.36 / 0.3 | 0.87 / 0.88 / 10.6 | 0.71 / 0.73 / 7.7 |
| **ParkDiffusion** | **0.17 / 0.24 / 0.2** | **0.15 / 0.32 / 0.6** | **0.16 / 0.30 / 0.5** |

**inD intersections (paper's Table II).** Same format.

| Method | Vehicles | Pedestrians | All |
|---|---|---|---|
| EKF | 3.08 / 6.73 / 78.9 | 0.66 / 1.34 / 22.7 | 1.92 / 4.14 / 51.9 |
| MultiPath++ | 0.91 / 1.56 / 4.5 | 0.43 / 0.77 / 5.3 | 0.68 / 1.18 / 15.2 |
| SceneTransformer | 0.75 / 0.88 / 2.3 | 1.57 / 1.77 / 32.2 | 1.14 / 1.31 / 9.7 |
| QCNet | 0.78 / 1.36 / 2.1 | 0.73 / 1.19 / 13.0 | 0.76 / 1.28 / 7.3 |
| SIMPL | **0.46** / 0.67 / **0.1** | 0.46 / 0.49 / 2.2 | 0.46 / 0.58 / **1.1** |
| **ParkDiffusion** | 0.58 / **0.51** / 0.5 | **0.20 / 0.45 / 1.8** | **0.40 / 0.48 / 1.1** |

![Figure 3, top row, left two panels (DLP parking lot; only the most probable prediction per agent is drawn). Blue: past. Red: true future. Green: prediction. Black box: ego. Rectangles are slots and parked cars. Left: a crowded corner where many agents move as a group and the green paths stay on top of the red ones. Right: a quiet aisle with a few slow agents. (From the paper.)](fig5.jpg)

![Figure 3, top row, right two panels (DLP). Left: an aisle between two rows of slots with agents moving along it. Right: several agents curving around the end of a row, including turning paths. (From the paper.)](fig6.jpg)

![Figure 3, bottom row, right two panels (inD; top three predictions per agent). The fans of green lines show the multi-modal output; in the right panel long curved predictions follow the turning red ground truth through the junction. (From the paper.)](fig8.jpg)

**What each component adds (paper's Table III, DLP).** Each row includes the rows above it.

| Model | Vehicles | Pedestrians | All |
|---|---|---|---|
| Vanilla (LED in the authors' pipeline) | 0.24 / 0.45 / 0.7 | 0.26 / 0.52 / 1.5 | 0.25 / 0.49 / 1.3 |
| + dual map encoder | 0.19 / 0.34 / 0.3 | 0.18 / 0.37 / 0.9 | 0.18 / 0.36 / 0.7 |
| + agent type embedding | 0.19 / 0.31 / 0.2 | 0.17 / 0.35 / 0.8 | 0.18 / 0.34 / 0.6 |
| + kinematics (full model) | 0.17 / 0.24 / 0.2 | 0.15 / 0.32 / 0.6 | 0.16 / 0.30 / 0.5 |

**Randomly hiding map polylines (paper's Table IV, DLP).**

| Masked share | Vehicles | Pedestrians | All |
|---|---|---|---|
| 0% | 0.17 / 0.24 / 0.2 | 0.15 / 0.32 / 0.6 | 0.16 / 0.30 / 0.5 |
| 25% | 0.18 / 0.26 / 0.2 | 0.15 / 0.32 / 0.7 | 0.16 / 0.30 / 0.6 |
| 50% | 0.19 / 0.27 / 0.2 | 0.16 / 0.33 / 0.8 | 0.17 / 0.31 / 0.6 |
| 75% | 0.20 / 0.28 / 0.3 | 0.16 / 0.34 / 0.9 | 0.17 / 0.32 / 0.7 |
| 100% (no map) | 0.22 / 0.33 / 0.5 | 0.19 / 0.39 / 1.5 | 0.20 / 0.37 / 1.2 |

**By number of agents in the scene (paper's Table V, DLP).**

| Agents (share of samples) | Vehicles | Pedestrians | All |
|---|---|---|---|
| 1–4 (41.6%) | 0.16 / 0.22 / 0.3 | 0.18 / 0.37 / 1.2 | 0.17 / 0.33 / 0.9 |
| 5–9 (33.4%) | 0.24 / 0.34 / 0.3 | 0.17 / 0.36 / 1.0 | 0.19 / 0.35 / 0.8 |
| 10–14 (13.8%) | 0.31 / 0.42 / 0.3 | 0.15 / 0.33 / 0.6 | 0.20 / 0.36 / 0.5 |
| 15–19 (6.8%) | 0.22 / 0.36 / 0.2 | 0.15 / 0.31 / 0.7 | 0.17 / 0.32 / 0.6 |
| 20–24 (2.7%) | 0.30 / 0.49 / 0.4 | 0.15 / 0.32 / 0.6 | 0.19 / 0.37 / 0.5 |
| ≥ 25 (1.8%) | 0.34 / 0.59 / 0.3 | 0.15 / 0.32 / 0.7 | 0.20 / 0.40 / 0.6 |

How to read these numbers:

- **On DLP the model wins every column.** Against QCNet, the best all-round baseline, the all-agent minADE falls from 0.41 m to 0.16 m and the miss rate from 2.1% to 0.5%.
- **SIMPL is a strong vehicle predictor and a weak pedestrian predictor on DLP** (0.29 m vs 0.87 m minADE). The paper's claim that pedestrians are where ParkDiffusion helps most rests on this contrast: 0.15 m for pedestrians, where the best baseline, QCNet, has 0.44 m.
- **On inD the picture is mixed.** For vehicles SIMPL has the better minADE (0.46 vs 0.58 m) and miss rate (0.1 vs 0.5%); ParkDiffusion has the better minFDE. For pedestrians and for all agents ParkDiffusion leads or ties.
- **The base model already beats every baseline.** The vanilla row (0.25 / 0.49 / 1.3) is better than QCNet's 0.41 / 0.67 / 2.1. So most of the gap to the baselines comes from the leapfrog diffusion backbone in this pipeline, and the paper's three additions move it from 0.25 to 0.16 m. Of those, the map encoder contributes the most (0.25 → 0.18), the type embedding the least (minADE unchanged at 0.18), and the kinematic layer mainly improves vehicle end points (minFDE 0.31 → 0.24).
- **The map matters less than the text suggests.** The paper says masking 50–100% causes "a marked increase" in error. In the table, 75% masking changes the all-agent minADE from 0.16 to 0.17 m. Even with no map at all (0.20 / 0.37 / 1.2) the model is better than the vanilla row and than every baseline with a full map. Our reading: over 4 s at parking speeds the recent motion already says most of what there is to know. Note that the masking is done at test time on a model trained with full maps, as far as the paper tells.
- **"All" is mostly pedestrians.** From the EKF row, 1.30·w + 0.53·(1 − w) = 0.75 gives w ≈ 0.29, so about 29% of the evaluated agents on DLP are vehicles and about 71% are pedestrians. This is our arithmetic, not a number from the paper.
- **More agents hurt vehicles and do not hurt pedestrians.** Vehicle minADE roughly doubles from 0.16 m (1–4 agents) to 0.34 m (25 or more), while pedestrians improve slightly from 0.18 m to 0.15 m. The paper suggests that pedestrians benefit from richer interaction cues in dense scenes.
- **Two oddities in the inD table.** ParkDiffusion's vehicle minFDE (0.51 m) is lower than its minADE (0.58 m), which is unusual because errors normally grow with time. And MultiPath++ has an all-agent miss rate (15.2%) higher than both its vehicle (4.5%) and pedestrian (5.3%) miss rates, which a combined rate cannot be. The paper comments on neither.

## Limitations

The paper lists none beyond "more agent types" as future work. These are ours.

- **Marginal, not joint.** Six futures per agent, scored per agent. Nothing checks that the most likely future of one car does not pass through the most likely future of another. No collision or overlap metric is reported. This is the gap ParkDiffusion++ was written to close.
- **Not conditioned on the ego.** The ego is just another agent. The model cannot answer "what will they do if I pull out now?".
- **"Kinematically feasible" means a point mass.** A capped acceleration gives smooth paths, but a point mass can slide sideways and spin on the spot. A car cannot. There is no steering limit, no minimum turning radius and no notion of heading in the vehicle model.
- **Best-of-six metrics are forgiving.** minADE rewards having one good candidate among six. The quality of the probabilities (is the best candidate also the most likely?) is not evaluated.
- **A 2 m miss threshold in a parking lot.** A slot is about 2.5 m wide, so a prediction can end in the neighbouring slot and still not be a miss.
- **Drone data.** Tracks are complete and unoccluded and the map is exact. An on-board system sees agents appear from behind pillars and parked vans, with noisy heading and speed.
- **No runtime numbers.** The method is motivated by real-time use, but there is no latency, no number of denoising steps and no model size.
- **Baselines.** Road predictors were retrained by the authors for 20 epochs in a new pipeline; whether they reached their usual quality is not shown. ParkPredict+ is single-modal with different inputs, so its row is not comparable to the K = 6 rows.
- **No test set.** DLP has no official split and all results are on the validation split.
- **Missing details.** History length, feature sizes, loss weights, how the acceleration cap is applied, and the diffusion schedule are not given. No code link.

## Questions you might have

**Q. How does this relate to ParkDiffusion++, which is already in this archive?**
ParkDiffusion is the predecessor and supplies the encoder: the conv + GRU history encoder, the transformer and the two-stream map reading are reused there. ParkDiffusion answers "what might each agent do?" with six futures per agent. ParkDiffusion++ changes the question to "if the ego goes *there*, what will everyone do *together*?": it adds ego intention tokens, assembles joint scenes, and uses a denoiser as a safety critic during training rather than as the generator. In the successor's own tables, this model (marked ParkDiffusion†, its per-agent futures combined at random into scenes) scores a scene-level minADE of 0.52 m on DLP, against 0.16 m per agent here. The difference is the cost of ignoring consistency between agents.

**Q. Why use diffusion at all, if the initializer already proposes six trajectories?**
The leapfrog design keeps the last part of the diffusion chain because the denoiser has learned, from real futures, what plausible motion looks like in a given context, and it nudges the initializer's proposals toward that. The ablation does not isolate this: there is no row for "initializer only". So the paper does not show how much the denoising steps contribute here.

**Q. Why predict accelerations instead of positions?**
Two reasons the paper gives: black-box outputs can be physically infeasible or lack the character of natural motion, and a motion model between the network and the output removes that failure by construction. A bounded acceleration integrated twice cannot jump. The ablation supports it: adding the kinematic layer lowers vehicle minFDE from 0.31 m to 0.24 m.

**Q. Why is the pedestrian model a neural network and the vehicle model physics?**
The paper says pedestrian motion patterns are "generally more complex", so it uses a learned first-order model for them. Our reading is that there is also no simple physical bound to exploit: a person can stop or turn within one 0.4 s step. Note the asymmetry this creates. Vehicles get a hard acceleration limit; pedestrians get no explicit limit at all.

**Q. Is the two-pass map reading really better than one pass over all polylines?**
The paper does not test that. The ablation adds the whole dual map encoder at once to a model whose map handling is not described, so we know that "dual map encoder vs vanilla" helps (0.25 → 0.18 m) but not whether separating soft from hard, or the order of the two passes, is what matters.

**Q. What would I need to run this on my own data?**
Tracked agents with position, heading, signed speed and acceleration at 0.4 s spacing, a class label per agent, and a vector map with markings and static obstacles as separate polyline sets, all within 20 m of the ego. Then an implementation of leapfrog diffusion as the base. The parking-specific parts are small to write from this description; the unknowns are the sizes and loss weights listed under Limitations.

## Practical lens

**Where it fits a parking stack.** It is the missing layer between perception and sampling-based parking planners. TargetTree-RRT\* and LA3T\* plan against a static obstacle map. A predictor like this would turn each tracked car and pedestrian into six time-stamped paths with probabilities, which a sampling-based planner can check as moving obstacles when it tests an edge for collision. The input it needs, a vector map of slots and static obstacles, is what a slot-level SLAM map provides (see the GCSLAM entry in this archive).

**What would break on a real car.**

- **Sensing.** DLP is a daylight, outdoor lot seen from a drone. In an indoor garage the car sees agents from the ground, between pillars, often only once they step out from behind a parked car. History is short and noisy exactly when prediction matters most.
- **No ego conditioning.** In a narrow aisle the other driver's behaviour depends on the ego car's. A marginal predictor will say "they continue" and "they wait" with some probabilities, whatever the ego car does.
- **Point-mass cars.** Nonholonomic parking planning exists as a field because cars are nonholonomic. A predictor whose vehicle model allows sideways motion will propose futures for other cars that a planner person would reject at a glance, especially for the multi-point turns of a parking maneuver.
- **Compute.** No latency is reported, and a sampling-based planner already uses most of the onboard budget.
- **The threshold.** A 2 m miss radius and 0.16–0.34 m average errors are fine for "is someone coming down this aisle" and not enough for "will that car's corner clear mine".

**What you could try in a week.** Before building any predictor, measure what prediction is worth to the planner. Take DLP (public) or your own logs, and replay scenes with the planner under three obstacle models: (a) static snapshot of the other agents, (b) constant signed-velocity extrapolation for 4 s, (c) the true recorded future, which is an oracle. Count replans, time to goal and near-collisions. The gap between (b) and (c) is the most any learned predictor could buy. If it is small, a Kalman filter is enough; if it is large, that is the motivation section of a paper.

**Paper opportunity.** Use the ego car's own planning machinery as the motion model for *other* cars. Another car that is parking follows the same kind of continuous-curvature, forward-and-reverse maneuver into a slot that a target tree (as in TargetTree-RRT\*) encodes. A predictor that outputs "which slot, and which branch of the target tree" for each nearby car would be nonholonomic by construction, would handle gear changes, and would give long-horizon parking predictions that a point-mass model cannot. Combined with on-board (occluded) sensing in a garage, that is a gap neither ParkDiffusion nor its successor addresses.

## Key terms

- **Multi-modal prediction**: outputting several distinct possible futures with probabilities, instead of one.
- **Marginal prediction**: each agent is predicted on its own; combinations across agents are not checked for consistency.
- **minADE / minFDE**: average / final distance between the truth and the best of the K predicted trajectories.
- **Miss rate (MR)**: share of agents whose best final prediction is more than 2.0 m off.
- **Leapfrog diffusion (LED)**: a diffusion predictor in which an initializer network skips most denoising steps and only the last few are run.
- **Soft / hard constraints**: map lines that may be crossed (markings) versus static objects that may not (parked cars).
- **FiLM modulation**: scaling and shifting a feature vector with values computed from a condition, here the agent type.
- **Heun's method**: a two-stage integration rule that averages the slope at the start and at the trial end point of a step.
