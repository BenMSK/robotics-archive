> **TL;DR** G2DP adds a time-varying cost map to a diffusion planner. A separate network predicts where other road users will be over the next 3 s as a stack of occupancy grids, and this is blended with a map that rewards staying on the route and moving forward. In the last two of ten denoising steps, the gradient of that cost pushes the trajectory out of cells that are likely to be occupied. The planner itself is not retrained. On nuPlan Test14-hard the reactive score rises from 69.22 (Diffusion Planner, no guidance) to 77.61, and collision avoidance on the adversarial interPlan set from 84.78 to 94.93.

| At a glance | |
|---|---|
| **Task** | Closed-loop motion planning for a car in dense urban traffic (nuPlan simulator) |
| **Input → output** | Vectorized scene (neighbors, static objects, lanes, route) + a 2 s bird's-eye-view raster history → one 3 s ego trajectory (31 poses at 10 Hz) |
| **Core idea** | Predict 30 future occupancy grids, blend them with a route map, and push the diffusion sample downhill on that cost in the last two denoising steps |
| **Tested on** | nuPlan Val14, Test14-random, Test14-hard (non-reactive and reactive); zero-shot on interPlan (335 scenes) and DeepScenario (411 scenes) |
| **Headline result** | Test14-hard reactive score 77.61 without rule-based refinement, vs 70.42 for Flow Planner and 69.22 for Diffusion Planner |
| **Code** | Released: github.com/HangYuu/G2DP |

## Why this paper

A diffusion planner samples from a learned distribution of human driving. It knows "what a human would do here". It does not know "this cell will be occupied in 2 seconds". Human logs also contain mistakes, so a planner that copies them faithfully will sometimes copy a near miss. That is why most diffusion planners are paired with something explicit: a rule-based post-processor, or a guidance term for each obstacle.

G2DP takes a third path that will feel familiar to anyone who has built a costmap. Turn the predicted future into a dense grid, make the grid differentiable, and let it bend the samples while they are being generated. It is a clean example of combining a **learned prior** with an **explicit cost**, and the paper measures the combination honestly: it ablates the guidance type, the cost weighting, the pooling rule, and when and how hard to push.

For parking the paper is interesting for two reasons. First, a learned committed trajectory distribution framework (IROS 2023) uses the same pairing of "learned distribution plus explicit cost", but with the roles reversed, which makes the comparison instructive. Second, a parking garage is naturally a grid problem: the static layout comes from a map, the moving cars and pedestrians from tracking. A recipe for turning such a grid into gradients is directly reusable.

## Before you read

- **Diffusion planner at inference time.** Start from pure noise in the shape of a trajectory (here 31 poses). A trained network looks at the noisy trajectory and the scene and estimates how to make it a little cleaner. Repeat for a fixed number of steps (ten here). Early steps decide the coarse shape, for example "pass on the left"; late steps polish the details. Because it is trained on logged human driving, its samples look human.
- **Score and guidance.** The direction "make this sample more likely under the learned distribution" is called the **score**, written ∇ log p(x). Guidance adds a second direction at sampling time: the downhill gradient of a cost, −λ∇E(x). The network is not retrained; only the sampling step changes. This trick is known as classifier or energy guidance.
- **DPM-Solver.** Diffusion sampling can be written as solving an ordinary differential equation from noise to data. DPM-Solver is a solver designed for exactly this equation, good enough to produce a clean sample in about ten steps instead of hundreds.
- **Occupancy grid.** A bird's-eye-view (BEV) image around the car in which each cell holds the probability that something occupies it. A stack of such grids, one per future time step, says where things are likely to be and *when*. Unlike a list of predicted trajectories, it keeps the uncertainty: a pedestrian who might cross shows up as a soft blob, not as a single line.
- **Differentiable grid lookup.** A trajectory point has continuous coordinates, while a grid has cells. Bilinear interpolation reads the grid between cell centers, and the interpolated value changes smoothly as the point moves. That is what makes a gradient of "cost under the car" with respect to the trajectory possible.
- **nuPlan scores.** nuPlan replays real driving scenarios in closed loop: the planner's output is tracked by a controller, the car moves, and the planner is called again. The composite score runs from 0 to 100. Hard failures (an at-fault collision, leaving the drivable area, driving against traffic, making no progress) multiply the score down, and softer metrics (progress along the expert's route, time-to-collision, speed limit, comfort) are averaged in. **NR** (non-reactive) means the other agents replay their logs. **R** (reactive) means they react to the ego car. "Refinement" (+ref.) is a rule-based module that scores and corrects a learned trajectory afterwards.

## The problem

Diffusion planners need some form of guidance to be safe in closed loop. The existing options all have a weak point.

| Approach | How it works | Where it fails |
|---|---|---|
| No guidance | Trust the learned prior | Human demonstrations are imperfect, and samples can cut into other cars |
| Sparse geometric guidance (Diffusion Planner, CoBL-Diffusion, SafeFlow) | One energy term per neighbor (distance to its predicted path) or per lane boundary, or a control barrier function | Sees only the listed objects, each with one deterministic future. Reacts late and abruptly |
| Post-hoc refinement (PDM-style scorer, optimizer) | A rule-based scorer or optimizer fixes the sample afterwards | Hand-tuned rules return, and the result can leave the human-like distribution |
| Occupancy grids with tree search (HYPE, TPP) | Use the grid to refine discretely | Not differentiable, so it cannot guide denoising |
| Cost maps from depth (NaviDiffusor) | One static local cost map from a depth image | No time dimension, so moving agents are not handled |

The paper also points out that earlier work on guidance (it names Diffusion Planner) showed its effect mostly in hand-picked qualitative scenes, without a systematic closed-loop ablation on a large benchmark.

What is missing is a guidance signal that is **dense** (covers every cell, not a list of objects), **probabilistic** (keeps the uncertainty of the future) and **time-aligned** (asks "occupied at what time?").

![Figure 1. Three ways to steer a diffusion planner. (a) No guidance: the samples (left) rely on the learned prior alone, and the outputs (right) fail on safety and progress. (b) Sparse guidance: orange arrows push away from individual obstacles, giving a kinked path. (c) G2DP: a dense cost field (red = high cost around the two cars) with a gradient at every point steers the samples into safe, route-aligned regions. (From the paper.)](fig1.jpg)

Figure 1 shows the contrast on one toy scene with two parked cars. In (a) some samples run into the car ahead. In (b) the arrows only exist next to each obstacle, so the trajectory is corrected late and gets a kink. In (c) the whole lane has a small gradient everywhere, so the trajectory bends early and smoothly.

## Key idea

Reweight the planner's distribution with a cost:

`p*(x) ∝ p(x) · exp(−λ · E(x))`

Here p(x) is what the diffusion model learned, E(x) is the cost of trajectory x read from a **spatio-temporal cost volume**, and λ sets how much the cost counts. In words: keep the trajectories a human would drive, and make the costly ones exponentially less likely. Taking the gradient of the logarithm gives the update used in practice: the usual denoising direction plus −λ∇E.

The cost volume is the new part. It is a stack of 30 grids, one per future 0.1 s, each saying "how bad is it to be here at this moment": mostly the predicted probability that another road user is there, plus a small term that prefers cells ahead along the route. The car's footprint is laid on the grid at each future time, and the trajectory's cost is the sum over time of how much high-cost area the footprint covers.

**An analogy.** Picture the trajectory as a string of beads lying on a landscape, where each bead has its own landscape for its own moment in time. Hills are cells likely to be occupied at that moment. A gentle valley runs along the route ahead. Guidance lets the beads roll downhill a little, right before the string is frozen.

| | Sparse guidance | Grid guidance (this paper) |
|---|---|---|
| What it looks at | A list of neighbors | Every cell around the car |
| The future of others | One trajectory each | A probability per cell and time |
| Route progress | Separate term or none | Blended into the same grid |
| Comfort on Test14-hard | Drops by 10.13 points | Drops by 1.46 points |

## How it works

```flow
1. Encode the scene | Neighbors (2 s history), static objects, lanes and the route become context tokens.
2. Generate with a DiT | A Diffusion Transformer and a 10-step DPM-Solver turn noise into a 3 s ego trajectory.
3. Predict occupancy | A frozen U-Net turns a 2 s BEV raster history into 30 future occupancy grids.
4. Fuse with the route | Each grid is mixed with a route-progress map, 95% occupancy and 5% route.
5. Score the footprint | At each future time, read the cost under the car's rectangle and average the 15 highest cells; the sum over time is E.
6. Push downhill | In denoising steps 8–9 only, add −λ∇E with λ = 0.5 to the solver update.
7. Track it | The final trajectory goes to an LQR controller in the nuPlan simulator.
```

![Figure 2. The whole architecture. Left: the scene and its inputs. Top middle: the DiT decoder that denoises the ego trajectory. Bottom middle: the occupancy network (a U-Net) that predicts a stack of future grids. Right: the grid-based steering block, whose gradient −λ∇E flows back into the next sampling step (dashed line). Far right: the final trajectory. The two halves are enlarged below. (From the paper.)](fig2.jpg)

Figure 2 has two parallel branches that meet only at inference time. The top branch is an ordinary diffusion planner. The bottom branch is an ordinary occupancy predictor. The right block is the paper's contribution: it reads the occupancy branch's output at the coordinates of the trajectory being denoised and turns it into a correction.

### Step 1: Encode the scene

The planner sees the scene as vectors, not as an image. Following Diffusion Planner, past neighbor states, static objects (cones, barriers and so on) and lane segments go through dedicated encoders that fuse them into a set of **scene context tokens** S. Each token summarizes one agent or one piece of map geometry.

How much history goes in matters. The default G2DP gives the planner 2 s of neighbor history and only the current ego state (no ego history). A variant, **G2DP†**, removes all histories and uses only the current ego and neighbor states. The paper reports both, and G2DP† turns out to be better in reactive simulation (Step 7 and Results).

The navigation route is encoded separately and is used as a global condition in Step 2.

### Step 2: Generate with a DiT

![Figure 2, left half enlarged. Top: the trajectory denoising DiT decoder. The noisy trajectory x_t and the navigation route enter a tokenizer; each of the N blocks applies adaLN (conditioned on the diffusion step t), self-attention over the trajectory tokens, an MLP, cross-attention to the encoded scene, and another MLP. The output x_{t−1} is the next, slightly cleaner trajectory. Bottom: the occupancy network, a rasterizer followed by a U-Net that outputs a stack of occupancy grids (red blobs are likely occupied cells). (From the paper.)](fig9.jpg)

**What is generated.** The ego trajectory over T_fut = 30 future steps (3 s at 10 Hz), plus the current state. Each state is (x_τ, y_τ, cos θ_τ, sin θ_τ): position and heading, with the heading written as cosine and sine so that it has no jump at ±180°. Stacked, the trajectory is a 31 × 4 array x. Here τ is the time index along the trajectory, and t (below) is the denoising step. The paper keeps these two indices separate, and so will we.

**The forward process (training).** The paper uses a variance-preserving diffusion process. In the standard form this means

`x_t = α_t · x_0 + σ_t · ε`,  with α_t² + σ_t² = 1 and ε ~ N(0, I)

In words: the noisy trajectory at step t is a blend of the clean trajectory x_0 and Gaussian noise ε, and the blend moves from "all trajectory" to "all noise" as t grows. During training a random t is drawn, x_t is built this way, and the DiT is trained with an MSE loss to predict the denoising target. The paper does not say whether that target is the noise ε or the clean trajectory x_0.

**The network.** The upper half of the enlarged Figure 2 shows the Diffusion Transformer (DiT). The noisy trajectory is projected into a latent embedding and tagged with an agent-type token that marks it as the ego car. The diffusion step t is embedded and combined with the encoded navigation route. Each DiT block then does:

- **adaLN** (adaptive layer normalization): the normalization's scale and shift are computed from the step-and-route vector, so the same weights behave differently at noisy and nearly clean steps;
- **self-attention** among the trajectory tokens, so each future pose can look at the others and keep the trajectory smooth;
- **cross-attention** from the trajectory tokens to the scene tokens S, so each pose can look at the agents and lanes around it;
- MLPs between them.

**Sampling.** At inference the current ego state is concatenated with Gaussian noise for the 30 future states, and the reverse process is solved with a 10-step DPM-Solver. After every step a **constraint corrector** overwrites the first state with the true current ego state, so the trajectory always starts where the car is. Neighbor trajectories are only conditions; they are never generated. The output is a single trajectory x̂_0.

The DiT is trained on the nuPlan 1M training split, following Diffusion Planner. Without Step 6 this branch is essentially Diffusion Planner for the ego car only.

### Step 3: Predict occupancy

The lower half of the enlarged Figure 2 is the second branch, a lightweight U-Net.

**Input.** Everything is rasterized in an ego-centered BEV frame of 400 × 400 cells at 0.25 m per cell, so the grid covers 100 m × 100 m. Two tensors go in:

- the dynamic history P with shape C_dyn × T_hist × H × W: the footprints of all agents over the last T_hist = 2 s;
- the static map M with shape C_stat × H × W: lane geometry, lane directions, drivable area and lane markings.

**Output.** O with shape T_occ × H × W, where T_occ = 30 grids at 10 Hz, one for each future 0.1 s up to 3.0 s. Each cell O_τ(u, v) is in [0, 1]: the probability that cell (u, v) is occupied at future time τ.

**Training.** The U-Net is trained offline with a **focal loss** against rasterized future occupancy labels and then frozen. Focal loss is cross-entropy that down-weights cells the network already gets right. It matters here because almost every cell is empty: with plain cross-entropy the network could score well by predicting "empty" everywhere. The U-Net and the DiT are trained separately and coupled only at inference.

Why a separate network instead of reusing the planner's scene tokens? The paper's argument is division of labor: the diffusion model specializes in generating trajectories, and the grid predictor specializes in spatial risk aggregated over time. A practical bonus (our reading) is that either part can be retrained or replaced without touching the other.

### Step 4: Fuse with the route

Occupancy alone says where not to go. It does not say where to go, and a planner that only avoids cost can learn that standing still is safest. So the route is turned into a grid too.

The route polyline is rasterized into the same ego-centered grid, and a **distance transform** gives each cell its distance to the route centerline. From this the paper builds a route desirability map R(u, v) that assigns lower cost to cells close to the route and ahead along the route direction. It does not give the exact formula.

For each future time τ the two are blended (Eq. 1):

`ψ_τ(u, v) = γ · O_τ(u, v) + (1 − γ) · R(u, v)`

- ψ_τ is the fused cost grid for future time τ;
- O_τ is the predicted occupancy for that time;
- R is the route map (the same for every τ);
- γ ∈ [0, 1] is the occupancy weight, fixed to **γ = 0.95** on all benchmarks.

In words: mostly "will this cell be occupied at time τ?", plus a small pull toward the route. The 30 grids together form the cost volume C = {ψ_1, …, ψ_30}. A tiny example of what γ = 0.95 does is in the worked example below; the sweep over γ is in Figure 6.

### Step 5: Score the footprint

![Figure 2, right half enlarged. Bottom: differentiable grid sampling. The ego car (blue) and its noisy trajectory (white dots) sit on the cost field; the yellow arrows are the gradient field, pointing away from the two red high-cost regions. Middle: the sampled costs give a trajectory cost. Top: the resulting guidance gradients (orange arrows) on two slices of the planning horizon. The term −λ_t∇E is fed back to the DiT (dashed line, top left). Right: the final trajectory x̂_0 (solid blue) compared with the unguided one (dashed green), which heads toward the car ahead. (From the paper.)](fig10.jpg)

Now the cost volume has to become a single number E(x) for a whole trajectory, and that number has to be differentiable. The bottom of the enlarged Figure 2 (right half) is this step.

**Per time step.** For each future time τ:

1. Place the car's oriented rectangle K_θτ at the pose (x_τ, y_τ, θ_τ).
2. Sample ψ_τ bilinearly at the cells inside that rectangle. This gives a set of values V_τ. At 0.25 m per cell the footprint covers about 190 cells (190 × 0.0625 m² ≈ 11.9 m², roughly a 5 m × 2.4 m car; our arithmetic).
3. Keep the K largest values and average them (Eq. 2):

`c(τ) = (1/K) · Σ_{v ∈ Ω_K} v`

Here Ω_K is the set of the K largest values in V_τ, and **K = 15**, about the top 8% of the footprint.

**Why top-K?** There are two obvious alternatives and both fail. A single point at the car's center ignores that a car is 5 m long. Averaging over all 190 cells lets the free space under most of the car dilute a real overlap at one corner. Taking the maximum reacts to a single noisy pixel in the prediction. The top-15 mean sits in between: a real overlap of a dozen cells dominates it, a single bad pixel does not. The worked example puts numbers on this, and Table VI tests it.

**Over the horizon.** The per-step costs are summed into the trajectory's energy (Eq. 3):

`E(x) = Σ_{τ=1}^{T} c(τ)`,  with T = T_occ = T_fut = 30

Summing over the whole horizon is what makes the guidance anticipatory. A pose 2.5 s ahead that enters a cell predicted to be occupied at 2.5 s adds cost now, so the correction starts before the conflict, not when it arrives.

**Where the gradient comes from.** Every operation above is differentiable almost everywhere. Bilinear interpolation gives the slope of the cost as the pose moves (a toy example: two neighboring cells 0.25 m apart hold 0.2 and 0.8, so the interpolated cost rises by 0.6 / 0.25 = 2.4 per meter in that direction; our numbers). The rectangle's corners depend on cos θ_τ and sin θ_τ, so rotating the car also changes which cells it covers, and the heading receives a gradient too. Top-K works like max-pooling: only the 15 selected cells pass gradient back, so the push comes from where the footprint overlaps the worst cells.

### Step 6: Push downhill

This is classifier guidance applied with the cost volume. Given the current noisy trajectory x_t, the learned distribution is treated as a prior and reweighted with the energy (Eq. 4):

`p*_t(x_t | S, C) ∝ p_t(x_t | S) · exp(−λ_t · E(x_t; C))`

- p_t(x_t | S) is the distribution the DiT has learned at step t, given the scene tokens S;
- E(x_t; C) is the energy from Step 5, evaluated on the noisy trajectory itself against the cost volume C;
- λ_t is the guidance scale at step t;
- p*_t is the target distribution: human-like and low-cost at the same time.

A numeric feel for Eq. 4 (toy numbers, not from the paper): two candidate trajectories are equally likely under the prior, with energies 2 and 6. With λ = 0.5 their probability ratio becomes exp(−1) / exp(−3) = e² ≈ 7.4 in favor of the cheaper one. With λ = 1.5 it becomes e⁶ ≈ 403, so the cost overwhelms whatever the prior knew. That is the intuition behind the λ sweep in Figure 7.

Taking the gradient of the logarithm of Eq. 4 gives the guided score (Eq. 5):

`∇_{x_t} log p*_t = ∇_{x_t} log p_t − λ_t · ∇_{x_t} E(x_t; C)`

In words: the direction the solver follows is the model's usual "make it more human" direction plus a "make it cheaper" direction. The paper says the term −λ_t∇E is injected into the DPM-Solver as an energy-based correction; it does not print the solver-level formula. In the usual implementation of classifier guidance, the network's noise estimate ε̂ is related to the score by ∇ log p_t ≈ −ε̂ / σ_t, so adding −λ_t∇E to the score is the same as shifting ε̂ by σ_t·λ_t·∇E before the solver step (our description of the standard recipe, not the paper's text).

**When to push.** Only in the late steps: **steps 8 and 9 of the 10** DPM-Solver steps, with **λ_t = 0.5**. The paper's reason is that early steps establish the macroscopic topology of the trajectory, such as which side of an obstacle to pass, and injecting gradients then disrupts the model's behavioral intent. A second reason (our reading) is that E is evaluated on the noisy x_t. Early on x_t is mostly noise, so the footprint lands on essentially random cells and the gradient carries little information. By step 8 the trajectory is nearly clean and the lookup means something. Figure 7 tests both the window and the scale.

A side effect of the late window is cost. Only two of ten steps need the footprint sampling and a backward pass through it; the U-Net runs once per planning cycle regardless of the number of steps. The paper calls the overhead minimal but reports no timing.

### Step 7: Track it

The guided sample x̂_0 is the planner's output: one 3 s trajectory. In all experiments it is followed by an LQR controller inside the nuPlan simulator, in both non-reactive and reactive modes. There is no rule-based post-processing unless a result is explicitly marked "+ref.".

For the comparison with hybrid planners the authors also bolt on the nuPlan-tuned refinement module used by earlier work. This lets them ask a second question: how much does a rule-based fixer still add on top of grid guidance?

## Worked example

**Part 1. Why top-K pooling, and what γ = 0.95 does.** Toy numbers for illustration, not from the paper. The footprint covers 190 cells. Compare two situations: (A) the car really overlaps a predicted vehicle in 12 cells with cost 0.9, and (B) free road with one noisy pixel of 0.9. All other cells cost 0.05.

| Pooling | (A) Real overlap | (B) One noisy pixel | Can it tell them apart? |
|---|---|---|---|
| Mean of 190 cells | 0.10 | 0.05 | Barely |
| Maximum | 0.90 | 0.90 | No |
| Mean of top 15 | 0.73 | 0.11 | Yes |

The arithmetic for the last row: in (A) the top 15 are the 12 overlapping cells plus 3 ordinary ones, (12 × 0.9 + 3 × 0.05) / 15 = 0.73. In (B) they are the noisy pixel plus 14 ordinary cells, (0.9 + 14 × 0.05) / 15 ≈ 0.11.

The same kind of arithmetic explains γ = 0.95. An occupied cell (O = 0.9) costs 0.86 to 0.90 whatever the route says. Between two free cells (O = 0.02), one on the route (R = 0.1) costs 0.024 and one far off it (R = 0.8) costs 0.059. The route term only breaks ties among free cells, which is the intended role. If γ were 0.2 instead, the occupied on-route cell would cost 0.2 × 0.9 + 0.8 × 0.1 = 0.26 and the free off-route cell 0.2 × 0.02 + 0.8 × 0.8 = 0.64: the planner would prefer driving into the car on the route over leaving the route. Figure 6 shows this failure in the real system.

**Part 2. One denoising step from the paper.** Figure 5 shows the guidance at denoising step 9, the last one, on four slices of the cost volume.

![Figure 5. Guidance at denoising step t = 9. Each panel is the cost grid ψ_τ for one future time: τ = 7, 14, 21, 28, that is 0.7 s to 2.8 s ahead. Red blobs are cells likely to be occupied then. The row of white dots is the trajectory being denoised, and the orange arrow shows the guidance gradient at the trajectory point for that panel's time. (From the paper.)](fig3.jpg)

| Panel | Which trajectory point | What the gradient does |
|---|---|---|
| τ = 7 (0.7 s ahead) | An early point, near the car | Points away from the large red region above the path |
| τ = 14 and 21 | Points in the middle | Same direction, checked against where the red region is at those times |
| τ = 28 (2.8 s ahead) | The far end | Still pushed to the same side. The red region has shifted and grown by then |

The key point is the time alignment. The point for 2.8 s ahead is never compared with where the other car is now, only with where it is predicted to be at 2.8 s. Notice also that the red region grows with τ (read off the figure): the further ahead the prediction, the more spread out the occupancy, so the far end of the trajectory is pushed by a wider, softer hill. The color bar in this figure runs from about 34 to 52, so the plotted cost is on a rescaled unit that the paper does not explain.

**Part 3. The same backbone, with and without the grid.** Figure 4 shows what this does in closed loop. The same backbone runs twice from identical initial conditions, with and without the grid.

![Figure 4. Five closed-loop comparisons. Boxes are the final ego poses and the curves are the driven paths: solid blue with guidance, dashed green without. In several panels the unguided run ends on top of or right against another vehicle (black), while the guided run either swerves around it or stops short of it. (From the paper.)](fig4.jpg)

Read two panels as small stories (our reading of the figure). In the first panel both runs start at the bottom, next to a black vehicle. The unguided run (green) goes straight up the lane and stops. The guided run (blue) bends out, comes back, and ends further up the road, ahead of where green stopped. In the second panel the unguided run ends overlapping the black car ahead, while the guided run ends just behind it. The paper's summary is that guided runs stay kinematically smooth, steer away from conflict zones, and are not overly conservative: they keep progressing and stay in their lanes.

## Results

**Setup.** All tests run in the nuPlan simulator with an LQR tracking controller, in non-reactive (NR) and reactive (R) modes. The nuPlan splits are Val14 (about 1,100 scenarios), Test14-random and Test14-hard (curated difficult scenarios), covering 14 scenario types. The same nuPlan-trained model is then tested zero-shot, with no retraining and no retuning, on interPlan (335 handcrafted, highly interactive and adversarial scenarios) and DeepScenario (a drone-recorded urban dataset converted to nuPlan format; 411 feasible scenarios after removing initial collisions and off-road starts).

**Baselines.** Rule-based: IDM (a car-following model) and PDM-Closed (the nuPlan challenge winner). Learned: PlanTF, PLUTO, GameFormer, Flow Planner and Diffusion Planner. Diffusion Planner shares G2DP's generative pipeline, so it is the cleanest "without grid guidance" reference. An asterisk (*) means a method's own refinement was removed.

**nuPlan, learned planners without refinement (Table I, lower block).** Each cell is NR / R.

| Planner | Val14 | Test14-hard | Test14-random |
|---|---|---|---|
| PDM-Open | 53.53 / 54.24 | 33.51 / 35.83 | 52.81 / 57.23 |
| GameFormer* | 13.32 / 8.69 | 7.08 / 6.69 | 11.36 / 9.31 |
| PlanTF | 84.27 / 76.95 | 69.70 / 61.61 | 85.62 / 79.58 |
| PLUTO* | 88.89 / 78.11 | 70.03 / 59.74 | 89.90 / 78.62 |
| Diffusion Planner | 89.87 / 82.80 | 75.99 / 69.22 | 89.19 / 82.93 |
| Flow Planner | 90.43 / 83.31 | 76.47 / 70.42 | 89.88 / 82.93 |
| **G2DP** | **92.26** / 83.91 | **80.05** / 73.91 | **91.58** / 85.26 |
| **G2DP†** | 91.08 / **86.67** | 78.77 / **77.61** | 88.54 / **88.42** |

**nuPlan, rule-based and hybrid planners (Table I, upper block).** Each cell is NR / R.

| Planner | Val14 | Test14-hard | Test14-random |
|---|---|---|---|
| Expert log-replay | 93.53 / 80.32 | 85.96 / 68.80 | 94.03 / 75.86 |
| IDM | 75.60 / 77.33 | 56.15 / 62.26 | 70.39 / 74.42 |
| PDM-Closed | 92.84 / 92.12 | 65.08 / 75.19 | 90.05 / 91.63 |
| PDM-Hybrid | 92.77 / 92.11 | 65.99 / 76.07 | 90.10 / 91.28 |
| GameFormer | 79.94 / 79.78 | 68.70 / 67.05 | 83.88 / 82.05 |
| PLUTO | 92.88 / 92.06 | 80.08 / 76.88 | 92.23 / 90.29 |
| Diffusion Planner +ref. | 94.26 / 92.90 | 78.87 / **82.00** | **94.80** / 91.75 |
| Flow Planner +ref. | **94.31** / 92.38 | 78.64 / 80.25 | 94.79 / 92.40 |
| G2DP† +ref. | 94.04 / **92.92** | **80.76** / 81.74 | 94.67 / **92.63** |

**What refinement adds (Test14-hard, R)**

| Planner | Without | With | Gain |
|---|---|---|---|
| Diffusion Planner | 69.22 | 82.00 | +12.78 |
| Flow Planner | 70.42 | 80.25 | +9.83 |
| G2DP† | 77.61 | 81.74 | +4.13 |

How to read the nuPlan numbers:

- **The headline +7.2** is G2DP† against Flow Planner on Test14-hard R (77.61 vs 70.42). Against Diffusion Planner, the unguided base, it is +8.4.
- **Bold in the first table means best among learned planners without refinement.** The rule-based PDM-Closed still leads on Val14 R (92.12 vs 86.67) and Test14-random R (91.63 vs 88.42). On the hard split, though, PDM-Closed's NR score (65.08) is far below G2DP's (80.05).
- **History hurts in reactive mode.** G2DP† (no histories) beats G2DP by 3.7 points on Test14-hard R but loses on NR. The paper's explanation is that removing histories eliminates temporal correlations; our reading is the familiar shortcut problem, where a model that sees the past learns to extrapolate it instead of reacting to the scene.
- **With refinement everyone converges** to 80–82 on Test14-hard R. But G2DP† gains only 4 points from it, while Diffusion Planner gains almost 13. The guidance already does much of what the rules would do. The paper words it as a "substantially reduced dependency" on post-hoc refinement.
- **Beating the expert.** On Test14-hard R, log-replay scores 68.80 because the replayed human does not react to the reactive agents. Several planners exceed it; this is a property of the metric, not proof of superhuman driving.

**interPlan, zero-shot (Table II).** Each subset name is from the paper.

| Planner | Overall | Nudge around / High traffic / Jaywalk |
|---|---|---|
| PlanTF | 47.70 | 49.40 / 58.85 / 33.94 |
| PLUTO (w/o refine.) | 58.47 | 71.56 / 67.25 / 25.48 |
| Diffusion Planner | 52.90 | 60.48 / 49.71 / 26.20 |
| Flow Planner | 61.82 | **72.96** / 67.21 / 43.57 |
| G2DP | 61.74 | 66.71 / 67.30 / **51.12** |
| G2DP† | **62.55** | 72.47 / **68.25** / 45.27 |

**interPlan metric breakdown (Table III).** Change against Diffusion Planner in parentheses.

| Metric | Diffusion Planner | G2DP | G2DP† |
|---|---|---|---|
| Score | 52.90 | 61.74 (+8.84) | 62.55 (+9.65) |
| Drivable area | 89.85 | 91.94 (+2.09) | 93.73 (+3.88) |
| Driving direction | 99.10 | 97.91 (−1.19) | 99.25 (+0.15) |
| Comfort | 53.43 | 53.10 (−0.33) | 58.21 (+4.78) |
| Progress | 94.63 | 93.73 (−0.90) | 94.43 (−0.20) |
| Along expert route | 55.17 | 55.96 (+0.79) | 55.21 (+0.04) |
| Collision avoidance | 84.78 | 92.84 (+8.06) | 94.93 (+10.15) |
| Speed limit | 98.52 | 98.35 (−0.17) | 98.21 (−0.31) |
| TTC | 83.58 | 93.13 (+9.55) | 94.33 (+10.75) |

**DeepScenario, zero-shot, NR (Table IV).** The paper focuses on safety and progress metrics, because rule annotations are limited in this converted data. Split in two for width.

| Metric | PDM-Closed | Diffusion Planner | G2DP |
|---|---|---|---|
| Drivable area | 69.39 | 49.24 | 68.48 |
| Driving direction | **92.21** | 87.55 | 89.54 |
| Progress | 68.90 | 64.42 | **74.88** |
| Along expert route | 46.00 | 47.52 | **54.36** |
| Collision avoidance | 80.04 | 70.34 | **81.33** |
| TTC | 64.74 | 60.05 | **66.72** |

| Metric | Expert log | PlanTF | PLUTO* |
|---|---|---|---|
| Drivable area | 100.00 | 62.34 | **70.31** |
| Driving direction | 96.71 | 86.63 | 88.60 |
| Progress | 100.00 | 48.81 | 43.97 |
| Along expert route | 99.44 | 31.51 | 37.70 |
| Collision avoidance | 100.00 | 73.85 | 73.51 |
| TTC | 79.56 | 57.06 | 58.64 |

How to read the zero-shot numbers:

- **The safety gain is real and large against the unguided base.** On interPlan, collision avoidance 84.78 → 94.93 and time-to-collision 83.58 → 94.33 (G2DP†). On DeepScenario, collision avoidance 70.34 → 81.33 and progress 64.42 → 74.88 (G2DP), the "+11.0" and "+10.5" in the text.
- **Safety is not bought with timidity.** Progress on interPlan barely changes (−0.20 to −0.90), and on DeepScenario it goes up by 10.5 points.
- **Against the strongest learned baseline, interPlan is close.** Overall, G2DP† and Flow Planner differ by 0.73 (62.55 vs 61.82), and the default G2DP is slightly below Flow Planner (61.74). The paper says G2DP† "dominates the highly interactive subsets"; in Table II it wins High traffic but Flow Planner wins Nudge around (72.96 vs 72.47), and the best Jaywalk score belongs to G2DP, not G2DP†.
- **DeepScenario drivable area.** G2DP stays on the drivable area much better than Diffusion Planner (68.48 vs 49.24, a gap the text does not highlight), but PLUTO* is slightly higher (70.31). All planners are far below the expert's 100, a sign of how different drone-recorded city traffic is from nuPlan.

**Qualitative comparisons (Figure 3).** The paper shows two non-reactive rollouts with four planners: G2DP in blue, PlanTF in orange, PLUTO* in pink and Diffusion Planner in red.

![Figure 3, left half. Early frames of two scenarios. Top row, Scenario 1 (DeepScenario, a street with many pedestrians, dark blue squares, and cyclists, cyan): at t = 1 s and 5 s. Bottom row, Scenario 2 (nuPlan, a curved road with a stopped vehicle, gray, ahead): at t = 1 s and 3 s. Already at 3 s the blue G2DP box has moved into the other lane while the others stay behind. (From the paper.)](fig7.jpg)

![Figure 3, right half. Later frames. Top row, Scenario 1 at t = 10 s and 15 s: blue G2DP and red Diffusion Planner are at the front, swapping the lead; pink PLUTO* is next to the gray neighbor vehicle. Bottom row, Scenario 2 at t = 6 s and 9 s: blue has passed the stopped gray vehicle and continues around the curve, while the red, pink and orange boxes are queued behind it. (From the paper.)](fig8.jpg)

In Scenario 2 the order of events is clear from the frames (our reading of the figure): by 3 s G2DP has changed lanes, by 6 s it is alongside the stopped car, and by 9 s it is around the curve; the three baselines are still stuck behind the stopped car at 9 s. The paper's caption: only G2DP makes a timely lane change and safely overtakes the stopped vehicle. In Scenario 1 the caption says only G2DP keeps efficient progress without collisions among dense pedestrians; from the frames we can see that it and Diffusion Planner make the most progress, but the collisions themselves are hard to see at this size, so we take the caption's word for them.

**Ablation 1: guidance type (Table V, Test14-hard NR, same backbone).** "Sparse" is instance-level distance guidance as in Diffusion Planner, here even given the true future of every neighbor from the log (oracle).

| Metric | None | Sparse (oracle) | Grid (G2DP) |
|---|---|---|---|
| Score | 76.70 | 74.74 (−1.96) | **80.05 (+3.35)** |
| Drivable area | 93.75 | 93.48 (−0.27) | 94.85 (+1.10) |
| Driving direction | 98.34 | 97.79 (−0.55) | 98.90 (+0.56) |
| Comfort | 93.38 | 83.25 (−10.13) | 91.92 (−1.46) |
| Progress | 97.52 | 97.79 (+0.27) | 98.90 (+1.38) |
| Along expert route | 87.90 | 87.84 (−0.06) | 90.18 (+2.28) |
| Collision avoidance | 89.24 | 89.88 (+0.64) | 92.83 (+3.59) |
| Speed limit | 96.07 | 96.12 (+0.05) | 96.00 (−0.07) |
| TTC | 80.88 | 81.14 (+0.26) | 85.82 (+4.94) |

**Ablation 2: footprint pooling (Table VI).** Score, NR.

| Pooling | Val14 | Test14-hard |
|---|---|---|
| Average | 86.33 | 77.07 |
| Max | 90.58 | 76.84 |
| Top-5 | 90.71 | 77.73 |
| Top-10 | 91.25 | 79.88 |
| **Top-15** | **92.26** | **80.05** |
| Top-20 | 91.68 | 78.71 |

**Ablation 3: guidance scale and window (Figure 7, Test14-hard R).** Scores for λ = 0.2 / 0.5 / 0.8 / 1.0 / 1.5:

| Window (steps) | Score at λ = 0.2 / 0.5 / 0.8 / 1.0 / 1.5 |
|---|---|
| 9 | 76.23 / 77.19 / 76.03 / 76.91 / 74.90 |
| 8–9 | 76.99 / **77.61** / 76.58 / 76.92 / 75.65 |
| 7–9 | 75.70 / 77.10 / 75.34 / 77.13 / 74.61 |
| 6–9 | 75.62 / 76.48 / 76.96 / 76.21 / 73.87 |

![Figure 7. Test14-hard reactive score for every combination of guidance scale λ (horizontal) and guidance window (vertical). The black box marks the chosen setting, steps 8–9 with λ = 0.5 (77.61). The right-most column (λ = 1.5) is the weakest, and the lowest cell (73.87) combines strong and early guidance. (From the paper.)](fig5.jpg)

**Ablation 4: occupancy weight γ (Figure 6, G2DP† on Test14-hard).**

![Figure 6. Test14-hard score of G2DP† against the occupancy weight γ, non-reactive (yellow) and reactive (blue). Horizontal lines are the unguided Diffusion Planner. The red dashed line marks γ = 0.95. With γ = 0.2 both curves fall below the unguided lines. (From the paper.)](fig6.jpg)

How to read the ablations:

- **Sparse guidance is worse than none**, even when it is given the true future of every neighbor. Collision avoidance barely moves (+0.64) and comfort falls by 10 points. The paper reads this as late, abrupt maneuvers. Grid guidance raises collision avoidance by 3.59 and TTC by 4.94 while costing only 1.46 in comfort.
- **The "None" row is not Diffusion Planner.** It scores 76.70 on Test14-hard NR, while Diffusion Planner in Table I scores 75.99. It is the authors' own backbone without guidance, which explains the small gap.
- **Pooling matters more than it looks.** Averaging costs 6 points on Val14 (86.33 vs 92.26). Max is no better than average on Test14-hard (76.84). Top-15 is best on both splits, and Top-20 already drops, so the optimum is narrow in K.
- **Scale and window.** The best cell is steps 8–9 with λ = 0.5. Strong guidance (λ = 1.5) is the worst setting in every window, and with early guidance (steps 6–9) it drops to 73.87. Small guidance (λ = 0.2) gives weaker gains. The whole table spans under 4 points, and several cells are within about half a point of the best (77.13, 77.19, 77.10), so the optimum is not sharp.
- **Occupancy weight.** Performance peaks at γ = 0.95. With γ = 1.0, no route term, the car brakes too much and is rear-ended more often in non-reactive mode. With γ = 0.2 the guided planner is worse than the unguided one: about 66 NR and 62 R against the unguided 75.99 and 69.22 (read off the plot). A badly weighted cost does real harm.

## Limitations

- **Occupancy is not ego-conditioned** (our reading). The U-Net predicts where others will be without knowing what the ego car will do. A car that would yield to us still looks like an obstacle, and a car that will react to us is predicted as if we were not there.
- **Local correction only.** Two late steps adjust a trajectory. They do not switch it to the other side of an obstacle, and the planner outputs a single sample, so a wrong early choice stays.
- **No hard guarantee.** The gradient lowers cost. It does not enforce a clearance, and nothing checks kinematic feasibility after the push.
- **Tuned on the test splits.** γ (Figure 6), K (Table VI) and λ with the window (Figure 7) were all chosen by sweeping on Test14-hard (and Val14), which is also where the headline number comes from. The zero-shot benchmarks are cleaner evidence for that reason. The authors themselves list guidance-schedule tuning as a limitation.
- **Simplified footprint**, a rectangle, also named by the authors. The horizon is a short 3 s.
- **Unspecified pieces.** The exact route map R, the U-Net channel counts, the DiT's prediction target and the solver-level form of the guidance update are not given. It is also not stated whether G2DP† removes the 2 s raster history from the U-Net or only from the planner's input.
- **No runtime numbers.** The paper says the overhead is "minimal" but reports no timing for the U-Net or the gradient steps. There is no real-vehicle test.
- **Dependence on the occupancy network** is not analyzed: no experiment shows what happens when its predictions are wrong or delayed.

## Questions you might have

**Q. Why push only in the last two of ten steps? Wouldn't earlier guidance avoid more collisions?**
The paper's argument is that early steps decide the coarse shape (left or right of an obstacle) and gradients there fight the model's intent. Figure 7 backs it: extending the window to steps 6–9 is never the best row, and with strong guidance it gives the worst score (73.87). There is also a mechanical reason: the energy is evaluated on the noisy trajectory x_t, which early on is mostly noise, so its footprint lookup is close to meaningless. The price is that guidance cannot change the topology of a bad sample.

**Q. How is this different from the guidance Diffusion Planner already has?**
Diffusion Planner's guidance is built from distances to individual objects and lane polylines: one term per instance, each with one future. G2DP replaces this with one dense, probabilistic, time-indexed grid. Table V compares the two on the same backbone: sparse guidance with oracle futures lowers the score by 1.96 and comfort by 10.13, while grid guidance raises the score by 3.35 and costs 1.46 in comfort.

**Q. Why not just draw many samples and keep the one with the lowest cost?**
That would be a natural baseline, and the paper does not test it. Our reading: best-of-N needs N full denoising runs and only helps if one of the N samples is already good, while gradient guidance repairs a single sample. On the other hand, best-of-N never pushes a trajectory off the learned distribution. For a learned sampler inside a sampling-based planner, reweighting by exp(−λE) is the more natural fit (see Practical lens).

**Q. What happens if the occupancy prediction is wrong?**
The paper has no experiment on this. The guidance only reads the grid, so a missed pedestrian produces no push at all, and a phantom blob pushes the car away from free space. Top-K pooling protects against isolated noisy pixels (Table VI), not against a confidently wrong prediction. The zero-shot DeepScenario results, where the U-Net sees a new city and new sensor setup, are the closest indirect evidence that it degrades gracefully.

**Q. Why does removing all history (G2DP†) help in reactive simulation?**
The paper says removing history eliminates temporal correlations, giving +3.7 on Test14-hard R. Our reading: a planner that sees the last 2 s of neighbors can learn to extrapolate the log instead of reacting to the scene, which works when agents replay their logs (NR) and breaks when they react (R). The numbers fit this: G2DP† is better in R on all three splits and worse in NR on all three.

**Q. What would I need to run this myself?**
The code is released on GitHub. You need the nuPlan dataset and simulator, a trained ego-only diffusion planner (Diffusion Planner's recipe on the 1M split), and an occupancy U-Net trained with focal loss on rasterized future occupancy at 0.25 m per cell. The guidance itself is a short function: rotate a rectangle per pose, bilinearly sample, take the top 15, sum over time, backpropagate. The paper gives no inference time, so you would have to measure it.

## Practical lens

**Where it fits a parking stack.** `p*(x) ∝ p(x)·exp(−λE(x))` is the most honest one-line summary of "learned prior plus explicit cost", and it describes learned-sampling planners such as that committed trajectory distribution framework and LA3T\* (T-ASE 2025) too. The difference is who is in charge.

| | G2DP | Learned-sampling framework |
|---|---|---|
| Learned model | Generates the trajectory | Says where to sample |
| Explicit part | A cost that nudges at the end | A planner that checks every edge |
| Safety | Soft | Hard: collision-checked and kinematically valid |
| If the learned part is poor | Risk of collision | Longer planning time |

The two are complementary. A parking garage is naturally a grid problem: a static layer from a SLAM map, a dynamic layer from LiDAR tracking, and a slot-attraction term in place of the route term would give exactly ψ_τ. The top-K footprint cost is also a cheap, differentiable collision score that a sampling-based planner could reuse in its own cost functions, for example to bias the learned sampling distribution before RRT\* draws from it.

**What would break on a real car.**

- **Clearance.** A soft push with λ = 0.5 on a grid of 0.25 m cells cannot promise 20 cm to a pillar. In narrow-space parking the cell size alone is close to the margin that matters.
- **Kinematics.** Gradients move trajectory points independently. Near walls and under nonholonomic constraints the pushed trajectory may not be drivable. Reverse motion and cusps are not modeled at all, and parking needs both.
- **Domain.** The occupancy network was trained on road traffic. Pedestrians stepping out between parked cars in a garage, and cars backing out of slots, are a different distribution.
- **Localization.** The grid is ego-centered, so a SLAM pose error shifts every obstacle in it. The paper assumes perfect inputs. In a GNSS-denied garage with repetitive pillars, that assumption is the first to fail.

**What you could try in a week.** Build a static cost grid for one parking scene (distance transform of the obstacles plus slot attraction) and compare two ways of using it with a learned sampler: (a) gradient guidance as in G2DP, applied only to the last steps of the generator, and (b) importance reweighting of samples by exp(−λE) without gradients. Feed both into a sampling-based planner and measure the time to the first feasible solution and the share of learned samples that pass collision checking. Sweep γ for the slot term, since Figure 6 shows how a bad weight can hurt.

**Paper opportunity.** "Occupancy-guided learned sampling for narrow-space parking": a generative sampler guided by a cost volume built from SLAM and AVM, inside a planner that keeps hard guarantees. Inflating the cost grid by the localization uncertainty (the pose covariance from SLAM) would connect planning and robust SLAM, and an adaptive biasing ratio as in LA3T\* could decide how much to trust the guided samples.

## Key terms

- **Energy (classifier) guidance**: steering a diffusion sampler by adding the gradient of a cost at denoising steps, without retraining.
- **Occupancy grid**: a bird's-eye-view raster in which each cell holds the probability of being occupied; here, one grid per future time step.
- **Cost volume**: the stack of cost grids over time, so a trajectory point for time τ is checked against the grid for τ.
- **Top-K pooling**: averaging only the K highest cell costs under the vehicle footprint.
- **DPM-Solver**: an ODE solver for diffusion sampling that produces a clean sample in about ten steps.
- **NR / R**: non-reactive (other agents replay logs) and reactive (other agents respond to the ego car) simulation.
- **Post-hoc refinement**: a rule-based module that corrects a learned trajectory after it is generated.
- **interPlan / DeepScenario**: out-of-distribution test sets; handcrafted adversarial nuPlan scenes, and drone-recorded urban traffic.
