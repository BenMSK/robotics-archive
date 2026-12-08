> **TL;DR** ConsistencyPlanner is a learned driving planner whose decoder is a **consistency model**: a diffusion-style generator that goes from noise to a trajectory in a single network call. In the Waymax simulator it matches a 10-step diffusion version of itself (collision rate 2.77% vs 2.76%) in 15 ms instead of 122 ms. It has the lowest collision rate in the comparison table, at the price of lower route progress.

| At a glance | |
|---|---|
| **Task** | Closed-loop planning for urban driving: produce the ego car's future waypoints at every 0.1 s tick |
| **Input → output** | Up to 188 rectangle tokens (road, route, vehicles, ego) + 20 route points + one Gaussian noise sample → future waypoints, in one network call |
| **Core idea** | Keep the PlanT-style scene encoder and train the decoder as a consistency model, so sampling needs 1 call where diffusion needs 10 |
| **Tested on** | Waymax simulator on the Waymo Open Motion Dataset v1.1.0 (44,096 validation scenarios, IDM-driven agents); simulation only |
| **Headline result** | Same safety as its 10-step diffusion variant (CR 2.77% vs 2.76%) in 15 ms vs 122 ms; lowest CR in the table, but PR 93.72 is below PlanT and LatentDriver |
| **Code** | Not stated in the paper |

## Why this paper

Diffusion planners are attractive because they can represent several driving options at once: yield or go, pass on the left or on the right. The price is speed. Each trajectory needs many passes through the network, about ten even with a fast solver. On an onboard computer that also runs perception, ten passes per plan is a real cost.

This paper asks a narrow, practical question: can we keep the diffusion-like model and drop the iteration? Its answer is one table row, 15 ms against 122 ms at the same safety. For a team that feeds a sampling-based planner with samples from a learned distribution, an 8× cheaper sample changes how many samples fit in one planning cycle. The paper is also a compact introduction to how today's "tokenize the scene, decode an action" planners are built.

It is a short paper with gaps, and this post marks them. Read it for the architecture and for one clean ablation, not for a finished multi-modal planner.

## Before you read

- **Closed-loop evaluation.** The planner's output is executed in a simulator, the world moves on, and the planner is called again. Errors accumulate, and other cars react. This is harder and more honest than open-loop evaluation, which only compares a predicted trajectory with the logged one.
- **Behavior cloning (BC) and mode averaging.** BC is supervised learning from the scene to the expert's trajectory. If half of the drivers pass an obstacle on the left and half on the right, a network that outputs one trajectory learns the average, which goes straight into the obstacle.
- **Diffusion model.** A generator trained to remove noise. To sample, it starts from pure Gaussian noise and denoises step by step, calling the network at each step. Solvers such as DPM-Solver cut hundreds of steps to about ten. Because the starting noise is random, different draws can land on different modes.
- **Noise level t.** In this family of models a noisy sample is simply `a_t = a + t·z`: the clean action a plus Gaussian noise z scaled by t. A small t (0.002) leaves the action almost untouched; a large t (80) buries it completely. The list of t values used in training is the **noise schedule**.
- **Consistency model.** A generator from the same family, trained for a different target: from *any* noise level, output the clean sample directly. Sampling is then one network call on pure noise.
- **Tokens and attention.** The scene is turned into a list of small vectors (tokens), one per lane piece or vehicle. Attention layers let every token look at every other one. **Cross-attention** lets one list (here the action) query another (the scene).

## The problem

| Approach | How it works | Where it fails |
|---|---|---|
| Rule-based planners (Apollo) | Hand-written logic | Interpretable, but situations outside the rules are handled badly |
| BC with one output (PlanT) | A network regresses a single trajectory | Averages over driving modes, with no guarantee of capturing how varied human choices are |
| Generative planners (LatentDriver, Diffusion Planner) | Model a distribution over trajectories | Good at multi-modality, but sampling is slow |

The paper's target is the third row. Diffusion Planner is strong on the nuPlan benchmark but needs a chain of denoising passes for every plan. LatentDriver gets its hypotheses from an autoregressive world model, which is also heavy. The paper states the conflict directly: these models are better at diverse trajectories, but their latency does not fit a real driving stack.

To put a number on it (our reading): Waymax, the simulator used here, steps at 10 Hz, so a planner has 100 ms per tick. The diffusion variant in this paper takes 122 ms and misses that budget. The one-step variant takes 15 ms.

## Key idea

Keep the encoder that others already use, and train the decoder as a **consistency model**.

A diffusion model learns to remove a little noise at a time, so sampling walks down a long staircase from pure noise to a clean trajectory. A consistency model learns a function that maps any point on that staircase straight to the bottom. Every noisy version of the same trajectory should map to the same clean trajectory, and that requirement is the "consistency" in the name. At run time you draw noise once and call the network once.

**An analogy.** A diffusion model is a building with stairs only: to reach the ground floor from the 10th you walk down floor by floor. A consistency model is an elevator that goes to the ground floor from any floor in one trip. You arrive at the same place. The elevator is harder to build, which is the training problem, but each ride is far cheaper.

The second, smaller contribution is the decoder design. A Transformer block fuses the scene, the route and the noisy action with attention, where a simpler design would concatenate everything into an MLP.

| | Diffusion decoder | Consistency decoder (this paper) |
|---|---|---|
| Network calls per plan | 10 (DPM-Solver) | 1 |
| Inference time | 122 ms | 15 ms |
| Collision rate | 2.76% | 2.77% |
| Off-road rate | 2.07% | 2.09% |

## How it works

```flow
1. Tokenize the scene | Roads, route, other vehicles and the ego car become rectangles in the ego frame.
2. Encode the scene | A BERT-style encoder turns the tokens into one scene embedding.
3. Build the condition | Route points go through an MLP-Mixer and are added to the noise-level embedding.
4. Run the decoder blocks | Three Transformer blocks update the noisy action tokens with self-attention, AdaLN and cross-attention to the scene.
5. Form the output | The final action is a weighted sum of the noisy input and the network's prediction.
6. Train on noised expert actions | Add noise from a 40-level schedule to the expert action and regress back to it with an L1 loss.
7. Drive | Each 0.1 s tick: draw noise once, call the network once, execute, repeat.
```

![Figure 1. The whole model. Left (orange box): the scene inside the field of view is tokenized and encoded. Middle: the consistency decoder takes three inputs, the fusion condition (route + timestep), the scene feature and the noisy action tokens, and outputs the final action. Right (grey box): the inside of one Transformer block, read from bottom to top. The three parts are enlarged in the steps below. (From the paper.)](fig1.jpg)

### Step 1: Tokenize the scene

**In:** the raw simulator state at the current tick. **Out:** a short list of 6-number tokens. **Why:** a raw scene has dense lane polylines and many irrelevant objects; a compact, uniform list is what a Transformer encoder handles well.

Everything is expressed in the ego vehicle's frame, inside a fixed field of view (FOV) of size w_f × h_f (the paper takes the values from EasyChauffeur and does not repeat them). Each element becomes six numbers.

| Element | Count | Six numbers |
|---|---|---|
| Road pieces | 40 | x, y, w, h, ψ, id (width fixed to 0.5 m) |
| Route pieces | 20 | x, y, w, h, ψ, id (width of the ego car) |
| Other vehicles | up to 127 | x, y, w, h, ψ, velocity |
| Ego vehicle | 1 | same as other vehicles |

Here x, y is the centre, w and h the size and ψ the heading of an oriented rectangle. Road and route polylines are first simplified with the Ramer–Douglas–Peucker algorithm, which replaces a dense chain of points with a few straight pieces: it keeps a point only if dropping it would move the line by more than a tolerance. Each piece is then stored as a rectangle. A type indicator tells the encoder which kind of element a token is. The result is at most 40 + 20 + 127 + 1 = 188 tokens for the whole scene.

![Figure 1, left part, enlarged. Top: the raw scene with the FOV box around the ego car (blue). Middle: after tokenization, road edges are grey segments, the route is a chain of orange rectangles, other vehicles are green boxes. Bottom: the tokens go into the scene encoder. (From the paper.)](fig4.jpg)

In the middle panel of the figure above, notice how little is left of the intersection: a handful of grey road-edge pieces, the orange route chain leading away from the blue ego car, and a few green vehicles. That is all the planner sees.

### Step 2: Encode the scene

**In:** the token list and class tokens. **Out:** one scene embedding.

A BERT-based Transformer encoder processes the tokens together with class tokens and returns a compact scene embedding. PlanT and EasyChauffeur-PPO use the same encoder (the paper says so for both), so differences against those two in the results come from the decoder and the training, not from perception.

### Step 3: Build the condition

**In:** 20 route points and the current noise level t. **Out:** one vector, the **fusion condition**. **Why:** the decoder must know where the car is supposed to go and how noisy its input is.

![Figure 1, middle part, enlarged. Read from the bottom. "Route pos" and "Timestep" are encoded and summed (⊕) into the Fusion Cond. "Noise Action" is encoded into Action Tokens. Both, together with the Scene Feature from the encoder, enter the N stacked Transformer blocks. On top, the Motion Planning Module (Norm → Scale & Shift → FNN, steered by the Fusion Cond) produces the Final Action. (From the paper.)](fig5.jpg)

The route is given a second time, separately from the 20 route rectangles of Step 1: as 20 points (x, y, ψ) downsampled from the logged trajectory. Stacked MLP-Mixer layers process this 20 × D table of numbers:

```
S ← S + MLP(Sᵀ)ᵀ       mix along the 20 points
S ← S + MLP(S)         mix along the features of each point
```

The transpose in the first line swaps rows and columns, so the same kind of small network is applied once across the points and once across the features. Each line adds its result to the input (a residual connection). In words: every route point learns about the others, cheaply and without attention. The paper lists encoding dimensions of 32 and 64 for this module.

The noise level t is turned into a vector by a sinusoidal frequency embedding (dimension 256, maximum period 10000). The two vectors are added:

```
cond = t_emb + S_route
```

The paper follows Diffusion Planner in giving the route this prominent role.

### Step 4: Run the decoder blocks

**In:** action tokens (the encoded noisy waypoints), the scene embedding, the fusion condition. **Out:** updated action tokens.

The decoder has N = 3 blocks, 4 attention heads and a latent width of 256.

![Figure 1, right part, enlarged: one Transformer block, read from bottom to top. The Action Token passes through Norm, Scale & Shift, Self Attention and Shift, then Add & Norm; next Scale & Shift, FNN, Shift and Add & Norm; finally Cross Attention, where the action tokens are the query Q and the Scene Feature (red line on the left) supplies key and value K, V. The Fusion Cond (right) feeds every Scale & Shift and Shift box. (From the paper.)](fig6.jpg)

Three mechanisms are at work in the figure above.

- **Self-attention** among the action tokens, so the waypoints stay consistent with each other.
- **AdaLN-Zero** (the pink "Scale & Shift" boxes). The fusion condition predicts a scale and a shift for each normalization layer. This is how the route and the noise level steer the block. "Zero" means these layers are initialized so that each block starts out as an identity mapping, a trick from the Diffusion Transformer that the paper builds on.
- **Cross-attention** with the action tokens as query and the scene embedding as key and value:

```
a_emb = CrossAttn(query = a_emb, key = value = scene_emb)
```

In plain words, each waypoint asks the scene "what is near me?" and updates itself with the answer.

After the last block the "motion planning module" (top of the middle figure) produces the action:

```
β, γ    = MLP(cond)
a_final = FFN( β · LayerNorm(a_emb) + γ )
```

β is a scale and γ a shift, both computed from the fusion condition. A one-line numeric example (toy numbers): a normalized feature of 0.8 with β = 1.5 and γ = −0.2 becomes 1.5 × 0.8 − 0.2 = 1.0. The same features are thus read differently depending on the route and on the noise level.

### Step 5: Form the output

The network F is not used alone. The planner's output is

```
f(a_t, t, s) = c_skip(t) · a_t + c_out(t) · F(a_t, t | s)
```

- `a_t` is the noisy action that went in, `t` its noise level, `s` the state (route features and scene embedding).
- `F` is the Transformer decoder of Steps 3–4.
- `c_skip` and `c_out` are two weights that depend only on t.

In words: the output is a blend of "keep the input" and "use the network's prediction". When the input is almost clean, most of the answer is the input itself; when the input is pure noise, the answer must come from the network.

The paper only says the two weights are "differentiable functions". For orientation, here is the standard choice from the original consistency-models paper (Song et al., 2023) with its data scale of 0.5, evaluated at this paper's noise levels. These weights are not confirmed for ConsistencyPlanner.

| Noise level t | c_skip (weight of the input) | c_out (weight of the network) |
|---|---|---|
| 0.002 | 1.00 | 0.00 |
| 0.13 | 0.94 | 0.12 |
| 2.24 | 0.05 | 0.49 |
| 80 | 0.00004 | 0.50 |

The first row is the point of the construction: at the smallest noise level the function returns its input unchanged, so "a clean sample maps to itself" holds by design and does not have to be learned.

### Step 6: Train on noised expert actions

**In:** pairs (state s, expert action a) from the dataset. **Out:** network weights.

The loss the paper uses (its Eq. 7) is

```
L(θ) = E [ ‖ f(a + t·z, t | s) − a ‖₁ ],      z ~ N(0, I),  t from the schedule
```

In words: take an expert action, add Gaussian noise of size t, run the planner on it, and penalize the absolute difference (L1) between its output and the clean expert action.

The noise sizes come from the Karras schedule:

```
t_m = ( ε^(1/ρ) + (m − 1)/(T − 1) · ( t_max^(1/ρ) − ε^(1/ρ) ) )^ρ,     m = 1 … T
```

with T = 40 levels, smallest level ε = 0.002, largest level t_max = 80 and ρ = 7. The formula spaces the levels evenly in the variable t^(1/ρ) and then raises back to the power ρ. With ρ = 7 this puts most levels at small noise and only a few at very large noise (the table in the worked example shows the values).

Training runs for 20 epochs on 8 NVIDIA V100 GPUs with Adam, an initial learning rate of 2×10⁻⁴ and a OneCycle schedule.

**A note for careful readers.** The textbook consistency loss, which the paper quotes as its Eq. 2, is different:

```
L_CT = E [ d( F(x_t, t), F(x_t′, t′) ) ]
```

It compares the model's outputs at two noise levels t and t′ of the same sample and never looks at the clean sample directly. The loss actually written for the planner (Eq. 7) compares the output with the clean expert action. That is a denoising regression from every noise level. It still trains a function that maps any noise level to a clean action, but the consequence for multi-modality is not the same, and we return to it under Limitations.

### Step 7: Drive

At every tick: tokenize and encode the scene, draw one Gaussian sample at the largest noise level (a_T with standard deviation 80), call the decoder once, and execute the resulting waypoints. The simulator advances 0.1 s and the procedure repeats until the 8-second scenario ends. No second sample is drawn, and nothing checks the output.

## Worked example

**Part 1. What the noise levels look like, and what one step saves.** The schedule values below were computed by us from the paper's formula and settings. The timings are from the paper's Table III.

| Level m (of 40) | Noise size t | What the model sees |
|---|---|---|
| 1 | 0.002 | The expert trajectory, almost untouched |
| 10 | 0.13 | A slightly jittered trajectory |
| 20 | 2.24 | Noise already larger than the signal |
| 30 | 16.8 | Mostly noise |
| 40 | 80 | Pure noise |

Most levels are small: three quarters of them are below 17, and the schedule only shoots up at the end. In training, the model has to return the same expert trajectory from every one of these levels. At run time only level 40 is used.

One training sample, step by step. Toy numbers for illustration, not from the paper. Suppose one coordinate of the expert action is 2.0 (in whatever normalized unit the model uses).

| Step | What happens | Value |
|---|---|---|
| Pick a level | m = 10 | t = 0.13 |
| Add noise | z = −1.5, so a_t = 2.0 + 0.13 × (−1.5) | 1.80 |
| Run the planner | f(a_t, t, s) returns | 1.93 |
| Loss | ‖1.93 − 2.0‖ | 0.07 |

With m = 40 the same coordinate would become 2.0 + 80 × (−1.5) = −118: the input carries no information about the action, and everything has to come from the scene and the route.

| | Diffusion (DPM-Solver) | Consistency |
|---|---|---|
| Network calls | 10 | 1 |
| Time per plan | 122 ms | 15 ms |
| Fits a 100 ms tick? | No | Yes, with 85 ms to spare |
| Plans that fit in 100 ms | 0 | 6 |

The last row is our arithmetic, not an experiment in the paper: 100 ms / 15 ms ≈ 6. It matters for the practical lens below.

**Part 2. A scenario from the paper.** The top row of Figure 2 is a right turn at an intersection while an oncoming car turns left into the same road.

![Figure 2, top two rows. Columns from left to right: PlanT, EasyChauffeur-PPO, LatentDriver, ConsistencyPlanner. The ego path is colored from cyan (now) to magenta (8 s later), other cars from yellow to green, the star is the target point and a red × marks a collision. Top row: right turn. Bottom row: left turn. Only the right-most column has no red ×. (From the paper.)](fig2.jpg)

The two right-hand columns, the strongest baseline and the proposed model, are enlarged here.

![Figure 2, top two rows, columns (c) LatentDriver (left) and (d) ConsistencyPlanner (right), enlarged. Top: right turn. On the left the ego path (cyan to magenta, starting at the blue car) ends at a red × where it meets the car turning left; on the right it curves up to the orange star. Bottom: left turn, with the same difference. (From the paper.)](fig7.jpg)

| Method | What happens in the right turn |
|---|---|
| PlanT | Enters the turn, reacts late to the left-turning car, collides (red ×) |
| EasyChauffeur-PPO | Same collision point |
| LatentDriver | Same collision point |
| ConsistencyPlanner | Completes the turn and reaches the target point without contact |

The paper's explanation is that the three baselines respond too late while ConsistencyPlanner "negotiates the interaction through decisive maneuver planning". The left-turn row shows the same pattern with a car going straight through the intersection. Note that these are hand-picked cases. The statistics are in the next section.

## Results

**Setup.** Waymax closed-loop simulation on the Waymo Open Motion Dataset v1.1.0: 487,002 training scenarios and 44,096 validation scenarios, each 8 s long at 10 Hz (80 frames), with up to 128 agents per scene. Other agents are driven by the Intelligent Driver Model (IDM), a rule-based car-following model. Each scenario runs for the full 8 s without early termination.

- **OR (off-road rate)**: share of scenarios where the ego car leaves the drivable area. Lower is better.
- **CR (collision rate)**: share of scenarios with a collision. Lower is better.
- **PR (progress ratio)**: distance covered relative to the logged route. Higher is better. For methods using only the logged trajectory as route it is capped at 100%. Values above 100 come from methods that also use "drivable futures" and are not comparable (the paper prints them in grey).

Two columns of the paper's table explain why not all rows are comparable. **Route** says what the planner is told about where to go: LT is the logged trajectory, DF adds drivable futures. **Action space** says what the planner outputs: a bicycle-model control (continuous or discretized) or a list of waypoints.

**Main comparison, waypoint-output methods (Table I)**

| Method (route) | OR % | CR % | PR |
|---|---|---|---|
| Wayformer (LT+DF) | 7.89 | 10.68 | 123.58 |
| Waymax-BC (LT+DF) | 4.14 ± 2.04 | 5.83 ± 1.09 | 79.58 ± 24.98 |
| PlanT, reproduced (LT) | 2.29 ± 0.11 | 3.08 ± 0.02 | 95.38 ± 1.03 |
| LatentDriver (LT) | 2.33 ± 0.13 | 3.17 ± 0.04 | 99.57 ± 0.1 |
| **ConsistencyPlanner (LT)** | **2.09** | **2.77** | 93.72 |

**Main comparison, bicycle-model methods (Table I)**

| Method (route, action) | OR % | CR % | PR |
|---|---|---|---|
| Wayformer-BC (LT+DF, discrete) | 1.11 | 4.59 | 129.84 |
| DQN (LT+DF, discrete) | 3.74 | 6.50 | 177.91 |
| Waymax-BC (LT+DF, continuous) | 13.59 ± 12.71 | 11.20 ± 5.34 | 137.11 ± 33.78 |
| EasyChauffeur-PPO (LT, continuous) | 3.95 | 4.72 | 98.26 |

The PlanT row was reproduced by the authors from the officially released checkpoints. Values with ± are mean and standard deviation over three random seeds.

**Ablations (Tables II and III)**

| Variant | OR % | CR % | PR | Time |
|---|---|---|---|---|
| MLP decoder | 2.39 | 2.82 | 94.99 | not given |
| Transformer decoder (the proposed model) | 2.09 | 2.77 | 93.72 | 15 ms |
| Diffusion decoder, DPM-Solver, 10 steps | 2.07 | 2.76 | 93.63 | 122 ms |

Table III labels the last row "DiffusionPlanner". The text describes it as "an enhanced diffusion model accelerated via the DPM-Solver algorithm". We read it as the same architecture trained as a diffusion model, which the nearly identical scores support; the paper does not spell this out.

How to read these numbers:

- **The speed result is the strong one.** One step is within 0.02 points of ten diffusion steps on OR and CR, and 0.09 higher on PR, in about one eighth of the time. The paper's text says "approximately 10%"; the table gives 15/122 ≈ 12%.
- **Diffusion is still marginally safer** (2.76% vs 2.77% CR), as the authors acknowledge. They attribute it to iterative refinement.
- **The safety gain over baselines is modest.** Against PlanT, which has the same encoder and an MLP head, CR drops from 3.08% to 2.77% and OR from 2.29% to 2.09%. That is roughly 3 fewer collisions per 1,000 scenarios, or about 137 fewer over the 44,096 validation scenarios (our arithmetic).
- **Most of that gain is already there with the MLP decoder.** The MLP variant of the consistency decoder has CR 2.82%, against PlanT's 3.08%. The attention decoder adds only 2.82% → 2.77% on CR; its clearer effect is on off-road, 2.39% → 2.09%. Note that the MLP variant's OR (2.39%) is slightly worse than PlanT's (2.29%).
- **Progress is the weak spot.** 93.72 is below PlanT (95.38), EasyChauffeur-PPO (98.26) and LatentDriver (99.57). The authors trace this to conservative behavior at intersections. A car that moves less also collides less, so part of the low CR may be bought with progress (our reading).
- **Lowest OR overall belongs to Wayformer-BC** (1.11%), which uses discrete actions and extra route information. Among methods with the same route input, ConsistencyPlanner is lowest.
- **The off-road cases the paper shows are U-turns** (Figure 2, bottom rows, below).

![Figure 2, bottom three rows: three U-turn scenarios, same column order (a) PlanT, (b) EasyChauffeur-PPO, (c) LatentDriver, (d) ConsistencyPlanner. Red circles and "Off Road" labels mark where the first three leave the drivable area near the target point. The right-most column stays on the road. (From the paper.)](fig3.jpg)

![Figure 2, bottom three rows, columns (c) LatentDriver (left) and (d) ConsistencyPlanner (right), enlarged. In each row follow the ego path from the blue car: on the left its end near the orange star is circled and labelled "Off Road"; on the right the path ends on the star inside the road boundary. (From the paper.)](fig8.jpg)

The paper says the baselines show "temporary off-road deviations near the target point due to the aggressive roadway curvature". All three examples are tight U-turns, where the last metres of the path decide whether the car stays inside the kerb line.

## Limitations

- **The "diverse set of trajectories" is never used.** The abstract stresses multimodal sampling, but the planner draws one sample and executes it. There is no candidate set, no scorer and no collision check, and no experiment measures how diverse the samples are.
- **The training loss, as written, regresses to the expert action.** Our reading: a model trained to return the expert action from pure noise is, at the largest noise level, solving plain regression from the scene to the action. The best L1 answer there is a median of the expert actions for that scene, not a random draw from them. A one-step output can then drift toward a "central" trajectory, which would also fit the conservative behavior. The paper does not test this.
- **The route comes from the logged trajectory.** It tells the planner where the expert went. The main baselines share this setup, so the comparison is fair, but a deployed car does not have it.
- **Single run, small margins.** Baselines report mean ± standard deviation over three seeds. ConsistencyPlanner reports one number, and its lead in CR is 0.3 points.
- **Safety and progress are not separated.** No experiment checks whether the lower CR survives at equal progress.
- **Simulation only**, with IDM agents. The hardware behind the 15 ms figure is not stated, and neither are the FOV size, the number and horizon of the waypoints, c_skip and c_out, or how the diffusion variant was trained.
- **Lower progress.** The proposed fix, guidance toward progress at sampling time, is left as future work.
- **Sloppy text.** OR is called "overlap rate" in one place, a sentence says the Transformer achieves "higher" OR and CR, the overview describes "iterative denoising" for a one-step model, and the text calls an OR of 2.09% "only marginally higher" than Wayformer-BC's 1.11%. Trust the tables over the prose.

## Questions you might have

**Q. Is a consistency model just a diffusion model sampled with one step?**
No. A diffusion model sampled in one step gives a blurry result, because it was trained to remove a little noise at a time. A consistency model is trained so that its output from *any* noise level is already the clean sample, which is what makes a single call usable. In this paper both versions share the architecture, and the ablation compares one consistency call against ten DPM-Solver calls.

**Q. If the planner executes one sample, where is the multi-modality?**
It would have to be in the randomness of the starting noise: different draws could give different maneuvers. The paper never shows this. It draws one sample per tick, and reports no diversity metric and no figure with several samples for one scene. Whether the trained model is really multi-modal is open, and the loss in Eq. 7 gives a reason to doubt it (see Limitations).

**Q. Why does it matter that Eq. 7 differs from Eq. 2?**
Eq. 2 only asks that two noisy versions of the same sample give the same output; different starting noises may then lead to different clean samples, which keeps several modes alive. Eq. 7 asks every noisy version to return *its own* expert action. From pure noise the input says nothing about which expert action that was, so the best the model can do is a central answer for the scene. This is our analysis of the formula as printed; the implementation may differ from the text.

**Q. Where does the safety gain over PlanT come from?**
PlanT has the same encoder with an MLP head and plain regression. From Table II, the consistency-trained MLP decoder already reaches CR 2.82% against PlanT's 3.08%, and the Transformer decoder adds 0.05 points more. So the training and the route conditioning seem to matter more than the attention blocks (our reading). Keep in mind that PlanT was evaluated from released checkpoints, so differences in training setup are also in that gap.

**Q. Is the 15 ms vs 122 ms comparison fair?**
It is the fairest number in the paper, because both rows use the same task and nearly identical scores. 122 ms for 10 calls is about 12 ms per call, in line with 15 ms for a single call plus the encoder (our arithmetic). What is missing is the hardware, the batch size and whether the scene encoder is included in both timings.

**Q. Why is the progress lower?**
The authors say the model is conservative, especially at intersections, favoring collision avoidance over progress. They propose classifier-free guidance toward progress as future work. Our additional reading is the central-answer effect above: when "go" and "wait" are both in the data, a central trajectory is a slow one.

**Q. What would I need to run this myself?**
The Waymax simulator, the Waymo Open Motion Dataset v1.1.0, the EasyChauffeur/PlanT-style tokenizer and BERT encoder, and a training budget of 20 epochs on 8 V100 GPUs. The paper does not mention released code, and several settings (FOV, waypoint count, c_skip and c_out) would have to be taken from EasyChauffeur and the consistency-models paper.

## Practical lens

**Where it fits a parking stack.** A learned committed-trajectory planner (IROS 2023) learned a distribution of committed trajectories and let a sampling-based planner draw from it. The bottleneck of that design is the cost of drawing samples inside one planning cycle. ConsistencyPlanner does no planning in that sense, since it executes its single sample. But its ablation is exactly the number that matters for learned sampling: a generator of diffusion quality for one network call. The two philosophies compare as follows.

| | "Generate the trajectory" (this paper) | "Learn where to sample" (learned-sampling planners) |
|---|---|---|
| Output | One trajectory, executed directly | Samples for RRT\*-style search |
| Collision check | None | Done by the planner |
| Kinematics | Whatever the network learned | Enforced by the planner |
| Needs from the generator | Accuracy | Many cheap, diverse samples |

A consistency model is a natural candidate for the right-hand column, with one condition: for a sampler diversity is the whole point, so it should be trained with the true consistency objective (Eq. 2 style, or distillation from a diffusion teacher) and diversity should be measured explicitly.

**What would break on a real car.**

- **Forward road driving only.** Waymax has no reverse gear, no parking slots and no 20 cm clearances.
- **One unchecked sample.** In a narrow garage a single bad sample is a scraped bumper. The 2.77% collision rate is per 8-second scenario on open roads.
- **The route input.** Nothing like a logged future exists at run time. In parking the equivalent is the target slot pose, which comes from slot detection or SLAM and is noisy.
- **Rectangle tokens.** Pillars, curbs and irregular free space do not fit well into "40 road rectangles and 127 vehicles".

**What you could try in a week.** Generate a dataset with a sampling-based parking planner in parking scenes (start pose, slot pose, occupancy → planned path). Train two small generators on it: a diffusion model sampled with 10 DPM-Solver steps and a one-step consistency model. Use each as the biased sampler for an RRT\*-based planner and measure time to first solution, final path cost and success rate in narrow scenes. Also plot 20 samples per scene for each generator, to see whether the one-step model still covers forward-in and reverse-in maneuvers. The question is whether a cheaper, slightly blurrier sampler wins once planning time is counted.

**Paper opportunity.** "One-step generative sampling for real-time sampling-based planning in narrow spaces." The planner keeps its guarantees, and the consistency model supplies multimodal samples (forward-in, reverse-in, multi-point turn) at a rate that fits the replanning loop. It extends learned-sampling parking planners, and LA3T\* (T-ASE 2025) already provides the mechanism for deciding how much to trust such samples.

## Key terms

- **Consistency model**: a generator trained so that any noisy version of a sample maps to the same clean sample, which allows one-step generation.
- **Noise level / schedule**: the size t of the Gaussian noise added to an action, and the list of sizes used in training (here 40 levels from 0.002 to 80).
- **DPM-Solver**: a fast solver that cuts diffusion sampling to about 10 network calls.
- **Waymax**: a closed-loop driving simulator built on the Waymo Open Motion Dataset.
- **IDM (Intelligent Driver Model)**: a rule-based car-following model that drives the other agents.
- **AdaLN-Zero**: conditioning a Transformer by predicting the scale and shift of each normalization layer from the condition, initialized at zero.
- **Karras schedule**: a list of noise levels that is dense at small noise and sparse at large noise.
- **OR / CR / PR**: off-road rate, collision rate and progress ratio, the three Waymax metrics.
