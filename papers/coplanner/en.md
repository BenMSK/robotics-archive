> **TL;DR** CoPlanner is a diffusion planner that generates the next 8 s for the ego car and its 10 nearest neighbours in two pieces: a shared 4 s "trunk" that is safety-checked and then frozen, and several 4–8 s branches grown from it. Each ego candidate is scored in every branch and the mean decides, so the car commits to a near-term motion that still works if the scene unfolds differently. With the same backbone and training data it beats Diffusion Planner by 3.7 points on nuPlan Val14 reactive (79.00 vs 75.30, no post-processing).

| At a glance | |
|---|---|
| **Task** | Closed-loop motion planning in interactive urban traffic, where other road users can still go several ways |
| **Input → output** | 2 s of history for the ego car and the 32 nearest agents, vector map, traffic lights, route → 8 s joint futures for the ego car and 10 neighbours, and one ego trajectory to track |
| **Core idea** | Generate a shared 4 s trunk first, freeze it, grow several 4–8 s branches from it by diffusion inpainting, and choose the ego plan by its mean PDM score over those branches |
| **Tested on** | nuPlan closed-loop simulator: Test14-hard, Test14 and Val14, each with non-reactive and reactive traffic |
| **Headline result** | Val14 reactive: 79.00 vs 75.30 for Diffusion Planner without refinement; 93.13 vs 92.90 with refinement |
| **Code** | "Will be made publicly available upon acceptance"; no link in the paper |

## Why this paper

Picture a car driving down a parking aisle. A parked car ahead has its brake lights on. It may stay, or it may back out in three seconds. A planner that bets on "it stays" drives past at full speed and has to brake hard if the guess is wrong. A planner that bets on "it backs out" stops for nothing most of the time.

Many learned planners make exactly this bet. They sample many possible futures, score them, and execute the single best one (**generation-then-evaluation**). What the sampler knew about the other futures is thrown away at the last step. When the scene goes the other way, there is no plan B, and the plan flips from one cycle to the next.

Classical **contingency planning** has an answer: drive a first segment that is fine in every future, and branch later, when more is known. This paper builds that idea into a diffusion planner. Behind it is a question every real-time replanner faces: which part of the plan do we commit to now, and how do we keep it stable across cycles?

You will get three things from this post: how to make a diffusion model produce futures that share a fixed beginning, how to score one ego plan against several futures instead of one, and an honest look at how much of the reported gain each part explains.

## Before you read

- **Diffusion model at inference time.** A diffusion model starts from pure Gaussian noise and removes it in small steps. At each step a network (the denoiser) looks at the noisy sample and the conditions, here the scene, and predicts a cleaner version. Different starting noise gives different outputs, so one model produces many futures.
- **The forward (noising) rule.** Training needs noisy versions of clean data, and the rule that makes them is simple. For the variance-preserving (VP) process used here it is `x(h) = √ᾱ_h · x(0) + √(1 − ᾱ_h) · ε`, where x(0) is the clean sample, ε is Gaussian noise and ᾱ_h falls from 1 (no noise) to about 0 (pure noise) as the step index h grows. With ᾱ_h = 0.25 the sample is half signal (√0.25 = 0.5) and 0.87 noise. This rule matters later: it lets us make "the clean trunk at noise level h" whenever we want.
- **Inpainting with diffusion.** If part of the sample is already known, it can be held fixed: at every step the known part is overwritten with a correctly noised copy of the known values, and the model fills in the rest. Image editors repaint a hole in a photo this way. CoPlanner does the same along the time axis: the first 4 s are "known", the last 4 s are the hole.
- **Joint (scene-level) prediction.** One sample from the model is not one car's path. It contains the futures of the ego car and its neighbours together, so within one sample the cars are consistent with each other: if the other car yields in this sample, the ego car in the same sample goes. Diffusion Planner, the baseline, already works this way, and CoPlanner shares its backbone.
- **nuPlan closed-loop score.** nuPlan is a planning benchmark built from about 1,500 hours of real driving in four cities. The simulator starts from a logged scene and lets the planner drive for 15 s at 10 Hz. Other cars either replay the log (**non-reactive, NR**) or follow the car-following model IDM, which keeps a gap to the car in front (**reactive, R**). The result is a score from 0 to 100 that combines collisions, time-to-collision (TTC), staying on the drivable area, comfort and progress.
- **PDM score.** A rule-based copy of that nuPlan score, introduced with the PDM planner, that can be computed for a candidate trajectory before it is driven. In PDM a hard violation such as a collision sets the whole score to zero, and the softer items (TTC, comfort, progress) lower it gradually. CoPlanner uses it as its evaluator. This background on PDM comes from the PDM paper, not from this one, which only says the score "evaluates safety, rule compliance, comfort, and progress".

## The problem

The classical way to write planning is "find the one ego trajectory with the lowest cost":

```
τ* = argmin over τ in T of  J(τ)
```

T is the set of feasible ego trajectories from the current state and J is a cost. The paper's point is that this form silently commits to **one** assumed evolution of the scene, the one that J was computed against.

The paper lists three groups of earlier methods and one gap in each.

| Approach | How it works | Where it fails |
|---|---|---|
| Multimodal predictors | Sample diverse joint futures for all agents | Not connected to the planner. Nothing says how the samples enter a decision. |
| Integrated prediction and planning | Score each sampled future independently and execute the best | The decision collapses to one hypothesis. No fallback is kept, and the plan can flip between cycles ("policy chattering"). |
| Classical contingency planners | Optimize ego trajectories that share a first segment and branch later | The other agents follow fixed forecasts computed beforehand, which the ego plan can contradict. |

The second failure has a concrete cause, **early divergence**. Candidates that share no first segment separate from the very first timestep, so the winner of this cycle and the winner of the next can start in different directions. Independent scoring also ignores that "the other car yields" and "it does not yield" are alternatives for the same car: until the ego car knows which is real, its motion has to be acceptable in both.

The third failure is about who moves whom. In an optimization-based contingency planner the predictions are an input. If the ego plan cuts in front of a car, that car's forecast does not change, so the pair of trajectories can be something no two drivers would do together. The paper calls this "socially inconsistent".

## Key idea

Split the 8 s future into a **shared short-term segment** `S` (0 to `t_b` = 4 s) and a **long-term branch** `B` (4 to 8 s), for the ego car and the other agents together, and generate them in that order:

```
p(future | scene) = p(S | scene) · p(B | S, scene)
```

In words: first decide how the next 4 s go for everybody, then imagine several ways the following 4 s could continue from that start. Because both factors are learned generative models over all agents, the forecasts are not a fixed outside input any more.

Two mechanisms make this work.

1. **Pivot-conditioned diffusion.** Sample a few trunks, keep the safe ones, and for each sample several branches that all begin with it. This is diffusion inpainting along the time axis.
2. **Contingency-aware scoring.** Score each ego candidate in every branch of its trunk and average. The winner's first 4 s lead to acceptable continuations in several futures, not just in the most likely one.

![Figure 1, right part of the top row. Left box: from the current state (circle), one short-term segment τ(0:t) runs down to the branching point, and three branches τ(t:T) fan out from it. Right box: the same structure on a real intersection. Every agent's line is coloured by time, blue for now through green to red and yellow for later, and the arrow marks the ego trajectory that was finally selected. (From the paper.)](fig7.jpg)

The left box of the figure above is the whole idea in one drawing: one stem, several tips. The paper calls the stem the "shared short-term segment" or "anchor"; this post calls it the **trunk**.

**An analogy.** You are driving to the airport and do not know yet whether the highway is jammed. Both routes share the first ten minutes to the junction. You drive that part now and choose at the junction, where a traffic sign tells you more. What you do not do is take a first turn that only makes sense for the highway.

| | Usual generate-then-evaluate | CoPlanner |
|---|---|---|
| What is sampled | Whole 8 s futures, independent of each other | 4 s trunks first, then 4–8 s branches from each trunk |
| When candidates diverge | From the first timestep | Only after 4 s |
| How a candidate is scored | In its own future only | In all N futures of its trunk, averaged |
| What is kept after the decision | One future | The trunk plus N continuations that were all checked |

## How it works

```flow
1. Encode the scene | 2 s of history for the ego car and the 32 nearest agents, plus lanes, traffic lights and the route, become context tokens.
2. Sample K = 3 trunks | `G_shared` denoises joint 0–4 s segments for the ego car and its 10 nearest agents.
3. Filter the trunks | Each trunk gets a 4 s PDM score. Trunks that score zero are dropped. If none is left, the car brakes.
4. Grow N = 3 branches per trunk | `G_full` denoises only the 4–8 s frames. The trunk is written back at every step.
5. Score across futures | Each ego branch gets an 8 s PDM score in each of the N futures. The mean decides.
6. Track | The winner is projected onto a kinematic bicycle model and followed by LQR.
```

![Figure 1. The CoPlanner pipeline. Top row, left to right: scene, encoders, the Diffusion Transformer with its two decoders, the trunk-and-branches structure, the selected trajectory. Bottom row: one trunk (blue frame) and the branches being denoised from pure noise to clean trajectories (red frames). The parts are shown enlarged further down. (From the paper.)](fig1.jpg)

Figure 1 is the map for this section. The loop below runs once per planning cycle, and the next cycle starts again from the new scene.

### Step 1: Encode the scene

**In:** the scene around the car. **Out:** a set of context tokens that both diffusion models read.

![Figure 1, left part of the top row. The scene box labels what the planner is given: the ego car (orange box), other vehicles (blue boxes) with their history, pedestrians and static objects, lanes, green and red traffic lights, and the navigation route. Each type has its own encoder. (From the paper.)](fig5.jpg)

Everything is expressed in the ego car's frame at the current time (t = 0), with per-scene normalization. The inputs, as labelled in the figure above, are these.

- **Agents.** The ego car and the 32 nearest other agents within 100 m. Each has 2 s of history at 10 Hz, stored as (x, y, cos ψ, sin ψ). Writing the heading ψ as a cosine and a sine avoids the jump from 359° to 0°.
- **Map and signals.** Vectorized lanes (polylines, not an image) and traffic-control elements within 100 m.
- **Route.** The navigation polyline within 100 m, which tells the planner where it is supposed to go.

All of them are padded to a fixed number of token slots, and attention masks stop the network from reading the padding. In Figure 1 the agent, static-object and lane encoders feed a self-attention block, and the navigation encoder joins the diffusion-timestep embedding. The paper gives no layer counts or widths.

One asymmetry is easy to miss: the context holds 32 neighbours, but **futures are predicted only for the ego car and the 10 nearest**. The horizon is 8 s at 10 Hz, so each of these 11 agents gets 80 future frames, and the first 40 are the trunk.

### Step 2: Sample K = 3 trunks

**In:** context tokens and Gaussian noise. **Out:** K = 3 joint trunks Ŝ₁, Ŝ₂, Ŝ₃, each holding the 0–4 s motion of all 11 agents.

The generator is `G_shared`, which models p(S | scene). It is a Diffusion Transformer (DiT): the noisy trajectories of all agents are stacked as tokens, and they attend to the context tokens through gated cross-attention, together with a sinusoidal embedding of the diffusion step. The diffusion process is variance-preserving with a continuous step h ∈ [0, 1], cut into H discrete steps at inference. The sampler is DPM-Solver++. H is not given.

Both of the paper's models are trained with the same loss:

```
L = E [ ‖ μ(x(h), h, C) − x(0) ‖² ]
```

x(0) is a clean future from the dataset, x(h) is that future after noising to a random level h drawn uniformly from [0, 1], C is the context, and μ is the network. In words: show the network a noisy future and the scene, and penalize the squared distance between its output and the clean future. This is called **x(0)-prediction**. The more common alternative is to predict the noise ε. The authors chose x(0)-prediction "to improve stability under heavy conditioning". For `G_shared` the loss is applied only on the 0–4 s window.

Why a separate short model at all? Our reading of the paper's argument: a 4 s future is far less uncertain than an 8 s one, so a model that only has to get 4 s right can be "high-confidence" there, and that is the part the car will really drive. The paper says the split "reduces the effective learning horizon faced by imitation learning". It does not test this claim in isolation.

### Step 3: Filter the trunks

**In:** K trunks. **Out:** the trunks that are safe to execute, or an emergency brake.

For each trunk k the ego part is scored on the first 4 s only:

```
E_pre(k) = PDM_4s( ego trunk k | trunk k of the other agents, scene )
```

In words: if the ego car drives this 4 s segment while the neighbours move as this same sample predicts, does it collide, leave the road, or break a rule? Because a hard violation zeroes a PDM score, the test is simply `E_pre(k) > 0`. Trunks with zero are dropped.

If **every** trunk scores zero (max over k of E_pre(k) = 0), the scene is "deemed unsafe for nominal execution" and an emergency-braking profile is issued for this cycle. This is the only fallback in the system.

Why filter before growing branches? Two reasons. A trunk that already collides in its first 4 s can never be rescued by a good ending. And every dropped trunk saves N diffusion samples and N × N score evaluations in the next two steps.

A small example. Toy numbers for illustration, not from the paper: the three trunks score 0.82, 0 and 0.91. Trunk 2 is dropped, trunks 1 and 3 go on. The scores 0.82 and 0.91 themselves are not used again; what is compared in Step 5 is the 8 s score.

### Step 4: Grow N = 3 branches per trunk

**In:** one surviving trunk Ŝ. **Out:** N = 3 complete 8 s joint futures that are identical for the first 4 s.

This step is the paper's main technical contribution, and it has a training half and a sampling half.

**Training `G_full`.** `G_full` models p(B | S, scene). It receives the scene and a clean trunk and outputs the whole 0–8 s scene. Three details matter.

- **Noise only after 4 s.** During training, Gaussian noise is added only to frames after `t_b`. The trunk frames stay clean and are given as a condition.
- **Full-horizon output.** The model still predicts all 8 s. Why, when only the last 4 s are unknown? The authors report that a model trained on the long-term part alone never sees the early dynamics: it collapses to few modes, produces artifacts at the 4 s boundary and violates vehicle kinematics. (The method section adds that the diffusion loss is "evaluated on branch frames", while the implementation section says the x(0) target "covers the entire 8 s horizon". The paper does not spell out how the two fit together.)
- **Condition dropout 0.5.** For half of the training samples the trunk condition is masked out, so the model does not lean on it too much.

**Sampling with the trunk frozen.** Figure 2 shows one reverse step.

![Figure 2. One reverse step of pivot-conditioned diffusion. Blue cells are trunk frames, red cells are branch frames. The trunk is re-noised ("Noise"), the branch frames come from the previous iteration ("Mask"), and the branches decoder turns the combined x(h) into x(h−1). Right: N results with an identical trunk. (From the paper.)](fig2.jpg)

Read Figure 2 from left to right. The short-term decoder has produced the blue column (the trunk). At every reverse step the blue column is noised to the current level, glued on top of the red branch cells from the last iteration, and the stack x(h) goes through the branches decoder to give x(h−1). The loop arrow at the bottom sends the red part back in.

Algorithm 1 in the paper writes the same thing as three lines inside the loop over steps h = H, …, 1. Here they are with every symbol named.

```
(a)  x_short(h−1)  = re-noise(Ŝ)             draw from q(h−1 | 0)(· | Ŝ)
(b)  x_branch(h−1) = (1/√α_h) · ( x(h) − β_h / √(1 − ᾱ_h) · ε̂ ) + σ_h · z
(c)  x(h−1)        = m ⊙ x_short(h−1) + (1 − m) ⊙ x_branch(h−1)
```

- **Line (a), re-noise the trunk.** Take the clean trunk Ŝ and apply the forward noising rule from "Before you read" at level h−1: `√ᾱ · Ŝ + √(1 − ᾱ) · ε`. The trunk is not carried over from the previous step. It is rebuilt from the clean values each time.
- **Line (b), denoise everything one step.** This is the standard reverse step of a diffusion model. ε̂ is the noise the model believes is in x(h); the model predicts x(0), and ε̂ is computed from that prediction by "the standard VP conversion", which is `ε̂ = (x(h) − √ᾱ_h · x̂(0)) / √(1 − ᾱ_h)`. α_h is the per-step signal factor, ᾱ_h is the product of all α up to step h, β_h = 1 − α_h, and σ_h · z is a little fresh noise (z is Gaussian, and z = 0 at the last step). In words: subtract the estimated noise, rescale, and add back a small random kick.
- **Line (c), merge with a mask.** The mask m(t) is 1 for t ≤ `t_b` and 0 after it. ⊙ is element-wise multiplication. So trunk frames come from line (a) and branch frames from line (b).

A two-line numeric example of line (a). Toy numbers for illustration, not from the paper. Suppose one trunk value is 10.0 (say, the ego car's x-position at t = 2 s in the model's coordinates).

- Early in sampling, ᾱ = 0.25: the overwritten value is 0.5 · 10.0 + 0.87 · ε. With ε = 0.4 that is 5.35. The trunk is still mostly hidden in noise, like everything else in the sample.
- At the last step, ᾱ = 1: the value is exactly 10.0. The trunk frames end as Ŝ, with no error.

Why not simply paste the clean trunk in at every step? Because the network was trained on samples whose noise level is the same everywhere it is noisy. A sequence that is perfectly clean for 4 s and very noisy afterwards, with a mismatch at the seam, is not what a step-h sample looks like. Re-noising keeps the input statistically consistent, and the branch that the model paints continues smoothly from the trunk. (The paper's ablation "direct assignment" seems to be this paste-in variant; see Results.)

One presentation detail: Algorithm 1 is written as the classic DDPM update, while the implementation section says sampling uses DPM-Solver++. Our reading is that the algorithm box shows the idea and the solver replaces line (b) in practice.

![Figure 1, bottom row. Left, blue frame: one trunk, the 0–4 s motion of every predicted agent. Red frames, left to right: the 4–8 s branches start as pure noise spread over the whole intersection, contract step by step, and end as clean curves that continue the trunk. In the last frame the labels 1, 2 and 3 mark three different end points on the vertical lane in the middle. (From the paper.)](fig6.jpg)

The strip above shows the reverse process on a real intersection. Look at the second panel: at the start nothing is known about the branches. By the fourth panel each agent's cloud has narrowed to a band that begins where its trunk ends. In the last panel the three numbered points lie at different distances along the same lane, the one the orange ego box is in. Our reading is that these are three branches of the ego car that differ mainly in how far it gets, that is, in speed.

Running the loop N times with different starting noise gives N futures `Λ(k,n) = [Ŝ_k, B(k,n)]` that are identical for 4 s and differ afterwards. With K = 3 and N = 3 that is at most 9 futures per cycle.

### Step 5: Score across futures

**In:** for each surviving trunk k, N joint futures. **Out:** one ego trajectory for the whole cycle.

**Who are the candidates?** Each of the N futures of group k contains an ego trajectory. Those N ego trajectories are the candidate set of group k. No extra ego samples are drawn: the paper says candidates are "obtained exclusively by reusing the ego branches produced by `G_full`". So there are at most K · N = 9 ego candidates in total.

**The formal objective.** The paper first splits the cost of an ego trajectory τ in a future Λ into a trunk part and a branch part:

```
J(τ | Λ) = J_shared(τ on 0–4 s | Λ) + J_branch(τ on 4–8 s | Λ)
J_k(τ)   = J_shared(τ on 0–4 s | Ŝ_k) + R( J_branch(τ | Λ(k,1)), …, J_branch(τ | Λ(k,N)) )
```

The first line says the cost has a near part and a far part. The second says: inside group k the near part is the same for every candidate, and the far part is evaluated in all N futures and combined by a "risk aggregator" R. R could be the worst case, a weighted mean, or something else. This paper sets R to the **equal-weight mean**.

**What is actually computed.** For each candidate τ of group k and each future n:

```
E(k,n)(τ) = PDM_8s( τ | Λ(k,n), scene )        n = 1 … N
Ē_k(τ)    = (1/N) · Σ_n E(k,n)(τ)
```

In words: put ego candidate τ into future n, where the neighbours move as sample n says, and compute the full 8 s PDM score. Do that for all N futures and average. Ē_k(τ) answers "how good is this ego plan on average, if any one of the N imagined futures turns out to be real?"

Note the cross-evaluation. Candidate τ came out of future 1 together with neighbours that fit it. It is now also tested against the neighbours of futures 2 and 3, which were generated without knowing about τ's ending. That is the whole point: a continuation that only works if the neighbours cooperate in one particular way scores badly in the other columns.

**Selection in two levels.**

```
τ̃_k = argmax over candidates of group k of  Ē_k(τ)     best in each group
k*  = argmax over k of  Ē_k(τ̃_k)                        best group
```

The final plan is τ̃ of group k*. A two-line numeric example. Toy numbers for illustration, not from the paper. In group 1 the three candidates average 0.62, 0.79 and 0.76, so its champion has 0.79. In group 3 the best average is 0.74. Group 1 wins, and its 0.79 candidate is executed.

**How much work is this per cycle?** By our count, up to K = 3 trunk scores over 4 s, then K · N · N = 27 PDM evaluations over 8 s. The paper reports no timing.

**Why the mean and not the worst case?** The paper says the mean "mitigates worst-case over-conservatism": one pessimistic sample should not freeze the car. The worked example below shows the difference on numbers. Note also that the practical score is the PDM score over the full 0–8 s, not a separate branch cost; since all candidates of a group share the trunk, the 0–4 s part contributes equally to each of them.

### Step 6: Track

**In:** the selected 8 s ego trajectory. **Out:** throttle, brake and steering.

A generated trajectory is a list of poses, and nothing forces it to be exactly drivable. So the result is first "projected to a kinematic bicycle model to ensure trackability". A kinematic bicycle model treats the car as two wheels on a rigid bar with a limited steering angle, so after projection the path respects a car's turning limits. A low-level LQR controller (a linear feedback controller) then turns the trajectory into control commands. The same LQR tracker and limits are used for all methods in the benchmark.

**All settings in one place.**

| Item | Value |
|---|---|
| History / horizon / rate | 2 s / 8 s / 10 Hz |
| Agents in context / agents predicted | ego + 32 nearest within 100 m / ego + 10 nearest |
| Branching time `t_b` | 4 s, "following the time horizon used in PDM's hybrid setup and scoring scheme" |
| Trunks K / branches per trunk N | 3 / 3 |
| Training data | about 1M nuPlan clips |
| Training | 300 epochs, global batch 512, learning rate 5 × 10⁻⁴ with a 5-epoch warm-up |
| Hardware and time | 4× RTX 4090, about 2 days |
| Diffusion | VP schedule, x(0)-prediction, DPM-Solver++; number of steps H not given |
| Trunk-condition dropout in `G_full` | 0.5 |

## Worked example

**Part 1. Why the mean changes the decision.** Toy numbers for illustration, not from the paper. Scores run from 0 to 1. The trunk "ease off slightly for 4 s" has passed the filter. A parked car ahead may back out. `G_full` produced three futures and, with them, three ego branches.

| Ego branch (4–8 s) | Future 1: the car stays | Future 2: backs out slowly | Future 3: backs out fast | Mean |
|---|---|---|---|---|
| A. Speed up again | 0.95 | 0.90 | 0 (collision) | 0.62 |
| B. Hold the reduced speed | 0.90 | 0.88 | 0.60 (hard braking) | 0.79 |
| C. Brake to a stop | 0.70 | 0.72 | 0.85 | 0.76 |

Each row is one ego candidate, each column one generated future, and each cell is one 8 s PDM evaluation: nine evaluations for this trunk. Three rules give three answers.

- **Most likely future only** (Future 1): picks A, because 0.95 is the best number in that column. If the car backs out fast, A crashes.
- **Worst case**: picks C, whose lowest score (0.70) is the highest. The car stops for a neighbour that usually stays, the over-conservatism the paper wants to avoid.
- **Mean over futures** (CoPlanner): picks B. It is slightly worse than A if the car stays, and it does not crash in any future.

Now the part that the table does not show. Whichever of A, B or C wins, **the car drives the same first 4 s**, "ease off slightly". In the next cycle the parked car has either started to move or not, the new samples reflect that, and the choice between speeding up and braking is made with better information. That is the contingency idea: decide late what can be decided late.

**Part 2. What the paper shows.** Figure 3 has three nuPlan scenes. The top row is the moment of the decision, the bottom row the same scene a little later.

![Figure 3. Top row: trunks in green, branches in red. In (a-1) the green labels 1–3 mark different trunks at an intersection. In (b-1) and (c-1) several branches leave one trunk; we read a label such as "1-2" as branch 2 of trunk 1. Bottom row: later, fewer options are left, and (c-2) has a single one. (From the paper.)](fig3.jpg)

Column (a) shows the first kind of multimodality, **between trunks**: at this intersection `G_shared` itself produces three different 4 s segments (green 1, 2, 3 in (a-1)), and a moment later only two (green 1, 2 in (a-2)). Columns (b) and (c) show the second kind, **between branches of one trunk**. They are enlarged below.

![Figure 3, column (b), enlarged. Top (b-1): inside the intersection three red-numbered branch endings 1, 2, 3 fan out in different directions. Bottom (b-2): the same intersection later. Only ending 1 is left there, and a new set of labels has appeared further down the road on the right. (From the paper.)](fig8.jpg)

In (b-1) the lines are coloured by time, blue first and red or yellow last, so the red numbers sit on the late ends of the lines, where branches differ. The three endings leave the middle of the intersection in visibly different directions. In (b-2) the fan inside the intersection has shrunk to ending 1.

![Figure 3, column (c), enlarged. Top (c-1): two trunks (green 1 and 2) lie almost on top of each other; from trunk 1, branch 1-2 turns into the side road while branches 1-1 and 1-3 stay on the main road. Bottom (c-2): later, a single line labelled 1 continues along the main road. (From the paper.)](fig9.jpg)

Column (c) is the cleanest example of late branching. In (c-1) the two trunks are nearly identical for the first seconds, then the red tips split at the junction: one into the side road (1-2), two straight on (1-1, 1-3). In (c-2) the vehicle has passed the decision point and the side-road branch is gone. The paper does not say which agent each coloured line belongs to, so we do not name one.

In the top row the interaction is still open (the paper lists merges, lane changes and unprotected turns), so several branches fan out from each trunk. The car executes the trunk, which is the same whichever branch wins. In the bottom row the unlikely branches are gone, which the authors attribute to right of way, map topology and social constraints. No extra logic prunes them: the scene has changed, and the generator stops producing futures that no longer fit.

## Results

All numbers come from the official nuPlan closed-loop simulator, with the same LQR tracker for every method. The splits are Test14-hard (272 scenarios), Test14 (261) and Val14 (1,118). Each is run with non-reactive (NR) and reactive (R) traffic. The metric is the nuPlan score, 0–100, higher is better, averaged over scenarios.

"w/o refine" uses the learned planner's output as it is. "w/ refine" adds a refinement post-processor from earlier work; the paper cites the PDM paper and a mixture-of-experts planner for it and gives no further detail. The authors retrained Diffusion Planner "w/o refine" on their own data split of about 1M clips; the "w/ refine" baselines are published numbers.

**Reference: the human log**

| Planner | Test14-hard NR / R | Test14 NR / R | Val14 NR / R |
|---|---|---|---|
| Log-replay (expert) | 85.96 / 68.80 | 94.03 / 75.86 | 93.53 / 80.32 |

**Learning-only planners**

| Planner | Test14-hard NR / R | Test14 NR / R | Val14 NR / R |
|---|---|---|---|
| PDM-Open | 33.51 / 35.83 | 52.81 / 57.23 | 53.53 / 54.24 |
| UrbanDriver | 50.40 / 49.95 | 51.83 / 67.15 | 68.57 / 64.11 |
| PlanTF | 69.70 / 61.61 | 85.62 / **79.58** | 84.27 / 76.95 |
| PLUTO w/o refine | 70.03 / 59.74 | 89.90 / 78.62 | 88.89 / 78.11 |
| Diffusion Planner w/o refine | 72.39 / 61.21 | 87.33 / 75.51 | 86.87 / 75.30 |
| **CoPlanner w/o refine** | **76.82 / 64.47** | **90.31** / 78.81 | **89.48 / 79.00** |

**Rule-based and hybrid planners (learned + refinement)**

| Planner | Test14-hard NR / R | Test14 NR / R | Val14 NR / R |
|---|---|---|---|
| IDM | 56.15 / 62.26 | 70.39 / 74.42 | 75.60 / 77.33 |
| PDM-Closed | 65.08 / 75.19 | 90.05 / 91.63 | 92.84 / 92.12 |
| PDM-Hybrid | 65.99 / 76.07 | 90.10 / 91.28 | 92.77 / 92.11 |
| GameFormer | 68.70 / 67.05 | 83.88 / 82.05 | 79.94 / 79.78 |
| PLUTO | **80.08** / 76.88 | 92.23 / 90.29 | 92.88 / 76.88 |
| Diffusion Planner w/ refine | 78.87 / **82.00** | **94.80** / 91.75 | 94.26 / 92.90 |
| **CoPlanner w/ refine** | 76.05 / 78.59 | 93.47 / **92.00** | **94.45 / 93.13** |

Bold marks the best value of a column within its table.

**Ablations on Val14 reactive.** Every column is "higher is better", so a collision value of 98 means few collisions. "Drivable" is drivable-area compliance. The first two rows are without refinement, the rest with it.

| Variant | Score | Collisions / TTC / Drivable | Comfort / Progress |
|---|---|---|---|
| Diffusion Planner | 75.30 | 95.57 / 91.50 / 96.69 | 85.50 / 89.17 |
| CoPlanner | 79.00 | 96.14 / 92.27 / 97.66 | 88.14 / 90.84 |
| Single PDM score, 4 s | 92.95 | 98.21 / 93.38 / 99.73 | 92.67 / 99.64 |
| Single PDM score, 8 s | 91.97 | 98.73 / 95.20 / 99.64 | 89.04 / 98.37 |
| Contingency score, regular sampling | 92.89 | 98.26 / 93.38 / 99.73 | 91.68 / 99.64 |
| Contingency score, direct assignment | 93.03 | 98.35 / 94.63 / 99.82 | 94.19 / 99.02 |
| Contingency score, pivot-conditioned | **93.13** | 98.26 / 94.81 / 99.73 | 94.28 / 99.19 |

The three "contingency score" rows differ only in how the futures are generated. **Regular sampling** draws complete futures independently, with no shared trunk. **Direct assignment** "re-assigns the short-term segment at every frame"; the paper describes it in that one phrase, and our reading is that the clean trunk is pasted in without re-noising. **Pivot-conditioned** is the method of Step 4.

![Figure 4. Three ways to generate the futures, in two scenes (rows). Look inside the red boxes. Left, regular sampling: the fan of futures spreads from the start. Middle, direct assignment: a narrower fan, but in two separate places. Right, pivot-conditioned: one compact fan that opens late. In total score the three differ by only 0.24 points. (From the paper.)](fig4.jpg)

How to read these numbers:

- **The headline comparison is the first two ablation rows.** Diffusion Planner and CoPlanner share the DiT backbone, the training recipe and the data, and CoPlanner is 3.7 points higher with every sub-metric up (collisions +0.57, TTC +0.77, drivable +0.97, comfort +2.64, progress +1.67).
- **But two things change at once in that row.** CoPlanner without refinement still has its trunk filter, its emergency brake and its PDM-based choice among up to nine candidates. A rule-based score that mirrors the benchmark metric is therefore part of the 79.00, and the paper has no row that separates "two-stage generation" from "selection by PDM score". This is our reading; the paper credits the two-stage design.
- **Without refinement, CoPlanner leads the learned planners in five of six columns.** The exception is Test14 reactive, where PlanTF has 79.58 and CoPlanner 78.81.
- **Refinement is worth far more than the method.** On Val14 reactive, CoPlanner goes from 79.00 to 93.13 with refinement, a jump of 14 points. Against that, the lead over Diffusion Planner with refinement is 0.23 points (93.13 vs 92.90), and the purely rule-based PDM-Closed already scores 92.12.
- **On Test14-hard the method loses with refinement.** CoPlanner has 76.05 / 78.59 against 80.08 for PLUTO (NR) and 82.00 for Diffusion Planner (R). The authors blame their reliance on the PDM score, which is known to be less informative on that split.
- **A longer scoring window alone hurts.** Scoring one future over 8 s instead of 4 s lowers the total from 92.95 to 91.97. Collisions and TTC improve, but comfort falls from 92.67 to 89.04 and progress from 99.64 to 98.37, because the planner brakes early for distant conflicts that may never happen. Averaging the 8 s score over several futures brings comfort to 94.28 and the total to 93.13.
- **Averaging needs the shared trunk to pay off.** With regular sampling the contingency score reaches 92.89, slightly below the plain 4 s PDM score (92.95). Only with a shared trunk (direct assignment 93.03, pivot-conditioned 93.13) does it pass that baseline.
- **Why the human log scores low in reactive mode.** Log-replay gets 80.32 on Val14 reactive against 93.53 non-reactive. Our reading: the replayed ego car cannot respond when the IDM agents around it behave differently from the recording.
- **Treat one value with care.** PLUTO's Val14 reactive score is printed as 76.88, identical to its Test14-hard reactive score. This may be a copy error in the paper's table (our reading).

## Limitations

What the authors state:

- The planner can still fail when all sampled futures are infeasible. The only fallback is emergency braking.
- Futures are averaged with equal weights. The aggregator "does not model scenario likelihoods or calibrated uncertainty", so a rare branch counts as much as a common one.
- `t_b` is fixed at 4 s for every scene, and the cost of evaluating many branches "can be further reduced".
- The reactive agents are simple (IDM) and there are no real-world tests; both are listed as future work, together with feasibility-aware guidance during denoising.

What we notice:

- **The main gain is confounded.** As explained above, the 3.7 points mix two-stage generation with PDM-based filtering and selection. The claims that the split "lowers conditional entropy", "simplifies credit assignment" and "reduces imitation bias" are stated, not measured.
- **No stability metric.** The paper's motivation is plan flipping between cycles, but nothing in the tables measures it. Comfort is the closest proxy.
- **No runtime numbers.** Per cycle there are K = 3 trunk samples, K · N = 9 branch samples and, by our count, up to K · N · N = 27 PDM evaluations over 8 s. The number of denoising steps is not given either.
- **Small margins, no error bars.** The contingency score gains 0.18 points over the plain 4 s PDM score, and pivot conditioning beats direct assignment by 0.10.
- **Text and tables disagree in three places.** The text says refinement "consistently adds further gains", but on Test14-hard non-reactive the refined planner scores 76.05, below the unrefined 76.82. The text says pivot conditioning has the highest safety scores of the three samplers, but direct assignment has the higher collision score (98.35 vs 98.26). And the abstract says CoPlanner "consistently surpasses" the state of the art on Val14 and Test14, while on Test14 non-reactive Diffusion Planner with refinement is ahead (94.80 vs 93.47); the conclusion words it more carefully.
- **Few candidates.** At most nine ego trajectories are compared per cycle, all of them samples of the generator.
- **Missing ablations.** K, N, `t_b` and the mean (versus worst case or a weighted mean) are never varied, and the refinement module is not described.
- **Simulation only.** Kinematic feasibility comes from a later bicycle-model projection, not from the generator.

## Questions you might have

**Q. Why average the futures instead of planning for the worst one?**
With the worst case, one unlucky sample decides everything, and a generative model will sometimes produce an unlikely future. The paper wants to avoid that "worst-case over-conservatism". The mean has its own weakness, which the authors admit: every future gets the same weight, because the model gives no probabilities for its samples. The paper never compares the two rules experimentally, so the choice is argued, not measured.

**Q. `G_full` already receives the clean trunk as a condition. Why also overwrite the trunk at every step?**
Conditioning is a strong hint, not a guarantee. The model was even trained with the condition masked half of the time, and it outputs all 8 s, so its own version of the first 4 s could drift from the given trunk. Overwriting the trunk frames makes them exactly equal to Ŝ in every sample. This explanation is our reading; the paper states only that the mask "guarantees that all futures share the same near-term execution".

**Q. Is the car locked into the trunk for 4 s?**
No. The paper describes a loop that runs "at each cycle": new trunks are sampled, filtered and branched every time. The trunk is the part of the plan that is the same in all futures of this cycle, and only its beginning is driven before the next cycle. What the paper does not show is how similar consecutive trunks are, which is exactly the stability it argues for.

**Q. Where do the 3.7 points over Diffusion Planner really come from?**
The paper says: from generating a short trunk first and completing it afterwards. Our reading is that it cannot be told from the tables. CoPlanner without refinement also drops trunks with a zero PDM score, brakes when all fail, and picks among candidates by PDM score, and PDM score is modelled on the benchmark's own metric. A row "Diffusion Planner with nine samples and the same selection" would settle it and is missing.

**Q. Why does scoring 8 s of one future make things worse, when more look-ahead should help?**
Because a single predicted future is treated as certain. A conflict at second 7 in that one sample makes the planner brake now, although in most other futures it would not happen. Table II shows the pattern: collisions and TTC go up, comfort drops by 3.6 points and the total falls. Averaging over several futures keeps the look-ahead but lets a conflict count only as often as it appears.

**Q. How is this different from classical contingency MPC?**
The structure is the same: one shared first segment, several later branches. The difference is where the futures of the other agents come from. In the classical planners the paper cites, they are fixed forecasts given to the optimizer. Here they are generated jointly with the ego trajectory by the same model, so each sampled future is one coherent scene. The price is that nothing is optimized: the ego plan is the best of a handful of samples.

**Q. What would I need to run this myself?**
The nuPlan dataset and simulator, about 1M training clips, two DiT models and roughly two days on four RTX 4090 cards, plus a PDM-score implementation for the filter and the scorer. The code was not released at the time of the paper. Several things would have to be guessed: network sizes, the number of denoising steps, and the refinement module.

## Practical lens

**Where it fits a parking stack.** A learned committed-trajectory planner (IROS 2023) learned a distribution of committed trajectories and let a sampling-based planner draw from it. CoPlanner comes at the same concern from the other side. In that design the network only says where to look, and the planner owns collision checking and kinematics. In CoPlanner the network generates the trajectories and a rule-based scorer picks one. Both want the near part of the plan stable and the far part open. What plugs into a sampling-based parking stack most directly is not the diffusion model but the scoring rule: evaluate each continuation against several predicted futures and take the mean.

**What would break on a real car.**

- **Speed and horizon.** At parking speed, 8 s covers only a few metres, and a multi-point turn needs reverse gear and cusps that nuPlan road driving barely contains.
- **Feasibility in narrow spaces.** "Project onto a bicycle model, then track with LQR" can turn a collision-free sample into a colliding one when the margin is a few tens of centimetres. An exact collision check on the path that is really executed is needed.
- **The scorer.** PDM score is built for lanes, routes and traffic rules. A parking lot has none of the lane structure it relies on, so the evaluator would have to be rewritten before any of this runs.
- **Compute.** Nine diffusion samples and up to 27 long evaluations per cycle, with no timing reported, is an open risk on an onboard computer.

**What you could try in a week.** Take the scoring idea without the diffusion model. In a sampling-based parking planner, keep the committed segment fixed and evaluate each candidate continuation against two or three hand-made futures of a car in the aisle (stays parked, backs out, drives past). Compare the mean over futures with scoring against the single most likely future on replan stability (how often the executed trajectory flips between cycles) and on collisions in simulation. Reporting the flip rate would already be more than this paper measures.

**Paper opportunity.** "Contingency-aware learned sampling": learn the distribution of continuations conditioned on the committed prefix, with the same masked-conditioning trick, sample from it inside a sampling-based planner, and score across predicted futures. This keeps the planner's collision and kinematic guarantees and adds the fallback branches that CoPlanner shows are worth having. Choosing the branching point per scene, which the authors leave open, would fit a parking lot well.

## Key terms

- **Contingency planning**: planning one shared near-term motion with several later branches, one per possible future, so that a fallback is ready.
- **Generation-then-evaluation**: sample many candidate trajectories, score them, execute the best.
- **Trunk (shared short-term segment, anchor)**: the 0–4 s joint motion of all predicted agents that every future of one group has in common.
- **Branching time `t_b`**: the time up to which all futures of a group share one trunk. Here 4 s of an 8 s horizon.
- **Pivot-conditioned diffusion**: inpainting-style sampling that re-noises and writes back a fixed trunk at every step while the model denoises only the later frames.
- **x(0)-prediction**: training the denoiser to output the clean sample directly instead of the noise.
- **PDM score**: a rule-based score from the PDM planner that mirrors the nuPlan metrics (collisions, TTC, drivable area, comfort, progress).
- **NR / R**: other agents replay the log (non-reactive) or follow IDM (reactive).
