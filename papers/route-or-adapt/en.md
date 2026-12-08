> **TL;DR** A diffusion planner with one shared adapter and four region-specific "expert" adapters is taken to three maps it has never seen. Choosing a better expert per scene barely helps: even a perfect oracle cuts the mean lateral offset by only 0.9 m, and none of eight practical routing schemes beats "always use the same expert". Fine-tuning on 20 scenes from the new region while replaying old scenes cuts the fleet-mean offset from 12.4 m to 6.9 m. The catch: these are open-loop numbers, and a related fine-tuning test on nuPlan made closed-loop driving worse.

| At a glance | |
|---|---|
| **Task** | Take a learned driving planner trained on four sites to a region it has never seen, and decide whether to pick among its existing experts or to update its weights |
| **Input → output** | Autoware scene (ego state, lanelet map, route, neighbors, traffic lights) → an 8 s trajectory at 10 Hz; four candidates, one per expert adapter |
| **Core idea** | Measure the oracle headroom of expert selection first. It is about 1 m, so effort goes into adapting the adapters with 20 map-only scenes plus replay of old scenes |
| **Tested on** | Three held-out maps in Aichi, Japan (open loop), nuPlan leave-one-city-out (open and closed loop), two real-vehicle runs of the base planner |
| **Headline result** | Oracle selection gains 0.9 m; joint replay lowers the fleet-mean lateral offset from 12.4 m to 6.9 m with about 1 m of forgetting. Open loop only |
| **Code** | github.com/tlab-wide/RouteOrAdapt: weights, scene splits, evaluation pipeline and per-scene results. The maps are proprietary |

## Why this paper

Every team that moves a learned planner to a new site faces this. The planner was trained on campus A and suburb B, and tomorrow it has to drive in park C. Do you keep a library of models, one per site, and build something clever that picks the right one? Or do you collect a little data at the new site and update the model?

The paper is unusual in two ways. It runs on an Autoware-based stack trained on real sites in Japan, and it reports mostly negative results with careful statistics. It is a good model of how to ask "is this worth building?" before building it, and of how a metric that looks fine can fool you.

## Before you read

- **Diffusion planner and reward fine-tuning.** A diffusion planner starts from random noise and removes it step by step until a trajectory remains. It is first trained to reproduce driving data. Here it is then fine-tuned to maximize a hand-written reward: the sampler is made deterministic and differentiable, so the gradient of the reward of the final trajectory can flow back through all denoising steps into the weights. The paper calls this reward back-propagation.
- **LoRA adapter.** A small low-rank weight update added on top of a frozen network. A layer with weight matrix W₀ becomes W₀ + B·A, where A and B are two thin matrices with r rows or columns (r is the rank). Adapters are cheap to train, and you can switch one on or off or swap it for another without touching the base model.
- **ODD, routing and adaptation.** An ODD (operational design domain) is the region and conditions a driving system was built and validated for. In this paper an ODD is simply a site: one campus, one suburb. Routing (expert selection) keeps all weights fixed and decides at test time *which* expert's output to use. Adaptation changes the weights. Routing needs no training but can never be better than the best existing expert.
- **Forgetting and replay.** Fine-tune a network on new data only, and it gets worse on the old data. Replay mixes old training scenes into the fine-tuning batches to prevent that.
- **Open loop vs. closed loop.** Open loop scores a single planned trajectory. Closed loop lets the planner drive in a simulator, so its own errors change what it sees next. A planner can improve in one and get worse in the other.

## The problem

The planner has a **shared** LoRA adapter plus four **per-ODD expert** adapters, one for each training site: ODD-Hongo (the University of Tokyo's Hongo campus), ODD-Kashiwa (suburban), ODD-Shalun (a controlled test site) and ODD-Nagoya (Nagoya University campus). The per-site structure lets each region be updated or rolled back on its own.

It is then deployed on three held-out maps, all in Aichi Prefecture, 11–17 km from ODD-Nagoya.

![Figure 14. The three held-out maps. Knowledge Hub (a research campus loop) and Ishiodai (a suburban district) have paired lanes in opposite directions, like every training site. Morikoro (an open park) is a web of winding single paths with no paired opposing lanes, and that is where the planner fails worst. Note the different scale bars. (From the paper.)](fig3.jpg)

| Option at a new site | What it needs | The open question |
|---|---|---|
| Route: pick one of the four experts per scene | No training, only a selector | Is any existing expert good enough here? |
| Mix: average the experts' weights | No training | Does a blend of four sites resemble a fifth? |
| Adapt: fine-tune the adapters | Some data or augmentation, a few minutes of training | Will it forget the old sites? |

**The metric.** Each plan is 8 s at 10 Hz, 80 points (x_t, y_t), written in the ego frame aligned with the starting lanelet. Two formulas define everything that follows.

```
o(τ) = max over t of |y_t|                         lateral offset of one plan
ō    = (1/3) · Σ over maps · (mean of o over that map's scenes)      fleet mean
```

The lateral offset is the largest sideways coordinate along the plan. The fleet mean averages the three maps with equal weight, however many scenes each has. A small example (ours): if the three map means are 4.5, 4.8 and 31.9 m, the fleet mean is (4.5 + 4.8 + 31.9) / 3 = 13.7 m, which is the static default's number in the paper. One bad map dominates.

Keep in mind what this measures: sideways displacement relative to the *initial* lane axis, not distance to the route centerline or to a human trajectory.

## Key idea

**Measure the headroom before building the selector.** Ask an oracle: if you always picked, for each scene, the expert whose trajectory has the lowest offset, how much would you gain over the default?

```
H_oracle = mean over scenes of [ o(static default) − min over experts of o(expert) ]
```

In words: the average improvement of a perfect per-scene selector. If this number is small, no router restricted to the four candidates can help much, and the effort should go into changing the model. The paper is careful about the scope: the bound applies to selecting among the four trajectories, not to mixing weights or fine-tuning.

**An analogy.** You own road maps of four cities and land in a fifth. If even the best of the four maps, chosen street by street by someone who knows the answer, still gets you lost, then a smarter way of choosing between the maps is wasted effort. You need to draw a bit of the new city.

| | Routing | Adaptation (joint replay) |
|---|---|---|
| What changes | Which candidate is used | The adapter weights |
| Data from the new region | None | 20 scenes (maps and routes, no driving logs) |
| Best case here | −0.9 m (oracle) | 12.4 m → 6.9 m |
| Risk | A bad selector is worse than no selector | Forgetting the old sites, unless old scenes are replayed |

## How it works

```flow
1. Generate four candidates | The base diffusion planner runs with the shared adapter plus each of the four experts in turn.
2. Try to route | Eight selectors choose among the four candidates; compare each with the static default and with a per-scene oracle.
3. Try to mix | Average the expert weights according to geographic distance to the deployment location.
4. Repair without target data | Fine-tune only the shared adapter on rotated, warped and boundary-dropped training scenes.
5. Adapt with 20 target scenes | Fine-tune the whole adapter stack on 20 new-region scenes plus 200 replayed training scenes.
6. Check for traps | Trajectory diagnostics, nuPlan closed loop and two real-vehicle runs.
```

![Figure 1. The setup, in Autoware's Generator–Selector architecture. Left: the scene observation. Middle: the generator, a base diffusion planner with a shared module and four per-ODD experts, emits K = 4 candidate trajectories. Right: the selector picks one, using one of eight routing schemes or the static default (dark blue), and a Safety Gate checks hard limits. Bottom: the three mechanisms that change the generator's weights instead. (From the paper.)](fig1.jpg)

Figure 1 is the map of the whole paper. Steps 1–2 live in the top row (generate, then select). Steps 3–5 are the three numbered boxes at the bottom: they do not select, they change the generator.

### Step 1: Generate four candidates

**The base planner** is the Diffusion-Planner model with 14.5 million parameters: an encoder (7.4 M) and a DiT decoder (7.1 M). All of it is frozen.

**The adapters** are LoRA updates on the MLP linear layers of the decoder only (16 layers). Attention and normalization layers are left alone.

| Module | Rank | Trainable parameters |
|---|---|---|
| Shared adapter | 4 | 78,368 |
| Four expert adapters | 8 each | 626,944 in total |
| Whole adapter stack | | 705,312, about 4.6% of the model |

To see why LoRA is small, take a 512 × 512 layer (our toy size): it has 262,144 weights. A rank-4 update B·A needs only 4 × 512 + 512 × 4 = 4,096 numbers.

**Sampling.** The trajectory is produced by DPM-Solver++ with 10 second-order denoising steps. The sampler is deterministic and differentiable from end to end, which is what Step 5 relies on.

**Four candidates.** For each scene the shared adapter is switched on together with one expert at a time, giving K = 4 trajectories.

**The static default.** Always use the expert of the geographically nearest training site. For all three held-out maps that is ODD-Nagoya, which also happens to be the best single expert on them. This is the baseline everything is compared with.

**A Safety Gate** after the selector rejects trajectories that break hard limits on lateral offset, braking distance or forward progress. All numbers in the paper are measured before the gate.

### Step 2: Try to route

**First the oracle.** On the 24 scenes of Pool A, the mean offset over scenes is 16.04 m for the static default and 15.15 m for the oracle: a headroom of 0.9 m (p = 0.012). On a larger pool of 104 scenes it is 1.34 m (bootstrap interval 0.7–2.2 m), and on Pool B 1.1 ± 0.5 m. So before any selector is built, the ceiling is known: about one meter out of sixteen.

**Then eight routing schemes**, grouped by the signal they use.

| Signal | Scheme | How it chooses |
|---|---|---|
| Scene features | Scene-conditioned MLP | A two-hidden-layer network on lane count, curvature, lane length, lane spread, neighbor speed, route-lane count and ego state |
| Geometry | Lane-following | The candidate closest to the nearest route-lane centerline |
| Agreement | Self-consistency (plain and normalized) | The expert whose 5 samples agree most with each other (mean pairwise distance) |
| Calibrated uncertainty | Conformal corridor | A split-conformal score calibrated on training scenes; abstains when unsure and falls back to weight mixing |
| Loss | Denoising-loss | The expert with the lowest diffusion denoising loss |
| Reward | Reward-supervised gate; reward-as-scorer | A gate trained on realized offset; or the planner's own training reward |

**Why each one fails** (appendix M and K).

| Scheme | What goes wrong on the held-out maps |
|---|---|
| Scene-conditioned MLP | 100% validation accuracy at telling the four training sites apart, but it sends 9 of 10 Ishiodai scenes and 5 of 10 Morikoro scenes to ODD-Hongo |
| Self-consistency | Agreement is highest for small, timid trajectories, so it in effect selects the shared module alone |
| Denoising-loss | Its rank correlation with the realized offset is 0.172 (Kendall τ), below the authors' preregistered threshold of 0.2 |
| Conformal corridor | Abstains on every scene at threshold T = 5 m; at T = 15 m it is just the weight mixture of Step 3 |
| Reward-supervised gate | Over 50 seeds it puts 0.967 of its weight on ODD-Nagoya: it relearns the static default |
| Reward-as-scorer | Picks ODD-Shalun in 20 of 24 scenes; agreement with the oracle is 0.125, half of random guessing (0.25) |

**Can the best expert be predicted at all?** The authors train simple classifiers (logistic regression, k-NN, SVM) to predict the oracle's choice from 8 hand-made scene features or from the planner's 256-dimensional encoder embedding. They reach exactly the accuracy of always guessing the most common answer: 0.667 on 24 scenes and 0.625 on 104. Adding features makes it worse: with 38 features the classifier separates the training sites perfectly and its routing accuracy on the held-out maps falls from 0.375 to 0.250, which is chance.

The conformal method has its own problem. Conformal prediction assumes that calibration data and test data are exchangeable (drawn alike). A permutation test on the residuals rejects that (p = 0.0035): the mean residual in the new region differs from the mean calibration residual by 18.15 m.

### Step 3: Try to mix

Steps 3, 4 and 5 are the three weight-changing mechanisms, drawn side by side in Figure 2 as panels A, B and C.

![Figure 2. The three constructive mechanisms. (A) Geographic mixing: each expert's weights are weighted by its distance to the deployment location on the globe. (B) Shared-adapter repair: training scenes are rotated, warped or lose a lane boundary, and only the shared module is fine-tuned. (C) Joint replay: 200 training scenes and 20 target-region scenes go into mixed batches that fine-tune the shared module and the experts. (From the paper.)](fig4.jpg)

If choosing one expert does not help, maybe blending them does (panel A). The weights of the four merged experts W_d are averaged with coefficients that depend on where the car is:

```
W(ℓ) = Σ_d α_d(ℓ) · W_d,        α_d(ℓ) = exp(−dist(ℓ, μ_d) / τ)  /  Σ_j exp(−dist(ℓ, μ_j) / τ)
```

ℓ is the deployment GPS position, μ_d the center of training site d, dist the great-circle distance, and τ a temperature in kilometers. This is a softmax over negative distance: near sites get large coefficients. A small τ gives all weight to the nearest site, and a very large τ gives an even blend. The paper calls this the vMF mixture and tries τ = 1, 10, 50 and 200 km.

A numeric example with round distances that we chose to roughly reproduce the paper's weights (they are not stated in the paper): Nagoya 15 km, Hongo 245 km, Kashiwa 265 km, Shalun 2,000 km, τ = 200 km.

| Site | exp(−dist / τ) | α |
|---|---|---|
| ODD-Nagoya | exp(−0.075) = 0.928 | 0.62 |
| ODD-Hongo | exp(−1.225) = 0.294 | 0.20 |
| ODD-Kashiwa | exp(−1.325) = 0.266 | 0.18 |
| ODD-Shalun | exp(−10) ≈ 0.00005 | 0.00 |

The paper's weights for Morikoro at τ = 200 km are (0.20, 0.18, 0.00, 0.62) for Hongo, Kashiwa, Shalun and Nagoya. At τ = 1, 10 or 50 km the mixture is one-hot on ODD-Nagoya, so it equals the static default.

**Result.** At τ = 200 km the mixture is slightly better on Knowledge Hub (4.02 m against 4.51 m) and Ishiodai (4.63 against 4.82) and worse on Morikoro (38.9 against 31.9). Fleet mean: 15.86 m against 13.74 m.

The appendix closes the other doors of weight averaging too, on a different evaluation slice where the static default scores 17.86 m.

| Weight-averaging variant | Fleet mean (m) | Note |
|---|---|---|
| Best single expert (ODD-Nagoya) | 17.86 | Reference |
| Greedy soup | 17.86 | Rejects every addition and ends with ODD-Nagoya alone |
| Uniform average of all four | 21.81 | |
| TIES-Merging (20% / 50% kept) | 22.51 / 22.37 | The experts' updates are nearly orthogonal (mean cosine 0.065), so there are few sign conflicts to fix |
| Coefficients learned on 20 target scenes | 22.82 | Puts 0.70 on ODD-Shalun |

No point inside the convex hull of the four experts beat the best single expert.

### Step 4: Repair without target data

The next idea changes weights but still uses no data from the new region. Only the shared adapter is fine-tuned, for 500 steps (about 4 minutes), with the same reward as in training, on 200 training scenes (50 per site) that are distorted in three ways (panel B of Figure 2).

- **Rotate.** Each lanelet is rotated by a random angle of up to ±45°.
- **Warp.** Each centerline is bent with a cubic Bezier curve by up to ±3 m.
- **Drop.** One of the two lane boundaries is removed with probability 0.5.

Why these three? The training sites have straight, paired lanes with both boundaries. The park has winding single paths. The perturbations show the shared module lane directions, curvatures and boundary layouts that the training sites lack.

| Configuration | Knowledge Hub / Ishiodai / Morikoro (m) |
|---|---|
| Static default (original shared + ODD-Nagoya) | 4.51 / 4.82 / 31.88 |
| Shared module only, original | 14.3 / 7.7 / 46.3 |
| Shared module only, repaired | 6.0 / 6.1 / 21.4 |
| Repaired shared + ODD-Kashiwa | 7.9 / 7.8 / 11.1 |
| Repaired shared + ODD-Shalun | 6.0 / 5.8 / 18.3 |
| Repaired shared + ODD-Nagoya | 11.0 / 9.5 / 12.2 |
| Repaired shared + ODD-Hongo | 24.5 / 17.6 / 50.3 |

The repaired shared module alone more than halves the Morikoro offset of the original one (46.3 → 21.4 m). With the ODD-Kashiwa expert on top it reaches 11.1 m on Morikoro, against 31.9 m for the static default. There is a price: on the two "normal" maps that combination is about 3 m worse than the static default. The fleet mean of 8.91 m in Figure 3(b) matches this row (our arithmetic).

An ablation with three seeds removes one perturbation at a time. Without rotation Morikoro goes back up to 33.1 ± 7.2 m; without the warp it is 26.3 ± 4.7 m; without the boundary drop 28.1 ± 14.0 m. Rotation matters most. The authors retract an earlier single-seed claim that the boundary drop costs nothing.

### Step 5: Adapt with 20 target scenes

**Joint replay** (panel C of Figure 2) fine-tunes the whole adapter stack (shared module and all four experts) on a mix of new and old scenes. The objective is

```
maximize over θ:   Σ over scenes x in (D_src ∪ D_tgt)  of   R_c(x)( τ_θ(x) ; x )
```

θ are the adapter weights. D_tgt is 20 scenes from Ishiodai and D_src is 200 training scenes, 50 per site, a fixed 10:1 ratio. τ_θ(x) is the trajectory the planner produces for scene x through the differentiable sampler, and R_c(x) is the reward with the weights of that scene's ODD. In words: push the adapters so that the trajectories the planner itself generates score a higher reward, on the new scenes and the old ones at once.

**The reward** is a weighted sum of 10 terms that depend only on the trajectory, the map and the route. The default weights are:

| Term | Weight | Term | Weight |
|---|---|---|---|
| Progress (clamped at 200 m) | 2.0 | Stop bias | 1.0 |
| Route deviation | 2.0 | Lateral acceleration | 1.0 |
| Curvature | 3.0 | Collision | 4.0 |
| Comfort | 0.5 | RSS obstacle | 1.5 |
| Heading error | 1.0 | RSS route | 0.5 |

Because the reward needs only the scene's map and route, **no recorded driving is required** in the new region. That is what makes "20 scenes" cheap: they are start lanelets on a map, not logged drives.

**Which adapters are active.** Training scenes use the shared adapter plus their own site's expert. Target scenes use the shared adapter alone, with ODD-Nagoya's reward weights. So the new region's signal enters through the shared module.

**The recipe.** AdamW, learning rate 5 × 10⁻⁵, gradient accumulation over 4 scenes, gradient clipping at 1.0, 500 steps, about 5 minutes on one consumer GPU. No hyperparameter was tuned on the held-out maps. (The appendix lists 862,048 trainable parameters for this run in one table and 705,312 for the adapter stack in another. It does not explain the difference.)

**Why replay?** The baselines in the Results section answer this. Fine-tuning on the 20 target scenes alone lowers the target offset just as well, but the four old sites get worse by 17–38 m in total. The 200 replayed scenes keep the old behavior in every batch.

### Step 6: Check for traps

A low offset is easy to get for the wrong reason, so the authors add checks.

**Two collapse diagnostics.**

- σ²_K: the variance across K samples for the same scene. If it drops by orders of magnitude, the planner has lost its diversity.
- Cross-scene L2: the mean distance between trajectories of *different* scenes, each shifted to its own start. Different scenes should give different trajectories, and healthy models score 105–150 m. A small value means the planner outputs the same shape whatever it sees.

Forward progress over 8 s completes the picture: a car that barely moves has a tiny lateral offset.

**A public benchmark.** The setup is rebuilt on nuPlan with a leave-one-city-out split and scored both open loop and in the reactive closed-loop simulator.

**A real car.** The base planner with reward-trained adapters is driven twice on the ODD-Kashiwa course, on a PIX Moving Pixkit 3.0.

![Figure 9. The test vehicle, a PIX Moving Pixkit 3.0: an electric drive-by-wire chassis with four 3 kW in-wheel motors, four-wheel steering and a software speed limit of 40 km/h. (From the paper.)](fig8.jpg)

## Worked example

**Part 1. What oracle headroom means.** Toy numbers for illustration, not from the paper. Three scenes, four experts, lateral offset in meters. The static default is expert D.

| Scene | A | B | C | D (default) | Oracle picks |
|---|---|---|---|---|---|
| 1 | 9 | 7 | 12 | 5 | D: 5 |
| 2 | 6 | 8 | 10 | 7 | A: 6 |
| 3 | 30 | 35 | 40 | 28 | D: 28 |

The default averages (5 + 7 + 28) / 3 = 13.3 m. The oracle averages (5 + 6 + 28) / 3 = 13.0 m. Headroom: 0.3 m. Scene 3 is the problem, and *no* expert handles it. A router can only shuffle between four bad answers there. This is the pattern the paper finds on the real maps.

**Part 2. Following Morikoro, the park map.** These are the paper's numbers.

| Step | What is tried | Lateral offset on Morikoro |
|---|---|---|
| 0 | Static default (ODD-Nagoya expert) | 31.9 m |
| 1 | Best-looking router, conformal corridor at T = 15 m | 38.9 m |
| 2 | Scene-conditioned MLP router | 63.3 m |
| 3 | Geographic weight mixing, τ = 200 km | 38.9 m |
| 4 | Shared-adapter repair + ODD-Kashiwa expert, no target data | 11.1 m |
| 5 | Joint replay, a single checkpoint (appendix Table 5) | 7.78 m |

Steps 1–3 reuse what the four experts already know, and every one of them is worse than doing nothing. The MLP router is the instructive failure: it separates the four training sites perfectly, but it sends half of the Morikoro scenes to ODD-Hongo, the wrong expert. Step 4 teaches the shared module about rotated and curved lanes, and the offset falls by almost two thirds without a single scene from the park. Step 5 goes further, although its 20 target scenes come from Ishiodai, not from Morikoro.

Rows 1 and 3 show the same number for a reason: at T = 15 m the conformal corridor falls back to the weight mixture, so it *is* row 3.

## Results

**Setup.** Pool A has 24 held-out scenes (4 on Knowledge Hub and 10 each on Ishiodai and Morikoro, by our count from the appendix) and is used for routing, mixing and repair. Pool B is used for fine-tuning: for each training seed, scenes from lanelets not used in that seed's training. Results from the two pools are not comparable with each other. Knowledge Hub has only four road lanelets, so it contributes no training scenes at all.

**Routing does not help** (Table 2; Pool A, lateral offset in m).

| Scheme | Knowledge Hub / Ishiodai / Morikoro | Fleet |
|---|---|---|
| **Static default (ODD-Nagoya)** | 4.5 / 4.8 / 31.9 | **13.74** |
| Conformal corridor (T = 15) | 4.0 / 4.6 / 38.9 | 15.86 |
| Lane-following | 6.0 / 7.8 / 41.1 | 18.29 |
| Denoising-loss | 14.0 / 8.1 / 42.9 | 21.67 |
| Self-consistency | 14.3 / 7.7 / 46.3 | 22.76 |
| Self-consistency (normalized) | 14.3 / 7.7 / 46.3 | 22.76 |
| Scene-conditioned MLP | 4.5 / 9.0 / 63.3 | 25.61 |
| Reward-as-scorer | 13.6 / 9.2 / 56.9 | 26.57 |
| Reward-supervised gate | n/a / n/a / 32.3 | n/a |

The reward-supervised gate was run on Morikoro only.

![Figure 3. (a) Lateral offset of each routing scheme (gray bars) on the three held-out maps; the blue bar and vertical line are the static default. Almost every gray bar ends to the right of the line, meaning worse. (b) Fleet mean of the weight-changing mechanisms on Pool A: shared module only 22.76 m, geographic mixing 15.86 m, static default 13.74 m, shared-adapter repair 8.91 m, joint replay 6.51 m (without its 7 training scenes). (From the paper.)](fig2.jpg)

- **No scheme improves the fleet mean.** Six are significantly worse (paired Wilcoxon, p ≤ 0.012, still significant after Holm correction) and none is significantly better.
- **The oracle gains 0.9 m** on Pool A, 1.3 m on a larger 104-scene pool and 1.1 m on Pool B. For comparison, joint replay improves Pool A by 9.1 m, or by 12.7 m on the 17 scenes it did not train on (p = 0.0008).
- **The best expert cannot be predicted.** Classifiers on hand-made scene features or on the planner's encoder embeddings do no better than always guessing the majority class (p ≥ 0.29).
- **Morikoro decides everything, and it is noisy.** The static default's 31.9 m there has a standard deviation of 32.1 m over ten scenes.
- **"Nearest" is not the reason the default works.** In two extra regions the nearest expert is not the best (table below). ODD-Nagoya is simply a strong expert.

| Extra region (appendix R) | Nearest expert | Best expert | Gap |
|---|---|---|---|
| Suburb next to ODD-Kashiwa, 30 scenes | Kashiwa, 12.70 m | Nagoya, 11.33 m | 1.37 m, p = 0.001 |
| Dense urban area nearest ODD-Hongo, 10 scenes | Hongo, 38.62 m | Kashiwa, 8.61 m | 30.0 m, p = 0.084 |

**Changing the weights does help** (Table 3; Pool B; same 20 target scenes, 500 steps, LoRA ranks and learning rate; mean ± std over eight seeds, three for EWC).

| Method | Target offset (m) ↓ | Forgetting (m) ↓ |
|---|---|---|
| Shared module only | 20.0 ± 2.4 | 0 |
| Static default | 12.4 ± 3.0 | 0 |
| Fine-tune best fixed expert | 4.69 ± 1.90 | +22.6 ± 2.9 |
| Target-only LoRA | 5.34 ± 4.46 | +37.4 ± 11.9 |
| Target-only + L2-SP | 4.04 ± 0.77 | +37.8 ± 13.2 |
| Adapter from scratch | 6.03 ± 2.64 | +17.3 ± 23.4 |
| EWC | 8.20 ± 0.83 | +4.7 ± 1.3 |
| Prioritised replay | 6.78 ± 1.33 | +1.7 ± 0.8 |
| **Joint replay** | 6.91 ± 2.16 | **+0.9 ± 1.4** |

Forgetting is the summed increase in lateral offset over the four training sites. L2-SP penalizes moving away from the starting weights. EWC (elastic weight consolidation) penalizes changes to the weights that mattered most for the old data. Prioritised replay replays old scenes non-uniformly.

- **Target data lowers the offset; replay protects the old sites.** Every method trained on the 20 target scenes lands at about 4–8 m. Without replay or EWC the old sites get worse by 17–38 m in total; with replay, by about 1 m.
- **Joint replay is not the best on the target** (L2-SP reaches 4.04 m, with a 95th-percentile jerk 27% higher than joint replay's). Its case is the trade-off.
- **Transfer.** All 20 target scenes come from Ishiodai, so the gains on Knowledge Hub and Morikoro are transfer to maps it never trained on.

![Figure 6. Target-region offset (vertical, lower is better) against forgetting on the training sites (horizontal, further left is better; measured as the summed increase in route deviation). Gray markers: single experts, weight soups and TIES merging stay at about 18–34 m. Hollow orange circles: joint replay with the inherited shared module and 5 to 80 target scenes, at 4–8 m with little forgetting. Green: joint replay with a shared module trained from scratch reaches 4–10 m but costs 11–16 m of forgetting. (From the paper.)](fig6.jpg)

Figure 6 puts the whole of Step 3 and Step 5 in one picture. The good corner is bottom left, and only the hollow orange circles are there. Some markers come from a harder evaluation slice than Table 3, so the paper warns that these values are not comparable with the main-text numbers.

**How many target scenes?** (Appendix Table 18; fleet mean over three seeds, each on its own held-out slice.)

| Target scenes n | Fleet mean (m) | Summed change in route deviation on the training sites (m) |
|---|---|---|
| 5 | 9.79 ± 5.14 | +5.00 |
| 10 | 10.14 ± 6.62 | −0.33 |
| 20 | 6.17 ± 1.23 | +2.43 |
| 40 | 5.67 ± 1.06 | +0.54 |
| 80 (one seed) | 4.44 | +0.23 |

![Figure 4. Fleet-mean offset of joint replay against the number of target-region training scenes n (orange: mean ± std over three seeds; gray dots: single seeds; hollow marker: one seed at n = 80). The blue line is the static default. With 5 or 10 scenes the outcome depends heavily on the seed; from 20 scenes the spread shrinks. (From the paper.)](fig5.jpg)

With 5 or 10 scenes the result is a lottery: one seed gives 6.76 m at n = 5 and the three-seed mean is 9.79 m. From 20 scenes on, the standard deviation falls to about 1.2 m. That is why the paper recommends at least 20.

**Other diagnostics** (appendix Table 32, Pool A, raw finite differences, so only the comparison between rows means anything).

| Configuration | Offset (m) | Jerk p95 | Leaves ±3 m band | Progress in 8 s (m) |
|---|---|---|---|---|
| Static default | 16.04 | 970 | 100% | 163.7 |
| Joint replay | 6.95 | 719 | 100% | 186.9 |
| Joint replay, shared module from scratch (rank 4) | 4.35 | 848 | 50% | 178.1 |

Joint replay lowers jerk by 26% and drives further. But every one of its rollouts still leaves a straight ±3 m band along the start lanelet. Large lateral excursions remain.

**The traps the authors report themselves.**

| Configuration (appendix Table 7) | Offset (m) | Progress in 8 s (m) | Cross-scene L2 (m) |
|---|---|---|---|
| Static default | 16.04 | 166.7 | 105.0 |
| Static default + TENT | 3.40 | 174.8 | 10.2 |
| Hypernetwork on LayerNorm | 5.27 | 12.3 | 73.0 |
| Hypernetwork + TENT | 1.21 | 3.7 | 1.2 |

- **A low offset can be a degenerate trajectory.** TENT is a test-time adaptation method that updates normalization parameters during inference, here to reduce the variance across samples. It reaches about 3.4 m by producing nearly the same trajectory for every scene: the cross-scene distance falls from 105 m to about 10 m. A hypernetwork that predicts LayerNorm offsets from the GPS position gets 5.27 m by moving only 12 m in 8 s, walking speed. The authors retract the hypernetwork as a method and keep it as a documented failure.
- **More capacity does not fix it.** A rank-128 LoRA (2.5 M parameters) overfitted directly to the held-out scenes by reward back-propagation ends at about 24 m on all three maps. The reward has maxima with large lateral offsets, so maximizing the reward and lowering the offset are not the same thing.

**nuPlan, leave one city out** (appendix Table 20; open-loop lateral offset in m, three seeds). A rank-4 shared LoRA is fine-tuned for 500 steps with the diffusion loss on the three other cities. No data from the held-out city is used.

| Held-out city | Base planner | Fine-tuned on the other three |
|---|---|---|
| Boston | 2.17 | 1.63 ± 0.16 |
| Pittsburgh | 4.51 | 3.40 ± 0.37 |
| Las Vegas | 1.86 | 1.34 ± 0.18 |
| Singapore (left-hand traffic) | 8.64 | 5.60 ± 0.78 |

- **Open-loop gain, closed-loop loss.** The open-loop offset improves in every city. In nuPlan's reactive closed-loop simulator the fine-tuned models score *below* the unadapted planner in all four held-out cities, significantly in three. For Singapore the score drops from 0.858 to 0.598 and drivable-area compliance from 0.97 to 0.76.

**Comfort and safety of reward fine-tuning** (appendix O, a separate study on ODD-Kashiwa with 500 validation scenes).

![Figure 7. Share of 500 ODD-Kashiwa validation scenes with a comfort violation (blue) or a strict-safety violation (orange). The base planner is at 0.8%. The reward-trained adapters, including the joint-replay one, are at about 80%. Adapters trained on preference pairs with an imitation anchor (DPO+L2+SAM) are at 0%. Pure DPO without the anchor violates everything. (From the paper.)](fig7.jpg)

| Model | Comfort violations | Cut-in collisions (42 scripts) |
|---|---|---|
| Base planner, no LoRA | 0.8% | 17.0% |
| Reward back-prop adapter | 81.4% | 39.8% |
| Reward back-prop, joint-replay adapter | 79.8% | not reported |
| Reward back-prop with one layer's LoRA zeroed | 7.4% | 27.4% |
| DPO + L2 + SAM (preference pairs) | 0.0% | 18.5% |

![Figure 10. Collision rate in synthetic adversarial scenarios (a car cutting in, cutting out, or braking hard in front), 200 scenes per script. Blue: base planner. Orange: the reward-trained adapter collides most in every family. Green: the same adapter with one layer's update zeroed. Yellow: the preference-trained adapter stays close to the base planner. (From the paper.)](fig9.jpg)

- **Reward fine-tuning costs comfort and safety margins.** In Figure 7 the reward-trained adapters trigger a comfort criterion (jerk above 5 m/s³, lateral acceleration above 2 m/s², or speed change above 3 m/s²) in about 80% of scenes, against 0.8% for the base planner. In Figure 10 they more than double the cut-in collision rate.
- **One layer carries most of the damage.** Zeroing the LoRA update of the decoder's first input projection (`preproj.fc1`) alone brings comfort violations from 81.4% to 7.4%. The authors' design rule: keep the DiT's input and output projections out of the LoRA targets.
- **On the real car** one run completed (107 m) with a comfort-violation rate of 47.7% against 37.7% for a human driver on the same course and day. A second run crept 72 m at no more than 0.23 m/s and stopped. The joint-replay adapters were not tested on the car.

## Limitations

- **Open-loop only** on the held-out maps, and closed-loop got worse on nuPlan. The paper does not show that any adaptation produces better driving, and says so.
- **The metric is unusual.** The maximum lateral offset from the *initial* lanelet axis also grows when the car correctly follows a curving road. Our reading: this is at least part of why the winding park map shows offsets above 30 m, and why "lower" is not cleanly "better driving". TENT's result is the proof.
- **The adaptation signal is the one that hurt comfort.** Joint replay is reward back-propagation, and the appendix's own comfort table puts the joint-replay adapter at 79.8% violations on ODD-Kashiwa. The main text's gain and the appendix's warning are about the same training method.
- **Small evaluation.** 24 scenes for the routing study and 4–10 lanelets per map. The target scenes contain no other agents, so there are no collision or time-to-collision numbers.
- **Numbers depend on the slice.** The appendix uses several evaluation slices of the same maps. The static default scores 4.8 m on Ishiodai in Pool A and 31.6 m on the slice of appendix Table 11. The paper flags which tables can be compared, and readers have to keep track.
- **nuPlan does not test joint replay.** That experiment fine-tunes with the diffusion loss on other cities and uses no target data. It shows that an open-loop gain can reverse in closed loop, not what joint replay does in closed loop.
- **One architecture.** The results concern this shared-plus-expert design. A single planner trained on pooled data was not tested.
- **Proprietary maps**, although weights, scene splits and per-scene results are released.

## Questions you might have

**Q. Four experts, each trained on a different site. Why is the best of four hardly better than one fixed choice?**
Because the experts fail together. On the two maps that look like the training sites, the default is already at 4–5 m and there is little to gain. On the park map all four are far off, so choosing among them only shuffles bad answers. The classifier result says the same from another side: always guessing one expert matches the oracle's choice in two thirds of the scenes.

**Q. How can 20 "scenes" be collected without driving in the new region?**
A scene here is a start lanelet on the map plus a route. The reward (progress, route deviation, curvature, comfort and so on) is computed from the trajectory the planner generates and from the map, so no logged trajectory is needed as a label. The target scenes also contain no other vehicles. You need a lanelet2 map of the new region, which is itself a cost the paper does not count.

**Q. The 20 scenes are all from Ishiodai. Why do Knowledge Hub and Morikoro improve too?**
The paper reports this as transfer and does not analyze the cause. Our reading: target scenes are trained with the shared adapter alone, so what changes most is the shared module, which is active on every map. Shared-adapter repair shows the same thing from another side: improving the shared module with no target data at all already cuts the Morikoro offset.

**Q. If a lower lateral offset is not the same as better driving, why use it?**
It can be computed from a single planned trajectory on a map, with no logs and no simulator, which is all the authors have for the proprietary held-out maps. They treat it as a first screen and add checks (progress, jerk, cross-scene distance, nuPlan closed loop). Their own conclusion is limited to "open-loop lateral offset".

**Q. Why did closed-loop driving get worse on nuPlan when the open-loop number improved?**
The paper reports the drop (for Singapore 0.858 → 0.598) and does not explain it. Our reading: in closed loop a small bias repeats at every replanning step and pushes the car into states the planner handles badly, which a single open-loop plan never shows. The drop in drivable-area compliance (0.97 → 0.76) fits that picture.

**Q. Would a smarter router, for example a large vision-language model, change the conclusion?**
Not for selection among these four trajectories. The oracle is the best possible selector and it gains about 1 m. A smarter system could help only by doing something other than selecting, such as changing weights. That is exactly the paper's point.

**Q. What would I need to try joint replay on my own planner?**
A planner whose sampler is differentiable, a trajectory-level reward that needs only map and route, LoRA adapters on the decoder, 200 old scenes for replay and about 20 new ones. The paper's run takes 5 minutes on one consumer GPU. Then check comfort and closed-loop behavior before trusting it: the paper's appendix shows why.

## Practical lens

**Where it fits a parking stack.** The same question comes up when a learned sampler trained in one parking garage meets another: one model per site plus a selector, or a quick update with a few local scenes? The method lesson transfers directly: **compute the oracle headroom of selection before building a selector.** There is also a point in favor of learned-sampling designs such as the committed-trajectory distribution planner (IROS 2023). Here the diffusion model *generates* the trajectory, so a region shift shows up as bad trajectories, and only a downstream Safety Gate stands between them and the car. In a "learn where to sample" planner, a shifted network mostly costs planning time, as long as the planner keeps some uninformed samples and collision-checks every edge. Distribution shift then degrades speed, not safety.

**What would break on a real car.**

- **The metric.** Lateral offset from a lane axis means nothing in a parking lot. The metrics should be time to first solution, success rate and final pose error.
- **The reward.** Their reward is lane-based (progress, route alignment). A parking reward needs slot geometry, gear changes and clearance, and their own results show how easily reward fine-tuning buys a low number with uncomfortable or degenerate motion.
- **Open loop.** The nuPlan result is a warning that an open-loop gain can reverse in closed loop. No adaptation should be trusted until the full planner has run with it.

**What you could try in a week.** Train a learned sampler on two garage layouts and test on a third. Measure (a) the oracle headroom of choosing between the two models per query, and (b) the gain from fine-tuning on 20 queries from the third garage with replay of the old ones, using only the SLAM map and slot positions. Use closed-loop planning time and success rate, the part this paper is missing.

**Paper opportunity.** "Map-only adaptation of learned sampling distributions for new parking garages", evaluated closed-loop and on the car. It would answer the question this paper ends with, in a setting where the planner, not the network, keeps safety.

## Key terms

- **ODD (operational design domain)**: the region and conditions a driving system was built and validated for.
- **LoRA adapter**: a small low-rank weight update added to a frozen network; cheap to train and swap.
- **Routing / expert selection**: choosing at test time which expert's output to use for each scene.
- **Oracle headroom**: the gain of a perfect per-scene selector; an upper bound for any selector over the same candidates.
- **Static default**: always using the expert of the geographically nearest training site.
- **Joint replay**: fine-tuning on new-region scenes mixed with replayed old scenes (here 20 and 200) to limit forgetting.
- **Lateral offset**: the largest sideways displacement of an 8 s plan from the starting lanelet's axis.
- **Reward back-propagation**: fine-tuning a diffusion planner by pushing the gradient of a trajectory reward back through a differentiable sampler.
