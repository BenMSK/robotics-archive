> **TL;DR** A planner usually scores each candidate trajectory against what other road users will *probably* do, so a rare jaywalker or red-light runner barely counts. This paper (the method is called MAD) keeps the plain average cost but changes the futures it averages over: for every candidate plan, 2 of the 10 predicted futures come from a normal diffusion predictor and 8 come from the same predictor steered to collide with that plan. On three hand-built nuPlan stress tests it scores 86.6 closed-loop score against 83.5 for the best baseline (CVaR), without the over-braking that worst-case planning shows.

| At a glance | |
|---|---|
| **Task** | Pick a safe but not timid ego trajectory when another agent may do something rare and dangerous |
| **Input → output** | Scene context (agent histories, HD map) + a set of candidate ego plans → the plan with the lowest mixed expected cost |
| **Core idea** | Average the plan's cost over a mixture: 20% normal diffusion predictions, 80% predictions guided at test time to hit that plan |
| **Tested on** | nuPlan closed-loop simulator: single-agent jaywalking, multi-agent jaywalking, red-light violation (built by the authors) |
| **Headline result** | Overall closed-loop score 86.6 vs 83.5 (CVaR), 79.5 (normal predictions only), 66.2 (PDM-Closed with constant velocity) |
| **Code** | Not stated in the paper |

## Why this paper

Picture a car rolling down a campus road. A pedestrian is standing at the kerb. A learned motion predictor, trained on thousands of hours of ordinary driving, says: "they will almost certainly stay there." The planner believes it and keeps its speed. Then the pedestrian runs.

The predictor was not wrong about the statistics. People at the kerb mostly do stay there. The trouble is that the planner turned "rare" into "ignore". The usual fixes go too far the other way: plan for the worst case, and the car brakes for every person on every pavement.

This paper is a small, clean idea for that exact trade-off, and it is worth reading for two reasons. First, it shows how a diffusion predictor can be *steered at test time* to produce the bad futures it would otherwise almost never sample, with no retraining and no library of crash scenarios. Second, it makes a point that is easy to miss: you can become robust by changing *which futures you average over*, and keep the scoring rule itself as simple as a mean.

## Before you read

- **Predict, then plan.** A common driving stack first predicts where the other agents will be over the next few seconds, then scores a set of candidate ego trajectories against those predictions with a cost function (collision, progress, comfort and so on), and drives the cheapest one. This is repeated many times per second ("closed loop").
- **Expected cost and risk measures.** If the predictor gives several possible futures, each candidate plan has several costs, one per future. *Expected cost* is their average. *Worst case* takes only the largest. *CVaR* (conditional value-at-risk) sits in between: it averages only the worst part of the list. Anything that scores higher than the plain average is called risk-sensitive.
- **Diffusion model, at inference time.** A diffusion model starts from pure noise and removes the noise in small steps. At each step a network (the *denoiser*) looks at the noisy sample and guesses the clean one; the sample then moves a little toward that guess. After enough steps you have one sample from the learned distribution. Run it again with different noise and you get another sample.
- **Score function.** The direction "from the noisy sample toward where the data is" is called the score: the gradient of the log-probability. Sampling is essentially following the score downhill in noise level.
- **Guidance.** Because sampling is step-by-step, you can add an extra push at every step, for example the gradient of some loss you want to be small. The result is a sample that the model still finds plausible but that also satisfies your wish. Nothing is retrained. This paper's adversarial futures are made exactly this way.

## The problem

The paper writes all robust planners in one form (its Equation 1):

```
choose  y_ego ∈ S   to minimise   R_p[C]
subject to   g_i(y_ego) ≤ h_i ,   i = 1 … G

where  C = c(y_ego, Y_a)   and   Y_a is sampled from p(y_a | s_t)
```

Here `y_ego` is a candidate ego plan (a future ego trajectory) and `S` is the set of candidates. `Y_a` is the joint future of all the other agents, drawn from the predictor `p` given the scene context `s_t` (agent histories, HD map). `c` is the cost of the plan under that future, so the cost `C` is a random variable. `R_p[C]` is a *risk measure*: a rule that turns the distribution of costs into one number. The `g_i ≤ h_i` are optional safety constraints.

Every existing approach is a choice of `R` and of the constraints, and each has a weak point.

| Approach | How it works | Where it fails |
|---|---|---|
| Plain expected cost | `R` = average cost over normal predictions | Rare dangerous behaviors are rare in the training data, so the predictor gives them too little probability and the planner underweights them |
| Offline adversarial training | Generate crash scenarios beforehand; train the predictor or planner on them | Only as good as the scenario set; may not generalize to adversarial behaviors that were never generated |
| Risk-sensitive planning (worst case, CVaR, entropic risk) | `R` larger than the average, weighting the high-cost futures | May put little or no weight on the low-cost normal futures, so the car becomes overly conservative (the "freezing robot") |
| Safety-constrained planning | Keep the average, but add hard constraints such as "collision probability ≤ 0.1" | The constraint is always on and does not adapt: too strict in some scenes, too loose in others |

There is also a problem underneath all of them. If the predictor's samples rarely or never contain the dangerous future, a risk measure has nothing to weight. Worst case over ten samples that all say "the pedestrian stays" is still "the pedestrian stays".

## Key idea

Leave the scoring rule alone and fix the samples.

MAD (mixed adversarial diffusion predictions) uses the risk-neutral choice `R = expected cost` and no constraints. But the expectation is taken over a **mixture** of two distributions that both come from one diffusion predictor:

- **normal futures**, sampled from the model as trained;
- **adversarial futures**, sampled from the same model while a guidance term pulls the nearest agent toward the candidate plan being scored.

The mixture weight `w_b` fixes how much each kind counts. With `w_b = 0.8`, eight of ten futures are adversarial and two are normal. Both kinds always have a fixed, non-zero share of the vote, which is the property the risk measures lack.

**An analogy.** Think of a design review. For each proposal on the table there is a forecast ("this is how the project will most likely go") and a devil's advocate whose job is to build the most plausible story in which *that specific proposal* goes wrong. A committee that only hears the forecast approves risky plans. A committee that only hears the devil's advocate approves nothing. MAD's committee hears both and gives the devil's advocate 80% of the speaking time. Because the advocate attacks every proposal, the proposals that survive are the ones that are hard to attack *and* still good under the forecast.

| | Before | This paper |
|---|---|---|
| Where robustness comes from | A pessimistic scoring rule, or a hard constraint | Pessimistic *samples*, scored with a plain average |
| Adversarial behaviors | Must already appear among the predictor's samples, or in an offline scenario set | Generated on the spot by guiding the diffusion model |
| Tailored to the plan? | No: one set of predictions for all plans | Yes: each candidate plan gets its own attackers |
| Weight on normal behavior | Can drop to zero (worst case) | Fixed at `1 − w_b` |
| Extra training | Often, on adversarial data | None; the predictor is trained on normal data only |

## How it works

```flow
1. Train the predictor | MotionDiffuser, a diffusion motion predictor, is trained on about 160K nuPlan scenes of ordinary driving.
2. Propose candidate plans | PDM-Closed picks a centerline and rolls out IDM policies with several target speeds and lateral offsets.
3. Sample normal futures | Run the diffusion sampler unguided: 2 joint futures of all agents.
4. Sample adversarial futures | For each candidate plan, run the sampler with guidance toward that plan: 8 futures (λ = 0.5).
5. Score with the mixture | Average the PDM-Closed cost of the plan over its 10 futures.
6. Drive and repeat | Execute the cheapest plan and replan at the next cycle.
```

![Figure 1. The whole method in one picture. The diffusion motion predictor (left) is sampled two ways from the same scene context: unbiased sampling gives normal behaviors (green), and biased sampling, which also takes the candidate ego plan as input (grey box, bottom left), gives adversarial behaviors (orange). The planner (blue) scores the candidate plan against both sets and outputs its expected cost. Note that the candidate plan enters twice: once to aim the adversarial samples, once to be scored. (From the paper.)](fig1.jpg)

Figure 1 is the paper's only figure, and it shows the one structural point to remember: the candidate plan is an *input to the predictor*, not only to the cost function.

### Step 1: Train the predictor

The predictor is MotionDiffuser, an existing diffusion model for multi-agent motion prediction. It outputs `y_a`: the future positions of all `A_t` agents over a horizon of `H` steps, jointly, given the scene context `s_t`.

Training uses the standard denoising loss (the paper's Equation 3):

```
loss = E [ ‖ D_θ(y_a + ε ; s_t, σ) − y_a ‖² ]
       with (s_t, y_a) from the data,  σ from a noise-level distribution q(σ),  ε ~ N(0, σ² I)
```

In words: take a real future from the dataset, add Gaussian noise of size σ, and train the denoiser `D_θ` to give back the clean future. Doing this for many noise levels teaches the network what real futures look like, from "almost pure noise" down to "almost clean".

The denoiser gives the score for free (Equation 4):

```
score(y_a ; σ) = ( D_θ(y_a ; s_t, σ) − y_a ) / σ²
```

The score is an arrow from the noisy sample toward the denoiser's clean guess, scaled by the noise level. A one-number example: the noisy value is 5.0, the denoiser guesses 3.0 and σ = 2. The score is (3 − 5) / 4 = −0.5, pointing down toward 3.

The model is trained on about 160K scenes from the nuPlan training set. That data is ordinary driving, so the model learns what the paper calls the *unbiased distribution of normal behaviors*. This matters later: the adversarial samples inherit their realism from this model.

### Step 2: Propose candidate plans

The planner is PDM-Closed, a rule-based planner that was state of the art on nuPlan. It selects a centerline to follow and generates a fixed number of candidate plans by running the Intelligent Driver Model (IDM, a classic car-following rule) with various target speeds and lateral offsets from the centerline. It simulates each candidate and scores it with a hand-written cost function that looks at collisions, time to collision, progress, comfort, the speed limit and staying inside the drivable area.

(Background, not from this paper: the original PDM-Closed paper uses 15 proposals, 5 target speeds × 3 lateral offsets. This paper only says "a fixed number".)

The original PDM-Closed forecasts every other agent with a constant-velocity assumption, so it has exactly one future per agent and no notion of "what else might happen". That version is the CV baseline in the experiments. MAD replaces only the forecast and how the cost is aggregated over forecasts. The proposals and the cost function are untouched.

### Step 3: Sample normal futures

To draw one future, start from noise and integrate the paper's Equation 2 from noise level `K` down to 0:

```
dy_a(k) = − σ'(k) · σ(k) · score(y_a ; σ(k)) dk ,      with σ(k) = k
```

`k` is the "time" of the denoising process and `σ(k)` is the noise level at that time; the paper sets `σ(k) = k`, so `σ'(k) = 1`. The start `y_a(K)` is drawn from a Gaussian with a large standard deviation `σ_max`. The ODE is solved with Heun's second-order method: take a step with the current slope, look at the slope where you landed, and redo the step with the average of the two.

Plugging Equation 4 into Equation 2 with `σ(k) = k` gives a simpler picture (our algebra, exact): `dy/dk = (y − D) / k`. Since `k` is decreasing, the sample moves *toward* the denoiser's guess `D`. With the numbers above (y = 5, D = 3, k = 2), the slope is 1, so stepping from k = 2 to k = 1 moves y from 5 to 4. At the next step the denoiser makes a new, sharper guess, and so on down to k = 0.

MAD draws 2 such unguided futures. They say what the agents will most plausibly do.

### Step 4: Sample adversarial futures for each plan

This is the heart of the paper. For one candidate plan `y_ego`, the target distribution is

```
p_adv(y_a | s_t, y_ego)  =  p_θ(y_a | s_t) · q(y_a | s_t, y_ego)
```

The first factor is the normal predictor: "is this future realistic?" The second factor `q` is a *biasing distribution* that is large when the future is bad for this plan. A future must do well on both to be likely. The product keeps the samples from turning into cartoon villains: an agent can only do what the model finds plausible for that agent in that scene.

Because the log of a product is a sum, the score of the product is the sum of the two scores. So the sampler of Step 3 is reused with one added term (Equation 5):

```
score_adv = score_normal + λ · ∇ L( D_θ(y_a ; s_t, σ), y_ego )
```

`L` is a loss that is small when the future is dangerous for the plan, `λ` is the guidance weight (0.5), and `∇` is the gradient with respect to the noisy sample `y_a`. Three details:

- `L` is evaluated on the **denoised** trajectories `D_θ(…)`, not on the noisy sample. At high noise the raw sample is meaningless, while the denoiser's guess already looks like a trajectory, so distances measured on it make sense.
- The gradient therefore passes through the denoiser network (our reading of the form of Equation 5; this follows MotionDiffuser).
- The guidance term is clipped, as MotionDiffuser proposes, so that one large gradient cannot throw the sample out of the realistic region.

A note on the sign. As printed, Equation 5 has no minus sign, and `L` is a distance that should become small. Taken literally, adding `+λ∇L` would push the agent away from the plan. The text is clear that low loss means low distance and that samples should get closer, so we read the printed sign as a convention or a slip, not as the intended direction.

**Which agent attacks?** The paper picks one agent per future, the "closest" one (Equation 6):

```
a_min = argmin over agents a_j  of   min over h = 1 … H  of   ‖ s_aj(t+h) − s_ego(t+h) ‖²
```

`s_aj(t+h)` is the position of agent `a_j` at future step `h` and `s_ego(t+h)` is the ego position in the candidate plan at the same step. For each agent, find the moment it comes nearest to the ego; the agent with the smallest such distance is `a_min`. Positions are compared at the *same* time step, so this is closeness in space and time, which is what a collision is. Two paths that cross at different times do not count as close.

**What is the loss?** The mean L1 distance between that agent and the plan over the whole horizon (Equation 7):

```
L(y_a, y_ego) = (1/H) · Σ over h = 1 … H  of   ‖ s_amin(t+h) − s_ego(t+h) ‖₁
```

A small example with H = 3. The pedestrian's offsets from the ego at the three steps are (4, 1), (2, 1) and (1, 1) metres. The L1 distances are 5, 3 and 2, so L = 10 / 3 ≈ 3.3 m. A car elsewhere in the scene never comes within 6 m, so the pedestrian is `a_min` and only the pedestrian's waypoints receive a pull.

Two things follow from this form (our reading). The pull acts on every waypoint of the horizon, so the agent is drawn toward *shadowing* the ego trajectory, not only toward crossing it once. And an L1 distance has a gradient of constant size, so the pull does not fade as the agent gets close; clipping and the realism of the base model are what keep it in check.

MAD draws 8 guided futures **per candidate plan**. A plan that keeps speed gets attackers aimed at where the car will be at speed; a plan that brakes gets attackers aimed at the braking car.

### Step 5: Score with the mixture

The mixture distribution is

```
p_mix(y_a | s_t, y_ego) = (1 − w_b) · p_θ(y_a | s_t) + w_b · p_adv(y_a | s_t, y_ego)
```

and the plan's score is its expected cost under `p_mix`. In practice this is a Monte Carlo average with samples in the ratio `(1 − w_b) : w_b`. With `w_b = 0.8` and 10 samples:

```
score(y_ego) ≈ ( c(y_ego, normal_1) + c(y_ego, normal_2) + Σ over j = 1 … 8 of  c(y_ego, adv_j) ) / 10
```

`c` is the unchanged PDM-Closed cost. Two lines of arithmetic show the effect. Suppose a plan costs 0.0 under both normal futures and 1.0 (collision) under 6 of its 8 adversarial futures. Its score is 6 / 10 = 0.6. A slower plan that costs 0.3 everywhere, and is hit by only 1 of its 8 attackers, scores (9 × 0.3 + 1.0) / 10 = 0.37 and wins. (Toy numbers; the worked example below develops them.)

Why a mixture and not only adversarial futures? The ablation answers it: with `w_b = 1.0` the score falls to 62.1, below even the constant-velocity planner. The normal futures are what tell the planner how the scene will probably unfold.

### Step 6: Drive and repeat

The cheapest plan is executed and the whole procedure runs again at the next planning cycle with fresh observations. There are no scenario-specific hyperparameters or models: the same `w_b = 0.8` and `λ = 0.5` are used in all three benchmarks.

What the paper does not state: the horizon `H`, the number of denoising steps, `σ_max`, the clipping threshold, the number of candidate plans, whether the 2 normal futures are shared across plans, the planning rate, and the run time.

## Worked example

**Part 1. Four scoring rules on the same pedestrian.** Toy numbers for illustration, not from the paper. A pedestrian stands at the kerb. Costs run from 0 (perfect) to 1 (collision).

*Case A: the pedestrian is about to run.* The normal predictor thinks running is a 1-in-10 event, so among 10 normal samples one shows the run. Plan "keep speed" costs 1.0 in that sample and 0.0 in the other nine. Plan "brake" costs 0.3 in all ten (lost progress and comfort).

| Scoring rule | Keep speed | Brake | Choice |
|---|---|---|---|
| Expected cost, 10 normal samples | (9 × 0 + 1.0) / 10 = 0.10 | 0.30 | Keep speed, wrong |
| CVaR at r = 0.5 (mean of the worst 5) | (1.0 + 4 × 0) / 5 = 0.20 | 0.30 | Keep speed, wrong |
| Worst case | 1.0 | 0.30 | Brake, right |
| MAD, 2 normal + 8 adversarial | (2 × 0 + 6 × 1.0 + 2 × 0) / 10 = 0.60 | (9 × 0.3 + 1.0) / 10 = 0.37 | Brake, right |

For MAD we assumed 6 of the 8 attackers manage a realistic collision with the car at speed, and only 1 of 8 manages to hit the braking car.

*Case B: the pedestrian walks slowly.* Here the right move, as the paper describes, is to keep going (even speed up slightly) and pass before the pedestrian reaches the lane. Braking is the *dangerous* choice: the pedestrian arrives in the lane while the car is still rolling. In 9 of 10 normal samples the pedestrian walks slowly: "pass" costs 0.05 and "brake" costs 0.6. In 1 sample the pedestrian sprints: "pass" costs 1.0 and "brake" costs 0.3.

| Scoring rule | Pass | Brake | Choice |
|---|---|---|---|
| Expected cost | (9 × 0.05 + 1.0) / 10 ≈ 0.15 | (9 × 0.6 + 0.3) / 10 = 0.57 | Pass, right |
| CVaR at r = 0.5 | (1.0 + 4 × 0.05) / 5 = 0.24 | 0.60 | Pass, right |
| Worst case | 1.0 | 0.60 | Brake, wrong |
| MAD | (2 × 0.05 + 5 × 1.0 + 3 × 0.05) / 10 ≈ 0.53 | (2 × 0.6 + 5 × 1.0 + 3 × 0.6) / 10 = 0.80 | Pass, right |

For MAD we assumed attackers reach both plans equally often (5 of 8). This is the point of the mixture. When *every* plan can be attacked, the adversarial part of the score is about the same for all of them and cancels out, and the normal part decides. Worst case cannot do this: it throws the normal part away. Only MAD is right in both cases.

**Part 2. The same story in the paper's numbers.** The single-agent jaywalking benchmark has exactly these two halves: a pedestrian who starts at rest at the roadside and either runs across ("fast") or walks across slowly ("slow"), with varying accelerations and positions. Scores are closed-loop scores, higher is better.

| Method | Fast runner | Slow walker | What it tells us |
|---|---|---|---|
| Expected cost (normal only) | 59.2 | 100.0 | Fine when nothing unusual happens, hits the runner |
| CVaR (r = 0.5) | 68.3 | 100.0 | A bit more careful, still often too late |
| Worst case | 91.9 | 49.0 | Safe against the runner, but brakes into the slow walker |
| MAD | 74.2 | 100.0 | Much better on the runner with nothing lost on the walker |

The ordering matches the toy tables. Note one honest detail: on the fast runner alone, MAD (74.2) is well behind worst case (91.9). MAD wins on the average of the two halves (87.1), not on each half.

## Results

**Setup.** Everything runs closed-loop in the nuPlan simulator. The metric is nuPlan's closed-loop score (CLS), from 0 to 100. An at-fault collision, insufficient progress or leaving the drivable area sets the score of a scenario to 0. Otherwise it is a weighted average of sub-scores for time to collision, progress, speed-limit compliance, driving direction and comfort. The paper also quotes "error", which is 100 − CLS.

The standard benchmark Val14 is not used, because it is saturated: all baselines score between 91% and 92% there. Instead the authors build three benchmarks around adversarial behavior:

- **Single-agent jaywalking**: the pedestrian described above, fast or slow.
- **Multi-agent jaywalking**: the same, with several normally driving vehicles added.
- **Red-light violation**: a vehicle runs a red light at some moment and the ego must slow down for it; the violator's acceleration and timing are varied.

**Baselines.** All except CV use the same diffusion predictor, with normal (unguided) samples only.

- **CV**: the original PDM-Closed with constant-velocity forecasts.
- **EC**: expected cost over normal predictions. It is MAD with `w_b = 0`.
- **CVaR**: a risk-sensitive score with risk level r = 0.5, where r near 0 behaves like EC and r near 1 like worst case.
- **WC**: worst-case cost over the sampled predictions.
- **Col-P 0 / Col-P 0.1**: expected cost plus a hard constraint that the Monte Carlo collision probability (the share of predictions in which the plan collides) is 0, or at most 0.1.

**Table I: overall and per benchmark (CLS)**

| Method | Overall | Single-agent | Multi-agent |
|---|---|---|---|
| CV | 66.2 | 68.1 | 66.3 |
| EC | 79.5 | 79.6 | 79.6 |
| CVaR | 83.5 | 84.1 | 79.2 |
| WC | 79.4 | 70.5 | 81.3 |
| Col-P 0 | 81.6 | 83.6 | 82.4 |
| Col-P 0.1 | 81.8 | 85.6 | 80.7 |
| **MAD** | **86.6** | **87.1** | **85.5** |

| Method | Red-light violation |
|---|---|
| CV | 64.3 |
| EC | 79.2 |
| CVaR | 87.2 |
| WC | 86.5 |
| Col-P 0 | 78.7 |
| Col-P 0.1 | 79.2 |
| **MAD** | **87.2** (tied with CVaR) |

**Table II: fast and slow halves of the jaywalking benchmarks (CLS)**

| Method | Single-agent: fast / slow | Multi-agent: fast / slow |
|---|---|---|
| CV | 53.3 / 82.8 | 49.8 / 82.8 |
| EC | 59.2 / 100.0 | 59.2 / 100.0 |
| CVaR | 68.3 / 100.0 | 63.4 / 95.0 |
| WC | 91.9 / 49.0 | 78.2 / 84.4 |
| Col-P 0 | 74.4 / 92.8 | 72.0 / 92.8 |
| Col-P 0.1 | 71.3 / 100.0 | 61.4 / 100.0 |
| **MAD** | 74.2 / 100.0 | 76.8 / 94.2 |

**Table III: ablations on single-agent jaywalking (CLS)**

| Adversarial share `w_b` | CLS |
|---|---|
| 0 (= EC) | 79.6 |
| 0.2 | 80.5 |
| 0.4 | 83.4 |
| 0.6 | 87.1 |
| 0.8 (used) | 87.1 |
| 1.0 (adversarial only) | 62.1 |

| Guidance weight λ | CLS |
|---|---|
| 0 (= EC) | 79.6 |
| 0.25 | 87.1 |
| 0.5 (used) | 87.1 |
| 1.0 | 87.1 |

Each sweep presumably holds the other parameter at its default (λ = 0.5, `w_b` = 0.8); the paper does not say so.

How to read these numbers:

- **The headline.** Overall 86.6 against 83.5 for CVaR. In error terms that is 13.4 against 16.5, which the paper reports as an 18.8% error-rate reduction. On single-agent jaywalking the reduction is 10.4% against Col-P 0.1 (12.9 vs 14.4 error), and on multi-agent 17.6% against Col-P 0 (14.5 vs 17.6 error).
- **"Overall" is the plain mean of the three benchmarks**, and each jaywalking score is the mean of its fast and slow halves. We checked the arithmetic; the paper does not say so explicitly.
- **MAD is the most consistent method, not the best in every cell.** On the fast runner, WC is far ahead in the single-agent case (91.9 vs 74.2) and slightly ahead in the multi-agent case (78.2 vs 76.8), and Col-P 0 edges MAD by 0.2 in the single-agent case. On the multi-agent slow walker, EC and Col-P 0.1 keep 100.0 while MAD drops to 94.2. MAD's claim is that it never collapses on one side, and the tables support that.
- **Risk sensitivity is a dial with no good setting.** Going EC → CVaR → WC on the single-agent fast runner gives 59.2 → 68.3 → 91.9, and on the slow walker 100.0 → 100.0 → 49.0. More caution helps one half and wrecks the other.
- **Hard constraints are scene-dependent.** In the red-light scenario Col-P 0 (78.7) and Col-P 0.1 (79.2) do not improve on EC (79.2). The authors' hypothesis is that the constraints are too loose there: plans that violate them already have high expected cost, so the constraint changes nothing.
- **Any learned prediction beats constant velocity.** CV is last in every column of Table I.
- **The mixture matters more than its exact weight, up to a cliff.** CLS rises with `w_b` from 79.6 to 87.1 and then collapses to 62.1 at `w_b = 1.0`. The paper's text says `w_b = 0.8` "performs the best"; its own table shows `w_b = 0.6` ties it at 87.1.
- **λ does not matter as long as it is positive.** 0.25, 0.5 and 1.0 all give 87.1. The paper offers two reasons: the diffusion prior keeps adversarial samples realistic regardless of the push, and the planner's cost is bounded, so "more adversarial" than a collision changes nothing.

## Limitations

The paper lists no limitations. These are ours.

- **Three hand-built scenario families.** The pedestrian and the red-light runner are scripted by the authors. The paper does not say how many scenarios each benchmark contains, and gives no variance or confidence interval.
- **No numbers for ordinary driving.** Val14 is dismissed as saturated ("all baselines" at 91–92%), but MAD's own Val14 score is not given. The only evidence that MAD is not overly conservative is the slow-walker half, where it loses 5.8 points in the multi-agent version.
- **No run time.** Each planning cycle needs 8 guided diffusion samples per candidate plan, each a multi-step ODE solve with a gradient through the denoiser. The cost and whether this runs in real time are not discussed.
- **Hyperparameters tuned on a test benchmark.** The ablation over `w_b` and λ is on single-agent jaywalking, which is also a test set. The other two benchmarks use the same values, which softens this.
- **One attacker, one failure type.** Only the single closest agent is pulled, and only toward a collision. Coordinated behavior by two agents, or danger that is not a direct hit (being forced off the road, a cut-in that leaves no braking distance), is outside the loss.
- **Agents that are not in the scene context cannot attack.** A pedestrian hidden behind a parked van is not in `s_t`, so no adversarial future is generated for them.
- **Missing details.** Horizon, denoising steps, clipping value, number of candidates and the CVaR estimator's details are not given, and no code is mentioned.
- **No fast/slow split in the ablation.** The fast/slow split is not reported for the ablation, so we cannot see *where* `w_b = 1.0` loses its points.

## Questions you might have

**Q. Why not just turn up the risk level of CVaR until it is safe enough?**
Because a risk measure only re-weights the samples it is given. If the normal predictor rarely samples the runner, CVaR has little to work with until it becomes worst case, and worst case brakes into the slow walker (49.0). MAD changes the samples instead: the dangerous future is always present for every plan, and the normal futures always keep 20% of the weight.

**Q. How is this different from adversarial scenario generation with diffusion?**
Scenario generators produce individual realistic crash scenes offline, to test or retrain a planner. MAD uses the same guidance trick online, inside the planning loop, tailored to each candidate plan, and mixes the results with normal predictions. The paper's point is that adversarial predictions alone are not enough for planning; the `w_b = 1.0` row (62.1) is the evidence.

**Q. Why does using only adversarial futures do worse than constant velocity?**
The paper only says that a mixture is needed to avoid over-conservative behavior. Our reading: with `w_b = 1.0` every plan is judged solely against attackers built for it, so the planner no longer knows what the agents will probably do, and the comparison between plans is driven by how easy each one is to attack. That is a poor guide in the slow-walker case, where the plan that looks hardest to attack (slowing down) is the one that causes the collision.

**Q. If 80% of the futures are adversarial, why is the car not paranoid?**
Because every candidate gets its own attackers. In scenes where any plan can be hit, the adversarial cost is similar across plans and the 20% of normal futures breaks the tie (see Case B of the worked example; this is our explanation, not the paper's). The diffusion prior also limits attacks to plausible motion: a parked car's driver is not predicted to jump the kerb. Still, the paper shows no ordinary-driving numbers for MAD, so how it behaves on a busy normal street is open.

**Q. Does the guidance weight λ need tuning?**
On this benchmark, no: 0.25, 0.5 and 1.0 give the same 87.1. The realism prior and the bounded cost flatten the effect. We would not assume this holds for an unbounded cost or a weaker predictor.

**Q. What would I need to run this myself?**
A diffusion motion predictor with a differentiable denoiser (the paper trains MotionDiffuser on about 160K nuPlan scenes), a planner that scores a discrete set of candidate trajectories (PDM-Closed), and the nuPlan simulator. The method itself is a few lines: a guidance loss (Equations 6 and 7) and an average. The paper gives no compute numbers; expect the cost to scale as plans × 8 samples × denoising steps.

**Q. Does it give a safety guarantee?**
No. There are no constraints and no bounds. It is a heuristic that makes the planner consider plausible attacks. The paper presents the absence of hard constraints as a feature, because constraints did not help in the red-light scenario.

## Practical lens

**Where it fits a parking stack.** The idea lives at the point where a planner scores candidates against moving agents, so it is independent of how the candidates are made. Sampling-based parking planners already produce many candidate trajectories and evaluate them against obstacles; the mixed score is a drop-in change to the evaluation of dynamic obstacles. There is also a structural echo of LA3T\* (T-ASE 2025), a learned-sampling narrow-space planner. There, the adaptive biasing ratio decides what share of the planner's samples comes from the learned distribution and what share from the fallback. Here, `w_b` decides what share of the *predicted futures* comes from the adversarial distribution. Both are "mix two sample sources by a ratio"; LA3T\* adapts the ratio to the network's confidence, this paper fixes it at 0.8.

**What would break on a real car.**

- **Compute.** PDM-Closed has a small fixed set of proposals. A sampling-based planner has far more candidates, and 8 guided diffusion samples per candidate is out of reach on an onboard computer. Attackers would have to be generated per group of similar candidates, not per candidate.
- **The predictor's domain.** MotionDiffuser here is trained on nuPlan road driving with HD maps. In a parking garage the "normal" behavior is different (cars reversing out of slots, pedestrians walking anywhere), and "realistic" is whatever the predictor learned.
- **Occlusion.** In a garage the dangerous pedestrian is usually the one not yet visible, between pillars or parked cars. MAD can only bias agents that are already tracked.
- **Perception input.** The method assumes clean agent tracks and a map as scene context. Dynamic-object tracks in GNSS-denied garages are much noisier than nuPlan's.

**What you could try in a week.** Test the mixture idea without any diffusion model. In a simulated parking aisle, script two cases that mirror the paper's: a pedestrian who steps out fast from between parked cars, and one who walks slowly so that braking early is the worse choice. For each candidate trajectory of a sampling-based planner, build the "normal" future by constant velocity and a few "adversarial" futures by steering the nearest agent toward the candidate under a speed and acceleration limit. Score with the mixed average for `w_b` ∈ {0, 0.2, …, 1.0} and compare with worst case. The question is whether the rise-then-cliff shape of Table III appears with hand-made attackers.

**Paper opportunity.** Two gaps are visible. (1) An adaptive `w_b`: raise the adversarial share when the predictor is uncertain or the scene is tight, lower it on an empty aisle, in the spirit of the adaptive biasing ratio in LA3T\*. The paper's fixed 0.8 and its untested ordinary-driving behavior leave this open. (2) Plan-targeted adversarial predictions for parking, including phantom agents placed in occluded regions, with attackers shared across clusters of candidates so that a sampling-based planner can afford them.

## Key terms

- **Candidate plan (`y_ego`)**: one possible future ego trajectory that the planner scores.
- **Risk measure**: a rule that turns the distribution of a plan's costs into one number; expected cost, CVaR and worst case are examples.
- **CVaR (conditional value-at-risk)**: the average cost over only the worst part of the outcomes.
- **Score function**: the gradient of the log-probability of a noisy sample; the direction a diffusion sampler follows.
- **Guidance (biased sampling)**: adding the gradient of a loss to the score at each denoising step, so samples satisfy an extra wish without retraining.
- **Adversarial prediction**: a future that is still plausible under the predictor but was guided to collide with a given candidate plan.
- **Mixture weight (`w_b`)**: the share of adversarial futures in the average; 0.8 in the paper.
- **PDM-Closed**: a rule-based nuPlan planner that rolls out IDM proposals and picks the one with the lowest hand-written cost.
- **Closed-loop score (CLS)**: nuPlan's 0–100 driving score; zero on an at-fault collision, otherwise a weighted mix of progress, comfort and safety sub-scores.
