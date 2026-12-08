> **TL;DR** ParkDiffusion++ first proposes six places the ego car might be 4 s from now, each with a probability. Then, for any one of them, it predicts how every nearby car and pedestrian would move in response, as one consistent scene instead of separate per-agent guesses. Two training-only tricks make the "what if" part learnable: a frozen diffusion denoiser that cleans predicted scenes and pushes them away from collisions, and a slowly updated teacher that supplies targets for ego choices nobody recorded. On the Dragon Lake Parking dataset it is best on nine of ten metrics against ego-conditioned predictors such as MotionLM and DTPP, and halves the share of best-of-six scenes that contain a collision (0.03 vs 0.06).

| At a glance | |
|---|---|
| **Task** | "What-if" prediction in a parking lot: propose where the ego car may go, then predict how everyone else reacts to each choice |
| **Input → output** | 4 s of tracks for all agents + a vector map (slots, boundaries, obstacles) → 6 ego endpoint tokens with probabilities; for a chosen token, 6 ranked joint scenes of all agents over the next 4 s |
| **Core idea** | Discrete ego intention tokens + a token-conditioned joint predictor, trained on unrecorded ego choices by distilling from an EMA teacher whose outputs a frozen, safety-guided diffusion denoiser has cleaned |
| **Tested on** | Dragon Lake Parking (DLP) and inD intersections, both recorded by drone; validation splits |
| **Headline result** | DLP: minFDE 0.56 m vs 0.79 m (SceneTransformer); overlap rate 0.03 vs 0.06 (DTPP) |
| **Code** | Not released; the paper gives no code link |

## Why this paper

A planner in a busy parking lot keeps asking "what if?". If I pull into this slot now, does the car behind me wait or squeeze past? If I back up, does the pedestrian stop? Most trajectory predictors answer a different question, "what will everyone do?", and treat the ego as just another agent. In a parking lot that is the wrong question, because what the others do depends heavily on what *you* do. Lane semantics are weak, traffic is mixed, and the paper lists the typical interactions: following a leading car, yielding to oncoming traffic, avoiding pedestrians.

This paper builds a predictor that answers the what-if question directly. It gives the planner a short menu of ego options (six endpoints with probabilities) and, for each one, a forecast of the whole scene in which the other agents react to that option. It also treats collisions between predicted agents, or between an agent and a parked car or wall, as an error in their own right. It is not a planner. It is the kind of model a sampling-based parking planner would want to query once per candidate maneuver.

It is the second paper of a pair from the same group (University of Freiburg and CARIAD). The first, ParkDiffusion (IROS 2025, its own entry in this archive), predicted six futures for each agent separately. ParkDiffusion++ reuses its scene encoder and its style of diffusion denoiser, but changes the question from "what might each agent do?" to "if the ego goes there, what will everyone do together?". After this post you should be able to explain the complete recipe: how the intention menu is learned, how one token reshapes the prediction of every agent, how a denoiser can act as a safety critic during training only, and how a model can be trained on reactions that were never observed.

## Before you read

Five ideas make the rest easy.

- **Marginal vs joint prediction.** A marginal predictor forecasts each agent on its own, usually several futures each. Put agent A's most likely future next to agent B's and the two cars may drive through each other, because nothing made them agree. A joint predictor outputs whole scenes, one future for every agent at once, so the futures fit together. The hard part is the count: with 6 futures for each of 10 agents there are 6¹⁰ ≈ 60 million possible scenes.
- **Ego-conditioned prediction.** The predictor is told what the ego will do (a goal point or a path) and predicts how the others react. Ask it several times with different ego choices and you get "what-if" answers. Earlier models of this kind (WIMP, SceneTransformer, MotionLM, DTPP) need the ego choice from outside, for example from a planner.
- **Counterfactual.** Something that did not happen. A dataset records one ego action per scene. The reactions to every other ego action were never observed, so they have no ground truth. A model trained only on recordings learns reactions to the realized choice and is unconstrained for all others.
- **A diffusion denoiser as a cleaner.** A diffusion model is trained to predict the noise that was added to real data. Subtracting the predicted noise moves a sample toward what real data looks like; in effect the network has learned the direction in which a trajectory becomes more plausible (the gradient of the data's log-likelihood, called the "score"). Here it does not generate anything from scratch. A few subtraction steps "clean" an existing scene, and between them a gradient step on a hand-written cost (collisions, clearance) steers the result. That second part is called guidance.
- **Teacher, student, EMA, stop-gradient.** In knowledge distillation a student network learns from a teacher's outputs instead of from labels. An EMA (exponential moving average) teacher is a slowly averaged copy of the student's own weights, so it changes smoothly and is steadier than the student at any single step. "Stop-gradient" (written sg) means a target is treated as a fixed number: the loss pulls the student toward it, but no gradient flows back into whatever produced the target.

## The problem

The paper names two linked tasks.

1. **Ego intention prediction.** From the scene, propose a small set of plausible places the ego might go next, with probabilities.
2. **Ego-conditioned joint prediction.** For each such intention, predict the future of *all* agents *together*, and make that scene accurate, consistent and safe.

![Figure 1. Two parking-lot scenes. The ego (yellow box) has several possible intentions (Int1–Int5 on top, Int1–Int4 below, yellow arrows). For each one, the other agents (red boxes) may react differently: give way or stop (top), yield or accelerate (bottom). The model has to predict those reactions per intention. (From the paper.)](fig1.jpg)

Figure 1 shows why one forecast is not enough. In the top scene the two small agents in red boxes sit near the paths to Int2 and Int3, so whether they give way or stop depends on which way the ego goes. In the bottom scene the car on the right lies between the paths to Int3 and Int4, and whether it yields or accelerates again depends on the ego (our reading of the figure). A predictor that ignores the ego's choice must average over these cases and gets all of them a little wrong.

| Existing approach | How it works | Where it fails |
|---|---|---|
| Marginal parking predictors (ParkPredict+, ParkDiffusion) | Each agent is predicted separately | Predicted agents can overlap; no reaction to the ego; no safety constraint |
| Joint predictors (M2I, JFP, BiFF, OptTrajDiff) | Scene-consistent futures | The ego's intent is hidden inside the model, so you cannot ask "what if I do X?" |
| Ego-conditioned predictors (PiP, WIMP, SceneTransformer, ScePT, MotionLM, DTPP) | React to a given ego goal or path | The ego input must come from outside, for example a planner's branches. They do not propose the options themselves |

Under all of this lies one hard fact: **the paths not taken have no labels.** If the ego had turned left instead of right, nobody knows what the others would have done. The paper's second difficulty follows from the first: once you add intention selection and conditional decoding, the scenes you produce still have to be accurate on the recorded future, consistent between agents, and free of collisions.

## Key idea

Split the problem into **a few discrete ego intentions** plus **a joint predictor conditioned on one of them**. Then fill in the missing counterfactual labels with a **teacher** whose guesses are cleaned by a frozen diffusion denoiser that also pushes scenes away from collisions. The denoiser and the teacher are used during training only. At run time just the encoder, the tokenizer and one decoder remain.

**An analogy.** A chess player lists a few candidate moves (the intention tokens) and imagines the opponent's reply to each (the conditional prediction). For moves that never occurred in any recorded game, the player learns from a slightly wiser, steadier version of themselves, whose ideas are checked by a referee who knows what real games look like and throws out illegal positions (the safety-guided denoiser). During a real game the referee is gone; the player has internalized the rules.

| | Earlier parking predictors | ParkDiffusion++ |
|---|---|---|
| Output | Several futures per agent, separately | Six whole scenes per ego intention, ranked |
| Role of the ego | Just another agent | The condition: "if the ego goes there" |
| Ego options | Not produced | Six endpoint tokens with probabilities |
| Unrecorded ego choices | Ignored | Trained with teacher-made pseudo-targets |
| Collisions in the prediction | Not penalized, not measured | Penalized in training; measured as overlap rate, including contact with obstacles |

## How it works

The whole pipeline at a glance. Steps 1–4 and 7 run at test time; Steps 5 and 6 exist only during training.

```flow
1. Encode the scene | 10 past steps (4 s) per agent and a map split into soft boundaries and hard obstacles, fused into one context vector.
2. Propose ego intentions | Six learned modes each output an endpoint 4 s ahead and a score; a softmax gives probabilities.
3. Condition on one token | FiLM injects the token into every agent; an exposure gate weights agents near the ego's intended line.
4. Build joint scenes | Six marginal futures per agent, a beam search to six joint scenes, and a learned selector that ranks them.
5. Refine with a safety-guided denoiser | Training only: five project-then-guide steps pull scenes toward realistic, collision-free motion.
6. Train on real and counterfactual tokens | Supervised loss on the recorded intention; with probability 0.5, distillation from an EMA teacher on another token.
7. Run | Encoder, tokenizer and student decoder only: one set of ranked scenes per what-if token.
```

![Figure 2. The whole method. Top left: inputs (agent histories, map and obstacles). Top middle: Stage 1, the ego intention tokenizer, which outputs a bank of endpoint tokens (red: the one matching the recorded future, green: the others). Top right: Stage 2, the conditional joint predictor with a supervised branch and the teacher and student branches of counterfactual knowledge distillation (CKD). Bottom row: inference uses only the encoder, the tokenizer and the student decoder. (From the paper.)](fig2.jpg)

Figure 2 is wide and dense, so Steps 2, 6 and 7 below show its parts enlarged.

**The problem in symbols.** The scene is expressed in an ego-centric frame. There are N agents; agent i = 0 is the ego. Each agent's past is x_i,t for t = 1…T_p, where x_i,t ∈ ℝ^D holds position, heading, velocity and acceleration. The scene context C_scene adds each agent's category c_i (vehicle or pedestrian) and size s_i, plus a vector map of parking slots and static obstacles. The model learns two things: a probability distribution over K_intent discrete ego intentions Z = {z_1, …, z_K}, and

```
p_θ( Y | X, C_scene, z_k )                                  (Eq. 1)
```

In words: the probability of a joint future Y (every agent i = 0…N−1 at every future step t = 1…T_f), given the history X, the context, and one chosen ego intention z_k. θ are the network weights. Note that Y includes the ego itself, so for each intention the model also predicts the ego's own 4 s path toward it. The settings used throughout: T_p = T_f = 10 steps at 0.4 s intervals, so 4 s of history and a 4 s horizon, and K_intent = 6.

### Step 1: Encode the scene

The encoder is inherited from ParkDiffusion, with small changes.

- **Agent history.** Each agent's 10-step history goes through a temporal 1-D convolution (which picks up local patterns such as "slowing down") and then a GRU (a recurrent network that summarizes the sequence). A Transformer encoder then runs *across agents*, so each agent's feature f_i ∈ ℝ^d already knows about its neighbors.
- **Agent type.** A learned affine transform (a scale and a shift chosen by the category) turns f_i into a type-aware feature f̃_i. This is ParkDiffusion's agent type embedding: one network, but a pedestrian and a car are processed differently.
- **Map in two streams.** The vector map is split into **soft constraints** M_soft (drivable boundaries and slot markings, which cars do cross) and **hard constraints** M_hard (physical obstacle segments, which nobody may cross). The ego feature f̃_0 queries each stream with cross-attention: it scores every map element for relevance to the ego and takes a weighted average. A global map summary m is the element-wise maximum over the embedded map features.
- **Fusion.** The ego feature, a social summary f_social (element-wise maximum over the other agents' features) and m are fused into one scene context vector c.

Max-pooling is used for both summaries because it does not care about the order or the number of agents and polylines: a lot with 4 agents and one with 25 give vectors of the same size. The paper gives no layer sizes (d or any other dimension).

### Step 2: Propose ego intentions (Stage 1)

![Figure 2, Stage 1 block, enlarged. Left: inputs, agent histories (ego in magenta) and the map with slots and obstacles. Middle: an agent encoder and a scene encoder feed the intention tokenizer. In the tokenizer panel the six stars ahead of the magenta ego are the endpoint tokens: red is the one matching the recorded future (red dashed line), green are the others. Right: the token bank passed to Stage 2. (From the paper.)](fig6.jpg)

The tokenizer turns the context c into a small menu of ego endpoints. It keeps K_intent = 6 learned **mode embeddings** e_k ∈ ℝ^(d_e), one per menu slot, and for each computes

```
h_k = f_mode( [c ; e_k] )
ĝ_k = linear head(h_k)            a 2-D point: where the ego will be in 4 s
s_k = linear head(h_k)            a score (logit)
p_k = exp(s_k) / Σ_j exp(s_j)     softmax over the six tokens
```

[c ; e_k] is concatenation and f_mode is a small network. In words: the same scene is read six times through six different learned "lenses" e_k; each lens proposes one endpoint and says how likely it is. Because the e_k are learned from data, the paper says they "discover a compact basis of common maneuvers": continue down the aisle, pull toward a slot on the left or the right, slow to a stop. In the tokenizer panel of the figure above, the six stars fan out around the recorded endpoint.

A numeric example (toy numbers, not from the paper): scores s = (2.0, 1.0, 0.5, 0, −0.5, −1.0) give probabilities of about 0.54, 0.20, 0.12, 0.07, 0.04 and 0.03. A planner could keep the top two or three and ignore the rest, or loop over all six.

**Training (Stage 1)** uses a winner-takes-all loss with three parts, weighted by λ_xy, λ_cls and λ_div:

- **Endpoint regression.** Only the token closest to the true 4 s endpoint is pulled toward it, with a SmoothL1 loss. SmoothL1 is quadratic for small errors and linear for large ones (in its common form 0.5·x² below 1 m and |x| − 0.5 above), so one badly wrong sample cannot dominate a batch: an error of 0.5 m costs 0.125, an error of 3 m costs 2.5 instead of 4.5.
- **Mode classification.** A cross-entropy loss teaches the scores s_k to point at that winning token.
- **Diversity regularizer.** Keeps the six tokens apart.

Why winner-takes-all? Suppose that in similar scenes half of the drivers turn into a slot 5 m ahead on the right and half continue 10 m straight on. If every token were pulled toward every outcome, all six would converge on the average, a point between the two that matches nothing and may lie inside a parked car. Pulling only the winner lets one token own "turn in" and another own "continue". The paper gives neither the λ weights nor the form of the diversity term. Stage 1 trains for 20 epochs, and the tokenizer is frozen afterwards.

Why endpoints and not full paths? The paper's argument is that a few points form "a tractable and interpretable interface for downstream planning modules": a planner can loop over a finite list. The price is that a point 4 s ahead says nothing about *how* the ego gets there; that is left to the decoder.

### Step 3: Condition on one token

From here on one token ĝ_k is fixed, and everything is computed for that one what-if.

**Embedding and FiLM.** The token goes through an MLP to give an embedding τ_k ∈ ℝ^(d_τ). For each agent i the context is the concatenation h_i = [f̃_i ; f_social ; m] ∈ ℝ^(d_h): the agent itself, the crowd around it, and the map. FiLM (feature-wise linear modulation) then lets τ_k rescale and shift every channel of h_i. In the standard form,

```
u_i,k = a(τ_k) ⊙ h_i + b(τ_k)
```

where a and b are small learned maps and ⊙ is element-wise multiplication. (The paper names FiLM but prints no formula.) In words: the token is not just appended as one more input; it changes how loudly each feature of each agent speaks. A channel that encodes "this agent is in the aisle ahead" can be amplified when the token sends the ego down that aisle and muted when it sends the ego into a side slot.

**Exposure gate.** Not every agent cares about the ego's plan. Let ℓ_k be the straight line segment from the ego's last position to the token ĝ_k, and p_i the last observed position of agent i. The exposure of agent i is

```
e_i = σ( α · [R_path − d_line(p_i, ℓ_k)]₊  +  β · [R_end − ‖p_i − ĝ_k‖]₊ )      (Eq. 2)
```

- d_line is the shortest distance from the agent to the segment ℓ_k; ‖p_i − ĝ_k‖ is the distance to the token itself.
- [x]₊ = max(0, x), a ReLU: each term is positive only when the agent is closer than the radius.
- R_path and R_end are the radii of a "corridor" around the ego's intended line and a "disc" around its endpoint; α and β set how fast exposure grows inside them. All four are learned.
- σ is the sigmoid, which maps the sum into (0, 1).

In words: an agent inside the corridor to the token, or near the token, is exposed to this ego intention, and the deeper inside, the more exposed. A small gating network then uses e_i to modulate the agent's feature u_i,k. It is a soft gate, not a hard yes/no selection, so an agent just outside the corridor still has some influence. The paper's reason for the gate: without it the prediction becomes "over-sensitive to irrelevant agents". Changing the ego token would also change the forecast of a car on the far side of the lot, which costs accuracy.

A two-line example (toy parameters, not from the paper: α = β = 1, R_path = 2 m, R_end = 3 m). A pedestrian 0.5 m from the corridor's center line and 10 m from the token gets e = σ(1.5 + 0) ≈ 0.82. A car 6 m from the line and 8 m from the token gets e = σ(0) = 0.5.

That second number shows a quirk of Eq. 2 as printed. Both ReLU terms are never negative, so if α and β are positive the exposure never falls below σ(0) = 0.5. "Not exposed" therefore reads as 0.5, not 0, and the gating network has to learn that 0.5 means "leave this agent alone". The paper states e_i ∈ [0, 1] and does not comment; the learned α and β could in principle turn negative, but nothing in the text suggests it. The gating network's form is not given either.

### Step 4: Build joint scenes

The decoder now has an intention-conditioned, exposure-gated feature for every agent. It produces joint scenes in three moves.

1. **Marginals.** For each agent, M = 6 candidate futures (10 steps each), each with a compact per-mode feature.
2. **Beam search.** Trying every combination is hopeless: there are M^N scenes, which for 10 agents is 6¹⁰ = 60,466,176. Instead a beam search takes the top-R candidates of each agent and builds scenes agent by agent, keeping only the best few partial scenes at every step. The output is K_scene = 6 diverse joint candidates. With a beam of 6 and R candidates per agent, the work grows like 6 · R · N instead of 6^N; with R = 3 (our toy value) and 10 agents that is 180 partial-scene evaluations instead of 60 million. The paper gives neither R nor the score used to rank partial scenes.
3. **Scene selector.** A learned network scores each of the six candidates from the global context and the **sum** of the per-mode features of the futures it contains, and a softmax turns the scores into probabilities. The top-scoring scene is the model's single answer; the "f-" metrics in the Results use it.

Why build scenes from marginals instead of decoding scenes directly? Marginal decoders are well understood and cheap, and this is the structure the authors already had in ParkDiffusion. The beam search and the selector together are what turn "six futures per agent" into "six scenes". The ablation shows that this is the largest single improvement in the paper: replacing random combination with the joint selector cuts minFDE from 1.06 m to 0.75 m and the overlap rate from 0.21 to 0.12 (Table III in the Results).

### Step 5: Refine with a safety-guided denoiser (training only)

The scenes from Step 4 are not guaranteed to be realistic or collision-free. During training a separate network checks and corrects them.

**The pretrained denoiser.** ε_ψ (weights ψ) is trained on real trajectories in the usual diffusion way: take a clean future Y_0, add Gaussian noise ξ at a noise level σ, and train the network to predict ξ. A network that can predict the added noise has implicitly learned ∇_Y log p(Y), the direction in which a trajectory becomes more plausible. Its structure follows the Leapfrog Diffusion Model (LED), as in ParkDiffusion. It is trained beforehand and **frozen** in Stage 2: its outputs are used as fixed targets and no gradient flows into ψ. When it refines a scene it receives the same intention token as the decoder, so the ego cost terms below know the line ℓ_k and the token ĝ_k.

**Project-then-guide.** Instead of running a full stochastic diffusion chain from pure noise, the paper applies a short deterministic refinement to an existing scene. One step s is

```
Y(s+½) = Y(s)   − ε_ψ( Y(s), σ_s ; C_scene, ĝ_k )        (project)
Y(s+1) = Y(s+½) − η_s · ∇_Y C( Y(s+½) )                    (guide)       (Eq. 3)
```

- Y(s) is the current scene estimate, σ_s the noise level assumed at step s, and η_s a step size.
- **Project**: subtract the noise the denoiser sees. This projects the scene onto the learned "data manifold": jerky or implausible parts are smoothed toward motion that looks like the data.
- **Guide**: take one gradient step down a hand-written cost C(Y), described next. This pushes the scene away from rule violations such as overlaps.

The refinement runs t_steps = 5 such steps. The paper gives no values for σ_s or η_s. As printed, the projection subtracts the predicted noise without any noise-level scaling, which is simpler than a standard diffusion sampler step.

**The cost C(Y)** sums five terms:

| Term | Formula (where printed) | What it punishes |
|---|---|---|
| Agent–agent overlap C_ov | Σ over t and i ≠ j of ( r_i + r_j − ‖y_i,t − y_j,t‖ )₊² (Eq. 4) | Two agents closer than the sum of their safety radii |
| Obstacle clearance C_obs | Σ over i and t of ( m_obs − d_min(i,t) )₊² (Eq. 5) | An agent's rectangular footprint closer to an obstacle segment than the margin m_obs |
| Ego path tube C_tube | not printed | The ego trajectory y_0,t leaving a tube of radius R_tube around its line ℓ_k |
| Ego endpoint C_end | not printed | The ego not ending near its token ĝ_k |
| Smoothness C_sm | not printed | Large velocity and acceleration magnitudes |

Both printed terms are squared hinges: zero when there is enough room, growing quadratically with the violation. A numeric example for Eq. 4 (toy numbers): two cars with a safety radius of 1 m each stand 1.5 m apart at some time step. The overlap is 2 − 1.5 = 0.5 m and the cost is 0.5² = 0.25 (counting the pair once). Its gradient with respect to each car's position has size 2 · 0.5 = 1.0 and points toward the other car, so a guide step with η = 0.2 moves each car 0.2 m away. The gap becomes 1.9 m and the cost drops to 0.01. The overlap and clearance terms make scenes safe, the tube and endpoint terms make the ego actually do what the token says, and the smoothness term keeps the motion physical. The paper gives no values for r_i, m_obs, R_tube or the weights of the five terms.

**Where the refined scenes are used.** In two places, both in Step 6: as a consistency target for the decoder's prediction under the recorded intention, and as the teacher's target under a counterfactual intention. The denoiser never runs at test time.

### Step 6: Train on real and counterfactual tokens (Stage 2)

![Figure 2, Stage 2 block, enlarged. Three branches share one decoder. Supervised learning (top): the ground-truth token drives Decoder_θ to a raw scene Y_raw, which the frozen denoiser turns into Ỹ_GT; L_GT ties these to the recorded future Y_GT. Teacher branch (middle): the EMA copy Decoder_θ̄ plus the same denoiser make the target Y_ref^teach. Student branch (bottom): Decoder_θ produces Y_raw^stu for the same counterfactual token, and L_KD pulls it toward the teacher's target. Right: the Stage 2 objective L_S2 = L_GT + L_KD. (From the paper.)](fig5.jpg)

Stage 2 freezes the tokenizer and the denoiser and trains only the decoder θ (Steps 3 and 4), for 20 epochs. Every batch runs the supervised branch; with probability p_cf = 0.5 it also runs the counterfactual branch.

**Supervised branch.** Take the ground-truth token ĝ_k\*, the one that stands for what the ego really did. (The paper calls it the GT token; it does not say whether this is the true endpoint itself or the closest Stage 1 token.) The decoder predicts Y_raw = Decoder_θ(X, C_scene, ĝ_k\*), and the denoiser refines a copy, Ỹ_GT = Denoiser_ψ(Y_raw, C_scene, ĝ_k\*). The loss is

```
L_GT = λ_raw · L_SUP( Y_raw, Y_gt )  +  λ_cons · ‖ Y_raw − sg[Ỹ_GT] ‖²  +  λ_safe · CoL_δ( Y_raw )      (Eq. 11)
```

- L_SUP is the supervised loss against the recorded future Y_gt, applied both to the per-agent marginals and to the selected joint scene. Its exact form is not printed.
- The consistency term pulls the raw prediction toward its own cleaned version, which is held fixed by sg[·]. The paper's phrase is that it "encourages cooperation with the frozen refiner": over time the decoder learns to output scenes the refiner would not need to change.
- CoL_δ is a differentiable collision-overlap penalty with clearance δ, applied directly to the raw prediction.

**Counterfactual knowledge distillation (CKD)** teaches the reactions that were never recorded.

```flow
1. Pick an unrecorded choice | With probability 0.5 per batch, take a Stage 1 token other than the ground-truth one, chosen by Stage 1 rank.
2. Teacher predicts | The EMA copy of the decoder predicts the joint scene for that token.
3. Denoiser cleans | Five project-then-guide steps make the scene plausible and push it away from collisions.
4. Student matches | The decoder predicts the same token's scene without refinement and is pulled toward the cleaned target, plus a collision penalty.
```

The teacher's weights θ̄ follow the student's weights θ by an exponential moving average after every step:

```
θ̄ ← τ · θ̄ + (1 − τ) · θ,        τ ∈ [0.99, 0.999]          (Eq. 6)
```

In words: the teacher is a running average of the student over roughly the last 1/(1 − τ) steps, about 100 steps for τ = 0.99 and about 1,000 for τ = 0.999. If one weight of the student jumps from 0 to 1 and stays there, a teacher with τ = 0.99 shows 0.01 after one step and about 0.63 after 100 steps (1 − 0.99¹⁰⁰). So the teacher does not chase every noisy update of the student. The paper does not say which value in the range it uses.

With a counterfactual token ĝ_k̃ (k̃ ≠ k\*):

```
Y_raw^teach = Decoder_θ̄( X, C_scene, ĝ_k̃ )                 (Eq. 7)
Y_ref^teach = Denoiser_ψ( Y_raw^teach, C_scene, ĝ_k̃ )       (Eq. 8)
Y_raw^stu   = Decoder_θ( X, C_scene, ĝ_k̃ )                  (Eq. 9)

L_KD = λ_kd · ‖ Y_raw^stu − sg[ Y_ref^teach ] ‖²  +  λ_safe · CoL_δ( Y_raw^stu )      (Eq. 10)
```

In words: the steady teacher guesses how everyone would react if the ego went to the other token; the denoiser turns that guess into a realistic, collision-free scene; the student, which will be the only decoder at run time, learns to produce that cleaned scene in one pass, without help. Only θ receives gradients. θ̄ moves only through Eq. 6, and ψ never changes.

Why each piece is there:

- **Why a teacher at all?** There is no label for the counterfactual scene. Something has to propose one, and the model's own predictions are the only source that knows this scene.
- **Why EMA and not the student itself?** A target that moves with every update makes training chase its own noise. The averaged copy is steadier.
- **Why the denoiser on the teacher?** Without it the student would copy the teacher's mistakes, collisions included. The denoiser brings two pieces of outside knowledge: what real motion looks like (from its training data) and the safety rules (from the cost). The ablation confirms this is what matters: an EMA teacher alone changes almost nothing.
- **Why no denoiser on the student?** Because at run time there is none. The student has to produce clean scenes by itself.

The Stage 2 objective is

```
L_S2 = L_GT + 1{CF} · L_KD,        CF ~ Bernoulli(p_cf)          (Eq. 12)
```

1{CF} is 1 when a coin flip with probability p_cf = 0.5 says to run the counterfactual branch in this batch, and 0 otherwise. So half the batches see only real supervision, and half see real plus counterfactual. None of the λ weights (λ_raw, λ_cons, λ_safe, λ_kd) or the clearance δ is given.

**Training setup.** All positions are in an ego-centric frame, aligned in preprocessing. AdamW with learning rate 1e−4 on a cosine schedule, 20 epochs per stage, two NVIDIA A100 GPUs. The same settings are used for all benchmark runs; the ablations change one setting at a time.

### Step 7: Run it

![Figure 2, inference row. Inputs go through the encoder and the intention tokenizer; one intention token is fed to the student decoder, which outputs the final joint trajectory. No teacher and no denoiser. (From the paper.)](fig7.jpg)

At test time the model is: encoder → tokenizer (six tokens with probabilities) → pick a token → decoder → six ranked joint scenes for that token. For the full what-if picture you loop over the tokens you care about; the encoder output can be reused, and only the conditioning and decoding repeat. The paper does not report runtime, model size, or the cost of a loop over six tokens.

## Worked example

**Part 1. One scene, two questions.** Toy numbers for illustration, not from the paper. The ego is in an aisle at (0, 0), facing +x. Token A at (8, −3) means "pull right into a slot 8 m ahead". Token B at (15, 0) means "continue 15 m down the aisle". We apply the exposure gate of Eq. 2 with α = β = 1, R_path = 2 m and R_end = 3 m.

| Agent (last position, m) | Under token A | Under token B |
|---|---|---|
| Car waiting behind the target slot (9, −5) | 2.24 m from line and token → σ(0 + 0.76) = 0.68 | 5.0 m from line, 7.8 m from token → σ(0) = 0.50 |
| Oncoming car in the aisle (13, 1) | 6.4 m from line and token → σ(0) = 0.50 | 1.0 m from line, 2.24 m from token → σ(1.0 + 0.76) = 0.85 |
| Pedestrian next to the ego (4, −1) | 0.47 m from line, 4.5 m from token → σ(1.53) = 0.82 | 1.0 m from line, 11 m from token → σ(1.0) = 0.73 |
| Car parked three rows away (5, 12) | far from both → 0.50 | far from both → 0.50 |

Read the table row by row. The waiting car matters under A, where the ego will stop right in front of it, and sits at the floor under B. The oncoming car is the opposite. The pedestrian is relevant under both, because both corridors start at the ego. The far car stays at the 0.5 floor either way. With the same history and the same map, the decoder now gets two differently weighted pictures of the crowd, and outputs two different scenes. A planner can compare "A: the waiting car holds still and nobody else is disturbed" with "B: the oncoming car must slow or shift aside", and choose.

What training adds in this toy case. Under B, suppose the beam search pairs the oncoming car's most likely marginal (straight on at 3 m/s) with the ego's own predicted path to (15, 0), so that the two cars pass 1.2 m apart at one step. If this is a counterfactual token for this sample, the teacher's scene goes through the denoiser: with safety radii of 1 m each, Eq. 4 flags (2 − 1.2)² = 0.64 at that step and the guide steps push the cars apart. The student is then trained toward the corrected scene, so next time it predicts that under token B the oncoming car bends aside or slows.

**Part 2. A real case from the paper (Figure 3, DLP).**

![Figure 3, top row, panels 1 and 2 (DLP parking lot). The ego is the black box, other agents are gray. Blue: past. Red: recorded future. Green: prediction. Left: conditioned on the most likely Stage 1 intention (red star), the green paths lie on the red ones, including the ego's own path to the star. Right: conditioned on a different intention (green star, a little to the left), the paper reports that the agent at the ego's front-left (gray box above the ego) adjusts its path to yield. (From the paper.)](fig3.jpg)

| Step | What happens |
|---|---|
| 1 | Stage 1 proposes six endpoints. The most likely one (red star, left panel) lies where the ego really went. |
| 2 | Conditioned on it, the green futures of all agents follow the red recordings closely, the ego's own path included. |
| 3 | The same scene is conditioned on a different endpoint (green star, right panel). No recording exists for this what-if. |
| 4 | The car at the ego's front-left now gets a different future: per the paper it adjusts its trajectory to yield, "preventing a potential conflict". The agents in the lower left, far from the ego's new line, look unchanged (our reading of the figure), which is what the exposure gate is for. |
| 5 | The authors point out a side effect. That car yields further left than needed, which brings it closer to pedestrians. They attribute it to the collision penalty treating all agents alike, with no priority for vulnerable ones. |

![Figure 3, top row, panels 3 and 4 (DLP). Two more what-ifs for the same scene: an endpoint to the ego's front-right (left panel) and one straight ahead (right panel). Colors as before. The paper does not comment on these two panels. (From the paper.)](fig8.jpg)

In Figure 3's panels 3 and 4 we see no clear change in the other agents at this resolution. Our reading: no agent sits close to these two short corridors, so their exposure stays low and their predictions stay as in panel 1. This is the behavior one wants (only the agents in the way should react), but the paper offers no number that measures it.

## Results

**Setup.** Two drone datasets, with the same splits as ParkDiffusion. DLP (Dragon Lake Parking) covers dense, unstructured parking lots: 51,750 training and 5,750 validation samples. inD covers urban intersections with many vehicle–pedestrian interactions; the authors use the Bendplatz and Frankenburg scenes, 34,014 training and 4,859 validation samples. All numbers are on the validation splits.

**Baselines.** No earlier method learns both intention prediction and conditional joint prediction, so the paper compares against ego-conditioned predictors that take the ego input from outside: WIMP, SceneTransformer, ScePT, MotionLM and DTPP. All of them get the same vectorized-map frontend (taken from ParkDiffusion) and keep their core architecture. ParkDiffusion† is the predecessor with its scenes built by picking one marginal per agent uniformly at random. Which ego input the baselines receive, and which token ParkDiffusion++ is conditioned on for the reported numbers, is not stated.

**Metrics.** Each sample gets K_scene = 6 joint scenes.

- **min- (oracle)** metrics take the best of the six; **f- (final)** metrics take the one the selector ranks first.
- **ADE / FDE**: average / final displacement error in meters over the agents of a scene.
- **MR (miss rate)**: a sample is a miss if none of the six scenes has *all* valid agents within 2.0 m at the final step. This is scene-level, so it is much stricter than a per-agent miss rate.
- **OR (overlap rate)**: the share of evaluated scenes with any vehicle–vehicle, vehicle–pedestrian or vehicle–obstacle contact. Counting contacts with obstacles is the paper's own addition for parking lots, where cars touching obstacles is a common failure.
- **mAP**: the area under the precision–recall curve over the six candidates of a sample, where a candidate counts as correct if all valid agents end within 2.0 m. High mAP means the scenes the selector is confident about are the correct ones.

Lower is better for ADE, FDE, MR and OR; higher is better for mAP. Bold marks the best value in each column.

**DLP, best of six scenes (Table I, oracle half)**

| Model | minADE / minFDE (m) | minMR / minOR | mAP |
|---|---|---|---|
| ParkDiffusion† | 0.52 / 1.06 | 0.48 / 0.21 | 0.68 |
| WIMP | 0.62 / 1.20 | 0.46 / 0.18 | 0.70 |
| SceneTransformer | 0.36 / 0.79 | 0.28 / 0.07 | 0.92 |
| ScePT | 0.38 / 0.86 | 0.30 / 0.08 | 0.90 |
| MotionLM | 0.32 / 0.80 | 0.29 / 0.08 | 0.95 |
| DTPP | 0.32 / 0.82 | 0.27 / 0.06 | 0.94 |
| **ParkDiffusion++** | **0.29 / 0.56** | **0.23 / 0.03** | **0.97** |

**DLP, top-ranked scene (Table I, final half)**

| Model | f-ADE / f-FDE (m) | f-MR / f-OR | f-mAP |
|---|---|---|---|
| ParkDiffusion† | 0.90 / 1.78 | 0.63 / 0.28 | 0.57 |
| WIMP | 0.84 / 1.60 | 0.55 / 0.24 | 0.62 |
| SceneTransformer | 0.55 / 1.08 | 0.41 / 0.12 | 0.84 |
| ScePT | 0.61 / 1.28 | 0.37 / 0.11 | 0.88 |
| MotionLM | **0.34** / 0.88 | 0.35 / 0.10 | 0.94 |
| DTPP | 0.50 / 1.21 | 0.33 / 0.09 | 0.92 |
| **ParkDiffusion++** | 0.36 / **0.66** | **0.29 / 0.05** | **0.95** |

**inD, best of six scenes (Table II, oracle half)**

| Model | minADE / minFDE (m) | minMR / minOR | mAP |
|---|---|---|---|
| ParkDiffusion† | 0.86 / 1.60 | 0.58 / 0.31 | 0.66 |
| WIMP | 0.78 / 1.48 | 0.52 / 0.28 | 0.72 |
| SceneTransformer | 0.58 / 1.10 | 0.43 / 0.19 | 0.84 |
| ScePT | **0.40** / 0.88 | 0.36 / 0.15 | 0.91 |
| MotionLM | 0.48 / 1.05 | 0.39 / 0.15 | 0.89 |
| DTPP | 0.49 / 0.96 | 0.38 / 0.13 | 0.87 |
| **ParkDiffusion++** | 0.42 / **0.78** | **0.32 / 0.07** | **0.93** |

**inD, top-ranked scene (Table II, final half)**

| Model | f-ADE / f-FDE (m) | f-MR / f-OR | f-mAP |
|---|---|---|---|
| ParkDiffusion† | 1.12 / 2.05 | 0.68 / 0.38 | 0.54 |
| WIMP | 0.99 / 1.82 | 0.61 / 0.33 | 0.60 |
| SceneTransformer | 0.86 / 1.65 | 0.51 / 0.22 | 0.69 |
| ScePT | 0.67 / 1.35 | 0.47 / 0.18 | 0.74 |
| MotionLM | 0.63 / 1.31 | 0.43 / 0.18 | 0.81 |
| DTPP | **0.61** / 1.22 | 0.45 / 0.16 | 0.76 |
| **ParkDiffusion++** | 0.66 / **1.18** | **0.38 / 0.09** | **0.83** |

**What each component adds (Table III, DLP, oracle metrics).** Each row includes the rows above it.

| Variant | minADE / minFDE (m) | MR / OR | mAP |
|---|---|---|---|
| Random marginals (ParkDiffusion†) | 0.52 / 1.06 | 0.48 / 0.21 | 0.68 |
| + joint selector (JS) | 0.37 / 0.75 | 0.38 / 0.12 | 0.85 |
| + safety-guided denoiser (SGD) | 0.32 / 0.60 | 0.26 / 0.05 | 0.92 |
| + CKD (full model) | 0.29 / 0.56 | 0.23 / 0.03 | 0.97 |

**The intention tokenizer (Table IV, DLP).** "Capacity" is how many tokens Stage 1 provides to the CKD module; "token source" is how the counterfactual token is drawn when there are six.

| Setting | minADE / minFDE (m) | MR / OR | mAP |
|---|---|---|---|
| Capacity 1 (GT token only) | 0.31 / 0.60 | 0.27 / 0.04 | 0.96 |
| Capacity 6 (default) | 0.29 / 0.56 | 0.23 / 0.03 | 0.97 |
| Capacity 12 | 0.30 / 0.58 | 0.23 / 0.03 | 0.97 |
| Capacity 18 | 0.34 / 0.62 | 0.25 / 0.04 | 0.94 |
| Source: Stage 1 ranking (default) | 0.29 / 0.56 | 0.23 / 0.03 | 0.97 |
| Source: Stage 1 random | 0.33 / 0.63 | 0.34 / 0.07 | 0.92 |
| Source: GT + noise | 0.31 / 0.60 | 0.27 / 0.04 | 0.96 |

**Counterfactual distillation (Table V, DLP).**

| Setting | minADE / minFDE (m) | MR / OR | mAP |
|---|---|---|---|
| p_cf = 0.00 | 0.32 / 0.60 | 0.26 / 0.05 | 0.92 |
| p_cf = 0.25 | 0.31 / 0.59 | 0.28 / 0.04 | 0.96 |
| p_cf = 0.50 (default) | 0.29 / 0.56 | 0.23 / 0.03 | 0.97 |
| p_cf = 0.75 | 0.35 / 0.64 | 0.27 / 0.04 | 0.94 |
| Teacher: none (no CKD) | 0.32 / 0.60 | 0.26 / 0.05 | 0.92 |
| Teacher: EMA only | 0.32 / 0.59 | 0.26 / 0.05 | 0.93 |
| Teacher: EMA + unguided denoiser | 0.30 / 0.58 | 0.25 / 0.05 | 0.93 |
| Teacher: EMA + safety-guided denoiser | 0.29 / 0.56 | 0.23 / 0.03 | 0.97 |

How to read these numbers:

- **The end point improves the most.** On DLP minFDE is 0.56 m against 0.79 m for the next best (SceneTransformer), 29% lower, and f-FDE is 0.66 m against 0.88 m (MotionLM), 25% lower. Our reading: conditioning on where the ego ends anchors the end of everyone else's path.
- **Fewer impossible scenes.** On DLP the overlap rate is 0.03 against 0.06–0.21 (best of six) and 0.05 against 0.09–0.28 (top-ranked). On inD it is 0.07 against 0.13 and 0.09 against 0.16 for the best baseline (DTPP), roughly half.
- **The top-ranked scene is almost as good as the best one.** For ParkDiffusion++ minFDE is 0.56 m and f-FDE 0.66 m on DLP. For DTPP the same pair is 0.82 and 1.21 m. So ParkDiffusion++'s selector picks a near-best scene, which matters because a planner will usually consume only the top one. The high f-mAP (0.95) says the same.
- **Average error is not always the best.** MotionLM has a slightly lower f-ADE on DLP (0.34 vs 0.36 m). On inD, ScePT wins minADE (0.40 vs 0.42 m) and DTPP wins f-ADE (0.61 vs 0.66 m). The authors' explanation: CKD and the safety-guided denoiser teach the model to be safe, while real drivers are sometimes more aggressive. Every other metric on both datasets is best for ParkDiffusion++, so the paper's text and tables agree.
- **The joint selector is the largest step; the denoiser buys most of the safety; CKD adds the last bit.** minFDE goes 1.06 → 0.75 → 0.60 → 0.56 m and OR 0.21 → 0.12 → 0.05 → 0.03 as the three parts are added.
- **CKD is easy to overdo.** With p_cf = 0.75, minFDE is 0.64 m, worse than with no CKD at all (0.60 m). Drawing counterfactual tokens at random instead of by Stage 1 rank gives 0.63 m and a miss rate of 0.34, also worse than no CKD (0.26). Eighteen tokens give 0.62 m. Six tokens drawn by rank and a probability of 0.5 are the sweet spot. Our reading: implausible counterfactuals produce bad teacher targets, and the student learns them.
- **The teacher needs the safety terms.** An EMA teacher alone changes almost nothing (minFDE 0.59 vs 0.60 m, OR 0.05 both). An unguided denoiser gives 0.58 m with OR still 0.05. Only the full safety-guided denoiser reaches 0.56 m and OR 0.03.
- **Two oddities in the ablation tables.** The "capacity 1 (GT token)" row and the "GT + noise" row are identical in all five numbers; the paper does not comment. And p_cf = 0.25 has a worse miss rate than p_cf = 0 (0.28 vs 0.26) while its mAP is much better (0.96 vs 0.92). With no repeated runs, differences of 0.01–0.02 in these tables should not be over-read.
- **Not comparable with ParkDiffusion's own numbers.** ParkDiffusion reported a DLP minADE of 0.16 m, but per agent (best of six per agent). Here a scene counts only when all agents are right together, which is why the same model, as ParkDiffusion†, scores 0.52 m.
- **Still not collision-free.** A top-ranked scene contains a contact 5% of the time on DLP and 9% on inD.

**Qualitative results on inD.** The bottom row of Figure 3 repeats the what-if exercise at an intersection.

![Figure 3, bottom row, panels 1 and 2 (inD intersection). Left: conditioned on the most likely intention (red star) just ahead of the ego (black box), the predictions follow the recordings. Right: conditioned on an intention to the front-left (green star), the ego's own predicted path (green) bends toward it, away from its recorded path (red). (From the paper.)](fig4.jpg)

![Figure 3, bottom row, panels 3 and 4 (inD). Left (panel 3): an endpoint further ahead, so the ego would accelerate; the paper reports that a pedestrian is predicted to yield in response. Right (panel 4): an endpoint close in front of the ego, so the ego would slow down. (From the paper.)](fig9.jpg)

The paper also reports a conservative tendency on inD: a pedestrian behind the ego is predicted to move slower than in the recording, and two pedestrians at the upper left adjust their paths to avoid each other. This matches the ADE pattern in the tables: the model errs on the side of caution.

## Limitations

The authors name two limitations: the guidance cost is **hand-crafted**, and there is a **gap between offline counterfactual supervision and closed-loop control**. They also report the **conservative bias** above, including the car that yields toward pedestrians because the collision penalty has no notion of vulnerable agents.

What we notice in addition:

- **The what-if quality is never measured.** Every number scores the scenes against the one recorded future. Reactions to other intentions, the whole point of the paper, are shown only as pictures, because no ground truth exists. A model that ignored the token for all non-ego agents would not be penalized by these metrics.
- **Open loop only.** Whether these predictions make a planner safer or faster is not tested.
- **Short horizon.** 4 s ahead from 4 s of history. A parking maneuver with a direction change takes longer, and the "intention" is a point 4 s away, not a slot.
- **A straight line stands for the ego's path** in both the exposure gate and the tube cost. A reverse-in or three-point turn is not a straight line.
- **Drone data.** Every agent is visible and cleanly tracked from above, and the map is exact.
- **Evaluation details.** Validation splits only, a single run per setting, no runtime and no model size. It is not stated which token is used for evaluation or which ego input the baselines receive.
- **Many missing settings.** Layer sizes, all λ weights, the beam width R and its score, the radii r_i, margins m_obs and δ, R_tube, step sizes η_s and noise levels σ_s, and the exact EMA rate are not given. There is no code link, so the method cannot be reproduced exactly from the paper.
- **The exposure floor.** As printed, Eq. 2 cannot output less than 0.5 for positive α and β, so the gate's "off" state is not 0 (see Step 3).

## Questions you might have

**Q. How does this relate to ParkDiffusion, which has its own entry here?**
ParkDiffusion (IROS 2025) is the predecessor by the same authors. It predicts six futures per agent separately, with a leapfrog diffusion model whose denoiser is the last stage of the generator, plus a soft-then-hard map encoder, an agent-type modulation and a point-mass motion model. ParkDiffusion++ keeps the encoder ideas (convolution + GRU history encoder, type-aware features, soft and hard map streams) and an LED-style denoiser, but turns the denoiser from a generator into a training-only critic and adds the intention tokens, the conditioning, the joint selector and CKD. Whether ParkDiffusion's motion-model output layer survives is not stated. The two papers' DLP numbers measure different things (per-agent vs whole-scene), so 0.16 m there and 0.29 m here are not a regression.

**Q. If the denoiser is gone at run time, how can it make the predictions safer?**
It shapes what the decoder learns. In both branches the decoder is pulled toward denoised, collision-penalized scenes (the consistency term in Eq. 11 and the distillation target in Eq. 10), and both losses also put a collision penalty directly on the raw output. After training the decoder has absorbed those corrections. The ablation supports this: adding the denoiser cuts the overlap rate from 0.12 to 0.05. Nothing is guaranteed, though: a top-ranked DLP scene still contains a contact 5% of the time.

**Q. Isn't the teacher just the model grading its own homework?**
Partly, and the ablation shows that this part alone is useless: an EMA teacher without a denoiser gives minFDE 0.59 m against 0.60 m without CKD, and the overlap rate stays at 0.05. The value comes from the frozen denoiser, which brings knowledge the decoder lacks: a prior learned from real trajectories and hand-written safety rules. Bad counterfactuals even hurt: drawing the tokens at random from the Stage 1 bank, rather than by rank, gives a worse miss rate than no CKD at all (0.34 vs 0.26).

**Q. Why is FDE the best everywhere while ADE sometimes is not?**
FDE scores the end point, and the end point is what the conditioning anchors: once the ego's endpoint is fixed, the others' end positions are easier to place. ADE averages over the whole 4 s and also rewards matching the speed profile along the way. The authors attribute the weaker ADE (f-ADE 0.36 vs 0.34 m for MotionLM on DLP, 0.66 vs 0.61 m for DTPP on inD) to the safety training: the model prefers cautious motion, while real drivers are sometimes more aggressive. The qualitative pedestrian predicted slower than in reality is an example.

**Q. Why fixed endpoint tokens instead of conditioning on a full ego trajectory, as DTPP does?**
A planner can supply full trajectories, but then it must already know which ones to try. Tokens let the predictor propose the options itself, and a point is a compact, interpretable condition. The price is that the path between now and the endpoint is assumed to be roughly a straight line, in the exposure gate and in the tube cost, and that the menu has a fixed size. The ablation says six is about right for this horizon: 12 tokens is slightly worse and 18 clearly worse (minFDE 0.62 m), which the authors read as too many counterfactuals confusing the predictor.

**Q. What would I need to use this inside a planner?**
Tracked agents with position, heading, velocity and acceleration at 0.4 s spacing for 4 s, their class and size, and a vector map with drivable boundaries kept separate from obstacle segments, all in the ego frame. Then an implementation of the encoder, the tokenizer, a marginal decoder with beam search and selector, an LED-style denoiser, and the two-stage training, without code and with the missing settings listed under Limitations. At run time the planner calls the decoder once per token of interest and treats the top scene, or all six scenes with their probabilities, as moving obstacles for the branches that head toward that token. Whether that fits a replanning cycle is unknown, because no runtime is reported.

## Practical lens

**Where it fits a parking stack.** In the committed-trajectory-distribution planner (IROS 2023) a network predicted where good ego trajectories lie and the sampling-based planner sampled from it; LA3T\* (T-ASE 2025) then let the share of learned samples follow the network's confidence. ParkDiffusion++ supplies the other half for a dynamic lot: for each ego option, how the others respond. Its six tokens with their softmax probabilities are a learned goal distribution for biasing samples, and how peaked those probabilities are is exactly the kind of confidence signal LA3T\*'s adaptive biasing ratio already consumes. The conditional joint prediction is a per-branch obstacle model: when a tree branch heads toward token B, its edges are collision-checked against the scene predicted under B. That is what a narrow-aisle planner needs when another car is waiting or approaching.

**What would break on a real car.**

- **Horizon and goal mismatch.** TargetTree-RRT\* plans the whole maneuver to a slot pose, often with gear changes, and its target tree is built from continuous-curvature paths into that slot. A 4 s endpoint is a waypoint, not a slot, and a reverse-in maneuver may end nowhere near "4 s ahead".
- **Straight-line geometry.** The exposure gate and the tube cost both use a straight segment from the ego to the token. In a three-point turn or a reverse-in, the agents that matter are often not on that line.
- **Perfect tracks.** DLP and inD are filmed from above. A real car sees the lot from inside, between pillars and parked cars, partly through distorted AVM fisheye images. Histories will be short, noisy and often missing, exactly when an agent steps out from behind a parked van.
- **No guarantee at run time.** The denoiser is used only in training. The planner still needs its own collision check, and a 5% contact rate in top-ranked scenes means a predicted scene cannot be treated as safe by construction.
- **Unknown runtime.** Six tokens times a joint decode may or may not fit inside a replanning cycle on a car's onboard computer.

**What you could try in a week.** Reproducing the model without code is not a one-week job, so first ask the question that decides whether it is worth it: does ego conditioning matter in real parking data? On DLP, cluster the ego's 4 s endpoints into six groups, a cheap stand-in for the tokens. Find pairs of similar scenes (similar ego history and nearby layout) in which the ego went to different groups, and measure how much the other agents' recorded futures differ, split by an exposure value computed with Eq. 2 and hand-set radii. Small differences mean a cheap marginal predictor is enough for the planner. Large differences concentrated on high-exposure agents justify building the full model. As a half-day side task, implement the two printed cost terms (Eq. 4 and 5) as a checker and run it on whatever predictor is already in use: an overlap rate that counts contact with obstacles is a metric any parking experiment should report anyway.

**Paper opportunity.** Two angles. First, close the loop: use the intention tokens and their probabilities as sampling biases, and the conditional joint prediction as a per-branch obstacle model, inside a sampling-based parking planner, and evaluate in closed loop on DLP replays (CoPark, also in this archive, built such a replay protocol). The authors list coupling with planning as future work and name the gap to closed-loop control as a limitation. Second, make the geometry nonholonomic: replace the straight segment ℓ_k with the planner's own continuous-curvature candidate path (forward or reverse) in the exposure gate and the tube cost, and replace endpoint tokens with slot-level goals. That turns "what if I go 8 m that way" into "what if I back into slot 14", which is the question TargetTree-RRT\* actually needs answered.

## Key terms

- **Ego intention token**: one of six learned candidate endpoints for the ego car 4 s ahead, each with a probability.
- **Joint prediction**: predicting all agents' futures together, as whole scenes, so that they are consistent with each other.
- **Counterfactual**: what would have happened under an ego choice that was not taken; it has no recorded ground truth.
- **Exposure gate**: a learned soft weight that says how much an agent is affected by a given ego intention, from its distance to the ego's intended line and endpoint.
- **Project-then-guide**: one refinement step that subtracts the denoiser's predicted noise and then takes a gradient step on a hand-written safety cost.
- **Safety-guided denoiser (SGD)**: a frozen diffusion denoiser whose refinement is steered by costs on overlap, obstacle clearance, the ego's tube and endpoint, and smoothness; used in training only.
- **CKD (counterfactual knowledge distillation)**: training the decoder on scenes that an EMA teacher plus the denoiser produce for ego choices with no recorded outcome.
- **Overlap rate (OR)**: the share of predicted scenes in which two agents, or an agent and an obstacle, touch.
