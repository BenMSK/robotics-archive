> **TL;DR** CAFE-AD adds two small modules to PLUTO, a strong imitation-learning planner for nuPlan. The first drops the scene tokens (agents, map pieces, obstacles) that the ego token attends to least, so the network concentrates on what matters for the ego. The second is a training-time augmentation that mixes the "scenario-type" part of the features between samples of different scenario types, so the network stops over-fitting to the dominant type (standing still). On the nuPlan Test14-Hard benchmark, trained on 100k frames, the reactive closed-loop score rises from 75.35 to 78.16 with rule-based post-processing and from 58.74 to 65.25 without it.

| At a glance | |
|---|---|
| **Task** | Make an imitation-learning trajectory planner less prone to causal confusion and to over-fitting on frequent scenario types |
| **Input → output** | Vectorized scene (ego state, agents, map polylines, static obstacles; 2 s of history) → ego trajectory candidates with scores for the next 8 s, plus agent predictions |
| **Core idea** | Prune low-attention tokens in the encoder; split features into scenario-relevant and scenario-generic channels and interpolate the relevant ones across scenario types |
| **Tested on** | nuPlan Test14-Hard, closed-loop reactive and non-reactive simulation; a real-vehicle demo without numbers |
| **Headline result** | With post-processing: R-score 78.16 vs 75.35 (PLUTO), NR-score 76.04 vs 73.87. Pure learning: 65.25 vs 58.74 and 68.84 vs 63.24 |
| **Code** | "Will be made available" at github.com/AlniyatRui/CAFE-AD |

## Why this paper

A planner trained by imitation looks great when it replays the dataset. Put it in the driver's seat and two things tend to happen. At a red light it stops correctly and then never moves again, because nearly half of what it ever saw was a car standing still. Or it changes lanes into a faster car coming from behind, because during training its attention drifted to whatever vehicle happened to be nearest.

These are two well-known diseases of learning from logs, **causal confusion** and the **long-tail distribution**, and they are not specific to nuPlan. Any network trained from recorded drives or from a planner's output has them: parking data is also dominated by a few easy layouts, and parking networks also have no built-in idea of which obstacle is the one that matters.

The paper is worth reading because its two remedies are cheap, act on the features inside the network instead of on the input data, and transfer to a second planner. It is also a useful exercise in reading a benchmark table critically: the gains are real but smaller than the abstract suggests once rule-based post-processing is switched on.

## Before you read

- **Imitation-learning planner, open loop vs closed loop.** The network is trained to reproduce the trajectory a human expert drove in each recorded frame. That is *open-loop* training: the network's own output never changes what it sees next. At test time it runs *closed loop*: its trajectory is executed, the car ends up somewhere slightly new, and the next input depends on its own earlier decisions. Errors that were invisible in training can then build up.
- **Causal confusion.** The network finds a pattern that predicts the expert's action in the data but is not the reason for it. Example: "the expert kept going whenever the nearest car was in the oncoming lane", so the network learns to watch the nearest car. Open-loop training cannot tell correlation from cause, because both reproduce the logged trajectory equally well.
- **Long-tail distribution.** A few scenario types make up most of the data and many types appear rarely. A network minimising average error does very well by being good at the common types only.
- **Tokens and self-attention.** The scene is given as a list of *tokens*: one vector for the ego, one per agent, one per map polyline, one per static obstacle. In a self-attention layer every token computes a weight for every other token (a softmax, so the weights sum to 1) and takes the weighted sum of their contents. The weights of the ego token say how much the ego's representation draws on each other token.
- **Mixup.** A data augmentation that blends two training samples into one. In *feature-space* mixup the blending is done on hidden features instead of raw inputs. This paper blends only part of the feature vector, and only for some samples.

## The problem

The paper names two problems in imitation learning on nuPlan and argues that existing remedies only partly address them.

![Figure 1, panel (a). Causal confusion. The ego (red, "EV") wants to change lanes to the left. The green car on the other side of the double yellow line is the closest vehicle but has nothing to do with the manoeuvre. The yellow car behind in the target lane is speeding up. A network that "overly focuses" on the green car and neglects the yellow one steers into the red star: a collision. (From the paper.)](fig1.jpg)

In Figure 1(a) the nearest vehicle and the vehicle that matters are different. A planner that has learned "watch the nearest car" passes every open-loop check and still crashes here.

![Figure 1, panel (b). The long tail. Number of training frames per scenario type, sorted. Left of the red dashed line are the dominant types, right of it the long-tail types. Read off the plot: `stationary` has about 33k frames, the next types 12.9k, 10.3k, 8.7k; the tail types each have about 1.4k or fewer. (From the paper.)](fig2.jpg)

Figure 1(b) shows the second problem in the authors' own training split of 100k frames. One type, `stationary`, has about 33k frames (read off the plot). The paper states that about 45% of nuPlan scenarios are static, such as `stationary` and `stationary_in_traffic`. A type such as `near_pedestrian_on_crosswalk` has about 0.5k frames (also read off the plot).

| Existing remedy | How it works | Where it falls short |
|---|---|---|
| Input dropout (PlanTF, PLUTO) | A dropout layer on the input features during training, so the network cannot lean on one of them | Drops at random, not by relevance (our reading) |
| Hand-crafted rules (PLUTO) | Rules remove non-reactive agents from the future ground truth | Predefined rules adapt poorly to dynamic, complex scenes (the paper's argument) |
| Input-level augmentation | Perturb the data, or synthesise reasonable alternative trajectories | Acts in the input space; does not address which scenario types are under-represented (our reading) |
| Auxiliary losses | Penalise collisions and deviations from the designated path during training | Adds a loss term; does not change what the network attends to (our reading) |

The paper's own positioning is short: all of these act on the input or on the loss, and it proposes to act on the **encoded features** instead.

## Key idea

Two modules, one per problem. Together they are CAFE-AD: Cross-Scenario Adaptive Feature Enhancement.

1. **Adaptive Pruning Transformer Encoder (APT-Encoder), against causal confusion.** Inside the encoder, look at how much attention the ego token pays to every other token, and throw away the tokens at the bottom of that ranking. What the network itself considers irrelevant to the ego is removed, so later layers cannot build shortcuts on it.
2. **Cross-Scenario Feature Interpolation (CSFI), against the long tail.** Use a small scenario classifier to find which feature channels carry "what type of scenario this is". For samples of a dominant type, blend those channels with the same channels from a sample of another type. The rest of the feature is left alone.

**An analogy.** A student prepares for a driving theory exam with a book of past questions. Two bad habits develop. First, they read every word of every question, including the decorative details, and start associating answers with those details. A tutor's fix: a highlighter. Mark the lines the answer depends on and cover the rest. That is the pruning. Second, 45% of the book is one chapter whose answer is always "stop and wait", so the student learns to recognise the chapter heading and answer "stop". The tutor's fix: paste headings from other chapters over the questions of the big chapter. The heading is now useless as a cue, and the student has to read the question. That is the interpolation.

| | Before (PLUTO, PlanTF) | CAFE-AD |
|---|---|---|
| Which information is removed | Random dropout on input features; fixed rules | The tokens with the lowest ego attention, chosen by the model |
| Where the augmentation acts | Input space (perturbed states, synthetic trajectories) | Encoded feature space |
| Treatment of scenario types | All frames treated alike | Dominant types are augmented with features from other types |
| Extra supervision used | None beyond trajectories | Scenario-type labels (for the classifier) |

## How it works

```flow
1. Tokenise the scene | Ego, agents, map polylines and static obstacles become tokens of one size, plus positional and semantic embeddings.
2. Rank tokens by ego attention | In self-attention, read how much weight the ego token gives every other token, averaged over heads.
3. Prune tokens and attention | Every two encoder layers keep the top share (ratio 0.9) of agent, map and obstacle tokens; the rest are dropped.
4. Split the feature channels | A scenario classifier and its gradient mark which channels are scenario-relevant and which are generic.
5. Interpolate across scenarios | For dominant scenario types, blend the relevant channels with those of another scenario type.
6. Decode and train | A Transformer decoder outputs ego trajectories with scores and agent predictions; the loss averages original and augmented features.
7. Drive | At test time there is no interpolation; an optional rule-based post-processing step picks the final trajectory.
```

CAFE-AD is built on PLUTO and keeps PLUTO's input encoding, decoder and losses. Only the encoder and the features that enter the decoder change.

![Figure 2, left half. From inputs to pruned tokens. Left column: the four input types (ego car state, map polylines, dynamic agents, static obstacles) pass through a vectorized embedding and become a column of tokens (colours match the input types). Middle: the Adaptive Pruning Transformer Encoder. Its lower block is an ordinary layer (self-attention, then FFN). Its upper block inserts "Token & Attention Pruning" between self-attention and FFN. The pair is repeated M times. Right: the shorter column of pruned tokens. (From the paper.)](fig3.jpg)

### Step 1: Tokenise the scene

The scene has four kinds of elements: the ego vehicle (EV), surrounding dynamic agents (A), the high-definition map (M) and static obstacles (O). Each element is encoded into a vector of a common dimension `D`. The paper's Equation 1 builds the encoder input:

```
X0 = concat(X_EV, X_A, X_M, X_O) + X_PE + X_LE
```

`X_EV`, `X_A`, `X_M`, `X_O` are the encoded tokens of the four kinds, stacked into one list. `X_PE` is a Fourier positional embedding added to each token; it puts back the global position that is lost when each element is encoded on its own. `X_LE` is a learnable embedding for traffic semantic information. The ego token is the first in the list, which matters in the next step.

In Figure 2 (left half) this is the path from the four input thumbnails to the column labelled "Tokens". The model sees 2 s of history and plans 8 s ahead, following the nuPlan challenge 2023 setting.

### Step 2: Rank tokens by ego attention

A self-attention layer turns each token into a query `q`, a key `k` and a value `v` with three linear maps. The layer output (Equation 3) is

```
A = Softmax( Q Kᵀ / √D ) V
```

`Q` and `K` stack the queries and keys of all `L` tokens. Row `i` of the softmax is a list of `L` weights that sum to 1: how much token `i` takes from every token. Multiplying by `V` forms the weighted sum of values.

The method reads one row of that softmax, the ego's (Equation 4):

```
a_EV = Softmax( q_EV Kᵀ / √D )
```

In words: the share of the ego's attention that goes to each token. The paper uses it "to represent the contribution of other tokens to the ego-vehicle's planning". Two clean-up steps follow. The first element (the ego attending to itself) is removed, giving `ã_EV`. Then the result is averaged over the `H` attention heads:

```
ā_EV = (1/H) · Σ over heads h of  ã_EV(h)
```

A small example with one head and four other tokens. Let the scaled dot products of the ego query with the keys be 2.0 (itself), 1.0, 3.0, 0.0 and −1.0. Exponentials: 7.39, 2.72, 20.09, 1.00, 0.37; sum 31.56. The softmax is 0.234, 0.086, 0.636, 0.032, 0.012. Dropping the first leaves `ã_EV` = (0.086, 0.636, 0.032, 0.012). The ranking is token 2, token 1, token 3, token 4.

Why the ego's row and not the whole matrix? The output of the planner is the ego's trajectory, so "important" is defined from the ego's point of view. An agent that matters a lot to some other agent but not to the ego is, for planning, noise.

### Step 3: Prune tokens and attention

**Token pruning.** Using `ā_EV`, a predefined number of the most important tokens is selected from each of the agent, map and obstacle groups, according to a ratio `π_p`. The ego token is always kept (Equation 5):

```
F = concat( F_EV, select(F_A), select(F_M), select(F_O) )
```

`F_EV`, `F_A`, `F_M`, `F_O` are the self-attention outputs for the four groups, and `select` keeps the top-ranked tokens of a group. Selecting per group means that agents compete with agents and map pieces with map pieces; a scene with many map polylines cannot crowd out all the agents.

**Attention pruning.** The paper adds one sentence: "each token computes attention only with the selected tokens". Our reading is that inside the pruning layer the dropped tokens are also removed as attention targets for everybody, so they stop influencing the surviving tokens immediately and not only in later layers.

**Settings.** `π_p` = 0.9 and pruning is applied every two encoder layers. The paper calls 0.9 the "prune ratio", but it also says that tokens are selected "according to" this ratio and that the classifier sees tokens where pruning "simply drops a few insignificant features". Our reading is therefore: keep the top 90% and drop 10% at each pruning stage. With 20 agent tokens, one stage keeps 18 and a second stage keeps 16 (toy counts). The number of encoder layers `M` is not given.

Because tokens are ranked, the surviving tokens are **reordered** by importance. The paper notes one consequence: the ground truth for the agent-prediction loss has to be reordered in the same way.

Why prune instead of only down-weighting? A token with a small attention weight still leaks into the features, and a later layer can pick it up again. Removing it closes the door. Why so gently (10% at a time)? The paper does not say. Our reading is that a wrong removal cannot be undone, so it pays to remove little and re-rank after two more layers of processing.

### Step 4: Split the feature channels

The pruned feature `F` now goes to the second module. Pruning helps inside one scene, but it does nothing about the imbalance between scenario types.

![Figure 2, right half. From pruned tokens to outputs. Inside the dashed box (Cross-Scenario Feature Interpolation): "Feature Decomposition" splits the feature into a scenario-relevant part (left stack) and a scenario-generic part (right stack). "Feature Interpolation" blends the scenario-relevant part with features from different scenarios (thumbnails on top). The enhanced feature goes to the trajectory decoders, which output ego trajectories with scores (solid box) and agent predictions (dashed box). (From the paper.)](fig4.jpg)

A **scenario classifier** takes `F` and predicts the scenario type (nuPlan labels every scenario with a type such as `stationary` or `on_pickup_dropoff`). Its training loss is the cross-entropy `L_CE` against the true type. The module asks: which of the `D` feature channels does the classifier depend on? It answers with gradient × feature (Equation 6):

```
C_i = Mean( F_i · ∇_{F_i} L_CE ,  dim = 0 )
```

`F_i` is channel `i` of the feature and `∇_{F_i} L_CE` is the gradient of the classifier loss with respect to that channel. Their product estimates how much the channel moves the classifier's output: a large gradient means the output is sensitive to the channel, and a large value means the channel is active. The mean over dimension 0 turns this into one number per channel (our reading: an average over the samples in the batch, so that all samples share one split).

A threshold is then placed at a quantile of these numbers (Equation 7), and the feature is cut in two along the channel axis (Equation 8):

```
τ = Quantile( [C_0, C_1, …, C_D],  π_o )

F = I(C_i > τ) ⊙ F  +  I(C_i ≤ τ) ⊙ F
       F_r (scenario-relevant)   F_g (scenario-generic)
```

`I(·)` is 1 where the condition holds and 0 elsewhere, and `⊙` is element-wise multiplication, so each term keeps some channels and zeroes the others. `π_o` sets how many channels count as relevant: with `π_o` = 0.9 the top 10% of channels by `C_i`, with `π_o` = 0.5 the top half.

Example with `D` = 5. Let `C` = (0.40, 0.01, −0.20, 0.25, 0.03) and `π_o` = 0.6. Sorted, the values are −0.20, 0.01, 0.03, 0.25, 0.40, and the 0.6 quantile lies between 0.03 and 0.25 (about 0.12 with linear interpolation). Channels 1 and 4 are above it. For a feature `F` = (2.0, 1.0, −1.0, 0.5, 3.0) this gives `F_r` = (2.0, 0, 0, 0.5, 0) and `F_g` = (0, 1.0, −1.0, 0, 3.0).

### Step 5: Interpolate across scenarios

The scenario-relevant part is blended with the scenario-relevant part `F′_r` of a sample from a **different** scenario type (Equation 9):

```
F_interpolation = F_g + (1 − π_r) · F_r + π_r · F′_r ,      π_r ~ U(0, 1)
```

`π_r` is a fresh random number between 0 and 1 each time. At 0 nothing changes; at 1 the scenario-relevant channels are completely replaced by the other sample's. The generic channels `F_g` are never touched.

Continuing the example: the other sample has 0.0 and 2.5 in channels 1 and 4, so `F′_r` = (0.0, 0, 0, 2.5, 0). With `π_r` = 0.4 the result is (0.6 × 2.0 + 0.4 × 0.0, 1.0, −1.0, 0.6 × 0.5 + 0.4 × 2.5, 3.0) = (1.2, 1.0, −1.0, 1.3, 3.0). Two channels moved toward the other scenario; three did not move.

Three design choices matter here.

- **Only dominant scenarios are augmented.** A dominant type is one with more frames than the average count per type (left of the red line in Figure 1(b)). Tail samples are left as they are: they are scarce, and the point is to stop the network from memorising the big types.
- **The strength follows a cycle.** `π_o` starts at 0.9, drops by 0.1 every 100 training steps down to 0.5, then jumps back to 0.9 and repeats. One cycle is 500 steps. Lower `π_o` means more channels are blended, so the augmentation ramps up from "10% of channels" to "50% of channels" and resets. The paper's reason: the model can "adapt incrementally to increasing enhancement strength".
- **The target does not change (our reading).** The paper does not say that the expert trajectory is blended, so the network must still output the original sample's trajectory from the altered feature. The channels that say "this is a `stationary` scene" no longer reliably go with the stationary answer, and the decoder has to rely on the generic channels, which carry the geometry and the agents. The paper puts it more loosely: the module "introduces diversity" and encourages the model "to balance fitting across scenarios".

### Step 6: Decode and train

A Transformer decoder takes the enhanced feature and produces the ego's future trajectory and predictions for the dynamic agents (right side of Figure 2). The loss is PLUTO's (Equation 10):

```
L(E, φ(E)) = L_cll + L_aux + L_ego + L_agents
```

`E` is the encoded feature and `φ` the decoder. `L_ego` is the imitation loss on the ego trajectory, `L_agents` the prediction loss for surrounding agents, `L_aux` PLUTO's auxiliary loss and `L_cll` its contrastive-learning loss.

Training has two phases.

- **Warm-up.** The planner is trained on the original feature `E` with the loss above, and the scenario classifier `θ` is trained on `E` with `L_CE`. No interpolation yet: the classifier must first learn to tell scenario types apart, otherwise its gradients mean nothing.
- **After warm-up.** Each batch is used twice, once as it is and once augmented (Equation 11):

```
L_aug = ½ · ( L(E, φ(E)) + L(E′, φ(E′)) )
```

`E′` is the augmented version of `E`. Half of the signal still comes from real, unmodified features, which anchors the network. The classifier keeps training on the pruned but non-interpolated tokens.

Settings from the paper: 100k training frames sampled from all scenario types, 4 NVIDIA A30 GPUs, batch size 128, 25 epochs, AdamW with weight decay 1e-4, learning rate raised linearly to 1e-3 over the first three epochs and then decayed with a cosine schedule. The paper does not say how long the warm-up phase of the two-phase scheme is, or whether it coincides with those three epochs.

### Step 7: Drive

At test time there is no interpolation: it needs scenario labels and a partner sample, and it is an augmentation. The paper does not state explicitly whether pruning stays on at test time. Our reading is that it does, because it is part of the encoder and the case study (Figure 3) credits the APT-Encoder for the test-time behaviour.

The table distinguishes "w/o post." (the network's own best trajectory is driven) from the full version. Background from the PLUTO paper, not restated here: PLUTO's post-processing rolls out the top candidate trajectories with a rule-based simulator and scorer and picks the final one, which is why the full versions are listed as "hybrid".

## Worked example

**Part 1. A collision that attention explains (Figure 3).** A Test14-Hard scenario with three nearby vehicles. The paper compares the planners frame by frame and plots their "normalized attention weights" toward the three vehicles; 1 means the vehicle with the highest weight at that moment (our reading of the normalisation).

![Figure 3, left part. The same scenario driven by CAFE-AD (top row) and PLUTO (bottom row) at frames 20, 45 and 50. The white box is the ego; `vehicle_01`, `vehicle_02` and `vehicle_03` are the labelled neighbours. In the bottom row PLUTO's ego touches `vehicle_01` at frame 45 (red "collision" label) and is still in contact at frame 50. In the top row the gap is kept. (From the paper.)](fig5.jpg)

![Figure 3, right part. Normalized attention weight toward each vehicle over frames 20–52. Thick lines are CAFE-AD, thin lines PLUTO. CAFE-AD's `vehicle_01` (pink) stays at 1 the whole time. PLUTO's `vehicle_01` (orange) is at 1 until about frame 30 and then falls to about 0.65 by frame 45, the collision (red dashed line), while PLUTO's `vehicle_02` (black) rises to 1 and stays there. (From the paper.)](fig6.jpg)

The values below are read off the plot in Figure 3 and are approximate.

| Frame | PLUTO: 01 / 02 / 03 | CAFE-AD: 01 / 02 / 03 | What happens |
|---|---|---|---|
| 20 | 1.0 / 0.86 / 0.13 | 1.0 / 0.24 / 0.13 | CAFE-AD begins to decelerate (stated in the paper) |
| 30 | 1.0 / 1.0 / 0.09 | 1.0 / 0.60 / 0.08 | In PLUTO, `vehicle_02` catches up with `vehicle_01` |
| 45 | 0.65 / 1.0 / 0.04 | 1.0 / 0.60 / 0.02 | PLUTO collides with `vehicle_01` |
| 50 | 0.68 / 1.0 / 0.03 | 1.0 / 0.54 / 0.02 | Still in contact |

The paper's reading: CAFE-AD "consistently identifies" `vehicle_01` ahead as the most critical agent, while PLUTO "alternates its focus" between `vehicle_01` and `vehicle_02` and so fails to react to `vehicle_01` in time. What the plot adds is that both planners pay more attention to `vehicle_02` as time passes. The difference is that in PLUTO it overtakes the vehicle the ego is about to hit, from frame 30 on, a good 15 frames before the collision.

**Part 2. Not getting stuck (Figure 4).** Two scenarios where the expert drives forward.

![Figure 4, Case 1. The same scenario at frame 120. Left: with CAFE-AD the ego (white box) has driven up to the intersection. Right: with PLUTO the ego is elsewhere on the map, in a lane with a row of other vehicles (green); according to the paper it has stayed stationary where the expert drove on. Each view appears to be centred on its own ego, which would explain why the two panels show different stretches of road (our reading). (From the paper.)](fig7.jpg)

![Figure 4, Case 2. A second scenario at frame 120. Left: CAFE-AD's ego is on the straight road leading to the intersection. Right: PLUTO's ego is on a curved connector road; according to the paper it has not moved on. (From the paper.)](fig8.jpg)

The paper's explanation is that PLUTO has over-fitted to static scenarios (about 45% of the data), so that in some scenes where the expert moves it "remains stationary", while CAFE-AD "continues to exhibit proactive driving behavior". This is the behaviour behind the largest number in the results, the Progress score.

## Results

**Setup.** All methods are trained on the same split of 100k frames, with the configurations of their open-source releases (DTPP needed a slightly different split because its data processing failed). Evaluation is on nuPlan **Test14-Hard**, built by PlanTF's authors: run 100 scenarios for each of the 14 scenario types of the nuPlan challenge 2023 with the rule-based PDM-Closed planner, and keep the 20 worst per type. Only closed-loop simulation is reported, because open-loop metrics are known to correlate poorly with driving quality.

There are two closed-loop modes (definitions are background, the paper only names them): **non-reactive (NR)**, where the other agents replay their logged motion whatever the ego does, and **reactive (R)**, where they are driven by a rule (IDM) and respond to the ego. Each gives a score from 0 to 100. The sub-scores are Collisions (no at-fault collision), TTC (time to collision above a threshold), Drivable (staying in the drivable area), Comfort (acceleration levels), Progress (route coverage compared with the expert) and Speed (speed-limit compliance). Higher is better everywhere.

The paper does not say which mode the sub-scores belong to. Our reading is the reactive one: Log-Replay has a Collisions score of only 77.02, which cannot happen when the other agents replay the same log.

**Table I, part 1: overall scores**

| Type / method | R-score | NR-score |
|---|---|---|
| Expert: Log-Replay | 68.80 | 85.96 |
| Rule: IDM | 62.26 | 56.16 |
| Rule: PDM-Closed | 75.19 | 65.08 |
| Learning: UrbanDriver | 36.39 | 35.71 |
| Learning: DTPP | 42.67 | 41.60 |
| Learning: PlanTF | 58.76 | 60.53 |
| Learning: PLUTO (w/o post.) | 58.74 | 63.24 |
| Learning: **CAFE-AD (w/o post.)** | **65.25** | **68.84** |
| Hybrid: GameFormer | 69.09 | 66.74 |
| Hybrid: PLUTO | 75.35 | 73.87 |
| Hybrid: **CAFE-AD** | **78.16** | **76.04** |

**Table I, part 2: safety sub-scores**

| Method | Collisions | TTC | Drivable |
|---|---|---|---|
| Log-Replay | 77.02 | 69.85 | 95.96 |
| IDM | 84.38 | 72.43 | 84.19 |
| PDM-Closed | 95.22 | 84.19 | 95.59 |
| UrbanDriver | 63.05 | 56.62 | 72.43 |
| DTPP | 88.6 | 84.93 | 94.12 |
| PlanTF | 89.52 | 83.82 | 91.91 |
| PLUTO (w/o post.) | 87.68 | 81.62 | 94.12 |
| **CAFE-AD (w/o post.)** | 88.6 | 82.35 | 94.85 |
| GameFormer | 92.10 | 82.72 | 91.91 |
| PLUTO | 95.59 | 87.87 | 97.06 |
| **CAFE-AD** | 95.96 | 88.97 | 97.43 |

**Table I, part 3: comfort, progress, speed**

| Method | Comfort | Progress | Speed |
|---|---|---|---|
| Log-Replay | 99.26 | 98.48 | 94.12 |
| IDM | 87.87 | 69.6 | 96.52 |
| PDM-Closed | 83.46 | 75.48 | 99.54 |
| UrbanDriver | 99.63 | 79.99 | 79.19 |
| DTPP | 94.12 | 38.26 | 99.28 |
| PlanTF | 83.82 | 65.38 | 97.79 |
| PLUTO (w/o post.) | 86.03 | 64.87 | 97.71 |
| **CAFE-AD (w/o post.)** | 88.6 | 71.64 | 97.43 |
| GameFormer | 91.91 | 68.73 | 98.00 |
| PLUTO | 78.68 | 75.07 | 97.8 |
| **CAFE-AD** | 83.82 | 77.51 | 97.93 |

**Table II: module ablation on PLUTO without post-processing**

| Modules | R-score / NR-score | Collisions / Comfort / Progress |
|---|---|---|
| Neither (= PLUTO w/o post.) | 58.74 / 63.24 | 87.68 / 86.03 / 64.87 |
| APT-Encoder only | 64.24 / 65.2 | 91.36 / 84.56 / 64.01 |
| CSFI only | 64.95 / 66.73 | 88.79 / 86.03 / 67.0 |
| Both (= CAFE-AD w/o post.) | 65.25 / 68.84 | 88.6 / 88.6 / 71.64 |

**Table III: the same two modules on another baseline, PlanTF**

| Method | R-score / NR-score | Collisions / Comfort / Progress |
|---|---|---|
| PlanTF | 58.76 / 60.53 | 89.52 / 83.82 / 65.38 |
| PlanTF with CAFE-AD | 61.29 / 62.4 | 87.87 / 86.03 / 70.29 |

How to read these numbers:

- **The headline gain is +2.81 (R) and +2.17 (NR) over PLUTO with post-processing**, and +6.51 and +5.60 without it. The paper states all four differences and they match the table.
- **Post-processing closes more than half of the gap.** It adds 16.61 R-points to PLUTO and 12.91 to CAFE-AD (our subtraction). The rule-based step repairs many of the same mistakes that the two modules repair, so the benefit of better features shrinks once it is on.
- **Progress is where the gain is.** Without post-processing Progress goes from 64.87 to 71.64, the largest change of any sub-score. The paper attributes this to less over-fitting to stationary scenarios, which matches Figure 4.
- **Each module does what it was designed for.** APT-Encoder alone raises Collisions from 87.68 to 91.36 and leaves Progress flat (64.01). CSFI alone raises Progress to 67.0 and barely moves Collisions (88.79).
- **The two do not simply add up.** With both, Collisions is 88.6, lower than with APT alone (91.36), while Progress jumps to 71.64. In R-score, each module alone already gives 5.5–6.2 of the 6.51 total. In NR-score the gains are closer to additive (+1.96 and +3.49 alone, +5.60 together).
- **"Nearly all metrics" has exceptions.** Without post-processing, Speed is slightly lower than PLUTO's (97.43 vs 97.71). On PlanTF the Collisions score gets *worse* (89.52 → 87.87) while Progress improves by 4.91. A more "proactive" planner drives more and so meets more chances to collide.
- **Pure learning still trails the rule-based planner in reactive mode.** CAFE-AD without post-processing scores 65.25 against PDM-Closed's 75.19, though it is ahead in non-reactive mode (68.84 vs 65.08).
- **Do not compare with the original papers' tables.** Every learned method here is retrained on 100k frames. PLUTO and PlanTF were published with larger training sets (about 1M frames, as we recall those papers), and their published Test14-Hard scores are higher.
- **Simulation errors.** Both PLUTO and CAFE-AD hit errors in about 2% of the benchmark because post-processing failed in some frames; in those frames the authors fall back to the pure-learning output.

**Real-world validation.** The model was trained on expert data collected with a real vehicle and deployed on an autonomous driving platform, where it supplies the reference trajectory for a traditional optimization-based planner. The paper reports no numbers, only a video.

## Limitations

The paper lists none. These are ours.

- **No per-scenario-type results.** The long-tail claim is the paper's second pillar, yet there is no table of scores per scenario type. The evidence that tail scenarios improve is the overall score, the Progress score and the two cases in Figure 4.
- **No comparison with simple long-tail baselines.** Class-balanced sampling or loss re-weighting by scenario type would be the obvious first thing to try. Neither is tested, so we cannot tell how much of CSFI's gain a re-sampler would also get.
- **One run, no variance.** The benchmark has at most 280 scenarios (14 × 20; the table's granularity fits the commonly used count of 272, where one scenario is about 0.37 points). A gain of 2.2–2.8 points is several scenarios, with no seeds or confidence intervals reported.
- **Small-data regime only.** Everything is trained on 100k frames. Whether the gain survives with ten times more data, where the tail is less starved, is not shown.
- **Causal confusion is shown by one case.** Figure 3 is a single scenario. The attention plots are suggestive, but attention weights are not proof of what the model's decision depends on.
- **Pruning trusts the model's own attention.** If the ego's attention is confused, the ranking is confused too, and a removed token cannot come back. The paper does not analyse wrongly pruned tokens, or sweep `π_p`.
- **Missing details.** The number of encoder layers, the classifier's architecture, the number of scenario classes, the warm-up length, how the partner sample is chosen, whether pruning is active at test time, and the inference time are not given. Equation 6 thresholds the signed value of `C_i`; whether an absolute value is taken is not said.
- **Ablations only without post-processing**, where the gains are largest. There is no ablation of the `π_o` cycle.
- **The real-world claim has no measurement.**

## Questions you might have

**Q. Is anything from CAFE-AD running at test time, or is it all a training trick?**
The interpolation is training-only: it is an augmentation and needs scenario labels and a second sample. For the pruning, the paper is not explicit. The abstract speaks of reducing noisy information "during training", but the case study credits the APT-Encoder for test-time behaviour, so our reading is that the encoder prunes at test time too. If so, it also makes inference slightly cheaper, since later layers process fewer tokens; the paper reports no timing.

**Q. Why rank by attention instead of by distance to the ego?**
Distance is exactly the cue that Figure 1(a) warns about: the nearest car is not always the relevant one. Attention is learned end to end from the planning loss, so it can rank a far vehicle in the target lane above a near vehicle across the centre line. The price is that the ranking is only as good as the network's current understanding.

**Q. If the network's attention is what is confused, why trust it to decide what to delete?**
The paper does not address this directly. Our reading: the pruning is mild (10% per stage) and the network is trained with it in the loop, so if deleting a token makes the expert's trajectory harder to reproduce, the loss pushes attention toward that token. Pruning turns "pay little attention" into "lose it entirely", which makes attention mistakes costly during training and so teaches sharper attention. The one case in Figure 3 is consistent with this, but it is not a proof.

**Q. How is CSFI different from ordinary mixup?**
Three ways. It mixes hidden features, not inputs. It mixes only the channels that a scenario classifier marks as scenario-relevant and leaves the generic channels alone. And it is applied only to samples of dominant scenario types. Ordinary mixup also blends the two labels; this paper does not mention blending the target trajectories, which would make little sense for trajectories from two unrelated scenes anyway.

**Q. Why not simply re-sample the data so that every scenario type is equally frequent?**
The paper does not try it. Re-sampling repeats the same few tail frames many times, which risks memorising them, and shows fewer distinct dominant frames. CSFI goes the other way: it keeps all the data and makes the dominant samples less recognisable as their type. Which works better here is an open question, because the comparison is missing.

**Q. Where does the improvement really come from?**
Mostly from driving more. Progress rises by 6.77 points without post-processing and is the only sub-score that moves that much; Collisions and TTC move by about one point. The ablation ties the Progress gain to CSFI, and to the combination of the two modules.

**Q. What would I need to reproduce it?**
The PLUTO codebase, the nuPlan dataset with its scenario-type labels and simulator, and about four mid-range GPUs for 25 epochs on 100k frames. The two modules are small: a top-k selection on the ego's attention row, a small classifier head with one backward pass for the channel scores, and a masked blend. The authors promise code and their PLUTO modifications at the GitHub link.

## Practical lens

**Where it fits a parking stack.** A parking stack rarely runs a nuPlan-style imitation planner, but it may well train networks that tell a sampling-based planner where to sample, such as the learned sampler in LA3T\* (T-ASE 2025). Both diseases can apply to any such network. A parking dataset is easily dominated by a few layouts (a clear aisle, a perpendicular slot) and thin on the hard ones (a dead-end aisle, a slot between pillars, a multi-point turn), which are exactly where learned sampling should pay off. And a network that conditions on all obstacles can key on the nearest one instead of the one that blocks the manoeuvre. In LA3T\* a wrong prediction should mostly cost planning time rather than safety: the planner still checks collisions, and the adaptive biasing ratio lowers the share of learned samples when the network is not confident. That makes this setting a low-risk place to try feature tricks like these.

**What would break on a real car.**

- **Scenario labels.** CSFI needs a type label per sample. nuPlan ships them; a parking dataset would need its own (slot type, aisle width class, forward or reverse entry, number of direction changes in the solution).
- **Token input.** The pruning assumes a vectorized, token-per-object scene. A network that reads an occupancy grid or an AVM image has no object tokens to rank. Patch tokens could be ranked the same way, but that is a different experiment.
- **Pruning static structure.** In a garage the obstacle that matters during a reverse manoeuvre is often behind or beside the car and looks unimportant until the last metres. A pruned pillar is invisible to the network. Explicit collision checking downstream, which sampling-based planners have, is the safeguard.
- **What "progress" means.** The gain here is mostly "do not stay stopped". In a parking lot, waiting is often correct. A fix tuned against the stationary bias of road data could push the wrong way.

**What you could try in a week.** Take the training set of a learned parking sampler, label each problem with a scenario type, and plot the histogram: a parking version of Figure 1(b). Then add CSFI to the network's latent feature (a classifier head, gradient × feature split, blend for dominant types; well under a hundred lines) and compare three versions on held-out problems *per type*: baseline, class-balanced re-sampling, and CSFI. Report planning time and success rate for the rare types separately. That is the per-type table this paper does not have.

**Paper opportunity.** "Long-tail-aware learned sampling for narrow-space planning." The adaptive biasing ratio in LA3T\* already gives a per-problem measure of how much the learned sampler is trusted. If confidence is systematically low on rare layouts, then a feature-space augmentation that raises it there, shown with a per-type breakdown and against simple re-sampling, would be a clean contribution that this paper's evaluation leaves open.

## Key terms

- **Causal confusion**: the network relies on a cue that correlates with the expert's action in the data but is not its cause.
- **Long-tail distribution**: a few scenario types hold most of the data; many types are rare.
- **Token**: one vector representing one scene element (ego, an agent, a map polyline, a static obstacle).
- **APT-Encoder (Adaptive Pruning Transformer Encoder)**: an encoder that removes the tokens the ego token attends to least, every two layers.
- **Scenario-relevant / scenario-generic features**: feature channels a scenario classifier depends on, and the remaining channels shared across scenario types.
- **CSFI (Cross-Scenario Feature Interpolation)**: blending the scenario-relevant channels of a dominant-type sample with those of a sample from another type.
- **R-score / NR-score**: nuPlan closed-loop scores with reactive (rule-driven) or non-reactive (log-replayed) surrounding agents.
- **Test14-Hard**: a nuPlan benchmark made of the scenarios on which the rule-based PDM-Closed planner did worst, 20 per scenario type.
- **Post-processing ("hybrid")**: a rule-based step that simulates and re-scores the network's candidate trajectories before one is driven.
