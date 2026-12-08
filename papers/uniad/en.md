> **TL;DR** UniAD puts the whole driving stack (tracking, online mapping, motion forecasting, occupancy prediction and planning) into one camera-only network and trains every part for the sake of the final plan. Modules pass learned query vectors to each other instead of boxes and lists. On nuScenes the plan's average L2 error falls from 2.11 m to 1.03 m and its collision rate from 0.71% to 0.31% compared with ST-P3, the previous camera-based end-to-end planner.
>
> **Why it is a classic:** It won the CVPR 2023 Best Paper award and became the reference architecture for "modular but end-to-end" driving. Most later end-to-end planners compare against it, and its open-loop numbers later became the center of a debate on how such planners should be evaluated.

| At a glance | |
|---|---|
| **Task** | Camera-only driving: detect and track agents, build a map, forecast motion and occupancy, and plan, all in one network |
| **Input → output** | A short sequence of surround-camera images + a navigation command (left / right / forward) → 6 ego waypoints covering 3 s, with tracks, map, forecasts and occupancy as inspectable by-products |
| **Core idea** | Design the stack backwards from planning and connect the modules with query vectors, so the planning loss also trains the modules before it |
| **Tested on** | nuScenes validation set, open-loop (the model never drives) |
| **Headline result** | Average L2 1.03 m and collision rate 0.31%, against 2.11 m and 0.71% for ST-P3 |
| **Code** | Public: github.com/OpenDriveLab/UniAD |

## Why this paper

Picture a car arriving at an intersection. Another vehicle is approaching fast from the side, and the detector misses it for one frame. In a classical stack the story ends there. The planner receives a list of boxes, the vehicle is not on the list, and the planner cannot react to something it was never told about.

Sampling-based parking planners sit at the end of that kind of chain. A target-tree planner such as TargetTree-RRT\* (T-ASE 2022) takes the map, the obstacles and the goal as given. UniAD asks the question from the other side: if the planner is what finally moves the car, which perception and prediction tasks does it really need, and in what form should their results arrive?

You get two things from this post: the template most end-to-end driving models still follow, and a cautionary tale about how planning is evaluated.

## Before you read

- **Bird's-eye-view (BEV) feature.** Six surround cameras each see a slice of the world in perspective. A BEV encoder (here BEVFormer) fuses them into one top-down grid centered on the car, where every cell holds a feature vector describing that spot on the ground. Every later module reads this grid.
- **Queries and attention.** In transformer detectors such as DETR, a **query** is a learned vector that "asks" a set of features a question through attention and is updated with the answer. **Self-attention** lets the queries exchange information with each other. **Cross-attention** lets a query read something else, such as the BEV grid. **Deformable attention** is a cheap form of cross-attention that reads only a handful of points around a reference location instead of the whole grid. After a few layers each query describes one object. UniAD uses the same trick for agents, map elements and the ego car.
- **Matching predictions to labels.** A query-based detector outputs an unordered set, so before computing a loss it has to decide which prediction belongs to which labelled object. The Hungarian (bipartite matching) algorithm finds the one-to-one pairing with the lowest total cost. UniAD does this once in the tracker and reuses the pairing downstream.
- **Multimodal motion forecasting.** Nobody knows whether the car ahead will turn or go straight, so a forecaster outputs several candidate futures (modes), each with a score. **minADE** is the average distance between the best candidate and what really happened, and **minFDE** is the same at the final point only.
- **Occupancy prediction.** Instead of one trajectory per agent, predict a top-down grid per future step, where each cell says "something will be here".
- **Open-loop evaluation.** The model watches a recorded drive and outputs a plan. The plan is compared with what the human driver did (**L2 error**, in meters) and checked against the recorded positions of other agents (**collision rate**). The model never actually drives, so its own mistakes never change what it sees next.

One convention used everywhere below: the model works in steps of 0.5 s. The motion forecast has 12 steps (6 s), the plan 6 steps (3 s) and the occupancy forecast 5 steps (now plus 2 s).

## The problem

![Figure 1. Ways to build a driving stack. Left: (a) one separate model per task, and (b) one shared backbone with a head per task. Right: three end-to-end designs. (c.1) goes from sensors straight to the planner, (c.2) keeps a few intermediate modules, and (c.3), UniAD, sends tracking and mapping into motion, motion into occupancy, and all of it into the planner. (From the paper.)](fig1.jpg)

Before UniAD there were four common designs, drawn in Figure 1, and each had a weak spot.

| Design | How it works | Where it fails |
|---|---|---|
| (a) Standalone models | One network per task, each trained on its own metric. Most industry stacks. | Information is lost at every interface, errors accumulate, and features are misaligned because each model has its own training target. |
| (b) Multi-task learning | One shared backbone, one head per task. | Tasks can hurt each other ("negative transfer"), and the heads do not cooperate. |
| (c.1) Direct end-to-end | Sensors in, trajectory out, no intermediate supervision. | Nothing to inspect when it fails, and no handle for safety. |
| (c.2) Partial pipelines | End-to-end with only some intermediate tasks. | Each leaves out at least one task. |

Table 1 of the paper lists what each earlier method in group (c.2) covers. The pattern is easy to see once it is written out.

| Method | Tasks it includes | What is missing |
|---|---|---|
| PnPNet, ViP3D | Detection, tracking, motion | Map, occupancy, planning |
| P3 | Occupancy, planning | Detection, tracking, map, motion |
| MP3 | Map, occupancy, planning | Detection, tracking, motion |
| ST-P3 | Map, occupancy, planning | Detection, tracking, motion |
| LAV | Detection, map, motion, planning | Tracking, occupancy |
| **UniAD** | All six | Nothing |

PnPNet and ViP3D were not proposed for planning at all; the paper lists them because they join perception and prediction in the same spirit.

So the paper asks a design question: which preceding tasks does a planner need, and how should they be wired so that they help each other?

## Key idea

Design the stack **backwards from planning**, include every task that helps the plan, and connect the modules with **queries** instead of hand-defined outputs.

A bounding box says "car at (x, y), heading θ". A query carries that plus whatever else the network found useful about the car, as a 256-dimensional vector. If the detector gets the heading slightly wrong, the motion module still receives the evidence behind the guess and can recover. And because every interface is a differentiable vector, the planning loss flows back through the motion, tracking and mapping modules and shapes what they learn.

The ego car gets its own query too, and it passes through motion forecasting together with every other agent. Its forecast is already a rough plan, made while "looking at" what the others are likely to do.

**An analogy.** Think of a hospital. In the old way, each specialist sends the surgeon a one-line fax ("fracture, left leg") and is graded on their own diagnosis, not on whether the operation goes well. In the UniAD way, the full patient chart travels from desk to desk, each specialist adds notes, and everyone is graded on the outcome of the surgery. A doubtful shadow on the X-ray would never make it into a one-line fax, but it stays on the chart where the surgeon can see it.

| | Classical modular stack | UniAD |
|---|---|---|
| Interface between modules | Boxes, track lists, polylines | Query vectors |
| What a module is trained for | Its own metric | Its own loss plus every downstream loss, including planning |
| A missed detection | Invisible to the planner | The planner still reads the BEV feature directly |
| Ego car | Outside the prediction module | One of the agents inside it |

## How it works

```flow
1. BEV encoder | Six camera images become one 200 × 200 top-down feature grid B (BEVFormer).
2. TrackFormer | Detection and track queries read B and become agent queries. One extra query stands for the ego car.
3. MapFormer | 300 map queries segment lanes, dividers, crossings and drivable area.
4. MotionFormer | Each agent query attends to other agents, the map and its goal point, and outputs 6 candidate futures.
5. OccFormer | Rolls the BEV feature forward in time and predicts which cells each agent will occupy.
6. Planner | Ego query + navigation command read B and output 6 waypoints (3 s). At test time an optimizer pushes them off occupied cells.
```

![Figure 2. The UniAD pipeline, left to right. Camera images become the BEV feature B (grey circle), which every module reads. TrackFormer (blue) and MapFormer (purple) produce agent and map queries, MotionFormer (green) forecasts every agent, OccFormer (yellow) predicts future occupancy, and the Planner (red) outputs the ego trajectory. (From the paper.)](fig2.jpg)

Read Figure 2 from left to right, and notice the two kinds of arrows. The grey BEV feature B goes to **every** module. The colored query sets go only to the **next** modules. That is the whole architecture: one shared picture of the scene, plus a chain of increasingly informed query vectors. All queries and features are 256-dimensional.

### Step 1: BEV encoder

**In:** a short sequence of multi-camera images. **Out:** the BEV feature B, a 200 × 200 grid with 256 channels.

The images go through an image backbone (ResNet-101 in the main model) and the BEVFormer encoder, which lifts image features into a top-down grid and also mixes in the BEV feature of earlier frames. One cell is 0.512 m, so the grid covers ±51.2 m around the car in x and y.

A quick sense of scale: a 4.5 m × 1.9 m car covers roughly 9 × 4 cells. A pedestrian covers one.

**Why it is needed.** Tracking, mapping, forecasting, occupancy and planning all reason on the ground plane. A shared top-down feature gives them one common coordinate frame, so a query can say "look at the area 20 m ahead" and every module means the same place. The authors stress that UniAD is not tied to BEVFormer; any BEV encoder would do.

### Step 2: TrackFormer, detect and track together

**In:** B and a set of queries. **Out:** one 256-d feature per valid agent (the set Q_A, with N_a agents) and their positions P_A, plus one ego-vehicle query.

There are two kinds of queries, processed by 6 transformer decoder layers.

- **Detection queries** (900 initial ones) look for agents seen for the first time ("newborn" agents).
- **Track queries** are the queries of agents found in earlier frames, carried forward and updated. Besides reading B, they self-attend to the queries stored from previous frames, which is how temporal information is gathered.

So an agent's identity is simply "the same query, one frame later". There is no separate, hand-written step that matches boxes between frames, and nothing non-differentiable.

**Training.** In the first frame of a training clip all queries are detection queries and are matched to labelled objects with the Hungarian algorithm. In the next frame, the queries that were matched become track queries and keep their object; the detection queries are matched only against the remaining, newly appeared objects. A matched prediction is carried forward only if its 3D IoU with the labelled box is above 0.5, which keeps poor matches from polluting later frames.

**Inference.** There are no labels, so classification scores decide: a detection query becomes a track when its score is above 0.4, and a track query is kept while its score is above 0.35. To survive short occlusions, a track is deleted only after its score has stayed below 0.35 for a continuous 2 s.

**The ego query.** One extra query stands for the ego car. It is excluded from the matching and simply regresses the ego position. It matters later: it rides through MotionFormer with the other agents and ends up in the planner.

**Why it is needed.** Later modules need a stable handle on each agent, including agents that are briefly occluded. The paper's argument for tracking "in the loop" is that history helps with occluded agents and so avoids catastrophic decisions downstream.

### Step 3: MapFormer, the road as queries

**In:** B. **Out:** segmentation of four road classes, and 300 map queries Q_M.

MapFormer is built on Panoptic SegFormer, a query-based segmentation model. It treats lanes, dividers and pedestrian crossings as "things" (separate instances, 300 queries, matched to labels by bipartite matching) and the drivable area as "stuff" (one query, fixed assignment). It stacks 6 location decoder layers and 4 mask decoder layers. All layers are supervised, but only the 300 thing queries after the location decoder are passed on as Q_M.

**Why it is needed.** Without an HD map, the model must find the lanes itself. And a forecaster that knows where the lanes are makes far better guesses about where a car will go. Passing lane **queries** instead of a rendered map lets MotionFormer attend to the individual lane an agent is likely to follow.

### Step 4: MotionFormer, who goes where

**In:** agent queries Q_A, map queries Q_M and B. **Out:** for each agent, K = 6 candidate trajectories of T = 12 steps (6 s), each with a score.

All agents are forecast in one forward pass, in one shared scene frame. Many forecasters instead rotate the whole scene into each agent's own frame and run once per agent, which is costly. The price of the shared frame is that "straight ahead" points in a different direction for every agent; our reading is that the rotated anchors described below are how UniAD pays that price.

![Figure 4. One MotionFormer layer, read from bottom to top. Bottom row: the four positions that are encoded and added to form the query position (scene-level anchor endpoint, agent-level anchor endpoint, current position, previous layer's goal point) and the previous layer's context. Middle: the three interaction blocks, which read the agent queries, the map queries and the BEV feature B. Top: their outputs are concatenated and decoded into trajectories, scores and the next context. (From the paper.)](fig7.jpg)

Figure 4 shows one of the 3 stacked layers. Each agent has 6 **motion queries**, one per mode. A motion query has two parts: a **context** Q_ctx (what the previous layer worked out) and a **position** Q_pos (where this mode is supposed to go).

**The three interactions (Eq. 1 and 2).**

```
Q_a = MHCA( MHSA(Q), Q_A )            agent–agent
Q_m = MHCA( MHSA(Q), Q_M )            agent–map
Q_g = DeformAttn( Q, x̂_T^(l−1), B )   agent–goal point
```

MHSA is multi-head self-attention and MHCA is multi-head cross-attention. In words, the first line asks "what are the other agents doing?", the second "which lanes can I follow?". In the third, x̂_T^(l−1) is the endpoint (goal point) of the trajectory that the previous layer l − 1 predicted; the query reads the BEV feature at 4 sampled points around that endpoint.

![Figure 5. Agent–goal interaction. The car at the bottom left has two candidate trajectories (blue curves). For each, the query reads the BEV feature only at a few points (blue triangles) around the predicted goal (red star), so each candidate learns what is waiting at its own destination: here a motorcycle for one and a truck for the other. (From the paper.)](fig8.jpg)

Figure 5 shows why the third interaction is useful. A candidate that ends on top of a truck can be noticed and corrected in the next layer. Since the endpoint is re-predicted in every layer, the trajectory is refined from coarse to fine.

The three results are computed in parallel, concatenated and passed through an MLP to give the new context Q_ctx.

**The query position (Eq. 3).**

```
Q_pos = MLP(PE(I^s)) + MLP(PE(I^a)) + MLP(PE(x̂_0)) + MLP(PE(x̂_T^(l−1)))
```

PE is a sinusoidal position encoding. The four terms are four position hints, summed.

| Symbol | What it is | Why it helps |
|---|---|---|
| I^a | Agent-level anchor: one of 6 typical endpoints in the agent's own frame, found by k-means on the endpoints of training trajectories | Gives each of the 6 modes a distinct intention ("go straight far", "turn left", "stay") |
| I^s | Scene-level anchor: the same endpoint rotated and translated into the scene frame, I^s = R_i · I^a + T_i | Tells the mode where that intention lands on the shared grid |
| x̂_0 | The agent's current position | Makes the query specific to this agent |
| x̂_T^(l−1) | Goal point predicted by the previous layer | A moving anchor that improves layer by layer |

A numeric example for the scene-level anchor (toy numbers for illustration, not from the paper). An agent stands at (10, 5) in the scene frame and faces +y, a 90° rotation. One agent-level anchor is "20 m straight ahead", (20, 0) in its own frame. Rotating by 90° gives (0, 20); adding the position gives (10, 25). The same anchor for an agent facing +x at the same place would land at (30, 5). That is the information the network would otherwise have to work out by itself.

**Output.** At the last layer an MLP decodes each mode into a Gaussian mixture: five numbers per waypoint, of which the first two (x and y) are the trajectory, and one score per mode. The network predicts per-step speed and accumulates it over time, which keeps trajectories smooth. Waypoints are offsets from the agent's current position.

**Non-linear optimization of the training target (Eq. 4 and 5).** Standard forecasting benchmarks hand the model the true current box of each agent. Here the forecast starts from the **detected** position and heading, which are slightly wrong. Forcing the network to hit the true future waypoints from a wrong start would teach it kinked trajectories with unrealistic curvature and acceleration. So, in training only, the target is replaced by a smoothed one:

```
x̃* = argmin_x  c(x, x̃)
c(x, x̃) = λ_xy · ‖x − x̃‖₂ + λ_goal · ‖x_T − x̃_T‖₂ + Σ_φ φ(x)
```

x̃ is the labelled future trajectory and x is a candidate that starts at the detected pose. The first term keeps x near the label everywhere, the second keeps its endpoint near the label's endpoint, and the sum adds five kinematic costs: jerk, curvature, curvature rate, acceleration and lateral acceleration. In words: "find the most drivable trajectory that starts where the detector put the car and still ends up where the car really went". The paper does not give the values of λ_xy and λ_goal.

A picture of it (toy numbers for illustration, not from the paper): the detector puts a car 0.5 m to the left of where it really is. The raw label would demand a 0.5 m sideways jump within the first half second. The smoothed target instead merges into the true path gradually over the first few steps.

**The ego query here.** The ego-vehicle query goes through the same layers. The paper notes that its output is in effect "a coarse planning estimation", and the ablation shows the other agents' forecasts also improve when the ego query is present.

### Step 5: OccFormer, agents on a grid

**In:** B, and per-agent features from Steps 2 and 4. **Out:** for each of T_o = 5 time steps (now plus 4 future steps, 2 s at 2 Hz), one occupancy map per agent, Ô_A^t of size N_a × 200 × 200.

Earlier occupancy forecasters pushed the whole BEV feature through a recurrent network and then needed hand-crafted clustering to split "occupied" cells into individual agents. OccFormer instead feeds agent knowledge into the grid at every step, and reads per-agent occupancy out with one matrix product.

![Figure 6. One OccFormer block (the dashed box, repeated once per time step). Left: the agent feature is built from the track query Q_A, the agent position P_A and the motion query Q_X, through a time-specific MLP. Inside the box: the scene feature is downscaled, self-attends, then cross-attends to the agents under a mask, is upscaled and added back to its input. Bottom: a decoder and a matrix product (⊗) give the per-agent occupancy Ô_A. (From the paper.)](fig9.jpg)

Follow Figure 6 from the left edge.

**Agent feature (Eq. 6).**

```
G^t = MLP_t( [Q_A, P_A, Q_X] )      for t = 1 … T_o
```

The brackets mean concatenation. Q_A is the track query (who the agent is), P_A its current position, and Q_X the motion queries from MotionFormer max-pooled over the 6 modes (where it intends to go). MLP_t is a different MLP for each time step, so the same agent gets a different feature for "now" and for "2 s from now".

**Scene feature.** B is downscaled to 1/4 resolution to give F⁰, the input of the first block. Inside a block it is downscaled again to 1/8 (25 × 25 cells, so 625 grid tokens) to make attention affordable.

**Pixel–agent interaction (Eq. 7).**

```
D_ds^t = MHCA( MHSA(F_ds^t), G^t, attn_mask = O_m^t )
```

Each grid token first self-attends to the other tokens (to capture relations between distant cells), then cross-attends to the agent features. The mask O_m^t restricts each cell to the agent that occupies it at time t. The mask is itself a coarse occupancy prediction: a "mask feature" M^t = MLP(G^t) is multiplied with the downscaled scene feature. The result D_ds^t is upscaled and added to the block input, giving F^t, which goes to the next block.

Why the mask? Without it, every cell could attend to every agent, including one 40 m away. The ablation shows that such unrestricted attention is slightly worse than using no attention at all, and the mask is what makes the interaction pay off.

**Per-agent occupancy (Eq. 8).**

```
Ô_A^t = U^t · F_dec^t
```

F_dec^t is the scene feature decoded back to full 200 × 200 resolution by a convolutional decoder (256 channels per cell). U^t = MLP(M^t) is one 256-d "occupancy feature" per agent. The product is a dot product between every agent and every cell, so the result has one 200 × 200 map per agent.

A numeric example with 2-d features (toy numbers for illustration, not from the paper). A cell has feature (1, 0). Agent 1 has occupancy feature (4, 0) and agent 2 has (−3, 1). The dot products are 4 and −3: a high score for agent 1 and a low one for agent 2, so the cell is assigned to agent 1. No clustering was needed, because the agent's identity is carried by its own feature.

For planning and for evaluation, the per-agent maps are merged into one scene-level map Ô^t by a pixel-wise argmax.

**Why it is needed.** Trajectories are sparse and tied to detected agents; a grid is dense and directly usable for "is this cell free?". The paper argues the two are complementary: motion forecasts give long horizons and identities, occupancy gives a collision-checkable map. Dense prediction is expensive, which is why its horizon is 2 s while the motion forecast is 6 s. (A side note on sizes: the paper's notation table lists F^t at 200 × 200, while the text and Figure 6 describe it at 1/4 resolution.)

### Step 6: Planner

**In:** the ego query, a navigation command, B, and (at test time) the predicted occupancy Ô. **Out:** T_p = 6 waypoints for the next 3 s.

Without an HD map or a route, the planner must be told where to go, so it takes one of three commands: turn left, turn right or keep forward. Each command is a learned embedding.

![Figure 7. The planner, read from bottom to top. The ego queries from the tracking and motion modules are combined with the embedding of the command ("turn left"). The result attends to the BEV feature B and an MLP outputs the plan τ̂. At the top, the collision optimizer uses the predicted occupancy Ô (red cells) to produce the final plan τ*. (From the paper.)](fig4.jpg)

Follow Figure 7 from the bottom.

1. The ego query from TrackFormer and the ego query from MotionFormer (which still has one entry per mode), together with the command embedding, go through MLP layers and a max-pool over the mode dimension. The result is a single **plan query**.
2. The plan query cross-attends to B through 3 transformer decoder layers. This is the direct line from the raw scene to the plan.
3. An MLP regresses the plan τ̂, six (x, y) waypoints.

![Figure 8. The effect of the command, on two consecutive frames at the same junction. Left: "KEEP FORWARD", the plan (yellow line from the red ego car) goes straight. Right: "TURN LEFT", the plan bends left. The bright dots are the planner's attention over the BEV grid: with the left-turn command it lights up the left branch of the junction and the agents there. (From the paper.)](fig10.jpg)

Figure 8 shows that the command really steers the plan, and that the planner's attention follows the goal lane.

**The planning loss (Eq. 15 and 16), training only.**

```
L_col(τ̂, δ) = Σ_{i,t} IoU( box(τ̂_t, w + δ, l + δ),  b_{i,t} )
L_plan = λ_imi · ‖τ̂ − τ̃‖₂ + λ_col · Σ_{(ω,δ)} ω · L_col(τ̂, δ)
```

τ̃ is the human driver's trajectory. box(τ̂_t, w + δ, l + δ) is the ego box at planned waypoint t, with its width w and length l enlarged by δ. b_{i,t} is the box of agent i at step t. IoU is the overlap between the two boxes. The settings are λ_imi = 1, λ_col = 2.5, and three (ω, δ) pairs: (1.0, 0.0), (0.4, 0.5) and (0.1, 1.0).

In words: imitate the human, and pay for any overlap with another agent. The overlap is checked three times: with the true ego size at full weight, with a box 0.5 m larger at weight 0.4, and with a box 1.0 m larger at weight 0.1. So a plan that only brushes past another car still pays a little.

A two-line example (toy numbers for illustration, not from the paper). A plan passes close to a parked car: the overlaps for the three box sizes are 0, 0.05 and 0.12. The collision part of the loss is 2.5 × (1.0 × 0 + 0.4 × 0.05 + 0.1 × 0.12) = 0.08. A plan that drives into the car, with overlaps 0.2, 0.3 and 0.4, pays 2.5 × (0.2 + 0.12 + 0.04) = 0.9.

**The collision optimizer (Eq. 9 to 11), inference only.** After the network has produced τ̂, Newton's method searches for a trajectory τ* that minimizes

```
f(τ) = λ_coord · ‖τ − τ̂‖₂ + λ_obs · Σ_t D(τ_t, Ô^t)
D(τ_t, Ô^t) = Σ_{(x,y) ∈ S}  1/(σ√(2π)) · exp( −‖τ_t − (x,y)‖² / (2σ²) )
```

Ô^t is the binary occupancy map at step t. S is the set of occupied cells closer than d to the waypoint τ_t. The settings are d = 5, σ = 1.0, λ_coord = 1.0 and λ_obs = 5.0.

In words: stay close to the network's plan, but every occupied cell near a waypoint adds a bell-shaped (Gaussian) penalty that is largest when the waypoint sits on the cell and fades with distance.

How fast does it fade? With σ = 1 and distances in meters (the paper does not state the unit of d and σ; this is our assumption), one occupied cell costs λ_obs × D = 1.76 at 0.5 m, 0.65 at 1.5 m, 0.09 at 2.5 m and almost nothing beyond 3.5 m. The worked example below turns this into a full trade-off.

**Why this last step exists.** The network's plan is trained mostly to imitate. The optimizer is a classical safety net that uses the occupancy forecast explicitly. It is also the single component that lowers the collision rate the most (see the ablation).

### How it is trained

Two stages, which the authors found more stable than training everything at once.

| | Stage 1 | Stage 2 |
|---|---|---|
| What is trained | Tracking and mapping | All five modules, end to end |
| Loss | L_track + L_map | L_track + L_map + L_motion + L_occ + L_plan |
| Epochs | 6 | 20 (8 for the ablation models) |
| Frozen | Image backbone | Image backbone and BEV encoder |

Stage 1 starts from pretrained BEVFormer weights (image backbone, FPN, BEV encoder and detection decoder). Freezing the backbone, and in stage 2 also the BEV encoder, is done to save memory.

The loss weights inside each term:

| Loss | Form |
|---|---|
| L_track | 2 × focal (class) + 0.25 × L1 (box) |
| L_map | 2 × focal + 0.25 × L1 + 2 × GIoU + 2 × Dice |
| L_motion | 0.5 × mode classification + 0.5 × negative log-likelihood of the Gaussian mixture |
| L_occ | 5 × binary cross-entropy + 1 × Dice, plus the same loss on the attention mask |
| L_plan | 1 × imitation + 2.5 × collision (above) |

Other settings: each training clip has 5 frames (3 in ablations), batch size 1, learning rate 2 × 10⁻⁴ with a 0.1 multiplier for the backbone, AdamW with weight decay 0.01, on 16 NVIDIA A100 GPUs.

**Shared matching.** The pairing between queries and labelled agents made in TrackFormer is reused by the motion and occupancy losses. An agent keeps the same label from its past track to its forecast future.

## Worked example

**Part 1. One frame through the network.** Sizes are the paper's settings; the scene is its Figure 3.

![Figure 3. All outputs for one nuScenes frame. Left: the six camera views with tracked boxes, forecast trajectories and the plan (orange line in CAM_FRONT). Right: the same scene from above with the map (light green), each agent's forecast (colored lines), predicted occupancy (red, see labels) and the command "KEEP FORWARD". The ego car yields to the black car in front. (From the paper.)](fig3.jpg)

| Step | What exists at this point |
|---|---|
| Input | 6 camera images and the command "keep forward" |
| BEV encoder | A 200 × 200 × 256 grid. The black car ahead is a patch of features over a few dozen cells, not yet an object. |
| TrackFormer | One 256-d query per tracked agent (each colored box), plus the ego query. An agent tracked in earlier frames keeps its query, and so its color. |
| MapFormer | 300 map queries, and the lane and drivable-area masks drawn in light green |
| MotionFormer | Per agent, 6 candidate futures of 12 steps (6 s) with scores. The top view draws the best 3, the camera views the best 1. |
| OccFormer | 5 occupancy grids (now to 2 s), with cells marked for each agent |
| Planner | 6 waypoints for 3 s. Here the ego car yields to the black car. |
| Collision optimizer | The 6 waypoints are checked against the occupancy grids and nudged if they come close to occupied cells |

In Figure 3, look at the black car in CAM_FRONT and then find it in the top view: its box, its forecast lines and its red occupancy cells all describe the same agent in three different forms.

**Part 2. What the collision optimizer does.** Toy scene, computed with the paper's weights (λ_coord = 1, λ_obs = 5, σ = 1). The scene and the simplifications are ours, not the paper's: one waypoint, four occupied cells all at about the same distance from it, distances in meters. The network's waypoint lies 0.5 m from those cells.

| Candidate | Cost of leaving τ̂ | Obstacle penalty | Total |
|---|---|---|---|
| Keep τ̂ (0.5 m from the cells) | 0 | 4 × 1.76 = 7.04 | 7.04 |
| Shift 1 m away (1.5 m) | 1.0 | 4 × 0.65 = 2.59 | 3.59 |
| Shift 2 m away (2.5 m) | 2.0 | 4 × 0.09 = 0.35 | **2.35** |
| Shift 3 m away (3.5 m) | 3.0 | 0.02 | 3.02 |

The 2 m shift wins: it moves just far enough for the penalty to fade, and no further. The real ablation shows the same trade. With the optimizer switched on, the L2 error at 1 s gets **worse** (0.44 → 0.54 m) because the plan moves away from what the human did, while the collision rate at 1 s drops from 0.30% to 0.13%.

**Part 3. A real case: the tracker misses two cars.** This is the paper's own evidence for the query design.

![Figure 12. Two consecutive frames (top row, bottom row). Columns: camera views, top-view outputs, and the planner's attention over the BEV grid (bright = high attention). Red circle: a fast vehicle coming toward the intersection, missed by the tracker in the first frame and found in the second. Blue circle: a stationary car missed in both frames. Both spots are bright in the attention map on the right. (From the paper.)](fig5.jpg)

| Frame | Tracker | Planner attention |
|---|---|---|
| 1 | Misses the fast vehicle (red) and the waiting car (blue) | Bright at both locations |
| 2 | Finds the fast vehicle, still misses the waiting car | Bright at both locations |

In a box-based stack the planner in frame 1 would have known about neither car. Here the plan query reads the BEV feature directly (item 2 in Step 6), so the evidence reaches it even when no agent query was created. Still, this is one hand-picked example, and "attention is high" is not the same as "the plan is safe".

## Results

Everything is measured on the nuScenes validation set with one network that does all tasks. Planning is evaluated open-loop with the metrics of ST-P3: L2 distance to the human trajectory and collision rate against recorded agents, at 1, 2 and 3 s.

**Planning: L2 error (Table 7 of the paper)**

| Method | L2 in m (1 s / 2 s / 3 s) | Avg |
|---|---|---|
| NMP (LiDAR) | – / – / 2.31 | – |
| SA-NMP (LiDAR) | – / – / 2.05 | – |
| FF (LiDAR) | 0.55 / 1.20 / 2.54 | 1.43 |
| EO (LiDAR) | 0.67 / 1.36 / 2.78 | 1.60 |
| ST-P3 (camera) | 1.33 / 2.11 / 2.90 | 2.11 |
| **UniAD** (camera) | **0.48 / 0.96 / 1.65** | **1.03** |

**Planning: collision rate (Table 7)**

| Method | Collision % (1 s / 2 s / 3 s) | Avg |
|---|---|---|
| NMP (LiDAR) | – / – / 1.92 | – |
| SA-NMP (LiDAR) | – / – / 1.59 | – |
| FF (LiDAR) | 0.06 / 0.17 / 1.07 | 0.43 |
| EO (LiDAR) | 0.04 / 0.09 / 0.88 | 0.33 |
| ST-P3 (camera) | 0.23 / 0.62 / 1.27 | 0.71 |
| **UniAD** (camera) | 0.05 / 0.17 / **0.71** | **0.31** |

**Which modules matter for the plan (Table 2, ablation models trained for 8 epochs)**

| Modules in the network | Avg L2 (m) | Avg collision % |
|---|---|---|
| Planner only (design c.1) | 1.131 | 0.773 |
| Track + map + motion + planner | 1.014 | 0.717 |
| All five (UniAD) | 1.004 | 0.430 |
| All five as separate heads (naive multi-task) | 1.154 | 0.941 |

**Do the earlier modules help the later ones? (Table 2)**

| Network | minADE (m) | minFDE (m) | Miss rate |
|---|---|---|---|
| Motion only | 0.815 | 1.224 | 0.182 |
| Track + motion | 0.751 | 1.109 | 0.162 |
| Track + map + motion | 0.736 | 1.066 | 0.158 |
| Track + map + motion + occupancy | 0.710 | 1.005 | 0.146 |

| Network | IoU near / far (%) | VPQ near / far (%) |
|---|---|---|
| Occupancy only | 60.5 / 37.0 | 52.4 / 29.8 |
| Track + occupancy | 62.1 / 38.4 | 52.2 / 32.1 |
| Track + map + motion + occupancy | 62.3 / 39.4 | 53.1 / 32.2 |

**Planner ablation (Table 10): parts added one at a time**

| Planner variant | L2 in m (1 s / 2 s / 3 s) | Collision % (1 s / 2 s / 3 s) |
|---|---|---|
| None of the three parts | 0.44 / 0.99 / 1.71 | 0.56 / 0.88 / 1.64 |
| + attention to BEV | 0.44 / 1.04 / 1.81 | 0.35 / 0.71 / 1.58 |
| + collision loss | 0.44 / 1.02 / 1.76 | 0.30 / 0.51 / 1.39 |
| + occupancy optimizer | 0.54 / 1.09 / 1.81 | 0.13 / 0.42 / 1.05 |

**MotionFormer ablation (Table 8): parts added one at a time**

| Variant | minADE (m) | minFDE (m) | Miss rate |
|---|---|---|---|
| Base | 0.844 | 1.336 | 0.177 |
| + rotated scene-level anchor | 0.768 | 1.159 | 0.164 |
| + agent–goal interaction | 0.755 | 1.130 | 0.168 |
| + ego query | 0.747 | 1.096 | 0.156 |
| + non-linear optimization | 0.710 | 1.004 | 0.146 |

**OccFormer ablation (Table 9)**

| Variant | IoU near / far (%) | VPQ near / far (%) |
|---|---|---|
| No attention to agents | 61.2 / 39.7 | 51.5 / 31.8 |
| + cross-attention, no mask | 61.3 / 39.4 | 51.0 / 31.8 |
| + attention mask | 62.3 / 39.7 | 52.4 / 32.5 |
| + occupancy feature from the mask feature | 62.6 / 39.5 | 53.2 / 32.8 |

**Each task against specialists (Tables 3 to 6)**

| Task | UniAD | Compared with |
|---|---|---|
| Tracking, AMOTA ↑ | 0.359 (906 ID switches) | MUTR3D 0.294 (3822), ViP3D 0.217, QD3DT 0.242; Immortal Tracker 0.378 (936) |
| Mapping, lane IoU ↑ | 31.3% | BEVFormer 23.9%, LSS 18.3%, VPN 18.0% |
| Mapping, drivable IoU ↑ | 69.1% | BEVFormer 77.5%, VPN 76.0%, LSS 73.9% |
| Mapping, divider / crossing IoU ↑ | 25.7% / 13.8% | BEVerse 30.6% / 17.2% |
| Motion, minADE ↓ | 0.71 m | PnPNet 1.15, ViP3D 2.05, constant velocity 2.13 |
| Motion, minFDE ↓ | 1.02 m | PnPNet 1.95, ViP3D 2.84, constant velocity 4.01 |
| Occupancy, IoU near / far ↑ | 63.4 / 40.2 | FIERY 59.4 / 36.7, BEVerse 61.4 / 40.9 |
| Occupancy, VPQ near / far ↑ | 54.7 / 33.5 | FIERY 50.2 / 29.9, BEVerse 54.3 / 36.1 |

**Size and speed (Tables 12 and 13, one NVIDIA A100)**

| Model | Parameters | FLOPs | FPS |
|---|---|---|---|
| Detection only (close to BEVFormer) | 65.9 M | 1324 G | 4.2 |
| + tracking | 68.2 M | 1326 G | 2.7 |
| + mapping | 95.8 M | 1520 G | 2.2 |
| + motion | 108.6 M | 1535 G | 2.1 |
| + occupancy | 122.5 M | 1701 G | 2.0 |
| + planning (full UniAD) | 125.0 M | 1709 G | 1.8 |

| Backbone | Tracking AMOTA | minADE (m) | Avg L2 (m) / collision % |
|---|---|---|---|
| UniAD-S, ResNet-50 | 0.241 | 0.788 | 1.04 / 0.32 |
| UniAD-B, ResNet-101 (main model) | 0.359 | 0.708 | 1.03 / 0.31 |
| UniAD-L, VoVNet-99 | 0.409 | 0.723 | 1.03 / 0.29 |

How to read these numbers:

- **The headline.** Against ST-P3, average L2 is 51.2% lower and average collision rate 56.3% lower. UniAD also beats the LiDAR planners on both averages. But the table caption's claim of the lowest collision rate "in all time intervals" does not hold: EO is lower at 1 s (0.04 vs 0.05) and at 2 s (0.09 vs 0.17).
- **Occupancy is what cuts collisions.** Adding tracking, mapping and motion to a bare planner moves L2 from 1.13 to 1.01 m but leaves the collision rate almost unchanged (0.77% → 0.72%). Adding occupancy takes it to 0.43%.
- **Wiring matters more than having the heads.** The naive multi-task model has the same five tasks and is **worse** than the planner alone on both metrics.
- **Perception helps prediction.** Tracking and mapping together lower the forecasting minADE by 9.7% (0.815 → 0.736 m) and minFDE by 12.9%. Adding occupancy on top improves the forecast again (0.710 m), and occupancy itself improves when the agent modules are present (far IoU 37.0 → 39.4).
- **L2 and safety pull in different directions.** In the planner ablation, the 3 s collision rate falls step by step from 1.64% to 1.05%, while the 3 s L2 ends up higher (1.71 → 1.81 m). A plan can be safer and still look "worse" by imitation distance. The biggest single drop in near-term collisions comes from the occupancy optimizer (1 s: 0.30% → 0.13%).
- **Inside MotionFormer**, the rotated scene-level anchor is the largest single gain and the non-linear optimization the second (minADE 0.747 → 0.710, the −5.0% the text quotes). A discrepancy: the text credits the scene-level anchor with −15.8% minADE and −11.2% minFDE, but the table rows as printed give −9.0% (0.844 → 0.768) and −13.2% (1.336 → 1.159). −15.8% is close to the total gain of all four parts together.
- **Inside OccFormer**, attention without a mask does nothing (61.2 → 61.3 near IoU, and VPQ gets worse). The mask adds 1.0 near IoU and 1.4 near VPQ. The gains are in the near range, which is the range that matters for planning; the far-range numbers barely move.
- **The other tasks are good, not best.** UniAD clearly beats earlier camera-based end-to-end methods on tracking and forecasting. But a tracking-by-detection baseline (Immortal Tracker, 0.378) is ahead, drivable-area IoU is 8.4 points below BEVFormer, and BEVerse is ahead on dividers, crossings and far-range occupancy. The authors' answer is that the model exists to help planning, not to spend its capacity on perception scores.
- **A bigger backbone helps perception, hardly planning.** From ResNet-50 to VoVNet-99, tracking AMOTA goes from 0.241 to 0.409, while average L2 stays at 1.04 → 1.03 m and the collision rate moves from 0.32% to 0.29%. Our reading: the open-loop planning metrics are not very sensitive to perception quality, which fits the later criticism of this benchmark.
- **Cost.** The full model is about twice the parameters of the detector alone and runs at 1.8 FPS. Most of the computation is in the image and BEV encoder, not in the task modules.
- **Three tables, three sets of numbers.** The full model scores 1.004 m / 0.430% in Table 2 and 1.03 m / 0.31% in Table 7, and the last row of Table 10 averages to about 1.15 m / 0.53% (our arithmetic). The supplementary explains that ablation models are trained for 8 epochs rather than 20 and with shorter clips; it does not explain the difference between Tables 2 and 10. Compare rows only within a table.
- **One more inconsistency.** The "far" occupancy range is given as 50 × 50 m in the caption of Table 6 and as 100 × 100 m in the supplementary's metric section. "Near" is 30 × 30 m in both.

## Limitations

- **Open-loop evaluation only.** The model never drives. L2 to a human log rewards copying the log, and the collision check uses agents that cannot react. Later work (outside this paper) pointed out that on nuScenes, models relying mostly on the ego car's own speed and history reach similar open-loop scores. The PDM paper in this list makes a related point on nuPlan: open-loop and closed-loop rankings can disagree.
- **Heavy.** 125.0 M parameters, 1.8 FPS on an NVIDIA A100, and 16 A100s for training. The authors list lightweight deployment as future work.
- **Safety is added after the network.** The step that lowers collisions the most is a test-time optimizer against predicted occupancy. If the occupancy is wrong, so is the correction, and there is no hard guarantee. The penalty is a soft cost that can be traded against staying near τ̂.
- **The planning loss does not reach the sensors' encoder.** In stage 2 the image backbone and the BEV encoder are frozen. "End-to-end" here means the five task modules are trained jointly on a fixed BEV feature.
- **A short horizon and coarse commands.** A 3 s plan steered by three commands, with no route, goal pose or reverse gear.
- **Label hungry.** Every module is supervised, so training needs boxes, track IDs, map labels and future trajectories for every frame.
- **Unreported hyperparameters.** The weights of the trajectory smoother (λ_xy, λ_goal and the five kinematic costs) and the unit of the optimizer's distance threshold d are not given in the paper. The code is public, so they can be looked up.
- **Failure cases the authors show.** A large trailer blocking the road, where the tracker gets the trailer's size and nearby vehicles' headings wrong, and a dark, narrow street where the planner is over-cautious about an oncoming car.

![Figure 14. A failure case at night. Left: camera views, with the plan drawn as orange dots and an oncoming car with its headlights on. Middle: the top view with the ego plan (orange) and the oncoming car's forecast (blue to green). Right: the planner's attention. The paper calls the planner "over-cautious" here and suggests a smaller collision-loss weight. (From the paper.)](fig6.jpg)

## Questions you might have

**Q. If the modules exchange queries, do they still output boxes, maps and trajectories?**
Yes. Every module has its own decoding head and its own supervised loss, so boxes, track IDs, lane masks, forecast trajectories and occupancy grids are all produced and can be inspected, as in Figure 3. They are just not what the next module consumes. The next module reads the feature vector from which the box was decoded.

**Q. Why not simply train sensors → trajectory and skip the intermediate tasks?**
That is design (c.1), and the paper tests it: a planner alone gets 1.131 m and 0.773% collisions, against 1.004 m and 0.430% for the full model. The paper also argues it offers no interpretability and no handle for safety. Note that the gain in collision rate comes almost entirely from adding occupancy, which is exactly the output the test-time optimizer needs.

**Q. Why both motion forecasting and occupancy prediction? They sound like the same thing.**
They describe the future in two forms. Motion forecasts are sparse, per-agent, long-horizon (6 s) and multimodal, but exist only for agents that were detected. Occupancy is dense, short-horizon (2 s) and directly usable for collision checking, but on its own has no notion of who is who. In the ablation each improves when the other is present, and the plan is best with both.

**Q. Where does the low collision rate really come from?**
From three places, in increasing order of effect at short range: letting the plan query attend to the BEV feature, the collision loss during training, and the occupancy optimizer at test time (Table 10). The last one is a classical optimization, not learning. It lowers collisions and raises L2.

**Q. Does a lower L2 mean the car drives better?**
No. L2 measures how closely the plan copies the recorded human trajectory on a log where nothing reacts to the plan. The paper's own ablation shows a safer planner with a higher L2. Closed-loop behavior is not tested here at all.

**Q. Is the whole network really trained by the planning loss?**
Partly. In stage 2 the planning loss reaches the planner, MotionFormer, TrackFormer and MapFormer through the queries. It does not reach the image backbone or the BEV encoder, which are frozen to save memory, and OccFormer influences the plan only through the test-time optimizer, not through a gradient from the planning loss (our reading of the architecture in Figure 2 and the planner's inputs).

**Q. What would I need to run this myself?**
The code and models are public. Training as in the paper needs nuScenes with all its labels (boxes, track IDs, maps) and 16 A100 GPUs; inference of the main model runs at 1.8 FPS on one A100. For a different sensor setup you would need a comparable labelled dataset, which is the real barrier.

## Practical lens

**Where it fits a parking stack.** UniAD is not a planner a parking team would run. It is a way of thinking about the interface in front of the planner. A typical parking stack is design (a): AVM-based SLAM gives a pose, slot detection gives a target, an obstacle map gives free space, and a sampling-based parking planner consumes all three as if they were exact. UniAD's planner is also familiar: a network proposes a trajectory and a classical optimizer repairs it, the same "learning proposes, optimization or sampling decides" split as a planner that learns a committed trajectory distribution (IROS 2023).

**What would break on a real car.**

- **Data.** There are no nuScenes-scale labels for garages, and few teams have a 16-GPU budget.
- **Task definition.** Three commands and a 3 s horizon cannot express "reverse into slot 15". Parking needs a goal pose, gear changes and centimeter-level final accuracy.
- **Sensors.** The model uses nuScenes surround cameras and a 0.512 m grid. AVM fisheye images are strongly distorted, the very error that weighted-GICP AVM SLAM has to handle, and half-meter cells are too coarse for a parking slot.
- **Compute and safety.** 1.8 FPS on a data-center GPU is far from an onboard budget, and a Gaussian penalty on predicted occupancy is a soft preference. In a narrow aisle a parking car needs a collision check that cannot be traded away.

**What you could try in a week.** Run a "planning-oriented" audit of an existing perception stack without training anything. In simulation, inject SLAM-like pose drift and slot-detection noise at several levels into the parking pipeline, and record the final parking error, the success rate and how often the planner replans. The result is a sensitivity table, the classical-stack version of UniAD's Table 2: which upstream error does the planner actually feel?

**Paper opportunity.** "Planning-oriented SLAM for parking": weight or tune the SLAM back-end by its effect on parking success instead of by trajectory error alone. Pose error across the slot may matter far more than error along the aisle. This links planning and robust SLAM.

**What a 2026 reader should take from it.** Two things. First, the template: sensors → BEV → agent and map tokens → joint prediction with the ego as one of the agents → a plan query, with a classical refinement at the end. Most later end-to-end models keep this shape and change the parts. Second, the caution: open-loop L2 is not driving. Any learned planner, including one built in-house, should be tested in closed loop, where its own errors change what it sees next.

## Key terms

- **BEV (bird's-eye-view) feature**: a top-down grid of feature vectors built from the surround cameras.
- **Query**: a learned vector that stands for one agent, one map element or the ego car, refined by attention as it passes through the modules.
- **Detection query / track query**: a query looking for a new agent / the query of an agent already found, carried to the next frame.
- **Anchor**: a typical trajectory endpoint, found by clustering the training data, that gives each forecast mode a starting intention.
- **Occupancy prediction**: forecasting which grid cells will be occupied in the next few seconds.
- **Plan query**: the ego query plus the navigation command; the planner decodes it into waypoints.
- **Open-loop vs closed-loop evaluation**: comparing a plan with a recorded log vs letting the model actually drive, so its errors affect later inputs.
- **minADE / AMOTA**: average displacement error of the best of k forecasts / a standard multi-object tracking accuracy score.
