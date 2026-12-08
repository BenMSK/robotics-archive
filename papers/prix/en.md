> **TL;DR** PRIX plans a 4-second trajectory from one frame of camera images, with no LiDAR and no geometric projection of the images into a bird's-eye view. A ResNet-34 whose stages are re-weighted by one shared self-attention block (the CaRT module) feeds a two-step diffusion head taken from DiffusionDrive. On NavSim-v1 it scores 87.8 PDMS at 57 FPS with 37M parameters, where the camera + LiDAR DiffusionDrive scores 88.1 at 45 FPS with 60M. The ablations show that the encoder and its auxiliary losses matter far more than the planning head.

| At a glance | |
|---|---|
| **Task** | End-to-end driving: camera images in, ego trajectory out |
| **Input → output** | Current multi-camera frame + ego status (velocity, acceleration, navigation command) → 8 waypoints (x, y, heading) covering 4 s at 2 Hz |
| **Core idea** | Skip the camera-to-BEV projection: mix scene-wide context into every ResNet stage with a shared self-attention block, and let supervision alone align a learned grid to the ego frame |
| **Tested on** | NavSim-v1, NavSim-v2 and nuScenes (open-loop planning) |
| **Headline result** | NavSim-v1 PDMS 87.8 at 57 FPS, 37M parameters; best camera-only entry in the paper's table, 0.3 below camera + LiDAR DiffusionDrive |
| **Code** | "Will be available upon publication"; project page https://maxiuw.github.io/prix |

## Why this paper

End-to-end driving models are usually heavy for one of two reasons. Either they fuse cameras with LiDAR, which needs a LiDAR on the car, or they stay camera-only but lift the images into a bird's-eye-view (BEV) feature map and stack perception, prediction and planning heads on top, which ends in 100M+ parameters and a few frames per second.

PRIX asks how little is actually needed. Its answer is a plain image backbone, one extra attention module, a borrowed planning head, and the right training losses. The result is not the top score, but it is close to the top at a size and speed that could fit on a car computer.

The main value is less the model than the ablations. They put numbers on a question every learning-based planner faces: does the performance come from the planner or from what the planner is fed? Here the answer is clear, and it is "what it is fed". The reader will also get a compact picture of how today's diffusion planning heads work, and of what "no BEV" really means once you read the fine print.

## Before you read

- **End-to-end driving.** One network maps sensor data straight to the ego trajectory and is trained to imitate recorded human driving. There is no separate hand-off between perception, prediction and planning modules, although such tasks are often kept as extra training losses.
- **Bird's-eye view (BEV) and why it costs.** Most driving networks convert camera features into a top-down grid around the car, because planning is natural in that frame. The conversion (for example "Lift, Splat, Shoot") predicts depth for every pixel and scatters features into the grid using the camera calibration. The paper calls this step "computationally expensive, especially for the camera branch".
- **ResNet stages and feature pyramids.** A ResNet processes an image in four stages. Early stages give large maps with fine detail (edges, lane paint); late stages give small maps with meaning (this is an intersection). A Feature Pyramid Network (FPN) is a top-down path that pushes the meaning back up to a higher-resolution map.
- **Self-attention.** Cut a feature map into tokens. For each token, compute a similarity score with every other token, turn the scores into weights that sum to 1, and replace the token by the weighted average of all tokens. Every position can thus use information from anywhere in the image in one step, which convolutions cannot do.
- **Diffusion for trajectories.** A diffusion model is trained to remove noise. Take a real trajectory, add Gaussian noise, and train a network to recover it. At run time, start from something noisy and denoise it step by step into a plausible trajectory. DiffusionDrive's trick, reused here, is to start not from pure noise but from a few noisy **anchors** (typical trajectories), so that two steps are enough.
- **NavSim and PDMS.** NavSim scores a planner on real logged scenes: the planner outputs a 4-second trajectory from the current sensor data, the trajectory is simulated, and a rule-based score (PDMS, 0–100) checks collisions, staying on the road, progress, time-to-collision and comfort.

## The problem

| Approach | How it works | Where it falls short |
|---|---|---|
| Camera + LiDAR fusion (Transfuser, GoalFlow, DiffusionDrive) | Fuse both sensors into a BEV representation, then plan | Needs a LiDAR, which mass-market cars do not have, and still pays for the camera-to-BEV conversion |
| Camera-only with a full BEV stack (UniAD, VAD) | Lift images to BEV; perception, prediction and planning heads on top | Over 100M parameters; in the paper's measurements UniAD runs at 3 FPS and VADv2 at 25 FPS |
| **PRIX** | Plain backbone + attention, no geometric lifting, one planning head | Tied to one fixed camera rig; see Limitations |

The paper's central claim is about where the effort should go: "the primary determinant of system performance is the visual feature extractor", and that same component is also what drives the computational cost. So the design goal is an encoder that is rich enough for planning and still cheap.

![Figure 1. Score against speed on NavSim-v1. Horizontal axis: frames per second; vertical axis: PDMS; circle size: number of parameters. PRIX (green, 37M) sits at 57 FPS and 87.8, just below DiffusionDrive (blue, 60M, 45 FPS, 88.1) and well above Transfuser (orange, 56M, 60 FPS, 84.0). UniAD (125M) and VAD (100M) are larger, slower and lower. (From the paper.)](fig1.jpg)

Figure 1 is the paper's pitch in one picture: the green circle is the smallest, nearly the fastest and nearly the highest.

## Key idea

**Do not build a geometric BEV. Give every stage of an ordinary image backbone a view of the whole scene, and let the training losses teach the network where things are.**

Two pieces make this work.

1. **CaRT (Context-aware Recalibration Transformer).** After each ResNet stage, a self-attention block looks at the whole feature map and produces a "recalibrated" copy in which each location has been re-read in the light of everything else. The copy is concatenated with the original and passed to the next stage. One set of attention weights is shared by all four stages.
2. **A learned planner grid instead of a projected BEV.** The final features are rearranged into a 2D grid that the planner reads. Nothing forces this grid to be top-down by construction: no camera intrinsics or extrinsics are used. It becomes aligned to the ego frame only because the losses computed from it (semantic map, object boxes, trajectory) are defined in the ego frame.

**An analogy.** Think of four proofreaders working on a page in sequence, each reading at a coarser level than the one before: letters, words, sentences, paragraphs. Normally each one only sees what the previous one hands over. CaRT adds an editor who, after every proofreader, skims the entire page and writes notes in the margin ("this paragraph is about a left turn, so that arrow on the road matters"). The next proofreader gets both the text and the notes. The editor is the same person each time, which is the shared-weights part.

| | Typical camera-only stack (UniAD, VAD) | PRIX |
|---|---|---|
| Camera → planning frame | Geometric lifting with calibration | Learned "fold and project", no calibration |
| Global context | Added late, in BEV | Injected after every backbone stage |
| Frames used | 2 to 4 | 1 |
| Size | 100M+ parameters | 37M |
| Planning head | Custom | DiffusionDrive's anchored diffusion (2 steps) |

## How it works

```flow
1. Extract multi-scale features | ResNet-34 stages f1 to f4 turn the camera images into feature maps x1 to x4.
2. Recalibrate with CaRT | After each stage, one shared self-attention block adds scene-wide context; the result is concatenated back and fed to the next stage.
3. Build global and local features | The last recalibrated map is the global feature; an FPN-style top-down path produces a higher-resolution local feature.
4. Fold and project | Global tokens plus an ego-status token form a token memory, which is folded back to 2D and merged with the local feature into the planner grid.
5. Denoise anchors | The diffusion head refines noisy anchor trajectories in 2 steps, conditioned on the visual features and ego state.
6. Train with auxiliary tasks | A planning loss plus detection and semantic-map losses shape the features.
```

![Figure 2. PRIX from left to right. Input images enter the CaRT-augmented backbone (pink box): each ResNet stage f is followed by "self att + residual", giving the recalibrated features x^c that feed the next stage. The resulting visual features (green) go up to the auxiliary tasks and right to the conditional diffusion planner, together with the ego state and the noisy anchors (coloured curves on the road image). The output is one final trajectory (green curve). (From the paper.)](fig2.jpg)

### Step 1: Extract multi-scale features

**In:** the camera images of the current time step only. No past frames. **Out:** four feature maps x₁ … x₄, one per ResNet stage, each smaller and more abstract than the previous.

The backbone is a ResNet-34 on NavSim and a ResNet-50 on nuScenes. The paper names the dilemma this creates: "early layers capture fine spatial details but lack scene-level understanding, while deeper layers possess rich semantic context but are spatially coarse". Driving needs both at once: knowing that an intersection is coming, and knowing exactly how the lane curves.

The paper does not say how many cameras are used on NavSim or at what resolution. The feature maps drawn in Figure 2 are wide panoramas, which suggests stitched front cameras as in the Transfuser NavSim baseline (our reading).

### Step 2: Recalibrate with CaRT

![Figure 3. The feature extractor in detail. Gray boxes are ResNet stages f₁ … f₄ (zig-zag from top to bottom). After each stage, its output x goes two ways: into a self-attention block (purple), and along a dashed skip connection. The two are concatenated into x^c, which is the input of the next stage. After the fourth stage the attention output is the "global features"; an FPN turns it into "local features"; "fold and project" combines both into the visual features for the planner. (From the paper.)](fig3.jpg)

Follow one stage in Figure 3, say stage 1.

**(1) Pool.** The stage output x₁ is pooled to a fixed size by adaptive average pooling, so that every stage hands the attention block the same number of tokens. The paper states a "512 feature size"; going by Table I this is the width of the attention block (our reading), and the spatial size of the pooled map is not given.

**(2) Attend.** One multi-head self-attention block processes the tokens. The same projection matrices W_Q, W_K, W_V are used at every stage:

```
Q = x·W_Q      K = x·W_K      V = x·W_V
A = softmax( Q·Kᵀ / √d_k ) · V
```

Each token is turned into a query Q ("what am I looking for?"), a key K ("what do I contain?") and a value V ("what do I pass on?"). `Q·Kᵀ` is the table of similarity scores between every pair of tokens, `√d_k` (the key dimension) keeps the scores in a sensible range, and the softmax turns each row into weights that sum to 1. The output A is, for each token, a weighted average of all values.

A small example. Toy numbers for illustration, not from the paper. A token on the lane ahead scores 2.0 against a token on a stop line, 0.7 against a token on a parked car and 0.0 against a token of sky. The softmax gives weights 0.71, 0.19 and 0.10, so the lane token's new content is 71% stop line, 19% parked car, 10% sky. It now "knows" there is a stop line ahead, even if the two are far apart in the image.

**(3) Concatenate.** A is upsampled back to the size of x₁ and concatenated with x₁ (the skip connection). The result x₁ᶜ is the input of ResNet stage 2.

The same happens after stages 2, 3 and 4. The paper insists that this is more than adding information: the next stage computes its features *from* the context-enriched map, so the context changes how local evidence is interpreted from then on. The module is "inspired by" SE and CBAM, two classic blocks that re-weight feature channels using pooled statistics; CaRT does the re-weighting with full self-attention instead.

**Why share the attention weights across stages?** Table I compares one attention block per stage with one shared block of different widths.

| CaRT configuration | Parameters | PDMS | FPS |
|---|---|---|---|
| Separate attention per stage | 39M | 87.3 | 54.4 |
| Shared, width 256 | 33M | 87.0 | 57.9 |
| **Shared, width 512** | 37M | **87.8** | 57.0 |
| Shared, width 768 | 39M | 87.7 | 56.0 |

The shared block at width 512 is smaller, faster and 0.5 points better than separate blocks. The authors' interpretation is that "using global context to recalibrate local features is a universal principle", so one set of weights can learn it for all levels. All four rows lie within 0.8 points of each other, so this is a mild effect.

**Does CaRT matter at all?** Table III removes it. The skip path stays, but the features on it are only pooled and upsampled, with no attention.

| Configuration | Parameters | PDMS | FPS |
|---|---|---|---|
| PRIX with CaRT | 37M | 87.8 | 57.0 |
| PRIX without CaRT | 20M | 76.4 | 70.9 |

This is the big one: 11.4 PDMS for 17M parameters and 14 FPS. Without scene-wide attention the plain ResNet features are not enough.

### Step 3: Build global and local features

The output after the fourth stage is called the **global features**, written x₅ᶜ: a small map in which every location already carries context from the whole scene. To recover spatial precision, the network ends in a top-down path "analogous to a Feature Pyramid Network": a series of upsampling and 3×3 convolution layers produces a higher-resolution map, the **local features** x₅ᴸ.

So two things leave the encoder: a coarse map that knows *what the scene is*, and a finer map that knows *where exactly things are*. The paper gives neither map's size.

### Step 4: Fold and project into a planner grid

![Figure 4. "Fold and project". Top (yellow band, "token memory"): the global feature X₅ᶜ is flattened into a row of tokens, processed by a transformer block, then folded back into a 2D map and upsampled. Bottom: the local feature X₅ᴸ is concatenated with it (the yellow square inside the blue square). A 1×1 convolution projects the stack into the planner grid, drawn as a green grid around the car. (From the paper.)](fig4.jpg)

The planner reads two learned structures, built as in Figure 4.

- **Token memory.** The global map is flattened into H_c × W_c tokens, and one extra token holding the ego status is appended. A learned index embedding is added to each token so the network knows which camera view and which position it came from. In the transformer decoder of the planning head, a learned query attends to this memory (it serves as keys and values) before splitting into trajectory queries and agent queries.
- **Planner grid.** The same memory is "folded" back to 2D: drop the status token, reshape the visual tokens to H_c × W_c, upsample to the size of the local features, concatenate with the local features, and apply a point-wise projection (a 1×1 convolution). The result is the grid G.

**What makes this grid a map of the road and not just another image feature?** Only the supervision. In the paper's words, the grid "is not a geometric BEV; it is a learned canonical grid aligned to the ego frame through supervision", and "no camera intrinsics or extrinsics are used". The condition is stated just as plainly: "We rely on a fixed camera rig with constant view ordering and resolution." With a fixed rig the geometry never changes, so the network can memorise it in its weights: this image region always corresponds to that patch of road.

### Step 5: Denoise anchors into a trajectory

The planning head is the conditional denoising diffusion head of DiffusionDrive.

**Anchors.** Before training, all ground-truth trajectories in the training set are clustered with K-means. Each cluster centre is an anchor, a prototype manoeuvre such as "turn left" or "keep lane". The paper does not say how many anchors it uses.

**Forward (noising) process.** For a clean trajectory τ⁰ (a list of waypoints (x_t, y_t) in the ego frame) and diffusion step i:

```
q(τⁱ | τ⁰) = N( τⁱ ;  √ᾱᵢ · τ⁰ ,  (1 − ᾱᵢ) · I )        ᾱᵢ = (1 − β₁)(1 − β₂)…(1 − βᵢ)
```

In words: the noisy trajectory is the clean one shrunk by √ᾱᵢ plus Gaussian noise of variance 1 − ᾱᵢ. The βs are the small amounts of noise added at each step, and ᾱᵢ is how much of the original signal is left after i steps. As i grows, ᾱᵢ goes to 0 and the trajectory becomes pure noise.

A two-line example. Toy numbers for illustration, not from the paper. With ᾱ = 0.9, a waypoint coordinate of 10.0 m becomes 0.949 × 10.0 + 0.316 × ε = 9.49 + 0.316·ε, where ε is a standard normal draw. With ε = 1 that is 9.80 m: slightly off, easy to repair. With ᾱ = 0.1 it would be 3.16 + 0.949·ε: almost nothing of the original is left.

**Reverse (denoising) process.** A network ε_θ is trained to predict the noise that was added, given the noisy trajectory, the step i, the visual features, the ego state and the noisy anchors. During training the anchor closest to the ground-truth trajectory is picked and corrupted with Gaussian noise. At run time the head starts from noisy anchors and denoises. Because an anchor is already a sensible manoeuvre, the paper says this "strong prior" lets the model finish "in very few steps (e.g., n = 2)".

**Why only two steps?** The authors tried 2 to 50.

![Figure 5. PDMS on NavSim-v1 (vertical) against the number of diffusion steps (horizontal). The blue dots fall from about 87.8 at 2 steps to about 86.9 at 20 steps and about 84.8 at 50 steps; the dashed orange line is a fitted trend. More steps make the result worse. (From the paper.)](fig5.jpg)

Figure 5 shows the score going *down* as steps are added (values read off the plot). The paper's explanation is "over-smoothing" that "diminishes the quality of the final predictions". Two steps are both the best and the cheapest.

**Would an explicit end point help?** GoalFlow conditions its planner on the trajectory's final point. Table II tries that here.

| Conditioning of the diffusion head | PDMS |
|---|---|
| Anchors only | 87.8 |
| End points only | 83.5 |
| Anchors + end points | 85.9 |

Adding end points to anchors loses 1.9 points. The authors' reading is that the two signals conflict: the anchors guide step by step, the end point pulls globally.

### Step 6: Train with auxiliary tasks

The total loss (Eq. 1) is a weighted sum:

```
L = λ_plan · L_plan + λ_det · L_det + λ_sem · L_sem
```

- **L_plan**, the planning loss: the mean L1 distance between predicted and human waypoints, `(1/T) · Σ_t ‖p̂_t − p_t‖₁`. If a predicted waypoint is 0.3 m off in x and 0.1 m off in y, it contributes 0.4.
- **L_det**, object detection: `λ_cls · L_cls + λ_reg · L_reg`, a focal loss for classifying traffic participants plus an L1 loss on their 3D boxes. It forces the features to notice vehicles and pedestrians.
- **L_sem**, semantic consistency: a pixel-wise cross-entropy between a predicted and a ground-truth semantic map (drivable area, lane boundaries). It forces the features to encode the static layout.

The λ weights are not given in the paper.

Why add tasks whose outputs are thrown away at run time? Because the trajectory alone is a very weak teacher: eight waypoints per scene say almost nothing about *why* the human drove that way. Table VII shows how much each loss adds on NavSim-v1 (the table splits detection into a box loss and a class loss).

| Losses used | PDMS |
|---|---|
| Planning only | 70.4 |
| Planning + box | 82.3 |
| Planning + semantic | 85.7 |
| Planning + box + semantic | 86.9 |
| Planning + box + semantic + class (full) | 87.8 |

The semantic-map loss alone is worth 15.3 points; everything together 17.4. This is also the loss that anchors the planner grid of Step 4 to the ego frame.

**Training set-up.** Eight NVIDIA A100 (40 GB) GPUs, batch size 64 per GPU. On NavSim: 100 epochs, AdamW, initial learning rate 1e−5, weight decay 1e−3, β = (0.9, 0.999), learning rate multiplied by 0.1 at epoch 70, and the image encoder trained at half the learning rate of the rest. On nuScenes the schedule follows SparseDrive: 100 epochs for stage 1, then 10 epochs of fine-tuning for stage 2.

## Worked example

**Part 1. One planning cycle.** Toy numbers for illustration, not from the paper. The car approaches an intersection and the navigation command says "left".

| Stage | What happens | Toy numbers |
|---|---|---|
| Backbone + CaRT | The left-turn arrow, the traffic light and the crossing car are far apart in the image; attention links them at every stage | — |
| Token memory | Global tokens + 1 ego-status token (speed 6 m/s, command "left") | — |
| Anchors | The "turn left" anchor ends at (18.0, 9.0) m in the ego frame; noise moves its end to (18.7, 8.2) | Human end point: (20.0, 7.0) |
| Denoising step 1 | The head pulls the noisy anchor toward what the features support | End point (19.4, 7.6) |
| Denoising step 2 | Second refinement | End point (19.9, 7.1) |
| Output | 8 waypoints, one every 0.5 s for 4 s, each with x, y, heading | Final end point 0.14 m from the human one |

The point of the toy: the anchor does the coarse work (it is already a left turn of roughly the right size), and the two denoising steps only adjust it by a metre or two using what the cameras show.

**Part 2. Two scenes from the paper.**

![Figure 6, panel (a). Left: the front camera view at a multi-lane intersection with two planned paths drawn on the road (red and green dotted curves), both bending left and nearly on top of each other. Right: the same scene from above, with the ego car as the red box, other vehicles in blue and the path through the junction. The paper's caption: a safe left turn at a busy intersection. (From the paper.)](fig6.jpg)

In panel (a) of Figure 6 the two curves are the model's plan and the human trajectory. They overlap almost completely through a left turn with several other vehicles in the junction. The paper does not say which colour is which.

![Figure 6, panel (b). Left: a straight multi-lane road with cars ahead; the red and green paths run side by side and end at slightly different lateral positions. Right: the top-down view of the same scene. The paper's caption: PRIX is safer than the ground truth because it keeps a larger distance from the other car. (From the paper.)](fig7.jpg)

Panel (b) is the more interesting case: the plan and the human trajectory differ, and the authors argue the model's version is the safer one because it leaves more room to a neighbouring car. This is a reminder that imitation metrics (distance to the human path) and safety are not the same thing, which is why NavSim scores with rules and not with distance to the log.

## Results

**Benchmarks and metrics.** NavSim-v1 runs a non-reactive simulation of the planned 4 s trajectory and scores it with PDMS (Eq. 2):

```
PDMS = (NC × DAC) × ( weighted average of EP, TTC, C )
```

NC (no at-fault collision) and DAC (drivable-area compliance) are multipliers; EP (ego progress), TTC (time-to-collision) and C (comfort) are averaged. In words: a collision or leaving the road zeroes the scene, and otherwise the score rewards progress, safety margin and smoothness. The paper does not list the weights; in the NavSim benchmark they are 5, 5 and 2. With those, a scene with no collision, on the road, EP 0.8, TTC 1 and C 1 scores (5 × 0.8 + 5 × 1 + 2 × 1) / 12 = 0.917, i.e. 91.7.

- **NavSim-v2**: the plan is executed with reactive traffic ("pseudo-simulation") and scored by the Extended PDM Score (EPDMS, Eq. 3), which has the same structure, multipliers times a weighted average, with more terms.
- **nuScenes**: open-loop comparison with the human trajectory: L2 distance in metres and collision rate at 1, 2 and 3 s.

Speeds are measured on one RTX 3090 with batch size 1 and FP16 mixed precision, for the full forward pass from input tensors to trajectory, and only for methods with released code.

**NavSim-v1 (Table IV).** All use a ResNet-34 backbone. C+L = camera and LiDAR.

| Method (input, frames) | NC / DAC / TTC / Comf. / EP | PDMS | FPS |
|---|---|---|---|
| VADv2 (camera, 4) | 97.2 / 89.1 / 91.6 / 100 / 76.0 | 80.9 | 25 |
| Hydra-MDP (C+L, 4) | 97.9 / 91.7 / 92.9 / 100 / 77.6 | 83.0 | — |
| UniAD (camera, ≥2) | 97.8 / 91.9 / 92.9 / 100 / 78.8 | 83.4 | 3 |
| PARA-Drive (camera, 2) | 97.9 / 92.4 / 93.0 / 99.8 / 79.3 | 84.0 | — |
| Hydra-MDP++ (camera, 2) | 97.6 / 96.0 / 93.1 / 100 / 80.4 | 86.6 | — |
| Transfuser (C+L, 1) | 97.7 / 92.8 / 92.8 / 100 / 79.2 | 84.0 | 60 |
| GoalFlow (C+L, 1) | 98.3 / 93.8 / 94.3 / 100 / 79.8 | 85.7 | — |
| DiffusionDrive (C+L, 1) | 98.2 / 96.2 / 94.7 / 100 / 82.2 | **88.1** | 45 |
| **PRIX** (camera, 1) | 98.1 / **96.3** / 94.1 / 100 / **82.3** | 87.8 | 57 |

**NavSim-v2 (Table V).** All camera-only. The columns are the benchmark's sub-scores: NC, DAC, driving-direction compliance (DDC), traffic-light compliance (TL), EP, TTC, lane keeping (LK), history comfort (HC) and extended comfort (EC). The paper does not expand these abbreviations; the names are the benchmark's.

| Method | NC / DAC / DDC / TL | EP / TTC / LK / HC / EC | EPDMS |
|---|---|---|---|
| Human agent | 100 / 100 / 99.8 / 100 | 87.4 / 100 / 100 / 98.1 / 90.1 | 90.3 |
| Ego-status MLP | 93.1 / 77.9 / 92.7 / 99.6 | 86.0 / 91.5 / 89.4 / 98.3 / 85.4 | 64.0 |
| Transfuser | 96.9 / 89.9 / 97.8 / 99.7 | 87.1 / 95.4 / 92.7 / 98.3 / 87.2 | 76.7 |
| HydraMDP++ | 97.2 / 97.5 / 99.4 / 99.6 | 83.1 / 96.5 / 94.4 / 98.2 / 70.9 | 81.4 |
| DriveSuprim | 97.5 / 96.5 / 99.4 / 99.6 | 88.4 / 96.6 / 95.5 / 98.3 / 77.0 | 83.1 |
| **PRIX** | 98.0 / 95.6 / 99.5 / 99.8 | 87.4 / 97.2 / 97.1 / 98.3 / 87.6 | **84.2** |

**nuScenes (Table VI).** Camera-only methods.

| Method (backbone) | L2 m (1 s / 2 s / 3 s / avg) | Collision % (1 s / 2 s / 3 s / avg) | FPS |
|---|---|---|---|
| ST-P3 (EffNet-b4) | 1.33 / 2.11 / 2.90 / 2.11 | 0.23 / 0.62 / 1.27 / 0.71 | 1.6 |
| UniAD (ResNet-101) | 0.45 / 0.70 / 1.04 / 0.73 | 0.62 / 0.58 / 0.63 / 0.61 | 1.8 |
| OccNet (ResNet-50) | 1.29 / 2.13 / 2.99 / 2.14 | 0.21 / 0.59 / 1.37 / 0.72 | 2.6 |
| VAD (ResNet-50) | 0.41 / 0.70 / 1.05 / 0.72 | 0.07 / 0.17 / 0.41 / 0.22 | 4.5 |
| SparseDrive (ResNet-50) | 0.29 / 0.58 / 0.96 / 0.61 | 0.01 / 0.05 / 0.18 / 0.08 | 9.0 |
| DiffusionDrive, re-run by the authors (ResNet-50) | 0.31 / 0.62 / 1.03 / 0.65 | 0.03 / 0.06 / 0.19 / 0.09 | 8.2 |
| **PRIX** (ResNet-50) | **0.26 / 0.53 / 0.93 / 0.57** | **0.00 / 0.04 / 0.18 / 0.07** | **11.2** |

**Swapping the planning head (Table VIII)**, NavSim-v1, ResNet-34.

| Planning head | PDMS | Parameters | FPS |
|---|---|---|---|
| Diffusion (default) | 87.8 | 37M | 57.0 |
| LSTM | 86.7 | 34M | 63.4 |
| Transformer | 85.4 | 35M | 62.8 |
| MLP | 85.1 | 33M | 65.3 |

How to read these numbers:

- **On NavSim-v1 PRIX is second, not first.** DiffusionDrive, which also uses LiDAR, is 0.3 PDMS ahead. PRIX is the best camera-only row, is 12 FPS faster than DiffusionDrive, and is 3 FPS behind Transfuser while scoring 3.8 points more. Its edge on individual metrics is thin: DAC 96.3 vs 96.2, EP 82.3 vs 82.2.
- **Where the points come from.** Auxiliary losses: +17.4 (70.4 → 87.8). CaRT: +11.4 (76.4 → 87.8). Diffusion head over a plain MLP: +2.7 (85.1 → 87.8). An MLP head on PRIX features (85.1) already beats camera + LiDAR Transfuser (84.0). This is the paper's strongest evidence that the encoder is what matters.
- **The diffusion head is the slowest head**, as the paper itself says: the MLP variant runs at 65.3 FPS against 57.0.
- **On NavSim-v2 PRIX leads on the total (84.2 vs 83.1 for DriveSuprim) but not on every column**: its DAC (95.6) is below HydraMDP++ (97.5) and DriveSuprim (96.5). Its largest margin over those two is extended comfort (87.6 vs 70.9 and 77.0); Transfuser is close on that column (87.2) but far behind in total. Only three learned baselines are compared; the paper notes that the benchmark is recent.
- **nuScenes speed is much lower: 11.2 FPS** with a ResNet-50, against 57 on NavSim. The paper states the RTX 3090 set-up for Table IV only. PRIX is still the fastest in that table.
- **The DiffusionDrive row on nuScenes is the authors' own re-run.** A footnote says they and others could not reproduce the published numbers, cites two GitHub issues, and adds that PRIX still outperforms the published ones.
- **Open-loop L2 on nuScenes says little about driving quality.** It measures closeness to one human trajectory, and panel (b) of Figure 6 is the paper's own example of a plan that deviates from the human and is arguably better.

![Figure 6, panels (c) to (e). The same curve scene in clear weather (left), rain (middle) and snow (right), each with the red and green paths drawn. The two paths stay close in clear weather and rain and separate somewhat more in snow. (From the paper.)](fig8.jpg)

The paper says PRIX gets top ranks "even with adverse weather" and points to these panels. Note that all three show the identical scene with the identical cars, so the rain and snow look like synthetic image effects (our observation; the paper does not say). There are no weather-specific numbers.

## Limitations

What the authors say:

- **Camera-only means fragile sensing.** The model is "vulnerable to adverse weather, occlusions, and sensor failure or decalibration".
- **It does not transfer between sensor set-ups** and "would have to be retrain[ed] for each". This follows directly from Step 4: the camera geometry lives in the weights.
- Proposed remedies are self-supervised pre-training of the backbone and adding control-based or rule-based safety layers.

What we notice:

- **"No BEV" still needs BEV-style labels.** The model drops the geometric projection, not the top-down supervision. Without the semantic-map and box losses it scores 70.4. So training needs an HD map and 3D boxes for every scene, for the exact camera rig in use.
- **Most of the planning head is not new.** The anchored two-step diffusion is DiffusionDrive's. The contribution is the encoder, and the "more steps is worse" curve suggests the diffusion part does little beyond refining an anchor (our reading).
- **One frame only.** Other vehicles' velocities cannot be observed from a single image; the model gets only the ego car's own velocity and acceleration. The paper presents single-frame input as a strength and does not test what a second frame would add.
- **No closed-loop driving.** NavSim-v1 is a non-reactive 4 s simulation, nuScenes is open-loop, and there is no test on a vehicle. The 57 FPS is on a desktop RTX 3090 with FP16, not on an embedded computer.
- **The method description has gaps.** Number of cameras, input resolution, feature-map sizes, number of anchors, loss weights and how the final trajectory is chosen among denoised anchors are all missing. CaRT concatenates features, which changes channel counts, and shares one attention block across stages with different channel counts; how these are reconciled is not described.
- **A small inconsistency.** Section III-C says the network is trained to predict the noise ε; Section III-E says the planning loss is an L1 distance between predicted and ground-truth waypoints. The paper does not connect the two. Section IV-B also refers to Figure 1 for qualitative examples, which are in Figure 6.
- **The weather claim is qualitative**, as noted above.

## Questions you might have

**Q. With no camera calibration and no depth, how can the network output waypoints in metres?**
Because the camera rig never changes. A given pixel region always looks at the same direction relative to the car, and a learned index embedding tells the network which view and position each token came from. The mapping from image position to road position is then learned from the supervision: semantic maps, boxes and trajectories that are all given in the ego frame. It is memorised geometry, which is why the authors say the model must be retrained for another sensor set-up.

**Q. So is it really "BEV-free"?**
It has no *geometric* BEV: no depth prediction, no lifting, no use of intrinsics or extrinsics. But it does build a 2D "planner grid" that is supervised to behave like an ego-centred map. Our reading is that the fair summary is "learned BEV without projection", and that the saving is the cost of the projection step, not the need for map-like labels.

**Q. How is CaRT different from SE, CBAM or Transfuser's transformers?**
SE and CBAM, which the paper cites as inspiration, re-weight channels (and coarse spatial positions) using pooled statistics of the feature map. CaRT runs full self-attention over the tokens, so each location can draw on any other location, and shares one block across all four stages. Transfuser also places transformers between backbone stages, but there they exchange information between a camera branch and a LiDAR branch; CaRT applies the same placement within a single camera branch (our comparison, not the paper's).

**Q. Why does adding diffusion steps make the result worse?**
The paper attributes it to over-smoothing. Our reading: the starting point is already a good anchor, so there is little noise to remove, and each additional step is another chance to drift toward an averaged trajectory. This matches DiffusionDrive's design, where the diffusion is deliberately truncated. It also means the head behaves more like "pick an anchor and regress a correction" than like a full generative model.

**Q. If an MLP head gets 85.1, why keep the diffusion head?**
For the last 2.7 points, at a cost of 8 FPS and 4M parameters. The paper leaves the choice to the user: "for applications requiring higher speed, the diffusion head can be swapped for much faster alternatives". The LSTM head (86.7 at 63.4 FPS) is the middle option.

**Q. Would I get 57 FPS on a car?**
Not necessarily. The figure is for one RTX 3090, batch size 1, FP16, ResNet-34, on NavSim inputs. With a ResNet-50 on nuScenes the paper reports 11.2 FPS. Nothing is measured on embedded hardware.

**Q. What do I need to train it?**
The paper used eight A100 GPUs with batch size 64 each for 100 epochs. The data must contain, for a fixed camera rig, human trajectories, 3D boxes of traffic participants and semantic maps of drivable area and lanes. Code is promised "upon publication"; the planning head is available in the DiffusionDrive code base.

## Practical lens

**Where it fits a parking stack.** PRIX is the opposite end of the design space from sampling-based parking planners: pixels in, trajectory out, no explicit map and no search. Two of its lessons carry over anyway. First, the anchored diffusion head is a close cousin of learned sampling. Anchors are a learned set of "where good trajectories usually lie", and the network refines around them, which is what the IROS 2023 committed-trajectory planner and LA3T\* do with a learned sampling distribution and a classical planner as the refiner. The difference is who refines: here a network with no collision check, there a sampling-based planner that keeps its guarantees. Second, the ablations say that a learning-based planner is only as good as the geometric supervision behind its features (+17.4 PDMS from auxiliary tasks against +2.7 from the choice of head). That is an argument for keeping explicit geometry in the loop, which a search-based parking stack does by construction.

**What would break on a real car.**

- **The camera rig.** The geometry is baked into the weights. AVM fisheye cameras have a completely different, strongly distorted geometry; the model would need retraining with labels recorded on that rig. Decalibration, which the authors list as a weakness, would degrade it silently, because nothing in the model can detect it.
- **Parking.** The output is 8 waypoints at 0.5 s spacing over 4 s. That is too coarse for a multi-point manoeuvre in a narrow slot, has no gear changes and no curvature continuity, and NavSim contains no parking data to learn from.
- **Labels.** Training needs 3D boxes and a semantic map of the drivable area for every scene. In an indoor garage those would have to be produced by hand.
- **Safety.** There is no feasibility or collision guarantee on the output. The authors themselves suggest a control-based or rule-based layer.
- **Compute for training.** Eight A100s for 100 epochs is beyond a quick lab experiment.

**What you could try in a week.** Test the anchor idea on a sampling-based parking planner without any camera network. Collect a few thousand solution paths from TargetTree-RRT\* in simulated parking scenes, cluster them with K-means into an anchor vocabulary, and measure two things: how close the nearest anchor is to the final solution, and how much planning time is saved when the nearest anchors are added to the tree as initial samples. If a small vocabulary already covers most solutions, an anchor-plus-refinement sampler is worth building.

**Paper opportunity.** An image-conditioned anchored sampler inside a sampling-based parking planner. A light CaRT-style encoder on AVM images scores and refines a small set of anchor paths in two denoising steps; the planner then verifies them, repairs them with continuous-curvature connections, and falls back to uniform sampling when the network's confidence is low, in the spirit of LA3T\*'s adaptive biasing ratio. A second, smaller topic sits on the SLAM side: measuring how fast a calibration-free planner like this one degrades under extrinsic drift and AVM distortion, which is the kind of error that weighted-GICP AVM SLAM (Sensors 2023) addressed for localization.

## Key terms

- **End-to-end driving**: one network trained to map sensor data directly to the ego trajectory.
- **BEV (bird's-eye view)**: a top-down feature grid around the car; usually built by projecting camera features with depth and calibration.
- **CaRT (Context-aware Recalibration Transformer)**: PRIX's module; shared self-attention after each ResNet stage, concatenated back into the backbone.
- **Token memory / planner grid**: the flattened global features plus an ego-status token / the 2D grid obtained by folding that memory and merging it with local features.
- **Anchor**: a prototype trajectory obtained by K-means over training trajectories; the starting point of the diffusion head.
- **Truncated (anchored) diffusion**: denoising that starts from noisy anchors instead of pure noise, so very few steps are needed.
- **PDMS / EPDMS**: NavSim's rule-based driving scores (v1 / v2): collision and drivable-area multipliers times a weighted average of progress, time-to-collision and comfort terms.
- **Auxiliary task**: an extra training loss (here detection and semantic map) whose output is not used at run time but shapes the features.
