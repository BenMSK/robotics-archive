> **TL;DR** CAMPD is a diffusion model that generates whole robot-arm trajectories conditioned on a plain list of obstacles (sphere centers and radii, box poses and sizes) instead of camera images. An attention layer lets it take any number of obstacles, so one model works in scenes it never saw. It draws 100 trajectories in 0.066 s. On the MπNet benchmark, with 64 samples, it solves 96–98% of the tasks in about 15–60 ms, faster than the GPU planner cuRobo.

| At a glance | |
|---|---|
| **Task** | Collision-free joint-space motion planning for a 7-DoF arm in scenes the model has not seen |
| **Input → output** | Start and goal joint configurations + a list of obstacle primitives (any number) → a batch of smooth joint trajectories, of which the best feasible one is used |
| **Core idea** | One token per obstacle, read by the trajectory U-Net through cross-attention; train with the obstacle list sometimes hidden so classifier-free guidance can be used at run time |
| **Tested on** | Franka Panda in simulation: random-sphere scenes (1,000 and 600 unseen scenes) and the MπNet test set; NVIDIA RTX 4090 |
| **Headline result** | 100 trajectories in 0.066 s with 97.5% success (classical planner 86.6% in 16.49 s); on MπNet 98.3% at batch 64 vs cuRobo 93.8% |
| **Code** | Public: https://meco-group.github.io/campd |

## Why this paper

A learned committed-trajectory planner (IROS 2023) learned *where good trajectories lie* and let a sampling-based planner sample from there. CAMPD (Context-Aware Motion Planning Diffusion) goes one step further: it learns the distribution of whole trajectories and samples complete ones directly.

Two things make it worth reading for a parking or AVP stack. First, its input is an **object list**, which is what a parking stack already has after perception: parked cars as boxes, pillars as circles, a slot pose. No image encoder is involved. Second, the paper shows the gap honestly. Even in open scenes, 17–32% of its samples are infeasible, which is the reason learned-sampling designs keep a planner in the loop in the first place.

The method is also small enough to hold in your head: a noise-prediction loss, two tiny encoders, one attention block and a three-term guidance formula. This post goes through each.

## Before you read

- **Planning as sampling.** Instead of searching, train a generative model on many solved planning problems. At run time, draw a batch of trajectories from the model and keep a good one. The paper calls this "planning as inference".
- **Diffusion model (DDPM).** In training, noise is added to a real trajectory and a network learns to predict that noise. To generate, start from pure Gaussian noise and repeatedly subtract the predicted noise (the "reverse process"). The plain DDPM sampler uses as many steps as training did. Solvers such as DPM-Solver++ get a similar result in a few steps.
- **Diffusion step t.** A counter from 1 (almost clean) to T (pure noise). Each step has a fixed amount of noise, set by a schedule. The network is told t, so it knows how noisy its input is.
- **1D U-Net.** A convolutional network that reads the trajectory along its time axis, squeezes it to a short coarse summary (encoder) and expands it back (decoder), with skip connections between matching levels.
- **Attention over a set.** An attention layer takes a list of tokens of any length and in any order. That is exactly what a scene with "some number of obstacles" needs.
- **Classifier-free guidance.** Train one network with and without the condition. At run time, compute both predictions and push the result further in the direction "with condition minus without". A weight w sets how hard to push.

## The problem

| Approach | How it handles the environment | Where it fails |
|---|---|---|
| Sampling-based (RRT-Connect) | Collision checks during search | Non-smooth paths, scales badly with dimension |
| Optimization-based (Fatrop, cuRobo) | Constraints in the solver | Local minima, sensitive to the initial guess |
| Diffuser | Baked into the weights | One model per environment |
| MPD, EDMP | Cost-function gradients at inference | The network never sees obstacles. Costs need tuning and add compute |
| SceneDiffuser, DiffusionSeeder | Point clouds or depth images as input | Tied to a sensor, heavier encoder |
| Decision Diffuser | Conditioning vector | Fixed number of context elements |

The goal follows from the table: one model that generalizes to new scenes, accepts any number of obstacles, and does not depend on a particular sensor. The authors' argument is that when a simple description of the scene is available, with exact object sizes and positions, feeding raw sensor data only adds complexity. An abstract description also leaves open how it is obtained: from a camera, a LiDAR, a CAD model or a simulator.

## Key idea

Treat each obstacle as a **token**, the way a text-to-image model treats each word of the prompt, and let the trajectory network read the tokens through **cross-attention**. During training, sometimes hide the obstacle list, so that at run time **classifier-free guidance** can push samples away from "obstacle-blind" trajectories and toward "obstacle-aware" ones.

**An analogy.** Think of a sketch artist who has studied 100,000 solved puzzles. You read out the furniture in a room, "a box here, a sphere there", and the artist quickly draws many plausible arm motions on separate sheets. You never show a photo. Some sketches will clip a corner, so you still check them and keep the best one.

| | MPD (before) | CAMPD |
|---|---|---|
| What the network knows about obstacles | Nothing | A token per obstacle |
| Collision avoidance comes from | Hand-tuned cost gradients at every step | The learned model plus guidance |
| Time for 100 trajectories | 3.165 s | 0.066 s |
| New scene | Works, but slowly | Works |

## How it works

```flow
1. Describe the scene | A list of obstacles: each sphere as [x, y, z, r], each box as position, size and quaternion.
2. Encode obstacles and time | A small MLP per obstacle type turns every obstacle into one 64-dimensional token; the diffusion step gets its own 64-dimensional vector.
3. Predict the noise | A 1D U-Net reads the noisy trajectory; an attention block in its middle looks up the obstacle tokens.
4. Train with context dropout | Noise expert trajectories, hide the obstacle list 33% of the time, and regress the noise with an MSE loss.
5. Denoise with guidance | Start from noise; 25 DDPM steps or 3 DPM-Solver++ steps, each mixing a prediction with and one without the tokens; start and goal are written back every step.
6. Smooth | A Gaussian filter (σ = 2, window 7) reduces jerk.
7. Check and choose | Collision-check the batch and keep the best feasible trajectory.
```

![Figure 1. The whole method. Top (training): a trajectory from the dataset is noised, the context is encoded (and randomly dropped), and the U-Net with attention predicts the noise. Bottom (inference): the orange box is one reverse-diffusion step, where the U-Net runs twice and the two predictions are mixed. The two halves are enlarged in Steps 4 and 5. (From the paper.)](fig1.jpg)

Two definitions first.

**Trajectory.** A sequence of H joint configurations, τ = (q₀, …, q_{H−1}), each with d_q numbers (7 for this arm). The model works on the whole d_q × H array at once.

**Context.** The context C is a set of obstacle descriptions c_{k,l}: instance l of type k. Each type can have any number of instances. The start q₀ and goal q_{H−1} are *not* part of the context; they are handled separately (Step 5).

### Step 1: Describe the scene

**In:** whatever knows the scene. **Out:** a list of short vectors, one per obstacle.

| Type | Vector | Length |
|---|---|---|
| Sphere (sphere experiments) | x, y, z, radius | 4 |
| Cuboid (MπNet) | x, y, z, width, height, depth, quaternion | 10 |
| Cylinder (MπNet) | x, y, z, radius, height, quaternion | 9 |

In the sphere experiments a scene holds between 1 and 10 spheres. In MπNet the obstacles are cuboids and cylinders that form shelves, tables and similar furniture, and the list comes with the task description. (For the second MπNet type, the paper's text writes "spheres" next to a vector with a radius, a height and a quaternion; elsewhere it says cylinders, which is what that vector describes.)

Why this format: it is independent of the sensor, and it is tiny. Ten spheres are 40 numbers.

### Step 2: Encode obstacles and time

**In:** the obstacle vectors and the diffusion step t. **Out:** one 64-dimensional vector per obstacle, plus one for t.

```
z_c{k,l} = MLP_k( c_{k,l} )          one MLP per obstacle type
z_t      = MLP_t( PE(t) )            sinusoidal encoding of t, then an MLP
```

Each obstacle type has its own MLP with a single hidden layer, because a sphere vector and a cuboid vector have different lengths and meanings. Every instance of a type goes through the same MLP. Three spheres give three tokens, ten spheres give ten. PE is the sinusoidal positional encoding from the Transformer: it turns the integer t into a vector of sines and cosines, which an MLP then maps to the latent size d_z = 64.

![Figure 2. The context encoder. Each context type (dashed box) has its own small network, FC → Mish → FC, and every instance of that type is mapped to one vector. The outputs are collected as the "encoded context". (From the paper.)](fig5.jpg)

In Figure 2, read each dashed box as "all spheres" or "all cuboids": the stacked sheets on the left are the instances, and each comes out on the right as one sheet of the encoded context.

### Step 3: Predict the noise

**In:** a noisy trajectory τ_t, the obstacle tokens and z_t. **Out:** an estimate of the noise that was added, with the same shape as the trajectory.

The convolutional encoder and decoder follow Diffuser and are conditioned on z_t. The U-Net has depth 4. Between encoder and decoder, where the trajectory has been compressed to coarse feature maps, sits the new part.

![Figure 3. The attention block between the U-Net encoder and decoder. Left column: the feature maps pass through group norm (GN) and a 1D convolution, then self-attention, where query, value and key (q, v, k) all come from the features. Right column: a second attention takes its query from the features but its values and keys from the encoded context z_C and the time embedding z_t (top right); a feed-forward part (GeGLU, FC) and a 1D convolution follow. The ⊕ symbols are residual additions. (From the paper.)](fig3.jpg)

Follow Figure 3 from top left to bottom right.

- **Self-attention** over the trajectory's feature maps, so distant parts of the trajectory can coordinate (if the elbow swings wide early, the wrist has to compensate later).
- **Cross-attention**: the trajectory features are the query; the obstacle tokens *and* the time embedding are the keys and values. In plain words, each part of the trajectory asks "which obstacles matter for me?" and receives a weighted mix of the obstacle tokens.
- A **feed-forward** layer, with residual connections around everything. Because of the residual path, a block that finds nothing useful in the context can pass the features through unchanged.

The attention uses 4 heads. Because attention accepts a list of any length, the same weights serve a scene with one obstacle and a scene with ten. When the context is empty (the unconditional mode of Step 4), the time embedding is the only thing left to attend to (our reading of Algorithm 2).

### Step 4: Train with context dropout

![Figure 1, top half, enlarged. From the left: a trajectory τ₀ is taken from the dataset and noised with the formula in the box, while its start q₀ and goal q_{H−1} are copied in unchanged (white ends of the grey bar τ_t). The context goes through the Context Encoder only "if d = 0", that is, when the dropout coin says keep. The U-Net (dashed box) outputs ε_θ, which is compared with the true noise ε by an MSE loss. The yellow boxes list what is drawn at random: the step t, the noise ε and the dropout flag d. (From the paper.)](fig6.jpg)

The loss is standard DDPM noise prediction:

```
L(θ) = E [ ‖ ε − ε_θ(τ_t, C, t) ‖² ]
```

ε is the noise that was really added, ε_θ is the network's guess, and the expectation runs over trajectories, contexts, steps and noise draws. In words: make the network good at telling which part of its input is noise.

One training iteration (Algorithm 1 in the paper):

1. Sample a batch of (trajectory, context) pairs from the dataset.
2. For each pair, flip a coin with probability p_d = 0.33. On heads, replace the context by the empty set.
3. Draw a step t uniformly from 1 to T_train = 25 and a noise array ε.
4. Noise the trajectory: `τ_t = √ᾱ_t · τ₀ + √(1 − ᾱ_t) · ε`.
5. Overwrite the first and last entries of τ_t with the clean start and goal, and set the target noise there to zero.
6. Compute the MSE loss and take a gradient step.

In line 4, ᾱ_t is a number between 0 and 1 fixed by the noise schedule: close to 1 at t = 1 (almost no noise) and close to 0 at t = T (almost only noise). A numeric example with toy numbers: a joint angle of 1.0 rad, ᾱ_t = 0.5 and ε = −0.4 give τ_t = 0.707 × 1.0 + 0.707 × (−0.4) = 0.42. The network sees 0.42 and should answer −0.4. The paper does not give its schedule values.

Why each trick is there:

- **Context dropout (line 2)** makes one network learn both the obstacle-aware model and the obstacle-blind model. Guidance at run time needs both.
- **Clean endpoints (line 5)** are how the model is conditioned on start and goal. It always sees a sequence whose first and last entries are exact, and learns to fill in a trajectory that connects them.

Settings: batch size 128, learning rate 1×10⁻⁴. The same architecture and hyperparameters are used for all experiments unless stated otherwise.

**Training data.** The model imitates a classical planner.

| Experiment | Trajectories | Scenes | Produced by |
|---|---|---|---|
| Random spheres | 113,469 | 2,400 | RRT-Connect, then the optimizer Fatrop |
| MπNet | 1,000,000 | 200,000 | cuRobo |

RRT-Connect finds a feasible but jagged path; Fatrop, an optimal-control solver, turns it into a smooth, locally optimal one. The MπNet training scenes are drawn from the same distribution as the test set.

### Step 5: Denoise with guidance

![Figure 1, bottom half, enlarged. Left: the starting sample τ_T is pure Gaussian noise (grey texture). Inside the orange box (one reverse-diffusion step): the upper U-Net gets the encoded context, the lower one does not; the two noise predictions are multiplied by (1 + w) and (−w), added (⊕), and passed to "Compute τ_{t−1}", which depends on the sampler. The white ends of the bars τ_t and τ_{t−1} are the start and goal, written in at every step. Right: after the last step a Gaussian filter gives the final trajectory. (From the paper.)](fig7.jpg)

Inference (Algorithm 2 in the paper):

1. Draw τ_T from a standard Gaussian, for the whole batch at once.
2. Write the start and goal into the first and last entries.
3. Encode the obstacles once.
4. For t = T_inf down to 1: predict the noise twice, combine the predictions with guidance, take one denoising step, and write start and goal in again.
5. Apply the Gaussian filter.

**Guidance.** At every step the noise is predicted twice and combined:

```
ε′ = (1 + w) · ε_θ(τ_t, C, t) − w · ε_θ(τ_t, {}, t)
```

It helps to rewrite it as `ε′ = ε(C) + w · (ε(C) − ε({}))`. In words: take the obstacle-aware prediction and add w times its difference from the obstacle-blind one. With w = 0 this is the plain conditional model. The paper tests w = 1, 1.5, 2 and 5.

The paper notes what the obstacle-blind model produces: roughly a straight line in joint space, because that minimizes the mean squared error when the training trajectories are spread evenly over the joint space. So guidance pushes samples away from the straight line and around the obstacles.

**The denoising step.** For the DDPM sampler, the mean of the next, less noisy trajectory is

```
μ_θ = (1/√α_t) · ( τ_t − (β_t / √(1 − ᾱ_t)) · ε′ )
```

where β_t is the noise added at step t, α_t = 1 − β_t, and ᾱ_t is the product of all α up to t. In words: subtract a scaled copy of the predicted noise, then rescale. DDPM adds a little fresh noise after each step (except the last), which is one reason different samples in a batch end up on different routes.

**Samplers.** With DDPM, T_inf = T_train = 25 steps. With DPM-Solver++, a higher-order solver of the same process, T_inf = 3. The paper also mentions DDIM as an option but reports no numbers for it.

**Start and goal.** Writing the two endpoints into the sequence at every step is known as inpainting. The model was trained with clean endpoints, so it treats them as given and connects them.

### Step 6: Smooth

The finished trajectory is passed through a Gaussian filter with standard deviation σ = 2 and window size 7 to reduce jerk (the rate of change of acceleration). A filter of this kind replaces every waypoint by a weighted average of itself and its three neighbours on each side. For a standard normalized Gaussian kernel with these settings the weights are about 0.22 for the waypoint itself and 0.19, 0.13 and 0.07 for the neighbours at distance 1, 2 and 3 (our calculation; the paper gives only σ and the window).

### Step 7: Check and choose

The model gives no guarantee, so each sample is checked for collisions and joint limits. The paper's sphere experiments report the "best" trajectory of the batch by smoothness. A sample that fails the check is simply discarded; with 100 or 64 samples in a batch, there is usually one that passes.

For MπNet there is one extra step before everything else. A task specifies a target *end-effector pose*, while CAMPD needs a goal *joint configuration*. The inverse-kinematics (IK) solver of cuRobo converts the pose into a batch of feasible joint goals. Its time is the "7+" or "8+" in the plan times below.

## Worked example

**Part 1. What the guidance weight does.** Toy numbers for illustration, not from the paper. Look at one coordinate of one waypoint at one denoising step.

| | Predicted noise |
|---|---|
| Without obstacles, ε(τ, ∅) | 0.20 |
| With obstacles, ε(τ, C) | 0.50 |
| Guided, w = 1 | 2 × 0.50 − 1 × 0.20 = 0.80 |
| Guided, w = 2 | 3 × 0.50 − 2 × 0.20 = 1.10 |
| Guided, w = 5 | 6 × 0.50 − 5 × 0.20 = 2.00 |

The obstacles moved the prediction by 0.30. With w = 1 that shift is doubled, with w = 5 it is six times larger. A moderate w makes the model take obstacles more seriously. A large w extrapolates far beyond anything the network was trained to output, which is why the paper's w = 5 results get worse.

**Part 2. One scene from the paper.** Figure 4 shows an unseen scene with spheres.

![Figure 4. Three different solutions generated by CAMPD for one unseen scene. Blue spheres are obstacles, the white arm is the start, the purple arm is the goal, and the yellow line is the path of the end-effector. Left and middle: two samples that take different routes. Right: the best trajectory in a batch of 100. (From the paper.)](fig2.jpg)

Compare the yellow lines in the three panels: in the middle panel the end-effector swings high over the large sphere, in the left panel it stays low, and the right panel is the one picked as the best of the batch. Same start, same goal, same obstacles, different noise draw.

| Step | What happens | Number from the paper |
|---|---|---|
| Input | Start and goal joint angles and a list of 1–10 spheres | 4 numbers per sphere |
| Encoding | Each sphere becomes one token | 64 numbers per token |
| Sampling | 100 trajectories are denoised in parallel with DDPM | 25 steps, 0.066 s in total |
| Feasibility | Each sample is checked for collisions and joint limits | 79.4% pass on average (w = 1) |
| Modes | The surviving samples pass the spheres on different sides | Yellow lines in Figure 4 |
| Choice | The best feasible sample is executed | At least one exists in 97.5% of scenes |

Dividing 0.066 s by 25 steps gives about 2.6 ms per denoising step for the batch of 100, including both U-Net passes (our arithmetic).

The same scene given to the classical pipeline that produced the training data (RRT-Connect, then Fatrop) takes 16.49 s for 100 trajectories, even assuming ideal CPU parallelism.

## Results

All experiments use a 7-DoF Franka Emika Panda in simulation, on an NVIDIA RTX 4090.

The metrics of the sphere experiments (Table I):

- **T**: time to generate one batch of 100 trajectories.
- **S (success)**: whether at least one feasible trajectory exists in the batch.
- **FTR (feasible trajectories rate)**: share of samples that are collision-free and within joint limits.
- **BSD (best smoothness difference)**: relative smoothness gap between CAMPD's best trajectory and the baseline's. Positive means CAMPD is less smooth; negative means smoother.
- **Var**: how spread out the samples are (sum of the variances of the joint configurations along the trajectory). Higher means more diverse.

All values are mean ± standard deviation over the test scenes.

**Experiment 1: random spheres** (1,000 unseen scenes, DDPM sampler). The baseline is the hybrid planner that produced the training data.

| Method | T (s) | S % | FTR % |
|---|---|---|---|
| RRT-Connect + Fatrop | 16.49 ± 14.70 | 86.6 ± 34.1 | n/a |
| CAMPD, w = 1 | 0.066 | 97.5 ± 15.6 | 79.4 ± 31.0 |
| CAMPD, w = 1.5 | 0.066 | 97.4 ± 15.9 | 82.3 ± 30.4 |
| CAMPD, w = 2 | 0.066 | 97.0 ± 17.1 | 82.8 ± 30.7 |
| CAMPD, w = 5 | 0.066 | 97.0 ± 17.1 | 67.9 ± 31.5 |

| Method | BSD % | Var |
|---|---|---|
| RRT-Connect + Fatrop | n/a | 0.5 ± 1.4 |
| CAMPD, w = 1 | 2.2 ± 7.0 | 1.7 ± 3.3 |
| CAMPD, w = 1.5 | 3.9 ± 10.7 | 1.9 ± 3.7 |
| CAMPD, w = 2 | 5.0 ± 12.4 | 2.2 ± 4.5 |
| CAMPD, w = 5 | 9.7 ± 45.2 | 3.7 ± 8.3 |

**Experiment 2: partially fixed spheres, against MPD** (600 unseen scenes). Part of each scene is fixed; MPD saw that part during training, CAMPD's dataset did not contain it.

| Method | T (s) | S % | FTR % |
|---|---|---|---|
| MPD | 3.165 ± 0.8 | 80.7 ± 39.5 | 59.6 ± 43.4 |
| CAMPD, w = 1.5 | 0.066 | 90.7 ± 29.1 | 73.3 ± 37.5 |

| Method | BSD % | Var |
|---|---|---|
| MPD | n/a | 4.8 ± 6.8 |
| CAMPD, w = 1.5 | −36.0 ± 14.5 | 1.7 ± 3.1 |

**Experiment 3: MπNet test set** (Table II). Furniture-like scenes built from cuboids and cylinders. Baselines are cuRobo, a GPU trajectory optimizer, and DiffusionSeeder, which uses a diffusion model on depth images to seed cuRobo. Plan time for CAMPD is written as IK time + diffusion time.

![Figure 5. Three MπNet test problems solved by CAMPD: the arm reaches into and around blue shelf-like furniture, and the yellow line is the end-effector path. (From the paper.)](fig4.jpg)

| Batch 12 | Plan time | Success | Jerk (rad/s³) |
|---|---|---|---|
| cuRobo | 26 ms | 92.0% | 36.5 |
| DiffusionSeeder, 25 iterations | 15 ms | 85.1% | 108.8 |
| DiffusionSeeder, 50 iterations | 17 ms | 85.8% | 103.6 |
| CAMPD, DDPM, w = 1 | 7+20 ms | 90.7% | 26.1 |
| CAMPD, DPM-Solver++, w = 1 | 8+5 ms | 86.9% | 25.9 |
| CAMPD, DPM-Solver++, w = 2 | 8+5 ms | 87.6% | 29.1 |
| CAMPD, DPM-Solver++, w = 5 | 8+5 ms | 78.9% | 41.6 |

| Batch 64 | Plan time | Success | Jerk (rad/s³) |
|---|---|---|---|
| cuRobo | 111 ms | 93.8% | 62.2 |
| CAMPD, DDPM, w = 1 | 8+52 ms | **98.3%** | 37.1 |
| CAMPD, DPM-Solver++, w = 1 | 8+7 ms | 96.2% | 37.2 |
| CAMPD, DPM-Solver++, w = 2 | 8+7 ms | 97.2% | 42.0 |
| CAMPD, DPM-Solver++, w = 5 | 8+7 ms | 93.3% | 75.6 |

**Motion time and goal accuracy (Table II)**

| Method (batch) | Motion time (s) | Translation error (mm) | Quaternion error (°) |
|---|---|---|---|
| cuRobo (12) | 1.12 | 0.60 | 0.13 |
| DiffusionSeeder, 25 / 50 iterations (12) | 1.26 / 1.26 | 0.98 / 0.95 | 0.93 / 1.44 |
| CAMPD, DDPM (12) | 1.38 | 0.004 | 0.005 |
| CAMPD, DPM-Solver++, w = 1 / 2 / 5 (12) | 1.36 / 1.37 / 1.47 | 0.003 | 0.004 |
| cuRobo (64) | 1.01 | 0.87 | 0.16 |
| CAMPD, DDPM (64) | 1.13 | 0.003 | 0.004 |
| CAMPD, DPM-Solver++, w = 1 / 2 / 5 (64) | 1.14 / 1.14 / 1.22 | 0.003 | 0.004 |

How to read these numbers:

- **CAMPD beats the planner that made its training data** (97.5% vs 86.6%). The authors' explanation is that the model learns from many scenes at once and can reach solution modes that a single RRT-Connect run misses. They also say the hybrid planner is slow because RRT-Connect itself often fails.
- **Quality costs a little.** Its best trajectory is 2.2–9.7% less smooth than the hybrid planner's, and more so as w grows.
- **Guidance has a sweet spot.** From w = 1 to w = 2 the feasible share rises (79.4% → 82.8%). At w = 5 it falls to 67.9%, and on MπNet the jerk doubles (37.2 → 75.6 at batch 64) while success drops.
- **Guidance trades smoothness for spread.** As w goes from 1 to 5, BSD rises from 2.2% to 9.7% and Var from 1.7 to 3.7. Stronger guidance bends trajectories further from the straight line, which makes them both more varied and rougher.
- **The ± values are large.** An FTR of 79.4 ± 31.0 means the feasible share differs a lot from scene to scene: many scenes are near 100%, and some have only a few valid samples.
- **Against MPD**, CAMPD is 48 times faster with higher success, and its best trajectory is 36% smoother. This is despite MPD having seen the fixed part of the scenes in training. MPD's samples are more varied (variance 4.8 vs 1.7); the paper attributes this to MPD's optimization costs balancing each other.
- **More samples help.** On MπNet, going from 12 to 64 samples lifts success from 90.7% to 98.3%, above cuRobo's 93.8%, while still taking 60 ms against 111 ms. At batch 12 cuRobo still has the higher success rate (92.0% vs 90.7%).
- **DDPM vs DPM-Solver++.** Three solver steps cost 5–7 ms where 25 DDPM steps cost 20–52 ms. Success falls by 3.8 points at batch 12 (90.7% → 86.9%) and 2.1 points at batch 64 (98.3% → 96.2%); jerk is unchanged.
- **Goal accuracy is near-exact for CAMPD** (0.003–0.004 mm) and sub-millimetre for cuRobo. The reason, in our reading, is inpainting: CAMPD's last waypoint *is* the IK solution, so the only error left is that of the IK solver.
- **cuRobo's motions are the quickest to execute**: 1.01 s against 1.13 s at batch 64.
- **DiffusionSeeder's row is not like-for-like.** Its numbers are copied from its own paper, and it sees depth images where CAMPD gets exact obstacle poses. The authors exclude its distance-field computation time and call this the fairest comparison possible.

## Limitations

- **No collision guarantee.** In the sphere tests 17–32% of samples are infeasible, and the standard deviation across scenes is about 31 points, so some scenes have very few valid samples. "Success" only means one sample in the batch survived an external check, and in 2.5–3% of the sphere scenes none did.
- **Exact primitives are assumed.** Real sensors give point clouds, not spheres and boxes. The authors name fitting primitives from sensor data as an open problem.
- **Data-hungry.** One million trajectories for MπNet, drawn from the same distribution as the test set. How far it generalizes beyond that distribution is not tested. The authors add that the way training scenes are sampled strongly influences performance.
- **Simulation only, on a desktop GPU.** The authors flag the dependence on high-end GPU hardware themselves.
- **No explicit dynamics.** The paper calls its output dynamically feasible "without post-processing", yet feasibility comes from the training data plus a Gaussian smoothing filter, not from any constraint in the model. The feasibility check it reports covers collisions and joint limits.
- **No ablation of the architecture.** There is no comparison against a fixed-size context vector, against training without dropout, or without the Gaussian filter.
- **The obstacles are spaced out.** The sphere scenes are generated "such that there is sufficient free space between them for the robot to pass through". Narrow passages are not tested.
- **Small gaps in the write-up.** The trajectory length H and the noise schedule are not given, and the second MπNet primitive is called a sphere in one sentence and a cylinder in another. The batch time of the hybrid planner is 16.49 ± 14.73 s in the text and ± 14.70 in the table.

## Questions you might have

**Q. Why not feed a point cloud or an image, as other methods do?**
The authors argue that when exact object sizes and positions are available, a raw-sensor input only adds an encoder and a dependence on one sensor. A list of primitives is tiny and can come from any source. The cost is that someone has to produce the primitives; the paper lists that as an open problem for real scenes.

**Q. How can one network handle 1 obstacle and 10 obstacles?**
Every obstacle is encoded separately by the same small MLP, giving one token each. Cross-attention then computes, for each trajectory feature, a weighted sum over however many tokens there are. Nothing in the network has a size that depends on the number of obstacles. A weighted sum also does not care about the order of the list (our reading; the paper does not discuss order).

**Q. How can the model beat the planner that generated its training data?**
The comparison is per scene: does a batch of 100 contain a feasible trajectory? The hybrid planner fails in 13.4% of the test scenes, and the paper points to low RRT-Connect success rates as its weak spot. The diffusion model has seen solutions from 2,400 scenes and, in the authors' words, learns "a global distribution over feasible trajectories", so it can produce a solution type in a new scene that the planner would not have found there. Note that it only imitates the planner's *successful* runs.

**Q. Why does a large guidance weight hurt?**
Guidance multiplies the difference between two network outputs. At w = 5 the result is six times the conditional shift, a value the network never produced in training and the sampler was not designed for. Trajectories are pushed far from the straight line, which costs smoothness (BSD 9.7%, jerk 75.6) and eventually feasibility (FTR 67.9%).

**Q. Should I use DDPM or DPM-Solver++?**
It depends on the time budget. On MπNet with 64 samples, DPM-Solver++ takes 7 ms and reaches 96.2–97.2%; DDPM takes 52 ms and reaches 98.3%. The paper does not test DPM-Solver++ on the sphere scenes.

**Q. Is this a complete planner?**
No. It has no completeness or collision guarantee, needs an external collision checker to filter its samples, and needs an IK solver when the goal is given as an end-effector pose. It is a very fast proposal generator; the paper's success rates describe the generator plus the check.

**Q. What would I need to run it myself?**
The implementation is public. Beyond that: a classical planner to generate training data (113,469 trajectories for the sphere model, 1 million for MπNet), a GPU (the paper's timings are on an RTX 4090), and a collision checker. The paper does not report training time.

## Practical lens

**Where it fits a parking stack.** As a sampler in front of a sampling-based parking planner, which is the role of the network in learned-sampling planners: the network proposes and the sampling-based planner verifies and repairs. Two properties are attractive.

- **Multi-modality.** One batch can contain "reverse in from the left" and "forward in, then reverse" as separate modes, which a single-output predictor misses. LA3T\* (T-ASE 2025) already decides how much to trust learned samples from the network's confidence, and the feasible share of a CAMPD batch would be a natural confidence signal.
- **The input format.** Parked cars as oriented boxes [x, y, θ, length, width], pillars as circles and the slot as a pose, all in the slot frame. Cross-attention handles a varying number of parked cars. This is lighter than a bird's-eye-view image and does not tie the model to the AVM camera, whose images carry distortion.

**What would break on a real car.**

- **Narrow slots.** In open sphere scenes, generated with free space between obstacles, a fifth to a third of the samples are already infeasible. With 30 cm of clearance the valid share would be far lower. Used alone, the model would make narrow parking less reliable.
- **Kinematics.** A diffusion model trained on car paths outputs (x, y, θ) sequences that satisfy the car's kinematics only approximately. A Gaussian filter does not remove a sideways slip, and it would round off the cusps where the gear changes.
- **Primitive fitting.** On a car the obstacles come from AVM and LiDAR. Turning them into clean boxes and circles is a perception problem the paper leaves open.
- **Compute.** The timings are from an RTX 4090, not an onboard computer.

**What you could try in a week.** Generate a few thousand narrow-parking problems with random parked-car boxes, solve them with TargetTree-RRT\*, and train a small CAMPD-style 1D U-Net with box tokens (the implementation is public). Then use its samples as the learned sampling distribution in the planner and compare the time to the first solution against uniform sampling and against an existing learned-sampling network. Report the feasible share per scene as well, since the paper's ± 31 suggests it varies a lot.

**Paper opportunity.** Two angles. (1) Kinematically consistent diffusion for cars: generate controls (curvature and gear) and integrate them instead of generating poses, so every sample is drivable by construction. (2) Use the guidance weight w as a run-time knob tied to perception confidence: lower w when slot detection is uncertain, and let the planner explore more.

## Key terms

- **Diffusion model (DDPM)**: a generative model that learns to turn noise into data by reversing a gradual noising process.
- **Context**: the set of obstacle descriptions the model is conditioned on, one vector per obstacle.
- **Cross-attention**: a layer in which one set of features queries another set of tokens; here the trajectory queries the obstacles.
- **Classifier-free guidance**: mixing the conditional and unconditional predictions with a weight w to strengthen the effect of the condition.
- **Multi-modal**: producing several distinct solutions (passing left or right of an obstacle) instead of one average.
- **DPM-Solver++**: a fast sampler that needs only a few denoising steps (3 here).
- **Inpainting**: fixing some entries (here start and goal) at every denoising step so the output satisfies them exactly.
- **FTR (feasible trajectories rate)**: the share of generated samples that are collision-free and within joint limits.
