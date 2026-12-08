> **TL;DR** PRESTO plans arm motions through a cluttered shelf in two moves: a diffusion model draws four candidate trajectories, then a few iterations of trajectory optimization repair whatever still collides. The candidates are good for two reasons. The scene is described to the network as 1,025 yes/no answers ("is the robot in collision at this known configuration?"), not as a point cloud, and the network is trained with collision and smoothness costs on top of the usual diffusion loss. On the hardest level it reaches 90.6% success within 1 second, where Bi-RRT reaches 46.7%.

| At a glance | |
|---|---|
| **Task** | Find a collision-free joint-space trajectory for a Franka Panda arm between random start and goal configurations inside a 3-tier shelf with unseen objects |
| **Input → output** | Start configuration, goal configuration, 1,025 collision bits (one per key configuration) → a trajectory of joint waypoints |
| **Core idea** | Describe the scene in configuration space with key configurations, train the diffusion model with TrajOpt-style costs, and use its samples as seeds for trajectory optimization |
| **Tested on** | Simulation only: 4 difficulty levels × 180 problems, against Bi-RRT, TrajOpt (cuRobo), SceneDiffuser and Motion Planning Diffusion |
| **Headline result** | Level 4, 1-second budget: 90.6% success vs 46.7% for Bi-RRT; 90% success reached in 1.0 s vs 2.3 s |
| **Code** | Project page https://kiwi-sherbet.github.io/PRESTO (videos and extra material); the paper does not say whether code is released |

## Why this paper

Every learned planner has to answer one design question before anything else: *how do you show the scene to the network?* Most diffusion planners hand it a picture of the world, such as a point cloud or an occupancy grid. But planning does not happen in the world. It happens in **configuration space**, the space of joint angles (or, for a car, of poses x, y, θ). The network then has to learn by itself how an object on a shelf turns into a forbidden blob of joint angles, and that mapping is the hard part.

PRESTO takes a different route that is surprisingly simple. Keep a fixed list of robot configurations that mattered in past plans. For a new scene, check each one for collision and give the network the resulting string of 0s and 1s. The scene is now described directly in the space where the planning happens.

The paper is also a clean example of a pattern common in learned parking planners: **learning proposes, a classical planner disposes**. The network is not trusted to be collision-free. It only has to give trajectory optimization a starting point that is nearly right. For anyone who has seeded RRT\* with learned samples, the structure will feel familiar, and the paper's ablations say how much each ingredient is worth.

## Before you read

- **Configuration space (C-space).** A configuration q is the list of joint angles that fixes the robot's whole pose (the Panda arm has 7 joints; the paper just writes "d-dimensional"). C-space is the space of all q. Every obstacle in the room becomes a region of C-space, called a **C-space obstacle**: the set of joint angles at which some link touches it. A box on a shelf is a simple shape in the world but a twisted, hard-to-describe region in C-space.
- **Trajectory optimization (TrajOpt).** Start from a guess trajectory (often a straight line in joint space) and nudge its waypoints downhill on a cost: a penalty for being closer to obstacles than a safety margin, plus a penalty for long or jerky motion. It is fast, but it only finds the valley it starts in. A bad guess, such as a straight line through a shelf board, can leave it stuck in a colliding local optimum.
- **Bi-RRT (RRT-Connect).** A sampling-based planner that grows two random trees, one from the start and one from the goal, until they meet. It will find a path if one exists and you wait long enough, but in narrow passages most random samples are wasted, so it is slow.
- **A diffusion model at inference time.** Start with a trajectory made of pure Gaussian noise. A network repeatedly removes a little noise, N times, until a clean trajectory remains. Different noise gives different trajectories, so the model represents a *distribution* of plausible plans. **DDIM** is a sampler that takes fewer, larger denoising steps at inference than were used in training.
- **Conditioning.** Extra inputs (here the scene, the start and the goal) that tell the denoiser which problem it is solving. Without them the model can only produce "typical" trajectories for the training scenes.

## The problem

In a shelf full of objects, the free space between obstacles is a set of narrow passages in a 7-dimensional space. Each existing family of planners has a specific weakness there.

| Approach | How it works | Where it fails |
|---|---|---|
| Sampling-based (Bi-RRT, PRM) | Random samples build a tree or roadmap | Large search space, tiny solution volume: high computational cost in narrow passages |
| Optimization-based (CHOMP, TrajOpt) | Gradient descent from an initial guess | Sensitive to initialization; gets stuck in local optima and often finds no feasible path |
| Diffusion conditioned on the workspace (SceneDiffuser) | A point cloud of the scene conditions the denoiser | The model must learn the workspace → C-space mapping; in new, complex C-spaces the generated trajectories collide often |
| Unconditional diffusion + test-time guidance (Motion Planning Diffusion, MPD) | A scene-agnostic model is pushed by cost gradients during sampling | When the scene differs a lot from training, the learned distribution is simply in the wrong place |

The paper adds a second complaint about how diffusion planners are trained. The standard DDPM loss only asks the network to **reconstruct** the demonstration. It has no term that says "and do not touch the obstacle". A reconstruction that is off by one centimetre is a small loss but can be a collision.

## Key idea

Three pieces, numbered as in Figure 1.

1. **Describe the scene by collision checks at key configurations.** Pick K = 1,025 configurations from past solutions. For a new scene, the description is a binary vector ϕ with one bit per key configuration: 1 if the robot collides there, 0 if it is free.
2. **Train the diffusion model with planning costs.** Add a TrajOpt-style collision penalty and a smoothness penalty to the diffusion loss, so the model is told directly what a good plan is.
3. **Use the samples as seeds, not answers.** Draw a small batch, run a few iterations of trajectory optimization on all of them in parallel, and keep the best.

![Figure 1. The three parts of PRESTO. (1, blue) Key configurations q̄₁…q̄₆ are scattered in C-space; the ones inside the grey C-space obstacles are marked 1 (red), the free ones 0 (blue), giving the vector ϕ. (2, green) The training loss penalizes waypoints closer to an obstacle than d_safe with a hinge: zero beyond d_safe, growing linearly inside it. (3, orange) The sampled trajectory still has a few colliding waypoints (red); trajectory optimization pushes them out. (From the paper.)](fig1.jpg)

**An analogy.** A furniture mover has carried sofas up the same stairwell a hundred times. You could send him a photo of the stairwell as it looks today, and he would have to work out from the photo where the sofa fits. Or you could ask him a fixed checklist he already knows by heart: "sofa tilted on the first landing, blocked today? Sofa upright at the turn, blocked today?" The answers are already in the language of *sofa poses*, which is what he plans in. Key configurations are that checklist, and ϕ is today's answers.

| | Typical diffusion planner | PRESTO |
|---|---|---|
| Scene input | Point cloud or grid (workspace) | Collision bits at 1,025 key configurations (C-space) |
| Training loss | Reconstruct the demonstration | Reconstruction + collision hinge + smoothness |
| Collision avoidance at test time | Guidance gradients during sampling, or nothing | Trajectory optimization after sampling (guidance optional) |
| Output | The sample is the plan | Best of a small batch of optimized samples |

## How it works

```flow
1. Collect planning data | cuRobo solves 50,000 problems in 5,000 random shelf scenes.
2. Pick key configurations | 1,025 configurations are sampled from those solutions, kept apart from each other and kept only if they are sometimes free and sometimes blocked.
3. Encode the scene | Collision-check every key configuration in the new scene to get the bit vector ϕ.
4. Train the diffusion model | A Diffusion Transformer conditioned on ϕ, start and goal, trained with diffusion + collision + smoothness losses.
5. Sample seed trajectories | Denoise B = 4 noise trajectories for N = 64 DDIM steps, clamping the endpoints at every step.
6. Optimize and select | Run a fixed number of TrajOpt iterations on the batch in cuRobo and keep the trajectory with the fewest collisions.
```

![Figure 2, top half. Run-time pipeline. Left: the new scene is turned into ϕ by checking each key configuration (red arm poses collide, the blue one is free). Middle: a batch of B noisy trajectories is denoised step by step; the small dark squares are a 2D cartoon of C-space with obstacles in yellow-green. Right: the B candidates go through post-processing and one final trajectory τ_best comes out. (From the paper.)](fig2.jpg)

### Step 1: Collect planning data

The task is fixed: a Franka Panda arm in front of a 3-tier shelf. What changes from problem to problem is what stands on the shelf. The training domain has 5,000 environments; in each, 1–6 objects (cuboids, cylinders, spheres) are placed at random poses in each shelf slot. For each scene the authors sample collision-free start and goal joint positions and solve the problem with cuRobo, a GPU trajectory optimizer. This gives 50,000 environment–trajectory pairs. Each trajectory has T = 1,000 waypoints.

Two assumptions are stated openly. The **fixtures are the same** in every problem (same robot base, same shelf); only object shapes and locations vary. And the **geometry of each scene is known**, because exact collision checks are needed in Step 3.

### Step 2: Pick key configurations

This is done once, offline. Algorithm 1 in the paper is a rejection loop that runs until K configurations are collected:

```
repeat until the buffer holds K configurations:
    pick a random solved problem, then a random configuration q on its trajectory
    d_q = smallest C-space distance from q to the buffer
    d_x = smallest workspace distance (end-effector tip) from q to the buffer
    p_c = fraction of the M training scenes in which q collides
    keep q  if  d_q > d_q_min  and  d_x > d_x_min  and  c < p_c < 1 − c
```

Each of the three tests has a job.

- **Sampling from solved trajectories** means every key configuration is one the robot really passes through when doing this task. Random joint angles would mostly be poses nobody cares about. That is what "task-related" means in the title.
- **The two distance tests** remove near-duplicates. The C-space test keeps the joint angles apart; the workspace test keeps the end-effector tips apart, so two configurations that put the hand in the same place are not both kept.
- **The collision-proportion test** keeps only informative configurations. A configuration that never collides in any scene always answers 0, so its bit carries no information about the scene. The paper's footnote makes exactly this point. (The symmetric bound also drops configurations that almost always collide.)

A small example with a made-up bound: if c were 0.1, a configuration that collides in 3% of the training scenes is rejected (almost always free), one that collides in 40% is kept, and one that collides in 98% is rejected. The paper does not give the values of d_q_min, d_x_min or c.

K sets the resolution of the approximation. The paper uses K = 1,025 and notes that a larger K gives a finer picture of C-space but costs more at query time.

### Step 3: Encode the scene

For a new problem, run the collision checker on the K key configurations in the new scene:

```
ϕ = ( collides(q̄₁), collides(q̄₂), …, collides(q̄_K) )   ∈ {0, 1}^K
```

In words: ϕ is a 1,025-bit answer sheet. Bit k says whether the robot, frozen at key configuration q̄_k, would touch anything. In Figure 1 the example reads ϕ = (1, 1, 0, 0, 1, 0, …): the first, second and fifth key configurations are blocked today.

Why this helps: ϕ is a coarse sample of the C-space obstacle itself. The network no longer has to learn the geometry that turns "a cylinder at this position" into "these joint angles are forbidden". The collision checker, which already knows the robot's shape exactly, does that job. This step costs 0.658 ms on average (appendix B), which is negligible.

### Step 4: Train the diffusion model

**Architecture.** The denoiser is a Diffusion Transformer (DiT). Its inputs are the noisy trajectory τ_i, the diffusion step i, the scene vector ϕ, and the start and goal configurations q_s and q_g (the bottom half of Figure 2, below).

![Figure 2, bottom half. The denoiser. The noisy trajectory τ_i is cut into patches ("patchify"), given positional encodings and fed as tokens to the DiT. The scene bits ϕ, the start q_s, the goal q_g and the diffusion step i go through a condition embedding that modulates every DiT block. The output tokens are unfolded back into the less noisy trajectory τ_{i−1}. (From the paper.)](fig3.jpg)

- The trajectory is cut into patches of consecutive waypoints, and each patch is turned into a token by an MLP, as DiT does with image patches.
- The step i and the configurations q_s and q_g are mapped to high-dimensional frequency embeddings (sines and cosines at many frequencies), so that small changes in a joint angle produce a visible change in the input.
- There are six transformer blocks. Each uses **Adaptive Layer Normalization (AdaLN)** to inject the condition.

The AdaLN formula as printed:

```
γ, g, b = MLP(i, ϕ, q_s, q_g)
x̂ = x + γ ⊙ ( (1 + g) ⊙ LN(x) + b )
```

Here x is a block's output features, LN is ordinary layer normalization, and ⊙ is element-wise multiplication. In words: the condition does not enter as extra tokens. A small MLP turns the scene, the endpoints and the step into three vectors that rescale (g), shift (b) and gate (γ) the features of every block. With γ = 0 the block does nothing; the condition decides, channel by channel, how much each block contributes. A tiny example for one channel: LN(x) = 0.5, g = 1, b = 0.1, γ = 0.2 gives a correction of 0.2 × (2 × 0.5 + 0.1) = 0.22 added to x.

The model uses **v-prediction** (the network predicts a mix of noise and clean signal instead of the noise alone), which the paper says improves sample quality.

**Loss.** Three terms:

```
L = w₁ · L_diffusion + w₂ · L_coll + w₃ · L_smooth        w₁ = 1.0, w₂ = 0.05, w₃ = 0.005
```

**L_diffusion** is the standard DDPM objective. In its simplest form (appendix D) it is ‖ε_θ(τ_i, i) − ε_i‖²: add known noise ε_i to a demonstration, ask the network what noise was added, and penalize the difference. It makes the samples look like the demonstrations.

**L_coll** is the TrajOpt collision penalty:

```
L_coll = Σ_{i,j} | d_safe − sd(A_i, O_j) |₊  +  Σ_{i≠j} | d_safe − sd(A_i, A_j) |₊
```

- A_i is robot link i and O_j is object j. The first sum is robot-versus-objects, the second is self-collision between two different links.
- sd is the **signed distance**: sd = distance − penetration. It is positive when the two bodies are apart and negative, by the penetration depth, when they overlap.
- |·|₊ = max(·, 0) is a hinge, and d_safe = 0.01 m is the safety margin.
- The loss is summed over links and objects "based on the swept volume of the trajectory", so motion between two waypoints counts, not only the waypoints.

In words: a link pays nothing while it is more than 1 cm from everything. Inside that margin, and more so when penetrating, it pays in proportion to how far it must move to get back out. Three cases for one link–object pair:

| Situation | sd | Penalty max(0.01 − sd, 0) |
|---|---|---|
| 5 cm clear | +0.05 | 0 |
| 4 mm clear | +0.004 | 0.006 |
| 2 cm inside the object | −0.02 | 0.03 |

The right half of the green box in Figure 1 draws this hinge.

**L_smooth** = Σ_t ‖q_t − q_{t−1}‖² penalizes the squared distance between neighbouring waypoints. It favours shorter, smoother trajectories. (The paper's sentence calls it the L2 norm; the formula shows the square.)

The weights w₂ and w₃ are small on purpose: the paper says the model is not very sensitive to them, but w₂ is kept small for stable training. The paper does not spell out which trajectory the collision and smoothness terms are evaluated on. Our reading is that they are applied to the clean trajectory the network predicts during training, since that is the only trajectory available whose collisions depend on the network weights.

Why bother, if optimization fixes collisions afterwards? Because the reconstruction loss treats a 1 cm error toward the obstacle and a 1 cm error away from it as equal. The collision term breaks that tie in the safe direction, and Step 6 converges faster from seeds that penetrate less.

The paper does not report training time, the optimizer, or the number of training diffusion steps.

### Step 5: Sample seed trajectories

Algorithm 2, lines 2–9:

```
draw B trajectories of pure noise:   τ_N ~ N(0, I)
for i = N, …, 1 (all B in parallel):
    τ_{i−1} ~ N( μ_θ(τ_i, ϕ, i), σ_i )      one denoising step, conditioned on the scene
    q_0 ← q_s,  q_T ← q_g                    overwrite the two endpoints
```

Here μ_θ is the network's estimate of the less noisy trajectory and σ_i is the noise level of step i. The endpoint overwrite, borrowed from Diffuser, guarantees that every sample really starts at the start and ends at the goal, whatever the network outputs there.

The paper uses B = 4 and N = 64 DDIM steps. The batch matters: the sampler is stochastic, so four tries have a much better chance of containing one good seed than a single try, and on a GPU four cost little more than one. The whole denoising takes 0.345 s on average on an NVIDIA A5000 (appendix B).

### Step 6: Optimize and select

The B seeds go to trajectory optimization: the same TrajOpt scheme as the TrajOpt baseline, run in cuRobo so that the whole batch is processed on the GPU without moving data between devices. The number of iterations is fixed in advance. It is the knob the experiments turn to trade time for success. At the end, the trajectory with the fewest collisions is returned.

Time adds up as follows (Figure 7 below; values other than the two averages are our plot readings).

![Figure 7, Levels 3 and 4. Where the time goes, against the number of trajectory optimization iterations (x-axis) with time in seconds on the y-axis. The purple band at the bottom is diffusion sampling, constant at about 0.35 s. The blue area on top is trajectory optimization, which grows linearly. The key-configuration query (pink line on the x-axis) is invisible at this scale. (From the paper.)](fig9.jpg)

- Key-configuration query: 0.658 ms on average.
- Diffusion sampling: 0.345 s on average, independent of the scene.
- Trajectory optimization: linear in the number of iterations. Reading Figure 7, eight iterations bring the total to about 1.5 s in Level 1 and about 1.9 s in Level 4, so one iteration costs roughly 0.15–0.2 s.

### Optional: guidance during sampling

The appendix tests one more ingredient that the main method leaves out. At each denoising step, the trajectory is nudged down the gradient of a cost (Algorithm 3):

```
τ̃ = smooth(τ) with a Gaussian kernel (σ = 4.0)
c_coll = min( CollisionCost(τ̃), d_max )           d_max = 0.1
c_guide = k_smooth · GPCost(τ) + k_coll · c_coll     k_smooth = 1e−9, k_coll = 1e−2
g = clamp( ∇_τ c_guide, g_max )                    g_max = 1.0, zero at the endpoints
τ ← τ − g
```

In words: blur the trajectory so that a collision at one waypoint also moves its neighbours, compute a clamped collision cost and a Gaussian-process smoothness cost, and take one clipped gradient step. This is the mechanism MPD relies on entirely; PRESTO uses it only as an add-on. Its effect is reported in the Results section.

## Worked example

**Part 1. What ϕ looks like.** Toy numbers for illustration, not from the paper. Take a planar arm and six key configurations, as in the cartoon of Figure 1.

| Key configuration | What the arm is doing there | Scene A: empty shelf | Scene B: a tall cylinder on the middle tier |
|---|---|---|---|
| q̄₁ | Hand deep in the middle tier, left | 0 | 1 |
| q̄₂ | Hand deep in the middle tier, centre | 0 | 1 |
| q̄₃ | Hand at the front edge of the middle tier | 0 | 0 |
| q̄₄ | Hand in the top tier | 0 | 0 |
| q̄₅ | Elbow low, forearm through the middle tier | 0 | 1 |
| q̄₆ | Arm folded in front of the shelf | 0 | 0 |

For scene B, ϕ = (1, 1, 0, 0, 1, 0). The network has never seen this cylinder, but it has seen many scenes where bits 1, 2 and 5 were set, and in those scenes the demonstrations reached the middle tier through the front edge (bit 3 free). It can reuse that. A point-cloud model would instead have to recognise that this particular cylinder, at this particular position, blocks those arm poses.

**Part 2. One Level 4 query, on the clock.** The numbers in bold are stated in the paper; the others are our readings of Figures 4 (left) and 7.

| Time since query | What happens | Quality at that point (Level 4, 180 problems) |
|---|---|---|
| 0 → **0.658 ms** | Collision-check 1,025 key configurations, build ϕ | |
| → about 0.35 s | 64 DDIM steps on 4 noise trajectories (**0.345 s** on average) | Seeds alone: **51.1%** success, maximum penetration **0.037 m** |
| → about 0.57 s | 1 optimization iteration | About 74% success |
| → about 0.95 s | 3 iterations | **90.6%** success under a 1-second budget |
| → about 1.9 s | 8 iterations | About 97–98% success |

Read it as a story. Half of the seeds are already collision-free. The other half are *almost* right: on average their deepest penetration is 3.7 cm. Trajectory optimization has only to push a few waypoints out by a few centimetres, which takes a handful of iterations. Compare the point-cloud variant of the same model in Level 4: nearly the same seed success (47.2%), but a deepest penetration of 12.3 cm. Its failed seeds are far inside obstacles, and the optimizer needs more iterations to dig them out, or never does.

## Results

**Setup.** All experiments are in simulation. The evaluation scenes are generated like the training scenes but are new, and are sorted into four levels of 180 problems each.

![Figure 3, top row. The four difficulty levels, left to right. Level 1: empty shelf. Level 2: one object per slot. Level 3: two objects per slot. Level 4: three to four objects per slot, leaving narrow passages for the arm. (From the paper.)](fig4.jpg)

Three metrics:

- **Success rate**: the percentage of collision-free trajectories (the paper says "within the batch"). Higher is better.
- **Collision rate**: the average fraction of colliding segments in each trajectory. A trajectory can fail yet have a low collision rate if it touches an obstacle only briefly. Lower is better.
- **Penetration depth**: the average over trajectories of the *maximum* penetration depth, in metres. It measures how bad the worst collision is. Lower is better.

Baselines: **Bi-RRT** (RRT-Connect, run on an AMD Ryzen 9 5900X CPU with varying timeouts), **TrajOpt** (the cuRobo GPU implementation, the same optimizer as PRESTO's Step 6 but without the diffusion seed, with varying iterations), **SceneDiffuser** (a diffusion model conditioned on a point cloud through a Point Transformer; the authors' network, retrained on this dataset) and **MPD** (an unconditional diffusion model with guidance, adapted to this setup). Everything except Bi-RRT runs on an NVIDIA A5000.

The paper gives no numeric tables. All results are curves (Figures 3–7) and the numbers quoted in the text, which are collected below.

![Figure 3, Levels 1 and 2. Rows from the top: success rate, collision rate, penetration depth (m); x-axis is time in seconds on a log scale. Blue: PRESTO, one point per number of optimization iterations, starting from the black dot (diffusion only). Dark red: Bi-RRT. Olive: TrajOpt. Dashed orange and dashed purple: SceneDiffuser and MPD (single dots; the dashed lines only extend them for comparison). The blue curve reaches the top first. (From the paper.)](fig5.jpg)

![Figure 3, Levels 3 and 4, same layout and colours (the row labels are cut off: success rate, collision rate, penetration depth). As clutter increases, Bi-RRT (dark red) needs several seconds to approach 1.0 and TrajOpt (olive) flattens well below it, while PRESTO (blue) still passes 0.9 around 1 second. SceneDiffuser (orange) sits at almost zero success in every level. (From the paper.)](fig6.jpg)

**Diffusion model alone, no post-processing (Level 3)**

| Method | Success rate |
|---|---|
| SceneDiffuser | 0.6% |
| MPD | 12.2% |
| PRESTO, diffusion only | 52.2% |

**Against the planners, 1-second budget**

| | Level 1 | Level 4 |
|---|---|---|
| PRESTO | 97.8% | 90.6% |
| Bi-RRT | 70.6% | 46.7% |
| Gap to TrajOpt (stated) | 26.7 points | 37.3 points |

Other stated comparisons: in Level 4, PRESTO reaches 90% success in 1.0 s and Bi-RRT in 2.3 s. In Level 2, PRESTO reaches 97.2% in 1.0 s while TrajOpt is still below 60%.

**Ablations: how much each idea is worth** (PRESTO minus the variant; averaged as the paper reports them)

| Variant removed | Levels 1–2 | Levels 3–4 |
|---|---|---|
| Key configurations → point cloud (1,024 points, patch transformer) | +1.4 pts success, −0.3 pts collision rate, −0.001 m penetration | +3.6 pts, −1.4 pts, −0.013 m |
| Planning costs in the loss → diffusion loss only | +1.81 pts success, −0.2 pts collision rate | +2.7 pts, −0.7 pts |

![Figure 4, left, Levels 3 and 4. Ablation against the number of optimization iterations (x-axis, 1 to 8). Rows: success rate, collision rate, penetration depth (m). Blue: PRESTO. Grey-blue: trained without the planning costs. Pink: point-cloud conditioning. In Level 4 the pink penetration curve stays well above zero even after 8 iterations, while the blue one is near zero after 3. (From the paper.)](fig7.jpg)

![Figure 4, right. Quality of the raw diffusion samples before any optimization, per level. Same colours: pink = point cloud, grey-blue = no planning costs, blue = PRESTO. Top row: seed success is close for all three, around 0.5. Bottom row: penetration depth is where they differ, most of all in Level 4 (pink 0.123 m vs blue 0.037 m). (From the paper.)](fig8.jpg)

**Guidance during sampling (appendix A)**

| | Without guidance | With guidance |
|---|---|---|
| Level 4 seed success, before optimization | 51.1% | 92.8% |
| Gap between PRESTO and the point-cloud variant, Levels 1–4 | 2.4 pts | 4.0 pts |
| Extra time (Level 3 average) | | +0.38 s |

![Figure 6, Levels 3 and 4. PRESTO with guided sampling (light blue, starting from the grey dot) against PRESTO without it (dark blue, starting from the black dot), over time in seconds. Rows: success rate, collision rate, penetration depth (m). Guidance starts later, at about 0.75–0.85 s, but its very first point is already near 0.9 success; after about 1 s the two curves are close. (From the paper.)](fig10.jpg)

How to read these numbers:

- **Seeding is what buys the speed.** PRESTO and the TrajOpt baseline run the same optimizer. The 27–37 point gap at 1 second comes entirely from where the optimizer starts, and it comes despite PRESTO spending its first third of a second on diffusion.
- **The gap widens with clutter.** Against Bi-RRT the 1-second gap grows from 27.2 points in Level 1 to 43.9 points in Level 4 (our subtraction of the paper's numbers). This is the narrow-passage effect: random sampling gets worse, the learned prior does not.
- **Bi-RRT still wins eventually.** In Figure 3 the dark red curve keeps rising toward 1.0 with more time. PRESTO's advantage is in the first one or two seconds, not at the limit.
- **The two "pure learning" baselines are far behind**, but read the 0.6% for SceneDiffuser with care. It is a network designed for other tasks, retrained on trajectories of 1,000 waypoints. The cleaner test of the representation is the paper's own ablation.
- **The ablation gaps are modest.** Swapping key configurations for a point cloud costs 1.4 points of success in easy scenes and 3.6 in hard ones, once optimization has run. The effect of the representation shows much more clearly in penetration depth (Figure 4 right) than in success rate. On seed success alone the point-cloud variant is level with PRESTO in Level 2 (our reading of the bars).
- **Guidance is good but not free.** It nearly doubles seed success in Level 4 but adds about 0.4 s, so at a fixed time budget it "may occasionally degrade performance", in the paper's words.

## Limitations

- **Known geometry is assumed.** The authors say this themselves: collision states at key configurations need the true scene geometry. Partial observation is left to future work.
- **One robot, one fixture.** The key configurations come from trajectories of this arm in front of this shelf. Move the shelf, or change the robot, and both the key configurations and the model must be rebuilt. "Unseen" in this paper means unseen objects and arrangements.
- **Simulation only.** No real-robot experiment, and no test with perception noise.
- **No guarantee.** Success tops out near, not at, 100%. There is no fallback planner in the pipeline, and no completeness argument.
- **Only collision is measured.** Path length, smoothness, joint limits on velocity or acceleration, and execution time are not reported, so we do not know whether the fast plans are also good plans.
- **Unequal hardware.** Bi-RRT runs on a CPU and everything else on a GPU. The time comparison is fair as "what you get from a workstation", but not as a comparison of algorithms.
- **Missing details.** The selection thresholds d_q_min, d_x_min and c, the training schedule, the model size and the number of training diffusion steps are not in the paper. There is no study of K, although the footnote says it trades resolution for query time.
- **Small inconsistencies.** The ablation description calls the smoothness term "Distance Loss". The main text speaks of an "initial overhead of 0.2 seconds" for the diffusion model, while appendix B gives 0.345 s on average and the first PRESTO point in Figure 3 sits at about 0.35–0.4 s. The figure captions say "(%)" but the axes are fractions from 0 to 1. Appendix D says a classifier-free guidance model is used, but no guidance weight or condition dropout appears anywhere else.

## Questions you might have

**Q. How can 1,025 bits describe a 3D scene well enough to plan in it?**
They do not describe the scene; they describe what the scene does to this robot at the configurations that matter for this task. Because key configurations are drawn from past solutions and filtered to be spread out and informative, the bits sample the boundary between free and blocked C-space in exactly the regions trajectories pass through. Whatever the bits miss is left to trajectory optimization, which uses the full geometry.

**Q. A big enough network could learn the workspace-to-C-space mapping from point clouds. Why not let it?**
It can, partly: the paper's point-cloud variant is only 1.4–3.6 points behind in success after optimization. But its raw samples penetrate obstacles three times deeper in Level 4 (0.123 m vs 0.037 m), which is what slows the optimizer down. The key-configuration input gets the better result with a cheaper input: 0.658 ms of collision checks and no point-cloud encoder.

**Q. If trajectory optimization repairs collisions anyway, why put a collision loss into training?**
Because the repair is local and costs time per iteration. A seed that grazes an obstacle by a centimetre is fixed in one or two iterations; a seed that goes through the middle of it may end up in a colliding local optimum. The ablation without planning costs is 1.81–2.7 points lower in success at the same number of iterations.

**Q. The diffusion model alone succeeds only about half the time. Is that not a weak planner?**
As a stand-alone planner, yes, and the paper does not claim otherwise. But success rate is all-or-nothing: one touching waypoint out of 1,000 makes a failure. The collision-rate and penetration plots show that failed seeds are nearly correct, which is all a seed has to be. Note also that the baselines without optimization are far lower (0.6% and 12.2% in Level 3).

**Q. How is this different from Motion Planning Diffusion (MPD), which also mixes diffusion with collision costs?**
MPD trains an unconditional model and applies the costs as guidance gradients at every denoising step. PRESTO conditions the model on the scene, puts the costs into the training loss, and applies the costs again after sampling through a proper optimizer. The appendix shows the two are complementary: adding MPD-style guidance to PRESTO lifts Level 4 seed success from 51.1% to 92.8%.

**Q. Would the trained model work on a different shelf or another robot?**
Not as it is. The key configurations are joint-angle vectors of this arm taken from this fixture, and bit k means something only for that configuration. The paper assumes "consistent environment fixtures". A new cell needs new data, new key configurations and a new model; the paper does not test any transfer.

**Q. What would I need to run it myself?**
A GPU planner to generate tens of thousands of solved problems in your own cell (the paper used cuRobo for 50,000), an exact collision checker for the key-configuration query, a DiT with six blocks, and the same GPU optimizer for post-processing. The published timings are for an NVIDIA A5000.

## Practical lens

**Where it fits a parking stack.** PRESTO and learned-sampling parking planners share one architecture: a network proposes, a classical planner makes it valid. In the IROS 2023 committed-trajectory planner and in LA3T\*, the network tells a sampling-based planner where to sample; here it hands a trajectory optimizer its initial guess. The transferable idea is the scene encoding. For parking, a "key configuration" is a car pose (x, y, θ) that appears in past solutions for a slot, such as the swing-out pose before reversing or the pose at a cusp. Checking a thousand such poses against the occupancy grid is a rectangle-versus-grid test, far cheaper than their arm collision checks. There is also a family resemblance to TargetTree-RRT\*: both keep a precomputed, problem-independent structure near the goal and only test it against today's obstacles.

**What would break on a real car.**

- **The fixed-fixture assumption.** Key configurations in a global frame only make sense in one cell. Every garage is a different "shelf". The key poses would have to be defined in the frame of the target slot or of the ego car, and the paper gives no evidence that the idea survives that change.
- **Nonholonomic motion.** The smoothness loss ‖q_t − q_{t−1}‖² and TrajOpt in joint space know nothing about curvature limits or gear changes. A parking trajectory with a cusp is not "smooth" in that sense, and a seed that ignores the steering limit is not a small repair away from feasible.
- **Compute.** 0.345 s of diffusion on an A5000 before any optimization is already beyond a 10 Hz replanning loop on an onboard computer.
- **Known geometry.** On a car, occupancy comes from LiDAR or AVM with occlusion. A key pose behind a pillar is "unknown", not 0 or 1.
- **No fallback.** At about 97% success after 8 iterations, three plans in a hundred still collide. RRT\* or the target tree should stay behind it.

**What you could try in a week.** Take logged TargetTree-RRT\* or LA3T\* solutions for perpendicular parking. Run Algorithm 1 on the poses, in the slot frame, to get about 1,000 key poses. Replace the image input of the learned sampling network with the bit vector ϕ (plus start and goal) and retrain. Compare, on held-out layouts, the planner's time to first solution with image conditioning versus ϕ conditioning. It needs no diffusion model and tests the paper's main claim in the parking domain.

**Paper opportunity.** Two gaps are open. First, key configurations for mobile robots in *varying* layouts: slot-relative or ego-relative key poses, with a three-valued ϕ (free, blocked, unknown) to handle occlusion. Second, the hybrid the paper stops short of: a diffusion seed handed to a sampling-based planner with a completeness guarantee, instead of to a local optimizer. LA3T\*'s adaptive biasing ratio is a natural way to decide how much to trust the seed.

## Key terms

- **Configuration space (C-space)**: the space of all robot configurations (joint-angle vectors); obstacles appear in it as forbidden regions.
- **Key configuration**: one of a fixed, sparse set of task-related configurations taken from past solutions; here K = 1,025.
- **Environment representation ϕ**: the binary vector of collision states of the key configurations in the current scene.
- **Signed distance**: distance between two bodies when apart, minus the penetration depth when they overlap.
- **Hinge collision loss**: max(d_safe − signed distance, 0); zero when clear of the safety margin, linear inside it.
- **Seed trajectory**: the initial guess handed to trajectory optimization; here a diffusion sample.
- **DDIM**: a diffusion sampler that uses fewer denoising steps at inference than in training.
- **AdaLN**: adaptive layer normalization; the condition sets a scale, shift and gate applied to each transformer block's features.
