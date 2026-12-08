> **TL;DR** BridgeFlow is a flow-matching trajectory generator that starts from a noisy straight line between start and goal instead of pure noise, and always plans in a frame where the start is the origin and the goal lies on the x-axis. That frame makes it exactly SE(2)-equivariant: rotate or shift the task and the answer follows. On a dense 2D benchmark it reaches 100% success in 2 steps (7.1 ms for 40 candidates), and on randomly rotated tasks it keeps 96% where the diffusion and flow baselines fall to 40–52%.

| At a glance | |
|---|---|
| **Task** | Generate collision-free start-to-goal paths with a learned model that still works when the whole scene is rotated or shifted |
| **Input → output** | Start, goal and occupancy map → 40 candidate waypoint paths, which are then collision-checked |
| **Core idea** | Start the flow from a noisy straight line pinned at both ends, pair noise and experts only inside the same task, and run an ordinary U-Net in a start-at-origin, goal-on-x-axis frame |
| **Tested on** | PointMass2D Dense (200 maps, simulation) and a 7-DoF Franka arm in PyBullet; no real robot |
| **Headline result** | 100% success in 2 steps and 7.1 ms; under random SE(2) transforms 96% success vs 52% (MPD) and 40% (FlowMP) |
| **Code** | Not stated in the paper |

## Why this paper

Parking is the textbook SE(2) problem. A slot on the north wall of a garage and the same slot turned 90° on the east wall are one problem seen from two directions. A classical planner does not care, because it searches from scratch every time. A learned planner trained in absolute map coordinates remembers where things were, and treats the rotated layout as a scene it has never seen.

BridgeFlow puts numbers on this effect and offers a cheap fix: a coordinate change before and after an ordinary U-Net. Any learned sampler for parking, like the networks inside learned-sampling RRT\* parking planners, faces the same question of which frame to use. The paper's other idea, starting generation from a rough path instead of from noise, also fits paths that are already easy to build, such as Reeds-Shepp curves and TargetTree segments.

After this post you should be able to write the prior, the training loop and the frame change on a whiteboard, and say which of the paper's numbers support which claim.

## Before you read

- **Generative planning.** Instead of searching, a network *generates* a whole path at once: a list of N waypoints from start to goal. It is trained on many expert paths and produces several candidates in parallel on a GPU. Candidates are not guaranteed collision-free, so they are checked afterwards.
- **Diffusion vs. flow matching.** A diffusion planner (here MPD, Motion Planning Diffusion) starts from random noise and removes it over many small denoising steps. Flow matching learns a **velocity field** instead: for a half-finished sample at "flow time" t between 0 and 1, the network says which way each waypoint should move. Generating means integrating that velocity from t = 0 to t = 1, and if the field is nearly straight a few big steps are enough. FlowMP is the flow-matching version of MPD.
- **How flow matching is trained.** Take a starting sample x₀ and an expert path x₁, pick a random t, and form the point on the straight segment between them, `x_t = (1 − t)·x₀ + t·x₁`. The network is asked to output the direction of that segment, `x₁ − x₀`. Which x₀ is paired with which x₁ is a free choice, and it matters: if the segments of different pairs cross each other, the averaged field becomes curved and needs more steps.
- **Prior.** The distribution of starting samples at t = 0. The standard choice is plain Gaussian noise, which has nothing to do with the task.
- **Optimal transport (OT) pairing.** Given a set of starting samples and a set of expert paths, find the one-to-one pairing with the smallest total squared distance. Short, non-crossing segments give a straighter field. The **Hungarian algorithm** solves this assignment exactly for a small batch.
- **SE(2) and equivariance.** SE(2) is the set of rigid motions in the plane: a rotation plus a shift. A planner is **SE(2)-equivariant** if rotating and shifting the whole task (start, goal and map) rotates and shifts its output in exactly the same way.
- **Classifier-free guidance (CFG).** A way to make a generative model listen harder to a condition, here the obstacle map. In training the map is sometimes hidden, so the network learns a "with map" and a "without map" answer. At run time the output is pushed further in the direction "with map minus without map".

## The problem

No existing family of learned planners is both fast and robust to rotations and shifts.

| Approach | How it works | Where it fails |
|---|---|---|
| Sequential predictors (e.g. Motion Planning Networks) | Predict the next state, one after another | Errors compound, inference is sequential, and symmetry is not considered |
| Diffusion planners (MPD) | Denoise a random trajectory over many steps | Slow, and a rotated or shifted task looks like a brand-new scene |
| Equivariant networks | Build the symmetry into every layer | Heavy custom operations slow down inference |
| Data augmentation | Train on many rotated copies | Needs a much larger dataset and still gives no exact guarantee |
| Flow matching (FlowMP) | Learn a velocity field, integrate in a few steps | Gaussian prior, no map in training, not equivariant |

Three weaknesses of flow-matching planners drive the design.

**1. The starting sample is far from any path.** Gaussian noise scatters waypoints all over the map (Figure 1, left). The velocity field has to pull them into a start-to-goal line *and* bend that line around obstacles. Such a field is strongly curved and needs more integration steps.

![Figure 1. Starting samples (thin orange lines) and expert trajectories (blue) for one 2D task. Left: with a standard Gaussian prior the samples are spread everywhere. Right: with the Brownian-bridge prior both endpoints are pinned and the samples stay near the straight line, so far less deformation is left to learn. (From the paper.)](fig1.jpg)

In Figure 1, compare the orange clouds. On the left the cloud is a round blob that ignores the green start and the red goal. On the right it is a thin spindle that already ends on both dots, and the blue expert paths lie inside it.

**2. The usual trick for straightening flows backfires.** Mini-batch OT pairs each noise sample in a training batch with a nearby expert trajectory, so that paths from noise to data do not cross. But a planning batch mixes many tasks. Standard OT may pair noise drawn for task A with an expert path from task B, and the network, conditioned on task A, is told to move toward a path in another map. The paper calls these "physically contradictory mappings".

**3. Obstacles are not part of training.** MPD and FlowMP never see the map in training and rely on cost-function gradients at test time to push samples out of obstacles. That costs time at every step.

On top of these sits the symmetry problem from the introduction: none of these planners is equivariant, so every new position and orientation of the same layout has to be learned separately.

## Key idea

Make the problem easy *before* the network sees it.

1. **Start close to the answer.** The prior is a straight line from start to goal plus noise that is zero at both ends and largest in the middle (a Brownian bridge). Only the detour around obstacles is left to learn.
2. **Pair sensibly.** Run OT only among samples of the same task.
3. **Remove the global pose.** Shift and rotate every task into one canonical frame, run a normal U-Net there, and rotate the result back.
4. **Show the map during training**, with CFG, so no cost gradients are needed at run time.

**An analogy.** Picture a pegboard with obstacles and a string between two pins. A Gaussian prior hands you the string as a tangled heap, and you first have to stretch it between the pins. The bridge prior hands you the string already pinned at both ends and slightly slack, so you only nudge it around the pegs. Canonicalization is turning the board so that the first pin is always at your left hand and the second straight to the right. However the board was lying, you see the same picture and make the same movements.

| | FlowMP (before) | BridgeFlow |
|---|---|---|
| Starting sample | Gaussian noise | Noisy straight line, endpoints fixed |
| Noise-to-expert pairing | Random (or OT over the whole batch) | OT inside each task |
| Obstacles | Cost gradients at test time | Map as a network input, with CFG |
| Rotated or shifted task | A new scene | The same canonical input |
| Start and goal | Overwritten after every step | Stay put because the learned velocity there is zero |

## How it works

The method has training-time parts and run-time parts. The diagram lists them in the order the post explains them.

```flow
1. Build the dataset | RRT-Connect + B-spline smoothing gives 20 expert paths per start–goal pair on 150 training maps.
2. Canonicalize the task | Shift the start to the origin and rotate everything, map included, so the goal lies on the +x axis.
3. Sample the bridge prior | Noisy straight lines from start to goal. The noise is zero at both ends.
4. Train with context-aware OT | Pair bridge samples with expert paths of the same task, then regress the straight-line velocity.
5. Guide with the map | The map is a network input, dropped at random in training. At run time CFG pushes the velocity toward the map-aware answer.
6. Integrate and rotate back | 2–5 steps from t = 0 to t = 1 for 40 candidates; velocities are turned by θ back into the world frame.
7. Check the candidates | Collision-check the 40 paths. The task counts as solved if at least one is free.
```

![Figure 2. The whole canonicalization pipeline in one picture. Left: a task in the world frame. Middle: the frame change (A) and the U-Net that predicts a velocity in the canonical frame (B). Right: the velocity is rotated back by θ. The next two figures enlarge the left and middle parts. (From the paper.)](fig2.jpg)

First, what the method must achieve. A task is a triple P = (s, g, M): start, goal and occupancy map (M(p) is 1 where point p is inside an obstacle). A rigid motion T rotates by a matrix R and shifts by a vector d. The paper asks for two equivalent properties:

```
π(T(P)) = T(π(P))                         the generated path moves with the task
v(T(x_t), t | T(P)) = R · v(x_t, t | P)   the velocity field only rotates
```

The second line has R but no d because a velocity is a difference of positions, and a shift cancels in a difference. If the field obeys the second line at every t, integrating it gives the first line.

### Step 1: Build the dataset

**In:** random 2D maps and start–goal pairs. **Out:** expert paths the model will imitate.

Expert paths come from RRT-Connect (a classical sampling-based planner that grows two trees, one from the start and one from the goal) followed by B-spline smoothing.

- **PointMass2D Dense.** A point moves through a map cluttered with circles and boxes. There are 200 maps, 150 for training and 50 held out. Each map has 500 start–goal pairs with 20 different paths per pair. Swapping start and goal doubles this to 1,000 directed tasks per map at no extra planning cost.
- **7-DoF Franka Panda (PyBullet).** A pick-and-place arm over a square table with four corner regions A–D. Training contains only paths that start in A (A → B, C, D). Testing uses other pairs, such as B → C or D → B, which are rotated copies of the training tasks.

![Figure 3. The two test beds. Left: one PointMass2D Dense map with a start (green) and a goal (red); note how little free space there is between the grey obstacles. Right: the Franka arm in PyBullet above a square table; the four green corner patches are regions A–D. (From the paper.)](fig4.jpg)

Why 20 paths per pair matters: a cluttered map has several homotopy classes (pass an obstacle on the left or on the right). With 20 experts per task the model sees several of them and can learn a multi-modal distribution. It also gives the OT pairing in Step 4 something to choose from.

### Step 2: Canonicalize the task

**In:** start s, goal g, map M and the current sample x_t, all in world coordinates. **Out:** the same things in the canonical frame. **Why:** so the network never sees the global position or orientation of the task.

![Figure 2, left panel. A task in the world frame. The black arrow from s (green) to g (red) defines the task heading θ, measured from the dashed x-axis. The thin grey curves are bridge-prior samples, pinned at s and g. (From the paper.)](fig7.jpg)

Three formulas do the job.

```
θ        = atan2(g_y − s_y, g_x − s_x)     heading of the start→goal arrow
T_can(p) = R(−θ) · (p − s)                 subtract the start, rotate by −θ
M̂(p)     = M(T_can⁻¹(p))                   look the map up at the un-transformed point
```

- **θ** is the angle of the black arrow in the figure above.
- **T_can** is applied to every waypoint. The start lands on ŝ = (0, 0) and the goal on ĝ = (‖g − s‖, 0), so in the canonical frame every task is "go straight ahead by the start–goal distance".
- **M̂** is the map in the new frame. To know whether canonical point p is occupied, transform p back to the world and read the original map there. In practice this is rotating and shifting the occupancy image.

![Figure 2, middle panel. (A) The frame change: the vector p − s is rotated by −θ, so ŝ = (0, 0) and ĝ = (|g − s|, 0), and the map M̂ rotates with it. (B) A standard U-Net takes the canonical sample x̂_t, ŝ, ĝ and M̂ and outputs the canonical velocity, already combined by CFG. (From the paper.)](fig8.jpg)

The network then predicts a velocity v̂ in this frame (panel B above), and the output is turned back:

```
v_world = R(θ) · v̂
```

Only the rotation is undone, again because a velocity does not feel a shift.

**Why this is exact (Theorem 2).** Take a task and a copy of it rotated by α and shifted by d. The copy's start→goal arrow is also rotated by α, so its heading is θ + α. Canonicalizing the copy's sample gives

```
R(−(θ + α)) · ( (R(α)·x_t + d) − (R(α)·s + d) )  =  R(−θ) · (x_t − s)  =  x̂_t
```

The shift d cancels in the subtraction, and R(−α) cancels R(α). The same holds for the map. So the network receives *identical* inputs for the two tasks and returns the same v̂. Turning back with each task's own heading gives R(θ + α)·v̂ = R(α)·(R(θ)·v̂): the copy's velocity is the original velocity rotated by α, which is exactly the equivariance rule at the top of this section. No property of the network is used, which is why a standard U-Net is enough.

The paper does not say in so many words that training also happens in this frame. It must, since the network only ever receives canonical inputs (our reading).

### Step 3: Sample the bridge prior

**In:** start and goal. **Out:** a starting path x₀ of N waypoints. **Why:** the closer the starting sample is to a real path, the shorter and straighter the flow.

For waypoint i out of N, let γ = (i − 1)/(N − 1). It runs from 0 at the start to 1 at the goal. The starting sample is

```
x₀,ᵢ = (1 − γ)·s + γ·g  +  σ_prior · √(γ(1 − γ)) · ε,      ε ~ N(0, I)
```

- `(1 − γ)·s + γ·g` is the point a fraction γ along the straight line. The paper calls this line μ_lin.
- `ε` is fresh Gaussian noise for each waypoint, with the same spread in every direction.
- `√(γ(1 − γ))` is the **bridge factor**. It is 0 at γ = 0 and γ = 1 and peaks at 0.5 in the middle.
- `σ_prior` scales the whole band.

A numeric example with σ_prior = 1: the noise standard deviation is 0 at the start, 0.43 a quarter of the way, 0.50 at the midpoint, 0.43 at three quarters and 0 at the goal. The sample is a fuzzy band that is fattest in the middle and closes to a point at each end.

One detail the formula shows: the noise is drawn independently for each waypoint, so a single sample is jagged, not a smooth curve. You can see this in the "step 0" panels of Figure 4 below. The name "Brownian bridge" refers to the variance profile γ(1 − γ), which is that of a Brownian bridge (our reading).

**Why it is cheaper: Theorem 1.** The paper measures how far the flow has to carry samples with the **transport cost**

```
C(p₀, p₁) = E ‖x₁ − x₀‖²
```

the average squared distance between a starting sample and its expert path. Write the expert path as x₁ = μ_lin + δ, where δ is the detour around obstacles, and let D = N·d be the total number of coordinates (N waypoints in d dimensions). Then

```
Gaussian prior:   C_std  = ‖μ_lin‖² + E‖δ‖² + 2⟨μ_lin, E[δ]⟩ + D
Bridge prior:     C_info = E‖δ‖² + σ̄²·D
Difference:       C_std − C_info = ‖μ_lin‖² + 2⟨μ_lin, E[δ]⟩ + (1 − σ̄²)·D
```

Here σ̄² is the noise variance averaged over the waypoints. In words: the Gaussian prior pays for the whole straight line (‖μ_lin‖²), for the detour, and for one unit of noise per coordinate. The bridge prior already contains the line, so it pays only for the detour and for its smaller noise.

Toy numbers for illustration, not from the paper. Take N = 5 waypoints in 2D (D = 10), start (0, 0), goal (4, 0), σ_prior = 1.

- The line is (0,0), (1,0), (2,0), (3,0), (4,0), so ‖μ_lin‖² = 0 + 1 + 4 + 9 + 16 = 30.
- The bridge variances are 0, 0.1875, 0.25, 0.1875, 0, so σ̄² = 0.125.
- Suppose the detours have E‖δ‖² = 2 and average out to zero. Then C_std = 30 + 2 + 0 + 10 = 42 and C_info = 2 + 0.125 × 10 = 3.25.

Two conditions sit behind the claim "the bridge is always cheaper". First, σ̄² < 1, which the paper imposes. For many waypoints the average of γ(1 − γ) tends to 1/6, so this means σ_prior below about 2.4 (our calculation). Second, the cross term 2⟨μ_lin, E[δ]⟩ is dropped by assuming obstacles are placed symmetrically, so detours go left and right equally often and E[δ] ≈ 0.

**The trade-off.** A smaller σ_prior lowers the cost further but squeezes all samples onto one line, and the model can no longer offer several routes. The paper calls σ_prior "a critical hyperparameter" and does not report its value.

**Two side effects.**

- **Endpoints for free.** The noise is exactly zero at the two ends, so in training x₀ and x₁ agree there and the target velocity is zero. The network learns v = 0 at the endpoints, and start and goal stay put during integration. The baselines instead overwrite the endpoints after every step ("in-painting").
- **The prior is itself equivariant (Proposition 1).** Rotating a bridge sample of task P gives a valid bridge sample of the rotated task. The straight line rotates with the task, and round Gaussian noise rotated by R is still round Gaussian noise (its covariance R·I·Rᵀ is I). Without this, Step 2 would not be enough: the starting samples themselves would break the symmetry.

### Step 4: Train with context-aware OT

**In:** a mini-batch of expert paths with their tasks. **Out:** one gradient step on the velocity network. **Why:** OT straightens the flow, but only if pairs come from the same task.

Algorithm 1 in the paper, line by line:

1. Split the batch into groups that share exactly the same context c = (s, g, M).
2. For a group with K_n expert paths, draw K_n bridge samples for that task.
3. Build the cost matrix `C[i][j] = ‖X₀[i] − X₁[j]‖²`: the squared distance between bridge sample i and expert j.
4. Solve the assignment `σ* = argmin_σ Σ_k C[k][σ(k)]` with the Hungarian algorithm. σ is a one-to-one matching, and σ* is the one with the smallest total cost.
5. Draw a flow time t uniformly in [0, 1] for each pair.
6. Interpolate: `X_t = (1 − t)·X₀ + t·X₁[σ*]`.
7. Target velocity: `U = X₁[σ*] − X₀`.
8. Loss: `‖v_θ(X_t, t | c) − U‖²`, summed over the pairs and divided by the batch size.

Lines 6–8 are ordinary flow matching. The target is `X₁ − X₀` because X_t moves along a straight segment as t goes from 0 to 1, and the derivative of that motion with respect to t is exactly X₁ − X₀.

What the pairing buys. Toy numbers for illustration, not from the paper. One task has two experts: L passes an obstacle on the left with a sideways offset of +1.0 at mid-path, R passes on the right with −1.0. Two bridge samples happen to bulge by +0.4 and −0.3.

| Pairing | Squared costs | Total |
|---|---|---|
| +0.4 → L, −0.3 → R | 0.36 + 0.49 | 0.85 |
| +0.4 → R, −0.3 → L | 1.96 + 1.69 | 3.65 |

The Hungarian algorithm picks the first row. A sample that already leans left is sent to the left route, and the two segments do not cross. With random pairing the second row would occur half the time, the network would see "from a left-leaning sample go right" as often as "go left", and the averaged velocity near the middle would point nowhere useful.

Now the failure of *standard* OT. If the assignment runs over the whole batch, a bridge sample for task A may be closest to an expert from task B, for instance a neighbouring start–goal pair. The network is then trained to output "move toward B's path" while its conditioning says task A. The paper's fix is simply never to match across groups.

### Step 5: Guide with the map

**In:** the occupancy map as an extra network input. **Out:** a velocity that already avoids obstacles. **Why:** MPD and FlowMP steer around obstacles with cost gradients at every sampling step, which is slow.

In training, the map input is replaced by a learned "null" token ∅ with a fixed probability p_drop. One network therefore learns two fields: v_map, which sees start, goal and map, and v_null, which sees only start and goal. At run time they are combined:

```
v_CFG = v_null + ω · (v_map − v_null),      ω ≥ 1
```

In words: take the map-free velocity and move it along the direction in which the map changes it, ω times as far. With ω = 1 this is just v_map. With ω > 1 the effect of the map is exaggerated.

A two-line numeric example (toy numbers). At some waypoint v_null = (1.0, 0.0), "keep going straight", and v_map = (1.0, 0.5), "drift sideways, there is an obstacle". With ω = 2 the result is (1.0, 0.0) + 2 × (0.0, 0.5) = (1.0, 1.0): twice the sideways push.

The paper describes ω as the lever between collision avoidance and multi-modality. It does not report ω or p_drop, and it does not say how the map is encoded before it enters the U-Net.

### Step 6: Integrate and rotate back

**In:** K = 40 bridge samples in the canonical frame. **Out:** 40 paths in the world frame.

The flow time interval [0, 1] is cut into 2 to 5 steps. At each step the U-Net is evaluated on all 40 samples in parallel, CFG combines the two answers, and every waypoint moves along its velocity. The paper speaks only of "ODE solvers" and step counts; with so few steps this is in effect a fixed-step scheme such as Euler, x ← x + (1/steps)·v (our reading).

The frame change can be applied in two equivalent ways: integrate in the canonical frame and transform the finished path back once, or rotate every velocity back by R(θ) and integrate in the world frame. The paper writes the second form (`v_global = R(θ)·v̂`).

Because the learned velocity at the endpoints is zero, nothing has to be fixed up after each step.

### Step 7: Check the candidates

The 40 paths are collision-checked. The task counts as a success if at least one path is free. This step is outside the network, and it is why the paper reports two different rates: the share of tasks with at least one good path (SR) and the share of all generated paths that are good (VR).

## Worked example

**Part 1. Canonicalization by hand.** Toy numbers for illustration, not from the paper.

Task 1 has start (2, 1), goal (5, 5) and one obstacle at (4, 2). Its heading is θ = atan2(4, 3) = 53.13°. Task 2 is the same layout rotated by 90° and shifted by (10, 3), as if it sat in another corner of the building. Its heading is 143.13°, the old one plus 90°.

| Point | Task 1, world | Task 2, world | Canonical (both) |
|---|---|---|---|
| Start | (2, 1) | (9, 5) | (0, 0) |
| Goal | (5, 5) | (5, 8) | (5, 0) |
| Obstacle | (4, 2) | (8, 7) | (2, −1) |

Check one entry: for task 1 the obstacle minus the start is (2, 1). Rotating by −53.13° (cos = 0.6, sin = 0.8) gives (0.6·2 + 0.8·1, −0.8·2 + 0.6·1) = (2, −1).

In both cases the network sees "goal 5 m straight ahead, obstacle 2 m ahead and 1 m to the right", so its output is identical. Say it returns the canonical velocity v̂ = (1, 0.5) for some waypoint: forward and to the left, away from the obstacle.

| | Heading θ | World velocity R(θ)·v̂ |
|---|---|---|
| Task 1 | 53.13° | (0.2, 1.1) |
| Task 2 | 143.13° | (−1.1, 0.2) |

Rotate task 1's velocity (0.2, 1.1) by 90° and you get (−1.1, 0.2), which is task 2's. That is the equivariance rule with numbers in it.

**Part 2. One generation from the paper.** Figure 4 shows a 3-step run on a dense 2D map.

![Figure 4. A 3-step generation on a dense 2D map. Top row: world frame. Bottom row: the same process in the canonical frame, where the start (green) is on the left and the goal (red) on the right. From left to right: the starting band, steps 1 and 2 (the band tightens), and step 3, where the samples settle into a few routes. Yellow paths are collision-free, black ones collide. (From the paper.)](fig3.jpg)

The first and last columns are enlarged below.

![Figure 4, first column (step 0). Top: in the world frame the bridge samples form a jagged diagonal band from the green start to the red goal, straight through the obstacles. Bottom: the same samples in the canonical frame lie along the horizontal axis; the square obstacles now look like diamonds because the map was rotated with the task. (From the paper.)](fig5.jpg)

![Figure 4, last column (step 3). Yellow paths are collision-free and black ones collide. The candidates split into two lanes around the obstacles near the start, merge again, and pass between the obstacles near the goal. Top and bottom show the same paths in the world frame and the canonical frame. (From the paper.)](fig6.jpg)

| Stage | What you see | What it means |
|---|---|---|
| Step 0 | A thick fuzzy band along the start–goal line, thin at both ends | The bridge prior: already a start-to-goal shape, pinned at both ends, and jagged because each waypoint gets its own noise |
| Steps 1–2 | The band narrows and starts to bulge sideways | The velocity field removes the noise and pushes waypoints out of obstacles |
| Step 3 | A few clean yellow routes on different sides of the obstacles, plus some black ones | Multi-modal output. Most candidates are valid, some still collide |

Two more things to notice. In the bottom row the task always looks the same to the network: start on the left, goal on the right. And the rotated map does not fill the square window. Its corners are empty and some obstacles are cut by the edge. We come back to this in Results.

Table I shows the same trend as the pictures. On the training maps the valid rate rises from 70.25% at 2 steps to 77.62%, 80.03% and 80.95% at 3, 4 and 5 steps, while the time for 40 candidates goes from 7.1 ms to 9.6, 11.7 and 13.3 ms.

## Results

Each task gets K = 40 candidate trajectories, generated in parallel. Baselines are MPD (diffusion, DDIM sampling with 5, 10 or 15 steps) and FlowMP (flow matching with a Gaussian prior, 2–5 steps). Table I also lists "MPD Prior", which the paper does not define; it is probably MPD sampling without cost guidance, since it is about three times faster (our reading). Metrics:

- **SR (success rate)**: share of tasks where at least one of the 40 candidates is collision-free.
- **VR (valid rate)**: share of all candidates that are collision-free. This measures how good the generator is by itself.
- **Collision intensity**: share of waypoints in collision over all candidates (lower is better).
- **Average length**: mean path length (lower is better). **Diversity**: spatial variance among the successful paths (higher means more distinct routes).
- **Time**: average time to generate the full set of 40.

**PointMass2D Dense, training maps: the main rows (Table I)**

| Method (steps) | SR | VR | Time for 40 |
|---|---|---|---|
| MPD (15) | 98% | 42.48% | 112.8 ms |
| MPD Prior (15) | 98% | 42.25% | 38.2 ms |
| FlowMP (5) | 100% | 61.15% | 13.8 ms |
| FlowMP + standard OT (5) | 100% | 58.38% | 13.9 ms |
| FlowMP + bridge prior (5) | 100% | 66.12% | 13.9 ms |
| **BridgeFlow (2)** | 100% | 70.25% | **7.1 ms** |
| **BridgeFlow (5)** | 100% | **80.95%** | 13.3 ms |

**Training maps, flow-matching methods at 2 / 3 / 4 / 5 steps (Table I)**

| Method | VR % | Collision intensity | SR % |
|---|---|---|---|
| FlowMP | 56.75 / 61.05 / 61.55 / 61.15 | 6.26 / 5.04 / 4.65 / 4.56 | 96 / 99 / 100 / 100 |
| FlowMP + standard OT | 53.62 / 57.40 / 58.17 / 58.38 | 6.28 / 5.24 / 4.90 / 4.79 | 99 / 100 / 100 / 100 |
| FlowMP + bridge prior | 58.40 / 64.65 / 66.53 / 66.12 | 5.95 / 4.42 / 3.93 / 3.70 | 98 / 100 / 100 / 100 |
| **BridgeFlow** | **70.25 / 77.62 / 80.03 / 80.95** | **4.07 / 2.43 / 1.89 / 1.67** | 100 / 100 / 100 / 100 |

**Training maps, diffusion baselines at 5 / 10 / 15 DDIM steps (Table I)**

| Method | VR % | Collision intensity | Time ms |
|---|---|---|---|
| MPD | 39.80 / 42.95 / 42.48 | 10.87 / 9.66 / 9.67 | 41.0 / 76.9 / 112.8 |
| MPD Prior | 39.45 / 42.70 / 42.25 | 10.94 / 9.73 / 9.74 | 14.1 / 25.5 / 38.2 |

Both diffusion variants have SR 98% at every step count.

**Training maps, path length and diversity (Table I)**

| Method (steps) | Average length | Diversity |
|---|---|---|
| MPD (15) | 6.62 | 32.85 |
| FlowMP (2) | 6.76 | 4.74 |
| FlowMP (5) | 6.85 | 16.30 |
| FlowMP + standard OT (5) | 6.93 | 25.10 |
| FlowMP + bridge prior (5) | 6.71 | 15.95 |
| BridgeFlow (2) | 6.66 | 8.66 |
| BridgeFlow (5) | 6.78 | 19.51 |

**Held-out maps with new start–goal pairs (Table I, "Random Context").** CFG was added to every baseline here for fairness.

| Method (steps) | SR | VR | Collision intensity |
|---|---|---|---|
| MPD (15) | 83% | 19.05% | 14.63 |
| MPD Prior (15) | 78% | 18.20% | 15.43 |
| FlowMP (5) | 80% | 29.93% | 10.17 |
| FlowMP + standard OT (5) | 84% | 29.88% | 10.61 |
| FlowMP + bridge prior (5) | 82% | 29.57% | 10.22 |
| BridgeFlow (2) | 82% | 32.95% | 10.16 |
| BridgeFlow (3) | 88% | 37.05% | 8.38 |
| BridgeFlow (4) | 90% | 38.75% | 7.75 |
| **BridgeFlow (5)** | **90%** | **39.40%** | **7.50** |

**Training tasks under random SE(2) transforms (Table III)**

| Method (steps) | SR | VR | Collision intensity |
|---|---|---|---|
| MPD (5) | 44% | 5.75% | 23.75 |
| MPD (10) | 50% | 5.75% | 23.56 |
| MPD (15) | 52% | 5.65% | 23.55 |
| FlowMP (2) | 20% | 6.20% | 25.13 |
| FlowMP (3) | 32% | 5.30% | 25.15 |
| FlowMP (4) | 30% | 4.65% | 25.16 |
| FlowMP (5) | 40% | 4.65% | 24.98 |
| BridgeFlow (2) | 88% | 50.65% | 5.80 |
| BridgeFlow (3) | 94% | 54.05% | 5.60 |
| BridgeFlow (4) | 96% | 63.45% | 5.54 |
| **BridgeFlow (5)** | **96%** | **74.85%** | **5.28** |

**7-DoF Franka, trained only on tasks from region A (Table II)**

| Method (steps) | VR, A → B/C/D | VR, other region pairs | Time |
|---|---|---|---|
| MPD (15) | 43.0% | 19.0% | 152 ms |
| FlowMP (5) | 65.0% | 21.0% | 38 ms |
| **BridgeFlow (5)** | **88.0%** | **80.0%** | 45 ms |

On the arm BridgeFlow also has the shortest paths (4.23 vs 4.51 for FlowMP and 4.82 for MPD on the training pairs) and a diversity of 12.45, between FlowMP (8.52) and MPD (15.21).

How to read these numbers:

- **Standard OT alone hurts.** VR drops from 61.15% to 58.38% when whole-batch OT is added to FlowMP. This is the cross-task pairing of Step 4 in action. The bridge prior alone helps (66.12%). The full method reaches 80.95%.
- **The last jump is a bundle.** From "FlowMP + bridge prior" (66.12%) to BridgeFlow (80.95%) three things change at once: context-aware OT, map conditioning with CFG, and canonicalization. The paper credits "the synergy between the Brownian bridge prior and context-aware mini-batch OT", but no row isolates context-aware OT. For the training-map half of Table I the paper also does not say whether the baselines receive the map.
- **"15× faster" is 2-step BridgeFlow against 15-step MPD** (7.1 ms vs 112.8 ms), and "2× valid rate" is 80.95% vs 42.48%. FlowMP at 2 steps is just as fast (7.2 ms, SR 96%). The real gain over FlowMP is the valid rate at equal steps: 70.25% vs 56.75% at 2 steps, 80.95% vs 61.15% at 5.
- **SR saturates, VR does not.** With 40 tries, almost any decent generator finds one free path on the training maps, so SR is 96–100% for every flow method. VR and collision intensity are the columns that separate them.
- **More steps stop helping the baselines early.** FlowMP's VR is flat from 3 steps on (61.05 → 61.15%). BridgeFlow still gains from 2 to 4 steps and then flattens too.
- **New maps are much harder for everyone.** BridgeFlow leads, but six of ten candidates still collide and one task in ten has no valid candidate among 40.
- **Rotation is where the baselines collapse.** Their VR falls below 6% and their collision intensity rises to about 25. They had memorized absolute coordinates. Note that FlowMP's SR of 20–40% is below MPD's 44–52% here, likely because fewer steps and lower diversity leave fewer lucky hits (our reading).
- **BridgeFlow also loses a little under rotation**: VR 80.95% → 74.85% at 5 steps and 70.25% → 50.65% at 2 steps, and collision intensity rises from 1.67 to 5.28. If the method were exactly equivariant in practice, these would match up to sampling noise. The paper does not comment on this. Our reading: the proof treats the map as a continuous function, while a real map is a grid in a finite window. Rotating it means resampling, and parts of the scene fall outside the window, as the cut-off obstacles and empty corners in the bottom row of Figure 4 suggest.
- **Diversity** at 5 steps is 19.5, above FlowMP (16.3) but well below MPD at 15 steps (32.9). Diversity grows with the number of steps for every flow method, so the 2-step setting that gives the 7.1 ms headline has a diversity of only 8.7.
- **The arm.** The baselines drop from 43% and 65% to 19% and 21% on region pairs they did not train on. BridgeFlow goes from 88% to 80%. It is 7 ms slower than FlowMP (45 vs 38 ms) and still over three times faster than MPD.

## Limitations

- **Positions only.** The 2D agent is a point with no heading, no turning radius and no body. "Kinematically feasible" in the paper means a smooth B-spline, not a path a car can drive.
- **Candidates still need checking.** On held-out maps one task in ten has no valid candidate among 40, and there is no fallback.
- **The frame depends on the start→goal direction.** When start and goal are close, θ is poorly defined. The paper does not discuss this case.
- **Thin ablation.** No row tests context-aware OT without the bridge, or CFG and canonicalization switched off, so the share of each part is unknown.
- **Equivariance is exact on paper, not in the numbers.** The drop from Table I to Table III (VR 80.95% → 74.85%, intensity 1.67 → 5.28) is not explained.
- **Missing settings.** N, σ_prior, ω, p_drop, the network size, the map encoder, the batch size and the GPU are not reported.
- **Timings do not line up between tables.** For the same method and step count, Table III differs from Table I without explanation: BridgeFlow at 5 steps takes 30.2 ms vs 13.3 ms and FlowMP 28.9 ms vs 13.8 ms, while MPD at 15 steps is *faster* (88.0 ms vs 112.8 ms).
- **Speed baseline.** Table I also lists an "MPD Prior" variant at 38.2 ms for 15 steps, three times faster than the MPD row behind the 15× claim, with nearly the same VR.
- **Theorem 1 leans on assumptions.** It needs symmetric obstacle placement, and the size of the gap depends on the coordinate origin and scale through ‖μ_lin‖² (our observation).
- **The arm experiment is small.** Four regions on a symmetric table, no SR. The paper speaks of the "7-DoF joint space" but does not say how a planar rotation acts on a 7-joint trajectory.
- **Admitted by the authors.** No SE(3) version yet, σ_prior and ω are hand-tuned, and there is no real-robot test.

## Questions you might have

**Q. Why not simply train on randomly rotated and shifted copies of the data?**
That is data augmentation, and the paper names two problems: it needs a "massively inflated" dataset, and it never guarantees exact equivariance, only an approximation where the copies were dense enough. Canonicalization needs no extra data and holds for every angle and shift by construction. The paper does not include an augmented baseline, so how large the practical gap is remains untested.

**Q. How is this different from an equivariant network?**
An equivariant network builds the symmetry into every layer with special operations, which the paper says slows inference. BridgeFlow leaves the network alone and removes the symmetry from the *input*: every rotated or shifted copy of a task becomes the same canonical input. The price is that the frame must be well defined, here through the start→goal direction.

**Q. If it is exactly equivariant, why are the Table III numbers lower than Table I?**
The theorem is about continuous points and a continuous map. The paper gives no explanation for the gap. Our reading is that the map is a discrete image that has to be resampled and cropped when rotated, so the network does not receive bit-identical inputs. Random variation between test runs may also contribute, since the paper reports single numbers without spread.

**Q. Where does the speed really come from?**
From three things: flow matching needs 2–5 steps where MPD uses 15, there are no cost gradients during sampling, and the bridge prior leaves less to integrate. From Table I, each extra step costs about 2 ms for 40 candidates (7.1 ms at 2 steps, 13.3 ms at 5; our arithmetic). Against FlowMP the time per step is the same, so there the gain is quality per step, not speed.

**Q. Does the bridge prior remove multi-modality, since every sample starts near one line?**
Not entirely: the step-3 panel of Figure 4 shows routes on both sides of an obstacle. But it does cost diversity. BridgeFlow's diversity at 5 steps is 19.5 against 32.9 for MPD, and the paper itself warns that a small σ_prior "strips the model's multimodal capacity". A route that needs a very wide detour, far from the straight line, is the case to worry about (our reading).

**Q. Can I use the output directly as the plan?**
No. Even on the training maps one candidate in five collides at 5 steps, and on new maps six in ten do. The method is a fast proposal generator: generate 40, collision-check, keep the valid ones. The paper's success rate already assumes this check.

**Q. What would I need to reimplement it?**
An expert planner to label data (RRT-Connect + B-spline here), a 1D U-Net over waypoints with a map encoder, the three-line canonicalization, the bridge sampler and a Hungarian solver for the per-task pairing. You would have to choose N, σ_prior, ω and p_drop yourself, because the paper gives none of them.

## Practical lens

**Where it fits a parking stack.** As a sampler, not as a planner. In a learned-sampling parking planner, a network predicts where good trajectories lie and the sampling-based planner samples from there; LA3T\* (T-ASE 2025) then decides how many learned samples to trust. BridgeFlow could play the role of that network, and two of its lessons apply even without flow matching.

- **Canonical frame.** For a car the natural frame is the **slot frame** (origin at the slot, x-axis along it) or the ego pose, not the start→goal direction. The car heading just shifts by the frame rotation, and the same argument holds. Any learned parking sampler should take its inputs this way. The Table III numbers (96% vs 40–52% under random transforms) are clean evidence for it.
- **A car-shaped bridge.** A straight line is a poor first guess for a maneuver with a gear change. The car version is a bridge around a Reeds-Shepp path or a TargetTree continuous-curvature segment: nominal path plus noise that vanishes at both ends. The flow then learns only how obstacles bend a nominal maneuver.

**What would break on a real car.**

- **Nonholonomic constraints.** Nothing in the method bounds curvature or handles cusps. Generated paths can only be biased samples for TargetTree-RRT\*, which then enforces the kinematics.
- **Short maneuvers.** In a parking adjustment the start and goal can be a metre apart while the heading changes a lot. The start→goal direction, and with it the frame, is then unstable.
- **Swapping start and goal.** For a car this augmentation is valid only if the gear is flipped too: a path driven backwards is a legal reverse path. That is the time-reversal symmetry that bidirectional learning-based sampling relies on.
- **Map cropping.** A rotated occupancy crop loses its corners. In a garage the missing corner may be exactly where the pillar is, so the crop should be a disc or be padded (our reading of the Table I vs Table III gap).

**What you could try in a week.** Take parking problems a sampling-based parking planner already solves, express start pose and occupancy crop in the slot frame, and train a FlowMP-style 1D U-Net on the solutions. Test on slots at other positions and orientations in the same garage, with and without the slot frame. Then feed the generated paths to that planner as learned samples and compare planning time and success with the current network.

**Paper opportunity.** "Slot-frame flow matching with a Reeds-Shepp bridge prior as a sampler for narrow parking". It combines the paper's ideas in a car-specific way and fills the gap the paper leaves open, which is kinematics. The valid rate of each generated batch could also serve as the confidence signal that LA3T\* uses to set its biasing ratio.

## Key terms

- **Flow matching**: a generative model that learns a velocity field carrying starting samples to data samples; a few integration steps generate new data.
- **Brownian bridge**: random noise pinned to zero at both ends; here, a noisy straight line from start to goal.
- **Transport cost**: the average squared distance between a starting sample and the data sample it is paired with; lower means a shorter, straighter flow.
- **SE(2)-equivariance**: if the task is rotated and shifted in the plane, the output is rotated and shifted in exactly the same way.
- **Canonicalization**: transforming every input into one standard frame before the network, then transforming the output back.
- **Mini-batch optimal transport (OT)**: pairing noise and data samples in a batch so that the total distance is minimal, which straightens the learned flow.
- **Classifier-free guidance (CFG)**: combining a conditional and an unconditional prediction of the same network to strengthen the effect of the condition.
- **Valid rate (VR)**: the fraction of generated candidates that are collision-free.
