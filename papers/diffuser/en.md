> **TL;DR** Diffuser is a diffusion model over whole trajectories. It starts from random noise and denoises every state and action of a plan at the same time, so planning becomes sampling. The start and goal are fixed by "inpainting", and a reward bends the samples through a gradient, as classifier guidance does for images. On the sparse-reward Maze2D benchmark it scores 119.5 on average against 47.0 for the best model-free baseline, and it handles new goals and new rewards without retraining.

> **Why it is a classic:** To the authors' knowledge it is the first use of a diffusion model for decision-making, and it set the vocabulary everyone now uses: a trajectory is an image, a constraint is inpainting, a cost is guidance. Diffusion Policy, Decision Diffuser and today's diffusion-based driving and motion planners all build on this framing.

| At a glance | |
|---|---|
| **Task** | Offline, data-driven planning: produce a state-action trajectory from logged data, for a goal or reward chosen at test time |
| **Input → output** | Current state (plus an optional goal or reward guide) → a whole plan of T states and actions |
| **Core idea** | Train a diffusion model on whole trajectories, then plan by denoising: fix known states by inpainting and push toward reward with a gradient |
| **Tested on** | Maze2D / Multi2D navigation, Kuka block stacking, D4RL locomotion. All simulation. |
| **Headline result** | Maze2D average 119.5 vs 47.0 for IQL; Multi2D 129.4 vs 16.9, with the same model and no retraining |
| **Code** | Code and visualizations at diffusion-planning.github.io |

## Why this paper

In 2026 "diffusion" appears in half of the planning papers we read: learned samplers for sampling-based planners, driving planners, manipulation policies. Most borrow three moves from this paper. They generate the whole trajectory at once, they fix the start and goal by overwriting part of the sample, and they push the sample toward low cost with a gradient.

There is a direct link to learned-sampling parking planners. A learned committed trajectory distribution planner (IROS 2023) learns a distribution of committed trajectories and lets a sampling-based planner draw from it. If that network is ever replaced with a diffusion model, this paper tells you what such a model can promise and what it cannot.

It is also the gentlest place to learn the diffusion mechanics. The data are short arrays of numbers, not images, and the three operations (add noise, remove noise, steer) can each be followed with a pocket calculator. This post walks through all three.

![Figure 1. The idea in one picture. Left: a noisy cloud of points between the gripper and the block. Middle: the cloud after some denoising. Right: a clean reaching trajectory. Solid arrows (left to right) are the learned denoising step p_θ(τⁱ⁻¹ | τⁱ); dashed arrows (right to left) are the fixed noising step q(τⁱ | τⁱ⁻¹). (From the paper.)](fig6.jpg)

## Before you read

- **Trajectory optimization.** Given a dynamics model s_{t+1} = f(s_t, a_t) and a reward r(s_t, a_t), find the action sequence that maximizes the total reward over a horizon T. Model predictive control (MPC) repeats this: plan, execute the first action, plan again. This "plan, do one step, replan" loop is also called receding-horizon control.
- **Shooting methods (random shooting, CEM, MPPI).** The simplest optimizers. Sample many action sequences, roll each forward through the model, keep or reweight the best ones. They fail when the reward appears only at a distant goal, because no sampled rollout ever reaches it, so every sample scores zero and there is nothing to improve on.
- **Offline reinforcement learning (RL) and the D4RL score.** Offline RL learns a controller from a fixed log of past behavior, with no new interaction. D4RL is the standard benchmark suite. Its scores are **normalized**: 0 is a random policy and 100 is a reference expert, so 120 means "better than the expert that defined the scale".
- **Gaussian noise.** A random number ε drawn from N(0, 1) is near zero most of the time and rarely beyond ±3. "Adding noise at level σ" means x + σ·ε. When σ is tiny, x is barely changed. When σ is much larger than x, the result is noise with almost no trace of x.
- **A diffusion model, in both directions.** The **forward** (noising) direction is fixed and needs no learning: take a real data sample and add a little Gaussian noise, N times, until nothing but noise is left. The **reverse** (denoising) direction is learned: a network looks at a noisy sample and estimates the noise in it, so a little of it can be removed. To generate, start from pure noise and apply the reverse step N times (tens to hundreds). The result looks like a new sample from the training data.
- **Two clocks.** This paper has two kinds of "time". The **planning timestep** t (subscript) runs along the trajectory: s₀, s₁, …, s_T. The **diffusion step** i (superscript) counts how noisy the whole trajectory is: τᴺ is pure noise and τ⁰ is clean. One denoising step changes i by one and touches every t at once.
- **Classifier guidance and inpainting.** Two tricks from image generation. Guidance: at every denoising step, nudge the sample along the gradient of a classifier, so the result looks like "a cat" and not just any image. Inpainting: keep some pixels fixed to known values and let the model fill in the rest consistently.

## The problem

The classic recipe for data-driven control is "learn a model, then plan with it". The paper's starting point is that this combination rarely works as described.

| Approach | How it works | Where it fails |
|---|---|---|
| Learned one-step model + strong optimizer | Searches for actions that maximize reward inside the learned model | Exploits model errors. The plans "look more like adversarial examples than optimal trajectories". |
| Learned model + shooting (random shooting, CEM, MPPI) | Samples action sequences, rolls them out, keeps the best | Myopic: with a reward only at a far goal, sampling rarely finds anything. One-step errors also compound over the rollout. |
| Model-free offline RL (CQL, IQL) | Learns a value function or policy from the dataset | Credit assignment over hundreds of steps is hard, and the policy is tied to one reward or goal. |

The paper's diagnosis: the model is built to predict the next state, and the planner is built for a perfect model. Neither was designed with the other in mind. The paper notes that, as a result, model-based RL methods in practice borrow more from model-free tools (value functions, policy gradients) than from trajectory optimization, and the ones that do plan online stay with simple gradient-free optimizers such as random shooting or CEM to avoid exploiting the model.

A second point is about time order. Predicting dynamics is **causal**: the present follows from the past. Planning can be **anti-causal**: what I do now depends on where I want to be later. If the goal s_T is given, the next state s₁ depends on both s₀ and s_T. A model that generates states in time order has the wrong structure for this, because when it writes s₁ it has not yet "seen" the far end of the plan.

The paper sets four requirements for a model that is meant for planning:

- Actions matter as much as states, because the output is a controller.
- Long-horizon accuracy matters more than one-step error.
- The model must not depend on the reward, so the same model can serve tasks it never trained for.
- Its plans, and not just its predictions, should improve with more data.

## Key idea

Stop separating model and planner. Train one generative model p(τ) over full trajectories τ = (s₀, a₀, s₁, a₁, …, s_T, a_T), and plan by sampling from a perturbed version of it:

```
p̃(τ) ∝ p(τ) · h(τ)
```

In words: "trajectories that look like the data" times "trajectories I want". A trajectory gets a high probability only if both factors are high.

- p(τ) is the diffusion model. It knows the dynamics and the typical behavior, and nothing about rewards.
- h(τ) carries the task: start at the current state, end at a goal, earn a high return, or several of these together.

One trained model therefore serves many tasks. Only h changes at test time.

**An analogy.** Think of drawing a route on a floor plan with a pencil. You pin two thumbtacks, one at the start and one at the destination, and begin with a random scribble between them. Then you go over the scribble many times, and each pass redraws short stretches so that each looks like a piece of a route people really walk. After enough passes the scribble is one walkable route. The thumbtacks are the inpainting. A friend saying "go past the café" at every pass is the guidance.

| | Classic model-based planning | Diffuser |
|---|---|---|
| What is learned | One-step dynamics | A distribution over whole state-action trajectories |
| Order of generation | Forward in time, step by step | All timesteps at once, refined over N denoising steps |
| Who plans | A separate optimizer (CEM, MPPI, …) | The sampling process itself |
| How the goal enters | A cost the optimizer must discover | Fixed entries of the sample (inpainting) |
| How the reward enters | The optimizer's objective | A gradient added at every denoising step (guidance) |

## How it works

```flow
1. Stack trajectories into arrays | Each logged trajectory becomes a 2D array: one column per timestep, states on top, actions below. No rewards needed.
2. Train the denoiser | Add noise to real arrays and train a temporal U-Net to predict that noise.
3. Train a guide (optional) | A second network J_φ predicts the return of a noisy trajectory. Only needed for reward maximization.
4. Start from noise | Observe the state s, then draw a noise array with one column per timestep of the plan.
5. Denoise N times | Each step: predict the cleaner mean, shift it along the guide's gradient, sample, then overwrite the fixed entries.
6. Execute and replan | Run the first action, observe again, and repeat (receding horizon), warm-starting from the last plan.
```

![Figure 2. One denoising step. Each blue box is one timestep of the plan (state s and action a). The top row is noisier (superscript 1), the bottom row is one denoising step cleaner (superscript 0). Red marks the local receptive field: the prediction for timestep t uses only the neighbours t−1, t and t+1. The orange J on the right is the optional guide. (From the paper.)](fig1.jpg)

### Step 1: Stack trajectories into arrays

**Input:** an offline dataset of state-action sequences. **Output:** fixed-size arrays the network can train on.

The plan is a 2D array with one column per timestep. Each column stacks the state and the action of that timestep:

```
τ = [ s₀  s₁  …  s_T ]
    [ a₀  a₁  …  a_T ]
```

In words: a trajectory is a small image, T + 1 pixels wide, whose height is (state dimension + action dimension). For a 2D point robot with position, velocity and a 2D force command, each column would hold 6 numbers (our illustration of the shape; the paper does not list the dimensions).

Why include the actions? The paper's reason: the model is meant for control, so "the effectiveness of the controller derived from the model is just as important as the quality of the state predictions". For prediction purposes "the actions are simply additional dimensions of the state". Without them you would need a second model (an inverse dynamics model or a tracking controller) to turn planned states into commands.

Note what is **not** in the array: rewards. The diffusion model is trained on states and actions only, which is why it can be reused for new rewards later.

### Step 2: Train the denoiser

This step has three parts: how noise is added, what the network is asked to do, and what the network looks like.

**2a. Forward noising.** The paper cites the standard DDPM process (Ho et al., 2020) and does not write it out, so here it is. Let ᾱᵢ ("alpha-bar") be a number that falls from almost 1 at i = 0 to almost 0 at i = N. It is a different quantity from the guide scale α in Step 5. A noisy trajectory at diffusion step i is

```
τⁱ = √ᾱᵢ · τ⁰  +  √(1 − ᾱᵢ) · ε,      ε ~ N(0, I)
```

- τ⁰ is a clean trajectory from the dataset.
- ε is an array of independent standard Gaussian numbers, the same shape as τ⁰.
- √ᾱᵢ is how much of the data survives; √(1 − ᾱᵢ) is how much noise is mixed in.

In words: shrink the data a little and add noise, with the mix set by i. A two-line example for one entry of the array, a position of 2.0 m, at a step where ᾱᵢ = 0.5 and the drawn noise is ε = 0.6:

- τⁱ = 0.707 × 2.0 + 0.707 × 0.6 = 1.414 + 0.424 = 1.838.
- At a late step with ᾱᵢ = 0.01 the same entry would be 0.1 × 2.0 + 0.995 × 0.6 = 0.797: almost all noise.

The list of ᾱᵢ values is called the **noise schedule**. The paper uses the cosine schedule of Nichol and Dhariwal (2021), in which ᾱᵢ follows a squared-cosine curve, so the data fades out smoothly and is not destroyed in the first few steps.

**2b. The loss.** Pick a real trajectory τ⁰, pick a diffusion step i uniformly from 1…N, draw ε, build τⁱ as above, and train the network ε_θ to recover the noise:

```
L(θ) = E over (i, ε, τ⁰) of  ‖ ε − ε_θ(τⁱ, i) ‖²
```

In words: "given a noisy trajectory and how noisy it is, tell me the noise that was added". In the example above the network sees 1.838 (and its neighbours in the array) plus i, and the correct answer for that entry is 0.6.

Why predict the noise and not the clean trajectory? The two are equivalent: once you know ε you can solve the noising formula for τ⁰, here (1.838 − 0.707 × 0.6) / 0.707 = 2.0. The paper notes in the appendix that control performance "was not substantially affected by the choice of predicting noise ε versus uncorrupted data τ⁰".

How can a network know the noise? It cannot know it exactly. It learns what clean trajectories look like (smooth, consistent with the dynamics, similar to the logged behavior), and whatever in τⁱ does not fit that picture must be noise. A position that jumps 5 m in one step when the data never moves more than 2 m is mostly noise.

**2c. The network: a temporal U-Net.** The paper derives the architecture from three requirements.

1. **Non-autoregressive.** All timesteps are predicted together, because planning is anti-causal.
2. **Temporally local.** One denoising step only makes each timestep consistent with its neighbours (the red part of Figure 2). Global coherence comes from repeating local fixes many times.
3. **Convolutional along time, not along features.** A pattern shifted in time is still the same pattern, but state dimension 3 and state dimension 7 are not interchangeable.

The result is the U-Net familiar from image diffusion, with the 2D convolutions replaced by 1D temporal convolutions.

![Figure A1 (appendix). Left: the U-Net. Each bar is a stage; the bars get shorter and then taller again, and the lines over the top are skip connections. Right (the red dashed box, enlarged): one residual block. The noisy trajectory x passes through a 1D convolution; the diffusion step t goes through a fully connected (FC) layer and is added in; then group norm (GN) and Mish, a second convolution, and a skip connection from the input. (From the paper.)](fig9.jpg)

Read Figure A1 from the right. The network has to know *how noisy* its input is, since the same array should be treated differently at i = 2 and at i = 90. That is the "t → FC layer → ⊕" path: the diffusion step is embedded by one fully connected layer and added to the activations of the first convolution in every block. (The figure calls the diffusion step t; in the text it is i.)

Settings from Appendix C:

| Item | Value |
|---|---|
| Architecture | U-Net with 6 residual blocks; each block has two temporal convolutions with group norm and Mish |
| Optimizer | Adam, learning rate 4e-5, batch size 32 |
| Training length | 500k steps |
| Diffusion steps N | 20 for locomotion, 100 for block stacking (not listed for Maze2D) |
| Horizon T | 32 locomotion; 128 block stacking and U-Maze; 265 Medium maze; 384 Large maze |
| Training hardware and time | Not stated |

Since the network is fully convolutional, the plan length is set by the width of the noise array you feed in, not by the architecture. The paper says it "can change dynamically during planning if desired".

### Step 3: Train a guide (optional)

**Input:** the same trajectories, now with their rewards. **Output:** a network J_φ that maps a (noisy) trajectory to one number, its predicted cumulative reward.

J_φ has "the structure of the first half of the U-Net", followed by a linear layer that outputs a scalar. It is trained on noisy trajectories τⁱ, because during sampling it will be asked about half-denoised plans, not clean ones. The return uses a discount factor of 0.997; the paper found planning "fairly insensitive" to the discount above 0.99.

This step is skipped when the task is only "reach this goal" (Maze2D), which needs inpainting alone. It is the only component that sees rewards, and it is small compared to the diffusion model. A new reward needs a new guide, not a new diffusion model.

### Step 4: Start from noise

**Input:** the current state s. **Output:** the starting array τᴺ.

Draw τᴺ ~ N(0, I): every entry of an array with (state + action) rows and one column per planning timestep is an independent standard Gaussian number. Then write the known values into it. The first state column is always set to s. For goal reaching, the last state column is set to the goal.

The width of this array is the planning horizon. Panel (c) of Figure 3 below shows this: a narrow noise array gives a short plan, a wide one a long plan, from the same weights.

### Step 5: Denoise N times

This is the planner. Algorithm 1 in the paper comes down to three operations, repeated for i = N, …, 1:

```
μ    ← μ_θ(τⁱ)                         (1) the denoiser's proposal
τⁱ⁻¹ ~ N( μ + α · Σ · ∇J(μ),  Σⁱ )     (2) shift by the guide, then sample
τⁱ⁻¹[s₀] ← s                           (3) write the current state back
```

**(1) The denoiser's proposal μ.** The network outputs the noise estimate ε_θ(τⁱ, i). The mean of the slightly cleaner trajectory follows in closed form (standard DDPM; the paper says only that μ_θ "can be solved in closed form"):

```
μ_θ(τⁱ, i) = ( τⁱ − βᵢ / √(1 − ᾱᵢ) · ε_θ(τⁱ, i) ) / √(1 − βᵢ)
```

Here βᵢ is the small amount of noise that forward step i added (ᾱᵢ is the product of all (1 − β) up to i). In words: subtract a fraction of the estimated noise, then rescale. Continuing the example with ᾱᵢ = 0.5, βᵢ = 0.1, τⁱ = 1.838 and a perfect estimate ε_θ = 0.6:

- μ = (1.838 − 0.141 × 0.6) / 0.949 = 1.753 / 0.949 ≈ 1.85.

The entry moved from 1.84 to about 1.85, a small step toward the clean value 2.0. Only a fraction of the noise is removed at each step, because the estimate is unreliable while the input is still very noisy. N small steps correct each other; one big step would commit to an early guess.

**(2a) Sampling.** The next trajectory is drawn from a Gaussian around the mean, with a fixed, step-dependent covariance Σⁱ that shrinks as i goes down. This fresh noise is what makes the output a *sample*: run the planner twice and you get two different plans.

**(2b) Guidance.** Where does the shift α · Σ · ∇J(μ) come from? The paper uses the "control as inference" trick. Define a binary variable O_t that says "timestep t is optimal", with probability

```
p(O_t = 1) = exp( r(s_t, a_t) )
```

In words: the higher the reward, the more likely the step counts as optimal. Asking for "a trajectory from the data distribution, given that every step is optimal" is then exactly p̃(τ) ∝ p(τ) · h(τ) with h(τ) = p(O_{1:T} = 1 | τ). The log of h is the sum of rewards, that is, the return J(τ).

Now look at one reverse step. Without the task it is a Gaussian N(μ, Σ). Multiply that Gaussian by h. If h is smooth, near μ its log is approximately a straight line with slope g = ∇J(μ). A Gaussian times the exponential of a straight line is again a Gaussian with the same covariance and a shifted mean:

```
p_θ(τⁱ⁻¹ | τⁱ, O_{1:T}) ≈ N( μ + Σ · g,  Σ ),      g = ∇J(μ) = Σ_t ∇ r(s_t, a_t) at μ
```

In words: take the mean the denoiser proposes and move it in the direction that raises the return, by an amount proportional to how uncertain this step still is (Σ). This is classifier guidance with "high return" in place of "class = cat". The algorithm adds a scale α to set the strength.

A numeric example for one entry: μ = 3.0, variance Σ = 0.04, gradient ∇J = 2.0 (the predicted return rises by 2 per unit of this entry), α = 0.1.

- Shift = 0.1 × 0.04 × 2.0 = 0.008, so the mean becomes 3.008.
- Early in denoising, with Σ = 0.5, the same gradient would shift it by 0.1.

So guidance is a gentle, repeated pull: strong while the plan is still vague and fading as the plan becomes sharp. If α is too small the reward is ignored. If α is too large the sample leaves the region where the diffusion model knows what a realistic trajectory looks like. The paper uses α = 0.1 for all tasks except hopper-medium-expert, where it is 0.0001. It also reports that a shorter horizon needs a smaller scale (for example 0.001 for a horizon of 4 on HalfCheetah).

Several objectives combine by adding their gradients. That is the "task compositionality" the paper claims, and the block-stacking experiments use two guides at once.

**(3) Inpainting.** A hard constraint such as "start at s" or "end at the goal" is an h(τ) that is infinite where the constraint holds and zero elsewhere (a Dirac delta). In practice this is one line: after every denoising step, overwrite those entries with the wanted values. Because each step makes neighbours consistent with each other, the fixed entries pull the neighbouring columns toward them, those pull their neighbours, and over N steps the whole plan bends to connect the fixed points. Even pure reward maximization needs this, because every plan must begin at the current state.

![Figure 6. Guided sampling on a locomotion task. Top row: early in denoising, the body poses along the horizon are a cloud of points. Middle: partly denoised. Bottom: a clean gait. All timesteps become sharp together. The plan is not built from left to right. (From the paper.)](fig4.jpg)

Figure 6 shows the consequence of doing all timesteps at once. Reading down, the *whole* horizon sharpens together. There is no moment when the first half of the plan is finished and the second half is still unknown.

### Step 6: Execute and replan

After N steps, τ⁰ is the plan. In the locomotion experiments the first action a₀ is executed, the new state is observed, and the whole procedure runs again (receding horizon). In Maze2D the sampled trajectory is used "as an open-loop plan".

Replanning from scratch at every control step costs N network evaluations each time. The paper's remedy is **warm-starting**: take the previous plan, run a small number of *forward* noising steps on it, then run the same number of denoising steps. The previous plan was already almost right, so there is no need to go all the way back to pure noise. Figure 7 in the Results shows the trade-off.

### What follows from this design

Four properties come out of the design. Figures 3a–3d show one each.

![Figure 3, panels (a) and (b). (a) Long-horizon planning under sparse reward: from left to right, a cloud of points becomes a path around the black wall from the start (circled dot) to the goal (star). (b) Stitching: the training data ("data") contains only straight-line trajectories in two directions; the sampled "plan" is a V shape that joins two of them where they cross. (From the paper.)](fig2.jpg)

- **Long horizons (a).** The model is trained on whole trajectories, not on one-step error, so there is no rollout in which errors compound. A shooting method would have to stumble on the path around the wall by sampling.
- **Stitching (b).** Each step only enforces local consistency, so pieces of different training trajectories can be joined where they meet. No single training trajectory goes from this start to this goal.

![Figure 3, panels (c) and (d). (c) Variable-length plans: a short noise array τᴺ (left) gives short trajectories, a longer one (right) gives longer trajectories, from the same model. (d) A new reward at test time: the reward map on the left (never seen in training) pulls the plan on the right through its high-reward regions on the way from start to goal. (From the paper.)](fig7.jpg)

- **Variable length (c).** The horizon is the width of the input noise.
- **New rewards (d).** The reward enters only through h(τ), so a new reward needs no retraining of the diffusion model.

## Worked example

**Part 1. Inpainting on a toy aisle.** Toy numbers for illustration, not from the paper. A robot moves along a straight aisle. The plan has five timesteps and one state dimension, the position x in meters. The robot is at x = 0 and must end at x = 8. We fix the first and last entries (bold) and let the model fill in the three in between. In the training data, robots move about 2 m per step.

| Denoising step | x₀ | x₁ | x₂ | x₃ | x₄ |
|---|---|---|---|---|---|
| i = 20 (pure noise) | **0** | 5.1 | −2.3 | 9.4 | **8** |
| i = 10 | **0** | 2.9 | 3.1 | 6.8 | **8** |
| i = 0 (final plan) | **0** | 2.0 | 4.0 | 6.0 | **8** |

At i = 20 the middle entries are random. The pair (x₀ = 0, x₁ = 5.1) does not look like any neighbouring pair in the data, so the denoiser's noise estimate for x₁ is large and positive, and subtracting it pulls x₁ down. The same happens at the other end, where x₃ = 9.4 has overshot the goal. After each step the two fixed entries are written back, so the middle has to adapt to them, never the reverse. No search ran, and no reward was needed.

Now add guidance to the same toy. Suppose a guide prefers plans that pass x = 5 at the middle timestep (say a charging pad is there). Its gradient on x₂ is positive while x₂ < 5. At each denoising step the mean of x₂ is shifted up by α · Σ · ∇J before sampling, and the denoiser then adjusts x₁ and x₃ to stay consistent with the new x₂. The final plan might be 0, 2.4, 4.7, 6.4, 8: still close to 2 m per step, but bent toward the pad. Push α too high and the plan becomes 0, 2.5, 5, 6.5, 8: it hits the pad exactly, but with uneven steps of 2.5 m and 1.5 m that look less like the data.

**Part 2. The Large maze from the paper.** The task is Maze2D-Large from D4RL. A point mass must reach a goal, and the reward is 1 at the goal and 0 everywhere else.

![Figure 4. Planning as inpainting in Maze2D. Rows: U-Maze, Medium, Large. Left to right: the denoising process. The circled dot (start) and star (goal) are fixed from the beginning. The cloud of points between them contracts into one path that goes around the black walls. (From the paper.)](fig3.jpg)

| Step | What happens |
|---|---|
| Training data | A controller driving to and from randomly chosen locations. The data is undirected: it was not collected for this goal. |
| Input | Start and goal positions, written into the plan array. |
| Noise | An array with 384 columns (the horizon for the Large maze). |
| Denoising | The points drift from "everywhere" to a band between start and goal, then to a single line (bottom row of Figure 4). |
| Output | One trajectory through the corridors, executed as an open-loop plan. |
| Score | 123.0 ± 6.4, where 100 is a reference expert. IQL gets 58.6, and MPPI with the true dynamics 5.1. |

Look at the second column of Figure 4. Already at this early stage the points avoid most of the black cells and gather in a band, even though no individual point is yet in the right place. The corridor structure is in the weights, and the two fixed endpoints select which corridor sequence is used. There is no search here: no tree, no frontier, no cost-to-go.

## Results

Three experiments, all in simulation. Scores are **normalized**: 100 is a reference expert (in block stacking, a perfectly executed stack) and 0 is a random policy. For Diffuser, ± is the standard error over 150 planning seeds (stated for the locomotion table).

**1. Long horizon, sparse reward (Maze2D).** Diffuser fixes start and goal by inpainting and follows the sampled plan open-loop. The baselines also know the goal: it is the only state in the dataset with non-zero reward.

In **Multi2D** the goal is resampled at the start of every episode. The same Diffuser model is used with no retraining, and only the fixed goal entry changes. IQL is retrained as a goal-conditioned policy with hindsight relabeling (during training, a state reached later in the same trajectory is treated as if it had been the goal), and CQL was not run. Each cell lists U-Maze / Medium / Large.

| Method | Maze2D (fixed goal) | Multi2D (random goal) |
|---|---|---|
| MPPI (true dynamics) | 33.2 / 10.2 / 5.1 | 41.2 / 15.4 / 8.0 |
| CQL | 5.7 / 5.0 / 12.5 | – |
| IQL | 47.4 / 34.9 / 58.6 | 24.8 / 12.1 / 13.9 |
| **Diffuser** | **113.9 / 121.5 / 123.0** | **128.9 / 127.2 / 132.1** |

| Average | MPPI | CQL | IQL | Diffuser |
|---|---|---|---|---|
| Maze2D | 16.2 | 7.7 | 47.0 | **119.5** |
| Multi2D | 21.5 | – | 16.9 | **129.4** |

**2. Test-time flexibility (block stacking with a Kuka arm).** All methods train on 10,000 demonstrations generated by PDDLStream (a task-and-motion planner). The reward is 1 for each successful placement and 0 otherwise. One Diffuser model handles three tasks that differ only in h(τ).

![Figure 5. Block stacking with a Kuka arm. Left: the start, with the arm upright and four blocks on the table. Right: after execution the blocks are stacked; the strings of beads trace the path the arm's end travelled. (From the paper.)](fig8.jpg)

- **Unconditional stacking** (build the tallest tower): sample from the unperturbed model, which imitates the PDDLStream controller.
- **Conditional stacking** (a given block order) and **Rearrangement** (match a reference layout): two guides are added together. The first, h_match, is a classifier trained on the demonstrations that says, per timestep, whether a state shows block A on top of block B; it pushes the final state toward the goal configuration. The second, h_contact, is the sum over the first 64 timesteps of −‖c − 1‖², where c is the state dimension that flags contact between the arm and block A. In words: "be in contact with block A early in the plan".

| Task | BCQ | CQL | Diffuser |
|---|---|---|---|
| Unconditional stacking | 0.0 | 24.4 | **58.7 ± 2.5** |
| Conditional stacking | 0.0 | 0.0 | **45.6 ± 3.1** |
| Rearrangement | 0.0 | 0.0 | **58.9 ± 3.4** |
| Average | 0.0 | 8.1 | **54.4** |

**3. Offline RL (D4RL locomotion).** Three robots (HalfCheetah, Hopper, Walker2d) times three data qualities. In D4RL, "Medium" is data from a partly trained policy, "Medium-Replay" is the replay buffer collected while training up to that level, and "Medium-Expert" mixes medium and expert data (D4RL's definitions; the paper does not restate them). Diffuser uses return guidance plus inpainting of the current state. Each cell lists HalfCheetah / Hopper / Walker2d.

| Method | Medium-Expert | Medium | Medium-Replay |
|---|---|---|---|
| BC | 55.2 / 52.5 / 107.5 | 42.6 / 52.9 / 75.3 | 36.6 / 18.1 / 26.0 |
| CQL | 91.6 / 105.4 / 108.8 | 44.0 / 58.5 / 72.5 | 45.5 / 95.0 / 77.2 |
| IQL | 86.7 / 91.5 / 109.6 | 47.4 / 66.3 / 78.3 | 44.2 / 94.7 / 73.9 |
| Decision Transformer | 86.8 / 107.6 / 108.1 | 42.6 / 67.6 / 74.0 | 36.6 / 82.7 / 66.6 |
| Trajectory Transformer | 95.0 / 110.0 / 101.9 | 46.9 / 61.1 / 79.0 | 41.9 / 91.5 / 82.6 |
| MOPO | 63.3 / 23.7 / 44.6 | 42.3 / 28.0 / 17.8 | 53.1 / 67.5 / 39.0 |
| MOReL | 53.3 / 108.7 / 95.6 | 42.1 / 95.4 / 77.8 | 40.2 / 93.6 / 49.8 |
| MBOP | 105.9 / 55.1 / 70.2 | 44.6 / 48.8 / 41.0 | 42.3 / 12.4 / 9.7 |
| **Diffuser** | 88.9 / 103.3 / 106.9 | 42.8 / 74.3 / 79.6 | 37.7 / 93.6 / 70.6 |

Averages over the nine tasks:

| Method | Average |
|---|---|
| Trajectory Transformer (model-based) | 78.9 |
| CQL (model-free) | 77.6 |
| **Diffuser** | **77.5** |
| IQL (model-free) | 77.0 |
| Decision Transformer (return-conditioned) | 74.7 |
| MOReL / MBOP / MOPO (model-based) | 72.9 / 47.8 / 42.1 |
| BC | 51.9 |

How to read these numbers:

- **Maze2D is the headline.** Average 119.5 against 47.0 for IQL, the best model-free method. Scores above 100 mean better than the reference expert.
- **MPPI has the true dynamics and still fails** (average 16.2). The difficulty of a long horizon is the search, not the prediction. This is the cleanest evidence in the paper that a better dynamics model alone would not help.
- **Changing the goal costs Diffuser nothing.** Its Multi2D average is 129.4. IQL drops from 47.0 to 16.9 when it has to be goal-conditioned.
- **Block stacking shows the value of test-time conditioning.** On the two tasks that need a specified outcome, both model-free baselines score 0. But note the absolute level: 45–59 out of 100 means Diffuser is far from a perfect stacker.
- **On standard locomotion Diffuser is competitive, not dominant.** 77.5 is level with CQL and IQL and slightly below Trajectory Transformer. It is weakest on HalfCheetah (42.8 and 37.7 on Medium and Medium-Replay, below most baselines). The paper says so itself: it performs "comparably to prior algorithms" but "worse than the best offline techniques designed specifically for single-task performance".
- **A telling control.** Using Diffuser only as a dynamics model inside MPPI performed "no better than random". The benefit comes from coupling the model and the planner, not from better open-loop prediction.

![Figure 7. Score on Walker2d Medium-Expert (vertical) against the planning time per step in seconds (horizontal, log scale), when each new plan is warm-started from the previous one. From right to left the number of denoising steps goes down. The score stays above 100 down to roughly 0.4 s and falls toward 85 below 0.1 s. (From the paper; the numbers are read off the plot.)](fig5.jpg)

**Speed.** Sampling is iterative, so planning is slow. With warm-starting (Step 6), the paper varies the number of denoising steps used for each new plan from 2 to 100 and reports that performance "suffers only minimally" at one tenth of the steps. In Figure 7, read the right-hand cluster (0.4–2 s, scores around 105–108) as "many steps" and the left-hand cluster (below 0.15 s, scores around 82–88) as "very few steps". The knee is around 0.4 s (read off the plot). The paper does not say what hardware these times were measured on.

## Limitations

- **Slow.** The authors say so themselves. Even with warm-starting, Figure 7 shows roughly 0.1 to 2 seconds per step, and the hardware is not given.
- **No hard guarantees.** Guidance and inpainting only bias the samples. Nothing ensures that a plan is collision-free or dynamically feasible between the fixed entries, and the paper reports no feasibility rate.
- **Bound to the data.** Stitching only recombines behavior that is in the dataset.
- **The environment is in the weights.** In Maze2D the walls are not an input. A model is trained per maze, so "generalization" means new goals in the same maze, not new mazes.
- **Simulation only.** No real robot, no images, no vehicle dynamics.
- **Guidance needs a differentiable, separately trained return model** J_φ, and the guide scale needed tuning (0.0001 instead of 0.1 on one task, and lower again for short horizons).
- **Open-loop in the maze.** The best results come from executing one long plan without feedback, which would not work in a changing scene. The paper does not describe how the open-loop plan is tracked.
- **No ablations of the design.** The three architectural requirements are argued, not tested: there is no comparison with an autoregressive or a non-convolutional variant, and no study of N or T.
- **An unclear detail.** The appendix lists N = 20 for locomotion, yet the warm-start study on a locomotion task varies the steps "from 2 to 100". The paper does not explain the difference. N for Maze2D is not listed at all.

## Questions you might have

**Q. Is Diffuser model-based or model-free? Where is the dynamics model?**
It is model-based in the sense that it learns how states and actions evolve, but there is no function you can call as s_{t+1} = f(s_t, a_t). The dynamics are implicit in p(τ): a trajectory whose consecutive states do not follow from each other simply has low probability, so the denoiser removes such inconsistencies as if they were noise. That is also why the paper's control experiment (Diffuser as a dynamics model inside MPPI) did no better than random: the model is good at producing consistent trajectories, not at rolling out arbitrary action sequences.

**Q. Why does guidance need a separate network J_φ? Why not use the true reward function?**
Two reasons. The guide is evaluated on half-denoised trajectories, where the true reward is not meaningful, so J_φ is trained on noisy trajectories directly. And the gradient ∇J must exist: a learned network is differentiable even when the true reward is a sparse 0/1 signal. In the maze, where the reward is exactly such a sparse signal, the paper skips guidance and uses inpainting alone.

**Q. What happens if the goal I inpaint cannot be reached within the horizon?**
The paper does not test this. Our reading: the sampler has no way to say "infeasible". It will still return an array whose first and last columns are what you fixed, and the columns in between will be the model's best compromise, probably with a physically impossible jump somewhere. This is the practical meaning of "no hard guarantees": a separate check is needed.

**Q. How is this different from Diffusion Policy, which came a year later?**
Diffuser models states and actions jointly, without conditioning on an observation, and steers the sample at test time with inpainting and guidance. It is a planner over a long horizon (up to 384 steps here). Diffusion Policy denoises only a short sequence of actions, conditioned on recent camera images, and replans often. It has no reward guidance and no goal inpainting; it is a closed-loop imitation policy. The noise-prediction loss and the denoising loop are the same in both.

**Q. Why does warm-starting work with one tenth of the steps?**
Consecutive plans in a receding-horizon loop are nearly the same: the new plan is the old one shifted by one step. So the old plan, lightly re-noised, is already close to a good sample, and a few denoising steps are enough to repair it. Starting from pure noise throws that information away. This is our reading; the paper gives the result (Figure 7) without an analysis.

**Q. What would I need to reimplement it?**
A dataset of state-action sequences cut into windows of length T; a 1D U-Net with 6 residual blocks and a diffusion-step embedding; the cosine noise schedule; the noise-prediction loss with Adam at 4e-5, batch size 32, for 500k steps; and the short sampling loop of Step 5. For reward maximization add a return predictor built from the first half of the U-Net. The authors' code is linked from diffusion-planning.github.io.

**Q. Does one denoising step really only look at the neighbouring timesteps?**
Figure 2 draws the dependency graph for "a diffusion model consisting of a single temporal convolution", which is the cleanest case. The real U-Net stacks several convolutions and downsamples in time, so its receptive field is wider than three timesteps (our reading of the architecture). The principle still holds: each step enforces consistency within a limited window, and the long-range structure comes from repeating that N times.

## Practical lens

**Where it fits a parking stack.** Parking maps neatly onto inpainting. The current pose is the first column, the slot pose is the last, and the model fills in the maneuver. Ichter et al. (2018) learned a distribution over single *states* with a CVAE to bias a sampling-based planner. Diffuser samples whole trajectories, which is closer to the idea of a learned committed trajectory distribution. The safe way to use it is the usual one for learned samplers: the learned samples guide a sampling-based planner, the planner still does collision checking and steering, and a share of uniform samples is kept for completeness.

**What would break on a real car.**

- **Nonholonomic feasibility is learned, not enforced.** A denoised path can contain a kink that no car can drive. It needs a repair step (continuous-curvature or Reeds-Shepp fitting) or a planner around it.
- **Gear changes.** A forward-reverse switch is a cusp in the path, and a denoiser that smooths locally will tend to round it off. Heading also needs a (cos θ, sin θ) encoding to avoid the wrap-around at ±π.
- **The map is not an input.** In Maze2D the walls are baked into the weights of a model trained for that one maze. A real garage changes every time a car parks, so the model must be conditioned on a local occupancy grid, which this paper does not do.
- **Runtime.** Tens of denoising steps per replan on an onboard computer. Warm-starting from the previous plan fits receding-horizon parking and should be the default.

**What you could try in a week.** Train a small temporal U-Net on (x, y, cos θ, sin θ) trajectories from a sampling-based planner's parking solutions, conditioned on a local occupancy grid, and inpaint the start and slot poses. Measure the fraction of samples that are collision-free and kinematically feasible. Then seed RRT\* with the samples and compare the time to the first solution against uniform sampling and against a CVAE sampler trained on the same data.

**Paper opportunity.** A diffusion version of a committed-trajectory framework for narrow spaces, in which the guarantee comes from the planner and not from the model. The diffusion-planner literature is crowded, so the contribution has to come from the setting (narrow space, multi-point turns, gear changes) and a real-car test.

**What a 2026 reader should take from it.** The vocabulary: a trajectory prior p(τ), constraints by inpainting, costs by guidance. Every diffusion planner since is a variation. Equally important is what the paper does not give: no feasibility guarantee, no completeness, no real-time rate. A classical planner is still the cheapest way to close the first two gaps.

## Key terms

- **Diffusion model**: a generative model that learns to turn random noise into data through many small denoising steps.
- **Forward (noising) process**: the fixed rule that mixes data with Gaussian noise, step by step; used only to make training examples (and for warm-starting).
- **Noise schedule**: the list of mixing weights ᾱᵢ that says how much data survives at each diffusion step; here a cosine schedule.
- **Noise-prediction loss**: train the network to output the noise that was added; the squared error between true and predicted noise.
- **Guided sampling**: adding the gradient of an objective (here, predicted return) to the mean of each denoising step to bias samples toward high reward.
- **Inpainting**: fixing some entries (start state, goal) and letting the model fill in the rest consistently.
- **Trajectory stitching**: combining pieces of different training trajectories into a new plan.
- **Receding horizon**: replan at every step and execute only the first action.
- **Warm-starting**: re-noising the previous plan a little and denoising it again, instead of starting from pure noise.
