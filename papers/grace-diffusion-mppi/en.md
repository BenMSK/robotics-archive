> **TL;DR** A diffusion policy trained on demonstrations knows several ways to reach a goal, but it knows nothing about an obstacle that appears after training. GRACE fixes each denoising step with one MPPI update: sample 1,000 variations around the step's predicted mean, score them with a yes/no collision check, and move the mean to their cost-weighted average. No gradient of the cost is needed. It reaches 83.3% success in 2D navigation and 93.3% on a simulated 7-DoF arm (best baselines 73.3% and 86.7%), and 43/45 on a real arm where the unguided policy gets 17/45.

| At a glance | |
|---|---|
| **Task** | Make a pretrained diffusion policy respect constraints that appear only at deployment (new obstacles, joint limits, self-collision), without retraining |
| **Input → output** | Current state, goal, a cost that can only be evaluated (not differentiated) → an action sequence of H steps |
| **Core idea** | At each of the last denoising steps, treat "diffusion mean × exp(−cost/λ)" as a posterior and estimate its mean with one MPPI-style weighted average of rollouts |
| **Tested on** | 2D point-mass navigation, simulated 7-DoF Franka Research 3 reaching, 30 trials each; a real FR3 placing an object on a shelf, 45 trials |
| **Headline result** | Success 83.3% (2D) and 93.3% (3D) in simulation; 43/45 on hardware with no obstacle collision, against 17/45 for the unguided prior |
| **Code** | Code and videos at rcilab.khu.ac.kr/grace (stated in the paper) |

## Why this paper

A learned trajectory generator is only useful on a real robot if it can cope with the thing that was not in the training data: a box left next to the shelf, a car parked across a line. Retraining for every such change is not an option, so the correction has to happen at inference time.

For diffusion policies the standard correction is **gradient guidance**: compute the gradient of a cost with respect to the trajectory and nudge every denoising step downhill. That needs a differentiable cost. Many of the most trusted checks are not differentiable. An exact collision check answers yes or no. A joint limit is a hard threshold. A simulator rollout is a black box.

Sampling-based control (MPPI) has never needed gradients. It tries many perturbed control sequences and averages the good ones. This paper shows that one MPPI update fits exactly into one denoising step, and gives the reasoning for why that is the right thing to compute, not just a trick that happens to work.

For parking the paper is interesting from two sides. It is a clean recipe for combining a learned trajectory distribution with a classical sampling-based correction, which is the theme of learned-sampling planners. And its failure analysis says honestly when the combination stops working.

## Before you read

- **Diffusion policy at inference time.** The policy outputs a whole action sequence U of H future actions. It starts from pure Gaussian noise U(N) and refines it over N denoising steps down to U(0). At step i a network looks at the current noisy sequence and predicts a mean μ(i); the next sequence is drawn from a Gaussian around that mean with a covariance Σ(i) fixed by the noise schedule. Σ(i) shrinks toward zero as i goes to 1, so late steps barely move.
- **Multimodal.** Trained on demonstrations that pass an obstacle sometimes on the left and sometimes on the right, a diffusion model keeps both options, where a plain regression would average them into a path through the obstacle. Which mode comes out depends on the random noise.
- **Guidance.** Any method that changes the denoising steps at inference time to favor low-cost outputs, without touching the network weights. The classic form subtracts a multiple of the cost gradient from the mean μ(i).
- **MPPI (Model Predictive Path Integral control).** Take a nominal control sequence. Add Gaussian noise to make K candidates. Simulate ("roll out") each one with a model and compute its cost J. Give each candidate the weight exp(−J/λ), normalize, and take the weighted average as the new control sequence. The temperature λ sets how picky the weighting is: small λ means almost only the best sample counts.
- **Score.** The gradient of the log of a probability density. It points toward where the density is higher. "Score ascent" means taking a step in that direction.

## The problem

The task is fixed: a pretrained diffusion prior, and a cost J that encodes deployment-time constraints. The question is how to combine them. The paper's related work and baselines cover the following families.

| Approach | How it works | Where it fails |
|---|---|---|
| Sampling planners with no prior (CEM, MPPI) | Optimize a goal cost plus constraint costs by sampling | No knowledge of good detours; goal-driven samples prefer near-straight routes and get trapped in local minima |
| Gradient guidance inside denoising (MPD, EDMP, DynaGuide) | Shift each reverse mean along −∇J | Needs a differentiable cost; a local gradient can lower the collision cost without leading to a feasible passage |
| Optimization after denoising (gradient or MPPI) | Generate a trajectory, then refine it | The generated trajectory stays a fixed reference, and large deviations from it are penalized even when an unseen obstacle requires them |
| Evolutionary search outside the loop (Diffusion-ES) | Score complete clean trajectories, mutate the best by partial re-noising | Relies on complete trajectories from the prior, which limits adaptation to unseen obstacles |
| Best-sample selection inside denoising (D-Cubed) | At each step keep only the lowest-cost candidate | Throws away the information in all other samples; with the shrinking schedule variance it also explores less and less |

The gap: a gradient-free method that works **inside** the denoising loop, uses **all** samples, and keeps exploring when the schedule variance has become tiny.

![Figure 1. Top: one guided denoising step. The diffusion model predicts a reverse mean (yellow path), MPPI rollouts around it (orange) give a cost-weighted posterior mean (cyan), and the next iterate is sampled near that (magenta). Bottom: four scenes with obstacles unseen in training; the trajectory moves away from the obstacle as denoising proceeds, drawn from dark to light magenta. Green and red markers are start and goal. (From the paper.)](fig1.jpg)

## Key idea

Split the job in two, as Figure 1 puts it. The diffusion prior answers "which way to go?". MPPI answers "how to stay safe?".

At a guided denoising step the diffusion model proposes a mean. GRACE asks: given this proposal **and** the fact that we want low cost, what is the best mean? By Bayes' rule the answer is the mean of "proposal Gaussian × exp(−cost/λ)". That product has exactly the form of the distribution MPPI was designed to average over, so its mean can be estimated with one round of MPPI: sample, roll out, weight, average. The diffusion step then continues from the corrected mean with its usual noise.

Two details make it work in practice. The samples are drawn with their own, wider covariance Σg, not with the shrinking schedule covariance. And every sample contributes in proportion to its weight, where earlier work kept only the best one.

**An analogy.** A taxi driver (the prior) knows three usual routes to the station. Today a street is closed (the unseen obstacle). At every intersection the driver names the turn they would normally take. A thousand scouts each try a slight variation of that turn and report back only one thing: blocked, or not. The driver takes the average of the unblocked variations, favoring those close to the original instinct, and drives on. Because the driver thinks again at the next intersection from the corrected position, the route can switch to another of the three usual ones, not merely bend around the closure.

| | Gradient guidance | Best-sample guidance | GRACE |
|---|---|---|---|
| Needs from the cost | A gradient | A value | A value |
| Update of the mean | μ − (step) · ∇J | Jump to the best sample | Weighted average of all samples |
| Exploration late in denoising | None beyond the gradient | Shrinks with the schedule | Kept by a separate covariance Σg |
| Noise after the update | Schedule covariance | — | Schedule covariance (unchanged) |

## How it works

```flow
1. Train the prior offline | A goal-conditioned diffusion policy learns from demonstrations that contain none of the deployment-time constraints.
2. Predict the reverse mean | At denoising step i the network gives the mean μ(i) of the next, less noisy action sequence.
3. Sample rollouts around it | Draw K = 1,000 perturbations from a wide Gaussian N(0, Σg), add them to μ(i), roll each out and evaluate the cost J.
4. Weight and average | Weights exp(−J/λ), normalized, give the guided mean as a weighted average of the perturbations.
5. Sample the next iterate | Draw U(i−1) around the guided mean with the usual schedule covariance Σ(i); repeat for the remaining steps.
6. Execute and replan | Run the first H_exec actions of the final sequence, then plan again from the new state.
```

![Figure 2. The whole pipeline. Left (green): the diffusion prior is trained offline on constraint-free demonstrations. Top (gray): at inference the action sequence is denoised from U(N) to U(0); the red curves show the distribution being pushed away from the unseen obstacle (dark circle). Bottom (yellow): the four operations inside one guided step, enlarged in the next two images. (From the paper.)](fig2.jpg)

### Step 1: Train the prior offline

This is a standard Denoising Diffusion Probabilistic Model (DDPM) on action sequences. A clean demonstration U(0) is corrupted in closed form:

```
U(i) = sqrt(ᾱ(i)) · U(0) + sqrt(1 − ᾱ(i)) · ε,      ε ~ N(0, I)
```

ᾱ(i) is the product of (1 − β(j)) over the noise schedule up to step i, so it falls from near 1 to near 0. In words: the noisy sample is a shrunken copy of the clean one plus noise, with more noise at higher i. A network ε_θ is trained to recover the noise:

```
L_diff = E ‖ ε − ε_θ(U(i), i) ‖²
```

Nothing about obstacles or constraints enters here. The paper calls this a guidance-independent prior: 10,000 planner-generated demonstrations for the 2D task, 20,000 obstacle-free feedback-tracking demonstrations for the arm. Two backbones are used, both goal-conditioned through FiLM layers: a 1D temporal UNet, and a lighter 1D residual CNN.

### Step 2: Predict the reverse mean

Generation runs the process backwards with a Gaussian step

```
p_θ(U(i−1) | U(i)) = N( μ(i), Σ(i) )
μ(i) = (1 / sqrt(α(i))) · ( U(i) − β(i) / sqrt(1 − ᾱ(i)) · ε_θ(U(i), i) )
```

In words: remove the predicted noise, rescale, and that is where the next sample should be centered.

The paper then rewrites this in a form that matters for the rest. The predicted noise is, up to a factor, the score of the noisy data distribution: s_θ = −ε_θ / sqrt(1 − ᾱ(i)). Substituting,

```
μ(i) ≈ U(i) + β(i) · s_θ(U(i), i)
```

So a denoising step is approximately "take a small step toward where demonstrations are more likely". This is the **score-ascent** view of diffusion.

### Step 3: Sample rollouts around it

First, the same view of MPPI. For a system x_{t+1} = f(x_t, v_t) and a control sequence V, the rollout cost is the running cost summed over the horizon plus a terminal cost. MPPI's optimal distribution is

```
q*(V) ∝ exp(−J(V) / λ) · N(V; Ũ, Σ)
```

a Gaussian reweighted by how cheap each sequence is. (The general form adds a control-prior term to J; the paper drops it for this argument, and so do we.) Its mean, estimated from K samples V_k = U + δU_k, is

```
U* = U + Σ_k w_k · δU_k,      w_k = exp(−J(V_k)/λ) / Σ_l exp(−J(V_l)/λ)
```

The paper shows this can be written as U* = U + Σ · ∇ log Ψ̄(U), where Ψ(U) is the expected weight exp(−J/λ) of samples around U. That is again a step along a score, this time the score of "how good is the neighborhood of U". Diffusion climbs toward likely trajectories, MPPI climbs toward cheap ones, and both do it with the same kind of step. That observation motivates combining them as a product of the two distributions.

**The posterior.** Let C be the event "the constraints are respected", with likelihood p(C | U) ∝ exp(−J(U)/λ). Bayes' rule on one reverse step gives

```
π(U(i−1) | U(i), C) ∝ exp(−J(U(i−1)) / λ) · N( U(i−1); μ(i), Σ(i) )
```

In words: what the prior proposes, reweighted by how cheap each candidate is. This has the same shape as q* above, with the Gaussian centered at the diffusion mean.

**Why a separate covariance.** To estimate this by sampling one would draw from N(μ(i), Σ(i)). But Σ(i) goes to zero as denoising finishes. All samples then sit almost on top of μ(i), and if μ(i) runs through an obstacle, so does every sample: there is nothing to reweight. GRACE therefore samples from an **exploration kernel** with the same mean and its own covariance:

```
r_g = N( μ(i), Σg(i) )
ρ(U(i−1) | U(i), C) ∝ exp(−J(U(i−1)) / λ) · N( U(i−1); μ(i), Σg(i) )
```

ρ is called the **guidance posterior**. When Σg is larger than Σ(i), the exploration kernel is the diffusion kernel blurred by extra Gaussian noise: same center, wider spread. When Σg = Σ(i), ρ is the plain posterior π again. The main 2D result appears to use Σg = diag(0.3²) and λ = 0.5: the first row of the sensitivity table has the same success and collision counts as GRACE (UNet) in the main table.

Figure 2's first two sub-panels show this on a one-dimensional sketch.

![Figure 2, bottom panel, steps 1 and 2. Left: the diffusion reverse mean (blue triangle) lies under the unseen obstacle. Right: MPPI samples (blue dots) are drawn from the wide exploration kernel (solid blue curve) centered at that mean. The dashed curve is the guidance posterior, the exploration kernel reweighted by cost: its mass sits on both sides of the obstacle, not under it. (From the paper.)](fig3.jpg)

**The cost that is evaluated.** For each sample the action sequence is rolled out into states x_t and scored. The obstacle term is

```
J_obs = Σ_t ( 1_obs(x_t) + Σ_o ( p_o(x_t) / ℓ_o )² )
```

1_obs is the exact binary collision indicator, 1 if state x_t collides and 0 otherwise. p_o = max(0, −d_o) is the penetration depth into obstacle o, from the signed distance d_o, and ℓ_o is a per-obstacle normalization length. The first part is the true constraint; the second is a soft penalty that gives a slope where the binary term is flat. The total is

```
J = w_obs · J_obs + w_prior · J_prior,      J_prior(V) = ‖ V − μ(i) ‖²
```

J_prior penalizes moving away from the diffusion mean. The paper's reason: the weighted average is driven by constraint costs only, so it can drift to trajectories that are safe but no longer head for the goal; the prior term holds it back. The goal itself is never in the cost, because the goal-conditioned prior already supplies it. (The baselines without a diffusion prior get an explicit goal cost in its place.) For the arm, the obstacle term is replaced by J_safe = w_obs J_obs + w_self J_self + w_floor J_floor + w_jl J_jl, adding self-collision, floor contact and joint limits. The weights are not listed in the paper; it points to the project page for the complete hyperparameters.

One sampling detail: each sample applies the same control perturbation at every time step of the horizon ("single-instance sampling"). A sample is therefore the mean sequence shifted by one constant offset, which keeps rollouts smooth and makes 1,000 samples go further.

### Step 4: Weight and average

The guidance posterior ρ has no closed form, because J contains binary terms, and it cannot be sampled directly. GRACE does not try to represent all of ρ. It looks for the Gaussian with the **schedule covariance** Σ(i) that is closest to ρ:

```
U*_g = argmin over ν of  KL( ρ ‖ N(ν, Σ(i)) )
     = E_ρ[ U(i−1) ]
```

The second line is a standard fact: when only the mean of the Gaussian is free, the forward-KL minimizer copies the mean of the target (moment matching). So only one quantity is needed, the mean of ρ. Written out,

```
U*_g = E[ U · exp(−J(U)/λ) ] / E[ exp(−J(U)/λ) ]      with U ~ N( μ(i), Σg(i) )
```

Both expectations are over the exploration Gaussian, which is easy to sample, and the unknown normalizer cancels. This is the MPPI formula. With K samples Ū_k = μ(i) + δU_k:

```
w_k = exp(−J(Ū_k)/λ) / Σ_l exp(−J(Ū_l)/λ)
Û(i−1) = μ(i) + Σ_k w_k · δU_k
```

In words: shift the diffusion mean by the weighted average of the perturbations. The estimate converges to the true posterior mean as K grows.

A small example. Toy numbers for illustration, not from the paper. Describe a trajectory by one number, its sideways offset δ from the diffusion mean, and let the unseen obstacle cover offsets from −0.05 to 0.5, so the mean itself (δ = 0) collides. Take five samples, cost J = 5 · [collides] + δ², and λ = 0.5.

| Sample δ | Collides? | J | exp(−J/λ) | Weight |
|---|---|---|---|---|
| −0.50 | no | 0.25 | 0.607 | 0.307 |
| −0.25 | no | 0.0625 | 0.883 | 0.447 |
| +0.10 | yes | 5.01 | 0.00004 | ≈ 0 |
| +0.35 | yes | 5.12 | 0.00004 | ≈ 0 |
| +0.60 | no | 0.36 | 0.487 | 0.246 |

Guided shift = 0.307 · (−0.50) + 0.447 · (−0.25) + 0.246 · (+0.60) = −0.117. The mean moves from inside the obstacle to just outside its left edge. No gradient was computed: the direction came from comparing which samples collided. Note also that the free sample on the far right pulls the average back toward the obstacle; one step is a compromise, and the method relies on repeating it over several denoising steps.

![Figure 2, bottom panel, steps 3 and 4. Left: after reweighting, samples under the obstacle have lost their weight (the solid blue curve has a dip there), and the weighted average gives the guidance posterior mean (green triangle), moved to the right of the original mean. Right: the projected reverse kernel (green curve) is a Gaussian centered at that new mean with the narrow schedule covariance; the next iterate (orange dot) is drawn from it. (From the paper.)](fig4.jpg)

**Effective sample size.** With weights w_k, the number of samples that effectively contribute is commonly computed as 1 / Σ w_k². In the toy table it is 1 / (0.307² + 0.447² + 0.246²) ≈ 2.8 of 5. The paper reports this quantity in its sensitivity study: with K = 1,000 it is 619 at λ = 0.5, 62 at λ = 0.005 and 1 at λ = 0.00005. At the smallest λ the "average" is a single sample.

**Link to gradient guidance.** If J happens to be smooth, linearize it around the mean: J(μ + δ) ≈ J(μ) + δᵀ∇J. Putting this into the formula above and completing the square gives

```
U*_g ≈ μ(i) − (1/λ) · Σg(i) · ∇J
```

In words: for a smooth cost, the weighted average of samples is a gradient step whose step size is the sampling covariance divided by the temperature. With Σg = Σ(i) this is exactly the one-step gradient guidance of MPD. Gradient guidance is thus a special case of GRACE, not a different method. In the toy setting, a slope ∇J = 2 with Σg = 0.3² = 0.09 and λ = 0.5 would give a shift of −(1/0.5) · 0.09 · 2 = −0.36.

### Step 5: Sample the next iterate

The guided step is completed by drawing

```
U(i−1) ~ N( Û(i−1), Σ(i) )
```

The mean carries the cost information; the covariance is the original schedule covariance. Keeping Σ(i) means the sample handed to the network at the next step has the noise level the network was trained to expect at that step. Using the wide Σg here would feed it sequences noisier than anything it saw in training (our reading of the paper's remark that the transition "remains in the same schedule-covariance family").

Guidance is applied only in the last Ng denoising steps: 10 for the 2D task and 5 for the arm. Earlier iterates are mostly noise, so rolling them out says little about collisions, and skipping them saves computation. The paper follows MPD in this. The total number of denoising steps N is not given in the paper.

### Step 6: Execute and replan

The output U(0) covers H steps; the robot executes the first H_exec and plans again. This is receding-horizon control, as in any diffusion policy.

| Setting | 2D point mass | 7-DoF FR3 (simulation) |
|---|---|---|
| Action | 2D velocity | Joint increment Δq |
| Training demonstrations | 10,000 | 20,000 |
| Planning horizon H / executed H_exec | 16 / 8 | 32 / 16 |
| Guidance samples K / guided steps Ng | 1,000 / 10 | 1,000 / 5 |
| Goal tolerance | 0.05 m | 0.03 rad |
| Step budget per trial | 1,000 | 5,000 |
| Obstacles at inference | Fixed (seen) + added (unseen) | 6 random, all unseen |

Everything runs on one NVIDIA GeForce RTX 4060 GPU.

## Worked example

**Part 1. One guided step with numbers.** This is the toy table in Step 4. To follow the full step: the network proposes a mean that passes through the new obstacle; five samples are spread around it with the wide Σg; two collide and get weight near zero; the weighted average shifts the mean by −0.117, just clear of the obstacle; the next iterate is drawn around that point with the small schedule noise; the network then denoises from there, and the next guided step repeats the correction. With the best-sample rule the mean would have jumped to δ = −0.25 on the strength of a single sample.

**Part 2. A real trial from the paper.** The task: a Franka Research 3 arm holds an object and must place it on one of three shelf levels. The prior was trained in a simulated copy of the workspace with no obstacles near the shelf. At deployment, pink boxes are placed next to it. Take the hardest condition, both obstacles present, with the bottom shelf as the target (Figure 6).

![Figure 6. The real experiment, third obstacle condition (both pink boxes). (a) The setup with overlaid arm poses; goals are on all three shelf levels and start and goal are shifted sideways at random. (b) GRACE: the arm detours around the boxes and places the object on the bottom shelf. (c) The unguided diffusion prior: the arm follows a motion it learned from demonstrations, which is now blocked by the boxes, and fails. (From the paper.)](fig9.jpg)

| Stage | Unguided prior | GRACE |
|---|---|---|
| Plan | Samples one of the demonstrated motions toward the bottom shelf | Same prior proposes the same kinds of motion |
| Guided steps | — | Rollouts that hit a box, the arm itself or the workspace bound get low weight; the mean shifts toward the free ones, step after step |
| Execution | Follows a demonstrated mode that the boxes block. Fail (panel c). | Detours around the boxes, releases the object on the shelf. Success (panel b). |
| Over 15 trials in this condition | 0 / 15 | 14 / 15; the one failure was a local minimum between the two obstacles |

Only three cost terms are added at inference on the real robot: obstacle, self-collision and workspace bound. The action here is the joint configuration q plus the gripper command, and the release is produced by the policy itself, not triggered from outside.

## Results

**Setup.** Two simulated tasks, 30 random trials each. In the 2D task (the point-mass environment from MPD) the prior is trained on a map with fixed obstacles, and extra obstacles are added at test time. In the 3D task the arm must reach a goal joint configuration among six randomly placed obstacles, none of which the prior ever saw. A trial succeeds if the target is reached within tolerance with no timeout and no safety violation. Simulated time does not advance while the planner computes.

![Figure 3. The two simulated tasks. (a) 2D navigation: gray obstacles were present in training, red ones are added only at inference. (b) The FR3 arm among randomly placed obstacles, all of them new at inference. (From the paper.)](fig5.jpg)

The baselines: **CEM**, **MPPI** and **DA-MPPI** (MPPI with annealed sampling variance) use no diffusion prior. **GG-DP** is gradient guidance inside denoising, following MPD; **PO-Grad** applies the gradient after denoising. **PO-MPPI** applies MPPI after denoising. **Diffusion-ES** is the evolutionary outer loop. **CEM-DP**, inspired by D-Cubed, keeps the lowest-cost candidate inside denoising. All diffusion baselines share GRACE's UNet prior, all guidance methods use the same number of guidance updates Ng, and all sampling methods use K = 1,000.

**2D navigation (30 trials).** Path length is averaged over successful trials only.

| Method | Success | Collision failures | Path length (m) |
|---|---|---|---|
| CEM | 8/30 (26.7%) | 0 | 1.247 ± 0.143 |
| MPPI | 8/30 (26.7%) | 0 | 1.241 ± 0.123 |
| DA-MPPI | 8/30 (26.7%) | 0 | 1.233 ± 0.120 |
| GG-DP | 18/30 (60.0%) | 12 | 2.302 ± 1.115 |
| PO-Grad | 18/30 (60.0%) | 12 | 2.657 ± 1.021 |
| PO-MPPI | 22/30 (73.3%) | 2 | 2.546 ± 1.340 |
| Diffusion-ES | 7/30 (23.3%) | 23 | 2.700 ± 0.832 |
| CEM-DP | 15/30 (50.0%) | 15 | 1.882 ± 0.636 |
| **GRACE (CNN)** | **25/30 (83.3%)** | 2 | 3.158 ± 1.379 |
| **GRACE (UNet)** | **25/30 (83.3%)** | 1 | 2.688 ± 1.224 |

**7-DoF arm (30 trials).** Failures are split by cause; times are in milliseconds.

| Method | Success | Failures: obstacle / self / joint limit / floor / timeout |
|---|---|---|
| CEM | 24/30 (80.0%) | 1 / 0 / 0 / 0 / 5 |
| MPPI | 23/30 (76.7%) | 2 / 0 / 5 / 0 / 0 |
| DA-MPPI | 23/30 (76.7%) | 6 / 0 / 0 / 0 / 1 |
| GG-DP | 13/30 (43.3%) | 8 / 2 / 3 / 1 / 3 |
| PO-Grad | 13/30 (43.3%) | 5 / 1 / 6 / 1 / 4 |
| PO-MPPI | 26/30 (86.7%) | 3 / 1 / 0 / 0 / 0 |
| Diffusion-ES | 12/30 (40.0%) | 16 / 0 / 0 / 2 / 0 |
| CEM-DP | 10/30 (33.3%) | 16 / 1 / 1 / 2 / 0 |
| **GRACE (CNN)** | **27/30 (90.0%)** | 2 / 0 / 0 / 0 / 1 |
| **GRACE (UNet)** | **28/30 (93.3%)** | 1 / 0 / 0 / 0 / 1 |

| Method | Computation time (ms) | Of which guidance (ms) |
|---|---|---|
| CEM | 153.45 ± 2.55 | — |
| MPPI | 29.88 ± 0.49 | — |
| DA-MPPI | 154.22 ± 2.49 | — |
| GG-DP | 1059.03 ± 7.98 | 644.57 ± 4.95 |
| PO-Grad | 956.02 ± 7.24 | 546.50 ± 3.12 |
| PO-MPPI | 629.35 ± 9.25 | 181.45 ± 1.68 |
| Diffusion-ES | 1664.35 ± 6.72 | 217.87 ± 0.70 |
| CEM-DP | 600.97 ± 16.19 | 181.55 ± 1.63 |
| GRACE (CNN) | 258.14 ± 2.92 | 181.66 ± 1.51 |
| GRACE (UNet) | 597.72 ± 7.87 | 181.36 ± 1.18 |

![Figure 5, first three frames (0 s, 1.5 s, 3 s). GRACE (UNet) on the simulated arm: it starts low, lifts, and reaches out between the spheres and the slabs. (From the paper.)](fig7.jpg)

![Figure 5, last two frames (4.5 s, 6 s). The arm stretches over the slab on the right and then settles at the target configuration, without violating any of the safety constraints. (From the paper.)](fig8.jpg)

**Sensitivity of GRACE (UNet) in 2D.** One setting is changed at a time.

| Update rule | λ | Σg | K | Success / collision / timeout |
|---|---|---|---|---|
| Weighted | 0.5 | diag(0.3²) | 1,000 | 25 / 1 / 4 |
| Weighted | 0.005 | diag(0.3²) | 1,000 | 21 / 2 / 7 |
| Weighted | 0.00005 | diag(0.3²) | 1,000 | 22 / 7 / 1 |
| Best sample | — | diag(0.3²) | 1,000 | 21 / 9 / 0 |
| Weighted | 0.5 | diag(0.3²) | 300 | 22 / 2 / 6 |
| Weighted | 0.5 | diag(0.3²) | 50 | 19 / 2 / 9 |
| Weighted | 0.5 | diag(0.1²) | 1,000 | 17 / 13 / 0 |
| Weighted | 0.5 | diag(0.7²) | 1,000 | 2 / 0 / 28 |

![Figure 4. Multimodality in 2D. (a) Average number of distinct trajectory modes per start–goal pair, over pairs with at least one success. (b) Three modes that GRACE (UNet) produced for one pair: the cyan route goes left around the red obstacles, the two dashed routes pass on the right, one tight and one wide. (From the paper.)](fig6.jpg)

**Real robot (45 trials per method).** Five trials per shelf level under each of three obstacle conditions.

| Condition | Unguided prior (UNet) | GRACE (UNet) |
|---|---|---|
| Low obstacle left of the shelf | 7/15 | 14/15 |
| Tall obstacle on the right | 10/15 | 15/15 |
| Both | 0/15 | 14/15 |
| Total | 17/45 | 43/45 |

How to read these numbers:

- **A prior matters in the maze, less so for the arm.** In 2D the prior-free planners succeed in only 26.7% of trials and never collide: they stop in local minima in front of obstacles. Their short paths (about 1.24 m) come from solving only the easy configurations. For the arm, where the goal is reached fairly directly, the same planners reach 76.7–80.0%.
- **Gradient guidance collides.** GG-DP and PO-Grad lose 12 of 30 trials to collision in 2D, and reach 43.3% on the arm with failures spread over every constraint type. The paper's reading: a local gradient lowers the cost without leading to a passage, and several safety gradients summed into one direction can conflict. Note that in 3D the gradient methods use a smoothed approximate geometry while the sampling methods use the exact one.
- **In the loop beats after the loop, mostly in 2D.** PO-MPPI spends the same guidance time (about 181 ms) and reaches 73.3% against GRACE's 83.3% in 2D, and 86.7% against 90.0–93.3% on the arm. The gap is larger where a whole different detour is needed.
- **Averaging beats picking.** The best-sample rule gives 9 collisions against 1 for the weighted rule, and CEM-DP fails by collision in 15 of 30 trials.
- **Σg has a narrow good range.** At diag(0.1²) there are 13 collisions (too little exploration); at diag(0.7²) there are none, but 28 of 30 trials time out (perturbations too broad to converge).
- **Fewer samples, more timeouts.** K = 300 gives 22/30 and K = 50 gives 19/30, with timeouts rising from 4 to 6 to 9.
- **Multimodality is kept, with a caveat.** The prior-free planners produce one mode. The paper gives 1.78 modes for Diffusion-ES, 2.40 for GRACE (CNN) and 3.70 for GRACE (UNet). Read off the plot, GG-DP, PO-Grad, PO-MPPI and CEM-DP lie between about 2.7 and 3.3, so GRACE (UNet) is the highest but GRACE (CNN) is below several baselines.
- **Longer paths are not worse planning.** GRACE's successful paths are the longest (2.69–3.16 m). The paper attributes this to solving harder configurations that need detours.
- **Speed.** The guidance itself costs about 181 ms. The rest is the denoiser: 598 ms in total with the UNet, 258 ms with the CNN. Plain MPPI takes 30 ms.
- **Execution horizon.** GRACE (UNet) keeps 93.3% for H_exec of 8, 16 and 32. The scene is static, so replanning less often costs nothing here.
- **Hardware.** No obstacle collision in any of the 45 GRACE trials. The two failures were a misplaced object (the arm cleared the obstacle) and a local minimum between the two obstacles. The unguided prior succeeds only where one of its learned motions happens to stay clear.

## Limitations

- **Authors: it fails when almost every sample is infeasible.** If nearly all rollouts violate the constraints, no sample is left to pull the mean away from collision. The remaining simulated failures are of this kind, or the step budget runs out. On hardware one trial ended in a local minimum between obstacles.
- **Small test sets.** With 30 trials one trial is 3.3 points, so 83.3% against 73.3% is three trials. Hardware has five trials per cell.
- **Not a guarantee.** The collision check enters as a cost. The output is a weighted average followed by a random draw, so nothing forces the final sequence to be collision-free. The 2D results still contain 1–2 collision failures.
- **The mean of a two-sided posterior can sit in the middle (our reading).** When free samples lie on both sides of an obstacle, their average can land between them, on the obstacle; the toy example shows the pull. The method depends on the prior term, on repeating the step and on the denoiser to commit to one side. Figure 2 draws exactly such a two-peaked posterior.
- **Static scenes.** Obstacles do not move, and simulated time is frozen during planning. With 258–598 ms per plan, moving obstacles would be a different problem. On hardware the paper triggers the next plan early, based on recent inference time.
- **Tuning.** The good range of Σg is narrow, and the weights w_obs, w_prior and the lengths ℓ_o are not in the paper. N is not stated either.
- **Baselines are the authors' versions.** CEM-DP is "inspired by" D-Cubed and DA-MPPI by DIAL-MPC. In 3D the gradient baselines see a different (smoothed) geometry than the sampling methods, so that comparison mixes method and cost.
- **Hardware compares only against the unguided prior.** None of the guided baselines is run on the real arm.
- **A model and known obstacles are assumed.** Rollouts need a forward model (here simple kinematics), and the cost needs the obstacle geometry at inference time. How the obstacles are perceived is outside the paper.

## Questions you might have

**Q. If the cost is only yes or no, where does the direction of the correction come from?**
From comparing many samples. Samples that collide get almost no weight, samples that do not keep theirs, so the weighted average of the perturbations points toward the free side. It is a gradient estimate built from function values only. The paper makes this precise: for a smooth cost the same average equals −(1/λ) · Σg · ∇J to first order.

**Q. Why not simply run MPPI on the finished diffusion output?**
That is the PO-MPPI baseline, with the same sampling cost. It reaches 73.3% in 2D against 83.3%. The paper's explanation is that the finished trajectory stays a fixed reference and deviations from it are penalized, while inside the loop each corrected iterate goes back into the denoiser, which can then move to a different demonstrated detour. On the arm, where small deformations are enough, the gap is smaller (86.7% against 90.0–93.3%).

**Q. Why sample with Σg and then add noise with Σ(i)? Why two covariances?**
They do different jobs. Σg decides how far the scouts look, and it has to stay wide late in denoising, when Σ(i) is nearly zero. Σ(i) is the noise the network expects on its next input. CEM-DP samples with the schedule variance and ends with 15 collision failures in 2D; GRACE with Σg = diag(0.1²) shows the same symptom (13 collisions).

**Q. Why keep a prior term in the cost if the samples are already centered on the prior mean?**
The paper's reason is that constraint costs alone can move the mean to a safe trajectory that no longer makes progress to the goal. Our reading of the mechanics: multiplying a Gaussian of covariance Σg by exp(−w_prior ‖δ‖²/λ) is the same as weighting with a narrower Gaussian, so the method explores widely but trusts nearby samples more.

**Q. Is this fast enough for real-time control?**
On an RTX 4060, one plan for the arm takes 258 ms with the CNN and 598 ms with the UNet, of which 181 ms is the guidance with 1,000 rollouts over 5 guided steps. That is acceptable for chunked execution in a static scene, which is what was tested. It is far from MPPI's 30 ms, and the simulations do not penalize planning time at all.

**Q. How is this different from D-Cubed or Diffusion-ES?**
D-Cubed also works inside the denoising loop, but passes on only the single lowest-cost candidate. Diffusion-ES works outside the loop on complete trajectories. GRACE stays inside the loop, averages all samples by weight, uses its own exploration covariance, and comes with a derivation (posterior, KL projection, moment matching) that says what the average is estimating.

**Q. What would I need to try it on my own robot?**
A pretrained diffusion policy that outputs action sequences, a forward model to roll actions out into states, a fast collision or constraint check, and a GPU that can evaluate about 1,000 rollouts per guided step. No retraining and no differentiable cost. The paper says code and the full hyperparameters are on the project page.

## Practical lens

**Where it fits a parking stack.** The split "learned distribution proposes, classical sampling corrects" is the same idea as a learned committed trajectory distribution planner (IROS 2023) and LA3T\* (T-ASE 2025), with the roles arranged differently. Those let a sampling-based planner draw from a learned distribution. GRACE lets a learned generator be corrected by a sampling-based controller at every denoising step. The practical attraction for a parking stack is the cost interface: a rectangle-against-occupancy-grid collision check, a curb flag or a "do not cross this line" rule can be used as they are, with no smooth surrogate.

**What would break on a real car.**

- **Narrow spaces.** The authors' own failure case is "nearly all sampled rollouts violate the constraints". A tight parking slot or a narrow aisle is that case by construction. Gaussian perturbations around one mean will rarely produce a feasible multi-point turn.
- **No guarantee.** A weighted average of safe trajectories is not itself checked. A final collision check and a fallback planner behind it would still be needed.
- **Sampling scheme.** One constant offset over the whole horizon suits a short reaching motion. A parking maneuver with a gear change needs perturbations that differ along the horizon.
- **Compute.** 258–598 ms per plan on a desktop GPU, with 1,000 rollouts per guided step, is well above an onboard budget, and the scene must stand still meanwhile.
- **Moving agents.** All tests are static. Other cars and pedestrians would need a prediction inside the rollout cost.
- **Perception.** The obstacle geometry is given. In a garage it comes from an imperfect map.

**What you could try in a week.** Use the released 2D point-mass code as it is and change two things: replace the point mass with a kinematic bicycle model in the rollout, and replace circles and boxes with a rectangular footprint against an occupancy grid, binary check only. Train the prior on paths from a sampling-based parking planner in obstacle-free or sparse lots, then add unseen parked cars at test time. Compare the unguided prior, GRACE and that planner on success, collisions and time, and log the effective sample size at every guided step to see how it behaves in front of a narrow gap.

**Paper opportunity.** The effective sample size is a free confidence signal: when it collapses, the prior and the constraints disagree. LA3T\* already adapts its biasing ratio to the network's confidence. A planner that adapts Σg, or hands over to a target-tree search, when the effective sample size drops would address exactly the narrow-space failure the authors report, and would be a natural bridge between diffusion guidance and adaptive learned sampling. A second direction is structured perturbations for nonholonomic maneuvers (sampling in curvature or in target-tree branches, not constant action offsets).

## Key terms

- **Diffusion policy**: a policy that produces an action sequence by denoising Gaussian noise over several steps, trained on demonstrations.
- **Reverse mean μ(i)**: the center of the Gaussian from which the next, less noisy sequence is drawn at denoising step i.
- **Guidance**: changing the denoising steps at inference time to favor low-cost outputs, without retraining.
- **MPPI**: sampling-based control that averages perturbed control sequences with weights exp(−cost/λ).
- **Temperature λ**: how sharply the weights favor low cost; a very small λ reduces the average to the single best sample.
- **Guidance covariance Σg**: the spread of the samples used for guidance, set independently of the diffusion schedule.
- **Guidance posterior**: the exploration Gaussian around the reverse mean, reweighted by exp(−cost/λ); GRACE estimates its mean.
- **Forward-KL projection (moment matching)**: approximating a distribution by a Gaussian of fixed covariance, which amounts to copying its mean.
- **Effective sample size**: 1 / Σ w_k², the number of samples that really contribute to a weighted average.
