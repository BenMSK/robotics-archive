> **TL;DR** Diffusion Policy treats the robot's next few actions like an image to be generated. It starts from random noise and denoises it, step by step, into a smooth action sequence, conditioned on the camera images. One policy can then hold several valid ways of doing a task, and training is stable. Across 15 tasks it improves on the best earlier imitation method by 46.9% on average, and on a real robot it pushes a T-block into place in 95% of trials where the baselines reach 20% at best.

> **Why it is a classic:** It made "generate an action chunk with a diffusion model, execute part of it, replan" the default recipe for robot learning. π0, many other VLAs and diffusion-based driving planners build on this pattern.

| At a glance | |
|---|---|
| **Task** | Imitation learning for robot manipulation from camera images (a visuomotor policy) |
| **Input → output** | The last 2 observation steps (images + robot pose) → the next 16 actions (end-effector position targets), of which about 8 are executed before replanning |
| **Core idea** | Generate the action sequence by conditional denoising diffusion instead of regressing it, and run it in a receding-horizon loop |
| **Tested on** | 15 simulated tasks from 4 benchmarks, plus 7 real tasks on a UR5 and Franka arms (Push-T, mug flipping, sauce pouring and spreading, 3 bimanual tasks) |
| **Headline result** | 46.9% average relative improvement in simulation; real Push-T 95% success vs 20% (LSTM-GMM) and 0% (IBC) |
| **Code** | Code, data and training details at diffusion-policy.cs.columbia.edu |

## Why this paper

Before 2023, imitation learning in robotics mostly meant regression: observation in, one action out, squared error against the demonstrator. That breaks as soon as two demonstrations of the same situation disagree. This paper is where the field stopped regressing actions and started generating them.

For a team that works on both manipulation and parking it matters twice. Humanoid manipulation can use the method as it is. And "learn a distribution over whole trajectories, then sample from it" is the same question a learned committed trajectory distribution planner (IROS 2023) asked for parking.

This post reads the extended journal version on arXiv (v5, March 2024). It adds a control-theory section, more ablations and three bimanual tasks to the RSS 2023 paper.

## Before you read

- **Behavior cloning (BC).** Learning a policy by supervised learning on demonstrations: the input is what the robot observed, the label is what the human did. A **visuomotor** policy is one whose input is camera images.
- **Multimodal demonstrations.** For the same situation there are often several different correct actions, for example going around an obstacle on the left or on the right. "Multimodal" here means "several peaks in the distribution of actions", not "several sensors". Each peak is called a **mode**.
- **A diffusion model (DDPM), training side.** Take a real data sample (here, a short sequence of demonstrated actions). Pick a noise level k at random, add Gaussian noise of that level, and ask a network to predict the noise that was added. Small k means a lightly corrupted sample, large k means almost pure noise. That is the whole training procedure.
- **A diffusion model, inference side.** Start from pure Gaussian noise. The network predicts the noise in the current sample, a part of it is subtracted, and a little fresh noise is added. After K rounds the sample looks like training data. Different starting noise gives a different sample.
- **Score and energy.** Picture the probability of actions as a landscape. The **energy** E(a) is the height (low energy = likely action). The **score** is the downhill direction, the gradient of the log-probability. A diffusion model learns the direction, not the height.
- **Receding horizon control.** Plan a sequence of future actions, execute only the first few, then plan again from the new observation. Model predictive control (MPC) works this way.
- **Position vs. velocity control.** The policy can output where the gripper should be (position) or how fast it should move (velocity). Most BC work before this paper used velocity.

## The problem

Predicting robot actions differs from ordinary supervised learning in three ways.

- **Multimodality.** To push a T-shaped block you can go around it on the left or on the right. A regression model averages the two and drives straight into the block.
- **Sequential correlation.** Consecutive actions must belong to the same plan. If "left" or "right" is chosen again at every step, the robot jitters between the two.
- **Precision.** Contact tasks need fine accuracy, so cutting the action space into coarse bins is not enough.

![Figure 1. Three ways to represent a policy. (a) Explicit: the network maps the observation o straight to an action, as one value, a mixture of Gaussians or a category. (b) Implicit: the network scores every (o, a) pair with an energy, and the action is the minimum. (c) Diffusion Policy: the network outputs a gradient field (blue arrows) and the action follows it for K iterations. (From the paper.)](fig3.jpg)

Figure 1 sorts the earlier methods into two families, and each fixed one of the three issues and paid for it elsewhere.

| Approach | How it works | Where it fails |
|---|---|---|
| Plain regression (explicit) | One action per observation, squared error | Averages the modes |
| Discretized actions (explicit) | Classification over action bins | The number of bins grows exponentially with the action dimension |
| LSTM-GMM, also called BC-RNN (explicit) | Outputs a mixture of Gaussians | The number of modes must be chosen in advance, and it tends to favor one mode |
| BET (explicit) | Clusters actions with k-means, then predicts a cluster and an offset | Each step is sampled independently, so it does not commit to one mode over time |
| IBC (implicit) | Learns an energy E(o, a) and takes the action with minimum energy | Training needs "negative" samples to estimate a normalizing constant, which makes it unstable |

The implicit family is the closest relative. In theory an energy function can represent any number of modes, so IBC "should possess similar advantages". The paper's argument is that it cannot be trained reliably in practice, and that diffusion gets the same expressiveness without the unstable part. The section "Why training is stable" below gives the reason.

## Key idea

Do not predict the action. Predict **how to make a noisy action sequence a little less noisy**, and repeat.

At run time the policy starts from Gaussian noise shaped like a sequence of future actions. It applies K denoising steps, each conditioned on the recent camera images. The output is a whole short trajectory, not one action.

**An analogy.** Picture a hilly landscape whose valleys are the action sequences seen in the demonstrations. Drop a ball at a random spot and let it roll downhill, with a little shaking. It ends in one of the valleys. The random drop point decides which valley (left of the block or right of it). The learned slope makes sure it ends in a valid one. And because the whole sequence is one point on this landscape, the ball cannot be "left" for the first action and "right" for the second.

The network learns the slope (the **score**), not the height. That is why the normalizing constant that makes IBC unstable never appears: it is a constant with respect to the action, so its gradient is zero.

| | Earlier BC policies | Diffusion Policy |
|---|---|---|
| Output | One action per step | A sequence of Tp future actions |
| Several valid behaviors | Averaged, or a fixed number of modes | Any number: the starting noise picks one |
| Consistency over time | Each step sampled on its own | The whole sequence is sampled together |
| Training signal | Regression, k-means or negative sampling | Mean squared error on predicted noise |
| Preferred action space | Velocity | Position |

The paper names three technical contributions that make this work on a physical robot: closed-loop action sequences (receding horizon), visual conditioning (images are an input, not something to generate), and a transformer variant of the denoising network.

## How it works

```flow
1. Collect demonstrations | A human teleoperates the robot. Images, robot poses and commanded actions are logged at 10 Hz.
2. Train the noise predictor | Corrupt a demonstrated action sequence with noise; the network learns to predict that noise given the observation.
3. Encode the observation | At run time the last To = 2 frames from each camera go through a ResNet-18, once per control cycle.
4. Start from noise | Draw a Gaussian noise array shaped like Tp = 16 future actions.
5. Denoise K times | The network predicts the noise given the observation features. Subtract part of it and repeat.
6. Execute a part and replan | Send the first Ta = 8 actions to the robot as position targets, then observe again and go back to step 3.
```

![Figure 2 (part a). Top left: the input is the last few camera images and robot poses, O_t. Bottom left: the output action sequence goes from scattered noise (A^K) to a clean push (A^0). Right: on the time axis, the policy reads O_t, predicts actions over the prediction horizon Tp, executes only the first block (a_t … a_t+3 in this drawing), then predicts again from O_t+4. (From the paper.)](fig1.jpg)

**Three horizons** appear in every step below, so fix them first (right half of Figure 2a).

| Symbol | Name | Meaning | Usual value |
|---|---|---|---|
| To | Observation horizon | How many past steps the policy looks at | 2 |
| Tp | Prediction horizon | How many future actions it generates | 16 |
| Ta | Action (execution) horizon | How many of those it executes before replanning | 8 |

On the real robots one step is 0.1 s (10 Hz), so the policy sees 0.2 s of the past, plans 1.6 s ahead and commits to 0.8 s (our arithmetic from the paper's settings).

### Step 1: Collect demonstrations

**Input:** a human operator and a robot. **Output:** a log of (images, robot pose, commanded action) at 10 Hz.

On the UR5 station the operator uses a 3Dconnexion SpaceMouse at 10 Hz. Two RealSense D415 cameras are used for the policy, downsampled to 320×240 at 10 frames per second. For the bimanual tasks the authors use a VR controller or a haptic device, because two SpaceMice at once were too hard for the operator.

Dataset sizes are small by today's standards: 136 demonstrations for real Push-T, and 200 proficient-human demonstrations per task in the Robomimic simulation benchmark.

Each demonstration is cut, in effect, into training windows: the To most recent observations and the Tp actions that followed them. One such window is one training example.

Two preprocessing details from the appendix matter in practice.

- **Normalization.** Each action dimension is scaled so its minimum and maximum map to [−1, 1]. The usual zero-mean, unit-variance scaling is avoided, because the sampler clips its prediction to [−1, 1] at each iteration and part of the action space would become unreachable.
- **Rotations.** With position control, the rotation part of the action uses the 6D rotation representation (two columns of the rotation matrix), which has no discontinuities.

### Step 2: Train the noise predictor

**Input:** a training window (observation O, clean action sequence A⁰). **Output:** a network ε_θ that estimates the noise in a corrupted action sequence.

**The loss.** Pick a denoising iteration k at random, sample a noise array ε^k "with appropriate variance for iteration k", add it to the clean actions, and train the network to recover it:

```
L = MSE( ε^k ,  ε_θ(O, A⁰ + ε^k, k) )
```

- A⁰ is the demonstrated action sequence (Tp steps).
- ε^k is the noise that was added; large for large k.
- ε_θ is the network. It sees the observation O, the corrupted sequence and the level k.

In words: "here is a corrupted plan and what the cameras saw; tell me what the corruption was". That is the whole loss. (The paper writes the corruption as a plain sum. In the standard DDPM the clean sample is also scaled down a little at high noise levels; the paper folds that into the schedule.)

A two-line example for one number, the x-target of the pusher at one future step. The demonstration says 0.30. At a middle noise level the drawn noise is +0.25, so the network sees 0.55, together with the other 31 corrupted numbers of the sequence and the camera features. Its target output for this entry is 0.25. If the image shows the block on the right, an x-target of 0.55 is implausible for "go around on the left", and the network learns to say so.

**Why condition on the observation and not generate it?** Diffuser, the earlier diffusion planner, modeled the joint distribution of states and actions. Diffusion Policy models p(A | O): the observation is an input and only actions are generated. The paper gives two benefits. The image encoder runs once per control cycle and not once per denoising step, which is what makes real-time control possible. And the vision encoder can be trained end-to-end with the policy.

**The noise schedule.** The noise levels follow the square cosine schedule from iDDPM (Nichol and Dhariwal, 2021), which the authors found to work best. Training uses 100 levels.

**Two network options for ε_θ.**

![Figure 2 (parts b and c). Left, CNN-based: the noisy action sequence A_t enters at the bottom and passes through 1D convolutions. At every layer the observation feature O_t (grey bar, with the iteration k) is turned by a linear layer into two numbers per channel, a and b, and the layer's features x become a·x + b. This is FiLM conditioning. The output at the top is the predicted noise, written ∇E(A_t); the blue loop is repeated K times. Right, transformer-based: the action tokens attend to the observation embedding through cross-attention; the grid shows the causal mask (each action sees itself and earlier actions only). (From the paper.)](fig7.jpg)

- **CNN (the default).** A 1D temporal U-Net adopted from Diffuser, with three changes: it is conditioned on the observation, it predicts only actions, and goal inpainting is removed (the paper says inpainting is incompatible with a receding prediction horizon). The conditioning method is **FiLM**, shown on the left of Figure 2b: for each convolution layer, a linear layer turns the observation feature into a scale a and a shift b per channel, and the features become a·x + b. For example, a channel with activation 2.0 and (a, b) = (0.5, −1) becomes 0.0: what the cameras see decides which features pass. The CNN works "out of the box" on most tasks. Its weakness: it smooths over actions that change quickly and sharply, such as velocity commands. The authors attribute this to the bias of temporal convolutions toward low-frequency signals.
- **Transformer ("time-series diffusion transformer").** Built on the minGPT architecture. The noisy actions are the input tokens, a sinusoidal embedding of k is prepended as the first token, and the observation embedding enters through cross-attention in every decoder block. It handles fast-changing actions better and gives most of the best state-based results, but it is more sensitive to hyperparameters.

The authors' recommendation: start with the CNN. Move to the transformer only if the task is complex or the actions change at a high rate.

**Settings (Appendix A).**

| Item | CNN version | Transformer version |
|---|---|---|
| Horizons To / Ta / Tp | 2 / 8 / 16 (real Push-T: Ta = 6) | 2 / 8 / 10 on Robomimic; 2 / 8 / 16 on Push-T |
| Denoising network size | 256 M parameters in simulation, 67 M on real robots | 9 M (80 M for Kitchen and real Push-T), 8 layers |
| Vision encoder size | 22 M per task (45 M for Transport) | 22 M (45 M for Transport) |
| Learning rate / weight decay | 1e-4 / 1e-6 | 1e-4 / 1e-3 (0.1 on Push-T) |
| Batch size | 256 (state inputs), 64 (image inputs) | same |
| Training length | 4,500 epochs (state), 3,000 epochs (image); real Push-T: 12 hours | same |
| Denoising iterations | 100 in training; 100 at inference in simulation, 16 on real robots | same |

Block Push is the exception (To = 3, Ta = 1): its demonstrations come from a scripted, Markovian oracle, and the authors found its best horizons "very different" from those of the human-teleoperated tasks. The learning rate follows a cosine schedule with a linear warm-up (500 steps for the CNN, 1,000 for the transformer). The authors also note that making the CNN larger always helped, so its size was limited only by compute. The training hardware is not stated.

### Step 3: Encode the observation

**Input:** the last To = 2 frames from each camera, plus the robot pose. **Output:** one feature vector O_t, computed once per control cycle.

The encoder is a standard ResNet-18 without pretraining, one per camera view. Each frame is encoded independently and the results are concatenated. Two modifications:

- **Spatial softmax pooling** replaces global average pooling. Average pooling answers "is this feature present somewhere?". Spatial softmax answers "where in the image is it?", which is what a pushing or grasping policy needs.
- **GroupNorm** replaces BatchNorm. Diffusion training keeps an exponential moving average (EMA) of the weights, and BatchNorm's running statistics do not mix well with it.

Images are randomly cropped during training (for example 84×84 → 76×76 in simulation, 320×240 → 288×216 on the real robots) and center-cropped at inference.

How many past frames? The appendix ablation (the paper's Figure 14) finds that state-based policies do not care, while image-based policies, especially the CNN, get worse with a longer observation horizon. To = 2 is "a good compromise": one frame gives no motion information, many frames hurt.

### Step 4: Start from noise

**Input:** nothing but a random seed. **Output:** A^K, an array of Tp × (action dimension) independent Gaussian numbers.

For Push-T the action is a 2D position, so the array is 16 × 2. The arm tasks have more columns: the paper's task table lists 7 action dimensions for a single arm and 14 for the two-arm Transport task.

This random start is one of the two sources of multimodality that the paper names. The initial sample "helps specify different possible convergence basins": which valley the ball is dropped near. The second source is the noise added during the iterations of Step 5.

### Step 5: Denoise K times

**Input:** A^K and the observation feature O_t. **Output:** A⁰, a clean sequence of Tp actions.

For k = K, K−1, …, 1 the update is

```
A^(k−1) = α · ( A^k  −  γ · ε_θ(O_t, A^k, k)  +  N(0, σ² I) )
```

- A^k is the current, still noisy action sequence.
- ε_θ(O_t, A^k, k) is the network's estimate of the noise in it.
- γ is a step size: how much of the estimated noise to remove.
- N(0, σ² I) is a little fresh Gaussian noise.
- α is a scale slightly below 1, which the paper says improves stability.
- α, γ and σ change with k. Together they are the **noise schedule**.

In words: remove a part of the estimated noise, shake a little, shrink a little, repeat. A numeric example for one entry (toy numbers for illustration, not from the paper): A^k = 0.80, the network says ε = 0.50, γ = 0.2, the fresh noise happens to be +0.03, α = 0.99.

- A^(k−1) = 0.99 × (0.80 − 0.2 × 0.50 + 0.03) = 0.99 × 0.73 = 0.72.

The paper points out that this is the same form as one step of noisy gradient descent, x′ = x − γ ∇E(x): the network plays the role of the gradient ∇E of an energy landscape, and γ is the learning rate. That is why Figure 1c draws the policy as a field of arrows, and why choosing α, γ, σ as functions of k "can be interpreted as learning rate scheduling".

**Making it fast enough.** One hundred network evaluations per plan is too slow for a robot. On real robots the authors switch to DDIM (Denoising Diffusion Implicit Models), a sampler that "decouples the number of denoising iterations in training and inference", so a model trained with 100 levels can be sampled with far fewer. The main text says 10 inference iterations give 0.1 s on an Nvidia 3080; the hyperparameter table in the appendix lists 16 for all real tasks.

### Step 6: Execute a part and replan

**Input:** the Tp = 16 predicted actions. **Output:** robot motion for Ta steps, then a new cycle.

Only the first Ta actions are sent to the robot. On the UR5 they are end-effector position targets at 10 Hz, linearly interpolated to 125 Hz by a low-level controller, with a safety limit of 0.43 m/s. Then the cameras are read again and the cycle restarts from Step 3 with fresh noise.

**Why not execute all 16, or only 1?** This is the trade-off between consistency and reactivity.

![Figure 5. Left: success relative to the best setting (0 is best) against the action horizon Ta, for Push-T (blue) and Square (grey). Both peak at 8: shorter is jittery, longer reacts late. Right: the same against latency, the number of steps between the last camera frame and the first executable action. Performance holds up to about 4 steps. (From the paper.)](fig4.jpg)

- **Too short (Ta = 1).** Every step draws a new plan from new noise, and two consecutive plans may pick different modes. The left panel of Figure 5 shows a loss of about 0.1 (Push-T) to 0.27 (Square) at Ta = 1 (read off the plot).
- **Too long (Ta = 64 or 128).** The robot follows a stale plan and cannot react; Square loses about 0.4 to 0.5 (read off the plot).
- **Idle actions.** Demonstrations contain pauses (the operator hesitates, or the task needs waiting, as when a ladle fills with sauce). A single-step policy can learn "when still, stay still" and freeze forever. A sequence covers the pause and what comes after it.

**Latency.** Because the plan extends into the future, the first few actions can be skipped if inference was slow. The right panel of Figure 5 shows no loss up to a latency of 4 steps in the simulated study.

**Why position targets?** This is the paper's most surprising practical finding.

![Figure 4. Change in success rate when the action space is switched from velocity to position, on Square (left group) and Kitchen p4 (right group). Dark and light grey (LSTM-GMM, BET) go down by roughly 0.2 to 0.3. Dark and light blue (Diffusion Policy CNN and transformer) go up; the CNN on Kitchen p4 gains almost 1.0, which means it roughly doubles. (From the paper; values read off the plot.)](fig8.jpg)

In Figure 4 the grey bars (baselines) point down and the blue bars (Diffusion Policy) point up. The authors offer two reasons and call them speculation. Position actions are more multimodal than velocity actions, which hurts methods that cannot represent several modes and does not hurt this one. And position errors do not compound over a sequence the way velocity errors do, so positions suit sequence prediction. The paper also finds velocity control more sensitive to latency.

### Why training is stable

This is the argument against IBC, and it is short. An implicit policy defines the action distribution through an energy:

```
p(a | o) = exp( −E(o, a) ) / Z(o)
```

Z(o) is the normalizing constant: the sum of exp(−E) over all possible actions, which cannot be computed. IBC estimates it from a handful of "negative" actions with an InfoNCE loss:

```
L = − log [ exp(−E(o, a)) / ( exp(−E(o, a)) + Σ_j exp(−E(o, ã_j)) ) ]
```

In words: make the demonstrated action a have lower energy than the sampled negatives ã_j. How good this is depends on which negatives were drawn, and the paper cites this inaccuracy as the known cause of instability.

Now take the gradient of the log-probability with respect to the action:

```
∇_a log p(a | o) = −∇_a E(o, a) − ∇_a log Z(o) = −∇_a E(o, a)  ≈  −ε_θ(a, o)
```

Z(o) does not depend on a, so its gradient is zero and it drops out. The noise-prediction network approximates this gradient directly. Neither training nor inference ever needs Z.

![Figure 6. Left: error of predicted actions on the training set, on real Push-T. Diffusion Policy (blue) decreases smoothly. IBC (grey) jumps up and down. Right: success rate in simulation during training. IBC oscillates, so which checkpoint you pick matters a lot. (From the paper.)](fig5.jpg)

Figure 6 is the practical consequence. With IBC you have to evaluate many checkpoints on the robot to find a good one. With Diffusion Policy the last checkpoint is fine, and that is what the real experiments use.

### A sanity check from control theory

Take a linear system s_{t+1} = A s_t + B a_t + w_t with demonstrations from a linear feedback law a_t = −K s_t (for example an LQR). For a prediction horizon of one step, the denoiser that minimizes the loss is

```
ε_θ(s, a, k) = (1 / σ_k) · [ a + K s ]
```

In words: the predicted noise is how far the action is from the feedback law, scaled by the noise level. It is zero exactly at a = −K s, and DDIM sampling converges there. So in the simplest case Diffusion Policy recovers the controller it was shown.

For longer horizons the optimal prediction is a_{t+t′} = −K (A − BK)^{t′} s_t. A scalar example (toy numbers for illustration, not from the paper): A = 1, B = 1, K = 0.5 and s_t = 4. The closed-loop factor is A − BK = 0.5, so the predicted actions are −2, −1, −0.5, … To output these the network must know the factor 0.5. The paper's conclusion: to clone behavior that depends on the state, the learner "must implicitly learn a (task-relevant) dynamics model".

## Worked example

**Part 1. One control cycle on the real Push-T robot.** The numbers are the paper's settings for this task; the durations in seconds are our arithmetic from them. A UR5 arm has to push a T-shaped block into a target outline with a small round tip, then move the tip to an end zone.

| Step | What happens |
|---|---|
| Observe | The last 2 frames from 2 cameras (320×240) and the tip position. |
| Encode | Each image goes through its ResNet-18 once. The features are fixed for this cycle. |
| Noise | A 16 × 2 array of Gaussian noise: 16 future steps, each an (x, y) target for the tip. |
| Denoise | 16 DDIM iterations. Each one predicts the noise and removes part of it. |
| Output | 16 tip positions at 10 Hz, which is 1.6 s of motion. |
| Execute | The first 6 positions (0.6 s; this task uses Ta = 6), interpolated to 125 Hz. |
| Repeat | New frames, new noise, new plan. |

![Figure 3. Push-T in simulation, many rollouts from the same start state. The blue dot is the tip, the grey T is the block, green is the target. Diffusion Policy goes left in some rollouts and right in others, and each rollout stays on its side. LSTM-GMM and IBC mostly choose one side. BET switches sides in mid-run and produces the tangle of lines. (From the paper.)](fig2.jpg)

Now run that cycle many times from one start state (Figure 3). The tip must get to the far side of the block, and both ways around are in the demonstrations. Diffusion Policy takes each way in some rollouts, because the starting noise differs. Within one rollout it does not switch, because the 16 actions are generated together. Compare the four panels: two clean bundles (Diffusion Policy), one bundle (LSTM-GMM and IBC, which lost a mode), and a tangle (BET, which has both modes but picks again at every step). Each panel shows 40 steps of rollout from the best checkpoint.

**Part 2. Someone moves the block.** In the real experiment the authors disturbed the robot in three ways.

![Figure 8. Three disturbances on the real robot (top: the moment of disturbance; bottom: what the policy did). Left: a hand waves in front of the camera for 3 seconds. Middle: the block is shifted during pushing. Right: the block is shifted after the robot has started to leave. (From the paper.)](fig6.jpg)

| Disturbance | What the policy did |
|---|---|
| Front camera blocked for 3 s by a waving hand | Some jitter, but it stayed on course and finished the push. |
| Block shifted during fine adjustment | It immediately replanned and pushed from the opposite direction. |
| Block shifted while the tip was heading to the end zone | It turned around, put the block back on the target, then went to the end zone. The paper notes this behavior was never demonstrated. |

This is the receding horizon at work. A plan is replaced after about 0.6 s, so the robot never follows an outdated plan for long.

## Results

**Simulation setup.** 15 tasks from 4 benchmarks, with state inputs and with image inputs. The baselines are LSTM-GMM, IBC and BET. The metric is success rate, except Push-T, which uses the fraction of the target area covered. Each method uses its best action space: position for Diffusion Policy, velocity for the baselines.

| Benchmark | Tasks | Notes |
|---|---|---|
| Robomimic | Lift, Can, Square, Transport, ToolHang | 200 proficient-human (ph) demos each; 300 mixed-skill multi-human (mh) demos for the first four. Transport uses two arms (14-D action). Square and ToolHang need high precision. |
| Push-T | Push a T block to a target | 200 demos, 2-D action, contact-rich |
| Multimodal Block Push | Push two blocks into two squares, any order | 1,000 scripted episodes; tests long-horizon multimodality |
| Franka Kitchen | Interact with up to 7 objects | Human demos, each completing 4 sub-tasks in arbitrary order |

Every cell below is "best checkpoint / average of the last 10 checkpoints", averaged over 3 training seeds and 50 start conditions. A footnote says that, because of a bug, only 22 start conditions were used for the Robomimic tasks, for all methods alike. "C" is the CNN version and "T" the transformer version.

**State inputs, baselines (the paper's Table 1)**

| Task | LSTM-GMM | IBC | BET |
|---|---|---|---|
| Lift ph | 1.00 / 0.96 | 0.79 / 0.41 | 1.00 / 0.96 |
| Lift mh | 1.00 / 0.93 | 0.15 / 0.02 | 1.00 / 0.99 |
| Can ph | 1.00 / 0.91 | 0.00 / 0.00 | 1.00 / 0.89 |
| Can mh | 1.00 / 0.81 | 0.01 / 0.01 | 1.00 / 0.90 |
| Square ph | 0.95 / 0.73 | 0.00 / 0.00 | 0.76 / 0.52 |
| Square mh | 0.86 / 0.59 | 0.00 / 0.00 | 0.68 / 0.43 |
| Transport ph | 0.76 / 0.47 | 0.00 / 0.00 | 0.38 / 0.14 |
| Transport mh | 0.62 / 0.20 | 0.00 / 0.00 | 0.21 / 0.06 |
| ToolHang ph | 0.67 / 0.31 | 0.00 / 0.00 | 0.58 / 0.20 |
| Push-T | 0.67 / 0.61 | 0.90 / 0.84 | 0.79 / 0.70 |

**State inputs, Diffusion Policy**

| Task | Diffusion Policy C | Diffusion Policy T |
|---|---|---|
| Lift ph | 1.00 / 0.98 | 1.00 / 1.00 |
| Lift mh | 1.00 / 0.97 | 1.00 / 1.00 |
| Can ph | 1.00 / 0.96 | 1.00 / 1.00 |
| Can mh | 1.00 / 0.96 | 1.00 / 0.94 |
| Square ph | 1.00 / 0.93 | 1.00 / 0.89 |
| Square mh | 0.97 / 0.82 | 0.95 / 0.81 |
| Transport ph | 0.94 / 0.82 | 1.00 / 0.84 |
| Transport mh | 0.68 / 0.46 | 0.62 / 0.35 |
| ToolHang ph | 0.50 / 0.30 | 1.00 / 0.87 |
| Push-T | 0.95 / 0.91 | 0.95 / 0.79 |

**Image inputs (the paper's Table 2; BET was not run)**

| Task | LSTM-GMM | IBC | Diffusion Policy C | Diffusion Policy T |
|---|---|---|---|---|
| Lift ph | 1.00 / 0.96 | 0.94 / 0.73 | 1.00 / 1.00 | 1.00 / 1.00 |
| Lift mh | 1.00 / 0.95 | 0.39 / 0.05 | 1.00 / 1.00 | 1.00 / 0.99 |
| Can ph | 1.00 / 0.88 | 0.08 / 0.01 | 1.00 / 0.97 | 1.00 / 0.98 |
| Can mh | 0.98 / 0.90 | 0.00 / 0.00 | 1.00 / 0.96 | 1.00 / 0.98 |
| Square ph | 0.82 / 0.59 | 0.03 / 0.00 | 0.98 / 0.92 | 1.00 / 0.90 |
| Square mh | 0.64 / 0.38 | 0.00 / 0.00 | 0.98 / 0.84 | 0.94 / 0.80 |
| Transport ph | 0.88 / 0.62 | 0.00 / 0.00 | 1.00 / 0.93 | 0.98 / 0.81 |
| Transport mh | 0.44 / 0.24 | 0.00 / 0.00 | 0.89 / 0.69 | 0.73 / 0.50 |
| ToolHang ph | 0.68 / 0.49 | 0.00 / 0.00 | 0.95 / 0.73 | 0.76 / 0.47 |
| Push-T | 0.69 / 0.54 | 0.75 / 0.64 | 0.91 / 0.84 | 0.78 / 0.66 |

**Multi-stage tasks, state inputs (the paper's Table 4).** For Block Push, pN is the frequency of pushing N blocks into the targets. For Kitchen, pN is the frequency of interacting with N or more objects.

| Method | Block Push p1 / p2 | Kitchen p1 / p2 / p3 / p4 |
|---|---|---|
| LSTM-GMM | 0.03 / 0.01 | 1.00 / 0.90 / 0.74 / 0.34 |
| IBC | 0.01 / 0.00 | 0.99 / 0.87 / 0.61 / 0.24 |
| BET | 0.96 / 0.71 | 0.99 / 0.93 / 0.71 / 0.44 |
| Diffusion Policy C | 0.36 / 0.11 | 1.00 / 1.00 / 1.00 / 0.99 |
| Diffusion Policy T | 0.99 / 0.94 | 1.00 / 0.99 / 0.99 / 0.96 |

**Vision encoder ablation (Square ph, CNN policy; the paper's Table 5).**

| Encoder (pretraining) | From scratch | Pretrained, frozen | Pretrained, fine-tuned |
|---|---|---|---|
| ResNet-18 (ImageNet-21k) | 0.94 | 0.58 | 0.92 |
| ResNet-34 (ImageNet-21k) | 0.92 | 0.40 | 0.94 |
| ViT-B/16 (CLIP) | 0.22 | 0.70 | 0.98 |

**Real Push-T (UR5, 136 demonstrations, 20 trials per method).** Success means the final overlap (IoU) with the target is at least the minimum over the human demonstrations. An episode ends when the tip stays in the end zone for more than 0.5 s or after 60 s. Each method trains for 12 hours and the last checkpoint is used (for IBC, the checkpoint with the lowest training error).

| Method | IoU | Success | Duration |
|---|---|---|---|
| Human demonstrations | 0.84 | 100% | 20.3 s |
| IBC, position | 0.14 | 0% | 56.3 s |
| IBC, velocity | 0.19 | 0% | 41.6 s |
| LSTM-GMM, position | 0.24 | 20% | 47.3 s |
| LSTM-GMM, velocity | 0.25 | 10% | 51.7 s |
| Diffusion Policy, transformer, end-to-end | 0.53 | 65% | 57.5 s |
| Diffusion Policy, pretrained ImageNet encoder | 0.24 | 15% | 55.8 s |
| Diffusion Policy, pretrained R3M encoder | 0.66 | 80% | 31.7 s |
| **Diffusion Policy, CNN, end-to-end** | **0.80** | **95%** | **22.9 s** |

![Figure 7. Real Push-T from the same start, one method per row; time runs left to right and the coloured line is the tip's path. The last column averages the final images over all trials: a sharp red T means consistent end states. Row 1 (Diffusion Policy, end-to-end): sharp T, marked A. Row 2 (Diffusion Policy with R3M): stuck at first (B), then recovers. Row 3 (LSTM-GMM): never reaches the end zone (C). Row 4 (IBC): leaves the block too early (D). (From the paper.)](fig9.jpg)

Look at the last column of Figure 7 first. For Diffusion Policy the averaged end image is one sharp T on the target. For LSTM-GMM and IBC it is a blur of T's and robot arms: every trial ended somewhere else.

**Other real tasks.** Mug flipping and the LSTM-GMM sauce runs use 20 trials. The number of Diffusion Policy sauce trials is not stated (79% is not a multiple of 5%).

| Task | Human | LSTM-GMM | Diffusion Policy |
|---|---|---|---|
| Mug flipping, success | 100% | 0% | 90% |
| Sauce pouring, IoU / success | 0.79 / 100% | 0.06 / 0% | 0.74 / 79% |
| Sauce spreading, coverage / success | 0.79 / 100% | 0.27 / 0% | 0.77 / 100% |

| Bimanual task | Demonstrations | Diffusion Policy success | Main failure |
|---|---|---|---|
| Egg beater | 210 | 55% | Egg beater starts out of the training range; crank handle missed or dropped |
| Mat unrolling | 162 | 75% | Missed first grasp, then repeats the same motion |
| Shirt folding | 284 | 75% | Missed grasps; cannot stop adjusting at the end |

The bimanual tasks have no baseline. They "worked out of the box" with the same hyperparameters.

**Data efficiency (appendix).**

![Figure 15. Performance against the number of training demonstrations (40 to 200), relative to the best point, for Push-T (left) and Square (right). Blue is Diffusion Policy, grey is LSTM-GMM. Blue is above grey at every size. On Push-T with 40 demonstrations Diffusion Policy loses about 0.17 and LSTM-GMM about 0.53. (From the paper; values read off the plot.)](fig10.jpg)

How to read these numbers:

- **What "46.9%" means.** For each column of Tables 1, 2 and 4 the authors take the best Diffusion Policy variant and the best baseline, compute the relative improvement (ours − baseline) / baseline, and average. It is not a gain of 46.9 percentage points. The appendix does not say which of the two checkpoint numbers is used. Our arithmetic from the printed tables: the last-10 averages over all 26 columns give 46.7%, close to the reported 46.858%; the best-checkpoint numbers give about 22%. The appendix also says "mh results ignored", but leaving the mh columns out gives 39.7%, so the reported number seems to include them.
- **Read the second number in each cell.** The best checkpoint is often 1.00 for everyone. The average of the last 10 checkpoints shows what you would get without hunting for a lucky checkpoint, and there the gap is clear: Transport ph (image) 0.93 vs 0.62, ToolHang ph (image) 0.73 vs 0.49.
- **Easy tasks are saturated.** On Lift and Can every method except IBC reaches about 1.00. The gap opens on long, precise or multi-human tasks: Square, Transport, ToolHang, Kitchen p4.
- **IBC collapses beyond the simplest tasks.** It is competitive only on Push-T (0.90 / 0.84 with state inputs), the task it was designed around, and near 0 on Robomimic.
- **The two variants are not interchangeable.** With state inputs the CNN gets only 0.50 on ToolHang and 0.36 / 0.11 on Block Push, below the best baselines (0.67 and 0.96 / 0.71), while the transformer gets 1.00 and 0.99 / 0.94. On real Push-T it is the reverse: CNN 95%, transformer 65%. "Start with the CNN" is a recommendation, not a guarantee.
- **A mismatch in the paper.** The text reports a 213% improvement on Kitchen p4. Table 4 gives 0.99 against 0.44 for BET, which is 125%. The 32% for Block Push p2 (0.94 vs 0.71) does match.
- **Pretrained vision encoders.** Frozen pretrained encoders are poor (0.40 to 0.70 in Table 5; ImageNet 15% and R3M 80% on real Push-T, against 95% end-to-end). Fine-tuning a pretrained encoder with a 10× smaller learning rate is as good as or better than training from scratch, and a CLIP ViT-B/16 reached 0.98 after only 50 epochs. A ViT from scratch fails (0.22), which the authors put down to limited data.
- **Idle time breaks the baselines.** In real Push-T, LSTM-GMM got stuck near the block in 8 of 20 trials and IBC left the block too early in 6 of 20. In sauce pouring, LSTM-GMM failed to lift the ladle after scooping in 15 of 20 trials. The authors deliberately did not remove idle actions from the training data.

## Limitations

- **Still behavior cloning.** The authors say so: it is only as good as the demonstrations and cannot use failed or suboptimal data.
- **Slower than one forward pass.** About 0.1 s per plan. Action chunks hide part of this, but the authors note it may not be enough for high-rate control.
- **No guarantees.** Nothing ensures that a sampled action sequence is feasible or collision-free. On the Franka station a separate mid-level controller enforces collision avoidance and joint limits, and the authors call it "particularly valuable for safeguarding the learned policy".
- **Favorable comparison setup.** Each method uses its best action space (position for Diffusion Policy, velocity for the baselines), and BET and IBC numbers are partly taken from their papers. The 46.9% picks the better of two Diffusion Policy variants per task.
- **Small real-world evaluation.** 20 trials per task, so one trial is 5 points. The bimanual tasks have no baseline, and the mug-flipping baseline was trained on "a subset of the same data".
- **Tabletop manipulation with fixed cameras.** There is no test in a new scene or with a new object, and each task needs its own demonstrations (136 for Push-T, up to 284 for shirt folding).
- **Inconsistent counts.** The paper gives 90 demonstrations for the sauce tasks in a table and 50 in the appendix. For Franka Kitchen the task table lists 656 demonstrations and the text says 566. The main text says 10 DDIM iterations, the appendix table 16.
- **Missing analysis.** There is no study of the number of denoising iterations against success, and the training hardware and time are given only for real Push-T (12 hours).

## Questions you might have

**Q. Fresh noise is added at every denoising step. Why does the plan not hop between "left" and "right" inside one rollout?**
Because the 16 actions are one sample. The noise moves the whole sequence around on the landscape of sequences, and a sequence that is half "left" and half "right" lies on a ridge between two valleys, where the learned gradient pushes it off to one side. Mode switching can still happen between two plans, at replanning time. That is why executing 8 steps per plan works better than executing 1 (Figure 5): fewer chances to switch, and the new observation already shows which side the robot is on.

**Q. Why not give LSTM-GMM more mixture components?**
The paper's point is that you have to choose the number of modes before training, and that even with enough components these models are "sensitive to hyperparameter tuning, exhibit mode collapse". Figure 3 shows it: LSTM-GMM ends up favoring one side. A second problem is independent of the number of components: the mixture is sampled per step, so consecutive actions can come from different modes.

**Q. How is this different from Diffuser?**
The paper lists the differences itself. Diffuser models states and actions jointly and plans by inpainting a goal and guiding with a reward. Diffusion Policy generates only actions, takes the observation as a condition through FiLM, drops inpainting, and replans in a receding horizon. In short, Diffuser is an offline planner in state space, and Diffusion Policy is a closed-loop imitation policy from pixels. The 1D temporal CNN is inherited from Diffuser.

**Q. Is 0.1 s per plan fast enough for a robot?**
For these tasks, yes, for three reasons. The policy runs at 10 Hz, and a low-level controller interpolates to 125 Hz (UR5) or about 1 kHz (Franka). Each plan covers 16 steps and 8 are executed, so inference is needed only every 0.8 s. And the latency study shows no loss up to 4 steps of delay. For tasks that need feedback at hundreds of hertz, the authors say this may not be enough.

**Q. CNN or transformer: which one should I use?**
Start with the CNN: it needs little tuning and its best hyperparameters are the same across tasks. Switch to the transformer if the actions change fast (velocity control) or the task is long and multi-stage and the CNN underperforms, and expect to tune attention dropout and weight decay per task. The tables support both halves of that advice: the transformer rescues state-based ToolHang and Block Push, and the CNN wins on real Push-T.

**Q. Why does position control help here when everyone else used velocity?**
The authors speculate, and say so. A position target such as "be at this point" has several distinct valid values (left of the block, right of the block), so it is strongly multimodal; a velocity near zero is ambiguous in a milder way. Methods that cannot represent modes prefer velocity for that reason. Diffusion Policy can represent the modes, so it gets the benefits of position: errors do not accumulate along the sequence, and a delayed position target is still correct.

**Q. What would I need to try this on my own robot?**
From the paper: a teleoperation setup that logs at 10 Hz, one or two fixed cameras at 320×240, on the order of 100 to 300 demonstrations of the task (the paper's Push-T and bimanual tasks use 136 to 284), a position-controlled end-effector with a low-level interpolating controller, and one desktop GPU (an Nvidia 3080 gives 0.1 s inference). Use the CNN variant with To = 2, Tp = 16, Ta = 8, min-max normalized actions, and train end-to-end. Code and data are on the project site.

## Practical lens

**Where it fits a parking stack.** Two places. For humanoid manipulation this is the most lab-friendly idea in the reading list: a few hundred teleoperated demonstrations per task and inference on one consumer GPU. The CNN variant with position actions is the right first baseline before any foundation model. For parking, a maneuver is multimodal in the same way as Push-T: forward or reverse entry, swing left or right, one or three gear changes. A regressor averages these into a path nobody can drive. That IROS 2023 planner learned a distribution over committed trajectories to tell the sampler where to look, and a conditional diffusion model is a more expressive replacement for that network.

**What would break on a real car.**

- **Feasibility.** Samples ignore nonholonomic and continuous-curvature constraints. They should seed a sampling-based parking planner, not replace it.
- **Averaging is gone, but wrong modes are not.** A sample can commit, very smoothly, to a maneuver that does not fit the free space. A collision check must still reject it.
- **Latency.** 0.1 s on a desktop GPU is fine for a 10 Hz arm. On an onboard computer that also runs perception, it competes for the same GPU.
- **Data.** The policy saw one table and one camera placement. A garage policy needs the map or an occupancy grid as its condition, and many layouts.

**What you could try in a week.** Generate a few thousand parking trajectories with a sampling-based planner in one simulated lot. Train a 1D-CNN diffusion model conditioned on the start pose, the slot pose and an occupancy grid. Draw 16 to 32 samples per query and use them as biased samples for RRT\*. Compare the time to the first solution against uniform sampling and against a learned committed-trajectory sampler network.

**Paper opportunity.** Diffusion-generated samples inside a sampling-based planner that keeps its feasibility guarantees, tested in narrow spaces where learned methods usually fail. The multimodality argument of this paper is the motivation, and the planner supplies what the paper lacks.

**What a 2026 reader should take from it.** "Observation in, action chunk out, generated by denoising, executed with a receding horizon" is now the standard policy head. π0 swaps diffusion for flow matching and puts a VLM in front, and diffusion planners for driving use the same loop. Later papers no longer explain the defaults that this one justifies: predict a sequence, condition on observations, use positions, replan about halfway.

## Key terms

- **Diffusion model (DDPM)**: a generative model that learns to undo noise step by step, starting from pure noise.
- **Score**: the gradient of the log-probability. The noise-prediction network approximates it (up to sign).
- **Action chunk**: a sequence of future actions predicted at once.
- **Observation / prediction / action horizon (To / Tp / Ta)**: how many steps the policy looks back, predicts, and executes before replanning.
- **Multimodal distribution**: several distinct correct answers for the same input.
- **Noise schedule**: how the step size, scale and added noise change over the denoising iterations; here the square cosine schedule.
- **DDIM**: a sampler that uses fewer denoising steps at inference than in training.
- **FiLM**: conditioning through a learned per-channel scale and shift computed from the observation.
- **Implicit policy (IBC)**: a policy defined as the minimum of a learned energy function.
- **Idle actions**: stretches of a demonstration where the operator pauses; single-step policies tend to get stuck on them.
