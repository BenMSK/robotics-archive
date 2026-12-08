> **TL;DR** π0 takes a 3B vision-language model (VLM) that already understands images and text, and adds a 300M "action expert" that turns noise into a 50-step chunk of continuous robot actions with flow matching. It is pre-trained on about 10,000 hours of data from 7 robot configurations and then fine-tuned on curated task data. The result folds laundry from a crumpled pile, buses tables and assembles boxes, and scores above 50% of the maximum on all seven of the paper's hardest tasks, which the authors could not solve with other methods.

> **Why it is a classic:** It fixed the template that most later vision-language-action (VLA) models follow: a VLM backbone, continuous action chunks from a diffusion-style head, and an LLM-like recipe of broad pre-training followed by narrow post-training. The code and weights were later released as openpi, which made "fine-tune a robot foundation model" a realistic option for a university lab.

| At a glance | |
|---|---|
| **Task** | General-purpose robot manipulation from camera images and a language command, on many different robots |
| **Input → output** | 2–3 camera images + language command + joint state → a chunk of 50 continuous actions (up to 18 numbers each) |
| **Core idea** | A 300M flow-matching "action expert" shares attention with a 3B pre-trained VLM; pre-train on 10,000 h of cross-robot data, then fine-tune on curated data |
| **Tested on** | Real robots only: 5 out-of-box tasks, 3 language tasks, 5 new fine-tuning tasks, 7 long multi-stage tasks, 10 trials each |
| **Headline result** | Out of the box ≈1.0 on shirt folding where OpenVLA and Octo score ≈0; above 0.5 of the maximum score on all 7 hardest tasks (read off the plots) |
| **Code** | The paper links only the project page; code and weights were released later as openpi (github.com/Physical-Intelligence/openpi). The 10,000-hour dataset is not released |

## Why this paper

Every robotics lab now hears the question "should we just use a VLA?". π0 is the paper to read before answering. It takes the action chunks of Diffusion Policy, swaps diffusion for flow matching, and places both on top of a model pre-trained on the internet.

It is also the cleanest place to learn **flow matching** as a robot-learning tool. The paper uses the simplest version of it (a straight line from noise to data, ten Euler steps at run time), and the same head could output a parking trajectory instead of an arm motion. This post therefore spends most of its length on that mechanism, so that you could implement it from the post alone.

For a lab that also works with humanoids, the direct use is humanoid manipulation. The paper also shows, more clearly than most, what pre-training buys and where it buys nothing.

## Before you read

- **Vision-language model (VLM) and tokens.** A large transformer trained on web images and text. Images are cut into patches, each patch is embedded as a vector, and the words of the prompt are embedded the same way, so the model sees one long sequence of **tokens**. In every layer, each token builds its new value from the other tokens through **attention**: its query is compared with every other token's key, and it takes a weighted mix of their values. A **KV cache** stores the keys and values of tokens that do not change, so they need not be recomputed.
- **Vision-language-action model (VLA).** A VLM that is further trained to output robot actions. Earlier VLAs (RT-2, OpenVLA) cut each action dimension into bins and emit the bins as text-like tokens, one after another. That is slow and coarse for fast, precise motion.
- **Action chunk.** The policy predicts a short sequence of future actions at once, not a single action. π0 predicts H = 50 actions per call, which is 1 s of motion at 50 Hz. Chunks give smooth motion and let the robot run at 50 Hz even though the network runs only a few times per second.
- **Generative models for actions: diffusion and flow matching.** Human demonstrations are **multimodal**: for the same scene one operator grasps the towel from the left, another from the right. A network trained with plain squared error predicts the *average* of the two, which may be a grasp of thin air. A generative model instead learns to *sample* one good answer. Diffusion and flow matching both do this by starting from random noise and refining it step by step into a sample. Flow matching trains the network to output a **velocity**: the direction in which a partly noisy sample should move to reach the data.
- **Pre-training, post-training and cross-embodiment.** Large language models are first trained on huge, messy data, then fine-tuned on a smaller, carefully chosen set that teaches the wanted behavior. π0 copies this split, and its pre-training data come from many different robots (single arms, two arms, mobile bases) mixed into one model.

## The problem

The paper names three obstacles for general robot policies: too little data, poor generalization, and brittleness. Earlier models each handled only a part.

| Approach | How it works | Where it fails |
|---|---|---|
| Task-specific imitation (ACT, Diffusion Policy) | A small network trained from scratch on tens or hundreds of demonstrations of one task | Smooth and dexterous, but it knows nothing beyond its own demonstrations |
| Autoregressive VLAs (OpenVLA, 7B) | A pre-trained VLM outputs discretized actions as tokens, one step per call | Semantic knowledge is inherited, but there are no action chunks and no high-frequency control |
| Small generalist policies (Octo, 93M) | A diffusion head on a small transformer, trained on many robots | Supports chunks, but the model has limited capacity and no internet knowledge |

The gap the paper targets: nobody had combined internet-scale knowledge with fluent, high-rate, dexterous control, and nobody had done so at a data scale where pre-training clearly pays off. The authors also argue that the training recipe matters as much as the architecture. Training only on clean data gives a policy that has never seen a mistake and so cannot recover from one; training only on broad, messy data gives a policy that is never efficient.

## Key idea

Three ingredients, and the claim is that you need all three.

1. **Start from a VLM.** PaliGemma (a SigLIP image encoder of 400M parameters plus a Gemma language model of 2.6B, about 3B together) brings knowledge of objects and language from the web.
2. **Add an action expert trained with flow matching.** Robot state and action tokens go through a separate, smaller set of transformer weights (300M) that can attend to the VLM's tokens. It outputs a chunk of H = 50 continuous actions.
3. **Pre-train broadly, post-train narrowly.** Diverse, imperfect data teaches a wide range of skills, including how to recover from mistakes. A smaller, high-quality dataset teaches one task done fluently.

![Figure 1. The whole recipe. Left: the π cross-embodiment robot dataset (7 robot setups, tasks such as bussing tables, bagging groceries, emptying a dryer). Top centre: internet-scale pre-training (through the VLM) and the Open X-Embodiment data also feed the model. Centre: the π0 model, a pre-trained VLM with an action expert. Bottom centre: high-quality post-training data. Right: the three ways the model is used: zero-shot on tasks seen in pre-training, specialized post-training for difficult tasks (emptying a dryer, folding shirts), and efficient post-training for unseen tasks (items in a drawer, paper towel replacement). (From the paper.)](fig6.jpg)

**An analogy.** Think of someone who has read every cookbook and watched every cooking video but has never held a knife. That is the VLM. The action expert is a pair of trained hands attached to that head. Pre-training is several years of odd jobs in many kitchens, including burnt pans and what was done about them. Post-training is a two-week course at one restaurant, where only the clean way of doing the house dishes is shown. A cook with only the course panics at the first spill. A cook with only the odd jobs is slow and clumsy. The paper argues for both.

| | Earlier VLAs | Diffusion Policy | π0 |
|---|---|---|---|
| Internet knowledge | Yes | No | Yes |
| Action output | Discrete tokens, one step | Continuous chunk | Continuous chunk of 50 |
| Control rate | Low | High | Up to 50 Hz |
| Training data | Many robots | One task | Many robots, then one task |

## How it works

```flow
1. Build the data mixture | 903M own timesteps from 7 robot configurations and 68 tasks, plus open datasets; each task-robot pair weighted by n^0.43.
2. Turn the observation into tokens | 2–3 images through SigLIP, the language command, and an 18-number joint state become one sequence.
3. One transformer, two experts | Image and text tokens use the 3B PaliGemma weights; state and action tokens use the 300M action expert; they meet only in attention.
4. Train with flow matching | Mix the true 50-step chunk with noise at a random τ and regress the velocity A − ε; 700k pre-training steps.
5. Post-train | Optionally fine-tune on 1 to 100+ hours of curated data for one task; a high-level VLM can issue sub-commands.
6. Sample and execute | Cache the prefix, take 10 Euler steps from noise (73 ms on an RTX 4090), run 16–25 actions open-loop, repeat.
```

![Figure 3 (model part). Left, blue: up to three camera images, each through a ViT, and the text command ("fold shirt") feed the pre-trained VLM (SigLIP 400M + Gemma 2.6B). Right, green: the action expert (300M) reads the robot state q_t and a noisy action chunk, attends to the VLM tokens, and after repeated refinement (the dashed loops) outputs the action chunk a_t … a_t+H. (From the paper.)](fig1.jpg)

### Step 1: Build the data mixture

**What goes in.** Every training example is one timestep: a pair (observation o_t, action chunk A_t), where A_t holds the next 50 actions that were really executed. The authors count data in timesteps.

| Source | Amount |
|---|---|
| The authors' own dexterous data | 903M timesteps (106M single-arm, 797M dual-arm), 68 tasks, 7 robot configurations |
| Open datasets (OXE "Magic Soup" subset, Bridge v2, DROID) | 9.1% of the training mixture; 2–10 Hz control, one or two cameras |
| Post-training data | 5 hours for the simplest tasks, 100 or more for the hardest |

A "task" here is broad. "Bussing" covers many dishes, cups, utensils and trash items, so the 68 tasks contain far more distinct behaviors than the number suggests. Language labels come in two kinds: task names and **segment annotations**, fine-grained labels such as "pick up the napkin" for sub-trajectories of about 2 seconds.

**Re-weighting.** Some combinations of task and robot are much larger than others (laundry folding is over-represented). Each task-robot combination is weighted by n^0.43, where n is its number of samples.

```
share of combination k  ∝  n_k ^ 0.43
```

In words: big datasets still get more training time, but far less than in proportion to their size. A two-line example (our arithmetic): a combination with 100× more samples than another gets 100^0.43 ≈ 7.2× the sampling share, not 100×. With 10× more samples it gets 10^0.43 ≈ 2.7×. Without this, the model would spend most of its time on laundry.

![Figure 4. The pre-training mixture. Left pie: the relative size of each source by number of timesteps (Bimanual ARX alone is 51%). Right pie: the weight of each source in the mixture after re-weighting (Bimanual ARX drops to 34.2%, while small sources such as Mobile Trossen and Bimanual UR5e grow). (From the paper.)](fig7.jpg)

Figure 4 shows the effect: the right pie is flatter than the left. One detail we could not reconcile: in the right pie the slice labelled 9.1 is Mobile Trossen (yellow), and the OXE Magic Soup slice (purple) reads 4, while the text says open-source data are 9.1% of the mixture. The text also counts Bridge v2 and DROID, which the pie does not list separately.

![Figure 5. The seven robot configurations in the dataset. Top: bimanual UR5e, bimanual Trossen, bimanual ARX. Bottom: single UR5e, Franka, and two mobile manipulators (Mobile Trossen with a nonholonomic base, Mobile Fibocom with a holonomic base). One model is trained on all of them. (From the paper.)](fig5.jpg)

**The robots (Figure 5)**, with the size of their configuration and action vectors:

| Robot | Cameras | Configuration / action dims |
|---|---|---|
| UR5e (one arm, parallel gripper) | 2 | 7 / 7 |
| Bimanual UR5e | 3 | 14 / 14 |
| Franka | 2 | 8 / 8 |
| Bimanual Trossen (ALOHA-style, two 6-DoF ViperX) | 3 | 14 / 14 |
| Bimanual ARX / AgileX (two 6-DoF arms) | 3 | 14 / 14 |
| Mobile Trossen / ARX (Mobile ALOHA, nonholonomic base) | 3 | 14 / 16 |
| Mobile Fibocom (two ARX arms, holonomic base) | 3 | 14 / 17 |

### Step 2: Turn the observation into tokens

**What goes in.** The observation is o_t = [I¹_t, …, Iⁿ_t, ℓ_t, q_t]: two or three RGB images I, a sequence of language tokens ℓ, and the joint angles q.

**What happens.**

- Each image goes through the SigLIP vision encoder and becomes a set of image tokens, projected into the same embedding space as the word tokens.
- The language command is tokenized as text.
- The state q_t goes through a linear projection and becomes **one** token.
- The noisy action chunk (Step 4) becomes 50 tokens, one per future timestep.

**One shape for all robots.** The state q and each action a always have 18 numbers, the size of the largest robot: two 6-DoF arms, 2 grippers, a mobile base and a vertically actuated torso. A 7-D UR5e simply fills the first 7 slots and pads the rest with zeros. A robot with fewer than three cameras has its missing image slots masked out. This is what lets one network train on all seven configurations without per-robot heads. Our reading: the model has to infer which robot it controls from the images and the state, since nothing else tells it.

### Step 3: One transformer, two experts

π0 is a single transformer with **two sets of weights**, which the paper compares to a mixture of experts with two members. Each token is routed to one of them:

| Tokens | Expert | Size and origin |
|---|---|---|
| Images and language | VLM backbone | Gemma 2B config (width 2048, depth 18, MLP 16,384, 18 heads, 1 key-value head, head size 256), initialized from PaliGemma |
| State and noisy actions | Action expert | Width 1024, MLP 4096, about 300M parameters, initialized from scratch |

The two experts **interact only through self-attention**. In each layer, every token computes its query, key and value with its own expert's weights, attention runs over the whole sequence, and each token then goes through its own expert's feed-forward block. Because only the attention space has to match, width and MLP size can differ. Our reading of the configuration is that both experts share the 18 layers and the 18 × 256 attention layout, and the action expert is simply narrower. The narrowing is deliberate: the action tokens pass through the network 10 times per inference (Step 6), so they should be cheap.

Why separate weights at all? The idea comes from Transfusion, which trains one transformer with a flow-matching loss on continuous tokens and a cross-entropy loss on discrete tokens. The authors report that giving the robot tokens their own weights "led to an improvement in performance". Our reading: the VLM weights are tuned for images and words, and forcing them to also process joint angles and noisy actions would disturb what they learned on the web.

**Who may attend to whom.** The sequence is split into three blocks with a block-causal mask: full attention inside a block, and a block may look at earlier blocks but not later ones.

| Block | Contents | May attend to |
|---|---|---|
| 1 | Images, language | Block 1 only |
| 2 | State q_t | Blocks 1–2 |
| 3 | 50 noisy action tokens | Blocks 1–3 |

The paper gives the reason for each wall:

- Block 1 cannot see the robot tokens, so the VLM part receives exactly the kind of input it saw during its own pre-training. This minimizes the distribution shift away from PaliGemma.
- The state is its own block because it does not change during the 10 refinement steps. Since it cannot see the actions, its keys and values can be cached once per inference.
- The action tokens see everything, including each other ("full bidirectional attention"), so all 50 actions in a chunk are produced together and stay consistent with each other.

### Step 4: Train with flow matching

This is the core of the paper, and the part worth learning well. We go through it in seven pieces.

**4a. What we want.** The model should represent p(A_t | o_t): the *distribution* of good action chunks given the observation, not a single answer. A_t = [a_t, a_t+1, …, a_t+49] is a 50 × 18 array.

**4b. A straight path from noise to data.** Draw Gaussian noise ε of the same shape as A (each of the 900 numbers independently from N(0, 1)). Pick a flow time τ between 0 and 1. Define the **noisy action**

```
A^τ = τ · A + (1 − τ) · ε
```

- A: the real action chunk from the dataset.
- ε: pure noise.
- τ: the flow-matching time. τ = 0 gives pure noise, τ = 1 gives the clean action. (Note the direction: in many diffusion papers t = 0 is clean. Here it is the opposite.)

In words: A^τ is a point on the straight line between a noise sample and a real action, a fraction τ of the way to the action. For one number: if A = 0.8 and ε = −0.4, then at τ = 0.25 the noisy action is 0.25 × 0.8 + 0.75 × (−0.4) = −0.1, and at τ = 0.75 it is 0.6 − 0.1 = 0.5.

The paper writes this path as q(A^τ | A) = N(τA, (1 − τ)I). Taken literally, that is a variance of (1 − τ). The sampling rule it actually describes, A^τ = τA + (1 − τ)ε, has a standard deviation of (1 − τ), so a variance of (1 − τ)². For implementation, follow the sampling rule.

**4c. The target: the velocity along that line.** Differentiate A^τ with respect to τ:

```
u = d A^τ / dτ = A − ε
```

So the velocity that carries the point along its line is constant: A − ε. A second way to write it is useful for intuition:

```
u = (A − A^τ) / (1 − τ)
```

That is "the distance still to go, divided by the time still left". At τ = 0.25 in the example above: (0.8 − (−0.1)) / 0.75 = 1.2, which equals A − ε = 0.8 − (−0.4) = 1.2. Both forms agree.

**4d. The loss.** The network v_θ (the action expert's outputs, decoded by a linear layer) sees the noisy chunk and the observation, and must predict that velocity:

```
L(θ) = E [ ‖ v_θ(A^τ, o) − (A − ε) ‖² ]
```

- The expectation runs over a training pair (o, A) from the mixture, a fresh noise draw ε, and a random τ.
- The norm runs over all 50 × 18 numbers of the chunk.
- θ: all trainable weights.

In words: "from this noisy point, which way is the real action, and how fast?" For the example, if the network outputs 1.0 where the target is 1.2, that element contributes (1.0 − 1.2)² = 0.04 to the loss.

The language and image tokens get no loss of their own here; the paper describes only this flow-matching loss on the action tokens.

**4e. Why this learns a distribution, not an average.** The network never sees A or ε, only their mix A^τ. Many different (A, ε) pairs pass through the same noisy point. The best squared-error answer at that point is the *average* of A − ε over all pairs that could have produced it. That averaged field is called the marginal velocity field, and the flow-matching papers the authors cite prove that following it moves the whole noise distribution onto the data distribution. Two consequences, which the worked example below makes concrete:

- At τ near 0, the noisy point says almost nothing about A, so the field points toward the average action E[A | o].
- At larger τ, the noisy point already lies on one side, so the field points toward the nearest mode. Different noise draws therefore end at different, valid actions instead of at their average.

**4f. Telling the network what τ is.** The velocity depends on τ, so the network must know it. For each noisy action a^τ (one 18-number row of the chunk), the input token is

```
token = W3 · swish( W2 · concat( W1 · a^τ , φ(τ) ) )
```

- W1 (w × d) lifts the d = 18 action numbers to the expert width w = 1024.
- φ(τ) is a sinusoidal encoding of τ, a vector of w numbers, the same trick transformers use for positions.
- W2 (w × 2w) mixes the two halves, swish is a smooth activation, W3 (w × w) is a final projection.

In words: every action token carries both "what the noisy action is" and "how noisy it is".

**4g. Which τ to train on.** The original flow-matching papers draw τ uniformly from [0, 1]. Image models (Esser et al.) favour the middle. π0 favours the noisy end:

```
p(τ) = Beta( (s − τ) / s ; 1.5, 1 ),   s = 0.999
```

![Figure 14. The density used to draw the training time τ. It is highest at τ = 0 (pure noise), falls steadily, and is zero above the cutoff s = 0.999. (From the paper.)](fig8.jpg)

In words: a Beta(1.5, 1) density has the shape √x, so p(τ) falls like √(1 − τ/s) from τ = 0 to τ = s (Figure 14). Our arithmetic: the density is about 1.5 at τ = 0, 1.06 at τ = 0.5, 0.47 at τ = 0.9 and 0.14 at τ = 0.99. About 65% of training draws have τ < 0.5, against 50% for a uniform draw, and the mean τ is about 0.4.

The paper gives two reasons:

- **The noisy end is the hard part for actions.** At high noise the model must essentially predict the mean action E[A | o]. For images conditioned on a caption, that mean is easy (a blurry average image). For actions conditioned on a rich observation it is not, because the observation constrains the action much more than a caption constrains an image.
- **The top end is never used.** At run time the network is queried at τ = 0, δ, 2δ, …, 1 − δ, never above 1 − δ. So times above s are not needed as long as the step δ is larger than 1 − s. With s = 0.999 that allows steps down to 1/1000, or up to 1,000 integration steps.

**Training settings the paper gives.** 700k steps for the full pre-trained model, 160k steps for the "parity" variant used in comparisons. The paper does not give batch size, optimizer, learning rate or the compute used.

### Step 5: Post-train, and optionally add a high-level policy

The pre-trained model (the **base model**) can follow language commands and do many tasks "at rudimentary proficiency". For a specific task, it is fine-tuned on curated data that shows "a consistent and fluent strategy": 1, 5 or 10 hours for the new-task experiments, and 5 to 100+ hours for the hardest tasks. The loss is the same flow-matching loss.

The authors' argument for the split: the diverse, lower-quality pre-training data show the model mistakes and recoveries, which clean post-training data rarely contain; the post-training data teach the model to do the task well. Section VII states the result directly: training only on the high-quality data "results in a brittle model that does not reliably recover from mistakes", while the pre-trained model alone "does not always exhibit the fluent strategies".

For long tasks that need strategy (bussing a whole table), a separate **high-level VLM policy** turns "bus the table" into short commands ("pick up the napkin", "throw the napkin into the trash") and sends them to π0, in the style of SayCan. π0 can use them because its pre-training labels include the 2-second segment annotations.

### Step 6: Sample and execute

At run time, start from pure noise A⁰ ~ N(0, I) and integrate the learned velocity from τ = 0 to τ = 1 with the **forward Euler rule**:

```
A^(τ+δ) = A^τ + δ · v_θ(A^τ, o)
```

- δ = 0.1, so 10 steps.
- Each step is one pass of the 50 action tokens through the action expert.

In words: take a small step in the direction the network says, ask again from the new point, repeat. If the field were exactly straight (only one possible action), one step of size 1 would already land on the answer: ε + 1 × (A − ε) = A. With several possible actions the paths bend (see the worked example), which is why a few steps are needed. The paper uses 10 and does not report other step counts.

**Caching makes the 10 steps cheap.** The images, text and state do not change between steps, so their keys and values are computed once. Only the 50 action tokens are recomputed. The paper's timing, with 3 cameras on an NVIDIA RTX 4090:

| Part | Time |
|---|---|
| Image encoders | 14 ms |
| Observation forward pass (images, text, state; cached afterwards) | 32 ms |
| 10 action forward passes (the flow) | 27 ms |
| Network latency, if run off-board | 13 ms |
| Total on-board | 73 ms |
| Total off-board (mobile robot over Wi-Fi) | 86 ms |

So the 10 flow steps cost 27 ms, less than the single pass over the observation.

**Executing a chunk.** A chunk is 50 actions. The 50 Hz robots execute the first 25 (0.5 s) open-loop and then call the model again. The 20 Hz robots (UR5e, Franka) execute 16 actions (0.8 s). The authors tried temporal ensembling (averaging the overlapping parts of successive chunks) early on, found that it hurt, and use no aggregation.

**The non-VLM baseline, π0-small.** For ablations the authors built a 470M model without VLM initialization. It encodes language with DistilBERT, images with a smaller pre-trained ViT (an R26-S-32 ResNet-ViT hybrid, not shared across cameras), uses an observation transformer that is not pre-trained on internet data, and has a DiT-style action expert that cross-attends to the observation encoder and takes τ through AdaLN-Zero layers. It also uses 10 flow steps. It differs from π0 in size, in initialization and in architecture at once, which matters when reading the results.

## Worked example

**Part 1. Training and sampling one number.** Toy numbers for illustration, not from the paper. Take a single action dimension, a joint target. The demonstration says A = 0.8 rad, and the noise draw is ε = −0.4.

| Step | Value |
|---|---|
| Training: draw τ = 0.25 | A^τ = 0.25 × 0.8 + 0.75 × (−0.4) = −0.1 |
| Training target (velocity) | A − ε = 0.8 − (−0.4) = 1.2 |
| Network predicts 1.0 | Loss contribution (1.0 − 1.2)² = 0.04 |
| Inference: start | A⁰ = −0.4 (pure noise) |
| Inference: after 1 step | −0.4 + 0.1 × 1.2 = −0.28 |
| Inference: after 5 steps | 0.2 |
| Inference: after 10 steps | 0.8 |

With only one demonstrated action, every step points the same way and ten steps land exactly on it.

**Part 2. Two valid actions: why flow matching does not average.** Toy numbers for illustration, not from the paper. Half the demonstrations go to A = +1 (pass the obstacle on the left) and half to A = −1 (pass on the right). The average, 0, drives straight into the obstacle. That is what a network trained with plain squared error on A would output.

For this toy the best possible velocity field can be written down exactly: v(x, τ) = (E[A | x, τ] − x) / (1 − τ), where E[A | x, τ] is the average of the two modes weighted by how likely each is to have produced the noisy point x. We follow the Euler steps from the noise draw x = 0.5:

| τ | x | E[A given x] | velocity |
|---|---|---|---|
| 0.0 | 0.500 | 0.000 | −0.500 |
| 0.2 | 0.406 | 0.126 | −0.350 |
| 0.4 | 0.350 | 0.370 | +0.034 |
| 0.5 | 0.353 | 0.609 | +0.511 |
| 0.6 | 0.405 | 0.908 | +1.259 |
| 0.8 | 0.687 | 1.000 | +1.566 |
| 1.0 | 1.000 | | |

Read the table top to bottom:

- **Early (τ ≤ 0.3)**, the point says almost nothing, so the field pulls it toward the mean, 0. This is the "learn E[A | o]" part the paper's τ sampling emphasizes.
- **Middle (τ ≈ 0.4–0.6)**, the point is still on the positive side, so +1 becomes the likely mode and the velocity turns around.
- **Late (τ ≥ 0.7)**, the sample heads straight for +1 and lands on it.

A draw of −0.5 mirrors this and lands on −1. Even a draw of 0.05 lands on +1, but commits only around τ = 0.7. Each sample ends on one valid action; none ends at 0. The real model does the same with 900 numbers, and the "modes" are whole motions such as grasping a towel by its left or right corner.

**Part 3. Folding laundry (Figure 13).** The paper's showcase task. Five items (three shirts of size M, L and XL, two pairs of shorts) start crumpled in a bin, two trials per item, 10 trials in total. Each item earns up to four points: out of the bin, flattened, folded, placed on the stack. Trained only on the laundry data, π0 averages about 0.22. The pre-trained model without fine-tuning gets about 0.30. Pre-training plus fine-tuning gets about 0.82 (read off the plot). Curated data alone gives a brittle policy; broad data alone gives a clumsy one.

## Results

**Setup.** Everything is on real robots. Each number is an average over 10 episodes, and an episode earns partial credit by a rubric (for bussing, the fraction of objects sorted correctly). The paper gives its results as bar and line charts without printed values, so every number below is read off a figure and is approximate.

**1. Out of the box (pre-training only, one language prompt per task).** Shirt folding is scored success or failure; bussing easy out of 7 objects, bussing hard out of 12, grocery bagging out of 7, toast out of 4. The baselines were retrained on the same mixture: OpenVLA (7B, autoregressive) for 160k steps and Octo (93M, diffusion) for 320k. "π0 parity" is π0 stopped at 160k steps instead of 700k.

![Figure 7. Out-of-box results on five tasks. Dark bars: π0. Outlined: π0 trained for 160k steps ("parity"). Light blue: π0-small. The baselines (purple: OpenVLA, light purple: OpenVLA trained on UR5e data only, green: Octo) are almost invisible except on Bussing Easy. (From the paper.)](fig3.jpg)

| Task (robot) | π0 | π0 parity | π0-small |
|---|---|---|---|
| Shirt folding (Bi-ARX) | ≈1.0 | ≈0.9 | ≈0.5 |
| Bussing, easy (UR5e) | ≈0.97 | ≈0.81 | ≈0.44 |
| Bussing, hard (UR5e) | ≈0.87 | ≈0.5 | ≈0.33 |
| Grocery bagging (UR5e) | ≈0.79 | ≈0.34 | ≈0.27 |
| Toast out of toaster (Bi-Trossen) | ≈0.75 | ≈0.4 | ≈0 |

OpenVLA, OpenVLA (UR5e only) and Octo score about 0 everywhere, except Bussing Easy, where OpenVLA (UR5e only) reaches about 0.34 and Octo about 0.04.

**2. Following language (Figure 9).** π0 and π0-small are fine-tuned for language following and tested on bussing (12 objects, about 30 instructions per episode), table setting (7 objects, about 20 instructions) and grocery bagging (7 objects, about 14 instructions). "Flat" gets only the overall task ("bag the groceries"), "human" gets step-by-step commands from an expert person, "HL" gets them from the high-level VLM.

![Figure 9. Language evaluation. Left: how often each model follows the command it is given (light: π0-small, dark: π0). Right: task progress. Light bars are π0-small (flat, human), dark bars are π0 (flat, human with diagonal hatching, HL with horizontal stripes). The legend box covers the tops of two bars. (From the paper.)](fig9.jpg)

| Task | Following rate, π0-small | Following rate, π0 |
|---|---|---|
| Bussing | ≈0.70 | ≈0.94 |
| Grocery bagging | ≈0.31 | ≈0.70 |
| Table setting | ≈0.31 | ≈0.90 |

| Task | π0 flat | π0 human | π0 HL |
|---|---|---|---|
| Bussing | ≈0.92 | ≈0.97 | ≈0.95 |
| Grocery bagging | ≈0.75 | ≈0.87 (top hidden) | ≈0.72 |
| Table setting | ≈0.38 | ≈0.72 | ≈0.84 |

π0-small, flat then human: bussing ≈0.64 / 0.71, grocery bagging ≈0.34 / 0.15, table setting ≈0.17 / 0.11.

**3. New tasks with 1, 5 or 10 hours of fine-tuning data (Figure 11).** Five tasks. Stack bowls and towel folding are "easy" (similar to pre-training), Tupperware in a microwave adds an unseen object (the microwave), paper towel replacement and Franka items-in-drawer are "hard". Baselines: the public OXE checkpoints of OpenVLA and Octo fine-tuned on each task, and ACT and Diffusion Policy trained from scratch on the task data.

![Figure 11, top-left panel. Task progress averaged over the five new tasks against hours of fine-tuning data. Solid blue: π0 fine-tuned from the pre-trained model. Dashed blue: the same architecture trained from scratch on the task. Red: Diffusion Policy. (From the paper.)](fig4.jpg)

| Task | π0 (1 / 5 / 10 h) | π0 from scratch | Diffusion Policy |
|---|---|---|---|
| Stack bowls | 0.90 / 1.0 / 1.0 | 0.73 / 0.87 / 0.93 | 0.13 / 0.57 / 0.60 |
| Towel folding | 0.15 / 1.0 / 0.95 | 0 / 0.8 / 0.6 | 0 / 0.1 / 0.3 |
| Tupperware in microwave | 0.88 / 0.58 / 0.75 | 0.67 / 0.75 / 0.78 | 0.65 / 0.63 / 0.67 |
| Paper towel replacement | 0.82 / 0.80 / 0.70 | 0.37 / 0.57 / 0.57 | 0.22 / 0.32 / 0.30 |
| Items in drawer | 0.10 / 0.94 / 0.94 | 0.13 / 0.94 / 0.92 | 0 / 0 / 0.06 |
| Average of five | 0.57 / 0.86 / 0.87 | 0.38 / 0.79 / 0.76 | 0.20 / 0.32 / 0.38 |

(All approximate, read off Figure 11. Our check: the per-task readings average to the plotted averages within 0.01.)

![Figure 11, bottom-middle and bottom-right panels. The two tasks where all baselines were run. Blue solid / dashed: π0 fine-tuned / from scratch. Red: Diffusion Policy. Yellow: ACT. Purple star and green diamond at 5 h: OpenVLA and Octo fine-tuned from their public checkpoints. (From the paper.)](fig10.jpg)

On these two tasks (Figure 11, bottom panels), ACT reaches about 0.30 / 0.47 / 0.90 on stack bowls and 0.53 / 0.62 / 0.73 on Tupperware. OpenVLA and Octo were run only at 5 hours and score about 0.13 and 0.08 on stack bowls, about 0.07 and 0 on Tupperware.

**4. Complex multi-stage tasks (Figure 13).** Seven tasks of 5 to 20 minutes. The authors "were not able to solve them with other methods", so they compare only with ablations of π0. Scores: laundry out of 4 points per item, table bussing out of 12, box building out of 5, packing eggs out of 7 (six eggs and the lid), to-go box out of 5, dryer unloading out of 5.

![Figure 13. Average task progress over 10 trials on the complex tasks. Solid: pre-trained then fine-tuned. Hatched: the same model trained only on the task data ("scratch"). Outline: the pre-trained model with no fine-tuning ("out-of-box"). Top row: tasks labelled as present in pre-training. Bottom row: tasks that are not, where out-of-box scores are about zero. (From the paper.)](fig2.jpg)

| Task | Fine-tuned | Scratch | Out-of-box |
|---|---|---|---|
| Laundry folding (Bi-ARX) | ≈0.82 | ≈0.22 | ≈0.30 |
| Table bussing (UR5e) | ≈0.88 | ≈0.71 | ≈0.48 |
| Mobile laundry (Fibocom) | ≈0.93 | ≈0.33 | ≈0.55 |
| Dryer unloading (Fibocom) | ≈0.72 | ≈0.38 | ≈0.16 |
| Box building (Bi-Trossen) | ≈0.64 | ≈0.32 | ≈0 |
| To-go box (Bi-AgileX) | ≈0.70 | ≈0.46 | ≈0 |
| Packing eggs (Bi-Trossen) | ≈0.84 | ≈0.88 | ≈0 |

How to read these numbers:

- **Size alone is not the story.** π0-small (470M, no VLM) beats the 7B OpenVLA out of the box. The paper's explanation: OpenVLA's autoregressive discretization does not support action chunks, and this data needs them. Octo supports chunks but has limited capacity.
- **The parity run matters.** The baselines trained for fewer steps than the full π0. Stopped at 160k steps, π0 still beats them, but it is clearly worse than the full model on the harder tasks (grocery bagging 0.34 vs 0.79).
- **Language following is where the VLM shows.** π0 follows commands far more often than π0-small (0.90 vs 0.31 on table setting), and that turns into task progress. π0-small gains a little from step-by-step commands on bussing (0.64 → 0.71) and loses on the other two tasks (0.34 → 0.15, 0.17 → 0.11).
- **"HL is less helpful than a human" holds only on average.** The caption says the high-level policy helps "to a lesser degree" than a human. Our reading of the bars: that is true for grocery bagging, but on table setting the HL bar (≈0.84) is above the human bar (≈0.72).
- **Pre-training helps most with little data.** At 1 hour the average gap to training from scratch is about 0.19. At 5 and 10 hours it is 0.07 and 0.11. The paper says the pre-trained model is better "sometimes by as much as 2x" (paper towel at 1 hour: 0.82 vs 0.37).
- **The strongest earlier baselines were the from-scratch ones.** ACT and Diffusion Policy did better than the fine-tuned public checkpoints of OpenVLA and Octo. The paper reads this as prior models struggling to benefit from pre-training in these domains.
- **Pre-training does not help every task, and π0 is not monotonic in data.** On items in drawer the two π0 curves coincide. On Tupperware, π0 drops from 0.88 at 1 hour to 0.58 at 5 hours, where it matches the baselines (the text says so). On packing eggs the scratch bar is slightly higher than the fine-tuned one, although the text says the full recipe is best "across the board".
- **An inconsistency.** The text lists table bussing as not present in pre-training. Figure 13 places it under "present in pre-training" and shows a non-zero out-of-box bar (≈0.48). The figure fits the fact that bussing is one of the out-of-box tasks.

## Limitations

- **Not reproducible at lab scale.** The 10,000-hour dataset is not released, and pre-training ran for 700k steps on a 3.3B model. Batch size, optimizer and compute are not given.
- **Small evaluations with custom rubrics.** 10 trials per task, partial-credit scores designed by the authors, and no printed numbers or confidence intervals. One trial moves a score by 0.1.
- **No outside baseline on the hardest tasks.** The authors say other methods could not solve them, and compare only against their own ablations.
- **A confounded ablation.** π0-small differs from π0 in size, in VLM initialization and in architecture. The authors admit the comparison is hard to make fair, so the exact contribution of the VLM stays unclear.
- **Missing flow-matching ablations.** There is no study of the number of Euler steps, the τ distribution, flow matching against diffusion inside the same model, or the chunk length H. The design choices are argued, not measured.
- **Open questions the authors raise.** Which data help, how they should be weighted, how much a task needs, why not all tasks work reliably, and how much positive transfer there really is between robots.
- **Scope.** Arms and wheeled mobile manipulators only. The authors explicitly leave autonomous driving, navigation and legged locomotion to future work.
- **Reactivity.** Chunks run open-loop for 0.5 to 0.8 s. Nothing in the method handles a person stepping into the workspace during that time.

## Questions you might have

**Q. Why not simply train the network to output the action with squared error?**
Because demonstrations are multimodal. With squared error the best prediction is the average of all demonstrated actions for that observation, and the average of "grasp left" and "grasp right" can be "grasp nothing". Flow matching uses squared error too, but on the velocity of a noisy sample, and the noise decides which mode the sample ends in (worked example, Part 2). The paper credits flow matching with "high precision and multimodal modeling capability".

**Q. How is flow matching different from the diffusion in Diffusion Policy?**
Both start from noise and refine it in several network calls. Diffusion as usually trained predicts the noise along a curved, scheduled path. The flow matching used here predicts the velocity along a straight line between noise and data, and inference is plain Euler integration. The paper calls flow matching "a variant of diffusion" and cites image and video work where the linear path works well. It does not compare the two inside π0, so any speed or quality advantage is argued, not shown.

**Q. Why not output action tokens like OpenVLA?**
OpenVLA turns each action into discrete tokens and produces them one after another, one timestep per call, so it has no action chunks. Out of the box, OpenVLA retrained on the same mixture scores about zero on all five tasks, and the paper blames exactly this. Our arithmetic: a 50 × 18 chunk written as tokens would mean 900 sequential decoding steps, while π0 produces all 50 actions together in 10 passes of a small expert.

**Q. Why only 10 integration steps? Could one step be enough?**
With straight flow paths, a single Euler step would be exact if there were only one possible action. With several possible actions the paths bend, so one step lands near the average, which is the thing we wanted to avoid. Ten steps cost 27 ms here. The τ cutoff s = 0.999 would allow up to 1,000 steps, but the paper reports no study of the step count.

**Q. Does the VLM pre-training really matter, or is it just the larger model?**
The paper cannot fully separate the two. π0-small is smaller and differs in architecture, and the authors say VLM initialization is what makes training the larger model practical without overfitting. The clearest evidence is language following: π0 follows instructions far more often than π0-small (0.90 vs 0.31 on table setting), and π0-small, overall, does not benefit from step-by-step commands.

**Q. Chunks run open-loop for half a second. Is that not dangerous?**
For folding and bussing the authors found it better than averaging overlapping chunks (temporal ensembling hurt). It does mean the robot reacts to a change only at the next call, up to 0.5 s later at 50 Hz and 0.8 s at 20 Hz. The paper has no safety layer and no test with sudden disturbances. For a car or a humanoid near people, our reading is that a faster low-level safety controller would have to sit underneath.

**Q. What would I need to fine-tune this myself?**
The released base model (openpi), a few hours of teleoperated demonstrations of your task with 2–3 cameras, and a GPU. The paper's inference fits an RTX 4090 at 73 ms. Its fine-tuning results suggest 1 to 10 hours are enough for tasks similar to the pre-training data, while new motions such as the Franka drawer task needed 5 hours before anything worked. The paper does not report fine-tuning compute.

## Practical lens

**Where it fits a parking stack.** On the humanoid side, as a manipulation policy for the upper body. Fine-tuning on 1 to 10 hours of your own teleoperation data is within reach: the paper shows easy tasks learned with 1 to 5 hours, and inference fits one 4090-class GPU at 73 ms. On the car side it does not fit directly, since the paper excludes driving. What transfers is the action head and the recipe. A small flow-matching head that outputs a trajectory chunk in about 10 cheap steps is a natural replacement for the sampler in learned-sampling parking planners (such as the IROS 2023 committed-trajectory planner and LA3T\*). The multimodality argument is exactly the parking situation: pass a pillar on the left or on the right, never through it. The recipe also transfers: pre-train on many simulated lots with planner-generated data, then post-train on logs from a real garage.

**What would break on a real car.**

- **Compute.** A 3B VLM plus an action expert on a 4090 is far from an onboard parking computer that also runs perception and SLAM. A trajectory-only head without the VLM would be small, but then the "internet knowledge" part is gone.
- **Open-loop chunks.** Half a second without looking is acceptable for folding a shirt. In a narrow aisle with a pedestrian it is not, so a safety layer has to run at a higher rate underneath.
- **No guarantees.** As with every policy in this family, nothing ensures a collision-free or kinematically feasible output. For a nonholonomic car, samples would need to be checked or projected, as sampling-based planners do with RRT\* edges.
- **On the humanoid: a new embodiment.** π0's action vector stops at 18 dimensions and none of its robots has to balance. A sensible split uses the VLA for upper-body or end-effector targets and keeps a model-based whole-body controller underneath, where classical humanoid control expertise still does the work.

**What you could try in a week.** Two small experiments. (1) Fine-tune the released π0 base model on about one hour of teleoperation data for one upper-body pick-and-place task on a humanoid, and train Diffusion Policy from scratch on the same data. This asks the paper's own fine-tuning question on an embodiment π0 has never seen. (2) On the car side, train a tiny flow-matching head (the Step 4 loss, 10 Euler steps) to output 50-point parking trajectories conditioned on an occupancy grid, using TargetTree-RRT\* paths as data. Compare its samples with a squared-error regressor on scenes where the planner's paths split left and right.

**Paper opportunity.** A VLA whose actions are the inputs of a whole-body controller, evaluated by how little fine-tuning data a new humanoid needs. For cars: a flow-matching trajectory head pre-trained on planner-generated maneuvers across many simulated lots and post-trained on real logs, used as the learned sampler inside a sampling-based planner, with the planner keeping feasibility and collision guarantees. The open question this paper leaves, how many integration steps are needed and when, is cheap to study in that setting.

**What a 2026 reader should take from it.** The VLA template: a pre-trained VLM, a continuous action head (flow matching or diffusion), action chunks, and the pre-train / post-train split. The flow-matching head itself is a small, general tool: one loss line, one Euler loop. Just as important is the evidence about data. Curated data alone was brittle, broad data alone was clumsy, and pre-training helped least where the task had enough data of its own. With released weights, a lab's realistic role is to fine-tune a base model and to study where that stops working.

## Key terms

- **VLA (vision-language-action model)**: a vision-language model extended to output robot actions.
- **Flow matching**: training a network to predict the velocity that moves a noisy sample toward data (here A − ε along a straight line), then integrating that velocity from noise at run time.
- **Flow time τ**: how far a sample is along the path from noise (τ = 0) to data (τ = 1).
- **Euler integration**: repeatedly stepping x ← x + δ·v; π0 uses 10 steps of δ = 0.1.
- **Action expert**: π0's separate, smaller set of transformer weights for robot state and action tokens.
- **Action chunk**: a sequence of future actions (here 50) predicted in one call.
- **Cross-embodiment training**: training one model on data from many different robots, here with state and actions zero-padded to 18 numbers.
- **Temporal ensembling**: averaging the overlapping parts of successive action chunks. The authors found it hurt here.
