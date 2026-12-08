> **TL;DR** A CASIA and Li Auto team trained the same end-to-end driving model on 10 thousand to 4 million real driving demonstrations (over 30,000 hours). Open-loop trajectory error follows a power law, about 35% less error for every 10× more data. Closed-loop driving scores rise more slowly, and rule compliance stalls. Adding a few thousand examples of a weak scenario type cut its error by 10–33%, and with 2 million demos the model handled two held-out scenario types by combining skills it had learned separately.

| At a glance | |
|---|---|
| **Task** | Measure how an imitation-learned end-to-end driving model improves as its real-world training data grows from 10k to 4M demonstrations |
| **Input → output** | 7 surround cameras + a 128-beam LiDAR, the route, traffic-light state and ego motion → a 6-second ego trajectory |
| **Core idea** | Keep the model fixed and change only the data: first its amount, then its mix of scenario types, then which types are held out. Evaluate every model both open-loop and closed-loop |
| **Tested on** | 1,300 real demonstrations (open-loop) and 100 real scenes rebuilt with 3D Gaussian Splatting (closed-loop) |
| **Headline result** | Open-loop error ∝ data^(−0.188), r = −0.963; the closed-loop total rises from about 68 to about 81 with shrinking steps (read off the plot) |
| **Code** | Not stated. The paper gives no link to code or to the ONE-Drive dataset |

## Why this paper

"Just collect more data" is the default answer in end-to-end driving. A company with a fleet can follow that advice. A small team with one car in a parking garage cannot.

So for such a team the useful question is the reverse one. What does a 4-million-demonstration study say about where its *next hundred* demonstrations should go? And at what data scale does a learned planner start to do what a classical planner does for free, namely handle a situation nobody showed it?

This paper is one of the few places where those questions are answered with real-world data at industrial scale rather than with a guess.

## Before you read

- **End-to-end driving by imitation.** One network takes sensor data and outputs the trajectory the car should drive. It is trained by imitation learning: for each recorded moment, make the output close to what the human driver did next. One such training sample is called a **demonstration** here.
- **Power law and log–log plots.** A power law is y = c · x^k. If you plot log y against log x it becomes a straight line with slope k. A slope of −0.188 means that multiplying the data by 10 multiplies the error by 10^(−0.188) ≈ 0.65. The gain per added sample keeps shrinking, but never reaches zero.
- **Open-loop vs closed-loop.** Open-loop: replay a log and measure how far the predicted trajectory is from the human one. The metric here is **ADE** (average displacement error). Closed-loop: the model actually drives in a simulator, so its mistakes change what it sees next, and you score safety, comfort and so on.
- **Long tail.** Most driving is ordinary lane following. Rare situations (merging from a side road onto a highway, say) appear only a few hundred times even in a huge dataset, and those are where models fail.
- **Bird's-eye-view (BEV) feature.** A top-down grid around the car in which each cell holds a feature vector. Cameras and LiDAR are both projected into this one grid, and all later modules read it.
- **3D Gaussian Splatting (3D-GS).** A way to rebuild a recorded scene in 3D so that new camera views can be rendered quickly. Here it turns real logs into a closed-loop simulator: when the simulated car moves differently from the log, the camera images change accordingly.

## The problem

Scaling laws are well documented for language and vision models: error falls as a power of the number of parameters, the amount of data and the compute. For end-to-end driving nobody could check, because public real-world datasets are small. The paper's own count:

| Dataset | Source | Demonstrations | Closed-loop with camera images |
|---|---|---|---|
| nuScenes | Real world | 1k | No |
| nuPlan | Real world | 20k | No |
| Bench2Drive | Simulator | 10k | Yes |
| **ONE-Drive** (this paper) | Real world | 4M | Yes |

With a thousand or twenty thousand demonstrations you can see one end of the curve at best. Simulators such as CARLA give more data, but the gap to real images is large. So three questions were open:

1. Is there a data scaling law for end-to-end driving at all?
2. How does the *amount of data in each scenario type* affect performance?
3. Does more data give generalization to new scenarios?

## Key idea

Build a dataset big enough to answer the questions, then hold everything fixed except the data.

- **ONE-Drive**: about 4 million real demonstrations from many cities, weather conditions and road types, each labeled as one of **23 scenario types**.
- **One model**, trained to convergence at six data sizes.
- **Two evaluations** of every model: open-loop and closed-loop.
- Then change the *mix* of the data, not only its size.

![Figure 1. The ONE-Drive dataset. (a) Varied weather, roads and traffic. (b) Four of the 23 scenario types, each with a top-down sketch on the left (the red star is the ego car): a lane change for efficiency, queueing at a light, merging from a city side road, and a U-turn. (c) Where the driven trajectories lie relative to the car: ONE-Drive (left) spreads far wider and farther than nuPlan and nuScenes. (From the paper.)](fig1.jpg)

In Figure 1, panel (b) is the part to remember: a "scenario type" is a named driving situation such as QUEUE or U Turn, with a little sketch of what the ego car (red star) does.

**An analogy.** Think of a student preparing for an exam by solving practice problems. Solving ten times more random problems raises the practice score steadily but more and more slowly, and the practice score is not the exam. If the student is weak on one chapter, twenty extra problems from that chapter help that chapter far more than two thousand random ones. And a student who has mastered "fractions" and "word problems" separately can eventually solve a word problem with fractions, even though none was ever assigned.

| Question | The usual assumption | What this paper measures |
|---|---|---|
| Does more data help? | Yes, keep collecting | Yes in open loop (a power law); less and less in closed loop |
| Which data? | Any driving hours | Data from the weak scenario types is worth far more per sample |
| New scenarios? | Need to be collected too | At 2M demos, some can be composed from known skills |

## How it works

This is an experimental paper, so "how it works" is the design of the experiment. Steps 1 to 4 build the measuring instrument; steps 5 and 6 are the two extra experiments.

```flow
1. Collect ONE-Drive | 7 cameras and a 128-beam LiDAR record about 4 million demonstrations (over 30,000 hours).
2. Label 23 scenario types | Meta-information on navigation, lanes, obstacles and ego motion sorts each demonstration into a type.
3. Train one model at six sizes | 10k, 50k, 0.2M, 0.7M, 2M and 4M demonstrations, each trained to full convergence.
4. Test open-loop and closed-loop | ADE on 1,300 demonstrations; a driving score on 100 scenes rebuilt with 3D-GS.
5. Change the mix | Keep 2M in total, add more of two weak scenario types, and measure their ADE.
6. Hold out two types | Train on 21 types, then test on the 2 unseen ones.
```

### Step 1: Collect ONE-Drive

**What is recorded.** Seven cameras cover 360° around the car, each at 3840 × 2160 pixels, together with a 128-beam LiDAR. The dataset has about 4 million demonstrations, which the paper equates with over 30,000 hours of driving, in diverse cities, weather and road conditions.

A sense of scale (our arithmetic, since the paper does not say how long one demonstration is): 30,000 hours divided by 4 million is about 27 seconds per demonstration. nuPlan, at 20k demonstrations by the paper's count, is 200 times smaller.

![Figure 1, panel (c), enlarged. Each plot is a heat map of where human-driven future trajectories go, with the car at (0, 0) facing up; X is sideways and Y is forward, in meters. From left: ONE-Drive, nuPlan, nuScenes, and all three overlaid (ONE-Drive red, nuPlan blue, nuScenes yellow). ONE-Drive reaches 200 m ahead and tens of meters to each side; the other two stop near 100–120 m. (From the paper.)](fig9.jpg)

Figure 1(c) shows why size is not the only difference. A trajectory that ends 200 m ahead is high-speed driving, and one that ends far to the side is a turn or a lane change. The paper's reading is that ONE-Drive has a higher share of high-speed driving, turning and lane changes than the public datasets. In the overlay on the right, the yellow and blue shapes sit entirely inside the red one.

**Why it is needed.** A scaling curve needs a wide range on the data axis. From 10k to 4M is a factor of 400, about 2.6 decades. No public real-world dataset allows that.

### Step 2: Label 23 scenario types

Every demonstration is assigned to one of 23 types, defined "according to the agent behavior and traffic conditions". The labels come from meta-information of four kinds:

| Source | What it contains |
|---|---|
| Navigation | Upcoming road names, road types, number of lanes, distance to intersections |
| Static perception | Lane markings, drivable areas, intersection areas, pedestrian walkways |
| Dynamic perception | Obstacle position, velocity and size, their past and predicted future trajectories |
| Ego vehicle status | Position, velocity, acceleration, past and future trajectory |

The exact rule for each type is in the paper's supplementary material, which is not in the PDF we read.

![Figure 3. How many demonstrations each of the 23 scenario types has in the 4M training set. The vertical axis is logarithmic, from 100 to 1,000,000. Common types such as FOLLOW_CAR_STABLE and CITY_ROAD_SPLIT are near a million. Rare ones such as WAIT_TURN, HIGHWAY_NUDGE_OBS and HIGHWAY_NUDGE_VRU have only hundreds to a few thousand. (From the paper.)](fig5.jpg)

Read Figure 3 with the log axis in mind: each grid line is ten times the one below. The tallest bars (FOLLOW_CAR_STABLE, CITY_ROAD_SPLIT) are near 10⁶. The shortest (HIGHWAY_NUDGE_VRU, moving sideways around a vulnerable road user on a highway) is below 10³. So the most common type has more than a thousand times the data of the rarest. That is the long tail in one picture.

**Why it is needed.** Without labels you can only ask "how much data?". With labels you can ask "how much of *which* data?", rebalance the training set (Step 5) and remove a type entirely (Step 6).

### Step 3: Train one model at six sizes

**The model ("ONE").** A parallel modular end-to-end network in the style of PARA-Drive. The authors chose the parallel design for training stability and computational efficiency.

![Figure 2. The ONE model, left to right. Camera images and the LiDAR point cloud each go through a backbone and are fused into bird's-eye-view (BEV) features. A queue of past BEV features (t−1, t−2, …) is merged in by temporal fusion. Five decoders then run in parallel on the fused features. The planning decoder also receives the ego status, the traffic lights and the route through an MLP. (From the paper.)](fig4.jpg)

Follow Figure 2 from left to right.

- **Inputs.** The seven camera images are downsampled to 512 × 960 for training and go through a ResNet34 backbone. The LiDAR point cloud goes through its own backbone.
- **BEV encoder.** Camera features are lifted into 3D with LSS (Lift-Splat-Shoot, which spreads each image feature along its viewing ray). LiDAR points are voxelized, processed by sparse 3D convolutions and flattened along the height axis. The two are fused with squeeze-and-excitation blocks. The grid has 232 × 80 cells covering 139.2 m along the driving direction and 48 m across, so one cell is 0.6 m (our arithmetic).
- **History.** A first-in-first-out queue stores past BEV features and the relative poses. Stored features are warped to the current pose and fused in, so the model sees 2 s of history. After each frame the newest feature is pushed in and the oldest dropped.
- **Five parallel decoders**, each with its own learned queries (256-d):

| Decoder | Output | Supervision |
|---|---|---|
| Online map | Vector map: lane dividers, centerlines, crosswalks, stop lines | MapTR loss |
| 4D occupancy | 3D occupancy and its flow for the next 3 s | Occupancy and flow losses from earlier work |
| Static detection | Small static objects that occupancy tends to miss | Hungarian matching to labels |
| Motion prediction | Future trajectories of other agents | L1 loss |
| Planning | Several 6 s ego trajectories with confidence scores | Imitation of the human trajectory |

"Parallel" means the planner does not consume the other decoders' outputs. They share the BEV features and are trained together. (This is the opposite of UniAD's chained design, also in this list.)

- **Planning head.** An MLP encodes the traffic-light state, the road-level route (a set of dense waypoints) and the ego motion state. Learned ego queries cross-attend to the BEV features and output several candidate trajectories with scores. At inference the highest-scoring one is executed. The paper describes the method as imitation learning "based on mean regression"; it does not give the planning loss or its weights.

**The six training sets** have 10k, 50k, 0.2M, 0.7M, 2M and 4M demonstrations. Every model is trained "to full convergence", so larger datasets also get more steps and more GPUs.

| Demonstrations | GPUs | Training steps | Steps per demonstration (our arithmetic) |
|---|---|---|---|
| 10k | 64 A100 | 6.0 × 10⁵ | 60 |
| 50k | 64 A100 | 8.6 × 10⁵ | 17 |
| 0.2M | 128 A100 | 2.9 × 10⁶ | 15 |
| 0.7M | 320 A100 | 9.3 × 10⁶ | 13 |
| 2M | 512 A100 | 2.2 × 10⁷ | 11 |
| 4M | 512 A100 | 3.1 × 10⁷ | 8 |

**Why it is done this way.** If each model got the same number of steps, the big datasets would be undertrained and the curve would understate the value of data. Training each to convergence is the authors' answer. The price is that data and compute change together: from the smallest to the largest run, steps grow about 52-fold and GPUs 8-fold. The batch size is not given, so the last column cannot be turned into epochs.

### Step 4: Test open-loop and closed-loop

**Open-loop: ADE.** The paper uses the standard average displacement error between the predicted and the human trajectory. In its usual form (the paper does not write it out):

```
ADE = (1 / T) · Σ_t ‖ p̂_t − p_t ‖
```

p̂_t is the predicted position at future step t, p_t the position the human actually reached, and T the number of steps. In words: the average gap, in meters, between where the model says the car will be and where the driver went.

A tiny example (toy numbers for illustration, not from the paper): a prediction that is off by 0.2, 0.4, 0.6 and 1.0 m at four future steps has ADE = (0.2 + 0.4 + 0.6 + 1.0) / 4 = 0.55 m.

The scaling plot uses a "normalized ADE". The paper does not say what it is normalized by.

**Closed-loop: a weighted score.** Part of the test scenes are rebuilt with 3D-GS, so the model receives rendered camera images that follow its own motion. The drive is scored on five dimensions, each higher-is-better, and combined as

```
score = 0.25·safety + 0.15·comfort + 0.2·rule + 0.25·efficiency + 0.15·navigation
```

In words: safety and efficiency count most, a quarter each; rule compliance a fifth; comfort and navigation the rest. The paper does not define how each sub-score is computed.

A check with numbers read off the paper's plot for the 4M model (approximate): 0.25 × 82 + 0.15 × 81 + 0.2 × 77 + 0.25 × 81.5 + 0.15 × 82 ≈ 80.7. The plotted total for 4M is about 80.7 as well, so the formula and the plots agree.

**A caveat the authors state themselves.** Because of limits in the reconstruction, the closed-loop scenes are not fully aligned with the open-loop test set. The two curves are not measured on the same situations.

### Step 5: Change the mix

Take the 2M training set and its 23 types. Pick two types on which the model does badly: DOWN_SUBROAD_LC and SUBROAD_TO_MAINROAD_HIGHWAY (lane changes when leaving for a side road, and merging from a side road onto a highway, as far as the names tell). Then build new 2M training sets that contain more demonstrations of these two types and correspondingly fewer of the rest, so the **total stays at 2M**. Retrain, and measure open-loop ADE on the two types.

**Why keep the total fixed?** If you simply added data, any gain could come from volume. With the total fixed, a gain can only come from the changed distribution.

### Step 6: Hold out two types

Remove HIGHWAY_NUDGE_OBS (moving slightly sideways around an obstacle at highway speed) and WAIT_TURN (waiting, then turning) from training entirely. Train on the remaining 21 types at three sizes: 50k, 0.7M and 2M. Test on the two removed types.

One detail matters: the test examples of the two held-out types were strictly filtered so that none of them overlaps with another scenario type. Otherwise the model could have seen a near-copy under a different label.

**What it tests.** Whether the model can drive a situation it has never been shown, by combining what it learned from related situations. The paper calls this **combinatorial generalization**.

## Worked example

**Part 1. What the exponent −0.188 means in practice.** The fit is the paper's. The arithmetic below is ours.

| If you multiply the data by | The open-loop error is multiplied by | Change |
|---|---|---|
| 2 | 2^(−0.188) ≈ 0.88 | −12% |
| 10 | 10^(−0.188) ≈ 0.65 | −35% |
| 40 | 40^(−0.188) ≈ 0.50 | −50% |

To halve the error by volume alone you need about 40 times the data. Going from 2M to 80M demonstrations is a company-scale project.

**Part 2. The same gain, bought with targeted data.** These are the paper's numbers for the scenario DOWN_SUBROAD_LC, with the total kept at 2M.

| Step | Demos of this type | ADE on this type |
|---|---|---|
| Start | 4,972 | 0.788 |
| Add 2,246 | 7,218 | 0.711 (−9.7%) |
| Add 16,864 in total | 21,836 | 0.529 (−32.9%) |

The 16,864 extra demonstrations are 0.84% of the 2M set. By the power law above, a 33% cut from volume alone would take roughly 8 times more data, about 17M demonstrations (our arithmetic, and rough, because the fit is over all scenarios together). That is the paper's second finding in one line: for a weak scenario, under 1% of targeted data does what several times more untargeted data would.

**Part 3. A held-out scenario, in pictures.** HIGHWAY_NUDGE_OBS was removed from training. The figure compares three models on such scenes.

![Figure 6. Three test scenes (rows): two HIGHWAY_NUDGE_OBS and one WAIT_TURN. Left: camera views. Right: three top-down plans, each with the human trajectory in red and the prediction in blue. Green dashed box: 50k demos, type never seen. Blue box: 2M demos, type never seen. Orange box: 2M demos, type seen. In the top row the 50k prediction leaves the red line, while both 2M models follow it. (From the paper.)](fig6.jpg)

The plans on the right of Figure 6 are small, so here they are enlarged.

![Figure 6, right column enlarged. Rows are the same three scenes; columns are the three models (green box: 50k and unseen, blue box: 2M and unseen, orange box: 2M and seen). The small red box is the ego car, the red line the human trajectory and the blue line the prediction. Top row, green box: the blue line goes straight on while the red line bends left, so the 50k model does not nudge. In the blue and orange boxes blue lies on red. (From the paper.)](fig10.jpg)

Go through the enlarged figure row by row.

| Scene | 50k, unseen (green) | 2M, unseen (blue) | 2M, seen (orange) |
|---|---|---|---|
| Top: highway nudge, daytime | Blue line stays straight; the red line shifts sideways | Follows the red line | Follows the red line |
| Middle: highway nudge, night | Blue line is short and splits from the red one | Follows the red line | Follows the red line |
| Bottom: wait, then turn | Blue line separates from the red line in the turn | Close to the red line | Close to the red line |

(The descriptions of the lines are our reading of the figure.) The numbers behind the top two rows:

| Model | Trained on this type? | ADE on HIGHWAY_NUDGE_OBS |
|---|---|---|
| 50k demos | No | 1.71 |
| 0.7M demos | No | 1.20 |
| 2M demos | No | 0.48 |

At 2M the unseen type is as good as the related types the model did train on (0.50–0.59). The authors' explanation: the model learned "drive at high speed" and "nudge around an obstacle at low speed" separately, and with enough data it combines the two. For WAIT_TURN the ingredients are "turning" and "queueing at a red light".

## Results

Six models, 1,300 open-loop test demonstrations, 100 closed-loop scenes.

**1. Open-loop follows a power law.**

![Figure 4, panel (a). Open-loop error against the number of training demonstrations, both axes logarithmic. Red dots are the trained models and the dashed line is the power-law fit. Look at the third dot (0.7M): it sits well above the line. The last two dots (2M and 4M) are almost at the same height. (From the paper.)](fig2.jpg)

The paper reports the fit Y = 0.6833 · X^(−0.188) with correlation r = −0.963, where X is the number of demonstrations and Y the normalized ADE. The method is ordinary: take the logarithm of both, fit a straight line, and read the slope.

Values read off Figure 4(a) (approximate, our reading):

| Demonstrations | Normalized ADE | Change from the previous point |
|---|---|---|
| 10k | ≈ 0.81 | |
| 50k | ≈ 0.63 | −22% for 5× data |
| 0.7M | ≈ 0.48 | −24% for 14× data |
| 2M | ≈ 0.28 | −43% for 2.9× data |
| 4M | ≈ 0.27 | −4% for 2× data |

**2. Closed-loop does not.**

![Figure 4, panel (b). The five closed-loop sub-scores against the number of demonstrations (log axis). Safety (blue), efficiency (orange), navigation (green) and comfort (red) keep climbing to 81–82. Rules (purple) climbs to about 76 at 0.2M and then barely moves. (From the paper.)](fig7.jpg)

![Figure 4, panel (c). The total closed-loop score. It rises at every step, from about 68 at 10k to about 81 at 4M, but each step is smaller than the one before, so the curve bends over. (From the paper.)](fig8.jpg)

The paper gives these scores only as plots, so the values below are read from Figure 4 and are approximate (within about half a point).

| Demos | Safety | Efficiency | Navigation |
|---|---|---|---|
| 10k | ≈ 67 | ≈ 68.5 | ≈ 70 |
| 50k | ≈ 73 | ≈ 70.5 | ≈ 75.5 |
| 0.2M | ≈ 78 | ≈ 74 | ≈ 77.5 |
| 0.7M | ≈ 80 | ≈ 77.5 | ≈ 79.5 |
| 2M | ≈ 81.5 | ≈ 80.5 | ≈ 80.5 |
| 4M | ≈ 82 | ≈ 81.5 | ≈ 82 |

| Demos | Comfort | Rules | Total |
|---|---|---|---|
| 10k | ≈ 66 | ≈ 70 | ≈ 68.5 |
| 50k | ≈ 72 | ≈ 72.5 | ≈ 72.5 |
| 0.2M | ≈ 76 | ≈ 75.5 | ≈ 76 |
| 0.7M | ≈ 79 | ≈ 76.5 | ≈ 78.5 |
| 2M | ≈ 80.5 | ≈ 76 | ≈ 80 |
| 4M | ≈ 81 | ≈ 77 | ≈ 81 |

**3. Targeted data (Table III of the paper), total fixed at 2M**

| Scenario type | Demos | ADE |
|---|---|---|
| DOWN_SUBROAD_LC | 4,972 → 7,218 (+45.1%) → 21,836 (+339.2%) | 0.788 → 0.711 (−9.7%) → 0.529 (−32.9%) |
| SUBROAD_TO_MAINROAD_HIGHWAY | 643 → 1,485 (+130.9%) → 2,569 (+299.5%) | 0.786 → 0.653 (−16.9%) → 0.593 (−22.8% as printed) |

**4. Held-out scenario types (Figure 5 of the paper), ADE at 50k / 0.7M / 2M**

![Figure 5. Open-loop error on the two held-out types (red dashed boxes) next to related types that were in the training set. Blue bars: 50k demos, yellow: 0.7M, green: 2M. Top: HIGHWAY_NUDGE_OBS drops from 1.71 to 0.48 and ends level with its neighbors. Bottom: WAIT_TURN drops from 1.42 to 0.75 but stays above its neighbors. (From the paper.)](fig3.jpg)

| Scenario type | Seen in training? | ADE at 50k / 0.7M / 2M |
|---|---|---|
| HIGHWAY_NUDGE_OBS | No | 1.71 / 1.20 / 0.48 |
| HIGHWAY_LEFT_CHANGE | Yes | 1.45 / 1.15 / 0.59 |
| HIGHWAY_RIGHT_CHANGE | Yes | 1.53 / 1.19 / 0.53 |
| CITY_NUDGE_SLOW_OBS | Yes | 1.55 / 1.16 / 0.56 |
| CITY_NUDGE_STATIC_OBS | Yes | 1.43 / 1.06 / 0.50 |

| Scenario type | Seen in training? | ADE at 50k / 0.7M / 2M |
|---|---|---|
| WAIT_TURN | No | 1.42 / 1.28 / 0.75 |
| QUEUE | Yes | 1.16 / 0.88 / 0.50 |
| RIGHT_TURN | Yes | 1.07 / 0.87 / 0.53 |
| UTURN | Yes | 1.09 / 0.92 / 0.59 |
| LEFT_TURN | Yes | 1.19 / 1.00 / 0.59 |

How to read these numbers:

- **The open-loop law is real but noisy.** The plot has five points, not six: there is no dot at 0.2M (the text also says "five models"). The 0.7M point sits clearly above the fitted line, and the 2M and 4M points are almost level. The slope describes the trend over 2.6 decades; it does not predict any single step well.
- **Closed-loop gains shrink with every step.** By the plot, the total gains about 4 points from 10k to 50k and about 1 point from 2M to 4M. Per tenfold increase in data it gains roughly 6 points in the first half of the range and 3.5 in the second (our arithmetic on plot readings). It is still rising at 4M.
- **Rules are the bottleneck.** From 10k to 4M, safety and comfort gain about 15 points, efficiency 13, navigation 12, and rules only 7, almost all of it before 0.2M. The authors' reason: traffic rules are never in the loss. The model has to infer them from image–trajectory pairs, which invites causal confusion (copying a correlated cue instead of the real cause, such as braking because the car ahead brakes rather than because the light is red).
- **Navigation and efficiency rise steadily** because, as the authors put it, they are directly related to trajectory and path training.
- **Safety and comfort** rise quickly and then slow between 200k and 700k demos. The authors' hypothesis is that once the trajectory fit is good, small fitting errors rarely decide safety, so further gains must come from the *distribution* of the data. This hypothesis is what motivates experiments 3 and 4.
- **Targeted data: 10–33% for a few thousand samples.** The second type went from 643 to 2,569 demos, under 2,000 added, and its error fell by about a quarter.
- **Returns on targeted data also shrink.** For the second type, the first 842 added demos cut the error by 16.9% and the next 1,084 by a further 9% (0.653 → 0.593).
- **Generalization is uneven.** Highway nudge fully closes the gap at 2M and is even slightly better than its seen neighbors. Wait-to-turn improves a lot but is still at 0.75 against 0.50–0.59 for its neighbors. At 50k both held-out types are clearly worse than seen types, and at 0.7M the gap for WAIT_TURN (1.28 vs 0.87–1.00) is still as large as at 50k.
- **Everything gets better with data, seen or unseen.** The seen neighbors also fall from about 1.1–1.5 to 0.5–0.6. The held-out result is about the *gap* to those neighbors, not about the absolute number.

## Limitations

- **Closed-loop evidence is thin.** 100 reconstructed scenes, not aligned with the open-loop set, six points and no fitted curve. "Not a power law in closed loop" is a visual reading. A score with a ceiling also cannot follow the same kind of law as an error that can shrink toward zero (our remark).
- **Experiments 3 and 4 are open-loop only.** ADE says nothing about collisions or rule violations in those scenarios, and the paper itself shows that open-loop and closed-loop disagree.
- **Data and compute are confounded.** Bigger datasets were trained for up to 50 times more steps on up to 8 times more GPUs, so the curves mix both effects.
- **The printed fit does not match the plot (our reading).** Read literally, Y = 0.6833 · X^(−0.188) gives about 0.12 at 10k demonstrations, while the plot shows about 0.8 there. The numbers fit if 0.6833 is the intercept in log space, that is log₁₀Y = 0.6833 − 0.188 · log₁₀X, which gives 0.85 at 10k and 0.28 at 4M. The slope, which carries the conclusion, is consistent with the plot.
- **The scenario counts do not line up (our reading of a plot).** In Figure 3 the bars for DOWN_SUBROAD_LC and SUBROAD_TO_MAINROAD_HIGHWAY in the 4M set are at roughly 5 × 10⁴ and 10⁴. Table III starts them at 4,972 and 643 in the 2M set, about ten times fewer than half of those bars. The paper does not say how the 2M set was drawn.
- **Small inconsistencies.** The text says "doubling" the targeted data where the table shows +45% for one type. The table prints −22.8% for 0.786 → 0.593, which is −24.6% by our arithmetic. The text says "five training datasets" and lists six sizes. The paper announces "three methodologies" of evaluation and names two; the "real-world deployment" mentioned in the introduction has no reported numbers.
- **Undefined quantities.** What one demonstration contains, how ADE is normalized, how the five closed-loop sub-scores are computed, and the batch size are not given.
- **One architecture.** A BEV, regression-style imitation model. The authors list other model families (visuomotor policies, vision-language-action models) and self-supervised pre-training as future work.
- **Proprietary data.** The paper does not say ONE-Drive will be released, so the study cannot be reproduced outside the company.

## Questions you might have

**Q. What exactly is one "demonstration"?**
The paper does not define it. From its own totals, 4 million demonstrations and over 30,000 hours, one demonstration averages about 27 seconds of driving (our arithmetic). So think of a short clip with sensor data and the trajectory the human drove, labeled with one scenario type.

**Q. If the open-loop error keeps falling, why does rule compliance stop improving?**
Because the two measure different things. ADE rewards being close to the human trajectory on average, and most of that is geometry: following the lane at the right speed. Obeying a traffic light or a stop line is a rare, discrete decision that the loss never names. The authors point to causal confusion: the network can fit the trajectories using cues that merely correlate with the rule, and more of the same data does not break that correlation.

**Q. Is it fair to compare models when the big ones also got far more compute?**
It is a deliberate choice with a cost. Training every model to convergence avoids penalizing large datasets with too few steps. But it means "more data" in this paper always comes with more training steps and more GPUs, and the paper has no run that separates the two. Read the curves as "what you get when you scale data and train properly on it".

**Q. Why not simply collect more of everything instead of hunting for specific scenarios?**
Cost. By the paper's own fit, cutting the error by a third through volume takes about 8 times the data (our arithmetic). The targeted experiment got the same cut on one weak type with extra data worth 0.84% of the set. The condition is that you can find and label the weak scenarios, which is what the 23-type taxonomy is for.

**Q. Is "combinatorial generalization" really shown?**
It is shown for two held-out types, in open loop, with one model family. For highway nudging the gap to seen types disappears at 2M. For wait-and-turn it does not (0.75 vs 0.50–0.59). The explanation that the model "combines" separately learned skills is the authors' interpretation of these numbers; the paper has no experiment that isolates the mechanism.

**Q. How does the "ONE" model relate to UniAD?**
Both turn sensors into a BEV feature and attach task decoders with queries. UniAD chains the tasks: tracking and mapping feed motion, which feeds occupancy and planning. ONE runs the decoders in parallel, following PARA-Drive, so the planner reads only the shared BEV feature plus route, traffic-light and ego information. ONE also uses LiDAR and a 6 s plan, where UniAD is camera-only with a 3 s plan.

**Q. What can a small team take from a 4M-demonstration study?**
The method, not the numbers. Fix the model, vary only the data, and evaluate in closed loop as well as open loop. Sort your data into scenario types, find the worst type, and add data there first. And do not expect a learned policy to compose skills at a few thousand demonstrations: here that only appeared at millions.

## Practical lens

**Where it fits a parking stack.** A parking team will rarely have 4M demonstrations, so this paper is not a recipe to copy. It is a price list. It tells what learning costs at each scale, and that is exactly what is needed when deciding how much of a parking or low-speed driving stack to learn. In learned-sampling parking planners the learned components are small and sit inside a classical planner, for example a network that predicts where good trajectories lie (IROS 2023) or a learned sampling strategy. The planner around them composes maneuvers by search, with no data at all.

**What would break on a real car.**

- **The data scale.** Combinatorial generalization appeared at 2M demonstrations. At 50k the held-out scenarios were clearly worse. A small team collects thousands of demonstrations, not millions. At that scale an end-to-end policy should be expected to fail on layouts it has not seen, while TargetTree-RRT\* and narrow-space planners combine "reverse", "avoid the pillar" and "enter the slot" for free.
- **The metric.** Their open-loop curve looked fine while rule compliance stalled. For parking the closed-loop numbers that matter are final pose error, collisions with pillars and cars, and the number of gear changes. ADE against a human parking trajectory says little.
- **The scenario list.** All 23 types are road driving. There is no parking and no reversing, so none of the curves transfers directly.

**What you could try in a week.** Use a sampling-based parking planner as a data generator in simulation, as SEG-Parking does. Train the learned sampling network at 1k, 5k, 25k and 100k demonstrations. Plot open-loop prediction error next to closed-loop planning success rate and time to first solution. If the curves diverge as they do here, define a parking taxonomy (reverse perpendicular, parallel, angled, slot next to a pillar, another car in the aisle), double the data only for the worst type, and measure the change.

**Paper opportunity.** "How much data does a learned sampler need?" A scaling study for learned sampling distributions in parking, with an honest comparison point: the number of demonstrations at which the learned sampler starts to beat uniform or heuristic sampling in closed loop. A second idea comes from their test bench. They rebuild real scenes with 3D-GS to test a camera policy in closed loop. Parking garages are already mapped for SLAM, so turning those logs into a splat-based closed-loop testbed for AVM-based parking would connect planning and SLAM.

## Key terms

- **Demonstration**: one training sample of recorded human driving (sensor input plus the trajectory the driver took).
- **Scaling law**: an empirical rule that error falls as a power of data (or model size, or compute); a straight line on a log–log plot.
- **ADE (average displacement error)**: mean distance between predicted and human trajectory points; an open-loop metric.
- **Closed-loop score**: here, a weighted sum of safety, comfort, rule, efficiency and navigation scores from actually driving in simulation.
- **Long-tail scenario**: a rare situation that is underrepresented in the data.
- **Causal confusion**: an imitation model latching onto a cue that correlates with the expert's action instead of its real cause.
- **Combinatorial generalization**: handling a new situation by combining skills that were learned separately.
- **3D Gaussian Splatting (3D-GS)**: a scene reconstruction method that renders new camera views quickly; used here to build a closed-loop simulator from real logs.
