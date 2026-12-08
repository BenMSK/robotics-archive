> **TL;DR** Shift & Drift stress-tests planners trained on nuPlan in two ways. First, zero-shot on 1,182 scenarios converted from drone recordings of four German cities and San Francisco, full of pedestrians and cyclists. Second, with noise injected into the ego car's acceleration and steering commands. Imitation-learned planners lose up to 76% of their score, the rule-based PDM-Closed stays safe but makes little progress, and the RL-trained CaRL degrades the least (93.87 → 72.57 in new cities, and never below 85 under noise at home).

| At a glance | |
|---|---|
| **Task** | Measure how planners trained on nuPlan hold up in cities they never saw and on a car that does not follow commands exactly |
| **Input → output** | Any nuPlan-compatible planner, unchanged → nuPlan closed-loop score (0–100) and its sub-metrics on new scenarios and under actuation noise |
| **Core idea** | Two independent stress tracks on the unchanged nuPlan simulator: drone data converted to nuPlan format (new places, no occlusion), and AWGN or Ornstein–Uhlenbeck noise added to the acceleration and steering-rate commands |
| **Tested on** | 5 planners (PDM-Closed, PlanTF, PLUTO, Diffusion Planner, CaRL) on nuPlan Val14 and on 1,182 DeepPlan scenarios, non-reactive and reactive, 6 noise settings × 3 seeds |
| **Headline result** | On DeepPlan (non-reactive) CaRL scores 72.57, PDM-Closed 48.07 and the three IL planners 34–37. Under high OU noise on Val14 CaRL keeps 87.08 while the IL planners fall to 43–63 |
| **Code** | Code and data: github.com/alessandro-canevaro/Shift-Drift |

## Why this paper

Almost every learned planner we read about is trained and tested in the same few cities, on a simulated car that does exactly what it is told. A real car drives somewhere else, and its steering and throttle never follow the command perfectly.

This paper measures both gaps separately: a new place, and an imperfect body. The "new place" includes pedestrian zones and parking lots, which is close to the parking setting. The "imperfect body" test is simple enough to copy into any simulator in an afternoon.

For a planning person it is also a rare three-way comparison. A rule-based planner, three imitation-learning planners and one reinforcement-learning planner are put under the same stress, and they fail in three different ways.

## Before you read

- **nuPlan and the closed-loop score (CLS).** nuPlan is a large driving dataset (Las Vegas, Boston, Pittsburgh, Singapore) with a simulator. The planner drives the ego car for 15 s while the rest of the scene plays back. The result is a score from 0 to 100. An at-fault collision or leaving the drivable area sets the scenario's score to zero. The rest is a weighted average of progress, time-to-collision, speed-limit and comfort terms. "Val14" is the usual validation split, with 1,118 scenarios.
- **Non-reactive and reactive.** In non-reactive mode (NR), all other agents replay the recorded log whatever the ego does. In reactive mode (R), neighboring vehicles are driven by IDM, a simple car-following model, so they brake for the ego. Pedestrians and cyclists still replay the log.
- **Three families of planner.** A **rule-based** planner follows hand-written rules (PDM-Closed builds on IDM). An **imitation-learning (IL)** planner is trained to reproduce human trajectories from the log. A **reinforcement-learning (RL)** planner is trained by trial and error in the simulator to maximize a reward.
- **Compounding error.** A planner trained only on expert driving has never seen what the world looks like after a small mistake. One small error leads to an unfamiliar state, which leads to a bigger error.
- **From plan to motion.** The planner outputs a trajectory. A low-level controller turns it into two commands, a longitudinal acceleration and a steering rate, and a vehicle model integrates those commands into the next pose. In a standard benchmark this last step is ideal: the car does exactly what was commanded. (This is general background on how nuPlan-style simulators work, not a description from the paper.)
- **Zero-shot.** Testing in a new domain with no retraining and no fine-tuning.

## The problem

Standard closed-loop benchmarks test on held-out scenes from the same cities as the training data. Three weaknesses stay hidden.

| Hidden weakness | Why the usual benchmark misses it | What happens in reality |
|---|---|---|
| **Semantic shift** | Test maps and traffic habits match the training set | A planner that memorized map-specific patterns or latched onto spurious cues (causal confusion) meets new layouts and crowds |
| **State-distribution drift** | The simulated car executes commands with an ideal model | Model errors, latency and actuator noise push the car into states the planner never saw |
| **Occlusion in the logs** | Data recorded from a car misses agents hidden behind other objects | When the simulated ego leaves the recorded path, it drives through "phantom empty space" where real people were |

The third row deserves a second read, because it is easy to miss. In closed-loop simulation the ego always leaves the recorded path a little. If the log came from a car's own sensors, the areas that car could not see are empty in the log, whether or not somebody was there. The simulator then lets the ego drive through them and reports a safe run.

The authors also point at the closest earlier effort, interPlan. It has hard scenarios, but only 80 of them, written by hand. The paper's own comparison:

| Attribute | nuPlan | interPlan | DeepPlan (this paper) |
|---|---|---|---|
| Data source | Vehicle | Vehicle | Aerial (drone) |
| Occlusion-free tracking | No | No | Yes |
| Geographic coverage | US + Singapore | US + Singapore | US + Germany |
| Semantic shift | Limited | By scenario design | Yes |
| Train–test overlap risk | High | Moderate | Low |
| Scenario count | 1,118 | 80 | 1,182 |

## Key idea

Build two independent tracks on top of the unchanged nuPlan simulator and metrics, so that any nuPlan planner runs without modification.

1. **Semantic Shift Track.** Convert DeepScenario Open 3D (DSC3D), a drone dataset, into nuPlan format. The result is called **DeepPlan**. A drone sees everything from above, so no agent is hidden.
2. **State-Distribution Drift Track.** Add random noise to the ego's commanded acceleration and steering rate, either as independent jitter or as a slowly wandering bias.

![Figure 1. The two tracks. Left: drone data from DSC3D is converted into the standard nuPlan format, giving new cities to drive in (Semantic Shift Track). Right: noise is injected into the ego's actuation, so the executed path (light blue, bottom right) wanders away from the plan (State-Distribution Drift Track). (From the paper.)](fig1.jpg)

In Figure 1, look at the two small sketches on the right. "Noise" is a path that jitters around the plan. "Drift" is a path that slides steadily to one side. They are the two noise models of Track 2, and the second turns out to be the dangerous one.

**An analogy.** You passed your driving test in your hometown, in the instructor's well-kept car. Track 1 puts you in a foreign old town at market time. Track 2 gives you a car whose steering pulls to one side. Neither is exotic, and a licence that only holds at home in a perfect car is not worth much.

| | Standard nuPlan test | Shift & Drift |
|---|---|---|
| Test cities | Same as training (US + Singapore) | US + Germany, never seen |
| Data source | Sensors on a car, with occlusions | Drone, occlusion-free |
| Road users | Mostly vehicles | Many pedestrians and cyclists |
| Actuation | Ideal | Perturbed by noise |
| Scenario count | 1,118 (Val14) | 1,182 (DeepPlan) |

## How it works

```flow
1. Convert the maps | OpenDRIVE maps become nuPlan vector maps: lane boundaries, centerlines, roadblocks, speed limits and detected intersections.
2. Cut episodes and pick egos | 12.5 Hz drone recordings are cut into 18 s windows. Every moving, non-overlapping car becomes the ego of its own episode.
3. Write nuPlan logs | Episodes are upsampled to 20 Hz, with 3 s of history and 15 s of future, and all agent states are stored.
4. Filter and inspect | Scenarios where even the human log fails are dropped. A person checks the rest.
5. Adjust the thresholds | Seven nuPlan thresholds are relaxed so that safe human driving in dense streets is not scored as a violation.
6. Inject actuation noise | AWGN or OU noise is added to the acceleration and steering-rate commands, at three levels.
7. Evaluate zero-shot | nuPlan-trained planners run unchanged, with and without noise, in non-reactive and reactive mode.
```

Steps 1–5 build Track 1 (DeepPlan). Step 6 is Track 2. Step 7 runs both.

### Step 1: Convert the maps

**In:** an OpenDRIVE map file for each DSC3D location. **Out:** a nuPlan vector map in GeoPackage layers.

A planner trained on nuPlan expects nuPlan's map layers: lane boundaries, centerlines, roadblocks (groups of parallel lanes used for routing) and speed limits. The pipeline extracts them from OpenDRIVE and does three more things.

- It **detects intersections** automatically, by finding where lane polygons overlap.
- It **aligns coordinates**, from GPS/OpenDRIVE to UTM, and registers the ego poses in the same frame.
- It builds an **R-tree spatial index**, so that the simulator can query "which lane is under this point?" quickly.

Why this matters: the planner gets the same kind of input as in training. If it fails, the reason is the new place, not an unfamiliar input format.

### Step 2: Cut episodes and pick egos

**In:** raw drone recordings at 12.5 Hz, where every road user is a tracked box. **Out:** many 18 s episodes, each with one car named as the ego.

The recordings are cut into 18 s sliding windows (225 frames at 12.5 Hz) with 6 s of overlap, so a new window starts every 12 s.

Drone data has no ego car, so one has to be chosen. Every tracked agent in a window is tested against three rules.

| Rule | Why (our reading) |
|---|---|
| It is a vehicle. Pedestrians, cyclists and trucks are excluded | The planners were trained to drive a car |
| Its peak speed in the window exceeds 1.0 m/s | A parked car gives a scenario with nothing to plan |
| Its bounding box never overlaps another agent's | An overlap means a tracking error or a real collision; either way the "expert" is not usable |

Each vehicle that qualifies yields its own episode, so one window can produce several scenarios with the same traffic seen from different cars.

### Step 3: Write nuPlan logs

Each episode is upsampled from 12.5 Hz to nuPlan's 20 Hz by linear interpolation, which gives 360 frames. Frame 60 is defined as "now" (t = 0). That leaves 3 s of history, which planners use as input, and 15 s of future, which is the length of a nuPlan simulation.

For every tracked agent the pipeline computes position, velocity, acceleration and heading, and writes them with the ego's odometry into nuPlan's SQLite log format. From the simulator's point of view the file now looks like any nuPlan log.

### Step 4: Filter and inspect

A converted scenario can be broken: a wrong route, a map error, an ego that barely moves. Two checks remove these.

1. **Automatic filter.** Each scenario is run in the closed-loop simulator with the "log playback planner", which simply replays the recorded human trajectory. If even that produces an at-fault collision, a drivable-area violation or too little progress, the scenario is malformed and is discarded. The logic: a scenario the real driver "fails" cannot be a fair test.
2. **Manual inspection.** A tool renders every remaining scenario with its map layers and the recorded ego trajectory. A reviewer checks it and corrects the route's roadblock assignment where needed.

The result is 1,182 scenarios: Sindelfingen 490, Stuttgart 206, Munich 205, San Francisco 180, Berlin 101.

![Figure 2. Average number of agents per scenario. DeepPlan has 74.9 vehicles, 49.0 pedestrians and 9.2 bicycles. nuPlan Val14 has 29.5, 28.5 and 0.2. interPlan has 9.1, 0.3 and 0.0. (From the paper.)](fig2.jpg)

In Figure 2, compare the right group of bars with the left one. DeepPlan has about 2.5 times the vehicles and 1.7 times the pedestrians of Val14, and cyclists go from almost none to nine per scene. The paper names three kinds of shift in these scenes: new layouts such as pedestrian areas and parking lots, dense interaction with pedestrians and cyclists, and European driving habits.

![Figure 3, bottom row, first three panels. What DeepPlan scenes look like. Magenta boxes are other vehicles, many of them parked in rows. Dark blue dots are pedestrians. The small colored boxes are the ego positions of the different planners (grey = human log, blue = CaRL, orange = Diffusion Planner, green = PDM-Closed, purple = PlanTF, red = PLUTO). Left: Diffusion Planner freezes on an empty road. Middle: parked vehicles must be passed using the opposite lane; most planners stay behind and CaRL gets past. Right: CaRL moves into the opposite lane to avoid a pedestrian. (From the paper.)](fig5.jpg)

Look at the middle panel of this figure. The rows of magenta boxes are parked cars, and the road between them is narrow. This is much closer to a parking-lot aisle than to a nuPlan boulevard.

### Step 5: Adjust the thresholds

nuPlan's metrics use thresholds, for example "a time-to-collision under 1.0 s is a violation". They were set for wide North American lanes. In dense European streets a careful human driver passes closer to others and sometimes leaves the nominal lane to yield. So seven thresholds are relaxed. The scoring formulas are not changed.

| Threshold | nuPlan default | DeepPlan |
|---|---|---|
| Driving-direction compliance | 2.0 m | 4.0 m |
| Driving-direction violation | 6.0 m | 10.0 m |
| Drivable-area violation | 0.3 m | 3.0 m |
| Max longitudinal jerk | 4.13 m/s³ | 6.0 m/s³ |
| Min longitudinal acceleration (braking) | −4.05 m/s² | −6.0 m/s² |
| Max longitudinal acceleration | 2.40 m/s² | 4.0 m/s² |
| Minimum time-to-collision | 1.0 s | 0.5 s |

The sanity check: with the default thresholds the human log itself scores about 65 on DeepPlan, mostly for "violations" that were safe maneuvers. With the new thresholds it scores about 90. The authors contrast this with interPlan, which changes the metric logic itself.

### Step 6: Inject actuation noise

**In:** the command the low-level controller wants to apply, u = [a, δ̇]: longitudinal acceleration and steering rate. **Out:** the command the simulated car actually executes.

The authors say plainly that they do not try to copy a specific car. The two noise models are "standardized stress-test proxies".

**Model A: AWGN (additive white Gaussian noise).**

```
a_applied = a_cmd + ε_a,      ε_a ~ N(0, σ_a²)
δ̇_applied = δ̇_cmd + ε_δ,     ε_δ ~ N(0, σ_δ²)
```

At every simulation step a fresh random number is added to each command. The numbers at different steps are independent. It stands for high-frequency jitter: the car twitches, but the twitches average out.

**Model B: Ornstein–Uhlenbeck (OU) noise.** The applied command is again "command plus noise", but now the noise x has memory. In continuous time:

```
dx = θ · (μ − x) · dt + σ · dW
```

Here μ is the long-term mean (0 in the paper), θ is the mean-reversion rate (2.0 per second), σ is the volatility and dW is a small random increment. In words: the noise is pulled back toward zero at a rate proportional to how far it is from zero, while random kicks keep pushing it away. In the simulator it is advanced one step at a time (the Euler–Maruyama scheme):

```
x(k+1) = x(k) + θ · (μ − x(k)) · Δt + σ · √Δt · ε,      ε ~ N(0, 1)
```

A two-line example at the high steering level (σ = 0.3), assuming a step Δt = 0.1 s (the paper does not state the step): if the noise is currently +0.15 rad/s, the pull-back removes 2.0 × 0.15 × 0.1 = 0.03, leaving 0.12. Then a random kick with standard deviation 0.3 × √0.1 ≈ 0.095 is added. So 80% of the old error survives each step.

The paper gives two properties of this noise. Its correlation with itself after a delay τ decays as e^(−θτ), so the correlation time is 1/θ = 0.5 s: the error lasts for many frames. And the pull-back term keeps it bounded, so it does not wander off like a random walk. It stands for a slow, systematic error such as wheel misalignment or crosswind.

| | AWGN | OU |
|---|---|---|
| What it is | A fresh, independent Gaussian sample at every step | Noise with memory: it wanders, and is pulled back toward zero |
| Stands for | High-frequency jitter | A slow bias such as wheel misalignment or crosswind |
| Parameters | σ only | σ, mean-reversion rate θ = 2.0 s⁻¹, mean μ = 0 |
| What the planner must do | Stay smooth | Actively cancel an error that lasts many frames |

Both use the same three levels:

| Level | σ for acceleration | σ for steering rate |
|---|---|---|
| Low | 0.5 m/s² | 0.1 rad/s |
| Mid | 1.0 m/s² | 0.2 rad/s |
| High | 1.5 m/s² | 0.3 rad/s |

The acceleration and steering noises are two independent processes. Every setting is run with three random seeds, and the tables report the mean and standard deviation.

### Step 7: Evaluate zero-shot

Five planners, all trained on nuPlan only, are run without any change.

| Planner | Family | How it works, in one line |
|---|---|---|
| PDM-Closed | Rule-based | A nuPlan challenge winner. Built on IDM car-following; the paper describes it as a deterministic baseline with strong safety and interpretability |
| PlanTF | IL | A transformer trained to imitate logged trajectories |
| Diffusion Planner | IL | A generative (diffusion) model of trajectories |
| PLUTO | IL + rules | An imitation planner with a rule-based refinement layer on top |
| CaRL | RL | Trained with PPO in closed-loop nuPlan simulation, in both non-reactive and reactive mode, on a reward made of progress, safety and comfort |

The final score is nuPlan's closed-loop score. Its ingredients, which appear in the result tables:

| Metric | What it measures |
|---|---|
| DAC, drivable area compliance | Staying on the road |
| DDC, driving direction compliance | Not driving against the traffic flow |
| EIC, ego is comfortable | Jerk and lateral acceleration within limits |
| EMP, ego is making progress | Binary: at least 20% of the expert's progress |
| PER, progress along expert route | Ego progress divided by expert progress |
| NCR, non-collision rate | Share of scenarios without an at-fault collision |
| SLC, speed limit compliance | Not exceeding the speed limit |
| TTC, time to collision | Keeping a time buffer to other agents |

## Worked example

**Part 1. From one drone clip to scenarios.** Toy numbers for illustration, not from the paper. Take a 60 s drone clip of a junction.

| Step | Arithmetic | Result |
|---|---|---|
| Windows of 18 s, a new one every 12 s | starts at 0, 12, 24, 36 s | 4 windows |
| Frames per window at 12.5 Hz | 18 × 12.5 | 225 |
| Suppose 3 cars qualify as ego in each window | 4 × 3 | 12 episodes |
| Frames per episode after upsampling to 20 Hz | 18 × 20 | 360 |
| History and future around frame 60 | 60 / 20 and 300 / 20 | 3 s and 15 s |
| Suppose 2 episodes fail the log-replay filter | 12 − 2 | 10 scenarios |

Each of those 10 scenarios contains every pedestrian and cyclist the drone saw, including the ones a car in the scene could not have seen.

**Part 2. Why correlated noise is worse.** Toy numbers again. Assume a simulation step of 0.1 s. At one instant the steering-rate noise happens to be +0.15 rad/s, and after that no new randomness arrives.

| Time after the kick | AWGN | OU (θ = 2.0) |
|---|---|---|
| 0.0 s | 0.15 | 0.15 |
| 0.1 s | 0 | 0.12 |
| 0.2 s | 0 | 0.096 |
| 0.3 s | 0 | 0.077 |
| 0.5 s | 0 | 0.049 |
| Total steering-angle error | 0.015 rad (0.9°) | 0.075 rad (4.3°) |

With AWGN the disturbance is gone on the next step. With OU each step keeps 80% of the previous value, so the same kick turns the wheels five times further before it fades. In the real process new kicks keep arriving on top. A planner that only "matches the expert at this state" has nothing that pushes back against a bias like this.

**Part 3. Scenes from the paper.** In all panels of Figure 3 the colored boxes are the ego under the different planners: grey = human log, purple = PlanTF, green = PDM-Closed, red = PLUTO, orange = Diffusion Planner, blue = CaRL. Magenta boxes are other vehicles, dark blue dots pedestrians, cyan marks cyclists.

![Figure 3, top row, first three panels. A right turn in DeepPlan at t = 2, 4 and 6 s. The junction is surrounded by pedestrians (dark blue dots) and cyclists (cyan). The colored box near the junction is the ego. (From the paper.)](fig4.jpg)

![Figure 3, top row, last two panels. The same right turn at t = 8 and 10 s. At 10 s the grey box (human log) has completed the turn while the purple box (PlanTF) is still behind. (From the paper.)](fig6.jpg)

The right turn with dense pedestrians, as the authors describe it:

| Planner | What it does | Kind of failure |
|---|---|---|
| Diffusion Planner | Proceeds aggressively, collides | Safety-critical |
| PDM-Closed | Proceeds aggressively, collides | Safety-critical |
| PlanTF | Does not commit to moving forward | No progress |
| PLUTO | Yields | None |
| CaRL | Yields | None |

The paper does not say whether each panel shows all planners or only some of them, so we do not read more from the box colors than the last panel makes obvious.

![Figure 3, middle row, first three panels. An unprotected left turn at t = 1, 2 and 3 s. The ego boxes of the different planners start together at the bottom of the junction and begin to separate. (From the paper.)](fig7.jpg)

![Figure 3, middle row, last two panels. The same left turn at t = 4 and 5 s. The planners have split three ways: orange (Diffusion Planner) heads up the page, blue (CaRL) and green (PDM-Closed) turn left, red (PLUTO) and purple (PlanTF) are still near the entry. (From the paper.)](fig8.jpg)

About this unprotected left turn the paper only says that "several planners fail to account for oncoming traffic". The three-way split in the last panel is our reading of the picture. It shows the point of the benchmark well: on Val14 these planners score within 10 points of each other, and here they do three different things in five seconds.

![Figure 3, bottom row, last two panels. Left: a bus (the long magenta box) confuses all planners, which stop in poor positions. Right: a scene so crowded with pedestrians, cyclists and parked cars that every planner fails. (From the paper.)](fig9.jpg)

The paper calls the right panel of this figure "extreme urban density" with "universal failure across all models".

The drift scene, on a straight road:

![Figure 4. Four copies of the same road section. Panel 1: nominal paths of the human log (black), CaRL (blue) and Diffusion Planner (orange). Panel 2: CaRL with high OU drift (dashed) stays on its nominal line. Panel 3: Diffusion Planner with high AWGN wobbles but stays in lane. Panel 4: Diffusion Planner with high OU drift slowly leaves its lane. (From the paper.)](fig3.jpg)

In Figure 4, compare panels 3 and 4: the same planner, the same σ, and only the kind of noise differs. Under OU noise the Diffusion Planner drifts from the lane center over several seconds and ends up crossing into oncoming traffic. CaRL (panel 2) stays centered throughout.

## Results

**Setup.** Five planners, all trained on nuPlan only. Scores are nuPlan's CLS (0–100, higher is better). "Log" is the recorded human trajectory, replayed. NR = non-reactive, R = reactive.

**Track 1: new cities (non-reactive CLS)**

| Planner | Val14 | DeepPlan | Worst city |
|---|---|---|---|
| Human log | 96.39 | 90.71 | 85.03 (Berlin) |
| PDM-Closed | 92.84 | 48.07 | 27.22 (Sindelfingen) |
| PlanTF | 84.27 | 34.00 | 28.84 (Sindelfingen) |
| PLUTO | 92.88 | 36.74 | 11.94 (Sindelfingen) |
| Diffusion Planner | 89.87 | 37.49 | 21.50 (Munich) |
| **CaRL** | 93.87 | **72.57** | 57.59 (Munich) |

**Per city, non-reactive CLS (Sindelfingen / Munich / Stuttgart / Berlin / San Francisco)**

| Planner | Sindelfingen / Munich / Stuttgart | Berlin / San Francisco |
|---|---|---|
| Human log | 88.35 / 90.00 / 96.95 | 85.03 / 93.97 |
| PDM-Closed | 27.22 / 57.02 / 59.59 | 54.58 / 77.77 |
| PlanTF | 28.84 / 29.24 / 40.58 | 44.14 / 40.28 |
| PLUTO | 11.94 / 45.57 / 55.44 | 61.98 / 59.53 |
| Diffusion Planner | 49.16 / 21.50 / 31.57 | 26.57 / 36.80 |
| **CaRL** | 73.51 / 57.59 / 72.73 | 73.33 / 86.47 |

**Where the points are lost on DeepPlan (non-reactive)**

| Planner | Makes progress (EMP) | Progress along route (PER) | Non-collision rate (NCR) |
|---|---|---|---|
| Human log | 99.83 | 99.13 | 100.00 |
| PDM-Closed | 66.67 | 50.21 | 89.25 |
| PlanTF | 52.36 | 36.22 | 86.04 |
| PLUTO | 52.69 | 39.14 | 88.98 |
| Diffusion Planner | 63.28 | 48.65 | 78.93 |
| **CaRL** | **91.37** | **83.29** | 89.25 |

**The other sub-metrics on DeepPlan (non-reactive)**

| Planner | DAC / DDC | EIC (comfort) | SLC / TTC |
|---|---|---|---|
| Human log | 100.00 / 94.83 | 90.77 | 99.97 / 90.77 |
| PDM-Closed | 98.81 / 99.11 | 72.17 | 99.99 / 77.75 |
| PlanTF | 98.81 / 98.77 | 78.93 | 99.98 / 78.34 |
| PLUTO | 99.82 / 99.51 | 69.89 | 99.99 / 80.91 |
| Diffusion Planner | 97.63 / 97.29 | 61.92 | 99.97 / 74.11 |
| CaRL | 99.74 / 97.03 | 77.66 | 99.98 / 78.08 |

**Reactive mode (CLS, and the two key sub-metrics on DeepPlan)**

| Planner | Val14 / DeepPlan | PER | NCR |
|---|---|---|---|
| Human log | 82.02 / 71.63 | 99.13 | 78.25 |
| PDM-Closed | 92.12 / 49.95 | 53.03 | 90.10 |
| PlanTF | 76.95 / 49.44 | 58.71 | 83.76 |
| PLUTO | 92.06 / 63.03 | 60.57 | 89.33 |
| Diffusion Planner | 82.80 / 49.39 | 74.33 | 71.99 |
| **CaRL** | 93.12 / **70.27** | 84.12 | 84.43 |

How to read Track 1:

- **The home benchmark hides the differences.** On Val14 the five planners sit within 10 points of each other. On DeepPlan they spread over almost 40.
- **IL planners fail unsafely or stand still.** Diffusion Planner drops to 21.50 in Munich, 76% below its Val14 score, and has the lowest non-collision rate (78.93). PlanTF makes the least progress, and in about half of the scenarios PlanTF and PLUTO do not reach even 20% of the expert's progress (EMP 52).
- **The rule-based planner fails conservatively.** PDM-Closed keeps the best non-collision rate (tied with CaRL at 89.25 in NR mode) but covers only half of the route. The paper's reading is that hand-written heuristics are too rigid for dense interaction.
- **CaRL keeps both** progress (83.29) and safety. It beats the next best planner by 24.5 points. It is still 18 points below the human log.
- **Sindelfingen decides the average.** It holds 41% of the scenarios, and it is where PDM-Closed (27.22), PlanTF (28.84) and PLUTO (11.94) are weakest. Diffusion Planner is the exception: Sindelfingen is its best city (49.16) and Munich its worst. The paper does not say what makes Sindelfingen different.
- **Reactive traffic helps PLUTO a lot.** With IDM-driven vehicles its DeepPlan score rises from 36.74 to 63.03 (+71.5%). The authors suggest that IDM cars leave larger safety margins than replayed humans do. PlanTF gains about 15 points (to 49.44), PDM-Closed about 2 (to 49.95). The text says "~4–15 points" for these two, which does not match the table for PDM-Closed.
- **CaRL is the only planner that does not gain in reactive mode** (72.57 → 70.27), and its non-collision rate there (84.43) is below PDM-Closed and PLUTO.
- **The reactive "human" is not a ceiling.** The replayed log scores only 71.63 on DeepPlan in reactive mode, with a non-collision rate of 78.25. Our reading: the replayed ego cannot respond when IDM-driven cars behave differently from the recording. Reactive DeepPlan scores are therefore harder to interpret than non-reactive ones.
- **"Low DDC" for IL is only partly visible.** The paper says IL planners show low non-collision and low driving-direction scores. In non-reactive mode the lowest DDC is CaRL's (97.03), and PLUTO has the highest (99.51). In reactive mode PlanTF and Diffusion Planner are lowest.

**Track 2: actuation noise on Val14 (non-reactive CLS, mean ± standard deviation over three seeds)**

| Planner | No noise | AWGN low / mid / high | OU low / mid / high |
|---|---|---|---|
| PDM-Closed | 92.84 | 90.92 ± 0.60 / 87.21 ± 2.73 / 76.46 ± 3.29 | 88.49 ± 2.87 / 80.05 ± 3.36 / 70.45 ± 3.54 |
| PlanTF | 84.27 | 83.02 ± 1.23 / 68.83 ± 0.96 / 51.97 ± 2.93 | 79.29 ± 1.27 / 54.46 ± 2.33 / 42.69 ± 0.99 |
| PLUTO | 92.88 | 90.39 ± 2.08 / 79.77 ± 3.59 / 67.87 ± 2.19 | 87.76 ± 0.66 / 72.08 ± 2.74 / 63.39 ± 2.65 |
| Diffusion Planner | 89.87 | 87.22 ± 0.61 / 77.52 ± 5.28 / 63.40 ± 7.53 | 84.31 ± 2.48 / 68.03 ± 7.14 / 52.90 ± 7.52 |
| **CaRL** | 93.87 | 93.31 ± 0.30 / 92.23 ± 0.86 / **88.40 ± 3.04** | 93.19 ± 0.30 / 92.39 ± 0.77 / **87.08 ± 4.89** |

**Track 2 on Val14, reactive CLS**

| Planner | No noise | AWGN low / mid / high | OU low / mid / high |
|---|---|---|---|
| PDM-Closed | 92.12 | 90.67 ± 0.97 / 88.01 ± 1.03 / 76.46 ± 2.39 | 89.96 ± 1.57 / 81.93 ± 1.97 / 70.24 ± 4.89 |
| PlanTF | 76.95 | 73.97 ± 1.77 / 64.96 ± 1.77 / 55.12 ± 1.56 | 70.06 ± 0.45 / 55.90 ± 2.76 / 38.70 ± 7.06 |
| PLUTO | 92.06 | 85.96 ± 2.95 / 82.73 ± 1.01 / 72.60 ± 2.84 | 84.03 ± 1.33 / 74.61 ± 4.68 / 63.97 ± 3.58 |
| Diffusion Planner | 82.80 | 81.22 ± 0.50 / 75.44 ± 2.03 / 65.59 ± 3.94 | 79.69 ± 1.04 / 68.78 ± 3.09 / 56.52 ± 4.89 |
| **CaRL** | 93.12 | 92.97 ± 0.33 / 92.07 ± 1.03 / 88.30 ± 2.54 | 92.54 ± 0.38 / 91.14 ± 1.56 / 85.76 ± 5.64 |

**Both stresses at once: DeepPlan with noise (non-reactive CLS)**

| Planner | No noise | AWGN low / mid / high | OU low / mid / high |
|---|---|---|---|
| PDM-Closed | 48.07 | 46.91 ± 0.40 / 44.90 ± 2.75 / 41.37 ± 1.95 | 45.74 ± 0.31 / 43.46 ± 0.37 / 40.93 ± 1.67 |
| PlanTF | 34.00 | 31.92 ± 1.19 / 29.76 ± 4.53 / 29.23 ± 0.97 | 31.93 ± 0.35 / 27.61 ± 1.88 / 23.07 ± 1.70 |
| PLUTO | 36.74 | 35.47 ± 1.17 / 32.04 ± 2.06 / 30.66 ± 3.01 | 32.01 ± 3.80 / 31.53 ± 1.80 / 29.77 ± 2.03 |
| Diffusion Planner | 37.49 | 36.82 ± 0.35 / 35.67 ± 1.98 / 32.97 ± 1.75 | 35.91 ± 0.84 / 33.26 ± 1.79 / 30.03 ± 2.82 |
| **CaRL** | 72.57 | 70.69 ± 0.27 / 70.09 ± 1.18 / 69.57 ± 0.93 | 70.44 ± 0.33 / 69.89 ± 0.50 / **68.63 ± 1.00** |

**DeepPlan with noise, reactive CLS**

| Planner | No noise | AWGN low / mid / high | OU low / mid / high |
|---|---|---|---|
| PDM-Closed | 49.95 | 48.92 ± 0.98 / 48.72 ± 0.83 / 46.79 ± 1.60 | 49.05 ± 1.14 / 48.20 ± 3.35 / 44.96 ± 1.38 |
| PlanTF | 49.44 | 48.39 ± 0.64 / 46.91 ± 2.09 / 45.61 ± 2.14 | 46.38 ± 1.60 / 44.05 ± 3.13 / 37.51 ± 3.28 |
| PLUTO | 63.03 | 62.38 ± 1.91 / 62.03 ± 2.11 / 60.93 ± 0.60 | 60.26 ± 2.66 / 59.91 ± 3.01 / 55.10 ± 1.98 |
| Diffusion Planner | 49.39 | 49.34 ± 0.29 / 48.04 ± 1.13 / 46.61 ± 1.66 | 48.66 ± 0.61 / 47.38 ± 2.24 / 43.15 ± 3.23 |
| **CaRL** | 70.27 | 69.91 ± 0.55 / 69.02 ± 0.60 / 67.88 ± 0.49 | 69.59 ± 0.43 / 68.18 ± 0.56 / 67.08 ± 0.80 |

How to read Track 2:

- **Low noise is harmless, mid noise separates the planners.** At the low level every planner loses at most 5 points on non-reactive Val14. At the mid OU level PlanTF has already lost 30 points (84.27 → 54.46) while CaRL has lost 1.5.
- **White noise alone costs IL planners 25–32 points** at the high level (PlanTF 84.27 → 51.97, PLUTO 92.88 → 67.87, Diffusion Planner 89.87 → 63.40). The paper notes that this happens although these methods already use data augmentation with perturbed states in training.
- **Correlated drift costs PlanTF and Diffusion Planner about 10 more points** than white noise (51.97 → 42.69 and 63.40 → 52.90). PLUTO and PDM-Closed lose about 5 and 6 more, CaRL about 1.
- **PDM-Closed sits in the middle.** Its lane-following rules pull it back toward the centerline, so it loses 22 points under high OU noise where PlanTF loses 42. The paper still calls this "a fundamental limitation of reactive rule-based control under noisy actuation".
- **CaRL stays above 85 in every Val14 noise setting**, at most an 8% drop (93.12 → 85.76 in reactive mode). The authors credit training under exploration noise, which forces the policy to visit and recover from off-policy states.
- **Mind the error bars.** With three seeds, Diffusion Planner's standard deviation is about 7.5 points at the high level. Differences of a few points between the IL planners under noise are not reliable.
- **On DeepPlan the extra loss from noise is smaller in points.** Under high OU noise PlanTF loses 42 points on Val14 but 11 on DeepPlan, and Diffusion Planner 37 against 7. The paper says noise "compounds the generalization challenge non-additively". Our reading: many DeepPlan scenarios already score zero and cannot get worse, so less is left to lose. CaRL's lead over the second-best planner is 28 points in this combined setting (68.63 against 40.93).

## Limitations

- **One RL planner.** "RL is more robust" rests on CaRL alone. The authors admit they cannot yet separate the effects of reward design, closed-loop training and policy flexibility.
- **Partly by construction.** CaRL's reward is aligned with nuPlan's metrics, and the benchmark scores with nuPlan's metrics. The authors mention this alignment as a reason for its robustness. PDM-Closed is also built around these metrics and still collapses, which the authors use as a counter-argument.
- **Relaxed thresholds.** A 3 m drivable-area tolerance and a 0.5 s time-to-collision are permissive, and they make DeepPlan scores incomparable with standard nuPlan scores.
- **Pedestrians and cyclists never react.** Even in reactive mode only vehicles are IDM-controlled. In a pedestrian zone, real people would step aside or stop.
- **Synthetic noise.** AWGN and OU are stress proxies, not identified from a real vehicle, as the authors state. Delay and latency are named as real problems but not modeled. With the same σ the two models also do not inject the same noise power, so "OU is worse" mixes correlation with amplitude (our observation; see the questions below).
- **Unbalanced and object-level.** Sindelfingen alone is 41% of the scenarios, and perception is assumed perfect.
- **No per-cause analysis.** The paper does not separate the effects of topology, interaction density and regional driving style. It lists this as future work.
- **Missing details.** The simulation step, the low-level controller and how the collisions split between pedestrians, cyclists and vehicles are not given.
- **A small mismatch in the comparison table.** The paper rates interPlan's interaction density "High" and nuPlan's "Moderate", while its own Figure 2 shows interPlan with the fewest agents per scenario (9.1 vehicles, 0.3 pedestrians).

## Questions you might have

**Q. Why go to the trouble of converting drone data? There are other car datasets from other cities.**
Because of occlusion. A log recorded from a car contains only what that car's sensors saw. In closed loop the ego leaves the recorded path and can drive through spots where hidden people really were, and the simulator counts that as safe. A drone sees every agent all the time, so the scene stays complete wherever the ego goes. The second reason is scale: interPlan's hard cases are 80 hand-written scenarios, and the conversion gives 1,182 from real recordings.

**Q. Is relaxing the thresholds a way of making the benchmark easier?**
It makes it fairer to the scene, and looser in absolute terms. With nuPlan's defaults the human drivers themselves score about 65 on DeepPlan, mostly for maneuvers that were safe. With the new values they score about 90, close to the 96 the human log gets on Val14. The formulas are unchanged. The cost is that a DeepPlan score cannot be compared directly with a published nuPlan score, and a 3 m drivable-area tolerance would hide errors that matter in a narrow space.

**Q. The two noise models use "the same σ". Is the comparison fair?**
Not exactly, and it does not need to be for the paper's point. The σ of AWGN is the standard deviation of the noise at each step. The σ of the OU process is a volatility; its long-run standard deviation is σ / √(2θ), which is σ / 2 for θ = 2.0 (a standard property of the OU process, not stated in the paper). So at the high level the OU steering noise is typically around 0.15 rad/s at any instant, half of AWGN's 0.3 rad/s. It still hurts more. That supports the paper's claim that persistence, not size, is what breaks imitation planners.

**Q. Does this show that RL beats imitation learning?**
It shows that one RL planner, CaRL, beats three IL planners on this benchmark. The authors list three possible reasons: a reward aligned with the evaluation metrics, exploration noise that forces recovery from off-policy states, and training in both reactive and non-reactive simulation. They state that disentangling reward design, closed-loop training and policy flexibility "remains an open challenge". A fair summary is "closed-loop training under noise looks important", not "RL wins".

**Q. PDM-Closed does not learn from data. Why does it also collapse in new cities?**
It does not crash more; it stops making progress (PER 50, non-collision rate 89). Its rules and cost weights were tuned for nuPlan's roads. In a street lined with parked cars and crossed by pedestrians, rules that prioritize safety margins find no acceptable gap and wait. The paper's phrase is that it "lacks the functional flexibility to navigate dense, non-linear social interactions". Figure 3 (bottom row, middle) shows a concrete case: passing parked vehicles requires using the opposite lane, and most planners stay behind.

**Q. What do I need to test my own planner?**
A planner that runs in the nuPlan simulator. The converted maps and logs use nuPlan's formats, the metrics are nuPlan's with seven changed thresholds, and the noise is added inside the simulation, so no change to the planner is needed. Code and data are at the GitHub link in the table at the top.

## Practical lens

**Where it fits a parking stack.** The drift track is the most transferable piece, and it costs almost nothing to adopt. A planner that replans every cycle from the measured state corrects drift in principle, and PDM-Closed's middle position shows that this helps but is not enough. Parking maneuvers are slow but long, with many direction changes, so a correlated steering bias is exactly the kind of error that accumulates into a final pose offset. For TargetTree-RRT\*-style parking, where the last 20 cm matter, this is a test that is rarely run today.

**What would break on a real car.**

- **The noise model is not the car's.** θ = 2.0 s⁻¹ and the σ levels are generic. A real steering actuator has delay and rate limits, which neither model contains.
- **The scenarios are road driving.** DeepPlan includes parking lots and pedestrian areas as map layouts, but the ego is always a car driving through, never one that parks. Reverse gear and multi-point turns do not appear.
- **The metrics are road metrics.** Progress along a route and time-to-collision say little about final pose accuracy in a slot.
- **Perfect perception and localization.** In an indoor garage the car's pose drifts too.

**What you could try in a week.** Take logs from a real car, compute the tracking error between commanded and measured steering rate and acceleration, and fit an OU process (θ and σ) to it. Inject that noise into a narrow-space parking planner and tracker in simulation at three levels. Report final position and heading error, collision rate and planning time. This turns "the car is not ideal" into a number.

**Paper opportunity.** A "Shift & Drift for parking". Train or tune on one garage layout, test zero-shot on a different one, with OU actuation noise and SLAM-like pose drift at the same time. The hypothesis is that OU noise resembles localization drift (low-frequency, correlated, bounded), so one benchmark could connect parking planning with robust SLAM. The conversion pipeline is open source. Fixed-camera or drone recordings of a parking lot would give occlusion-free agents, which matters where pillars hide pedestrians from a car-mounted sensor.

## Key terms

- **Semantic shift**: test scenes differ in meaning from training scenes (new layouts, road users, local habits).
- **State-distribution drift**: small execution errors push the vehicle into states the planner never saw, and the errors grow.
- **DeepPlan**: the 1,182 nuPlan-format scenarios converted from the DSC3D drone dataset.
- **AWGN**: independent Gaussian noise added at every time step.
- **Ornstein–Uhlenbeck (OU) process**: random noise with memory that wanders and is pulled back to a mean.
- **Closed-loop score (CLS)**: nuPlan's 0–100 score that combines safety, rule compliance, progress and comfort.
- **Non-reactive / reactive**: other agents replay the log / neighboring vehicles follow IDM and respond to the ego.
- **PER / NCR**: progress along the expert route / share of scenarios without an at-fault collision.
- **Log playback planner**: a "planner" that replays the recorded human trajectory; used as the human reference and to filter broken scenarios.
