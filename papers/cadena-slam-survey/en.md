> **TL;DR** Eight well-known SLAM researchers describe what a SLAM system is today: a front-end that turns raw sensor data into measurements, and a back-end that finds the most probable trajectory and map on a factor graph. They then sort the field into mature and open. Their verdict: a 2D indoor robot mapping to better than 10 cm is largely solved, but robust, long-lived, task-aware SLAM is not.

> **Why it is a classic:** It gave the field its shared vocabulary. Front-end and back-end, short-term and long-term data association, "SLAM is MAP estimation on a factor graph", and its list of open problems are the starting point of ten years of robust-SLAM papers.

| At a glance | |
|---|---|
| **Task** | A survey and position paper: what a modern SLAM system looks like, and what is still open in robustness, scalability, map representation, theory, active SLAM, new sensors and learning |
| **Input → output** | The systems it describes take camera, laser, IMU and wheel data → the robot's trajectory and a map |
| **Core idea** | Every SLAM system is a sensor-specific front-end (features and data association) feeding a sensor-agnostic back-end (MAP estimation on a factor graph). "Is SLAM solved?" can only be answered for one robot / environment / performance combination |
| **Tested on** | Survey; no experiments |
| **Headline result** | A verdict: 2D indoor laser mapping under 10 cm is "largely solved"; as an academic endeavor "SLAM is not solved" |
| **Code** | None (survey). A BibTeX reference list and a table of SLAM datasets are at https://slam-future.github.io/ |

## Why this paper

Picture a car entering an underground garage. GNSS is gone. Wheel odometry says the car is 1 m further east than it really is after one lap. Every pillar looks like every other pillar. Which part of the software is supposed to fix which of these problems?

This survey answers that kind of question. It proposes no method. It draws the map of the field: which block does what, and which problems have good answers. For a planning researcher moving into SLAM, it is the paper to read before any individual system, because ORB-SLAM3, LIO-SAM, FAST-LIO2 and KISS-ICP all fit somewhere in its diagram.

It also answers two conference-hallway questions: "do robots really need SLAM?" and "isn't SLAM solved?"

The paper grew out of a workshop at RSS 2015 in Rome ("The Problem of Mobile Sensors: Setting future goals and indicators of progress for SLAM"). The authors say it gives the view of "part of the community", and that it is meant to be both a position paper and a tutorial for people who use SLAM.

## Before you read

Five ideas are enough.

- **Pose, odometry and drift.** A pose is a position plus an orientation. Odometry estimates the pose by adding up small steps (wheel turns, frame-to-frame camera motion). Each step has a small error, and the errors add up. This growing error is called drift. The survey notes that with wheel encoders alone the estimate becomes unusable after a few meters.
- **Loop closure.** When the robot recognizes a place it has visited before, it gains a measurement that links "now" to "back then". That link lets the system remove the accumulated drift. In the paper's words, if we sacrifice loop closures, SLAM reduces to odometry.
- **Data association.** Deciding which measurement belongs to which thing: "this corner in the image is the 3D point I saw one frame ago" or "this scan is the aisle from ten minutes ago". A wrong decision is called an outlier (a false positive). Throwing away a correct measurement is a false negative: it is safer, but the estimate gets less accurate because it uses less data.
- **Prior, likelihood, posterior, and least squares.** The likelihood says how probable the measurements are if the state had a given value. The prior says what we believed before measuring. The posterior combines both: how probable each state is now. If every sensor error is Gaussian (a bell curve with a known spread σ), "most probable state" turns into "smallest sum of squared disagreements, each divided by σ²". That is least squares, and the disagreements are called residuals.
- **Convex vs. nonconvex.** A convex cost is a single bowl: going downhill from anywhere reaches the best answer. A nonconvex cost has several valleys, and an iterative solver ends in the one nearest to its starting guess, which may be wrong (a local minimum). The survey states plainly that SLAM is a nonconvex problem.

## The problem

SLAM estimates two things at once: the robot's state (pose, and often velocity, sensor biases and calibration) and a model of the environment (the map). The map serves two purposes. Other modules need it, for example path planning or a display for a human operator. And it bounds the error: by revisiting a known area, the robot can reset its drift.

SLAM is needed whenever there is no prior map and no external reference. If landmark positions are known in advance (beacons on a factory floor, or GPS satellites, which the paper calls "moving beacons at known locations"), plain localization is enough. This is why SLAM became popular together with indoor robots: indoors there is no GPS.

The authors split 30 years of SLAM into three ages.

| Age | Years | What it was about |
|---|---|---|
| Classical | 1986–2004 | The probabilistic formulations: EKF, Rao-Blackwellised particle filters, maximum likelihood. The basic challenges of efficiency and robust data association were identified. |
| Algorithmic analysis | 2004–2015 | Observability, convergence, consistency. The role of sparsity. The main open-source libraries. |
| Robust perception | now | Making it work reliably, for a long time, with scene understanding, within the robot's resources. |

The problem the paper addresses is a shift in the question. The first two ages asked "can we estimate the trajectory and the map?" The answer is yes, in well-behaved conditions. But the systems of 2016 "can be easily induced to fail" when the motion or the scene is hard (fast dynamics, many moving objects), and they often cannot meet strict requirements such as high-rate estimates for fast closed-loop control.

**Is SLAM solved?** The authors say the question only makes sense for a given **robot / environment / performance** combination.

| Aspect | What must be specified |
|---|---|
| Robot | Type of motion (dynamics, maximum speed), sensors (resolution, sampling rate), onboard compute |
| Environment | 2D or 3D, natural or artificial landmarks, amount of moving things, amount of symmetry and risk of perceptual aliasing (different places that look the same) |
| Performance | Accuracy of the pose, type and accuracy of the map, success rate, latency, maximum operation time, maximum map size |

Two details in that table are worth noticing. First, perceptual aliasing depends on the sensor and the place together: two rooms can look identical to a 2D laser scanner while a camera can tell them apart. Second, "success rate" is defined as the percentage of tests in which the accuracy bounds are met, so robustness is part of the specification, not an afterthought.

A 2D indoor robot with wheel encoders and a laser scanner, mapping with better than 10 cm accuracy and a low failure rate, is "largely solved" (the paper cites an industrial product, the Kuka Navigation Solution). Vision-based SLAM on slowly moving robots and visual-inertial odometry are called mature. Most other combinations are not.

## Key idea

The paper has three ideas that everyone now quotes.

**1. One architecture: front-end plus back-end.** The front-end is sensor-specific. It turns images or scans into abstract measurements and decides what matches what. The back-end is sensor-agnostic. It computes the most probable trajectory and map from those measurements.

**2. One formulation: MAP estimation on a factor graph.** The back-end is an optimization problem with a standard form, which the paper calls the "de-facto standard formulation".

**3. One agenda: the robust-perception age.** A SLAM system should now meet four requirements.

| Requirement | What it means |
|---|---|
| Robust performance | A low failure rate for a long time in many environments, with fail-safe mechanisms and self-tuning of parameters |
| High-level understanding | Beyond points and surfaces: high-level geometry, semantics, physics, affordances |
| Resource awareness | It adapts its load to the sensing and compute that are available |
| Task-driven perception | It keeps the information the task needs, filters out the rest, and adapts the complexity of the map to the task |

**An analogy.** Think of a hiker drawing a map without GPS. Counting steps is odometry: fine for 100 m, hopeless after 10 km. The hiker's eyes are the front-end: "that is the fountain I passed this morning". The redrawing is the back-end: the whole sketch is adjusted so that the two visits to the fountain land on the same spot and every step count is bent as little as possible. If the hiker confuses two similar fountains, the redrawn map is badly wrong. That mistake is perceptual aliasing.

**Do robots need SLAM?** The paper gives three answers, and Figure 1 shows the second.

![Figure 1. Left: a map built from odometry alone. It is one long corridor from A to B that never meets itself, so B and C, close in reality, end up far apart. Right: the map from SLAM. Loop closures reveal the real layout (two blocks) and the shortcut between B and C. (From the paper.)](fig1.jpg)

1. **Odometry is SLAM with a module switched off.** Visual-inertial odometry now drifts less than 0.5% of the distance traveled, but it is itself a product of SLAM research: a reduced SLAM system in which the loop closure (place recognition) module is disabled.
2. **Only loop closures give the real topology.** Without them, the robot sees the world as an "infinite corridor" (Figure 1, left). With them it discovers that the corridor crosses itself and that B and C are neighbors (Figure 1, right). Then why not drop the metric map and only do place recognition? Because the metric map makes place recognition easier and more robust: it tells the robot where a loop closure is plausible and lets it discard matches that do not fit. The paper calls this "a natural defense against wrong data association and perceptual aliasing".
3. **Many tasks need a globally consistent map.** Exploration with a report to a human operator, or structural inspection of a building or a bridge.

| Common view before | The survey's position |
|---|---|
| "SLAM is solved." | Only for some robot / environment / performance combinations. |
| "Good odometry makes SLAM unnecessary." | Odometry cannot recover topology or bound the error. |
| "Robust SLAM is a matter of a better outlier filter." | No existing system is fail-safe and failure-aware; that needs a tighter link between front-end and back-end, and nobody knows yet how to build it. |

## How it works

A modern SLAM system, as the survey draws it. Because this is a survey, each step below describes one block of that system, and then what the survey says is solved and open for that block.

```flow
1. Sensor data | Camera images, laser scans, IMU and wheel readings arrive.
2. Feature extraction (front-end) | Raw data is reduced to things that are easy to model, such as pixel positions of distinctive points.
3. Short-term data association | Features are tracked from frame to frame. This is the odometry part.
4. Long-term data association | Place recognition proposes loop closures, and a geometric check validates them.
5. MAP estimation (back-end) | A sparse nonlinear least-squares problem over all poses and landmarks is solved.
6. Feedback | The estimate goes back to the front-end to help find and verify the next loop closures.
7. The map | The output is a trajectory plus a map, which can be sparse points, a dense surface, or objects with meaning.
```

![Figure 2. The standard architecture. Left: sensor data (a camera and an IMU are drawn). Red box: the front-end, with feature extraction on top and data association below it, split into short-term (feature tracking) and long-term (loop closure). Green box: the back-end, MAP estimation. Right: the SLAM estimate. The blue arrow underneath is the feedback from the back-end to the front-end. (From the paper.)](fig2.jpg)

### Step 1: Sensor data

**In:** the physical world. **Out:** raw streams such as images, laser scans, inertial readings and wheel ticks.

The survey treats the sensor as part of the problem, not a given. Progress in SLAM has often been triggered by a new sensor: 2D laser range finders made very robust systems possible, and 3D lidars are a main thrust behind autonomous cars. Section IX reviews three less usual sensors.

| Sensor | How it works | Why it matters for SLAM |
|---|---|---|
| Range (depth) camera | Emits its own light. Structured-light models triangulate a projected pattern; time-of-flight (ToF) models time the light. | Works in dark and untextured scenes. ToF gives the highest range accuracy (sub-millimeter at several meters). Limits: maximum range and interference from sunlight. |
| Light-field camera | Micro-lenses record the direction of each light ray as well as its intensity. | Depth from one shot, and motion estimation can be written as a linear problem. Still low resolution (under 1 MP). |
| Event camera | Each pixel reports only its own brightness changes, at the moment they happen. | 1 ms latency, update rate up to 1 MHz, dynamic range up to 140 dB (60–70 dB for a standard camera), 20 mW (1.5 W for a standard camera). Suits fast motion and scenes with very bright and very dark areas. |

Event cameras need new algorithms, because frame-based computer vision does not apply to a stream of events. One event carries too little information to estimate a state, and a camera produces about 100,000 events per second on average, so a pose per event is intractable. The fix reviewed here is a continuous-time trajectory (a smooth spline) fitted to the events.

The survey also lists sensors that SLAM has hardly used: touch, smell, sound, magnetic field, thermal, and WiFi signal. Its answer to "which sensor is best?" is that nobody knows how to choose a sensor-algorithm pair in general; one cited study suggests the best design may use several sensors that are switched on and off as needed.

### Step 2: Feature extraction (front-end)

**In:** raw sensor data. **Out:** a small number of measurements that the back-end can model.

Why is this step needed at all? The back-end (Step 5) needs each measurement written as a known function of the state. For raw data that is too hard: nobody can write the intensity of every pixel as a function of the camera pose and a general map, and the same difficulty exists even for a single laser beam. The cause is that we have no map representation that is general and still tractable.

So the front-end extracts **features**: a few things that are easy to model. In vision-based SLAM these are the pixel positions of a few distinguishable points. "This 3D point should project to this pixel" is a simple function, and that is what the back-end receives.

The front-end has two more jobs. It attaches every measurement to the right variables (data association, Steps 3 and 4). And it provides an **initial guess** for the optimizer, for example by triangulating a new landmark from several views in monocular SLAM. The initial guess matters more than it sounds, because the back-end can only improve a guess, not find the answer from nothing (see Step 5).

The front-end is sensor-dependent: what counts as a feature changes with the data stream. This is where a camera system and a LiDAR system differ most.

### Step 3: Short-term data association

**In:** features from consecutive frames. **Out:** tracks, for example "these two pixel measurements in frames t and t+1 picture the same 3D point".

This is the easier half of data association. If the sensor is fast compared with the robot's motion, the viewpoint barely changes between frames, so a feature at time t+1 is close to where it was at time t and still looks the same. Descriptor matching or optical flow then tracks it reliably.

The survey draws a neat conclusion in a footnote: the fact that short-term association is much easier and more reliable than long-term association is exactly what makes odometry simpler than SLAM. An odometry system uses only this step.

### Step 4: Long-term data association (loop closure)

**In:** the current measurement and everything seen before. **Out:** loop-closure measurements that connect the current pose to an old part of the map.

It has two sub-steps.

- **Detection** proposes a match. Comparing the current image against every feature ever seen is too slow, so the standard tool is **bag-of-words**: the space of feature descriptors is cut into a vocabulary of "visual words", an image becomes a list of the words it contains, and similar images are found by comparing word lists. Vocabulary trees make the lookup efficient for large datasets. These methods work well within one session but fail under severe illumination change, because the words no longer match. Newer methods match sequences of images, or keep several appearances of a place.
- **Validation** checks the proposal with geometry. For cameras, RANSAC tests whether the matched points agree with one rigid motion. For lasers, one checks how small the residual of scan matching is.

**Why this is where robustness is decided.** Under perceptual aliasing, the survey says, "it is unavoidable that wrong loop closures are fed to the back-end", and a wrong loop closure can severely corrupt the estimate. Two families of defense exist on the back-end side.

| Defense | When it acts | How it decides |
|---|---|---|
| Robust back-ends | During optimization | A loop closure whose residual stays large is down-weighted or switched off |
| A-priori checks | Before optimization | A loop closure that the odometry does not support is rejected |

The survey is blunt about their limit. Almost all robust methods still optimize a nonconvex cost iteratively. So (1) whether an outlier is rejected depends on the initial guess, and (2) the system is fragile: one accepted outlier degrades the estimate, which makes the next outlier harder to spot. The result can be a wrong linearization point from which recovery "is not trivial", especially when the system runs incrementally.

**Dynamic scenes** attack both kinds of association. Most methods assume a static world: landmarks do not move. That holds in one short run in a small place, and fails over longer times and larger areas. A system has to detect, discard or track what moves, and it has to model permanent changes and decide how and when to update the map. Existing systems either keep several time-dependent maps of the same place or one map with time-varying parameters.

**Open problems the survey lists for robustness:**

- **Fail-safe SLAM and recovery.** The system should be aware of imminent failure (from outliers or degeneracy) and recover. "None of the existing SLAM approaches provides these capabilities."
- **Robustness to hardware failure.** If a sensor degrades, its real noise no longer matches the noise model in the back-end. How can degraded operation be detected, and how should covariances and biases be adjusted? How should conflicting sensors be reconciled? The paper notes this is crucial for self-driving cars.
- **Metric relocalization.** Appearance-based methods can close loops between day and night or between seasons, but only topologically ("same place"). Getting a metric relative pose still needs feature descriptors, and those are not invariant enough. Mapping with one sensor (3D lidar) and localizing with another (camera) is suggested as useful.
- **Time-varying and deformable maps.** Non-rigid maps at large scale are largely unexplored.
- **Automatic parameter tuning.** Matching thresholds, RANSAC parameters, and the criteria for adding factors or triggering loop closing are tuned by hand per scenario. The paper calls this the "curse of manual tuning".

### Step 5: MAP estimation (back-end)

**In:** measurements, each tied to a few variables, plus an initial guess. **Out:** the most probable value of every variable.

This is the mathematical core of the survey, and it is worth going through its four equations one at a time.

**Setting up.** Let X be everything unknown: the robot poses along the trajectory, landmark positions, and possibly calibration. There are m measurements. Each is modeled as

```
z_k = h_k(X_k) + ε_k
```

where `z_k` is the measured value, `X_k` is the small subset of variables this measurement involves, `h_k` is the sensor model (it predicts what the sensor should read if `X_k` were true) and `ε_k` is random noise. For a wheel-odometry measurement, `X_k` is two consecutive poses and `h_k` is "the motion between them". For a camera observation, `X_k` is one pose and one landmark and `h_k` is the projection of the landmark into the image.

**Equation 1: the MAP estimate.**

```
X* = argmax p(X | Z) = argmax p(Z | X) · p(X)
```

In words: choose the X that is most probable given all measurements Z. By Bayes' rule this is the X that best explains the measurements (`p(Z | X)`, the likelihood) and also agrees with what we knew beforehand (`p(X)`, the prior). MAP stands for maximum a posteriori. With no prior knowledge the prior is a constant and drops out, and MAP becomes maximum likelihood estimation.

**Equation 2: it factorizes.**

```
X* = argmax p(X) · Π_k p(z_k | X_k)
```

In words: if the measurement noises are independent, the big likelihood is a product of small terms, one per measurement, and each term involves only the few variables `X_k`. Each term is called a **factor**. This is the step that makes SLAM tractable, because no term involves everything.

**Equation 3: assume Gaussian noise.**

```
p(z_k | X_k) ∝ exp( −½ · ‖h_k(X_k) − z_k‖²_Ωk )        with  ‖e‖²_Ω = eᵀ Ω e
```

In words: the further the prediction `h_k(X_k)` is from the measurement `z_k`, the less probable the measurement. `Ω_k` is the **information matrix**, the inverse of the noise covariance. A precise sensor has a small covariance, hence a large Ω, hence a steep penalty.

**Equation 4: take the negative logarithm.**

```
X* = argmin Σ_k ‖h_k(X_k) − z_k‖²_Ωk
```

In words: maximizing a product of exponentials is the same as minimizing the sum of their exponents. So the most probable trajectory and map are the ones that minimize the sum of squared residuals, each weighted by how much the sensor is trusted. The prior is included as term k = 0. Because `h_k` is nonlinear (rotations, projections), this is **nonlinear least squares**.

A two-line numeric example of the weighting (toy numbers, not from the paper). Two sensors both disagree with the current estimate by 0.2 m.

- Sensor A has σ = 0.1 m, so Ω = 1/0.1² = 100, and its cost is 0.2² × 100 = 4.
- Sensor B has σ = 0.4 m, so Ω = 6.25, and its cost is 0.2² × 6.25 = 0.25.

The optimizer works sixteen times harder to satisfy A than B. This is also why a wrong noise model hurts: if B is in fact the accurate sensor, the estimate is pulled the wrong way.

**What if the noise is not Gaussian?** Equation 4 follows from the Gaussian assumption. With Laplace noise the squared norm becomes an ℓ1 norm. To resist outliers it is common to replace the square with a **robust loss** such as Huber or Tukey, which grows more slowly for large residuals.

**How it is solved.** By successive linearization: Gauss-Newton or Levenberg-Marquardt. Start from the initial guess X̂. Approximate the cost around X̂ by a quadratic. A quadratic has a closed-form minimum, found by solving a set of linear equations called the **normal equations**. Move to that minimum and repeat. In its usual textbook form (the survey describes it in words only), one iteration solves

```
(Jᵀ Ω J) · δ = −Jᵀ Ω · r          then   X̂ ← X̂ + δ
```

where r stacks all residuals, J is the Jacobian (how each residual changes when each variable changes) and δ is the correction. The same recipe works for variables on smooth manifolds such as rotations.

**The factor graph.** The same problem can be drawn as a graph. Variables are nodes. Each factor is attached to the variables it involves.

![Figure 3. SLAM as a factor graph. Blue circles are robot poses x1, x2, x3 at consecutive times. Green circles are landmarks l1, l2. The red circle K is the camera calibration. Black squares are factors: p is a prior on x1, u is odometry between consecutive poses, v is a camera observation that links a pose, a landmark and K, and c is a loop closure between x1 and x3. (From the paper.)](fig4.jpg)

Read Figure 3 as a picture of equation 4: one black square per term of the sum, with lines to the variables that term touches. The paper names three advantages. The drawing gives insight into the problem. It is general: any mix of variables and sensors fits. And its connectivity determines the sparsity of the problem.

**Why sparsity is the key insight.** The matrix in the normal equations (JᵀΩJ) has a nonzero block only where two variables share a factor. Take five poses in a chain with one loop closure between the first and the last (toy example). The pattern of nonzeros is:

```
      x1 x2 x3 x4 x5
x1  [ ■  ■  ·  ·  ■ ]
x2  [ ■  ■  ■  ·  · ]
x3  [ ·  ■  ■  ■  · ]
x4  [ ·  ·  ■  ■  ■ ]
x5  [ ■  ·  ·  ■  ■ ]
```

Only 13 of 25 entries are filled. With 10,000 poses each row would still have about three entries, not 10,000. The paper calls this "the key insight behind modern SLAM solvers": the sparsity structure is dictated by the topology of the factor graph. It enables fast linear solvers and incremental solvers that update the estimate as new measurements arrive. The libraries it names (GTSAM, g2o, Ceres, iSAM, SLAM++) solve problems with tens of thousands of variables in a few seconds.

**Names for the same thing.** MAP estimation, factor graph optimization, graph-SLAM, full smoothing, and smoothing and mapping (SAM) all mean this formulation. **Pose graph optimization** is the special case in which the variables are only poses and every factor links two poses.

**How it differs from its two relatives.**

| Compared with | Same | Different |
|---|---|---|
| Bundle adjustment (computer vision) | Both come from MAP estimation | SLAM factors are not only camera projections: inertial, wheel, GPS, relative poses from lasers, pixel-intensity differences in direct methods. And SLAM must be solved incrementally as the robot moves. |
| Kalman filtering | Same answer in the linear Gaussian case | MAP needs no separate "motion model" and "observation model": both are simply factors. In general the answers differ, and MAP has been shown to be more accurate and efficient than the original nonlinear-filtering approaches. |

The survey adds a fair caveat on filters. Some EKF-based systems reach state-of-the-art performance, for example the Multi-State Constraint Kalman Filter. The gap between filtering and MAP shrinks when the filter's linearization point is accurate (as in visual-inertial navigation), when a sliding window is used, and when the known sources of EKF inconsistency are handled.

**Scalability: when the graph grows without bound (Section IV).** A robot that runs for a long time over a large area keeps adding nodes and factors, while its memory and compute stay fixed. In the worst case, direct linear solvers need memory that grows quadratically with the number of variables; iterative solvers such as conjugate gradient need memory that grows linearly. Revisiting a place many times makes things worse, because nodes and edges pile up in the same region and the sparsity is lost. The survey reviews four ways out.

| Approach | Idea |
|---|---|
| Node and edge sparsification | Add only informative nodes and measurements, or marginalize nodes and approximate the result sparsely. One method adds constraints between existing nodes instead of new nodes, so the graph grows with the explored area and not with time. |
| Continuous-time trajectories | Represent the trajectory by a spline or a Gaussian process with few parameters. Poses at any time are interpolated. Useful for rolling-shutter cameras, spinning lasers and event cameras. |
| Out-of-core (parallel) SLAM | Split the graph into submaps, optimize each locally, then refine globally. Or split by role: PTAM runs tracking and mapping in two threads. |
| Distributed multi-robot SLAM | Centralized (robots send submaps to a station) or decentralized (robots reach consensus through local communication). Exchanging Gaussian marginals costs communication quadratic in the number of shared variables; a Gauss-Seidel scheme is linear. |

Open problems for scalability: how to store a map for long-term use (point clouds, voxel maps and feature descriptors are all wasteful); when to update, forget or "off-load" parts of the map; how to reject outliers when several robots do not even share a reference frame; and algorithms for tiny platforms with a "knob" that trades accuracy for computation.

**Theory: can we trust the solver? (Section VII).** Equation 4 is nonconvex, and iterative optimization only guarantees convergence to a local minimum.

![Figure 6. Why nonconvexity matters. Two simulated benchmarks in which a robot travels on the surface of a sphere (left column) and a torus (right column). Top row, blue: the correct trajectory estimates, the global optimum. Bottom row, red: the same data after the solver converged to a local minimum. The result is not slightly off; it is crumpled beyond use. (From the paper.)](fig3.jpg)

Figure 6 makes the point visually: a local minimum usually gives an estimate that is, in the paper's words, "completely wrong and unsuitable for navigation". And this is not a rare event: state-of-the-art iterative solvers fail to reach the global minimum even "for relatively small noise levels".

Two remedies are reviewed.

- **A better initial guess.** Solve for the rotations first, then use them to start the nonlinear iteration. This works very well in practice. (In 2D, rotation estimation even has a closed-form, unique solution.)
- **Convex relaxation.** Replace the nonconvex problem by a related convex one, a semidefinite program (SDP), which has a single bowl. When a condition called **strong duality** holds, the solution of the convex problem is the global solution of the original pose graph problem. The cited work finds empirically that strong duality holds in most practical cases.

Duality also gives **verification**: given an estimate from any solver, a test (solving one sparse linear system) says whether it is the global optimum. The survey sees this as the basis for failure detection in safety-critical applications.

Open problems for theory: the guarantees exist for pose graphs with isotropic or structured noise, not for arbitrary factor graphs; nobody can say in advance, from the sensors and the graph structure, whether strong duality will hold; and none of these guarantees survives outliers. A footnote adds a useful fact: when a problem is not fully observable, the linear system in the solver becomes rank-deficient, so lack of observability shows up clearly in factor-graph optimization.

### Step 6: Feedback to the front-end

**In:** the current estimate of trajectory and map. **Out:** predictions that help the front-end.

This is the blue arrow at the bottom of Figure 2. The back-end "usually feeds back information to the front-end, e.g., to support loop closure detection and validation". With a metric estimate the front-end knows roughly where the robot is, so it knows which old places could possibly be visible now and can discard a visual match with a place that the estimate says is far away. This is the second answer to "do robots need SLAM?" in practice: the map predicts and validates future measurements.

The survey returns to this arrow when it discusses failure. A possible route to fail-safe SLAM is "a tighter integration between the front-end and the back-end", but how to achieve it "is still an open question".

### Step 7: The map

**In:** the optimized estimate. **Out:** a model of the environment that other modules use.

**Metric maps (Section V).** In 2D there are two main choices, landmark maps and occupancy grids, and there is even an IEEE standard for them. In 3D the question is far less settled. The survey sorts the options into four families.

| Family | Examples | Strength and weakness |
|---|---|---|
| Sparse landmarks | 3D points, lines, segments | Compact and good for localization. Assumes landmarks are distinguishable. Says little about free space or surfaces. |
| Raw dense | Point clouds, polygon soup, surfels (small disks) | Good for visualization and obstacle avoidance. Heavy to store, and with no notion of surface topology. |
| Boundary and spatial partitioning | Planes, meshes, signed distance functions, TSDF; voxels, octrees, occupancy grids, 2.5D elevation maps | Represent surfaces and volumes explicitly, so they suit motion planning, footstep planning and contact reasoning. |
| Object-based | Known objects, solid shapes | Compact, and carry volume and mass. Barely used in SLAM as of 2016. |

![Figure 4. The two ends of the range. Left: a sparse feature-based map of a room from ORB-SLAM. Black dots are map points; the blue and green structure in the middle is the camera keyframes and the links between them. Right: a dense surface model of a desktop from DTAM, where every pixel has a depth. (From the paper.)](fig5.jpg)

Figure 4 puts a sparse map next to a dense one. The left map is enough to localize a camera, but you could not plan a path through it. The right one shows every surface, at a much higher cost.

**Feature-based or direct?** The survey compares the two ways of using images.

| Method | Uses | Good at | Weak at |
|---|---|---|---|
| Feature-based | A sparse set of matched keypoints | Mature; relocalization and loop closing come naturally | Depends on texture and on detection and matching thresholds |
| Dense direct | Raw intensity of all pixels | Poor texture, defocus, motion blur | Needs a GPU for real time |
| Semi-dense | Only pixels with strong gradient (edges) | Cheaper than dense | |
| Semi-direct | Sparse features plus direct alignment | Called the most efficient; allows joint estimation of structure and motion | |

**What is open in metric maps.** Point clouds and TSDFs waste memory (many parameters even for an empty room) and carry no high-level understanding: a point cloud does not tell the robot whether it is in a room or a corridor. The survey points to representations from CAD and graphics that SLAM had not used: parameterized primitives (a cylinder is a radius and a height), sweeps (a 2D shape moved along a path), and constructive solid geometry (shapes combined by boolean operations). It also asks how to choose a representation. One cited answer lists four properties: domain (what can be represented), conciseness, ease of creation, and efficacy for the application. Another defines the optimal representation as a minimal sufficient statistic for the task. A general, tractable way to pick the best representation for a task is open, and so is a robot that changes representation by itself.

**Semantic maps (Section VI).** Semantic mapping attaches concepts (room, car, drivable) to geometric entities. It is different from topological mapping, which only needs to recognize "the same place" without knowing what kind of place it is. Three approaches exist.

| Approach | Idea |
|---|---|
| SLAM helps semantics | Build a metric map with classical SLAM, then segment or classify it. |
| Semantics helps SLAM | Recognize known objects and use prior knowledge of their geometry to improve the map. |
| Joint inference | Estimate geometry and labels together. An early method needed 20 minutes per image pair; an online stereo system is called promising. |

![Figure 5. A construction site labelled the way a person understands it. Blue text is the class (building, crane, vehicle, person, ground), red text is a property that predicts change (permanent, under construction, temporal, moving, not moving, drivable). A person expects the crane to move, the parked truck to stay for now, and the building to remain after the site is gone. (From the paper.)](fig6.jpg)

Figure 5 shows what the survey wants from semantics. The labels are not just classes; they predict change at different time scales. That is the knowledge a long-lived map needs in order to decide what to keep.

The open problems: semantic SLAM "still lacks a cohesive formulation". How to fuse semantic evidence, with its uncertainty, into the factor graph. How to represent affordances (what an agent can do with an object). How to discover new classes. And how to reason with semantics: on detecting a car, a robot should infer a flat ground under it, and when the car moves the map should update the car as one object, not voxel by voxel.

### Around the pipeline: active SLAM and learning

Two topics in the survey are not boxes in Figure 2.

**Active SLAM (Section VIII).** So far the robot only estimates from whatever data it gets. Active SLAM also chooses the motion, in order to reduce the uncertainty of the map and the pose. It has to balance exploration (new places) against exploitation (revisiting known places to reduce uncertainty). A popular scheme has three steps.

```flow
1. Select vantage points | Pick a few candidate places in the current map, for example frontiers between known and unknown space.
2. Compute the utility | Predict how much each candidate would reduce map and pose uncertainty, and choose the best.
3. Execute or stop | Drive there with a motion planner, then decide whether to continue.
```

Each step has a hard part. Evaluating every possible action is intractable, so only a few candidates are considered. The exact utility needs the future posterior over pose and map, which is intractable too, so approximations are used: information gain, or the optimality criteria of the Theory of Optimal Experimental Design (A-opt, D-opt, E-opt), which compare the predicted covariance matrices. One practical trap: map uncertainty is often orders of magnitude larger than pose uncertainty, so a weighted sum of the two needs manual tuning. And nobody has a good rule for when to stop. The paper stresses that a stopping rule is needed, because more information eventually brings diminishing returns, and contradictory information (several wrong loop closures) can lead to an unrecoverable state. Open problems: predicting the occurrence and effect of a future loop closure quickly, the stopping rule, and performance guarantees.

**Deep learning (Section IX-B).** In 2016 networks could already regress the pose between two images, localize a camera, and estimate depth from a single image. The authors' judgment: this "does not mean that traditional SLAM is dead", and it is "too soon to say" whether these methods are curiosities or will take over. They list where learning will matter: as a perception tool (semantic labeling at around 80% accuracy), with the challenge of running on embedded hardware; online and life-long learning in an open world; and as a source of prior knowledge about scenes. The key open problem is how to fuse the well-understood geometry with a network's output, and for that one must "characterize the uncertainty of estimates derived from a deep network". They end with a guess that an end-to-end deep SLAM system might one day exist.

## Worked example

The survey has no experiment to follow, so here is a small SLAM problem traced through its pipeline. **Toy numbers for illustration, not from the paper.** To keep the arithmetic visible, only the east-west position is tracked.

**The scene.** A car drives one rectangular lap around a block of parking rows and comes back to where it started. We keep five poses: x1 at the start, x2, x3 and x4 at the corners, and x5 at the end of the lap, next to x1.

| Step | Block in Figure 2 | What happens |
|---|---|---|
| 1 | Front-end, short-term | Wheel odometry and scan matching give four relative motions, x1→x2 to x4→x5, each with σ = 0.3 m. |
| 2 | Factor graph | Five pose nodes, four odometry factors ("u" in Figure 3) and a prior "p" that pins x1 at the origin. |
| 3 | Back-end, first pass | The best estimate is the odometry chain itself. It puts x5 at 1.2 m east of x1, and nothing in the graph can say this is wrong. Every residual is zero. |
| 4 | Front-end, long-term | At x5 the scan matches the scan taken at x1. Validation gives "x5 is 0.1 m east of x1", with σ = 0.1 m. |
| 5 | Factor graph | A loop closure factor ("c" in Figure 3) is added between x1 and x5. This is the corner entry of the sparsity pattern in Step 5 above. |
| 6 | Back-end, second pass | The chain says 1.2 m, the loop says 0.1 m. Least squares has to share out the 1.1 m disagreement. |

**How the 1.1 m is shared.** Least squares gives each factor a correction in proportion to its variance, so less trusted factors move more. The variances are 0.3² = 0.09 for each odometry factor and 0.1² = 0.01 for the loop factor, 0.37 in total. Each odometry factor therefore absorbs 1.1 × 0.09 / 0.37 = 0.27 m, and the loop factor only 0.03 m.

After the update, x5 sits 0.13 m east of x1, and x2, x3 and x4 have moved back by 0.27, 0.54 and 0.80 m. One measurement at the end of the lap corrected every pose along it. This is the left-to-right change of Figure 1.

**The same thing as a cost (equation 4).** Before the update, the only nonzero residual is the loop factor: 1.1 m at σ = 0.1 m, so the cost is (1.1 / 0.1)² = 121. After the update, each odometry factor has a residual of 0.27 m at σ = 0.3 m and the loop factor 0.03 m at σ = 0.1 m, so the cost is 4 × (0.27 / 0.3)² + (0.03 / 0.1)² ≈ 3.3. Spreading the error over the trusted and less trusted factors cut the cost from 121 to about 3.

**Now a wrong loop closure.** Suppose that at x3, on the far side of the block, the front-end matches the current scan to the one from x1, because the two aisles have the same pillars and parking lines. The factor claims "x3 is 0.1 m from x1", while the chain says they are 30 m apart.

| Defense | Where | What it does here |
|---|---|---|
| Geometric validation | Front-end | May pass, because the two places really do look identical. |
| Check against odometry | Before optimization | Two odometry steps give an uncertainty of about 0.4 m (√(2 × 0.09)). A 30 m disagreement is far outside it: rejected. |
| Robust loss or residual test | Back-end | The residual is about 300 σ of the loop factor, so the factor is down-weighted or switched off. |

With no defense at all, plain least squares folds the map so that the two aisles overlap. A squared cost makes this worse than it sounds: a residual of 300 σ contributes 300² = 90,000 to the cost, so the optimizer will bend every odometry factor to shrink it. A Huber-type loss grows only linearly for large residuals (a few hundred instead of 90,000 here, with a threshold of 1 σ), which is why robust losses limit the damage.

Here the false loop is easy to catch. The hard case is the one the survey warns about: after a long drive with large drift, a false loop no longer contradicts the odometry clearly. And once one false loop has been accepted, the estimate it produces makes the next false loop look consistent.

## Results

This is a survey and position paper. It reports no experiments of its own. Its "results" are verdicts, plus a few numbers quoted from the literature.

**The maturity verdicts**

| Considered mature in 2016 | Still open in 2016 |
|---|---|
| 2D indoor mapping with wheel encoders and a laser, accuracy under 10 cm, low failure rate | Fast robot motion and highly dynamic environments |
| Vision-based SLAM on slowly moving robots (Mars rovers, domestic robots) | High-rate estimation for fast closed-loop control |
| Visual-inertial odometry, drift under 0.5% of the trajectory length | Fail-safe, self-tuning systems |
| Factor-graph solvers: tens of thousands of variables in a few seconds | Large time-varying maps, with rules for when to remember, update or forget |

**The open problems, area by area**

| Area | What exists | What is open |
|---|---|---|
| Robustness | Loop validation in the front-end. Back-ends that judge a loop by its residual or against odometry. | Fail-safe, failure-aware SLAM. Adjusting the noise model of a degraded sensor. Metric relocalization across seasons. Automatic parameter tuning. |
| Scalability | Sparsification, continuous-time trajectories, submaps, multi-robot SLAM. | How to store the map and when to forget. Outliers in multi-robot SLAM. A "knob" between accuracy and compute. |
| Metric maps | Sparse landmarks, point clouds, surfels, meshes, TSDF, voxels. | Compact high-level representations, and a way to choose one for a task. |
| Semantic maps | "SLAM helps semantics", "semantics helps SLAM", a few joint methods. | No unified formulation. Reasoning with semantics. |
| Theory | Convex relaxations that solve pose graphs globally and verify a solution. | The same for general factor graphs, and with outliers. Knowing in advance when strong duality holds. |
| Active SLAM | Choosing the next motion by information gain, optimal experimental design, MPC or POMDP. | Predicting the effect of a future loop closure. Knowing when to stop. Guarantees. |
| Sensors and learning | Depth, light-field and event cameras. Networks that regress pose or depth. | Noise models for event cameras. A usable uncertainty for network outputs. "Too soon to say" whether learning replaces classical SLAM. |

**Which map for which task** (from the conclusion)

| Kind of map | Good for | Not good for |
|---|---|---|
| Topological | Checking whether a place is reachable | Motion planning and low-level control |
| Locally consistent metric | Obstacle avoidance and local interaction | Global accuracy |
| Globally consistent metric | Global path planning | It is expensive to compute and maintain |

**Numbers the survey quotes from other work**

| Quantity | Value |
|---|---|
| Drift of visual-inertial odometry | under 0.5% of the trajectory length |
| Accuracy called "sufficient" for 2D indoor laser mapping | under 10 cm |
| Size of problems current libraries solve in a few seconds | tens of thousands of variables |
| Event camera vs. standard camera, dynamic range | up to 140 dB vs. 60–70 dB |
| Event camera vs. standard camera, power | 20 mW vs. 1.5 W |
| Event camera latency / update rate / average event rate | 1 ms / up to 1 MHz / about 100,000 events per second |
| Semantic pixel labeling accuracy | around 80% or more |
| Run time of an early joint SLAM-and-semantics method | 20 minutes per image pair |

How to read these verdicts:

- **"Mature" is always tied to a specification.** Change the robot, the environment or the required accuracy, and the verdict changes. The 10 cm figure belongs to a slow 2D robot with a laser, not to SLAM in general.
- **The verdicts are opinions, not measurements.** None of the rows comes from a benchmark run in this paper. The numbers are quoted from the cited works, each measured under its own conditions.
- **SLAM is not always needed.** If an accurate prior map exists, as with the HD maps of self-driving cars, online SLAM is not required. It returns when the world changes (construction, new road layout). The paper also names cases with no SLAM at all: visual servoing for local control, and "teach and repeat" for repetitive routes.
- **A useful way to choose.** The paper suggests thinking of SLAM as a mechanism that computes a sufficient statistic of all past observations. Which information to keep in that summary depends on the task.
- **The final verdict**, in the authors' words: "As an academic endeavor with important real-world implications, SLAM is not solved."

## Limitations

- **A 2016 snapshot.** It predates LIO-SAM and FAST-LIO2, learned matchers, Gaussian-splatting maps, and foundation models such as VGGT. The deep-learning section is about one page long.
- **Vision-leaning.** Most examples are visual. 3D LiDAR odometry, LiDAR degeneracy, and wheel or radar fusion get little space. This is our observation, not the authors'.
- **No quantitative comparison.** There is no benchmark table and no head-to-head evaluation. The maturity verdicts are informed opinion, from what the authors themselves call "part of the community".
- **Place recognition is left to another survey.** The authors focus on metric and semantic SLAM and refer the reader to Lowry et al. for visual place recognition and topological SLAM, so the loop-detection half of Step 4 is only sketched.
- **Software failures are out of scope.** A footnote says the (large) class of software-related failures is omitted, and reminds the reader that integration and testing are key parts of SLAM. In our experience of real systems this is where much of the pain is (our remark).
- **It lists problems, not priorities.** Each section ends with open problems, but the paper does not say which matter most or how progress should be measured, although the workshop it came from had "indicators of progress" in its title.

## Questions you might have

**Q. Is "front-end / back-end" the same split as "odometry / mapping" or "tracking / mapping"?**
No. Front-end and back-end divide the work by type: the front-end turns sensor data into measurements and decides associations, and the back-end does the estimation. Odometry is a front-end plus a back-end with only short-term association. Loop closing also has a front-end part (detect and validate) and a back-end part (optimize with the new factor). The threads of a system such as PTAM or ORB-SLAM are an engineering split for real-time operation, which the survey mentions under parallel SLAM.

**Q. Why MAP on a factor graph instead of a Kalman filter?**
In the linear Gaussian case the two give the same estimate. In general they do not, and the survey states that MAP estimation has been proven more accurate and efficient than the original filtering approaches. For the detailed reasons it points to a dedicated comparison paper; the advantages it describes itself are structural: every measurement is just a factor, and the problem is sparse. It also says the gap is small when the filter's linearization point is accurate and a sliding window is used, which is why filter-based visual-inertial systems remain competitive.

**Q. If robust loss functions exist, why are outliers still called an open problem?**
Because a robust loss makes the cost even less convex, and the solver is still iterative. Whether a bad loop closure is rejected depends on the initial guess. And the failure feeds itself: one accepted outlier distorts the estimate, and the distorted estimate makes later outliers look consistent. The survey's conclusion is that no method of the time was fail-safe, and that global methods with guarantees did not yet cover outliers.

**Q. What does it mean to "verify" a SLAM solution?**
It means answering, for an estimate that some solver returned, "is this the global optimum of equation 4 or only a local minimum?" The duality-based techniques the survey cites answer that by solving one sparse linear system, and the answer is guaranteed correct when strong duality holds. Note what it does not tell you: it does not say the measurements were right. A globally optimal fit to data that contains a false loop closure is still a wrong map.

**Q. Where does 3D LiDAR SLAM fit? The survey hardly mentions it.**
In the same diagram. The front-end is scan matching, which turns two scans into a relative-pose measurement, and the paper notes that in laser-based mapping "the factors usually constrain relative poses corresponding to different viewpoints". The back-end is then a pose graph. What the survey does not cover are the LiDAR-specific failure modes that matter on a car, such as degenerate geometry in a long corridor; that is our reading of the gap, not a statement from the paper.

**Q. When do I not need SLAM?**
The paper gives several cases: a reliable prior map or known beacons, GPS that is accurate enough, an HD map for a self-driving car, visual servoing for a local task, or teach-and-repeat for a fixed route. Its test is the task: decide what the robot must know about its past observations to do its job, and keep only that.

**Q. What has happened to the open problems since 2016?**
This answer is ours, from later papers, not from the survey. Certifiable estimation matured: SE-Sync (2019) solves pose graphs globally with a certificate, and later work extended guarantees toward outliers. LiDAR-inertial odometry (LIO-SAM 2020, FAST-LIO2 2022) made 3D mapping routine. Learned systems such as DROID-SLAM (2021) and the VGGT line took up the "end-to-end" guess. Fail-safe operation, automatic tuning, and rules for forgetting remain largely open, which is why this problem list still reads as current.

## Practical lens

**Where it fits a parking stack.** It is the checklist for specifying the parking SLAM problem. Written the way the survey asks:

- **Robot**: a slow nonholonomic car with LiDAR, IMU, wheel odometry and AVM fisheye cameras; the onboard computer is shared with planning.
- **Environment**: indoor and GNSS-denied; repetitive pillars and parking lines (perceptual aliasing); parked cars that come and go; pedestrians and moving cars.
- **Performance**: a final pose in the slot accurate to a few centimeters, in real time, with failures that are detected and not just rare.

By the survey's own test, this combination is not solved, so it is a research target. The conclusion's map table also applies directly: obstacle avoidance in the aisle needs a locally consistent map, but routing through a multi-level garage needs a globally consistent one.

**What would break on a real car.**

- **The static-world assumption.** The standard formulation treats landmarks as fixed. In a garage, the parked cars that fill a LiDAR scan today are gone tomorrow. The survey's Figure 5 is exactly this problem: the map should say "parked car: temporal" and "pillar: permanent".
- **The Gaussian noise model.** AVM distortion is a systematic error, not zero-mean noise, so it violates the assumption behind equation 4. AVM SLAM with weighted GICP (Sensors 2023) can be read as one answer to the survey's question "how can we adjust sensor noise statistics?": the weights in GICP are set so that AVM distortion error hurts the estimate less.
- **Loop closure among identical pillars.** The toy example above is the everyday situation in a garage. A front-end check alone will pass false loops.
- **Manual tuning.** Thresholds tuned in one garage may not hold in the next. The survey's "curse of manual tuning" is a fair description of deploying to a new site.

**What you could try in a week.** Run one existing LiDAR SLAM on several garage recordings and label every failure with the survey's categories: perceptual aliasing, dynamic objects, degeneracy, sensor or timing fault, tuning. The histogram is a research agenda from real data. As a second small test, inject one false loop closure between two look-alike aisles into a recorded pose graph and compare plain least squares, a Huber loss and an odometry-consistency check, as in the worked example.

**Paper opportunity.** Active SLAM is where planning meets SLAM. Rural Postman route planning for visiting parking roads (ITSC 2019) already decides how the car covers a lot. Add two things the survey lists as open, a prediction of where a loop closure will reduce uncertainty and a principled stopping rule, and it becomes an active-SLAM mapping planner for garages.

**What a 2026 reader should take from it.** The vocabulary and the problem list, not the state of the art. Much robust-SLAM work since 2016 (outlier-robust back-ends, certifiable estimation, degeneracy awareness) answers a paragraph in its Sections III or VII. When you read a new paper, ask which box of Figure 2 it changes and which open problem it claims to close. The question "will deep learning replace SLAM?" is now asked in earnest by DROID-SLAM and the VGGT line of work, yet even those keep an optimization back-end.

## Key terms

- **MAP estimation**: finding the state that is most probable given all measurements and priors. With Gaussian noise it becomes nonlinear least squares.
- **Factor graph**: variables as nodes, measurements as factors attached to the variables they involve. Its sparsity is what makes SLAM solvers fast.
- **Information matrix (Ω)**: the inverse of a measurement's noise covariance; the weight of its residual in the cost.
- **Front-end / back-end**: sensor-specific feature extraction and data association / sensor-agnostic estimation on the resulting measurements.
- **Short-term / long-term data association**: tracking features between consecutive frames / matching the present to an old part of the map (loop closure).
- **Perceptual aliasing**: different places that produce the same sensor signature. The main cause of wrong loop closures.
- **Pose graph optimization**: the special case in which all variables are poses and every factor links two poses.
- **Strong duality**: the condition under which a convex relaxation returns the global optimum and can certify it.
