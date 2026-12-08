> **TL;DR** A robot with a narrow camera can hit an obstacle that was not on the map even when its controller is "provably safe", because the planner sent it around a corner faster than the camera could look around that corner. This paper adds a visibility rule to LQR-RRT\*: a tree extension is cut the moment the robot would reach the edge of what it has seen before it could turn its sensor to look there. Paths planned this way gave 0% collisions with a CBF-QP tracker in all four simulated settings (the baselines reach 13%, and A\* fails 100% in one), and cut Gatekeeper's stop-and-replan events to 1% and 0% from 13–32% for the RRT\* baselines.

| At a glance | |
|---|---|
| **Task** | Plan a global path for a robot with a narrow field of view, so that a safety controller can still avoid obstacles that are not on the map |
| **Input → output** | Known circular obstacles, start, goal, sensor field of view and range → a list of waypoints (x, y, θ) |
| **Core idea** | While steering inside RRT\*, stop extending as soon as "time to reach the edge of the sensed area" drops below "time to rotate the sensor onto it"; the rule is written as a control barrier function |
| **Tested on** | Two simulated maps (15 m × 15 m and 35 m × 30 m), 100 paths per setting, two tracking controllers (CBF-QP, Gatekeeper); one ground rover with an RGB-D camera |
| **Headline result** | CBF-QP collision rate 0% in all four settings; Gatekeeper stop-and-replan 1% / 0%, against 18% / 13% for the same planner without the visibility rule |
| **Code** | Released: the paper links code, a video and a project page (taekyung.me/visibility-rrt) |

## Why this paper

Picture a car driving through an indoor garage with a forward-looking camera. Such sensors see a narrow slice: the paper notes that the horizontal field of view of popular RGB-D cameras is often below 70°. The map knows the pillars. It does not know about the shopping cart someone left just behind one of them. The planner, wanting a short path, hugs the pillar and turns sharply. The camera is still pointing along the old heading, so the cart enters the image only when the car is already on top of it.

The controller under the planner may be a "safety-critical" one with a mathematical guarantee. That guarantee has fine print: it holds for obstacles the robot knows about. An obstacle that is detected too late can leave the controller with no admissible command at all.

The paper's message is that part of the responsibility for safety belongs to the **global planner**. It has to hand the controller a path along which hidden obstacles are seen early enough. The fix it proposes is small, one extra test inside the steering function of RRT\*, which makes it interesting for anyone who already runs an RRT\*-family planner.

You will also get a compact, practical introduction to control barrier functions used as a check inside a sampling-based planner, rather than as an optimization problem.

## Before you read

- **Unicycle model.** The simplest model of a wheeled robot. The state is position and heading (x, y, θ). The inputs are forward speed v and turn rate ω. The robot moves only along its heading: ẋ = v cos θ, ẏ = v sin θ, θ̇ = ω. The "kinematic" version commands v directly; the "dynamic" version commands acceleration, so speed cannot jump. The planner here uses the first, the tracking controllers use the second.
- **LQR and LQR-RRT\*.** The Linear Quadratic Regulator (LQR) is a feedback law u = −K·(state error). The gain K comes from linearizing the robot model and solving the algebraic Riccati equation, and it minimizes a weighted sum of squared state error and squared control effort. LQR-RRT\* is RRT\* in which "steer from node A toward B" means "run this LQR controller from A with B as the target", so every tree edge is a trajectory the robot model can follow.
- **Control barrier function (CBF).** Pick a function h(x) that is ≥ 0 exactly on the safe states, for example "squared distance to the obstacle minus the squared safety radius". Safety means h never goes negative. The CBF condition is ḣ ≥ −α(h): h may shrink, but ever more slowly as it nears zero, like braking in proportion to how close the wall is. Any controller that satisfies this at all times keeps the robot in the safe set; this property is called **forward invariance**.
- **Relative degree and high-order CBF (HOCBF).** Sometimes the input does not appear in ḣ. Turn rate ω changes the heading, the heading changes the velocity direction, and only then does the distance change, so ω first appears in the second derivative of h. Such an h has relative degree 2. An HOCBF handles this by chaining the condition: define ψ₁ = ḣ + α₁(h), then require ψ̇₁ + α₂(ψ₁) ≥ 0, which finally contains the input.
- **Sensing footprint and frontier.** At any instant the sensor covers a pie slice: within the range l_range, within half the field-of-view angle θ_fov on either side of the heading, and not blocked by an obstacle. The union of all slices so far is the **known collision-free space** B_t. Its boundary is the **frontier**. Beyond the frontier the robot knows nothing.

## The problem

The setting has two kinds of obstacles. The set O₀ is known when planning starts. The set H is "hidden": these obstacles can only be sensed on the way. A classical planner calls a path **collision-free** if it avoids O₀, which silently treats every unmeasured region as empty.

Earlier work on planning with limited perception, as the paper summarizes it:

| Approach | How it works | Where it falls short |
|---|---|---|
| Perception-aware nonlinear optimization | Generates or refines a trajectory with perception terms in the cost | Computationally heavy; convergence is not guaranteed |
| Plan first, then optimize the heading | Fix the path, then choose yaw to improve sensing | Does not always guarantee safety |
| Local safe regions during exploration (SRT) | Keeps the sensed safe region for each candidate | Must store all combinations of regions; the planner becomes too expensive |
| Belief-space planning | Models state-estimation uncertainty inside a sampling-based planner | Targets sensing uncertainty, not a limited field of view |

On the control side there are two common strategies, and both suffer when the planner ignores visibility.

| Tracking controller | How it treats unmeasured space | What goes wrong with a visibility-blind path |
|---|---|---|
| CBF-QP | As free. It solves a small quadratic program (QP) at each step: the command closest to the nominal one that satisfies the CBF condition for every known or detected obstacle | A hidden obstacle detected at close range, typically in the middle of a turn, leaves the QP **infeasible**: no command satisfies the constraint. Collision. |
| Gatekeeper | As unsafe. It follows the nominal trajectory only if a backup maneuver (here: stop) would keep the robot inside sensed free space | It stays safe as long as a valid backup exists, but keeps executing the backup and asking for a new global plan. Slow. |

Figure 1 shows the first failure on real hardware.

![Figure 1. Two runs of the same rover around a row of known obstacles (blue). Top: the path from a visibility-blind planner (red) turns tightly, the hidden obstacle (yellow) is outside the camera's view until too late, and the rover hits it. The yellow inset is the rover's distance map just before impact: the obstacle sits in the dashed circle, still unseen. Bottom: the proposed path (cyan) swings wide, the obstacle is seen in time and avoided. Green lines are tree edges. (From the paper.)](fig1.jpg)

The paper therefore asks for a stronger kind of path. A path is **visibility-aware** if, while the controller tracks it, the robot's next state always lies inside the space it has already sensed:

```
x(t + Δt) ∈ B_t      for all t
```

In words: never step where you have not looked. If this holds, the worst a hidden obstacle can do is sit right at the frontier, and the robot will have seen that spot before arriving.

## Key idea

Turn "never step where you have not looked" into a race between two clocks, and check the race at every small step of every tree extension.

- **Clock 1, time to reach.** How long until the robot gets to the point where its path leaves the sensed area?
- **Clock 2, time to rotate.** How long until the robot has turned enough for that point to enter its field of view?

If the robot can rotate before it arrives, the extension is fine. If it would arrive first, the steering stops there and the tree does not grow in that direction. Sharp turns into unseen space die during planning. What survives are wide, gradual turns in which the camera sweeps the ground ahead of the wheels.

**An analogy.** Walking through a dark warehouse with a narrow flashlight, you do not step sideways around a shelf, because your beam points forward and you would be walking into black. You take the corner wide, so that the beam has already passed over each spot before your foot lands there. The planner makes the robot walk like that.

| | Usual RRT\* (also LQR-CBF-RRT\*) | Visibility-Aware RRT\* |
|---|---|---|
| A node stores | (x, y) | (x, y, θ), because the heading decides what is seen |
| Steering stops when | The edge would hit a known obstacle | The edge would hit a known obstacle **or** outrun the sensor |
| Unmeasured space | Assumed free | May be entered only after it has been looked at |
| Shape of the path | Shortest, hugs obstacles | Shallower turns around obstacles |

## How it works

```flow
1. Sample a pose | Draw a random (x, y); set its heading to the direction from the nearest tree node to the sample.
2. Steer with LQR | Linearize the unicycle at the target, get the gain K, and roll the robot forward step by step at constant speed.
3. Check the collision HOCBF | At every rolled-out step, each known obstacle must satisfy ψ_col ≥ 0.
4. Check the visibility CBF | Find the critical point where the edge leaves sensed space; require ψ_vis ≥ 0. On any violation, stop and keep the last good state as the new node.
5. Choose parent and rewire | Standard RRT\* bookkeeping with the LQR cost, reusing the same checked steering.
6. Extract and track | The waypoints go to a tracking controller (CBF-QP or Gatekeeper) that deals with obstacles found on the way.
```

### Step 1: Sample a pose

The tree lives in (x, y, θ). The planner samples a position uniformly, finds the nearest existing node, and then assigns the sample's heading with `SetAngle`:

```
θ_rand = arctan( (y_rand − y_nearest) / (x_rand − x_nearest) )
```

The sample faces the way the robot would be traveling when it gets there. Our reading of why the heading is set and not kept random: an arbitrary heading would mostly produce targets the unicycle cannot reach sensibly.

Storing θ at every node is the paper's first change to the LQR-RRT\* baseline. Without it the planner cannot say where the sensor is pointing.

### Step 2: Steer with LQR

`LQR-CBF-Steer(x_start, x_next)` does three things.

1. Linearize the unicycle around the target x_next and solve the Riccati equation for the gain K_lqr.
2. Integrate the closed loop for up to T discrete steps, giving intermediate states x′₁, x′₂, … and inputs u′₁, u′₂, ….
3. After each step, test all CBF constraints (Steps 3 and 4). If one fails, break. The last state that passed becomes the new node x_new.

The planner fixes the forward speed v to a constant and lets LQR choose only the turn rate ω. That simplifies the barrier functions below, and it has a consequence we return to later: the planner cannot choose to slow down.

Why check constraints instead of solving a QP at each step, as earlier CBF-RRT work did? Two reasons from the paper. A check is far cheaper than an optimization, and the tree is built from very many steering calls. And a QP can turn infeasible depending on its parameters (the "recursive feasibility" problem); a check cannot, it only returns yes or no. This check-and-terminate design comes from LQR-CBF-RRT\* by Yang et al., on which the paper builds.

Every edge has a cost, used later for choosing parents:

```
cost(σ) = ∫₀ᵀ ( x(t)ᵀ Q x(t) + u(t)ᵀ R u(t) ) dt
```

σ is the rolled-out trajectory, Q weighs the state term and R the control effort. It is the same quadratic cost that LQR minimizes, so long and wiggly edges cost more. The paper does not give Q, R, T or v.

### Step 3: Check the collision HOCBF

Known obstacles are circles. For one obstacle with center (x_obs, y_obs) and radius l_obs, the barrier function is

```
h_col(x) = (x − x_obs)² + (y − y_obs)² − (l_obs + l_robot + ε)²
```

l_robot is the robot radius and ε is the largest tracking error the downstream controller is allowed. In words: squared distance to the obstacle center minus the squared safety radius. It is positive outside the inflated obstacle and zero on its edge. Padding by ε is what later lets the paper say "if the tracker stays within ε of the plan, the real robot is still collision-free".

With v fixed, ω does not appear in ḣ_col, only in the second derivative, so the relative degree is 2 and a second-order HOCBF is needed. The first derivative is

```
L_f h_col = 2v (x − x_obs) cos θ + 2v (y − y_obs) sin θ
```

which is the rate at which the squared distance changes: negative when driving toward the obstacle. The constraint checked at every step is

```
ψ_col = [second derivative of h_col, which contains ω]
        + γ₁ · L_f h_col + γ₂ · h_col  ≥ 0
```

The paper prints the second-derivative part as `2(x − x_obs) v² cos²θ + 2(y − y_obs) v² sin²θ + [2(y − y_obs) v cos θ − 2(x − x_obs) v sin θ] ω`. γ₁ and γ₂ are positive constants; their values are not given.

How to read it: "acceleration of the margin + γ₁ × speed of the margin + γ₂ × the margin itself must not be negative". Far away, h_col is large and almost anything is allowed. Close in, the robot must already be turning away (the ω term) or the sum goes negative.

A note on the printed formula, which is our reading and not something the paper says. Differentiating h_col twice by hand gives 2v² cos²θ + 2v² sin²θ = 2v² for the part without ω. The printed terms carry an extra distance factor, which makes their units differ from the rest of the line, so we take it as a typo; the released code would settle it.

A small example with our form. Toy numbers for illustration, not from the paper: v = 1 m/s, safety radius 0.9 m, γ₁ = 2, γ₂ = 1, robot driving straight at the obstacle (so the ω term is zero at that instant) from distance d.

- d = 4 m: h = 16 − 0.81 = 15.19, L_f h = −8, ψ = 2 − 16 + 15.19 = 1.19 ≥ 0. Continue.
- d = 3.5 m: h = 11.44, L_f h = −7, ψ = 2 − 14 + 11.44 = −0.56 < 0. Stop.

The steering ends well before contact; how early depends on γ₁ and γ₂. The chain condition refuses states from which a head-on approach is not yet being corrected. Figure 2, panel (a), shows the mechanism: the first intermediate state passes, the second fails, and the first one becomes the node.

![Figure 2. The two tests inside the steering function. (a) Collision: the LQR rollout from the green start node toward the red target produces dotted intermediate states; the first satisfies ψ_col ≥ 0, the second does not, so steering stops and the first is kept. (b) Visibility: the gray region is the sensed space B_t, the orange dots are critical points. (From the paper.)](fig2.jpg)

### Step 4: Check the visibility CBF

This is the paper's contribution. It needs one definition and three formulas.

**The critical point.** Draw the path from the current state x_t toward the target x_next. The point where it crosses the frontier of B_t is the critical point x_c = (x_c, y_c, θ_c), with θ_c the direction from the robot to that point. It is the last spot along the edge that the robot has already seen. Everything past it is unknown, so a hidden obstacle could be sitting right there. The goal: the robot must have x_c inside its field of view before it gets there.

![Figure 2, panel (b), enlarged. The robot is at the green node, heading up (θ_t), with half field of view θ_fov/2. The gray fan-shaped band is the sensed space B_t, approximated as a tube along the edge from the parent node (blue). Target 1 lies inside the current view: no problem. Target 2 is outside the view, with critical point x_c,2 on the far edge of the band; the needed rotation Δθ₂ is small and the point is far, so the constraint holds. Target 3 needs a large rotation Δθ₃ to a critical point x_c,3 that is close: the extension is cut. (From the paper.)](fig3.jpg)

**Clock 1: time to reach.**

```
Δr = sqrt( (x_t − x_c)² + (y_t − y_c)² )
Δd = Δr − l_robot − ε
t_reach = Δd / v
```

Δr is the straight-line distance to the critical point. Subtracting the robot radius and the tracking error is the conservative choice: the robot's edge, displaced by the worst tracking error, gets there earlier than its center. Dividing by the constant speed gives seconds.

**Clock 2: time to rotate.**

```
Δθ = |θ_t − θ_c| − θ_fov / 2
t_rot = Δθ / ω̄_t
```

|θ_t − θ_c| is the angle between where the robot is facing and where the critical point is. The robot does not need to face the point exactly, only to bring it inside the view, so half the field of view is subtracted. ω̄_t is the average turn rate the LQR controller produces when simulated over that rotation, so the estimate reflects how fast this controller really turns, not a nominal maximum. (The paper also rewrites |θ_t − θ_c| as arccos(cos θ_t cos θ_c + sin θ_t sin θ_c). That is the same angle, written so that it does not jump at ±180° and can be differentiated.)

**The barrier function.**

```
h_vis(x_t) = t_reach − t_rot
```

A margin in seconds: positive when the robot can look before it arrives. The constraint that is actually checked is the CBF condition on it:

```
ψ_vis = ḣ_vis + γ₃ · h_vis ≥ 0
```

γ₃ is a positive constant (value not given). In words: the time margin may shrink, but its rate of shrinking is limited by how much margin is left.

The derivative has two parts:

```
ḣ_vis = [ (x_t − x_c) cos θ_t + (y_t − y_c) sin θ_t ] / Δr
        − (1 / ω̄_t) · s · ω_t
s = (sin θ_t cos θ_c − cos θ_t sin θ_c) / sqrt(1 − z²),   z = cos θ_t cos θ_c + sin θ_t sin θ_c
```

The first line is how fast clock 1 runs down. It lies between −1 and +1: exactly −1 when driving straight at the critical point (one second of margin lost per second), 0 when moving sideways to it. The second line is how fast clock 2 runs down. The factor s is just a sign, +1 or −1, telling which way the point lies, so the term is ±ω_t / ω̄_t: turning toward the critical point at the average rate earns back one second per second.

**Why ψ_vis and not just h_vis ≥ 0?** Toy numbers for illustration, not from the paper. Take γ₃ = 1 and ω̄ = 0.8 rad/s.

- State A: h_vis = 1.38 s. The robot moves at 45° to the critical point (first part = −0.71) and turns toward it at 0.8 rad/s (second part = +1.0). ḣ = +0.29, ψ = 0.29 + 1.38 = 1.67 ≥ 0. Pass.
- State B: h_vis = 0.05 s, still positive. The robot moves at 60° to the point (−0.5) but is turning at only 0.1 rad/s (+0.125). ḣ = −0.375, ψ = −0.375 + 0.05 = −0.325 < 0. Stop.

State B is not yet in violation, but it is on course to be within a fraction of a second. This is target 3 in the enlarged figure above: per the paper's caption it "might satisfy" h_vis ≥ 0, yet it violates ψ_vis ≥ 0. The CBF form catches trouble one step early, which is the whole point of a barrier function.

**Is it a valid CBF?** The paper's argument: the first part of ḣ_vis is bounded in [−1, 1] and the input multiplies ±1/ω̄_t, so if the robot's turn-rate limit satisfies ω_max ≥ ω̄_t there is always some ω that makes ψ_vis ≥ 0, even on the boundary h_vis = 0.

**The shortcut that makes it affordable.** Finding the critical point exactly would require the whole sensed region B_t for every candidate edge, during both expansion and rewiring. That is the cost that made the earlier SRT method impractical. The implementation instead assumes B_t is a **linear tube** along the LQR trajectory between x_t and its parent node, the gray band in the figure. The frontier is then the edge of that band, and the critical point is found with plain geometry. The paper calls this "a reasonable approximation".

### Step 5: Choose parent and rewire

These are the usual RRT\* steps, but every connection attempt goes through the same checked steering.

- `ChooseParent`: among the nodes within a preset distance of x_new, try to steer from each to x_new. Among those whose edge survives both CBF checks, pick the one with the lowest (cost so far + edge cost). If none survives, x_new is discarded.
- `Rewire`: for each nearby node, try to steer from x_new to it. If that route is cheaper than the node's current cost, x_new becomes its parent.

(In the printed Algorithm 3 the cost update after rewiring is written as `x_new.cost ← Cost(σ)`; from the surrounding text it is the rewired neighbor's cost that should be updated. Our reading.)

The loop runs for a fixed number of iterations, `maxIter`: 2000 in the small map and 3000 in the large one.

### Step 6: Extract and track

`ExtractPath` walks back from the goal to the start and returns the waypoints. A local controller then tracks them using the dynamic unicycle model, building a map from the onboard sensor as it goes. The paper tests two: a CBF-QP with a collision-avoidance CBF, and Gatekeeper with "stop" as the backup.

The guarantee (Theorem 3) is conditional. If some tracking controller follows the path between waypoints with error at most ε, then the tracked path is both collision-free (every edge satisfied ψ_col ≥ 0 with ε padding) and visibility-aware (every edge satisfied ψ_vis ≥ 0, so each critical point is seen before it is reached). A hidden obstacle at the worst place, on the frontier, is therefore detected in time for the controller to act.

## Worked example

**Part 1. One corner, three candidate edges.** Toy numbers for illustration, not from the paper, except the sensor: field of view 70° (half angle 35°) and range 3 m, the paper's default. A robot drives up a garage aisle at v = 1 m/s. Take l_robot + ε = 0.4 m and ω̄ = 0.8 rad/s. A pillar is on its left and the planner considers three targets.

| Candidate | Geometry | Clock 1: t_reach | Clock 2: t_rot | h_vis | Outcome |
|---|---|---|---|---|---|
| Straight ahead | Target inside the current view | — | ≤ 0 (nothing to rotate) | > 0 | Kept |
| Gentle left, 45° | Critical point 2.0 m away | (2.0 − 0.4) / 1 = 1.6 s | (45° − 35°) = 0.175 rad → 0.22 s | +1.38 s | Kept |
| Hard left, 90° | Critical point 0.9 m away | (0.9 − 0.4) / 1 = 0.5 s | (90° − 35°) = 0.96 rad → 1.2 s | −0.7 s | Cut at once |

The hard left around the pillar is the shortest way, and it is exactly the move that Figure 1 punishes. With the visibility rule, the tree can only get around the pillar through a chain of gentle-left edges, each of which lets the camera sweep the next piece of floor first. The path bulges away from the pillar.

**Part 2. The paper's own case: Env. 1 with a 45° field of view.** Figure 3 (first two panels, below) shows what each planner produces on the 15 m × 15 m map. Positions here are read off the plot. The start is at about (2, 2), the goal at about (10, 2), and a column of four known obstacles stands between them, so the path must go up and over.

![Figure 3, panels (a) and (b). Env. 1. Left: the planner without the visibility rule (Baseline 3). Right: the proposed planner. Blue square: start; yellow square: goal; black circles: known obstacles; green: tree edges; red: final path; gray band: the area the robot will sense while following the path. Look at two things: the right tree is much sparser, and the right path goes over the column in a wide arc where the left one makes a hairpin. (From the paper.)](fig4.jpg)

| Stage | Without the visibility rule | Proposed |
|---|---|---|
| Planning (2000 iterations) | Dense tree. The path climbs beside the column, makes a hairpin over the top obstacle and comes straight down. | Sparse tree: cut edges add no nodes. The path arcs out to about x = 13 before coming down to the goal. |
| After planning | A hidden obstacle is placed just past the top of the column | Same |
| Tracking with CBF-QP | Mid-hairpin, the camera finally points down the far side and sees the obstacle at close range. The QP has no feasible command. | The turn is gradual, so the obstacle enters the view while there is still room. The QP steers around it and the robot reaches the goal. |

![Figure 4. Tracking the two Env. 1 paths with the CBF-QP controller and a 45° field of view. Green dots: reference waypoints; light blue: space actually sensed; orange circle: the hidden obstacle; red dot: its detection point; dashed triangle: the current field of view. Left: the red "!" marks the moment the QP becomes infeasible, with the robot already next to the obstacle. Right: the robot has passed the obstacle and stands at the goal. (From the paper.)](fig5.jpg)

Over 100 planned paths this setting gives collision rates of 4% without the rule and 0% with it.

## Results

**Setup.** Two maps: Env. 1 is 15 m × 15 m, Env. 2 is 35 m × 30 m. Both have known obstacles blocking the straight line to the goal. The sensor has a 70° field of view and 3 m range unless stated otherwise. Four planners are compared:

- **Baseline 1**: A\* with an obstacle-distance cost. It is deterministic, so there is exactly one path per map.
- **Baseline 2**: standard LQR-RRT\*.
- **Baseline 3**: the proposed planner with the visibility constraint removed (so: nodes with heading, collision HOCBF only). This is the ablation.
- **Ours**: Visibility-Aware RRT\*.

For each sampling-based planner, 100 reference paths are generated per setting. After planning, hidden obstacles are placed near the known ones, and a controller tracks each path.

**Safety: collision rate with the CBF-QP controller.** The paper checks whether the controller brings the robot to the goal without a collision, and reports the share of paths on which it does not.

| Planner | Env. 1 (45° / 70°) | Env. 2 (45° / 70°) |
|---|---|---|
| Baseline 1 (A\*) | 100% / 0% | 0% / 0% |
| Baseline 2 (LQR-RRT\*) | 5% / 3% | 13% / 9% |
| Baseline 3 (no visibility) | 4% / 0% | 1% / 1% |
| **Ours** | **0% / 0%** | **0% / 0%** |

**Efficiency: share of paths that triggered Gatekeeper's backup controller** (70° field of view). A trigger means the robot stopped and a new global plan was needed.

| Planner | Env. 1 | Env. 2 |
|---|---|---|
| Baseline 1 (A\*) | 100% | 100% |
| Baseline 2 (LQR-RRT\*) | 23% | 32% |
| Baseline 3 (no visibility) | 18% | 13% |
| **Ours** | **1%** | **0%** |

![Figure 3, panels (c) and (d). Env. 2, the larger map, with 3000 iterations. Left: without the visibility rule the path threads between the obstacle columns with tight turns. Right: the proposed path loops wide around the top of the middle column. Same colors as before. (From the paper.)](fig6.jpg)

![Figure 5. Gatekeeper on Env. 2. Left (zoomed in): tracking the visibility-blind path, the next piece of nominal trajectory (red) leaves the sensed area (light blue) during a turn, so Gatekeeper commands a stop at the "!" and a global replan is needed. Right: the proposed path is followed all the way to the goal without a single stop. (From the paper.)](fig7.jpg)

How to read these numbers:

- **A safe controller is not enough.** Every run uses a CBF-QP with a valid collision-avoidance CBF, and collisions still happen, up to 13% for LQR-RRT\*. The paper's explanation is late detection: by the time the hidden obstacle is seen, no feasible command is left.
- **Narrower view, more failures.** For the RRT\* baselines the collision rate rises when the field of view shrinks from 70° to 45° in three of four cases (5% vs 3%, 13% vs 9%, 4% vs 0%); Baseline 3 in Env. 2 stays at 1%.
- **A\*'s 100% and 0% are one path each.** A deterministic planner gives a single path, so its entry is all or nothing. Read it as "this one path fails", not as a rate.
- **The gap to Baseline 3 is the visibility rule.** Baseline 3 already has the heading state and the collision HOCBF. It still triggers Gatekeeper on 18% and 13% of paths. Adding the visibility CBF brings that to 1% and 0%.
- **Gatekeeper is where the gain is largest.** With CBF-QP most RRT\* baseline paths happen to work (collisions of 0–13%). Gatekeeper is stricter because it distrusts all unseen space, and visibility-blind paths trip it far more often.
- **Hardware.** A ground rover, modeled as a dynamic unicycle, used an RGB-D camera for both localization and obstacle detection, everything onboard and no motion capture. With baseline paths the hidden obstacle was not detected in time and the rover collided; with the proposed paths it avoided the obstacle (Figure 1). No success counts are given; details are in the supplementary video.
- **Tree size.** The paper says its tree has fewer nodes than Baseline 3's and calls the search more computationally efficient. No node counts or planning times are reported; the sparser tree is visible in Figure 3.

## Limitations

- **The guarantee rests on an approximation.** The critical point is computed from a linear tube along one edge, not from the true sensed region. The paper calls it reasonable but does not measure how often it is wrong. The remaining 1% of Gatekeeper triggers in Env. 1 is not explained.
- **Constant speed.** The planner fixes v. It can only keep the camera ahead of the wheels by changing the route, never by slowing down, so some short and perfectly safe slow paths are excluded.
- **Circular, static obstacles.** The collision barrier is written for circles, and hidden obstacles do not move. Walls, parked cars and pedestrians are outside the tests.
- **Occlusion is defined but, in our reading, not planned for.** The footprint definition includes a line-of-sight condition, yet the linear-tube shortcut has no term for a known obstacle blocking the view. In Figure 3 the predicted sensed area is drawn as a band of roughly constant width around the path.
- **Small evaluation.** Two hand-made maps, one start and goal pair each, 100 paths per setting. How many hidden obstacles there are and exactly where they are placed is not stated beyond "near the known obstacles". Gatekeeper is tested only at 70°.
- **Missing cost side.** No planning time, node count, path length or travel time. Wider turns must make paths longer; the paper does not say by how much.
- **Missing parameters in the text.** v, γ₁, γ₂, γ₃, Q, R, the robot radius, ε and the rover's specifications are not given. The collision constraint as printed looks to contain a typo (see Step 3).
- **Hardware is qualitative.** One scene, shown in a figure and a video, with no repeated trials reported.
- **Optimality is not discussed.** Cutting edges early changes which connections RRT\* can make. The paper does not say whether the usual asymptotic-optimality argument still applies.

## Questions you might have

**Q. Why not leave the planner alone and just make the controller more cautious?**
That is what Gatekeeper does: it refuses to enter space it has not seen. The robot stays safe, but with a visibility-blind planner it stopped and asked for a new global plan on 13–32% of the RRT\* baseline paths, and on the single A\* path in both maps. Caution in the controller costs efficiency; the paper moves the foresight into the planner so the controller rarely has to intervene.

**Q. Why write visibility as a CBF? A plain test "t_reach ≥ t_rot" seems enough.**
The plain test is h_vis ≥ 0, and it only says the state is fine right now. The CBF condition ψ_vis ≥ 0 also limits how fast the margin may shrink, so it rejects states that are still fine but are about to fail (target 3 in Figure 2). It also puts visibility in the same form as the collision constraint, so one steering routine checks both, and the forward-invariance theorem gives the proof of Theorem 3 its structure.

**Q. How is this different from LQR-CBF-RRT\*?**
That method (Yang et al.) introduced the idea of checking CBF constraints during LQR steering and stopping on violation, with collision-avoidance constraints for known obstacles. This paper keeps that machinery and adds two things: the heading θ stored at each node, and the visibility CBF. Baseline 3 in the experiments is the proposed planner without the visibility constraint, which in our reading is essentially that earlier design with the heading added. The gap between the Baseline 3 rows and the last rows is what the visibility CBF contributes.

**Q. What if the sensor sees all around, like a 360° LiDAR?**
The paper assumes θ_fov < 360°. Putting 360° into the formula, Δθ = |θ_t − θ_c| − 180° is never positive, so nothing ever has to be rotated into view and the angular part of the constraint disappears. What remains is the finite range and, in a real building, occlusion, which this formulation does not handle. That is our reading, not a case the paper tests.

**Q. Why does the proposed tree have so few branches, and is that a problem?**
An extension that fails a check ends early, and in `ChooseParent` a node with no valid parent is dropped, so whole regions that can only be entered by sharp blind turns stay empty. The paper presents this as efficiency. Our reading is that it is also a restriction: fewer nodes means fewer alternative routes, and in a cluttered map the planner might need more iterations, or might find no path. The paper reports no failure-to-plan counts.

**Q. Does the guarantee mean the robot can never hit a hidden obstacle?**
No. Theorem 3 says the critical point is seen before it is reached, given a tracker with error at most ε. Avoiding the obstacle after seeing it is still the controller's job, the proof argues about the worst case of an obstacle sitting on the frontier, and the implementation uses the linear-tube approximation. In the experiments this was enough for 0% collisions; it is not an unconditional proof.

**Q. What would I need to run this myself?**
A map of known obstacles as circles, a unicycle-like robot, the sensor's field of view and range, a planning speed, and the three CBF gains. The code is linked from the paper and its project page. You also need a tracking controller with a bounded tracking error, because ε is baked into both barrier functions.

## Practical lens

**Where it fits a parking stack.** This is a change to the extension step of an RRT\*-family planner, and that is the family that target-tree parking planners such as TargetTree-RRT\* (T-ASE 2022) belong to. The visibility test does not care how samples are drawn or how the goal is represented, so in principle it could sit next to the existing collision check as one more reason to reject or shorten an extension. The scenario it targets is a daily one in an indoor garage: the map has the pillars and walls, but not the cart, the cone, or the car parked across a line.

**What would break on a real car.**

- **The robot model.** A unicycle can turn at any rate regardless of speed. A car has a minimum turning radius and continuous curvature, so "time to rotate" cannot come from an LQR turn rate. It would have to come from the curvature limit at the planned speed, and the validity argument (ω_max ≥ ω̄) would need redoing.
- **Reversing.** Parking is mostly reverse maneuvers and direction changes. The formulation assumes the sensor looks along the direction of travel. Which sensor covers the rear, and with what field of view, changes the constraint completely.
- **Occlusion.** In a garage the danger is less "outside the camera's cone" and more "behind the pillar". The linear-tube approximation does not model that.
- **Obstacle shape and motion.** Circles and static hidden obstacles only. Parked cars are rectangles, and pedestrians and other cars move.
- **Speed.** A careful driver normally slows down at a blind corner. A constant-speed planner cannot express that, and may reject paths in narrow aisles where a wide arc is not available.
- **Real-time budget.** No planning times are given, and the critical-point geometry runs in every steering call, including rewiring.

**What you could try in a week.** Take a garage-like map with pillars in simulation and add a visibility test to the extension step of an RRT\*-family parking planner: for each candidate edge, compute the critical point with the paper's tube approximation, replace t_rot by the heading change divided by the largest yaw rate the curvature limit allows at that speed, and reject edges with a negative margin. Place hidden static obstacles behind pillars after planning, as the paper does, and count emergency stops of a simple stop-if-unseen filter with and without the test, for 45°, 70° and 120° fields of view. Log path length and planning time, the two numbers this paper leaves out.

**Paper opportunity.** Two gaps are open. First, an occlusion-aware visibility constraint for car-like robots: critical points computed against known pillars and walls, valid for continuous-curvature paths with reverse segments. Second, letting speed be the free variable: instead of cutting an edge, assign it the highest speed at which the visibility margin stays positive, which gives a "slow down before blind corners" profile for free and keeps narrow-aisle paths feasible. Either one connects naturally to learned-sampling planners, since a sampler could learn to propose poses with good visibility margins.

## Key terms

- **Control barrier function (CBF)**: a function h that is ≥ 0 on safe states, together with the condition ḣ ≥ −α(h) that keeps the state from ever leaving them.
- **High-order CBF (HOCBF)**: the chained version used when the control input only shows up after differentiating h more than once.
- **Forward invariance**: once inside a set, the state stays inside it for all future time.
- **LQR-RRT\***: RRT\* whose steering function is an LQR controller on the linearized robot model.
- **Sensing footprint / known collision-free space B_t**: the area the sensor covers now / the union of everything it has covered so far.
- **Critical point**: where a planned edge crosses the frontier of B_t; the last point on the edge that has already been seen.
- **Visibility-aware path**: a path along which the tracked robot's next state always lies inside the space it has already sensed.
- **CBF-QP / Gatekeeper**: two safety layers for tracking; the first solves a small optimization with CBF constraints at each step, the second switches to a backup maneuver whenever the nominal trajectory would leave sensed free space.
