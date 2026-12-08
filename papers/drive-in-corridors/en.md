> **TL;DR** CorDriver makes a camera-only end-to-end driving network also predict a **corridor**: one obstacle-free rectangle for each of the next six time steps. A small quadratic program then tracks the network's trajectory with a bicycle model while keeping the whole car inside those rectangles. On nuScenes (open loop) the agent collision rate falls from 0.33% (VAD) to 0.11% and the curb collision rate from 1.59% (UniAD) to 0.85%, at almost the same L2 error.

| At a glance | |
|---|---|
| **Task** | Make the plan of a camera-only end-to-end driving network explicitly safe against other road users and curbs |
| **Input → output** | Six surround-camera images, ego status and a driving command → a 3 s trajectory (6 waypoints) plus the 6 rectangles it was confined to |
| **Core idea** | The network predicts where the car may be (a corridor of rectangles); a differentiable QP with a bicycle model tracks the network's trajectory inside it |
| **Tested on** | nuScenes (open loop) and Bench2Drive in CARLA v2 (closed loop) |
| **Headline result** | nuScenes agent collisions 0.33% → 0.11% (−66.7% vs VAD), curb collisions 1.59% → 0.85% (−46.5% vs UniAD), L2 0.37 → 0.38 m |
| **Code** | Project page at zhiwei-pg.github.io/Drive-in-Corridors; the paper does not say whether code is released |

## Why this paper

Safe corridors are an old tool of motion planning. You cut the free space into convex boxes and ask a trajectory optimizer to stay inside them. If the boxes are free, the trajectory is free.

End-to-end driving networks work very differently. They turn camera images into a trajectory with a small MLP and rely on the training data to have taught them not to hit things. When such a model clips a curb, nothing in its output tells you where it believed the car was allowed to be.

This paper puts the classical representation inside the learned model. The network says where the car may be, and an optimizer makes sure the car stays there. That split, "learning proposes, a classical optimizer decides", is a common one in learning-augmented planning, which makes the paper a useful test of how far the idea goes on a camera-only stack.

After this post you should be able to explain how the corridor labels are made without any human annotation, what each of the five new loss terms does, how a rectangle becomes linear constraints on a car's four corners, and why the closed-loop evidence is much weaker than the headline.

## Before you read

- **End-to-end driving (UniAD, VAD).** One network takes the surround-camera images, builds a bird's-eye-view (BEV) feature map, a top-down grid of features around the car, and produces detection, motion prediction, a map and the ego plan together. The planning head is an MLP that regresses future waypoints. It is trained to imitate the human driver's trajectory.
- **Queries.** In VAD, each thing the network reasons about is a learned vector called a query: one per agent, one per map element, and one for the ego car. Through attention the **ego query** collects what it needs from the agents and the map, and the planning head decodes the trajectory from it. CorDriver decodes its corridor from the same vector.
- **Safe corridor.** A chain of convex obstacle-free regions. A convex region can be written as a few linear inequalities A·p ≤ b, so "stay inside" becomes a constraint an optimizer handles easily. For an axis-aligned rectangle that is just four inequalities: x ≤ right, −x ≤ −left, y ≤ top, −y ≤ −bottom.
- **Quadratic program (QP).** An optimization problem with a quadratic cost and linear constraints. It has one global optimum and fast solvers. Tracking a reference path with a linearized vehicle model is a standard example, and is the core of linear MPC.
- **Kinematic bicycle model.** The car is reduced to one front and one rear wheel. The state is position, heading and speed, and the inputs are acceleration and steering angle. It rules out motions a car cannot make, such as sliding sideways.
- **Differentiable optimization.** The solution of a QP depends on its parameters (the cost weights, the constraint values). Its optimality conditions, the KKT conditions, can be differentiated, which gives the gradient of the solution with respect to those parameters. A QP can then sit inside a network like any other layer.
- **Open loop vs closed loop.** In open-loop evaluation the planner sees a recorded scene and its plan is compared with what the human did; the plan is never driven. In closed loop the planner controls a simulated car, so its own mistakes change what it sees next. Good open-loop numbers do not guarantee good closed-loop driving.

## The problem

End-to-end planners treat safety indirectly. The paper groups earlier attempts into three kinds.

| Approach | How it works | Where it fails |
|---|---|---|
| Sample and score (occupancy-based planners, VADv2) | Score many candidate trajectories with a safety cost | Needs a large set of good samples and a precise scoring function. A bigger set costs more compute. |
| Post-optimization (UniAD) | Push the regressed trajectory away from predicted occupancy cells | A correction after the fact, with no statement of the allowed region |
| Constraint losses (VAD) | Penalize trajectories near predicted agents or map boundaries during training | Soft and only present at training time. Nothing is enforced at run time. |

Two things are missing in all three. There is no explicit answer to "where is the car allowed to be in 2 s?" that a person could inspect. And the MLP head ignores vehicle kinematics and control limits, so nothing guarantees that the output can be driven.

The numbers show the gap. Under the strict collision check used in this paper, VAD's plans touch a curb in 2.47% of cases on average and in 5.06% at the 3 s mark, even though its L2 error to the human trajectory is only 0.37 m.

## Key idea

Add a **corridor** as an intermediate output of the network, and enforce it as a **hard constraint** in a trajectory optimizer that is part of the network.

**An analogy.** A bowling lane with the bumpers raised. The bowler (the planning head) still aims the ball, and a good throw is not touched. A bad throw cannot end in the gutter, because the bumpers (the corridor) do not allow it. What the paper adds is that the bumpers are placed by the network, separately for every half second.

| | VAD-style planner | CorDriver |
|---|---|---|
| Output of the network | A trajectory | A reference trajectory and a corridor |
| Safety | Loss terms during training | Linear constraints at run time |
| Vehicle model | None | Linearized bicycle model with control bounds |
| Final trajectory | Straight from the MLP | Solution of a QP |
| Can you see why it avoided something? | No | Yes, the rectangles can be drawn |

## How it works

```flow
1. Label corridors | For every training frame, find the largest empty rectangle around the ego car at each of 6 future steps.
2. Predict | The VAD backbone outputs perception, a reference trajectory and, from a new head, 6 rectangles.
3. Shape the corridor | Safety losses push rectangles off curbs and agents. An area loss keeps them large.
4. Refine (CorDriver+) | Optionally shrink each rectangle against the perceived agents and curbs.
5. Solve the QP | Track the reference with a bicycle model, with all four car corners inside the rectangle of each step.
6. Train through the QP | The imitation loss is applied to the QP's output.
```

![Figure 1. Left: the backbone turns six camera images into perception results, a reference trajectory and a corridor, and three kinds of losses train them. Right: the optimizer combines a kinematic model, the corridor constraint and trajectory tracking. In the road view, the stacked rectangles are the corridor and the car icons are the optimized trajectory. Both halves are shown enlarged below. (From the paper.)](fig1.jpg)

**The corridor format** comes first, because every step uses it. For each of N = 6 future steps, 0.5 s apart (a 3 s horizon), the corridor has one rectangle:

```
C = { c_t = [cx, cy, θ, l, w]_t ,  t = 1 … N }
```

cx and cy are the centre, θ the heading, l the length and w the width, all in the BEV plane. In words: the corridor is a list of six oriented boxes, one per half second, and box t is the region the car may occupy at time t. Because each box belongs to one time, the corridor is spatio-temporal: the box for 2 s only has to avoid where other cars are at 2 s. The authors chose rectangles because roads and agent boxes are already rectangular, and because rectangles are far lighter than a 4D occupancy grid and "better suited for the subsequent convex optimization".

### Step 1: Label corridors

**In:** a nuScenes frame with its annotated agent boxes, map and the human's future trajectory. **Out:** six ground-truth rectangles. nuScenes has no corridor labels, so the authors compute them.

![Figure 2. Corridor labelling. (a) Agent boxes and the map are loaded. (b) Points are sampled along obstacle contours; the cross is the ego car. (c) Inside the dashed maximum region, the largest empty rectangle that contains the ego is chosen among the candidates. (d) The rectangles for 0–3 s are stacked into one corridor. (From the paper.)](fig2.jpg)

Figure 2 is the whole procedure. Three decisions define it.

- **What counts as an obstacle.** Agent bounding boxes (vehicles and pedestrians), curbs, and lanes the ego car did not drive on within T_ego = [−5 s, +5 s] of the current time. The last rule is the clever one. Lanes are not physical obstacles, but without them the largest empty rectangle would spread across the whole road. Treating unused lanes as "flexible semantic obstacles" keeps the label inside the lanes the human used, and still allows a lane change the human really made, because both lanes then overlap the driven trajectory.
- **Sampling.** Points are placed along the obstacle contours every δ_obs = 0.5 m. Obstacles become a point set O = { [p_x, p_y]_i }.
- **Maximum Empty Rectangle (MER).** At each future time step t, the obstacle points for that time are moved into the frame of the ego car's pose at that time. Points outside a 30 m × 15 m maximum region (l_max × w_max) are ignored. The rectangle's heading is fixed to the ego heading, so only the centre and the size are unknown. The task is then the classic MER problem: find the largest axis-aligned rectangle that contains the origin (the ego position) and no obstacle point. The solver tries combinations of obstacle points, each of which pins one edge of a candidate rectangle, computes the area of every valid candidate, and keeps the largest.

![Figure 2, panels (b) and (c), enlarged. (b): dark dots are the points sampled along agent boxes (orange outlines) and map lines; the pink cross is the ego car. (c): the dashed blue frame is the 30 m × 15 m maximum region, the faint orange outlines are candidate rectangles, and the bold magenta one is the largest, which becomes the label for this time step. (From the paper.)](fig8.jpg)

In panel (c) above, notice how many candidates there are and that they all contain the ego point. The label is the biggest one, not the one that best fits the lane. A small example. Toy numbers for illustration, not from the paper: if the nearest curb points are 1.9 m to the left and 1.6 m to the right, a parked car's corner is 14 m ahead, and nothing is behind within the region, the rectangle is 3.5 m wide and runs from the rear limit of the region to 14 m ahead.

Why label this way? It needs no human work, and it encodes exactly the three things the planner should respect: other road users, the road edge, and the lane the driver chose.

### Step 2: Predict

**In:** six camera images, ego status, driving command. **Out:** perception results, a reference trajectory ξ̂ and a predicted corridor Ĉ.

![Figure 1, left half. Six camera images go through the backbone, which holds a BEV feature map, scene queries and an ego query. Three outputs leave it: perception, the corridor and the reference trajectory. The blue "Optimization" block takes the last two. On the right, the three loss groups: the safety loss compares the corridor with perceived obstacles, the imitation loss compares the optimized trajectory with the human one, and the corridor loss compares the predicted rectangle (solid) with the label (dashed). (From the paper.)](fig6.jpg)

The model is VAD plus one head. VAD turns the images into a BEV feature map and uses transformer attention to produce detections, motion predictions and a vectorized map. Its planning head takes the ego query Q_ego (after it has attended to agents and map), the ego status and the driving command, and decodes the trajectory with an MLP. The paper now calls this output the **reference trajectory**.

The new corridor head sits beside the planning head and decodes the six rectangles from the same Q_ego. The reasoning: classical corridors are "constructed around an initial path indicating ego intent", and the ego query is where that intent lives. Headings are predicted as a cosine and a sine, as detection heads usually do. The BEV range is 60 m × 30 m at 0.15 m resolution.

The basic supervision is an L1 loss against the label of Step 1:

```
L_cor = L1( Ĉ , C* )
```

Ĉ is the predicted corridor and C* the MER label. In words: every one of the five numbers of every rectangle should match the label.

### Step 3: Shape the corridor

**In:** the predicted rectangles and the network's own perception output. **Out:** three extra loss terms. Why are they needed? The L1 loss treats a rectangle that is 30 cm too wide into a curb exactly like one that is 30 cm too narrow. For safety these are not the same error.

**The distance function.** Everything is built on one function D(p, c) of a point p and a rectangle c:

```
D(p, c) = distance from p to the nearest edge of c     if p is inside c
D(p, c) = 0                                            if p is outside c
```

In words: how deep is this obstacle point inside my rectangle? Zero if it is outside.

**Map and agent safety losses.**

```
L_map   = Σ_t  max_i D(p_i, c_t)      p_i from M, the predicted curb points
L_agent = Σ_t  max_i D(p_i, c_t)      p_i from A, the corners of predicted agent boxes
```

For each time step t, look at all curb points (or agent-box corners) and take the one that sits deepest inside the rectangle of that step. That depth is the penalty for the step, and the sum over the six steps is the loss. Two things are worth noticing. The obstacles come from the network's **own** detection, prediction and mapping heads, not from ground truth, so the corridor learns to be consistent with what the model perceives. And only the single worst point per step produces a gradient.

A two-line numeric example. Toy numbers for illustration, not from the paper. A rectangle spans x from 0 to 10 m and y from −1.7 to 1.7 m.

- A curb point at (4.0, 1.4) is inside. Its distances to the four edges are 0.3, 3.1, 4.0 and 6.0 m, so D = 0.3. The gradient moves the nearest edge until the point is outside.
- A curb point at (4.0, 2.0) is outside, so D = 0 and it is ignored.

**Lane dividers are not penalized.** A rectangle may reach into the next lane, "imitating the human tendency to utilize adjacent lane space", as when passing a parked car.

**Area loss.** The two safety losses have a trivial minimum: shrink the rectangle to a point. The area loss prevents that:

```
L_area = Σ_t  exp( −α · w_t · l_t )        α = 0.01
```

w_t · l_t is the area of rectangle t. In words: a large rectangle costs almost nothing, a small one costs up to 1 per step. With α = 0.01, a 3.5 m × 20 m rectangle (70 m²) costs e^(−0.7) ≈ 0.50, a 3.5 m × 10 m one (35 m²) costs 0.70, and a 2 m × 4 m one (8 m²) costs 0.92. (The rectangle sizes are our examples; α is the paper's value.)

All new loss weights are 1.0.

![Figure 3. Predicted corridors in two scenes (rows). Left column: trained with the corridor loss only. Right column: with the safety and area losses added. Dark blue lines are curbs. On the right the rectangles overlap the curbs less. (From the paper.)](fig3.jpg)

Compare the two columns of Figure 3 row by row. With the auxiliary losses (right) the rectangles are wider, which is the area loss at work, and according to the paper they overlap the dark blue curbs less. The top row shows the change most clearly: on the left the rectangles hug the trajectory, on the right they fill the lane. The bottom row is a turn in left-hand traffic. The caption in the paper is honest about what remains: "minor intersection between the predicted corridor and ground-truth map may occur due to imperfections in perception outputs".

### Step 4: Refine (CorDriver+)

**In:** a predicted rectangle and the perceived obstacles. **Out:** the same rectangle or a smaller one. This step is optional and has no learning in it. It is the difference between CorDriver and CorDriver+.

At test time MER is solved once more for every step, with the predicted agent boxes and curbs as obstacle points. Two limits keep the result close to the prediction: the refined rectangle keeps the predicted centre [ĉx, ĉy] as its origin, and its boundary may not exceed the predicted size [l̂, ŵ]. So it can only shrink. The paper says this "effectively shrinks the corridor to align with perceived obstacles".

Why is it needed if Step 3 already trained the rectangles to avoid perceived obstacles? Because a loss is an average pressure over the training set, not a guarantee on the frame at hand. Refinement removes whatever overlap is left on this frame.

### Step 5: Solve the QP

**In:** the reference trajectory ξ̂, the corridor, the current state. **Out:** the final trajectory ξ̃.

![Figure 1, right half. The three ingredients of the optimizer. Top: the kinematic bicycle model with steering angle δ. Middle: the corridor constraint, drawn as arrows keeping the car inside a rectangle. Bottom: trajectory tracking, where the solid line (optimized) follows the dashed line (reference). Right: a road view in which the stacked coloured rectangles are the corridor over time and the car icons are the optimized states. (From the paper.)](fig7.jpg)

The state is x = [p_x, p_y, θ, v] (position, heading, speed) and the control is u = [a, δ] (acceleration, steering angle). The problem is:

```
minimize over u_0 … u_(N−1):   Σ_t  (x_(t+1) − ξ̂_(t+1))ᵀ Q (x_(t+1) − ξ̂_(t+1))  +  u_tᵀ R u_t
subject to:   x_(t+1) = A · x_t + B · u_t             dynamics
              x_t ∈ C_t        for t = 1 … N          corridor
              u_min ≤ u_t ≤ u_max                      control bounds
              x_0 = x_init                             start from the current state
```

Line by line:

- **Cost.** The first term is the squared distance between the state and the reference trajectory, weighted by Q. The second is the size of the controls, weighted by R. Q and R are positive diagonal matrices. In words: stay close to what the network wanted, without large acceleration or steering.
- **Dynamics.** A bicycle model, linearized so that it remains a linear constraint. Without it, the QP could return any six points inside the rectangles, including ones no car can connect.
- **Control bounds.** Acceleration and steering are limited. The values are not given.
- **Corridor.** The hard safety constraint, explained below.

There are 6 control vectors of 2 numbers each, so the QP has only 12 free variables.

**The linearized bicycle model.** The paper prints the matrices as

```
A = [ 1  0  −v·sinθ·Δt   cosθ·Δt      ]        B = [ 0    0                  ]
    [ 0  1   v·cosθ·Δt   sinθ·Δt      ]            [ 0    0                  ]
    [ 0  0   1           (tanθ / L)·Δt ]            [ 0    v / (L·cos²θ) · Δt ]
    [ 0  0   0           1            ]            [ Δt   0                  ]
```

with time step Δt and wheelbase L. Rows 1 and 2 say that position moves along the heading at speed v. Row 3 says the heading changes with speed and steering. Row 4 says speed changes with acceleration. One remark, which is our reading: in a bicycle model the heading rate is v·tan(δ)/L, so the `tanθ` and `cos²θ` in row 3 would normally contain the steering angle δ, not the heading θ. This looks like a typo in the paper.

A quick check that the matrix does what it should. Toy numbers for illustration, not from the paper: linearize at θ = 0 and v = 6 m/s with Δt = 0.5 s. Row 1 gives p_x(next) = p_x + 0.5 · v, so the car moves 3 m forward. Row 2 gives p_y(next) = p_y + 3 · θ, so a heading of 0.1 rad moves it 0.3 m sideways.

**The corridor constraint.** First, a rectangle is rewritten as an intersection of four half-planes (its "H-representation"):

```
A_c · p ≤ b_c
```

p is a 2D point, A_c is a 4 × 2 matrix whose rows are the outward normals of the four edges, and b_c holds the four offsets. In words: p is inside the rectangle exactly when it is on the inner side of all four edges. A_c and b_c are computed from [cx, cy, θ, l, w] of that time step.

Constraining only the car's centre would let half the car hang outside. So the constraint is applied to the four corners of the ego box:

```
A_c · ( R̄_θ · [ ±l_ego , ±w_ego ]ᵀ + P_xy ) ≤ b_c
```

l_ego and w_ego are the half length and half width of the car, the ± signs run over the four corners, P_xy is the car's position, and R̄_θ is the rotation matrix **linearized** around the current ego heading. In words: take each corner in the car's own frame, rotate it by the heading, shift it by the position, and require the result to be inside the rectangle. The rotation has to be linearized because the true rotation contains cos θ and sin θ of an optimization variable, which would not be a linear constraint.

By our count this gives 4 corners × 4 edges = 16 inequalities per step and 96 for the horizon.

**From controls to a trajectory.** The QP returns the optimal control sequence. "Forward propagating" those controls from the initial state gives the final trajectory ξ̃.

**If the QP has no solution.** At inference a soft version is solved, in which slack variables relax the corridor inequalities and everything else stays the same. The paper says that with this fallback "no failures have been observed in our test cases". It does not say how often the fallback is used.

### Step 6: Train through the QP

**In:** the QP's output ξ̃ and the human trajectory ξ*. **Out:** gradients for whatever feeds the QP.

```
L_imi = L1( ξ̃ , ξ* )
```

In words: the trajectory that is actually executed, not the raw network output, should look like the human one. The gradient of this loss has to pass backwards through the QP. That is done by implicit differentiation of the KKT conditions (the OptNet approach): the KKT system links the optimal solution to the problem's parameters, and solving its linearized form gives the gradients. Three things can receive them: the weights Q and R, the reference trajectory, and the corridor.

The total loss is the sum of L_cor, L_map, L_agent, L_area, L_imi and VAD's own losses. VAD's planning-constraint losses are dropped, since the corridor replaces them.

**The two-stage schedule.**

| | Stage 1 | Stage 2 |
|---|---|---|
| What is trained | Detection, prediction, mapping, planning, corridor (no QP) | The imitation loss through the QP is added; perception heads are frozen |
| Epochs | 48 | 12 |
| Time on 4 A100 GPUs, batch 2 per GPU | about 4 days | less than 1 day |
| If the QP fails on a training sample | — | The reference trajectory is used to compute L_imi |

Why two stages? The QP only makes sense once the trajectory and the corridor are "reasonably accurate". A random corridor early in training would make most QPs infeasible.

In the final model only Q and R receive the gradient. The ablation in Results explains why.

## Worked example

**Part 1. One step of the corridor constraint.** Toy numbers for illustration, not from the paper. Lateral position y is measured to the left of the lane centre.

| Quantity | Value |
|---|---|
| Rectangle at t = 2 s | centre y = 0.2 m, width 3.4 m, so it spans y from −1.5 m to 1.9 m |
| Ego car | 1.8 m wide, half width 0.9 m |
| Reference trajectory at t = 2 s | centre at y = 1.3 m, so the left corners are at y = 2.2 m |
| Violation | 2.2 − 1.9 = 0.3 m outside the rectangle (in the real scene, over a curb) |
| QP result | centre moves to y ≤ 1.0 m, so the left corners sit at 1.9 m or less |

In the notation of Step 5, the active row of `A_c · p ≤ b_c` is the left edge: `y ≤ 1.9`. The two left corners violate it, the two right corners (at y = 0.4 m) satisfy every row.

The QP does not simply clip that one point. The steps before and after are tied together by the bicycle model, so the correction is spread over the whole 3 s as a slightly different steering profile. If the reference had been at y = 0.5 m, the constraint would have been inactive and the QP would have returned the reference almost unchanged.

**Part 2. Two real scenes from the paper.** In both, the reference trajectory collides and the optimized one does not. Each panel of Figure 4 has the same layout: a camera view on top with the corridor and trajectory projected into it, a "PREDICTION" map at the lower left (the network's perception with the **reference** trajectory, coloured purple at t = 0 to yellow at 3 s) and a "GROUND TRUTH" map at the lower right (the true map and agents with the **optimized** trajectory, coloured green to blue). The pale stacked rectangles are the corridor.

![Figure 4(c). A right-hand curve. Left map ("PREDICTION"): the zoom shows the reference trajectory running onto the curb, the dark blue line on the outside of the bend. Right map ("GROUND TRUTH"): the QP's optimized trajectory stays inside the rectangles and on the road. (From the paper.)](fig4.jpg)

| Step | Scene (c): curve | Scene (d): street with parked vehicles |
|---|---|---|
| Reference trajectory | Runs wide on the curve and reaches the curb near the end of the horizon | Drifts toward a vehicle box on the right |
| Corridor | Rectangles follow the bend and end at the curb | Rectangles stay in the free lane between the vehicles |
| Optimized trajectory | Bends earlier and stays on the road | Stays clear of the box |

![Figure 4(d). A street lined with vehicles (red boxes). In the left zoom the reference trajectory touches a vehicle box. In the right zoom the optimized trajectory, constrained by the rectangles, passes beside it. (From the paper.)](fig5.jpg)

Two details in these pictures matter for understanding the method. First, the reference and the corridor come from the same ego query, yet here they disagree: the trajectory goes wide while the rectangles stop at the curb. Our reading is that they disagree because they are supervised differently, the trajectory by imitation and the corridor by geometry (the MER label and the safety losses). Second, the failures are at the far end of the 3 s horizon, which matches the per-second numbers below.

## Results

**Open loop: nuScenes.** The planner sees a logged scene and its 3 s plan is compared with the recording. The authors use the stricter protocol of BEV-Planner: the ego box (with heading), agents and curbs are drawn on a BEV image with a 0.1 m grid, and a plan counts as colliding if pixels intersect at any time step. **L2** is the distance to the human trajectory, **ACR** the agent collision rate and **CCR** the curb collision rate, all lower is better. UniAD, VAD-Base and AD-MLP are run with the ego status as a planning input, for fairness.

**Averages over 1, 2 and 3 s**

| Method | L2 (m) | ACR (%) | CCR (%) |
|---|---|---|---|
| ST-P3 | 2.65 | 4.23 | 8.37 |
| UniAD | 0.46 | 0.37 | 1.59 |
| VAD-Base | 0.37 | 0.33 | 2.47 |
| AD-MLP | 0.35 | 0.37 | 2.93 |
| BEV-Planner | 0.35 | 0.34 | 3.16 |
| CorDriver | 0.37 | 0.13 | 0.92 |
| **CorDriver+** | 0.38 | **0.11** | **0.85** |

**The same table per horizon (1 s / 2 s / 3 s)**

| Method | L2 (m) | ACR (%) | CCR (%) |
|---|---|---|---|
| ST-P3 | 1.59 / 2.64 / 3.73 | 0.69 / 3.62 / 8.39 | 2.53 / 8.17 / 14.4 |
| UniAD | 0.20 / 0.42 / 0.75 | 0.02 / 0.25 / 0.84 | 0.20 / 1.33 / 3.24 |
| VAD-Base | 0.17 / 0.34 / 0.60 | 0.04 / 0.27 / 0.67 | 0.21 / 2.13 / 5.06 |
| AD-MLP | 0.15 / 0.32 / 0.59 | 0.00 / 0.27 / 0.85 | 0.27 / 2.52 / 6.60 |
| BEV-Planner | 0.16 / 0.32 / 0.57 | 0.00 / 0.29 / 0.73 | 0.35 / 2.62 / 6.51 |
| CorDriver | 0.18 / 0.34 / 0.59 | 0.02 / 0.06 / 0.31 | 0.16 / 0.61 / 2.01 |
| **CorDriver+** | 0.18 / 0.35 / 0.60 | 0.00 / 0.04 / 0.29 | 0.14 / 0.57 / 1.86 |

**Closed loop: Bench2Drive (CARLA v2).** Here the planner really drives. DS is the driving score and SR the success rate, both higher is better. The two splits were run under different protocol versions (bench2drive220 under v0.0.1, dev10 under "v0.03"). ST-P3, BEV-Planner and CorDriver+ have no closed-loop entries.

| Method | bench2drive220: DS / SR (%) | dev10: DS / SR (%) |
|---|---|---|
| UniAD | 37.72 / 9.54 | 47.01 / 20.00 |
| VAD-Base | 39.42 / 10.00 | 50.92 / 30.00 |
| AD-MLP | 9.14 / 0.00 | 18.54 / 0.00 |
| CorDriver | 37.53 / 12.72 | 67.85 / 37.50 |

**Ablation of the components** (12 epochs on a pre-trained perception model, so the numbers differ from the main table). The percentage is the change against M0.

| Model | L2 avg (m) | ACR avg (%) | CCR avg (%) |
|---|---|---|---|
| M0: planning only | 0.41 | 0.39 | 1.37 |
| M1: + corridor loss | 0.41 (0.0%) | 0.36 (−7.7%) | 1.32 (−3.6%) |
| M2: + safety and area losses | 0.36 (−12.2%) | 0.27 (−30.8%) | 1.28 (−6.6%) |
| M3: + QP | 0.39 (−4.9%) | 0.22 (−43.6%) | 1.10 (−19.7%) |

| Model | L2 1 / 2 / 3 s | ACR 1 / 2 / 3 s | CCR 1 / 2 / 3 s |
|---|---|---|---|
| M0 | 0.17 / 0.37 / 0.70 | 0.0 / 0.18 / 1.00 | 0.17 / 1.06 / 2.87 |
| M1 | 0.17 / 0.37 / 0.69 | 0.04 / 0.25 / 0.78 | 0.10 / 1.00 / 2.87 |
| M2 | 0.16 / 0.33 / 0.59 | 0.0 / 0.14 / 0.66 | 0.12 / 0.88 / 2.85 |
| M3 | 0.18 / 0.36 / 0.62 | 0.0 / 0.12 / 0.55 | 0.14 / 0.78 / 2.38 |

**What should receive the gradient of the imitation loss through the QP?** All eight combinations, averages over 1–3 s. Setting 1 is the final CorDriver.

| ID: gradient reaches | L2 (m) | ACR (%) | CCR (%) |
|---|---|---|---|
| 0: nothing | 0.372 | 0.163 | 0.951 |
| **1: weights Q, R** | 0.373 | 0.130 | **0.925** |
| 2: corridor | 0.372 | 0.150 | 1.022 |
| 3: reference trajectory | 0.379 | 0.156 | 1.192 |
| 4: weights + corridor | 0.375 | 0.163 | 1.003 |
| 5: weights + trajectory | 0.376 | 0.150 | 1.107 |
| 6: corridor + trajectory | 0.376 | **0.117** | 1.237 |
| 7: all three | **0.369** | 0.137 | 1.029 |

**What it looks like when nothing goes wrong.** Figure 4 also has two scenes of ordinary interaction.

![Figure 4(a), "Cut-in the bicycle". Top: camera view; a three-wheeled scooter enters from the left, and the coloured trapezoid on the road is the corridor projected into the image. Bottom left: the network's perception with the reference trajectory. Bottom right: ground truth with the optimized trajectory. The stacked rectangles stay inside the lane, beside the scooter. (From the paper.)](fig9.jpg)

![Figure 4(b), "Yield to the vehicle". A dark SUV crosses in front of the ego car. In the camera view the far edge of the corridor ends just before the SUV. In the maps the ego trajectory (short line at the green box) is only a few metres long: the car waits. (From the paper.)](fig10.jpg)

In Figure 4(b) look at the length of the trajectory, not at the rectangles: it is very short, which means the plan is to nearly stop. The corridor also explains why, because its far edge sits at the crossing vehicle. This is the interpretability the paper claims: the plan and the region that justifies it are both visible.

How to read these numbers:

- **Where 66.7% and 46.5% come from.** Each is CorDriver+ against the best baseline for that metric: ACR 0.33 → 0.11 against VAD, CCR 1.59 → 0.85 against UniAD. Without refinement, CorDriver gets 60.6% and 42.1%. Against VAD the curb rate falls from 2.47 to 0.85.
- **L2 hardly moves while collisions fall by half or more.** L2 measures similarity to the human, not safety. AD-MLP has the lowest L2 (0.35) and a closed-loop driving score of 9.14.
- **Most collisions happen late in the horizon.** VAD's curb rate is 0.21% at 1 s and 5.06% at 3 s. CorDriver+ has 0.14% and 1.86%. The corridor helps most where the MLP head is weakest.
- **How many plans is that?** The smallest non-zero entry in the last table is 0.0195%, and every other entry is a multiple of it. That is one plan in about 5,100, so (our inference; the paper does not state the count) CorDriver's 0.31% agent collisions at 3 s are about 16 plans and its 2.01% curb collisions about 103.
- **Refinement adds little on top.** CorDriver+ against CorDriver: ACR 0.13 → 0.11, CCR 0.92 → 0.85, L2 0.37 → 0.38. Most of the gain is already in the learned corridor and the QP.
- **Each part helps a different metric.** The safety and area losses give the largest drop in agent collisions (0.36 → 0.27) and even improve L2 (0.41 → 0.36), which the authors read as "a potential benefit of recognizing driving areas when planning". The QP gives the largest drop in curb collisions (1.28 → 1.10) and costs some L2 (0.36 → 0.39), a trade the authors accept.
- **Closed loop is mixed.** On the larger split the success rate rises (12.72% vs 10.00%), but the driving score is below VAD's (37.53 vs 39.42). The large gain appears only on the small dev10 split.
- **Training through the QP adds little.** Setting 1 against setting 0 is the whole effect of end-to-end training: ACR 0.163 → 0.130 and CCR 0.951 → 0.925. By the count above, that is 4 fewer agent-colliding plans at 3 s. Letting the gradient change the corridor or the reference makes the curb rate worse in every combination. The authors explain that these gradients swing strongly between scenes: a wide corridor barely affects the solution, a tight one changes it a lot, while Q and R act evenly on every sample.
- **Runtime.** 159.6 ms for the backbone, "nearly identical to the base VAD model", plus 44.7 ms for the QP: 28% more, about 200 ms per frame on an A100.

## Limitations

- **The headline is open loop.** In closed loop the gain is a few points of success rate, with a lower driving score on the main split.
- **Not real time.** The authors say 200 ms is "well above the typical real-time threshold of 30 ms per frame", and that on a data-centre GPU.
- **The corridor is only as good as perception.** It comes from the same network. Figure 3's caption notes that predicted corridors still intersect the true map slightly where perception is off. A hard constraint protects only against what was seen.
- **One heading-aligned rectangle per step.** It fits lanes and gentle curves. It cannot describe L-shaped free space, and the corner constraint uses a linearized rotation.
- **Collision rates are not zero.** With the corridor as a hard constraint, 0.85% of plans still touch a curb. Our reading: the predicted rectangles themselves overlap obstacles, or the soft fallback is used.
- **No guarantee that the QP is feasible.** The fallback relaxes exactly the constraint that provides safety. The paper does not report how often it is used.
- **Short horizon, forward only.** Six steps over 3 s, no gear, no reverse.
- **The end-to-end part is the weakest result.** The authors report unstable gradients from the hard constraints and suggest penalty functions as future work.
- **Details that are missing.** The values of Q, R, the control bounds and the wheelbase, the point around which the bicycle model is linearized, the QP solver, and the size of the evaluation set are not given. The dynamics matrix appears to contain a typo (θ where δ is expected; our reading).
- **Small differences, no repeated runs.** Several conclusions of the gradient ablation rest on a handful of plans (see the count above), from one training run each.

## Questions you might have

**Q. If the corridor is a hard constraint, why are there still collisions?**
The constraint only says "stay inside the predicted rectangles". It does not say the rectangles are free. They are predicted by the same camera network, and the paper itself notes that they can still intersect the true map where perception is imperfect. In addition, when the QP is infeasible the corridor is relaxed with slack variables. The paper does not break the remaining 0.11% and 0.85% down by cause; the two explanations here are our reading.

**Q. The corridor and the reference trajectory come from the same ego query. If one is wrong, is the other not wrong in the same way?**
Not necessarily, and Figure 4(c) and (d) show cases where they disagree. The trajectory is trained to imitate the human path. The corridor is trained on geometry: the MER label, plus losses against the curbs and agents the model itself perceives. So they make different kinds of errors. The ablation supports this: adding the QP on top of the same network (M2 → M3) removes collisions that the reference alone still had. Both can still fail together when perception misses an obstacle entirely.

**Q. Why rectangles and not general polygons or an occupancy grid?**
Three reasons from the paper: roads and agent boxes are already box-like, five numbers per step are much lighter than a 4D occupancy volume, and a rectangle is four linear inequalities, which keeps the optimizer a QP. The price is expressiveness. A single rectangle aligned with the heading cannot describe a T-junction or the swept area of a tight turn.

**Q. How is this different from UniAD's post-optimization?**
UniAD pushes the regressed trajectory away from predicted occupancy cells after the network has finished. There is no vehicle model and no stated safe region. CorDriver's network outputs the safe region itself, the optimizer includes kinematics and control limits, and the optimizer sits inside the training loop so that the imitation loss sees its output. In practice the third point matters least, since training through the QP changes the numbers only slightly.

**Q. Why does backpropagating through the QP help so little?**
The paper's answer: the gradient with respect to the corridor and the reference is unstable. When the corridor is wide, the constraint is inactive and the gradient to it is essentially zero; when it is tight, a small change moves the whole solution. The network sees these two regimes mixed sample by sample. Q and R, in contrast, weigh the cost the same way on every sample. The authors suggest replacing hard constraints with penalty functions as future work.

**Q. Should I trust the open-loop or the closed-loop numbers?**
Both, for different questions. The open-loop numbers say that on real camera data the planned 3 s paths intersect far fewer agents and curbs. They do not say the car would drive better, because the plan is never executed. The closed-loop numbers do test driving, in simulation, and there the picture is modest: a higher success rate, a similar or lower driving score on the larger split, and no result for CorDriver+.

**Q. What would I need to reproduce it?**
VAD as the base model, nuScenes with map and box annotations to compute the MER labels, a differentiable QP layer (the paper cites OptNet and differentiable convex optimization layers), and about five days on four A100 GPUs. The hyperparameters of the corridor part are all given (N = 6, Δt = 0.5 s, 30 m × 15 m region, 0.5 m sampling, α = 0.01, all weights 1.0). The QP's cost weights and control limits are not.

## Practical lens

**Where it fits a parking stack.** The useful part for parking is not the camera network. It is the interface "a learned module outputs a convex free region, and an optimizer respects it". In a learned committed trajectory distribution framework (IROS 2023) the network told the sampling-based planner where to sample. A corridor head could tell it where the car is allowed to be, from the same encoder. The QP itself is a 6-step linear MPC with a bicycle model, the same family as non-uniform-horizon MPC (IEEE Access 2021), so adding per-step rectangle constraints to such a controller should be a small change.

In a garage with a LiDAR map there is no need to learn the corridor at all. The MER labelling step of Figure 2 is already a geometric free-space extractor that runs on an occupancy map. Learning pays off only when free space has to be inferred from images, for example a car that sees painted lines through AVM cameras and has no metric map.

**What would break on a real car.**

- **Parking is not lane driving.** A car swinging into a perpendicular slot changes heading quickly and reverses. One rectangle aligned with the current heading does not contain that footprint, and a target-tree planner's path would leave it.
- **Precision.** The metrics use a 0.1 m grid. Parking is decided in the last 10–20 cm to a pillar.
- **Linearization.** The bicycle model and the corner rotation are linearized around the current state. With large steering angles and direction changes that approximation gets poor.
- **Compute.** 200 ms per frame on an A100 does not fit an onboard computer.

**What you could try in a week.** Run MER on the logs of a narrow-space parking planner: at each step of a planned path, compute the largest empty heading-aligned rectangle on the occupancy map and check whether the car footprint fits inside it. The share of steps that fit, split into forward and reverse segments, tells you whether one rectangle per step is a usable constraint for parking. Low coverage in reverse is direct evidence for the idea below.

**Paper opportunity.** "SE(2) corridors for parking": several oriented boxes per step, or a union of boxes along a target-tree branch, used both as QP constraints for the tracker and as the sampling region for the planner. The paper also offers an evaluation habit worth copying: report collisions per obstacle class (cars, pillars, curbs, painted lines) instead of one number.

## Key terms

- **Safe corridor**: a chain of convex obstacle-free regions that a trajectory must stay inside. Here, one rectangle per future time step.
- **Maximum Empty Rectangle (MER)**: the largest rectangle that contains a given point and no obstacle point. Used to label and to refine corridors.
- **Reference trajectory**: the trajectory regressed by the network's planning head, which the QP then tracks.
- **Ego query**: the learned feature vector that represents the ego car in VAD; the trajectory and the corridor are both decoded from it.
- **H-representation**: writing a convex region as a set of linear inequalities A·p ≤ b, one per edge.
- **Differentiable QP**: a quadratic program used as a network layer, with gradients obtained from its KKT conditions.
- **ACR / CCR**: agent / curb collision rate, the share of plans whose ego box touches an agent or a curb within the horizon.
- **Open loop / closed loop**: comparing a plan with a recorded log / letting the planner drive in a simulator.
- **CorDriver+**: CorDriver with the predicted rectangles shrunk against perceived obstacles at test time.
