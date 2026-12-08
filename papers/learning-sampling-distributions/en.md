> **TL;DR** A conditional variational autoencoder (CVAE) is trained on states taken from good past motion plans. Given a new problem (start, goal, obstacles), it proposes samples where the solution probably lies, and a sampling-based planner such as PRM\*, FMT\* or RRT\* mixes them 50/50 with uniform samples. Success rate and cost improve by about an order of magnitude over uniform sampling, and because half the samples stay uniform, completeness and asymptotic optimality still hold.

> **Why it is a classic:** It turned "learn where to sample" into a general recipe: a conditional generative model proposes samples, a classical planner does the rest, and a uniform share keeps the guarantees. Most learned-sampling work since then starts from this template.

| At a glance | |
|---|---|
| **Task** | Tell a sampling-based planner where to put its samples, using what earlier problems of the same kind looked like |
| **Input → output** | The new problem written as a vector y (start state, goal region, optionally an occupancy grid) plus Gaussian noise z → sample states x near where good solutions usually run |
| **Core idea** | Train a CVAE on states from past solutions. At run time take λN samples from its decoder and (1 − λ)N uniform ones, and hand them to an unchanged planner |
| **Tested on** | Simulation: 2-D geometric maps, a 12-D spacecraft with two arms, a 6-D double integrator behind narrow gaps, an 8-joint arm, random mazes, three robots planned jointly; the main curves average 100 runs |
| **Headline result** | About an order of magnitude better success rate and cost. Spacecraft: uniform is still more than 60% above optimal after 10,000 samples, learned is within a few percent almost immediately |
| **Code** | Example code and the network architecture: github.com/StanfordASL/LearnedSamplingDistributions |

## Why this paper

A car stands in a parking aisle, and RRT\* has 100 ms to find a path into a slot. Uniform sampling spreads its samples over the whole lot: behind pillars, inside parked cars, in aisles the car will never use. The useful samples, the ones in the thin tube between the car and the slot, are a small minority.

A human driver does not search like that. Having parked a thousand times, they know roughly where the car has to swing out and where it has to turn in. This paper gives the planner that kind of memory without taking away its ability to search.

It is the starting point of the line that leads to learned-sampling parking planners such as the learned committed trajectory distribution planner (IROS 2023), so it is worth knowing exactly what it claims and what it leaves open. This post follows the extended arXiv version, which adds generalization, iterative retraining and multi-robot experiments to the ICRA 2018 paper.

## Before you read

- **Sampling-based motion planning (SBMP).** The planner never builds an explicit map of the free space. It draws sample states, connects nearby ones when a collision checker says the connection is free, and searches the resulting graph. With uniform samples it has two guarantees: **probabilistic completeness** (a solution is found if one exists, given enough samples) and **asymptotic optimality** (the cost converges to the optimum).
- **Batch planners: PRM\*, FMT\*, BIT\*.** These take a set of N samples at once. PRM\* joins every pair of samples closer than a radius r that shrinks with N, then searches the graph. FMT\* grows one tree outward from the start over the same samples, always expanding the cheapest frontier node, so it needs fewer collision checks. BIT\* works in successive batches and, once it has a solution, only keeps samples that could improve it. RRT\* is the incremental cousin: one sample at a time.
- **State space vs. workspace.** The workspace is the 2D or 3D world with its obstacles. The state space is everything the planner samples: position, but also velocity, heading or joint angles. A "good region" in the state space is not only a place but also, for example, a velocity that points toward the goal.
- **Variational autoencoder (VAE).** Two networks. The **encoder** compresses a data point x into a small random vector z (the **latent**). The **decoder** rebuilds x from z. Training also pushes the latents toward a standard Gaussian N(0, I). After training, the encoder is thrown away: draw z from N(0, I), run the decoder, and out comes a new x that looks like the training data.
- **Conditional VAE (CVAE).** The same, but both networks also receive a condition y. The decoder then produces samples of x that fit *this* y. Here y is the planning problem.
- **Double integrator.** A point mass whose control input is acceleration. Its state is position plus velocity, so a 3D double integrator has a 6-dimensional state space.

## The problem

Robots usually operate in "small" parts of the state space: a narrow passage, a band of feasible velocities, a set of safe arm postures. The paper says uniform sampling reaches those parts only "through sheer exhaustion". People had tried to bias the samples before, and the paper sorts those attempts into families.

| Family | How it places samples | Where it falls short |
|---|---|---|
| Uniform | Evenly over the state space | Wastes most samples outside the useful region |
| Heuristic (Gaussian, bridge test, medial axis) | Hand-designed rules, such as "more samples near obstacles" | Needs expert intuition, and it is unclear how it behaves outside the cases it was designed for, especially when the state includes velocity |
| Informed (Informed RRT\*, BIT\*) | Keeps only samples that could improve the current best path | Does nothing until a first solution exists. A closed-form region exists only for geometric problems with Euclidean cost; with dynamics, rejection throws away most samples in high dimensions |
| Adaptive | Changes the distribution using earlier samples of the same problem | Has to gather information inside each problem first |
| Earlier learning | For example a mixture of Gaussians fitted to old solutions, or reinforcement learning on a discretized workspace | Restrictive models, or discretization that scales badly |

What the authors want is a sampler that learns from *previous* problems, helps *before* the first solution, works in the full state space including velocities, and takes any problem information as input.

The paper separates two kinds of structure the sampler should pick up. **Internal factors** belong to the robot and are the same in every problem, such as its dynamics. **External factors** belong to the problem: obstacles, start, goal. The network learns the first kind from the data alone and receives the second kind as its condition.

## Key idea

Learn the conditional distribution p(x | y): "given this planning problem y, where do the states x of near-optimal solutions lie?" Then draw part of the planner's samples from it.

- **x** is one state on a good trajectory.
- **y** is the problem: start state, goal region, and obstacles (for example as an occupancy grid).
- A **CVAE** models p(x | y), because it can represent complicated, multi-modal, high-dimensional distributions and accepts any kind of conditioning input.

The safety net is simple. Only a fraction λ of the N samples comes from the CVAE. The remaining (1 − λ)N are uniform. Adding extra samples to a uniform set can only help the planner, so the standard proofs for PRM\*, FMT\* and RRT\* still hold if you read n as (1 − λ)N, the number of uniform samples (Remark 1 in the paper).

![Figure 1. An FMT* tree for a double integrator, built with learned samples. Red circle: start. Blue circle: goal. Black: obstacles. The dots are samples and the thick green line is the solution. Look at how densely the samples crowd around the solution while a thinner layer still covers the rest of the map. (From the paper.)](fig1.jpg)

**An analogy.** A new taxi driver, asked to go from the station to the airport, considers every street in the city. A veteran hears "station to airport, and the bridge is closed today" and at once thinks of the three or four streets that usually work. That is the learned sampler: experience, conditioned on today's problem. The veteran still glances at the whole map now and then, in case today is unusual. That glance is the uniform share.

| Question | Before | This paper |
|---|---|---|
| Source of the bias | Hand-made rules, or the current problem only | Solutions of many earlier problems |
| When it starts to help | Often only after a first solution | From the first sample |
| What it can use | Mostly workspace geometry | Any state (velocities, joint angles) and any condition |
| Guarantees | Depend on the method | Kept, through the uniform share |

## How it works

There are two phases. The offline phase is done once.

```flow
1. Collect demonstrations | States from successful motion plans, on the order of one hundred thousand. Human demonstrations also work.
2. Build the condition y | For each plan: start state, goal region and, if available, an occupancy grid of the obstacles.
3. Train the CVAE | Encoder and decoder learn to reconstruct each state x given y, with the latent pushed toward N(0, I).
```

The online phase runs for every new planning problem.

```flow
4. Encode the problem | Write the new start, goal and obstacles as the condition y.
5. Draw learned samples | Sample λN latent vectors z from N(0, I) and decode each with y into a state.
6. Draw uniform samples | Add (1 − λ)N uniform samples so the whole state space stays covered.
7. Plan | Hand all N samples to an ordinary planner such as PRM\*, FMT\* or RRT\*.
```

![Figure 2. Left (a), training: the encoder turns a state x and the condition y into the mean μ and covariance Σ of the latent; noise ε is scaled, shifted by μ and sent through the decoder, which outputs a reconstruction f(z, y). The two red boxes are the two loss terms. Right (b), sampling: only the decoder is used. A random z and the condition y go in, a sample state comes out. (From the paper.)](fig2.jpg)

### Step 1: Collect demonstrations

**In:** a way to solve many problems of the kind you care about. **Out:** a table of states.

The paper lists three possible sources: successful motion plans, recordings of the robot in action, and human demonstration. Optimal or near-optimal solutions of earlier planning problems are preferred, because they show most directly where good paths go. To produce enough of them the authors use a GPU-accelerated approximate planner (GMT\*, Group Marching Tree) with uniform samples.

Each solution trajectory contributes the states along it. One training example is one state x, stored together with the description of the problem it came from.

How much data? The method section says "on the order of one hundred thousand data points"; the practical advice at the end says "on the order of one hundred thousand motion plans". The two statements do not match and the paper does not resolve them.

Why it matters: the network can only reproduce what the data shows. The generalization experiment below shows what happens when the data is easier than the test.

### Step 2: Build the condition y

**In:** each training problem. **Out:** a fixed-length vector y per problem.

y is "a finite dimensional encoding of the planning problem". The authors recommend putting in everything you know, and above all the start state and the goal region. Obstacles can go in as an occupancy grid, an array of 0s and 1s. What each experiment actually used:

| Experiment | What is in y |
|---|---|
| Geometric maps | Start, goal region, the 10 obstacles |
| Spacecraft | Start, goal region, debris location (the asteroids are not listed) |
| Narrow passages | Start, goal region, occupancy grid of the walls |
| Mazes | Occupancy grid of the maze |

The spacecraft row is instructive: with no obstacle information listed in its condition, the network still learns useful structure, namely the ellipse between start and goal and the right velocities. The paper makes the general point itself: the approach is useful even with no conditioning at all, because it then learns what the system's dynamics favor.

### Step 3: Train the CVAE

**In:** pairs (x, y). **Out:** a decoder f(z, y) that turns noise into plausible states.

**The model.** The paper writes the distribution it wants as a latent-variable model:

```
p(x | y) = ∫ p(x | z, y) · p(z | y) dz          (Equation 1)
```

In words: to produce a state for problem y, first draw a hidden variable z, then draw the state given z and y. The integral adds up over all the z that could have produced x. Two modelling choices make it concrete:

```
p(z | y)    = N(0, I)                            the latent is plain Gaussian noise, whatever the problem
p(x | z, y) = N( f(z, y),  σ² · I )              the state is the decoder output plus a little noise
```

f is the decoder network and σ² is a small fixed number. The first line looks like a strong assumption, but it is not: the decoder is a nonlinear function, and a nonlinear function can bend plain Gaussian noise into any shape, including a tube that curves around obstacles.

Think of z as a dial. For one fixed problem y, turning the dial moves the output along and across the tube of good states. Different z, same y, different sample.

**The training trick.** The integral cannot be computed, so a second network, the encoder q(z | x, y) = N(μ(x, y), Σ(x, y)), guesses which z would have produced a given training state. This leads to a bound on the log-likelihood that can be optimized (Equation 2, the evidence lower bound or ELBO):

```
log p(x | y)  ≥  E_q[ log p(x | z, y) ]  −  KL( q(z | x, y)  ‖  p(z | y) )
```

In words: make the decoder likely to reproduce x from the encoder's z (first term), while keeping the encoder's distribution close to the N(0, I) that will be used at run time (second term). With the Gaussian choices above, this becomes a loss with two parts, the two red boxes in Figure 2:

```
loss = ‖ x − f(z, y) ‖²   +   β · KL( N(μ(x, y), Σ(x, y))  ‖  N(0, I) )
```

- **Reconstruction**, ‖x − f(z, y)‖²: the decoder output should match the state that was encoded. The squared error is what the log of a Gaussian with fixed variance turns into.
- **KL divergence** to N(0, I): the latents should look like standard Gaussian noise. This is what makes it legitimate to feed the decoder plain N(0, I) noise at run time.
- **β** weighs the two. A small β favors accurate reconstruction; a large β favors a well-behaved latent. The authors choose β per problem, in the range 10⁻⁴ to 10⁻², "based on visual inspection of the samples generated by the trained model".

A sign note: Equation 3 in the paper is printed as *maximizing* ‖x − f(z, y)‖² − KL, which read literally would maximize the reconstruction error. We read it as a typo for the loss above, which is what Figure 2 and the text describe.

A tiny numeric example. Toy numbers for illustration, not from the paper; the closed form of the KL term for a diagonal Gaussian is the textbook one and is not printed in the paper.

- A training state x = (2.0, 1.0). The decoder returns f = (2.1, 0.8). Reconstruction = 0.1² + 0.2² = 0.05.
- The encoder gave a 2-D latent with mean (0.5, −0.3) and variances (0.8, 1.2). KL = ½ · Σ(variance + mean² − 1 − ln variance) = ½ · (0.273 + 0.108) ≈ 0.19.
- With β = 10⁻², loss = 0.05 + 0.0019. With β this small the reconstruction term dominates: the network is mainly asked to put samples exactly where the data is, and only lightly asked to keep the latent tidy.

**The reparameterization trick.** A random draw is not differentiable, so z is written as a deterministic function of the encoder outputs and an independent noise ε:

```
z = μ(x, y) + A · ε        ε ~ N(0, I),   A · Aᵀ = Σ(x, y)
```

In words: draw standard noise, scale it by the encoder's spread, shift it by the encoder's mean. Gradients can then flow through μ and A. This is the ε, ∗ and + path in Figure 2a.

**Settings.** The CVAE is implemented in TensorFlow and trained with standard stochastic gradient methods. Training takes "on the order of several minutes". The paper gives no layer sizes, latent dimension, learning rate or batch size; it points to the released code for the architecture.

### Step 4: Encode the problem

**In:** a new problem (free space, start, goal). **Out:** its condition vector y, built exactly as in Step 2.

Nothing else happens here, but it fixes what the sampler can react to. A network conditioned only on start and goal cannot move its samples when an obstacle moves. One conditioned on an occupancy grid can, as Figure 7 below shows.

### Step 5: Draw learned samples

**In:** y and the trained decoder. **Out:** λN states.

```
for i = 1 … λN:    z_i ~ N(0, I),    x_i = f(z_i, y)
```

Only the decoder runs (Figure 2b). The encoder was a training aid and is no longer needed. Generating thousands of samples takes a few milliseconds, which is included in all reported planning times. The paper's outline asks for "λN free samples", so we read it as discarding samples that land inside obstacles, as a uniform sampler would.

What comes out is not just "positions near the straight line". Figure 5 shows the learned distribution for the 12-D spacecraft, for two different start states.

![Figure 5, panels (a) and (b). Learned samples for the spacecraft, for two start states (purple and red open circles) and one goal (blue disc). Left (a), position x against y: the samples form an ellipse-like band from start to goal, skewed along the initial velocity (arrows). Right (b), position x against velocity ẋ: the purple samples jump to a positive cruising velocity, hold it, and drop near the goal, so any sample "flows" toward the goal. The red start is close to the goal and its velocities spread in all directions. (From the paper.)](fig9.jpg)

The paper notes that the left panel resembles the sample distribution BIT\* arrives at after it has explored; here it is available before any solution exists. The right panel is what no geometric heuristic gives: the network has learned which *velocities* belong at which positions. For the arm joints (not shown here) the samples collapse onto a few fixed angles, because moving the arms costs effort and hardly helps to avoid obstacles.

### Step 6: Draw uniform samples

**In:** nothing. **Out:** (1 − λ)N uniform states.

This is the step that keeps the theory intact. The argument of Remark 1 is short:

```
guarantees of PRM*, FMT*, RRT* with n uniform samples
    →  still hold with n = (1 − λ)·N uniform samples plus λ·N extra samples
```

In words: the proofs need the uniform samples to cover the space ever more finely. Extra samples placed anywhere cannot undo that. The paper cites two forms of the same fact: adding samples can only improve the solution, and adding samples can only lower the **dispersion** (the radius of the largest empty ball among the samples), which is the quantity the proofs are built on.

It is also the practical safety net. The learned sampler often finds a solution with very few samples. But if it has not identified the region that contains the solution, more learned samples will not help: it will "continue to miss these regions even with more samples". The uniform samples fill such gaps.

The default is **λ = 0.5**, chosen from the study in the Results section.

### Step 7: Plan

**In:** N samples. **Out:** a path.

The planner is untouched. It connects each sample to the neighbors within a radius r_n and checks those connections for collisions. This explains one side effect: when many samples sit in a small region, each has many more neighbors inside r_n, and each neighbor is a connection to test. Concentrated samples are good for path quality and bad for time per sample.

The authors report a typical failure of the learned samples, "cutting corners", which gives infeasible trajectories. The collision checker in this step rejects those connections. They describe the whole design as "attempting to solve the problem through learning, and accounting for possible errors with a theoretically sound algorithm".

### Two extensions in the extended version

- **Dependent sample sets.** Instead of one state, the CVAE outputs three or more states of the same trajectory at once. The samples of one draw then spread along the path instead of clumping (Figure 11). The network has learned not only *where* samples should be but how to space a small set of them.
- **Iterative retraining.** When good training plans are expensive to get, train a first CVAE, plan with it to obtain better plans, and retrain on those.

![Figure 11. Dependent samples. Top (a–c): three problems; each draw yields a red, a black and a blue sample, and the three colors settle on different stretches of the path between start (red circle) and goal (blue circle). Bottom: success rate against the number of samples; the lighter curves are the multi-sample versions and start above their single-sample counterparts. (From the paper.)](fig6.jpg)

## Worked example

**Part 1. What the 50/50 mix does.** Toy numbers for illustration, not from the paper. A parking planner may use N = 400 samples. The free space of the lot is 600 m². The useful tube around the final maneuver covers 75 m², one eighth of it.

| Sampler | Samples in the tube | Samples elsewhere |
|---|---|---|
| Uniform, 400 samples | 400 × 1/8 = 50 | 350 |
| λ = 0.5, CVAE on target (90% of its samples in the tube) | 25 + 180 = 205 | 195 |
| λ = 0.5, CVAE misses the tube completely | 25 + 0 = 25 | 375 |
| λ = 1.0, CVAE misses the tube completely | 0 | 400 |

When the CVAE is right, the tube is four times as densely sampled as with uniform sampling. When it is wrong, the planner still has half the uniform coverage and merely needs twice as many samples to get back what uniform sampling had. With λ = 1 and a wrong CVAE, no number of samples helps. This is the whole argument for the uniform share, and it is also why the guarantee is stated with (1 − λ)N = 200 samples in place of 400.

**Part 2. The narrow-passage problem from the paper.** A 3D double integrator (6-dimensional state) has to cross a room divided by walls with three narrow gaps. Start, goal and gap positions are random in every problem.

![Figure 7. Three narrow-passage problems. Blue bars: walls (the conditioning input, as an occupancy grid). Red circle: start. Blue circle: goal. Red cloud: samples drawn from the CVAE. In each case the cloud bends through the gaps in the walls, although the gaps are in different places every time. (From the paper.)](fig4.jpg)

| Step | What happens |
|---|---|
| 4. Encode | The start state, the goal region and an occupancy grid of the walls are written into y. |
| 5. Decode | Latents z from N(0, I) are decoded with y. The positions form a band from start to goal through the gaps (Figure 7). The velocity components favor motion from the start toward the goal. |
| 6. Mix | Half of the samples (λ = 0.5) come from the CVAE, half are uniform. |
| 7. Plan | A GPU implementation of PRM\* connects the samples and searches for a path. |
| Outcome | With about 320 samples the success rate is near 0.9, against about 0.03 for uniform sampling, which needs about 1,250 samples to reach 0.9 (read off Figure 8). |

![Figure 8. The narrow-passage problem, averaged over 100 runs. Top left: success rate against the number of samples. Top right and bottom: normalized cost against samples and against time. Red and blue are λ = 0.9 and λ = 0.5; green is uniform. The learned curves start near cost 1, while uniform is still around 1.5 at 2,500 samples. (From the paper.)](fig3.jpg)

The same plot as a table (read off Figure 8, λ = 0.5):

| Samples | Success, uniform | Success, learned | Cost, uniform | Cost, learned |
|---|---|---|---|---|
| about 320 | about 0.03 | about 0.9 | not plotted | about 1.05 |
| about 640 | about 0.5 | about 0.93 | about 2.5 | about 1.05 |
| about 1,250 | about 0.93 | about 0.98 | about 1.8 | about 1.05 |
| 2,500 | about 0.98 | about 1.0 | about 1.5 | about 1.0 |

Two different things are happening. Up to about a thousand samples the learned sampler *finds* paths that uniform sampling does not. After that both find paths, but uniform's paths are still 50% longer.

## Results

Everything is simulation, on a 3.4 GHz CPU with a GeForce GTX 1080 Ti. The geometric comparison uses MATLAB implementations of FMT\* and BIT\*; the other convergence plots use a GPU version of PRM\* written in CUDA C. The main convergence curves are averages over 100 runs. **Success rate** is the fraction of problems solved with a given number of samples. **Normalized cost** is the path cost on a scale where 1 is the best value; the paper does not spell out the normalization, and we read 1 as the best cost found.

**What the paper states**

| Problem | State space | What the paper reports |
|---|---|---|
| Geometric, 10 cube obstacles | No dynamics | With FMT\*, the learned sampler is within 5% of the best cost almost immediately. With BIT\* the gap is smaller |
| Spacecraft with two 3-DoF arms | 12-D | About 10× better at finding solutions. After 10,000 samples uniform is still more than 60% above optimal; learned is within a few percent almost immediately |
| Narrow passages | 6-D | About an order of magnitude fewer samples for the same success rate |
| Kinematic chain | 8 joints | Learned sampling after about 25 ms beats uniform sampling after 300 ms |
| Three robots planned jointly | Joint space of 3 single integrators | Uniform still has a normalized cost above 1.5 after 5,000 samples |

**Against other non-uniform samplers (geometric problem).** This is the only experiment with a non-uniform baseline. "Hybrid" is the sampler of Hsu et al. (2005), a mix of uniform, Gaussian and bridge-test samples that favors narrow passages and the neighborhood of obstacles.

![Figure 3, panels (a)–(c). One geometric problem solved by FMT* with three sample sets. Black: obstacles. Dots: samples, colored by cost-to-come (blue near the start, red far), green if the tree never reached them. Thick green line: the solution. Left: uniform. Middle: hybrid. Right: learned, where the samples are visibly denser along the corridor between start and goal. (From the paper.)](fig7.jpg)

![Figure 3, panels (d) and (e). Convergence on the geometric problem, 100 runs, λ = 0.5, standard deviation shaded. Left column: FMT*. Right column: BIT*. Top: normalized cost against time. Bottom: success rate. With FMT*, the learned curve (blue) starts near 1.07 while uniform (green) and hybrid (red) start near 1.3. With BIT*, uniform and learned are close; hybrid starts late. (From the paper.)](fig8.jpg)

- With FMT\*, all three samplers find a solution about equally often. The difference is in cost: the learned sampler is near its final cost from the first few milliseconds, while the others take about 0.06 s to get there (read off the plot).
- With BIT\* the gap almost disappears. Our reading: BIT\* already focuses its samples once it has a solution, so there is less left for learning to add in a simple geometric problem.
- The late start of hybrid BIT\* is, in the authors' words, only due to the time needed to generate its samples by rejection.

**How much to learn: the fraction λ** (spacecraft problem).

![Figure 10. The learned fraction λ from 0% (uniform, green) to 100% (orange) on the spacecraft problem. Top: success rate. Middle: normalized cost. Bottom: planning time. Uniform solves nothing until about 2,500 samples. In the bottom plot, the curves above 50% climb much faster. (From the paper.)](fig5.jpg)

Planning time at 5,000 samples, read off the bottom plot of Figure 10:

| λ | Planning time |
|---|---|
| 0% (uniform), 10%, 25% | about 0.6–0.65 s |
| 50% | about 0.8 s |
| 75% | about 1.1 s |
| 90% | about 1.35 s |
| 100% | about 1.5 s |

**Generalization** (random mazes, double integrator conditioned on the occupancy grid; values printed in Figure 13). The mazes are drawn on an 11 × 11 grid whose outer ring is discarded. Complexity is set by the number of wall pieces and their length: (2, 2) for low, (4, 2) for medium and (6, 4) for high. Train and test mazes are always different.

![Figure 12. One maze of each complexity, with the same start (red, bottom left) and goal (blue, top right). Pink cells are walls. Left: low. Middle: medium. Right: high. The low-complexity maze has so few walls that the best path is close to a straight line, which is why a sampler trained only on such mazes learns to ignore walls. (From the paper.)](fig10.jpg)

Success rate at 500 samples:

| CVAE trained on | Test: low | Test: medium | Test: high |
|---|---|---|---|
| Nothing (uniform) | 0.53 | 0.26 | 0.07 |
| Low complexity | 1 | 0.8 | 0.48 |
| Medium complexity | 0.99 | 0.93 | 0.75 |
| High complexity | 0.93 | 0.87 | 0.8 |
| All three mixed | 0.99 | 0.82 | 0.64 |

Cost at 4,000 samples, divided by the cost with uniform sampling (lower is better):

| CVAE trained on | Test: low | Test: medium | Test: high |
|---|---|---|---|
| Nothing (uniform) | 1 | 1 | 1 |
| Low complexity | 0.81 | 0.85 | 0.94 |
| Medium complexity | 0.84 | 0.86 | 0.88 |
| High complexity | 0.92 | 0.90 | 0.88 |
| All three mixed | 0.81 | 0.85 | 0.87 |

**The remaining experiments.**

- **Spacecraft, in time** (Figure 6, read off the plot): uniform solves nothing for the first 0.15 s or so and its cost is still about 1.6 at 2 s. Both learned settings solve more than half the problems within the first few hundredths of a second, at a cost near 1.1.
- **Kinematic chain** (Figure 9, read off the plot): at about 300 samples the success rate is about 0.85 with learned samples and about 0.6 with uniform. Uniform's cost falls from about 2.3 to about 1.4 over 0.3 s; learned falls from about 1.5 to about 1.07.
- **Dependent samples.** At 100 samples with λ = 0.9, the success rate rises from 82% to 93%.
- **Three robots, iterative retraining** (Figures 14 and 15). Plans from uniform sampling are poor training data here, because a good joint plan needs samples that are not only in the right places but synchronized between the robots. Retraining on plans produced with the previous CVAE sharpens the distributions; the authors say this "dramatically improved sample complexity". Read off Figure 15: learned cost about 1.15 against about 1.57 for uniform at 5,000 samples, and success rate about 0.97 against about 0.9.
- **Two cars changing lanes, from human driving** (22 states). Shown only as pictures of the learned distribution; see Limitations.

How to read these numbers:

- **The gain is largest where uniform sampling struggles most.** In a simple geometric problem everyone finds a path and the learned sampler only finds a better one sooner. In 12 dimensions, or behind narrow gaps, uniform sampling needs thousands of samples before it solves anything.
- **λ = 0.5 is a compromise between three effects.** For cost, every λ of 25% or more does equally well. For success rate, 75% and above keep failing on a few problems where the learned distribution missed an important region. For run time, anything above 50% gets slow quickly: the samples sit close together, so every sample has many more neighbors to check. At 5,000 samples, 100% learned takes about 2.5 times as long as uniform.
- **Training data has to look like the test problems.** For success rate, training on the same maze complexity as the test is best in every column. The worst pairing is training on easy mazes and testing on hard ones (0.48). In easy mazes the best path is nearly straight, so the CVAE never learns to pay attention to the obstacles. Even so, every trained sampler beats uniform.
- **Mixing all complexities is not a free lunch.** "All three mixed" has the best or shared-best cost in every column but clearly lower success on hard mazes (0.64) than training on hard mazes only (0.8). The paper does not comment on this; it is our observation from the two grids.
- **Dependent samples help when samples are few.** The authors connect this to earlier work showing that low-dispersion sample sets mainly help to find solutions with fewer samples.
- **Samples and seconds are both reported.** Sample generation is inside the timings, so the time plots are a fair comparison of online cost. Training time is not.

## Limitations

- **Simulation only**, and no car-like system with a real steering function. The two-car lane change learned from human driving (22 states) is shown only as pictures of the distribution, because the authors had no boundary-value solver to plan with.
- **Conditioning on a map does not scale yet.** The authors say so: the occupancy grid grows with resolution and dimension, and they tested only small planar workspaces.
- **The learned sampler can be confidently wrong** (cutting corners, missing a region). The method does not detect this. It relies on the uniform share to recover.
- **The guarantee has a price.** It is stated for the (1 − λ)N uniform samples, so in the worst case you pay for N samples and get the assurance of half of them.
- **Hand-tuned knobs.** β is picked by eye, and λ is constant during planning. The authors suggest starting with mostly learned samples and shifting toward uniform, but do not test it.
- **Batch planners only in the experiments** (FMT\*, BIT\*, PRM\*). RRT\* is named as compatible but not evaluated.
- **Only one comparison with another biased sampler**, on the easiest problem. The harder problems are compared with uniform sampling only.
- **It needs a lot of good data** from the same kind of problem, and the generalization table shows what happens when the data is easier than the test.
- **Reproduction details are outside the paper.** Network sizes, the latent dimension and the training settings are only in the code, and the amount of training data is stated in two inconsistent ways.

## Questions you might have

**Q. Why a CVAE? Why not fit a Gaussian mixture to old solutions, or just store old paths?**
The paper cites both ideas as prior work. A mixture of Gaussians has a fixed, simple shape and, in the authors' words, "is restrictive and may not generalize as well". A path library has to recall and repair an old path for each new problem. The CVAE takes the whole problem description as input and produces a distribution shaped for that problem, in the full state space. The paper does not run either alternative as a baseline, so this is an argument, not a measurement.

**Q. If the network knows where the solution is, why not let it output the path?**
Because it is sometimes wrong in ways that matter. The authors note that learning "is capable of almost entirely solving some problems" but that the learned distributions cut corners and produce infeasible trajectories. Using the output only as samples means a collision checker and an optimal planner sit between the network and the robot. A wrong sample costs a few wasted collision checks, not a crash.

**Q. Why is the default 50% learned and not 90%?**
Three measurements on the spacecraft problem. Cost is the same for everything from 25% up. Success rate at large sample counts is slightly worse at 75% and above, because a few problems fall in regions the network missed and there are too few uniform samples to cover them. Run time grows quickly above 50%, because concentrated samples have many more neighbors each. 50% is the largest share that does well on all three.

**Q. Do the completeness and optimality guarantees really survive the bias?**
Yes, in the form the paper states: replace n in the original theorems by the number of uniform samples, (1 − λ)N. The learned samples are treated as extras that cannot hurt. What you give up is a constant factor: with λ = 0.5, the worst case behaves like a uniform planner with half as many samples. The paper gives this as a remark with pointers to the proofs in earlier papers, not as a new proof.

**Q. How is this different from Informed RRT\* or BIT\*?**
Those methods shrink the sampling region *after* a first solution is found, using the cost of that solution, and the region has a closed form only for geometric problems with Euclidean cost. The learned sampler focuses from the first sample and works with velocities and joint angles. The two are not rivals: Figure 3 runs BIT\* on top of learned samples.

**Q. What happens when the test map does not look like the training maps?**
In the maze study every trained sampler still beat uniform, but the margin depends on the mismatch. Trained on easy mazes and tested on hard ones, success at 500 samples is 0.48, against 0.8 when trained on hard ones. The uniform share is what keeps the planner complete in such cases; it does not make it fast.

**Q. What would I need to reproduce it?**
A planner that can solve many random instances of your problem (the authors generate plans on a GPU), on the order of a hundred thousand training states, a CVAE in any deep-learning framework, a β between 10⁻⁴ and 10⁻² tuned by looking at samples, and a few minutes of training. The architecture is in the released code, not in the paper.

## Practical lens

**Where it fits a parking stack.** This is the direct ancestor of learned trajectory-distribution parking planners: a network says where good trajectories lie, and a sampling-based planner samples there. It is also the learned counterpart of the biased sampling in Biased Target-tree\* with RRT\* (IV 2023). The division of labor is the part worth keeping. The network is allowed to be wrong, because the planner and the collision checker have the last word.

**What would break on a real car.**

- **State and steering.** Their samples are joined by straight lines or double-integrator steering. For parking, x is a pose (x, y, θ). The heading wraps around, so it should be encoded as (cos θ, sin θ), and samples have to be connected by continuous-curvature or Reeds–Shepp steering as in target-tree parking planners. A pose in the right place with the wrong heading is a useless sample.
- **Map conditioning.** An occupancy grid of a whole garage is far beyond what they tested (their mazes are 9 × 9 cells). A local grid around the car and the slot is more realistic.
- **Clumped samples cost time.** Their own λ study shows run time rising when samples are dense. On an onboard computer, measure planning time, not samples to solution.
- **Narrow spaces are where the network errs.** "Cutting corners" next to a pillar is exactly the failure they report.
- **Incremental planners.** The paper draws a batch of N samples up front. In an anytime RRT\* the natural equivalent is to draw each new sample from the CVAE with probability λ and uniformly otherwise (our reading; the paper does not test it).

**What you could try in a week.** Train a CVAE on poses from target-tree parking planner solutions in simulated parking scenes, conditioned on a local occupancy grid plus the start pose and the slot pose. Sweep λ over 0.25, 0.5, 0.75 and 0.9 and compare time to first solution, final cost and failures against uniform sampling and against a biased target-tree sampler. Then repeat their generalization test in parking terms: train on wide lots, test on tight ones, and report both grids, success at a small sample budget and cost at a large one.

**Paper opportunity.** The authors point at two things they did not do: a λ that changes during planning, and conditioning on the tree itself. An adaptive λ that goes down whenever learned samples stop producing new collision-free connections is small, testable, and keeps the completeness argument as long as a uniform share remains. Combined with bidirectional learning-based sampling, it would be a natural next paper.

**What a 2026 reader should take from it.** Three things have aged well. Keep a uniform share: the proof is one line, and it saves the cases where the network is wrong. Count the cost of λ in run time, not only in path quality. And check that the training data covers the hard cases, because a sampler trained on easy problems learns to ignore obstacles. Whatever generative model replaces the CVAE, all three points apply unchanged.

## Key terms

- **SBMP**: sampling-based motion planning (PRM\*, RRT\*, FMT\*, BIT\*); it explores the state space with samples and local connections.
- **CVAE**: conditional variational autoencoder; generates a sample x for a given condition y by decoding Gaussian noise z.
- **Latent z**: the small random vector the decoder turns into a sample.
- **Conditioning variable y**: the encoding of the planning problem (start, goal, obstacles) given to the network.
- **ELBO**: evidence lower bound; the trainable stand-in for the log-likelihood, made of a reconstruction term and a KL term.
- **β**: the weight on the KL term; here 10⁻⁴ to 10⁻², chosen per problem.
- **λ (learned sample fraction)**: the share of samples drawn from the CVAE; the rest are uniform.
- **Dispersion**: the radius of the largest empty ball among the samples; lower means better coverage.
