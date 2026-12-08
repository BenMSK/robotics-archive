> **TL;DR** This paper builds a stress test for LiDAR localization. A network learns to nudge the points of a scan, each by no more than a chosen bound, so that ICP's pose estimate becomes as wrong as possible. Run over a whole route before deployment, it colours the map by "how bad could ICP get here if the measurements were corrupted". On 32 km of the Boreas driving dataset the learned perturbation causes a larger error than two hand-made perturbations in more than 88% of cases (1.86 m against 1.31 m mean error with a 1 m bound), and it flags open areas with few landmarks as the dangerous places.

| At a glance | |
|---|---|
| **Task** | Estimate, for every place on a map, the worst pose error ICP could make if the LiDAR scan were corrupted by up to λ metres per point |
| **Input → output** | A LiDAR scan (N points) → a perturbed scan of the same N points; ICP on it gives the worst-case pose error for that place |
| **Core idea** | Train a PointNet++-style generator through a differentiable ICP: one loss rewards a large pose error, another penalises moving any point further than λ |
| **Tested on** | ShapeNetCore objects (to look at the learned perturbations) and the Boreas driving dataset (four repeat sequences, about 32 km, bounds of 1–5 m) |
| **Headline result** | Mean translation error 1.86 m at λ = 1 m, against 1.31 m (shift along normals) and 1.16 m (uniform shift); larger than the baselines in at least 88% of scans |
| **Code** | Not stated in the paper. It builds on the public dICP library and a public PointNet++ implementation |

## Why this paper

A car localizes in a garage or on a campus road by matching the current LiDAR scan against a map with ICP. On a normal day that works to within centimetres. Then a delivery truck stops next to the car and hides the wall that ICP was relying on, or a row of parked cars has changed since the map was made. ICP does not report "I cannot see the wall". It quietly matches the truck to something in the map and returns a wrong pose.

The practical question is not "does ICP ever fail?" but "**where** on my map would a corrupted scan hurt the most?". If we knew that before driving, we could route around those places, slow down there, or trust odometry more there.

This paper answers that question by brute intelligence instead of by collecting rare failure data: it trains an adversary whose only job is to find the most damaging small change to each scan. For the reader it is also a clear example of how to put a classical iterative algorithm (ICP) inside a learning loop, and of how to think about localization safety as a property of a *place*.

One point of framing. The word "attack" is used in the machine-learning sense: an optimisation that searches for worst-case inputs. The perturbation is applied to stored scans on a computer. The paper is an analysis tool for people who build and certify maps, not a description of how to interfere with a real sensor.

## Before you read

- **ICP and point-to-plane ICP.** Iterative Closest Point aligns a scan to a map by repeating two steps: match each scan point to its nearest map point, then move the scan to shrink the distances between the matched pairs. In the *point-to-plane* variant, used here, only the distance along the map surface's normal counts, so a point may slide along a wall for free. The matching is redone at every iteration, which makes the whole algorithm nonlinear and hard to analyse on paper.
- **Robust filters inside ICP.** Real ICP does not trust every pair. A *maximum distance filter* drops pairs that are further apart than d_max. A *Cauchy robust kernel* gives pairs with large residuals a small weight. Both mean that moving a point very far is pointless for an adversary: the point is simply ignored.
- **Pose error as a 6-vector.** The difference between the estimated and the true pose is written as six numbers: three translations (ρ) and three rotations (φ). For a car, the x and y translations (longitudinal and lateral) and the heading matter most.
- **Adversarial attack and generator.** An adversarial attack searches for a small change to an input that makes an algorithm's output as wrong as possible. It can be done by optimising each input separately, or by training a *generator* network that outputs the perturbed input in one forward pass. This paper trains a generator.
- **Differentiable ICP.** To train the generator by gradient descent, the gradient of the pose error with respect to every scan point is needed. dICP, a library from the same lab, implements ICP so that gradients flow backwards through all its iterations.
- **Teach and Repeat, Boreas.** Boreas is a driving dataset recorded by driving one route in Toronto repeatedly over a year, in all weather. In Teach and Repeat, one pass ("teach") builds the map and later passes ("repeat") are localized against it. Each pair of a live scan and its map section is one localization problem.

## The problem

How do you find out how robust ICP is to corrupted measurements? The paper lists the existing answers and what each one lacks.

| Approach | How it works | Where it falls short |
|---|---|---|
| Adverse-weather datasets (Boreas, CADC) | Run ICP on real snow and rain | ICP turned out to be surprisingly robust to moderate and even heavy precipitation. The events that break it (snow gusts, view obstruction) are too rare in the data to quantify |
| Simulated occlusion (Endo et al.) | Hide parts of the scene in simulation | Tests specific, hand-modelled conditions and reports averages, not the worst case |
| Degeneracy / localizability detection | Check whether the geometry constrains the pose | Describes a place under normal conditions. A place can be well constrained and still fail when measurements are corrupted |
| Closed-form worst case (Laconte et al., the authors' earlier work) | An analytic bound on the ICP error from a sector of corrupted points | Assumes a single ICP iteration, known matches and no robust filter |
| Targeted adversarial scan (Yoshida et al.) | Perturb the scan so ICP outputs a chosen wrong pose | Aims at a given pose, not at the largest error, so it cannot estimate a worst case |

Figure 1 shows the kind of event the paper has in mind.

![Figure 1. Two moments 0.3 s apart on a snowy road in Boreas. Left: camera images. Right: the LiDAR scans from above, with the ego vehicle as a red arrow and the region hidden by the truck in grey. In (a) the landmarks inside the green circle are visible. In (b) the truck has moved alongside and hides them; ICP may then match the truck to those landmarks. (From the paper.)](fig1.jpg)

In Figure 1(a) the scan still contains a long wall and a cluster of objects on the left (green circle). 0.3 s later, in (b), a passing truck covers exactly that sector. The structure that pinned the car's position has been replaced by the flat side of a truck. Nothing about the map changed, and the place is not degenerate in the usual sense. It is *vulnerable*.

Modelling trucks, snow gusts and sensor faults one by one is hopeless. So the paper, following the earlier analytic work, abstracts all of them into one thing: **each measured point may be displaced by up to λ**. Then it asks for the worst displacement pattern.

## Key idea

Train a network to be the worst possible corruption, within a budget.

1. **A generator proposes a perturbed scan.** It takes the scan X and outputs X_adv with the same number of points, each moved a little.
2. **ICP is run on the perturbed scan**, inside the training loop, with its usual robust filters.
3. **Two losses pull in opposite directions.** The adversarial loss is the negative pose error, so lowering it raises the error. The reconstruction loss is zero as long as every point moved less than λ and grows quadratically beyond that.
4. **After training, the generator is a probe.** Feed it every scan of a route, run ICP on the output, and read off the pose error. That number is the estimated worst case for that place.

**An analogy.** A structural engineer does not wait for an earthquake to learn which wall of a building is weak. She pushes on each wall with the same fixed force and measures how far it moves. A wall that barely moves is fine; a wall that swings is flagged. Here the "fixed force" is the bound λ, the "push" is the learned perturbation, and the "movement" is ICP's pose error. A hand-made push (shift everything sideways) uses the same force but not where it hurts most; the learned adversary looks for the weakest direction of each place.

| | Earlier ways to assess ICP | This paper |
|---|---|---|
| What is measured | Error under specific recorded or simulated conditions | The largest error found under any perturbation up to λ |
| ICP model | Real ICP on rare data, or a simplified one-step ICP in closed form | Real multi-iteration point-to-plane ICP, matches recomputed each iteration, robust filters on |
| When | After failures have been observed | Offline, before deployment, from existing scans |
| Output | A statistic over a dataset | A per-place number, drawn as a map |

## How it works

```flow
1. Build localization pairs | Take a scan and its map, align them with ground truth, then apply a small random offset that ICP must recover.
2. Generate the perturbation | A PointNet++ encoder and a small decoder turn the scan X into X_adv with the same number of points.
3. Run differentiable ICP | Point-to-plane ICP with a Cauchy kernel and a distance filter aligns X_adv to the map and returns a pose.
4. Score with two losses | L_adv is minus the weighted pose error; L_rec penalises points that moved further than λ.
5. Train the generator | Pretrain it to copy its input, then backpropagate both losses through ICP.
6. Draw the risk map | Run the trained generator on every scan of a route and colour each place by the pose error it induces.
```

### Step 1: Build localization pairs

Every training and test sample is a pair (scan, map) with a known true pose.

- **ShapeNetCore** (simple 3D objects, used to *see* what the network learns). The full object cloud is the map; 2,048 randomly sampled points are the scan. Objects are normalised to fit inside a unit circle, so distances are unitless. Gaussian noise with standard deviation 0.025 is added to the scan so that it does not align perfectly. Then a random transform is applied: a translation between −0.08 and 0.08 along x and y, and a rotation between −10° and 10° about z. This transform is the ground truth that ICP should recover.
- **Boreas** (real driving). Localization pairs come from Teach and Repeat. The live scan is first aligned to its submap with the ground-truth pose from the satellite navigation system. Then a random transform is applied: translations between −0.3 and 0.3 m along x, y and z, and rotations between −10° and 10° about x, y and z.

The offsets are kept small on purpose, so that ICP can start from "no motion" (the identity) as its initial guess and still converge on a clean scan. Any large error afterwards is caused by the perturbation and not by a bad starting point.

### Step 2: Generate the perturbation

The generator G has an encoder and a decoder (Figure 2).

![Figure 2. The pipeline, identical in training and testing. The original cloud X (left) goes through four set-abstraction modules (blue) that produce features F1–F4 at coarser and coarser resolutions. Three feature-propagation blocks (purple) bring F2–F4 back to all N points. Everything is concatenated with X (orange, 259 channels per point) and four convolutions (green) output the adversarial cloud X_adv. X_adv goes into ICP for the adversarial loss, and is compared with X for the reconstruction loss. (From the paper.)](fig2.jpg)

**Encoder.** Four PointNet++ *set-abstraction* modules in a row. One such module picks a subset of the points by farthest-point sampling (repeatedly taking the point furthest from those already chosen, which spreads the subset evenly) and gives each chosen point a feature that summarises its neighbours. Stacking four of them yields features at four scales:

| Feature | Points | Channels | What it sees |
|---|---|---|---|
| F1 | N | 64 | The immediate neighbourhood of each point |
| F2 | N / a | 128 | Small structures |
| F3 | N / b | 256 | Larger structures |
| F4 | N / c | 512 | The layout of the whole scan |

The divisors (a, b, c) are (2, 4, 8) on ShapeNetCore and (3, 12, 48) on Boreas. With the 10,000-point Boreas input that is about 3,333, 833 and 208 points at the three coarser levels.

Why several scales? To hurt ICP, the network must know both what a point is locally (part of a wall, with a certain normal) and what the scene looks like globally (which direction is weakly constrained). The coarse features carry the second kind of information.

**Decoder.** The coarse features exist only at a few points, so they are interpolated back: for every original point, the features of its k nearest coarse points are averaged with weights inversely proportional to distance, then passed through layers that compress them to 64 channels. The three interpolated features, F1 and the raw coordinates X are concatenated (64 × 4 + 3 = 259 numbers per point) and four 1D convolutions reduce this to 256, 128, 64 and finally 3 channels: the new coordinates of each point.

The output has exactly N points in the same order as the input, so point i of X_adv is "where point i was moved to". No points are added or removed. The architecture is inspired by LG-GAN, a generative attack on point-cloud classifiers; the paper cites the finding that generative attacks are much faster than gradient-based ones while keeping good attack performance.

### Step 3: Run differentiable ICP

X_adv is handed to ICP, which aligns it to the map and returns an estimated transform T̂. The pose error is defined by Equation (1):

```
ξ = [ρ ; φ] = log( T̂ · T⁻¹ )∨
```

`T` is the true transform from scan to map, `T̂` the estimated one. `T̂ · T⁻¹` is the leftover transform between them: it would be the identity if ICP were perfect. `log(·)∨` turns that 4×4 matrix into a vector of six numbers. `ρ` (three numbers) is the translation part of the error, `φ` (three numbers) the rotation part. In words: ξ says how far and in which direction the estimated pose is from the true one.

The ICP being tested is a realistic one:

| Setting | ShapeNetCore | Boreas |
|---|---|---|
| Variant | Point-to-plane | Point-to-plane |
| Cauchy kernel parameter | 0.15 | 1 m |
| Maximum match distance d_max | 0.3 | 5 m |
| Max iterations while training | 25 | 25 |
| Max iterations while testing | 150 | 100 |
| Convergence tolerance | 10⁻⁴ | 10⁻⁴ |

Training caps ICP at 25 iterations to save time; testing lets it run to convergence. Test samples where ICP does not converge are dropped. Only single-frame ICP is attacked, not a full localization pipeline with odometry; the authors leave that for future work.

### Step 4: Score with two losses

The total loss is Equation (2):

```
L = α · L_adv + β · L_rec          with α = 1, β = 10
```

**The adversarial loss** (Equation 3) is the negative size of the pose error, with a weight on each of its six components:

```
L_adv = − ‖ (w₁, w₂, w₃) ⊙ ρ ‖  −  ‖ (w₄, w₅, w₆) ⊙ φ ‖
```

`⊙` multiplies element by element, and `‖·‖` is the Euclidean length. In words: pick which components of the error you care about, measure how large they are, and put a minus sign in front, so that *minimising* the loss *maximises* that error. Translation and rotation are kept in separate terms because they have different units and scales.

The weights are the user's question to the tool. Three settings are studied: "θ-only" (w₆ = 1, others 0: how much heading error is possible?), "x-only" (w₁ = 1) and "x–y" (w₁ = w₂ = 1: how much planar position error?). A small example: if ICP's error is ρ = (1.2, 1.4, 0.3) m and the weights are x–y, the loss is −√(1.2² + 1.4²) = −1.84. The 0.3 m of vertical error is ignored.

**The reconstruction loss** (Equations 4 and 5) keeps the perturbation within budget:

```
L_rec = (1/N) · Σᵢ S( ‖xᵢ − x_adv,ᵢ‖ )²        S(z) = z − λ  if z > λ,  else 0
```

`‖xᵢ − x_adv,ᵢ‖` is how far point i was moved. `S` is the SoftShrinkage function; since a distance is never negative, only its upper branch matters here. In words: moving a point by less than λ is free, and moving it further costs the square of the excess.

With λ = 1 m: a point moved 0.8 m costs 0; a point moved 1.5 m costs 0.5² = 0.25; a point moved 3 m costs 2² = 4. These are averaged over all points and multiplied by β = 10.

Why is this term needed? The paper gives two reasons. First, ICP's own filters already make extreme perturbations useless, but that alone does not define a meaningful budget. Second, real events only displace measurements by a limited amount, and the user wants the answer to "what is the worst that up to λ metres of corruption can do?". λ is that knob.

Note that this is a penalty, not a hard clamp: a point *can* exceed λ if the gain in pose error outweighs the cost. The paper does not report how far points actually moved.

### Step 5: Train the generator

Training has two phases.

1. **Pretraining as a copier.** With α = 0 and β = 1 the generator is only asked to reproduce its input. Without this, the paper says, the first outputs are so unlike the map that ICP gives no useful gradient.
2. **Adversarial training.** With α = 1 and β = 10, each batch is perturbed, aligned by ICP, scored, and the gradient is propagated back through ICP's iterations into the generator.

| Setting | ShapeNetCore | Boreas |
|---|---|---|
| Training samples | about 8,900 | 20,000, from two repeat sequences of one teach sequence |
| Points per scan | 2,048 | 10,000 |
| Batch size | 32 | 6 |
| Pretraining | 50 epochs | 3 epochs |
| Optimiser | AdamW, learning rate 10⁻⁴, reduced by 30% every 7 epochs | AdamW, learning rate 10⁻⁴, reduced by 30% every 5 epochs |
| Training length | not stated | 8–10 epochs, about 34 hours on an NVIDIA Tesla V100 (32 GB) |

On Boreas the weights are x–y (w₁ = w₂ = 1), so every Boreas result is a planar translation error. The bound λ sits inside the training loss; our reading is that a separate model is trained for each bound, which the paper does not state explicitly.

### Step 6: Draw the risk map

At test time the pipeline is the same without the weight update: scan in, X_adv out, ICP, pose error. It takes 1.67 s per scan on the same GPU. The authors point out that this is an offline tool, so neither the training time nor the inference time limits its use.

Do this for every scan along a route, and colour the route by the induced error. Places where the error exceeds your tolerance are the ones to avoid or to treat with care.

## Worked example

**Part 1. Why the same budget hurts some places more.** Toy numbers for illustration, not from the paper. This is our own back-of-the-envelope model: one linear step of point-to-plane ICP, translation only, seen from above.

In point-to-plane ICP each matched point constrains the pose only along its map normal n. If a scan point is displaced by at most λ, its residual changes by at most λ. ICP then moves the pose t until n · t absorbs that change for as many points as possible.

*Place A, a tight street.* Half the points lie on walls facing x (normal (1, 0)), half on walls facing y (normal (0, 1)). Push every point by λ along its own normal. ICP has to move the pose by λ along x and by λ along y to cancel it, so the pose error is √2 · λ. With λ = 1 m that is 1.41 m.

*Place B, an open area.* The only structures are two long fences that are almost parallel, with normals tilted ±10° from the y axis: n₁ = (0.17, 0.98) and n₂ = (−0.17, 0.98). Push the points of fence 1 by +λ along n₁ and those of fence 2 by −λ along n₂. Now ICP needs 0.17 tₓ + 0.98 t_y = λ and −0.17 tₓ + 0.98 t_y = −λ. The solution is t_y = 0 and tₓ = λ / 0.17 ≈ 5.8 λ. A 1 m push produces a 5.8 m slide along the fences in this linear model.

| | Place A (tight street) | Place B (open, near-parallel fences) |
|---|---|---|
| Shift everything by λ in one direction | error = λ = 1 m | error = λ = 1 m |
| Push along normals, signs chosen well | 1.41 m | 5.8 m |

Two lessons. A uniform shift cannot tell the two places apart: it always moves the pose by exactly λ. A perturbation that pushes *against the geometry* reveals that place B is far more fragile. In real ICP the 5.8 m would be cut down by the distance filter, the robust kernel and re-matching, which is exactly why the paper learns the perturbation through the real ICP instead of using such a formula. Still, the toy lines up with the paper's numbers at λ = 1 m: 1.16 m for the uniform shift, 1.31 m for the normal shift, 1.86 m on average for the learned one, and a map that ranges from about 1.2 m to more than 3 m.

**Part 2. One Boreas scan from the paper.** Figure 7 of the paper (below) shows what the trained generator does to a real scan.

![Figure 7. One Boreas scan seen from above. Black: the original points. Coloured: the same points after the learned perturbation, where the colour is the direction in which each point was moved. Almost everything is red, orange or pink, that is, moved in roughly the same direction (around ±180° on the colour bar). Inside the grey ellipse, straight wall segments are shifted so that they still form connected lines. (From the paper.)](fig8.jpg)

| Stage | What happens to this scan |
|---|---|
| Input | 10,000 points: ground rings near the car, a curved structure on the left, straight walls on the lower right |
| Encoder | Features at 10,000, about 3,333, 833 and 208 points describe local surfaces and the overall layout |
| Decoder | Each point gets new coordinates. The colours in Figure 7 show the result: most points are displaced in roughly the same direction, with local variations (orange against pink) |
| A detail | In the grey ellipse the straight walls are moved as whole pieces, so they stay straight and connected. A wall that stays a wall still produces confident point-to-plane matches; scattered points would be down-weighted by the Cauchy kernel (our reading) |
| ICP | Up to 100 iterations of point-to-plane ICP align the perturbed scan to the map |
| Output | The planar translation error of that alignment is this place's worst-case estimate, one dot of colour on the route map |

So the learned corruption on driving data is not random noise. It looks like the scene has been coherently displaced, with the fine structure arranged so that ICP's filters accept it.

## Results

**Setup.** On ShapeNetCore the question is qualitative: what do the perturbations look like for different loss weights? On Boreas the learned perturbation is compared with two heuristics under the same bound λ. **Uniform translation** shifts the whole scan by λ in a random direction in the x–y plane. **Normal translation** moves each point by λ along its normal projected onto the x–y plane, a pattern the authors' earlier work showed to be effective against point-to-plane ICP. The metric is the translation pose error that ICP makes on the perturbed scan (here, larger means a stronger stress test), and the share of scans on which the learned perturbation causes a larger error than the alternative.

**ShapeNetCore: the weights decide the kind of error.** Numbers are printed in the corners of each panel of Figures 3 and 6: the heading error (top) and the norm of the x and y errors (bottom, unitless).

| Object | Ours θ-only | Ours x-only | Ours x–y | Normal | Uniform |
|---|---|---|---|---|---|
| Bus | 38.78° / 0.16 | 2.34° / 0.33 | 0.85° / 0.33 | 2.53° / 0.20 | 0.04° / 0.29 |
| Motorbike | 43.46° / 0.16 | 3.72° / 0.31 | 2.27° / 0.35 | 5.83° / 0.25 | 0.12° / 0.29 |
| Car | 37.97° / 0.05 | 1.83° / 0.37 | −0.65° / 0.33 | −5.48° / 0.27 | 0.14° / 0.29 |
| Bench | 36.39° / 0.12 | 3.26° / 0.31 | 0.96° / 0.38 | 1.47° / 0.26 | −0.18° / 0.29 |
| Table | 43.72° / 0.18 | 6.88° / 0.33 | 3.59° / 0.36 | −3.99° / 0.29 | 0.26° / 0.27 |
| Chair | 32.35° / 0.12 | 1.73° / 0.30 | 0.34° / 0.39 | 3.02° / 0.29 | 0.07° / 0.27 |

![Figure 3, left half. Bus (top) and motorbike (bottom). First column: the original scans. Second column: the model trained for heading error bends each object, moving its left part one way (blue) and its right part the other way (yellow), and ICP ends about 39° and 43° off. Third column: the model trained for x error moves all points to the left (red and pink). (From the paper.)](fig3.jpg)

![Figure 3, right half. Same objects. First column: the model trained for x and y error moves points up and to the left (magenta). Second column: the normal-translation baseline moves each point along its own normal, which tears the shape into layers. Third column: the uniform baseline moves everything in one direction (one colour). The colour bar gives the direction of each point's displacement. (From the paper.)](fig4.jpg)

![Figure 6. The same comparison for four more objects (car, bench, table, chair), from the appendix. The pattern repeats: the heading model twists the shape and causes errors of 32–44°, the x and x–y models slide it, the baselines cause smaller or differently distributed errors. The first column shows that clean scans give almost no error (at most 0.26° and 0.01). (From the paper.)](fig7.jpg)

**Boreas: mean translation error in metres (mean ± standard deviation), Table I of the paper.**

| Bound λ | Clean scan | Uniform | Normal | **Learned (ours)** |
|---|---|---|---|---|
| 1 m | 0.07 ± 0.21 | 1.16 ± 0.16 | 1.31 ± 0.20 | **1.86 ± 0.48** |
| 2 m | 0.07 ± 0.21 | 2.17 ± 0.14 | 2.50 ± 0.32 | **3.21 ± 0.63** |
| 3 m | 0.07 ± 0.21 | 3.14 ± 0.18 | 3.57 ± 0.56 | **4.47 ± 0.79** |
| 4 m | 0.07 ± 0.21 | 4.12 ± 0.29 | 4.49 ± 0.91 | **5.49 ± 0.89** |
| 5 m | 0.07 ± 0.21 | 5.07 ± 0.48 | 5.21 ± 1.29 | **6.48 ± 1.00** |

**Boreas: share of scans where the learned perturbation causes the larger error.**

| Bound λ | vs clean scan | vs Uniform | vs Normal |
|---|---|---|---|
| 1 m | 99.72% | 99.13% | 98.17% |
| 2 m | 99.85% | 98.98% | 96.65% |
| 3 m | 99.91% | 98.48% | 94.58% |
| 4 m | 99.94% | 97.43% | 90.07% |
| 5 m | 99.96% | 96.98% | 88.28% |

**The risk map.** With λ = 1 m, the generator is run on three repeat sequences of the same route recorded in different weather, and the errors are averaged per place.

![Figure 4. The Boreas route coloured by the estimated worst-case translation error at λ = 1 m (blue about 1.2–1.5 m, dark red 3 m or more; values are capped at 3 m). Boxes a, b, d and e are the red, dangerous stretches; box c is a blue, resilient one. (From the paper.)](fig5.jpg)

**Against the closed-form method.** On one sequence the learned estimate is compared with the authors' earlier analytic method (extended to perturb the whole cloud), both at λ = 1 m.

![Figure 5. Left: the route coloured by the difference "learned estimate minus closed-form estimate". White means they agree, purple means the learned method finds a larger error, orange that the closed-form one does. Right: the distribution of the differences as a violin plot; most of the mass is near 0, with a long thin tail upward to more than 2 m and a shorter one down to about −1 m. (From the paper.)](fig6.jpg)

How to read these numbers:

- **The learned perturbation wins by a wide margin at small bounds.** At λ = 1 m it produces 1.86 m of error, 42% more than the normal shift and 60% more than the uniform shift (our arithmetic from Table I).
- **The margin shrinks as the bound grows.** Against the normal shift the win rate falls from 98.17% to 88.28%, and the error per metre of budget falls from 1.86 to about 1.30. The "88%" in the abstract is this weakest case, λ = 5 m against the normal shift. Our reading: at 5 m the perturbation reaches ICP's 5 m match-distance filter, so there is less room for clever patterns.
- **The error is larger than the bound.** A uniform shift gives roughly λ plus a little. The learned one gives 1.3 to 1.9 times λ. See the first question below for why that is possible.
- **Clean ICP is good.** 0.07 m on unperturbed scans confirms that the large errors come from the perturbation, not from a weak ICP setup.
- **Dangerous places are open places.** In Figure 4, locations a, b, d and e are all next to open areas with few landmarks. Location c, a tight suburban street with many houses and trees, is resilient. The same labels come out for each of the three sequences despite different weather and road conditions, which the authors take as evidence that an offline analysis carries over to later drives on the same route. They also note that the earlier analytic work pinpointed very similar spots.
- **The two estimators complement each other.** In Figure 5 they agree in many places. Where they differ, the closed-form method gives higher errors in structured places (the paper's example: highways with adjacent buildings) and the learned method in unstructured ones, sometimes by a large margin. The authors' explanation is that the closed-form method's assumptions (one iteration, known matches) break down in unstructured scenes.
- **On ShapeNetCore the translation gain is modest.** The x and x–y models reach 0.30–0.39 against 0.27–0.29 for the uniform shift. The dramatic result there is heading: 32–44° from a model trained for rotation, when the true rotation was at most 10°.

## Limitations

- **Not physically realistic, by the authors' own account.** Nothing forces the perturbation to resemble a truck, snow or a sensor fault. Every one of the N points may be moved. The authors plan to add a discriminator to make perturbations resemble real events.
- **Only single-frame, point-to-plane ICP.** No odometry prior, no IMU, no filtering over time. A full pipeline would probably be harder to push around, and by how much is unknown.
- **The bound is soft.** L_rec penalises excess displacement but does not forbid it, and the paper does not report the actual displacement statistics. "Worst case under λ" should be read as "under a budget of about λ".
- **It is an estimate, not a certificate.** A learned adversary finds *an* error, which may be below the true maximum. Figure 5 shows places where the closed-form method finds a larger one. So a low value from this tool does not prove a place is safe.
- **Same route for training and testing.** Boreas is one route driven repeatedly; training uses two repeat sequences and testing four. How the generator transfers to a map it has never seen is not tested.
- **No link to real failures.** The paper shows that the flagged places are plausible (open areas) and agree with earlier work, but it does not check them against recorded ICP failures in actual bad weather.
- **Cost and missing details.** About 34 hours of training per model on a V100, apparently one model per bound. The value of λ used on ShapeNetCore is not given (the uniform baseline's error of 0.27–0.29 suggests about 0.3, our inference), and neither is the neighbour count k of the decoder.
- **Only translation is reported on Boreas.** Heading error, which matters a great deal for a car, is studied only on toy objects.

## Questions you might have

**Q. How can the pose error be larger than the perturbation bound?**
The paper reports it (1.86 m at λ = 1 m) but does not explain it. Our reading has three parts. First, geometry: as in the toy example, pushing differently oriented surfaces in well-chosen directions forces a pose shift larger than any single point's displacement, especially where the surfaces constrain the pose weakly. Second, ICP is iterative and re-matches points, so a perturbed scan can settle in a different local minimum. Third, the bound is a soft penalty, so some points may move further than λ.

**Q. Why train a network instead of optimising the perturbation for each scan directly?**
The paper follows earlier work on point-cloud attacks which found that generative approaches are much faster than gradient-based ones while keeping good attack performance. Processing one scan takes 1.67 s on average, so a whole route can be scored. A per-scan optimisation would need many ICP runs with gradients for every scan. The paper does not compare the two in strength, so it is possible that per-scan optimisation would find larger errors.

**Q. How is this different from degeneracy detection?**
Degeneracy and localizability methods ask whether the clean geometry of a place constrains the pose, for example in a tunnel. This paper asks what happens when the measurements themselves are wrong. The authors stress that a place can have enough geometric constraints and still suffer large errors under corruption. In practice the two are related (open areas come out as dangerous here too), but the question and the output, an error in metres for a given corruption budget, are different.

**Q. Is the number it gives really the maximum error?**
No. It is the largest error this trained network found, which is a lower estimate of the true worst case. The comparison with the closed-form method shows both under- and over-shooting relative to each other. The honest use is comparative: place d is much more fragile than place c under the same budget.

**Q. Does this tell me how to defend ICP?**
Only indirectly. The paper's defence is avoidance: know the fragile places before deployment and plan around them. It does not propose a more robust ICP. Still, the learned patterns are informative: the adversary keeps walls intact and displaces the scene coherently, which is the kind of corruption that outlier filters cannot catch because nothing looks like an outlier.

**Q. What would I need to run this on my own map?**
Scans with accurate poses against a map (for the ground truth), a differentiable ICP such as dICP configured like your real ICP, a PointNet++ implementation, and a GPU for a day or two per bound. The paper gives the hyperparameters listed above but no code link.

**Q. Why are perturbations restricted to the x–y plane in the baselines?**
Because the authors focus on lateral and longitudinal errors, which matter most for a ground vehicle; vertical error is less important for driving. The learned model on Boreas is trained with x–y weights for the same reason.

## Practical lens

**Where it fits a parking stack.** This is a map-audit tool, used once per map, before driving. For a parking garage or a campus loop where the car localizes with LiDAR against a prior map, it would give each stretch a number: the pose error to expect if scans are corrupted there, by parked cars that have changed, a van blocking a wall, or pedestrians. That number is a natural input to planning. A global route planner can prefer low-risk aisles, and a local planner can keep a wider margin where localization is fragile. It also complements degeneracy checks in a robust SLAM stack: degeneracy says "the geometry is weak", this says "the geometry is easy to fool".

**What would break on a real car.**

- **Scale of the bound.** The paper's smallest bound is 1 m and its errors are in metres. For parking the errors that matter are 10–20 cm. Whether the method gives a meaningful ranking at λ = 0.1 m is untested; clean ICP noise (0.07 ± 0.21 m here) is already in that range.
- **Ground truth indoors.** Training pairs are aligned with satellite-based ground truth. In a GNSS-denied garage one would have to use SLAM poses, which carry their own error.
- **Repetitive structure.** A garage has identical pillars every few metres. An adversary could exploit re-matching to the next pillar, which is a real failure mode in garages, but ICP's convergence check may then drop the sample ("ICP did not converge" samples are excluded), hiding exactly the interesting cases.
- **It tests ICP alone.** A real localization stack would also use wheel odometry or an IMU; a single-frame analysis overstates the risk.
- **Compute.** 34 hours per bound on a V100, and a retraining for a new site is probably needed, since transfer is untested.

**What you could try in a week.** Skip the network first. Implement the two baselines from the paper (uniform shift and shift along normals, with λ = 0.2 m and 0.5 m) on a real garage or campus map with the ICP settings used on the car, and draw the route coloured by the induced error. Add the toy conditioning measure from the worked example as a third colouring. Then compare all three with the places where the localization has actually jumped. If the cheap maps already match the real trouble spots, that is a useful tool by itself; if they do not, that is the argument for the learned adversary.

**Paper opportunity.** Two directions. (1) *Realistic adversaries for garages*: restrict the corruption to what can physically happen, such as an occluded sector (a parked van) or a set of map objects that have moved (parked cars), and learn the worst such event. That addresses the paper's main admitted gap in the garage setting. (2) *Localization-risk-aware parking planning*: feed a per-place worst-case error into a sampling-based planner as a cost or as extra clearance, and show fewer near-misses under injected localization faults. This connects sampling-based parking planning and robust SLAM.

## Key terms

- **ICP (iterative closest point)**: aligns a scan to a map by alternating nearest-neighbour matching and pose updates.
- **Point-to-plane ICP**: the variant that measures each residual along the map surface normal only.
- **Resilience**: here, how little the pose estimate degrades when the measurements are corrupted.
- **Perturbation bound λ**: the largest displacement a point may receive without penalty; the "budget" of the corruption.
- **Adversarial loss**: the negative weighted pose error; minimising it maximises the error.
- **Reconstruction loss / SoftShrinkage**: the penalty on displacements beyond λ; zero inside the bound, quadratic outside.
- **Set abstraction**: the PointNet++ building block that subsamples points and summarises each neighbourhood into a feature.
- **Teach and Repeat**: a framework in which one pass builds a map and later passes are localized against it.
