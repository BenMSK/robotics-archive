> **TL;DR** Eq-LIO keeps the FAST-LIO2 pipeline but swaps the Kalman filter inside it for an equivariant filter (EqF). The estimation error is written as one group "move" that ties together pose, velocity, IMU bias and the LiDAR-IMU extrinsic, so the filter always linearizes around the same fixed point instead of around its own drifting estimate. On a 5.1 km urban drive the end-point error is 28.7 m, against 53.7 m for FAST-LIO2 and 65.3 m for an invariant EKF, and it is the best of the three on 6 of 8 public sequences. The paper claims consistency and equal cost but reports no consistency metric and no run time.

| At a glance | |
|---|---|
| **Task** | LiDAR-inertial odometry with a filter that stays accurate and honest about its uncertainty under violent motion and poor initial parameters |
| **Input → output** | LiDAR scans (10 Hz) + IMU (100 Hz) → pose, velocity, IMU biases, LiDAR-IMU extrinsic, gravity direction, and a map |
| **Core idea** | Run the filter on the symmetry group (SE₂(3) ⋉ se₂(3)) × SE(3), which includes bias and extrinsic, so the error is linearized at a fixed origin |
| **Tested on** | LiLi-OM (3 sequences), R3LIVE (5 sequences), a handheld indoor run, a 5,132 m urban drive in Wuhan |
| **Headline result** | End-point error 28.713 m vs 53.668 m (FAST-LIO2) and 65.309 m (IEKF) on the urban drive |
| **Code** | Released: github.com/Eliaul/Eq-LIO |

## Why this paper

FAST-LIO2 is the workhorse of filter-based LiDAR-inertial odometry. It is fast, it runs on a small computer, and most of us have used it. At its core sits an extended Kalman filter (in its iterated, error-state form). That filter has a known weakness: it linearizes the nonlinear motion and measurement models around its current estimate. When the estimate is wrong, the linearization is wrong, and the filter becomes **overconfident**: its covariance says "I know this to 2 cm" while the true error is 20 cm.

Overconfidence is not a cosmetic problem. A filter that believes it is certain stops listening to new measurements. And everything built on the covariance, such as gating outliers, fusing another sensor, or detecting degeneracy, inherits the lie.

Over the last decade a line of work has attacked this with geometry instead of tuning: the invariant EKF, and more recently the equivariant filter. This paper is the first to put an equivariant filter into a LiDAR-inertial odometry system. It is a hard read because of the group theory. What you get from this post is the idea without the machinery: what an "error" is in these filters, why that choice fixes the linearization point, and what the experiments do and do not show.

## Before you read

- **Consistency.** A filter is consistent when its reported covariance matches the real spread of its errors. An inconsistent filter is almost always overconfident. The paper's own definition: "if the estimated error covariance reflects the true distribution of the errors, then the estimator is said to be consistent."
- **Why the EKF is inconsistent.** The EKF needs the Jacobian (slope) of the models. It evaluates that slope at its estimate, because it does not know the truth. Slopes evaluated at slightly different points do not fit together exactly, and the mismatch creates information out of nothing. The paper calls this "spurious information gain in unobservable directions".
- **Lie group, in three sentences.** A Lie group is a set of transformations, such as rotations or rigid motions, that you can compose and undo. Small transformations near "do nothing" (the identity) form a flat vector space called the Lie algebra, so a small rotation is just three numbers. The maps exp and log go from those numbers to a transformation and back.
- **SE₂(3), the "extended pose".** SE(3) is rotation plus position. SE₂(3) is rotation plus *two* vectors, here velocity and position, packed into one 5 × 5 matrix. It has 9 degrees of freedom and is the natural home for an IMU's navigation state.
- **Invariant EKF (IEKF).** Instead of the error "truth minus estimate", the IEKF uses a group error "truth composed with the inverse of the estimate". For IMU navigation without bias, the evolution of that error does not depend on where the estimate is, so the linearization is exact in the propagation step. The catch: real IMUs have bias, and adding bias as a plain vector breaks the property. The result is called an "imperfect" IEKF.
- **Point-to-plane residual.** As in FAST-LIO2, each LiDAR point is transformed into the world frame, a plane is fitted to its five nearest map points, and the distance from the point to that plane is the measurement to be driven to zero.

## The problem

Three filter designs, three ways of defining the error.

| Filter | How the error is defined | Where it falls short |
|---|---|---|
| EKF / iterated error-state KF (FAST-LIO2) | Each state component separately: a small rotation for attitude, plain subtraction for the rest | Jacobians depend on the estimate. The paper says such LIO is "susceptible to overconfidence issues" |
| Invariant EKF on SE₂(3) (Shi et al., SuIn-LIO) | Navigation state: group error. Bias: a plain vector in R⁶ bolted on | The bias "destroys the group affine property", so the exactness is lost exactly when bias matters |
| Equivariant filter (this paper) | One group error for navigation state, bias and extrinsic together | Needs a symmetry group that fits the whole system, and heavier mathematics |

The paper's complaint about the IEKF is specific. The theory by Barrau and Bonnabel "assumes that the IMU is bias-free". Practical systems append the bias anyway. Once the bias is a separate vector, a correction to the attitude does not automatically re-express the bias, although the bias is a quantity measured in the body frame whose meaning depends on that attitude.

The equivariant filter (EqF), developed by Mahony, van Goor and Hamel, generalizes the idea. The state does not have to *be* a group. It is enough that a group **acts** on the state space in a way that matches the dynamics. Fornasier et al. found such a group for an inertial navigation system with bias and a sensor extrinsic. This paper takes that group and builds an LIO system on it.

## Key idea

Describe the error as a **move**, not as a list of differences. Then always analyse that move near "no move at all".

**An analogy.** You are hanging a picture and it is slightly off. You could describe the error corner by corner: "the top-left corner is 3 cm too low, the top-right corner is 1 cm too high, …". Those numbers change if the picture is bigger or hangs elsewhere on the wall. Or you could say "rotate it 2° clockwise and lift it 1 cm". That second description is a move. It is the same sentence for any picture on any wall, and the instruction for a small correction always starts from the same place: "no move needed".

The filter's error is that move. Because a small move is always studied near the identity, the linearization point is fixed. The EKF, in contrast, linearizes at its current estimate, which is different at every step and is itself wrong.

Three ingredients make this work for LIO:

1. **A symmetry group that includes the bias.** The group is G = (SE₂(3) ⋉ se₂(3)) × SE(3). The first part moves the navigation state, the second shifts the bias, and the third moves the extrinsic. The symbol ⋉ (semi-direct product) means the parts are not independent: a move of the navigation state also re-expresses the bias.
2. **A filter that lives on the group.** The system's motion equations are "lifted" from the state space to the group, and the error is defined by group multiplication.
3. **Gravity on a sphere.** Gravity's magnitude is known, so only its direction is estimated, with two numbers instead of three.

| | FAST-LIO2 (iterated EKF) | Imperfect IEKF | Eq-LIO (EqF) |
|---|---|---|---|
| Navigation error | per component | group error on SE₂(3) | group error on G |
| Bias | plain vector | plain vector | coupled to the navigation state through ⋉ |
| LiDAR-IMU extrinsic | plain rotation + vector | not coupled | coupled through the group action |
| Linearization point | the current estimate | fixed only without bias | a fixed origin |

## How it works

```flow
1. Model the system | State = navigation (rotation, velocity, position) + bias + LiDAR-IMU extrinsic. A virtual "velocity bias" pads the bias to 9 numbers.
2. Find the symmetry | A group G acts on the state so that the dynamics look the same before and after the move.
3. Lift and define the error | Move the dynamics onto G. Error = true group element × inverse of the estimate, read in coordinates at a fixed origin.
4. Propagate with the IMU | At 100 Hz, integrate the estimate on G and propagate the 24 × 24 covariance with a state matrix F.
5. De-skew and match | At 10 Hz, undistort the scan and fit a plane to the five nearest map points of every LiDAR point.
6. Update, iterate | Use point-to-plane residuals with a 1 × 24 measurement row H. Repeat until converged. Gravity is corrected on the sphere S².
7. Update the map | Add the registered scan to the global map and output the odometry.
```

![Figure 1. The Eq-LIO pipeline. LiDAR at 10 Hz and IMU at 100 Hz enter on the left. Orange: IMU forward propagation and motion compensation of the scan. Blue: scan-to-map matching. Red: the equivariant filter estimator, the part this paper contributes. The diamond loops back to matching until the estimate has converged, then the map is updated. (From the paper.)](fig1.jpg)

Figure 1 looks almost exactly like FAST-LIO2. Only the red box is new. Everything difficult in the paper happens inside it.

### Step 1: Model the system

The physical model is the usual one for an IMU and a rigidly mounted LiDAR:

```
Ċ = C (ω − b_g)^          attitude
v̇ = C (a − b_a) + g        velocity
ṙ = v                      position
ḃ_g = 0,  ḃ_a = 0          biases are constant
Ċ_b = 0,  l̇_b = 0          the extrinsic is constant
```

C, v and r are the attitude, velocity and position of the IMU in the world frame (the IMU frame at the start). ω and a are the gyroscope and accelerometer readings, b_g and b_a their biases, g is gravity, and (C_b, l_b) is the rotation and offset of the LiDAR relative to the IMU. The hat ^ turns a 3-vector into the matrix that performs a cross product. In words: rotate by the bias-corrected gyro reading, accelerate by the bias-corrected and rotated accelerometer reading plus gravity, and move with the velocity.

Now comes a trick taken from Fornasier et al. The navigation state (C, v, r) has 9 degrees of freedom, but the IMU drives only 6 of them, with 6 bias numbers. To make the bias fit the group, the paper adds a **virtual velocity input** μ with a **virtual velocity bias** b_μ:

```
ṙ = C (μ − b_μ) + v
```

There is no such sensor. μ is a padding term that makes the bias a 9-vector b = (b_g, b_a, b_μ), the same shape as a small move of the navigation state. The biases and the extrinsic also get virtual inputs τ (their rates of change), which are zero in the model and carry the noise.

The state is then written as three blocks:

```
ξ = (T, b, K)      T = (C, v, r) in SE₂(3),   b in R⁹,   K = (C_b, l_b) in SE(3)
```

That is 9 + 9 + 6 = 24 degrees of freedom. Gravity is not one of the blocks; it enters as an input and is handled separately in Step 6.

### Step 2: Find the symmetry

A group element is a triple X = (A, a, B): A is an extended pose in SE₂(3), a is a 9-vector, and B is a pose in SE(3). It acts on a state like this (the paper's equation 5):

```
φ(X, ξ) = ( T·A ,  Ad_{A⁻¹}(b − a) ,  Γ(A)⁻¹·K·B )
```

Read the three parts one by one.

- **T·A**: the navigation state is moved by A.
- **Ad_{A⁻¹}(b − a)**: the bias is shifted by a and then re-expressed with the adjoint Ad of the same A. The adjoint is the rule for rewriting a small motion in a different frame. This is the coupling: move the navigation state and the bias follows.
- **Γ(A)⁻¹·K·B**: Γ drops the velocity from A and keeps rotation and position. The extrinsic is moved by B, and the pose part of A is cancelled out in front.

That last cancellation has a neat consequence. The LiDAR's pose in the world is the IMU pose times the extrinsic, Γ(T)·K. Apply the action and you get Γ(T)·Γ(A)·Γ(A)⁻¹·K·B = Γ(T)·K·B. The A part vanishes: **the LiDAR's world pose is moved by B alone**. We will see in Step 6 that this makes the measurement Jacobian very sparse. (This is our derivation from equation 5; the paper states the resulting Jacobian without this explanation.)

The paper proves two properties. The action is **transitive and free**: from any state you can reach any other state with exactly one group element. So once an origin state ξ0 is fixed, states and group elements correspond one to one, and the filter can work with group elements. And the system is **equivariant** (Theorem 4.3): if you move the state by X and transform the inputs by a matching rule ψ, the dynamics you get are the moved version of the original dynamics. In everyday words, the equations of motion do not care where on the state space you stand, as long as you relabel the inputs consistently.

How the group multiplies is not printed in the main text. From the proof in the supplement it is (A₁, a₁, B₁)(A₂, a₂, B₂) = (A₁A₂, a₁ + Ad_{A₁}a₂, B₁B₂). The middle term is the semi-direct product: the second bias shift is twisted by the first navigation move before it is added.

### Step 3: Lift the dynamics and define the error

**Lift.** The filter needs to know how the group element X must move so that the state φ(X, ξ0) follows the real dynamics. That velocity on the group is given by a function Λ, the lift (Theorem 4.4). Its first part is

```
Λ₁ = (w − b) + Ad_{T⁻¹} g + T⁻¹ f(T)
```

where w = (ω, a, μ) is the IMU reading. In words: the bias-corrected IMU reading, plus gravity as seen from the body, plus the term that feeds velocity into position. The second part, Λ₂ = ad_b(Λ₁) − τ, tells the bias component how to move, and the third, Λ₃ = Ad_{K⁻¹}[Γ(Λ₁)] + τ_k, is the IMU's motion seen from the LiDAR through the extrinsic. The group element then evolves as Ẋ = X·Λ. The paper sums up the point of this: it "moves the estimation problem from the manifold to the Lie group, allowing the error to be defined via multiplication".

**Error.** Let X be the true group element and X̂ the estimate.

```
E = X · X̂⁻¹                       the move that takes the estimate to the truth
e = φ(E, ξ0)                       that move applied to the origin state
ε = log( … e … )  in R²⁴           the same thing as 24 small numbers
```

The origin is ξ0 = (identity, zero bias, identity). If the estimate is perfect, E is the identity, e is the origin and ε is zero. The filter's covariance P is the covariance of ε.

Because e always lives near ξ0, the linearization is always done there:

```
ε̇ ≈ F ε + B n
```

n is the sensor noise. For the origin above, the paper gives F in closed form (equation 9):

```
        nav    bias   extr
F = [  F_T     I      0    ]   nav
    [  0       F_b    0    ]   bias
    [  F_KT    F_Kb   F_K  ]   extr
```

Two things are worth seeing in this matrix.

- **F_T contains only the gravity vector and an identity block.** Attitude error turns into velocity error through gravity, and velocity error turns into position error. No estimated attitude and no accelerometer reading appear. In a standard EKF the same block contains the estimated rotation times the measured acceleration, which is exactly where a wrong estimate poisons the linearization.
- **The bias feeds the navigation error through a plain identity.** In a standard EKF this coupling is the estimated rotation matrix.

The estimate does still enter. F_b, F_KT and F_K contain Λ₁ evaluated at the origin with the "origin input" u0, which is the IMU reading transformed by the current estimate (w0 = Ad_Â w + f(Â) + â in the supplement). So "fixed linearization point" means the *state* at which the slope is taken never changes; the measured inputs are carried to that point.

### Step 4: Propagate with the IMU

Between scans, each IMU sample at 100 Hz does two things: it integrates the estimate X̂ on the group with the lifted dynamics, and it propagates P with F and the noise matrix B (24 × 18, derived in the supplement for IMU noise and bias noise). The paper gives the continuous-time matrices and no discretization details.

### Step 5: De-skew the scan and match it to the map

This step is FAST-LIO2's. The raw scan is undistorted ("de-skewed") with the IMU-predicted poses. Each point p_j is transformed into the world frame with the current estimate of the LiDAR's world pose. Its five nearest map points are found and a plane is fitted to them.

![Figure 2. The measurement model. Red dots: map points that define the nearest plane (grey). Blue dot: a scan point p_j transformed into the world frame. q_j is a point on the plane and u_j is the plane's normal. The measurement is the length of the dashed perpendicular. (From the paper.)](fig2.jpg)

The measurement, shown in Figure 2, is

```
h_j(ξ) = n_jᵀ · ( p_j^w − q_j )
```

n_j is the plane's unit normal (drawn as u_j in the figure and in the Jacobian), q_j is any point on the plane and p_j^w is the scan point in the world frame. In words: how far the point sits off its plane. It should be zero.

### Step 6: Update, iterate, and correct gravity

**The measurement row.** Linearizing h_j in the EqF coordinates gives z_j = H_j ε with

```
H_j = [ 0 (1×9) , 0 (1×9) , H_jK ]          H_jK = [ −u_jᵀ · (B̂ p_j^w)^ ,  u_jᵀ ]
```

Only the last six columns are non-zero. This is the cancellation from Step 2 at work: a LiDAR point's world position depends on the LiDAR's world pose, and in these coordinates that pose is moved by the third error block alone. B̂ is the third component of the estimated group element, and with the identity origin it is the estimated LiDAR pose in the world. The six numbers are the familiar point-to-plane Jacobian of a pose: the normal crossed with the point for rotation, and the normal itself for translation.

A small example. Take a wall with normal u = (1, 0, 0) and a point at (5, 2, 0) m in the world. The translation part of H_jK is (1, 0, 0): moving the LiDAR 1 cm along x changes the residual by 1 cm. The rotation part is −uᵀ(p)^ = (0, 0, −2): rotating by 0.01 rad about z changes the residual by −2 cm, because the point is 2 m off the axis in y and swings back toward the wall. Velocity and bias do not appear in the row at all. They are corrected through the correlations stored in P. (Toy numbers for illustration, not from the paper.)

**Iterate.** Figure 1 shows a "Converged?" loop: after an update the scan is re-matched and the update repeated, as in FAST-LIO2's iterated filter. The paper does not give the stopping rule or the number of iterations.

**Gravity on the sphere S².** Gravity has a known magnitude. Only its direction is uncertain, and a direction is a point on the unit sphere S², which has two degrees of freedom. Estimating three numbers would let the filter change the magnitude of gravity, which is wrong and gets confused with accelerometer bias.

![Figure 3. The gravity error on the sphere S². g_k is the current gravity direction and g_k+1 the corrected one. The grey patch is the tangent plane at g_k. The 2-vector x lives in that plane; its length is the angle θ between the two directions. The matrix B_g turns x into a 3D rotation vector (red arrow at the centre). (From the paper.)](fig3.jpg)

As Figure 3 shows, the correction is a 2-vector x in the plane tangent to the sphere at the current direction g_k = (x, y, z). A 3 × 2 matrix B_g, built from the components of g_k, turns it into a 3D rotation vector, and the direction is rotated by it:

```
g_{k+1} = exp( B_g · x ) · g_k
```

B_g preserves length (‖B_g x‖ = ‖x‖), so the length of x is the rotation angle. An example: if g_k = (0, 0, 1), then B_g = [[1, 0], [0, 1], [0, 0]], so x = (0.01, 0) means "rotate by 0.01 rad (0.57°) about the first axis", which tips the direction to about (0, −0.01, 1).

The reverse map, from two directions to a 2-vector, is printed as

```
ε_g = arccos( g_k · g_{k+1} ) · B_gᵀ ( g_k × g_{k+1} )
```

In words: the angle between the two directions, times the rotation axis expressed in the tangent plane. As printed, the cross product is not normalized, so its length is sin θ and the result is θ·sin θ instead of θ. We assume a unit axis is intended, as in the toolkit the paper cites for this construction.

The paper does not say how the 2D gravity error is combined with the 24D equivariant error. Its conclusion lists bringing gravity into the equivariant system as future work, so gravity currently sits outside the symmetry.

**A fairness device.** The supplement derives a matrix Σ that converts an EKF covariance P′ into the EqF covariance, P = Σ P′ Σᵀ. With it, all three filters in the experiments can start from the same initial uncertainty and "use the same tuning parameters".

### Step 7: Update the map

The registered scan is added to the global map, and pose and map are output at 10 Hz. The paper does not say which map structure is used.

## Worked example

**Part 1. Why a group error is a better error.** Toy numbers for illustration, not from the paper. Use a 2D robot. It starts at the origin and drives straight along x. Its heading estimate is wrong by 0.1 rad from the very start, and nothing else is wrong.

| Distance driven | True pose (x, y, heading) | Estimated pose | Per-component error (truth − estimate) | Group error E = X·X̂⁻¹ |
|---|---|---|---|---|
| 10 m | (10, 0, 0) | (9.95, 1.00, 0.1) | (0.05, −1.00, −0.1) | rotate by −0.1 rad, translate by (0, 0) |
| 20 m | (20, 0, 0) | (19.90, 2.00, 0.1) | (0.10, −2.00, −0.1) | rotate by −0.1 rad, translate by (0, 0) |

There is one mistake, a 0.1 rad heading offset. The per-component error does not show it that way. Its position part grows with the distance driven, and to predict that growth the filter needs a Jacobian that contains the current position and heading, which are the wrong ones. The group error says "rotate the whole estimate by −0.1 rad about the start" at 10 m, at 20 m and at any other distance. It does not change while the robot drives, so nothing has to be linearized to propagate it.

The check for the first row: X̂⁻¹, the move that undoes the estimate, is a rotation by −0.1 rad together with a shift of −10 m along x. Composing the true pose (no rotation, +10 m along x) with it leaves a rotation by −0.1 rad and a translation of −10 + 10 = 0.

That is the invariant-filter idea. The equivariant filter extends the same trick to the bias and the extrinsic through the Ad term in Step 2.

**Part 2. The urban drive from the paper.** A car in Wuhan carries a Velodyne VLP-32 and a MEMS IMU (ADIS-16470). The reference trajectory comes from a tactical-grade IMU with RTK/INS. The extrinsics are only "roughly pre-calibrated", and there are many moving vehicles.

![Figure 8. The outdoor drive, east (E) against north (N). The car starts at the bottom (0, 0), drives about 2.4 km north, makes a U-turn (right inset), comes back, and turns west (left inset, the end). Purple: reference. Red: Eq-LIO. Blue: FAST-LIO2. Green: IEKF. In both insets the red curve is the closest to the purple one. (From the paper.)](fig8.jpg)

| Stage (Figure 8) | What the three filters do |
|---|---|
| Long straight northbound, about 2.4 km | All three stay close to the reference at this scale |
| U-turn at the north end (right inset) | Read off the inset: the reference turns at about N = 2,410 m. Eq-LIO turns about 10 m short of it, FAST-LIO2 is shifted a few tens of metres west, and IEKF turns about 40 m short |
| Return and westward leg | The curves separate; all three fall short of the reference |
| End of the trajectory, 5,132 m (left inset) | Eq-LIO is 28.7 m from the reference, FAST-LIO2 53.7 m, IEKF 65.3 m (Table III) |

The largest error for all three is in the north direction, the main direction of travel. The estimated trajectories are too short. The paper reads this as Eq-LIO "accurately estimating the scale of trajectory" and as better consistency in the direction where wrong observations hurt most.

## Results

**Setup.** Three filters are compared in the same LIO pipeline: FAST-LIO2 (EKF-based), an IEKF-based LIO, and Eq-LIO. All use the same tuning parameters. Two public datasets have no dense ground truth, so the metric is a single number per sequence. On LiLi-OM it is the error of the start-to-end distance against a GNSS reference. On R3LIVE the sequences end where they start, and the metric is the gap between start and end ("end-to-end error").

**LiLi-OM, distance error (m)**

| Sequence | FAST-LIO2 | IEKF | Eq-LIO |
|---|---|---|---|
| Schloss-1 | 0.60 | 0.57 | **0.53** |
| Schloss-2 | 11.50 | 8.75 | **7.07** |
| Campus-1 | 0.97 | 0.78 | **0.46** |

**R3LIVE, end-to-end error (m)**

| Sequence | FAST-LIO2 | IEKF | Eq-LIO |
|---|---|---|---|
| hku_campus_00 | 0.17 | 0.07 | **0.06** |
| hkust_campus_00 | 3.10 | 3.59 | **2.26** |
| hkust_campus_01 | **0.13** | 1.51 | 0.19 |
| hkust_campus_02 | 0.04 | **0.03** | 0.09 |
| degenerate_00 | 8.25 | 6.23 | **6.02** |

**Outdoor drive in Wuhan, error at the end of 5,132 m**

| Method | East (m) | North (m) | Planar (m) |
|---|---|---|---|
| FAST-LIO2 | 14.309 | 51.725 | 53.668 |
| IEKF | 25.079 | 60.302 | 65.309 |
| **Eq-LIO** | **13.899** | **25.124** | **28.713** |

![Figure 4. Estimated gyroscope bias on the three axes in LiLi-OM Schloss-1 over 640 s. Red: Eq-LIO. Green: IEKF. Blue: FAST-LIO2, hidden under the green curve. All start high and settle near zero. The red curve gets there within the first few seconds; the other two take several tens of seconds. (From the paper.)](fig4.jpg)

![Figure 5. Estimated velocity on the three axes in R3LIVE hkust_campus_01, with a zoom on 280–330 s. In the zoom, FAST-LIO2 (blue) shows a jump in Y and Z near 290 s and IEKF (green) a bump in Z near 317 s. Eq-LIO (red) passes through both shaded intervals smoothly. (From the paper.)](fig5.jpg)

How to read these numbers:

- **Best on 6 of 8 public sequences**, all three of LiLi-OM and three of five on R3LIVE. On hkust_campus_01 FAST-LIO2 is slightly better (0.13 vs 0.19 m), and on hkust_campus_02 Eq-LIO is the worst of the three (0.09 m against 0.04 and 0.03).
- **On easy sequences the gaps are centimetres.** 0.60 → 0.53 m on Schloss-1 is real but small. The larger gains are on the harder runs: Schloss-2 (11.50 → 7.07 m), Campus-1 (0.97 → 0.46 m) and the urban drive.
- **The urban drive is the strongest result.** As a fraction of the 5,132 m path, the end error is about 0.56% for Eq-LIO, 1.05% for FAST-LIO2 and 1.27% for IEKF (our division).
- **The IEKF is not reliably better than the EKF.** It is worse than FAST-LIO2 on hkust_campus_00, hkust_campus_01 and on the urban drive. That fits the paper's argument that an invariant filter with a bolted-on bias has lost its guarantee, though the paper does not analyse these cases.
- **Bias convergence (Figure 4).** Eq-LIO's gyro bias estimate settles in a few seconds, the others in roughly 50–100 s (read off the plot). The paper calls this the filter's ability "to converge quickly". It does not say how the initial bias, which starts as high as about 0.09 rad/s in the plot, was set.
- **Jumps (Figure 5).** The paper explains FAST-LIO2's good loop error on hkust_campus_01 by saying its scan-to-map matching "improves loop accuracy but also introduces the risk of matching errors", visible as velocity jumps. Eq-LIO uses scan-to-map matching too (Figure 1), so the difference must come from the filter, not from the matching strategy. That is our reading.

**The handheld indoor test.** A person holds a Livox Avia (10 Hz LiDAR, 100 Hz built-in IMU) and runs irregularly around a room for about 50 s. There is no ground truth; the evidence is the sharpness of the map.

![Figure 6. Estimated roll, pitch and yaw in the indoor run. Roll and pitch swing by about ±10° and the yaw wraps through ±180° several times in 50 s. FAST-LIO2 (blue) shows a spike near 14 s that the other two do not. (From the paper.)](fig6.jpg)

![Figure 7. Maps of the same room from the indoor run. (a) Eq-LIO and (b) IEKF give one room outline (drawn in red); the circled top-right corner is sharper in (a). (c) FAST-LIO2: the room appears several times, rotated against itself, because the estimate drifted. (From the paper.)](fig7.jpg)

Figure 6 shows how violent the motion is, and Figure 7 shows the result. FAST-LIO2's map is smeared into several copies of the room. The IEKF and Eq-LIO both produce one room, and the paper points to the wall corner circled in red, which is cleaner with Eq-LIO. The caption of Figure 7 says the FAST-LIO2 result is "not available" while panel (c) shows it; probably the caption means that the red wall outline could not be drawn for it.

## Limitations

- **The central claim is not measured.** The paper is about consistency, and the abstract says it is "theoretically proven". The main text only states that it "can be proven" with references to earlier work, and no experiment reports a consistency measure such as NEES (normalized estimation error squared), which compares the true error with the reported covariance.
- **No run time.** "Without increasing computational demands" and "comparable speeds" are stated, not shown. There is no timing table.
- **Thin metrics.** Every public sequence is scored by one end-point number. A trajectory can close its loop well and still be wrong in the middle. No ATE or RPE is given, and each sequence is run once.
- **The IEKF baseline is unspecified.** The paper does not say which implementation it is.
- **Gravity is outside the symmetry.** The authors list this as future work.
- **Qualitative indoor result.** The robustness test has no ground truth, and its caption contradicts the figure.
- **Tens of metres of error outdoors.** All three filters are far off after 5 km. The paper attributes this to the long path and moving vehicles. A better filter does not remove wrong correspondences on moving objects.
- **Hard to maintain.** Adding a sensor means finding how it fits the symmetry and re-deriving F, B and H. The main-text F holds only for the identity origin; the general case is in the supplement.

## Questions you might have

**Q. What does the equivariant filter give me that the invariant EKF does not?**
The IEKF's exactness holds for the navigation state alone, without bias. The EqF uses a larger group in which the bias and the extrinsic are part of the symmetry, so a correction to the pose automatically re-expresses them. In the experiments the IEKF is sometimes worse than plain FAST-LIO2, while Eq-LIO is better than both in most cases.

**Q. Is the "velocity bias" a real thing?**
No. The navigation state has three parts (rotation, velocity, position) and the IMU measures inputs for only two of them. The virtual velocity input μ and its bias b_μ fill the third slot so the bias has the same 9-number shape as a small move of the navigation state. That is what makes the semi-direct product possible. The construction comes from Fornasier et al.

**Q. F still contains IMU readings and the estimate. How is the linearization point "fixed"?**
The state at which the slopes are taken is always the origin ξ0. What changes is the input: the IMU reading is transformed by the current estimate into the "origin input" u0, and F_b, F_KT and F_K depend on it. The navigation block F_T and the bias-to-navigation coupling contain only gravity and identities, and those are the blocks where a standard EKF inserts its estimated rotation.

**Q. Why does the measurement row have only six non-zero entries?**
Because of how the extrinsic is coupled. In the EqF error coordinates, the LiDAR's pose in the world is moved by the third error block alone (Step 2). A point-to-plane distance depends only on that pose, so its Jacobian is the plain six-number pose Jacobian. Corrections to velocity and bias come through the covariance.

**Q. Does it cost more than FAST-LIO2?**
The paper says no and gives no numbers. The error state has 24 dimensions, about the same as FAST-LIO2's, and the per-point measurement row is short. Our reading is that the cost should be similar, with some extra matrix work in the propagation step.

**Q. Will a better filter fix LiDAR degeneracy in a tunnel or a long garage aisle?**
No. Degeneracy is missing information; consistency is honest bookkeeping of the information you have. On R3LIVE degenerate_00 the error is 6.02 m against 6.23 and 8.25 m, a small gain. What a consistent filter can give you there is a covariance you can trust when deciding to bring in another sensor.

**Q. What do I need to try it?**
The code is public and the pipeline is FAST-LIO2's: a LiDAR, an IMU and a rough extrinsic. The same noise parameters as for FAST-LIO2 can be used, which is how the paper ran its comparison.

## Practical lens

**Where it fits a parking stack.** If the SLAM front end is a FAST-LIO2-style filter, Eq-LIO is a replacement for its core with the same inputs and outputs. The paper suggests three situations where it pays off: fast rotation, poor initial values (bias, roughly calibrated extrinsic), and long drives. The third is the campus-road case. The honesty of the covariance matters for a second reason: anything that hangs on that covariance, such as weighting an AVM-based registration against LiDAR odometry or deciding when to add wheel odometry, is only as good as the covariance itself.

**What would break on a real car.**

- **A slow car in a garage is the easy case.** Parking manoeuvres are gentle. On the easy public sequences the gain is a few centimetres, so not much should be expected there.
- **Degenerate aisles and repetitive pillars.** This is an observability problem. The filter change does not address it.
- **Moving cars and pedestrians.** The urban result, tens of metres after 5 km with "many moving vehicles", shows that outliers dominate once they are present. There is no dynamic-object handling.
- **No wheel odometry.** A car has wheel speed and a nonholonomic constraint. Adding them means working out how the measurement and the wheel-IMU extrinsic fit the symmetry.
- **Maintenance.** Debugging a filter whose state is a group element and whose bias is stored as −Ad(â) is harder than debugging an ESKF.

**What you could try in a week.** Run the released Eq-LIO and FAST-LIO2 on one campus log with RTK ground truth. First, with the normal calibration. Second, with a deliberately wrong start: the LiDAR-IMU extrinsic off by a few degrees and centimetres, and a wrong initial gyro bias. Measure how long each takes to recover and the error over the whole path, not only at the end. Third, compute NEES for both. That last number is the consistency test the paper leaves out, and it tells you directly whether the covariance is safe to build on.

**Paper opportunity.** An equivariant LIO for cars: bring wheel speed, the nonholonomic constraint and the wheel-IMU extrinsic into the symmetry, and evaluate with NEES on driving and parking data. A second angle is to use a covariance that has been shown to be consistent as the trigger for degeneracy handling in garages, which a merely plausible covariance cannot justify.

## Key terms

- **Consistency**: the filter's reported covariance matches the real distribution of its errors.
- **Lie group / Lie algebra**: a smooth set of transformations that can be composed / the flat space of small transformations near the identity.
- **SE₂(3)**: the group of rotation, velocity and position in one 5 × 5 matrix; 9 degrees of freedom.
- **Semi-direct product (⋉)**: a way to combine two groups in which the first one twists the second when elements are multiplied.
- **Group action**: a rule by which each group element moves every state; here equation 5.
- **Equivariance**: moving the state and relabelling the inputs gives the moved dynamics; the system has a symmetry.
- **Lift**: the function that says how the group element must move so the state follows the real dynamics.
- **Equivariant filter (EqF)**: a Kalman-type filter that runs on the symmetry group and linearizes the error at a fixed origin.
