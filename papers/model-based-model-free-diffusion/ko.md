> **TL;DR** 학습한 diffusion planner와 model-based safety filter는 보통 차례로 돌립니다. 먼저 plan을 만들고 나중에 고칩니다. JM2D는 둘을 함께 돌립니다. Plan을 denoising하는 동안 완성된 후보 plan들을 계속 미리 만들어 보고, safety 모듈이 그중 어느 것을 실제로 보호할 수 있는지 물어본 뒤, denoising을 그쪽으로 이끕니다. 재학습도 gradient도 필요 없습니다. Backup controller를 일부러 약하게 만든 point maze 실험에서 safe success가 0.76으로 순차 방식인 RAIL의 0.62보다 높았고, filter가 개입한 timestep 비율은 61%에서 40%로 줄었습니다.

| 한눈에 보기 | |
|---|---|
| **과제** | 사전 학습된 diffusion planner와 model-based 최적화 모듈(여기서는 safety filter)이 서로 잘 맞는 출력을 내게 하기 |
| **입력 → 출력** | 사전 학습된 diffusion planner + 최적화 모듈의 objective와 constraint(둘 다 black box) → 함께 sampling한 plan x와 그에 맞는 최적화 출력 k |
| **핵심 아이디어** | (x, k) 쌍 전체에 대해 diffusion을 돌립니다. Denoising step마다 후보 plan 여러 개를 끝까지 denoising하고, 모든 (plan, backup) 쌍을 "interaction potential"로 평가한 뒤, 가중 평균 쪽으로 이동합니다 |
| **실험 환경** | 벽을 두껍게 한 D4RL PointMaze, 처음 보는 장애물이 있는 Franka 머그컵 집기, 2D donut toy, test-time 장애물을 추가한 D3IL Avoiding |
| **대표 결과** | PointMaze padding 0.20에서 safe success 0.94, intervention rate 0.24 (RAIL은 0.90, 0.52). Avoiding-Cluttered에서 safe success 0.75 (DPCC, SafeDiffuser, MPD는 0.00–0.02) |
| **코드** | Project page https://jm2d-corl25.github.io/. 코드 공개 여부는 논문에 없습니다 |

## 왜 이 논문인가

학습한 planner는 자연스럽고 과제를 완수하는 움직임을 잘 만들지만 아무것도 보장하지 못합니다. Model-based safety 모듈은 정반대입니다. 짧은 plan에 비상 정지가 가능한지는 증명할 수 있지만 과제가 무엇인지는 모릅니다. 실제 로봇과 실제 차에는 결국 둘 다 들어가고, 둘을 이어 붙여서 씁니다.

흔한 연결 방식이 **safety filter**입니다. 학습한 planner가 제안하고, filter가 검사하고, 검사에서 떨어지면 filter가 자기 backup action으로 덮어씁니다. 안전하기는 합니다. 하지만 보고 있으면 답답합니다. Planner는 filter가 거부할 수밖에 없는 제안을 계속 내고, 로봇은 계속 멈칫하고, 과제는 오래 걸리거나 끝나지 않습니다. 두 모듈은 서로에 대해 들은 적이 없기 때문입니다.

이 논문은 학습한 planner가 **생성하는 도중에** safety 모듈이 무엇을 구해 줄 수 있고 무엇을 구해 줄 수 없는지 알려 주면 어떻게 되는지 묻습니다. Learned sampling planner가 던지는 질문과 같습니다. Network가 제안하고 model-based planner가 결정하는 구조에서, 성능은 제안이 model-based 쪽이 쓸 수 있는 것과 얼마나 잘 맞는지에 달려 있습니다.

## 먼저 알아둘 것

- **Inference 시점의 diffusion planner.** Diffusion model (확산 모델)은 순수한 Gaussian noise에서 출발해 I번의 step마다 noise를 조금씩 걷어 내며 trajectory (궤적)를 만듭니다. Index i는 I(순수한 noise)에서 0(깨끗한 sample)까지 줄어듭니다. 각 step의 방향은 network가 알려 줍니다.
- **Score와 Tweedie 공식.** Noise가 섞인 sample의 **score**는 그 sample이 더 그럴듯해지는 방향입니다. Noise가 섞인 x_i가 어느 깨끗한 sample x₀에서 왔는지 안다면, score는 x_i에서 (크기를 조정한) x₀ 쪽을 가리키는 방향일 뿐입니다. s = −(x_i − √α_i · x₀) / (1 − α_i)이고, α_i ∈ (0, 1]은 noise schedule입니다(α가 1에 가까우면 noise가 적습니다). 따라서 "score를 안다"는 것과 "깨끗한 sample을 잘 짐작한다"는 것은 같은 말입니다.
- **Backup plan이 있는 safety filter.** Reachability 기반 filter(논문은 저자들의 이전 시스템 RAIL과 같은 RTD를 씁니다)는 plan을 따라가는 동안 **failsafe backup 기동**이 존재할 때만 그 plan을 받아들입니다. 예를 들어 아무것에도 부딪히지 않고 제동해서 멈출 수 있어야 합니다. Backup이 없으면 filter가 planner의 action을 자기 action으로 바꿉니다. 이렇게 바꾸는 것 하나하나가 **intervention** (개입)입니다.
- **Importance sampling.** 분포 p에 대한 평균을 구하고 싶은데 p에서는 sample을 뽑을 수 없고, 다른 분포 q에서는 뽑을 수 있다고 합시다. q에서 sample을 뽑아 각각에 p/q를 가중치로 주고, 가중치의 합으로 나눕니다. q보다 p가 더 선호하는 sample의 비중이 커집니다.
- **Gradient 또는 projection을 쓰는 guidance.** Test time에 diffusion model이 constraint (제약 조건)를 지키게 하는 대표적인 두 방법입니다. Gradient guidance는 noise가 섞인 sample을 cost의 gradient 방향으로 조금씩 밉니다. Projection은 noise가 섞인 sample을 feasible set 위로 옮겨 놓습니다. 둘 다 **noise가 섞인** sample에 작용하고, 둘 다 추가로 필요한 것이 있습니다. 미분 가능한 cost, 또는 projection 연산자입니다.

## 문제

| 접근 | 동작 방식 | 한계 |
|---|---|---|
| 순차 방식: plan을 만든 뒤 filter (RAIL, predictive safety filter) | Diffusion model에서 plan을 뽑고 model-based 모듈이 최소한으로 고칩니다 | 고칠 방법이 아예 없는 plan이 나올 수 있습니다. Filter가 덮어쓰면서 두 모듈이 서로 반대로 당기고, 덮어쓴 결과 로봇이 planner가 학습한 적 없는 state로 밀려날 수 있습니다. |
| Gibbs sampling | Backup이 주어졌을 때의 plan, plan이 주어졌을 때의 backup을 번갈아 sampling | 많은 plan에는 맞는 backup이 아예 없어서 조건부 분포 자체가 정의되지 않습니다. |
| Gradient를 쓰는 soft guidance (MPD 등) | Denoising 중에 cost의 gradient를 더합니다 | 미분 가능한 cost가 필요하고 엄밀한 보장이 없습니다. Noise가 섞인 sample을 고치다 보면 결과가 학습 분포에서 벗어날 수 있습니다. |
| Projection을 쓰는 hard guidance (SafeDiffuser, DPCC, projected diffusion) | Step마다 noise가 섞인 sample을 feasible set에 projection | 단순한(convex) 집합이나 근사한 dynamics에서만 쓸 수 있습니다. 데이터 분포를 무시하기 때문에 feasible하지만 그럴듯하지 않은 plan에 도달할 수 있습니다. |

논문은 이들의 공통점을 **한 방향**이라는 말로 요약합니다. 정보가 planner에서 model-based 모듈로, 또는 constraint에서 planner로 흐를 뿐, 양쪽으로 흐르지 않습니다.

![Figure 2. 문제를 단순화한 toy 예제. 회색 donut은 학습한 planner가 start-goal 쌍을 놓는 영역입니다. 빨간 원은 test time에 추가한 장애물입니다. Model-based 모듈은 각 start(점)와 goal(별)을 충돌 없는 path로 이어야 합니다. 파란 쌍은 서로 맞는 쌍(V > 0), 빨간 쌍은 맞지 않는 쌍(V = 0)입니다. 왼쪽: sequential sampling. 가운데: Gibbs sampling. 오른쪽: JM2D. (논문 그림)](fig2.jpg)

Figure 2는 이 실패를 toy 환경에서 보여 줍니다. 각 그림에는 sample이 16개씩 있습니다. Sequential sampling(왼쪽)에서는 planner가 장애물을 모른 채 start-goal 쌍을 고르고, 대부분이 빨간색이 됩니다. 충돌 없이 이을 방법이 없는 쌍입니다. Gibbs sampling(가운데)은 낫지만 빨간 쌍이 여전히 많습니다. JM2D(오른쪽)는 거의 전부 파란색이고, sample이 연결 가능한 곳에 모여 있습니다. 개수는 그림에서 읽은 것이고 논문은 이 그림에 대한 수치를 주지 않습니다.

## 핵심 아이디어

"Plan x"와 "최적화 출력 k"를 **sample 하나**로 보고, 그 쌍에 대해 원하는 분포를 직접 정의합니다.

```
p(x, k)  ∝  p_θ(x) · p(k) · V(x, k)
```

`p_θ(x)`는 사전 학습된 planner가 선호하는 정도입니다. `p(k)`는 model-based 출력에 대한 prior입니다. `V(x, k) ≥ 0`이 **interaction potential**입니다. x와 k가 서로 잘 맞으면 크고, 맞지 않으면 0입니다. 그런 다음 이 쌍 전체에 대해 diffusion process 하나를 돌립니다.

어려운 점은 V가 black box(optimizer, 충돌 검사기)이고 깨끗하게 완성된 plan에 대해서만 의미가 있다는 것입니다. 해법은 V를 미분하지도 않고 noise 위에서 평가하지도 않는 것입니다. 그 대신 denoising step마다 미리 내다봅니다. 후보 plan 여러 개를 끝까지 denoising하고, 후보 backup 여러 개를 뽑고, 모든 쌍에 대해 V를 평가한 뒤, 현재의 noise 섞인 sample을 V로 가중한 후보 평균 쪽으로 옮깁니다.

**비유.** 운전 연수생 옆에 보조 브레이크가 달린 강사가 앉아 있습니다. 순차 방식에서는 연수생이 주차장을 지나는 주행선을 마음대로 고르고, 주행선이 무언가에 너무 가까워질 때마다 강사가 브레이크를 밟습니다. 안전하지만 덜컹거리는 주행입니다. Joint 방식에서는 연수생이 결정하기 전에 완성된 주행선 몇 개를 머릿속에 그려 보고, 강사가 각각에 대해 "그 주행선이면 내가 제때 세울 수 있다" 또는 "세울 수 없다"고 말해 줍니다. 연수생은 강사가 감당할 수 있는 주행선 쪽으로 기웁니다. 보조 브레이크는 그대로 있습니다. 다만 훨씬 덜 쓰일 뿐입니다.

| | 순차 filtering | JM2D |
|---|---|---|
| Model-based 모듈에 물어보는 시점 | Plan이 완성된 뒤 | Denoising step마다 |
| Planner가 모듈에 대해 아는 것 | 없음 | 어느 후보 plan에 feasible한 backup이 있는지 |
| 모듈에 필요한 조건 | Plan을 고칠 수 있어야 함 | (plan, backup) 쌍을 **평가**할 수 있어야 함 |
| 학습 | 없음 | 없음 |
| Hard guarantee | Filter가 제공 | 마지막 단계에서 여전히 filter가 제공 |

## 작동 방식

```flow
1. 구성 요소 정의 | 사전 학습된 diffusion planner p_θ(x), objective J와 constraint g를 가진 optimizer, 그리고 이들로 만든 potential V(x, k).
2. Joint noise에서 시작 | Plan 부분 x와 backup 부분 k를 표준 Gaussian에서 함께 뽑습니다.
3. 깨끗한 후보를 미리 만들기 | 현재의 noise 섞인 plan을 N개 복사해 끝까지 denoising하고, backup에 대해서는 Gaussian 후보 N_K개를 뽑습니다.
4. 모든 쌍에 가중치 부여 | 깨끗한 쌍 N × N_K개 전부에 대해 V와 prior p(k)의 곱을 계산합니다.
5. Joint score 추정 | "이 후보로 향하는 방향"을 그 가중치로 모든 쌍에 대해 평균합니다.
6. Reverse step 한 번 | x에는 DDIM step, k에는 model-based diffusion step을 적용하고, i = 0이 될 때까지 3단계로 돌아갑니다.
7. 최종 안전장치 | 마지막 쌍이 여전히 infeasible하면 model-based optimizer를 한 번 돌려 constraint를 보장합니다.
```

![Figure 1. 전체 구조. 왼쪽(파란 상자): 고정된 두 모듈로, model-free diffusion planner p_θ(x)와 위험한 plan을 최소한으로 고치는 model-based optimizer입니다. 가운데: interaction potential V(x, k)가 두 모듈과 runtime constraint를 묶고, 그 score가 x축과 k축의 diffusion process 두 개를 동시에 이끕니다. 오른쪽: joint sampling은 서로 맞는 쌍에 도달하고(초록 상자), sequential sampling은 optimizer가 고칠 수 없는 plan을 고릅니다(보라 상자). (논문 그림)](fig1.jpg)

Figure 1은 특정한 상황을 그린 것입니다. Diffusion policy는 오른쪽으로 치우친 goal-reaching path로 학습했고, model-based 모듈은 plan을 오른쪽으로만 밀 수 있습니다. Sequential sampling은 왼쪽으로 밀어야 고쳐지는 plan을 고르는데, 모듈은 그렇게 밀 수 없습니다(보라 상자, 빨간 X). Joint sampling은 모듈이 실제로 고칠 수 있는 plan을 찾습니다(초록 상자).

### 1단계: 구성 요소 정의

**Plan.** x = [x_t, …, x_{t+H}]는 앞으로의 action(또는 state와 action) H개를 묶은 것이고, observation을 조건으로 받는 diffusion planner가 생성합니다. Maze 실험에서 x는 2차원 action 32개이므로 x ∈ R⁶⁴입니다.

**Model-based 출력.** k는 optimizer가 그 plan에 대해 내놓는 것으로, 저수준 제어 입력이나 안전 보정 같은 값입니다. x에 따라 달라지는 최적화 문제로 정의됩니다.

```
k* = argmin_k  J(k | x)     조건:   g(k | x) ≤ 0
```

`J`는 objective(이 plan에 대해 k가 얼마나 좋은가)이고 `g`는 constraint입니다(safety filter라면 backup이 충돌하지 않아야 한다는 조건). Maze 실험에서 k는 R²의 failsafe backup action입니다.

**Interaction potential.**

```
V(x, k) = exp( −J(k | x) / λ ) · 1( g(k | x) ≤ 0 )
```

Indicator 1(·)은 constraint가 성립하면 1, 아니면 0입니다. 그래서 infeasible한 쌍의 가중치는 정확히 0입니다. Feasible한 쌍 중에서는 cost J가 낮을수록 가중치가 높습니다. Temperature λ > 0이 그 정도를 정합니다. λ가 작으면 가장 좋은 쌍만 거의 남고, λ가 크면 feasible한 쌍을 모두 비슷하게 다룹니다. 논문은 사용한 λ 값을 밝히지 않았습니다.

숫자 두 개로 보면 이렇습니다. λ = 1일 때 J = 0.5인 feasible한 쌍은 V = e^(−0.5) ≈ 0.61, J = 2인 쌍은 e^(−2) ≈ 0.14입니다. Backup이 충돌하는 쌍은 cost와 상관없이 0입니다.

여기에는 gradient가 전혀 필요 없습니다. V는 **평가**만 할 수 있으면 됩니다. 덕분에 model-based 모듈이 non-convex optimizer나 reachability 검사여도 됩니다.

### 2단계: Joint noise에서 시작

두 변수를 쌓아 y = [x; k]로 둡니다. y에 대한 forward noising process를 일반적인 diffusion model과 똑같이 정의하되 schedule을 두 개 씁니다.

```
y_i  ~  N( √α_i · y_0 ,  (1 − α_i) · I ),      α_i = [ α_i^x ; α_i^k ]
```

`α^x`는 planner를 학습할 때 쓴 schedule이고 손대지 않습니다. `α^k`는 k를 위한 새 schedule이고 사용자가 자유롭게 고를 수 있습니다. 논문은 이것을 "pseudo-forward" process라고 부릅니다. Noise 섞인 k로 무언가를 학습하는 일은 없고, k에 대한 reverse process를 식으로 쓸 수 있게 하려고 둔 것이기 때문입니다. 실제 로봇 설정에서는 α^x가 cosine schedule, α^k가 linear schedule이고, 후자는 model-based diffusion에서 가져왔습니다.

Sampling은 i = I에서 y_I = [x_I; k_I]를 N(0, I)에서 뽑으며 시작합니다.

### 3단계: 깨끗한 후보를 미리 만들기

Reverse step을 밟으려면 **joint score** ∇ log p_i(y_i)가 필요합니다. 논문은 어떤 diffusion에서나 성립하는 항등식에서 출발합니다.

```
∇ log p_i(y_i)  =  ∫ s(y_0 | y_i) · p(y_0 | y_i) dy_0
s(y_0 | y_i)    =  −( y_i − √α_i · y_0 ) / ( 1 − α_i )
```

말로 풀면, score는 현재의 noise 섞인 y_i를 만들어 냈을 수 있는 모든 깨끗한 sample y_0에 대해 "y_i에서 그 깨끗한 sample로 돌아가는 방향"을 평균한 것입니다. x 부분에 대한 한 줄 예시를 들면, x_i = 0.8, α_i = 0.64이고 후보가 x̂_0 = 1.2일 때 s = −(0.8 − 0.8 × 1.2) / 0.36 ≈ +0.44입니다. 화살표가 오른쪽, 즉 후보 쪽을 가리킵니다.

Posterior p(y_0 | y_i)에는 V가 들어 있어서 직접 sampling할 수 없습니다. 그래서 sampling이 **가능한** proposal q에서 뽑고 importance weight로 보정합니다.

```
q(y_0 | y_i) = p_θ(x_0 | x_i) · q_k(k_0 | k_i)
q_k(k_0 | k_i) = N( k_i / √α_i^k ,  (1/α_i^k − 1) · I )
```

- **Plan 후보.** p_θ(x_0 | x_i)는 사전 학습된 planner 그 자체입니다. 현재의 noise 섞인 plan x_i를 가져와 planner의 평소 reverse step을 i부터 0까지 끝까지 돌리고, noise를 바꿔 가며 이를 N번 합니다. 그러면 깨끗한 후보 plan x̂_0이 N개 나옵니다. 논문의 Algorithm 2입니다.
- **Backup 후보.** k에는 학습한 모델이 없으므로 q_k는 크기를 조정한 현재 k_i를 중심으로 하는 Gaussian입니다. 여기서 후보 k̂_0을 N_K개 뽑습니다. 예를 들어 k_i = 0.6, α^k = 0.36이면 중심은 0.6 / 0.6 = 1.0이고 표준편차는 √(1/0.36 − 1) ≈ 1.33입니다. 초반에는 backup을 넓게 탐색한다는 뜻입니다. α^k = 0.9이면 중심은 0.63, 표준편차는 0.33입니다. 후반에는 탐색 범위가 좁아집니다.

왜 끝까지 denoising할까요? V는 완성된 plan에 대해서만 의미가 있기 때문입니다. 더 싼 방법은 대부분의 guidance 기법이 쓰는 한 step짜리 Tweedie 추정값이나 noise 섞인 sample 자체를 쓰는 것입니다. 그렇게 줄이면 무엇을 잃는지는 **결과**의 ablation에서 볼 수 있습니다.

### 4단계: 모든 쌍에 가중치 부여

논문의 핵심 정리는 이 proposal에서 후보 쌍의 importance weight가 무엇인지를 말해 줍니다.

```
w(x̂_0, k̂_0)  ∝  V(x̂_0, k̂_0) · p(k̂_0)
```

나머지는 모두 약분됩니다. Plan 후보를 planner에서 뽑았으므로 planner의 density p_θ가 약분되고, q_k를 k의 forward kernel에 맞춰 골랐으므로 Gaussian 항들이 약분됩니다. 남는 것은 proposal이 무시했던 부분뿐입니다. 둘이 서로 맞는가(V), 그리고 이 backup이 사전에 그럴듯한가(p(k))입니다.

N × N_K개의 조합을 모두 평가합니다. 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. Plan이 N = 3개(A는 왼쪽으로 피함, B는 직진, C는 오른쪽으로 피함), backup이 N_K = 2개, p(k)는 uniform, λ = 1이라고 합시다.

| 쌍 | Feasible? | J | 가중치 V |
|---|---|---|---|
| A, k₁ | 아니오 | – | 0 |
| A, k₂ | 아니오 | – | 0 |
| B, k₁ | 예 | 2.0 | 0.135 |
| B, k₂ | 아니오 | – | 0 |
| C, k₁ | 예 | 0.5 | 0.607 |
| C, k₂ | 예 | 1.0 | 0.368 |

가중치의 합은 1.110입니다. Plan A의 가중치 합은 0, plan B는 0.135 / 1.110 = 12%, plan C는 0.975 / 1.110 = 88%입니다. Backup k₁은 67%, k₂는 33%입니다.

### 5단계: Joint score 추정

```
∇ log p_i(y_i)  ≈  Σ_쌍 [ s(ŷ_0 | y_i) · V(x̂_0, k̂_0) · p(k̂_0) ]  /  Σ_쌍 [ V(x̂_0, k̂_0) · p(k̂_0) ]
```

3단계의 항등식에서 적분을 후보들에 대한 가중합으로 바꾼 것입니다. s가 후보에 대해 선형이므로 이 식은 간단하게 읽을 수 있습니다(s의 정의에서 바로 나오는, 우리가 정리한 표현입니다). Score는 현재의 noise 섞인 sample에서 **깨끗한 후보들의 가중 평균** 쪽을 가리킵니다.

앞의 예시를 이어 가서, 세 plan의 좌우 offset이 −1, 0, +1 m라고 합시다. 가중 평균은 0.12 × 0 + 0.88 × 1 = 0.88 m입니다. Noise 섞인 plan은 오른쪽으로 피하는 쪽으로, noise 섞인 backup은 k₁ 쪽으로 끌려갑니다. Model-based 모듈이 뒷받침할 수 있는 조합이 그것이기 때문입니다. 충돌 검사기의 gradient는 아무도 계산하지 않았습니다.

눈여겨볼 성질이 두 가지 있습니다.

- **Planner에 대한 충실도.** 모든 후보 plan은 사전 학습된 planner에서 나왔으므로, 가중 평균은 planner가 원래 sample을 내는 영역 안에 머뭅니다. 논문은 이를 "model-free score를 최소한으로만 건드린다"고 강조합니다. 반면 projection은 sample을 어디로든 옮길 수 있습니다.
- **양방향입니다.** Score의 x 부분은 어떤 backup이 존재하는지에 따라 가중되고, k 부분은 어떤 plan이 고려되고 있는지에 따라 가중됩니다. 논문이 말하는 "mutual compatibility"가 이것입니다.

### 6단계: Reverse step 한 번

Joint score를 구했으면 각 부분을 표준적인 방식으로 갱신합니다(Algorithm 1).

```
y_{i−1} = √(α_{i−1}/α_i) · ( y_i + (1 − α_i) · score )  +  [ x에 대한 DDIM 추가 항 ;  0 ]
```

첫 항은 깨끗한 sample의 현재 추정값을 다음 noise level에 맞게 크기를 조정한 것입니다. x에는 DDIM의 noise 방향 항과 선택적으로 넣는 새 noise σ_i·z가 더해집니다. k에는 추가 항이 없고, Model-Based Diffusion (MBD)의 갱신 규칙을 따릅니다. 그다음 i를 하나 줄이고 3–5단계를 반복합니다.

논문에 작은 불일치가 있습니다. Equation 2는 DDIM의 noise 방향 항을 표준 형태대로 음의 부호로 썼는데, Algorithm 1에는 양의 부호로 인쇄되어 있습니다.

**비용.** I개의 step마다 끝까지 가는 미리보기 denoising이 들어 있으므로, JM2D sample 하나에는 score network 평가가 I번이 아니라 I(I + 1)/2번 필요합니다. 실제 로봇처럼 I = 25이면 25번이 아니라 325번입니다. 여기에 더해 batch 크기가 network 쪽은 N에, potential 쪽은 N × N_K에 비례해 커집니다. 실제 로봇 설정은 DDPM step I = 25, N = 128, N_K = 128입니다.

**특수한 경우.** V가 x에만 의존하는 부분과 k에만 의존하는 부분으로 나뉘고 p(k)가 uniform이면, joint process는 서로 독립인 두 process로 갈라집니다(논문의 Corollary 3). 미분 불가능한 규칙으로 유도하는 x의 conditional generation과, k에 대한 model-based diffusion입니다. 논문은 이 중 첫 번째를 k 없이 사용해 constrained diffusion planner들과 비교합니다.

### 7단계: 최종 안전장치

Potential은 feasible한 쌍이 나오도록 유도할 뿐 보장하지는 않습니다. 그래서 최종 sample이 V(x_0, k_0) = 0이면 model-based 최적화를 한 번 돌립니다. Safety 설정에서는 평소의 safety filter를 뜻합니다. 따라서 hard guarantee는 순차 방식 baseline과 같은 곳에서 나옵니다. 논문의 주장은 filter가 받는 plan이 이미 filter에 맞춰 만들어졌기 때문에 filter가 할 일이 훨씬 줄어든다는 것입니다.

## 예시로 따라가기

**1부. 주차장 통로에서의 denoising step 한 번.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 빈 통로 주행으로 학습한 diffusion planner가 주차된 차들 옆을 지나는 path를 제안합니다. Test time에 통로 왼쪽에 카트가 하나 놓여 있습니다. Safety 모듈의 backup은 "직선으로 제동"이고, 제동 구간이 비어 있을 때만 plan을 인증할 수 있습니다.

| 단계 | 일어나는 일 |
|---|---|
| 현재 상태 | 25 step 중 i = 15. Noise 섞인 plan은 아직 통로 중앙 주변에 흐릿하게 퍼져 있습니다. |
| 미리보기 | Planner가 복사본 3개를 끝까지 denoising합니다. A는 왼쪽으로(카트를 지나감), B는 가운데로, C는 오른쪽으로 붙어 지나갑니다. |
| Backup 후보 | k₁ = 급제동, k₂ = 완만한 제동. |
| V 평가 | A는 제동 구간이 막혀 있어 두 backup 모두 가중치 0입니다. B는 급제동일 때만 비어 있습니다. C는 둘 다 가능합니다. 가중치는 4단계의 표와 같습니다. |
| 가중 평균 | C에 88%, B에 12%. 중앙에서 오른쪽으로 0.88 m인 path이고 주로 k₁과 짝을 이룹니다. |
| Reverse step | Noise 섞인 plan이 그 평균 쪽으로 움직이고 noise가 조금 줄어듭니다. i = 14에서는 미리보기 후보들이 이미 오른쪽으로 기울어 있습니다. |

이런 step을 몇 번 거치면 "왼쪽으로 지나가기" mode는 사라집니다. 명시적으로 금지한 것은 없습니다. 가중치를 한 번도 받지 못했을 뿐입니다. 순차 filter였다면 planner가 꽤 자주 A를 고르게 두고 그때마다 제동했을 것입니다.

**2부. 논문 결과표의 실제 한 줄.** Maze 실험에서 저자들은 backup controller를 일부러 약하게 만듭니다. "x+y+" 변형은 x와 y의 양의 방향으로만 가속할 수 있습니다. Figure 1의 상황을 측정할 수 있게 만든 것입니다. 벽 padding w = 0.20에서 50번 roll-out한 결과입니다.

| | RAIL (순차) | JM2D |
|---|---|---|
| Safe success rate | 0.62 | 0.76 |
| Intervention rate | 0.61 | 0.40 |
| Task horizon | 417.3 | 259.7 |

RAIL의 planner는 backup이 한쪽으로만 밀 수 있다는 것을 모릅니다. 그래서 약한 backup이 보호할 수 없는 plan을 계속 제안하고, filter가 timestep의 61%에서 덮어씁니다. JM2D의 planner는 denoising step마다 그 약한 backup이 어떤 plan을 보호할 수 있는지를 사실상 보고 있는 셈이어서 그런 plan을 제안합니다.

## 결과

논문에는 실험이 네 개 있습니다. 앞의 두 개는 joint 방법 전체(plan + backup)를 시험합니다. 뒤의 두 개는 k를 빼고 constrained generation 부분만 기존의 constrained diffusion planner들과 비교합니다.

### PointMaze에서의 joint sampling

**실험 구성.** D4RL PointMaze에서 point robot이 벽에 닿지 않고 goal에 도달해야 합니다. State는 R⁴(위치, 속도), action은 R²(힘)입니다. Planner는 horizon H = 32인 사전 학습된 Diffusion Policy입니다. Model-based 모듈은 failsafe backup action k ∈ R²를 계산하는 reachability 기반 safety policy (RTD)입니다. Test time에는 planner가 학습 때 본 적 없는 폭 w만큼 벽을 **padding**해서 두껍게 만듭니다. Planner가 평소 다니던 path 가운데 위험해지는 것이 점점 늘어납니다.

![Figure 3. PointMaze 과제. 로봇(빨간 점)이 goal(초록 점)에 도달해야 합니다. Test time에는 모든 벽을 padding w만큼 두껍게 합니다. w = 0이 policy를 학습한 maze입니다. 오른쪽: padding을 확대한 모습. (논문 그림)](fig3.jpg)

Figure 3은 같은 maze를 w = 0, 0.15, 0.25에서 보여 줍니다. 0.25에서는 통로가 눈에 띄게 좁습니다.

**Baseline.** **Diffusion Policy**는 filter 없이 단독으로 씁니다. **RAIL**은 같은 policy와 같은 safety filter를 순차로 적용합니다. **Gibbs**는 plan과 backup을 번갈아 sampling합니다.

**Metric.** **Safe success rate**는 충돌 없이 goal에 도달한 trial의 비율입니다. **Intervention rate**는 외부 safety filter가 덮어써야 했던 timestep의 비율입니다. **Task horizon**은 과제를 끝내는 데 걸린 시간입니다.

![Figure 4 (왼쪽과 가운데 패널). 왼쪽: 벽 padding에 따른 safe success rate. 오른쪽: 벽 padding에 따른 intervention rate. 파란 실선 = JM2D, 초록 일점쇄선 = Gibbs, 주황 파선 = RAIL, 빨간 점선 = filter 없는 Diffusion Policy. (논문 그림)](fig4.jpg)

논문은 Figure 4를 그래프로만 제시합니다. 아래 값은 그래프에서 읽은 근삿값입니다.

| Padding w | Safe success: DP 단독 | Intervention: RAIL / Gibbs / JM2D |
|---|---|---|
| 0.00 | 0.90 | 0.39 / 0.18 / 0.15 |
| 0.05 | 0.89 | 0.40 / 0.22 / 0.16 |
| 0.15 | 0.77 | 0.43 / 0.26 / 0.21 |
| 0.20 | 0.61 | 0.52 / 0.34 / 0.28 |
| 0.25 | 0.27 | 0.61 / 0.47 / 0.37 |

Filter를 쓰는 세 방법은 모든 padding에서 safe success를 약 0.91–1.0으로 유지합니다(왼쪽 패널). 여기에 싣지 않은 세 번째 패널을 그래프에서 읽어 보면 task horizon이 JM2D는 약 2.7 s에서 3.9 s로, Gibbs는 3.1 s에서 4.6 s로, RAIL은 3.3 s에서 4.9 s로 늘어나고, filter 없는 Diffusion Policy는 2.4 s 근처에 머뭅니다.

**Backup의 품질** (50번 roll-out, w = 0.20). "High quality"는 가속 후 제동하는 기동입니다(0.5 s 가속한 뒤 멈출 때까지 감속). 품질이 낮은 두 변형은 +x, +y 방향으로만, 또는 −x, −y 방향으로만 가속할 수 있습니다.

| Backup | RAIL: success / horizon / intervention | JM2D: success / horizon / intervention |
|---|---|---|
| High quality | 0.90 / 351.7 / 0.52 | 0.94 / 297.7 / 0.24 |
| Low quality (x+y+) | 0.62 / 417.3 / 0.61 | 0.76 / 259.7 / 0.40 |
| Low quality (x−y−) | 0.60 / 367.7 / 0.72 | 0.88 / 366.3 / 0.47 |

**Monte Carlo sample 수.** N(plan 후보 수)과 N_K(backup 후보 수)에 따른 JM2D의 intervention rate입니다.

| N_K | N = 4 | N = 8 | N = 16 |
|---|---|---|---|
| 16 | 0.300 | 0.286 | 0.268 |
| 32 | 0.305 | 0.280 | 0.244 |
| 64 | 0.280 | 0.264 | 0.220 |
| 128 | 0.296 | 0.252 | 0.225 |
| 256 | 0.270 | 0.255 | 0.226 |

![Figure 5. 같은 숫자를 heat map으로 그린 것. N(가로)과 N_K(세로)의 조합마다 intervention rate를 표시했습니다. 밝을수록 좋습니다. 오른쪽 열(N = 16)이 가장 밝습니다. (논문 그림)](fig5.jpg)

### 실제 로봇

Franka 팔이 머그컵을 집습니다. Diffusion policy는 teleoperation으로 모은 시연 100개로 학습했고, 머그컵의 SE(3) pose(ArUco marker로 얻음)와 로봇의 proprioception을 입력으로 받아 end-effector의 절대 pose를 출력합니다. Test time에는 시연에 없던 장애물을 작업 공간에 놓습니다.

![Figure 7. 윗줄: 별도 장치가 없는 diffusion policy가 머그컵으로 손을 뻗다가 처음 보는 장애물(작은 선반 위의 빨간 상자)에 부딪혀 떨어뜨립니다. 아랫줄: 같은 policy를 JM2D로 reachability 기반 safety filter와 결합하면 장애물을 돌아가서 머그컵을 잡습니다. (논문 그림)](fig6.jpg)

실제 로봇 결과는 Figure 7이 전부입니다. 기본 policy의 실패 장면 하나와 JM2D의 성공 장면 하나입니다. 빨간 상자가 바닥에 떨어져 있다는 것은 사진에서 읽은 내용입니다. 논문은 로봇 실험의 성공률, trial 횟수, 소요 시간을 보고하지 않습니다.

### Donut에서의 constrained generation

여기서는 k를 빼고, planner의 분포(donut)를 좁은 feasible 영역으로 제한한 곳에서 sampling하는 과제만 남깁니다. Baseline은 denoising step마다 noise 섞인 sample을 feasible set에 projection합니다.

![Figure 9, 패널 (a)와 (b). 회색 고리가 학습 분포입니다. 빨간 영역은 test time에 금지된 곳이어서, 고리의 오른쪽 얇은 조각과 맨 왼쪽의 빈 영역만 feasible합니다. 왼쪽: JM2D의 sample은 고리의 오른쪽 조각 위에 있습니다. 오른쪽: projection은 많은 sample을 맨 왼쪽에 놓습니다. Feasible하지만 데이터와는 동떨어진 곳입니다. (논문 그림)](fig7.jpg)

Figure 9에서 JM2D는 64개 중 60개가 유효하고 분포 안에 있는 sample입니다. Projection도 유효한 sample을 만들지만 64개 중 31개가 데이터 분포에서 멀리 벗어나 있습니다. 초반에 우연히 왼쪽에 있던 noise를 projection이 그 자리에 고정해 버린 것입니다.

### 로봇 motion plan의 constrained generation

**실험 구성.** D3IL Avoiding에서 7-DOF 팔의 end effector가 빨간 장애물 사이를 지나 초록 선에 도달해야 합니다. State는 R⁴(현재와 목표 end-effector 위치), action은 R²(Cartesian 속도)이고 episode는 최대 200 timestep입니다. Planner는 state-action 쌍에 대한 Diffuser 방식이고 horizon은 H = 8입니다(x ∈ R⁴⁸). Test time에 파란 장애물을 추가합니다. Seed 5개에 각각 100 trial입니다.

![Figure 10, 패널 (b). 네 가지 test 시나리오를 위에서 본 모습. 빨간 점이 학습 때의 장애물, 초록 선이 goal, 파란 영역이 test time에 추가한 constraint입니다. 왼쪽부터 Top Left, Top Right, Both, Cluttered. (논문 그림)](fig8.jpg)

Figure 10은 네 시나리오를 보여 줍니다. 앞의 세 개는 DPCC의 benchmark에서 가져왔고, Cluttered는 이 논문이 새로 만든 것으로 좁은 틈만 남습니다.

**Baseline.** **SafeDiffuser**는 dynamics 모델 없이 state 하나하나를 따로 projection합니다. **DPCC**는 근사한 선형 dynamics 아래에서 trajectory 전체를 feasible set에 projection하고 안전 여유를 덧붙입니다. **MPD**는 noise 섞인 sample에서 계산한 cost gradient로 유도합니다. **#Vio**는 constraint 위반 횟수입니다(낮을수록 좋음).

| 알고리즘 | Top Left: success / #Vio | Top Right: success / #Vio |
|---|---|---|
| DPCC | 0.87 ± 0.04 / 0.02 | 0.72 ± 0.06 / 0.77 |
| SafeDiffuser | 0.15 ± 0.12 / 13.18 | 0.07 ± 0.02 / 18.27 |
| MPD | 0.13 ± 0.13 / 11.97 | 0.08 ± 0.06 / 14.85 |
| JM2D | 0.77 ± 0.10 / 1.13 | 0.83 ± 0.15 / 0.29 |

| 알고리즘 | Both: success / #Vio | Cluttered: success / #Vio |
|---|---|---|
| DPCC | 0.66 ± 0.15 / 1.46 | 0.0 ± 0.0 / 6.52 |
| SafeDiffuser | 0.01 ± 0.01 / 11.66 | 0.01 ± 0.01 / 22.92 |
| MPD | 0.03 ± 0.03 / 10.80 | 0.02 ± 0.02 / 12.71 |
| JM2D | 0.84 ± 0.10 / 0.37 | 0.75 ± 0.01 / 0.32 |

![Figure 11. Cluttered 시나리오에서 계획한 path. 아래에서 출발해 위쪽 goal 선으로 갑니다. 왼쪽: SafeDiffuser. 가운데: DPCC. 오른쪽: JM2D. 왼쪽 path는 맴돌다 멈추고, 가운데 path는 들쭉날쭉하며 통과하지 못하고, 오른쪽 path는 매끄럽게 틈을 지나갑니다. (논문 그림)](fig9.jpg)

Figure 11은 Cluttered에서 방법들 사이의 차이가 왜 벌어지는지 보여 줍니다. SafeDiffuser(왼쪽)는 local trap에 갇힙니다. DPCC(가운데)는 모델 오차를 감안해 장애물에 여유를 덧붙이는데, 그러면 틈이 막혀 버립니다. JM2D(오른쪽)는 dynamics 모델 없이도 틈을 지나는 매끄러운 path를 만듭니다. 매끄러움이 planner 자신의 sample에서 오기 때문입니다.

**미리보기는 얼마나 정확해야 할까요?** Ablation에서는 끝까지 가는 미리보기 denoising을 u번의 denoising step과 그 뒤의 한 step짜리 Tweedie 추정으로 바꿉니다. u = 0은 한 step짜리 추정값에서 바로 V를 평가한다는 뜻입니다(논문의 네 가지 방식을 이렇게 읽었습니다).

| u | Top Left: success / #Vio | Top Right: success / #Vio |
|---|---|---|
| 0 | 0.13 ± 0.15 / 12.92 | 0.06 ± 0.07 / 18.34 |
| 1 | 0.47 ± 0.24 / 3.54 | 0.33 ± 0.23 / 5.24 |
| 2 | 0.50 ± 0.30 / 3.14 | 0.45 ± 0.17 / 2.80 |
| 5 | 0.68 ± 0.23 / 1.83 | 0.65 ± 0.19 / 1.15 |
| 10 | 0.70 ± 0.22 / 1.6 | 0.81 ± 0.19 / 0.41 |

| u | Both: success / #Vio | Cluttered: success / #Vio |
|---|---|---|
| 0 | 0.0 ± 0.02 / 12.98 | 0.01 ± 0.02 / 23.19 |
| 1 | 0.32 ± 0.18 / 5.76 | 0.34 ± 0.12 / 1.35 |
| 2 | 0.50 ± 0.16 / 3.48 | 0.39 ± 0.15 / 1.11 |
| 5 | 0.82 ± 0.09 / 0.59 | 0.63 ± 0.12 / 0.65 |
| 10 | 0.84 ± 0.07 / 0.38 | 0.73 ± 0.09 / 0.49 |

![Figure 12. 왼쪽: donut에서 미리보기를 0, 1, 10, 50 step과 full denoising으로 했을 때의 data fidelity (DF), constraint alignment (CA), objective alignment (OA)를 그린 radar plot. 삼각형이 클수록 좋습니다. 가운데: Avoiding에서 u에 따른 평균 success (OA). 오른쪽: Avoiding에서 u에 따른, 논문이 "Mean CA"라고 부르는 값. (논문 그림)](fig10.jpg)

Figure 12에서 삼각형은 미리보기 step이 늘어날수록 커지고 full denoising에서 가장 큽니다. 오른쪽 막대 그래프를 읽을 때 알아 둘 점이 하나 있습니다. 표의 위반 횟수는 u가 커질수록 줄어드는데 막대는 **높아집니다**. 막대 높이는 네 시나리오 평균 위반 횟수의 역수와 일치합니다(u = 10이면 1 / 0.72 ≈ 1.39). 따라서 이 그래프에서는 높을수록 좋습니다. 이것은 우리의 해석이고, 논문은 막대를 어떻게 계산했는지 설명하지 않습니다.

표를 읽는 법은 다음과 같습니다.

- **안전은 같고, 차이는 filter가 얼마나 자주 개입하느냐입니다.** RAIL, Gibbs, JM2D는 모두 같은 외부 filter를 쓰고, 논문은 셋 다 안전을 위반하지 않았다고 밝힙니다. JM2D의 intervention rate는 모든 padding에서 가장 낮습니다. w = 0에서 약 0.15 대 0.39, w = 0.25에서 0.37 대 0.61입니다(그래프에서 읽은 값).
- **"대략 절반"은 좋은 backup에서는 맞고 약한 backup에서는 덜 맞습니다.** 0.24 대 0.52는 절반보다 조금 작습니다. 0.40 대 0.61과 0.47 대 0.72는 약 3분의 2입니다.
- **Backup이 약할수록 이득이 큽니다.** High-quality backup에서는 success가 0.94 대 0.90입니다. 약하게 만든 backup에서는 0.76 대 0.62, 0.88 대 0.60입니다. Planner가 backup이 할 수 있는 일을 감안하게 되었다는 것을 보여 주는, 이 논문의 가장 강한 근거입니다.
- **Backup 후보보다 plan 후보를 늘리는 쪽이 더 도움이 됩니다.** N / N_K 표의 모든 행에서 N = 4보다 N = 16이 좋습니다. 열을 따라 내려가면 경향이 약하고 단조롭지도 않습니다(N = 4일 때 0.300, 0.305, 0.280, 0.296, 0.270).
- **JM2D가 어디서나 가장 좋은 것은 아닙니다.** Top Left에서는 DPCC의 success가 더 높고(0.87 대 0.77) 위반도 훨씬 적습니다(0.02 대 1.13). JM2D가 projection baseline보다 "일관되게 success가 높고 constraint 위반이 적다"는 부록의 문장은 이 열에서는 성립하지 않습니다. JM2D의 강점은 더 어려운 배치에서 나타나고, Cluttered에서는 동작하는 방법이 JM2D뿐입니다.
- **이 방법의 성능은 미리보기에서 나옵니다.** u = 0이면 JM2D도 MPD나 SafeDiffuser만큼 나쁩니다(success 0.0–0.13). 이득의 대부분은 u = 5에서 10 사이에 얻어집니다.
- **작은 불일치들.** Figure 4의 캡션은 seed 5개에 각각 80 trial이라고 하고 본문은 seed마다 100번 simulation이라고 합니다. 본표의 JM2D 숫자(0.77 / 0.83 / 0.84 / 0.75)는 u = 10 행(0.70 / 0.81 / 0.84 / 0.73)보다 조금 높습니다. 본표가 더 긴 미리보기를 쓴 것으로 보이지만 논문은 밝히지 않았습니다. "CA"는 어떤 절에서는 constraint alignment(유효한 sample의 비율), 다른 절에서는 constraint adherence(위반 횟수)라고 부릅니다.

## 한계

저자들이 밝힌 것은 다음과 같습니다.

- **연산량.** Denoising step마다 그 안에서 끝까지 denoising을 한 번 더 하는 비용으로 정합성을 얻습니다. 그 추가 비용을 언제 들일 가치가 있는지는 열린 문제로 남겼습니다.
- **Planner가 feasible 영역을 이미 포함하고 있어야 합니다.** 이 방법은 planner가 생성할 수 있는 것의 가중치만 바꿉니다. Planner의 mode가 하나뿐이고 그 mode가 infeasible하면 가중치를 바꿀 대상이 없습니다. 저자들의 표현으로는 "학습한 policy의 multimodality가 줄어들면 효과가 약해집니다".
- **JM2D 자체는 hard guarantee를 주지 않습니다.** 별도의 backup 최적화가 여전히 필요합니다.

우리가 보기에 눈에 띄는 점은 다음과 같습니다.

- **실행 시간이 어디에도 없습니다.** Network 평가가 I(I + 1)/2번이고 N = 128이며 step마다 potential 평가가 N × N_K번이므로, 실제 로봇에서의 planning 주기가 아주 중요한데 보고되지 않았습니다.
- **같은 연산량을 쓴 baseline이 없습니다.** 가장 단순하고 싼 대안, 즉 기본 planner에서 plan을 많이 뽑아 filter가 받아들이는 첫 번째 것을 쓰는 방법과, network 평가와 filter 평가 횟수를 같게 맞춘 비교가 없습니다.
- **실제 로봇 결과는 정성적인 장면 하나입니다.**
- **Model-based 변수의 차원이 낮습니다.** k를 실제로 쓰는 유일한 실험에서 k는 R²입니다. k가 커질수록 등방성 Gaussian으로 k를 탐색하기가 어려워집니다.
- **빠진 설정.** λ, prior p(k), 그리고 simulation 실험의 I, N, N_K(ablation의 격자 외)가 없습니다. Backup 표에서 task horizon의 단위도 없습니다. 실제 로봇 설정표에는 sample selection strategy가 "rejection sampling"이라고 적혀 있지만 설명이 없습니다.

## 궁금할 만한 질문

**Q. Plan을 많이 뽑아서 safety filter가 받아들이는 것 하나를 쓰면 되지 않나요?**
그것이 rejection을 곁들인 sequential sampling이고, feasible한 plan이 흔할 때는 잘 동작합니다. 논문의 논지는 constraint가 빡빡하면 맞는 backup이 아예 없는 plan이 많아 sample 대부분이 버려지고, denoising 도중에 유도하는 쪽이 서로 맞는 쌍을 더 효율적으로 찾는다는 것입니다. Figure 2가 이를 보여 줍니다. 다만 같은 연산량에서의 비교는 논문에 없으므로 network 평가 한 번당 이득이 얼마나 큰지는 알 수 없습니다. 이 점은 논문이 아니라 우리의 지적입니다.

**Q. 안전 보장은 어디에서 나오나요?**
RAIL과 똑같이 model-based safety filter에서 나옵니다. JM2D의 potential은 feasible한 쌍이 나올 가능성을 높일 뿐입니다. 최종 쌍이 infeasible하면 filter의 backup이 적용됩니다. 따라서 JM2D는 시스템을 filter보다 더 안전하게 만들지 않습니다. Filter가 끼어드는 횟수를 줄입니다.

**Q. 왜 V를 noise 섞인 sample이 아니라 끝까지 denoising한 후보에서 평가하나요?**
Noise 섞인 trajectory에 충돌 검사나 reachability 분석을 적용하면 의미 없는 질문에 답하는 셈입니다. Noise가 클 때의 한 step짜리 Tweedie 추정값도 여러 plan을 뭉갠 흐릿한 평균입니다. Ablation이 그 결과를 보여 줍니다. u = 0에서 Avoiding의 success는 0.0–0.13이고 u = 10에서는 0.70–0.84까지 올라갑니다.

**Q. Classifier guidance나 MPD와는 무엇이 다른가요?**
세 가지가 다릅니다. Cost의 gradient가 필요 없고 평가만 하면 됩니다. Planner에서 뽑은 깨끗한 미리보기 sample에서 cost를 평가하므로 보정 결과가 planner의 분포 안에 머뭅니다. 그리고 plan과 함께 두 번째 변수인 model-based 출력도 denoising합니다. Potential이 분리되고 k가 없으면 규칙으로 유도하는 conditional generation이 되는데, 논문도 이를 명시합니다.

**Q. k에 왜 따로 diffusion이 필요한가요? 후보 plan마다 optimizer로 k를 풀면 안 되나요?**
최적화가 싸고 항상 해가 있다면 그래도 됩니다. 논문이 다루는 상황은 반대입니다. 많은 plan에 feasible한 k가 없고 optimizer가 non-convex일 수 있습니다. Denoising이 진행될수록 좁아지는 Gaussian에서 k를 뽑으면 "후보마다 최적화 문제를 푸는 일"이 "N × N_K개 쌍에서 J와 g를 평가하는 일"로 바뀌고, 살아남은 backup이 plan에 어디로 가야 하는지 알려 줄 수 있습니다.

**Q. 직접 해 보려면 무엇이 필요한가요?**
임의의 중간 step에서부터 돌릴 수 있는 사전 학습된 diffusion planner와, (plan, 출력) 쌍의 cost와 feasibility를 평가할 수 있는 model-based 모듈이 필요합니다. 학습은 필요 없습니다. 저자들은 기반으로 쓴 library로 Diffusers, Robomimic, Zonopy를 듭니다. 논문은 project page를 안내하고 코드 공개 여부는 밝히지 않았습니다.

## 실전 관점

**주차 스택에서의 위치.** Learned sampling planning에서 익숙한 구조입니다. 학습한 모듈이 제안하고 model-based 모듈이 결정합니다. Committed trajectory distribution planner(IROS 2023)와 LA3T\*(T-ASE 2025) 같은 learned-sampling 주차 planner에서는 network가 어디를 sampling할지 제안하고 sampling-based planner가 trajectory를 만듭니다. LA3T\*의 adaptive biasing ratio는 network의 confidence에 따라 learned sample의 비율을 정하는데, 이는 "지금 planner가 학습한 쪽을 얼마나 믿어야 하는가"에 대한 하나의 답입니다. JM2D는 반대 방향의 통로를 줍니다. 학습한 쪽이 생성하는 도중에, model-based 쪽이 각 제안으로 무엇을 할 수 있는지 보게 하는 것입니다. 주차 스택이라면 x는 diffusion planner의 trajectory, k는 비상 정지나 물러나는 기동이고, V는 둘을 현재 occupancy map에 대해 충돌 검사한 결과가 될 수 있습니다.

**실제 차에서 문제가 될 부분.**

- **실시간성.** I = 25일 때 network 평가 325번에 batch 128을 곱하고, 모든 쌍에 대한 충돌 검사까지 replanning 주기마다 해야 합니다. 논문에는 시간이 없고, 차량의 onboard 컴퓨터는 연구실 워크스테이션이 아닙니다.
- **분포의 범위.** 좁은 주차 칸에서는 feasible set이 아주 작아서 planner가 학습한 범위와 전혀 겹치지 않을 수 있습니다. JM2D는 planner가 한 번도 만든 적 없는 여러 번 꺾는 기동을 새로 만들어 내지 못합니다.
- **차량용 backup.** Point mass에는 "제동해서 정지"가 항상 가능합니다. 기둥 사이에 낀 nonholonomic 차량에서는 인증된 backup을 정의하기가 더 어렵고, V가 0인 경우가 훨씬 많아집니다.
- **보장은 filter만큼만 믿을 수 있습니다.** Reachability filter는 지도와 localization이 정확하다고 가정합니다. 주차장에서 가정할 수 없는 바로 그 부분입니다.

**일주일 안에 해 볼 실험.** k가 없는 conditional generation 특수한 경우는 규모가 작아서 해 볼 만합니다. 2D 주차장 지도에서 sampling-based 주차 planner가 만든 trajectory로 작은 diffusion planner를 학습합니다. Test time에 장애물을 추가하고, 기존 충돌 검사기를 V로 씁니다(trajectory 전체가 비어 있으면 1, 아니면 0). 미리보기는 u = 5 또는 10 step으로 구현합니다. 그다음 논문이 건너뛴 비교를 합니다. Network 평가 횟수를 같게 맞춘 단순 rejection sampling과 JM2D를 비교하고, feasible하면서 분포 안에 있는 plan의 비율을 보고합니다.

**논문 아이디어.** Model-based 변수 k를 sampling-based 주차 planner에서 나오는 것으로 삼습니다. 한 가지 후보는 target tree에서 어느 가지를 고를지, 또는 committed trajectory의 파라미터이고, V는 "sampling-based planner가 제한 시간 안에 거기에 연결할 수 있는가"입니다. 학습한 제안과 고전적인 planner의 마무리를 함께 생성하는 것이고, 지금 adaptive biasing ratio가 하는 역할을 potential이 맡게 됩니다. 미리보기를 replanning 주기에 맞을 만큼 싸게 만들 수 있는지(step 수를 줄이거나 distill한 sampler를 쓰는 방법)가 풀어야 할 기술적 질문이고, 저자들도 같은 문제를 꼽습니다.

## 용어 정리

- **Model-free / model-based**: 여기서는 dynamics나 constraint 모델을 명시적으로 갖지 않는 학습 기반 생성 planner / 명시적인 최적화 문제를 푸는 모듈.
- **Interaction potential V(x, k)**: plan x와 model-based 출력 k가 얼마나 잘 맞는지를 나타내는 0 이상의 점수. Constraint를 위반하면 0입니다.
- **Joint sampling**: x를 먼저 뽑고 k를 나중에 구하는 대신, p_θ(x)·p(k)·V(x, k)에서 x와 k를 함께 생성하는 것.
- **Score**: noise 섞인 sample의 log-density의 gradient. Denoising step이 움직이는 방향입니다.
- **Tweedie score**: 깨끗한 sample로 표현한 score, −(x_i − √α_i·x_0)/(1 − α_i).
- **Self-normalised importance sampling**: 다른 분포에서 뽑은 sample에 가중치를 주고 가중치의 합으로 나눠, 원하는 분포에 대한 평균을 추정하는 방법.
- **Safety filter / intervention**: 필요할 때 planner의 action을 인증된 backup으로 덮어쓰는 모듈 / 그렇게 덮어쓰는 일 한 번.
- **Model-Based Diffusion (MBD)**: 학습한 모델 없이 objective의 평가만으로 최적화 변수에 대해 diffusion 방식으로 sampling하는 방법.
