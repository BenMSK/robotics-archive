> **TL;DR** Demonstration으로 학습한 diffusion policy는 목표까지 가는 길을 여러 개 알고 있지만, 학습이 끝난 뒤 나타난 장애물은 전혀 모릅니다. GRACE는 denoising step마다 MPPI update를 한 번 넣어 이를 바로잡습니다. Step이 예측한 평균 주변에서 변형 1,000개를 뽑고, 충돌 여부만 알려 주는 검사로 점수를 매긴 뒤, cost로 가중한 평균 쪽으로 평균을 옮깁니다. Cost의 gradient는 필요 없습니다. 성공률은 2D 주행에서 83.3%, 시뮬레이션 7-DoF 로봇 팔에서 93.3%이고(가장 좋은 baseline은 73.3%와 86.7%), 실제 로봇 팔에서는 45번 중 43번 성공했습니다. Guidance가 없는 policy는 17번에 그쳤습니다.

| 한눈에 보기 | |
|---|---|
| **과제** | 이미 학습된 diffusion policy가 배포 시점에야 생기는 제약(새 장애물, 관절 한계, 자기 충돌)을 재학습 없이 지키게 만들기 |
| **입력 → 출력** | 현재 상태, 목표, 값만 계산할 수 있고 미분은 할 수 없는 cost → H step 길이의 action sequence |
| **핵심 아이디어** | 마지막 몇 개의 denoising step에서 "diffusion 평균 × exp(−cost/λ)"를 posterior로 보고, rollout을 MPPI 방식으로 한 번 가중 평균해 그 평균을 추정합니다 |
| **실험 환경** | 2D point-mass 주행, 시뮬레이션 7-DoF Franka Research 3 도달 과제(각 30회), 실제 FR3로 선반에 물체 놓기(45회) |
| **대표 결과** | 시뮬레이션 성공률 83.3%(2D), 93.3%(3D). 실제 로봇에서는 장애물 충돌 없이 43/45, guidance 없는 prior는 17/45 |
| **코드** | 코드와 영상이 rcilab.khu.ac.kr/grace에 있다고 논문에 적혀 있습니다 |

## 왜 이 논문인가

학습으로 만든 trajectory 생성기가 실제 로봇에서 쓸모 있으려면 학습 데이터에 없던 것에 대응할 수 있어야 합니다. 선반 옆에 놓인 상자, 선을 넘어 세운 차 같은 것들입니다. 이런 변화가 생길 때마다 재학습할 수는 없으니, 보정은 추론 시점에 해야 합니다.

Diffusion policy에서 표준적인 보정 방법은 **gradient guidance**입니다. Trajectory에 대한 cost의 gradient를 구해서 denoising step마다 cost가 낮아지는 쪽으로 조금씩 밉니다. 그러려면 cost를 미분할 수 있어야 합니다. 그런데 가장 신뢰받는 검사 가운데 상당수는 미분할 수 없습니다. 정확한 충돌 검사는 예/아니오로 답합니다. 관절 한계는 딱 잘리는 문턱값입니다. 시뮬레이터 rollout은 블랙박스입니다.

Sampling 기반 제어인 MPPI는 처음부터 gradient가 필요 없었습니다. 제어 입력 sequence를 여러 개 흩뜨려 시험해 보고 좋은 것들을 평균합니다. 이 논문은 MPPI update 한 번이 denoising step 하나에 정확히 들어맞는다는 것을 보이고, 우연히 잘 되는 요령이 아니라 왜 그것이 계산해야 할 올바른 양인지까지 설명합니다.

주차 관점에서는 두 가지 면에서 흥미롭습니다. 학습된 trajectory 분포와 고전적인 sampling 기반 보정을 결합하는 깔끔한 방법인데, 이는 learned sampling planner의 주제와 같습니다. 그리고 실패 분석에서 이 결합이 언제 통하지 않는지를 솔직하게 밝힙니다.

## 먼저 알아둘 것

- **추론 시점의 diffusion policy.** Policy는 앞으로의 action H개를 묶은 sequence U 전체를 출력합니다. 순수한 Gaussian noise U(N)에서 시작해 N번의 denoising step을 거쳐 U(0)까지 다듬습니다. Step i에서 network가 현재의 noisy sequence를 보고 평균 μ(i)를 예측하고, 다음 sequence는 그 평균 주위의 Gaussian에서 뽑습니다. 이 Gaussian의 공분산 Σ(i)는 noise schedule이 정합니다. Σ(i)는 i가 1에 가까워질수록 0으로 줄어들어서, 후반 step에서는 sequence가 거의 움직이지 않습니다.
- **Multimodal.** 장애물을 어떤 때는 왼쪽으로, 어떤 때는 오른쪽으로 지나가는 demonstration으로 학습하면 diffusion model은 두 선택지를 모두 유지합니다. 단순 회귀라면 둘을 평균해 장애물을 뚫고 가는 경로를 냈을 것입니다. 어느 mode가 나올지는 무작위 noise가 정합니다.
- **Guidance.** Network의 weight는 건드리지 않고 추론 시점에 denoising step을 바꿔 cost가 낮은 출력이 나오게 하는 방법을 통틀어 부르는 말입니다. 고전적인 형태는 평균 μ(i)에서 cost gradient의 몇 배를 빼는 것입니다.
- **MPPI (Model Predictive Path Integral control).** 기준이 되는 제어 입력 sequence에 Gaussian noise를 더해 후보 K개를 만듭니다. 모델로 각 후보를 시뮬레이션("rollout")하고 cost J를 계산합니다. 후보마다 exp(−J/λ)를 weight로 주고 정규화한 뒤, 가중 평균을 새 제어 입력 sequence로 삼습니다. Temperature λ는 가중이 얼마나 까다로운지를 정합니다. λ가 작으면 사실상 가장 좋은 sample 하나만 반영됩니다.
- **Score.** 확률 밀도에 log를 취한 것의 gradient입니다. 밀도가 높아지는 방향을 가리킵니다. "Score ascent"는 그 방향으로 한 걸음 가는 것을 말합니다.

## 문제

과제는 정해져 있습니다. 이미 학습된 diffusion prior가 있고, 배포 시점의 제약을 담은 cost J가 있습니다. 질문은 이 둘을 어떻게 결합하느냐입니다. 논문의 관련 연구와 baseline은 다음 계열로 나뉩니다.

| 접근 | 방식 | 실패하는 지점 |
|---|---|---|
| Prior가 없는 sampling planner (CEM, MPPI) | 목표 cost와 제약 cost를 sampling으로 최적화합니다 | 좋은 우회로를 모릅니다. 목표만 보는 sample은 직선에 가까운 길을 선호하고 local minimum에 갇힙니다 |
| Denoising 안에서의 gradient guidance (MPD, EDMP, DynaGuide) | Reverse mean을 매번 −∇J 방향으로 옮깁니다 | Cost를 미분할 수 있어야 합니다. Local gradient는 충돌 cost를 낮추기는 해도 지나갈 수 있는 통로로 이끌지는 못할 수 있습니다 |
| Denoising이 끝난 뒤의 최적화 (gradient 또는 MPPI) | Trajectory를 생성한 다음 다듬습니다 | 생성된 trajectory가 고정된 기준으로 남고, 처음 보는 장애물 때문에 크게 벗어나야 할 때도 벗어남이 벌점이 됩니다 |
| Loop 바깥의 evolutionary search (Diffusion-ES) | 완성된 trajectory에 점수를 매기고, 좋은 것을 일부만 다시 noise를 입혀 변형합니다 | Prior가 낸 완성 trajectory에 의존하므로 처음 보는 장애물에 적응하기 어렵습니다 |
| Denoising 안에서 최고 sample 고르기 (D-Cubed) | Step마다 cost가 가장 낮은 후보 하나만 남깁니다 | 나머지 sample의 정보를 모두 버립니다. Schedule variance가 줄어들면서 탐색도 점점 좁아집니다 |

빈 곳은 이렇습니다. Gradient 없이, denoising loop **안에서** 동작하고, sample을 **전부** 쓰며, schedule variance가 아주 작아진 뒤에도 탐색을 계속하는 방법이 필요합니다.

![Figure 1. 위: guidance가 들어간 denoising step 하나입니다. Diffusion model이 reverse mean(노란 경로)을 예측하고, 그 주변의 MPPI rollout(주황색)으로 cost를 반영한 posterior mean(청록색)을 구한 뒤, 그 근처에서 다음 iterate(자홍색)를 뽑습니다. 아래: 학습 때 없던 장애물이 있는 장면 네 개입니다. Denoising이 진행될수록 trajectory가 장애물에서 멀어지며, 진한 자홍색에서 연한 자홍색 순서로 그렸습니다. 초록색과 빨간색 표시는 출발점과 목표입니다. (논문 그림)](fig1.jpg)

## 핵심 아이디어

Figure 1의 표현대로 일을 둘로 나눕니다. "어느 길로 갈까?"는 diffusion prior가 답합니다. "어떻게 안전하게 갈까?"는 MPPI가 답합니다.

Guidance가 들어가는 denoising step에서 diffusion model이 평균을 하나 제안합니다. GRACE는 이렇게 묻습니다. 이 제안이 있고, **동시에** cost가 낮기를 원한다면 가장 좋은 평균은 무엇인가? Bayes' rule에 따르면 답은 "제안 Gaussian × exp(−cost/λ)"의 평균입니다. 이 곱은 MPPI가 평균을 내도록 설계된 분포와 꼴이 똑같습니다. 그래서 MPPI를 한 번 돌리면 그 평균을 추정할 수 있습니다. Sampling하고, rollout하고, weight를 주고, 평균합니다. 그다음 diffusion step은 보정된 평균에서 평소의 noise를 더해 계속 진행합니다.

실제로 동작하게 만드는 세부 사항이 두 가지 있습니다. Sample은 줄어드는 schedule 공분산이 아니라 별도의 더 넓은 공분산 Σg로 뽑습니다. 그리고 가장 좋은 sample 하나만 남기던 이전 연구와 달리, 모든 sample이 자기 weight만큼 기여합니다.

**비유.** 택시 기사(prior)는 역까지 가는 평소 경로 세 개를 압니다. 오늘은 도로 하나가 막혔습니다(처음 보는 장애물). 교차로마다 기사는 평소라면 꺾었을 방향을 말합니다. 정찰대 천 명이 그 방향을 조금씩 바꿔 가 보고 한 가지만 보고합니다. 막혔는지, 아닌지입니다. 기사는 막히지 않은 변형들을 평균하되 원래 직감에 가까운 쪽에 더 무게를 두고, 그대로 운전합니다. 기사는 다음 교차로에서 보정된 위치를 기준으로 다시 생각하므로, 막힌 곳을 살짝 피해 가는 데 그치지 않고 평소 경로 셋 중 다른 것으로 갈아탈 수도 있습니다.

| | Gradient guidance | Best-sample guidance | GRACE |
|---|---|---|---|
| Cost에서 필요한 것 | Gradient | 값 | 값 |
| 평균을 고치는 방법 | μ − (step 크기) · ∇J | 가장 좋은 sample로 건너뜀 | 모든 sample의 가중 평균 |
| Denoising 후반의 탐색 | Gradient 외에는 없음 | Schedule을 따라 줄어듦 | 별도의 공분산 Σg로 유지 |
| Update 후의 noise | Schedule 공분산 | — | Schedule 공분산(그대로) |

## 작동 방식

```flow
1. Prior를 offline으로 학습 | 목표를 조건으로 받는 diffusion policy가 배포 시점의 제약이 전혀 없는 demonstration으로 학습합니다.
2. Reverse mean 예측 | Denoising step i에서 network가 noise가 한 단계 줄어든 다음 action sequence의 평균 μ(i)를 냅니다.
3. 그 주변에서 rollout sampling | 넓은 Gaussian N(0, Σg)에서 K = 1,000개의 perturbation을 뽑아 μ(i)에 더하고, 각각을 rollout해서 cost J를 계산합니다.
4. Weight를 주고 평균 | exp(−J/λ)를 정규화한 weight로 perturbation을 가중 평균해 guided mean을 얻습니다.
5. 다음 iterate sampling | Guided mean 주위에서 평소의 schedule 공분산 Σ(i)로 U(i−1)을 뽑고, 남은 step에서 반복합니다.
6. 실행하고 다시 계획 | 최종 sequence의 앞쪽 H_exec개 action을 실행한 뒤, 새 상태에서 다시 계획합니다.
```

![Figure 2. 전체 pipeline입니다. 왼쪽(초록): 제약이 없는 demonstration으로 diffusion prior를 offline 학습합니다. 위(회색): 추론 때 action sequence를 U(N)에서 U(0)까지 denoising합니다. 빨간 곡선은 분포가 처음 보는 장애물(어두운 원)에서 밀려나는 모습입니다. 아래(노랑): guidance가 들어간 step 하나 안의 네 가지 연산이고, 다음 두 그림에서 확대해 봅니다. (논문 그림)](fig2.jpg)

### 1단계: Prior를 offline으로 학습

Action sequence에 대한 표준 Denoising Diffusion Probabilistic Model (DDPM)입니다. 깨끗한 demonstration U(0)는 닫힌 식으로 오염시킬 수 있습니다.

```
U(i) = sqrt(ᾱ(i)) · U(0) + sqrt(1 − ᾱ(i)) · ε,      ε ~ N(0, I)
```

ᾱ(i)는 step i까지의 noise schedule에 대해 (1 − β(j))를 모두 곱한 값이고, 1 근처에서 0 근처로 떨어집니다. 말로 하면 noisy sample은 깨끗한 sample을 줄인 것에 noise를 더한 것이고, i가 클수록 noise가 많습니다. Network ε_θ는 그 noise를 맞히도록 학습합니다.

```
L_diff = E ‖ ε − ε_θ(U(i), i) ‖²
```

여기에는 장애물이나 제약에 관한 것이 전혀 들어가지 않습니다. 논문은 이를 guidance와 무관한 prior라고 부릅니다. 2D 과제에는 planner가 생성한 demonstration 10,000개, 로봇 팔에는 장애물 없이 feedback tracking으로 만든 demonstration 20,000개를 씁니다. Backbone은 두 가지이고 둘 다 FiLM layer로 목표를 조건으로 받습니다. 하나는 1D temporal UNet, 다른 하나는 더 가벼운 1D residual CNN입니다.

### 2단계: Reverse mean 예측

생성은 이 과정을 Gaussian step으로 거꾸로 돌립니다.

```
p_θ(U(i−1) | U(i)) = N( μ(i), Σ(i) )
μ(i) = (1 / sqrt(α(i))) · ( U(i) − β(i) / sqrt(1 − ᾱ(i)) · ε_θ(U(i), i) )
```

말로 하면, 예측한 noise를 빼고 크기를 다시 맞춘 곳이 다음 sample의 중심입니다.

논문은 이것을 뒤에서 중요하게 쓰일 형태로 다시 씁니다. 예측한 noise는 상수 배만큼의 차이를 빼면 noisy 데이터 분포의 score입니다. 식으로는 s_θ = −ε_θ / sqrt(1 − ᾱ(i))입니다. 대입하면 이렇게 됩니다.

```
μ(i) ≈ U(i) + β(i) · s_θ(U(i), i)
```

즉 denoising step 하나는 근사적으로 "demonstration이 더 있을 법한 쪽으로 작게 한 걸음 가기"입니다. 이것이 diffusion을 **score ascent**로 보는 관점입니다.

### 3단계: 그 주변에서 rollout sampling

먼저 MPPI를 같은 관점으로 봅니다. 시스템 x_{t+1} = f(x_t, v_t)와 제어 입력 sequence V에 대해 rollout cost는 horizon에 걸친 running cost의 합에 terminal cost를 더한 것입니다. MPPI의 최적 분포는 다음과 같습니다.

```
q*(V) ∝ exp(−J(V) / λ) · N(V; Ũ, Σ)
```

Sequence마다 cost가 얼마나 낮은지에 따라 Gaussian을 다시 가중한 것입니다. (일반형에서는 J에 control prior 항이 더 붙습니다. 논문은 이 논증에서 그 항을 빼고, 여기서도 뺍니다.) Sample K개 V_k = U + δU_k로 추정한 평균은 이렇습니다.

```
U* = U + Σ_k w_k · δU_k,      w_k = exp(−J(V_k)/λ) / Σ_l exp(−J(V_l)/λ)
```

논문은 이것을 U* = U + Σ · ∇ log Ψ̄(U)로 쓸 수 있음을 보입니다. Ψ(U)는 U 주변 sample들의 weight exp(−J/λ)의 기댓값입니다. 이번에도 score를 따라가는 한 걸음이고, 이때의 score는 "U 근처가 얼마나 좋은가"의 score입니다. Diffusion은 있을 법한 trajectory 쪽으로, MPPI는 cost가 낮은 trajectory 쪽으로 올라가며, 둘 다 같은 종류의 걸음을 씁니다. 이 관찰이 두 분포의 곱으로 둘을 결합하는 동기가 됩니다.

**Posterior.** C를 "제약이 지켜진다"는 사건으로 두고 likelihood를 p(C | U) ∝ exp(−J(U)/λ)로 잡습니다. Reverse step 하나에 Bayes' rule을 적용하면 다음을 얻습니다.

```
π(U(i−1) | U(i), C) ∝ exp(−J(U(i−1)) / λ) · N( U(i−1); μ(i), Σ(i) )
```

말로 하면 prior가 제안한 것을 후보별 cost에 따라 다시 가중한 것입니다. 위의 q*와 꼴이 같고, Gaussian의 중심이 diffusion 평균일 뿐입니다.

**공분산을 따로 두는 이유.** 이것을 sampling으로 추정하려면 N(μ(i), Σ(i))에서 뽑아야 합니다. 그런데 Σ(i)는 denoising이 끝나 갈수록 0으로 갑니다. 그러면 모든 sample이 μ(i) 바로 위에 몰리고, μ(i)가 장애물을 통과한다면 모든 sample도 통과합니다. 다시 가중할 대상이 없습니다. 그래서 GRACE는 평균은 같고 공분산은 따로 정한 **exploration kernel**에서 sampling합니다.

```
r_g = N( μ(i), Σg(i) )
ρ(U(i−1) | U(i), C) ∝ exp(−J(U(i−1)) / λ) · N( U(i−1); μ(i), Σg(i) )
```

ρ를 **guidance posterior**라고 부릅니다. Σg가 Σ(i)보다 크면 exploration kernel은 diffusion kernel에 Gaussian noise를 더 얹어 퍼뜨린 것입니다. 중심은 같고 폭만 넓습니다. Σg = Σ(i)이면 ρ는 원래의 posterior π로 돌아갑니다. 2D의 주 결과는 Σg = diag(0.3²), λ = 0.5를 쓴 것으로 보입니다. Sensitivity 표의 첫 행이 주 결과 표의 GRACE (UNet)와 성공, 충돌 횟수가 같습니다.

Figure 2의 앞 두 칸이 이를 1차원 그림으로 보여 줍니다.

![Figure 2 아래 패널의 1)과 2). 왼쪽: diffusion reverse mean(파란 삼각형)이 처음 보는 장애물 아래에 놓여 있습니다. 오른쪽: 그 평균을 중심으로 한 넓은 exploration kernel(파란 실선)에서 MPPI sample(파란 점)을 뽑습니다. 점선은 guidance posterior, 즉 exploration kernel을 cost로 다시 가중한 것입니다. 질량이 장애물 아래가 아니라 양옆에 놓입니다. (논문 그림)](fig3.jpg)

**계산하는 cost.** Sample마다 action sequence를 rollout해서 상태 x_t를 얻고 점수를 매깁니다. 장애물 항은 다음과 같습니다.

```
J_obs = Σ_t ( 1_obs(x_t) + Σ_o ( p_o(x_t) / ℓ_o )² )
```

1_obs는 정확한 이진 충돌 indicator로, 상태 x_t가 충돌하면 1이고 아니면 0입니다. p_o = max(0, −d_o)는 signed distance d_o에서 구한 장애물 o로의 침투 깊이이고, ℓ_o는 장애물별 정규화 길이입니다. 앞부분이 진짜 제약이고, 뒷부분은 이진 항이 평평한 곳에 기울기를 만들어 주는 soft penalty입니다. 전체 cost는 이렇습니다.

```
J = w_obs · J_obs + w_prior · J_prior,      J_prior(V) = ‖ V − μ(i) ‖²
```

J_prior는 diffusion 평균에서 멀어지는 것에 벌점을 줍니다. 논문이 드는 이유는 이렇습니다. 가중 평균은 제약 cost만으로 움직이므로, 안전하지만 더는 목표로 향하지 않는 trajectory로 흘러갈 수 있습니다. Prior 항이 이를 붙잡아 둡니다. 목표 자체는 cost에 넣지 않습니다. 목표를 조건으로 받는 prior가 이미 제공하기 때문입니다. (Diffusion prior가 없는 baseline에는 그 자리에 명시적인 목표 cost를 넣습니다.) 로봇 팔에서는 장애물 항을 J_safe = w_obs J_obs + w_self J_self + w_floor J_floor + w_jl J_jl로 바꿔 자기 충돌, 바닥 접촉, 관절 한계를 더합니다. Weight 값은 논문에 없고, 전체 hyperparameter는 프로젝트 페이지를 보라고 합니다.

Sampling에 관한 세부 사항이 하나 있습니다. 각 sample은 horizon의 모든 time step에 같은 제어 perturbation을 적용합니다("single-instance sampling"). 따라서 sample 하나는 평균 sequence 전체를 일정한 offset 하나만큼 옮긴 것입니다. 이렇게 하면 rollout이 매끄럽고 sample 1,000개를 더 효율적으로 쓸 수 있습니다.

### 4단계: Weight를 주고 평균

Guidance posterior ρ에는 닫힌 식이 없습니다. J에 이진 항이 있기 때문이고, 직접 sampling할 수도 없습니다. GRACE는 ρ 전체를 표현하려 하지 않습니다. **Schedule 공분산** Σ(i)를 가진 Gaussian 가운데 ρ에 가장 가까운 것을 찾습니다.

```
U*_g = argmin over ν of  KL( ρ ‖ N(ν, Σ(i)) )
     = E_ρ[ U(i−1) ]
```

둘째 줄은 잘 알려진 사실입니다. Gaussian의 평균만 자유롭게 둘 때 forward KL을 최소로 만드는 해는 대상 분포의 평균을 그대로 가져옵니다(moment matching). 그래서 필요한 양은 ρ의 평균 하나뿐입니다. 풀어 쓰면 이렇습니다.

```
U*_g = E[ U · exp(−J(U)/λ) ] / E[ exp(−J(U)/λ) ]      단, U ~ N( μ(i), Σg(i) )
```

두 기댓값 모두 sampling하기 쉬운 exploration Gaussian에 대한 것이고, 알 수 없는 정규화 상수는 약분됩니다. 이것이 MPPI 공식입니다. Sample K개 Ū_k = μ(i) + δU_k를 쓰면 다음과 같습니다.

```
w_k = exp(−J(Ū_k)/λ) / Σ_l exp(−J(Ū_l)/λ)
Û(i−1) = μ(i) + Σ_k w_k · δU_k
```

말로 하면 perturbation의 가중 평균만큼 diffusion 평균을 옮깁니다. K가 커지면 이 추정값은 실제 posterior mean으로 수렴합니다.

작은 예를 봅니다. 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. Trajectory를 숫자 하나, 즉 diffusion 평균에서 옆으로 벗어난 정도 δ로 나타냅니다. 처음 보는 장애물이 δ가 −0.05에서 0.5인 구간을 덮고 있어서 평균 자체(δ = 0)는 충돌합니다. Sample 다섯 개를 뽑고, cost는 J = 5 · [충돌] + δ², λ = 0.5로 둡니다.

| Sample δ | 충돌? | J | exp(−J/λ) | Weight |
|---|---|---|---|---|
| −0.50 | 아니오 | 0.25 | 0.607 | 0.307 |
| −0.25 | 아니오 | 0.0625 | 0.883 | 0.447 |
| +0.10 | 예 | 5.01 | 0.00004 | ≈ 0 |
| +0.35 | 예 | 5.12 | 0.00004 | ≈ 0 |
| +0.60 | 아니오 | 0.36 | 0.487 | 0.246 |

Guided shift = 0.307 · (−0.50) + 0.447 · (−0.25) + 0.246 · (+0.60) = −0.117입니다. 평균이 장애물 안쪽에서 왼쪽 가장자리 바로 바깥으로 옮겨 갑니다. Gradient는 계산하지 않았습니다. 방향은 어떤 sample이 충돌했는지를 비교해서 나왔습니다. 맨 오른쪽의 충돌하지 않은 sample이 평균을 장애물 쪽으로 다시 끌어당긴다는 점도 눈여겨볼 만합니다. 한 step은 타협이고, 이 방법은 여러 denoising step에 걸쳐 이를 반복하는 데 기대고 있습니다.

![Figure 2 아래 패널의 3)과 4). 왼쪽: 다시 가중하면 장애물 아래의 sample은 weight를 잃고(파란 실선이 그 자리에서 꺼집니다), 가중 평균으로 guidance posterior mean(초록 삼각형)이 나옵니다. 원래 평균보다 오른쪽으로 옮겨 가 있습니다. 오른쪽: projected reverse kernel(초록 곡선)은 새 평균을 중심으로 하고 좁은 schedule 공분산을 가진 Gaussian입니다. 다음 iterate(주황색 점)를 여기서 뽑습니다. (논문 그림)](fig4.jpg)

**Effective sample size.** Weight가 w_k일 때 실질적으로 기여하는 sample 수는 보통 1 / Σ w_k²로 계산합니다. 위 표에서는 1 / (0.307² + 0.447² + 0.246²) ≈ 2.8로, 다섯 개 중 2.8개꼴입니다. 논문은 sensitivity 실험에서 이 값을 보고합니다. K = 1,000일 때 λ = 0.5에서 619, λ = 0.005에서 62, λ = 0.00005에서 1입니다. λ가 가장 작을 때의 "평균"은 sample 하나입니다.

**Gradient guidance와의 관계.** J가 매끄럽다면 평균 주변에서 선형화할 수 있습니다. J(μ + δ) ≈ J(μ) + δᵀ∇J입니다. 이를 위 식에 넣고 완전제곱 꼴로 정리하면 다음이 나옵니다.

```
U*_g ≈ μ(i) − (1/λ) · Σg(i) · ∇J
```

말로 하면, 매끄러운 cost에서는 sample의 가중 평균이 gradient step이 되고, step 크기는 sampling 공분산을 temperature로 나눈 값입니다. Σg = Σ(i)로 두면 MPD의 one-step gradient guidance와 정확히 같습니다. 즉 gradient guidance는 GRACE와 다른 방법이 아니라 GRACE의 특수한 경우입니다. 위 예의 설정에서 기울기가 ∇J = 2이고 Σg = 0.3² = 0.09, λ = 0.5이면 shift는 −(1/0.5) · 0.09 · 2 = −0.36입니다.

### 5단계: 다음 iterate sampling

Guidance가 들어간 step은 다음과 같이 뽑으면서 끝납니다.

```
U(i−1) ~ N( Û(i−1), Σ(i) )
```

Cost 정보는 평균에 실리고, 공분산은 원래의 schedule 공분산입니다. Σ(i)를 유지하면 다음 step에서 network가 받는 sample의 noise 수준이 network가 그 step에서 기대하도록 학습된 수준과 같습니다. 여기서 넓은 Σg를 쓰면 학습 때 본 어떤 것보다 noise가 많은 sequence를 network에 넣게 됩니다(전이가 "같은 schedule 공분산 계열에 남는다"는 논문의 언급에 대한 우리의 해석입니다).

Guidance는 마지막 Ng개의 denoising step에만 적용합니다. 2D 과제에서 10, 로봇 팔에서 5입니다. 그보다 앞선 iterate는 대부분 noise라서 rollout해 봐야 충돌에 대해 알려 주는 것이 거의 없고, 건너뛰면 계산도 줄어듭니다. 이 부분은 MPD를 따릅니다. 전체 denoising step 수 N은 논문에 없습니다.

### 6단계: 실행하고 다시 계획

출력 U(0)는 H step 길이입니다. 로봇은 앞쪽 H_exec개를 실행하고 다시 계획합니다. 다른 diffusion policy와 마찬가지로 receding-horizon 제어입니다.

| 설정 | 2D point mass | 7-DoF FR3 (시뮬레이션) |
|---|---|---|
| Action | 2D 속도 | 관절 증분 Δq |
| 학습 demonstration 수 | 10,000 | 20,000 |
| Planning horizon H / 실행 H_exec | 16 / 8 | 32 / 16 |
| Guidance sample K / guided step Ng | 1,000 / 10 | 1,000 / 5 |
| 목표 허용 오차 | 0.05 m | 0.03 rad |
| 시행당 step 예산 | 1,000 | 5,000 |
| 추론 시 장애물 | 고정(학습 때 봄) + 추가(처음 봄) | 무작위 6개, 전부 처음 봄 |

모든 실험은 NVIDIA GeForce RTX 4060 GPU 한 장에서 돌렸습니다.

## 예시로 따라가기

**1부. 숫자로 보는 guided step 하나.** 4단계의 표가 이 예입니다. Step 전체를 따라가면 이렇습니다. Network가 새 장애물을 통과하는 평균을 제안합니다. 넓은 Σg로 그 주변에 sample 다섯 개를 퍼뜨립니다. 두 개는 충돌해서 weight가 0에 가깝습니다. 가중 평균이 평균을 −0.117만큼 옮겨 장애물을 겨우 벗어납니다. 그 점 주위에서 작은 schedule noise로 다음 iterate를 뽑습니다. Network가 거기서부터 denoising하고, 다음 guided step이 같은 보정을 반복합니다. Best-sample 규칙이었다면 sample 하나만 믿고 평균이 δ = −0.25로 건너뛰었을 것입니다.

**2부. 논문의 실제 시행.** 과제는 이렇습니다. Franka Research 3 로봇 팔이 물체를 쥐고 있고, 선반 세 단 가운데 하나에 올려놓아야 합니다. Prior는 선반 근처에 장애물이 없는 작업 공간의 시뮬레이션 복제본에서 학습했습니다. 배포 때 선반 옆에 분홍색 상자를 놓습니다. 가장 어려운 조건, 즉 장애물 두 개가 모두 있고 목표가 맨 아래 단인 경우를 봅니다(Figure 6).

![Figure 6. 실제 실험의 세 번째 장애물 조건(분홍색 상자 두 개)입니다. (a) 로봇 팔 자세를 겹쳐 그린 실험 구성. 목표는 선반 세 단 모두에 있고, 시작 자세와 목표 위치는 좌우로 무작위로 옮깁니다. (b) GRACE: 로봇 팔이 상자를 우회해 맨 아래 단에 물체를 놓습니다. (c) Guidance가 없는 diffusion prior: demonstration에서 배운 동작을 따라가는데 그 길이 지금은 상자에 막혀 있어 실패합니다. (논문 그림)](fig9.jpg)

| 단계 | Guidance 없는 prior | GRACE |
|---|---|---|
| 계획 | Demonstration에 있던 동작 가운데 하나를 뽑아 맨 아래 단으로 향합니다 | 같은 prior가 같은 종류의 동작을 제안합니다 |
| Guided step | — | 상자, 로봇 팔 자신, 작업 공간 경계에 걸리는 rollout은 weight가 낮아지고, 평균은 step마다 걸리지 않는 쪽으로 옮겨 갑니다 |
| 실행 | 상자에 막힌 demonstration mode를 따라갑니다. 실패(패널 c). | 상자를 우회해 선반에 물체를 내려놓습니다. 성공(패널 b). |
| 이 조건의 15회 시행 | 0 / 15 | 14 / 15. 실패 한 번은 두 장애물 사이의 local minimum이었습니다 |

실제 로봇에서 추론 때 추가하는 cost 항은 장애물, 자기 충돌, 작업 공간 경계 세 가지뿐입니다. 여기서 action은 관절 configuration q와 gripper 명령이고, 물체를 놓는 동작도 외부에서 trigger하지 않고 policy가 직접 냅니다.

## 결과

**실험 설정.** 시뮬레이션 과제는 두 개이고 각각 무작위 시행 30회입니다. 2D 과제(MPD의 point-mass 환경)에서는 고정 장애물이 있는 지도로 prior를 학습하고, 테스트 때 장애물을 더 놓습니다. 3D 과제에서는 무작위로 놓인 장애물 여섯 개 사이에서 로봇 팔이 목표 관절 configuration에 도달해야 하고, prior는 이 장애물을 하나도 본 적이 없습니다. Timeout과 안전 위반 없이 허용 오차 안으로 목표에 도달하면 성공입니다. Planner가 계산하는 동안 시뮬레이션 시간은 흐르지 않습니다.

![Figure 3. 두 시뮬레이션 과제입니다. (a) 2D 주행: 회색 장애물은 학습 때 있었고 빨간 장애물은 추론 때만 추가됩니다. (b) 무작위로 놓인 장애물 사이의 FR3 로봇 팔. 장애물은 모두 추론 때 처음 나타납니다. (논문 그림)](fig5.jpg)

Baseline은 다음과 같습니다. **CEM**, **MPPI**, **DA-MPPI**(sampling variance를 anneal하는 MPPI)는 diffusion prior를 쓰지 않습니다. **GG-DP**는 MPD를 따라 denoising 안에서 gradient guidance를 하고, **PO-Grad**는 denoising이 끝난 뒤 gradient를 적용합니다. **PO-MPPI**는 denoising이 끝난 뒤 MPPI를 적용합니다. **Diffusion-ES**는 loop 바깥의 evolutionary search입니다. D-Cubed에서 착안한 **CEM-DP**는 denoising 안에서 cost가 가장 낮은 후보를 남깁니다. Diffusion 계열 baseline은 모두 GRACE와 같은 UNet prior를 쓰고, guidance 방법은 모두 같은 횟수 Ng만큼 guidance update를 하며, sampling 방법은 모두 K = 1,000을 씁니다.

**2D 주행 (30회).** 경로 길이는 성공한 시행만 평균한 값입니다.

| 방법 | 성공 | 충돌로 인한 실패 | 경로 길이 (m) |
|---|---|---|---|
| CEM | 8/30 (26.7%) | 0 | 1.247 ± 0.143 |
| MPPI | 8/30 (26.7%) | 0 | 1.241 ± 0.123 |
| DA-MPPI | 8/30 (26.7%) | 0 | 1.233 ± 0.120 |
| GG-DP | 18/30 (60.0%) | 12 | 2.302 ± 1.115 |
| PO-Grad | 18/30 (60.0%) | 12 | 2.657 ± 1.021 |
| PO-MPPI | 22/30 (73.3%) | 2 | 2.546 ± 1.340 |
| Diffusion-ES | 7/30 (23.3%) | 23 | 2.700 ± 0.832 |
| CEM-DP | 15/30 (50.0%) | 15 | 1.882 ± 0.636 |
| **GRACE (CNN)** | **25/30 (83.3%)** | 2 | 3.158 ± 1.379 |
| **GRACE (UNet)** | **25/30 (83.3%)** | 1 | 2.688 ± 1.224 |

**7-DoF 로봇 팔 (30회).** 실패는 원인별로 나눴고 시간 단위는 밀리초입니다.

| 방법 | 성공 | 실패: 장애물 / 자기 충돌 / 관절 한계 / 바닥 / timeout |
|---|---|---|
| CEM | 24/30 (80.0%) | 1 / 0 / 0 / 0 / 5 |
| MPPI | 23/30 (76.7%) | 2 / 0 / 5 / 0 / 0 |
| DA-MPPI | 23/30 (76.7%) | 6 / 0 / 0 / 0 / 1 |
| GG-DP | 13/30 (43.3%) | 8 / 2 / 3 / 1 / 3 |
| PO-Grad | 13/30 (43.3%) | 5 / 1 / 6 / 1 / 4 |
| PO-MPPI | 26/30 (86.7%) | 3 / 1 / 0 / 0 / 0 |
| Diffusion-ES | 12/30 (40.0%) | 16 / 0 / 0 / 2 / 0 |
| CEM-DP | 10/30 (33.3%) | 16 / 1 / 1 / 2 / 0 |
| **GRACE (CNN)** | **27/30 (90.0%)** | 2 / 0 / 0 / 0 / 1 |
| **GRACE (UNet)** | **28/30 (93.3%)** | 1 / 0 / 0 / 0 / 1 |

| 방법 | 계산 시간 (ms) | 그중 guidance (ms) |
|---|---|---|
| CEM | 153.45 ± 2.55 | — |
| MPPI | 29.88 ± 0.49 | — |
| DA-MPPI | 154.22 ± 2.49 | — |
| GG-DP | 1059.03 ± 7.98 | 644.57 ± 4.95 |
| PO-Grad | 956.02 ± 7.24 | 546.50 ± 3.12 |
| PO-MPPI | 629.35 ± 9.25 | 181.45 ± 1.68 |
| Diffusion-ES | 1664.35 ± 6.72 | 217.87 ± 0.70 |
| CEM-DP | 600.97 ± 16.19 | 181.55 ± 1.63 |
| GRACE (CNN) | 258.14 ± 2.92 | 181.66 ± 1.51 |
| GRACE (UNet) | 597.72 ± 7.87 | 181.36 ± 1.18 |

![Figure 5의 앞 세 장면(0 s, 1.5 s, 3 s). 시뮬레이션 로봇 팔에서의 GRACE (UNet)입니다. 낮은 자세에서 시작해 팔을 들고, 구와 판 사이로 뻗어 나갑니다. (논문 그림)](fig7.jpg)

![Figure 5의 뒤 두 장면(4.5 s, 6 s). 로봇 팔이 오른쪽 판 위로 뻗었다가 목표 configuration에 자리 잡습니다. 안전 제약은 하나도 어기지 않습니다. (논문 그림)](fig8.jpg)

**2D에서 GRACE (UNet)의 sensitivity.** 설정을 한 번에 하나씩 바꿨습니다.

| Update 규칙 | λ | Σg | K | 성공 / 충돌 / timeout |
|---|---|---|---|---|
| Weighted | 0.5 | diag(0.3²) | 1,000 | 25 / 1 / 4 |
| Weighted | 0.005 | diag(0.3²) | 1,000 | 21 / 2 / 7 |
| Weighted | 0.00005 | diag(0.3²) | 1,000 | 22 / 7 / 1 |
| Best sample | — | diag(0.3²) | 1,000 | 21 / 9 / 0 |
| Weighted | 0.5 | diag(0.3²) | 300 | 22 / 2 / 6 |
| Weighted | 0.5 | diag(0.3²) | 50 | 19 / 2 / 9 |
| Weighted | 0.5 | diag(0.1²) | 1,000 | 17 / 13 / 0 |
| Weighted | 0.5 | diag(0.7²) | 1,000 | 2 / 0 / 28 |

![Figure 4. 2D에서의 multimodality입니다. (a) 성공이 한 번이라도 있는 출발–목표 쌍에 대해, 쌍마다 나온 서로 다른 trajectory mode 수의 평균. (b) GRACE (UNet)가 한 쌍에 대해 만든 mode 세 개. 청록색 경로는 빨간 장애물의 왼쪽으로 돌고, 점선 두 경로는 오른쪽으로 지나가는데 하나는 바짝, 하나는 크게 돕니다. (논문 그림)](fig6.jpg)

**실제 로봇 (방법당 45회).** 세 가지 장애물 조건마다 선반 단별로 5회씩 시행했습니다.

| 조건 | Guidance 없는 prior (UNet) | GRACE (UNet) |
|---|---|---|
| 선반 왼쪽에 낮은 장애물 | 7/15 | 14/15 |
| 오른쪽에 높은 장애물 | 10/15 | 15/15 |
| 둘 다 | 0/15 | 14/15 |
| 합계 | 17/45 | 43/45 |

숫자를 읽는 법:

- **Prior는 미로에서 중요하고, 로봇 팔에서는 덜 중요합니다.** 2D에서 prior가 없는 planner는 시행의 26.7%만 성공하고 충돌은 한 번도 없습니다. 장애물 앞의 local minimum에서 멈추기 때문입니다. 경로가 짧은 것(약 1.24 m)은 쉬운 configuration만 풀었기 때문입니다. 목표에 비교적 곧장 갈 수 있는 로봇 팔에서는 같은 planner들이 76.7–80.0%에 이릅니다.
- **Gradient guidance는 충돌합니다.** GG-DP와 PO-Grad는 2D에서 30회 중 12회를 충돌로 잃고, 로봇 팔에서는 43.3%에 그치며 실패가 모든 제약 유형에 퍼져 있습니다. 논문의 해석은 이렇습니다. Local gradient는 cost를 낮추기는 해도 통로로 이끌지 못하고, 여러 안전 gradient를 한 방향으로 합치면 서로 충돌할 수 있습니다. 한 가지 유의할 점은 3D에서 gradient 방법은 매끄럽게 근사한 형상을 쓰고 sampling 방법은 정확한 형상을 쓴다는 것입니다.
- **Loop 안이 loop 뒤보다 낫고, 차이는 주로 2D에서 납니다.** PO-MPPI는 guidance 시간이 같은데도(약 181 ms) 2D에서 73.3%로 GRACE의 83.3%에 못 미치고, 로봇 팔에서는 86.7%로 GRACE의 90.0–93.3%에 못 미칩니다. 아예 다른 우회로가 필요한 곳에서 차이가 더 큽니다.
- **고르는 것보다 평균하는 것이 낫습니다.** Best-sample 규칙은 충돌이 9회이고 weighted 규칙은 1회입니다. CEM-DP는 30회 중 15회를 충돌로 실패합니다.
- **Σg는 좋은 범위가 좁습니다.** diag(0.1²)에서는 충돌이 13회입니다(탐색 부족). diag(0.7²)에서는 충돌이 없지만 30회 중 28회가 timeout입니다(perturbation이 너무 넓어 수렴하지 못함).
- **Sample이 줄면 timeout이 늘어납니다.** K = 300에서 22/30, K = 50에서 19/30이고, timeout은 4회에서 6회, 9회로 늘어납니다.
- **Multimodality는 유지되지만 단서가 붙습니다.** Prior가 없는 planner는 mode가 하나입니다. 논문이 본문에 밝힌 값은 Diffusion-ES 1.78, GRACE (CNN) 2.40, GRACE (UNet) 3.70입니다. 그림에서 읽으면 GG-DP, PO-Grad, PO-MPPI, CEM-DP는 약 2.7에서 3.3 사이입니다. 따라서 GRACE (UNet)가 가장 높지만 GRACE (CNN)는 baseline 여러 개보다 낮습니다.
- **경로가 길다고 계획이 나쁜 것은 아닙니다.** GRACE의 성공 경로가 가장 깁니다(2.69–3.16 m). 논문은 우회가 필요한 더 어려운 configuration을 풀었기 때문이라고 설명합니다.
- **속도.** Guidance 자체는 약 181 ms입니다. 나머지는 denoiser의 몫으로, 전체 시간은 UNet에서 598 ms, CNN에서 258 ms입니다. 기본 MPPI는 30 ms입니다.
- **Execution horizon.** GRACE (UNet)는 H_exec가 8, 16, 32일 때 모두 93.3%를 유지합니다. 장면이 정적이라서 덜 자주 다시 계획해도 여기서는 손해가 없습니다.
- **하드웨어.** GRACE의 45회 시행 가운데 장애물 충돌은 한 번도 없습니다. 실패 두 번은 물체를 잘못 놓은 경우(장애물은 피했습니다)와 두 장애물 사이의 local minimum입니다. Guidance가 없는 prior는 학습한 동작 가운데 하나가 우연히 막히지 않은 경우에만 성공합니다.

## 한계

- **저자들이 밝힌 한계: 거의 모든 sample이 infeasible하면 실패합니다.** Rollout이 거의 전부 제약을 어기면 평균을 충돌에서 끌어낼 sample이 남지 않습니다. 시뮬레이션에서 남은 실패가 이 경우이거나 step 예산이 바닥난 경우입니다. 하드웨어에서는 시행 하나가 장애물 사이의 local minimum에서 끝났습니다.
- **테스트 규모가 작습니다.** 시행이 30회라서 한 번이 3.3%p이고, 83.3%와 73.3%의 차이는 시행 세 번입니다. 하드웨어는 칸마다 5회입니다.
- **보장이 아닙니다.** 충돌 검사는 cost로 들어갑니다. 출력은 가중 평균을 낸 뒤 무작위로 한 번 뽑은 것이므로, 최종 sequence가 충돌하지 않도록 강제하는 장치가 없습니다. 2D 결과에도 충돌 실패가 1–2회 남아 있습니다.
- **양쪽으로 갈린 posterior의 평균은 가운데에 놓일 수 있습니다(우리의 해석).** 충돌하지 않는 sample이 장애물 양쪽에 있으면 그 평균은 둘 사이, 즉 장애물 위에 떨어질 수 있습니다. 위의 예에서 평균이 끌려가는 것이 이 현상입니다. 이 방법은 prior 항, step의 반복, 그리고 한쪽을 택해 주는 denoiser에 기대고 있습니다. Figure 2가 바로 그런 봉우리 두 개짜리 posterior를 그리고 있습니다.
- **정적인 장면입니다.** 장애물이 움직이지 않고, 계획하는 동안 시뮬레이션 시간이 멈춥니다. 계획 한 번에 258–598 ms가 걸리므로 움직이는 장애물은 다른 문제가 됩니다. 하드웨어에서는 최근 추론 시간을 보고 다음 계획을 미리 시작합니다.
- **튜닝.** Σg의 좋은 범위가 좁고, weight w_obs, w_prior와 길이 ℓ_o는 논문에 없습니다. N도 나와 있지 않습니다.
- **Baseline은 저자들이 구현한 버전입니다.** CEM-DP는 D-Cubed에서, DA-MPPI는 DIAL-MPC에서 "착안한" 것입니다. 3D에서 gradient baseline은 sampling 방법과 다른(매끄럽게 근사한) 형상을 보므로, 이 비교에는 방법의 차이와 cost의 차이가 섞여 있습니다.
- **하드웨어 비교 대상은 guidance 없는 prior뿐입니다.** Guidance를 쓰는 baseline은 실제 로봇에서 하나도 돌리지 않았습니다.
- **모델과 장애물 정보가 주어져 있다고 가정합니다.** Rollout에는 forward model(여기서는 단순한 kinematics)이 필요하고, cost에는 추론 시점의 장애물 형상이 필요합니다. 장애물을 어떻게 인식하는지는 논문의 범위 밖입니다.

## 궁금할 만한 질문

**Q. Cost가 예/아니오뿐이라면 보정 방향은 어디서 나오나요?**
여러 sample을 비교하는 데서 나옵니다. 충돌하는 sample은 weight가 거의 없어지고 충돌하지 않는 sample은 weight를 유지하므로, perturbation의 가중 평균이 막히지 않은 쪽을 가리킵니다. 함숫값만으로 만든 gradient 추정인 셈입니다. 논문은 이를 정확히 보입니다. 매끄러운 cost에서는 같은 평균이 1차 근사로 −(1/λ) · Σg · ∇J와 같습니다.

**Q. 완성된 diffusion 출력에 MPPI를 돌리기만 하면 안 되나요?**
그것이 PO-MPPI baseline이고 sampling 비용은 같습니다. 2D에서 73.3%로, GRACE의 83.3%에 못 미칩니다. 논문의 설명은 이렇습니다. 완성된 trajectory는 고정된 기준으로 남아 거기서 벗어나면 벌점을 받습니다. 반면 loop 안에서는 보정된 iterate가 매번 denoiser로 다시 들어가므로, denoiser가 demonstration에 있던 다른 우회로로 옮겨 갈 수 있습니다. 조금만 변형해도 충분한 로봇 팔에서는 차이가 더 작습니다(86.7% 대 90.0–93.3%).

**Q. 왜 Σg로 sampling하고 나서 Σ(i)로 noise를 더하나요? 공분산이 왜 두 개인가요?**
하는 일이 다릅니다. Σg는 정찰대가 얼마나 멀리 살펴보는지를 정하고, Σ(i)가 거의 0이 되는 denoising 후반에도 넓게 유지되어야 합니다. Σ(i)는 network가 다음 입력에서 기대하는 noise입니다. CEM-DP는 schedule variance로 sampling하고 2D에서 충돌 실패가 15회입니다. GRACE도 Σg = diag(0.1²)로 두면 같은 증상(충돌 13회)이 나타납니다.

**Q. Sample이 이미 prior 평균을 중심으로 뽑히는데 cost에 prior 항을 왜 또 넣나요?**
논문이 드는 이유는 제약 cost만으로는 평균이 안전하지만 목표로 나아가지 않는 trajectory로 옮겨 갈 수 있다는 것입니다. 동작 원리에 대한 우리의 해석은 이렇습니다. 공분산이 Σg인 Gaussian에 exp(−w_prior ‖δ‖²/λ)를 곱하는 것은 더 좁은 Gaussian으로 가중하는 것과 같습니다. 즉 넓게 탐색하되 가까운 sample을 더 믿는 방식입니다.

**Q. 실시간 제어에 쓸 만큼 빠른가요?**
RTX 4060에서 로봇 팔의 계획 한 번은 CNN으로 258 ms, UNet으로 598 ms입니다. 이 가운데 181 ms가 guided step 5번에 걸쳐 rollout 1,000개씩을 평가하는 guidance입니다. 정적인 장면에서 action을 묶음 단위로 실행하는 데는 받아들일 만하고, 실험한 것도 그 경우입니다. MPPI의 30 ms와는 거리가 멀고, 시뮬레이션은 계획 시간에 아무 불이익도 주지 않습니다.

**Q. D-Cubed나 Diffusion-ES와는 무엇이 다른가요?**
D-Cubed도 denoising loop 안에서 동작하지만 cost가 가장 낮은 후보 하나만 다음으로 넘깁니다. Diffusion-ES는 loop 바깥에서 완성된 trajectory를 다룹니다. GRACE는 loop 안에 머물면서 모든 sample을 weight로 평균하고, 별도의 exploration 공분산을 쓰며, 그 평균이 무엇을 추정하는지 알려 주는 유도 과정(posterior, KL projection, moment matching)을 갖추고 있습니다.

**Q. 내 로봇에서 해 보려면 무엇이 필요한가요?**
Action sequence를 출력하는 학습된 diffusion policy, action을 상태로 rollout할 forward model, 빠른 충돌 또는 제약 검사, 그리고 guided step마다 rollout 약 1,000개를 평가할 수 있는 GPU가 필요합니다. 재학습도, 미분 가능한 cost도 필요 없습니다. 논문은 코드와 전체 hyperparameter가 프로젝트 페이지에 있다고 합니다.

## 실전 관점

**주차 스택에서의 위치.** "학습된 분포가 제안하고 고전적인 sampling이 보정한다"는 분업은 committed trajectory 분포를 학습하는 planner(IROS 2023)나 LA3T\*(T-ASE 2025)와 같은 생각이고, 역할 배치만 다릅니다. 그쪽은 sampling 기반 planner가 학습된 분포에서 sample을 뽑게 합니다. GRACE는 학습된 생성기를 denoising step마다 sampling 기반 제어기로 보정합니다. 주차 스택 입장에서 실용적인 매력은 cost 인터페이스입니다. 직사각형 차체와 occupancy grid의 충돌 검사, 연석 flag, "이 선을 넘지 말 것" 같은 규칙을 매끄러운 대체 함수 없이 있는 그대로 쓸 수 있습니다.

**실제 차에서 문제가 될 부분.**

- **좁은 공간.** 저자들이 직접 밝힌 실패 경우가 "거의 모든 rollout이 제약을 어길 때"입니다. 빠듯한 주차 칸이나 좁은 통로는 애초에 그런 경우입니다. 평균 하나 주변의 Gaussian perturbation으로는 feasible한 여러 번 꺾는 주차 기동이 거의 나오지 않을 것입니다.
- **보장이 없습니다.** 안전한 trajectory들의 가중 평균은 그 자체로 검사되지 않습니다. 마지막에 충돌 검사를 한 번 더 하고 그 뒤에 fallback planner를 둬야 합니다.
- **Sampling 방식.** Horizon 전체에 일정한 offset 하나를 주는 방식은 짧은 도달 동작에는 맞습니다. 기어를 바꾸는 주차 기동에는 horizon을 따라 달라지는 perturbation이 필요합니다.
- **계산량.** 데스크톱 GPU에서 계획 한 번에 258–598 ms이고 guided step마다 rollout이 1,000개입니다. 온보드 예산을 한참 넘고, 그동안 장면이 멈춰 있어야 합니다.
- **움직이는 대상.** 실험은 모두 정적입니다. 다른 차와 보행자를 다루려면 rollout cost 안에 예측이 들어가야 합니다.
- **인식.** 장애물 형상이 주어져 있습니다. 주차장에서는 완벽하지 않은 지도에서 나옵니다.

**일주일 안에 해 볼 실험.** 공개된 2D point-mass 코드를 그대로 쓰되 두 가지만 바꿉니다. Rollout의 point mass를 kinematic bicycle model로 바꾸고, 원과 상자를 occupancy grid에 대한 직사각형 footprint 검사(이진 검사만)로 바꿉니다. 장애물이 없거나 드문 주차장에서 sampling 기반 주차 planner가 만든 경로로 prior를 학습한 뒤, 테스트 때 처음 보는 주차 차량을 추가합니다. Guidance 없는 prior, GRACE, 그 planner를 성공률, 충돌, 시간으로 비교합니다. Guided step마다 effective sample size를 기록해서 좁은 틈 앞에서 이 값이 어떻게 변하는지도 봅니다.

**논문 아이디어.** Effective sample size는 공짜로 얻는 신뢰도 신호입니다. 이 값이 무너지면 prior와 제약이 서로 어긋난다는 뜻입니다. LA3T\*는 이미 network의 confidence에 따라 biasing ratio를 조절합니다. Effective sample size가 떨어질 때 Σg를 조절하거나 target tree 탐색으로 넘기는 planner를 만들면, 저자들이 보고한 좁은 공간에서의 실패를 정면으로 다루게 되고 diffusion guidance와 adaptive learned sampling을 자연스럽게 잇게 됩니다. 두 번째 방향은 nonholonomic 기동에 맞게 구조를 준 perturbation입니다. 일정한 action offset이 아니라 curvature나 target tree의 가지 위에서 sampling하는 것입니다.

## 용어 정리

- **Diffusion policy**: Gaussian noise를 여러 step에 걸쳐 denoising해서 action sequence를 만드는 policy. Demonstration으로 학습합니다.
- **Reverse mean μ(i)**: Denoising step i에서 noise가 한 단계 줄어든 다음 sequence를 뽑는 Gaussian의 중심.
- **Guidance**: 재학습 없이 추론 시점에 denoising step을 바꿔 cost가 낮은 출력이 나오게 하는 것.
- **MPPI**: 흩뜨린 제어 입력 sequence들을 exp(−cost/λ) weight로 평균하는 sampling 기반 제어.
- **Temperature λ**: Weight가 낮은 cost를 얼마나 날카롭게 선호하는지 정하는 값. 아주 작으면 평균이 가장 좋은 sample 하나로 줄어듭니다.
- **Guidance covariance Σg**: Guidance에 쓰는 sample의 퍼짐 정도. Diffusion schedule과 따로 정합니다.
- **Guidance posterior**: Reverse mean 주위의 exploration Gaussian을 exp(−cost/λ)로 다시 가중한 분포. GRACE는 이 분포의 평균을 추정합니다.
- **Forward-KL projection (moment matching)**: 어떤 분포를 공분산이 고정된 Gaussian으로 근사하는 것. 결국 그 분포의 평균을 가져오는 것과 같습니다.
- **Effective sample size**: 1 / Σ w_k². 가중 평균에 실제로 기여하는 sample의 수.
