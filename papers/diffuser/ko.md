> **TL;DR** Diffuser는 trajectory 전체를 생성하는 diffusion model입니다. 무작위 노이즈에서 출발해 plan에 들어 있는 모든 state와 action을 동시에 denoising하므로, 계획을 세우는 일이 곧 sampling이 됩니다. 시작점과 목표는 "inpainting"으로 고정하고, reward는 이미지 생성의 classifier guidance처럼 gradient로 sample을 원하는 쪽으로 밀어 줍니다. Sparse reward 문제인 Maze2D benchmark에서 평균 119.5점을 얻어 model-free baseline 중 가장 좋은 방법(47.0점)을 크게 앞서고, 목표나 reward가 바뀌어도 다시 학습할 필요가 없습니다.

> **고전인 이유:** 저자들이 아는 한 diffusion model을 의사결정 문제에 쓴 첫 논문이고, 지금 모두가 쓰는 표현을 이 논문이 정했습니다. Trajectory를 이미지처럼 다루고, 제약 조건은 inpainting으로, 비용은 guidance로 넣는다는 틀입니다. Diffusion Policy, Decision Diffuser, 요즘의 diffusion 기반 주행 planner와 motion planner가 모두 이 틀 위에 서 있습니다.

| 한눈에 보기 | |
|---|---|
| **과제** | Offline 데이터 기반 planning. 기록된 데이터만으로 학습해, 실행 시점에 정한 목표나 reward에 맞는 state-action trajectory를 만듭니다 |
| **입력 → 출력** | 현재 state(필요하면 목표나 reward guide 추가) → state와 action T개로 이루어진 plan 전체 |
| **핵심 아이디어** | Trajectory 전체에 대한 diffusion model을 학습하고 denoising으로 계획합니다. 알고 있는 state는 inpainting으로 고정하고, reward 쪽으로는 gradient로 밉니다 |
| **실험 환경** | Maze2D / Multi2D 주행, Kuka block stacking, D4RL locomotion. 모두 시뮬레이션입니다 |
| **대표 결과** | Maze2D 평균 119.5 (IQL 47.0), Multi2D 평균 129.4 (IQL 16.9). 같은 모델을 다시 학습하지 않고 씁니다 |
| **코드** | diffusion-planning.github.io에 코드와 시각화가 공개되어 있습니다 |

## 왜 이 논문인가

2026년에 우리가 읽는 planning 논문의 절반에는 "diffusion"이 등장합니다. Sampling-based planner용 learned sampler, 주행 planner, manipulation policy가 다 그렇습니다. 이 논문들은 대부분 Diffuser에서 세 가지를 가져옵니다. Trajectory 전체를 한 번에 생성하고, sample의 일부를 덮어써서 시작점과 목표를 고정하고, gradient로 sample을 비용이 낮은 쪽으로 밉니다.

Learned-sampling 주차 planner와도 바로 이어집니다. Committed trajectory 분포를 학습하는 planner(IROS 2023)는 committed trajectory의 분포를 학습해 두고 sampling-based planner가 그 분포에서 sample을 뽑습니다. 언젠가 이 network를 diffusion model로 바꾼다면, 그런 모델이 무엇을 해 줄 수 있고 무엇은 해 주지 못하는지를 이 논문에서 확인할 수 있습니다.

Diffusion의 동작 원리를 처음 배우기에도 가장 쉬운 논문입니다. 데이터가 이미지가 아니라 짧은 숫자 배열이어서, 세 가지 연산(노이즈 섞기, 노이즈 걷어 내기, 방향 틀기)을 계산기 하나로 따라가 볼 수 있습니다. 이 글에서 세 가지를 모두 숫자로 따라갑니다.

![Figure 1. 논문의 아이디어를 한 장으로 보여 주는 그림. 왼쪽: gripper와 블록 사이에 흩어진 노이즈 점 구름. 가운데: denoising이 어느 정도 진행된 상태. 오른쪽: 깔끔한 reaching trajectory. 실선 화살표(왼쪽에서 오른쪽)가 학습한 denoising step p_θ(τⁱ⁻¹ | τⁱ)이고, 점선 화살표(오른쪽에서 왼쪽)가 정해진 규칙대로 노이즈를 섞는 step q(τⁱ | τⁱ⁻¹)입니다. (논문 그림)](fig6.jpg)

## 먼저 알아둘 것

- **Trajectory optimization (궤적 최적화).** Dynamics model s_{t+1} = f(s_t, a_t)와 reward r(s_t, a_t)가 있을 때, horizon T 동안 reward의 합이 가장 커지는 action 열을 찾는 문제입니다. Model predictive control (MPC)은 이 과정을 되풀이합니다. 계획을 세우고, 첫 action만 실행하고, 다시 계획합니다. 이 반복을 receding-horizon control이라고도 부릅니다.
- **Shooting 방식 (random shooting, CEM, MPPI).** 가장 단순한 최적화 방법입니다. Action 열을 여러 개 뽑아 모델로 각각 굴려 본 뒤 결과가 좋은 것을 남기거나 가중치를 더 줍니다. Reward가 멀리 있는 목표에서만 나오면 실패합니다. 뽑은 rollout 중에 목표까지 닿는 것이 하나도 없어서 모든 sample이 0점이고, 그러면 더 나은 쪽으로 고쳐 갈 기준이 없기 때문입니다.
- **Offline reinforcement learning (오프라인 강화학습)과 D4RL 점수.** Offline RL은 환경과 새로 상호작용하지 않고 과거에 기록해 둔 데이터만으로 controller를 학습합니다. D4RL은 이 분야의 표준 benchmark입니다. 점수는 **정규화**된 값입니다. 무작위 policy가 0점, 기준이 되는 전문가가 100점이므로, 120점은 "점수 기준을 정한 전문가보다 낫다"는 뜻입니다.
- **Gaussian 노이즈.** N(0, 1)에서 뽑은 난수 ε은 대부분 0 근처이고 ±3을 넘는 일은 드뭅니다. "크기 σ의 노이즈를 섞는다"는 x + σ·ε을 뜻합니다. σ가 아주 작으면 x는 거의 그대로입니다. σ가 x보다 훨씬 크면 결과는 x의 흔적이 거의 없는 노이즈입니다.
- **Diffusion model의 두 방향.** **Forward**(노이즈를 섞는) 방향은 정해진 규칙이고 학습이 필요 없습니다. 실제 데이터에 Gaussian 노이즈를 조금씩 N번 섞어서 노이즈만 남게 합니다. **Reverse**(denoising) 방향은 학습합니다. Network가 노이즈 섞인 sample을 보고 그 안의 노이즈를 추정하면 그만큼을 조금 걷어 낼 수 있습니다. 생성할 때는 순수한 노이즈에서 시작해 reverse step을 N번(수십에서 수백 번) 적용합니다. 그러면 학습 데이터에서 새로 뽑은 것 같은 sample이 나옵니다.
- **두 개의 시계.** 이 논문에는 "시간"이 두 가지 있습니다. **Planning timestep** t(아래 첨자)는 trajectory를 따라 흐릅니다. s₀, s₁, …, s_T입니다. **Diffusion step** i(위 첨자)는 trajectory 전체에 노이즈가 얼마나 섞여 있는지를 셉니다. τᴺ은 순수한 노이즈이고 τ⁰은 깨끗한 trajectory입니다. Denoising 한 step은 i를 1 줄이면서 모든 t를 한꺼번에 고칩니다.
- **Classifier guidance와 inpainting.** 둘 다 이미지 생성에서 온 기법입니다. Guidance는 denoising step마다 classifier의 gradient 방향으로 sample을 조금씩 밀어서, 아무 이미지가 아니라 "고양이" 이미지가 나오게 합니다. Inpainting은 일부 픽셀을 알려진 값으로 고정해 두고 나머지를 모델이 어울리게 채우도록 하는 방법입니다.

## 문제

데이터로 제어를 배우는 고전적인 방법은 "모델을 학습하고, 그 모델로 계획한다"입니다. 논문은 이 조합이 설명처럼 잘 동작하는 경우가 드물다는 데서 출발합니다.

| 접근 | 동작 방식 | 실패하는 지점 |
|---|---|---|
| 학습한 one-step 모델 + 강력한 optimizer | 학습한 모델 안에서 reward가 최대인 action을 탐색 | 모델의 오차를 파고듭니다. 그렇게 나온 plan은 "최적 trajectory보다 adversarial example에 가깝습니다". |
| 학습한 모델 + shooting (random shooting, CEM, MPPI) | Action 열을 뽑아 굴려 보고 좋은 것을 남김 | 멀리 보지 못합니다. Reward가 먼 목표에서만 나오면 sampling으로는 거의 찾지 못합니다. One-step 오차도 rollout을 따라 쌓입니다. |
| Model-free offline RL (CQL, IQL) | 데이터셋에서 value function이나 policy를 학습 | 수백 step에 걸친 credit assignment가 어렵고, policy가 reward 하나, 목표 하나에 묶입니다. |

논문의 진단은 이렇습니다. 모델은 다음 state를 맞히도록 만들어졌고, planner는 완벽한 모델이 있다고 가정하고 만들어졌습니다. 둘 다 상대를 염두에 두고 설계되지 않았습니다. 논문은 그 결과 실제 model-based RL 방법들이 trajectory optimization보다 model-free 쪽 도구(value function, policy gradient)를 더 많이 빌려 쓰고, online으로 계획하는 방법들은 모델의 오차를 파고드는 문제를 피하려고 random shooting이나 CEM처럼 단순한 gradient-free optimizer에 머문다고 지적합니다.

시간 순서에 관한 지적도 있습니다. Dynamics 예측은 **인과적**(causal)입니다. 현재는 과거에서 정해집니다. 반면 계획은 **반인과적**(anti-causal)일 수 있습니다. 지금 무엇을 할지는 나중에 어디에 있고 싶은지에 달려 있습니다. 목표 s_T가 주어지면 다음 state s₁은 s₀뿐 아니라 s_T에도 좌우됩니다. State를 시간 순서대로 생성하는 모델은 이런 문제에 맞지 않는 구조입니다. s₁을 쓰는 시점에는 plan의 반대쪽 끝을 아직 "보지" 못했기 때문입니다.

논문은 계획에 쓸 모델이 갖춰야 할 조건을 네 가지로 정리합니다.

- 결과물이 controller이므로 action이 state만큼 중요합니다.
- One-step 오차보다 긴 horizon에서의 정확도가 중요합니다.
- 모델이 reward에 의존하지 않아야 합니다. 그래야 학습 때 보지 못한 과제에도 같은 모델을 씁니다.
- 데이터가 늘면 예측뿐 아니라 plan 자체가 좋아져야 합니다.

## 핵심 아이디어

모델과 planner를 나누지 않습니다. Trajectory 전체 τ = (s₀, a₀, s₁, a₁, …, s_T, a_T)를 생성하는 모델 p(τ)를 하나 학습하고, 이 분포를 살짝 바꾼 분포에서 sampling하는 것으로 계획을 대신합니다.

```
p̃(τ) ∝ p(τ) · h(τ)
```

풀어 쓰면 "데이터처럼 보이는 trajectory"에 "내가 원하는 trajectory"를 곱한 것입니다. 두 항이 모두 커야 그 trajectory의 확률이 높습니다.

- p(τ)는 diffusion model입니다. Dynamics와 흔히 나타나는 행동은 알지만 reward는 전혀 모릅니다.
- h(τ)에는 과제가 담깁니다. 현재 state에서 출발하기, 목표에서 끝나기, 높은 return 얻기, 또는 이들을 함께 쓰는 것입니다.

그래서 한 번 학습한 모델을 여러 과제에 씁니다. 실행 시점에는 h만 바꾸면 됩니다.

**비유.** 건물 평면도 위에 연필로 동선을 그린다고 해 봅시다. 출발점과 도착점에 압정을 하나씩 꽂고, 그 사이에 아무렇게나 낙서를 합니다. 그런 다음 낙서 위를 여러 번 덧그립니다. 한 번 지나갈 때마다 짧은 구간들을 "사람이 실제로 걸어 다니는 길의 한 토막"처럼 보이게 고칩니다. 충분히 반복하면 낙서가 실제로 걸을 수 있는 동선 하나로 바뀝니다. 압정이 inpainting이고, 덧그릴 때마다 옆에서 "카페 앞으로 지나가"라고 말해 주는 친구가 guidance입니다.

| | 고전적인 model-based planning | Diffuser |
|---|---|---|
| 학습하는 것 | One-step dynamics | State-action trajectory 전체의 분포 |
| 생성 순서 | 시간 순서대로 한 step씩 | 모든 timestep을 한꺼번에 만들고 denoising N번으로 다듬음 |
| 계획하는 주체 | 별도의 optimizer (CEM, MPPI 등) | Sampling 과정 자체 |
| 목표를 넣는 방법 | Optimizer가 찾아내야 하는 비용 | Sample의 일부 칸을 고정 (inpainting) |
| Reward를 넣는 방법 | Optimizer의 목적 함수 | Denoising step마다 더하는 gradient (guidance) |

## 작동 방식

```flow
1. Trajectory를 배열로 쌓기 | 기록된 trajectory 하나가 2D 배열 하나가 됩니다. Timestep마다 열이 하나이고 위쪽이 state, 아래쪽이 action입니다. Reward는 필요 없습니다.
2. Denoiser 학습 | 실제 배열에 노이즈를 섞고, temporal U-Net이 그 노이즈를 맞히도록 학습합니다.
3. Guide 학습 (선택) | 두 번째 network J_φ가 노이즈 섞인 trajectory의 return을 예측합니다. Reward를 최대화할 때만 필요합니다.
4. 노이즈에서 시작 | State s를 관측한 뒤, plan의 timestep마다 열이 하나씩 있는 노이즈 배열을 뽑습니다.
5. Denoising N번 | 매 step마다 더 깨끗한 평균을 예측하고, guide의 gradient 방향으로 옮기고, sampling한 뒤, 고정할 칸을 덮어씁니다.
6. 실행 후 다시 계획 | 첫 action을 실행하고 다시 관측해서 반복합니다 (receding horizon). 이전 plan에서 warm-start합니다.
```

![Figure 2. Denoising 한 step. 파란 상자 하나가 plan의 timestep 하나(state s와 action a)입니다. 윗줄이 노이즈가 더 많은 상태(위 첨자 1)이고, 아랫줄은 denoising을 한 step 진행한 상태(위 첨자 0)입니다. 빨간색은 local receptive field를 나타냅니다. Timestep t의 예측에는 이웃한 t−1, t, t+1만 쓰입니다. 오른쪽 주황색 J는 선택적으로 쓰는 guide입니다. (논문 그림)](fig1.jpg)

### 1단계: Trajectory를 배열로 쌓기

**입력**은 state-action 열로 이루어진 offline 데이터셋이고, **출력**은 network가 학습할 수 있는 고정 크기의 배열입니다.

Plan은 timestep마다 열이 하나씩 있는 2D 배열입니다. 각 열에는 그 timestep의 state와 action을 위아래로 쌓습니다.

```
τ = [ s₀  s₁  …  s_T ]
    [ a₀  a₁  …  a_T ]
```

말로 하면, trajectory는 폭이 T + 1 픽셀이고 높이가 (state 차원 + action 차원)인 작은 이미지입니다. 위치, 속도, 2D 힘 명령을 가진 2D 점 로봇이라면 열 하나에 숫자 6개가 들어갑니다(배열의 모양을 보여 주려는 우리의 예시이고, 논문은 차원을 따로 적지 않습니다).

Action은 왜 넣을까요? 논문이 밝힌 이유는 이렇습니다. 이 모델은 제어에 쓰려고 만드는 것이라 "모델에서 얻는 controller의 성능이 state 예측의 품질만큼 중요"합니다. 예측의 관점에서 "action은 state에 차원이 몇 개 더 붙은 것일 뿐"입니다. Action이 없으면 계획한 state를 명령으로 바꿔 줄 두 번째 모델(inverse dynamics model이나 tracking controller)이 필요합니다.

배열에 **없는 것**도 눈여겨봐야 합니다. Reward가 없습니다. Diffusion model은 state와 action만으로 학습하고, 그래서 나중에 새로운 reward에 다시 쓸 수 있습니다.

### 2단계: Denoiser 학습

이 단계는 세 부분으로 나뉩니다. 노이즈를 어떻게 섞는지, network에 무엇을 시키는지, network가 어떻게 생겼는지입니다.

**2a. Forward 과정 (노이즈 섞기).** 논문은 표준 DDPM 과정(Ho et al., 2020)을 인용만 하고 식은 적지 않으므로 여기에 적습니다. ᾱᵢ("alpha-bar")는 i = 0에서 거의 1이고 i = N에서 거의 0으로 내려가는 수입니다. 5단계에 나오는 guide scale α와는 다른 값입니다. Diffusion step i에서 노이즈가 섞인 trajectory는 다음과 같습니다.

```
τⁱ = √ᾱᵢ · τ⁰  +  √(1 − ᾱᵢ) · ε,      ε ~ N(0, I)
```

- τ⁰은 데이터셋에서 꺼낸 깨끗한 trajectory입니다.
- ε은 τ⁰과 같은 모양의 배열이고, 칸마다 독립인 표준 Gaussian 난수입니다.
- √ᾱᵢ는 데이터가 얼마나 남는지를, √(1 − ᾱᵢ)는 노이즈가 얼마나 섞이는지를 나타냅니다.

말로 하면, 데이터를 조금 줄이고 노이즈를 더하되 그 비율을 i가 정합니다. 배열의 한 칸으로 계산해 봅시다. 위치 값이 2.0 m이고, ᾱᵢ = 0.5인 step에서 뽑힌 노이즈가 ε = 0.6입니다.

- τⁱ = 0.707 × 2.0 + 0.707 × 0.6 = 1.414 + 0.424 = 1.838.
- ᾱᵢ = 0.01인 늦은 step이라면 같은 칸이 0.1 × 2.0 + 0.995 × 0.6 = 0.797이 됩니다. 거의 다 노이즈입니다.

ᾱᵢ 값의 목록을 **noise schedule**이라고 합니다. 논문은 Nichol과 Dhariwal(2021)의 cosine schedule을 씁니다. ᾱᵢ가 cosine의 제곱 모양으로 줄어들어서, 데이터가 처음 몇 step에 망가지지 않고 서서히 사라집니다.

**2b. Loss.** 실제 trajectory τ⁰을 하나 고르고, diffusion step i를 1…N에서 균일하게 뽑고, ε을 뽑아 위 식으로 τⁱ를 만든 뒤, network ε_θ가 그 노이즈를 되찾도록 학습합니다.

```
L(θ) = (i, ε, τ⁰)에 대한 평균  ‖ ε − ε_θ(τⁱ, i) ‖²
```

말로 하면 "노이즈가 섞인 trajectory와 노이즈의 정도를 줄 테니 섞인 노이즈를 알려 달라"입니다. 위 예시에서 network는 1.838(과 배열에서 그 주변 칸들), 그리고 i를 입력으로 받고, 그 칸의 정답은 0.6입니다.

깨끗한 trajectory가 아니라 노이즈를 맞히게 하는 이유는 무엇일까요? 둘은 같은 정보입니다. ε을 알면 노이즈를 섞는 식을 τ⁰에 대해 풀 수 있습니다. 여기서는 (1.838 − 0.707 × 0.6) / 0.707 = 2.0입니다. 논문 부록에도 노이즈 ε을 예측하든 원래 데이터 τ⁰을 예측하든 제어 성능에 "큰 차이가 없었다"고 적혀 있습니다.

Network가 노이즈를 어떻게 알까요? 정확히 알 수는 없습니다. Network는 깨끗한 trajectory가 어떻게 생겼는지(매끄럽고, dynamics에 맞고, 기록된 행동과 비슷한 모습)를 배우고, τⁱ에서 그 모습에 맞지 않는 부분을 노이즈로 봅니다. 데이터에서는 한 step에 2 m 넘게 움직인 적이 없는데 위치가 한 step에 5 m 튀었다면 그 대부분은 노이즈입니다.

**2c. Network: temporal U-Net.** 논문은 세 가지 요구 조건에서 구조를 끌어냅니다.

1. **Non-autoregressive.** 계획은 반인과적이므로 모든 timestep을 함께 예측합니다.
2. **시간적으로 국소적.** Denoising 한 step은 각 timestep을 이웃 timestep과 어긋나지 않게 맞출 뿐입니다(Figure 2의 빨간 부분). 전체가 일관된 plan이 되는 것은 이런 국소적인 수정을 여러 번 반복하기 때문입니다.
3. **시간 축으로만 convolution.** 어떤 패턴을 시간 축으로 밀어도 같은 패턴이지만, state의 3번째 차원과 7번째 차원은 서로 바꿔 쓸 수 없습니다.

결과물은 이미지 diffusion에서 익숙한 U-Net이고, 2D convolution 자리에 시간 축 1D convolution이 들어갑니다.

![Figure A1 (부록). 왼쪽: U-Net. 막대 하나가 단계 하나입니다. 막대가 점점 짧아졌다가 다시 길어지고, 위쪽으로 넘어가는 선이 skip connection입니다. 오른쪽(빨간 점선 상자를 확대한 것): residual block 하나. 노이즈 섞인 trajectory x가 1D convolution을 지나고, diffusion step t가 fully connected (FC) layer를 거쳐 더해집니다. 그 뒤로 group norm (GN)과 Mish, 두 번째 convolution이 이어지고, 입력에서 오는 skip connection이 더해집니다. (논문 그림)](fig9.jpg)

Figure A1은 오른쪽부터 보면 됩니다. Network는 입력에 노이즈가 **얼마나** 섞였는지 알아야 합니다. 같은 배열이라도 i = 2일 때와 i = 90일 때는 다르게 다뤄야 하기 때문입니다. 그 역할을 "t → FC layer → ⊕" 경로가 합니다. Diffusion step을 fully connected layer 하나로 embedding해서 모든 block의 첫 convolution 출력에 더합니다. (그림에서는 diffusion step을 t로 적었고, 본문에서는 i입니다.)

부록 C의 설정은 다음과 같습니다.

| 항목 | 값 |
|---|---|
| 구조 | Residual block 6개로 이루어진 U-Net. 각 block은 temporal convolution 두 개, group norm, Mish로 구성됩니다 |
| Optimizer | Adam, learning rate 4e-5, batch size 32 |
| 학습 길이 | 500k step |
| Diffusion step 수 N | Locomotion 20, block stacking 100 (Maze2D는 적혀 있지 않습니다) |
| Horizon T | Locomotion 32, block stacking과 U-Maze 128, Medium 미로 265, Large 미로 384 |
| 학습 하드웨어와 시간 | 논문에 없습니다 |

Network 전체가 convolution으로만 이루어져 있어서 plan의 길이는 구조가 아니라 입력으로 넣는 노이즈 배열의 폭이 결정합니다. 논문은 원하면 계획 도중에도 길이를 바꿀 수 있다고 말합니다.

### 3단계: Guide 학습 (선택)

**입력**은 같은 trajectory에 reward를 붙인 것이고, **출력**은 (노이즈 섞인) trajectory를 받아 숫자 하나, 즉 예측한 누적 reward를 내는 network J_φ입니다.

J_φ는 "U-Net의 앞쪽 절반"과 같은 구조에 scalar를 출력하는 linear layer를 붙인 것입니다. 학습은 노이즈 섞인 trajectory τⁱ로 합니다. Sampling 도중에 J_φ가 평가해야 하는 대상이 깨끗한 plan이 아니라 denoising이 덜 끝난 plan이기 때문입니다. Return에는 discount factor 0.997을 쓰고, 논문은 0.99보다 크기만 하면 계획 결과가 discount에 "별로 민감하지 않았다"고 합니다.

과제가 "이 목표까지 가라"뿐일 때(Maze2D)는 inpainting만으로 충분해서 이 단계를 건너뜁니다. Reward를 보는 부품은 J_φ 하나뿐이고 diffusion model보다 작습니다. Reward가 바뀌면 guide만 새로 만들면 되고 diffusion model은 그대로 둡니다.

### 4단계: 노이즈에서 시작

**입력**은 현재 state s이고, **출력**은 시작 배열 τᴺ입니다.

τᴺ ~ N(0, I)를 뽑습니다. 행이 (state + action) 개수만큼이고 planning timestep마다 열이 하나씩 있는 배열의 모든 칸을 독립인 표준 Gaussian 난수로 채운다는 뜻입니다. 그다음 알고 있는 값을 써넣습니다. 첫 열의 state는 항상 s로 둡니다. 목표까지 가는 과제라면 마지막 열의 state를 목표로 둡니다.

이 배열의 폭이 planning horizon입니다. 아래 Figure 3의 (c)가 이것을 보여 줍니다. 같은 가중치인데 폭이 좁은 노이즈 배열에서는 짧은 plan이, 넓은 배열에서는 긴 plan이 나옵니다.

### 5단계: Denoising N번

이 단계가 planner입니다. 논문의 Algorithm 1은 결국 아래 세 연산을 i = N, …, 1에 대해 반복하는 것입니다.

```
μ    ← μ_θ(τⁱ)                         (1) denoiser의 제안
τⁱ⁻¹ ~ N( μ + α · Σ · ∇J(μ),  Σⁱ )     (2) guide 방향으로 옮긴 뒤 sampling
τⁱ⁻¹[s₀] ← s                           (3) 현재 state를 다시 써넣기
```

**(1) Denoiser의 제안 μ.** Network는 노이즈 추정값 ε_θ(τⁱ, i)를 출력합니다. 조금 더 깨끗한 trajectory의 평균은 닫힌 식으로 나옵니다(표준 DDPM의 식입니다. 논문은 μ_θ를 "닫힌 형태로 구할 수 있다"고만 적습니다).

```
μ_θ(τⁱ, i) = ( τⁱ − βᵢ / √(1 − ᾱᵢ) · ε_θ(τⁱ, i) ) / √(1 − βᵢ)
```

βᵢ는 forward 과정의 i번째 step에서 섞은 작은 노이즈의 양입니다(ᾱᵢ는 i까지의 (1 − β)를 모두 곱한 값입니다). 말로 하면, 추정한 노이즈의 일부를 빼고 크기를 다시 맞춥니다. 앞의 예시를 이어 가 봅시다. ᾱᵢ = 0.5, βᵢ = 0.1, τⁱ = 1.838이고 추정이 완벽해서 ε_θ = 0.6이라면 다음과 같습니다.

- μ = (1.838 − 0.141 × 0.6) / 0.949 = 1.753 / 0.949 ≈ 1.85.

값이 1.84에서 약 1.85로, 깨끗한 값 2.0 쪽으로 조금 움직였습니다. 한 step에서는 노이즈의 일부만 걷어 냅니다. 입력에 노이즈가 아직 많을 때는 추정을 믿기 어렵기 때문입니다. 작은 step을 N번 밟으면 서로의 오차를 고쳐 주지만, 큰 step 한 번으로 끝내면 초반의 어설픈 추측이 그대로 굳어 버립니다.

**(2a) Sampling.** 다음 trajectory는 이 평균 주변의 Gaussian에서 뽑습니다. 공분산 Σⁱ는 step마다 정해진 값이고 i가 작아질수록 줄어듭니다. 여기서 새로 더해지는 노이즈 때문에 출력이 **sample**이 됩니다. Planner를 두 번 돌리면 서로 다른 plan 두 개가 나옵니다.

**(2b) Guidance.** α · Σ · ∇J(μ)만큼 옮기는 근거는 무엇일까요? 논문은 "control as inference"라는 방법을 씁니다. "timestep t가 최적이다"를 뜻하는 이진 변수 O_t를 두고 그 확률을 다음과 같이 정합니다.

```
p(O_t = 1) = exp( r(s_t, a_t) )
```

말로 하면, reward가 높을수록 그 step이 최적으로 인정될 확률이 높습니다. 그러면 "데이터 분포에서 뽑되 모든 step이 최적이라는 조건을 붙인 trajectory"가 바로 h(τ) = p(O_{1:T} = 1 | τ)로 둔 p̃(τ) ∝ p(τ) · h(τ)입니다. h의 log는 reward의 합, 즉 return J(τ)입니다.

이제 reverse step 하나를 봅시다. 과제가 없으면 이 step은 Gaussian N(μ, Σ)입니다. 여기에 h를 곱합니다. h가 매끄럽다면 μ 근처에서 log h는 기울기가 g = ∇J(μ)인 직선에 가깝습니다. Gaussian에 직선의 지수 함수를 곱하면 공분산은 그대로이고 평균만 옮겨진 Gaussian이 됩니다.

```
p_θ(τⁱ⁻¹ | τⁱ, O_{1:T}) ≈ N( μ + Σ · g,  Σ ),      g = ∇J(μ) = μ에서 계산한 Σ_t ∇ r(s_t, a_t)
```

말로 하면, denoiser가 제안한 평균을 return이 커지는 방향으로 옮기되, 이 step에 불확실성(Σ)이 많이 남아 있을수록 더 많이 옮깁니다. Classifier guidance에서 "class = 고양이" 자리에 "return이 높다"를 넣은 셈입니다. Algorithm에서는 세기를 조절하는 scale α를 여기에 곱합니다.

한 칸으로 계산해 봅시다. μ = 3.0, 분산 Σ = 0.04, gradient ∇J = 2.0(이 칸이 1 커지면 예측 return이 2 커집니다), α = 0.1입니다.

- 옮기는 양 = 0.1 × 0.04 × 2.0 = 0.008이고, 평균은 3.008이 됩니다.
- Denoising 초반이라 Σ = 0.5라면 같은 gradient로 0.1만큼 옮깁니다.

그래서 guidance는 부드럽게 계속 당기는 힘입니다. Plan이 아직 흐릿할 때는 세게 당기고 plan이 선명해질수록 약해집니다. α가 너무 작으면 reward가 무시됩니다. α가 너무 크면 sample이 diffusion model이 "현실적인 trajectory"를 아는 영역 밖으로 나가 버립니다. 논문은 hopper-medium-expert(0.0001)를 뺀 모든 과제에서 α = 0.1을 씁니다. Horizon을 줄이면 scale도 낮춰야 한다고도 적혀 있습니다(예를 들어 HalfCheetah에서 horizon 4일 때 0.001).

목적 함수가 여러 개면 gradient를 더하면 됩니다. 논문이 말하는 "task compositionality"가 이것이고, block stacking 실험에서는 guide 두 개를 함께 씁니다.

**(3) Inpainting.** "s에서 출발하라", "목표에서 끝나라" 같은 hard constraint는 조건을 만족하는 곳에서 무한대이고 나머지에서 0인 h(τ)(Dirac delta)입니다. 구현은 한 줄입니다. Denoising step이 끝날 때마다 해당 칸을 원하는 값으로 덮어씁니다. 각 step이 이웃끼리 어긋나지 않게 맞추기 때문에, 고정한 칸이 옆 열을 끌어당기고, 그 열이 다시 옆 열을 끌어당기고, N step이 지나면 plan 전체가 고정점들을 잇도록 휘어집니다. Reward만 최대화하는 문제에서도 이 과정은 필요합니다. 모든 plan은 현재 state에서 시작해야 하기 때문입니다.

![Figure 6. Locomotion 과제에서의 guided sampling. 윗줄: denoising 초반에는 horizon을 따라 놓인 몸의 자세가 점 구름처럼 흩어져 있습니다. 가운데: 일부 denoising된 상태. 아랫줄: 깔끔한 걸음새. 모든 timestep이 함께 선명해지며, plan이 왼쪽에서 오른쪽으로 차례로 만들어지지 않습니다. (논문 그림)](fig4.jpg)

Figure 6은 모든 timestep을 한꺼번에 다루면 어떻게 되는지 보여 줍니다. 위에서 아래로 내려가면 horizon **전체가** 함께 선명해집니다. Plan의 앞쪽 절반은 끝났는데 뒤쪽 절반은 아직 모르는 순간이 없습니다.

### 6단계: 실행 후 다시 계획

N step이 지나면 τ⁰이 plan입니다. Locomotion 실험에서는 첫 action a₀를 실행하고, 새 state를 관측한 뒤, 전체 과정을 다시 돌립니다(receding horizon). Maze2D에서는 sampling한 trajectory를 "open-loop plan으로" 씁니다.

제어 step마다 처음부터 다시 계획하면 매번 network를 N번 돌려야 합니다. 논문의 해법은 **warm-start**입니다. 이전 plan에 **forward** 과정을 몇 step만 적용해 노이즈를 조금 섞고, 같은 수만큼 denoising합니다. 이전 plan이 이미 거의 맞기 때문에 순수한 노이즈까지 되돌아갈 필요가 없습니다. 결과의 Figure 7이 이 trade-off를 보여 줍니다.

### 이 설계에서 나오는 성질

이 설계에서 네 가지 성질이 나옵니다. Figure 3의 (a)–(d)가 하나씩 보여 줍니다.

![Figure 3의 (a)와 (b). (a) Sparse reward에서의 긴 horizon 계획. 왼쪽에서 오른쪽으로 가면서 점 구름이 시작점(동그라미 안의 점)에서 목표(별)까지 검은 벽을 돌아가는 path로 바뀝니다. (b) 이어 붙이기. 학습 데이터("data")에는 두 방향의 직선 trajectory만 있는데, sampling한 "plan"은 그중 둘을 교차점에서 이은 V자 모양입니다. (논문 그림)](fig2.jpg)

- **긴 horizon (a).** 모델이 one-step 오차가 아니라 trajectory 전체를 대상으로 학습하므로 오차가 쌓일 rollout 자체가 없습니다. Shooting 방식이라면 벽을 돌아가는 path를 sampling으로 우연히 찾아야 합니다.
- **이어 붙이기 (b).** 각 step이 국소적인 일관성만 맞추기 때문에, 서로 다른 학습 trajectory의 조각이 만나는 지점에서 이어집니다. 이 시작점에서 이 목표까지 가는 학습 trajectory는 하나도 없습니다.

![Figure 3의 (c)와 (d). (c) 길이가 바뀌는 plan. 같은 모델인데 짧은 노이즈 배열 τᴺ(왼쪽)에서는 짧은 trajectory가, 긴 배열(오른쪽)에서는 긴 trajectory가 나옵니다. (d) 실행 시점에 주는 새 reward. 왼쪽의 reward 지도(학습 때 본 적 없음)가 오른쪽 plan을 끌어당겨, 시작점에서 목표로 가는 길에 reward가 높은 영역을 지나게 합니다. (논문 그림)](fig7.jpg)

- **가변 길이 (c).** 입력 노이즈의 폭이 horizon입니다.
- **새 reward (d).** Reward는 h(τ)로만 들어오므로 reward가 바뀌어도 diffusion model을 다시 학습하지 않습니다.

## 예시로 따라가기

**1부. 간단한 통로에서의 inpainting.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 로봇이 곧은 통로를 따라 움직입니다. Plan은 timestep 5개이고 state는 위치 x(미터) 하나뿐입니다. 로봇은 지금 x = 0에 있고 x = 8에서 끝나야 합니다. 첫 칸과 마지막 칸(굵은 글씨)을 고정하고 가운데 세 칸을 모델이 채우게 합니다. 학습 데이터에서 로봇은 한 step에 2 m쯤 움직였습니다.

| Denoising step | x₀ | x₁ | x₂ | x₃ | x₄ |
|---|---|---|---|---|---|
| i = 20 (순수한 노이즈) | **0** | 5.1 | −2.3 | 9.4 | **8** |
| i = 10 | **0** | 2.9 | 3.1 | 6.8 | **8** |
| i = 0 (최종 plan) | **0** | 2.0 | 4.0 | 6.0 | **8** |

i = 20에서는 가운데 칸이 무작위 값입니다. (x₀ = 0, x₁ = 5.1)처럼 이웃한 값의 조합은 데이터에 없으므로 denoiser는 x₁의 노이즈를 큰 양수로 추정하고, 그만큼을 빼면 x₁이 아래로 내려옵니다. 반대쪽 끝에서도 같은 일이 일어납니다. x₃ = 9.4는 목표를 지나친 값입니다. 매 step이 끝나면 고정한 두 칸을 다시 써넣으므로, 언제나 가운데가 양 끝에 맞춰 바뀌고 그 반대는 일어나지 않습니다. 탐색은 한 번도 하지 않았고 reward도 필요 없었습니다.

같은 예시에 guidance를 더해 봅시다. 가운데 timestep에서 x = 5를 지나는 plan을 선호하는 guide가 있다고 합시다(그 자리에 충전 패드가 있다고 생각하면 됩니다). x₂ < 5인 동안에는 x₂에 대한 gradient가 양수입니다. Denoising step마다 sampling 전에 x₂의 평균을 α · Σ · ∇J만큼 위로 옮기고, denoiser는 새 x₂와 어긋나지 않도록 x₁과 x₃을 고칩니다. 최종 plan은 0, 2.4, 4.7, 6.4, 8쯤이 됩니다. 여전히 한 step에 2 m 정도이지만 패드 쪽으로 휘었습니다. α를 너무 키우면 plan이 0, 2.5, 5, 6.5, 8이 됩니다. 패드는 정확히 지나지만 2.5 m와 1.5 m로 보폭이 고르지 않아 데이터와 덜 닮았습니다.

**2부. 논문의 Large 미로.** 과제는 D4RL의 Maze2D-Large입니다. 질점(point mass)이 목표까지 가야 하고, reward는 목표에서 1, 나머지 모든 곳에서 0입니다.

![Figure 4. Maze2D에서 inpainting으로 계획하기. 행은 위에서부터 U-Maze, Medium, Large이고, 왼쪽에서 오른쪽으로 denoising이 진행됩니다. 동그라미 안의 점(시작)과 별(목표)은 처음부터 고정되어 있습니다. 그 사이의 점 구름이 검은 벽을 돌아가는 path 하나로 모입니다. (논문 그림)](fig3.jpg)

| 단계 | 일어나는 일 |
|---|---|
| 학습 데이터 | Controller가 무작위로 고른 위치들 사이를 오간 기록입니다. 이 목표를 위해 모은 데이터가 아닙니다. |
| 입력 | 시작 위치와 목표 위치를 plan 배열에 써넣습니다. |
| 노이즈 | 열이 384개인 배열입니다 (Large 미로의 horizon). |
| Denoising | 점들이 "모든 곳"에서 시작과 목표 사이의 띠로 모이고, 다시 선 하나로 모입니다 (Figure 4의 맨 아랫줄). |
| 출력 | 통로를 따라가는 trajectory 하나이고, open-loop plan으로 실행합니다. |
| 점수 | 123.0 ± 6.4입니다. 100이 참조 전문가의 점수입니다. IQL은 58.6, 실제 dynamics를 쓰는 MPPI는 5.1입니다. |

Figure 4의 둘째 열을 봅시다. 이렇게 이른 단계인데도 점들이 검은 칸을 대부분 피해서 띠 모양으로 모입니다. 아직 제자리에 온 점은 하나도 없는데도 그렇습니다. 통로 구조는 network 가중치 안에 들어 있고, 고정한 두 끝점이 그중 어느 통로들을 이을지 골라냅니다. 여기에는 탐색이 없습니다. Tree도, frontier도, cost-to-go도 없습니다.

## 결과

실험은 세 가지이고 모두 시뮬레이션입니다. 점수는 **정규화**된 값이며 100이 참조 전문가의 점수(block stacking에서는 완벽하게 쌓은 경우), 0이 무작위 policy의 점수입니다. Diffuser의 ±는 planning seed 150개에 대한 표준오차입니다(locomotion 표의 설명에 적혀 있습니다).

**1. 긴 horizon, sparse reward (Maze2D).** Diffuser는 시작과 목표를 inpainting으로 고정하고, sampling한 plan을 open-loop로 따라갑니다. Baseline도 목표를 압니다. 데이터셋에서 reward가 0이 아닌 state는 목표뿐이기 때문입니다.

**Multi2D**에서는 episode를 시작할 때마다 목표를 새로 뽑습니다. Diffuser는 다시 학습하지 않고 같은 모델을 쓰며, 고정하는 목표 칸의 값만 바꿉니다. IQL은 hindsight relabeling(학습할 때 같은 trajectory에서 나중에 도달한 state를 목표였던 것으로 간주하는 방법)을 써서 goal-conditioned policy로 다시 학습하고, CQL은 이 설정에서 실험하지 않았습니다. 표의 각 칸은 U-Maze / Medium / Large 순서입니다.

| 방법 | Maze2D (고정 목표) | Multi2D (무작위 목표) |
|---|---|---|
| MPPI (실제 dynamics) | 33.2 / 10.2 / 5.1 | 41.2 / 15.4 / 8.0 |
| CQL | 5.7 / 5.0 / 12.5 | – |
| IQL | 47.4 / 34.9 / 58.6 | 24.8 / 12.1 / 13.9 |
| **Diffuser** | **113.9 / 121.5 / 123.0** | **128.9 / 127.2 / 132.1** |

| 평균 | MPPI | CQL | IQL | Diffuser |
|---|---|---|---|---|
| Maze2D | 16.2 | 7.7 | 47.0 | **119.5** |
| Multi2D | 21.5 | – | 16.9 | **129.4** |

**2. 실행 시점의 유연성 (Kuka 팔로 block stacking).** 모든 방법은 PDDLStream(task-and-motion planner)으로 만든 시연 10,000개로 학습합니다. Reward는 블록 하나를 제대로 올릴 때마다 1, 그 밖에는 0입니다. Diffuser는 모델 하나로 세 과제를 풀고, 과제마다 h(τ)만 다릅니다.

![Figure 5. Kuka 팔로 하는 block stacking. 왼쪽: 시작 상태. 팔이 곧게 서 있고 블록 네 개가 테이블 위에 있습니다. 오른쪽: 실행이 끝난 뒤 블록이 쌓여 있습니다. 구슬처럼 이어진 점들은 팔 끝이 지나간 경로입니다. (논문 그림)](fig8.jpg)

- **Unconditional stacking**(탑을 최대한 높이 쌓기)은 아무것도 더하지 않은 모델에서 그대로 sampling합니다. PDDLStream controller를 흉내 내는 셈입니다.
- **Conditional stacking**(정해진 순서로 쌓기)과 **Rearrangement**(기준 배치와 똑같이 놓기)는 guide 두 개를 더해서 씁니다. 첫째인 h_match는 시연 데이터로 학습한 classifier이고, timestep마다 그 state에서 블록 A가 블록 B 위에 있는지 판별합니다. 마지막 state를 목표 배치 쪽으로 밉니다. 둘째인 h_contact는 처음 64 timestep에 대해 −‖c − 1‖²를 더한 값이고, c는 팔과 블록 A의 접촉 여부를 나타내는 state 차원입니다. 말로 하면 "plan 초반에 블록 A와 접촉하라"입니다.

| 과제 | BCQ | CQL | Diffuser |
|---|---|---|---|
| Unconditional stacking | 0.0 | 24.4 | **58.7 ± 2.5** |
| Conditional stacking | 0.0 | 0.0 | **45.6 ± 3.1** |
| Rearrangement | 0.0 | 0.0 | **58.9 ± 3.4** |
| 평균 | 0.0 | 8.1 | **54.4** |

**3. Offline RL (D4RL locomotion).** 로봇 세 종류(HalfCheetah, Hopper, Walker2d)에 데이터 품질 세 종류를 곱한 아홉 과제입니다. D4RL에서 "Medium"은 학습이 덜 된 policy로 모은 데이터, "Medium-Replay"는 그 수준까지 학습하는 동안 쌓인 replay buffer, "Medium-Expert"는 medium 데이터와 expert 데이터를 섞은 것입니다(D4RL의 정의이고, 논문은 다시 설명하지 않습니다). Diffuser는 return guidance를 쓰고 현재 state를 inpainting으로 고정합니다. 표의 각 칸은 HalfCheetah / Hopper / Walker2d 순서입니다.

| 방법 | Medium-Expert | Medium | Medium-Replay |
|---|---|---|---|
| BC | 55.2 / 52.5 / 107.5 | 42.6 / 52.9 / 75.3 | 36.6 / 18.1 / 26.0 |
| CQL | 91.6 / 105.4 / 108.8 | 44.0 / 58.5 / 72.5 | 45.5 / 95.0 / 77.2 |
| IQL | 86.7 / 91.5 / 109.6 | 47.4 / 66.3 / 78.3 | 44.2 / 94.7 / 73.9 |
| Decision Transformer | 86.8 / 107.6 / 108.1 | 42.6 / 67.6 / 74.0 | 36.6 / 82.7 / 66.6 |
| Trajectory Transformer | 95.0 / 110.0 / 101.9 | 46.9 / 61.1 / 79.0 | 41.9 / 91.5 / 82.6 |
| MOPO | 63.3 / 23.7 / 44.6 | 42.3 / 28.0 / 17.8 | 53.1 / 67.5 / 39.0 |
| MOReL | 53.3 / 108.7 / 95.6 | 42.1 / 95.4 / 77.8 | 40.2 / 93.6 / 49.8 |
| MBOP | 105.9 / 55.1 / 70.2 | 44.6 / 48.8 / 41.0 | 42.3 / 12.4 / 9.7 |
| **Diffuser** | 88.9 / 103.3 / 106.9 | 42.8 / 74.3 / 79.6 | 37.7 / 93.6 / 70.6 |

아홉 과제의 평균은 다음과 같습니다.

| 방법 | 평균 |
|---|---|
| Trajectory Transformer (model-based) | 78.9 |
| CQL (model-free) | 77.6 |
| **Diffuser** | **77.5** |
| IQL (model-free) | 77.0 |
| Decision Transformer (return-conditioned) | 74.7 |
| MOReL / MBOP / MOPO (model-based) | 72.9 / 47.8 / 42.1 |
| BC | 51.9 |

숫자를 읽는 법은 다음과 같습니다.

- **가장 눈에 띄는 결과는 Maze2D입니다.** 평균이 119.5이고, model-free 방법 중 가장 좋은 IQL은 47.0입니다. 100을 넘으면 참조 전문가보다 낫다는 뜻입니다.
- **MPPI는 실제 dynamics를 쓰고도 실패합니다**(평균 16.2). 긴 horizon이 어려운 이유는 예측이 아니라 탐색에 있습니다. Dynamics model만 더 정확하게 만들어서는 해결되지 않는다는 것을 논문에서 가장 분명하게 보여 주는 결과입니다.
- **목표가 바뀌어도 Diffuser는 성능이 떨어지지 않습니다.** Multi2D 평균은 129.4입니다. IQL은 goal-conditioned로 바꾸자 47.0에서 16.9로 떨어집니다.
- **Block stacking은 실행 시점에 조건을 줄 수 있다는 것이 얼마나 유용한지 보여 줍니다.** 정해진 결과를 만들어야 하는 두 과제에서 model-free baseline은 둘 다 0점입니다. 다만 절대 수준도 봐야 합니다. 100점 만점에 45–59점이므로 Diffuser도 완벽하게 쌓는 것과는 거리가 멉니다.
- **표준 locomotion에서 Diffuser는 경쟁력이 있지만 압도적이지는 않습니다.** 77.5는 CQL, IQL과 같은 수준이고 Trajectory Transformer보다는 조금 낮습니다. HalfCheetah에서 가장 약합니다(Medium 42.8, Medium-Replay 37.7로 대부분의 baseline보다 낮습니다). 논문도 이 점을 그대로 인정합니다. 기존 알고리즘과 "비슷한 수준"이지만 "single-task 성능에 특화된 가장 좋은 offline 기법보다는 못하다"고 적었습니다.
- **눈여겨볼 대조 실험이 있습니다.** Diffuser를 MPPI 안의 dynamics model로만 썼더니 "무작위보다 나을 것이 없었다"고 합니다. 이점은 open-loop 예측이 더 정확해서가 아니라 모델과 planner를 하나로 묶은 데서 나옵니다.

![Figure 7. 새 plan을 매번 이전 plan에서 warm-start할 때, Walker2d Medium-Expert의 점수(세로축)와 step당 계획 시간(가로축, 초 단위, log scale)의 관계. 오른쪽에서 왼쪽으로 갈수록 denoising step 수가 줄어듭니다. 점수는 약 0.4 s까지 100 위에 머물고, 0.1 s 아래에서는 85 근처까지 떨어집니다. (논문 그림. 숫자는 그래프에서 읽은 값입니다.)](fig5.jpg)

**속도.** Sampling을 반복해야 하므로 계획이 느립니다. 논문은 warm-start(6단계)를 쓰면서 새 plan마다 쓰는 denoising step 수를 2에서 100까지 바꿔 보았고, step 수를 10분의 1로 줄여도 성능이 "아주 조금만 떨어진다"고 보고합니다. Figure 7에서 오른쪽 무리(0.4–2 s, 점수 105–108 근처)가 "step이 많은 경우"이고 왼쪽 무리(0.15 s 미만, 점수 82–88 근처)가 "step이 아주 적은 경우"입니다. 꺾이는 지점은 0.4 s 근처입니다(그래프에서 읽은 값입니다). 이 시간을 어떤 하드웨어에서 쟀는지는 논문에 없습니다.

## 한계

- **느립니다.** 저자들도 인정하는 부분입니다. Warm-start를 써도 Figure 7을 보면 step당 대략 0.1초에서 2초가 걸리고, 하드웨어는 적혀 있지 않습니다.
- **확실한 보장이 없습니다.** Guidance와 inpainting은 sample을 원하는 쪽으로 기울일 뿐입니다. 고정한 칸 사이의 plan이 충돌하지 않는다거나 동역학적으로 실행 가능하다는 보장은 없고, 논문은 실행 가능한 plan의 비율도 보고하지 않습니다.
- **데이터를 벗어나지 못합니다.** 이어 붙이기는 데이터셋에 있는 행동을 다시 조합하는 것일 뿐입니다.
- **환경이 가중치 안에 들어 있습니다.** Maze2D에서 벽은 입력이 아닙니다. 미로마다 모델을 따로 학습하므로, 여기서 "일반화"는 같은 미로 안의 새 목표를 뜻하고 새 미로를 뜻하지 않습니다.
- **시뮬레이션뿐입니다.** 실제 로봇도, 이미지 입력도, 차량 동역학도 없습니다.
- **Guidance에는 미분 가능한 return 모델** J_φ를 따로 학습해야 하고, guide scale도 조정이 필요했습니다(한 과제에서는 0.1 대신 0.0001, horizon이 짧으면 더 낮춰야 함).
- **미로에서는 open-loop입니다.** 가장 좋은 결과는 긴 plan 하나를 feedback 없이 실행해서 얻은 것이고, 주변이 변하는 환경에서는 통하지 않을 방식입니다. Open-loop plan을 어떻게 따라가는지도 논문에 설명이 없습니다.
- **설계에 대한 ablation이 없습니다.** 구조의 세 가지 요구 조건은 논리로 설명할 뿐 실험으로 확인하지 않습니다. Autoregressive 구조나 convolution이 아닌 구조와 비교하지 않았고, N이나 T를 바꿔 본 실험도 없습니다.
- **설명이 불분명한 부분이 있습니다.** 부록에는 locomotion에서 N = 20이라고 되어 있는데, locomotion 과제로 한 warm-start 실험에서는 step 수를 "2에서 100까지" 바꿉니다. 논문은 이 차이를 설명하지 않습니다. Maze2D의 N은 아예 적혀 있지 않습니다.

## 궁금할 만한 질문

**Q. Diffuser는 model-based인가요, model-free인가요? Dynamics model은 어디에 있나요?**
State와 action이 어떻게 이어지는지를 학습한다는 점에서는 model-based입니다. 하지만 s_{t+1} = f(s_t, a_t)처럼 불러 쓸 수 있는 함수는 없습니다. Dynamics는 p(τ) 안에 암묵적으로 들어 있습니다. 이웃한 state가 서로 이어지지 않는 trajectory는 확률이 낮으므로, denoiser가 그런 어긋남을 노이즈처럼 걷어 냅니다. 논문의 대조 실험(Diffuser를 MPPI 안의 dynamics model로 쓴 경우)이 무작위 수준이었던 이유도 여기에 있습니다. 이 모델은 일관된 trajectory를 만드는 데 능하고, 임의의 action 열을 굴려 보는 데는 맞지 않습니다.

**Q. Guidance에 왜 별도의 network J_φ가 필요한가요? 실제 reward 함수를 쓰면 안 되나요?**
이유는 두 가지입니다. Guide는 denoising이 덜 끝난 trajectory에 대해 계산하는데, 그런 trajectory에서는 실제 reward가 의미를 갖지 않습니다. 그래서 J_φ를 노이즈 섞인 trajectory로 직접 학습합니다. 그리고 gradient ∇J가 있어야 합니다. 실제 reward가 0 아니면 1인 sparse 신호여도 학습한 network는 미분할 수 있습니다. Reward가 바로 그런 sparse 신호인 미로에서는 논문이 guidance를 쓰지 않고 inpainting만 씁니다.

**Q. Inpainting으로 고정한 목표가 horizon 안에 도달할 수 없는 곳이면 어떻게 되나요?**
논문은 이 경우를 실험하지 않았습니다. 우리의 해석은 이렇습니다. Sampler에는 "불가능하다"고 말할 방법이 없습니다. 첫 열과 마지막 열이 고정한 값인 배열을 어쨌든 돌려주고, 그 사이의 열은 모델이 찾은 타협안이 되며, 아마 어딘가에 물리적으로 불가능한 도약이 생길 것입니다. "확실한 보장이 없다"는 말의 실제 의미가 이것이고, 별도의 검사가 필요합니다.

**Q. 1년 뒤에 나온 Diffusion Policy와는 무엇이 다른가요?**
Diffuser는 관측을 조건으로 받지 않고 state와 action을 함께 모델링하며, 실행 시점에 inpainting과 guidance로 sample의 방향을 정합니다. 긴 horizon(여기서는 최대 384 step)을 다루는 planner입니다. Diffusion Policy는 최근 카메라 영상을 조건으로 받아 짧은 action 열만 denoising하고 자주 다시 계획합니다. Reward guidance도 목표 inpainting도 없는 closed-loop imitation policy입니다. 노이즈를 맞히는 loss와 denoising 반복은 둘이 같습니다.

**Q. Warm-start를 하면 왜 step 수를 10분의 1로 줄여도 되나요?**
Receding-horizon에서 연달아 나오는 plan은 거의 같습니다. 새 plan은 이전 plan을 한 step 민 것입니다. 그래서 이전 plan에 노이즈를 조금 섞은 것은 이미 좋은 sample에 가깝고, denoising 몇 step이면 고칠 수 있습니다. 순수한 노이즈에서 시작하면 이 정보를 버리게 됩니다. 이것은 우리의 해석이고, 논문은 분석 없이 결과(Figure 7)만 보여 줍니다.

**Q. 직접 구현하려면 무엇이 필요한가요?**
길이 T의 창으로 자른 state-action 열 데이터셋, residual block 6개와 diffusion step embedding을 가진 1D U-Net, cosine noise schedule, 노이즈를 맞히는 loss(Adam, 4e-5, batch size 32, 500k step), 그리고 5단계의 짧은 sampling 반복문이 필요합니다. Reward를 최대화하려면 U-Net 앞쪽 절반으로 만든 return predictor를 더합니다. 저자들의 코드는 diffusion-planning.github.io에서 연결됩니다.

**Q. Denoising 한 step이 정말 이웃 timestep만 보나요?**
Figure 2는 "temporal convolution 하나로 이루어진 diffusion model"의 의존 관계를 그린 것이고, 가장 단순한 경우입니다. 실제 U-Net은 convolution을 여러 겹 쌓고 시간 축으로 downsampling하므로 receptive field가 timestep 세 개보다 넓습니다(구조를 보고 내린 우리의 해석입니다). 그래도 원리는 같습니다. 각 step은 제한된 범위 안에서만 일관성을 맞추고, 멀리 떨어진 구간 사이의 구조는 그 과정을 N번 반복해서 생깁니다.

## 실전 관점

**주차 스택에서의 위치.** 주차는 inpainting과 잘 맞습니다. 현재 pose가 첫 열, 주차 칸의 pose가 마지막 열이고, 그 사이의 기동을 모델이 채웁니다. Ichter 등(2018)은 CVAE로 **state 하나**의 분포를 학습해 sampling-based planner의 sampling을 한쪽으로 치우치게 했습니다. Diffuser는 trajectory 전체를 뽑으므로, 학습한 committed trajectory 분포라는 아이디어에 더 가깝습니다. 안전하게 쓰는 방법은 learned sampler에서 흔히 쓰는 방법 그대로입니다. 학습한 sample은 sampling-based planner를 안내하는 데만 쓰고, 충돌 검사와 steering은 planner가 계속 맡으며, completeness를 위해 uniform sample을 일정 비율 남겨 둡니다.

**실제 차에서 문제가 될 부분.**

- **Nonholonomic 제약은 학습될 뿐 강제되지 않습니다.** Denoising으로 나온 path에 차가 따라갈 수 없는 꺾임이 생길 수 있습니다. 후처리(continuous-curvature나 Reeds-Shepp로 다시 맞추기)를 하거나 planner로 감싸야 합니다.
- **기어 전환.** 전진과 후진이 바뀌는 지점은 path의 cusp입니다. 국소적으로 매끄럽게 다듬는 denoiser는 이 지점을 뭉개 버리기 쉽습니다. Heading도 ±π에서 값이 튀지 않도록 (cos θ, sin θ)로 표현해야 합니다.
- **지도가 입력이 아닙니다.** Maze2D에서는 그 미로 하나만으로 학습한 모델의 가중치 안에 벽이 들어 있습니다. 실제 주차장은 차 한 대가 주차할 때마다 바뀌므로 local occupancy grid를 조건으로 넣어야 하는데, 이 논문은 그렇게 하지 않습니다.
- **실행 시간.** 차량 탑재 컴퓨터에서 다시 계획할 때마다 denoising을 수십 step 해야 합니다. 이전 plan에서 warm-start하는 방식은 receding-horizon 주차와 잘 맞으므로 기본으로 써야 합니다.

**일주일 안에 해 볼 실험.** Sampling-based planner가 만든 주차 해에서 (x, y, cos θ, sin θ) trajectory를 뽑아 작은 temporal U-Net을 학습합니다. Local occupancy grid를 조건으로 넣고, 시작 pose와 주차 칸 pose는 inpainting으로 고정합니다. 먼저 sample 중 충돌이 없고 기구학적으로 실행 가능한 것의 비율을 잽니다. 그다음 이 sample로 RRT\*를 seed하고, 첫 해를 찾기까지의 시간을 uniform sampling, 그리고 같은 데이터로 학습한 CVAE sampler와 비교합니다.

**논문 아이디어.** 좁은 공간용 committed-trajectory framework의 diffusion 버전입니다. 보장은 모델이 아니라 planner가 맡습니다. Diffusion planner 논문은 이미 많으므로, 기여는 문제 설정(좁은 공간, 여러 번 꺾는 기동, 기어 전환)과 실차 실험에서 나와야 합니다.

**2026년의 독자가 가져갈 것.** 세 가지 표현입니다. Trajectory prior p(τ), inpainting으로 넣는 제약 조건, guidance로 넣는 비용입니다. 이후의 diffusion planner는 모두 이 틀의 변형입니다. 이 논문이 주지 않는 것도 똑같이 중요합니다. Feasibility 보장, completeness, 실시간 속도가 없습니다. 앞의 두 가지를 가장 싸게 메우는 방법은 지금도 고전적인 planner입니다.

## 용어 정리

- **Diffusion model**: 작은 denoising step을 여러 번 거쳐 무작위 노이즈를 데이터로 바꾸도록 학습하는 생성 모델.
- **Forward (noising) process**: 데이터에 Gaussian 노이즈를 한 step씩 섞는 정해진 규칙. 학습용 예제를 만들 때(그리고 warm-start에) 씁니다.
- **Noise schedule**: diffusion step마다 데이터가 얼마나 남는지를 정하는 가중치 ᾱᵢ의 목록. 여기서는 cosine schedule입니다.
- **Noise-prediction loss**: network가 섞인 노이즈를 출력하도록 학습하는 loss. 실제 노이즈와 예측한 노이즈의 제곱 오차입니다.
- **Guided sampling**: denoising step마다 평균에 목적 함수(여기서는 예측 return)의 gradient를 더해 sample을 reward가 높은 쪽으로 기울이는 방법.
- **Inpainting**: 일부 칸(시작 state, 목표)을 고정하고 나머지를 모델이 그에 맞게 채우도록 하는 방법.
- **Trajectory stitching**: 서로 다른 학습 trajectory의 조각을 이어 새로운 plan을 만드는 것.
- **Receding horizon**: 매 step 다시 계획하고 첫 action만 실행하는 방식.
- **Warm-start**: 순수한 노이즈에서 시작하지 않고, 이전 plan에 노이즈를 조금 섞은 뒤 다시 denoising하는 방법.
