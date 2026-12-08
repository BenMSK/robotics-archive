> **TL;DR** Diffusion Planner는 작은 diffusion transformer 하나로 ego 차량과 가장 가까운 주변 차량 10대의 앞으로 8초 trajectory를 한꺼번에 생성합니다. 미분 가능한 cost(충돌, 도로 이탈, 승차감, 목표 속도)를 쓰면 다시 학습하지 않고도 실행 시점에 생성 결과를 원하는 쪽으로 조정할 수 있습니다. 규칙 기반 후처리 없이 nuPlan Val14(closed loop, non-reactive)에서 89.87점을 얻었고(PlanTF는 84.27점), 계획 한 번에 약 0.05 s가 걸립니다.

> **고전인 이유:** 구조를 잘 설계한 diffusion model은 사람이 짠 보정 규칙 없이도 nuPlan에서 closed-loop로 주행할 수 있고, guidance가 학습이 끝난 뒤에 안전과 선호를 반영하는 실용적인 방법이라는 것을 보였습니다. "행동은 diffusion model이 배우고, 조정은 cost function이 한다"는 구도의 기준이 되는 설계입니다.

| 한눈에 보기 | |
|---|---|
| **과제** | 도심 주행을 위한 closed-loop motion planning |
| **입력 → 출력** | 반경 100 m 안의 벡터화된 장면(주변 차량의 최근 2 s, 차선, 정적 물체, route) → ego와 가장 가까운 주변 차량 10대의 8 s trajectory(10 Hz) |
| **핵심 아이디어** | Diffusion transformer 하나가 모든 차량의 미래를 함께 생성하고, 미분 가능한 energy function이 다시 학습하지 않고 실행 시점에 sampling을 조정합니다 |
| **실험 환경** | nuPlan closed-loop 시뮬레이션(Val14, Test14, Test14-hard)과 새로 모은 200시간 분량의 배송 차량 데이터셋 |
| **대표 결과** | 규칙 없이 Val14 non-reactive 89.87점(PlanTF 84.27점). 기존 refinement 모듈을 붙이면 94.26점. A6000 한 장에서 약 20 Hz |
| **코드** | 프로젝트 페이지 zhengyinan-air.github.io/Diffusion-Planner. 배송 차량 데이터셋은 공개할 예정이라고 적혀 있습니다. |

## 왜 이 논문인가

Diffusion Policy는 앞으로 할 action을 묶음으로 생성하는 방식이 로봇 팔에서 통한다는 것을 보였습니다. 이 논문은 그 아이디어를 자동차 motion planning (경로 계획)으로 가져와 **closed loop**에서 시험합니다. Planner가 시뮬레이션 안에서 실제로 운전하고, 자신이 한 실수 때문에 다음에 보게 되는 장면이 달라집니다.

Planning 연구실 입장에서 가장 반가운 부분은 guidance입니다. Cost function으로 표현한 고전적인 planning 지식이 학습 기반 planner 안으로 들어가는 통로이기 때문입니다. 장애물까지의 signed distance, 주행 가능 영역을 벗어난 거리, jerk 제한은 모두 고전적인 planner가 이미 계산하고 있는 값입니다.

연속 시간으로 본 diffusion(score, ODE, 빠른 solver)을 압축해서 배우기에도 좋은 논문입니다. 요즘 주행과 로봇 논문 대부분이 이 형태를 쓰고, flow matching으로 넘어가는 다리 역할도 합니다.

## 먼저 알아둘 것

- **nuPlan과 closed-loop 점수.** nuPlan은 실제 주행 로그로 만든 planning benchmark입니다. Closed-loop 시뮬레이션에서는 planner가 시나리오 하나가 끝날 때까지 ego 차량을 제어하고, 충돌, 주행 가능 영역 준수, 진행 정도, 승차감 등을 종합한 0–100점의 점수를 받습니다. **Non-reactive** (NR) 모드에서는 다른 차량이 로그에 기록된 대로 움직입니다. **Reactive** (R) 모드에서는 다른 차량이 ego 차량에 반응합니다.
- **규칙 기반, 학습 기반, hybrid planner.** 규칙 기반 planner(IDM, PDM-Closed)는 사람이 짠 규칙에 따라 차선 중심선을 따라갑니다. 학습 기반 planner는 사람의 주행 로그를 모방합니다. Hybrid planner는 network가 trajectory를 제안하고 규칙이 그것을 다듬거나 고릅니다. 이 후처리를 "refinement"라고 부릅니다.
- **연속 시간 diffusion.** 예전 논문들은 노이즈 단계를 1, 2, …, N으로 셉니다. 이 논문은 0(깨끗한 데이터)에서 1(완전한 노이즈)까지의 연속적인 "diffusion 시간" t를 씁니다. 노이즈를 섞는 과정은 정해진 식입니다. 생성은 그 반대 방향, 즉 t = 1에서 t = 0으로 진행하며 상미분방정식(ODE)으로 쓸 수 있습니다. 매 t마다 sample이 다음에 어느 방향으로 움직여야 하는지를 정하는 규칙이 있다는 뜻입니다.
- **Score.** 그 규칙에서 모르는 값은 **score** 하나뿐입니다. 노이즈 섞인 sample이 데이터 분포에서 더 그럴듯해지려면 어느 방향으로 움직여야 하는지를 나타냅니다. 이 값을 network가 제공합니다. 모든 노이즈 수준에서 score를 알면 노이즈를 데이터로 바꿀 수 있습니다.
- **Classifier guidance.** Denoising step마다 score에서 cost(이 논문에서는 **energy**라고 부릅니다)의 gradient를 뺍니다. 그러면 sample이 데이터 분포 근처에 머물면서도 cost가 낮은 쪽으로 옮겨 갑니다. 원래 방식에서는 노이즈 섞인 sample로 학습한 network가 따로 필요합니다.
- **벡터로 표현한 장면.** 입력은 이미지가 아닙니다. 차선은 점들로 이루어진 polyline이고, 차량은 과거 state를 짧게 이은 열입니다. 이 정보는 HD map과 인식 스택에서 나옵니다.
- **LQR tracker.** nuPlan은 trajectory를 그대로 실행하지 않습니다. Linear-quadratic regulator가 계획된 pose를 시뮬레이션 차량의 조향과 가속으로 바꾸므로, 차가 plan을 정확히 따라가지 않을 수도 있습니다.

## 문제

논문은 학습 기반 planner에서 반복해서 나타나는 약점 세 가지를 듭니다.

- **Multimodal한 행동.** 교차로에서 사람은 좌회전할 수도, 직진할 수도, 우회전할 수도 있습니다. Regression loss를 쓰는 behavior cloning은 transformer를 키우거나 후보를 여러 개 출력하더라도 이런 데이터를 제대로 맞춘다는 보장이 없습니다.
- **규칙에 대한 의존.** 학습 분포를 벗어난 상황에서는 network의 출력을 그대로 쓰기 어려운 경우가 많습니다. 그래서 성능이 좋은 방법들은 규칙으로 trajectory를 다듬거나 걸러 내고, 규칙 기반 방법의 한계도 함께 물려받습니다. 논문은 이것이 "학습으로 미리 정한 규칙을 대체한다는 원래 목적에 실패한 것"이라고 꼬집습니다.
- **고정된 목표.** 안전을 별도의 학습 loss로 넣으면 imitation loss와 충돌합니다. 학습이 끝난 모델의 주행 스타일(더 느리게, 더 부드럽게)을 나중에 바꾸기도 어렵습니다.

| 접근 | 동작 방식 | 실패하는 지점 |
|---|---|---|
| 규칙 기반 (IDM, PDM-Closed) | 중심선을 따라가며 사람이 짠 규칙을 적용 | 새로운 상황에 맞추기 어렵습니다. 규칙을 바꿀 때마다 엔지니어링 작업이 필요합니다. |
| 학습 기반 (PlanTF, refinement 없는 PLUTO) | Transformer가 사람의 trajectory를 모방하고, 후보를 여러 개 내기도 함 | 후보 가운데 품질이 낮은 것이 많고, closed loop에서 오차가 쌓입니다. |
| Hybrid (PDM-Hybrid, GameFormer, PLUTO) | Network가 제안하고 규칙이 다듬거나 선택 | 운전의 상당 부분을 규칙이 합니다. GameFormer는 refinement를 빼면 Val14 점수가 79.94에서 13.32로 떨어집니다. |
| 기존 diffusion planner (Diffusion-ES, STR) | 기존 framework에 diffusion loss를 얹거나 아주 큰 모델을 사용 | LLM이나 refinement에 의존하고 느립니다(계획 한 번에 0.5 s에서 11 s 이상). |

"품질이 낮다"는 것이 실제로 어떤 모습인지는 Figure 3에서 볼 수 있습니다.

![Figure 3. 좁은 도로에서 회전하는 closed-loop 장면의 한 프레임을, refinement 없는 학습 기반 planner 네 개로 비교한 것입니다. 파란색이 ego의 plan, 초록색이 주변 차량 예측입니다. Diffusion Planner는 매끄러운 plan 하나를 냅니다. GameFormer의 plan은 덜 매끄럽습니다. PlanTF와 PLUTO는 후보(회색)를 여러 개 그리지만 대부분 품질이 낮습니다. (논문 그림)](fig4.jpg)

## 핵심 아이디어

논문을 떠받치는 아이디어는 두 가지입니다.

1. **모든 차량의 미래를 함께 생성합니다.** Ego 차량과 가장 가까운 주변 차량 M대의 미래 trajectory를 배열 하나로 쌓고, diffusion model 하나로 생성합니다. 예측과 planning이 하나의 과제가 되므로, ego의 plan이 모델이 예상한 다른 차량의 움직임과 서로 맞아떨어집니다. 예측을 위한 loss를 따로 둘 필요도 없습니다.
2. **추론할 때 gradient로 조정합니다.** 원하는 조건(충돌하지 않기, 주행 가능 영역 안에 머물기, jerk 제한, 목표 속도 범위)을 trajectory에 대한 미분 가능한 energy로 씁니다. Denoising하는 동안 energy가 낮아지는 방향으로 sample을 밉니다. 다시 학습할 필요가 없고, energy 여러 개를 더해서 함께 쓸 수 있습니다.

**비유.** Diffusion model은 사람이 운전하는 모습을 아주 오랫동안 지켜본 운전자입니다. 장면 전체에 대해 자연스러운 trajectory를 스케치할 줄 압니다. Guidance는 조수석에 앉은 운전 강사입니다. 스케치가 아직 거칠 때 강사가 "조금 더 왼쪽으로", "더 천천히"라고 말하면, 운전자는 평소 운전처럼 느껴지는 범위 안에서 스케치를 고칩니다. 강사를 다른 사람으로 바꿔도 운전자를 다시 가르칠 필요는 없습니다.

| | 일반적인 학습 기반 planner | Diffusion Planner |
|---|---|---|
| 출력 | Ego trajectory. 후보를 여러 개 내기도 함 | Ego와 주변 차량 M = 10대의 trajectory를 함께 생성 |
| 주변 차량 예측 | 별도 모듈이나 추가 loss | 같은 diffusion loss |
| 안전 | 추가 학습 loss 또는 규칙 기반 refinement | 추론 시점의 energy guidance (선택) |
| 학습 후 스타일 변경 | 다시 학습 | Energy만 교체 |

## 작동 방식

```flow
1. 장면 token 만들기 | 반경 100 m 안의 주변 차량, 차선, 정적 물체를 MLP-Mixer로 encoding하고 작은 transformer로 합칩니다.
2. 모든 차량의 미래 쌓기 | 목표는 배열 하나입니다. Ego와 가장 가까운 주변 차량 10대, 10 Hz로 8 s, 각 state는 (x, y, cos θ, sin θ)입니다.
3. Denoising 학습 | 실제 미래에 노이즈를 섞고, diffusion transformer가 장면과 route를 보고 깨끗한 미래를 출력하도록 학습합니다.
4. 10 step sampling | 노이즈에서 시작해 DPM-Solver++로 diffusion ODE를 따라가고, low-temperature sampling을 씁니다.
5. Energy guidance (선택) | 모델이 추정한 깨끗한 trajectory에서 cost를 계산하고, 그 gradient를 score에서 뺍니다.
6. 추종과 재계획 | LQR controller가 ego trajectory를 따라갑니다. 다음 주기에 다시 계획합니다.
```

![Figure 1. 모델 전체 구조. 위: 주변 차량, 차선, 정적 물체를 encoding한 뒤 self-attention으로 합칩니다. 아래: decoder block 하나. 오른쪽: denoising 네 단계에서의 trajectory로, 흩어진 점(위)이 깔끔한 선(아래)으로 바뀝니다. 노란 상자가 ego 차량입니다. (논문 그림)](fig1.jpg)

### 1단계: 장면 token 만들기

**입력**은 ego 차량 주변 100 m 안의 모든 정보이고, nuPlan이 제공하는 벡터 형식입니다. **출력**은 decoder가 읽을 장면 token 집합 Q_f입니다.

| 입력 | 크기 | 내용 |
|---|---|---|
| 주변 차량 | 최대 32대, 과거 timestamp 21개(2 s), 각 11개 값 | 위치, heading, 속도, 크기, 종류 |
| 차선 | Polyline 70개, 각 20점, 점마다 12개 값 | 좌표, 신호등 상태, 제한 속도 |
| 정적 물체 | – | 위치, heading, 크기, 종류 |
| Route (navigation) | Route 차선 25개 | 좌표만 |

종류마다 고정된 크기로 padding하고, attention mask로 padding 부분을 가립니다.

차선과 주변 차량은 각자 **MLP-Mixer**를 통과합니다. Mixing layer 하나는 다음과 같습니다.

```
S = S + MLP(Sᵀ)ᵀ          점(또는 timestamp) 방향으로 섞기
S = S + MLP(S)            feature 방향으로 섞기
```

S는 차선 하나(20점 × 12 feature) 또는 주변 차량 하나(21 timestamp × 11 feature)를 담은 표입니다. 말로 풀면, 먼저 polyline의 점들끼리 정보를 주고받게 하고, 그다음 각 점의 feature들끼리 정보를 주고받게 하는 과정을 반복합니다. 몇 층을 거친 뒤 표를 pooling해서 차선 하나, 차량 하나당 token 하나로 만듭니다.

왜 이렇게 할까요? 논문이 밝힌 이유는 원래 벡터가 "정보가 듬성듬성하다"는 것입니다. 차선 위의 점 하나는 알려 주는 것이 거의 없고, 이런 벡터를 곧바로 합쳤더니 학습이 어려웠습니다. 그래서 MLP-Mixer로 polyline 하나를 먼저 밀도 높은 token 하나로 압축합니다. 정적 물체는 평범한 MLP를 거칩니다. 그 뒤에 일반적인 transformer encoder가 모든 token이 서로 attention하게 해서 Q_f를 만듭니다.

### 2단계: 모든 차량의 미래 쌓기

**입력**은 모든 차량의 로그에 기록된 미래입니다. **출력**은 diffusion model이 생성하도록 학습할 배열 x(0)입니다.

```
x(0) = [ ego:        x¹  x²  …  x^τ ]
       [ 주변 차량 1: x¹  x²  …  x^τ ]
       [ …                           ]
       [ 주변 차량 M: x¹  x²  …  x^τ ]
```

- 행 하나가 차량 하나입니다. Ego 차량과 가장 가까운 주변 차량 M = 10대입니다.
- 열 하나가 미래 timestep 하나입니다. τ = 80(10 Hz로 8 s)입니다.
- 각 칸은 (x, y, cos θ, sin θ)입니다. 논문은 "뒤에 붙는 LQR controller"에 필요한 것만 남겼다고 설명합니다.
- x(0), x(t)처럼 괄호 안의 숫자는 diffusion 시간입니다. 괄호 없는 위첨자는 trajectory 위의 시간입니다.

실제로 실행하는 것은 ego trajectory뿐인데 왜 주변 차량까지 예측할까요? 좋은 ego plan은 다른 차량이 무엇을 할지에 달려 있고, 주변 차량의 미래를 함께 supervision하면 closed-loop planning이 나아진다는 선행 연구가 있기 때문입니다. 보통은 예측 모듈이나 예측 loss를 따로 붙입니다. 이 논문에서는 주변 차량이 같은 sample의 행 몇 개일 뿐이고 같은 loss로 학습됩니다. 5단계의 충돌 energy도 바로 이 예측을 씁니다.

배열을 network에 넣는 방식에서 두 가지 세부 사항이 큰 차이를 만듭니다(결과의 ablation이 그 크기를 보여 줍니다).

- **현재 state를 붙입니다.** 각 행 앞에 그 차량의 현재 state를 이어 붙여 "분명한 출발점"을 줍니다. 모델이 각 trajectory가 어디서 시작하는지 추측할 필요가 없습니다.
- **Ego의 속도와 가속도는 뺍니다.** 이 값을 넣으면 모델이 지름길을 배웁니다. 현재의 움직임을 그대로 연장하기만 하고 장면을 보지 않게 됩니다.

### 3단계: Denoising 학습

**노이즈 섞기(forward 과정).** 0과 1 사이의 diffusion 시간 t에 대해 다음과 같습니다.

```
x(t) = α_t · x(0) + σ_t · ε,      ε ~ N(0, I),      α_t = √(1 − σ_t²)
```

- σ_t는 노이즈 수준입니다. t = 0에서 거의 0이고 t = 1에서 거의 1까지 커집니다.
- α_t는 데이터가 얼마나 남아 있는지를 나타냅니다. 이렇게 정하면 t → 1에서 x(t)가 완전한 표준 Gaussian 노이즈가 됩니다.

말로 하면, 실제 미래를 조금 줄이고 Gaussian 노이즈를 더하는 것입니다. 정규화한 좌표 하나의 실제 값이 1.0이고, σ_t = 0.6(따라서 α_t = 0.8)인 시점에 ε = −0.5가 뽑혔다고 합시다. x(t) = 0.8 × 1.0 + 0.6 × (−0.5) = 0.5입니다.

**Loss.** Network μ_θ는 깨끗한 배열을 직접 출력합니다.

```
L = E over x(0), t ~ U(0, 1), noise  of  ‖ μ_θ(x(t), t, C) − x(0) ‖²
```

말로 하면 "모든 차량의 노이즈 섞인 미래, 노이즈 수준, 장면 C를 줄 테니 실제 미래를 출력하라"입니다. C에는 현재 state, 장면 token, route가 들어 있습니다. Diffuser와 Diffusion Policy는 노이즈를 예측합니다. 아래 식에서 보듯이 두 방식은 서로 바꿔 쓸 수 있습니다.

**예측값에서 score로.** Sampling에는 score가 필요한데, 예측값에서 한 줄로 얻을 수 있습니다.

```
s_θ = ( α_t · μ_θ − x(t) ) / σ_t²
```

말로 하면, score는 지금의 노이즈 섞인 sample에서 (줄어든) 깨끗한 추정값 쪽을 가리키고, 노이즈 수준이 작을수록 커집니다. 앞의 예를 이어 가면, network가 0.5를 보고 1.0을 예측했을 때 s = (0.8 × 1.0 − 0.5) / 0.36 = +0.83이므로 "위로 움직여라"입니다.

**Decoder(diffusion transformer, DiT).**

![Figure 1의 decoder block(확대). 왼쪽에서 노이즈 섞인 배열 x(t)가 들어옵니다(파랑이 ego, 초록이 주변 차량이고 앞쪽 띠가 "현재 state"). 첫 번째 분홍 블록은 차량 사이의 multi-head self-attention입니다. 두 번째 분홍 블록은 cross-attention이고, 장면 token("Scenario Condition")이 key와 value가 됩니다. Route("Navigation Condition")는 위쪽에서 diffusion 시간 embedding t에 더해지고, 모든 layer norm(LN)의 scale과 shift를 정합니다. 이 블록을 N번 반복하고, 마지막 층이 denoising된 배열을 출력합니다. (논문 그림)](fig6.jpg)

Figure 1의 decoder를 왼쪽부터 읽어 봅시다.

- **Self-attention**은 차량 11대 사이에 정보를 섞습니다. Ego 행과 주변 차량 행이 누가 먼저 갈지 맞추는 곳이 여기입니다.
- **Cross-attention**은 장면을 읽습니다. x = x + MHCA(x, Q_f), 그다음 x = x + FFN(x)입니다. MHCA는 multi-head cross-attention, FFN은 feed-forward layer입니다.
- **Route와 diffusion 시간**은 다른 방식으로 들어갑니다. Route embedding(전용 MLP-Mixer의 출력)을 시간 embedding에 더하고, 그 합이 layer norm의 scale과 shift를 정합니다("adaptive layer norm"). 그래서 route가 우연히 route에 attention한 token만이 아니라 모든 block의 모든 token에 영향을 줍니다.

Network는 작습니다. Encoder block 3개, decoder block 3개, hidden size 192, attention head 6개입니다.

**데이터 처리.** 논문은 세 가지 처리를 제시하고, ablation을 보면 이것들이 구조만큼 중요합니다.

- **Augmentation.** Ego의 현재 state(x, y, heading, 속도, 가속도)를 작은 균일 분포 난수만큼 흔들되 속도는 양수로 유지합니다. 그다음 로그의 미래 앞부분을, 흔든 state에서 출발해 로그 trajectory로 돌아가는 5차 다항식으로 바꿉니다(우리가 표기를 읽은 바로는 2 s 지점에서 다시 합류합니다). 모델은 이 데이터로 경로에서 벗어났을 때 되돌아오는 법을 배우고, closed-loop 주행에 꼭 필요한 능력입니다. 흔드는 크기는 논문에 나와 있지 않습니다.
- **Ego 중심 좌표계.** 모든 값을 ego 차량 좌표계로 표현합니다.
- **Z-score 정규화.** 차는 옆보다 앞으로 훨씬 멀리 움직입니다. 그래서 x는 (x − 10) / 20, y는 y / 20으로 정규화합니다. 50 m 앞, 2 m 왼쪽의 점은 (2.0, 0.1)이 됩니다.

| 학습 설정 | 값 |
|---|---|
| 데이터 | nuPlan에서 뽑은 시나리오 100만 개 |
| 하드웨어 | NVIDIA A100 80 GB GPU 8장 |
| Batch size / epoch | 2048 / 500, warm-up 5 epoch |
| Optimizer | AdamW, learning rate 5e-4 |
| Noise schedule | Variance-preserving, 선형, β는 0.1에서 20 |

### 4단계: 10 step sampling

**입력**은 장면과 노이즈 배열이고, **출력**은 차량 11대의 깨끗한 trajectory x(0)입니다.

생성은 **diffusion ODE**를 따릅니다.

```
dx(t) = [ f(t) · x(t)  −  ½ · g(t)² · ∇ log q_t(x(t)) ] dt
```

- f(t)와 g(t)는 noise schedule로 정해지는 고정 함수입니다.
- ∇ log q_t(x(t))가 score이고, 3단계의 식을 거쳐 network가 제공합니다.

말로 하면, 각 diffusion 시간마다 sample에 속도가 정해져 있고, 그 속도를 t = 1에서 t = 0까지 거꾸로 적분하면 노이즈가 매끄럽고 결정적인 경로를 따라 데이터로 옮겨집니다. 무작위성은 출발 노이즈에만 있습니다.

ODE이기 때문에 수치 solver가 큰 step을 밟을 수 있습니다. 논문은 고차 solver인 **DPM-Solver++**로 10 step을 씁니다. Diffuser와 Diffusion Policy는 기본 sampler로 20–100 step이 필요했습니다.

**Low-temperature sampling.** Sampling 노이즈를 "temperature"만큼 줄입니다(여기서는 0.5, 뒤에 refinement 모듈이 붙으면 0.1). 노이즈가 작으면 sample이 분포의 중심 가까이에서 나오므로, 같은 장면에서 계획을 반복해도 거의 같은 plan이 나옵니다. 주기마다 mode를 오가는 planner는 차를 이리저리 흔들 것입니다. 논문은 값만 주고 식은 주지 않습니다.

![Figure 7. Denoising step 수(행, 5–25)와 temperature(열, 0.1–1.0) 조합마다의 Val14 점수. 진할수록 좋습니다. 25칸 모두 89.29와 89.87 사이이고, 가장 좋은 칸은 10 step, temperature 0.5입니다. (논문 그림)](fig8.jpg)

Figure 7을 보면 결과가 이 설정에 얼마나 둔감한지 알 수 있습니다. 표 전체의 폭이 0.6점입니다. 5 step만으로도 89.5–89.8점이 나옵니다. 오른쪽 두 열(temperature 0.8과 1.0)이 조금 옅으므로, temperature를 낮추지 않고 sampling하면 약간 손해를 봅니다.

**속도.** 논문은 A6000 GPU 한 장에서 약 20 Hz, 즉 trajectory 11개 전체에 0.05 s라고 보고합니다.

### 5단계: Energy guidance (선택)

**입력**은 학습이 끝난 모델과 미분 가능한 cost function 하나 이상이고, **출력**은 cost가 낮은 쪽으로 치우친 sample입니다. 다시 학습하는 것은 없습니다.

목표는 기울인 분포에서 sampling하는 것입니다.

```
p₀(x(0)) ∝ q₀(x(0)) · exp( −E(x(0)) )
```

q₀는 모델이 배운 분포(사람다운 운전)이고 E는 energy이며, 원하는 trajectory일수록 낮습니다. 말로 하면 사람다우면서 cost도 낮은 trajectory를 원한다는 뜻입니다. Diffuser와 같은 곱의 형태입니다.

Classifier guidance는 score를 이렇게 바꿉니다.

```
s̃ = s_θ − ∇E
```

어려운 점이 있습니다. E는 깨끗한 trajectory에서 정의되는데, sampling 도중에는 노이즈 섞인 x(t)밖에 없습니다. 고전적인 해법은 노이즈 섞인 데이터로 두 번째 network를 학습하는 것입니다. 이 논문은 대신 **diffusion posterior sampling**을 씁니다.

```
∇ log p_t(x(t)) ≈ ∇ log q_t(x(t)) − ∇_x(t) E( μ_θ(x(t), t, C) )
```

말로 하면, 모델에게 지금 시점의 가장 그럴듯한 깨끗한 trajectory μ_θ를 묻고, 그 추정값에서 cost를 계산한 뒤, network를 거슬러 노이즈 섞인 sample까지 미분합니다. 미분 가능한 cost라면 무엇이든 그대로 꽂을 수 있고, cost가 여러 개면 더하기만 하면 됩니다.

논문의 energy 네 가지는 다음과 같습니다.

| Energy | 계산하는 것 | 형태 |
|---|---|---|
| 충돌 회피 | 매 timestep에서 ego box와 예측한 각 주변 차량 box 사이의 signed distance D | 페널티 Ψ(ω · max(1 − D / r, 0))를 기여하는 쌍의 수로 평균 |
| 주행 가능 영역 | 지도의 signed distance field M으로 구한, ego가 차선 밖으로 나간 거리 | 페널티 Ψ(ω · M)를 밖으로 나간 점의 수로 평균 |
| 승차감 | 종방향 jerk(위치의 3차 미분) | 한계 j_max를 넘은 양의 제곱 |
| 목표 속도 | 계획한 평균 속도 | 범위 [v_low, v_high] 밖으로 벗어난 거리의 제곱 |

Ψ(x) = eˣ − x가 페널티의 모양이고, r은 "충돌에 민감한 거리"입니다. 충돌 항을 r = 2 m, ω = 1이라는 임의의 값으로 계산해 봅시다(논문은 실제 값을 주지 않습니다).

- 간격 D = 3 m: max(1 − 1.5, 0) = 0이므로 Ψ = 1이고 기울기 eˣ − 1은 0입니다. 밀지 않습니다.
- 간격 D = 1 m: 인자가 0.5이고 Ψ = 1.15, 기울기 0.65입니다. 살짝 떼어 놓습니다.
- 겹침 D = −0.5 m: 인자가 1.25이고 Ψ = 2.24, 기울기 2.49입니다. 세게 밀어냅니다.

즉 r 바깥에서는 gradient가 정확히 0이고, 안쪽에서 부드럽게 시작해 box가 가까워질수록 빠르게 커집니다. 논문이 energy 설계에 대해 준 조언을 그대로 따른 것이고, 가져다 쓸 만한 조언입니다.

- **매끄럽고 연속적인 gradient**가 안정적인 trajectory를 만듭니다.
- **드문드문한 gradient.** 무언가 잘못될 때(충돌이 가까울 때)만 gradient가 생겨야 합니다.
- **미분량은 간접적으로 유도합니다.** 속도를 조절하고 싶으면 속도가 아니라 trajectory 길이(위치)를 유도합니다.
- **크기를 일정하게 유지합니다.** 기여하는 점의 수로 cost를 평균하면 아슬아슬한 순간이 하나일 때와 열 개일 때의 gradient 크기가 비슷해집니다.

목표 속도의 범위가 10–14 m/s일 때, 계획한 평균 속도가 7 m/s면 E = (10 − 7)² = 9이고 12 m/s면 0입니다. (논문에 인쇄된 속도와 승차감 energy 식은 각 차이의 두 항 순서가 반대로 되어 있어서, 그대로 읽으면 한계 **안에** 있을 때 페널티를 줍니다. 여기서는 논문 본문과 Figure 4에 맞는 형태로 적었습니다.)

### 6단계: 추종과 재계획

x(0)의 ego 행을 nuPlan의 LQR controller에 넘기면, controller가 실제 조향과 가속을 만듭니다. 주변 차량 행은 예측일 뿐입니다. 다음 planning 주기에는 새 장면에서 모든 것을 다시 계산합니다.

## 예시로 따라가기

**1부. Guidance를 받는 waypoint 하나.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 3 s 뒤의 ego waypoint 하나만 보고, 그중에서도 횡방향 위치 y(왼쪽이 양수)만 봅니다. 차선 경계는 y = +1.5 m에 있습니다. 같은 차선 뒤쪽에서 더 빠른 차가 다가옵니다.

| 설정 | 3 s 시점의 y | 상대 차와의 간격 | 차선 안인가 |
|---|---|---|---|
| Guidance 없음 | 0.0 m | 0.4 m | 예 |
| 충돌 energy만 | +2.3 m | 2.7 m | 아니요, 0.8 m 벗어남 |
| 충돌 + 주행 가능 영역 energy | +1.2 m | 1.6 m | 예 |

충돌 energy가 아는 것은 "상대 box에서 멀어져라"뿐입니다. 그래서 그곳이 어디든 gradient가 사라질 때까지 waypoint를 옆으로 밉니다. 주행 가능 영역 energy를 더하면 waypoint가 차선을 벗어날수록 커지는 두 번째 gradient가 생깁니다. Sample은 두 gradient가 균형을 이루면서 diffusion model이 보기에도 그럴듯한 곳에 자리 잡습니다.

**2부. 논문에 나온 같은 상황.**

![Figure 2. 같은 출발점에서 시작한 closed-loop 주행. 노란 상자가 ego 차량, 어두운 상자가 다른 차량, 초록색이 주행 가능 영역입니다. 빨간 일점쇄선: 충돌 guidance만 쓰면 ego가 뒤에서 다가오는 차를 피하려고 도로를 벗어납니다. 빨간 실선: 주행 가능 영역 guidance를 더하면 도로 위에 머물면서도 안전합니다. (논문 그림)](fig2.jpg)

Figure 2가 nuPlan에서 일어난 바로 이 상황입니다. 충돌 guidance만 쓰면 ego가 뒤에서 다가오는 차량을 피하려고 도로 밖으로 빠집니다. 두 energy를 함께 쓰면 도로 위에 머물면서 안전도 유지합니다.

부록에는 energy를 하나씩 켠 사례가 열두 개 더 있습니다.

![Figure 9. Closed-loop 사례 열두 개. 위 두 줄: 충돌 guidance. 아래 줄: 주행 가능 영역 guidance. 각 칸에서 점선은 guidance 없이 달린 결과이고, 속이 빈 노란 상자는 안전 사고가 난 위치입니다. 실선은 guidance를 켠 결과이고, 속이 찬 노란 상자는 ego가 최종적으로 멈춘 위치입니다. (논문 그림)](fig10.jpg)

Figure 9의 각 칸에서 먼저 속이 빈 상자를 찾으세요. Guidance 없이 달린 차가 충돌하거나 도로를 벗어난 곳입니다. 그다음 실선을 따라가 보면, guidance를 켠 차는 횡방향으로 조금 비켜 가거나 속도를 바꿔 같은 지점을 지나 계속 달립니다. 수정 폭이 작다는 점이 핵심입니다. Guidance는 모델이 이미 그럴듯하다고 보는 plan을 조금 휘게 할 뿐입니다.

**3부. 실행 시점에 속도와 승차감 바꾸기.**

![Figure 4(오른쪽 그래프). 위: 15 s 동안의 ego 속도. 빨간 점선이 목표 범위인 10–14 m/s입니다. 진한 파랑(속도 guidance 사용)은 범위 안에 머뭅니다. 옅은 파랑(미사용)은 대략 6–8 m/s까지 떨어집니다. 아래: 종방향 jerk. 점선(guidance 없음)은 빨간 한계선 아래에서 시작합니다. 충돌 guidance와 승차감 guidance를 함께 쓴 진한 선은 한계선 위에 머뭅니다. (논문 그림. 값은 그래프에서 읽은 것입니다.)](fig5.jpg)

| 단계 | 저자들이 한 일 | 결과 |
|---|---|---|
| 1 | 차선의 제한 속도 입력을 모두 가려서 모델이 속도에 대한 단서를 받지 못하게 함 | Guidance가 없으면 차가 속도를 줄입니다 |
| 2 | 목표 속도 energy를 켜고 범위를 10–14 m/s로 설정 | 속도가 범위 안에 머물고 변화도 매끄럽습니다 |
| 3 | 다른 장면에서 충돌 guidance를 켠 뒤 승차감 guidance를 추가 | Jerk가 한계 안에 머물고, 두 energy가 동시에 동작합니다 |

**4부. 한 장면에서 나오는 여러 미래.**

![Figure 5. 교차로. 옅은 파랑: navigation 입력 없이 sampling을 반복하면 좌회전, 직진, 우회전의 세 묶음이 뚜렷하게 나뉘어 나옵니다. 진한 파랑: route를 주면 plan이 route를 따라갑니다. (논문 그림)](fig3.jpg)

같은 출발점에서 low-temperature sampling을 끄고 route도 주지 않은 채 여러 번 sampling하면 뚜렷이 구분되는 세 가지 행동이 나옵니다. Route를 주면 모델은 그 route를 따릅니다. 모델은 분포 전체를 학습했고, 조건이 그중 하나의 mode를 고르는 것입니다.

## 결과

**실험 구성.** nuPlan closed-loop 시뮬레이션이고 시나리오 묶음은 Val14, Test14, Test14-hard 세 가지입니다. 점수는 시나리오 평균이고 0–100점입니다. 아래 표의 각 칸은 non-reactive / reactive 순서입니다. Baseline은 대부분 공식 코드 저장소의 checkpoint를 썼고, GameFormer만 다시 학습했습니다. "Diffusion Planner + refinement"는 기존 refinement 모듈(STR2의 것으로, 출력에 offset을 주고 모든 후보에 점수를 매깁니다)을 파라미터 조정 없이 그대로 붙인 것입니다.

**규칙을 쓰지 않는 학습 기반 planner.**

| Planner | Val14 | Test14-hard | Test14 |
|---|---|---|---|
| PDM-Open\* | 53.53 / 54.24 | 33.51 / 35.83 | 52.81 / 57.23 |
| UrbanDriver | 68.57 / 64.11 | 50.40 / 49.95 | 51.83 / 67.15 |
| GameFormer (refinement 없음) | 13.32 / 8.69 | 7.08 / 6.69 | 11.36 / 9.31 |
| PlanTF | 84.27 / 76.95 | 69.70 / 61.61 | 85.62 / 79.58 |
| PLUTO (refinement 없음)\* | 88.89 / 78.11 | 70.03 / 59.74 | **89.90** / 78.62 |
| **Diffusion Planner** | **89.87 / 82.80** | **75.99 / 69.22** | 89.19 / **82.93** |

\* 미리 탐색한 reference line을 입력으로 받습니다. 논문은 이를 planning을 쉽게 만드는 사전 지식으로 표시해 두었습니다.

**규칙 기반·hybrid planner와 사람의 로그.**

| Planner | Val14 | Test14-hard | Test14 |
|---|---|---|---|
| 사람의 로그 재생 | 93.53 / 80.32 | 85.96 / 68.80 | 94.03 / 75.86 |
| IDM (규칙) | 75.60 / 77.33 | 56.15 / 62.26 | 70.39 / 74.42 |
| PDM-Closed (규칙) | 92.84 / 92.12 | 65.08 / 75.19 | 90.05 / 91.63 |
| PDM-Hybrid | 92.77 / 92.11 | 65.99 / 76.07 | 90.10 / 91.28 |
| GameFormer (hybrid) | 79.94 / 79.78 | 68.70 / 67.05 | 83.88 / 82.05 |
| PLUTO (hybrid) | 92.88 / 76.88 | **80.08** / 76.88 | 92.23 / 90.29 |
| **Diffusion Planner + refinement** | **94.26 / 92.90** | 78.87 / **82.00** | **94.80 / 91.75** |

![Figure 8(시나리오 네 개 중 하나). 교차로에서의 closed-loop 주행을 왼쪽부터 0, 5, 10, 15 s 시점에 보여 줍니다. 노란 상자가 ego 차량, 파란 선이 그 시점의 plan, 초록 선이 주변 차량 예측, 어두운 상자가 다른 차량입니다. Ego가 기다리는 동안(처음 두 프레임)에는 plan이 짧고, 길이 열리면 회전 구간을 따라 길게 뻗습니다. (논문 그림. 행동에 대한 설명은 그림을 보고 우리가 읽은 것입니다.)](fig9.jpg)

**다른 종류의 차량.** 저자들은 Haomo.AI의 소형 자율 배송 차량으로 약 200시간 분량의 데이터를 모았습니다. nuPlan 차량보다 훨씬 작고, 천천히 달리며, 자전거 도로를 이용하고, 보행자와 자전거를 자주 만납니다. 모든 방법을 이 데이터로 다시 학습하고 nuPlan 지표로 평가했습니다.

| | 배송 차량 | nuPlan 차량 |
|---|---|---|
| 폭 / 길이 | 1.03 m / 2.34 m | 2.30 m / 5.18 m |
| 높이 / 축간거리 | 1.65 m / 1.20 m | 1.78 m / 3.09 m |

| Planner | Score | Collisions / TTC | Drivable / Comfort / Progress |
|---|---|---|---|
| IDM (규칙) | 75.38 | 86.00 / 79.43 | 99.43 / 89.14 / 95.43 |
| PDM-Closed (규칙) | 80.95 | 86.51 / 80.00 | 100.0 / 97.21 / 97.47 |
| PDM-Hybrid | 80.72 | 86.50 / 77.00 | 100.0 / 92.50 / 99.00 |
| GameFormer (hybrid) | 51.35 | 82.50 / 72.50 | 65.00 / 98.00 / 90.00 |
| PLUTO (hybrid) | 83.49 | 88.95 / 85.64 | 99.45 / 94.47 / 97.79 |
| PDM-Open | 64.84 | 75.75 / 70.50 | 93.50 / 98.50 / 95.00 |
| GameFormer (refinement 없음) | 22.41 | 62.00 / 57.50 | 33.00 / 98.50 / 77.00 |
| PlanTF | 90.89 | 95.00 / 90.50 | 99.50 / 96.00 / 99.50 |
| PLUTO (refinement 없음) | 87.77 | 92.69 / 87.64 | 99.44 / 97.19 / 98.88 |
| **Diffusion Planner** | **92.08** | **96.00 / 91.00** | 100.0 / 94.00 / 100.0 |

모든 열이 높을수록 좋은 점수입니다. TTC는 time-to-collision(충돌까지 남은 시간)입니다.

**Ablation (Test14, non-reactive).**

| 변형 | 점수 |
|---|---|
| 전체 모델 | 89.19 |
| Z-score 정규화 제거 | 85.02 |
| State를 흔든 뒤의 interpolation 제거 | 83.78 |
| Ego state를 빼는 대신 state dropout encoder 사용 | 82.90 |
| Decoder에서 현재 state 제거 | 81.11 |
| Ego 속도, 가속도, yaw rate를 입력에 유지 | 78.65 |
| Augmentation 전체 제거 | 76.53 |

![Figure 6. 미래를 생성하는 주변 차량 수 M(5, 10, 15, 32)에 따른 Test14 점수. 점선은 PlanTF(85.62)입니다. M = 10에서 가장 높고(89.19), 5와 15에서는 약 88, 32에서는 약 84.4로 PlanTF보다 낮아집니다. (논문 그림. 89.19와 85.62를 제외한 값은 그래프에서 읽은 것입니다.)](fig7.jpg)

**다른 diffusion planner와의 비교(non-reactive).**

| Planner | Val14 | Test14-hard | 계획 한 번의 시간 |
|---|---|---|---|
| Diffusion-ES (LLM 없음) | 50 | – | – |
| Diffusion-ES (LLM 사용) | 92 | – | 0.5 s |
| STR-16M | 45.06 | 27.59 | – |
| STR2-CPKS-800M (refinement 없음) | 65.16 | 52.57 | 11 s 초과 |
| **Diffusion Planner** | 89.87 | 75.99 | 0.04 s |

숫자를 읽는 법은 다음과 같습니다.

- **순수 학습 기반 planner로는 6개 열 중 5개에서 1위입니다.** Test14 non-reactive에서는 refinement 없는 PLUTO가 앞서는데(89.90 대 89.19), PLUTO는 미리 탐색한 reference line을 입력으로 받습니다.
- **차이가 가장 큰 곳은 reactive 열입니다.** Val14 reactive에서 82.80점이고, 비교 대상은 78.11점과 76.95점입니다.
- **Refinement는 여전히 3–13점의 가치가 있습니다.** Diffusion Planner의 두 행을 비교해 보면 Val14 non-reactive에서 89.87 → 94.26, Test14-hard reactive에서 69.22 → 82.00입니다. "규칙이 필요 없다"는 말은 좋은 성능에 대해서는 맞지만 최고 성능에 대해서는 맞지 않습니다.
- **Refinement를 붙이면 Val14 non-reactive에서 사람의 로그보다 점수가 높습니다**(94.26 대 93.53). 로그는 상황에 반응하지 못하므로, 이 결과는 planner의 성능만큼이나 지표의 성격도 보여 줍니다. Test14-hard non-reactive에서는 PLUTO가 1위를 지킵니다(80.08).
- **규칙 비중이 큰 planner일수록 다른 차량으로 옮겼을 때 많이 떨어집니다.** 배송 차량에서 PLUTO는 nuPlan에 맞춰 조정된 refinement를 쓸 때(83.49)가 쓰지 않을 때(87.77)보다 점수가 낮고, GameFormer는 51.35점까지 떨어집니다.
- **배송 차량에서 가장 약한 열은 Comfort입니다.** 94.00점으로, PlanTF(96.00)와 refinement 없는 PLUTO(97.19)보다 낮습니다.
- **데이터 처리가 10점 넘는 차이를 만듭니다.** Augmentation을 빼면 12.7점, ego state를 남기면 10.5점이 떨어집니다. PlanTF가 쓰는 해법인 state dropout encoder는 그중 일부만 되찾습니다(82.90).
- **주변 차량이 많다고 좋은 것은 아닙니다.** 10대 대신 32대의 미래를 생성하면 5점 가까이 떨어집니다(Figure 6). 논문은 주변 차량이 너무 많으면 ego에게 노이즈가 된다고 설명합니다.
- **숫자가 조금 어긋나는 곳이 있습니다.** Diffusion planner 비교표에는 계획 한 번에 0.04 s라고 적혀 있지만, 본문은 약 20 Hz라고 하고 부록은 0.05 s라고 합니다. 또 PLUTO의 reactive 점수가 Val14와 Test14-hard 모두 76.88로 인쇄되어 있습니다.

## 한계

- **센서 입력에서 plan까지 가는 방법이 아닙니다.** 저자들도 이 방법이 벡터화된 지도와 검출된 주변 차량에 의존한다고 밝힙니다. nuPlan에서는 둘 다 오차 없이 주어집니다.
- **횡방향 기동.** 저자들은 크게 차선을 바꾸거나 회피하는 기동이 여전히 어렵다고 보고합니다. 데이터 대부분이 직진 주행이라는 점이 주된 원인이고, augmentation은 어느 정도만 도움이 됩니다. 규칙 기반 방법은 reference trajectory를 받기 때문에 이 부분을 더 잘한다고도 적었습니다.
- **Controller와의 차이.** 모델의 출력은 스로틀과 조향이 아니라 pose입니다. 그래서 tracker가 만든 실제 움직임이 plan과 어긋날 수 있습니다.
- **Guidance는 강제가 아닙니다.** Sample을 조금씩 밀어 줄 뿐이고, 충돌이 없다거나 동역학적으로 실행 가능하다는 보장은 없습니다. 논문도 guidance의 효과를 사례로만 보여 줍니다. Guidance를 켰을 때와 껐을 때의 benchmark 점수가 없고, guidance step은 network를 거슬러 backward pass를 해야 하는데 그 시간도 나와 있지 않습니다.
- **손으로 만든 energy.** 저자들은 energy function을 guidance가 동작한다는 것을 보이려고 고른 것이고 최적이 아닐 수 있다고 밝힙니다. 가중치(ω, r, j_max)도 나와 있지 않습니다.
- **시뮬레이션뿐입니다.** 배송 차량 데이터는 실제 데이터지만 평가는 nuPlan framework 안의 closed-loop 시뮬레이션입니다.
- **학습 규모.** 시나리오 100만 개를 A100 GPU 8장으로 학습했습니다.
- **부록의 부호 실수.** 목표 속도와 승차감 energy의 인쇄된 식이 주변 본문과 맞지 않습니다(5단계 참고).

## 궁금할 만한 질문

**Q. Classifier guidance라고 부르는데, classifier는 어디 있나요?**
없습니다. 고전적인 classifier guidance(그리고 Diffuser의 return guide)에서는 노이즈 섞인 sample로 두 번째 network를 학습해서 모든 노이즈 수준에서 gradient가 의미 있게 만듭니다. 이 논문은 diffusion model이 스스로 추정한 깨끗한 trajectory μ_θ에서 cost를 계산하고 모델을 거슬러 미분합니다. 이 기법을 diffusion posterior sampling이라고 부릅니다. 장점은 미분 가능한 cost라면 학습 없이 무엇이든 쓸 수 있다는 것입니다. 대가는 guidance step마다 모델을 통과하는 backward pass이고, 이 때문에 planning이 얼마나 느려지는지는 논문에 없습니다.

**Q. Table 1의 점수는 guidance를 쓴 결과인가요?**
논문이 명시하지는 않습니다. 주요 결과를 "추가 후처리 없이 모델 출력을 그대로 쓴" 결과라고 설명하고, guidance는 따로 사례 연구로 보여 줍니다. 우리는 benchmark 점수가 guidance 없이 나온 것이라고 읽습니다. Guidance를 켜고 끈 표가 자연스러운 실험이었을 텐데 빠져 있습니다.

**Q. Ego 속도를 빼면 왜 좋아지나요? Planner라면 자기가 얼마나 빨리 달리는지 알아야 하지 않나요?**
Ablation 결과는 분명합니다. 속도, 가속도, yaw rate를 입력으로 넣으면 점수가 89.19에서 78.65로 떨어집니다. PlanTF와 open-loop planning 연구들도 같은 설명을 내놓는데, 지름길을 배운다는 것입니다. 로그 데이터에서는 미래가 지금 움직임의 매끄러운 연장인 경우가 대부분이어서, network가 장면을 무시하고 연장하는 법만 배웁니다. Closed loop에서는 이것이 자기 오차를 키웁니다. 그렇다면 모델이 속도를 어떻게 판단하는지는 논문이 다루지 않습니다. 우리의 해석으로는 차선 형상, 제한 속도, 주변 차량의 움직임에 그 정보가 충분히 담겨 있고, 실제 차량 state는 LQR tracker가 다룹니다.

**Q. Diffusion Policy는 100 step으로 학습했는데, 여기서는 왜 10 step이면 충분한가요?**
이유는 두 가지입니다. 하나는 sampler가 고차 ODE solver(DPM-Solver++)라서 같은 정확도에서 기본 sampler보다 훨씬 큰 step을 밟는다는 것입니다. 다른 하나는 low-temperature sampling이 다양성 전체가 아니라 전형적인 sample 하나만 요구한다는 것입니다. Figure 7을 보면 5 step으로 줄여도 잃는 점수는 많아야 0.몇 점입니다.

**Q. 규칙이 필요 없다면서 refinement 모듈은 왜 붙이나요?**
Hybrid planner와 같은 조건에서 비교하기 위해서이고, 실제로 도움이 되기 때문입니다. Val14 non-reactive에서 4.4점, Test14-hard reactive에서 12.8점이 오릅니다. 우리의 해석으로는 diffusion model이 제안의 품질을 해결하고, 규칙 기반 채점기는 모방 모델이 나쁘다는 것을 알 수 없는 드문 나쁜 plan을 여전히 걸러 냅니다. 배송 차량 결과는 반대 측면을 보여 줍니다. 한 차량에 맞춰 조정한 refinement는 다른 차량에서 오히려 해가 될 수 있습니다.

**Q. Trajectory diffusion model에 guidance를 주는 Diffuser와 무엇이 다른가요?**
Diffuser는 고정된 환경에서 agent 하나의 state와 action을 생성하고, 학습한 return 예측기로 guidance를 줍니다. Diffusion Planner는 매 주기 새 장면(지도, 주변 차량, route)을 조건으로 받아 여러 agent의 trajectory를 함께 생성하고, 깨끗한 sample을 예측하며, ODE solver로 10 step만에 sampling하고, 학습이 필요 없는 해석적 cost로 guidance를 줍니다. "prior × exp(−cost)"라는 곱의 형태는 같은 아이디어입니다.

**Q. 내 데이터로 돌리려면 무엇이 필요한가요?**
벡터화된 지도(제한 속도와 신호등 상태가 붙은 차선 polyline), 2 s 이력이 있는 주변 차량 추적 결과, 차선 집합으로 표현한 route, 그리고 학습용 ego 주행 로그입니다. 배송 차량 실험이 방법을 보여 줍니다. 로그를 nuPlan 형식으로 바꾸고, 차량 파라미터를 바꾸고, 다시 학습하면 됩니다. 모델은 작지만 논문의 학습은 시나리오 100만 개에 A100 8장을 썼고, 더 작은 데이터셋으로는 시험하지 않았습니다.

## 실전 관점

**주차 스택에서의 위치.** Trajectory 형식인 (x, y, cos θ, sin θ)는 후진 구간도 표현할 수 있으므로 구조상 주차에 쓰지 못할 이유가 없습니다. 학습 데이터는 고전적인 planner로 만들 수 있습니다. TargetTree-RRT\*(T-ASE 2022) 같은 target-tree planner와 좁은 공간용 planner로 주차장 하나에서 실행 가능한 기동 수천 개를 생성하면 됩니다. Energy도 고전적인 주차 planner가 이미 가지고 있는 것들입니다. 차량 footprint에서 주차된 차와 기둥까지의 signed distance, 주차 칸에 대한 최종 pose 오차, curvature 페널티가 그렇습니다. Ego와 주변 차량을 함께 생성하는 구조는 마주 오는 차가 있는 통로 상황에도 잘 맞습니다.

**실제 차에서 문제가 될 부분.**

- **좁은 공간에서의 guidance.** 주차 칸은 양옆 여유가 수십 cm뿐입니다. "대체로 충돌하지 않는다"로는 부족하고, guidance는 continuous curvature도, 실행 가능한 기어 전환도 보장하지 않습니다.
- **Augmentation이 후진을 막습니다.** 논문은 state를 흔들 때 "차량이 후진을 배우지 않도록" 속도를 항상 양수로 유지합니다. 주차에 쓰려면 이 단계를 새로 설계해야 합니다.
- **완벽한 입력.** 이 planner는 정확한 차선과 추적된 box가 주어진다고 가정합니다. GNSS가 닿지 않는 주차장에서는 둘 다 SLAM과 인식에서 나오고 drift가 있습니다.
- **횡방향에 약합니다.** 주차는 거의 전부가 횡방향 이동과 heading 변화입니다. 저자들이 모델이 가장 약하다고 말한 바로 그 영역입니다.

**일주일 안에 해 볼 실험.** CARLA나 다른 시뮬레이터에서 planner가 생성한 주차 기동으로 작은 모델(block 3개, hidden 192)을 학습합니다. 충돌 guidance와 주차 칸 정렬 guidance를 썼을 때와 쓰지 않았을 때의 성공률과 최소 여유 거리를 비교하고, 계획 시간은 target-tree planner만 쓴 경우와 비교합니다. 주차장 하나의 데이터는 nuPlan보다 훨씬 작으므로 연구실 장비로 충분할 것입니다(우리의 예상이고 논문에서 확인한 내용은 아닙니다).

**논문 아이디어.** Nonholonomic 제약(curvature, cusp)을 반영하는 guidance에 sampling 기반 보정 단계를 더한, feasibility가 보장되는 diffusion 주차 planner입니다. 좁은 공간에서는 sample을 RRT\*의 seed(committed trajectory 분포 planner의 learned sampler 아이디어, IROS 2023)나 MPC의 warm start로 쓰고, 보장은 고전적인 planner가 맡게 합니다.

**2026년의 독자가 가져갈 것.** 역할 분담입니다. Diffusion model이 사람다운 행동을 배우고 guidance가 목적을 더합니다. Ablation 표가 주는 덜 화려한 교훈도 있습니다. State를 흔들어 주는 augmentation, 정규화, ego 속도라는 지름길을 없애는 일이 어떤 생성 모델을 쓰느냐보다 더 큰 차이를 만듭니다. Planning 연구실에게 좋은 energy와 제약 조건을 설계하는 일은 자리만 바뀐 고전적인 planning 연구입니다.

## 용어 정리

- **Score**: 노이즈 섞인 데이터의 log-density gradient. 노이즈 섞인 sample을 더 그럴듯하게 만드는 방향입니다.
- **Diffusion ODE**: 노이즈를 데이터로 옮기는 결정적인 미분방정식. 학습하는 부분은 score뿐입니다.
- **Classifier guidance**: sampling할 때 cost(energy)의 gradient로 score를 바꿔 출력을 원하는 쪽으로 기울이는 방법.
- **Diffusion posterior sampling**: 그 cost를 모델이 스스로 추정한 깨끗한 sample에서 계산해, classifier를 따로 학습하지 않아도 되게 하는 방법.
- **Energy function**: trajectory에 대한 미분 가능한 cost. 바람직한 행동일수록 값이 낮습니다.
- **Closed loop / open loop**: planner가 직접 운전해 자기 행동의 결과를 다시 보게 되는 평가 / 기록된 로그와 비교만 하는 평가.
- **Non-reactive / reactive**: 다른 차량이 로그대로 움직이는 모드 / ego 차량에 반응하는 모드.
- **DiT (diffusion transformer)**: denoising network로 쓰는 transformer. Adaptive layer norm으로 조건을 넣습니다.
- **DPM-Solver++**: diffusion model을 적은 step(여기서는 10)으로 sampling하는 고차 solver.
- **Low-temperature sampling**: sampling 노이즈를 줄여 반복할 때마다 비슷한 sample이 나오게 하는 방법.
- **Refinement**: trajectory에 offset을 주고 점수를 매겨 고르는 규칙 기반 후처리.
