> **TL;DR** ParkDiffusion은 주차장에서 ego 차량 주변의 모든 차와 보행자가 앞으로 4초 동안 어디로 갈지 예측합니다. Agent마다 서로 다른 미래 6개를 확률과 함께 내놓습니다. 지도는 두 번에 나눠 읽고(먼저 넘어갈 수 있는 노면 표시, 다음에 단단한 장애물), agent가 차인지 사람인지를 network에 알려 주며, network가 낸 가속도를 간단한 운동 모델로 적분해 trajectory를 만든 뒤 diffusion step 몇 번으로 다듬습니다. Dragon Lake Parking 데이터셋에서 6개 중 가장 좋은 예측의 평균 오차는 0.16 m이고, 가장 강한 baseline인 QCNet은 0.41 m입니다. 이 아카이브에 이미 있는 ParkDiffusion++의 바탕이 된 모델입니다.

| 한눈에 보기 | |
|---|---|
| **과제** | 주차장에서 ego 차량 주변의 모든 차와 보행자에 대해 가능한 미래 여러 개를 예측합니다 |
| **입력 → 출력** | 20 m 안에 있는 모든 agent의 과거 궤적 + 지도 polyline(soft한 노면 표시, hard한 장애물) + agent type → agent마다 trajectory 6개(10 step × 0.4 s = 4 s)와 확률 |
| **핵심 아이디어** | Leapfrog diffusion 예측기에 두 번에 나눠 읽는 map encoder, agent type에 따른 modulation, network와 trajectory 사이의 운동 모델을 더합니다 |
| **실험 환경** | Dragon Lake Parking(DLP, 드론으로 찍은 주차장)과 inD(드론으로 찍은 교차로) |
| **대표 결과** | DLP 전체 agent 기준 minADE 0.16 m / minFDE 0.30 m / miss rate 0.5%. QCNet은 0.41 m / 0.67 m / 2.1% |
| **코드** | 논문에 코드 링크는 없습니다. 보충 영상은 https://youtu.be/tF3pd2DsOs4 에 있습니다 |

## 왜 이 논문인가

일반적인 sampling 기반 주차 planner는 세상이 멈춰 있다고 가정합니다. 빈 주차장에서는 괜찮지만 붐비는 주차장에서는 틀린 가정입니다. 두 칸 앞에서 후진으로 빠져나오는 차, 카트를 밀며 통로 한가운데를 걷는 사람은 ego 차가 그 자리에 갈 때쯤이면 마지막 scan에서 본 위치에 없습니다.

**도로**에서의 예측은 성숙한 분야입니다. **주차장**에서의 예측은 그렇지 않고, 논문은 도로용 방법이 그대로 통하지 않는 이유를 설명합니다. 따라갈 차선이 없고, 차가 바닥의 화살표를 거슬러 달리고, 후진을 하고, 표시된 칸 밖에 주차하며, 보행자는 인도나 횡단보도 없이 같은 바닥을 함께 씁니다(Figure 1).

![Figure 1. 주차장을 드론으로 찍은 두 장면에 어려운 점을 표시했습니다. 위: 보행자와 차가 같은 공간을 쓰고(주황), 차가 표시된 칸 밖에 주차하며(빨강), 한 차는 바닥 화살표와 반대로 달립니다(초록). 아래: 차 한 대(파란 상자)에 그럴듯한 미래가 여러 개 있습니다(초록 화살표). 양쪽 칸 중 하나로 들어가거나 계속 직진할 수 있습니다. 하늘색은 관측된 과거입니다. (논문 그림)](fig1.jpg)

논문 스스로의 주장에 따르면 주차 장면에서 차와 보행자를 함께 diffusion model로 예측한 첫 연구입니다. 이 글에서 얻을 것은 세 가지입니다. Step 수가 적은 diffusion 예측기를 어떻게 조립하는지, 여기서 말하는 "kinematically feasible"이 실제로 무엇을 뜻하는지(기대보다 약합니다), 그리고 ParkDiffusion++를 이해하기 위한 출발점입니다.

## 먼저 알아둘 것

- **Trajectory prediction (궤적 예측)과 "multi-modal".** Agent의 지난 몇 초 움직임을 보고 다음 몇 초를 예측하는 문제입니다. 미래는 하나가 아닙니다. 통로의 차는 직진할 수도 있고 칸으로 꺾을 수도 있습니다. **Multi-modal** 예측기는 서로 다른 trajectory K개(여기서는 K = 6)를 각각의 확률과 함께 출력합니다. 평균 하나만 내면 두 선택지 사이의 아무것도 없는 곳을 가리키게 됩니다.
- **Marginal prediction.** Agent마다 자기만의 미래 K개를 받습니다. 예측할 때 모델이 모든 agent를 함께 보기는 하지만, agent A의 3번 미래와 agent B의 3번 미래가 서로 양립해야 한다는 조건은 어디에도 없습니다. 이 논문은 marginal 방식이고 후속 논문은 그렇지 않습니다.
- **Diffusion model의 inference.** Diffusion model은 노이즈를 제거하는 법을 배웁니다. 샘플을 만들려면 순수한 노이즈에서 시작해 denoiser를 여러 번(수십에서 수백 step) 적용하고, 그때마다 실제 데이터에 조금씩 가까워집니다. Multi-modal 분포를 잘 표현하지만 느립니다.
- **Leapfrog diffusion (LED).** 이 느림을 해결하려고 Mao et al.이 제안한 방법입니다. **Initializer**라는 작은 network가 denoising step 대부분을 거친 뒤의 샘플 모습으로 바로 건너뜁니다. 실제로 돌리는 것은 마지막 몇 step뿐입니다. ParkDiffusion은 이 뼈대 위에 만들어졌습니다.
- **Vectorized map과 polyline.** 지도를 영상이 아니라 선분의 목록(polyline)으로 표현합니다. 칸의 선, 경계, 주차된 차의 윤곽이 여기에 들어갑니다. Polyline마다 feature 벡터 하나로 encoding합니다.
- **Cross-attention.** 어떤 feature(**query**, 여기서는 agent)가 목록(**key와 value**, 여기서는 polyline들)에서 관련 있는 항목을 골라내는 방법입니다. 항목마다 유사도 점수를 계산하고, 점수를 합이 1인 가중치로 바꾼 뒤, 가중합을 돌려줍니다.

## 문제

| 접근 | 동작 방식 | 주차장에서의 한계 (논문의 설명) |
|---|---|---|
| Extended Kalman Filter | 물리 모델로 현재 움직임을 외삽합니다 | 의도도, 지도도, 상호작용도 없습니다 |
| 도로용 예측기 (MultiPath++, SceneTransformer, QCNet, SIMPL) | 학습 기반이고 multi-modal이며 차선과 교통 규칙을 중심으로 설계되었습니다 | 일반 도심 교통용입니다. 주차장에는 마주 오는 차선이 없고, 역주행과 급한 회전과 후진이 있습니다 |
| 보행자 전용 예측기 | 열린 공간의 군중을 모델링합니다 | 차량이 없습니다 |
| ParkPredict, ParkPredict+ | 주차 전용입니다. 주차 의도를 먼저 추론하고 그다음에 예측합니다 | 의도 다음에 움직임을 예측하는 순차 구조입니다. Single-modal이고 차량만 다루며 정확도가 낮습니다 |

논문의 목표는 서론에 적힌 세 가지입니다. **Heterogeneous** agent(차와 보행자는 다르게 움직입니다), **multi-agent** 예측(상호작용을 고려해 모두를 한 번에), **multi-modal** 출력(planner가 위험을 따질 수 있도록 확률이 붙은 여러 미래)입니다.

눈에 덜 띄는 네 번째 문제도 있습니다. (x, y) 점을 그대로 출력하는 neural network는 실제 agent가 할 수 없는 움직임, 예를 들어 두 step 사이에 순간 이동하는 궤적을 낼 수 있습니다. 논문은 기본적인 물리를 지키는 출력을 원합니다.

## 핵심 아이디어

빠른 diffusion 예측기에 주차장에 대한 지식 세 가지를 넣습니다.

1. **지도의 선이 다 같은 선은 아닙니다.** 칠해진 칸 선은 권고일 뿐이어서 차가 늘 넘어 다닙니다. 주차된 차는 벽입니다. 모델은 두 종류를 따로 encoding하고 순서대로 읽습니다. 먼저 soft한 문맥, 다음에 hard한 제약입니다.
2. **사람은 작은 차가 아닙니다.** Agent의 type이 feature의 크기를 조절하고 이동시켜서, 같은 network가 차와 보행자에 대해 다르게 동작합니다.
3. **결과가 아니라 원인을 예측합니다.** Network는 control signal(가속도)을 출력하고, 운동 모델이 이를 적분해 위치로 바꿉니다. 차량은 가속도의 크기에 상한이 있습니다.

**비유.** 기상 예보관은 "평균" 예보 하나를 내지 않고 시나리오 몇 개를 돌립니다. 느린 예보관은 시나리오마다 처음부터 시뮬레이션합니다. Leapfrog 방식의 예보관에게는 그럴듯한 시나리오 여섯 개를 바로 그려 주는 노련한 동료가 있고, 마지막 손질만 시뮬레이션합니다. ParkDiffusion이 더한 것은 이 초안의 품질을 높이는 장치입니다. 동료는 지도의 어떤 선이 벽이고 어떤 선이 페인트인지 알고, 예측 대상이 차인지 걷는 사람인지 알며, 점을 찍는 대신 "브레이크를 밟고 왼쪽으로 돌린다"는 식으로 그립니다.

| | 기존 주차 예측기 (ParkPredict+) | ParkDiffusion |
|---|---|---|
| 예측 대상 | 차량 | 차량과 보행자. 장면의 모든 agent를 한 번에 |
| 미래의 개수 | 1개 | 확률이 붙은 6개 |
| 지도 입력 | Bird's-eye-view 영상을 CNN으로 처리 | Soft와 hard로 나눈 polyline |
| 구조 | 의도 먼저, 그다음 trajectory | 모델 하나. 별도의 의도 단계 없음 |
| 출력 형태 | 위치 | Control을 운동 모델로 적분한 뒤 denoising |

## 작동 방식

실행 시점의 흐름은 다음과 같습니다.

```flow
1. Ego 중심 장면 구성 | Ego 차량에서 20 m 안의 모든 agent와 polyline을 모아 ego 좌표계로 표현합니다.
2. Agent 과거 궤적 encoding | Transformer와 convolution + GRU encoder가 과거 궤적을 feature 벡터 하나로 만듭니다.
3. 지도를 두 번에 나눠 읽기 | Agent feature가 soft polyline에 attention하고, 이어서 hard polyline에 attention합니다.
4. Agent type 주입 | 학습된 scale과 shift로 feature를 차량용 또는 보행자용으로 바꿉니다.
5. Control 제안 | LED initializer가 agent마다 control sequence 6개와 각각의 확률을 출력합니다.
6. 운동 모델 적분 | 차량은 point mass, 보행자는 작은 neural ODE로 0.4 s씩 10번 적분합니다.
7. Denoising | 사전 학습한 diffusion denoiser가 장면 context를 보고 trajectory 6개를 다듬습니다.
```

![Figure 2. 전체 파이프라인. 왼쪽(파란 상자): 입력. 가운데(초록 점선 상자): encoding이고, control signal과 kinematic refinement로 끝납니다. 오른쪽: 사전 학습한 denoiser가 "noisy trajectory"를 denoised trajectory로 바꿉니다. Inference에서는 이것이 예측이고, 학습에서는 ground truth와 비교합니다. (논문 그림)](fig2.jpg)

Figure 2는 가로로 길어서, 이어지는 두 그림에서 좌우 절반을 확대해 보여 줍니다.

### 1단계: Ego 중심 장면 구성

Ego 차량에서 **반경 20 m** 안에 있는 모든 것을 모아 ego 차량의 좌표계로 변환합니다. Agent 집합은 ego와 범위 안의 다른 차, 보행자 전부입니다.

각 agent의 과거 time step 하나는 숫자 12개로 표현합니다.

```
(x, y, h, v, a_x, a_y,   x_rel, y_rel, h_rel, v_rel, a_x_rel, a_y_rel)
```

위치, heading h, 속도 v, 가속도 두 성분이고, 뒤의 여섯 개는 같은 양을 ego 차량 기준 상대값으로 적은 것입니다. 주차에서 중요한 세부 사항이 하나 있습니다. **속도에 부호가 있습니다.** 후진하는 차는 v가 음수입니다. 부호가 없다면 칸에서 후진으로 나오는 차와 칸으로 들어가는 차가 똑같이 보입니다.

기호로 적으면, agent a마다 T_p step의 과거 궤적 X_a가 있고 모델은 0.4 s 간격 T_f = 10 step의 미래 궤적 Y_a를 K = 6개 출력해야 합니다. T_p의 값은 논문에 없습니다. (ParkDiffusion++ 논문은 과거 10 step을 씁니다. 여기서도 같은 값일 가능성이 높지만 이 논문에는 적혀 있지 않습니다.)

### 2단계: Agent 과거 궤적 encoding

![Figure 2의 왼쪽 절반. 입력과 encoder. Agent의 과거 궤적은 Agent Encoder(하늘색)로 들어갑니다. Soft와 hard constraint polyline은 Dual Map Encoder(노랑)의 두 갈래로 들어갑니다. 첫 번째 빨간 블록에서 agent feature(Q)가 soft feature(K, V)에 attention하고, 두 번째 블록에서 그 결과가 hard feature에 attention합니다. Agent type은 아래쪽의 Agent Type Embedding(초록)으로 들어갑니다. (논문 그림)](fig3.jpg)

Agent encoder(위 그림의 하늘색 상자)는 나란한 두 부분으로 이루어집니다.

- Linear projection 뒤에 self-attention을 쓰는 **transformer encoder layer 2개**가 오고 residual connection이 붙습니다.
- **Spatiotemporal (ST) encoder**. Convolution layer가 궤적을 따라 국소 패턴을 뽑고, GRU(recurrent network의 일종)가 이를 시간 방향으로 요약합니다.

두 출력을 이어 붙인 것이 agent feature `e_a`입니다. Feature 차원은 논문에 없습니다.

### 3단계: 지도를 두 번에 나눠 읽기

지도 M은 두 묶음의 polyline으로 나뉩니다.

- **Soft constraint** `P_soft`: 차선이나 칸 표시처럼 "넘어갈 수 있는" 지도 정보입니다.
- **Hard constraint** `P_hard`: 칸에 주차된 차처럼 "피해야 하는" 정적 물체입니다.

각 묶음은 별도의 2-layer MLP를 거쳐 feature 목록 `f_soft`와 `f_hard`가 됩니다. 그다음 agent feature가 두 단계로 여기에 attention합니다.

```
e_soft = softmax( e_a · f_softᵀ / √d ) · f_soft
```

`e_a · f_softᵀ`는 soft polyline마다의 유사도 점수이고, d는 feature 차원이며(√d로 나누어 점수가 적당한 범위에 머물게 합니다), softmax는 점수를 합이 1인 가중치로 바꿉니다. 이 agent와 관련 있는 polyline 쪽에 가중치를 실은 soft 지도 요약을 만든다는 뜻입니다. 예를 들어 polyline 세 개의 점수가 2, 0, −1이면 가중치는 약 0.84, 0.11, 0.04입니다. 요약은 첫 번째 polyline, 예컨대 차 바로 앞의 칸 선이 거의 결정합니다.

```
e_map = e_soft + softmax( e_soft · f_hardᵀ / √d ) · f_hard
```

이번에는 soft 정보를 반영한 그 feature를 query로 삼아 hard 장애물을 훑고, 결과를 **더합니다**. 두 번째 읽기는 첫 번째 결과를 조건으로 하므로, 던지는 질문은 대략 "내가 가려는 것으로 보이는 칸을 기준으로 어떤 주차 차량이 길을 막는가?"입니다.

왜 섞어서 한 번에 읽지 않고 두 번에 나눌까요? 논문의 주장은 두 종류의 선이 뜻하는 바가 다르다는 것입니다. 하나는 의미적 문맥이고, 다른 하나는 어길 수 없는 기하입니다. 뒤의 ablation을 보면 map encoder가 추가한 요소 중 가장 효과가 큽니다. 첫 번째 식에 대해 한 가지 짚어 둡니다. 인쇄된 식에는 `e_a +` 항이 없어서 agent 자신의 feature가 polyline feature의 혼합으로 대체됩니다. Residual로 적힌 것은 둘째 단계뿐입니다. 실제 코드가 첫 단계에서 agent feature를 유지하는지는 나와 있지 않습니다.

### 4단계: Agent type 주입

Agent마다 type label(vehicle 또는 pedestrian)이 있습니다. Label을 학습 가능한 embedding으로 바꾸고, MLP가 이를 feature와 같은 크기의 벡터 두 개 γ와 β로 바꿉니다.

```
f_c = e_map · (1 + γ) + β
```

곱셈은 원소별입니다. Type에 따라 feature의 채널마다 크기를 키우거나 줄이고 값을 옮긴다는 뜻이며, FiLM(feature-wise modulation)이라고 부르는 방식입니다. 값이 0.5인 채널 하나로 지어낸 예를 들면, 차량은 γ = 0.2, β = −0.1이어서 0.5가 되고 보행자는 γ = −0.4, β = 0.3이어서 0.6이 됩니다. 수백 개 채널에 걸쳐 이렇게 하면 network 하나가 차에 대해서는 "heading과 칸의 기하"를, 사람에 대해서는 다른 것을 강조할 수 있습니다. 논문은 이를 "단순한 lookup", 즉 고정된 type 벡터를 더하는 방식과 대비합니다.

`f_c`를 combined feature라고 부릅니다. 이 뒤의 모든 단계가 이것을 받아 씁니다.

### 5단계: Control 제안

![Figure 2의 오른쪽 절반. LED Initializer(진한 회색)가 combined feature를 control signal로 바꿉니다. Kinematic Refinement 상자(연한 회색)가 이를 적분합니다. 차량의 state 미분은 (v_x, v_y, u_x, u_y)이고, 보행자는 위치와 control에 대한 학습된 함수입니다. 결과를 noisy trajectory라고 부릅니다. 사전 학습한 denoiser가 context C를 받아 denoised trajectory를 출력합니다. Inference에서는 이것이 예측이고(초록 상자), 학습에서는 ground truth와 비교합니다(빨간 상자). (논문 그림)](fig4.jpg)

**LED initializer**는 `f_c`를 받아 agent마다 control 입력 `u_a(t) = (u_x(t), u_y(t))`의 sequence를 K = 6개 출력합니다. 미래 step마다 2차원 control 하나입니다. 원래의 leapfrog 방법에서는 이 모듈이 trajectory를 바로 출력하는데, 여기서는 control을 출력하도록 바꾼 것입니다.

Initializer 안에는 **probability branch**가 붙어 있습니다. `f_c`를 받는 간단한 MLP layer라고 설명되어 있고, 후보마다 확률 하나를 출력합니다.

Initializer의 내부 구조에 대해서는 leapfrog 논문을 참고하라고만 하고 더 설명하지 않습니다.

### 6단계: 운동 모델 적분

"Kinematic refinement" 모듈입니다. Agent type에 따라 다릅니다.

**차량: point mass.** State는 위치와 속도 `z = (p, v)`이고 control은 가속도입니다.

```
dp/dt = v        dv/dt = u        단, ‖u‖ ≤ μ · g
```

μ = 0.7은 노면 마찰 계수이고 g = 9.81 m/s²이므로 가속도 크기의 상한은 약 6.9 m/s²입니다. 속도가 위치를 바꾸고, network의 출력이 속도를 바꾸며, 그 출력은 타이어가 낼 수 있는 값을 넘지 못한다는 뜻입니다. 효과는 매끄러움입니다. 위치는 크기가 제한된 신호를 두 번 적분한 값이므로 더 이상 순간 이동할 수 없습니다.

**보행자: 학습된 1차 모델.** State는 위치뿐이고 다음과 같습니다.

```
dp/dt = f_a( p, u )
```

`f_a`는 neural network입니다("neural ordinary differential equation"). 사람에 대해서는 단순한 물리 법칙을 믿지 않는다는 뜻입니다. 논문의 표현대로 보행자의 움직임 패턴이 더 복잡하기 때문입니다. Control signal이 걷는 속도로 어떻게 바뀌는지를 network가 배웁니다.

**Heun's method로 적분.** F(z, u)를 위의 시간 미분, Δt를 step 간격이라고 하면 다음과 같습니다.

```
z_Euler(t + Δt) = z(t) + Δt · F( z(t), u(t) )
z(t + Δt)       = z(t) + (Δt / 2) · [ F( z(t), u(t) ) + F( z_Euler(t + Δt), u(t) ) ]
```

출발점의 기울기로 시험 삼아 한 걸음 가 보고, 도착한 곳의 기울기를 본 뒤, 두 기울기의 평균으로 그 걸음을 다시 딛는다는 뜻입니다. 시험 걸음만 쓰는 것보다 정확합니다. 예를 들어 x 방향으로 v = 2 m/s로 가던 차량이 u = −1 m/s²로 감속하고 Δt = 0.4 s라고 합시다. 시험 걸음은 위치 0.80 m, 속도 1.6 m/s입니다. 두 속도의 평균은 (2 + 1.6) / 2 = 1.8 m/s입니다. 최종 걸음은 위치 0.72 m, 속도 1.6 m/s입니다. Point mass에서는 이 값이 정확한 공식 p + v·Δt + ½·u·Δt² = 0.8 − 0.08 = 0.72 m와 일치하고, 시험 걸음만 쓰면 한 step 만에 8 cm가 틀립니다.

이를 미래 10 step에 대해 반복하고 위치만 남기면 후보 trajectory Ỹ가 됩니다.

가속도 상한을 어떻게 적용하는지(잘라 내기, 비율 조정, squashing 함수)는 나와 있지 않습니다.

### 7단계: Denoising

6단계의 후보는 아직 diffusion 노이즈가 남아 있는 trajectory로 취급합니다. Figure 2에서도 "noisy trajectory"라고 적혀 있습니다. Denoiser network ε_θ가 context 벡터 C를 받아 그 노이즈를 추정합니다. C는 agent encoding, dual map encoder, type embedding에서 만듭니다. Reverse diffusion 갱신 한 번은 다음과 같습니다.

```
Ŷ = (1 / √α_β) · ( Ỹ − (1 − α_β) / √(1 − ᾱ_β) · ε_θ( Ỹ, β, C ) ) + σ_β · z
```

β는 diffusion step의 번호이고, α_β, ᾱ_β, σ_β는 noise schedule에서 정해지는 고정된 값이며, z는 새로 뽑은 Gaussian 노이즈입니다. 추정한 노이즈를 알맞은 비율만큼 빼고, 크기를 맞추고, 새 무작위성을 조금 더한다는 뜻입니다. Denoising diffusion model의 표준 갱신식입니다. 남은 step에 걸쳐 적용하면 최종 trajectory Ŷ가 나오고, 이것이 그 agent의 후보 K개 중 하나가 됩니다.

Denoising step을 몇 번 돌리는지, inference에 시간이 얼마나 걸리는지는 논문에 없습니다. 또 이 절의 본문은 denoising 전에 후보에 Gaussian 노이즈를 "먼저 더한다"고 하는데, Figure 2와 leapfrog 설계는 kinematic 출력 자체를 noisy sample로 취급합니다. 노이즈를 더한다는 문장은 denoiser의 학습을 설명한 것으로 보입니다(우리의 해석입니다).

### 두 단계 학습

```flow
1. Denoiser 사전 학습 | Ground truth 미래에 노이즈를 더하고, denoiser가 그 노이즈를 맞히도록 학습합니다.
2. Denoiser 고정 | 이후로 가중치가 바뀌지 않습니다.
3. 그 앞단 전체 학습 | Encoder, type embedding, initializer, 보행자 모델이 고정된 denoiser를 거쳐 best-of-6 loss로 학습합니다.
4. 확률 학습 | 오차가 가장 작은 후보를 정답 class로 삼아 cross-entropy loss를 줍니다.
```

**Stage 1.** Loss는 더해 넣은 노이즈와 network가 추정한 노이즈 사이의 mean squared error입니다.

```
L_denoiser = ‖ ε − ε_θ( Ỹ, β, C ) ‖²
```

여기서 Ỹ는 ground truth 미래에 step β의 노이즈 ε을 더한 것입니다. 실제 trajectory에 어떤 노이즈가 섞였는지 정확히 알아맞히도록 학습한다는 뜻입니다.

**Stage 2.** Denoiser를 고정한 채 나머지 모델을 다음 loss로 학습합니다.

```
L_diffuser = (1 / agent 수) · Σ (모든 agent a)   min (k = 1..6)   ‖ Y_a^k − Y_a^GT ‖²_W
```

Agent마다 후보 6개 중 **가장 가까운** 하나만 ground truth 쪽으로 당기고 나머지 다섯은 그대로 둔다는 뜻입니다. 이런 "winner takes all" 형태 덕분에 여섯 후보가 서로 달라집니다. 여섯 개 모두에 페널티를 주면 전부 평균으로 모여 버립니다. `‖·‖_W`는 가중 L2 norm인데 가중치는 나와 있지 않습니다.

Probability branch는 오차가 가장 작은 후보의 번호를 정답으로 하는 cross-entropy loss로 학습합니다.

학습 환경은 NVIDIA RTX A6000 GPU 2개, 20 epoch이고, ParkDiffusion과 다시 학습한 baseline 모두 같습니다.

## 예시로 따라가기

**1부. Agent 하나가 파이프라인을 지나는 과정.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. Ego 차량이 통로를 천천히 지나갑니다. 8 m 앞 오른쪽 칸에서 차 한 대가 후진으로 나오기 시작합니다. 왼쪽으로는 보행자가 걷고 있습니다.

| 단계 | 후진하는 차에 일어나는 일 |
|---|---|
| 장면 | 최근 궤적의 점들이 각각 값 12개로 들어옵니다. 속도는 −0.8 m/s입니다. 후진 중이어서 음수입니다 |
| 과거 궤적 encoding | Transformer와 GRU가 "느리게 후진하며 돌기 시작함"으로 요약합니다 |
| Soft 읽기 | 자기 칸의 양쪽 선과 뒤쪽 통로 표시에 attention이 가장 크게 걸립니다 |
| Hard 읽기 | 양옆에 주차된 차와 뒤쪽 줄에 attention이 가장 크게 걸립니다 |
| Type | "Vehicle"이 feature의 크기를 조절하고 이동시킵니다 |
| Control | 가속도 sequence 6개. 하나는 계속 후진하며 꼬리를 왼쪽으로, 하나는 오른쪽으로 돌리고, 하나는 1 m 뒤에 멈추는 식입니다 |
| 운동 모델 | 각각을 위치와 속도(−0.8 m/s)에서 출발해 0.4 s씩 10 step 적분합니다. 가속도는 6.9 m/s²를 넘지 않습니다 |
| Denoiser | 여섯 경로를 각각 조금씩 고칩니다 |
| 출력 | 4 s짜리 trajectory 6개와 확률. 예를 들면 0.41, 0.27, 0.14, 0.09, 0.06, 0.03 |

채점은 이렇게 합니다. 실제 끝점이 2번 후보의 끝점에서 0.25 m 떨어져 있고 다른 후보들은 1–3 m 떨어져 있다고 합시다. 이 agent의 minFDE는 0.25 m입니다. 모델이 어느 후보를 가장 유력하다고 봤는지와 상관없이 6개 중 가장 좋은 것을 쓰는 metric이기 때문입니다. **6개 모두**의 끝점이 2.0 m 넘게 벗어났을 때만 miss로 셉니다.

**2부. 논문에 실린 사례.** 논문은 inD 교차로의 한 장면을 가장 어려운 예로 꼽습니다. 아래 그림의 왼쪽 패널입니다.

![Figure 3의 아래 행, 왼쪽 두 패널(inD 교차로. Agent마다 확률 상위 3개 예측을 그림). 파랑은 관측된 과거, 빨강은 실제 미래, 초록은 예측이고 검은 상자가 ego입니다. 왼쪽 패널이 논문이 가장 어렵다고 한 장면입니다. 차 한 대가 교차로 안에서 후진하며 다른 차선으로 옮겨 갑니다. (논문 그림)](fig7.jpg)

논문의 설명에 따르면 차 한 대가 교차로에서 후진하면서 새 차선으로 옮겨 갑니다. 그려진 후보 세 개 중 하나는 방향이 조금 틀렸지만 속도는 맞습니다. 나머지 둘은 방향 전환은 맞혔지만 속도를 낮게 예측했습니다. 완벽한 후보는 하나도 없고, 셋을 합치면 실제 움직임을 감싸는 모양이 됩니다. Multi-modal 출력으로 얻는 것이 무엇인지 솔직하게 보여 주는 장면입니다. 얻는 것은 확신이 아니라 넓은 범위입니다.

## 결과

**실험 구성.** 두 데이터셋 모두 드론으로 찍은 것이어서 궤적과 지도가 깨끗합니다. **DLP**(Dragon Lake Parking)는 주차장이고 vehicle class(car, medium vehicle, bus)와 pedestrian이 있습니다. 공식 split이 없어서 저자들은 ParkPredict+를 따라 51,750개 샘플로 학습하고 5,750개로 검증합니다. **inD**는 독일의 교차로 네 곳입니다. 저자들은 그중 보행자가 많은 두 곳(Bendplatz, Frankenburg)을 합쳐 학습 34,014개, 검증 4,859개 샘플을 만듭니다. 모든 숫자는 validation split 기준입니다.

**Baseline.** EKF, MultiPath++, SceneTransformer, QCNet, SIMPL은 저자들의 전처리 파이프라인 안에서 다시 구현하고 다시 학습했습니다. ParkPredict+는 bird's-eye-view 영상을 입력으로 받아서 이 설정에서 재현할 수 없었고, 그 논문에 실린 값을 그대로 옮겼습니다.

**Metric.** 모두 K = 6, 4 s 기준입니다. **minADE**는 실제 미래와 6개 예측 중 가장 좋은 것 사이의 거리를 10 step에 걸쳐 평균한 값(m)입니다. **minFDE**는 마지막 step에서만 잰 같은 값입니다. **Miss rate**(MR)는 가장 좋은 예측의 최종 오차가 2.0 m를 넘는 agent의 비율(%)입니다. 셋 다 낮을수록 좋습니다.

**Dragon Lake Parking (논문 Table I).** 각 칸은 minADE m / minFDE m / MR %입니다.

| 방법 | 차량 | 보행자 | 전체 |
|---|---|---|---|
| EKF | 1.30 / 2.90 / 53.0 | 0.53 / 1.10 / 15.0 | 0.75 / 1.60 / 25.8 |
| ParkPredict+ (해당 논문 발표 값) | 0.80 / 2.10 / 46.0 | 보고 없음 | 보고 없음 |
| MultiPath++ | 0.93 / 1.75 / 31.0 | 0.60 / 0.92 / 7.5 | 0.67 / 1.10 / 13.0 |
| SceneTransformer | 0.85 / 1.64 / 28.0 | 0.92 / 1.29 / 26.4 | 0.90 / 1.39 / 26.9 |
| QCNet | 0.33 / 0.57 / 1.1 | 0.44 / 0.71 / 2.5 | 0.41 / 0.67 / 2.1 |
| SIMPL | 0.29 / 0.36 / 0.3 | 0.87 / 0.88 / 10.6 | 0.71 / 0.73 / 7.7 |
| **ParkDiffusion** | **0.17 / 0.24 / 0.2** | **0.15 / 0.32 / 0.6** | **0.16 / 0.30 / 0.5** |

**inD 교차로 (논문 Table II).** 형식은 같습니다.

| 방법 | 차량 | 보행자 | 전체 |
|---|---|---|---|
| EKF | 3.08 / 6.73 / 78.9 | 0.66 / 1.34 / 22.7 | 1.92 / 4.14 / 51.9 |
| MultiPath++ | 0.91 / 1.56 / 4.5 | 0.43 / 0.77 / 5.3 | 0.68 / 1.18 / 15.2 |
| SceneTransformer | 0.75 / 0.88 / 2.3 | 1.57 / 1.77 / 32.2 | 1.14 / 1.31 / 9.7 |
| QCNet | 0.78 / 1.36 / 2.1 | 0.73 / 1.19 / 13.0 | 0.76 / 1.28 / 7.3 |
| SIMPL | **0.46** / 0.67 / **0.1** | 0.46 / 0.49 / 2.2 | 0.46 / 0.58 / **1.1** |
| **ParkDiffusion** | 0.58 / **0.51** / 0.5 | **0.20 / 0.45 / 1.8** | **0.40 / 0.48 / 1.1** |

![Figure 3의 위 행, 왼쪽 두 패널(DLP 주차장. Agent마다 확률이 가장 높은 예측 하나만 그림). 파랑: 과거. 빨강: 실제 미래. 초록: 예측. 검은 상자: ego. 사각형은 칸과 주차된 차입니다. 왼쪽: 여러 agent가 무리 지어 움직이는 붐비는 모퉁이이고 초록 경로가 빨간 경로 위에 거의 겹칩니다. 오른쪽: 느린 agent 몇 개만 있는 한산한 통로입니다. (논문 그림)](fig5.jpg)

![Figure 3의 위 행, 오른쪽 두 패널(DLP). 왼쪽: 두 줄의 칸 사이 통로를 따라 agent들이 움직입니다. 오른쪽: 여러 agent가 줄의 끝을 돌아가며 곡선 경로를 그립니다. (논문 그림)](fig6.jpg)

![Figure 3의 아래 행, 오른쪽 두 패널(inD. Agent마다 상위 3개 예측). 부채꼴로 퍼진 초록 선이 multi-modal 출력입니다. 오른쪽 패널에서는 길게 휘는 예측이 교차로를 도는 빨간 ground truth를 따라갑니다. (논문 그림)](fig8.jpg)

**구성 요소별 효과 (논문 Table III, DLP).** 각 행은 위의 행을 모두 포함합니다.

| 모델 | 차량 | 보행자 | 전체 |
|---|---|---|---|
| Vanilla (저자들의 파이프라인에 넣은 LED) | 0.24 / 0.45 / 0.7 | 0.26 / 0.52 / 1.5 | 0.25 / 0.49 / 1.3 |
| + dual map encoder | 0.19 / 0.34 / 0.3 | 0.18 / 0.37 / 0.9 | 0.18 / 0.36 / 0.7 |
| + agent type embedding | 0.19 / 0.31 / 0.2 | 0.17 / 0.35 / 0.8 | 0.18 / 0.34 / 0.6 |
| + kinematics (전체 모델) | 0.17 / 0.24 / 0.2 | 0.15 / 0.32 / 0.6 | 0.16 / 0.30 / 0.5 |

**지도 polyline을 무작위로 가렸을 때 (논문 Table IV, DLP).**

| 가린 비율 | 차량 | 보행자 | 전체 |
|---|---|---|---|
| 0% | 0.17 / 0.24 / 0.2 | 0.15 / 0.32 / 0.6 | 0.16 / 0.30 / 0.5 |
| 25% | 0.18 / 0.26 / 0.2 | 0.15 / 0.32 / 0.7 | 0.16 / 0.30 / 0.6 |
| 50% | 0.19 / 0.27 / 0.2 | 0.16 / 0.33 / 0.8 | 0.17 / 0.31 / 0.6 |
| 75% | 0.20 / 0.28 / 0.3 | 0.16 / 0.34 / 0.9 | 0.17 / 0.32 / 0.7 |
| 100% (지도 없음) | 0.22 / 0.33 / 0.5 | 0.19 / 0.39 / 1.5 | 0.20 / 0.37 / 1.2 |

**장면 속 agent 수에 따른 결과 (논문 Table V, DLP).**

| Agent 수 (샘플 비율) | 차량 | 보행자 | 전체 |
|---|---|---|---|
| 1–4 (41.6%) | 0.16 / 0.22 / 0.3 | 0.18 / 0.37 / 1.2 | 0.17 / 0.33 / 0.9 |
| 5–9 (33.4%) | 0.24 / 0.34 / 0.3 | 0.17 / 0.36 / 1.0 | 0.19 / 0.35 / 0.8 |
| 10–14 (13.8%) | 0.31 / 0.42 / 0.3 | 0.15 / 0.33 / 0.6 | 0.20 / 0.36 / 0.5 |
| 15–19 (6.8%) | 0.22 / 0.36 / 0.2 | 0.15 / 0.31 / 0.7 | 0.17 / 0.32 / 0.6 |
| 20–24 (2.7%) | 0.30 / 0.49 / 0.4 | 0.15 / 0.32 / 0.6 | 0.19 / 0.37 / 0.5 |
| ≥ 25 (1.8%) | 0.34 / 0.59 / 0.3 | 0.15 / 0.32 / 0.7 | 0.20 / 0.40 / 0.6 |

표를 읽는 법은 다음과 같습니다.

- **DLP에서는 모든 열에서 가장 좋습니다.** 전반적으로 가장 좋은 baseline인 QCNet과 비교하면 전체 agent의 minADE가 0.41 m에서 0.16 m로, miss rate가 2.1%에서 0.5%로 내려갑니다.
- **SIMPL은 DLP에서 차량은 잘 맞히고 보행자는 못 맞힙니다**(minADE 0.29 m 대 0.87 m). ParkDiffusion이 보행자에서 가장 큰 도움이 된다는 논문의 주장은 이 대비에 기대고 있습니다. 보행자 minADE가 0.15 m이고, 보행자에서 가장 좋은 baseline인 QCNet은 0.44 m입니다.
- **inD에서는 결과가 엇갈립니다.** 차량에서는 SIMPL의 minADE(0.46 대 0.58 m)와 miss rate(0.1 대 0.5%)가 더 좋고, ParkDiffusion은 minFDE가 더 좋습니다. 보행자와 전체 agent에서는 ParkDiffusion이 앞서거나 같습니다.
- **기반 모델만으로 이미 모든 baseline을 이깁니다.** Vanilla 행(0.25 / 0.49 / 1.3)이 QCNet의 0.41 / 0.67 / 2.1보다 좋습니다. Baseline과의 격차 대부분은 이 파이프라인에 넣은 leapfrog diffusion backbone에서 나오고, 논문이 더한 세 요소는 0.25 m를 0.16 m로 옮깁니다. 그중 map encoder의 기여가 가장 크고(0.25 → 0.18), type embedding이 가장 작으며(minADE는 0.18 그대로), kinematic layer는 주로 차량의 끝점을 개선합니다(minFDE 0.31 → 0.24).
- **지도의 영향은 본문이 말하는 것보다 작습니다.** 논문은 50–100%를 가리면 오차가 "뚜렷하게 증가"한다고 씁니다. 표에서는 75%를 가려도 전체 agent의 minADE가 0.16 m에서 0.17 m로 바뀔 뿐입니다. 지도가 아예 없어도(0.20 / 0.37 / 1.2) vanilla 행보다 좋고, 지도를 전부 쓴 모든 baseline보다도 좋습니다. 주차장 속도에서 4 s 정도라면 최근 움직임만으로 알아야 할 것의 대부분을 알 수 있기 때문이라고 봅니다(우리의 해석입니다). 논문 내용으로 보면 이 실험은 지도를 전부 주고 학습한 모델에 test 때만 polyline을 가린 것입니다.
- **"전체"는 대부분 보행자입니다.** EKF 행에서 1.30·w + 0.53·(1 − w) = 0.75를 풀면 w ≈ 0.29입니다. DLP에서 평가한 agent의 약 29%가 차량이고 약 71%가 보행자라는 뜻입니다. 논문에 나온 숫자가 아니라 우리가 계산한 값입니다.
- **Agent가 많아지면 차량은 나빠지고 보행자는 나빠지지 않습니다.** 차량의 minADE는 0.16 m(agent 1–4개)에서 0.34 m(25개 이상)로 대략 두 배가 되고, 보행자는 0.18 m에서 0.15 m로 조금 좋아집니다. 논문은 붐비는 장면에서 보행자가 더 풍부한 상호작용 단서의 덕을 볼 수 있다고 추측합니다.
- **inD 표에 이상한 점이 둘 있습니다.** ParkDiffusion의 차량 minFDE(0.51 m)가 minADE(0.58 m)보다 낮습니다. 오차는 보통 시간이 갈수록 커지므로 드문 일입니다. 또 MultiPath++의 전체 miss rate(15.2%)가 차량(4.5%)과 보행자(5.3%)의 miss rate 둘 다보다 높은데, 둘을 합친 비율이라면 그럴 수 없습니다. 논문은 어느 쪽도 언급하지 않습니다.

## 한계

논문은 future work로 "agent type을 더 늘리겠다"는 것 외에 한계를 적지 않았습니다. 아래는 우리가 본 것입니다.

- **Joint가 아니라 marginal입니다.** Agent마다 미래 6개를 내고 agent별로 채점합니다. 한 차의 가장 유력한 미래가 다른 차의 가장 유력한 미래를 뚫고 지나가지 않는지는 아무도 확인하지 않습니다. 충돌이나 겹침을 재는 metric도 없습니다. ParkDiffusion++가 메우려 한 빈자리가 이것입니다.
- **Ego를 조건으로 받지 않습니다.** Ego는 여러 agent 중 하나일 뿐입니다. "내가 지금 나가면 저들은 어떻게 할까?"에는 답하지 못합니다.
- **"Kinematically feasible"은 point mass 수준입니다.** 가속도에 상한을 두면 경로가 매끄러워지지만, point mass는 옆으로 미끄러질 수도 있고 제자리에서 돌 수도 있습니다. 차는 그럴 수 없습니다. 조향 한계도, 최소 회전 반경도 없고, 차량 모델에 heading이라는 개념 자체가 없습니다.
- **Best-of-6 metric은 너그럽습니다.** minADE는 6개 중 좋은 후보가 하나만 있어도 점수를 줍니다. 확률의 품질(가장 좋은 후보가 가장 유력한 후보이기도 한가)은 평가하지 않습니다.
- **주차장에서 miss 기준이 2 m입니다.** 칸의 폭이 2.5 m 정도이므로, 예측이 옆 칸에서 끝나도 miss가 아닐 수 있습니다.
- **드론 데이터입니다.** 궤적이 끊기지 않고 가려지지 않으며 지도가 정확합니다. 차에 실린 시스템은 기둥이나 주차된 승합차 뒤에서 agent가 갑자기 나타나는 것을 보고, heading과 속도에도 노이즈가 있습니다.
- **실행 시간이 없습니다.** Real-time 사용을 동기로 삼은 방법인데 latency도, denoising step 수도, 모델 크기도 나와 있지 않습니다.
- **Baseline.** 도로용 예측기를 저자들이 새 파이프라인에서 20 epoch 다시 학습했습니다. 이들이 평소 수준의 성능에 도달했는지는 보여 주지 않습니다. ParkPredict+는 single-modal이고 입력도 달라서 K = 6인 다른 행과 직접 비교할 수 없습니다.
- **Test set이 없습니다.** DLP에는 공식 split이 없고 모든 결과가 validation split 기준입니다.
- **빠진 세부 사항.** 과거 궤적 길이, feature 크기, loss 가중치, 가속도 상한을 적용하는 방법, diffusion schedule이 없습니다. 코드 링크도 없습니다.

## 궁금할 만한 질문

**Q. 이 아카이브에 이미 있는 ParkDiffusion++와는 어떤 관계인가요?**
ParkDiffusion이 전작이고 encoder를 물려줍니다. Conv + GRU 과거 궤적 encoder, transformer, 두 갈래로 지도를 읽는 구조가 후속작에서 다시 쓰입니다. ParkDiffusion은 "각 agent가 무엇을 할 수 있는가?"에 agent마다 미래 6개로 답합니다. ParkDiffusion++는 질문을 "ego가 **저기로** 가면 모두가 **함께** 어떻게 움직이는가?"로 바꿉니다. Ego intention token을 추가하고, joint scene을 조립하며, denoiser를 생성기가 아니라 학습 때의 safety critic으로 씁니다. 후속 논문의 표에서 이 모델(ParkDiffusion†로 표기. Agent별 미래를 무작위로 묶어 scene을 만든 것)의 scene 단위 minADE는 DLP에서 0.52 m이고, 이 논문의 agent별 값은 0.16 m입니다. 그 차이가 agent 사이의 일관성을 무시한 대가입니다.

**Q. Initializer가 이미 trajectory 6개를 제안하는데 diffusion은 왜 쓰나요?**
Leapfrog 설계가 diffusion chain의 마지막 부분을 남겨 두는 이유는, denoiser가 실제 미래 데이터로부터 주어진 context에서 그럴듯한 움직임이 어떤 모습인지 배웠고 initializer의 제안을 그쪽으로 밀어 주기 때문입니다. 다만 ablation은 이 효과를 따로 떼어 보여 주지 않습니다. "Initializer만 쓴 경우"의 행이 없습니다. 그래서 이 논문에서 denoising step이 얼마나 기여하는지는 알 수 없습니다.

**Q. 왜 위치가 아니라 가속도를 예측하나요?**
논문이 드는 이유는 두 가지입니다. Black-box 출력은 물리적으로 불가능하거나 자연스러운 움직임의 특성을 잃을 수 있고, network와 출력 사이에 운동 모델을 두면 그런 실패가 구조적으로 사라집니다. 크기가 제한된 가속도를 두 번 적분한 값은 순간 이동할 수 없습니다. Ablation도 이를 뒷받침합니다. Kinematic layer를 더하면 차량의 minFDE가 0.31 m에서 0.24 m로 내려갑니다.

**Q. 보행자 모델은 neural network이고 차량 모델은 물리식인 이유가 무엇인가요?**
논문은 보행자의 움직임 패턴이 "대체로 더 복잡"하다고 하며 학습된 1차 모델을 씁니다. 여기에 더해, 보행자에게는 이용할 만한 단순한 물리적 한계가 없다는 이유도 있다고 봅니다(우리의 해석입니다). 사람은 0.4 s짜리 step 하나 안에 멈추거나 방향을 바꿀 수 있습니다. 이 때문에 생기는 비대칭도 눈여겨볼 만합니다. 차량에는 가속도의 엄격한 상한이 있고, 보행자에는 명시적인 한계가 전혀 없습니다.

**Q. 지도를 두 번에 나눠 읽는 것이 모든 polyline을 한 번에 읽는 것보다 정말 나은가요?**
논문은 이를 시험하지 않았습니다. Ablation은 지도를 어떻게 처리하는지 설명되지 않은 vanilla 모델에 dual map encoder 전체를 한꺼번에 더합니다. 그래서 "dual map encoder가 vanilla보다 낫다"(0.25 → 0.18 m)는 것은 알지만, soft와 hard를 나눈 것이 중요한지, 두 읽기의 순서가 중요한지는 알 수 없습니다.

**Q. 내 데이터로 돌리려면 무엇이 필요한가요?**
0.4 s 간격으로 위치, heading, 부호 있는 속도, 가속도가 있는 agent tracking 결과, agent별 class label, 그리고 노면 표시와 정적 장애물이 별도의 polyline 묶음으로 나뉜 vector map이 필요합니다. 모두 ego에서 20 m 안의 것입니다. 여기에 leapfrog diffusion 구현을 바탕으로 씁니다. 주차에 특화된 부분은 이 설명만으로도 어렵지 않게 짤 수 있습니다. 알 수 없는 것은 한계 절에 적은 크기와 loss 가중치입니다.

## 실전 관점

**주차 스택에서의 위치.** 인식과 주차 planner 사이에 비어 있는 층입니다. TargetTree-RRT\*와 LA3T\*는 정적인 장애물 지도를 놓고 계획합니다. 이런 예측기가 있으면 tracking한 차와 보행자 각각이 확률이 붙은 시간별 경로 6개가 되고, sampling-based planner는 edge의 충돌 여부를 검사할 때 이를 움직이는 장애물로 확인할 수 있습니다. 예측기가 필요로 하는 입력, 즉 칸과 정적 장애물의 vector map은 칸 단위 SLAM 지도가 제공하는 것입니다(이 아카이브의 GCSLAM 글 참고).

**실제 차에서 문제가 될 부분.**

- **센싱.** DLP는 낮에 실외 주차장을 드론으로 찍은 것입니다. 실내 주차장에서 차는 agent를 지면 높이에서, 기둥 사이로 봅니다. 주차된 차 뒤에서 걸어 나온 뒤에야 보이는 경우도 많습니다. 예측이 가장 중요한 바로 그 순간에 과거 궤적이 짧고 노이즈가 큽니다.
- **Ego 조건이 없습니다.** 좁은 통로에서 상대 운전자의 행동은 ego 차의 행동에 달려 있습니다. Marginal 예측기는 ego 차가 무엇을 하든 "계속 간다"와 "기다린다"를 어떤 확률로 내놓을 뿐입니다.
- **Point mass 차량.** Nonholonomic 주차 planning이라는 분야는 차가 nonholonomic하기 때문에 존재합니다. 옆으로 움직이는 것을 허용하는 차량 모델로 예측하면, planning을 하는 사람이 보자마자 기각할 미래가 나옵니다. 여러 번 꺾어 들어가는 주차 기동에서 특히 그렇습니다.
- **연산량.** Latency가 보고되지 않았고, sampling 기반 planner가 이미 onboard 연산 예산의 대부분을 씁니다.
- **기준값.** Miss 반경 2 m와 평균 오차 0.16–0.34 m는 "이 통로로 누가 오고 있는가"에는 충분하지만 "저 차의 모서리가 내 모서리를 비켜 가는가"에는 부족합니다.

**일주일 안에 해 볼 실험.** 예측기를 만들기 전에, 예측이 planner에 얼마나 가치가 있는지부터 잽니다. DLP(공개 데이터)나 직접 모은 로그의 장면을 planner로 재생하되 장애물 모델을 세 가지로 바꿉니다. (a) 다른 agent를 현재 시점에 멈춰 있는 것으로 둔 경우, (b) 부호 있는 속도를 4 s 동안 등속으로 외삽한 경우, (c) 실제로 기록된 미래를 그대로 준 경우(oracle)입니다. 재계획 횟수, 목표 도달 시간, 충돌 직전 상황의 수를 셉니다. (b)와 (c)의 차이가 학습 기반 예측기로 얻을 수 있는 최대치입니다. 차이가 작으면 Kalman filter로 충분하고, 크면 그것이 곧 논문의 motivation 절이 됩니다.

**논문 아이디어.** ego 차의 planning 도구를 **다른** 차의 운동 모델로 씁니다. 주차 중인 다른 차는 target tree(TargetTree-RRT\*의 그것)가 담고 있는 것과 같은 종류의 기동, 즉 continuous-curvature로 전진과 후진을 섞어 칸에 들어가는 기동을 합니다. 주변 차마다 "어느 칸으로, target tree의 어느 가지를 따라" 가는지를 출력하는 예측기라면 구조적으로 nonholonomic하고, 기어 변경을 다룰 수 있으며, point mass 모델로는 불가능한 긴 horizon의 주차 예측을 낼 수 있습니다. 여기에 주차장 안에서 차에 실린 센서로 본(가려짐이 있는) 입력을 결합하면, ParkDiffusion도 그 후속작도 다루지 않은 빈자리가 됩니다.

## 용어 정리

- **Multi-modal prediction**: 미래를 하나가 아니라 서로 다른 여러 개로, 확률과 함께 출력하는 것.
- **Marginal prediction**: agent를 각각 따로 예측하는 것. Agent 사이의 조합이 일관되는지는 확인하지 않습니다.
- **minADE / minFDE**: 실제 궤적과 K개 예측 중 가장 좋은 것 사이의 평균 / 최종 거리.
- **Miss rate (MR)**: 가장 좋은 예측의 최종 오차가 2.0 m를 넘는 agent의 비율.
- **Leapfrog diffusion (LED)**: initializer network가 denoising step 대부분을 건너뛰고 마지막 몇 step만 돌리는 diffusion 예측기.
- **Soft / hard constraint**: 넘어갈 수 있는 지도 선(노면 표시)과 넘어갈 수 없는 정적 물체(주차된 차).
- **FiLM modulation**: 조건(여기서는 agent type)에서 계산한 값으로 feature 벡터의 크기를 조절하고 이동시키는 방법.
- **Heun's method**: 한 step의 출발점과 시험 도착점에서의 기울기를 평균하는 2단계 적분 규칙.
