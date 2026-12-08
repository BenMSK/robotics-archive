> **TL;DR** Diffusion이나 flow matching planner는 parameter가 수백만 개여서 formal verification (형식 검증) 도구로 다루기에는 너무 큽니다. SaGe-MP는 planner를 검증하지 않습니다. 대신 sampling한 plan 하나를 따라가는 아주 작은 neural tracking controller(hidden layer 2개, 각 8개 또는 16개 neuron)를 검증합니다. 그 결과 시작 상태 집합 안의 어느 상태에서 출발하든, 정해진 범위의 외란 아래에서 로봇이 충돌 없이 목표에 도달한다는 것을 증명합니다. VLM plan을 그대로 따라가면 50번 중 16%만 안전했던 unicycle 실험에서, 이 방법은 시작 집합 전체가 안전하다고 인증합니다.

| 한눈에 보기 | |
|---|---|
| **과제** | Generative planner가 낸 plan을 따라가는 로봇이 안전 집합을 벗어나지 않고 목표 집합에 도착한다는 것을 증명하기 |
| **입력 → 출력** | Sampling한 reference 하나(상태 K개) + 시작 상태 상자 + 외란 범위 → time step마다 보장된 상자 하나와 합격/불합격 판정. 실행 시점에는 따라갈 인증된 reference |
| **핵심 아이디어** | Planner를 검증하지 않습니다. Sampling한 plan마다 "dynamics + 아주 작은 tracking controller"로 이루어진 작은 closed loop을 검증하고, 통과한 plan만 library에 모읍니다 |
| **실험 환경** | 시뮬레이션의 unicycle, planar quadcopter (6D), 3D quadcopter (12D), K = 100 step. 실제 differential-drive 로봇. Planner는 diffusion, CFM, neural ODE, Gemini 2.5 Pro |
| **대표 결과** | 인증 없이 따라가면 sample의 94.4% (diffusion), 81.5% (CFM), 16% (VLM)만 안전했던 조건에서 시작 집합 전체를 인증 |
| **코드** | 언급 없음. 논문에 링크가 없습니다 |

## 왜 이 논문인가

Diffusion model이 trajectory 자체를 출력하는 planner가 점점 늘고 있습니다. 실차 실험을 해 본 사람이라면 누구나 같은 질문을 합니다. 이 출력이 안전하다는 것, 그리고 차가 실제로 따라갈 수 있다는 것을 어떻게 아느냐는 질문입니다. Diffusion model은 매끄러워 보이지만 기둥을 스치는 path를 그릴 수도 있고, 조향으로는 낼 수 없는 곡률의 path를 그릴 수도 있습니다.

흔한 답은 통계적입니다. 시뮬레이션을 많이 돌리고, 충돌 횟수를 세고, 비율을 보고합니다. 이런 숫자는 기둥에 부딪히는 드문 시작 pose 하나에 대해서는 알려 주는 것이 거의 없습니다.

이 논문은 확실한 보장이 붙은 답을 내놓습니다. 상자 안의 모든 시작 상태와 범위 안의 모든 외란에 대해 closed-loop 로봇이 안전 집합 안에 머문다는 보장입니다. Planner에는 손을 대지 않고 이 보장을 얻기 때문에 diffusion, flow matching, neural ODE는 물론 vision-language model에도 그대로 쓸 수 있습니다. 이 글을 다 읽으면 정확히 무엇이 증명되고 무엇은 증명되지 않는지, 차량 모델에 시험해 보려면 무엇이 필요한지 말할 수 있을 것입니다.

## 먼저 알아둘 것

- **Generative motion planner (GMP).** 시작점, 목표, 그리고 맥락 정보(이미지, 텍스트 prompt)를 받아 reference trajectory, 즉 상태 K개의 목록을 만드는 network입니다. Diffusion model, conditional flow matching (CFM), neural ODE, vision-language model (VLM)이 모두 이렇게 쓰입니다. GMP는 보통 multimodal합니다. 같은 과제에 "장애물 위로 지나가기"와 "아래로 지나가기"를 모두 제안할 수 있다는 뜻입니다.
- **Open-loop, closed-loop, tracking controller.** Plan을 open-loop으로 실행한다는 것은 plan을 그대로 믿고 따른다는 뜻입니다. Closed-loop에서는 controller가 매 step 현재 상태를 보고 오차를 바로잡습니다. **Tracking controller**는 주어진 reference 근처에 머무는 일만 하는 controller입니다.
- **Reachable set (도달 가능 집합)과 그 over-approximation (RSOA).** 시각 k의 reachable set은 허용된 모든 시작 상태와 외란을 고려했을 때 그 시각에 시스템이 있을 수 있는 상태를 모두 모은 집합입니다. 이 집합이 장애물에 닿지 않으면 어떤 trajectory도 장애물에 닿지 않습니다. Network가 loop 안에 들어 있는 비선형 시스템에서는 이 집합을 정확히 계산할 수 없습니다. 그래서 실제 집합을 반드시 포함한다고 보장되는 단순한 도형, 여기서는 상자를 계산합니다. 상자가 안전하면 실제 집합도 안전합니다. 대가는 보수성입니다. 상자가 실제보다 훨씬 클 수 있습니다.
- **Neural network verification (NNV).** CROWN과 이를 바탕으로 만든 라이브러리 auto_LiRPA 같은 도구는 입력 상자를 받아 network 출력이 반드시 들어가는 범위를 돌려줍니다. 원리는 이렇습니다. 비선형 연산(ReLU, sine 등) 하나하나를, 그 연산에 들어올 수 있는 입력 범위에서 그 연산을 위아래로 감싸는 직선 두 개로 바꿉니다. 바꿀 때마다 여유분이 조금씩 붙기 때문에 network가 클수록 범위가 느슨해집니다. 실제로는 neuron 수백 개 정도까지만 쓸 수 있습니다.
- **Computational graph.** 연산을 이어 붙인 것(network, dynamics 식, 또는 둘을 차례로 적용한 것)을 도구가 따라갈 수 있는 graph로 쓴 것입니다. auto_LiRPA는 network뿐 아니라 computational graph 전반의 범위를 계산합니다. 그래서 이 논문은 "dynamics와 controller를 K번 반복한 것"을 한 덩어리로 놓고 범위를 구할 수 있습니다.

## 문제

GMP의 출력에는 약점이 두 가지 있습니다. **안전하지 않을** 수 있고(안전 집합을 벗어남), **dynamics를 만족하지 않을** 수 있습니다. GMP는 제어 입력이 아니라 상태를 출력하므로 로봇이 그 상태들을 따라가지 못할 수 있기 때문입니다. 논문은 이 문제에 대한 기존 접근을 다음과 같이 정리합니다.

| 접근 | 작동 방식 | 실패하는 지점 |
|---|---|---|
| NNV로 GMP를 직접 검증 | Planner 출력의 범위를 직접 계산합니다 | GMP는 neuron이 수백만 개입니다. 계산된 범위가 쓸모없을 만큼 넓어집니다. |
| 통계적 검사 (conformal prediction, 시뮬레이션) | Sample로 reachable set을 추정합니다 | 확률적 보장만 줍니다. Conformal prediction은 학습 데이터와 테스트 데이터가 교환 가능하다고 가정하는데, feedback control에서는 이 가정이 자주 깨집니다. 필요한 sample 수는 horizon이 길어질수록 빠르게 늘어납니다. |
| Control barrier function (CBF) filter | 위험한 명령을 덮어씁니다 | CBF 보정은 single integrator처럼 단순화한 dynamics를 가정하는 경우가 많습니다. Neural CBF는 sampling한 상태에서만 조건을 강제합니다. |
| 상태 대신 action sequence를 예측 | Plan이 제어 입력의 목록이므로 구조상 dynamics를 만족합니다 | 출력이 불연속적이어서 GMP가 잘 예측하지 못합니다. |
| 실현 가능한 trajectory로 투영 | GMP 출력을 dynamics에 맞게 고칩니다 | 실현 가능성이 보장되지 않고, 모델 오차가 있으면 재계획 비용이 큽니다. |

결국 둘 중 하나를 골라야 하는 상황입니다. 표현력은 크지만 확실한 보장이 없는 큰 모델이거나, 검증은 되지만 복잡한 행동을 계획하지 못하는 작은 모델입니다.

논문은 목표를 두 문제로 적습니다. **설계** 문제는 closed-loop trajectory가 planner의 plan과 비슷하면서도 안전하고 dynamics를 만족하도록 controller를 학습하는 것입니다. **검증** 문제는 시작 집합 X_I의 모든 상태에서 출발했을 때 시스템이 K step 내내 안전 집합 S 안에 머물고 K번째 step에 목표 집합 X_G 안에 있다는 것을 증명하는 것입니다. Planner에 대해서는 아무것도 가정하지 않습니다. 확률적이어도 되고, 학습한 것이어도 되고, 고전적인 planner여도 됩니다.

## 핵심 아이디어

**큰 planner는 open-loop으로 아이디어를 내는 역할만 맡기고, 보장은 전부 그 출력을 따라가는 작은 controller에 겁니다.**

Reference τ는 일단 sampling하고 나면 고정된 숫자 목록입니다. "로봇 dynamics + τ를 따라가는 작은 tracking controller"로 이루어진 시스템은, τ를 만든 network가 아무리 크더라도 작은 computational graph입니다. NNV 도구는 이 graph를 다룰 수 있습니다. 그래서 질문이 바뀝니다. "Diffusion model이 안전한가?"는 아무도 답할 수 없지만, "이 plan을 상자 안의 모든 시작 상태에서 안전하게 따라갈 수 있는가?"는 계산할 수 있습니다.

**비유.** 건축가가 건물을 스케치합니다. 건축가의 상상력을 감사할 수 있는 사람은 없고, 그럴 필요도 없습니다. 구조 기술사가 그 도면 한 장을 하중 여유를 넉넉히 잡고 검토한 뒤 도장을 찍습니다. 도면이 통과하지 못하면 건축가가 다른 도면을 그립니다. 승인된 도면은 한 폴더에 모아 두고, 그 폴더에 있는 도면대로만 짓습니다.

| | Planner를 검증하는 경우 | SaGe-MP |
|---|---|---|
| 검증 대상 | Neuron이 수백만 개인 network | Dynamics와 neuron이 최대 100개쯤인 controller |
| Planner의 역할 | 그 자체로 안전해야 합니다 | Reference를 제안하기만 합니다 |
| 보장 | 현재 기술로는 계산할 수 없습니다 | 시작 상태 집합과 범위가 정해진 외란에 대해 확실합니다 |
| Dynamics 만족 | 그러기를 기대할 뿐입니다 | 강제됩니다. 인증되는 trajectory가 실제 dynamics를 rollout한 것이기 때문입니다 |
| Planner 재학습 | 필요한 경우가 많습니다 | 필요 없습니다 |

## 작동 방식

```flow
1. 작은 controller 하나 학습 | Neuron이 최대 100개쯤인 MLP가 reference를 따라가도록 학습합니다. 입력은 다음 N개 reference 점까지의 오차입니다.
2. Reference sampling | GMP가 τ = [p_1, …, p_K]를 출력합니다. 이후로 τ는 상수입니다.
3. Closed loop 펼치기 | Dynamics와 controller를 K step만큼 이어 붙여 graph 하나로 만듭니다. 이것이 T-NFL입니다.
4. Graph의 범위 계산 | auto_LiRPA가 매 step의 상태를 감싸는 상자를 돌려줍니다. 이것이 RSOA입니다.
5. 상자 검사 | 모든 상자가 안전 집합 안에, 마지막 상자가 목표 집합 안에 있어야 합니다.
6. Offline으로 library 구축 | 2–5번을 반복해 인증된 (reference, RSOA) 쌍을 C개 모읍니다.
7. 실행 | GMP plan을 새로 sampling하고, library에서 가장 가까운 reference를 골라 따라갑니다.
```

![Figure 1. 위: GMP가 이미지와 prompt로 reference τ를 만듭니다. 가운데: controller π_θ가 다음 N개 reference 점까지의 오차 e_k를 받아 u_k를 출력하고, 외란 w_k가 더해진 dynamics f가 다음 상태를 만듭니다. 이 loop를 K번 반복합니다. 아래: one-shot reachability로 RSOA(path를 따라 놓인 색 상자)를 구하고, 인증된 쌍을 library에 넣습니다. (논문 그림)](fig1.jpg)

모든 것은 로봇 모델 하나 위에 세워집니다.

```
x_(k+1) = f(x_k, u_k, w_k)
```

x_k는 step k의 상태(unicycle이라면 위치, heading, 속도), u_k는 제어 입력, w_k는 아무도 제어하지 못하는 외란입니다. w_k에 대해 가정하는 것은 범위 하나뿐입니다. 각 성분이 ±w̄ 안에 있고 w̄는 미리 알고 있다는 것입니다. 논문은 이런 범위를 데이터에서 추정할 수도 있다고 덧붙입니다.

### 1단계: 작은 controller 하나 학습

**입력.** Controller π_θ는 상태나 reference를 직접 보지 않습니다. 다음 N개 reference 점까지의 오차를 봅니다.

```
e_k = [ p_(k+1) − x_k,  p_(k+2) − x_k,  …,  p_(k+N) − x_k ]
```

p_(k+1), …, p_(k+N)은 reference의 다음 N개 점이고 x_k는 현재 상태입니다. 1차원에서 N = 3인 예를 들어 봅시다(지어낸 숫자입니다). 로봇이 2.0에 있고 다음 reference 점이 2.1, 2.3, 2.6이면 e_k = [0.1, 0.3, 0.6]입니다. 간격이 점점 벌어지므로 controller는 reference가 빨라진다는 것을 미리 알 수 있습니다. N의 값은 논문에 나와 있지 않습니다.

**왜 이런 입력인가.** 절대 위치가 아니라 오차를 보게 하면 controller는 "이 차이를 어떻게 줄일까"에만 답하면 됩니다. 어디로 갈지는 planner가 정합니다. 논문의 요지는 이 역할 분담 덕분에 π_θ가 neuron 100개 안쪽으로 작아질 수 있다는 것입니다. Controller는 하나만 학습해서 모든 reference에 씁니다. Plan마다 다시 학습하지 않습니다.

**Network.** Leaky-ReLU를 쓰는 multi-layer perceptron (MLP)입니다. 실험에서는 hidden layer가 2개이고 각각 neuron 8개입니다. 학습한 dynamics를 쓰는 planar quadcopter에서만 16개씩입니다.

**Loss.** 세 항에 가중치 λ1, λ2, λ3을 곱해 더합니다(값은 나와 있지 않습니다).

```
L = λ1 · L_track + λ2 · L_state + λ3 · L_ctrl

L_track = 다음 N step에 대한 ‖x_(j+1) − p_(j+1)‖² 의 평균
L_state = softplus(x_(j+1) − x_U) + softplus(x_L − x_(j+1)) 의 평균
L_ctrl  = softplus(u_j − u_U)     + softplus(u_L − u_j)     의 평균
```

- L_track은 로봇이 실제로 있는 곳(x)과 reference가 있으라고 한 곳(p) 사이 거리의 제곱입니다.
- L_state와 L_ctrl은 허용된 상태 범위 [x_L, x_U]와 제어 범위 [u_L, u_U]를 벗어나면 벌을 줍니다. softplus(z) = log(1 + e^z)는 max(0, z)를 부드럽게 만든 함수입니다. 값 세 개를 보면 감이 옵니다. 제어 입력이 한계를 2만큼 넘으면 softplus(2) ≈ 2.13, 한계 안쪽으로 2만큼 들어와 있으면 softplus(−2) ≈ 0.13, 5만큼 들어와 있으면 약 0.007입니다. 한계 안쪽 깊숙한 곳에서는 페널티가 거의 0이고 바깥에서는 선형으로 커집니다.

이 식의 x는 closed-loop 상태입니다. Controller를 dynamics f에 물려 N step rollout하고, gradient가 그 rollout을 거슬러 흐릅니다. 그래서 f가 미분 가능해야 합니다. 또한 controller는 reference만 보고 학습하는 것이 아니라 자기가 만들어 낸 trajectory로 학습합니다.

### 2단계: Reference sampling

GMP를 한 번 호출합니다. P(시작, 목표, 맥락) → τ = [p_1, …, p_K], 즉 상태 K개의 목록입니다. 논문이 쓴 네 종류의 planner는 τ를 만드는 방식이 서로 다릅니다.

| Planner | τ를 만드는 방식 |
|---|---|
| Neural ODE (NODE) | 학습한 vector field를 시작 상태에서부터 적분합니다 |
| Conditional flow matching (CFM) | 학습한 ODE가 무작위 sample을 trajectory로 옮깁니다 |
| Diffusion | 무작위 trajectory에서 노이즈를 단계적으로 제거합니다 |
| VLM (Gemini 2.5 Pro) | 이미지와 prompt를 받아 위치 waypoint를 돌려주고, 이를 선형 보간합니다 |

이 순간부터 τ는 상수입니다. 증명에서 planner가 빠지는 지점이 바로 여기입니다. Diffusion model 안에서 무슨 일이 일어났든 검증기는 고정된 점 K개만 봅니다.

### 3단계: Closed loop 펼치기 (T-NFL)

Closed-loop의 한 step은 "오차를 계산하고, controller를 돌리고, dynamics를 적용하는 것"입니다.

```
x_(k+1) = f( x_k,  π_θ(p_(k+1) − x_k, …, p_(k+N) − x_k),  w_k )
```

**Tracking Neural Feedback Loop (T-NFL)**, 기호로 Γ는 이 step을 K번 적용한 것을 computational graph 하나로 저장한 것입니다.

```
Γ(x_I, τ, w) = [x_1, …, x_K]
```

입력은 시작 상태 x_I, 고정된 reference τ, 외란 시퀀스 w = (w_1, …, w_K)입니다. 출력은 closed-loop trajectory 전체입니다. Plan의 끝부분에서는 앞으로 볼 점이 N개보다 적게 남으므로, reference 뒤에 마지막 점 p_K를 반복해 붙여 길이를 K + N으로 맞춥니다.

Step마다 따로 검사하지 않고 왜 큰 graph 하나로 만드는지는 다음 단계에서 설명합니다. 여기서는 크기만 봅시다. Controller가 2 × 8이고 K = 100이면 graph 안에 controller가 100번 들어가므로 neuron 계산이 1,600번입니다(우리가 계산한 값입니다). NNV가 감당할 수 있는 크기입니다. Neuron이 수백만 개인 planner를 같은 식으로 펼치면 감당할 수 없습니다.

### 4단계: Graph의 범위 계산

불확실한 입력은 상자로 줍니다.

```
X_I = { x : ‖x − x_I‖∞ ≤ ε }        시작 상태
W   = { w : ‖w‖∞ ≤ w̄ }              매 step의 외란
```

‖·‖∞는 성분 중 절댓값이 가장 큰 것이므로, 이 집합들은 절반 폭이 ε과 w̄인 상자입니다. Reference τ는 상수로 넣습니다.

그러면 auto_LiRPA가 step k마다 실제 상태를 위아래로 감싸는 **affine**(직선 형태) 함수 두 개를 입력의 함수로 돌려줍니다.

```
Γ_low_k(x_I, w)  ≤  Γ_k(x_I, τ, w)  ≤  Γ_up_k(x_I, w)        X_I 안의 모든 x_I, W 안의 모든 w에 대해
```

Step k의 RSOA는 아래쪽 함수의 최솟값에서 위쪽 함수의 최댓값까지의 상자입니다.

```
R̂_k = [ min Γ_low_k ,  max Γ_up_k ]        min과 max는 X_I 안의 x_I와 W 안의 w에 대해 구합니다
```

직선 형태의 함수가 상자 위에서 갖는 최솟값은 쉽게 구합니다. 알맞은 꼭짓점으로 가면 됩니다. 1차원 예를 하나 들어 봅시다(논문 값이 아닙니다). 도구가 step k의 위치에 대해 아래쪽 함수 0.3·x_I + 2.0, 위쪽 함수 0.4·x_I + 2.3을 돌려주었고 x_I가 [−0.1, 0.1] 안에 있다고 합시다. 아래쪽 함수는 x_I = −0.1에서 가장 작아 1.97이고, 위쪽 함수는 x_I = 0.1에서 가장 커서 2.34입니다. Step k의 상자는 [1.97, 2.34]입니다. 실제 trajectory는 모두 이 안에 있습니다.

상자를 좁게 유지하는 선택이 두 가지 있습니다.

- **Step별이 아니라 한 번에(one-shot).** 가장 단순한 방법은 step 1의 범위를 구해 상자를 그리고, 그 상자를 step 2의 입력 집합으로 쓰는 일을 반복하는 것입니다. 상자를 새로 그릴 때마다 집합의 모양이 사라지고 좌표 사이의 상관관계도 잊히므로 오차가 계속 쌓입니다. 흔히 드는 예가 있습니다(논문이 아니라 우리가 든 예입니다). 정사각형을 45° 돌린 뒤 좌표축에 나란한 상자로 감싸면, 커진 것이 없는데도 상자의 폭은 √2배가 됩니다. K step graph 전체의 범위를 한 번에 구하면 모든 것이 원래 입력의 함수로 남아 있어서 step마다 생기는 이 손실을 피합니다. 논문은 K step 전체를 한 번에 다루는 방식을 쓰고, 이를 one-shot reachability라고 부릅니다.
- **분할.** X_I를 더 작은 상자로 쪼개 조각마다 범위를 구할 수 있습니다. 입력 범위가 좁을수록 직선으로 바꿀 때 붙는 여유분이 줄어듭니다. 실험에서는 4개 또는 25개로 나눕니다. 두 방법 모두 계산 시간이 더 듭니다.

**Controller가 작아야 하는 이유.** Neuron 100개라는 한계가 여기서 나옵니다. 논문은 baseline 두 개로 이를 보여 줍니다.

![Figure 3. Controller가 클수록 보장이 느슨해집니다. 파란 선(왼쪽 축): network가 neuron 8개에서 512개로 커질수록 baseline의 imitation error가 줄어듭니다. 빨간 점선(오른쪽 축, log scale): 같은 구간에서 계산된 RSOA의 부피는 1,000배쯤 커집니다. Neuron 16개 위치에 따로 찍힌 점 두 개가 SaGe-MP이고, 오차와 부피가 모두 작습니다. (논문 그림)](fig7.jpg)

Figure 3에서 network가 neuron 8개에서 512개로 커지는 동안 baseline의 오차는 약 0.20에서 약 0.08로 줄고, RSOA 부피는 10⁻⁶ 아래에서 10⁻⁴ 위로 커집니다(둘 다 그래프에서 읽은 값입니다). Controller가 좋아지면 실제 reachable set은 줄어들지만, neuron이 하나 늘 때마다 여유분이 더 붙기 때문에 계산된 상자는 오히려 커집니다. Neuron 16개 위치의 SaGe-MP 점은 오차가 0.02쯤, 부피가 10⁻⁶쯤입니다(그래프에서 읽은 값입니다). 논문은 baseline network를 자세히 설명하지 않습니다. 우리의 해석은 이렇습니다. Baseline은 expert trajectory를 혼자서 재현해야 하는 반면, SaGe-MP의 controller는 plan을 GMP에서 받고 오차만 바로잡으므로 16개로도 충분합니다.

![Figure 4. 큰 network를 loop 안에 넣으면 생기는 일. 검은 곡선은 시작점(초록 점)에서 끝점(빨간 X)까지의 reference입니다. 상자들이 RSOA인데, 시작 부근에서는 빨갛고 좁다가 점점 불어나 그림보다 커집니다. 안쪽 작은 그래프는 time step에 따른 RSOA 부피를 log scale로 그린 것입니다. (논문 그림)](fig8.jpg)

Figure 4는 극단적인 경우입니다. 폭 256인 hidden layer 3개짜리 neural ODE planner를 loop 안에 넣었습니다. 실제 trajectory는 유한한 범위에 머무는데도 RSOA 부피는 80 step 안에 10⁻⁵보다 한참 아래에서 10⁶ 위로 치솟습니다(안쪽 그래프에서 읽은 값입니다). 이런 상자로는 아무것도 인증할 수 없습니다. (그림 설명에는 "756 neurons"라고 적혀 있는데, 256짜리 layer 3개라면 768개입니다.)

### 5단계: 상자 검사

다음 두 포함 관계가 성립하면 plan이 인증됩니다.

```
R̂_k ⊆ S      모든 k = 1, …, K 에 대해        (항상 안전)
R̂_K ⊆ X_G                                    (목표 집합 안에서 끝남)
```

S는 안전 집합(빈 공간과 그 밖의 과제 제약)이고 X_G는 목표 집합입니다. 두 검사 모두 상자와 기하 도형을 비교하는 일입니다. 통과하면 증명되는 명제는 이렇습니다. X_I 안의 **모든** 시작 상태와 범위 안의 **모든** 외란 시퀀스에 대해 closed-loop 로봇은 장애물을 피하고 목표 안에서 끝납니다. 이 명제가 성립하는 시작 상태의 집합을 인증된 **region of attraction**(ROA)이라고 부릅니다.

Dynamics를 만족한다는 것은 덤으로 따라옵니다. 상자가 감싸는 것은 실제 제어 입력으로 실제 dynamics f를 rollout한 결과입니다. 그래서 reference 자체가 삐뚤빼뚤하더라도 인증되는 것은 로봇이 실제로 할 수 있는 움직임입니다.

![Figure 2 (3D 그림만). 상태가 12개인 quadcopter가 diffusion plan을 따라 반지름 1 m인 빨간 구 위를 넘어갑니다. 보라색 점선이 삐뚤빼뚤한 reference, 검은 선이 closed-loop 기준 trajectory이고, 철사 상자들이 매 step의 RSOA입니다. 색은 시작의 빨강에서 끝의 짙은 파랑으로 바뀝니다. 구에 닿는 상자는 없습니다. (논문 그림)](fig10.jpg)

Figure 2는 논문에서 가장 큰 시스템입니다. Diffusion reference는 지그재그로 흔들리지만 따라간 trajectory는 매끄럽고, 인증은 그 매끄러운 trajectory에 대한 것입니다.

### 6단계: Offline으로 library 구축

인증된 reference 하나만 따라가면 안전하기는 하지만 GMP의 다양성이 mode 하나로 줄어듭니다. 그래서 Algorithm 2가 여러 개를 모읍니다.

```
library = 비어 있음
library의 항목이 C개보다 적은 동안:
    τ = GMP에서 sampling
    τ 자체가 S를 벗어나거나 X_G에 닿지 않으면:        건너뜀
    X_I에서 출발해 τ를 따라갈 때의 RSOA를 계산
    계산에 실패하면:                                   건너뜀
    상자 하나라도 S를 벗어나거나 마지막 상자가 X_G 밖이면:   건너뜀
    (τ, RSOA)를 library에 추가
```

탈락하는 경우는 세 가지입니다. Reference가 충돌하는 경우, 범위 계산이 실패하는 경우, reference는 괜찮지만 상자가 통과하지 못하는 경우입니다. 논문은 이 loop를 GPU에서 여러 reference에 대해 병렬로 돌릴 수 있다고 적습니다.

![Figure 10. Planar quadcopter와 원형 장애물. (A)와 (C): 주황색 선은 diffusion planner와 CFM planner가 낸 sample들이고, 상자로 이루어진 관은 인증된 RSOA 하나입니다. (B): 장애물 위로 가는 reference와 아래로 가는 reference를 하나씩 담은 library. (D): library에 reference가 두 개 들어가는 순간 imitation error가 크게 떨어집니다. (논문 그림)](fig5.jpg)

Figure 10(A)를 보면 diffusion planner의 sample(주황색)이 장애물 위로 가는 무리와 아래로 가는 무리로 갈립니다. Library에 항목이 하나뿐이면 모든 주행이 아래쪽으로만 갑니다. (B)는 무리마다 항목이 하나씩 들어 있는 library입니다.

**Library는 얼마나 커야 하는가.** Theorem 1이 bound를 줍니다. 먼저 두 가지를 정의합니다.

- **Imitation error**는 같은 시작 상태에서 나온 closed-loop trajectory 두 개를 비교합니다. 하나는 library에서 고른 reference τ_i*를 따라간 것이고, 다른 하나는 방금 뽑은 sample τ_samp를 따라갔다면 나왔을 것입니다. 식으로는 E = ‖Γ(x_I, τ_i*) − Γ(x_I, τ_samp)‖입니다.
- p_samp는 GMP에서 한 번 뽑은 sample이 τ_samp 주변의 작은 공(반지름 δ = ε / L) 안에 떨어질 확률입니다. L은 T-NFL의 reference에 대한 Lipschitz 상수로, reference가 1만큼 움직일 때 closed-loop trajectory가 최대 얼마나 움직이는지를 나타냅니다.

정리의 내용은 독립적으로 C번 뽑고 나면 다음이 성립한다는 것입니다.

```
Pr( E ≤ ε )  ≥  1 − exp(−p_samp · C)        따라서   C ≥ log(1/α) / p_samp   이면 신뢰도 1 − α
```

말로 풀면, planner가 지금 원하는 plan과 가까운 plan을 낼 확률이 어느 정도 된다면 몇 번만 뽑아도 library 안에 가까운 것이 하나는 들어 있다는 뜻입니다. p_samp = 0.3, α = 0.05라면(우리가 넣어 본 숫자입니다) C ≥ log(20) / 0.3 ≈ 10입니다. p_samp = 0.03이면 100이 됩니다. Mode 두 개에 sample이 몰려 있는 planner는 항목이 조금만 있어도 되고, sample이 넓게 퍼지는 planner는 많이 필요합니다.

가정을 눈여겨봐야 합니다. Dynamics가 deterministic하고(w가 없음), dynamics와 controller가 Lipschitz 연속이며, sample이 서로 독립이고, τ_samp 주변 공 안의 reference는 모두 인증될 수 있어야 합니다. 정리는 뽑은 횟수를 세고 Algorithm 2는 인증된 항목 수를 셉니다. 항목 C개를 모으려면 적어도 C번은 뽑아야 하므로 bound는 그대로 적용됩니다(우리의 해석입니다).

**넓은 시작 영역.** Reference 하나를 중심으로 X_I를 넓게 잡으면 상자가 걷잡을 수 없이 커집니다. 그래서 X_I를 작은 칸으로 이루어진 격자로 나눕니다. 칸마다 그 중심에서 GMP reference를 하나 sampling하고 RSOA를 하나 계산합니다. 실행할 때는 로봇이 자기가 속한 칸을 찾아 그 칸의 reference를 따라갑니다.

![Figure 12. Planar quadcopter에서 넓은 시작 영역을 인증한 결과. 왼쪽의 작은 사각형 하나하나가 시작 위치의 칸이고, 칸마다 neural ODE reference가 하나씩 있습니다. 초록 칸은 인증된 칸, 주황 칸은 RSOA가 빨간 장애물에 닿는 칸이고, 하나뿐인 자홍색 칸은 범위 계산이 실패한 칸입니다. 오른쪽의 관들은 인증된 RSOA로, 장애물 위나 아래를 지나 보라색 목표 상자로 들어갑니다. (논문 그림)](fig9.jpg)

Figure 12에서 주황색 띠는 장애물과 같은 높이에 있습니다. 거기서 출발하면 plan이 급하게 비켜 가야 해서 상자가 장애물을 벗어나지 못합니다. 그 위와 아래의 칸들은 인증됩니다.

### 7단계: 실행

Online에서는 측정한 시작 상태에서 평소대로 GMP를 sampling해 τ_samp를 얻습니다. Algorithm 3은 library에서 τ_samp와 가장 가까운 항목을 고릅니다.

```
i* = argmin_i   Σ_k ‖τ_i[k] − τ_samp[k]‖²
```

두 reference를 같은 순번의 점끼리 비교해 제곱 거리를 모두 더한 값입니다. 지어낸 숫자로 예를 들면 이렇습니다. Library에 장애물 위로 가는 reference와 아래로 가는 reference가 하나씩 있고, 방금 뽑은 sample은 위로 지나갑니다. "위" 항목까지의 제곱 거리 합이 0.4, "아래" 항목까지가 85라면 로봇은 "위" 항목을 따라갑니다. 작은 controller가 τ_i*를 따라가고, 로봇은 그 항목의 상자 안에 머뭅니다.

정리하면, 인증된 plan이 가까이에 있을 때는 로봇이 GMP가 원한 대로 움직입니다. 가까운 것이 없을 때는 위험한 움직임 대신 인증된 움직임을 합니다. 실행 시점의 비용은 nearest-neighbor 탐색 한 번과 제어 주기마다 작은 MLP 한 번입니다. 검증은 모두 offline에서 끝나 있습니다.

## 예시로 따라가기

**1부. 충돌하지 않는 plan이 왜 탈락할 수 있는가.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 차가 기둥 옆을 지나갑니다. Localization 정확도가 ±10 cm이므로 시작 상자의 크기는 ±10 cm입니다. GMP가 path 두 개를 제안합니다.

| | Plan A | Plan B |
|---|---|---|
| Reference에서 기둥까지의 최소 거리 | 60 cm | 20 cm |
| Reference 자체가 충돌하는가 | 아니요 | 아니요 |
| 그 지점에서 RSOA 상자의 절반 폭 | 25 cm | 25 cm |
| 남는 여유: 거리 − 절반 폭 | 35 cm | −5 cm |
| 결과 | 인증되어 library에 들어갑니다 | 버립니다. RSOA가 충돌합니다 |

Plan B는 기준 조건으로 시뮬레이션하면 한 번도 충돌하지 않습니다. 탈락하는 이유는 ±10 cm 상자 안의 어떤 시작 상태가 어떤 외란과 만나면 기둥에 닿을 수도 있고, 상자가 그 가능성을 보여 주기 때문입니다. 단지 상자가 느슨해서 탈락했을 수도 있습니다. 이 방법으로는 두 경우를 구별할 수 없고, 그것이 확실한 보장을 얻는 대가입니다.

**2부. 논문의 VLM 실험.** Unicycle dynamics, 원형 장애물 세 개, planner는 Gemini 2.5 Pro입니다. 작업 공간은 x가 −1에서 1, y가 −1에서 0이 되도록 정규화되어 있습니다. 시작 상자는 두 위치 좌표 모두 ±0.05이고, 외란 범위는 step마다 두 위치에 ±0.01, heading에 ±0.05입니다(부록 Table I).

![Figure 11. (A) Library를 만드는 과정. 가는 빨간 선은 충돌하는 VLM reference, 보라색은 RSOA가 충돌하는 reference입니다. 초록색은 인증된 reference이고, 시작 집합(왼쪽)에서 목표 집합(오른쪽)까지 상자로 이루어진 관과 함께 그려져 있습니다. (B) 초록색 집합 X_I에서 출발해 VLM plan을 인증 없이 따라간 rollout들. (논문 그림)](fig3.jpg)

| 단계 | 일어나는 일 |
|---|---|
| 1 | VLM이 장면 이미지를 받습니다. 시작점은 초록 점, 목표는 빨간 점, 장애물은 파란 원으로 그려져 있습니다. Prompt는 파란 원을 피하는 [x, y] waypoint 목록을 JSON으로 달라고 요청합니다. |
| 2 | Waypoint를 선형 보간해 reference τ를 만듭니다. 꺾은선에는 모서리가 있어서 unicycle이 정확히 따라갈 수는 없습니다. |
| 3 | τ의 충돌 여부를 검사합니다. 충돌하는 reference는 버립니다(Figure 11A의 가는 빨간 선). Prompt가 금지했는데도 VLM은 이런 reference를 냅니다. |
| 4 | τ로 T-NFL을 펼치고, auto_LiRPA로 시작 상자 X_I에서 출발하는 RSOA를 계산합니다. |
| 5 | 상자 하나라도 장애물에 닿으면 τ를 버립니다(보라색). 그렇지 않으면 (τ, RSOA)를 library에 넣습니다(초록색). Figure 11(A)에는 인증된 reference가 세 개 보이고, 각각 장애물 사이의 다른 틈으로 지나갑니다. |
| 6 | 실행할 때는 VLM plan을 새로 sampling하고, library에서 가장 가까운 reference를 고른 뒤, 작은 controller가 그 reference를 따라갑니다. |

Library 없이 VLM plan을 그대로 따라갔을 때는 50번 중 16%만 안전했습니다(Figure 11B에서 빨간 rollout 대부분이 큰 장애물을 가로지릅니다). Library를 쓰면 X_I 안의 모든 시작 상태에 인증이 붙습니다.

## 결과

시뮬레이션 실험은 모두 K = 100 step이고 Intel i9-14900K와 RTX 4090이 달린 데스크톱에서 돌렸습니다. 학습 기반 planner의 학습 데이터는 trajectory optimization으로 만들었습니다. VLM은 사전 학습된 모델을 그대로 썼습니다.

**실험 설정** (부록 Table I, II. 논문은 이 숫자들의 단위를 밝히지 않습니다)

| 시스템 | 시작 상자 X_I (절반 폭) | Step당 외란 범위 |
|---|---|---|
| Unicycle, 해석적 또는 학습한 dynamics | 두 위치 모두 1.5 | 두 위치에 0.05, 마지막 상태에 0.025 |
| Unicycle + VLM | 두 위치 모두 0.05 | 두 위치에 0.01, 세 번째 상태(heading)에 0.05 |
| Planar quadcopter, 해석적 | 두 위치 모두 0.15 | 상태 세 개에 0.25. 상태는 여섯 개인데 값은 다섯 개만 적혀 있습니다. 학습한 dynamics의 경우에 비추어 보면 속도 세 개일 가능성이 큽니다(우리의 해석입니다) |
| Planar quadcopter, 학습 | 두 위치 모두 0.05 | 속도 상태 세 개에 0.01 |
| 3D quadcopter | 세 위치 모두 0.1 | 마지막 상태 여섯 개에 0.1 |

모든 경우에 시작 상자는 위치에만 불확실성이 있습니다. 나머지 상태(heading, 속도)는 정확히 아는 값에서 출발합니다.

**이렇게 설계한 이유** (baseline 비교 세 가지)

| 질문 | Baseline | 결과 |
|---|---|---|
| 왜 작은 controller인가 | Loop 안에 더 큰 network를 넣은 경우 | Tracking 오차는 줄지만 계산된 RSOA의 부피는 커집니다(Figure 3). 폭 256인 hidden layer 3개짜리 neural ODE에서는 실제 trajectory가 유한한 범위에 머무는데도 RSOA가 끝없이 커집니다(Figure 4). |
| 왜 시뮬레이션만으로는 안 되는가 | Planar quadcopter에서 무작위 rollout 10⁶번 | 충돌을 7번밖에 찾지 못했습니다. RSOA는 한 번 계산하면 장애물과 겹쳐서 위험을 바로 알려 줍니다. |
| 왜 학습한 safety filter로는 안 되는가 | Unicycle에서 neural CBF | Rollout 1,000번 중 46.4%만 안전했습니다. SaGe-MP는 시작 집합 전체를 인증합니다. |

![Figure 5. Planar quadcopter가 점선 reference를 따라 빨간 장애물 옆을 지나갑니다. 시뮬레이션한 rollout 10⁶개(초록 띠) 가운데 장애물에 닿는 것은 일곱 개뿐입니다(확대한 부분의 빨간 선). RSOA 상자는 장애물과 겹치므로, sampling 없이도 충돌 가능성이 드러납니다. (논문 그림)](fig4.jpg)

Figure 5는 "시뮬레이션을 많이 돌려 봤다"는 말에 대한 반론입니다. 백만 번에 일곱 번이라는 비율은 시험 중에 아마 한 번도 보지 못할 수준이지만, 그래도 실패는 실패입니다.

**시스템별 검증 시간** (reference 하나 기준)

| 시스템 (time step) | Planner, dynamics, controller | RSOA 계산 시간 |
|---|---|---|
| Unicycle (0.1 s) | Neural ODE, 해석적 dynamics, 2 × 8 | 100.78 s |
| Unicycle (0.1 s) | Neural ODE, 학습한 MLP dynamics (3 layer, neuron 64개), 2 × 8 | 51.95 s |
| Planar quadcopter, 6D (0.05 s) | Diffusion, CFM, neural ODE, 해석적 dynamics, 2 × 8, 4개로 분할 | 평균 123.21 s |
| Planar quadcopter, 6D (0.05 s) | Neural ODE, 학습한 dynamics (3 × 64), 2 × 16, 25개로 분할 | 59.85 s |
| 3D quadcopter, 12D (0.05 s) | Diffusion, 해석적 dynamics, 2 × 8, 4개로 분할 | 2153.45 s |

![Figure 9. Planar quadcopter에서 인증된 RSOA. 색 상자가 closed-loop 기준 trajectory(실선)를 감싸고 있고 GMP reference는 점선입니다. (A) diffusion, (B) CFM, (C) 학습한 dynamics를 쓴 neural ODE, (D) 해석적 dynamics를 쓴 neural ODE. 빨간 장애물에 닿는 상자는 없습니다. (A)와 (B)의 점선 reference는 눈에 띄게 삐뚤빼뚤하지만, 따라간 trajectory는 매끄럽습니다. (논문 그림)](fig2.jpg)

**고정된 시작 집합에서의 안전 비율**

| Planner | GMP plan 그대로 | π_θ로 따라감, 인증 없음 | SaGe-MP |
|---|---|---|---|
| Diffusion, planar quadcopter (sample 126개) | 78.5% | 94.4% | X_I 전체 인증 |
| CFM, planar quadcopter (sample 108개) | 68.5% | 81.5% | X_I 전체 인증 |
| VLM, unicycle (50회) | 보고되지 않음 | 16% | X_I 전체 인증 |

이 숫자들은 다음과 같이 읽으면 됩니다.

- **"100%"는 성공 횟수가 아니라 인증입니다.** 저자들도 이 비교를 대리 지표라고 부릅니다. Baseline의 비율은 sample을 세어 얻은 값입니다. SaGe-MP 쪽은 선택한 X_I가 인증된 영역 안에 들어 있다는 뜻입니다.
- **Controller만 붙여도 이미 도움이 됩니다.** Tracking만으로 diffusion의 안전 비율이 78.5%에서 94.4%로 올라갑니다. Controller가 삐뚤빼뚤한 reference를 dynamics가 따라갈 수 있는 매끄러운 trajectory로 바꿔 주기 때문입니다.
- **검증에는 분 단위 시간이 걸립니다.** Unicycle과 planar quadcopter는 1–2분쯤이고, 12D quadcopter는 reference 하나에 약 36분입니다. 학습한 dynamics를 쓴 경우가 해석적 dynamics보다 빠릅니다. 논문은 이유를 설명하지 않고, 시작 상자의 크기와 분할 개수도 서로 달라서 시간을 그대로 비교할 수는 없습니다.
- **논문에 나온 실험에서는 작은 library로 충분했습니다.** 장애물 위나 아래로 지나가는 diffusion planner에서 reference 다섯 개를 인증했습니다. Figure 10(D)의 imitation error는 reference가 하나에서 둘로 늘 때 10분의 1 아래로 떨어지고(그래프에서 읽은 값입니다) 그 뒤로는 거의 변하지 않습니다.
- **Controller 하나로 여러 planner를 다룹니다.** Unicycle controller는 neural ODE reference로만 학습했습니다. 그런데도 시뮬레이션과 실제 differential-drive 로봇에서 VLM reference를 따라갔고, 로봇은 계산된 RSOA 안에 머물렀습니다.
- **장면이 바뀌어도 다시 쓸 수 있습니다.** 상자는 reference, 시작 집합, 외란 범위에 따라 정해지고 장애물과는 무관합니다. 시작 영역의 격자 칸마다 RSOA를 미리 계산해 두면(Figure 12), 장애물 배치가 바뀌었을 때 어느 칸이 여전히 안전한지 0.122 ± 0.003 s 만에 확인할 수 있습니다.

![Figure 8. 실제 differential-drive 로봇. VLM이 이미지와 prompt로 reference(점선)를 만들었습니다. (A)는 충돌 없이 목표까지 가는 과제이고, (B)는 음식 그림 하나는 밟고 지나가되 나머지는 피해서 목표까지 가는 과제입니다. 실제로 주행한 경로가 색으로 표시된 RSOA 관 안에 머뭅니다. (논문 그림)](fig6.jpg)

Figure 8의 실제 로봇 실험에서 장애물은 바닥에 놓인 음식과 음료입니다. Prompt (B)에는 문장 하나가 더 들어갑니다. 버거를 뺀 모든 것이 장애물이고 path는 버거 위를 지나가야 한다는 내용입니다. 문장 하나로 안전 집합이 바뀌지만, 같은 controller와 같은 검증 절차로 두 경우를 모두 처리합니다.

## 한계

- **Offline에서만 쓸 수 있습니다.** Reference 하나에 몇 분, 12D에서는 36분이 걸립니다. 저자들은 변하는 환경을 다루려면 더 빠른 reachability 계산이 필요하다며 이를 향후 과제로 듭니다.
- **보수적입니다.** Network가 커질수록 상자가 얼마나 빨리 느슨해지는지는 논문이 직접 보여 줍니다. 안전한 plan이 상자가 느슨하다는 이유만으로 탈락할 수 있는데, 그런 일이 얼마나 자주 생기는지는 나와 있지 않습니다. 더 좁은 relaxation(branch-and-bound)도 향후 과제로 언급됩니다.
- **보장의 수준은 모델의 정확도를 넘지 못합니다.** 보장은 주어진 f와 주어진 외란 범위에 대해서만 성립합니다. 학습한 dynamics를 쓰면 모델 오차를 외란 집합에 넣지 않는 한, 인증되는 것은 로봇이 아니라 학습한 모델입니다. 부록에 시작 상자와 외란 범위의 값은 있지만 어떻게 정했는지는 없습니다.
- **시작 불확실성이 위치에만 있습니다.** 모든 실험이 heading과 속도를 정확히 아는 상태에서 출발합니다. 실제 상태 추정값은 이들 모두에 불확실성이 있습니다.
- **장면이 단순합니다.** 원형 장애물 한 개에서 세 개이고, 정적이며 미리 알려져 있습니다. 움직이는 agent는 없습니다.
- **시작 집합이 작은 상자입니다.** 영역을 넓히려면 격자가 필요한데, 저자들도 격자 분할은 저차원에서 가장 잘 통한다고 밝힙니다.
- **Theorem의 p_samp는 실제로는 알 수 없는 값입니다.** 이 bound는 library가 왜 통하는지를 설명해 주지만, 내 planner에 필요한 C가 얼마인지는 알려 주지 않습니다. 외란이 없다는 가정도 깔려 있습니다.
- **Library 구축에 관한 통계가 없습니다.** 인증된 reference를 모으는 동안 sample을 몇 개나 버렸는지, library를 만드는 데 시간이 얼마나 걸렸는지 알 수 없습니다.
- **평가 규모가 작고 논문에 사소한 실수가 있습니다.** 안전 비율은 sample 126개, 108개, 50개로 계산했고, 실제 로봇 주행은 두 번입니다. Lookahead N과 loss 가중치는 나와 있지 않습니다. 본문은 diffusion planner의 두 mode를 설명하면서 "Fig. 10c"를 가리키는데, 그림 설명에 따르면 diffusion은 (A)이고 (C)는 CFM입니다.

## 궁금할 만한 질문

**Q. Diffusion model은 끝내 검증하지 않습니다. 그러면 정확히 무엇이 보장되나요?**
Planner에 대해서는 아무것도 보장하지 않고, 바로 그 점이 핵심입니다. 보장은 고정된 reference 하나에 대한 것입니다. 로봇이 X_I 안 어디에서든 출발하고, 외란이 범위 안에 머물고, dynamics 모델이 맞다면, 이 controller로 이 reference를 따라가는 동안 안전 집합을 벗어나지 않고 목표 집합 안에서 끝납니다. GMP가 나쁜 plan을 내더라도 실행되지 않습니다. 따라가는 것은 library에 있는 reference뿐이기 때문입니다.

**Q. Controller가 클수록 tracking은 더 잘하는데 왜 상자는 더 나빠지나요?**
Controller가 좋아지면 실제 reachable set은 줄어듭니다. 하지만 검증기는 비선형 연산을 모두 감싸는 직선으로 바꾸고, 바꿀 때마다 여유분이 붙습니다. 펼친 graph 안에는 controller가 K = 100번 들어 있으므로 neuron 하나의 여유분을 100번 치르게 되고, 그 결과가 다음 step의 입력으로 넘어갑니다. Figure 3에서 두 곡선이 엇갈리는 이유입니다. 오차는 내려가고 계산된 부피는 올라갑니다.

**Q. 왜 LQR이나 pure pursuit가 아니라 neural tracking controller인가요?**
논문은 고전적인 tracker와 비교하지 않습니다. 우리의 해석은 이렇습니다. 이 방법에 필요한 것은 computational graph로 쓸 수 있고 dynamics를 거쳐 학습할 수 있는 controller이므로, 고전적인 제어 법칙도 같은 틀에 들어갑니다. 학습한 MLP의 실용적인 장점 하나는 논문에 드러나 있습니다. 같은 방법이 unicycle, 6D와 12D quadcopter, 그리고 모델 기반 설계가 마땅치 않은 학습한 dynamics에서도 그대로 통했습니다.

**Q. CBF safety filter와는 무엇이 다른가요?**
CBF filter는 실행 중에 명령을 지켜보다가 barrier 조건을 어길 명령을 덮어씁니다. 그러려면 유효한 barrier function이 있어야 하는데 비선형 dynamics에서는 찾기 어렵고, 학습한 것은 sampling한 상태에서만 확인됩니다(논문의 실험에서는 rollout의 46.4%만 안전했습니다). SaGe-MP는 실행 중에 걸러 내지 않습니다. Trajectory가 지나갈 관 전체를 미리 증명해 두고, 증명이 있는 plan만 실행합니다.

**Q. 로봇이 X_I 밖에서 출발하거나 외란이 가정보다 크면 어떻게 되나요?**
그때는 적용되는 인증이 없고, 논문은 대비책을 제시하지 않습니다. X_I와 w̄는 사용자가 정직하게 골라야 하는 입력입니다. 크게 잡을수록 보장하는 범위는 넓어지지만 상자도 커져서 통과하는 plan이 줄어듭니다. 논문은 이 범위를 데이터에서 추정할 수 있다고 말하지만 실험에서 그렇게 하지는 않았습니다.

**Q. 장면이 바뀌어도 인증이 유효한가요?**
상자는 유효하지만 판정은 그렇지 않습니다. RSOA는 reference, 시작 집합, 외란 범위에 따라 정해집니다. 장애물은 마지막 검사에만 들어갑니다. 따라서 장애물이 움직인 뒤에는 저장해 둔 상자를 새 배치와 다시 비교하면 되고(약 0.12 s), 이제 충돌하는 항목은 쓰지 않습니다. 남는 항목이 너무 적으면 reference를 새로 sampling해서 검증해야 하는데, 하나에 몇 분씩 걸립니다.

**Q. 직접 돌려 보려면 무엇이 필요한가요?**
미분 가능한 dynamics 모델 f(해석적 모델이나 작은 MLP), 상태와 제어의 한계, 외란 범위, 시작 상자, 그리고 기하 도형으로 표현한 안전 집합과 목표 집합이 필요합니다. 그다음 f를 거쳐 rollout하면서 작은 MLP를 학습하고, K step rollout을 PyTorch module 하나로 써서 auto_LiRPA에 넘깁니다. 논문은 RTX 4090을 썼고 저차원 시스템에서 reference 하나에 1–2분이 걸렸습니다. 공개된 코드 링크는 없습니다.

## 실전 관점

**주차 스택에서의 위치.** 언젠가 생성 모델에게 주차 trajectory를 제안하게 한다면 바로 이 부분이 비어 있습니다. Sampling-based 주차 planner(예를 들어 TargetTree-RRT\*, T-ASE 2022, 또는 narrow-space planner)를 믿을 수 있는 이유는 모든 edge의 충돌과 곡률을 확인하기 때문입니다. Diffusion planner에는 그런 근거가 없습니다. SaGe-MP는 generator를 그대로 두고, closed-loop tracking이 인증된 reference만 실행합니다. 차에 적용한다면 f로 쓸 kinematic bicycle model, 작은 tracking controller, localization 오차에 맞춰 크기를 정한 시작 상자, 미끄러짐과 actuator 지연을 담는 외란 범위가 필요합니다. 이 아이디어는 planner의 종류를 가리지 않습니다. 논문도 "학습 기반 planner와 전통적인 planner 모두"에 쓸 수 있다고 적고 있으므로, reference를 그런 target-tree planner에서 가져와도 됩니다.

**실제 차에서 문제가 될 부분.**

- **기어 전환.** Cusp가 있는 주차 path는 전진에서 후진으로 바뀝니다. 오차만 보고 따라가는 작은 MLP가 이 구간을 잘 다루지 못할 수 있고, 논문에는 그런 사례가 없습니다.
- **좁은 여유 공간.** (x, y, heading) 좌표축에 나란하게 잡은 상자는 heading 불확실성 때문에 빠르게 커지는데, 논문은 heading이 불확실한 상태에서 출발한 적이 없습니다. 기둥까지 30 cm가 남는 기동은 충분히 주행 가능한데도 인증이 안 될 수 있습니다.
- **변하는 장면.** 검증은 offline으로 합니다. 주차장은 대체로 정적이므로 주차장마다 또는 주차 칸마다 library를 만드는 것은 생각해 볼 수 있고, 주차된 차가 새로 생겼을 때는 0.12 s짜리 재검사가 도움이 됩니다. 걸어 다니는 보행자는 다루지 못합니다.
- **모델과 실제의 차이.** 실제 차는 kinematic bicycle model과 정확히 일치하지 않습니다. 그 차이를 외란 범위가 흡수해야 하는데, 정직하게 잡은 범위가 너무 커서 상자가 쓸모없어질 수 있습니다.

**일주일 안에 해 볼 실험.** Kinematic bicycle model을 쓰고, target-tree planner의 path로 hidden layer 2개에 neuron 8개씩인 tracking MLP를 학습합니다. 그다음 ±10 cm, ±2° 시작 상자에서 전진만 하는 주차 구간 하나에 대해 auto_LiRPA로 RSOA를 계산합니다. 알고 싶은 것은 숫자 하나, 주차 칸 입구에서 상자의 폭이 얼마인가입니다. 이 값을 보면 좁은 공간에서 차량 dynamics로 인증된 tracking이 현실적인지, 더 투자하기 전에 판단할 수 있습니다.

**논문 아이디어.** X_I를 SLAM에서 가져옵니다. Localization covariance(예를 들어 AVM + weighted GICP SLAM에서 나온 값)로 시작 상자의 크기를 정하고, 그 불확실성 아래에서도 RSOA가 장애물과 떨어져 있는 plan만 인증합니다. "Localization 불확실성을 고려해 인증한 주차"는 planning과 robust SLAM을 잇는 주제입니다. Library는 committed trajectory 분포를 학습하는 learned sampler(IROS 2023)와도 잘 맞습니다. Sampler가 후보를 제안하고 인증이 후보를 걸러 내는 구조입니다.

## 용어 정리

- **Generative motion planner (GMP)**: 시작점, 목표, 맥락 정보를 받아 reference trajectory를 출력하는 network(diffusion, flow matching, neural ODE, VLM).
- **Neural network verification (NNV)**: 입력 상자 전체에 대해 network 출력이 반드시 들어가는 범위를 계산하는 도구.
- **Reachable set over-approximation (RSOA)**: closed-loop 시스템이 도달할 수 있는 모든 상태를 반드시 포함한다고 보장되는 집합. 여기서는 time step마다 상자 하나.
- **T-NFL (Tracking Neural Feedback Loop)**: dynamics와 tracking controller를 K step rollout한 것을 computational graph 하나로 쓴 것.
- **One-shot reachability**: K step graph 전체의 범위를 step별로 나누지 않고 한 번에 구하는 방법. 집합이 더 좁게 나온다.
- **Certified region of attraction (ROA)**: 모든 RSOA 상자가 안전하고 마지막 상자가 목표 집합 안에 있는 시작 상태들의 집합.
- **Imitation error**: 고른 library reference를 따라간 closed-loop trajectory와, 방금 뽑은 GMP sample을 따라갔다면 나왔을 trajectory 사이의 거리.
- **Softplus**: log(1 + e^z). max(0, z)를 부드럽게 만든 함수로, 여기서는 상태와 제어의 한계를 벗어날 때 페널티를 주는 데 씁니다.
