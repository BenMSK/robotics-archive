> **TL;DR** MPPI 같은 sampling 기반 MPC는 짧은 prediction horizon 안에서만 안전을 확인합니다. 그래서 어떤 제어를 해도 충돌을 피할 수 없는 state로 스스로 들어갈 수 있습니다. 이 논문은 "이 state에서 아직 안전을 지킬 수 있는가?"를 답하는 neural network를 학습하고, MPPI가 매 step 그 답을 따르게 합니다. 그러면 무작위 sample 대부분이 규칙을 어겨 버려지는 부작용이 생기는데, particle filter처럼 rollout 도중에 나쁜 sample을 좋은 sample에 이어 붙여 해결합니다. 1/5 크기 경주차 시뮬레이션에서 sample 30개만 쓰고도 crash rate가 0.04이고(Shield-MPPI는 0.46), 73 Hz로 돕니다.

| 한눈에 보기 | |
|---|---|
| **과제** | Sampling 기반 MPC(MPPI, CEM)를 prediction horizon 안에서만이 아니라 그 뒤로도 계속 안전하게 만들기 |
| **입력 → 출력** | 현재 state, 동역학 시뮬레이터, cost, 위험한 state를 표시하는 함수 h(x) → 다음 제어 명령 |
| **핵심 아이디어** | 기준 policy의 rollout으로 근사 discrete-time control barrier function을 학습해 rollout의 모든 step에 적용하고, 규칙을 어긴 sample은 살아남은 sample로 resampling합니다 |
| **실험 환경** | AutoRally 1/5 크기 차량(시뮬레이션과 실제 흙길 트랙), ground effect가 있는 평면 드론, Dubins car |
| **대표 결과** | Sample 30개, horizon 15에서 crash rate 0.04. Shield-MPPI는 0.46, MPPI는 0.98, CEM은 1.00. 같은 collision rate를 약 5배 적은 sample로 달성 |
| **코드** | 프로젝트 웹사이트 https://mit-realm.github.io/ns-vimpc/ 가 있습니다. 코드 공개 여부는 논문에 적혀 있지 않습니다 |

## 왜 이 논문인가

1.5초 앞까지만 내다보는 planner를 단 차가 지하 주차장 진입로에 들어선다고 해 봅시다. 그 1.5초 안에는 아무것도 없으니 planner는 속도를 그대로 유지합니다. 한 step 뒤에 진입로 끝의 벽이 horizon 안으로 들어오는데, 그때는 이미 제동도 조향도 늦었습니다. Horizon 안의 계획은 매번 충돌이 없었는데도 차는 부딪혔습니다.

이것이 "horizon 너머의 안전" 문제입니다. 교과서적인 처방은 두 가지입니다. Horizon을 늘리거나, 계획의 마지막 state가 영원히 안전하다고 알려진 집합 안에 들어오도록 terminal constraint를 거는 것입니다. 둘 다 비선형 차량에는 적용하기 어렵고, 논문도 현업에서는 잘 쓰지 않는다고 적습니다.

이 논문을 읽을 이유는 두 가지입니다. 첫째, 많은 연구실이 이미 쓰는 sampling 기반 controller인 MPPI에 "이 state에서 아직 복구할 수 있는가?"를 학습한 함수를 붙이는 실용적인 방법을 줍니다. 둘째, rollout 도중에 resampling하는 기법이 들어 있는데, 이 기법은 학습한 함수와 상관없이 따로 떼어 써도 쓸모가 있습니다. 제약을 어겼다는 이유로 무작위 sample이 버려지는 상황이라면 어디든 적용할 수 있습니다. 좁은 공간에서 sampling 기반 planner를 돌려 본 사람에게는 익숙한 상황입니다.

## 먼저 알아둘 것

- **MPC와 prediction horizon.** Model predictive control (모델 예측 제어, MPC)은 차량 모델을 써서 앞으로 K step 동안의 제어 입력을 계획하고, 그중 첫 번째만 실행한 뒤 새 state에서 다시 계획합니다. 이 K step이 **prediction horizon**입니다. K step 이후는 planner에게 보이지 않습니다.
- **MPPI와 CEM, 즉 sampling 기반 MPC.** K step 문제를 gradient로 푸는 대신, 이전 해 주변에서 제어 sequence N개를 무작위로 뽑고, 하나씩 시뮬레이션하고(이것을 **rollout**이라고 합니다), cost로 점수를 매긴 뒤 sample의 가중 평균을 답으로 냅니다. MPPI (Model Predictive Path Integral)는 cost가 클수록 weight를 지수적으로 줄입니다. CEM (Cross-Entropy Method)은 cost가 가장 낮은 k개만 평균합니다. Gradient가 필요 없으므로 동역학이 black-box 시뮬레이터여도 됩니다.
- **Importance sampling (중요도 샘플링).** 직접 sampling할 수 없는 분포에서의 평균을 추정하는 방법입니다. Sampling할 수 있는 다른 분포에서 뽑고 weight로 보정합니다. Weight가 sample 한두 개에 몰리면 추정값이 크게 흔들립니다. **Effective sample size**(ESS)는 실제로 의미 있는 sample이 몇 개인지를 나타냅니다.
- **Control-invariant set과 recursive feasibility.** 어떤 state 집합 안의 어느 state에서든, 허용된 제어 중 하나를 쓰면 다음 step에도 집합 안에 머물 수 있다면(따라서 계속 머물 수 있다면) 그 집합은 control-invariant입니다. 지금 안전한 계획을 찾았을 때 다음 step에도 안전한 계획이 반드시 존재한다면 그 MPC는 recursively feasible합니다. 모든 계획을 control-invariant set 안에서 끝내면 이 성질을 얻습니다.
- **Control barrier function (CBF).** 부호로 그런 집합을 표시하는 스칼라 함수 B(x)입니다. 이 논문에서는 B(x) ≤ 0이 "안전하고 복구 가능"이고, 위험한 state에서는 항상 B(x) > 0입니다. Barrier 조건은 B가 한 step 동안 0 쪽으로 얼마나 빨리 올라갈 수 있는지를 제한합니다. 이 조건을 항상 지키는 controller는 안전 집합을 벗어나지 않습니다.
- **Particle filter의 resampling.** Particle filter는 여러 가설(particle)을 동시에 추적합니다. 측정값이 들어올 때마다 측정과 맞지 않는 particle은 weight가 낮아지고, 맞는 particle의 복사본으로 교체됩니다. 이 논문은 바로 이 단계를 빌려 오고, "state가 안전하다"를 측정값 자리에 놓습니다.

## 문제

논문은 discrete-time 동역학 `x_{k+1} = f(x_k, u_k)`, K step 제어 sequence에 대한 cost J, 그리고 **avoid set** A = {x : h(x) > 0}을 다룹니다. h는 사용자가 직접 적는 간단한 함수입니다. "트랙 경계를 얼마나 넘었는가" 같은 것입니다. 목표는 k ≤ K에서만이 아니라 **모든** k ≥ 0에서 x_k가 A 밖에 있도록 하면서 cost를 낮추는 것입니다.

| 접근 | 안전을 다루는 방식 | 실패하는 지점 |
|---|---|---|
| 충돌 cost를 넣은 MPPI, CEM | Rollout의 state가 A 안에 들어갈 때마다 큰 penalty C를 더합니다 | K step 앞까지만 봅니다. 지금은 충돌이 없지만 한 step 뒤에는 이미 늦은 state가 있을 수 있습니다. |
| Horizon 늘리기 | 더 멀리 봅니다 | Step마다 계산이 늘고, sampling 추정값의 분산이 K에 따라 지수적으로 커집니다(뒤에서 설명합니다). |
| Terminal control-invariant set | 계획이 영원히 안전한 집합 안에서 끝나도록 강제합니다 | 비선형 시스템에서는 그런 집합을 찾기 어렵습니다. 동역학의 범위를 잡아 구하면 지나치게 보수적입니다. Grid 기반 Hamilton-Jacobi (HJ) reachability는 state 차원에 따라 지수적으로 커져서 state 변수가 5개 정도를 넘으면 쓰기 어렵습니다. |
| Shield-MPPI (S-MPPI) | h 자체를 barrier function으로 쓰고 barrier 조건 위반에 penalty를 줍니다 | 거리 형태의 h는 위험한 state는 표시하지만 입력 한계를 고려하지 않습니다. 조향이나 제동이 모자라 조건을 만족할 수 없는 경우가 생기고, 그러면 안전 보장이 성립하지 않습니다. |
| Sampling 기반 MPC의 hard state constraint 전반 | 제약을 어긴 sample은 weight가 0에 가까워집니다 | 제약이 엄격하면 sample 대부분이 어기게 됩니다. 추정값은 살아남은 몇 개에만 의존하고, 나머지에 쓴 계산은 버려집니다. |

정리하면 문제는 두 개입니다. 하나는 입력이 제한된 비선형 시스템에서 **좋은 barrier function을 어디서 얻는가**이고, 다른 하나는 엄격한 제약을 건 뒤 **어떻게 효율적으로 sampling하는가**입니다.

## 핵심 아이디어

논문은 두 문제에 구성 요소를 하나씩 내놓고, 둘을 합친 것을 **Neural Shield VIMPC**(NS-VIMPC)라고 부릅니다. VIMPC는 variational inference MPC의 줄임말이고 MPPI와 CEM이 여기에 속합니다. MPPI 위에 만든 버전이 **NS-MPPI**입니다.

1. **학습한 barrier, DPNCBF.** 이미 있는 controller π를 아무거나 하나 고릅니다. 예를 들면 Shield-MPPI입니다. x에서 출발해 π를 영원히 따랐을 때 시스템이 도달하는 h의 최악값을 V(x)라고 정의합니다. V(x) ≤ 0이면 x에서 출발한 π는 avoid set에 절대 들어가지 않습니다. 따라서 x는 복구 가능하다고 증명된 state이고, 그 증거가 π 자신입니다. 논문은 이 V가 올바른 discrete-time control barrier function임을 보이고, neural network로 근사합니다. 이름은 Discrete-time Policy Neural Control Barrier Function입니다.
2. **Resampling-Based Rollouts (RBR).** Sample N개를 한 step씩 rollout하면서 매 step마다 모든 sample의 barrier 조건을 확인합니다. 조건을 어긴 sample은 그 자리에서 어기지 않은 sample의 복사본으로 교체되고, 그 뒤로는 자기 몫의 남은 제어 입력으로 계속 진행합니다. 버려지는 rollout이 없습니다.

**비유.** 밤에 운전하는데 전조등이 40 m까지 비춘다고 합시다. "40 m 안에 아무것도 없다"는 것만으로는 안전하지 않습니다. 시속 100 km에서는 정지하는 데 40 m가 넘게 필요하기 때문입니다. 노련한 운전자는 눈에 보이는 것과 상관없는 규칙을 하나 더 가지고 있습니다. "이 속도, 이 길에서 갑자기 무언가 나타나도 멈추거나 피할 수 있는가?"입니다. 이 규칙이 barrier function입니다. 수많은 과거 주행에서 배운 것이고, 계산이 가볍고, 지키기만 하면 전조등이 닿지 않는 곳에 대해서도 안전합니다.

RBR은 동굴을 탐사하는 정찰대에 비유할 수 있습니다. 한 대원이 막다른 길에 닿았다고 그 대원을 돌려보내지 않습니다. 아직 뚫린 통로에 있는 다른 대원 옆으로 옮겨서 거기서부터 계속 탐사하게 합니다.

Figure 1이 RBR의 효과를 보여 줍니다. 두 그림은 같은 차(파란 점), 같은 검은 장애물, 같은 수의 sample(초록색)을 씁니다.

![Figure 1. 왼쪽("Standard"): Gaussian sample이 부채꼴로 퍼지고, 대부분 검은 장애물을 지나가거나 트랙을 벗어나서 쓸모 있는 것은 몇 개뿐입니다. 오른쪽("Ours"): resampling-based rollout을 쓰면 모든 sample이 안전한 통로 안에 머물도록 다시 이어져서, 전부가 장애물 사이의 좁은 틈을 따라갑니다. 주황색 선이 그 결과로 얻은 제어 추정값입니다. (논문 그림)](fig1.jpg)

| | Shield-MPPI (기존) | NS-MPPI (이 논문) |
|---|---|---|
| Barrier function | 손으로 적은 h 그대로 | Policy를 따를 때 앞으로 나올 h의 최악값을 예측하도록 학습한 network. 입력 한계가 반영됩니다 |
| 안전 검사가 잡아내는 것 | h가 "위험"이라고 하는 state | 아직 충돌은 없지만 더는 복구할 수 없는 state |
| 제약을 어긴 sample | Weight가 0에 가까워져 버려집니다 | Rollout 도중에 살아남은 sample에 다시 이어집니다 |
| 같은 collision rate에 필요한 sample 수 (AutoRally) | 190개 | Resampling만 추가해도 40개. 손으로 적은 barrier를 그대로 쓴 경우입니다 |

## 작동 방식

```flow
1. 위험 집합 표시 | 사용자가 h(x)를 적습니다. 피해야 할 state(트랙 밖, 장애물 안)에서 양수입니다.
2. Barrier를 offline으로 학습 | 기준 policy(Shield-MPPI)를 rollout하고, 그 policy가 앞으로 도달할 h의 최악값을 예측하도록 network B_θ를 학습합니다.
3. 제어 sequence sampling | MPPI처럼 이전 해 주변에서 Gaussian 제어 sequence N개를 뽑습니다.
4. Resampling하며 rollout | 매 step마다 barrier 조건을 확인하고, 어긴 sample을 살아남은 sample에 다시 잇습니다.
5. Weight 계산과 평균 | Cost와 barrier penalty를 importance weight로 바꾸고 가중 평균을 구합니다.
6. 실행하고 반복 | 첫 번째 제어 입력을 실행하고, 구한 해를 다음 sampling의 중심으로 삼아 새 state에서 다시 시작합니다.
```

Figure 2는 논문의 전체 개요도입니다. 왼쪽 보라색 상자가 2단계(offline)이고, 초록색 상자 두 개가 3–5단계(online)입니다.

![Figure 2. 개요. 왼쪽: 주행으로 모은 state로 barrier B_θ를 학습합니다(파란색 = 안전 영역, 주황색 띠 = 위험). 가운데: rollout 도중 안전 영역을 벗어난 빨간 sample 가지는 다음 step으로 전파하기 전에 파란 가지로 resampling되고, 이를 K step까지 반복합니다. 오른쪽: 살아남은 sample을 weight(초록 = 낮음, 파랑 = 높음)로 평균해 제어 입력 u*를 얻습니다. (논문 그림)](fig2.jpg)

### 1단계: 위험 집합 표시

사용자는 함수 하나로 avoid set을 지정합니다.

```
A = { x : h(x) > 0 }
```

말로 풀면, 절대 가면 안 되는 state에서만 h가 양수입니다. AutoRally 차량의 state는 숫자 8개로 이루어집니다. 종방향 속도, 횡방향 속도, yaw rate, 앞바퀴와 뒷바퀴의 회전 속도, heading 오차, 트랙 중심선에서의 횡방향 거리 e_y, 트랙을 따라간 위치 s입니다. 제어 입력은 조향과 throttle/brake입니다. 기본 h는 e_y와 트랙 폭의 절반 w_I = 1.5 m로 정해지고, 트랙 경계에서 부호가 바뀝니다.

학습에 쓸 때는 h가 경계에서 0을 부드럽게 지나지 않고 **계단처럼 뛰도록** 모양을 바꿉니다(Appendix C). 트랙 안에서는 기본값에서 0.3을 빼고, 경계와 "crash 폭" w_O 사이에서는 0.2를 더하고, w_O 밖에서는 상수 2.8로 둡니다. 이유는 실용적입니다. Network는 함수를 정확히 맞추지 못합니다. h가 0을 완만하게 지나가면 작은 근사 오차만으로도 학습된 경계가 크게 움직입니다. 경계에서 0.5만큼 뛰게 해 두면 그만큼의 오차를 견딜 수 있습니다.

논문에 대해 짚어 둘 점이 있습니다. 식 (C.1)은 기본 함수를 `w_I² − e_y²`로 적었는데, 이 식은 트랙 **안쪽**에서 양수입니다. Avoid set의 부호 규칙과 맞지 않고, 논문의 그래프(논문 Figure 19, 여기에는 싣지 않았습니다)도 반대 부호를 보여 줍니다. 그래프에서는 중심에서 음수이고 ±1.5 m에서 0입니다. 의도한 함수는 `e_y² − w_I²`라고 읽었습니다.

### 2단계: Barrier를 offline으로 학습

**Barrier가 만족해야 하는 것.** Avoid set A에 대한 discrete-time control barrier function (DCBF)은 두 성질을 가진 함수 B입니다.

```
(a)  A 안의 모든 x에서                          B(x) > 0
(b)  B(x) ≤ 0이면 허용된 제어 u 중 하나가         B(f(x, u)) − B(x) ≤ −a · B(x) 를 만족
```

a는 0과 1 사이의 상수입니다. 성질 (a)는 B가 위험한 state를 모두 표시한다는 뜻입니다. 성질 (b)가 barrier 조건입니다. 정리하면 `B(다음) ≤ (1 − a) · B(지금)`이 됩니다.

a = 0.5로 숫자를 넣어 보겠습니다. B(지금) = −2이면 다음 값은 −1 이하여야 합니다. B(지금) = −1이면 다음 값은 −0.5 이하여야 합니다. B는 0을 향해 조금씩 올라갈 수 있지만, 한 step에 남은 간격의 절반까지만 좁힐 수 있어서 0을 넘지 못합니다. 이것이 Theorem 1입니다(Shield-MPPI 논문에서 가져온 정리입니다). 매 step 이 조건을 만족하는 controller는 집합 {B ≤ 0}을 forward-invariant하게 만듭니다. 시스템이 그 집합을 벗어나지 않는다는 뜻입니다.

(b)에서 어려운 부분은 "**허용된** 제어 중 하나"라는 말입니다. 성질 (a)를 가진 함수는 쉽게 만들 수 있습니다. h 자체가 그렇습니다. 성질 (b)는 실제의 제한된 조향과 제동으로 성립해야 합니다. 논문은 discrete-time 비선형 동역학에서는 이것이 저절로 성립하지 않는다는 점, 그리고 CBF를 MPC에 넣는 많은 연구가 (a)만 만족한다는 점을 강조합니다.

**구성 방법.** Policy π를 하나 정하고 그 **policy value function**을 정의합니다.

```
V(x0) = max over k ≥ 0 of  h(x_k)        x_0, x_1, x_2, … 는 x0에서 π를 따라간 state
```

말로 풀면, x0에서 π를 영원히 따랐을 때 시스템이 도달하는 가장 나쁜(가장 큰) h입니다. Theorem 2는 V가 DCBF라고 말하고, 증명은 짧습니다.

- 최댓값에 k = 0이 포함되므로 V(x) ≥ h(x)입니다. 따라서 h > 0인 곳에서는 V > 0입니다. 성질 (a)입니다.
- V(π를 따른 다음 state) ≤ V(x)입니다. Trajectory의 나머지 구간에서의 최악값이 전체 구간에서의 최악값보다 클 수 없기 때문입니다. 그래서 V(x) ≤ 0이면 변화량 V(다음) − V(x)는 0 이하이고, 0 ≤ −a · V(x)입니다. 성질 (b)가 성립하고, 이를 달성하는 제어 입력이 π(x)입니다. π(x)는 정의상 입력 한계 안에 있습니다.

따라서 **어떤** policy의 value function이든 올바른 barrier입니다. π가 좋을수록 안전 집합이 넓어지고, π가 서툴면 좁지만 여전히 올바른 안전 집합을 얻습니다.

**학습.** V는 무한한 미래에 대해 정의되어 있어서 직접 계산할 수 없습니다. 논문은 reinforcement learning (강화학습)에서처럼 0과 1 사이의 discount factor γ를 넣어 재귀식으로 씁니다.

```
V(x_k) = max{ h(x_k),  (1 − γ) · h(x_k) + γ · V(x_{k+1}) }
```

말로 풀면, 지금의 값은 "지금 얼마나 나쁜가"와 "지금 값과 한 step 뒤 값을 섞은 것" 중 큰 쪽입니다. Network V_θ는 V_θ(x_k)와, V_θ(x_{k+1})로 계산한 이 우변 사이의 제곱 오차를 줄이도록 학습합니다.

숫자 예를 보겠습니다. h(x_k) = −1.0(트랙 위에 여유 있게 있음)인데 V_θ(x_{k+1}) = 0.5(이 policy는 나중에 트랙을 벗어남)이고 γ = 0.99라고 합시다. 목표값은 max{−1.0, 0.01 · (−1.0) + 0.99 · 0.5} = max{−1.0, 0.485} = 0.485입니다. h는 괜찮다고 하지만 이 state는 지금 위험으로 표시됩니다. 미래의 충돌 정보가 그 원인이 된 state로 거슬러 전달되는 방식입니다.

Discount는 왜 넣을까요? Discount가 없으면 재귀식의 해가 하나로 정해지지 않습니다. 예를 들어 h의 상한과 같은 상수는 discount 없는 식을 어디서나 만족하지만 아무 정보도 주지 않습니다. Discount가 이 모호함을 없앱니다. γ의 값, a의 값, network 크기, 학습 데이터의 양은 논문에 나와 있지 않습니다.

**마지막 안전장치.** Controller는 V_θ를 그대로 쓰지 않고 다음 함수를 씁니다.

```
B_θ(x) = max{ h(x), V_θ(x) }
```

말로 풀면, 어떤 state도 h가 말하는 것보다 더 안전하다고 보고하지 않습니다. Network가 어딘가에서 틀리더라도 B_θ의 안전 집합은 h의 안전 집합에 포함되므로, horizon 안에서는 원래의 충돌 제약이 그대로 지켜집니다.

Figure 21(논문 부록의 그림)은 AutoRally 트랙에서의 데이터와 학습 결과를 보여 줍니다.

![Figure 21. 왼쪽: 시뮬레이션에서 모은 state(주황색 점). 파란 트랙 선 밖의 점은 차가 트랙을 벗어난 주행입니다. 오른쪽: 트랙 위에 그린 학습된 barrier이고, 나머지 state 차원은 데이터셋 평균으로 고정했습니다. 파란색은 B ≤ 0(안전), 빨간색은 B > 0(위험)입니다. 급커브 직전의 빨간 영역을 보세요. 차가 아직 트랙 위에 있지만 더는 복구할 수 없는 곳입니다. (논문 그림)](fig21.jpg)

데이터는 시뮬레이션에서 Shield-MPPI를 rollout해서 모으고, 트랙을 벗어난 주행도 포함합니다. 논문은 목표를 분명하게 적습니다(Remark 5). 검증된 DCBF가 아니라 DCBF의 **좋은 근사**를 얻는 것입니다. Neural network가 조건 (b)를 만족하는지 검증하는 일은 일반적으로 계산이 불가능한 수준입니다.

### 3단계: 제어 sequence sampling

Online에서는 MPPI에 두 가지를 바꾼 방법을 씁니다. 먼저 MPPI 부분을 논문의 "control as inference" 표현으로 정리합니다.

"이 제어 sequence가 최적이다"를 확률 사건 o로 놓고 그 확률을 다음과 같이 둡니다.

```
p(o = 1 | u) ∝ exp(−J(u))
```

말로 풀면, cost가 낮은 sequence일수록 최적이라고 불릴 확률이 지수적으로 높습니다. 제어 sequence에 대한 prior p0(u)가 있으면 Bayes 규칙으로 posterior `p(u | o = 1) ∝ exp(−J(u)) · p0(u)`를 얻습니다. 제어 입력을 뽑고 싶은 분포가 바로 이것인데, 직접 sampling할 수는 없습니다.

그래서 평균이 v이고 공분산 Σ가 고정된 Gaussian으로 근사하고, posterior에서 Gaussian으로의 KL divergence가 최소가 되도록 v를 고릅니다. 가장 좋은 평균은 단순히 posterior의 평균, 즉 p(u | o = 1)에서의 `v* = E[u]`입니다. 이 평균은 importance sampling으로 추정합니다. Sampling하기 쉬운 proposal r(u)에서 u_1 … u_N을 뽑고 다음을 계산합니다.

```
v̂ = Σ_i  w_i · u_i ,      w_i = ω(u_i) / Σ_j ω(u_j) ,      ω(u) = exp(−J(u)) · p0(u) / r(u)
```

말로 풀면, 제어 추정값은 sample의 가중 평균입니다. Cost가 낮은 sample일수록 weight가 크고, prior가 아니라 r에서 뽑았다는 점을 비율로 보정합니다. Weight의 합으로 나누면 weight의 합이 1이 되고 알 수 없는 상수가 사라집니다. 논문은 이 "self-normalised" 추정량이 N이 유한할 때 약간의 bias를 가진다는 점을 짚습니다. 많은 MPPI 논문이 건너뛰는 부분입니다.

MPPI는 prior가 평균 0인 Gaussian이고 proposal이 이전 해 v̄를 중심으로 한 Gaussian인 특수한 경우입니다. 이때 `ω(u) ∝ exp(−[J(u) + uᵀ Σ⁻¹ v̄])`가 됩니다.

보정 항을 빼고 숫자를 넣어 보겠습니다. Cost가 1, 2, 5인 sample 세 개의 exp(−J)는 0.368, 0.135, 0.0067이고, weight는 0.72, 0.27, 0.01입니다. 여기서 세 번째 sample에 constraint penalty C = 1000을 더하면 그 weight는 사실상 0이 됩니다. Hard constraint는 보통 `J_new(u) = J(u) + C · Σ_k 1[x_k ∈ A]`처럼 이렇게 넣는데, sample을 낭비하게 만드는 원인이 바로 이 방식입니다.

### 4단계: Resampling하며 rollout

두 번째 기여입니다. Penalty C를 무한대로 보내면 posterior의 constraint 부분은 time step마다 하나씩 있는 0/1 인자의 곱이 됩니다.

```
p(u | o = 1) ∝ exp(−J(u)) · p(u) · Π_k 1[x_k가 안전]
```

말로 풀면, state 하나라도 위험해지는 순간 그 제어 sequence의 확률은 0이 됩니다. 핵심은 time step에 대한 곱이라는 점입니다. 매 time step마다 "측정값"이 들어오고 particle이 그와 맞거나 맞지 않는 particle filter와 같은 구조입니다. 그래서 논문은 sampling한 제어 sequence 하나하나를 다음 weight를 가진 particle로 봅니다.

```
ŵ_k = ŵ_{k−1} · 1[x_k가 안전]
```

그리고 rollout의 매 step에서 resampling합니다. Weight가 0 아니면 1뿐이므로 resampling은 이런 뜻입니다. 방금 위험해진 particle은 모두, 아직 안전한 particle 중에서 무작위로 고른 하나의 복사본으로 교체됩니다. 여기서 "안전"은 2단계의 barrier 조건이 B_θ에 대해 성립한다는 뜻입니다.

Figure 3은 particle 세 개로 resampling 한 번을 보여 줍니다.

![Figure 3. 왼쪽: particle a, b, c가 x_0에서 출발합니다. 첫 번째 제어 입력 뒤에 state x_1^a(빨간색)는 제약을 어기고 x_1^b와 x_1^c(초록색)는 어기지 않습니다. 오른쪽: particle a를 다시 잇습니다. State와 첫 번째 제어 입력은 particle c의 것으로 바뀌지만, 다음 제어 입력 u_1^a는 자기 것을 그대로 쓰고 이제 x_1^c에서 적용합니다. 세 particle 모두 t = 2에 도달합니다. (논문 그림)](fig3.jpg)

세 가지 세부 사항이 중요합니다.

- **무엇을 복사하는가.** State와 제어 입력의 **앞부분**(이미 적용한 제어 입력)은 살아남은 particle에서 가져옵니다. 남은 제어 입력은 교체된 particle 자신의 것을 그대로 씁니다. 그래서 두 particle은 과거를 공유하다가 다시 갈라지고, sample의 다양성이 유지됩니다.
- **검사 비용.** 마지막 step을 뺀 모든 step에서 모든 particle을 검사합니다. Rollout 한 번에 barrier를 N · (K − 1)번 계산합니다. 한 번 한 번이 network 계산이고, 같은 N에서 NS-MPPI가 MPPI보다 조금 느린 이유가 이것이라고 읽었습니다(우리의 해석).
- **모든 particle이 어긴 경우.** Resampling을 하지 않습니다. Cost에 들어 있는 barrier penalty(5단계)가 여전히 sample의 순위를 매기므로, 가장 덜 어긴 sample이 결과를 좌우합니다.

**추정값은 여전히 올바를까요?** Theorem 3이 그렇다고 답합니다. 분포의 안전한 부분에서 뽑은 sample a와, 분포 전체에서 독립으로 뽑은 sample b가 있다고 합시다. b가 안전하면 b̃ = b, 아니면 b̃ = a로 정의합니다. 그러면 b̃의 분포는 안전한 sample의 분포와 정확히 같습니다. 다시 잇기가 분포를 왜곡하지 않으므로, 다시 이은 sample로 계산한 평균에는 bias가 없습니다(Corollary 1).

**얼마나 도움이 될까요?** Theorem 4가 간단한 문제로 계산합니다. K개의 제어 입력은 각각 [−1, 1] 안에 있고, 모든 제어 입력이 [0, 1] 안에 있을 때만 sequence가 안전합니다. Sample은 균등 분포에서 뽑습니다. Resampling이 없으면 각 제어 입력 추정값의 분산은 다음과 같습니다.

```
Var = (1/N) · (2^K / 3 − 1/4)
```

말로 풀면, horizon이 한 step 늘 때마다 분산이 두 배가 됩니다. N = 50, K = 1이면 0.0083입니다. N = 50, K = 10이면 6.8이고, 표준편차로는 2.6입니다. 참값이 0.5이고 값의 범위가 [−1, 1]인 양에 대해서 그렇습니다. 원인은 단순합니다. 무작위 sequence가 10 step 모두에서 안전할 확률은 1/1024이므로, sample 50개 중에는 보통 하나도 없습니다.

Resampling을 하면 매 step에서 particle의 절반쯤이 실패하고 다시 이어지므로 50개가 모두 살아 있습니다. 논문이 주는 상한은 `(1 / (1 − 2^(−N)))^K + (1 − 2^(−N))^K` 수준입니다. 밑을 여전히 K제곱하지만 그 밑이 1에서 2^(−N) 이내로 가깝기 때문에, 현실적인 N에서는 분산이 K와 사실상 무관합니다.

두 번째 척도는 effective sample size의 추정값입니다.

```
ESS = 1 / Σ_n w_n²         (w_n은 정규화한 weight)
```

말로 풀면, 가중치가 붙은 sample 묶음이 같은 weight의 sample 몇 개와 맞먹는지를 나타냅니다. Weight가 (1, 0, 0, 0)인 sample 네 개는 ESS = 1입니다. Weight가 (0.25, 0.25, 0.25, 0.25)이면 ESS = 4입니다. Theorem 5는 원래 weight가 0이던 sample에 다시 잇기로 0이 아닌 weight를 주면 이 값이 줄지 않는다는 것을 보입니다. 다시 이은 sample의 weight가 원래 sample의 weight보다 지나치게 크지 않다는 조건이 붙습니다(정확한 조건식은 논문에 있습니다).

### 5단계: Weight 계산과 평균

다시 이은 제어 sequence 각각에 task cost와, K step에 걸쳐 더한 barrier penalty로 점수를 매깁니다.

```
J_new(u) = J(u) + C · Σ_k  max{ 0,  B(x_{k+1}) − B(x_k) + a · B(x_k) }
```

말로 풀면, 괄호 안은 그 step이 barrier 조건을 얼마나 어겼는지입니다. 조건이 성립하면 0이고 위반이 클수록 커집니다. 그래서 완전히 안전한 sample이 하나도 없을 때도 가장 덜 나쁜 sample이 이깁니다. 실험에서 task cost는 목표 state에서 벗어난 정도에 대한 2차 penalty이고, 실질적으로는 목표 속도를 따라가라는 cost입니다. 기본 MPPI에는 트랙을 벗어날 때의 충돌 cost가 추가로 들어갑니다. Shield-MPPI와 NS-MPPI에는 그 대신 barrier penalty가 들어가고 명시적인 충돌 cost는 없습니다.

그 뒤 weight와 가중 평균 v̂는 3단계와 같은 방식으로 계산합니다.

논문이 스스로 짚는 주의점이 하나 있습니다(Remark 4). 모든 sample이 안전해도 그 **평균**은 안전하지 않을 수 있습니다. 안전한 sample의 절반이 장애물 왼쪽으로, 절반이 오른쪽으로 지나가면 평균은 장애물을 정면으로 통과합니다. 논문은 안전한 제어 sequence의 집합이 convex일 때만 평균의 안전을 증명할 수 있는데, 장애물 회피는 convex가 아닙니다. 논문은 그래도 실험에서는 잘 동작한다고 보고하고, 평균이 위험하면 안전한 rollout 중 하나로 바꾸는 방법을 가능한 해결책으로 제안합니다. 이 해결책은 실험한 방법에 포함되어 있지 않습니다.

### 6단계: 실행하고 반복

v̂의 첫 번째 제어 입력만 차량에 보냅니다. v̂는 다음 주기 sampling 분포의 중심이 됩니다. AutoRally에서 sample N = 30개, K = 15 step으로 NS-MPPI는 73.64 Hz로 돕니다. Shield-MPPI는 107.31 Hz, MPPI는 130.05 Hz입니다(Table II).

## 예시로 따라가기

**Part 1. Horizon 너머의 벽.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 차가 주차장 통로를 v = 10 m/s로 달리고 d = 20 m 앞에 벽이 있습니다. 최대 제동은 3 m/s²입니다. MPC의 step은 0.1초, horizon은 K = 10 step이므로 1초, 이 속도로는 10 m 앞까지 봅니다. Cost는 10 m/s를 유지하라는 것뿐입니다.

단순한 위험 함수는 h = −d입니다. 닿아야만 위험이 됩니다. 이 간단한 시스템의 진짜 barrier는 "정지 거리에서 벽까지의 거리를 뺀 값"입니다.

```
B(x) = v² / (2 · 3) − d
```

a = 0.5로 두면 매 step `B(다음) ≤ 0.5 · B(지금)`이어야 합니다.

| 시각 | 속도를 유지했을 때의 state | B | Barrier 조건 | 일어나는 일 |
|---|---|---|---|---|
| 0.0초 | d = 20, v = 10 | −3.33 | | 출발 |
| 0.1초 | d = 19, v = 10 | −2.33 | −1.67 이하여야 함: 만족 | 속도 유지 |
| 0.2초 | d = 18, v = 10 | −1.33 | −1.17 이하여야 함: 만족 | 속도 유지 |
| 0.3초 | d = 17, v = 10 | −0.33 | −0.67 이하여야 함: **위반** | d = 18에서 "속도 유지"는 탈락 |
| 0.3초 | d = 17.02, v = 9.7 (최대 제동) | −1.33 | −0.67 이하여야 함: 만족 | 제동 시작 |

Barrier는 벽에서 18 m 떨어진 곳에서 제동을 강제합니다. 그때 벽은 horizon이 볼 수 있는 범위보다 8 m 더 멀리 있습니다. 단순한 충돌 cost만 쓰는 MPC는 벽이 horizon에 들어오는 d = 10 m까지 10 m/s를 유지합니다. 그 지점의 정지 거리는 16.7 m이므로 충돌을 막을 방법이 없습니다.

이제 sampling 쪽을 보겠습니다. d = 18 m에서 제어 sequence N = 4개를 rollout한다고 합시다. 이 step에서 둘은 우연히 제동하고 둘은 속도를 유지합니다.

| | RBR 없음 | RBR 있음 |
|---|---|---|
| "속도 유지" sample 두 개 | 조건을 어겨 weight ≈ 0 | 제동한 sample 두 개의 복사본으로 교체된 뒤, 자기 몫의 이후 제어 입력으로 계속 진행 |
| 답에 기여하는 sample | 4개 중 2개 | 4개 중 4개 |
| 이런 step을 10번 지난 뒤 | 모든 검사를 통과한 sample이 거의 없음 | 4개 모두 살아 있음 |

**Part 2. 논문의 드론.** Drone 과제는 평면 quadrotor가 지면 가까이에 있는 낮고 좁은 통로를 최대한 빨리 통과하는 것이고, ground effect 공기역학이 들어 있습니다. Figure 7은 짧은 horizon K = 10에서 NS-MPPI와 Shield-MPPI를 비교합니다.

![Figure 7. 위(NS-MPPI): 초록색 sample rollout이 이미 아래를 향하고, 파란색 실제 비행 경로는 큰 검은 장애물 아래로 내려가 틈을 통과합니다. 아래(S-MPPI): sample이 정면을 향하고 경로는 장애물 앞면에서 끝납니다. 주황색은 추정한 최적 trajectory입니다. (논문 그림)](fig7.jpg)

| 시점 | NS-MPPI | Shield-MPPI |
|---|---|---|
| 장애물에서 멀 때 | 10 step 안에는 어떤 sample trajectory도 무언가에 닿지 않습니다. 하지만 학습한 barrier가 이미 올라가고 있어서, 수평 비행을 계속하는 sample은 조건을 어기고 하강하는 sample에 다시 이어집니다(동작 원리에 대한 우리의 해석). | 어떤 sample trajectory도 무언가에 닿지 않으므로 수평 비행을 말릴 것이 없습니다. 오른쪽으로 계속 가속합니다. |
| 장애물이 horizon에 들어올 때 | 이미 그 아래로 빠져나갈 만큼 낮습니다. | 너무 빠르고 너무 높아서 제때 내려가지 못합니다. |
| 결과 | 통로를 통과합니다. | 장애물에 부딪힙니다. |

논문은 이 그림을 이렇게 요약합니다. NS-MPPI는 "원래의 충돌 제약을 하나도 어기기 전부터" 하강을 시작하고, S-MPPI는 "prediction horizon 너머의 장애물을 알지 못합니다".

## 결과

**실험 구성.** 시뮬레이션 시스템은 세 가지입니다. AutoRally(1/5 크기 랠리카, state 8개, 커브 9개가 있는 폐회로 트랙), Drone(ground effect가 있는 평면 quadrotor, state 6개), Dubins car(속도 일정, heading 변화율이 제어 입력)입니다. Baseline은 MPPI, CEM, Shield-MPPI (S-MPPI)입니다. 여기서 쓴 S-MPPI는 gradient가 필요한 "local repair" 단계를 빼서 gradient 없이 동작하게 한 버전입니다. Barrier는 항상 S-MPPI의 rollout으로 학습합니다.

**Metric.** AutoRally에서 **collision**은 트랙 경계에 닿았지만 계속 주행할 수 있는 경우이고, **crash**는 닿은 뒤 주행을 계속할 수 없는 경우입니다. Drone의 **success**는 논문에 정의가 없습니다. 통로를 통과한 것으로 읽었습니다.

**아주 적은 sample에서의 속도와 안전** (AutoRally, 목표 속도 12 m/s, K = 15, N = 30; Table II)

| Controller | Crash rate | Collision rate | 제어 주기 (Hz) |
|---|---|---|---|
| **NS-MPPI** | **0.04** | **0.06** | 73.64 |
| S-MPPI | 0.46 | 0.70 | 107.31 |
| MPPI | 0.98 | 1.00 | 130.05 |
| CEM | 1.00 | 1.00 | 88.17 |

**장애물이 있는 더 어려운 트랙** (AutoRally, 50회 시행, N = 100; Figure 10)

| Controller | Crash rate | Collision rate |
|---|---|---|
| S-MPPI | 0.90 | 1.00 |
| S-MPPI + RBR (손으로 적은 barrier에 resampling만 추가) | 0.28 | 0.28 |
| **NS-MPPI** (학습한 barrier + RBR) | **0.04** | **0.18** |

![Figure 10. 왼쪽: 검은 장애물이 있는 트랙에서의 주행 경로. 주황색(S-MPPI) 경로는 장애물과 벽에서 끝나고, 초록색(NS-MPPI) 경로는 한 바퀴 전체를 덮습니다. 오른쪽: 위 표의 세 controller에 대한 crash rate와 collision rate이고 오차 막대가 함께 그려져 있습니다. (논문 그림)](fig10.jpg)

**Drone에서의 짧은 horizon** (N = 500, Figure 6의 그래프에서 읽은 값)

| Horizon K | NS-MPPI success / crash | Baseline 중 가장 높은 success / 가장 낮은 crash |
|---|---|---|
| 10 | ≈ 1.0 / 0 | ≈ 0.6 (CEM) / ≈ 0.4 (CEM) |
| 20 | ≈ 1.0 / 0 | ≈ 0 / ≈ 0.5 |
| 30 | ≈ 0.2 / 0 | ≈ 0 / ≈ 0.95 |
| 50 | ≈ 0 / 0 | ≈ 0 / ≈ 1.0 |

![Figure 6. Sample 500개를 쓴 Drone에서 control horizon에 따른 success rate(왼쪽)와 crash rate(오른쪽). 초록색 NS-MPPI는 모든 horizon에서 crash rate 0을 유지하고, horizon 10과 20에서 success 1.0입니다. Baseline 세 개(파란색 MPPI, 빨간 점선 CEM, 주황색 S-MPPI)는 모든 horizon에서 대략 40% 이상 crash합니다. (논문 그림)](fig6.jpg)

**AutoRally에서 목표 속도를 바꿔 가며** (점마다 20회 시행, Figure 5의 그래프에서 읽은 값)

| 목표 속도 | Deterministic crash rate: MPPI / S-MPPI / NS-MPPI | Stochastic crash rate: MPPI / S-MPPI / NS-MPPI |
|---|---|---|
| 6 m/s | 0 / 0 / 0 | ≈ 0.4 / 0 / 0 |
| 10 m/s | ≈ 0.6 / 0 / 0 | ≈ 0.8 / ≈ 0.1 / 0 |
| 14 m/s | 1.0 / ≈ 0.1 / 0 | 1.0 / ≈ 0.6 / ≈ 0.3 |
| 18 m/s | 1.0 / ≈ 0.3 / 0 | 1.0 / ≈ 0.9 / ≈ 0.4 |
| 22 m/s | 1.0 / 1.0 / 0 | 1.0 / 1.0 / ≈ 0.2 |

![Figure 5. 행은 위에서부터 crash rate, collision rate, 평균 속도이고, 열은 deterministic 동역학과 stochastic 동역학입니다. Deterministic 열에서 초록색(NS-MPPI)은 crash와 collision이 모두 0이고, 주황색(S-MPPI)은 22 m/s에서 1까지 올라갑니다. Stochastic 열에서는 모든 방법이 거의 항상 collision을 일으키고, 초록색 crash rate 선은 구간 중간에서 0.3–0.4 정도까지 올라갑니다. (논문 그림)](fig5.jpg)

**RBR만 따로 본 sample 효율** (AutoRally, 100회 시행, RBR이 있는 S-MPPI와 없는 S-MPPI)

![Figure 8. Time step마다 sampling한 trajectory 수에 따른 collision rate. 파란색(Shield-MPPI)은 수평 점선으로 표시된 collision rate에 도달하는 데 sample 190개가 필요합니다. 주황색(RBR을 넣은 Shield-MPPI)은 빨간 점이 찍힌 40개에서 같은 값에 도달합니다. (논문 그림)](fig8.jpg)

이 숫자들을 읽는 법은 다음과 같습니다.

- **핵심은 아주 적은 sample에서의 안전입니다.** Sample 30개에서 S-MPPI는 NS-MPPI보다 11배 자주 crash합니다(0.46 대 0.04). 대가는 제어 주기입니다. 107.31 Hz가 73.64 Hz로 내려가는데, 논문은 "조금 낮은" 수준이고 대부분의 로봇에는 충분하다고 말합니다.
- **RBR과 학습한 barrier가 모두 기여하고, RBR의 몫이 더 큽니다.** 장애물 트랙에서 S-MPPI에 RBR만 추가하면 crash rate가 0.90에서 0.28로 내려갑니다. 학습한 barrier는 이를 0.28에서 0.04로 낮춥니다. 논문은 전체 감소분의 72%가 RBR 덕분이라고 하고, 이는 (0.90 − 0.28) / (0.90 − 0.04)와 맞습니다. 같은 캡션에는 NS-MPPI의 crash가 "85% 적다", RBR이 S-MPPI의 crash 중 "62%를 고친다"는 말도 있습니다. 이 두 숫자는 상대적인 감소율이 아니라 절대적인 감소 폭(0.86과 0.62)과 맞습니다. 막대 값으로 계산하면 0.90에서 0.04로의 상대 감소율은 약 96%입니다.
- **Sample이 5배 적게 듭니다.** Figure 8에서 RBR은 S-MPPI가 sample 190개로 얻은 collision rate를 40개로 달성합니다. 캡션에는 sample 50개에서 collision rate가 74% 낮다는 말도 있습니다.
- **Horizon을 늘리는 것은 공짜 해법이 아닙니다.** Figure 6에서 sample을 500개로 고정하고 horizon을 10에서 50으로 늘리면 모든 baseline이 오히려 **나빠집니다**. Dubins 실험이 그 이유를 따로 떼어 보여 줍니다. 두 controller 모두 올바르고 정확한 barrier와 N = 50을 씁니다. RBR이 없는 S-MPPI는 짧은 horizon에서는 안전하지만 K ≥ 7부터 crash합니다(K = 10에서 1.0 근처, 그래프에서 읽은 값). Sample 50개 안에 모든 step에서 barrier를 만족하는 sample이 더는 없기 때문입니다. RBR을 쓰면 horizon 20까지 crash rate가 계속 0입니다. Theorem 4가 실제로 나타난 것입니다.
- **Drone에서는 NS-MPPI의 success도 긴 horizon에서 떨어집니다**(K = 30에서 약 0.2). 다만 crash는 한 번도 하지 않습니다. 논문은 이에 대해 언급하지 않습니다. 위험하게 실패하는 것이 아니라 더 나아가지 못하고 멈추는 것으로 읽었습니다(우리의 해석).
- **Stochastic 환경에 대한 주장은 그래프보다 글에서 더 강합니다.** Figure 5의 캡션은 stochastic 동역학에서 NS-MPPI가 "0에 가까운 crash rate를 달성한다"고 합니다. 그래프에서 읽으면 0에 가까운 것은 6 m/s와 10 m/s뿐이고, 그 위에서는 0.2–0.4 정도입니다. 그래도 모든 방법 중 가장 낮습니다.
- **"목표 속도"는 실제로 낸 속도가 아니라 난이도를 높이는 손잡이입니다.** Figure 5의 맨 아래 행을 보면 목표가 22 m/s일 때도 모든 방법의 평균 속도는 약 5.5–6.7 m/s 사이에 머뭅니다(그래프에서 읽은 값). 목표를 높이면 주로 cost가 안전에 맞서 더 세게 밀어붙이게 됩니다.
- **ESS.** AutoRally에서 MPPI와 S-MPPI의 ESS는 1 근처에 몰려 있습니다. Sample 하나가 제어 입력을 결정한다는 뜻입니다. NS-MPPI의 ESS는 훨씬 큰 값까지 퍼져 있습니다(논문 Figure 9, 여기에는 싣지 않았습니다).

**Barrier를 기존 reachability solver로 구하면 안 될까요?** 보조 실험 두 개가 답합니다. Drone에서 grid 기반 HJ solver로 구한 barrier를 쓰면 긴 horizon에서 success가 훨씬 낮습니다. State 6개에 대한 grid가 너무 성겨서 얇은 통로를 표현하지 못하고 그곳을 위험으로 표시하기 때문입니다. Dubins에서는 같은 시기에 나온 DualGuard-MPPI와 비교합니다. 이 방법은 continuous-time HJ value function으로 rollout을 걸러 내는데, 안전 여유를 작게 줘도 크게 줘도 crash합니다. 여유가 작으면 필터가 너무 늦게 개입하고, 여유가 크면 지나치게 꺾어서 heading 제한을 어깁니다. Continuous-time에서의 최적 제어 입력을 discrete step 동안 그대로 유지하기 때문입니다.

**실차 실험.** 실제 AutoRally 차량을 배수관으로 경계를 두른 흙길 트랙에서 달렸고, 모든 계산은 차량에 실린 컴퓨터(Intel i7-6700 CPU와 Nvidia GTX-750ti GPU)로 했습니다. 실험은 두 가지입니다.

- **적대적인 cost.** Cost가 위험한 state에 오히려 **보상을 줍니다**. MPPI는 곧바로 가장 가까운 경계로 방향을 틉니다. S-MPPI는 첫 번째 커브에서 crash합니다. NS-MPPI는 collision 없이 10바퀴를 완주하지만 차가 눈에 띄게 좌우로 흔들립니다. 논문은 cost가 여전히 차를 경계 쪽으로 끌어당기기 때문이라고 봅니다.
- **위험한 사용자 입력.** 목표 속도를 지나치게 높게 줍니다. MPPI는 두 번째 커브에서, S-MPPI는 일곱 번째 커브에서 crash하고, NS-MPPI는 사고 없이 트랙을 완주합니다(Figure 16).

![Figure 16. 위: 세 주행에서 찍은 실제 차량 사진. 아래: 같은 설정에서의 시뮬레이션 trajectory. 파란색(MPPI)은 커브 T2에서, 주황색(S-MPPI)은 커브 T7에서 끝나고, 초록색(NS-MPPI)은 트랙 전체를 덮습니다. 각 그림의 라벨에는 controller에 따라가라고 준 목표 속도가 적혀 있습니다. (논문 그림)](fig16.jpg)

## 한계

- **Barrier는 근사이고 보장이 없습니다.** 저자들이 직접 말합니다. Network가 우연히 진짜 DCBF가 아닌 한 DCBF의 일반적인 안전 보장은 성립하지 않고, 그것을 검증하는 일은 계산상 불가능에 가깝습니다.
- **실행하는 제어 입력은 평균입니다.** 5단계에서 본 것처럼 안전 집합이 convex가 아니면 안전한 sample들의 평균이 위험할 수 있습니다. 논문은 convex인 경우에만 안전을 증명하고 일반적인 경우는 향후 과제로 남깁니다.
- **Barrier는 환경 하나에 대해 학습됩니다.** 입력은 차량 state이고 여기에 트랙을 따라간 위치가 들어 있습니다. 주변 환경을 나타내는 입력은 없습니다. 트랙이 바뀌거나 장애물이 옮겨지면 데이터를 다시 모으고 다시 학습해야 합니다. 장애물이 있는 트랙에서 barrier를 어떻게 학습했는지는 논문에 설명이 없고, 움직이는 장애물은 다루지 않습니다.
- **학습 세부 사항이 빠져 있습니다.** Network 구조, γ, a, penalty C, 데이터셋 크기, 학습 시간이 나와 있지 않습니다. 결과를 재현하려면 프로젝트 코드가 필요합니다.
- **안전 집합은 기준 policy의 수준을 넘지 못합니다.** Barrier가 보증하는 것은 Shield-MPPI가 안전을 유지할 수 있는 state입니다. Shield-MPPI가 약한 곳에서는 학습된 안전 집합이 줄어들고 controller가 보수적으로 됩니다(우리의 해석이고, 논문은 이를 측정하지 않았습니다).
- **RBR은 안전을 높일 뿐 task 성능을 높이지는 않습니다.** 결론에 명시되어 있습니다. Drone에서 NS-MPPI의 success rate는 긴 horizon에서 여전히 떨어집니다.
- **시행 횟수가 적고 실차 수치가 없습니다.** 시뮬레이션 결과는 조건마다 20–100회 시행입니다. 실차 실험은 각 baseline이 몇 번째 커브에서 crash했는지만 보고하고, 반복 주행이나 비율은 없습니다.
- **"CPU에서 실시간".** Abstract는 CPU에서의 실시간 planning을 주장하고 Table II는 73.64 Hz를 제시하지만, 그 표를 어떤 컴퓨터에서 측정했는지는 적혀 있지 않습니다. 실차 실험 절에는 차량의 CPU와 GPU를 모두 썼다고 적혀 있습니다.
- **Baseline이 약해졌습니다.** S-MPPI는 local repair 단계 없이 실행했습니다.

## 궁금할 만한 질문

**Q. 그냥 horizon을 늘리면 안 되나요?**
주기마다 계산이 늘고, sampling 기반 MPC에서는 오히려 역효과가 납니다. 무작위 제어 sequence가 모든 step에서 제약을 만족할 확률은 horizon이 길어질수록 기하급수적으로 줄어서, 가중 평균이 점점 더 적은 sample에 의존하게 됩니다. Theorem 4는 이를 step이 하나 늘 때마다 두 배가 되는 분산으로 표현합니다. Dubins 실험에서는 완벽한 barrier를 쓴 controller도 sample 50개로는 K ≥ 7부터 crash하기 시작합니다. Barrier가 있으면 horizon을 짧게 유지하면서도 안전할 수 있습니다.

**Q. Shield-MPPI와 무엇이 다른가요?**
Shield-MPPI는 손으로 적은 h를 barrier로 쓰고 barrier 위반을 cost에 더합니다. 그 h는 위험한 state는 표시하지만 조향과 제동의 한계를 고려하지 않아서, 조건을 만족하는 것 자체가 불가능할 수 있습니다. NS-MPPI는 h를 학습한 policy value function으로 바꿔 입력 한계를 반영하고, resampling을 추가해 조건을 어긴 sample을 다시 활용합니다. 그리고 Shield-MPPI는 barrier 학습에 쓰는 rollout을 만드는 policy이기도 합니다.

**Q. 왜 최적의 안전 value function이 아니라 어떤 policy의 value function을 학습하나요?**
어떤 policy의 value function이든 이미 올바른 barrier이기 때문입니다(Theorem 2). 그리고 고정된 policy를 평가하는 일이 모든 제어 입력에 대해 최적화하는 일보다 훨씬 쉽다고 우리는 읽었습니다. Rollout과 회귀 loss만 있으면 됩니다. 대가는 보수성입니다. 보증된 안전 집합에는 이 특정 policy가 안전을 유지할 수 있는 state만 들어갑니다.

**Q. Sample을 다시 이으면 제어 추정값에 bias가 생기지 않나요?**
생기지 않습니다. Theorem 3은 다시 이은 sample의 분포가 안전 영역에서 뽑은 sample의 분포와 정확히 같다는 것을 보이고, 따라서 Monte Carlo 평균에는 bias가 없습니다. 남는 bias는 weight를 정규화하는 데서 오는 것이고 표준 MPPI에도 똑같이 있습니다. 한편 어떤 step에서 안전한 sample이 하나도 없으면 복사할 대상이 없습니다. 이때는 resampling을 건너뛰고 cost의 barrier penalty만 작동합니다. 이 경우를 위한 fallback controller는 논문에 없습니다.

**Q. 모델 오차가 있어도 barrier를 믿을 수 있나요?**
논문이 주는 것은 증명이 아니라 실험적 근거입니다. Barrier는 시뮬레이션에서 모은 state로 학습했고 실제 데이터로 따로 학습했다는 말이 없으므로, 같은 network를 실차에서 그대로 쓴 것으로 읽었습니다(우리의 해석). 실차에서 이 barrier는 적대적인 cost와 위험한 목표 속도에서도 차를 트랙 위에 유지했습니다. 반면 Gaussian 외란을 더한 시뮬레이션에서는 높은 목표 속도에서 crash rate가 0.2–0.4 정도까지 올라갑니다(그래프에서 읽은 값). 보호가 절대적이지 않다는 것은 분명합니다.

## 실전 관점

**주차 스택에서의 위치.** Path planner 아래, controller 수준의 방법입니다. 주차 스택에서는 tracking MPC가 있는 자리에 들어갑니다. TargetTree-RRT\* 같은 sampling-based 주차 planner가 준 reference를 MPPI 방식의 controller가 따라가고, barrier는 차가 복구할 수 없는 state로 들어가려 할 때를 알려 줍니다. Non-uniform horizon MPC(IEEE Access 2021)는 horizon 자체를 다루고, 이 논문은 horizon을 짧게 둔 채 그 너머까지 닿는 학습된 안전 검사를 더합니다. RBR은 learned sampling planner와 문제의식이 비슷합니다. 둘 다 균등 sample이나 Gaussian sample이 좁은 공간에서 낭비되기 때문에 나온 방법입니다. Learned sampling planner는 어디서 sampling할지를 학습하고, RBR은 학습 없이 뽑은 뒤에 sample을 고칩니다.

**실제 차에서 문제가 될 부분.**

- **Barrier는 트랙 하나만 압니다.** 입력이 트랙 좌표계로 표현한 차량 state입니다. 주차장은 매번 장애물 배치가 다르므로, barrier가 주변 지도(occupancy grid나 free space까지의 거리)를 입력으로 받아야 합니다. 논문은 이를 보여 주지 않습니다.
- **다른 차와 보행자.** 논문의 환경은 모두 정적입니다. "앞으로 나올 h의 최악값"을 예측하는 value function은 다른 agent의 움직임도 알아야 합니다.
- **저속, 좁은 공간.** 실험은 고속 레이싱이고 위험의 원인은 관성입니다. 주차 통로에서는 위험의 원인이 기하학입니다. Nonholonomic 차량이 막다른 곳으로 꺾어 들어간 상황이 대표적입니다. Barrier가 원리적으로는 이것도 표현할 수 있습니다("여기서는 어떤 기동으로도 빠져나갈 수 없다"). 하지만 전진만 하는 tracking policy의 rollout으로는 기어 변경을 배울 수 없습니다.
- **기둥 양쪽을 평균하는 문제.** Remark 4의 non-convex 경우가 주차장에서는 일상적인 경우입니다.

**일주일 안에 해 볼 실험.** RBR만 쓰는 것은 학습이 필요 없습니다. 시뮬레이션의 좁은 통로에서 MPPI path tracker를 돌리고, 단순한 충돌 검사를 0/1 constraint로 쓰고, step마다 다시 잇기를 추가합니다. 논문의 Figure 8과 Figure 9처럼 sample 수에 따른 collision rate와 ESS를 측정합니다. 190개로 하던 일을 40개로 할 수 있다면 차량에 실린 컴퓨터에서 바로 계산을 아낄 수 있습니다.

**논문 아이디어.** 지도를 조건으로 받는 주차용 barrier입니다. 무작위로 만든 많은 주차장에서 기존 planner와 tracker를 합친 policy의 value function을 학습하되 주변 occupancy grid를 입력으로 주고, 이를 controller의 terminal constraint로도, planner sample을 걸러 내는 검사로도 씁니다. "처음 보는 좁은 공간에서 nonholonomic 차량의 복구 가능성을 학습한 함수"는 이 논문이 시도하지 않은 주제입니다. 더 작은 두 번째 아이디어는 sampling 기반 planner의 steering function 안에 rollout resampling을 넣고 learned sampling과 함께 분석하는 것입니다.

## 용어 정리

- **Prediction horizon (K)**: MPC가 주기마다 시뮬레이션하는 미래 step의 수.
- **Recursive feasibility**: 지금 안전한 계획이 있으면 다음 step에도 반드시 안전한 계획이 존재한다는 성질.
- **Control-invariant set**: 그 안의 어느 state에서든 허용된 제어 중 하나로 계속 그 안에 머물 수 있는 state 집합.
- **Discrete-time control barrier function (DCBF)**: 위험한 state에서 양수이고, `B(다음) ≤ (1 − a) · B(지금)` 조건으로 시스템을 {B ≤ 0} 안에 유지하는 함수 B.
- **Policy value function**: 고정된 policy를 따를 때 한 state에서 출발해 도달하는 h의 최악값. Theorem 2에 따라 올바른 DCBF입니다.
- **DPNCBF**: 그 policy value function을 neural network로 근사한 것.
- **Resampling-Based Rollout (RBR)**: Rollout 도중 제약을 어긴 sample을 어기지 않은 sample의 복사본으로 교체하는 방법.
- **Effective sample size (ESS)**: 1 / Σ w². 가중치가 붙은 sample 묶음이 같은 weight의 sample 몇 개와 맞먹는지를 나타내는 값.
