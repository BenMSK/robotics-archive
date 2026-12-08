> **TL;DR** 과거에 잘 풀린 motion plan에서 뽑은 state로 conditional variational autoencoder (CVAE)를 학습합니다. 새 문제(출발, goal, 장애물)가 주어지면 CVAE가 해가 있을 법한 곳에 sample을 제안하고, PRM\*, FMT\*, RRT\* 같은 sampling 기반 planner가 이 sample과 uniform sample을 반반 섞어 씁니다. Uniform sampling과 비교하면 성공률과 cost가 약 10배 수준으로 좋아집니다. Sample의 절반은 여전히 uniform이므로 completeness와 asymptotic optimality도 유지됩니다.

> **고전인 이유:** "어디를 sampling할지 학습한다"는 생각을 누구나 쓸 수 있는 틀로 만들었습니다. Conditional 생성 모델이 sample을 제안하고, 나머지는 고전적인 planner가 맡고, uniform sample을 일정 비율 섞어 이론적 보장을 지킵니다. 이후의 learned sampling 연구는 대부분 이 틀에서 출발합니다.

| 한눈에 보기 | |
|---|---|
| **과제** | 같은 종류의 이전 문제들이 어땠는지를 바탕으로, sampling 기반 planner에게 sample을 어디에 놓을지 알려 줍니다 |
| **입력 → 출력** | 새 문제를 벡터 y(출발 state, goal 영역, 필요하면 occupancy grid)로 쓴 것과 Gaussian noise z → 좋은 해가 주로 지나가는 곳 근처의 sample state x |
| **핵심 아이디어** | 과거 해의 state로 CVAE를 학습합니다. 실행할 때는 decoder에서 sample λN개, uniform으로 (1 − λ)N개를 뽑아 planner에 그대로 넘깁니다. Planner는 바꾸지 않습니다 |
| **실험 환경** | 시뮬레이션. 2차원 기하학적 지도, 팔 두 개가 달린 12차원 우주선, 좁은 틈을 지나는 6차원 double integrator, 관절 8개짜리 팔, 무작위 미로, 함께 계획하는 로봇 세 대. 주요 곡선은 100회 평균입니다 |
| **대표 결과** | 성공률과 cost가 약 10배 수준으로 좋아집니다. 우주선 문제에서 uniform은 sample 10,000개 뒤에도 최적보다 60% 넘게 높고, learned는 거의 즉시 몇 % 이내입니다 |
| **코드** | 예제 코드와 network 구조가 github.com/StanfordASL/LearnedSamplingDistributions 에 있습니다 |

## 왜 이 논문인가

차가 주차장 통로에 서 있고, RRT\*는 100 ms 안에 주차 칸까지의 path를 찾아야 합니다. Uniform sampling은 sample을 주차장 전체에 뿌립니다. 기둥 뒤에도, 주차된 차 안에도, 지나갈 일이 없는 통로에도 떨어집니다. 정작 쓸모 있는 sample, 즉 차와 주차 칸 사이의 좁은 띠 안에 떨어지는 sample은 얼마 되지 않습니다.

사람은 그렇게 찾지 않습니다. 주차를 천 번쯤 해 본 운전자는 어디서 차를 바깥으로 빼고 어디서 꺾어 들어가야 하는지 대강 압니다. 이 논문은 planner의 탐색 능력은 그대로 두고 그런 기억을 더해 줍니다.

Learned committed trajectory distribution planner(IROS 2023) 같은 learned-sampling 주차 planner로 이어지는 흐름이 이 논문에서 시작됩니다. 그래서 이 논문이 정확히 무엇을 주장하고 무엇을 남겨 두었는지 알아 둘 만합니다. 이 글은 arXiv의 확장판을 기준으로 썼습니다. 확장판은 ICRA 2018 논문에 일반화 실험, 반복 재학습, multi-robot 실험을 추가한 버전입니다.

## 먼저 알아둘 것

- **Sampling-based motion planning (SBMP).** Planner는 빈 공간의 지도를 명시적으로 만들지 않습니다. State를 sample로 뽑고, collision checker가 충돌이 없다고 답한 가까운 sample끼리 연결한 다음, 그렇게 만든 그래프에서 path를 찾습니다. Uniform sample을 쓰면 두 가지가 보장됩니다. **Probabilistic completeness** (확률적 완전성)는 해가 있으면 sample이 충분할 때 해를 찾는다는 뜻이고, **asymptotic optimality** (점근적 최적성)는 cost가 최적값으로 수렴한다는 뜻입니다.
- **Batch planner인 PRM\*, FMT\*, BIT\*.** 이들은 sample N개를 한꺼번에 받습니다. PRM\*는 N에 따라 줄어드는 반경 r보다 가까운 sample 쌍을 모두 이은 뒤 그래프를 탐색합니다. FMT\*는 같은 sample 위에서 출발점부터 tree 하나를 바깥으로 키우는데, 늘 cost가 가장 낮은 경계 node부터 확장하므로 충돌 검사가 더 적게 듭니다. BIT\*는 batch를 차례로 추가하고, 해가 하나 나온 뒤로는 그 해를 개선할 수 있는 sample만 남깁니다. RRT\*는 sample을 하나씩 받는 점진적인 방식입니다.
- **State space와 workspace.** Workspace는 장애물이 놓인 2D 또는 3D 공간입니다. State space는 planner가 sampling하는 대상 전체이고, 위치뿐 아니라 속도, heading, 관절 각도까지 포함합니다. 따라서 state space에서 "좋은 영역"이란 위치만이 아니라, 예컨대 goal을 향하는 속도까지 뜻합니다.
- **Variational autoencoder (VAE).** Network 두 개로 이루어집니다. **Encoder**는 데이터 x를 작은 확률 벡터 z로 압축하고, 이 z를 **latent**라고 부릅니다. **Decoder**는 z에서 x를 복원합니다. 학습할 때는 latent가 표준 Gaussian N(0, I)을 닮도록 함께 유도합니다. 학습이 끝나면 encoder는 쓰지 않습니다. N(0, I)에서 z를 뽑아 decoder에 넣으면 학습 데이터와 닮은 새 x가 나옵니다.
- **Conditional VAE (CVAE).** VAE와 같지만 두 network가 조건 y도 함께 받습니다. 그래서 decoder는 **지금 주어진** y에 맞는 x를 만들어 냅니다. 이 논문에서는 planning 문제가 y입니다.
- **Double integrator.** 가속도를 제어 입력으로 받는 질점입니다. State가 위치와 속도이므로 3D double integrator의 state space는 6차원입니다.

## 문제

로봇은 대개 state space의 "작은" 부분에서만 움직입니다. 좁은 통로, 실현 가능한 속도 범위, 안전한 팔 자세가 그런 부분입니다. 논문의 표현을 빌리면 uniform sampling은 이런 곳을 "순전히 물량으로" 찾아냅니다. Sample을 편향시키려는 시도는 전에도 있었고, 논문은 이를 몇 갈래로 정리합니다.

| 갈래 | Sample을 놓는 방식 | 부족한 점 |
|---|---|---|
| Uniform | State space 전체에 고르게 | Sample 대부분이 쓸모 있는 영역 밖에 떨어집니다 |
| 휴리스틱 (Gaussian, bridge test, medial axis) | "장애물 근처에 더 많이" 같은, 사람이 설계한 규칙 | 전문가의 직관이 필요합니다. 설계할 때 염두에 둔 상황을 벗어나면, 특히 state에 속도가 들어가면 어떻게 동작할지 알기 어렵습니다 |
| Informed (Informed RRT\*, BIT\*) | 지금의 최선 path를 개선할 수 있는 sample만 남김 | 첫 해가 나오기 전에는 아무 도움이 되지 않습니다. 영역을 식으로 바로 쓸 수 있는 경우도 Euclidean cost를 쓰는 기하학적 문제뿐입니다. Dynamics가 있으면 rejection으로 걸러야 하는데, 고차원에서는 sample 대부분이 버려집니다 |
| Adaptive | 같은 문제 안에서 앞서 뽑은 sample을 보고 분포를 바꿈 | 문제마다 정보를 처음부터 다시 모아야 합니다 |
| 기존의 학습 방법 | 과거 해에 Gaussian mixture를 맞추거나, 격자로 나눈 workspace에서 reinforcement learning (강화학습)으로 학습 | 모델의 표현력이 제한적이거나, 격자화 때문에 규모를 키우기 어렵습니다 |

저자들이 원하는 sampler는 이렇습니다. **이전** 문제들에서 배우고, 첫 해가 나오기 **전부터** 도움이 되며, 속도를 포함한 state space 전체에서 동작하고, 문제에 관한 정보라면 무엇이든 입력으로 받을 수 있어야 합니다.

논문은 sampler가 배워야 할 구조를 두 가지로 나눕니다. **Internal factor**는 로봇 자체의 성질이고 어떤 문제에서든 같습니다. Dynamics가 그 예입니다. **External factor**는 문제에 딸린 것으로 장애물, 출발, goal입니다. Network는 첫 번째를 데이터만 보고 배우고, 두 번째는 조건으로 입력받습니다.

## 핵심 아이디어

조건부 분포 p(x | y)를 학습합니다. "이 planning 문제 y가 주어졌을 때, 최적에 가까운 해의 state x는 어디에 있는가?"를 나타내는 분포입니다. 그리고 planner가 쓰는 sample의 일부를 이 분포에서 뽑습니다.

- **x**는 좋은 trajectory 위의 state 하나입니다.
- **y**는 문제 자체입니다. 출발 state, goal 영역, 장애물(예를 들어 occupancy grid)이 들어갑니다.
- p(x | y)는 **CVAE**로 모델링합니다. 복잡하고 봉우리가 여럿인 고차원 분포를 표현할 수 있고, 어떤 형태의 조건 입력이든 받을 수 있기 때문입니다.

안전장치는 단순합니다. 전체 sample N개 가운데 비율 λ만큼만 CVAE에서 뽑고, 나머지 (1 − λ)N개는 uniform으로 뽑습니다. Uniform sample 집합에 sample을 더 얹는 것은 planner에 도움이 될 뿐 해가 되지 않습니다. 그래서 PRM\*, FMT\*, RRT\*의 기존 증명에서 n을 uniform sample의 수 (1 − λ)N으로 바꿔 읽기만 하면 증명이 그대로 성립합니다(논문의 Remark 1).

![Figure 1. 학습한 sample로 만든 double integrator의 FMT* tree. 빨간 원은 출발, 파란 원은 goal, 검은색은 장애물입니다. 점은 sample이고 굵은 초록 선이 해입니다. Sample이 해 주변에 빽빽하게 몰려 있으면서도, 나머지 영역에도 옅게 깔려 있는 점을 보십시오. (논문 그림)](fig1.jpg)

**비유.** 역에서 공항까지 가 달라는 말을 들은 신입 택시 기사는 시내의 모든 길을 따져 봅니다. 베테랑 기사는 "역에서 공항, 그런데 오늘 다리가 막혔다"는 말만 듣고도 평소에 잘 통하던 길 서너 개를 바로 떠올립니다. 이것이 learned sampler입니다. 경험을 오늘의 문제에 맞춰 꺼내 쓰는 것입니다. 그래도 베테랑은 오늘이 평소와 다를 수 있으니 가끔 지도 전체를 훑어봅니다. 이 훑어보기가 uniform sample의 몫입니다.

| 질문 | 이전 | 이 논문 |
|---|---|---|
| 편향의 근거 | 사람이 만든 규칙, 또는 지금 풀고 있는 문제 하나 | 앞서 푼 많은 문제의 해 |
| 도움이 되기 시작하는 시점 | 첫 해가 나온 뒤인 경우가 많음 | 첫 sample부터 |
| 활용할 수 있는 정보 | 주로 workspace의 기하 구조 | 모든 state(속도, 관절 각도)와 모든 조건 |
| 이론적 보장 | 방법마다 다름 | Uniform sample 덕분에 유지됨 |

## 작동 방식

두 단계로 나뉩니다. Offline 단계는 한 번만 수행합니다.

```flow
1. 시연 데이터 수집 | 성공한 motion plan에서 state를 모읍니다. 규모는 십만 개 수준입니다. 사람의 시연도 쓸 수 있습니다.
2. 조건 y 만들기 | Plan마다 출발 state, goal 영역, 그리고 가능하면 장애물의 occupancy grid를 묶습니다.
3. CVAE 학습 | Encoder와 decoder가 y가 주어졌을 때 state x를 복원하도록 학습하고, latent는 N(0, I)에 가까워지도록 유도합니다.
```

Online 단계는 새 planning 문제가 들어올 때마다 수행합니다.

```flow
4. 문제를 조건으로 변환 | 새 문제의 출발, goal, 장애물을 조건 y로 씁니다.
5. 학습된 sample 뽑기 | N(0, I)에서 latent z를 λN개 뽑고, 각각을 y와 함께 decoder에 넣어 state로 바꿉니다.
6. Uniform sample 뽑기 | State space 전체가 빠짐없이 덮이도록 uniform sample (1 − λ)N개를 더합니다.
7. Planning | Sample N개를 모두 PRM\*, FMT\*, RRT\* 같은 일반적인 planner에 넘깁니다.
```

![Figure 2. 왼쪽 (a) 학습: encoder가 state x와 조건 y를 받아 latent의 평균 μ와 공분산 Σ를 내놓습니다. Noise ε에 이 퍼짐을 곱하고 μ를 더한 값이 decoder를 거쳐 복원값 f(z, y)가 됩니다. 빨간 상자 두 개가 loss의 두 항입니다. 오른쪽 (b) sampling: decoder만 씁니다. 무작위 z와 조건 y를 넣으면 sample state가 나옵니다. (논문 그림)](fig2.jpg)

### 1단계: 시연 데이터 수집

**입력**은 관심 있는 종류의 문제를 많이 풀 수 있는 수단이고, **출력**은 state를 모은 표입니다.

논문은 데이터 출처로 세 가지를 듭니다. 성공한 motion plan, 로봇이 실제로 움직인 기록, 사람의 시연입니다. 그중 이전 planning 문제의 최적해나 최적에 가까운 해를 가장 권합니다. 좋은 path가 어디를 지나는지 가장 직접적으로 보여 주기 때문입니다. 저자들은 이런 해를 충분히 만들기 위해 GPU로 가속한 근사 planner(GMT\*, Group Marching Tree)에 uniform sample을 넣어 씁니다.

해 trajectory 하나에서 그 위의 state들을 가져옵니다. 학습 예시 하나는 state x 하나이고, 그 state가 나온 문제의 설명과 함께 저장합니다.

데이터는 얼마나 필요할까요? 방법을 설명하는 절에서는 "data point 십만 개 수준"이라고 하고, 끝부분의 실용적인 조언에서는 "motion plan 십만 개 수준"이라고 합니다. 두 문장은 서로 맞지 않고, 논문은 어느 쪽인지 정리하지 않습니다.

이 단계가 중요한 이유는 network가 데이터에 있는 것만 재현할 수 있기 때문입니다. 데이터가 테스트보다 쉬우면 어떻게 되는지는 아래의 일반화 실험이 보여 줍니다.

### 2단계: 조건 y 만들기

**입력**은 학습용 문제 각각이고, **출력**은 문제마다 하나씩 나오는 고정 길이 벡터 y입니다.

y는 "planning 문제를 유한 차원으로 표현한 것"입니다. 저자들은 아는 정보를 모두 넣으라고 권하고, 무엇보다 출발 state와 goal 영역을 넣으라고 합니다. 장애물은 0과 1로 이루어진 배열인 occupancy grid로 넣을 수 있습니다. 실험별로 실제로 넣은 것은 다음과 같습니다.

| 실험 | y에 들어가는 것 |
|---|---|
| 기하학적 지도 | 출발, goal 영역, 장애물 10개 |
| 우주선 | 출발, goal 영역, 잔해(debris)의 위치 (소행성은 목록에 없습니다) |
| Narrow passage | 출발, goal 영역, 벽의 occupancy grid |
| 미로 | 미로의 occupancy grid |

우주선 행이 흥미롭습니다. 조건에 장애물 정보가 적혀 있지 않은데도 network는 쓸모 있는 구조를 배웁니다. 출발과 goal을 잇는 타원 모양의 영역, 그리고 알맞은 속도입니다. 논문도 같은 점을 일반적으로 말합니다. 조건이 전혀 없어도 이 방법은 쓸모가 있고, 그때는 시스템의 dynamics가 선호하는 영역을 배운다는 것입니다.

### 3단계: CVAE 학습

**입력**은 (x, y) 쌍들이고, **출력**은 noise를 그럴듯한 state로 바꾸는 decoder f(z, y)입니다.

**모델.** 논문은 원하는 분포를 latent 변수 모델로 씁니다.

```
p(x | y) = ∫ p(x | z, y) · p(z | y) dz          (Equation 1)
```

말로 풀면 이렇습니다. 문제 y에 대한 state를 만들려면 먼저 숨은 변수 z를 뽑고, 그다음 z와 y가 주어졌을 때의 state를 뽑습니다. 적분은 x를 만들어 낼 수 있었던 모든 z에 대해 더한다는 뜻입니다. 두 가지 선택이 이 식을 구체적으로 만듭니다.

```
p(z | y)    = N(0, I)                            latent는 문제가 무엇이든 그냥 Gaussian noise
p(x | z, y) = N( f(z, y),  σ² · I )              state는 decoder 출력에 작은 noise를 더한 것
```

f는 decoder network이고 σ²은 작은 고정값입니다. 첫 줄은 강한 가정처럼 보이지만 그렇지 않습니다. Decoder는 비선형 함수이고, 비선형 함수는 단순한 Gaussian noise를 어떤 모양으로든 구부릴 수 있습니다. 장애물을 돌아가는 관 모양도 만들 수 있습니다.

z를 다이얼이라고 생각하면 쉽습니다. 문제 y를 고정해 두고 다이얼을 돌리면 출력이 좋은 state들이 모인 관을 따라, 또 관을 가로질러 움직입니다. z가 다르면 y가 같아도 다른 sample이 나옵니다.

**학습을 가능하게 하는 장치.** 위 적분은 계산할 수 없습니다. 그래서 둘째 network인 encoder q(z | x, y) = N(μ(x, y), Σ(x, y))가, 주어진 학습 state를 만들어 냈을 법한 z를 추측합니다. 그러면 최적화할 수 있는 log-likelihood의 하한이 나옵니다(Equation 2, evidence lower bound 또는 ELBO).

```
log p(x | y)  ≥  E_q[ log p(x | z, y) ]  −  KL( q(z | x, y)  ‖  p(z | y) )
```

말로 풀면, encoder가 낸 z에서 decoder가 x를 다시 만들어 낼 가능성을 높이되(첫째 항), encoder의 분포가 실행할 때 쓸 N(0, I)에서 멀어지지 않게 하라는 것입니다(둘째 항). 위의 Gaussian 선택을 넣으면 두 부분으로 이루어진 loss가 되고, Figure 2의 빨간 상자 두 개가 각각에 해당합니다.

```
loss = ‖ x − f(z, y) ‖²   +   β · KL( N(μ(x, y), Σ(x, y))  ‖  N(0, I) )
```

- **복원 오차** ‖x − f(z, y)‖². Decoder의 출력이 encoder에 넣었던 state와 같아야 한다는 항입니다. 분산이 고정된 Gaussian에 log를 취하면 제곱 오차가 됩니다.
- N(0, I)과의 **KL divergence**. Latent가 표준 Gaussian noise처럼 보이게 만듭니다. 실행할 때 decoder에 N(0, I) noise를 그대로 넣어도 되는 근거가 이 항입니다.
- **β**는 둘 사이의 가중치입니다. β가 작으면 복원 정확도를, 크면 latent의 분포를 더 중시합니다. 저자들은 "학습된 모델이 생성한 sample을 눈으로 확인해서" 문제마다 10⁻⁴에서 10⁻² 사이의 값을 골랐습니다.

부호에 대해 한 가지 적어 둡니다. 논문의 Equation 3은 ‖x − f(z, y)‖² − KL을 **최대화**한다고 인쇄되어 있습니다. 글자 그대로 읽으면 복원 오차를 키우라는 뜻이 됩니다. 우리는 이것을 위 loss의 오타로 읽었습니다. Figure 2와 본문의 설명은 위 loss와 일치합니다.

작은 숫자 예시입니다. 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 대각 Gaussian의 KL 항을 계산하는 식은 교과서에 나오는 것이고 논문에는 인쇄되어 있지 않습니다.

- 학습 state가 x = (2.0, 1.0)이고 decoder가 f = (2.1, 0.8)을 돌려줍니다. 복원 오차 = 0.1² + 0.2² = 0.05.
- Encoder가 낸 2차원 latent의 평균이 (0.5, −0.3), 분산이 (0.8, 1.2)입니다. KL = ½ · Σ(분산 + 평균² − 1 − ln 분산) = ½ · (0.273 + 0.108) ≈ 0.19.
- β = 10⁻²이면 loss = 0.05 + 0.0019입니다. β가 이만큼 작으면 복원 항이 loss를 좌우합니다. Network에는 주로 "데이터가 있는 바로 그 자리에 sample을 놓으라"고 요구하고, "latent를 가지런히 하라"는 요구는 가볍게만 합니다.

**Reparameterization trick.** 무작위로 뽑는 연산은 미분할 수 없습니다. 그래서 z를 encoder의 출력과 독립적인 noise ε의 결정적인 함수로 씁니다.

```
z = μ(x, y) + A · ε        ε ~ N(0, I),   A · Aᵀ = Σ(x, y)
```

말로 풀면, 표준 noise를 뽑아 encoder가 정한 퍼짐만큼 늘이고 encoder가 정한 평균만큼 옮깁니다. 그러면 gradient가 μ와 A를 거쳐 흐를 수 있습니다. Figure 2a에서 ε, ∗, +로 이어지는 경로가 이것입니다.

**설정.** CVAE는 TensorFlow로 구현했고 표준적인 stochastic gradient 방법으로 학습합니다. 학습에는 "몇 분 정도"가 걸립니다. 논문에는 layer 크기, latent 차원, learning rate, batch 크기가 없습니다. 구조는 공개한 코드를 보라고 안내합니다.

### 4단계: 문제를 조건으로 변환

**입력**은 새 문제(빈 공간, 출발, goal)이고, **출력**은 2단계와 똑같은 방식으로 만든 조건 벡터 y입니다.

이 단계에서 하는 일은 그뿐입니다. 다만 sampler가 무엇에 반응할 수 있는지가 여기서 정해집니다. 출발과 goal만 조건으로 받는 network는 장애물이 움직여도 sample을 옮기지 못합니다. Occupancy grid를 조건으로 받는 network는 옮길 수 있고, 아래의 Figure 7이 이를 보여 줍니다.

### 5단계: 학습된 sample 뽑기

**입력**은 y와 학습된 decoder이고, **출력**은 state λN개입니다.

```
i = 1 … λN 에 대해:    z_i ~ N(0, I),    x_i = f(z_i, y)
```

Decoder만 실행합니다(Figure 2b). Encoder는 학습을 돕는 장치였고 이제는 필요하지 않습니다. Sample 수천 개를 생성하는 데 몇 ms가 걸리고, 이 시간은 논문에 보고된 모든 planning 시간에 포함되어 있습니다. 논문의 개요는 "free sample λN개"를 만들라고 적습니다. 그래서 uniform sampler와 마찬가지로 장애물 안에 떨어진 sample은 버린다고 읽었습니다.

나오는 것은 단순히 "직선 근처의 위치"가 아닙니다. Figure 5는 12차원 우주선 문제에서 출발 state 두 가지에 대해 학습된 분포를 보여 줍니다.

![Figure 5의 (a)와 (b). 우주선 문제에서 학습된 sample. 출발 state 두 개(보라색과 빨간색의 빈 원)와 goal 하나(파란 원)에 대한 결과입니다. 왼쪽 (a)는 위치 x와 y입니다. Sample이 출발에서 goal까지 타원처럼 생긴 띠를 이루고, 초기 속도(화살표) 방향으로 치우쳐 있습니다. 오른쪽 (b)는 위치 x와 속도 ẋ입니다. 보라색 sample은 양의 순항 속도로 빠르게 올라가 그 속도를 유지하다가 goal 근처에서 떨어집니다. 어느 sample에서 출발하든 goal 쪽으로 "흘러가게" 되어 있습니다. 빨간 출발점은 goal에 가까워서 속도가 모든 방향으로 퍼집니다. (논문 그림)](fig9.jpg)

논문은 왼쪽 그림이 BIT\*가 탐색을 마친 뒤 도달하는 sample 분포와 닮았다고 적습니다. 여기서는 해가 하나도 나오기 전에 그 분포를 쓸 수 있습니다. 오른쪽 그림은 기하학적 휴리스틱으로는 얻을 수 없는 것입니다. 어느 위치에 어떤 **속도**가 어울리는지를 network가 배웠습니다. 팔 관절의 경우(이 글에는 싣지 않았습니다) sample이 몇 개의 고정된 각도로 모입니다. 팔을 움직이면 cost가 들고 장애물을 피하는 데는 거의 도움이 되지 않기 때문입니다.

### 6단계: Uniform sample 뽑기

**입력**은 없고 **출력**은 uniform state (1 − λ)N개입니다.

이론을 지켜 주는 단계입니다. Remark 1의 논증은 짧습니다.

```
Uniform sample n개일 때 PRM*, FMT*, RRT*의 보장
    →  uniform sample n = (1 − λ)·N개에 sample λ·N개를 더 얹어도 그대로 성립
```

말로 풀면, 증명에는 uniform sample이 공간을 점점 더 촘촘하게 덮는다는 사실이 필요합니다. 어디에 놓이든 추가 sample이 그 사실을 망가뜨릴 수는 없습니다. 논문은 같은 사실을 두 가지 형태로 인용합니다. Sample을 더하면 해가 좋아질 뿐이고, sample을 더하면 **dispersion**(sample 사이에 들어가는 가장 큰 빈 공의 반지름)이 줄어들 뿐이라는 것입니다. Dispersion은 증명의 바탕이 되는 양입니다.

실용적인 안전장치이기도 합니다. Learned sampler는 아주 적은 sample로 해를 찾는 경우가 많습니다. 하지만 해가 있는 영역을 제대로 잡아내지 못했다면 학습된 sample을 더 뽑아도 소용이 없습니다. 논문의 표현으로는 sample이 늘어도 "그 영역을 계속 놓칩니다". 이 빈 곳을 uniform sample이 채웁니다.

기본값은 **λ = 0.5**이고, 결과 절의 실험에서 정한 값입니다.

### 7단계: Planning

**입력**은 sample N개이고 **출력**은 path입니다.

Planner는 손대지 않습니다. Planner는 각 sample을 반경 r_n 안의 이웃과 연결하고, 그 연결이 충돌하는지 검사합니다. 여기서 부작용 하나가 설명됩니다. Sample 여러 개가 작은 영역에 몰려 있으면 sample마다 r_n 안에 이웃이 훨씬 많고, 이웃 하나하나가 검사해야 할 연결입니다. Sample이 몰리면 path 품질에는 좋고 sample당 시간에는 나쁩니다.

저자들은 학습된 sample의 대표적인 실패도 밝힙니다. "모서리를 가로질러" 실행 불가능한 trajectory가 나오는 경우입니다. 이 단계의 collision checker가 그런 연결을 걸러 냅니다. 저자들은 전체 설계를 "학습으로 문제를 풀어 보되, 생길 수 있는 오류는 이론적으로 검증된 알고리즘으로 처리한다"고 설명합니다.

### 확장판에 추가된 두 가지

- **서로 의존하는 sample 집합.** CVAE가 state 하나가 아니라 같은 trajectory 위의 state 세 개 이상을 한꺼번에 출력합니다. 그러면 한 번에 뽑은 sample들이 한곳에 뭉치지 않고 path를 따라 퍼집니다(Figure 11). Network가 sample이 **어디에** 있어야 하는지뿐 아니라 몇 개의 sample을 어떤 간격으로 놓을지도 배운 것입니다.
- **반복 재학습.** 좋은 학습용 plan을 얻기가 비쌀 때 쓰는 방법입니다. 첫 CVAE를 학습하고, 그 CVAE로 planning해서 더 좋은 plan을 얻은 뒤, 그 plan으로 다시 학습합니다.

![Figure 11. 서로 의존하는 sample. 위 (a–c): 문제 세 개. 한 번 뽑을 때마다 빨강, 검정, 파랑 sample이 하나씩 나오고, 세 색이 출발(빨간 원)과 goal(파란 원) 사이 path의 서로 다른 구간에 자리 잡습니다. 아래: sample 수에 따른 성공률. 옅은 색 곡선이 multi-sample 버전이고, 같은 색의 single-sample 곡선보다 위에서 시작합니다. (논문 그림)](fig6.jpg)

## 예시로 따라가기

**1부. 반반 섞으면 어떤 일이 생기는가.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 주차 planner가 sample을 N = 400개 쓸 수 있다고 합시다. 주차장의 빈 공간은 600 m²이고, 마지막 기동에 쓸모 있는 띠 모양 영역은 그 8분의 1인 75 m²입니다.

| Sampler | 띠 안의 sample | 그 밖의 sample |
|---|---|---|
| Uniform 400개 | 400 × 1/8 = 50 | 350 |
| λ = 0.5, CVAE가 정확함 (CVAE sample의 90%가 띠 안) | 25 + 180 = 205 | 195 |
| λ = 0.5, CVAE가 띠를 완전히 놓침 | 25 + 0 = 25 | 375 |
| λ = 1.0, CVAE가 띠를 완전히 놓침 | 0 | 400 |

CVAE가 맞으면 띠 안의 sample 밀도가 uniform sampling의 4배가 됩니다. CVAE가 틀려도 uniform sample의 절반은 남아 있으므로, sample을 2배로 늘리면 uniform sampling만 썼을 때와 같아집니다. 반면 λ = 1인데 CVAE가 틀리면 sample을 아무리 늘려도 소용이 없습니다. Uniform sample을 섞어야 하는 이유는 이것으로 충분합니다. 이론적 보장을 400개가 아니라 (1 − λ)N = 200개 기준으로 말하는 이유도 여기에 있습니다.

**2부. 논문의 narrow-passage 문제.** 3D double integrator(state 6차원)가 좁은 틈 세 개가 뚫린 벽으로 나뉜 방을 지나가야 합니다. 출발, goal, 틈의 위치는 문제마다 무작위로 정합니다.

![Figure 7. Narrow-passage 문제 세 개. 파란 띠는 벽이고, occupancy grid 형태로 조건 입력에 들어갑니다. 빨간 원은 출발, 파란 원은 goal, 빨간 점 구름은 CVAE에서 뽑은 sample입니다. 틈의 위치가 문제마다 다른데도 점 구름은 매번 벽의 틈을 따라 휘어집니다. (논문 그림)](fig4.jpg)

| 단계 | 일어나는 일 |
|---|---|
| 4. 조건 만들기 | 출발 state, goal 영역, 벽의 occupancy grid를 y에 담습니다. |
| 5. Decoding | N(0, I)에서 뽑은 latent z를 y와 함께 decoder에 넣습니다. 위치 성분은 출발에서 goal까지 틈을 통과하는 띠 모양이 됩니다(Figure 7). 속도 성분은 출발에서 goal 쪽으로 움직이는 방향에 몰립니다. |
| 6. 섞기 | Sample의 절반(λ = 0.5)은 CVAE에서, 절반은 uniform으로 뽑습니다. |
| 7. Planning | GPU로 구현한 PRM\*가 sample을 연결하고 path를 찾습니다. |
| 결과 | Sample 약 320개에서 성공률이 0.9 근처입니다. Uniform sampling은 같은 지점에서 약 0.03이고, 0.9에 도달하려면 약 1,250개가 필요합니다(Figure 8에서 읽은 값). |

![Figure 8. Narrow-passage 문제의 결과이고 100회 평균입니다. 왼쪽 위: sample 수에 따른 성공률. 오른쪽 위와 아래: sample 수와 시간에 따른 normalized cost. 빨강과 파랑은 λ = 0.9와 λ = 0.5, 초록은 uniform입니다. 학습된 sample을 쓴 곡선은 처음부터 cost 1 근처이고, uniform은 sample 2,500개에서도 1.5 안팎입니다. (논문 그림)](fig3.jpg)

같은 그래프를 표로 옮기면 다음과 같습니다(Figure 8에서 읽은 값, λ = 0.5).

| Sample 수 | 성공률, uniform | 성공률, learned | Cost, uniform | Cost, learned |
|---|---|---|---|---|
| 약 320 | 약 0.03 | 약 0.9 | 그래프에 없음 | 약 1.05 |
| 약 640 | 약 0.5 | 약 0.93 | 약 2.5 | 약 1.05 |
| 약 1,250 | 약 0.93 | 약 0.98 | 약 1.8 | 약 1.05 |
| 2,500 | 약 0.98 | 약 1.0 | 약 1.5 | 약 1.0 |

서로 다른 두 가지 일이 일어나고 있습니다. Sample 천 개쯤까지는 uniform sampling이 찾지 못하는 path를 learned sampler가 **찾아냅니다**. 그 뒤로는 둘 다 path를 찾지만 uniform의 path가 여전히 50% 더 깁니다.

## 결과

실험은 모두 시뮬레이션이고 3.4 GHz CPU와 GeForce GTX 1080 Ti에서 실행했습니다. 기하학적 문제의 비교에는 MATLAB으로 구현한 FMT\*와 BIT\*를, 나머지 수렴 그래프에는 CUDA C로 작성한 GPU 버전 PRM\*를 썼습니다. 주요 수렴 곡선은 100회 실행의 평균입니다. **성공률**은 주어진 sample 수로 풀린 문제의 비율입니다. **Normalized cost**는 가장 좋은 값이 1이 되도록 맞춘 path cost입니다. 논문은 정규화 방법을 따로 설명하지 않으며, 우리는 1을 찾은 cost 중 가장 좋은 값으로 읽었습니다.

**논문 본문에 적힌 결과**

| 문제 | State space | 논문이 보고한 결과 |
|---|---|---|
| 기하학적 문제, 정육면체 장애물 10개 | Dynamics 없음 | FMT\*에서 learned sampler는 거의 즉시 최선 cost의 5% 이내에 들어옵니다. BIT\*에서는 격차가 더 작습니다 |
| 3-DoF 팔 두 개가 달린 우주선 | 12차원 | 해를 찾는 능력이 약 10배 좋습니다. Uniform은 sample 10,000개 뒤에도 최적보다 60% 넘게 높고, learned는 거의 즉시 몇 % 이내입니다 |
| Narrow passage | 6차원 | 같은 성공률에 필요한 sample이 약 10분의 1입니다 |
| Kinematic chain | 관절 8개 | Learned sampling의 약 25 ms 시점 성능이 uniform sampling의 300 ms 시점 성능보다 좋습니다 |
| 함께 계획하는 로봇 세 대 | Single integrator 3대의 joint space | Uniform은 sample 5,000개 뒤에도 normalized cost가 1.5를 넘습니다 |

**다른 non-uniform sampler와의 비교(기하학적 문제).** Non-uniform baseline이 있는 실험은 이것 하나뿐입니다. "Hybrid"는 Hsu 등(2005)의 sampler로, uniform sample, Gaussian sample, bridge-test sample을 섞어 좁은 통로와 장애물 주변에 sample이 더 많이 가게 합니다.

![Figure 3의 (a)–(c). 기하학적 문제 하나를 FMT*로 풀되 sample 집합을 세 가지로 바꾼 결과. 검은색은 장애물입니다. 점은 sample이고 cost-to-come에 따라 색을 입혔습니다(출발 근처는 파랑, 멀수록 빨강). Tree가 닿지 못한 sample은 초록입니다. 굵은 초록 선이 해입니다. 왼쪽은 uniform, 가운데는 hybrid, 오른쪽은 learned입니다. Learned에서는 출발과 goal 사이의 통로를 따라 sample이 눈에 띄게 빽빽합니다. (논문 그림)](fig7.jpg)

![Figure 3의 (d)와 (e). 기하학적 문제의 수렴 결과. 100회 평균, λ = 0.5이고 음영은 표준편차입니다. 왼쪽 열은 FMT*, 오른쪽 열은 BIT*입니다. 위는 시간에 따른 normalized cost, 아래는 성공률입니다. FMT*에서 learned 곡선(파랑)은 1.07 근처에서 시작하고 uniform(초록)과 hybrid(빨강)는 1.3 근처에서 시작합니다. BIT*에서는 uniform과 learned가 비슷하고 hybrid는 늦게 시작합니다. (논문 그림)](fig8.jpg)

- FMT\*에서는 세 sampler가 해를 찾는 빈도가 거의 같습니다. 차이는 cost에 있습니다. Learned sampler는 처음 몇 ms부터 최종 cost 근처이고, 나머지 둘은 거기까지 약 0.06 s가 걸립니다(그래프에서 읽은 값).
- BIT\*에서는 격차가 거의 사라집니다. 우리의 해석은 이렇습니다. BIT\*는 해가 나온 뒤에는 이미 sample을 집중시키므로, 단순한 기하학적 문제에서는 학습이 더 보탤 것이 적습니다.
- Hybrid BIT\*가 늦게 시작하는 것은, 저자들의 말로는 rejection으로 sample을 만드는 데 걸리는 시간 때문일 뿐입니다.

**얼마나 학습된 sample을 쓸 것인가: 비율 λ** (우주선 문제).

![Figure 10. 우주선 문제에서 학습된 sample의 비율 λ를 0%(uniform, 초록)부터 100%(주황)까지 바꾼 결과. 위: 성공률. 가운데: normalized cost. 아래: planning 시간. Uniform은 sample 약 2,500개까지 한 문제도 풀지 못합니다. 아래 그래프에서는 50%를 넘는 곡선들이 훨씬 가파르게 올라갑니다. (논문 그림)](fig5.jpg)

Sample 5,000개일 때의 planning 시간입니다(Figure 10의 아래 그래프에서 읽은 값).

| λ | Planning 시간 |
|---|---|
| 0% (uniform), 10%, 25% | 약 0.6–0.65 s |
| 50% | 약 0.8 s |
| 75% | 약 1.1 s |
| 90% | 약 1.35 s |
| 100% | 약 1.5 s |

**일반화** (무작위 미로, occupancy grid를 조건으로 받는 double integrator. Figure 13에 인쇄된 값). 미로는 11 × 11 격자에 그린 뒤 바깥쪽 한 줄을 버려서 만듭니다. 복잡도는 벽 조각의 수와 길이로 정하고, 낮음은 (2, 2), 중간은 (4, 2), 높음은 (6, 4)입니다. 학습용 미로와 테스트용 미로는 항상 다릅니다.

![Figure 12. 복잡도별 미로 하나씩. 출발(빨강, 왼쪽 아래)과 goal(파랑, 오른쪽 위)은 같습니다. 분홍색 칸이 벽입니다. 왼쪽부터 낮음, 중간, 높음입니다. 복잡도가 낮은 미로는 벽이 적어서 최선 path가 직선에 가깝습니다. 이런 미로로만 학습한 sampler가 벽을 무시하도록 배우는 이유입니다. (논문 그림)](fig10.jpg)

Sample 500개에서의 성공률은 다음과 같습니다.

| CVAE의 학습 데이터 | 테스트: 낮은 복잡도 | 테스트: 중간 | 테스트: 높은 복잡도 |
|---|---|---|---|
| 없음 (uniform) | 0.53 | 0.26 | 0.07 |
| 낮은 복잡도 | 1 | 0.8 | 0.48 |
| 중간 복잡도 | 0.99 | 0.93 | 0.75 |
| 높은 복잡도 | 0.93 | 0.87 | 0.8 |
| 세 가지를 섞음 | 0.99 | 0.82 | 0.64 |

Sample 4,000개에서의 cost를 uniform sampling의 cost로 나눈 값입니다(낮을수록 좋습니다).

| CVAE의 학습 데이터 | 테스트: 낮은 복잡도 | 테스트: 중간 | 테스트: 높은 복잡도 |
|---|---|---|---|
| 없음 (uniform) | 1 | 1 | 1 |
| 낮은 복잡도 | 0.81 | 0.85 | 0.94 |
| 중간 복잡도 | 0.84 | 0.86 | 0.88 |
| 높은 복잡도 | 0.92 | 0.90 | 0.88 |
| 세 가지를 섞음 | 0.81 | 0.85 | 0.87 |

**나머지 실험.**

- **우주선, 시간 기준**(Figure 6, 그래프에서 읽은 값). Uniform은 처음 0.15 s쯤까지 한 문제도 풀지 못하고 2 s에서도 cost가 약 1.6입니다. 학습된 sample을 쓴 두 설정은 처음 수백분의 1초 안에 문제의 절반 이상을 풀고 cost는 1.1 근처입니다.
- **Kinematic chain**(Figure 9, 그래프에서 읽은 값). Sample 약 300개에서 성공률은 learned가 약 0.85, uniform이 약 0.6입니다. Uniform의 cost는 0.3 s 동안 약 2.3에서 약 1.4로 내려가고, learned는 약 1.5에서 약 1.07로 내려갑니다.
- **서로 의존하는 sample.** Sample 100개, λ = 0.9에서 성공률이 82%에서 93%로 올라갑니다.
- **로봇 세 대, 반복 재학습**(Figure 14, 15). 이 문제에서는 uniform sampling으로 만든 plan이 학습 데이터로 쓰기에 품질이 낮습니다. 좋은 joint plan에는 위치가 맞는 sample뿐 아니라 로봇들 사이에 시점이 맞는 sample이 필요하기 때문입니다. 이전 CVAE로 만든 plan으로 다시 학습하면 분포가 더 뚜렷해지고, 저자들은 이 방법이 sample complexity를 "크게 개선했다"고 적습니다. Figure 15에서 읽으면 sample 5,000개에서 cost는 learned가 약 1.15, uniform이 약 1.57이고, 성공률은 약 0.97 대 약 0.9입니다.
- **사람의 운전으로 학습한 차량 두 대의 차선 변경**(state 22개). 학습된 분포를 그림으로만 보여 줍니다. 한계 절을 참고하십시오.

숫자를 읽는 법은 다음과 같습니다.

- **Uniform sampling이 가장 고전하는 곳에서 이득이 가장 큽니다.** 단순한 기하학적 문제에서는 어떤 방법이든 path를 찾고, learned sampler는 더 좋은 path를 더 빨리 찾을 뿐입니다. 12차원 문제나 좁은 틈 뒤에서는 uniform sampling이 sample 수천 개를 쓰고 나서야 문제를 풀기 시작합니다.
- **λ = 0.5는 세 가지 효과 사이의 절충입니다.** Cost만 보면 λ가 25% 이상이기만 하면 모두 비슷하게 좋습니다. 성공률을 보면 75% 이상에서는 학습된 분포가 중요한 영역을 놓친 몇몇 문제를 끝까지 풀지 못합니다. 실행 시간은 50%를 넘으면 빠르게 늘어납니다. Sample이 서로 가까이 몰려서 sample마다 확인해야 할 이웃이 훨씬 많아지기 때문입니다. Sample 5,000개에서 100% learned는 uniform보다 약 2.5배 오래 걸립니다.
- **학습 데이터가 테스트 문제와 비슷해야 합니다.** 성공률 표에서는 모든 열에서 테스트와 같은 복잡도로 학습한 경우가 가장 좋습니다. 가장 나쁜 조합은 쉬운 미로로 학습하고 어려운 미로에서 테스트한 경우(0.48)입니다. 쉬운 미로에서는 최적 path가 거의 직선이어서 CVAE가 장애물에 주목하는 법을 배우지 못합니다. 그래도 학습한 sampler는 어떤 조합에서든 uniform보다 낫습니다.
- **모든 복잡도를 섞는다고 다 해결되지는 않습니다.** "세 가지를 섞음"은 cost 표의 모든 열에서 가장 좋거나 공동으로 가장 좋습니다. 하지만 어려운 미로에서의 성공률(0.64)은 어려운 미로로만 학습했을 때(0.8)보다 분명히 낮습니다. 논문은 이 점을 언급하지 않습니다. 두 표를 보고 우리가 관찰한 것입니다.
- **서로 의존하는 sample은 sample이 적을 때 효과가 있습니다.** 저자들은 이를 dispersion이 낮은 sample 집합이 주로 더 적은 sample로 해를 찾는 데 도움이 된다는 이전 연구와 연결합니다.
- **Sample 수와 시간을 모두 보고합니다.** Sample 생성 시간이 측정 시간에 들어 있으므로, 시간 그래프는 online 비용을 공정하게 비교한 것입니다. 학습 시간은 들어 있지 않습니다.

## 한계

- **시뮬레이션뿐이고**, 실제 steering 함수를 쓰는 차량형 시스템은 없습니다. 사람의 운전 데이터로 학습한 차량 두 대의 차선 변경 문제(state 22개)는 분포를 그림으로만 보여 줍니다. Planning에 필요한 boundary value problem solver가 없었기 때문입니다.
- **지도를 조건으로 넣는 방식은 아직 규모를 키우기 어렵습니다.** 저자들도 인정하는 부분입니다. Occupancy grid는 해상도와 차원에 따라 커지고, 실험은 작은 평면 workspace에서만 했습니다.
- **Learned sampler는 틀리면서도 확신에 차 있을 수 있습니다.** 모서리를 가로지르거나 영역을 통째로 놓칩니다. 이 방법은 그런 상황을 감지하지 못하고, uniform sample이 복구해 주기를 기대합니다.
- **이론적 보장에는 대가가 따릅니다.** 보장은 uniform sample (1 − λ)N개를 기준으로 성립합니다. 최악의 경우 sample N개의 비용을 치르고 그 절반만큼의 보장을 받는 셈입니다.
- **손으로 맞추는 값이 있습니다.** β는 눈으로 보고 고르고, λ는 planning 내내 고정입니다. 저자들은 처음에는 학습된 sample 위주로 뽑다가 점차 uniform 쪽으로 옮기는 방법을 제안하지만 실험하지는 않았습니다.
- **실험에 쓴 planner는 batch 방식뿐입니다** (FMT\*, BIT\*, PRM\*). RRT\*는 함께 쓸 수 있다고 언급만 하고 평가하지 않았습니다.
- **다른 biased sampler와의 비교가 하나뿐이고**, 그것도 가장 쉬운 문제에서 했습니다. 더 어려운 문제들은 uniform sampling하고만 비교합니다.
- **같은 종류의 문제에서 얻은 좋은 데이터가 많이 필요합니다.** 학습 데이터가 테스트보다 쉬울 때 어떤 일이 생기는지는 일반화 표가 보여 줍니다.
- **재현에 필요한 세부 사항이 논문 밖에 있습니다.** Network 크기, latent 차원, 학습 설정은 코드에만 있고, 학습 데이터의 양은 서로 맞지 않는 두 가지 방식으로 적혀 있습니다.

## 궁금할 만한 질문

**Q. 왜 CVAE인가요? 과거 해에 Gaussian mixture를 맞추거나 과거 path를 저장해 두면 안 되나요?**
논문은 두 방법을 모두 선행 연구로 인용합니다. Gaussian mixture는 모양이 단순하게 정해져 있고, 저자들의 표현으로는 "제한적이고 일반화가 덜 될 수 있습니다". Path를 저장해 두는 방식은 새 문제마다 옛 path를 꺼내 고쳐 써야 합니다. CVAE는 문제 설명 전체를 입력으로 받아, state space 전체에서 그 문제에 맞는 모양의 분포를 만듭니다. 다만 논문은 두 대안 어느 쪽도 baseline으로 돌리지 않았으므로, 이것은 측정 결과가 아니라 논증입니다.

**Q. Network가 해의 위치를 안다면 path를 직접 출력하게 하면 되지 않나요?**
Network가 가끔, 그것도 문제가 되는 방식으로 틀리기 때문입니다. 저자들은 학습이 "어떤 문제는 거의 다 풀어낼 수 있다"고 하면서도, 학습된 분포가 모서리를 가로질러 실행 불가능한 trajectory를 만든다고 적습니다. 출력을 sample로만 쓰면 network와 로봇 사이에 collision checker와 optimal planner가 놓입니다. 틀린 sample의 대가는 충돌이 아니라 충돌 검사 몇 번의 낭비입니다.

**Q. 기본값이 왜 90%가 아니라 50%인가요?**
우주선 문제에서 세 가지를 측정한 결과입니다. Cost는 25% 이상이면 모두 같습니다. Sample이 많을 때의 성공률은 75% 이상에서 조금 나쁩니다. Network가 놓친 영역에 해가 있는 문제가 몇 개 있고, 그 영역을 덮기에는 uniform sample이 너무 적기 때문입니다. 실행 시간은 50%를 넘으면 빠르게 늘어납니다. 몰려 있는 sample은 sample마다 이웃이 훨씬 많기 때문입니다. 세 가지 모두에서 좋은 성능을 내는 가장 큰 비율이 50%입니다.

**Q. 편향을 넣어도 completeness와 optimality 보장이 정말 유지되나요?**
논문이 말하는 형태로는 유지됩니다. 원래 정리의 n을 uniform sample의 수 (1 − λ)N으로 바꾸면 됩니다. 학습된 sample은 해가 될 수 없는 덤으로 취급합니다. 포기하는 것은 상수배입니다. λ = 0.5라면 최악의 경우 sample이 절반인 uniform planner처럼 동작합니다. 논문은 이를 새 증명이 아니라, 이전 논문들의 증명을 가리키는 remark 하나로 제시합니다.

**Q. Informed RRT\*나 BIT\*와는 무엇이 다른가요?**
그 방법들은 첫 해를 찾은 **뒤에**, 그 해의 cost를 써서 sampling 영역을 줄입니다. 영역을 식으로 쓸 수 있는 것도 Euclidean cost를 쓰는 기하학적 문제뿐입니다. Learned sampler는 첫 sample부터 집중하고 속도와 관절 각도에도 쓸 수 있습니다. 둘은 경쟁 관계가 아닙니다. Figure 3에서는 학습된 sample 위에서 BIT\*를 실행합니다.

**Q. 테스트 지도가 학습 지도와 다르게 생겼으면 어떻게 되나요?**
미로 실험에서 학습한 sampler는 모두 uniform보다 나았지만, 그 차이는 불일치 정도에 따라 달라집니다. 쉬운 미로로 학습하고 어려운 미로에서 테스트하면 sample 500개에서의 성공률이 0.48이고, 어려운 미로로 학습하면 0.8입니다. 그런 경우에도 planner가 complete하도록 지켜 주는 것이 uniform sample입니다. 다만 빠르게 만들어 주지는 않습니다.

**Q. 재현하려면 무엇이 필요한가요?**
풀려는 문제의 무작위 사례를 많이 풀 수 있는 planner(저자들은 GPU에서 plan을 생성합니다), 십만 개 수준의 학습 state, 아무 deep learning framework로 만든 CVAE, sample을 보면서 10⁻⁴에서 10⁻² 사이에서 맞춘 β, 그리고 몇 분의 학습 시간입니다. Network 구조는 논문이 아니라 공개된 코드에 있습니다.

## 실전 관점

**주차 스택에서의 위치.** Learned trajectory distribution 기반 주차 planner의 직계 조상입니다. Network가 좋은 trajectory가 있을 곳을 알려 주고, sampling 기반 planner가 그곳에서 sampling합니다. Biased Target-tree\* with RRT\*(IV 2023)의 biased sampling을 학습으로 옮긴 형태라고도 볼 수 있습니다. 가져갈 만한 부분은 역할 분담입니다. 최종 판단은 planner와 collision checker가 하므로 network는 틀려도 괜찮습니다.

**실제 차에서 문제가 될 부분.**

- **State와 steering.** 이 논문의 sample은 직선이나 double integrator steering으로 연결됩니다. 주차에서 x는 pose (x, y, θ)입니다. Heading은 한 바퀴 돌면 제자리로 오는 값이므로 (cos θ, sin θ)로 넣어야 합니다. Sample끼리는 target-tree 주차 planner처럼 continuous-curvature나 Reeds–Shepp steering으로 이어야 합니다. 위치가 맞아도 heading이 틀린 pose는 쓸모없는 sample입니다.
- **지도 조건.** 주차장 전체의 occupancy grid는 논문이 실험한 규모(미로가 9 × 9칸)를 훨씬 넘습니다. 차와 주차 칸 주변만 담은 local grid가 더 현실적입니다.
- **뭉친 sample은 시간을 잡아먹습니다.** 논문의 λ 실험에서도 sample이 조밀해지면 실행 시간이 늘어납니다. 차량의 onboard computer에서는 해를 찾기까지의 sample 수가 아니라 planning 시간을 재야 합니다.
- **Network는 좁은 공간에서 틀립니다.** 기둥 옆에서 "모서리를 가로지르는" 것이 바로 논문이 보고한 실패입니다.
- **점진적인 planner.** 논문은 sample N개를 미리 한꺼번에 뽑습니다. Anytime RRT\*에서는 새 sample을 뽑을 때마다 확률 λ로 CVAE에서, 나머지는 uniform으로 뽑는 것이 자연스러운 대응입니다(우리의 해석이고, 논문은 이를 실험하지 않았습니다).

**일주일 안에 해 볼 실험.** 시뮬레이션 주차 장면에서 Target-tree 주차 planner가 찾은 해의 pose로 CVAE를 학습합니다. 조건은 local occupancy grid와 출발 pose, 주차 칸 pose입니다. λ를 0.25, 0.5, 0.75, 0.9로 바꿔 가며 첫 해까지 걸린 시간, 최종 cost, 실패 횟수를 uniform sampling, biased target-tree sampler와 비교합니다. 그다음 논문의 일반화 실험을 주차 상황에 맞게 반복합니다. 넓은 주차장으로 학습하고 좁은 주차장에서 테스트하되, 표를 두 개 다 보고합니다. Sample이 적을 때의 성공률과 sample이 많을 때의 cost입니다.

**논문 아이디어.** 저자들이 해 보지 않았다고 밝힌 것이 두 가지 있습니다. Planning 도중에 바뀌는 λ, 그리고 tree 자체를 조건으로 주는 방법입니다. 학습된 sample이 충돌 없는 새 연결을 더 이상 만들지 못하면 λ를 낮추는 adaptive λ는 규모가 작고 바로 실험할 수 있습니다. Uniform sample을 일정 비율 남겨 두기만 하면 completeness 논증도 유지됩니다. Bidirectional learning-based sampling과 묶으면 자연스러운 다음 논문이 됩니다.

**2026년의 독자가 가져갈 것.** 지금도 유효한 것이 세 가지 있습니다. 첫째, uniform sample을 일정 비율 남겨 둡니다. 증명은 한 줄이면 되고, network가 틀린 경우를 구해 줍니다. 둘째, λ의 비용은 path 품질만이 아니라 실행 시간으로도 따져야 합니다. 셋째, 학습 데이터가 어려운 경우를 포함하는지 확인합니다. 쉬운 문제로만 학습한 sampler는 장애물을 무시하도록 배웁니다. CVAE 자리에 어떤 생성 모델이 들어오더라도 이 세 가지는 그대로 적용됩니다.

## 용어 정리

- **SBMP**: sampling-based motion planning (PRM\*, RRT\*, FMT\*, BIT\*). Sample과 국소 연결로 state space를 탐색하는 방식.
- **CVAE**: conditional variational autoencoder. Gaussian noise z를 decoding해서 주어진 조건 y에 맞는 sample x를 만드는 모델.
- **Latent z**: decoder가 sample로 바꾸는 작은 확률 벡터.
- **Conditioning variable y**: planning 문제(출발, goal, 장애물)를 network에 넣을 수 있게 표현한 값.
- **ELBO**: evidence lower bound. Log-likelihood 대신 학습에 쓰는 하한이고, 복원 항과 KL 항으로 이루어집니다.
- **β**: KL 항에 곱하는 가중치. 여기서는 10⁻⁴에서 10⁻² 사이이고 문제마다 고릅니다.
- **λ (learned sample fraction)**: CVAE에서 뽑는 sample의 비율. 나머지는 uniform으로 뽑습니다.
- **Dispersion**: sample 사이에 들어가는 가장 큰 빈 공의 반지름. 작을수록 공간이 고르게 덮여 있습니다.
