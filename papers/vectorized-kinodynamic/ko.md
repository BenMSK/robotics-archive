> **TL;DR** PAKR는 순수 JAX로 작성한 kinodynamic RRT이고, GPU에서 한 step에 control 입력 수천 개를 동시에 시도합니다. RRT\*처럼 rewiring하지 않습니다. 해를 찾으면 tree를 버리고 더 낮은 cost 상한을 걸어 처음부터 다시 계획하며(AO-x 방식), 이 과정을 반복해 ms 단위로 얻은 거친 해를 최적해에 가깝게 다듬습니다. 장애물 사이를 지나는 unicycle 문제에서 첫 해를 1.3 ms에 찾는데, iDb-A\*는 254 ms, SST\*는 600 ms가 걸립니다. 최종 cost도 benchmark 시스템 네 개 중 세 개에서 두 planner와 비슷하거나 더 낮습니다.

| 한눈에 보기 | |
|---|---|
| **과제** | 로봇의 운동 방정식을 만족하면서 cost가 낮은 trajectory를 ms 단위로 찾기 |
| **입력 → 출력** | Dynamics 함수, start state, goal 영역, 장애물, cost → goal에 도달하는 일정한 control 구간들의 나열. 주어진 시간이 끝날 때까지 계속 개선합니다 |
| **핵심 아이디어** | Batch로 돌리는 forward propagation RRT를 GPU kernel 하나로 컴파일하고, rewiring 대신 cost 상한을 낮춰 가며 계속 다시 시작합니다(AO-x) |
| **실험 환경** | Kino-PAX의 3D 환경 세 개, DynoBench 문제 네 개, 시뮬레이터를 직접 쓰는 과제 세 개. RTX 4090, 시뮬레이션만 |
| **대표 결과** | Unicycle 2에서 첫 해 1.4 ms(SST\*는 398 ms), 최종 cost 4.75 s(SST\*는 6.95 s), 성공률 100% |
| **코드** | 공개되어 있습니다: github.com/CoMMALab/pakr |

## 왜 이 논문인가

차는 kinodynamic 시스템입니다. 옆으로 미끄러질 수 없고 조향각이 순간적으로 바뀔 수도 없습니다. 가장 단순한 차량 모델에서는 Reeds-Shepp 곡선이 임의의 두 pose를 정확히 이어 줍니다. RRT\*가 주차장에서 rewiring을 할 수 있는 것도, TargetTree-RRT\*(T-ASE 2022)가 continuous-curvature 구간을 이어 붙일 수 있는 것도 이 정확한 연결 덕분입니다. 그런데 state에 속도, 가속도, 조향 속도가 들어가면 닫힌 형태의 연결이 사라지고, rewiring도 함께 쓸 수 없게 됩니다.

PAKR는 최적성에 이르는 다른 길을 보여 줍니다. State끼리 잇는 과정을 아예 두지 않고 전방 시뮬레이션만 쓰되, GPU의 대량 병렬 계산으로 속도를 내는 것입니다. pRRTC와 같은 연구실에서 나온 논문이고, pRRTC의 kinodynamic 버전이라고 볼 수 있습니다. 직접 짠 CUDA가 아니라 짧고 읽기 쉬운 Python 코드라서 자기 차량 모델에 적용해 보기에도 부담이 적습니다.

## 먼저 알아둘 것

- **Kinodynamic planning.** 장애물을 피하는 것만으로는 부족하고, 운동 방정식 ẋ = f(x, u)까지 만족해야 하는 planning입니다. x는 state, u는 control 입력입니다. 기하학적으로는 멀쩡해 보이는 path도 실제로는 따라갈 수 없는 경우가 있습니다. 예를 들어 state가 (x, y, θ)이고 control이 (v, ω)인 unicycle은 ẋ = v·cos θ, ẏ = v·sin θ, θ̇ = ω로 움직입니다. 자기가 향한 방향으로만 갈 수 있습니다.
- **Boundary value problem (경계값 문제, BVP).** "시스템을 state A에서 state B로 정확히 보내는 control을 구하라"는 문제가 two-point BVP입니다. 기하학적 planner에서는 직선을 그으면 끝납니다. 대부분의 비선형 시스템에서는 공식이 없고, 수치적으로 풀면 느립니다.
- **Forward propagation (전방 전파).** Kinodynamic RRT는 BVP를 피합니다. Tree의 node 하나를 골라 control을 잠깐 가하고, 시뮬레이션해서 시스템이 도착한 state를 tree에 추가합니다. 이렇게 만든 edge는 항상 실제로 따라갈 수 있지만, 어디에 도착할지는 정할 수 없습니다.
- **Probabilistically complete와 asymptotically optimal (AO).** Probabilistically complete는 해가 존재하면 그 해를 찾을 확률이 1에 가까워진다는 뜻입니다. AO는 더 강한 성질로, planning을 계속할수록 해의 cost가 최적값에 가까워진다는 뜻입니다. RRT는 complete이고 RRT\*는 AO입니다.
- **JAX와 XLA.** JAX는 배열 연산 프로그램을 작성하는 Python 라이브러리이고, 그 컴파일러인 XLA가 함수 전체를 최적화된 GPU 코드로 바꿉니다. Planning 루프 전체를 함수 하나로 만들면 CPU를 오가지 않고 GPU kernel 하나로 실행됩니다. 대신 배열 크기를 컴파일 전에 고정해야 합니다.

## 문제

논문은 과제를 수식으로 정의합니다. 방법이 그 구성 요소를 하나하나 쓰기 때문에 이름을 짚고 넘어가겠습니다.

- **State space** X와 **control space** U가 있고, dynamics는 ẋ(t) = f(x(t), u(t))입니다. f는 Lipschitz 연속이라고 가정합니다. State나 control이 조금 바뀌었을 때 움직임이 터무니없이 크게 바뀌지는 않는다는 뜻입니다.
- **Feasible trajectory**는 어떤 control 신호에 대해 dynamics를 따르면서 항상 충돌 없는 영역 안에 머무는 trajectory입니다.
- Trajectory마다 **cost** J가 있습니다. 논문이 쓰는 예는 두 가지입니다. Path 길이 J = ∫‖σ̇(t)‖ dt(state가 이동한 거리)와 시간 J = T(trajectory의 지속 시간)입니다.
- Start state와 **goal 영역**이 주어집니다. Goal은 한 점이 아니라 "이 집합 안 어디든 도착하면 된다"는 영역입니다. Forward propagation으로는 정확한 한 state에 도착할 수 없으므로 이 점이 중요합니다.

목표는 cost가 가장 낮은 trajectory(그 cost가 J\*)를 찾는 것입니다. 계산 시간이 늘어날수록 해의 cost가 J\*에 수렴하면 그 알고리즘을 asymptotically optimal하다고 합니다.

이 과제에서는 빠른 planner와 최적해를 찾는 planner가 따로 발전해 왔습니다.

| 접근 | 좋은 path를 얻는 방법 | 한계 |
|---|---|---|
| Kinodynamic RRT\* | Rewiring. 새 node를 거치는 편이 더 싸면 이웃 node의 parent를 새 node로 바꿉니다 | Rewiring할 때마다 BVP를 풀어야 해서 사실상 선형 dynamics에만 쓸 수 있습니다 |
| SST\* | 작은 "witness" 영역마다 cost가 가장 낮은 node만 남깁니다 | 순차 알고리즘이고 첫 해가 늦습니다(이 논문의 실험에서 398 ms에서 85 s) |
| iDb-A\* | 작은 틈을 허용하면서 짧은 motion 조각들을 탐색해 잇고, 그 틈을 trajectory optimization으로 메웁니다 | 수백 ms에서 수 초가 걸리고, optimization이 실패하기도 합니다(한 문제에서 성공률 12%) |
| Kino-PAX | GPU에서 tree 확장을 병렬화합니다 | ms 단위로 빠르지만 asymptotically optimal하지 않고 CUDA로 작성되어 있습니다 |

RRT\*나 SST\*를 그대로 GPU에 올리면 되지 않을까요? 두 알고리즘이 모두 **순서**에 의존하기 때문에 어렵습니다. 새 node를 어디에 붙일지는 그 순간의 tree 상태를 보고 정합니다. GPU에서는 node 수천 개가 한 batch로 들어오고, 같은 batch의 node들은 서로를 볼 수 없습니다. 더 좋은 parent가 바로 옆에서 아직 계산되고 있는데 그보다 못한 parent에 붙는 일이 생깁니다. 논문은 이를 **staleness** 문제라고 부릅니다. 같은 곳을 중복해서 탐색하고 최적이 아닌 결정을 내리게 되는데, 이를 고치려면 동기화가 필요하고 동기화를 넣으면 병렬화로 얻은 속도가 사라집니다.

## 핵심 아이디어

Staleness와 싸우지 않습니다. 빠르지만 최적은 아닌 해를 받아들이고, 최적성은 바깥에서 **AO-x**로 얻습니다. AO-x는 기존 연구(Hauser와 Zhou, 2016)에서 나온 meta-algorithm으로, probabilistically complete한 planner라면 무엇이든 감싸서 asymptotically optimal하게 만듭니다.

1. 해가 하나 나올 때까지 planner를 돌립니다. 그 cost를 `c_best`라고 합니다.
2. 빈 tree에서 다시 시작하되, `c_best`를 더는 이길 수 없는 node는 받지 않습니다.
3. 그러면 다음에 나오는 해는 반드시 더 쌉니다. `c_best`를 갱신하고 시간이 다할 때까지 반복합니다.

AO-x의 성능은 안쪽 planner의 속도에 달려 있습니다. 한 라운드에 몇 초씩 걸리면 몇 라운드밖에 돌지 못합니다. 한 라운드가 ms 단위면 같은 시간에 훨씬 여러 번 돌 수 있습니다. 저자들의 표현으로는, 실행 가능한 해를 빨리 찾을수록 그 해를 더 많이 개선할 수 있습니다.

![Figure 1. 다시 시작하기를 반복해서 얻는 것. 윗줄: 세 가지 실험 환경(Tree, Narrow, House)에서의 첫 해 10개(초록 선). 아랫줄: 같은 환경에서의 최종 해 10개. 작은 파란 점이 start, 초록 구가 goal입니다. 위아래를 비교하면 최종 path가 더 곧고 한데 모여 있습니다. 각 열은 뒤에서 크게 다시 보여 줍니다. (논문 그림)](fig1.jpg)

**비유.** 퀵서비스 회사가 시내를 가로지르는 가장 빠른 길을 찾는다고 합시다. 먼저 기사 수천 명을 제각기 다른 방향으로 한꺼번에 내보내고, 가장 먼저 도착한 기사의 시간을 기록으로 삼습니다. 그다음 새로운 기사들을 내보내면서 규칙을 하나 붙입니다. 기록을 깰 가망이 없어진 기사는 그 자리에서 돌아옵니다. 한 번 내보내는 비용은 작고, 기록은 매번 좋아지며, 기사들끼리 도중에 연락을 주고받을 필요가 없습니다.

| | RRT\* / SST\* | PAKR |
|---|---|---|
| 최적성을 얻는 방법 | Tree 하나를 계속 재구성 | 더 낮은 cost 상한으로 다시 시작 |
| BVP solver 필요 여부 | RRT\*는 필요 | 필요 없음 |
| 삽입 순서에 민감한가 | 민감함 | 민감하지 않음 |
| Planning 한 라운드 | 길게 한 번 | ms 단위로 여러 번 |

## 작동 방식

```flow
1. 라운드 시작 | Tree에는 start state만 있습니다. 첫 라운드의 상한 `c_best`는 무한대입니다.
2. 목표 sampling과 parent 선택 | 무작위 state를 B/A개 뽑고, 각각에 가장 가까운 tree node를 찾습니다.
3. Control sampling | Parent마다 무작위 control을 A개 뽑습니다. 후보는 모두 B개입니다.
4. Propagation | 후보 B개를 병렬로 시뮬레이션하고 step마다 collision check를 합니다.
5. 가지치기와 삽입 | 충돌이 없고 g + h < `c_best`인 node만 tree에 넣습니다.
6. Goal 도달 | Path를 저장하고 `c_best`를 그 cost로 바꾼 뒤 tree를 버리고 1번으로 돌아갑니다.
```

알고리즘은 이중 루프로 되어 있습니다(논문의 Algorithm 1). **바깥 루프**가 AO-x이고 1단계와 6단계에 해당합니다. **안쪽 루프**는 batch로 돌리는 kinodynamic RRT 한 번이며, 어떤 node가 goal 영역에 들어갈 때까지 2–5단계를 반복합니다. 안쪽 루프를 정하는 숫자는 두 개입니다. **Batch 크기 B**는 iteration 한 번에 시도하는 새 edge의 수(수천 단위)이고, **branching factor A**는 선택한 parent 하나에서 시도하는 control의 수입니다.

### 1단계: 라운드 시작

**입력**은 start state `x_init`, goal 영역, 지금까지의 최저 cost `c_best`(첫 라운드에서는 무한대)이고, **출력**은 node가 하나뿐인 tree입니다.

```
T = { (x_init, action 없음, cost 0) }
```

말로 풀면, 라운드는 매번 start만 들어 있는 빈 tree에서 시작하고 그 node의 cost-to-come은 0입니다.

**Tree를 저장하는 방식.** "GPU kernel 하나"라는 주장이 여기서 나옵니다. Tree는 structure of arrays 형태로, 길이가 N(최대 tree 크기)으로 고정된 배열 네 개에 저장합니다.

| 배열 | 크기 | 담는 내용 |
|---|---|---|
| `states` | N × d | 각 node의 state 벡터 (d는 state 차원) |
| `actions` | N × m | 그 node에 도달하게 한 control (m은 control 차원) |
| `parents` | N | Parent의 index. Path를 거슬러 읽을 때 씁니다 |
| `costs` | N | 각 node의 cost-to-come g |

유효한 원소가 몇 개인지는 counter 하나가 알려 줍니다. 새 node들은 배열에서 지금까지 채운 끝("frontier")에 한 덩어리로 쓰고, counter 뒤쪽은 빈 자리(padding)로 두고 계산에서 가립니다.

왜 이렇게 딱딱하게 만들까요? XLA가 planning 루프 전체를 kernel 하나로 합치려면 모든 배열의 크기를 컴파일할 때 알아야 합니다. 그래서 N과 B를 프로그램 실행 전에 고정합니다. 그 대가로 루프가 GPU를 한 번도 떠나지 않습니다. 논문은 이를 CUDA 기반 planner와 대비합니다. 그런 planner는 동적 분기와 CPU 쪽 관리에 의존하기 때문에 CPU와 GPU 사이의 전송 비용이 듭니다.

### 2단계: 목표 sampling과 parent 선택

**입력**은 tree이고, **출력**은 parent node K = B/A개입니다.

```
X_rand = SampleStates(B / A)                무작위 state
X_near = NearestNeighbor(T, X_rand)         각각에 가장 가까운 tree node
```

말로 풀면, 일반 RRT와 마찬가지로 무작위 state가 자기에게 가장 가까운 node를 선택해서 tree를 아직 탐색하지 않은 쪽으로 끌어당깁니다. 다른 점은 이 선택을 B/A개 동시에 한다는 것입니다.

**왜 B개가 아니라 B/A개일까요?** Tree가 커지면 nearest neighbor (NN) 탐색이 병목이 됩니다. 거리 계산은 벡터화가 잘 되지만, 질의 하나하나가 tree 전체를 봐야 한다는 점은 변하지 않습니다. 그래서 PAKR는 edge마다 탐색하지 않습니다. Parent를 K = B/A개만 고르고 3단계에서 parent마다 A번씩 다시 씁니다. B = 8,000, A = 16이면 탐색 500번으로 edge 8,000개를 시도하는 셈입니다.

**단계별 kernel.** 배열의 길이는 N이지만 라운드 초반의 tree에는 node가 몇 개 없습니다. 거의 비어 있는 N칸을 다 훑으면 낭비입니다. 논문은 tree 크기 4⁶부터 4¹⁰까지, 즉 4,096, 16,384, 65,536, 262,144, 1,048,576개(거듭제곱을 우리가 풀어 쓴 값)에 메모리 단계를 두고, 단계마다 tree의 유효한 부분만 처리하는 전용 NN kernel을 컴파일합니다. Tree가 작을 때는 작은 kernel을 씁니다.

**고정된 스냅숏.** 한 iteration의 질의 B/A개는 모두 같은 tree, 즉 그 iteration을 시작하기 전의 tree를 봅니다. 이번 batch에서 추가된 node는 다음 batch부터 보입니다. 서론에서 말한 staleness를 일부러 받아들인 것입니다. 이것이 왜 문제가 되지 않는지는 6단계에서 설명합니다.

### 3단계: Control sampling

**입력**은 parent K개이고, **출력**은 (parent, control) 쌍 B개입니다.

```
U = SampleControls(B / A, A)                parent마다 무작위 control A개
```

말로 풀면, 선택된 parent마다 control space에서 서로 독립인 무작위 control을 A개씩 받습니다. Unicycle이라면 control은 (v, ω) 쌍이고, quadcopter라면 추력과 torque 세 개입니다.

Control은 무작위이고, sampling한 목표 state 쪽으로 유도하지 않습니다. 목표 state는 parent를 고르는 데만 썼습니다. 한 parent에서 나간 무작위 control A개 가운데 일부는 우연히 좋은 방향으로 가고 다수는 그렇지 않습니다. 이것은 kinodynamic RRT의 고전적인 무작위 control 방식이고, steering function이 없는 dynamics에서도 방법이 동작하는 이유입니다.

A는 trade-off이고 논문이 이를 측정합니다(결과 참고). A가 작으면 NN 탐색이 많아집니다. A가 크면 적은 수의 parent에서 edge가 많이 뻗어 나가므로, batch 하나가 탐색하는 서로 다른 장소가 줄어듭니다.

### 4단계: Propagation

**입력**은 (parent, control) 쌍 B개이고, **출력**은 후보 state `X_new` B개와 그 cost `C_new`, 그리고 각 후보의 충돌 여부입니다.

```
X_new, C_new = Propagate(X_near, U, Δt)
```

후보마다 control을 일정하게 유지한 채 길이 Δt짜리 time step을 정해진 횟수만큼 진행하고, dynamics를 4차 Runge-Kutta(RK4)로 적분합니다. 논문은 적분기의 이름만 밝혔습니다. 표준 RK4의 한 step은 다음과 같습니다.

```
k1 = f(x, u)
k2 = f(x + Δt/2 · k1, u)
k3 = f(x + Δt/2 · k2, u)
k4 = f(x + Δt · k3, u)
x_next = x + Δt/6 · (k1 + 2·k2 + 2·k3 + k4)
```

말로 풀면, step 시작점의 기울기만 쓰는 Euler 적분과 달리 RK4는 step 안에서 기울기를 네 번 구해 가중 평균을 냅니다. 그래서 Δt가 커도 시뮬레이션한 움직임이 정확하고, 대신 step마다 f를 네 번 계산해야 합니다.

간단한 예를 들어 보겠습니다(이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다). Unicycle node가 (x, y, θ) = (0, 0, 0)에 있습니다. 뽑힌 control은 v = 1 m/s, ω = 0.5 rad/s이고 1 s 동안 유지합니다. 로봇은 반지름 v/ω = 2 m인 원호를 그리며 x = 2·sin(0.5) ≈ 0.96 m, y = 2·(1 − cos 0.5) ≈ 0.24 m, θ = 0.5 rad에 도착합니다. 이 도착 state가 후보 node입니다. Cost가 시간이라면 이 node의 cost-to-come은 parent의 cost에 1 s를 더한 값입니다.

이 단계에서 알아 둘 점은 세 가지입니다.

- **Collision check는 rollout 안에서 합니다.** 모든 time step에서 batch로 묶은 충돌 질의로 유효성을 확인하므로, 양 끝점 사이에서 장애물을 뚫고 지나가는 edge도 걸러집니다.
- **Rollout 전체가 벡터화되어 있습니다.** 후보 B개가 배열 연산으로 한 step씩 함께 나아갑니다.
- **Dynamics는 갈아 끼울 수 있습니다.** Propagator는 사용자가 넣는 함수입니다. Unicycle이나 quadcopter처럼 수식일 수도 있고 물리 시뮬레이터 전체일 수도 있습니다. 논문은 MuJoCo-XLA(MJX)를 연결해 시뮬레이터의 state 위에서 직접 계획합니다.

Δt와 propagation 한 번의 step 수는 논문에 나와 있지 않습니다.

![Figure 5. Soft growing vine robot 문제에서 PAKR가 만든 탐색 tree. 가지 하나하나가 start(오른쪽 아래 초록 별)에서 시뮬레이션한 움직임이고, 점은 tree node입니다. 왼쪽 위의 빨간 점선 원은 goal로 보입니다. 부챗살 모양이 forward propagation의 특징입니다. Parent마다 무작위 control이 여러 개 뻗어 나가고, tree에는 로봇이 실제로 낼 수 있는 움직임만 들어 있습니다. (논문 그림)](fig4.jpg)

Figure 5는 2–4단계가 만들어 내는 결과입니다. 별과 점 무리마다 가지가 부챗살처럼 퍼지는 모습을 보면 됩니다. Parent 하나에 control A개가 붙은 것입니다. 회색 장애물 뒤쪽이 비어 있는 것도 눈여겨볼 만합니다. 그쪽으로 간 후보는 모두 collision check에서 탈락했습니다.

### 5단계: 가지치기와 삽입

**입력**은 cost와 충돌 여부가 붙은 후보 B개이고, **출력**은 살아남아 tree 끝에 추가된 node들입니다.

후보는 두 가지 검사를 모두 통과해야 tree에 들어갑니다.

```
g(n) + h(n) < c_best          여기서 h(n) = ‖x_n − x_goal‖₂
CollisionFree(x_near ⇝ x_new)
```

g(n)은 cost-to-come, 즉 start에서 node n까지 온 path의 cost입니다. h(n)은 heuristic으로, node에서 goal까지의 Euclidean 거리이고 앞으로 남은 cost의 추정값입니다. 둘의 합 f(n) = g(n) + h(n)은 n을 지나는 가장 좋은 해의 cost를 추정한 값입니다. 풀어 말하면, 여기서 goal까지 일직선으로 간다고 쳐도 지금까지의 가장 좋은 해를 이길 수 없는 node는 둘 가치가 없다는 뜻입니다.

숫자로 보면 이렇습니다(지어낸 숫자입니다). `c_best` = 12.0일 때 g = 5.0, h = 6.0인 node는 f = 11.0이므로 남깁니다. g = 7.0, h = 6.0인 node는 f = 13.0이므로 충돌이 없어도 버립니다.

첫 라운드에서는 `c_best`가 무한대라서 첫 번째 검사를 항상 통과하고, planner는 기본 kinodynamic RRT와 같습니다. 두 번째 라운드부터는 상한이 state space를 점점 더 많이 잘라 내고, 해를 더 개선할 여지가 있는 영역에 계산이 집중됩니다. 뒤쪽 라운드가 첫 라운드와 달라지는 장치는 이것 하나뿐입니다.

살아남은 node들은 index를 지정한 slice 갱신 한 번으로 배열 네 개의 frontier에 기록하고, counter를 그만큼 앞으로 옮깁니다.

### 6단계: Goal 도달과 재시작

**입력**은 goal 영역 안에 들어간 새 node이고, **출력**은 더 낮아진 `c_best`와 빈 tree입니다.

```
x_new ∈ X_goal이면:
    c_best = c_new
    σ* = ExtractPath(T, x_new)
    안쪽 루프를 빠져나감
```

말로 풀면, 어떤 node든 goal 영역에 들어가는 순간 그 cost가 새 상한이 됩니다. `parents` 배열을 start까지 거슬러 올라가 해를 읽어 내고 라운드를 끝냅니다. 바깥 루프는 더 낮은 상한으로 1단계부터 새 라운드를 시작하고, 주어진 시간이 끝날 때까지 반복합니다. 마지막 σ\*를 돌려줍니다.

Tree에 들어간 node는 모두 g + h < `c_best`를 만족했으므로, 뒤쪽 라운드에서 goal에 도달한 node의 cost는 이전 최저값보다 낮습니다. 따라서 해의 cost는 내려가기만 합니다.

**그래도 이론적으로 문제가 없는 이유.** 논문의 논증은 세 부분으로 이루어집니다.

- **Batch 처리.** A = 1인 경우를 봅시다. 한 batch 안의 NN 질의는 모두 고정된 스냅숏을 보므로, 새 node는 길어야 batch 하나만큼 늦게 쓰이기 시작합니다. Forward propagation RRT의 completeness는 start에서 goal까지 이어지는 유한한 확장 사슬이 있고 각 확장이 0보다 큰 확률로 성공한다는 데 근거합니다. Batch 처리는 그 사슬의 연속된 고리가 서로 다른 batch에 놓이도록 강제할 뿐입니다. 사슬이 늦어질 뿐 각 고리의 확률은 바뀌지 않습니다. 논문의 표현으로는 병렬화가 sampling의 속도에 영향을 줄 뿐 sample의 분포는 바꾸지 않습니다.
- **Branching.** A > 1이면 planner는 batch 크기가 K = B/A인 planner가 골랐을 parent를 그대로 고르고, 각 parent에 무작위 control을 A − 1개 더 줍니다. A = 1인 planner가 시도할 propagation은 여전히 모두 시도하므로 잃는 기회가 없습니다.
- **고정된 time step.** Δt가 충분히 작다면, 고정된 Δt를 쓰는 것은 discrete-time kinodynamic planner의 completeness 결과와 어긋나지 않습니다.

안쪽 planner가 complete이고 상한이 줄어들기만 하므로 AO-x의 가정이 성립하고, dynamics와 cost가 Lipschitz 연속이면 해의 cost는 최적값에 almost surely 수렴합니다. 새로운 증명이 아니라 기존 정리에 기대는 논증입니다.

**논문에 나온 설정.**

| 항목 | 값 |
|---|---|
| GPU (PAKR, Kino-PAX) | NVIDIA GeForce RTX 4090, CUDA 코어 16,384개, VRAM 24 GB |
| CPU (iDb-A\*, SST\*) | 24코어 AMD Ryzen Threadripper PRO 5965WX, RAM 32 GB |
| Batch 크기 B | 4k–32k를 시험. 12D quadcopter에서는 8k가 가장 빠름 |
| Branching factor A | 2–128을 시험. 방법 절은 32–128을 권하지만 quadcopter 실험에서는 16이 가장 좋음 |
| NN 단계 | Tree 크기 4⁶–4¹⁰ |
| 적분기 | RK4, propagation 한 번 동안 control 일정 |
| Heuristic | Goal까지의 Euclidean 거리 |
| Δt, propagation당 step 수, N, 주요 표에 쓴 B와 A | 나와 있지 않음 |

## 예시로 따라가기

**1부. Iteration 한 번과 가지치기 한 번.** 아래 숫자는 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 차와 비슷한 로봇이 통로를 지나가고 cost는 주행 시간입니다. 앞선 라운드에서 12.0 s짜리 path를 찾았으므로 `c_best` = 12.0입니다.

| 단계 | 일어나는 일 |
|---|---|
| 1 | B = 8,000, A = 16입니다. Planner가 무작위 state 500개를 뽑고 각각에 가장 가까운 tree node를 찾습니다. |
| 2 | Parent 500개마다 무작위 (속도, 회전 속도) control을 16개씩 뽑습니다. |
| 3 | 8,000개의 움직임을 한꺼번에 시뮬레이션합니다. 3,100개는 기둥이나 벽에 부딪혀 버려집니다. |
| 4 | Node P는 도착까지 g = 5.0 s가 걸렸고, goal까지의 직선 추정은 h = 6.0입니다. 5.0 + 6.0 = 11.0 < 12.0이므로 P는 남깁니다. |
| 5 | Node Q는 g = 7.0, h = 6.0입니다. 13.0 ≥ 12.0이므로 충돌이 없는데도 Q는 버립니다. |
| 6 | 몇 iteration 뒤 어떤 node가 g = 10.4 s로 goal 영역에 들어갑니다. `c_best`가 10.4로 바뀌고, tree를 버린 뒤 다음 라운드를 시작합니다. |

여기서 중요한 것은 node Q입니다. 첫 라운드였다면 Q는 tree에 남았을 것입니다. 이제는 버려지고, Q에서 자랐을 subtree 전체도 함께 사라집니다.

**2부. 논문의 실제 실행.** 6D double integrator(3D 위치와 속도를 state로 갖고 가속도로 제어하는 질점)가 environment A를 통과합니다. 기둥이 빽빽하게 서 있는 환경이고 논문은 "Tree"라고 부릅니다. Cost는 이동 거리입니다.

| 시점 (100회 실행의 중앙값) | 시간 | Cost |
|---|---|---|
| 첫 해 | 2.3 ms | 1.76 |
| Table II에 보고된 최종 해 | 28.0 ms | 1.51 |

약 26 ms를 더 계획해서 cost가 14% 줄었습니다.

![Figure 1의 패널 (a)와 (d). Double integrator로 실험한 Tree 환경. 위: 첫 해 10개. 기둥 사이와 바깥으로 크게 돌아갑니다. 아래: 최종 해 10개. 왼쪽의 파란 start 점에서 오른쪽의 초록 goal 구까지 거의 곧게 갑니다. (논문 그림)](fig6.jpg)

이 그림의 위쪽 패널에서는 초록 path 몇 개가 옆으로 크게 벗어났다가 돌아옵니다. 무작위로 얻은 첫 해는 이런 우회를 포함합니다. 아래쪽 패널에서는 우회가 사라졌습니다. 상한이 낮아지면 그런 우회 위의 node는 g + h < `c_best`를 통과하지 못해 아예 tree에 들어가지 않기 때문입니다.

![Figure 2. Environment A에서 double integrator의 수렴 과정. 100회 실행의 중앙값과 사분위 범위입니다. 위: 다시 시작할 때마다의 최저 cost이고(iteration 0이 첫 해), 서너 번 만에 빨간 목표선(1.49) 아래로 내려간 뒤 평평해집니다. 아래: 같은 값을 시간에 대해 그린 것입니다. 개선의 대부분이 처음 100 ms 안에 일어납니다. (논문 그림)](fig3.jpg)

Figure 2는 바깥 루프가 일하는 모습입니다. 위쪽 그래프에서 x축의 한 칸이 재시작 한 번입니다. 처음 세 번의 재시작에서 cost가 눈에 띄게 줄고(그림에서 읽은 값으로 대략 1.73 → 1.61 → 1.54 → 1.50), 여섯 번쯤 지나면 곡선이 1.47 근처에서 평평해집니다. 색칠한 띠도 좁아집니다. 첫 해가 나빴던 실행이 따라잡는다는 뜻입니다.

한 가지 짚어 둘 점이 있습니다(우리 해석). 곡선은 수백 ms에 걸쳐 약 1.47까지 계속 내려가는데, Table II는 28 ms의 1.51을 "최종"이라고 적었습니다. 표의 최종 시간을 어떻게 정했는지는 논문에 설명이 없습니다.

## 결과

**실험 구성.** PAKR와 Kino-PAX는 NVIDIA RTX 4090에서 실행합니다. CPU planner인 iDb-A\*와 SST\*(OMPL 구현)는 24코어 AMD Threadripper에서 실행하고 300 s의 시간을 줍니다. 모든 숫자는 100회 시행의 중앙값입니다.

**실험에 쓴 시스템.** 세 개는 Kino-PAX 논문에서, 나머지는 DynoBench에서 가져왔습니다.

| 시스템 | State (차원) | Control |
|---|---|---|
| Double integrator | 3D 위치와 속도 (6) | 3D 가속도 |
| Dubins airplane | 3D 위치, yaw, pitch, 전진 속도 (6) | Yaw 속도, pitch 속도, 전진 가속도 |
| Quadcopter | 위치, 각도 세 개, body frame의 선속도와 각속도 (12) | 추력과 torque 세 개 |
| Unicycle 1 | x, y, θ (3) | 선속도와 각속도 |
| Unicycle 2 | x, y, θ, v, ω (5) | 선가속도와 각가속도 |
| Acrobot | 관절 각도 두 개와 각속도 (4) | 팔꿈치 관절의 torque |

**Kino-PAX와의 비교: AO-x 없이 한 라운드만** (Kino-PAX 논문의 environment A = Tree, B = Narrow, C = House. 모든 경우 성공률 100%). Kino-PAX는 asymptotically optimal하지 않으므로, 공정한 비교를 위해 PAKR도 여기서는 한 라운드만 돌립니다.

| Dynamics, planner | 시간 A / B / C (ms) | Tree node 수 A / B / C |
|---|---|---|
| Double integrator, Kino-PAX | 5.0 / 3.5 / 6.3 | 164k / 144k / 193k |
| Double integrator, **PAKR** | **2.5 / 1.8 / 5.5** | **9k / 21k / 19k** |
| Dubins airplane, Kino-PAX | **4.4 / 3.7 / 7.6** | 63k / 72k / 107k |
| Dubins airplane, **PAKR** | 5.4 / 5.9 / 14.9 | **19k / 32k / 57k** |
| Quadcopter (12D), Kino-PAX | 17.8 / 17.8 / **24.6** | 285k / 285k / 333k |
| Quadcopter (12D), **PAKR** | **14.9 / 17.1** / 51.4 | **71k / 147k / 173k** |

**같은 문제에서 AO-x를 켰을 때의 수렴** (Table II. Cost는 이동 거리)

| Dynamics, environment | 첫 해: 시간, cost | "최종": 시간, cost |
|---|---|---|
| Double integrator, A | 2.3 ms, 1.76 | 28.0 ms, 1.51 |
| Double integrator, B | 1.8 ms, 2.03 | 20.0 ms, 1.54 |
| Double integrator, C | 4.9 ms, 3.11 | 45.0 ms, 2.33 |
| Dubins airplane, A | 4.8 ms, 1.71 | 22.0 ms, 1.56 |
| Dubins airplane, B | 5.9 ms, 1.69 | 6.0 ms, 1.66 |
| Dubins airplane, C | 14.8 ms, 3.42 | 32.0 ms, 2.98 |
| Quadcopter, A | 13.1 ms, 2.16 | 20.1 ms, 1.98 |
| Quadcopter, B | 17.1 ms, 2.42 | 31.0 ms, 2.11 |
| Quadcopter, C | 55.6 ms, 3.98 | 165.4 ms, 3.62 |

![Figure 1의 패널 (b)와 (e). Narrow 환경. 큰 블록 두 개 사이에 좁은 틈이 있습니다. 위: 첫 해는 저마다 다른 넓은 호를 그리며 틈에 도달합니다. 아래: 최종 해는 틈을 향해 거의 곧게 가서 통과합니다. (논문 그림)](fig7.jpg)

![Figure 1의 패널 (c)와 (f). 셋 중 가장 어려운 House 환경. 바닥, 벽, 가구가 있습니다. 위: 첫 해는 위쪽 층에서 길게 돌아갑니다. 아래: 최종 해는 더 모여 있지만 다른 두 환경보다는 여전히 퍼져 있습니다. (논문 그림)](fig8.jpg)

위의 두 그림이 표의 B와 C에 해당합니다. Narrow에서는 첫 해도 이미 틈을 찾아내고, 재시작은 주로 틈까지 가는 넓은 호를 없앱니다. House에서는 끝까지 다발이 느슨합니다. 이 환경에서 더 어려운 dynamics의 개선 폭이 작은 것과 맞아떨어집니다(quadcopter C에서 3.98 → 3.62, 약 9%, 우리가 계산한 값).

**DynoBench에서 AO planner와의 비교** (cost는 trajectory의 지속 시간, 단위는 초)

| 문제, planner | 성공률 | 첫 해: 시간, cost | 최종 cost |
|---|---|---|---|
| Unicycle 1, iDb-A\* | 100% | 254 ms, 5.80 | 5.10 |
| Unicycle 1, SST\* | 100% | 600 ms, 8.34 | **4.41** |
| Unicycle 1, **PAKR** | 100% | **1.3 ms, 4.62** | 4.46 |
| Unicycle 2, iDb-A\* | 12% | 4,637 ms, 8.70 | 8.70 |
| Unicycle 2, SST\* | 100% | 398 ms, 14.15 | 6.95 |
| Unicycle 2, **PAKR** | 100% | **1.4 ms, 5.40** | **4.75** |
| Acrobot, iDb-A\* | 100% | 1,450 ms, 5.24 | 4.96 |
| Acrobot, SST\* | 74% | 3,298 ms, 4.36 | 3.39 |
| Acrobot, **PAKR** | 100% | **13 ms, 3.87** | **3.22** |
| Quadcopter, iDb-A\* | 100% | 1,387 ms, **2.56** | **2.21** |
| Quadcopter, SST\* | 41% | 85,457 ms, 9.64 | 9.42 |
| Quadcopter, **PAKR** | 100% | **175 ms**, 7.54 | 6.23 |

Unicycle 1은 state가 (x, y, θ)이고 속도 명령으로 움직입니다. Unicycle 2는 state에 속도와 회전 속도가 추가되고 가속도로 움직이므로 실제 차량에 더 가깝습니다. 두 문제 모두 저자들이 만든, 무작위 정사각형 장애물이 놓인 환경에서 실험합니다. Acrobot은 DynoBench의 swing-up 과제, quadcopter는 "window" 과제입니다. SST\*에는 얼마간 도움을 주었습니다. Goal bias, selection radius, pruning radius를 문제마다 튜닝했고, acrobot과 quadcopter에서는 goal 영역을 넓혀 준 뒤 정확한 goal에 닿도록 trajectory optimization 단계를 추가했습니다.

![Figure 3. 무작위 정사각형 장애물 40개 사이에서 Unicycle 1에 대해 PAKR가 찾은 해 100개. Start(왼쪽 아래 파란 점)에서 goal 영역(오른쪽 위 초록)까지 갑니다. 실행마다 경로가 다양하게 갈리고, 진하게 겹친 다발이 가장 많이 지나간 길입니다. (논문 그림)](fig2.jpg)

Figure 3은 무작위 planner에서 "100회 시행"이 무엇을 뜻하는지 보여 줍니다. 실행 하나하나는 장애물 밭의 왼쪽으로도, 오른쪽으로도, 가운데로도 지나갑니다. 진한 대각선 다발이 대부분의 실행이 수렴하는 길입니다. PAKR를 한 번 돌려 얻는 결과는 다발이 아니라 이 가는 선 가운데 하나입니다.

이 숫자들은 이렇게 읽습니다.

- **Kino-PAX와의 비교는 "시간은 비슷하고 tree는 훨씬 작다"로 요약하는 것이 공정합니다.** PAKR는 double integrator 전부와 quadcopter 세 경우 중 두 경우에서 더 빠릅니다. Kino-PAX는 Dubins airplane 전부와 가장 어려운 quadcopter 경우(24.6 ms 대 51.4 ms)에서 더 빠릅니다. Tree는 항상 PAKR 쪽이 작고, 그 차이는 대략 2배에서 18배입니다.
- **이 비교에서 중요한 것은 작은 tree입니다.** 두 planner는 같은 GPU에서 돕니다. 상대가 node 164k개를 쓸 때 9k개로 goal에 도달했다면 sample을 더 잘 쓴 것입니다. 논문은 PAKR가 state space를 더 효율적으로 탐색한다고 해석합니다.
- **첫 해는 CPU planner보다 훨씬 일찍 나옵니다.** 차이가 가장 작은 경우(quadcopter에서 iDb-A\*와 비교)가 약 8배이고, unicycle에서는 수백 배입니다(표의 값을 우리가 나눈 것). 네 문제 중 세 문제에서는 첫 해의 cost도 가장 낮습니다.
- **최종 cost는 네 문제 중 세 문제에서 가장 낮거나 그에 가깝습니다.** Unicycle 1에서는 SST\*가 조금 더 낮습니다(4.41 대 4.46).
- **Quadcopter는 예외입니다.** iDb-A\*의 최종 cost는 2.21, PAKR는 6.23으로 거의 3배 나쁩니다. 초록의 "더 우수한 해 품질"이 모든 시스템에서 성립하는 것은 아닙니다.
- **성공률도 cost만큼 중요합니다.** PAKR는 모든 문제에서 100% 성공합니다. iDb-A\*는 Unicycle 2에서 12%로, SST\*는 quadcopter에서 41%로 떨어집니다. 저자들은 iDb-A\*가 Unicycle 2에서 실패하는 이유를, 이 planner가 기대는 trajectory optimization 단계가 복잡한 dynamics와 빽빽한 장애물에서 무너지기 때문으로 봅니다.
- **수렴 표의 "최종"은 "수렴 완료"가 아닙니다.** Dubins airplane B는 최종 해가 첫 해보다 0.1 ms 뒤로 적혀 있고, Figure 2에서는 표에 적힌 28 ms를 한참 지나서도 cost가 계속 내려갑니다. 이 표는 "수십 ms를 더 쓰면 얻는 것"으로 읽으면 됩니다. 대체로 cost가 8–25% 낮아집니다(우리가 계산한 값).

**Batch 크기와 branching factor** (12D quadcopter, environment A)

| Batch | A = 2 / 16 / 64 / 128일 때 시간 (ms) | A = 2 / 16 / 64 / 128일 때 성공률 (%) |
|---|---|---|
| 4k | 19.5 / 16.1 / 26.7 / 41.9 | 100 / 100 / 99 / 94 |
| 8k | 24.5 / **13.1** / 19.0 / 26.7 | 100 / 100 / 97 / 93 |
| 16k | 47.2 / 14.3 / 17.1 / 14.3 | 100 / 100 / 97 / 87 |
| 32k | 115.3 / 26.9 / 20.1 / 19.9 | 100 / 100 / 99 / 86 |

| Batch | A = 2 / 16 / 64 / 128일 때 iteration 수 | A = 2 / 16 / 64 / 128일 때 tree node 수 |
|---|---|---|
| 4k | 22 / 36 / 69 / 104 | **37.6k** / 57.7k / 107.5k / 168.1k |
| 8k | 15 / 21 / 39 / 57 | 54.3k / 70.9k / 124.9k / 181.9k |
| 16k | 12 / 14 / 25 / 25 | 89.9k / 103.8k / 162.7k / 163.3k |
| 32k | **10** / 12 / 17 / 20 | 154.6k / 175.5k / 232.3k / 277.0k |

두 표를 함께 읽으면 다음과 같습니다.

- **이 문제에서는 A = 16이 가장 좋습니다.** 가장 빠른 설정은 B = 8k, A = 16이고 13.1 ms입니다.
- **A가 작으면 NN 탐색 때문에 느립니다.** A = 2에 batch가 32k이면 iteration마다 탐색을 16,000번 해야 합니다(우리가 나눈 값). Iteration 수는 10번으로 가장 적은데도 시간은 115.3 ms입니다.
- **A가 크면 iteration 한 번은 싸지만 탐색이 나빠집니다.** B = 4k에서 A를 2에서 128로 올리면 iteration 수가 22에서 104로, tree가 37.6k에서 168.1k node로 늘어납니다. 더 적은 parent에서 더 많은 edge가 나오고 그중 다수가 중복이기 때문입니다. 성공률은 86–94%로 떨어집니다. 논문은 quadcopter의 차원이 높기 때문이라고 설명합니다.
- **방법 절의 권고(A를 32–128로)와 어긋납니다.** 알맞은 A는 시스템에 따라 다릅니다.

**무거운 시뮬레이션.** Dynamics로 MuJoCo-XLA를 쓰면 해를 찾는 데 걸리는 시간의 중앙값이 cartpole(4D state, control은 cart의 가속도)에서 22.82 ms, block push 과제에서 283.65 ms입니다. Figure 5의 soft vine robot은 그 로봇 전용 시뮬레이터를 쓰며 360.25 ms가 걸립니다. 논문에 따르면 원래의 vine planner는 초 단위가 걸렸습니다. 이때는 planner가 아니라 시뮬레이터가 시간을 대부분 차지합니다.

![Figure 4. Block push 과제에서 PAKR가 찾은 해. 여러 프레임을 겹쳤고 앞선 프레임일수록 투명합니다. 청록색 구가 end effector이고, 오른쪽에서 다가와 주황색 블록을 왼쪽으로 밉니다(프레임을 보고 우리가 해석한 것). (논문 그림)](fig5.jpg)

Figure 4의 block push 과제는 state가 10차원입니다. End effector의 평면 위치, 블록의 평면 위치와 회전, 그리고 이들의 속도입니다. Control은 end effector에 가하는 힘입니다. 블록은 end effector가 닿을 때만 움직이므로 dynamics가 불연속인 접촉 dynamics입니다. 이런 시스템에는 steering function이 없는데, 시뮬레이터를 거치는 forward propagation에는 steering function이 필요하지 않습니다.

## 한계

- **다시 시작할 때마다 tree를 버립니다.** 어려운 부분이 좁은 통로라면 라운드마다 그 통로를 다시 찾아야 합니다. 반복되는 계산이 얼마나 되는지는 논문에서 측정하지 않았습니다.
- **Heuristic이 state space의 단순한 Euclidean 거리입니다.** DynoBench처럼 cost가 시간이면 단위가 맞지 않고, h가 남은 cost를 과대평가할 수 있는지에 대한 논의도 없습니다. 과대평가한다면 좋은 node가 잘려 나갑니다. 이 부분은 우리가 관찰한 것입니다.
- **Control이 무작위이고 구간별 상수입니다.** 결과 trajectory가 얼마나 매끄러운지는 평가하지 않았습니다. 실제 controller에 넘기려면 trajectory를 다듬어야 할 가능성이 큽니다.
- **Tuning이 문제마다 다릅니다.** 방법 절은 A를 32에서 128 사이로 권하지만, quadcopter에서는 그 값에서 성공률이 떨어집니다. Tree 크기와 batch 크기는 컴파일할 때 고정되므로 바꾸려면 다시 컴파일해야 합니다.
- **모든 경우에 더 좋은 것은 아닙니다.** 아홉 경우 중 네 경우는 Kino-PAX가 더 빠르고, quadcopter에서는 iDb-A\*가 확실히 앞섭니다. Near-optimal 확장판인 Kino-PAX+는 코드가 공개되지 않아 비교하지 못했습니다.
- **빠진 파라미터가 있습니다.** Δt, propagation당 step 수, 최대 tree 크기 N, Table I–III에 쓴 B와 A가 나와 있지 않습니다. (Table I의 quadcopter 값 14.9 ms, 71k node는 민감도 표의 B = 8k, A = 16 칸인 13.1 ms, 70.9k와 가깝습니다. 그래서 그 설정을 썼을 가능성이 큽니다. 우리의 추론입니다.)
- **"최종"의 정의가 없습니다.** 수렴 표는 실행을 언제 멈추는지 밝히지 않습니다. 첫 해의 시간도 한 라운드짜리 표와 조금 다릅니다(예: environment A의 double integrator가 2.3 ms와 2.5 ms). 따로 돌린 실행이기 때문으로 보입니다.
- **이론은 개요 수준입니다.** Completeness와 optimality를 기존 결과에 기대어 논증할 뿐, 형식적인 증명이나 수렴 속도는 없습니다.
- **시뮬레이션뿐이고** 데스크톱 RTX 4090에서만 실험했습니다. Goal은 정확한 pose가 아니라 영역입니다.

## 궁금할 만한 질문

**Q. 왜 tree를 통째로 버리나요? Tree를 유지하고 가지치기만 하면 안 되나요?**
논문은 발표된 AO-x를 그대로 따릅니다. 라운드마다 더 낮은 상한을 걸고 안쪽 planner를 새로 돌립니다. 이 방식이 여기서 자연스러운 이유를 우리는 이렇게 이해했습니다. 이전 tree의 node에는 stale한 무작위 선택으로 정해진 cost와 parent가 붙어 있고, rewiring이 없으니 이를 낮출 방법이 없습니다. 상한을 건 새 tree에는 그런 나쁜 가지가 애초에 들어갈 수 없습니다. 그 대가로 문제의 어려운 부분을 라운드마다 다시 찾아야 합니다. Tree를 유지하는 방식은 논문에서 시험하지 않았습니다.

**Q. 같은 GPU kinodynamic planner인 Kino-PAX와는 무엇이 다른가요?**
두 가지가 다릅니다. Kino-PAX는 asymptotically optimal하지 않고, PAKR는 AO-x 덕분에 그 성질을 가집니다. 그리고 Kino-PAX는 CUDA C로 작성되어 있고, PAKR는 XLA가 kernel 하나로 컴파일하는 일반 JAX 코드입니다. 한 라운드의 속도는 비슷하고(아홉 경우 중 다섯 경우에서 PAKR가 빠름), PAKR의 tree가 2–18배 작습니다. Near-optimal 버전인 Kino-PAX+도 있지만 비교하지 못했습니다.

**Q. B와 A는 정확히 무슨 역할이고 어떻게 정하나요?**
B는 iteration 한 번에 시뮬레이션하는 후보 edge의 수이고, A는 그중 parent 하나를 공유하는 edge의 수입니다. B/A가 nearest neighbor 탐색 횟수입니다. NN 탐색이 시간을 대부분 차지한다면(큰 tree, 큰 batch) A를 올립니다. 성공률이 떨어지거나 iteration 수가 늘어나면 A가 너무 큰 것입니다. 12D quadcopter에서는 B = 8k, A = 16이 가장 좋았고, 논문은 다른 문제에는 더 큰 A를 권합니다. 둘 다 컴파일할 때 정하는 상수여서 값을 바꿔 가며 시험하려면 매번 다시 컴파일해야 합니다.

**Q. Euclidean heuristic으로 가지치기해도 안전한가요?**
g + h로 가지치기하는 것은 h가 실제로 남은 cost를 과대평가하지 않을 때만 안전합니다. 같은 공간에서 잰 path 길이가 cost라면 직선 거리는 과대평가할 수 없습니다. Cost가 시간이면 속도와 단위에 따라 달라지는데, 논문은 이 문제를 다루지 않습니다. 우리 해석으로는, 시간 최적인 DynoBench 문제에서 이론적 보장이 성립하는지는 논문이 밝히지 않은 세부에 달려 있습니다. 다만 측정된 결과는 좋습니다.

**Q. 이론은 유지된다 해도, batch 하나만큼 늦어지는 것이 실제로는 손해 아닌가요?**
효율은 조금 잃습니다. 이번 batch에서 넣은 node는 다음 batch가 되어야 확장할 수 있습니다. 민감도 실험에서 A ≤ 16일 때 한 라운드는 iteration 10–36번이므로, 찾은 해의 깊이는 많아야 edge 그만큼입니다. Planner는 "세대" 수가 적은 것을 폭으로 메웁니다. 한 세대에 후보가 수천 개입니다. 이 방식이 통한다는 논문의 근거는 node 수입니다. 아홉 경우 모두에서 PAKR가 Kino-PAX보다 적은 node로 goal에 도달합니다.

**Q. 내 시스템에서 돌리려면 무엇이 필요한가요?**
Dynamics f(x, u)를 계산하는 JAX 함수(또는 JAX와 호환되는 시뮬레이터의 step 함수), batch로 처리하는 collision check, cost, goal 영역, 그리고 state와 control의 sampling 범위가 필요합니다. 그다음 N, B, A를 정하고 컴파일합니다. 코드는 github.com/CoMMALab/pakr에 있습니다. 보고된 시간은 모두 RTX 4090에서 잰 것입니다.

## 실전 관점

**주차 스택에서의 위치.** 이 목록의 GPU planning 논문 가운데 차에 가장 가까운 논문입니다. Unicycle 2는 속도와 회전 속도가 들어간 차량 state와 거의 같고, 첫 해가 1.4 ms에 나옵니다(SST\*는 398 ms). State를 (x, y, θ, 조향각)으로, control을 조향 속도로 둔 kinematic bicycle 모델을 쓰면 continuous curvature가 모델 구조에서 저절로 보장됩니다. TargetTree-RRT\*가 continuous-curvature path로 얻는 바로 그 성질이고, JAX 코드 몇 줄이면 됩니다. PAKR가 들어갈 자리는 target-tree planner에서 현재 pose와 target tree를 잇는 부분입니다. "Target tree의 node에 닿는 모든 state"를 goal로 정의하면 빠른 탐색은 PAKR가, 정밀한 마지막 접근은 target tree가 맡게 됩니다.

**실제 차에서 문제가 될 부분.**

- **정확한 목표 pose.** 무작위 forward propagation으로는 주차 칸 pose에서 몇 cm, 몇 도 이내에 도착하는 일이 거의 없습니다. Target tree를 goal로 쓰지 않으면 주차 정확도를 잃습니다.
- **좁은 입구.** 움직임 대부분이 충돌하는 곳에서는 무작위 control 수천 개가 도움이 됩니다. 하지만 AO-x가 다시 시작할 때마다 좁은 입구를 새로 찾아야 합니다. 좁은 공간용 anytime 주차 planner처럼 쓰려면 tree를 유지한 채 상한만 낮추는 편이 더 맞을 수 있습니다.
- **후진과 heuristic.** 기어가 sampling하는 control에 들어가야 합니다. Cost가 path 길이라면 Euclidean heuristic 대신 Reeds-Shepp 길이를 써야 합니다. Reeds-Shepp 길이는 kinematic 차량의 path 길이를 과대평가하지 않습니다.
- **탑재.** JAX는 시작할 때 컴파일이 필요하고 배열 크기가 고정됩니다. 보고된 숫자도 차량용 컴퓨터가 아니라 RTX 4090에서 잰 것입니다.

**일주일 안에 해 볼 실험.** 코드를 받아 옵니다. 기어와 조향 속도를 control로 갖는 bicycle 모델 propagator를 작성하고, 차 외곽을 원 몇 개로 근사해 주차장 occupancy grid와 충돌을 검사하고, target tree를 goal 집합으로 씁니다. 좁은 주차 칸 장면에서 첫 해까지의 시간, 그리고 50 ms와 100 ms 시점의 cost를 CPU 주차 planner와 비교합니다.

**논문 아이디어.** 저자들은 "무작위 sampling 대신 learned action proposal을 쓰는 것"을 향후 과제로 꼽습니다. 학습 기반 sampling 주차 planner(예를 들어 IROS 2023)와 같은 방향입니다. 좋은 trajectory가 있을 만한 곳을 제안하는 network를 여기서는 parent마다 control을 제안하는 데 쓰는 것입니다. 차량에만 해당하는 아이디어도 하나 있습니다. Kinematic 차량의 움직임은 시간을 거꾸로 돌려도 성립하므로, 주차 칸에서 propagation으로 키우는 backward tree도 forward tree만큼 쉽게 만들 수 있습니다. 주차를 위한 양방향 learned-proposal GPU kinodynamic planner는 아직 아무도 다루지 않은 주제입니다.

## 용어 정리

- **Kinodynamic planning**: 충돌 회피와 함께 시스템의 운동 방정식까지 만족하는 planning.
- **Two-point BVP**: 시스템을 주어진 한 state에서 다른 state로 정확히 보내는 control을 구하는 문제.
- **Forward propagation**: 기존 node에 control을 가하고 시뮬레이션한 결과로 tree를 키우는 방법.
- **Asymptotically optimal (AO)**: planning 시간이 늘어날수록 해의 cost가 최적값에 수렴하는 성질.
- **AO-x**: cost 상한을 낮춰 가며 다시 계획하는 방식으로, probabilistically complete한 planner를 AO로 만드는 wrapper.
- **Cost-to-come g / heuristic h**: start에서 node까지 온 cost / node에서 goal까지 남은 cost의 추정값.
- **Staleness**: 병렬 batch 안에서 새 node들이 서로를 볼 수 없어, 지난 시점의 tree를 기준으로 판단하게 되는 문제.
- **Branching factor (A)**: 선택한 parent node 하나에서 시도하는 무작위 control의 수.
