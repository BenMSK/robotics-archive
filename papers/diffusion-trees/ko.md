> **TL;DR** DiTree는 kinodynamic RRT의 루프를 그대로 두고 한 줄만 바꿉니다. 무작위 control을 넣어 보는 대신, diffusion 계열 policy(one-step flow matching)에게 짧은 action sequence를 받아 옵니다. Policy에는 확장할 node의 state, 목표, 그리고 node 주변만 잘라 낸 지도를 줍니다. 모든 edge는 여전히 dynamics로 시뮬레이션하고 충돌 검사를 거치므로 tree는 항상 실행 가능하고, RRT의 completeness 증명도 그대로 성립합니다. 미로 하나로만 학습했는데도 처음 보는 차량 시나리오 15개에서 120초 안에 73.3%를 풉니다. RRT는 45.0%, SST는 47.3%, 같은 policy를 단독으로 쓰면 46.0%입니다.

| 한눈에 보기 | |
|---|---|
| **과제** | Kinodynamic motion planning. 학습 때 본 적 없는 지도에서, 충돌이 없으면서 로봇의 dynamics도 지키는 trajectory 찾기 |
| **입력 → 출력** | 시작 state, 목표 영역, 전체 2D occupancy 지도, dynamics 모델 → 시뮬레이션한 action sequence를 edge로 갖는 tree와 시작에서 목표까지의 trajectory |
| **핵심 아이디어** | 주변 지도 조각을 조건으로 받는 diffusion / flow matching policy를 RRT의 action sampler로 쓰고, propagation과 충돌 검사는 고전 방식 그대로 둡니다 |
| **실험 환경** | 처음 보는 미로 지도 7개의 query 15개, 6D 동역학 차량(CarMaze)과 29D ant(AntMaze), query마다 20회, 제한 시간 120초. 소형 실차로 코너를 도는 실험 1개 |
| **대표 결과** | CarMaze 성공률 73.3%, 가장 좋은 baseline인 SST는 47.3%. AntMaze는 35.7%이고 policy 단독은 7.3%, RRT와 SST는 0% |
| **코드** | 프로젝트 페이지(sites.google.com/view/ditree)만 적혀 있고, 코드 공개 여부는 논문에 나와 있지 않습니다 |

## 왜 이 논문인가

Sampling-based planner를 실차에서 믿고 쓰는 이유는 하나입니다. 무엇을 돌려주든 그 결과는 시뮬레이션과 충돌 검사를 통과한 것입니다. 약점도 잘 알려져 있습니다. Control을 무작위로 고르는 kinodynamic planner는 어떤 운전자도 하지 않을 동작을 시험하는 데 시간을 대부분 씁니다.

Learned sampling 주차 planner는 이 문제를 state 쪽에서 풀어 왔습니다. Committed trajectory 분포를 학습하는 planner(IROS 2023)와 LA3T\*(T-ASE 2025)에서는 network가 좋은 trajectory가 **어디에** 있는지 알려 주고, planner가 그곳에서 state sample을 뽑습니다. 이 논문은 루프의 나머지 절반을 다룹니다. 고른 node에서 **어떤 control을 넣을지**입니다. Steering function이 없는 시스템에서는 "node A를 sample B에 연결한다"는 연산 자체가 불가능하고, control을 dynamics에 넣어 밀어 보는 방법으로만 tree를 키울 수 있습니다. 그런 시스템에서 이 문제가 중요합니다.

꼼꼼히 읽을 이유가 두 가지 더 있습니다. Policy를 미로 **하나**로만 학습한 뒤 창고, 복도, 더 큰 미로에서 시험하고, 어떤 설계 덕분에 그것이 가능한지 설명합니다. 그리고 실패를 숨기지 않습니다. 쉬워 보이는 복도 하나에서는 학습된 sampler가 기본 RRT보다 훨씬 못합니다.

## 먼저 알아둘 것

- **Kinodynamic motion planning (동역학 제약을 고려한 경로 계획, KMP).** 로봇의 state x에는 pose 말고도 다른 값이 들어 있고(차량이라면 속도, 조향각), state는 미분방정식 ẋ = f(x, u)에 따라 변합니다. u는 control (제어 입력)입니다. 유효한 계획은 control 신호이고, 그 신호로 만들어지는 trajectory가 시작점에서 출발해 목표 영역에서 끝나며 자유 공간을 벗어나지 않아야 합니다. 일반적으로 닫힌 형태의 해가 없습니다.
- **Steering function과 forward propagation.** RRT\* 같은 기하학적 planner는 두 state를 직선으로 잇거나, 차량이라면 Dubins / Reeds-Shepp / continuous-curvature 곡선으로 잇습니다. 이렇게 두 state를 정확히 이어 주는 함수가 steering function이고, 단순한 시스템 몇 가지에만 존재합니다. 이 함수가 없으면 planner가 할 수 있는 일은 control을 하나 골라 f를 잠깐 적분해 보고 로봇이 어디에 도착하는지 확인하는 것뿐입니다. 이것이 forward propagation입니다.
- **Kinodynamic RRT.** 무작위 state를 뽑고, tree에서 가장 가까운 node를 찾고, 무작위 control을 골라 그 node에서 forward propagation을 하고, 새 가지에 충돌이 없으면 tree에 넣습니다. 이 과정을 반복합니다. SST(Stable Sparse RRT)는 node를 가지치기하면서 최적 비용으로 수렴하는 친척 알고리즘입니다.
- **Diffusion policy와 flow matching.** Diffusion policy는 로봇이 관측한 것을 조건으로 받아 무작위 noise를 action sequence로 바꾸는 network입니다. Diffusion model은 noise를 여러 번에 걸쳐 조금씩 제거합니다. Flow matching (FM) 모델은 noise가 섞인 sample을 어느 방향으로 옮길지 알려 주는 velocity field를 학습하고, 대개 더 적은 step으로 충분합니다. 둘 다 같은 입력에 대해 서로 다른 좋은 답(기둥 왼쪽으로 돌기, 오른쪽으로 돌기)을 여러 개 낼 수 있습니다.
- **Probabilistic completeness (확률적 완전성, PC)와 full support.** 여유 공간이 있는 해가 존재할 때 반복 횟수가 늘어날수록 그 해를 찾을 확률이 1로 가면 그 planner는 PC입니다. RRT의 증명은 control sampler가 **full support**를 가져야 성립합니다. Control 공간의 아무리 작은 공이라도 뽑힐 확률이 0이 아니어야 한다는 뜻입니다.
- **Out-of-distribution (OOD).** 학습 데이터와 다른 시험 상황입니다. 여기서는 미로 하나로 학습한 policy를 다른 지도에서 시험하는 경우를 말합니다.

## 문제

| 접근 | 동작 방식 | 한계 |
|---|---|---|
| Kinodynamic sampling-based planner (RRT, SST) | 무작위 control, forward propagation, 충돌 검사 | 탐색에 아무 정보가 없습니다. 차량에서는 120초 예산을 거의 다 쓰고, 29D ant에서는 한 번도 성공하지 못합니다. |
| Trajectory 전체를 출력하는 diffusion planner | 길이가 고정된 trajectory를 denoising | 장애물 guidance와 후처리를 써도 충돌이 없다는 보장이 없습니다. Horizon을 미리 정해야 합니다. Action이 아니라 state를 예측하는 모델은 dynamics를 어길 수 있습니다. |
| Diffusion policy 단독 (DP) | Policy를 한 step씩 굴림 | 학습 지도와 다른 지도에서 급격히 실패합니다. 잘못된 rollout은 버리는 것 말고 방법이 없습니다. |
| 기존의 학습 policy + tree search (예: RL-RRT) | Tree 안에서 학습된 local controller 사용 | Policy가 장애물 정보를 받지 못하거나 시뮬레이션 LiDAR만 받습니다. RL-RRT 저자들도 처음 보는 미로에서 약하다고 인정했습니다. |

논문이 꼽는 순수 diffusion planning의 약점 네 가지는 기억해 둘 만합니다. DiTree는 이 네 가지를 하나씩 없애도록 설계되었습니다.

1. **충돌 회피 보장 없음** → DiTree는 모든 edge를 충돌 검사합니다.
2. **OOD 성능 저하** → 전역 탐색은 tree가 맡고, policy에는 국소적인 질문만 합니다.
3. **고정 horizon** → 목표에 닿을 때까지 tree가 edge를 계속 붙입니다.
4. **미분 제약 없음** → Policy가 action을 출력하고, 그 action을 dynamics 모델에 통과시킵니다.

## 핵심 아이디어

Planner의 뼈대는 두고 주사위만 바꿉니다. 일반적인 tree planner(논문의 Algorithm 1)에는 "action을 고른다"는 줄이 있습니다. RRT는 이 줄을 균등 분포의 무작위 control로 채웁니다. DiTree는 학습된 조건부 분포에서 뽑은 sample로 채웁니다.

```
u_1:N  ~  p( u_1:N | x_near, x_target, X_obs_near )
```

풀어 쓰면, 확장할 tree node(`x_near`), 가고 싶은 곳(`x_target`), node 근처의 장애물(`X_obs_near`)에 따라 달라지는 분포에서 action N개의 sequence를 뽑는다는 뜻입니다.

![Figure 1. 학습 데이터에 없던 미로에서 ant 로봇에 대해 만든 DiTree search tree. 휘어진 선분 하나가 tree edge 하나이고, diffusion policy가 만든 뒤 시뮬레이션한 결과입니다. 같은 node에서 서로 다른 방향으로 가지가 뻗는 점을 보세요. (논문 그림)](fig1.jpg)

**비유.** 처음 가 본 건물에서 길을 찾는다고 해 봅시다. 꼼꼼한 측량사(RRT)는 걸어 본 복도를 빠짐없이 약도에 그려 두지만, 갈림길마다 주사위를 굴려 방향을 정합니다. **다른** 건물에서 일하던 택배 기사(policy 단독)는 빠르고 자신 있게 걷지만, 감이 틀리면 막다른 곳에 들어가 입구부터 다시 시작해야 합니다. DiTree는 약도 위의 지점마다 택배 기사에게 "여기서는 어느 쪽으로 가시겠어요?"라고 묻는 측량사입니다. 알려 준 구간을 직접 걸어 정말 지나갈 수 있는지 확인하고, 확인된 구간만 약도에 그립니다. 조언이 틀려도 잃는 것은 구간 하나이지 전체 여정이 아닙니다.

| | Kinodynamic RRT | Diffusion policy 단독 | DiTree |
|---|---|---|---|
| Control을 고르는 주체 | 균등 무작위 | Policy | Policy |
| 탐색한 state의 기억 | Tree | 없음 (시작점에서 다시) | Tree |
| 충돌 없는 결과 | 구조상 보장 | 운 좋게 rollout이 그럴 때만 | 구조상 보장 |
| Completeness 보장 | 있음 | 없음 | 있음 (Theorem 1) |

## 작동 방식

```flow
1. 전문가 데이터 수집 | 지도는 하나뿐입니다. 차량은 A\* path를 PD controller로 추종한 주행, ant는 기존 D4RL 데이터셋.
2. Policy 학습 | UNet flow matching 모델이 state, 상대 목표, 주변 occupancy 조각을 받아 action sequence를 학습합니다.
3. Node 선택 | RRT와 같습니다. 무작위 state를 뽑고 가장 가까운 tree node x_near를 고릅니다.
4. Action sampling | Target은 목표(85%) 또는 무작위 state(15%). Denoising 한 번으로 action sequence를 얻습니다.
5. Propagation과 재sampling | Action을 시뮬레이션하고, 주변 지도를 다시 자르고, policy에 다시 묻습니다. Edge 길이가 64 step이 될 때까지 반복합니다.
6. 검사 후 추가 | 충돌이 없는 edge만 tree에 넣습니다. 목표에 닿거나 시간이 끝날 때까지 3단계부터 반복합니다.
```

![Figure 2. DiTree의 반복 한 번. 왼쪽: 확장할 tree node를 고르고(파란 빛) 그 주변 지도를 잘라 냅니다. 가운데: 잘라 낸 지도를 encoding해 node의 state, 목표와 함께 denoising network(UNet)의 조건으로 넣으면 Gaussian noise가 action sequence로 바뀌고, 이 sequence가 dynamic model과 충돌 검사를 거칩니다. 오른쪽: 새 edge가 tree에 추가됩니다. 초록 점은 시작, 빨간 점은 목표입니다. (논문 그림)](fig2.jpg)

### 1단계: 전문가 데이터 수집

로봇마다 데이터셋이 따로 있고, 둘 다 같은 지도 하나(D4RL의 "Large" AntMaze)에서 나옵니다.

- **Ant.** D4RL benchmark에 전문가 trajectory가 이미 들어 있습니다.
- **차량.** CarMaze는 저자들이 직접 만든 환경이라 데이터도 직접 만듭니다. 이산화한 격자에서 A\*로 path를 계획하고, PD controller로 차량 dynamics를 통해 그 path를 주행한 뒤, 충돌이 없었던 주행만 남깁니다.

장애물에 가까운 state는 학습 데이터에서 걸러 냅니다. 논문의 표현으로는 "relevant planning behaviors"를 유도하기 위해서입니다. 실제 효과는 policy가 벽에서 여유를 두는 습관을 배운다는 것이고, 뒤에 나오는 실차 실험에서 이 효과가 드러납니다. 데이터셋 크기는 논문에 나와 있지 않습니다.

### 2단계: Policy 학습

Policy는 UNet backbone을 쓰는 flow matching 모델입니다. 학습은 RTX 3090 한 장에서 2시간 걸립니다. 조건으로 들어가는 입력은 세 가지입니다.

1. 로봇의 현재 state (`x_near`)
2. Target state. 학습 중에는 항상 그 시나리오의 목표입니다.
3. 로봇 주변의 local occupancy grid

"한 번 학습해 어디서나 계획한다"는 주장이 그럴듯해지는 이유는 다음 두 가지 선택에 있습니다.

- **Target을 로봇 기준 상대 좌표로 표현합니다.** Policy는 전역 좌표를 보지 않으므로, 로봇이 지도의 어디에 있는지나 지도가 어느 쪽으로 돌아가 있는지에 따라 행동이 달라지지 않습니다.
- **가까운 장애물만, 로봇 좌표계로 보여 줍니다.** 임의의 장면에 있는 **모든** 장애물에 반응하도록 학습하려면 크고 다양한 데이터셋이 필요합니다. 반면 벽의 일부를 잘라 낸 모습은 미로든 창고든 복도든 비슷합니다. 대가는 policy가 근시안이 된다는 것이고, 멀리 내다보는 추론은 tree가 맡아야 합니다.

잘라 내는 영역의 크기, grid 해상도, 한 번에 예측하는 action 묶음의 길이, network 크기는 논문에 나와 있지 않습니다. Transformer backbone은 hyperparameter에 민감하다는 이유로 future work로 남겼습니다.

### 3단계: Node 선택

이 단계는 일부러 바꾸지 않았습니다. DiTree는 RRT의 규칙을 그대로 씁니다. State 공간에서 무작위 state `x_rand`를 뽑고 가장 가까운 tree node `x_near`를 고릅니다(SciPy의 KD-tree로 nearest-neighbour 검색). Ant에서는 거리를 (x, y) 위치만으로 계산합니다. 나머지 27개 state 차원이 "로봇이 어디 있는가"를 덮어 버리지 않게 하려는 것입니다.

왜 이 단계는 무작위로 둘까요? Tree가 탐색하지 않은 영역으로 퍼져 나가게 하는 것이 바로 이 규칙이고(RRT의 Voronoi bias), 아래 completeness 증명의 세 요소 중 하나이기도 합니다.

### 4단계: Action sequence sampling

**Target 정하기.** 시험 시점에는 policy에 항상 진짜 목표를 주지는 않습니다. 일정 확률로 target을 무작위로 뽑은 state `x_rand`로 바꿉니다(논문은 3단계의 무작위 state와 같은 기호를 씁니다). 이 비율을 조절하는 값을 논문은 **diffusion goal bias (DGB)** 라고 부르고 85%를 씁니다. Ablation을 읽어 보면 확장의 85%는 진짜 목표를, 15%는 무작위 state를 조건으로 준다는 뜻입니다. 항상 "목표로 가라"는 말만 듣는 policy는 비슷한 action을 계속 제안합니다. 가끔 "저쪽으로 가 봐라"고 하면 다른 가지가 생깁니다.

**Action 생성.** Flow matching 모델은 velocity field v_θ(u, t)를 정의합니다. 시간 t = 0의 Gaussian noise u_0에서 출발해 이 field를 따라 t = 1까지 가면 sample u_1에 도착합니다. 수치적으로는 Euler step으로 계산합니다(논문의 Eq. 1).

```
u_(t+Δt) = u_t + v_θ(u_t, t) · Δt
```

현재 sample을 network가 가리키는 방향으로 조금 옮긴다는 뜻입니다. Step이 ℓ번이면 Δt = 1/ℓ입니다.

DiTree는 step을 **한 번**만 씁니다. Δt = 1이므로 생성 전체가 `u_1 = u_0 + v_θ(u_0, 0)`, 즉 network 호출 한 번입니다. 숫자 하나로 보면 이렇습니다(이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다). 어떤 조향 변화율 항목의 noise가 u_0 = 0.3이고 network 출력이 v = 0.5이면 action은 0.8입니다. 16 step이라면 network를 16번 호출하고, 매번 예측한 velocity의 16분의 1만큼만 sample을 옮깁니다. Sample은 더 정확해지지만 비용이 16배입니다.

### 5단계: Propagation, 그리고 도중의 재sampling

뽑은 action을 하나씩 dynamics 모델에 넣고, 각 action을 시간 간격 dt 동안 유지합니다. Policy는 주변 지도 조각만 보기 때문에, DiTree는 edge 안에서 policy를 **model predictive control (MPC) 방식**으로 씁니다. Action 몇 개를 실행한 뒤 새 위치에서 지도를 다시 자르고 policy에 다시 묻습니다. 그래서 edge는 policy의 시야보다 훨씬 길어질 수 있습니다. Propagation은 미리 정한 **propagation duration**에서 멈추고, 주 실험에서는 action 64 step입니다.

차량의 dynamics 모델인 single-track dynamic model을 보면 "무작위 control"이 왜 이렇게 나쁜 전략인지 알 수 있습니다. State는 (x, y, ψ, v, D, δ), 즉 위치, heading, 속도, throttle, 조향각입니다. Control은 throttle과 조향의 **변화율** (Ḋ, δ̇)입니다.

```
ẋ = v · cos(ψ + c1·δ)        ẏ = v · sin(ψ + c1·δ)
ψ̇ = v · c2 · δ               v̇ = (F_x / m) · cos(c1·δ)
F_x = (c_m1 − c_m2·v)·D − c_r2·v² − c_r0·tanh(c_r3·v)
```

풀어 쓰면 이렇습니다. 차는 heading에 조향에 비례하는 slip 항을 더한 방향으로 움직입니다. 속도가 빠르고 조향각이 클수록 heading이 빨리 돕니다. 속도는 구동력 F_x에 따라 변하고, F_x는 속도가 오를수록 줄어드는 모터 gain에 throttle을 곱한 값에서 속도 제곱에 비례하는 저항과 정적 구름 저항을 뺀 값입니다. Planner가 조절하는 것은 throttle과 조향이 얼마나 빨리 변하는지뿐이라 핸들이 순간적으로 튈 수 없습니다. 무작위 δ̇를 잠깐 넣어서는 거의 아무것도 바뀌지 않고, 제대로 된 회전에는 일관된 변화율의 sequence가 필요합니다. 주행 데이터로 학습한 policy가 만들어 내는 것이 바로 그런 sequence입니다. c1, c2, c_m1 같은 상수 값은 논문에 없고, 가져다 쓴 참조 구현의 기본값을 사용했다고만 합니다.

### 6단계: 검사 후 추가, 그리고 여전히 complete한 이유

충돌 검사는 로봇을 구 여러 개로 모델링하고 가까운 occupancy cell과 겹치는지 확인합니다. Edge 위의 state 중 하나라도 충돌하면 edge 전체를 버립니다. 충돌이 없으면 끝 state가 새 node가 됩니다. Node가 목표 영역에 들어오면 루프가 끝납니다.

**Theorem 1 (completeness).** Dynamics가 Lipschitz 연속이고 action sampler가 full support를 가지면, RRT 기반 DiTree는 robust한 문제라면 어떤 것이든 다음 값 이상의 확률로 해를 찾습니다.

```
1 − a · e^(−b·k)
```

k는 반복 횟수이고 a, b > 0은 상수입니다. 해를 **찾지 못할** 확률이 반복 횟수에 따라 지수적으로 줄어든다는 뜻입니다. 숫자로 읽어 보면(우리가 넣은 숫자이고 논문 값이 아닙니다) a = 1, b = 0.01일 때 k = 500번 반복 후의 하한은 1 − e^(−5) ≈ 0.993입니다.

**증명의 흐름.** Kinodynamic RRT의 기존 증명을 재사용합니다. 여유 공간이 있는 해 trajectory를 하나 잡고, 그 위에 같은 시간 간격으로 landmark state x_0 … x_m을 놓고, 각각의 주위에 작은 공을 둡니다. Tree는 공 i에서 공 i+1로 건너가야 합니다. 한 번의 반복에서 이 건너뛰기가 성공할 확률은 최소한 다음과 같습니다.

```
ρ_i = p_x · p_t · p_u
```

- p_x: 확장하려고 고른 node가 공 i 안에 있을 확률입니다. Node 선택에만 달려 있고, DiTree는 node 선택을 바꾸지 않았습니다.
- p_t: Propagation 시간이 적절한 구간에 들어갈 확률입니다. 이것도 그대로입니다.
- p_u: 뽑은 control이 해의 기준 control에 충분히 가까울 확률입니다. RRT에서는 균등 sample이 control 공간의 작은 공 안에 떨어질 확률입니다. DiTree에서는 sequence의 action N개가 모두 그 공 안에 들어와야 하므로 p_u는 그런 확률 N개의 곱입니다. Policy가 full support를 가질 때에만 이 값이 양수입니다.

**Diffusion model이 full support를 갖는 이유.** Sample은 u_1 = T(u_0)입니다. u_0는 Gaussian noise이고 T는 velocity field를 적분해 얻는 사상입니다. Gaussian은 모든 열린 집합에 양의 확률을 주고, field가 Lipschitz이고 매끄러우면 T는 자기 치역 위로의 연속인 가역 사상입니다. 그러므로 출력 공간의 어떤 공으로 들어가는 noise 값들의 집합은 열려 있고 확률이 양수입니다. 확률적인(SDE) sampler에서는 마지막 step에서 Gaussian noise가 더해지므로 같은 결론이 바로 나옵니다. 이 조건을 엄밀히 만족하지 않는 모델이라면 출력에 작은 Gaussian noise를 더해 회복할 수 있다고 논문은 덧붙입니다.

이 보장이 주는 것은 "언젠가는"이지 "빨리"가 아닙니다. 우리 해석으로는, OOD 장면에서 policy가 해에 필요한 control에 아주 작은 확률만 줄 수 있고, 그러면 상수 b가 매우 작아져 120초 예산에 대해서는 이 보장이 알려 주는 것이 거의 없습니다. 아래의 Corridor 결과가 구체적인 사례입니다.

**Asymptotic optimality (점근적 최적성).** RRT는 path 품질을 보장하지 않습니다. 논문은 보장을 얻는 방법을 개략적으로 설명합니다. 누적 비용을 state 차원 하나로 추가한 것 말고는 RRT와 같은 AO-RRT 위에 DiTree를 올리면 같은 논리가 적용됩니다. SST에는 별도의 증명이 필요하고 future work로 남겼습니다. 둘 다 구현하거나 실험하지는 않았습니다.

## 예시로 따라가기

**Part 1. 주차장 통로에서의 반복 한 번.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 지도는 주차장이고, 차는 통로에 있으며, 목표는 25 m 떨어진 코너 너머에 있습니다.

| 단계 | 일어나는 일 |
|---|---|
| 선택 | `x_rand`가 옆 통로에 떨어집니다. 가장 가까운 tree node는 x_near = (x 12.0 m, y 3.0 m, ψ 0°, v 1.5 m/s, D 0.2, δ 0)입니다. |
| Target | 무작위로 뽑은 값이 0.41로 0.85보다 작으므로 policy에 진짜 목표를 줍니다. 차 좌표계로 표현하면 앞으로 20 m, 왼쪽으로 15 m입니다. |
| 관측 | 차 주변의 occupancy grid를 잘라 차 좌표계로 회전시킵니다. 오른쪽에 기둥들이 있고 왼쪽 앞에 열린 공간이 있습니다. |
| Sampling | Gaussian noise가 network 호출 한 번을 거쳐 (Ḋ, δ̇) 쌍의 sequence가 됩니다. 조향 변화율이 한동안 양수였다가 음수가 되고, throttle은 살짝 올라갑니다. |
| Propagation | Single-track model이 action을 적분합니다. 도중에 지도 조각을 새로 자르고 policy에 다시 묻습니다. 64 step 뒤 차는 6 m 더 나아간 x_new에 있고, 열린 공간 쪽으로 35° 돌아가 있습니다. |
| 검사 | Edge 위의 모든 state를 grid와 비교합니다. 충돌이 없으므로 x_new와 edge가 tree에 들어갑니다. |

같은 node를 다시 확장하면서 이번에는 오른쪽의 무작위 state를 조건으로 주면 policy가 다른 sequence를 돌려주고, 같은 자리에서 두 번째 가지가 생깁니다. RRT였다면 무작위 (Ḋ, δ̇) 한 쌍을 edge 내내 적용했을 것이고, 아마 기둥 쪽으로 천천히 흘러갔을 것입니다.

**Part 2. 논문의 실제 시나리오 두 개: 이긴 경우와 진 경우.** **Warehouse 1**(차량)에서 RRT는 시도의 50%, SST는 55%에서 성공하고, 성공할 때 약 90초가 걸립니다. Policy 단독은 한 번도 성공하지 못합니다. DiTree는 95%에서 성공하고 평균 21.7초가 걸리며, trajectory도 더 짧습니다(30.80, RRT는 37.31). Tree와 policy가 각자는 실패하고 함께 쓰면 성공하는 경우입니다.

**Corridor**는 반대입니다.

![Appendix D.1.2의 Corridor 패널(논문에 figure 번호가 없습니다). Corridor 시나리오(차량)의 결과입니다. 왼쪽 위: 탐색 시간에 따른 성공 비율. 주황색 DiTree 곡선은 10% 근처에 머물고 RRT, SST, DP는 모두 100%에 도달합니다. 왼쪽 아래: 지그재그 통로 지도이고 흰색이 차, 빨간색이 목표입니다. 표를 보면 DiTree가 드물게 찾은 해는 DP만큼 짧고(8.47, DP는 8.42) RRT(14.77)보다 훨씬 짧습니다. (논문 그림, appendix D.1.2)](fig8.jpg)

위 Corridor 패널에서 지도는 짧은 지그재그 통로입니다. RRT, SST, policy 단독은 모두 100%에 도달합니다. DiTree는 10%입니다. 저자들이 search tree를 들여다보니, 대부분의 node가 충돌 없이는 목표로 갈 수 없는 configuration에 도달해 있었습니다. 그런 node가 선택될 때마다 반복 한 번이 낭비됩니다. 우리 해석은 이렇습니다. Policy는 목표를 향해 빠르고 과감하게 달리고, 64 step짜리 edge는 충돌은 없지만 가망이 없는 state에서 끝납니다. 그런데 그 node들이 목표 쪽에 가장 가깝기 때문에 RRT의 nearest-node 규칙이 계속 그것들을 고릅니다. RRT에는 가지치기가 없어서 이런 함정을 치워 주는 장치가 없습니다.

## 결과

**실험 구성.** 처음 보는 지도 7개(Race, Warehouse, Corridor, Huge, Large, XL, Smiley)에서 시작-목표 query 15개를 만듭니다. 방법마다 query당 20회씩, 제한 시간 120초로 실행하므로 시도 한 번이 5%p입니다. **Success rate (SR)** 는 충돌 없는 path를 돌려준 시도의 비율입니다. **Runtime (RT)** 은 성공한 시도만의 평균 계획 시간입니다. Baseline은 OMPL(C++)의 RRT와 SST, 그리고 **DP**입니다. DP는 같은 policy checkpoint를 단독으로 쓰는 방법으로, rollout 하나가 충돌 없이 목표에 닿을 때까지 시작점에서 반복해서 rollout합니다. DiTree 자체는 Python으로 구현했습니다. 모든 실험은 RTX 3090에서 돌렸습니다.

![Figure 3. 왼쪽 위: 유일한 학습 지도(D4RL Large). 나머지는 처음 보는 시험 지도로, 빽빽한 Huge 미로부터 트인 Warehouse, 짧은 Corridor까지 있고 오른쪽 아래는 실차 트랙입니다. 흰 사각형이 차, 빨간 점이 목표입니다. (논문 그림)](fig3.jpg)

**CarMaze, success rate (%)**

| 시나리오 | RRT / SST | DP | DiTree |
|---|---|---|---|
| Race | 0 / 0 | 5 | **45** |
| Warehouse 1 | 50 / 55 | 0 | **95** |
| Warehouse 2 | 20 / 65 | 100 | 100 |
| Warehouse 3 | 95 / 90 | 70 | **100** |
| Corridor | **100 / 100** | **100** | 10 |
| Huge 1 | 35 / **50** | 0 | 5 |
| Huge 2 | 50 / 50 | 100 | 100 |
| Huge 3 | 95 / 85 | 0 | **100** |
| Large 1 | 65 / 50 | 100 | 100 |
| Large 2 | 0 / 0 | 5 | **45** |
| XL 1 | 50 / 55 | 30 | **75** |
| XL 2 | 0 / 0 | 0 | **65** |
| XL 3 | 0 / 0 | 0 | **60** |
| Smiley 1 | 15 / 10 | 80 | **100** |
| Smiley 2 | 100 / 100 | 100 | 100 |
| **평균** | 45.0 / 47.3 | 46.0 | **73.3** |

**CarMaze, 성공한 시도의 평균 runtime (s)**

| 시나리오 | RRT / SST | DP | DiTree |
|---|---|---|---|
| Race | – / – | 93.5 | 40.3 |
| Warehouse 1 | 90.2 / 95.1 | – | 21.7 |
| Warehouse 2 | 91.2 / 98.4 | 23.2 | 9.3 |
| Warehouse 3 | 65.5 / 68.3 | 51.0 | 31.3 |
| Corridor | 66.8 / 57.1 | 24.2 | 44.2 |
| Huge 1 | 88.2 / 70.5 | – | 115.2 |
| Huge 2 | 58.6 / 56.7 | 0.5 | 4.0 |
| Huge 3 | 61.0 / 50.5 | – | 14.0 |
| Large 1 | 91.2 / 95.6 | 2.1 | 19.9 |
| Large 2 | – / – | 12.9 | 41.7 |
| XL 1 | 79.0 / 79.9 | 33.2 | 50.7 |
| XL 2 | – / – | – | 43.0 |
| XL 3 | – / – | – | 51.0 |
| Smiley 1 | 95.4 / 71.7 | 51.4 | 8.6 |
| Smiley 2 | 31.0 / 29.6 | 0.7 | 5.1 |
| **평균** | 67.3 / 66.2 | 20.7 | 23.3 |

**AntMaze, success rate % (평균 runtime s).** RRT와 SST는 모든 시나리오의 모든 시도에서 실패했습니다.

| 시나리오 | DP | DiTree |
|---|---|---|
| Race | 0 | **30** (87.7) |
| Warehouse 1 | 0 | **45** (87.2) |
| Warehouse 2 | 0 | **25** (94.3) |
| Warehouse 3 | 0 | **10** (106.3) |
| Corridor | 60 (47.4) | **100** (19.1) |
| Huge 1 | 0 | **50** (62.2) |
| Huge 2 | **35** (66.0) | 20 (20.3) |
| Huge 3 | 5 (19.6) | **80** (51.6) |
| Large 1 | 10 (74.4) | **50** (66.6) |
| Large 2 | 0 | **20** (63.2) |
| XL 1 | 0 | **60** (66.2) |
| XL 2 | 0 | 0 |
| XL 3 | 0 | 0 |
| Smiley 1 | 0 | **15** (97.3) |
| Smiley 2 | 0 | **30** (74.9) |
| **평균** | 7.3 (54.5) | **35.7** (59.4) |

![Figure 4의 왼쪽과 가운데. 탐색 시간에 따라 전체 시도 중 풀린 비율을 15개 시나리오에 대해 평균한 것입니다. 왼쪽(차량): DiTree(주황)는 약 15초 안에 50%를 넘고(그래프에서 읽은 값) 73%로 끝납니다. DP(갈색)는 빨리 시작하지만 46% 근처에서 평평해지고, RRT와 SST는 천천히 올라 비슷한 수준에 도달합니다. 가운데(ant): RRT와 SST는 0에 머뭅니다. (논문 그림)](fig4.jpg)

숫자를 읽는 법:

- **이득은 어려운 지도에서 나옵니다.** Race, Large 2, XL 2, XL 3에서 고전 planner는 하나도 풀지 못하고 policy 단독은 0–5%를 풉니다. DiTree는 45–65%를 풉니다. 길고 구불구불한 query들이라 rollout은 올바른 결정을 연달아 여러 번 내려야 하고, 무작위 control은 반복이 너무 많이 필요합니다.
- **Policy 단독은 모 아니면 도입니다.** DP는 차량 시나리오 5개에서 100%이고 7개에서 0–5%입니다. 되는 곳에서는 단연 가장 빠릅니다(Huge 2에서 0.5초, DiTree는 4.0초). Tree는 쉬운 경우에는 시간을 더 쓰고, 나머지 경우에 그 값을 합니다.
- **DiTree는 차량에서 두 번 집니다.** Corridor(10% 대 100%)와 Huge 1(5%, SST는 50%)입니다. Ant에서는 Huge 2를 DP에게 내주고(20% 대 35%), XL 2와 XL 3에서는 하나도 풀지 못합니다.
- **논문의 요약 숫자가 자기 표와 정확히 맞지는 않습니다.** Abstract는 "평균 30% 높은 성공률"이라고 하고, 본문은 차량 26%, ant 28%라고 합니다. 표로 계산하면 차량에서 가장 좋은 baseline보다 73.3 − 47.3 = 26.0%p, ant에서 35.7 − 7.3 = 28.4%p 높습니다. 본문은 또 DiTree가 "고전 SBP보다 4배 빠르다"고 하지만 표의 평균으로는 67.3 / 23.3 ≈ 2.9배입니다. 그리고 runtime은 성공한 시도만 평균하므로, 서로 다른 시도를 푼 방법들은 같은 문제에서 시간을 잰 것이 아닙니다.
- **Path가 RRT보다 짧습니다.** 논문은 25–50% 짧다고 합니다. Figure 4(오른쪽)에서 RRT 길이 대비 평균 비율은 DiTree와 DP가 60%를 조금 넘고 SST가 90%를 넘습니다(그래프에서 읽은 값). 길이가 짧은 이유는 전문가 데이터에 있고, tree 안에 최적화가 있어서가 아닙니다.

![Figure 4의 오른쪽. 같은 시나리오에서 RRT 길이 대비 평균 trajectory 길이의 백분율입니다(차량). y축은 0–100%이고 격자선은 25% 간격입니다. SST는 RRT와 비슷하고 DP와 DiTree는 확실히 짧습니다. (논문 그림)](fig5.jpg)

**Ablation** (별도의 validation 시나리오에서 수행했고, 어떤 시나리오인지는 논문에 없습니다).

![Figure 5의 왼쪽 패널. Diffusion goal bias. DGB 0(빨강, 항상 무작위 state를 조건으로 줌)과 DGB 85(보라)가 75–78% 부근으로 가장 높게 끝나고, 그 사이 값들과 DGB 1(주황, 항상 목표)은 50–56% 근처에서 끝납니다. 그래프에서 읽은 값입니다. (논문 그림)](fig6.jpg)

- **Diffusion goal bias.** 0%와 85%에서 성공률이 가장 높습니다. 논문의 설명으로는 복잡한 시나리오는 탐색이 많아지는 0%가 유리하지만 단순한 시나리오에서는 trajectory가 훨씬 길어지므로 85%를 씁니다. 논문에서 DGB를 정의한 문장은 `x_rand`를 조건으로 주는 비율처럼 읽히지만, 이어지는 논의("85%는 목표를 향한 빠른 확장을 촉진")는 DGB가 목표를 조건으로 주는 비율이어야 말이 되고, 그러면 범례의 "DGB 1"은 100% 목표입니다. 우리는 이 해석을 따릅니다.

![Figure 5의 가운데 패널. Sample 하나당 denoising 반복 횟수. y축은 왼쪽 패널과 같은 success rate입니다(0–100%, 격자선 25% 간격). 반복 1회(빨강)가 전 시간 구간에서 가장 좋고 16회(주황)가 확실히 가장 나쁩니다. (논문 그림)](fig7.jpg)

- **Denoising 반복 횟수.** 1 step이 가장 좋고 16 step이 가장 나쁩니다. Step이 많을수록 action이 좋아지는 일반적인 diffusion policy와 반대입니다. Tree 안에서는 다듬어진 제안보다 빨리 도착하는 거친 제안이 더 쓸모 있습니다. Tree가 여러 개를 시험해 볼 수 있기 때문입니다.
- **Propagation duration.** 32, 64, 128 step 고정, 32–128 사이의 무작위 값, 그리고 node를 다시 방문할 때마다 edge를 줄이는 schedule(128 → 96 → 64)을 비교했습니다. 64 고정이 "근소한 차이로" 가장 좋았습니다.
- **시간이 쓰이는 곳.** RRT와 SST는 전형적인 시나리오에서 계획 1분당 충돌 검사를 약 798.6k번 수행하고, DiTree는 10.5k번 수행합니다. DiTree는 runtime의 94.34%를 policy inference에 씁니다. 병목이 기하 연산에서 network로 옮겨 갔습니다.

**실차.** 소형 차량이 트랙의 급한 코너를 돕니다(Figure 3의 오른쪽 아래). DiTree로 trajectory 10개, RRT로 10개를 계획하고, 모델 파라미터는 system identification 없이 기본값을 씁니다. 각 trajectory를 cubic spline으로 다듬어 pure-pursuit controller로 추종하고, state 추정에는 OptiTrack motion capture를 씁니다.

![Figure 7(10회 중 처음 6회). 실차에서의 DiTree. 빨강은 계획한 path, 파랑은 실제 주행한 path입니다. 계획은 트랙 가운데를 지나는 매끄러운 곡선 하나이고, 차는 벽에 닿지 않고 그 계획을 따라갑니다. 축 단위는 m입니다. (논문 그림)](fig9.jpg)

![Figure 8(10회 중 처음 6회). 같은 트랙에서의 RRT. 계획한 path(빨강)가 흔들리고 고리를 그리며, 실제 주행(파랑)은 그 path를 따라가지 못합니다. 노란 X는 충돌입니다. Trajectory 1과 6만 충돌 없이 끝납니다. (논문 그림)](fig10.jpg)

| | RRT | DiTree |
|---|---|---|
| 충돌이 한 번 이상 있었던 주행 (10회 중) | 8 | 0 |
| 계획한 path와의 평균 편차 | 0.5 m | 0.28 m |

두 planner 모두 충돌 없는 계획을 돌려주므로, 이 실험은 계획이 얼마나 추종하기 쉬운지를 본 것입니다. RRT의 무작위 control edge는 단순한 controller가 벽 근처에서 따라가지 못하는 path를 만듭니다. DiTree의 edge는 전문가 데이터의 매끄러움과 벽과의 여유를 물려받습니다.

## 한계

저자들이 밝힌 것:

- **지도를 전부 안다고 가정합니다.** 계획 시점에 모든 장애물과 그 형상을 안다고 봅니다. 동적인 장면이나 일부만 관측되는 장면은 다루지 않습니다.
- **Dynamics가 근사입니다.** Planner의 보장은 모델에 대해 성립하고 실제 로봇에 대해서는 성립하지 않습니다.
- **2D occupancy grid만 다룹니다.**
- **전문가 시연이 필요합니다.**
- **병렬화하지 않은 최소한의 Python 구현입니다.** Batch inference를 활용하지 못합니다.

우리가 본 것:

- **실시간과는 거리가 멉니다.** 성공한 차량 계획의 평균 시간이 RTX 3090에서 4–51초이고(Huge 1은 115초) 제한 시간이 120초입니다. 차량에서 중요한 것은 시간 대 성공률 곡선인데, Figure 4에서 DiTree가 차량 시도의 절반을 푸는 데 약 15초가 걸립니다(그래프에서 읽은 값).
- **성공률이 100%에 한참 못 미칩니다.** 차량 73%, ant 36%입니다. Ant에서는 시나리오 두 개가 0%로 남습니다.
- **학습된 sampling이 무작위보다 나쁠 수 있습니다.** Corridor와 Huge 1이 그 예입니다. 균등 control로 되돌아가는 장치도, 함정에 빠진 node를 가지치기하는 장치도 없습니다. 저자들은 가지치기와 더 나은 node 선택을 해결책으로 언급하지만 실험하지는 않았습니다.
- **보장이 실제로는 약합니다.** Probabilistic completeness는 해가 언젠가 나온다는 말일 뿐입니다. 또 full support 논증은 연속적인 flow에 대한 것인데, 구현은 Euler step 한 번을 쓰고 action에도 아마 범위 제한이 있을 것입니다. 그 경우에도 필요한 모든 control에 도달할 수 있는지는 출력에 noise를 더한다는 언급 말고는 다루지 않습니다. 이 부분은 우리 해석입니다.
- **평가 규모가 작습니다.** Query당 20회(시도 한 번이 5%p)이고, 실차 실험은 motion capture가 있는 코너 하나입니다.
- **구현 조건이 다릅니다.** OMPL의 C++ planner를 Python binding과 환경의 `step()` 함수로 구동하는데, 이 때문에 얼마나 느려지는지는 측정하지 않았습니다.
- **빠진 세부 사항.** 데이터셋 크기, 잘라 내는 지도 크기, grid 해상도, time step, action 묶음 길이, network 크기, 목표 허용 오차, validation 시나리오가 나와 있지 않습니다. 이론 절에서 논의한 최적 planner(AO-RRT, SST backbone)는 실험하지 않았습니다.

## 궁금할 만한 질문

**Q. Policy가 이미 주행할 수 있는데 왜 tree로 감쌀까요?**
단독으로는 기억도 보장도 없기 때문입니다. DP baseline은 같은 checkpoint, 같은 dynamics, 같은 충돌 검사를 쓰지만 rollout마다 시작 state에서 출발합니다. 한 번 잘못 꺾으면 rollout 전체가 낭비됩니다. 그래서 차량 시나리오 5개에서 100%이고 7개에서는 5% 이하입니다. Tree가 있으면 지금까지 도달한 어느 state에서든 탐색을 이어갈 수 있고, 무작위 state를 겨냥한 15%의 확장은 목표만 보는 policy가 절대 시도하지 않을 가지를 만들어 냅니다.

**Q. Denoising 한 번이 열여섯 번보다 좋은 이유는 무엇인가요?**
Planner는 정해진 시간 안의 성공 여부로 평가받고, 그 시간의 94%가 inference에 들어갑니다. 16 step이면 sample 하나의 비용이 대략 16배가 되어 tree가 얻는 edge가 훨씬 적어집니다. 또 모든 edge는 시뮬레이션과 충돌 검사로 검증되므로, 거친 sample 때문에 잘못된 결과가 나올 일은 없고 반복 한 번이 낭비될 뿐입니다. 논문은 이 모델을 "trajectory 전체를 실행하는 데가 아니라 유망한 탐색 방향의 우선순위를 정하는 데" 쓴다고 표현합니다.

**Q. 미로 하나로 학습한 policy가 어떻게 창고에서 동작하나요?**
Policy는 전역적인 질문을 받지 않습니다. 자기 좌표계로 본 주변 장애물 조각과 자기 기준의 상대 target만 보는데, 벽과 빈 공간으로 이루어진 2D 지도라면 어디서나 비슷하게 보입니다. 먼 거리의 경로 결정은 tree가 합니다. RRT의 무작위 node 선택이 node를 지도 전체에 퍼뜨리고, policy는 각 node에서 그럴듯한 다음 구간만 만들면 됩니다. 다만 시험 지도는 모두 같은 로봇 두 종에 대한 2D 격자 세계입니다. 이 주장은 새로운 배치에 대한 것이고, 새로운 로봇이나 센서에 대한 것이 아닙니다.

**Q. 여기서 "provably safe"는 무슨 뜻인가요?**
돌려준 trajectory가 dynamics 모델로 시뮬레이션되고 알려진 지도에 대해 충돌 검사를 통과했다는 뜻이고, RRT와 똑같습니다. 모델 오차, 모르는 장애물, 추종 오차는 포함하지 않습니다. 실차 실험이 이 점을 잘 보여 줍니다. RRT의 계획도 "증명 가능하게" 충돌이 없었지만, 추종하는 동안 10회 중 8회에서 벽에 부딪혔습니다.

**Q. Neural RRT\* 같은 학습된 state sampling과는 무엇이 다른가요?**
Neural RRT\* 계열은 state 공간의 **어디에** sample을 둘지를 학습하고, 그 sample들을 잇는 데는 여전히 steering function이나 직선이 필요합니다. 기하학적 planning에는 잘 맞습니다. DiTree는 **edge 자체**, 즉 node에서 출발하는 control을 학습합니다. Steering function이 필요 없으므로 throttle과 조향 변화율 dynamics를 가진 차량이나 다리 달린 로봇에도 적용됩니다. Node 선택은 RRT처럼 균등 무작위로 남아 있습니다.

**Q. 직접 돌려 보려면 무엇이 필요한가요?**
한 step씩 진행시킬 수 있는 dynamics 모델, 2D occupancy 지도와 충돌 검사기, 지도 하나 이상에서 얻은 전문가 trajectory, 학습용(논문에서는 2시간)과 계획용 GPU, 그리고 kinodynamic RRT 루프가 필요합니다. 잘라 내는 지도 크기나 action 묶음 길이처럼 논문에 없는 값은 직접 정해야 합니다.

## 실전 관점

**주차 스택에서의 위치.** State 공간 learned sampling planner와 짝을 이루는 action 공간 버전입니다. 그런 planner에서는 network가 state를 제안하고 continuous-curvature steering function이 그 state들을 잇습니다. DiTree는 control을 제안하고, 잇는 함수가 아예 없습니다. 저속 주차에는 좋은 steering function이 있으므로 그 영역에서는 state sampling 방식이 자연스럽습니다. DiTree가 맞는 곳은 dynamics가 중요하고 steering function이 없는 영역입니다. 캠퍼스 도로의 더 빠른 주행이나, 다리 달린 로봇처럼 dynamics가 실제로 중요한 플랫폼이 그렇습니다. 방법 전체를 가져오지 않아도 바로 옮길 수 있는 아이디어가 두 가지 있습니다. 첫째, 지도 하나로 학습이 충분했던 이유는 ego 좌표계의 local 지도 조각과 상대 target을 조건으로 준 데 있습니다. 같은 선택을 state sampling network에서 시험해 볼 수 있습니다. 둘째, diffusion goal bias는 85 / 15로 고정된 혼합 비율인데, ablation을 보면 가장 좋은 값이 장면의 난이도에 따라 달라집니다(복잡한 장면은 0%, 단순한 장면은 85%). LA3T\*의 adaptive biasing ratio 같은 장치가 겨냥하는 상황이 바로 이것입니다.

**실제 차에서 문제가 될 부분.**

- **시간.** RTX 3090에서 평균 계획 시간이 4–51초이고 그중 94%가 inference입니다. 차량 탑재 컴퓨터의 실시간 예산에 맞지 않습니다.
- **최종 pose.** Forward propagation은 "목표 영역 안 어딘가"에서 끝납니다. 주차에는 주차 칸 안의 정확한 pose가 필요합니다. Target-tree 주차 planner는 목표에서 미리 만든 continuous-curvature path를 뻗어 두고 거기에 연결하는 방식으로 이 문제를 풉니다. Propagation만 하는 tree에는 정확히 연결할 방법이 없습니다.
- **좁은 막다른 곳.** Corridor의 실패는 좁은 통로에서의 실패입니다. 충돌은 없지만 가망이 없는 state에서 edge가 끝납니다. 주차장에는 그런 state가 많습니다(속도가 붙은 채 벽을 코앞에 둔 상태).
- **후진.** 차량 데이터는 A\* path를 PD controller로 추종한 것입니다. 후진이나 방향 전환이 데이터에 들어 있는지는 논문에 없고, 여러 번 꺾는 주차 기동에는 그런 데이터가 필요합니다.
- **알려진 정적 지도.** 통로에서 움직이는 다른 차와 보행자는 이 방법의 범위 밖입니다.

**일주일 안에 해 볼 실험.** 주차장 grid에서 가장 작은 버전을 만듭니다. Kinematic 또는 single-track 차량 모델을 쓰는 kinodynamic RRT와, 주차장 하나에서 state sampling 주차 planner가 만든 trajectory로 학습한 one-step flow matching policy(ego 좌표계 지도 조각과 상대 목표를 조건으로 줌)를 준비합니다. 다른 주차장 두 곳에서 시험합니다. 그 state sampling planner와 시간 대 성공률 곡선을 비교하고, DiTree에 없는 조건을 하나 추가합니다. Policy의 confidence에 따라 비율이 변하도록 균등 control을 섞어 보고, Corridor 유형의 실패가 사라지는지 확인합니다.

**논문 아이디어.** 빈틈이 두 가지 보입니다. (1) **Action sampler를 위한 adaptive mixing.** DiTree에는 policy가 확신을 갖고 틀릴 때 되돌아갈 장치가 없습니다. Adaptive biasing ratio를 action sampling으로 옮기고 함정에 빠진 node를 가지치기하면, DiTree가 RRT에 지는 바로 그 두 시나리오를 겨냥할 수 있습니다. (2) **Kinodynamic tree를 위한 목표 쪽 구조.** 학습된 forward edge에 목표 근처의 정확한 path로 이루어진 target tree를 결합하면, 동적인 접근 구간은 학습으로 풀고 최종 pose는 정확하게 맞출 수 있습니다. Bidirectional 탐색은 bidirectional learning-based sampling이 활용하는 특성인데, DiTree는 철저히 한 방향입니다.

## 용어 정리

- **Kinodynamic motion planning (KMP)**: 충돌이 없으면서 로봇의 dynamics ẋ = f(x, u)도 만족하는 trajectory를 계획하는 문제.
- **Forward propagation**: 고른 control로 한 state에서 dynamics를 적분해 새 state와 그 사이의 trajectory를 얻는 연산.
- **Steering function**: 주어진 두 state 사이의 실행 가능한 trajectory를 계산하는 함수. 단순한 시스템에만 존재합니다.
- **Diffusion policy (DP)**: 관측을 조건으로 받아 noise를 action sequence로 바꾸는 생성 모델.
- **Flow matching (FM)**: Noise sample을 데이터 sample로 옮기는 velocity field를 학습하는 생성 모델. 여기서는 Euler step 한 번으로 sampling합니다.
- **Diffusion goal bias (DGB)**: 확장할 때 무작위 state 대신 진짜 목표를 policy의 조건으로 주는 비율(ablation에 대한 우리 해석으로는 논문에서 85%).
- **Propagation duration**: Tree edge 하나를 이루는 action step의 수(논문에서 64).
- **Probabilistic completeness (PC)**: 반복이 늘어날수록 존재하는 해를 찾을 확률이 1로 가는 성질.
- **Full support**: Sampler가 action 공간의 모든 열린 집합에 0이 아닌 확률을 주는 성질. RRT의 completeness 증명이 그대로 성립하게 해 주는 조건입니다.
