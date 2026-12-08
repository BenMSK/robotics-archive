> **TL;DR** Vec-QMDP는 다른 도로 이용자의 여러 가능한 미래를 놓고 추론하는 POMDP 주행 planner를, 평범한 CPU가 그 미래들을 나란히 처리할 수 있도록 다시 작성한 것입니다. 코어 8개를 쓰고, 코어 하나 안에서는 SIMD 명령으로 미래 8개를 동시에 계산합니다. Tree 구축이 직렬 버전보다 227–1073배 빨라지고, GPU 없이 9–14 ms의 planning 시간으로 nuPlan benchmark에서 가장 높은 점수를 냅니다.

| 한눈에 보기 | |
|---|---|
| **과제** | 다른 도로 이용자의 의도가 불확실할 때 자율주행차가 실시간으로 의사 결정하기 |
| **입력 → 출력** | 현재 장면 + multi-modal trajectory prediction(QCNet) → 가장 좋은 macro-action sequence와 다듬은 ego trajectory |
| **핵심 아이디어** | QMDP 근사를 쓰면 첫 action 뒤에 belief tree가 독립적인 scenario tree 64개로 나뉩니다. 평평한 배열(Structure of Arrays) 덕분에 코어 8개 × SIMD lane 8개가 이들을 발맞춰 처리합니다 |
| **실험 환경** | nuPlan closed-loop: Val14(1,118개 장면), Test14-random(268개), Test14-hard(272개), reactive와 non-reactive. Intel Xeon Gold 6530, AVX2 |
| **대표 결과** | Tree edge 1683개/ms(HyP-DESPOT은 10.88). nuPlan 최고 점수(예: Test14-hard reactive 84.23)를 14 ms에 달성하고, 직렬 planner인 Hi-Drive는 503 ms가 걸립니다 |
| **코드** | 논문에서 공개하지 않았습니다. 프로젝트 페이지 링크만 있습니다(sii-boluomonster.github.io/VecQMDP-website) |

## 왜 이 논문인가

차가 혼잡한 교차로로 다가갑니다. 옆 차선의 차는 아마 그대로 가겠지만 끼어들 수도 있습니다. 가장 그럴듯한 미래 하나만 보는 planner는 그 드문 일이 실제로 일어나기 전까지만 괜찮습니다. 수천 개의 미래를 확인하는 planner라면 그 경우를 잡아내지만, 지금까지는 그렇게 하려면 한 번 계획하는 데 0.5초가 걸렸습니다.

![Figure 1. 논문의 대표 그림. 위: ego 차량 앞에 여러 agent가 있고, 각 agent가 다음에 무엇을 할지는 multi-modal 분포(노란 곡선)로 표현됩니다. 초록 선은 탐색 중인 미래들입니다. 아래: belief tree를 sub-tree로 쪼개 CPU thread(파란 화살표)와 SIMD lane(보라색)에서 돌리고, 14 ms 안에 10,000개가 넘는 미래를 살핍니다. 대부분의 미래는 안전하지만 하나는 충돌로 끝나며, planner는 이것을 놓치면 안 됩니다. (논문 그림)](fig4.jpg)

차량 탑재 컴퓨터의 실시간 제약은 주차 planner가 늘 부딪히는 문제입니다(예를 들어 좁은 환경용 planner LA3T\*, T-ASE 2025 참고). 이 논문은 속도를 내는 또 하나의 방법을 보여 줍니다. 더 똑똑한 알고리즘을 쓰는 것이 아니라, 이미 가진 CPU가 명령 하나로 8개를 처리하도록 데이터를 배치하는 것입니다. 보행자가 많고 차가 후진으로 빠져나오는 주차장은 불확실성을 고려한 planning을 싸게 할 수 있을 때 가장 덕을 볼 만한 환경입니다. 충돌 검사 기법은 어떤 sampling-based planner에도 적용할 수 있습니다.

## 먼저 알아둘 것

- **POMDP와 belief.** MDP (Markov decision process, 마르코프 결정 과정)는 state 전체를 아는 상태에서 푸는 planning 문제입니다. POMDP (partially observable MDP)는 state의 일부가 숨겨진 경우입니다. 여기서 숨겨진 부분은 다른 도로 이용자의 의도입니다. Planner는 **belief**, 즉 숨겨진 부분에 대한 확률 분포를 유지합니다. 이 논문에서는 multi-modal trajectory predictor(QCNet)가 belief를 만듭니다. QCNet은 agent마다 가능한 미래 trajectory 여러 개를 확률과 함께 출력합니다.
- **UCB를 쓰는 tree search.** Planner는 "action A를 하고, 그다음 B를 하면…" 하는 식으로 tree를 키웁니다. 한 번 반복할 때마다 유망한 노드를 **고르고**(selection), action 하나를 더 시뮬레이션해 **확장하고**(expansion), horizon까지 계속 시뮬레이션해 가치를 추정하고(**rollout**), 그 결과를 root까지 거슬러 반영합니다(**backup**). UCB (upper confidence bound)는 선택 규칙입니다. 표준 형태에서는 action의 점수를 Q(s, a) + c·√(ln N(s) / N(s, a))로 매깁니다. "지금까지의 평균 가치에, 덜 해 본 action에 주는 보너스를 더한 값"입니다.
- **SIMD.** Single instruction, multiple data의 약자로, CPU 명령 하나를 여러 숫자에 한꺼번에 적용하는 기능입니다. AVX2에서는 float 8개를 동시에 처리하고, 이 8개의 자리를 **lane**이라 부릅니다. 모든 lane은 같은 순간에 같은 연산을 합니다. 참여하면 안 되는 lane은 **mask** 처리합니다(계산은 하지만 결과를 버립니다).
- **Array of Structures와 Structure of Arrays.** AoS는 `x1 y1 x2 y2 …` 순서로, SoA는 `x1 x2 … y1 y2 …` 순서로 저장합니다. SIMD를 쓰려면 8개 항목의 같은 필드가 메모리에 나란히 놓여 있어서 한 번의 load로 register가 채워져야 합니다. 그래서 SoA가 필요합니다. 포인터로 연결한 객체(C++의 전형적인 tree)는 데이터가 메모리 여기저기에 흩어지므로 가장 나쁜 경우입니다.
- **2단계 충돌 검사.** 값싼 **broad phase**는 spatial tree에 담은 axis-aligned bounding box (AABB)로 명백히 멀리 있는 물체를 걸러 냅니다. 정확한 **narrow phase**는 남은 몇 개만 검사하고, 여기서는 Separating Axis Theorem (SAT)을 씁니다. 두 볼록 도형을 투영했을 때 겹치지 않는 축이 하나라도 있으면 두 도형은 충돌하지 않는다는 정리입니다.

## 문제

성능이 좋은 직렬 POMDP planner인 Hi-Drive도 nuPlan에서 한 번 계획하는 데 약 500 ms가 걸립니다(Table I에서 503 ms). 일반적인 planning 주기 100 ms의 다섯 배입니다. 병렬 하드웨어가 도움이 될 것 같지만 방법마다 걸림돌이 있었습니다.

| 접근 | 병렬화 방식 | 실패하는 지점 |
|---|---|---|
| CPU multi-threading tree search | 여러 thread가 tree 하나를 공유하거나 나눠 맡습니다(root, tree, leaf parallelism) | 가지마다 시뮬레이션 비용이 달라 thread의 부하가 고르지 않고 동기화가 필요합니다. 코어를 늘려도 그만큼 빨라지지 않습니다 |
| CPU–GPU 혼합 (HyP-DESPOT) | 탐색 로직은 CPU, 묶음 시뮬레이션은 GPU | Host와 device 사이에 데이터를 옮기고 묶음 결과를 기다리는 데 시간을 씁니다 |
| GPU 전용 (VOPP) | 모든 것을 GPU에서 처리 | GPU thread는 묶음(warp) 단위로 발맞춰 실행됩니다. 한 미래는 "양보", 다른 미래는 "추월"을 요구하면 두 경로를 차례로 실행해야 합니다(branch divergence) |
| CPU SIMD (VAMP) | 명령 하나로 sample 8개 처리 | 대체로 정적인 장면의 sampling-based planning에서 최대 500배를 얻었지만, tree가 여러 개이고 agent가 움직이는 문제를 위한 설계는 아닙니다 |

논문은 SIMD를 POMDP planning에 가져오기 어려운 이유를 세 가지로 듭니다.

1. Scenario tree가 하나가 아니라 여러 개이고, 그 결과들이 함께 계획을 결정합니다.
2. 여러 agent가 얽힌 dynamics에는 조건 분기가 많아서, 시뮬레이션 하나의 **내부**는 벡터화가 잘되지 않습니다.
3. Agent가 움직이므로 충돌 검사용 spatial tree가 scenario마다, time step마다 다릅니다. VAMP가 정적 장애물에 대해 하듯이 미리 컴파일해 둘 수 없습니다.

## 핵심 아이디어

**QMDP 근사로 문제를 서로 독립인 조각으로 자르고, 조각 하나가 SIMD lane 하나에 들어가도록 데이터를 배치합니다.**

**QMDP**는 첫 action을 한 뒤에는 불확실성이 모두 사라진다고 가정합니다. Belief에서 미래, 즉 "scenario"를 K = 64개 뽑습니다. Scenario 하나 안에서는 다른 agent들이 고정된 예측 trajectory 하나를 그대로 따라가므로, 문제는 모든 것을 아는 상태에서 하는 일반적인 탐색이 됩니다. Scenario tree를 각각 따로 탐색하고, 첫 action별로 가치를 평균합니다.

첫 action 이후에는 tree 64개가 서로 정보를 주고받지 않습니다. 병렬 하드웨어에 딱 맞는 구조입니다. Thread 8개 × SIMD lane 8개 = scenario 64개를 lock 없이 한꺼번에 처리합니다.

시뮬레이션 하나의 내부에서 벡터화되지 않는 나머지 로직은, 대신 시뮬레이션들 **사이**를 벡터화해서 처리합니다. 논문은 이를 **global vectorization**이라 부릅니다(scenario tree 8개를 발맞춰 실행). 일이 깔끔하게 나뉘는 곳, 예를 들어 ego를 서로 독립인 여러 agent와 검사하는 곳에서는 노드 하나의 **내부**를 벡터화합니다. 이것이 **local vectorization**입니다.

**비유.** 체스 고수 한 명이 판 64개를 돌아다니며 동시에 두는 모습을 떠올려 봅시다. Vec-QMDP는 그 대신 기사 64명을 8명씩 8줄로 앉히고, 진행자가 줄마다 같은 순간에 같은 지시를 내립니다. "모두 지금 다음 수를 두세요." 이 방식은 한 줄의 모든 판이 같은 진행 단계에 있어야만 통하고, 방법의 load balancing 부분이 그 조건을 맞춰 줍니다.

| | 직렬 POMDP planner (Hi-Drive) | Vec-QMDP |
|---|---|---|
| 미래를 다루는 방식 | 모든 scenario에 걸친 belief tree 하나 | 독립적인 scenario tree 64개 |
| 메모리 | 포인터로 연결된 노드 객체 | 미리 할당한 평평한 배열, SoA |
| 하드웨어 활용 | 코어 1개, 명령 하나에 값 1개 | 코어 8개 × lane 8개 |
| nuPlan에서의 planning 시간 | 503 ms | 9–14 ms |

## 작동 방식

```flow
1. Scenario sampling | Predictor의 belief에서 미래 K = 64개를 뽑아 SoA로 저장하고, thread 8개에 8개씩 나눠 줍니다.
2. 평평한 tree 배치 | 미리 할당한 포인터 없는 scenario tree와 time step별 STR-tree를 thread마다 겹치지 않게 따로 두어 lock이 없습니다.
3. Selection | Thread가 맡은 tree 8개 각각에서 load-balancing UCB로 노드를 골라, 모든 lane이 비슷한 깊이에서 일하게 합니다.
4. Expansion과 rollout | 고른 노드 8개를 발맞춰 시뮬레이션합니다(global vectorization). 2 s짜리 macro-action 하나를 실행하고 8 s horizon까지 이어 갑니다.
5. 충돌 검사 | 노드 안에서 명령 하나로 box 8개 또는 ego–agent 쌍 8개를 검사합니다(local vectorization).
6. Backup과 action 선택 | Q-value와 방문 횟수를 갱신하고, root의 가치를 scenario 64개 전체에 대해 평균해 가장 좋은 첫 action을 고릅니다.
7. Trajectory 최적화 | 위험한 scenario를 다시 뽑고, 후보 trajectory를 같은 minibatch의 다른 scenario에서 평가해 가장 좋은 것을 출력합니다.
```

![Figure 2. 전체 구조. (a) Belief에서 scenario를 뽑아 AoS에서 SoA로 바꾸고, CPU 코어마다 minibatch 하나씩 배정합니다. (b) 첫 action 이후 scenario tree들은 서로 다른 thread에서 돌아갑니다. Thread 안에서는 global vectorization이 scenario 8개의 dynamics를, local vectorization이 한 노드의 충돌 검사를 묶어 처리합니다. (c) Trajectory 최적화는 후보를 대각 블록 안의 다른 scenario에서만 평가합니다. (논문 그림)](fig1.jpg)

### 1단계: Scenario sampling

**모델.** 논문은 주행을 POMDP ⟨S, A, O, T, Z, R, b0, γ⟩로 씁니다.

- **State s**: ego와 다른 모든 agent("exogenous" agent)의 위치, 속도, heading, 형상입니다.
- **숨겨진 부분**: 다른 agent들의 의도이고, horizon 동안의 미래 trajectory ξ = {ξ_i}로 표현합니다. Belief b(ξ | s)는 QCNet에서 옵니다.
- **Action A**: macro-action 9개입니다. Reference path 3개(차선 유지, 인접 차선으로 변경)에 횡방향 nudge 3개(−1 m, 0 m, +1 m)를 곱한 것입니다. 하나가 Δt = 2 s 동안 이어지고 horizon이 T = 8 s이므로 tree의 깊이는 4단계입니다.
- **Transition T**: sampling한 ξ가 주어졌을 때 시뮬레이션으로 장면 전체를 전진시킵니다.
- **Observation model Z**, **reward R**(안전, 효율, 승차감을 고려하되 안전이 지배적), **discount γ**. Reward 가중치와 γ의 값은 논문에 나와 있지 않습니다.

**하는 일.** Scenario ϕ = (s, ξ)를 K개 뽑습니다. Scenario 하나는 sampling한 초기 state와, 다른 agent 각각의 trajectory 하나를 고정합니다. 논문의 실험에서는 K = M × N = thread 8개 × lane 8개 = 64입니다.

![Figure 2, 패널 (a). Scenario sampling. Belief(가운데)에서 scenario(초록 상자)를 뽑고, CPU 코어마다 한 열씩 묶습니다. 작은 그림: 같은 데이터를 Array of Structures(x1 y1 x2 y2 …)로 저장한 것과 Structure of Arrays(x1 x2 x3 … y1 y2 y3 …)로 바꾼 것. 오른쪽 절반은 trajectory 최적화(7단계)에서 쓰는 re-sampling에 대해 같은 과정을 한 번 더 그린 것입니다. (논문 그림)](fig8.jpg)

**QMDP 가치.** Scenario를 고정하고 나면 각각은 모든 것이 관측되는 MDP이고, belief에서 첫 action의 가치는 다음과 같이 근사합니다.

```
Q_QMDP(b, a) ≈ (1/K) · Σ_k [ R(s, a) + γ · V_ϕk(s′_k) ]        (1)
a* = argmax over a of Q_QMDP(b, a)                               (2)
```

- b는 현재 belief이고 a는 첫 macro-action입니다.
- s′_k는 scenario k에서 action a를 한 뒤 도달하는 state입니다(ξ_k가 고정되어 있으므로 결정적입니다).
- V_ϕk는 scenario k에서 그 state부터 얻을 수 있는 가장 좋은 가치이고, 그 scenario의 tree를 탐색해서 구합니다.

말로 풀면, 첫 action의 가치는 뽑아 둔 미래들에서 얻은 결과의 평균이고, 각 미래는 이미 알려진 것처럼 놓고 풉니다. 가장 좋은 action sequence는 scenario tree 안에서 가치가 가장 높은 가지를 따라가며 읽어 냅니다.

이것이 속도의 열쇠인 이유는 이렇습니다. 식 (1)의 합은 아무것도 공유하지 않는 K개 항에 대한 것입니다. 각 항은 자기 lane에서 계산하면 되고, 마지막 평균을 낼 때까지 통신이 필요 없습니다.

### 2단계: 평평한 tree 배치 (Data-Oriented Design)

**들어가는 것.** 보통은 포인터 기반으로 만드는 자료 구조 두 가지입니다. Scenario 탐색 tree와, agent box들의 spatial index입니다.

**Scenario tree를 배열로.** 깊이와 분기 수가 모두 고정되어 있으므로 tree의 최대 크기를 미리 알 수 있습니다. N_sc = Σ (d = 0 … H) |A|^d입니다. |A| = 9, 깊이 4로 우리가 계산해 보면 1 + 9 + 81 + 729 + 6,561 = 7,381이므로 tree 하나에 노드 자리가 7,381개입니다. 모든 자리를 미리 할당하고, 끝내 만들어지지 않는 노드 자리는 padding으로 둡니다. Topology에는 포인터가 필요 없습니다.

```
노드 v의 i번째 자식  =  |A| · v + i,     i ∈ {1, …, 9}
```

두 줄짜리 예를 봅시다. Root가 노드 0이므로 그 자식은 노드 1–9입니다. 노드 1의 자식은 9·1 + 1 … 9·1 + 9 = 노드 10–18이고, 노드 2의 자식은 19–27입니다. 모든 노드의 위치가 산술 계산만으로 정해집니다.

노드별 통계(Q-value, 방문 횟수, 즉시 reward, terminal flag와 expanded flag)는 필드마다 배열 하나씩, SoA로 저장합니다. **각 노드에서 도달한 ego state**(x, y, heading, 속도)도 마찬가지로 저장해 둡니다. 이렇게 cache해 두면 노드를 확장할 때 root부터 그 노드까지의 경로를 다시 시뮬레이션하지 않아도 됩니다. 다른 agent들의 trajectory는 scenario마다 고정되어 있으므로 scenario당 한 번만, time step별로, agent에 대한 SoA로 저장합니다.

**STR-tree를 배열로.** STR-tree (Sort-Tile-Recursive)는 bounding box들의 균형 잡힌 tree입니다. Leaf에는 agent가 들어 있고, 내부 노드에는 자식들을 감싸는 box가 들어 있습니다. **Time step마다** 예측된 agent 형상으로 STR-tree를 하나씩 만들고 탐색 내내 다시 씁니다. ξ가 root에서 고정되기 때문에 가능한 일입니다. 저장 방식도 같습니다. 분기 수를 고정하고 미리 할당하며, box의 네 경계 `min_s, max_s, min_d, max_d`를 각각 별도 배열에 담습니다. 여기서 s와 d는 Frenet 좌표로, s는 도로를 따라가는 방향이고 d는 도로를 가로지르는 방향입니다.

**Lock이 없습니다.** Thread마다 서로 겹치지 않는 scenario 묶음과 그 STR-tree를 갖기 때문에 공유하는 것이 없고, 잠글 것도 없습니다.

### 3단계: Load-balancing UCB로 selection

**문제.** SIMD를 한 번 돌릴 때마다 thread는 맡은 tree 8개에서 확장할 노드를 하나씩 가져옵니다. 그러면 8개 lane 전체가 **가장 느린** lane이 끝날 때까지 돌아갑니다. 어떤 tree는 깊이 1의 노드를 확장하고(뒤이어 horizon까지 3단계 rollout) 다른 tree는 깊이 3의 노드를 확장하면(1단계 rollout), 둘째 lane은 대부분의 시간 동안 놀게 됩니다.

**해결.** 노드 s마다 **expansion-depth range** D(s) = [d_min(s), d_max(s)]를 유지합니다. 그 노드의 subtree 안에서 가장 얕은 미확장 노드와 가장 깊은 미확장 노드의 깊이입니다. Backup하는 동안 자식들의 범위와 합집합을 취해 갱신하고, 더 바뀌는 것이 없으면 일찍 멈춥니다. Selection은 두 단계로 진행합니다.

1. Tree 8개 각각에서 표준 UCB를 돌려 임시 노드를 고르고 그 깊이를 기록합니다. 깊이 8개를 다수결에 부쳐 기준 깊이 d_ref를 정합니다.
2. 페널티를 넣어 selection을 다시 합니다.

```
U(s, a) = UCB(s, a) − λ · | clamp(d_ref, D(s′)) − d_ref |
```

- s′는 action a로 도달하는 자식입니다.
- clamp(d_ref, D(s′))는 d_ref를 구간 D(s′) 안으로 밀어 넣은 값입니다. d_ref가 이미 구간 안에 있으면 그대로이고 페널티는 0입니다. 밖에 있으면 구간의 가까운 쪽 끝 값이 됩니다.
- λ는 이 치우침의 세기입니다. 논문은 값을 밝히지 않습니다.

말로 풀면, 다른 lane 대부분이 일하고 있는 깊이 근처에 미확장 노드가 아직 남아 있는 가지를 우선하라는 것입니다. d_ref = 2인 작은 예를 봅시다. Subtree에 열린 노드가 깊이 1에만 있는 자식(D = [1, 1])은 clamp = 1이 되어 페널티 λ·1을 받습니다. D = [2, 3]인 자식은 clamp = 2가 되어 페널티가 없습니다.

### 4단계: Expansion과 rollout (global vectorization)

**들어가는 것.** 선택된 노드 8개입니다. Thread가 맡은 tree마다 하나씩입니다.

**하는 일.** Thread는 SoA 배열에 cache해 둔 ego state 8개를 SIMD register에 모읍니다(x 값 8개가 register 하나에, y 값 8개가 다른 register에 들어가는 식입니다). 각 노드의 깊이, flag, macro-action ID도 함께 모읍니다. 그런 다음 step 단위로 동기화된 kernel 하나가 8개 lane을 발맞춰 전진시킵니다.

- **Ego의 움직임.** Ego는 macro-action의 reference path를 따라갑니다. 속도는 IDM (Intelligent Driver Model, 앞차를 따라가는 규칙)에서, 조향은 Stanley path-tracking controller에서 나옵니다.
- **차선 변경.** 차선을 바꾸는 macro-action은 MOBIL (Minimizing Overall Braking Induced by Lane changes) 가능성 검사를 통과해야 합니다. Lane들의 흐름이 갈리는 곳은 여기 하나뿐입니다. Macro-action이 차선을 바꾸는 lane만 MOBIL을 수행하고, 나머지 lane은 mask 처리합니다.
- **다른 agent.** Sampling된 trajectory를 그대로 재생합니다. Scenario별 배열에서 time step마다 읽어 옵니다.

**Expansion**은 macro-action 하나(2 s)를 시뮬레이션하고 새 ego state를 자식의 자리에 써넣습니다. **Rollout**은 같은 kernel을 다시 써서 horizon까지 이어 갑니다. Horizon에 도달했거나 충돌 같은 종료 사건이 생긴 lane은 mask 처리하고, 묶음 전체는 마지막 lane이 끝날 때까지 돌아갑니다. 3단계가 중요한 이유입니다.

왜 "global"일까요? Dynamics 로직은 분기가 너무 많아서 scenario 하나의 **내부**를 벡터화할 수 없습니다. 하지만 서로 다른 scenario 8개가 같은 macro-action 로직을 실행하면 제어 흐름이 거의 같습니다. 그래서 병렬성을 tree들 사이에서 얻습니다.

![Figure 2, 패널 (b). 벡터화한 QMDP planning. 위: root가 scenario tree들로 갈라지고, thread별로 묶입니다(파란 겹침, multi-threading). 안쪽 왼쪽: global vectorization. Scenario tree 8개를 함께 확장하고 그 transition dynamics를 SIMD lane에서 돌립니다(보라 겹침). 안쪽 오른쪽: local vectorization. 노드 하나 주변의 agent들을 SIMD register 하나에 담아 충돌 검사를 합니다. (논문 그림)](fig9.jpg)

### 5단계: 충돌 검사 (local vectorization)

Reward는 안전이 지배하고, reward 계산은 충돌 검사가 지배합니다. 충돌 검사는 ego를 각 agent와 독립적으로 비교하면 되므로 깔끔하게 나뉘는 유일한 계산입니다. 그래서 노드 **내부**에서 벡터화합니다.

![Figure 3. 2단계 SIMD 충돌 검사. (a) Broad phase: ego의 box(빨간 차)로 포인터 없는 STR-tree를 조회합니다. 자식 box 여러 개를 한 번에 불러와 Frenet frame에서 검사하고, 겹친 것(노란색)이 후보가 됩니다. (b) Narrow phase: 후보의 x, y, θ를 SoA 형태로 불러오고, SIMD lane마다 ego–agent 한 쌍에 대해 separating axis 검사를 합니다. (논문 그림)](fig2.jpg)

- **Broad phase (Figure 3a).** 현재 time step의 STR-tree를 위에서부터 내려갑니다. 내부 노드마다 SoA 배열에서 자식 최대 8개의 box를 불러와 ego box와 한꺼번에 검사합니다. 두 Frenet box는 s 범위가 겹치고 d 범위도 겹칠 때 겹칩니다. 한 쌍에 비교 네 번이고, 이를 8개 lane에서 동시에 합니다. 겹친 자식으로만 내려갑니다. Leaf에서 겹친 것들이 후보 agent 인덱스의 짧은 목록으로 돌아옵니다. Frenet box는 도로 방향을 따라 놓이므로 곡선에서 x-y 기준 box보다 차에 더 꼭 맞고, 그만큼 오탐이 줄어듭니다.
- **Narrow phase (Figure 3b).** 후보들의 Cartesian state(x, y, heading, 크기)를 register에 모으고 SAT 검사를 lane마다 ego–agent 한 쌍씩 돌립니다. 직사각형 두 개의 경우 후보 축은 두 box의 변에 수직인 방향들입니다. 어느 한 축에서라도 투영이 겹치지 않으면 그 쌍은 떨어져 있는 것입니다. 각 lane은 그런 축을 찾는 즉시 멈추고(mask를 쓴 early exit), 모든 lane이 빠져나갔거나 모든 축을 검사하면 kernel이 끝납니다. 출력은 충돌 flag와 접촉 결과이고, reward 계산과 rollout 종료 판단에 쓰입니다.

### 6단계: Backup과 action 선택

시뮬레이션이 끝날 때마다 값이 위로 전달됩니다. 경로를 따라 Q(v, a)와 N(v, a)를 갱신하고, 3단계에서 쓰는 깊이 범위 D(·)도 함께 갱신합니다. Root의 Q-value가 수렴하거나 시간 예산이 끝날 때까지 3–6단계를 반복합니다. 그런 다음 scenario tree 64개의 root 가치를 식 (1)로 평균하고, 식 (2)로 가장 좋은 첫 action을 고르고, 가장 좋은 가지를 따라가며 action sequence π\*를 뽑아냅니다.

### 7단계: Belief space에서 trajectory 최적화

가장 좋은 macro-action sequence는 아직 2 s짜리 블록의 나열입니다. 마지막 단계에서 이를 여러 scenario에서 두루 통하는 연속적인 trajectory로 바꿉니다.

**위험한 미래의 importance sampling.** Scenario K개를 새로 뽑되, belief b에서 그대로 뽑지 않습니다. **Risk-relevant agent**, 즉 지도상에서 예측 경로가 ego의 reference path와 교차하는 agent는 위험한 의도에 확률을 더 실은 proposal q에서 뽑습니다. 다른 agent는 원래 belief를 그대로 씁니다. 가중치로 편향을 보정합니다.

```
w_i = Π_j  b(ξ_ij) / q(ξ_ij)        (scenario i의 agent j에 대한 곱)
```

두 줄짜리 예를 봅시다(지어낸 숫자이고 논문 값이 아닙니다). 끼어들기의 prior 확률이 0.1인데 확률 0.5로 뽑았다면, 그것이 들어간 scenario는 모두 가중치 0.1 / 0.5 = 0.2를 받습니다. Prior가 0.9인 "차선 유지" 의도를 0.5로 뽑았다면 가중치는 1.8입니다. 위험한 미래를 자주 보되, 셀 때는 실제 확률대로 셉니다.

**Scenario 간 교차 평가.** Scenario마다 그 안에서 action sequence를 시뮬레이션해 ego 후보 trajectory τ_k를 하나씩 만듭니다. 강건한 것을 고르려면 τ_k가 **다른** 세계에서 어떤 결과를 내는지 확인해야 합니다. 쌍 (τ_k, ϕ_i)마다 ego가 τ_k를 주행한다고 놓고 그 세계를 시뮬레이션한 뒤, 같은 reward로 점수를 매겨 V(τ_k | ϕ_i)를 얻습니다. 그러면 다음과 같습니다.

```
E[V(τ_k)] = Σ_i w_i · V(τ_k | ϕ_i)  /  Σ_i w_i
τ* = argmax over k of E[V(τ_k)]
```

말로 풀면, trajectory의 기대 가치는 scenario들에 걸친 가중 평균 점수이고(self-normalized importance sampling), 기대 점수가 가장 높은 trajectory가 선택됩니다.

**Block-diagonal 평가.** 모든 쌍을 평가하면 시뮬레이션이 K² = 64² = 4,096번입니다(우리가 계산한 값). 실시간으로 하기에는 너무 많습니다. 그래서 각 thread는 자기 minibatch N = 8개 안의 쌍만 평가합니다. Thread당 8 × 8 = 64번, 모두 512번이고, 비용은 O(K²) 대신 thread당 O(N²)입니다. Thread 안에서는 trajectory 8개를 SIMD lane에 올려 scenario 하나씩과 평가합니다. Time step마다 ego box 8개가 그 scenario의 STR-tree에 대한 질의 영역 하나를 이루고, narrow phase 검사 한 번은 ego trajectory 여러 개를 후보 agent 하나와 비교합니다.

![Figure 2, 패널 (c). 벡터화한 trajectory 최적화. 큰 정사각형은 trajectory × scenario 행렬 전체이고, 흰 대각 블록만 평가합니다. Thread 하나가 블록 하나를 맡습니다(파란 화살표, multi-threading). 작은 그림: 블록 하나 안에서 trajectory N개(행)를 세계 N개(열)에서 평가하고, trajectory가 SIMD lane(보라)에 올라갑니다. 출력은 최적 trajectory τ\*입니다. (논문 그림)](fig10.jpg)

우리의 해석으로는, block-diagonal로 줄인 대가는 각 trajectory가 미래 64개 중 8개로만 평가된다는 점입니다. 이것이 점수를 얼마나 깎는지는 논문이 측정하지 않았습니다.

## 예시로 따라가기

**1부. 왜 미래들을 평균하는가.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 옆 차선에서 차 한 대가 나란히 달리고 있습니다. Scenario를 네 개 뽑았더니 세 개에서는 그 차가 차선을 유지하고, 하나에서는 급하게 끼어듭니다. 첫 action마다 각 scenario의 tree가 R + γ·V, 즉 그 action을 하고 그 세계에서 가장 좋게 이어 갔을 때의 가치를 돌려줍니다.

| 첫 action | "유지" scenario 3개에서의 가치 | "끼어들기" scenario에서의 가치 | 평균 (식 1) |
|---|---|---|---|
| 차선 유지, nudge 없음 | 10 | −50 (충돌) | −5 |
| 차선 유지, 반대쪽으로 1 m nudge | 8 | 4 | **7** |
| 그 차 쪽으로 차선 변경 | 9 | −20 | 1.75 |

가장 그럴듯한 미래만 보는 planner라면 "nudge 없음"(10)을 고릅니다. QMDP 평균은 nudge를 고릅니다. 네 가지 미래는 각자의 tree에서 따로 탐색하고 마지막 평균에서만 만납니다. Tree들을 서로 다른 SIMD lane에 올릴 수 있는 이유가 여기에 있습니다. QMDP가 여기서 하지 못하는 일도 짚어 둡니다. 만약 "조금 감속해서 저 차가 어떻게 하는지 본다"라는 네 번째 action으로 의도를 알아낼 수 있다 해도, QMDP는 그 정보에 가치를 두지 않습니다. 각 scenario 안에서는 의도가 이미 알려져 있기 때문입니다.

**2부. 실제 planning 주기 하나.** 논문은 14 ms 예산일 때의 시간 구성을 밝히고 있습니다.

| 단계 | 시간 | 하는 일 |
|---|---|---|
| Scenario sampling | 0.86 ms | Belief에서 미래 64개를 뽑습니다 |
| STR-tree 구축 | 0.99 ms | Time step별로 agent box의 spatial index를 만듭니다 |
| Selection | 0.28 ms | 모든 tree에서 load-balancing UCB를 수행합니다 |
| Expansion | 3.23 ms | Macro-action 하나(2 s)를 thread당 tree 8개씩 발맞춰 시뮬레이션합니다 |
| Rollout | 4.05 ms | 8 s horizon까지 이어서 시뮬레이션합니다 |
| Backup | 0.17 ms | Q, N, 깊이 범위를 갱신합니다 |
| Trajectory 최적화 | 4.68 ms | Block-diagonal 방식으로 scenario 간 교차 평가를 합니다 |

이 주기는 이렇게 읽습니다(표시한 곳은 우리가 계산한 값입니다).

- 시뮬레이션과 충돌 검사를 하는 세 부분, 즉 expansion, rollout, trajectory 최적화가 14 ms 가운데 11.96 ms를 차지합니다. 표의 항목을 모두 더하면 14.26 ms로, 명목상의 예산을 조금 넘습니다.
- Tree의 edge 하나는 lane 하나에서 평균 0.038 ms(표준편차 0.013 ms)가 걸립니다. 64개 lane이 동시에 일하면 1 ms에 64 / 0.038 ≈ 1,684 edge이고, 보고된 throughput 1683.49 edges/ms와 맞습니다(우리가 확인한 계산입니다).
- 14 ms 동안이면 edge 시뮬레이션이 대략 23,000번입니다. 그런데 Figure 7에서 tree는 약 13,500에서 더 늘지 않습니다(그래프에서 읽은 값). 이 차이에 대한 우리의 해석은, edge를 저장된 노드 수가 아니라 미래 수로 센다는 것입니다(깊이 d의 edge 하나를 H − d로 셉니다).
- 직렬 planner인 Hi-Drive는 계획 한 번에 503 ms가 필요하고, 이는 이 주기 전체의 약 36배입니다.

## 결과

**실험 구성.** nuPlan closed-loop 시뮬레이션이고 장면당 15 s입니다. 평가 세트는 Val14(일반 장면 1,118개), Test14-random(무작위 장면 268개), Test14-hard(복잡한 장면 272개) 세 가지입니다. 각각 non-reactive(NR, 다른 agent가 로그를 그대로 재생)와 reactive(R, 다른 agent가 ego에 반응) 모드로 돌립니다. 장면은 nuPlan의 것을 수정 없이 씁니다.

- **Driving score (DS)**: 안전, 진행, 규칙 준수를 종합한 nuPlan의 0–100점 지표입니다.
- **Safety Score (SS)**: ego의 책임이 아닌 충돌을 뺀 충돌 점수입니다. **TTC score**: 최소 time-to-collision이 안전 한계 안에 머무는지를 봅니다. **Drivable area (DACS)**: ego가 지도의 주행 가능 영역 안에 머무는지를 봅니다.
- **Tree construction throughput**: planning 시간 1 ms당 만든 tree edge 수입니다. 같은 QCNet prediction을 쓰는 Hi-Drive와 HyP-DESPOT의 경우, edge를 지나가는 scenario 수로 edge에 가중치를 줍니다.
- **Baseline**: PLUTO(contrastive imitation learning), Diffusion Planner, PDM-Hybrid(hybrid 최적화), 규칙 기반 refinement를 붙인 PLUTO와 Diffusion Planner, 직렬 POMDP planner인 Hi-Drive, 그리고 HyP-DESPOT입니다. HyP-DESPOT은 이 실험에서 Hi-Drive의 CPU multi-threading 병렬 버전입니다.
- **공정성을 위한 설정**: POMDP planner 세 개는 같은 K = 64 scenario를 쓰고, HyP-DESPOT과 Vec-QMDP는 thread 8개를 씁니다. CPU는 Intel Xeon Gold 6530, AVX2(lane 8개)입니다. Planning 시간에는 인식과 prediction이 포함되지 않습니다. ±가 없는 값은 원 논문에서 옮겨 온 것입니다.

**Driving score, Val14와 Test14-random (R / NR).**

| Planner | Val14 | Test14-random |
|---|---|---|
| Log-replay (expert) | 80.32 / 93.53 | 75.86 / 94.03 |
| PLUTO | 78.11 / 88.89 | 78.62 / 89.90 |
| Diffusion Planner | 82.86 / 89.67 | 84.60 / 89.71 |
| PDM-Hybrid | 92.14 / 92.77 | 91.79 / 94.56 |
| PLUTO w/ refine | 76.88 / 92.88 | 90.29 / 92.23 |
| Diffusion Planner w/ refine | 92.90 / 94.26 | 91.75 / 94.80 |
| Hi-Drive | 93.01 / 93.22 | 91.95 / 93.46 |
| HyP-DESPOT | 93.07 / 93.26 | 91.83 / 93.69 |
| **Vec-QMDP (match, 9 ms)** | 93.15 / 94.16 | 92.51 / 95.21 |
| **Vec-QMDP (best, 14 ms)** | **93.22 / 94.36** | **93.04 / 95.21** |

**Driving score, Test14-hard (R / NR)와 planning 시간.**

| Planner | Test14-hard | 시간 |
|---|---|---|
| Log-replay (expert) | 68.80 / 85.96 | – |
| PLUTO | 59.74 / 70.03 | – |
| Diffusion Planner | 68.77 / 75.30 | 80 ms |
| PDM-Hybrid | 76.12 / 66.09 | 171 ms |
| PLUTO w/ refine | 76.88 / 80.08 | – |
| Diffusion Planner w/ refine | 82.00 / 78.87 | >80 ms |
| Hi-Drive | 83.07 / 81.22 | 503 ms |
| HyP-DESPOT | 82.83 / 81.82 | 259 ms |
| **Vec-QMDP (match)** | 84.23 / 82.30 | **9 ms** |
| **Vec-QMDP (best)** | **84.23 / 82.84** | 14 ms |

보고된 ± 구간은 작습니다(Vec-QMDP는 0.00에서 0.48 사이). 이상한 점이 하나 있습니다. PLUTO w/ refine의 Val14 R과 Test14-hard R이 똑같이 76.88인데, 표를 옮기다 생긴 오류일 수 있습니다.

**안전 지표 (non-reactive).**

| 지표 | HyP-DESPOT | Vec-QMDP |
|---|---|---|
| Safety (충돌) score, Val14 / Test14-hard | 98.74 / 96.32 | 99.36 / 96.76 |
| TTC score, Val14 / Test14-hard | 90.79 / 83.46 | 93.91 / 83.79 |
| Drivable-area score, Val14 / Test14-hard | 100.00 / 98.90 | 100.00 / 98.16 |

**Hi-Drive 대비 throughput (Figure 5).**

![Figure 5. 왼쪽: 장면 안의 agent 수에 따른 tree 구축 throughput(edges/ms, 로그 축). 직렬 planner인 Hi-Drive(빨강)는 교통이 혼잡해질수록 약 10에서 약 1.4로 떨어지고, Vec-QMDP(파랑)는 약 2,200에서 1,500 사이를 유지합니다. 오른쪽: 그 결과 속도 향상 배율이 227배에서 1073배로 커집니다. (논문 그림)](fig3.jpg)

**Ablation: multi-threading (Figure 4).** 전체 planner(thread 8개)를, SIMD kernel과 데이터 배치는 같고 thread만 하나인 버전과 비교합니다.

![Figure 4. Multi-threading ablation. 왼쪽: agent 밀도에 따른 전체 planner(파랑)와 single-thread 버전(빨강, "ST")의 throughput, 로그 축. 오른쪽: thread 8개로 얻는 속도 향상은 약 7.6배에서 8.2배 사이를 유지합니다. (논문 그림)](fig7.jpg)

**Ablation: load-balancing UCB (Figure 6, Table III).** Load imbalance는 load balancing을 뺀 버전에서 측정하고, 8개 lane의 expansion 깊이가 서로 다른(Δd = max d − min d ≥ 1) 시뮬레이션의 비율로 정의합니다.

![Figure 6. Load-balancing UCB ablation. 왼쪽: load imbalance에 따른 throughput이며, 파랑이 load balancing을 쓴 경우이고 빨강이 쓰지 않은 경우입니다. 오른쪽: 이득은 imbalance가 90%를 넘기 전까지 약 1.06배 아래에 머물다가 그 뒤 1.24배로 뜁니다. (논문 그림)](fig6.jpg)

| 버전 | Val14 NR: DS / SS | Test14-hard NR: DS / SS |
|---|---|---|
| Load balancing 없음 | 94.32 / 99.31 | 82.83 / 96.98 |
| Load balancing 있음 | 94.36 / 99.36 | 82.84 / 96.76 |

**Planning 시간 예산 (Figure 7).**

![Figure 7. Planning 시간 예산에 따른 driving score(위)와 tree 크기(아래). 둘 다 가파르게 오르다가 약 14 ms에서 평평해지고, tree는 edge 약 13,500개에서 더 늘지 않습니다. 그 뒤로는 시간을 더 줘도 얻는 것이 없습니다. 오차 막대는 95% 신뢰 구간이고, 점선은 81.2 부근의 기준 점수입니다. (논문 그림)](fig5.jpg)

숫자를 읽는 법은 다음과 같습니다.

- **얻은 것은 점수가 아니라 속도입니다.** Hi-Drive와 비교하면 driving score는 1점 정도 오르고(Test14-hard R에서 83.07 → 84.23), planning 시간은 503 ms에서 14 ms로 줄어듭니다. 9 ms짜리 "match" 설정만으로도 한 칸을 빼고 모든 열에서 모든 baseline을 앞섭니다. 예외는 Val14 NR로, Diffusion Planner w/ refine이 94.26, Vec-QMDP (match)가 94.16입니다.
- **Throughput.** Hi-Drive 대비 한산한 교통에서 227배, agent가 100개 이상일 때 1073배입니다. HyP-DESPOT과 비교하면 1683.49 대 10.88 edges/ms로 평균 154.73배입니다. 한산한 교통에서 혼잡한 교통으로 갈 때 Hi-Drive의 throughput은 약 7분의 1로 떨어지지만 Vec-QMDP는 약 1.5분의 1로만 떨어집니다(Figure 5에서 읽은 값). 그래서 많은 미래를 봐야 하는 바로 그 상황에서 격차가 커집니다.
- **이 배율은 어디서 오는가.** Thread로는 거의 선형인 7.6–8.2배를 얻습니다(Figure 4). Figure 4와 5를 함께 읽은 우리의 해석은 이렇습니다. Thread를 하나만 쓴 벡터화 planner가 이미 한산한 교통에서 약 290 edges/ms, 혼잡한 교통에서 약 180 edges/ms를 만들고, Hi-Drive는 각각 약 10과 1.4입니다. 대략 29배와 130배입니다. 여기에 thread 몫인 약 8을 곱하면 227배와 1073배가 나옵니다. 따라서 코어 수보다 데이터 배치, SIMD, QMDP 분해가 더 큰 몫을 하고, 그 몫은 교통이 혼잡할수록 커집니다.
- **이 실험에서 QMDP 때문에 안전이 나빠지지는 않았습니다.** 충돌 점수와 TTC 점수는 HyP-DESPOT보다 조금 높습니다. Test14-hard의 drivable-area score는 약간 낮습니다(98.16 대 98.90). 논문은 이를 QMDP가 완전한 POMDP planning에 견주어 안전을 유지한다는 근거로 봅니다.
- **Load balancing은 작은 덤입니다.** 부하가 심하게 어긋나는 장면에서 throughput이 최대 1.24배 늘고, driving score는 거의 같습니다(Val14 NR에서 94.36 대 94.32). Test14-hard의 safety score는 사실 조금 낮은데(96.76 대 96.98), 논문은 "비슷한 수준"이라고 표현합니다.
- **14 ms면 충분합니다.** Figure 7에서 점수는 가장 작은 예산일 때의 약 81.2에서 14 ms일 때의 최고점 82.8 부근까지 오른 뒤, 약 82.5와 82.8 사이를 오갑니다. 우리의 해석으로는 곡선의 값이 Table I의 Test14-hard NR(14 ms에서 82.84, 9 ms에서 82.30)과 맞고, 점선은 Hi-Drive의 81.22 근처에 있습니다. 다만 캡션은 어느 세트를 그린 것인지 밝히지 않습니다.
- **End-to-end.** QCNet predictor까지 포함하면 한 주기가 65 ms이고, 그래도 Diffusion Planner의 80 ms보다 짧습니다.
- **향상 폭은 Test14-hard에서 가장 큽니다.** 논문은 공격적인 끼어들기처럼 확률은 낮지만 위험한 상호작용을 잡아내기 때문이라고 설명합니다. Throughput이 낮은 planner는 이런 경우를 놓칩니다.

## 한계

- **QMDP는 정보를 얻기 위한 행동을 계획하지 못합니다**(저자 인정). 첫 step 뒤에 미래가 알려진다고 가정하므로, 무언가를 **알아내기 위해** 어떤 action을 고르는 일이 없습니다. 주차된 트럭 뒤를 보려고 조금씩 전진하는 행동이 그런 예입니다. 저자들은 planning 전에 고정된 prediction 집합을 만드는 주행 파이프라인에는 이 가정이 맞는다고 주장합니다. 또 (POMDP-lite를 따라) entropy 감소 reward를 더한 버전을 RockSample(15,15)이라는 단순한 benchmark에서 시험해 DESPOT을 앞섰지만(누적 reward 16.824 대 13.356, 4.2 ms 대 660.7 ms로 157배 빠름), 주행에서는 시험하지 않았습니다.
- **SIMD에는 균일한 작업이 필요합니다**(저자 인정). Scenario tree들의 동작이 서로 많이 다르면 lane이 놀게 됩니다.
- **차선을 전제로 한 설계입니다.** Reference 차선으로 만든 macro-action 9개, Frenet box, IDM, MOBIL은 모두 차선이 있고 전진하는 도로를 가정합니다.
- **Belief의 품질은 predictor에 달려 있습니다.** 불확실성 전체가 QCNet이 낸 고정된 trajectory 집합으로 표현됩니다. nuPlan의 reactive 모드에서도 scenario 안의 agent는 ego에 반응하지 않습니다.
- **밝히지 않은 설정이 있습니다.** Reward 가중치, γ, UCB 상수, λ가 나와 있지 않습니다.
- **실차 실험이 없습니다.** 모든 결과는 서버급 Xeon에서 돌린 nuPlan입니다. NVIDIA Orin에 대한 주장은 다른 논문의 SIMD 수치(AVX2보다 약 2.2배 느림)에서 추정한 것이고 직접 잰 값이 아닙니다.
- **점수 향상은 작습니다.** 다른 POMDP planner보다 1점 정도 높습니다. 구성 요소별 ablation은 throughput을 보고하고, driving score까지 확인한 것은 load balancing뿐입니다. 7단계의 block-diagonal 방식을 전체 교차 평가와 비교한 실험도 없습니다.

## 궁금할 만한 질문

**Q. Lane이 64개가 아니라 수천 개인 GPU를 그냥 쓰면 안 되나요?**
논문의 근거는 두 가지입니다. CPU–GPU 혼합 planner는 데이터를 GPU로 보내고 묶음 결과를 기다리는 데 시간을 잃습니다. GPU 전용 planner는 branch divergence를 겪습니다. 미래마다 필요한 로직이 다르면("양보" 대 "추월") warp 하나가 두 경로를 차례로 실행합니다. CPU에서는 mask를 쓰는 8-wide SIMD로 divergence의 비용을 낮게 유지할 수 있고, 데이터 전송은 아예 없습니다. 차량 입장에서 실질적인 요점은 CPU는 항상 있고 GPU는 대개 인식에 쓰느라 바쁘다는 것입니다.

**Q. QMDP는 POMDP를 너무 거칠게 근사한 것 아닌가요?**
그렇습니다. 다만 거친 지점은 구체적으로 하나입니다. 무언가를 알아내는 일에 전혀 가치를 두지 않습니다. 각 scenario 안에서는 미래가 알려져 있으므로, 다른 운전자의 의도를 드러내 줄 action이라도 그 점에 대해서는 점수를 받지 못합니다. 유지되는 것은 여러 미래에 대한 평균이고, 드문 끼어들기를 잡아내는 것이 바로 이 평균입니다. nuPlan에서는 완전한 POMDP planner들보다 점수가 조금 높았습니다. 같은 시간 안에 더 완전한 모델을 얕게 탐색하는 것보다 scenario 64개를 깊게 탐색하는 쪽이 낫다는 것이 한 가지 이유라고 우리는 해석합니다. 정보 수집이 중요한 곳(시야가 가려진 모퉁이)에서는 더 약할 것입니다.

**Q. 1000배는 실제로 어디에서 오나요?**
곱해지는 요인이 두 가지입니다. Thread가 약 8배를 줍니다. 나머지, 즉 한산한 교통에서 약 29배이고 혼잡한 교통에서 약 130배인 부분은(Figure 4와 5에 대한 우리의 해석입니다) single-thread 설계에서 옵니다. 포인터 대신 평평한 배열을 쓰는 것, 두 가지 형태의 SIMD, 그리고 tree 8개가 같은 코드를 실행하게 만드는 QMDP 분해입니다. 직렬 planner는 agent가 늘면 급격히 느려지지만, 벡터화한 planner는 명령 하나로 agent 8개를 검사하기 때문에 거의 느려지지 않습니다.

**Q. 왜 8개 lane이 모두 같은 깊이에서 일해야 하나요?**
SIMD 묶음은 가장 느린 lane이 끝나야 끝나기 때문입니다. Leaf 근처의 노드를 확장한 lane은 rollout을 금방 마치고, root 근처에서 시작한 lane이 계속 시뮬레이션하는 동안 mask된 채 놉니다. Load-balancing UCB는 tree 8개를 모두 같은 깊이 쪽으로 살짝 유도합니다. 측정된 이득은 크지 않습니다. 대부분의 장면에서 1.06배 미만이고, 90%가 넘는 시뮬레이션에서 깊이가 어긋날 때 1.24배입니다.

**Q. 탐색을 50–100배 더 하는데 왜 driving score는 1점 정도만 오르나요?**
점수가 포화되기 때문입니다. Figure 7을 보면 tree가 약 14 ms에서 최대 크기에 도달하고 점수도 같은 시점에 평평해집니다. 이전 planner들도 259–503 ms를 써서 이미 비슷한 점수에 도달했습니다. 속도의 가치는 주로 두 가지입니다. 같은 품질이 이제 100 ms 주기 안에 넉넉하게 들어간다는 점, 그리고 드물고 위험한 미래가 중요한 hard 세트에서 향상이 나타난다는 점입니다.

**Q. 차량 탑재 컴퓨터에서도 돌아갈까요?**
측정된 바 없습니다. 저자들은 코드가 AVX-512와 ARM NEON도 지원한다고 하고, Jetson AGX Orin에서 SIMD 코드가 자신들의 AVX2 서버보다 약 2.2배 느리다는 수치를 인용합니다. 이를 그대로 받아들이면 14 ms는 약 30 ms가 되는데, 코어 8개를 통째로 쓸 수 있을 때의 이야기입니다. 실제 차에서는 그 코어를 인식, prediction, SLAM과 나눠 써야 합니다. 또 end-to-end 65 ms라는 수치는 서버에서 QCNet prediction에 약 50 ms가 든다는 뜻입니다(65 − 14, 우리가 계산한 값).

## 실전 관점

**주차 스택에서의 위치.** 서로 다른 교훈 두 가지를 얻을 수 있습니다. 첫째는 구현 기술입니다. Sampling 기반 주차 planner는 시간의 대부분을 충돌 검사와 edge 평가에 씁니다. 이 논문의 방법(SoA 배치, 산술 계산으로 인덱싱하는 포인터 없는 평평한 tree, AVX2 broad phase와 SAT narrow phase로 명령 하나에 후보 8개 처리)은 RRT\* 계열 planner에 그대로 적용할 수 있고, VAMP가 manipulator에서 이미 보여 준 바 있습니다. LA3T\*의 target tree와 수많은 짧은 연결 시도는 8개 lane을 채우기에 알맞은, 균일하고 반복적인 작업입니다. 둘째는 상호작용입니다. 주차장에서의 불확실성은 "저 차가 후진으로 나올까?", "저 보행자가 건널까?" 같은 것입니다. Sampling한 미래들에 대해 대기, 서행, 진행 같은 macro-action으로 QMDP를 푸는 방식은 사람이 직접 짠 대기 규칙을 원리에 근거한 방법으로 바꿔 줍니다. Scenario에는 sampling된 초기 state도 들어가므로, SLAM에서 오는 localization 불확실성도 belief에 넣을 수 있습니다.

**실제 차에서 문제가 될 부분.**

- **차선이 없습니다.** Frenet frame, 차선 변경 macro-action, IDM으로는 후진 기어가 들어가는 주차 기동을 표현할 수 없습니다. Macro-action은 sampling 기반 주차 planner가 만든 후보 path여야 하고, broad phase에는 x-y 기준 box나 path에 정렬한 box가 필요합니다.
- **Occlusion.** QMDP의 맹점이 곧 주차장의 핵심 문제입니다. 주차된 차와 기둥이 시야를 가립니다. "보려고 조금 나가 보는" 행동에 가치를 두지 않는 planner는 시야가 가려진 모퉁이에서 지나치게 소심하거나 지나치게 대담해집니다.
- **Prediction.** QCNet 같은 모델은 도로 데이터로 학습한 것이고, 주차 칸에서 빠져나오는 차는 학습한 적이 없습니다.
- **하드웨어.** 논문의 수치는 thread 8개를 통째로 쓸 수 있는 서버 CPU에서 나온 것입니다. 차량 탑재 컴퓨터는 코어를 인식, SLAM과 나눠 써야 합니다.

**일주일 안에 해 볼 실험.** 좁은 공간용 planner의 충돌 검사기를 SoA + AVX2로 옮깁니다. 명령 하나로 차량 footprint 8개를 장애물 box와 비교하고, broad phase에는 평평한 배열로 만든 STR-tree를, narrow phase에는 SAT를 씁니다. 실제 주차 시나리오에서 전후의 edges/ms를 측정합니다. 위험 부담이 적고, 그 검사기를 쓰는 모든 planner가 빨라지는 작업입니다.

**논문 아이디어.** 주차장 상호작용을 위한 vectorized QMDP입니다. Scenario에 다른 agent의 의도와 함께 SLAM에서 온 ego 차량의 pose 불확실성을 넣고, macro-action으로는 target-tree 주차 planner가 만든 continuous-curvature path를 씁니다. 가려진 모퉁이를 위해 값싼 정보 수집 항(저자들이 언급한 entropy 보너스)을 더하면, 저자들이 인정한 가장 큰 한계까지 다룰 수 있습니다.

## 용어 정리

- **POMDP**: 로봇이 전체 state를 알지 못하고 belief, 즉 가능한 state들의 분포를 놓고 추론하는 planning 모델.
- **QMDP**: 첫 action 뒤에는 불확실성이 사라진다고 가정하는 근사. Sampling한 미래 하나하나가 모든 것을 아는 별개의 문제가 됩니다.
- **Scenario**: sampling한 미래 하나. 시작 state와, 다른 모든 agent의 고정된 trajectory로 이루어집니다.
- **SIMD lane**: CPU 명령 하나가 동시에 처리하는 자리 하나(AVX2에서는 8개).
- **Global / local vectorization**: 서로 다른 scenario tree 8개의 같은 step을 묶는 것 / 노드 하나의 충돌 검사에서 agent들을 묶는 것.
- **Data-Oriented Design / Structure of Arrays (SoA)**: 여러 항목의 같은 필드를 메모리에 연속으로 저장해 CPU가 SIMD register에 한 번에 불러올 수 있게 하는 설계.
- **STR-tree**: bounding box들의 균형 잡힌 spatial index. 충돌 검사의 broad phase에 씁니다.
- **Tree construction throughput**: planning 시간 1 ms당 만든 tree edge 수. 이 논문의 속도 지표입니다.
