> **TL;DR** Bidirectional sampling-based planner는 출발점에서 tree 하나, 목표점에서 tree 하나를 키워 둘을 잇습니다. 잇는 edge가 장애물을 지나는 것으로 드러나면, 보통은 reverse tree를 버리고 다시 만드는데 이것이 느립니다. G3T*는 그 대신 두 끝점이 이미 공유하는 node를 거쳐 짧은 우회로를 "접붙여서(graft)" search를 다시 시작하지 않습니다. 여기에 sampling 영역을 줄이는 기법과 최적성을 지키는 sampling 일정을 더해, R²–R⁸ benchmark에서 기존 최고 planner FIT*보다 첫 경로를 최대 33% 빠르게 찾습니다. 어수선한 주방에 손을 뻗는 실제 8-DoF 로봇 팔에서는 더 낮은 비용으로 성공률 80%를 기록했는데, EIT*는 33%, FIT*는 70%였습니다.

| 한눈에 보기 | |
|---|---|
| **과제** | Single-query 최적 motion planning. 출발점에서 목표점까지 충돌 없는 짧은 경로 하나 |
| **입력 → 출력** | 출발 state, 목표 영역, 장애물 지도 → 충돌 없는 경로. 시간이 지나며 최적에 가까워짐 |
| **핵심 아이디어** | Forward tree와 reverse tree가 장애물을 지나는 edge로 연결에 실패하면, reverse search를 다시 시작하지 않고 공유 neighbor를 거쳐 2개 edge 우회로를 접붙임 |
| **실험 환경** | OMPL benchmark R²–R⁸(장애물 배치 2종, 각 100회)과 실제 DARKO 8-DoF manipulator의 주방 모델 |
| **대표 결과** | FIT* 대비 median 초기 시간 최대 33.15% 단축. 실제 환경 성공률 80% 대 70%(FIT*), 33%(EIT*) |
| **코드** | OMPL planner로 공개: github.com/Liding-Zhang/ompl_g3t |

## 왜 이 논문인가

주차와 직접 관련된 논문입니다. TargetTree-RRT\*(T-ASE 2022) 같은 target-tree 주차 planner와 좁은 공간 주차 planner는 바로 이 논문이 겨루는 sampling-based informed planner 계열이고, 이 논문이 공략하는 고통(두 search tree가 만나기 어려운 좁은 통로)은 좁은 칸에 차를 넣는 고통과 같습니다. FIT\*, AIT\*, EIT\*를 만든 그룹의 논문이라서, "informed trees" 계열이 2025년에 어디까지 와 있는지 깔끔하게 들여다볼 수 있습니다.

이 논문에서 얻을 것은 두 가지입니다. 아주 흔하고 구체적인 bidirectional search 실패에 대한 구체적인 기법(grafting), 그리고 G3T\*가 각 부품을 어떻게 쓰는지를 통해 현대 informed planning 도구상자(informed set, GuILD subset, lazy reverse search)를 둘러보는 것입니다. G3T\*를 직접 돌리지 않더라도, 이 논문은 AIT\*/EIT\*/FIT\* 세계를 보여 주는 좋은 지도입니다.

## 먼저 알아둘 것

- **Sampling-based planning.** 공간 전체를 격자로 나누는 대신, free space에 무작위 sample state를 뿌리고 가까운 것끼리 이어 graph나 tree를 만든 다음 그 위에서 경로를 찾습니다. RRT와 PRM이 원조입니다. 격자 탐색이 못 버티는 고차원에서도 됩니다.
- **RRT\*와 asymptotic optimality (점근적 최적성).** RRT\*는 도는 동안 경로를 계속 개선하고, sample이 무한히 많아지는 극한에서 최적 경로로 수렴합니다. "Anytime"은 언제든 멈춰 지금까지 최선의 경로를 가져갈 수 있다는 뜻이고, "asymptotically optimal"은 결국 진짜 최적에 도달한다는 뜻입니다.
- **Informed set.** 비용이 c인 경로를 하나 찾으면, 최적 경로는 출발점과 목표점을 초점으로 하고 c를 긴 지름으로 하는 타원(n차원에서는 길쭉한 hyperellipsoid) 안에만 있을 수 있습니다. 그 타원, 즉 **informed set** 안에서만 sampling하면 도움 안 되는 영역에 sample을 낭비하지 않습니다. Informed RRT\*가 도입했습니다.
- **Bidirectional과 lazy-reverse search.** Tree 하나를 출발점에서, 하나를 목표점에서 키워 중간에서 만나는 것이 대개 tree 하나보다 빠릅니다. 현대 planner(AIT\*, EIT\*, FIT\*)는 reverse tree를 **lazy**하게 만듭니다. 비싼 충돌 검사를 건너뛰고 heuristic "cost-to-go"만 추정해 forward tree를 안내합니다. 실제 충돌 검사는 forward tree가 합니다. Reverse tree는 값싼 정찰병입니다.
- **Lebesgue measure.** 영역의 기하학적 부피일 뿐입니다(2D는 면적, 3D는 부피, n차원은 hypervolume). 논문은 두 후보 sampling 영역의 크기를 비교해 더 작은 쪽을 고르는 데 씁니다.

## 문제

Bidirectional search는 두 tree가 악수하려 하기 전까지는 빠릅니다. 악수는 forward tree의 node v_s에서 reverse tree의 node v_t로 가는 edge입니다. Reverse tree는 충돌 검사 없이 lazy하게 만들어졌으므로, 그 edge가 실제로는 장애물을 지날 수 있습니다. Forward search가 마침내 실제 검사를 해서 그 edge가 실패하면, 그다음에 벌어지는 일이 병목입니다.

| 접근 | 실패한 연결 edge를 처리하는 방식 | 실패하는 지점 |
|---|---|---|
| 전통적 asymmetric bidirectional (AIT\*, EIT\*, FIT\*) | Lazy 검사 해상도를 높이고 목표점에서 **reverse search를 다시 시작** | 다시 만든 reverse tree는 모양이 달라질 수 있고 같은 v_s에 계속 닿으려 함. 반복된 restart가 좁은 통로 planning을 느리게 함 |
| Greedy informed set / GuILD subset | Sampling 영역을 줄여 최적화를 가속 | 그것만으로는 점근적 최적이 아님. GuILD는 손으로 맞춘 "beacon" 점이 필요하고 local optimum에 빠질 수 있음 |

그래서 약점이 둘로 나뉩니다. 하나는 구조적입니다. Edge 하나가 나쁘다고 tree 전체를 버립니다. 다른 하나는 최적화 품질입니다. 수렴을 빠르게 하는 기법이 진짜 최적에 도달하는 보장을 깎아먹을 수 있습니다. G3T\*는 각각에 대한 해법 하나씩, 그리고 둘을 안전하게 꿰매는 세 번째를 제안합니다.

![Figure 1. Grafting 아이디어를 세 장면으로. 왼쪽: lazy reverse tree(초록)가 충돌 검사 없이 목표점에서 자랍니다. 가운데: forward tree(주황)가 출발점에서 자라고, 연결을 시도하는 곳에서 한 공유 node는 invalid common neighbor(파랑, 우회로가 여전히 장애물에 걸림), 다른 node는 valid common neighbor(노랑, 우회로가 장애물을 비켜감)입니다. 오른쪽: grafting한 forward tree가 valid neighbor를 거쳐, reverse tree를 다시 만들지 않고 solution path(빨강)로 이어집니다. (논문 그림)](fig1.jpg)

## 핵심 아이디어

세 가지 수를 두고, 각각 위의 약점 하나를 고칩니다.

1. **Grafting (접붙이기).** 연결 edge (v_s, v_t)가 실패하면 restart하지 않습니다. v_s와 v_t *둘 다*의 neighbor인 sample("common neighbor")을 봅니다. 그런 node v′마다 두 edge로 된 우회로 v_s → v′ → v_t를 제공합니다. 그중 유효한 가장 좋은 것을 골라 끼워 넣습니다. Search가 이어집니다.
2. **Greedy GuILD subset.** 경로가 생긴 뒤 sampling 영역을 줄입니다. 경로 위의 node 하나(**beacon**)를 골라 문제를 두 개의 더 작은 타원으로 나누는데, 두 타원의 부피 합이 가장 작아지게 고르고, 주로 그 안에서 sampling합니다.
3. **Historical distributed sampling.** 영역을 줄이면 빨라지지만 local optimum에 갇힐 수 있습니다. 그래서 각 sample batch를 작은 greedy 영역과 전체 informed set으로 나누고, 최근 batch가 경로를 실제로 얼마나 개선했는지에 따라 비율을 옮깁니다. 이것이 최적에 도달하는 보장을 되살립니다.

**비유.** 친구와 서로를 향해 터널을 팝니다. 만났는데 계획한 접합부에 바위가 정확히 박혀 있습니다. 옛날 방식: 친구가 자기 터널을 통째로 메우고 자기 쪽에서 다시 시작합니다. Grafting 방식: 두 사람 다 몇 미터 뒤에 이미 곁가지가 있습니다. 바위를 비켜가는 곁가지 한 쌍을 골라 연결하고 계속 갑니다. 두 번째 아이디어는 다음에 어디를 팔지에 관한 것입니다(지금 경로 근처에 집중하되, 더 짧은 터널을 놓치지 않게 다른 곳도 조금 팝니다).

| | 전통적 asymmetric bidirectional | G3T\* |
|---|---|---|
| 실패한 연결 edge | Reverse tree를 다시 시작 | 공유 neighbor를 거쳐 우회로를 접붙임 |
| 첫 경로 이후 sampling 영역 | Informed set | 주로 더 작은 greedy GuILD subset |
| 영역을 줄일 때의 최적성 | GuILD 단독: 보장 안 됨 | Historical sampling 일정이 되살림 |

## 작동 방식

```flow
1. Sampling | historicalSampling()이 batch를 뽑습니다. 첫 경로가 생기기 전까지는 free space 전체에 균등하게.
2. RGG 구성 | getRadius()가 연결 반경 r(m)을 정하고, 가까운 sample끼리 graph를 이룹니다.
3. Lazy reverse search | 목표점에서 값싼 reverse tree를 키웁니다. Heuristic만, 전체 검사 없이.
4. Forward search | 실제로 충돌 검사한 forward tree를 reverse tree 쪽으로 키웁니다.
5. 나쁜 edge면 graft | Edge 끝점의 common neighbor를 찾아 유효한 우회로를 끼웁니다. 없으면 lazy reverse search를 갱신합니다.
6. Greedy GuILD subset | 경로가 생기면 beacon을 골라 sampling 영역을 두 작은 타원으로 줄입니다.
7. Historical sampling | 최근 비용 개선에 따라 각 batch를 greedy 영역과 전체 informed set으로 나눕니다. 최적성을 위해.
```

바깥 loop가 논문 Algorithm 1입니다. Sampling, 반경 설정, lazy reverse search, 그다음 유효한 edge를 더하거나 나쁜 edge를 우회해 접붙이는 forward search, 그리고 가지치기입니다. 5-7단계가 세 가지 기여입니다.

![Figure 2. GuILD 아이디어. 바깥의 노란 타원이 informed set(현재 경로를 이길 수 있는 모든 영역)입니다. Solution path(주황) 위에서 beacon 점(초록)을 골라, 문제를 front 타원 X_G2f(출발점에서 beacon)와 back 타원 X_G2b(beacon에서 목표점)로 나눕니다. Greedy 점(노랑, v_f와 v_b)이 그 두 작은 타원의 크기를 정하고, 둘을 합쳐도 informed set보다 훨씬 작으므로 sample이 도움이 되는 곳에 모입니다. 회색 블록은 장애물 X_obs입니다. (논문 그림)](fig2.jpg)

### 1-2단계: Sampling과 random geometric graph 구성

Free space의 sample은 반경 r(m) 안의 다른 모든 sample과 연결되어 random geometric graph (RGG)를 이룹니다. 반경은 sample 수 m이 늘수록 줄어, graph를 연결된 채로 두되 쓸데없이 조밀해지지는 않게 합니다.

```
r(m) = γ · ( log m / m )^(1/n)
```

m은 sample 수, n은 차원, γ는 덮어야 할 영역의 부피에 묶인 상수입니다. 핵심 성질은 sample이 많을수록 → 반경이 작을수록 → graph가 더 촘촘해진다는 것입니다. Node v의 이웃은 r(m) 안의 모든 sample입니다.

```
N(v) = { v′ ∈ X_sample : ‖v − v′‖₂ ≤ r(m) }
```

이 이웃이 grafting을 가능하게 하는 바탕이고, 다음 단계가 이를 씁니다.

### 3-4단계: Lazy reverse, 실제 forward

Reverse tree는 heuristic 추정과 값싼 "lazy" 검사만으로 목표점에서 자라서 빠르지만, 몰래 장애물을 지나는 edge를 품고 있을 수 있습니다. Forward tree에 좋은 cost-to-go 추정을 주려고 존재합니다. Forward tree는 출발점에서 자라며 비싸고 전체적인 충돌 검사를 하므로 그 edge는 믿을 수 있습니다. 이 비대칭 분담(값싼 정찰병, 꼼꼼한 건설자)은 FIT\*/EIT\*에서 물려받았고, G3T\*는 둘이 나쁜 edge에서 만났을 때 벌어지는 일만 바꿉니다.

### 5단계: Grafting, 핵심 기여

여기가 논문의 심장입니다(Algorithm 2). Forward tree가 node v_s에 닿아 reverse tree의 node v_t에 edge E(v_s, v_t)로 연결하려는데, 전체 충돌 검사가 그 edge는 장애물에 걸린다고 말합니다.

**Common neighbor**는 v_s와 v_t *둘 다*에서 반경 r 안에 있는 sample v′입니다.

```
Q_comNeigh(v_s, v_t) = { v′ ∈ X_sample : v′ ∈ N(v_s) ∩ N(v_t) }
```

그런 v′마다 **edge-pair**, 즉 두 edge (v_s, v′)와 (v′, v_t)를 제공합니다. 둘을 합치면 직접 edge가 실패한 지점을 *비켜* v_s에서 v_t로 가는 우회로가 됩니다. Planner는 모든 edge-pair를 모아 두 부분으로 된 key로 정렬합니다.

```
key(v′) = ( c(v_s, v′) + c(v′, v_t) ,          ← 우회로의 총 비용
            e(v_s, v′) + e(v′, v_t) )           ← 검증에 드는 effort
```

c는 edge 비용(경로 길이), e는 heuristic effort(대략 충돌 검사가 얼마나 비쌀지)입니다. Pair를 먼저 비용으로, 다음 effort로 정렬해, 검증도 싸면서 가장 짧은 우회로가 맨 앞에 옵니다. 가장 좋은 pair는 이렇습니다.

```
b_EP = edge-pair들에 대한 key(v′)의 argmin
```

Planner는 맨 위 후보를 집어 먼저 값싼 **lazy 검사**를 하고, 그것을 통과할 때만 비싼 **full 검사**를 합니다(Algorithm 2, 8-10줄). Pair가 유효하면 v′를 forward tree에 넣고 search가 이어집니다. Reverse tree restart는 없습니다. 어떤 common neighbor도 유효한 pair를 주지 못할 때만 lazy reverse search 갱신으로 물러납니다.

구체적인 추적입니다. 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 직접 edge (v_s, v_t)는 길이 1.0이지만 벽을 지납니다. Common neighbor가 셋 있습니다.

| 우회 경유 | c(v_s,v′) + c(v′,v_t) | 유효? | 선택? |
|---|---|---|---|
| v′₁ (벽 바로 위) | 1.15 | 예 | 예, 유효한 것 중 최저 비용 |
| v′₂ (멀리 돌아) | 1.9 | 예 | 아니오, 더 김 |
| v′₃ (벽 아래) | 1.2 | 아니오 (여전히 벽에 걸림) | 아니오 |

Planner는 비용으로 정렬해 v′₁을 먼저 시도하고, lazy와 full 검사를 통과하면 v_s → v′₁ → v_t를 끼웁니다. 직접 edge는 길이 1.0, 우회로는 1.15로, reverse tree를 다시 만드는 것을 피하는 작은 대가입니다.

### 6단계: Greedy GuILD subset

비용 c(ξ)인 경로가 생기면 informed set(더 나은 경로를 담을 수 있는 타원)이 정의되지만, 첫 경로가 길었다면 여전히 거대할 수 있습니다. GuILD가 이를 줄입니다. 경로 위의 node 하나, **beacon** v_beacon을 골라 경로를 front(출발점 → beacon)와 back(beacon → 목표점)으로 나눕니다. 각 부분이 자기만의 작은 타원을 갖습니다. Beacon은 *두 타원 부피의 합*이 가장 작아지게 고릅니다(Algorithm 3).

```
v_beacon = 경로 위 node v에 대한 [ λ(X_GuILDf) + λ(X_GuILDb) ]의 argmin
```

λ는 Lebesgue measure(부피)입니다. 말로 풀면, 현재 경로 위의 모든 점 가운데 waypoint로 썼을 때 search 공간을 가장 작은 두 타원으로 쪼개는 점을 고르는 것입니다. 논문은 한 걸음 더 나아갑니다("greedy"). 각 절반 안에서 출발점-점-beacon 거리를 *최대화*하는 vertex를 찾아, 최종 greedy 타원 X_G2f와 X_G2b의 크기를 정합니다. 이 greedy subset은 평범한 informed set보다 작아서, sample이 경로를 가장 많이 개선하는 곳에 떨어집니다.

왜 이렇게 할까요? Informed set의 부피는 현재 비용에 달려 있습니다. 나쁜 첫 경로는 "full state space measure λ(X)와 비슷하거나 더 큰" 타원을 주는데, 이러면 search를 거의 좁히지 못합니다. 두 작은 타원으로 쪼개는 것이 어수선한 장면에서 informed sampling이 실제로 효과를 내게 만드는 열쇠입니다.

### 7단계: Historical distributed sampling

Greedy subset 안에서만 sampling하면 빠르지만 위험합니다. 더 짧은 경로가 그 작은 타원 *바깥*에 있을 수 있는데, 거기서 sampling을 하지 않으면 영영 못 찾아 local optimum에 갇힐 수 있습니다. 해법(Algorithm 4)은 각 batch를 greedy 영역 X_G2와 나머지 informed set으로 나누고, 그 비율을 경로가 아직 얼마나 개선되는지로 정하는 것입니다.

두 비율이 이를 움직입니다. **Current cost improvement**는 가장 최근 경로를 이전 경로와 비교합니다.

```
Υ_CCI = ( c(ξ_prev) − c(ξ_curr) ) / c(ξ_prev)
```

**Historical cost improvement**는 지금까지 본 모든 CCI 값의 평균입니다.

```
Υ_HCI = (1 / N_imp) · Σ Υ_CCI,i          지금까지의 N_imp번 개선에 대해
```

논리는 이렇습니다.

- 아직 경로 없음 → free space 전체에 균등하게 sampling.
- 첫 경로 발견 → greedy 영역 X_G2 안에서 sampling해 빠르게 수렴.
- 그 뒤로는 경로가 개선될 때마다 Υ_CCI와 Υ_HCI를 비교.
  - **미미한 개선 (Υ_CCI < Υ_HCI):** greedy 영역이 말라가는 중. "level"을 올리고 batch의 *더 많은* 부분을 greedy 영역에 부어(임계값 θ_thold = 3까지) 마지막 이득을 짜냅니다.
  - **상당한 개선 (Υ_CCI ≥ Υ_HCI):** 아직 개선 중. Level을 reset하고 남은 batch M − M_XG2를 더 넓은 informed set에 넣어, 멀리 있는 더 나은 경로도 찾을 수 있게 합니다.

개선이 쌓일수록 historical 평균 Υ_HCI가 0 쪽으로 흐르므로, Υ_CCI ≥ Υ_HCI 조건이 결국 켜져 sample을 전체 informed set으로 되돌립니다. 이것이 점근적 최적성을 되살립니다. Planner가 나머지 공간을 영영 무시할 수 없기 때문입니다.

![Figure 3. G3T\* 제어 loop. Grafting이 들어간 path search(왼쪽 위)가 현재 경로 ξ_curr를 greedy GuILD beacon selector에 넘기고, selector가 greedy 영역 X_G2를 만듭니다. 개선할 때마다 cost improvement ratio(CCI, 왼쪽 아래)와 그 historical 평균(HCI)을 갱신합니다. 오른쪽의 "cost improvement analysis"가 결정합니다. 미미한 이득(Υ_CCI < Υ_HCI)은 sample을 X_G2에 더 밀어넣고 level을 올리며, 상당한 이득(Υ_CCI ≥ Υ_HCI)은 level을 reset하고 더 넓은 informed set X_f를 sampling합니다. (논문 그림)](fig3.jpg)

### 보장

균등 sampling을 항상 다시 섞으므로 공간의 모든 부분이 결국 탐색되고, 따라서 경로가 있으면 G3T\*는 찾아내며(probabilistic completeness), sample이 무한한 극한에서 최적 비용에 도달합니다(asymptotic optimality). 논문은 둘 다 명시하고 historical sampling 일정과 연결합니다.

## 예시로 따라가기

**논문에 실린 실제 과제.** DARKO 8-DoF 모바일 manipulator의 주방-pepper 문제(Figure 4)입니다. 팔이 주방 모델의 좁은 아래 선반에서 pepper 상자를 꺼내 조리 구역으로 올려야 하는데, 어수선한 8차원 configuration space에서 꺼내 뻗는 좁은 동작입니다.

![Figure 4. 왼쪽: 실제 DARKO 팔의 출발 configuration(낮은 선반으로 손을 뻗음)과 목표 configuration(조리 구역 위), planning 시간 예산 1.0 s. 가운데: EIT\*, FIT\*, G3T\*의 30회 solution-cost 상자 그림. 각 점이 한 번의 실행이고 상자가 분포이며 낮을수록 좋습니다. 오른쪽: 성공률 막대. G3T\*가 median 비용이 가장 낮고 성공 막대가 가장 높습니다. (논문 그림)](fig4.jpg)

Planning 호출 한 번을 따라가 봅시다.

| 단계 | 일어나는 일 |
|---|---|
| 출발 | 낮은 선반 깊숙한 곳의 팔 관절 configuration. 목표는 조리 구역 configuration. |
| 첫 sample | 선반에서 조리 구역까지 경로가 하나라도 나올 때까지 8-D free space에 균등하게. |
| 연결 시도 | Forward tree의 configuration이 reverse tree의 configuration에 연결하려는데, 관절 공간의 직선 edge가 선반 틀에 걸림. |
| Graft | 틀을 비켜가는 common-neighbor configuration이 유효한 우회로를 줌. 끼워 넣고 restart 없음. |
| 축소 | 첫 경로가 생기자 선반 입구 근처의 beacon이 문제를 나눔. Sample이 꺼내는 동작 주변의 두 좁은 타원에 집중. |
| 다듬기 | 개선마다 점수를 매기고, 이득이 큰 동안은 일부 sample을 전체 informed set에 보내 팔 경로가 계속 짧아짐. |
| 결과 | 1.0 s 안에 유효하고 짧은 경로. 30회에서 G3T\* 성공률 80%, median 비용 17.94. |

세 planner의 숫자, 30회, 예산 1.0 s 기준:

| Planner | 성공률 | Median solution 비용 |
|---|---|---|
| EIT\* | 33.33% | 20.79 |
| FIT\* | 70% | 22.69 |
| **G3T\*** | **80%** | **17.94** |

G3T\*는 더 자주 성공하고, 성공했을 때 더 짧은 경로를 찾습니다. 이 좁은 꺼내기 동작에서 성공률을 끌어올리는 것은 grafting이고, 비용을 낮추는 것은 greedy subset입니다.

## 결과

**실험 구성.** OMPL에서 Planner-Arena / PDT 도구로 RRT-Connect, Informed RRT\*, BIT\*, AIT\*, EIT\*, FIT\*과 비교했습니다. 2D 형태의 장애물 배치 두 가지를 고차원으로 키웠습니다. **Dividing Wall-gaps (DW)**, 작은 틈이 난 벽 통로(다중 좁은 통로 시험)와 **Random Rectangles (RR)**, 축 정렬된 상자를 무작위로 놓은 것입니다. 각각 R², R⁴, R⁸에서, 각 100회씩, 성공률과 median 초기 해 시간과 median 경로 비용을 측정했습니다. 공통 설정: RGG 상수 η = 1.001, rewire factor 1.2, RRT 계열은 goal bias 5%, 최대 edge 길이는 R²/R⁴/R⁸에 대해 0.5 / 1.25 / 3.0, level-up 임계값 θ_thold = 3. 대표 비교 대상은 이 계열의 이전 최고인 FIT\*입니다.

![Figure 5. 두 benchmark 배치를 2D로 그린 그림. (a) Dividing Wall-gaps: 경로가 통과해야 하는 좁은 틈이 난 수직 벽들. 단위 정사각형에서 출발점 (0.1, 0.5), 목표점 (0.9, 0.5). (b) Random Rectangles: 출발점과 목표점 사이에 임의로 놓인 상자들. 둘 다 열 가지 변형으로 돌렸고 R²에서 R⁸까지 키웠습니다. (논문 그림)](fig5.jpg)

**Median 초기 시간과 비용, G3T\* 대 FIT\*** (Table I. t는 초, c는 경로 길이 단위, 100회. "init ⇑"는 median 초기 시간의 단축폭)

| 시나리오 | FIT\* t_init | FIT\* c_init | FIT\* c_final | G3T\* t_init | G3T\* c_init | G3T\* c_final | init ⇑ |
|---|---|---|---|---|---|---|---|
| DW − R² | 0.0193 | 1.3932 | 1.1244 | 0.0157 | 1.1541 | 1.0670 | 18.65% |
| DW − R⁴ | 0.0280 | 2.1506 | 1.5960 | 0.0190 | 1.8604 | 1.2844 | 32.14% |
| DW − R⁸ | 0.0374 | 3.4391 | 2.5419 | 0.0250 | 3.0613 | 2.1880 | 33.15% |
| RR − R² | 0.0398 | 0.8950 | 0.8401 | 0.0319 | 0.8822 | 0.8191 | 19.85% |
| RR − R⁴ | 0.0923 | 1.9647 | 1.6257 | 0.0721 | 2.0197 | 1.5579 | 21.88% |
| RR − R⁸ | 0.1471 | 3.4760 | 2.3011 | 0.1104 | 3.3030 | 2.2335 | 24.95% |

표를 읽는 법은 다음과 같습니다.

- **승부는 첫 경로까지의 속도입니다.** 여섯 시나리오 모두에서 G3T\*가 초기 해에 더 빨리 도달합니다. DW-R²의 18.65%에서 DW-R⁸의 33.15%까지입니다. 이득이 차원이 높을수록, 통로가 좁을수록(DW가 RR보다) 커지는데, 이곳이 바로 reverse tree restart가 가장 아팠던 곳이므로 grafting을 원인으로 가리킵니다.
- **Final 비용도 모든 행에서 더 낮습니다.** G3T\*의 수렴 비용(c_final)이 여섯 모두에서 FIT\*보다 낮습니다. 예로 DW-R⁴에서 1.2844 대 1.5960입니다. Greedy GuILD subset이 유력한 이유입니다.
- **한 가지 솔직한 흠: 초기 비용이 더 나쁠 때도 있습니다.** RR-R⁴에서 G3T\*의 *초기* 비용은 2.0197로 FIT\*의 1.9647보다 높고, RR-R⁸에서는 둘이 가깝습니다. G3T\*는 경로를 더 빨리 얻지만 항상 더 짧은 첫 경로를 얻지는 않습니다. 그다음 더 낮은 final 비용까지 최적화합니다. Grafting한 우회로는 restart를 피하려고 치르는 작은 비용 대가이고(5단계 추적처럼), 이와 일치합니다.
- **시간에 따른 성공과 비용(Figure 6).** 논문의 비용-대-시간 그림은 G3T\*가 높은 성공률에 가장 먼저 도달하고 주어진 MaxTime(DW-R²의 0.06 s에서 RR-R⁸의 1.0 s까지) 안에서 가장 낮은 median 비용에 안착함을 보여 줍니다. RRT-Connect, Informed RRT\*, BIT\*과의 격차는 크고, 의미 있는 격차는 AIT\*/EIT\*/FIT\*과의 것인데 G3T\*가 그 격차를 앞섭니다.
- **실제 환경(위 표).** DARKO 팔에서 G3T\*는 성공률(80% 대 70%, 33%)과 median 비용(17.94 대 22.69, 20.79) 모두에서 1.0 s 예산에 두 baseline을 이깁니다.

## 한계

- **대부분 기하학적 benchmark.** DW와 RR은 2D에서 키운 추상적인 장애물 장이고, 실제 로봇은 주방-pepper 과제뿐인데 그것도 과제 하나, 팔 하나, 30회입니다.
- **개선이 점진적입니다.** FIT\* 대비 이득은 시간에서 수십 %, 비용에서 분수 단위이고 자릿수가 바뀌는 수준이 아닙니다. Informed-trees 계열의 개량이지 새 패러다임이 아닙니다.
- **Grafting이 초기 비용을 올릴 수 있습니다.** 우회로는 실패한 직접 edge보다 길어서, 일부 시나리오(RR-R⁴)에서 더 나쁜 초기 비용으로 나타납니다. 논문은 grafting이 얼마나 자주 발동하는지나 평균 비용 대가를 수치화하지 않습니다.
- **Kinodynamic이나 nonholonomic 제약이 없습니다.** 모두 직선 edge를 쓰는 configuration space의 경로 길이입니다. 차의 곡률 제한(target-tree 주차 planner의 설정)은 다루지 않습니다.
- **일정 parameter가 손으로 정해졌습니다.** Level-up 임계값 θ_thold = 3과 batch 분할 level이 고정 상수이고, 논문은 이에 대한 민감도를 살피지 않습니다.
- **Grafting이 graph 밀도에 달려 있습니다.** Common neighbor는 나쁜 edge 근처에 sample이 충분히 조밀할 때만 존재합니다. 아주 성긴 graph(초기, sample이 적을 때)에서는 grafting이 아무것도 못 찾아 어차피 reverse-search 갱신으로 물러날 수 있는데, 논문은 이 물러남 비율을 재지 않습니다.
- **실제 과제의 재현성.** 성공률(33%, 70%, 80%)이 30회에서 나오므로 1%p가 한 번의 3분의 1도 안 됩니다. 실제 과제의 신뢰구간은 넓습니다.

## 궁금할 만한 질문

**Q. "common neighbor"가 정확히 무엇이고, 그것을 거쳐 grafting하면 왜 장애물을 피하나요?**
실패한 edge의 두 끝점 모두에서 연결 반경 안에 있는 sample 점입니다. 직접 edge v_s → v_t는 장애물을 지나지만, common neighbor v′는 옆으로 비켜 있어서 두 edge 경로 v_s → v′ → v_t가 장애물을 돌아갈 수 있습니다. Planner는 common neighbor 여러 개를 검사해 유효한 가장 싼 우회로를 남기므로, 근처 sample 중 하나라도 비켜가는 길을 주면 grafting이 됩니다.

**Q. Reverse tree 다시 시작이 얼마나 비싸길래 그걸 피하는 게 논문 전체인가요?**
Restart는 목표점에서 reverse tree를 더 촘촘한 검사 해상도로 다시 만드는데, 새 tree는 모양이 다를 수 있으면서도 실패를 일으킨 같은 forward node에 다시 닿아야 하기 때문입니다. 좁은 틈이 많은 통로에서는 이것이 반복되어, planner가 실제 경로를 뻗는 대신 정찰병을 다시 만드는 데 시간을 씁니다. Grafting은 tree 재건을 국소적인 두 edge 접붙이기로 바꿉니다.

**Q. G3T\*는 자기가 기반으로 삼은 FIT\*과 무엇이 다른가요?**
FIT\*은 이미 비대칭 lazy-reverse / full-forward search를 적응형 batch 크기로 합니다. G3T\*는 그걸 다 유지하면서 세 가지를 더합니다. Reverse-tree restart 대신 grafting, 평범한 informed set 대신 greedy GuILD subset, 그리고 최적성을 지키는 historical sampling 일정입니다. Benchmark 이득(초기 시간 최대 33% 단축, 더 낮은 final 비용)이 이 셋이 FIT\* 위에 더하는 것입니다.

**Q. 작은 greedy 영역에서 주로 sampling하면 최적성 보장이 깨지지 않나요?**
그것만으로는 깨집니다. 그래서 historical sampling이 있습니다. 일정이 항상 일부 sample을 전체 informed set에 보내고, historical 개선 평균이 0으로 흐르므로 greedy 영역이 더는 이득을 못 줄 때 planner가 결국 더 넓은 set을 sampling하도록 강제됩니다. 그 섞음이 논문의 completeness와 optimality 주장이 기대는 바탕입니다.

**Q. 속도 향상은 실제로 grafting에서 오나요, subset에서 오나요?**
논문의 분류를 보면 grafting이 더 빠른 *초기* 시간을 이끌고(이득이 restart가 아팠던 곳, 즉 좁은 DW 통로와 고차원에서 가장 큽니다), greedy subset이 더 낮은 *final* 비용을 이끄는 것으로 보입니다. 각각을 떼어 낸 ablation은 없으므로, 이 해석은 어느 지표가 어느 시나리오에서 움직이는지에서 나온 것이지 통제된 시험에서 나온 것은 아닙니다.

**Q. 이것이 target-tree RRT\* 같은 nonholonomic 주차 planner에 도움이 될까요?**
Grafting 아이디어는 차량 동역학이 아니라 graph 연결성에 관한 것이라 원리상으로는 그렇습니다. 하지만 여기 우회로 edge는 직선입니다. 차에 쓰려면 우회로의 두 edge가 주행 가능한(continuous-curvature) 호여야 하고, "common neighbor" 검사가 차의 도달 가능 집합을 존중해야 합니다. 그 적응은 논문에 없고 실제로 품이 드는 작업입니다.

## 실전 관점

**주차 스택에서의 위치.** Target-tree 주차 planner, Informed RRT\*, 좁은 공간 주차 planner와 같은 planner 계열이고, 같은 병목(좁은 공간에서 첫 유효 경로를 빨리 얻은 뒤 다듬기)을 겨냥합니다. Grafting 기법은 bidirectional 주차 planner가 어려워하는 바로 그 순간, 즉 진입 선회 쪽 경로와 최종 칸 pose 쪽 경로가 연결하려다 잇는 기동이 옆 차나 기둥을 스쳐 실패하는 순간을 노립니다. Greedy GuILD subset은 정형화된 주차 geometry에 자연스럽게 맞습니다. 좋은 beacon이 분명하기 때문입니다(전진 접근과 후진 진입 사이의 회전 지점).

**실제 차에서 문제가 될 부분.** 여기 edge는 configuration space의 직선입니다. 차는 (x, y, θ)에서 직선을 달릴 수 없습니다. Grafting한 우회로 v_s → v′ → v_t는 차가 실제로 따라갈 수 있는 두 개의 continuous-curvature 구간이어야 하고, common neighbor를 검사한다는 것은 선분이 아니라 도달 가능하고 충돌 없는 호를 검사한다는 뜻입니다. Benchmark도 순수하게 기하학적이고 state를 완벽히 안다고 가정합니다. 실제 차의 주차 planner는 AVM/SLAM pose 오차와 움직이는 장애물을 상대로 도는데, 이 논문은 둘 다 다루지 않습니다. 그리고 이득은 첫 경로가 수십 % 빠른 것인데, 이것이 주차에서 의미가 있으려면 곡률 제약이 있는 edge로 옮겨도 살아남아야 합니다.

**일주일 안에 해 볼 실험.** 코드가 공개된 OMPL planner이므로, 가장 싼 실험은 끼워 넣어 비교하는 것입니다. 같은 OMPL 주차 장면(차 두 대 사이의 칸, 좁은 통로)에서 G3T\*, FIT\*, target-tree 주차 planner를 돌려 첫 경로까지의 시간과 final 비용을 잽니다. 이것이 nonholonomic 버전에 투자하기 전에, 주차 형태의 장애물 장에서 grafting이 도움이 되는지 알려 줍니다. 도움이 된다면 다음 단계는 continuous-curvature 우회 호로 grafting을 그 planner 안에 시제품으로 넣는 것입니다.

**논문 아이디어.** 분명한 빈자리는 kinodynamic grafting입니다. "nonholonomic bidirectional planning을 위한 grafting"으로, common neighbor를 거치는 우회로가 주행 가능한 호 한 쌍이 되는 것입니다. 이것은 이 논문과 TargetTree-RRT\* 사이에 정확히 놓이고 AVP에 바로 쓸모가 있습니다. 두 번째 빈자리는 pose 불확실성 아래의 grafting입니다. Reverse tree가 노이즈 있는 SLAM 지도 위에 세워지면(주차장이 바로 그렇습니다) "invalid edge" 문제가 더 흔해지고, common-neighbor 검사를 강건하게 만든 버전(pose covariance 아래에서 장애물을 비켜갈 때만 우회로를 받아들이는)은 이 planning 기법을 robust SLAM과 잇습니다.

## 용어 정리

- **Bidirectional search**: 출발점에서 하나, 목표점에서 하나, tree 두 개를 키워 잇는 것.
- **Lazy reverse search**: forward tree를 안내하려고 값싼 heuristic 검사(전체 충돌 검사 없이)로 만든 reverse tree.
- **Informed set**: 출발점과 목표점을 초점으로, 현재 경로 비용을 긴 축으로 하는 타원(hyperellipsoid). 더 나은 경로를 담을 수 있는 유일한 영역.
- **Grafting**: 실패한 연결 edge를, reverse tree를 다시 시작하는 대신 공유 neighbor를 거친 두 edge 우회로로 바꾸는 것.
- **Common neighbor**: 실패한 edge의 두 끝점 모두에서 연결 반경 안에 있는 sample.
- **GuILD subset**: 경로를 beacon에서 나눠 만든 두 타원으로 된 더 작은 sampling 영역. "greedy"는 쓸모 있는 선에서 가장 작게 크기를 잡음.
- **Lebesgue measure**: 영역의 기하학적 부피. 합쳐진 타원 크기를 최소화하는 beacon을 고르는 데 씀.
- **Asymptotic optimality**: sample이 무한한 극한에서 진짜 최적 경로 비용에 수렴하는 성질.
