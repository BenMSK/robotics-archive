> **TL;DR** MPNet은 RRT\*를 모방하도록 학습한 planner입니다. 장애물의 point cloud, 현재 state, goal을 넣으면 network가 다음 waypoint를 예측하고, planner는 path를 양쪽 끝에서 키워 가운데서 만나게 합니다. 논문은 2D 문제부터 7-DOF Baxter 팔까지, RRT\*보다 100배 이상 빠르게 cost 차이 10% 이내의 path를 찾는다고 보고합니다. Network가 잇지 못한 구간은 그 구간만 고전적인 planner에 넘기므로 probabilistic completeness도 유지됩니다.

> **고전인 이유:** MPNet은 고전적인 planner를 경쟁 상대가 아니라 fallback으로 두면, neural planner가 빠르면서도 최악의 경우에 대한 보장을 지킬 수 있다는 것을 보였습니다. 여기서 나온 두 방식, 즉 "network가 path를 만들고 oracle이 고치는 방식"과 "network가 RRT\*에 sample을 대 주는 방식"은 지금도 sampling 기반 planner에 학습을 넣는 표준적인 두 방법입니다.

| 한눈에 보기 | |
|---|---|
| **과제** | 장애물이 많은 workspace에서 두 configuration을 잇는, 충돌 없고 최적에 가까운 path를 1초보다 훨씬 짧은 시간에 찾기 |
| **입력 → 출력** | 장애물 point cloud + 현재 configuration + goal configuration → 다음 configuration. 이를 반복해 waypoint로 이루어진 path 전체를 만듭니다 |
| **핵심 아이디어** | RRT\*의 해로 학습한 network가 waypoint를 제안하고, collision checker가 모든 구간을 검증하며, network가 잇지 못한 구간만 RRT\*가 고칩니다 |
| **실험 환경** | 2D와 3D의 점 로봇, SE(2)와 SE(3)의 rigid body, 7-DOF Baxter 팔. 비교 대상은 OMPL의 RRT\*, Informed-RRT\*, BIT\* |
| **대표 결과** | 평균 planning 시간 0.02–0.42 s. 같은 cost(5% 이내)에 도달하는 데 Informed-RRT\*는 1.06–15.58 s가 걸립니다. Hybrid replanning을 쓰면 성공률 100% |
| **코드** | 논문에는 구현 parameter와 영상이 있는 project page(sites.google.com/view/mpnet/home)만 적혀 있고 저장소 링크는 없습니다 |

## 왜 이 논문인가

Network 하나가 주차 planner가 문제 십만 개를 푸는 모습을 지켜봤다고 합시다. 그러면 숙련된 운전자가 출발하기 전에 기동 전체를 떠올리듯이, 이 network도 다음 path를 그냥 **그려 낼** 수 있을까요? 그리고 100번 중 95번을 맞힌다면, 나머지 5번은 어떻게 해야 할까요?

Ichter et al. (2018)은 network에 **어디를 sampling할지**만 맡기고 planning 자체는 고전적인 planner에 남겨 두었습니다. MPNet은 한 걸음 더 나갑니다. Network가 path를 직접 만들고, 고전적인 planner는 network가 실패한 곳에서만 불러옵니다. Sampling 기반 planner를 중심에 두고 학습으로 안내만 하는 learned-sampling 주차 planner(예: IROS 2023의 committed trajectory distribution planner)와는 설계의 반대편 끝에 있는 방식입니다.

이 논문은 network에 도움이 필요한 지점을 숨기지 않고, 속도를 버리지 않으면서 그 도움을 주는 깔끔한 방법을 보여 줍니다. 이 글을 다 읽으면 planning loop를 화이트보드에 적을 수 있고, 각 보장이 어디에서 나오는지, 차량에 쓰려면 무엇을 바꿔야 하는지 말할 수 있을 것입니다.

## 먼저 알아둘 것

- **Configuration space와 collision checker.** Configuration은 로봇의 자세를 정하는 데 필요한 값 전부입니다. 점 로봇이면 (x, y), 평면 위의 강체면 (x, y, θ), Baxter 팔이면 관절 각도 7개입니다. Planner는 이 공간에서 장애물을 직접 볼 수 없고, 어떤 configuration이 충돌하는지를 collision checker에 물어볼 수 있을 뿐입니다. 이 논문도 같은 가정을 유지합니다. MPNet이 제안하고 collision checker가 판정합니다.
- **전문가 역할의 RRT\*와 그 보장의 뜻.** RRT\*는 무작위 sample로 tree를 키우면서 계속 rewiring합니다. RRT\*는 **probabilistically complete**합니다. Path가 존재한다면 sample 수가 늘수록 path를 찾을 확률이 1에 가까워진다는 뜻입니다. 또 **asymptotically optimal**합니다. Sample이 늘수록 path가 최적에 가까워진다는 뜻입니다. 느리지만 믿을 만해서 선생으로 쓰기에 좋습니다. 이 논문의 학습용 path는 모두 RRT\*가 찾은 해이고, waypoint의 목록 형태로 저장됩니다.
- **Imitation learning (모방 학습).** 시연 데이터로 하는 지도학습입니다. 입력은 상황이고 정답은 전문가가 그다음에 한 행동입니다. Reward도 시행착오도 없습니다.
- **Dropout.** Forward pass마다 뉴런의 일부를 무작위로 끄는 학습 기법입니다. 보통은 테스트할 때 끕니다. MPNet은 테스트할 때도 **켜 둡니다**. 그래서 같은 입력을 넣어도 호출할 때마다 출력이 조금씩 다릅니다.
- **Bidirectional planning (RRT-Connect).** 출발점과 goal에서 tree를 하나씩 키우고, 한 step마다 둘을 이어 보려고 시도합니다. 긴 탐색 하나가 goal을 찾는 것보다 짧은 탐색 두 개가 서로 만나는 쪽이 대개 빠릅니다.

## 문제

저자들은 이상적인 planner의 조건으로 completeness와 optimality 보장, 1초 미만의 계산 시간, 환경이 복잡해져도 떨어지지 않는 성능을 꼽습니다. 기존 방법은 종류마다 이 중 하나를 포기합니다.

| 종류 | 하는 일 | 부족한 점 |
|---|---|---|
| RRT\* | Uniform sampling과 rewiring | Asymptotically optimal하지만, d차원에서 ε만큼 최적에 가까운 path를 얻으려면 sample이 1/ε^d 수준으로 필요합니다 |
| Informed-RRT\*, BIT\* | 현재 path를 개선할 수 있는 타원체 안에서만 sampling | Informed-RRT\*는 첫 path를 찾기부터 어려운 문제에서 고전합니다. 둘 다 차원이 높아지면 느려집니다 |
| Lazy edge evaluation | 후보 path 위의 edge만 충돌 검사 | Edge를 고르는 방법에 크게 좌우되고, 장애물이 많은 환경에서는 성능이 제한적입니다 |
| Learned sampler (예: Ichter et al.의 CVAE) | Network가 고전적인 planner에 sample을 제안 | 탐색은 빨라지지만 network의 출력은 path가 아니라 sample 집합입니다 |
| Value Iteration Networks, Universal Planning Networks | Network가 planner 전체를 흉내 냄 | 이산적인 과제만 풀 수 있거나, 새 환경에 일반화되지 않습니다 |
| L2RRT | 학습한 latent 공간에서 RRT를 실행 | Latent 공간의 path가 실제 path에 대응한다는 보장이 없고, 그 반대도 마찬가지입니다 |

1/ε^d가 어느 정도인지 숫자로 봅시다. 최적과의 차이를 절반으로 줄이려면(ε을 0.2에서 0.1로) 2D 문제는 sample이 약 4배, 7차원 팔은 약 128배 필요합니다(식에서 우리가 계산한 값입니다). RRT\*가 평면에서는 몇 초, 팔에서는 몇 분이 걸리는 이유입니다.

정리하면, network처럼 빠르면서 sampling 기반 planner처럼 보장이 있는 방법이 없었습니다.

## 핵심 아이디어

Planner를 network 두 개로 나누고, 두 network가 내놓는 결과를 모두 검사하는 고전적인 뼈대로 감쌉니다.

- **Enet** (encoder network)은 장애물 point cloud를 latent 벡터 Z로 압축합니다.
- **Pnet** (planning network)은 Z, 현재 configuration c_t, goal c_T를 받아 다음 configuration ĉ_(t+1)을 출력합니다. 이 출력을 다시 현재 state로 넣으면 path가 waypoint 하나씩 자랍니다.
- **뼈대**는 평범한 planning 코드입니다. Collision checker가 직선 구간을 하나하나 검증하고, 실패한 구간은 다시 계획하며, 마지막 수단으로 RRT\*를 씁니다.

Pnet은 Dropout을 켠 채로 실행되므로 무작위성을 가진 함수입니다. 이 덕분에 두 가지 이득을 봅니다. 실패한 구간을 다시 시도하면 다른 결과가 나오고, 여러 번 호출하면 RRT\*에 줄 만한 sample이 적당히 퍼져서 나옵니다.

![Figure 1. 같은 문제를 네 가지 방법으로 푼 결과. (a) MPNet은 중간 waypoint 두 개(초록)만 놓고 끝냅니다. (b) RRT*, (c) Informed-RRT*, (d) BIT*는 주변에 분홍색 tree를 크게 키운 뒤에야 비슷한 빨간 path에 도달합니다. (논문 그림)](fig1.jpg)

Figure 1 한 장에 논문의 주장이 다 들어 있습니다. 고전적인 planner 세 개는 분홍색 tree를 키워서 빨간 path를 찾습니다. MPNet에는 tree가 아예 없고 초록색 waypoint 몇 개만 있습니다.

**비유.** 경험 많은 배달 기사는 주소를 받아도 지도를 뒤지지 않습니다. "큰 사거리까지 가서 주유소를 지나 학교 앞에서 좌회전"처럼 waypoint 몇 개를 기억에서 꺼냅니다. 그런 다음 구간을 하나씩 확인합니다. 한 구간이 공사로 막혀 있으면 그 구간만 다시 생각합니다. 그래도 길이 안 나오면 그때 내비게이션 앱을 켜고, 그것도 그 구간에 대해서만 켭니다. 기사의 기억이 Pnet, 구간 확인이 collision checker, 내비게이션 앱이 RRT\*입니다.

| 질문 | Learned sampler (Ichter et al.) | MPNet |
|---|---|---|
| Network의 출력 | Planner의 그래프에 넣을 sample | Path의 다음 waypoint |
| Path를 만드는 주체 | 항상 고전적인 planner | Network. 고전적인 planner는 실패한 구간에만 관여 |
| 보장의 근거 | Uniform sample의 비율 | 고전적인 fallback(path 방식) 또는 나중에 뽑는 uniform sample(sampling 방식) |

## 작동 방식

Network가 path를 만드는 방식인 MPNetPath는 다음 순서로 동작합니다.

```flow
1. 장애물 encoding | Enet이 point cloud를 latent 벡터 Z로 바꿉니다. 문제마다 한 번만 합니다.
2. Bidirectional neural planning | Pnet이 출발 쪽 path와 goal 쪽 path를 번갈아 가며 waypoint 하나씩 늘립니다. 한 step마다 직선 검사로 두 끝을 이어 봅니다.
3. Lazy states contraction | 충돌 없이 바로 이어지는 waypoint 사이의 중간 waypoint를 지웁니다.
4. Feasibility 검사 | 남은 구간을 모두 작은 간격으로 따라가며 collision checker로 확인합니다.
5. Neural replanning | 이어지지 않는 waypoint 쌍을 새 출발과 goal로 삼아 2번 단계를 다시 실행합니다. 시도 횟수는 정해져 있습니다.
6. Hybrid replanning | 그래도 이어지지 않는 쌍은 RRT\*가 그 두 waypoint 사이만 계획합니다.
```

![Figure 2. 왼쪽: 학습. Enet이 장애물 point cloud x_obs를 Z로 바꾸고, Pnet이 Z, 현재 state c_t, goal c_T를 받아 다음 state를 예측합니다. 회색 상자는 continual learning의 제약 조건이고, 저장해 둔 memory M에 대한 loss가 커지지 않아야 한다는 뜻입니다. 오른쪽: 실행. Pnet의 출력이 다음 입력으로 되돌아가고, 일부 뉴런은 무작위로 꺼집니다(점선 원). (논문 그림)](fig2.jpg)

두 network는 함수 호출 두 개로 쓸 수 있습니다.

```
Z       = Enet(x_obs)                 문제마다 한 번
ĉ_(t+1) = Pnet(Z, c_t, c_goal)        waypoint마다 한 번
```

x_obs는 장애물 point cloud, Z는 그 embedding, c_t는 현재 configuration, c_goal은 goal입니다. ĉ_(t+1)의 모자 기호는 예측값이라는 표시입니다. Figure 2의 오른쪽 절반이 이 loop입니다. 예측값이 다음 c_t가 됩니다.

### 1단계: 장애물 encoding

**입력**은 장애물의 raw point cloud 또는 voxel grid이고, **출력**은 벡터 Z 하나입니다.

Enet은 point cloud에는 fully connected network를, voxel에는 3D CNN을 씁니다. Planning 문제마다 한 번만 실행하므로, 뒤에 waypoint가 몇 개 나오든 비용은 한 번만 듭니다.

학습 방법은 문제에 따라 다릅니다. 점 로봇과 SE(2) 문제에서는 Enet을 contractive autoencoder (CAE)로 따로 사전 학습합니다. Encoder가 point cloud를 Z로 압축하고, decoder가 Z에서 point cloud를 복원해 보며, loss는 다음과 같습니다.

```
l_AE = (1 / N_obs) · Σ ‖x − x̂‖²  +  λ · Σ (θ_e)²
```

x는 point cloud, x̂는 복원한 point cloud, N_obs는 학습 workspace의 수, θ_e는 encoder의 weight, λ는 regularization 가중치입니다(값은 논문에 없습니다). 첫 항은 "Z에 장애물을 다시 그릴 만큼의 정보가 들어 있어야 한다"는 뜻입니다. 둘째 항은 논문에 적힌 식대로라면 encoder weight가 커지는 것을 막는 항이고, 입력이 조금 바뀌었을 때 embedding이 크게 흔들리지 않게 합니다. 저자들은 이런 autoencoder가 시도해 본 다른 encoder보다 planning 성능이 좋았다고 보고합니다. 학습이 끝나면 decoder는 버립니다.

Baxter와 SE(3) 문제에서는 사전 학습을 따로 하지 않습니다. Enet과 Pnet을 함께 학습하고, planning loss의 gradient가 encoder까지 흘러갑니다.

### 2단계: Bidirectional neural planning

**입력**은 Z, 출발, goal이고 **출력**은 성긴 path입니다. 실패하면 아무것도 돌려주지 않습니다.

Path 두 개를 유지합니다. σ_a는 출발에서, σ_b는 goal에서 시작합니다. 논문의 Algorithm 3은 짧아서 그대로 적을 수 있습니다.

```
σ_a = [출발],  σ_b = [goal]
최대 N번 반복:
    c_new = Pnet(Z, σ_a의 끝, σ_b의 끝)
    σ_a 뒤에 c_new를 붙임
    steerTo(σ_a의 끝, σ_b의 끝)이 성공하면:     # 직선에 충돌이 없음
        σ_a와 σ_b를 이어서 반환
    σ_a와 σ_b의 역할을 바꿈
실패를 반환
```

두 가지를 눈여겨봐야 합니다. 첫째, Pnet에 주는 "goal"은 원래의 goal이 아닙니다. **상대편** path의 현재 끝점입니다. 그래서 두 path가 서로를 향해 다가갑니다. 둘째, 반복이 끝날 때마다 역할을 바꾸므로 확장이 번갈아 일어납니다. 출발 쪽에서 한 step, goal 쪽에서 한 step입니다.

가운데에 벽이 있는 10 × 10 지도에서 따라가 봅시다(지어낸 숫자이고 논문 값이 아닙니다).

| 반복 | 확장하는 쪽 | 새 waypoint | 두 끝을 잇는 직선 |
|---|---|---|---|
| 1 | 출발 쪽, (1, 1)에서 | (3, 4) | 벽에 막힘 |
| 2 | Goal 쪽, (9, 9)에서 | (7, 6) | 벽에 막힘 |
| 3 | 출발 쪽, (3, 4)에서 | (5, 5), 벽의 틈 | 충돌 없음. 이어서 반환 |

결과는 출발 → (3, 4) → (5, 5) → (7, 6) → goal입니다. "핵심 state" 몇 개로 이루어진 성긴 path입니다.

기하 구조를 검사하는 곳은 `steerTo` 하나뿐입니다. 두 configuration c1과 c2 사이의 직선을 따라가면서

```
σ(δ) = (1 − δ) · c1 + δ · c2,     δ를 0에서 1까지 작은 간격으로
```

각 점마다 collision checker에 묻습니다. c1 = (0, 0), c2 = (4, 2), δ = 0.25이면 검사하는 점은 (1, 0.5)입니다. 논문은 global planning, replanning, 최종 검사에 서로 다른 간격을 씁니다. 값은 논문이 아니라 supplementary material에 있습니다.

이 첫 pass가 보장하지 **않는** 것도 알아 둬야 합니다. 새 waypoint는 state로서 충돌 검사를 받지만, 연속한 두 waypoint 사이의 구간은 나중에야 검사합니다. 4단계와 5단계가 그 일을 합니다.

### 3단계: Lazy states contraction

**입력**은 waypoint로 이루어진 path이고 **출력**은 더 짧은 waypoint 목록입니다.

흔히 shortcutting 또는 smoothing이라고 부르는 과정입니다. 각 waypoint c_i를 이웃이 아닌 더 뒤의 waypoint와 직선으로 이어 봅니다. `steerTo`가 충돌이 없다고 하면 그 사이의 waypoint를 모두 지웁니다. 논문은 이를 재귀 함수로 구현해 불필요한 state가 남지 않게 합니다.

이 단계는 두 가지 일을 합니다. 먼저 path가 짧아집니다. Pnet은 모방만 하는데도 MPNet의 cost가 RRT\*에 가깝게 나오는 이유입니다. 그리고 뒤에 오는 더 비싼 검사에서 확인할 구간이 줄어듭니다.

### 4단계: Feasibility 검사

**입력**은 줄인 path이고 **출력**은 "feasible"이라는 판정 또는 문제가 있는 구간들입니다.

`isFeasible`은 연속한 모든 쌍에 `steerTo`를 실행합니다. 모든 구간에 충돌이 없으면 path를 반환하고 planner는 끝납니다. 사이 구간이 장애물에 걸리는 연속한 두 waypoint를 **beacon state**라고 부릅니다. 둘 다 유효한 configuration이고, 아직 이어야 할 틈의 양 끝을 표시해 준다는 뜻에서 붙은 이름입니다.

### 5단계: Neural replanning

**입력**은 beacon state 쌍이 남은 path이고 **출력**은 다듬어진 path입니다.

Beacon state 쌍을 더 작은 문제로 만들어 2단계의 bidirectional planner에 되돌려 줍니다. 한쪽 beacon이 출발, 다른 쪽이 goal입니다. Divide and conquer입니다. 전체 문제가 "지도를 가로지르기"였다면 작은 문제는 "이 모서리 하나를 돌아가기"입니다.

Pnet이 확률적이므로 두 번째 시도는 첫 번째와 같은 결과를 내지 않습니다. Replanning을 한 번 돌 때마다 path를 다시 줄이고(3단계) 다시 검사합니다(4단계). 이 loop는 최대 N_r번 돌고, 돌 때마다 남은 beacon 사이를 "더 깊고 더 촘촘하게" 파고듭니다. N_r의 값은 supplementary material에 있습니다.

![Figure 3. 문제 하나를 푸는 과정. 출발과 goal은 파란 점입니다. (a) Bidirectional planner가 만든 성긴 path. 노란 점은 사이의 구간이 장애물을 지나가는 beacon state입니다. (b, c) Neural replanning이 beacon state 사이에 새 state(초록)를 넣어 구간의 충돌을 없앱니다. (d) Lazy states contraction이 필요 없어진 state를 건너뜁니다. (e) 최종 path. (논문 그림)](fig4.jpg)

이 단계가 얼마나 중요한지는 논문이 숫자로 말해 줍니다. Replanning이 없으면 MPNet의 성공률은 약 60–70%에 그칩니다. Neural replanning을 쓰면 batch 학습 모델이 94–99%에 도달합니다.

### 6단계: Hybrid replanning

**입력**은 neural replanning을 N_r번 시도하고도 남은 beacon state 쌍이고 **출력**은 path입니다(path가 존재한다면).

아직 이어지지 않은 쌍은 oracle planner에 넘깁니다. 실험에서는 RRT\*가 oracle입니다. Oracle은 원래 문제 전체가 아니라 짧은 국소 문제만 풀기 때문에 속도 이득이 대부분 유지됩니다. Table I에서 hybrid replanning의 평균 시간은 0.04–0.42 s이고 neural replanning만 쓸 때는 0.02–0.38 s입니다.

**Completeness가 유지되는 이유.** MPNet이 남기는 state는 모두 collision checker를 통과했으므로, 어떤 beacon state든 RRT\*의 유효한 출발 또는 goal이 됩니다. 둘 사이에 path가 존재한다면 RRT\*는 1에 수렴하는 확률로 찾습니다. 따라서 MPNetPath는 oracle의 probabilistic completeness를 물려받습니다. 논문은 이를 Theorem 1로 적고 증명은 개요만 제시합니다. 가정은 두 가지입니다. 출발과 goal에 충돌이 없고, path가 적어도 하나 존재한다는 것입니다. 최악의 경우에는 oracle의 복잡도, 즉 sample 수 n에 대해 O(n log n)도 그대로 물려받습니다.

Optimality는 사정이 다릅니다. MPNetPath에는 optimality 보장이 없습니다. Path의 품질은 Pnet이 RRT\*에게서 배운 수준에 shortcutting으로 다듬은 만큼입니다.

### 또 하나의 방식: MPNetSMP

이 방식에서는 RRT\*가 주도하고 network는 어디를 sampling할지만 정합니다(Algorithm 6).

```
c_rand = 출발
i = 1 … n 에 대해:
    i < N_smp 이면:  c_rand = Pnet(Z, c_rand, goal)      # informed sample
    아니면:          c_rand = uniform 무작위 sample
    c_rand를 RRT*의 다음 sample로 넘김
    c_rand가 goal에 도달했으면:  c_rand = 출발            # 같은 길을 다시 걸음
```

처음 N_smp번의 반복 동안은 "무작위" sample 자리에 Pnet의 다음 state가 들어갑니다. Pnet은 출발에서 goal 쪽으로 한 step씩 나아가고, goal에 닿으면 출발에서 다시 시작합니다. Dropout 덕분에 걸을 때마다 길이 조금씩 달라서, sample들이 해가 있을 법한 곳 주변에 띠 모양으로 쌓입니다. N_smp번이 지나면 RRT\*는 평소처럼 uniform sampling을 합니다.

![Figure 5의 윗줄. Simple 2D(a, b)와 complex 2D(c, d) 문제에서 MPNetSMP가 RRT*에 sample을 대 주는 모습. 분홍색 tree가 지도 전체로 퍼지지 않고 빨간 해 주변의 좁은 띠 안에 머뭅니다. 각 그림 아래에 시간 t와 path cost c가 적혀 있습니다. (논문 그림)](fig3.jpg)

Figure 5의 분홍색 tree를 Figure 1의 (b–d)와 비교해 보면 tree가 더 이상 지도를 가득 채우지 않습니다. RRT\* 자체는 건드리지 않으므로 completeness와 asymptotic optimality의 증명이 그대로 적용됩니다(Proposition 2). 대가는 속도입니다. 2D와 3D에서 MPNetSMP는 MPNetPath보다 몇 배 느립니다. 대신 저자들은 MPNetSMP의 path가 모든 방법 중 가장 좋다고 관찰합니다.

### 학습: 데이터를 넣는 세 가지 방식

```flow
1. 전문가 path 생성 | 학습 workspace마다 RRT\*가 출발–goal 문제를 많이 풉니다.
2. Path를 예제로 자르기 | Path의 waypoint c_t, 그 path의 goal c_T, 장애물 point cloud가 입력이고, 다음 waypoint c_(t+1)이 정답입니다.
3. Pnet(과 Enet) 학습 | 예측한 다음 waypoint와 전문가의 다음 waypoint 사이의 제곱 오차를 줄입니다. 한꺼번에 또는 stream으로 학습합니다.
```

**Loss.** 한 step 앞을 예측하는 mean squared error입니다.

```
l_Pnet = (1 / N_p) · Σ (path j) · Σ (step i) · ‖ĉ_(j, i+1) − c_(j, i+1)‖²
```

ĉ는 Pnet의 예측, c는 전문가의 waypoint이고 N_p는 평균을 내는 값입니다. Waypoint가 다섯 개인 path 하나에서 학습 예제가 네 개 나오고, 넷 다 goal이 같습니다. SE(3)에서는 위치와 회전을 따로 계산합니다. l = l_p + β · l_q이고, 예측한 quaternion은 크기로 나눠 정규화한 뒤 전문가의 값과 비교합니다. 회전은 단위 quaternion이어야 하기 때문입니다.

**Offline batch learning (B).** 데이터를 전부 미리 갖고 있고 약 100 epoch 학습합니다.

**Continual learning (C).** 시연이 stream으로 들어오고, network는 하나가 들어올 때마다 gradient step을 밟습니다. 위험은 catastrophic forgetting입니다. 새 예제에 맞추는 step이 전에 배운 것을 지워 버릴 수 있습니다. MPNet은 Gradient Episodic Memory (GEM)를 씁니다. 과거 예제를 작은 memory M에 보관하고, 모든 갱신이 다음 조건을 만족하게 합니다.

```
갱신 후 M에 대한 loss  ≤  갱신 전 M에 대한 loss
```

실제로는 gradient로 확인합니다. 새 예제의 gradient를 g, memory의 gradient를 g_M이라고 합시다. 둘의 내적 ⟨g, g_M⟩이 0 이상이면 이 step은 memory에도 도움이 되거나 적어도 해가 되지 않으므로 그대로 밟습니다. 음수이면 ⟨g′, g_M⟩ ≥ 0을 만족하는 벡터 중 g에 가장 가까운 g′으로 바꿉니다. 이 g′은 작은 quadratic program을 풀어 구합니다.

2차원 예를 들어 봅시다(우리가 든 예입니다). g = (1, −2), g_M = (0, 1)이면 내적이 −2이므로 이대로 밟으면 memory loss가 커집니다. 내적이 음수가 아닌 벡터 중 가장 가까운 것은 g′ = (1, 0)입니다. g에서 memory와 충돌하는 성분만 잘라 내고 나머지는 남깁니다.

M에는 어떤 예제를 넣을까요? 논문은 reservoir sampling을 쓰고 이를 global distribution matching이라고 부릅니다. Stream의 i번째 예제가 |M| / i의 확률로 memory 안의 무작위 항목 하나를 대체합니다. Memory 크기가 1,000이고 10,000번째 예제라면 10%입니다. 이렇게 하면 stream의 모든 예제가 같은 확률로 memory에 남으므로 M이 stream 전체의 분포를 닮습니다.

![Figure 13의 위쪽 그래프. Continual learning 중 seen 환경(simple 2D)에서의 성공률을 memory 선택 방법 네 가지로 비교했습니다. 파랑은 distribution matching (reservoir sampling), 초록과 빨강은 reward와 coverage maximization입니다. 주황은 오차가 큰 예제를 남기는 "surprise"이고 약 82%까지 떨어집니다. (논문 그림)](fig9.jpg)

Figure 13은 memory를 채우는 규칙 네 가지를 비교합니다. 가장 어려운 예제를 남기는 "surprise"는 그럴듯해 보이지만 결과가 가장 나쁩니다. 다른 방법이 92–95% 근처에 머무는 동안 surprise는 82% 근처에 자리 잡습니다(그래프에서 읽은 값입니다). 논문의 설명은 이렇습니다. Loss가 큰 예제로 가득 찬 memory에서는 "memory loss를 키우지 말라"는 제약을 만족하기가 거의 불가능해집니다.

두 번째 memory인 replay buffer B\*에는 모든 시연을 저장합니다. r step마다 여기서 batch를 꺼내 같은 방식의 투영 갱신으로 다시 학습합니다. 저자들은 이 복습이 forgetting을 더 줄여 준다고 보고합니다.

**Active continual learning (AC).** 같은 stream에서 한 가지만 바꿉니다. 처음 N_c개의 시연으로 준비 학습을 한 뒤에는, 들어오는 문제를 MPNet이 먼저 풀어 봅니다. MPNet이 실패했을 때만 전문가를 부르고, 그 시연만 학습에 씁니다.

![Figure 8. 학습에 쓴 전문가 path의 수(단위: 천 개). 파랑: batch와 일반 continual learning은 400,000개를 모두 씁니다. 빨강: active continual learning은 전문가를 훨씬 덜 부르고, simple 2D와 complex 3D에서 차이가 가장 큽니다. (논문 그림)](fig8.jpg)

Figure 8에서 active continual learning이 쓴 path는 simple 2D에서 약 6,000개, complex 2D에서 약 66,000개, complex 3D에서 약 7,000개, rigid body에서 약 94,000개입니다. 나머지 두 방식은 400,000개입니다(막대 그래프에서 읽은 값입니다).

| 학습 방식 | 데이터가 들어오는 방식 | Neural replanning만 썼을 때의 성공률 (simple 2D / complex 2D / complex 3D / SE(2)) |
|---|---|---|
| Offline batch (B) | 모든 path를 한꺼번에, 약 100 epoch | 99.30 / 99.71 / 99.11 / 94.21% |
| Continual (C) | Stream으로, 약 10 epoch | 93.33 / 83.44 / 89.88 / 83.77% |
| Active continual (AC) | Stream으로 들어오되, MPNet이 실패했을 때만 전문가에게 요청 | 96.70 / 84.36 / 96.60 / 87.08% |

저자들은 epoch 수를 같게 주면 세 방식의 성공률이 비슷해진다고 덧붙입니다. 다만 이 말을 뒷받침하는 표는 없습니다.

## 예시로 따라가기

**1부. Figure 3으로 보는 파이프라인.** Figure 3의 다섯 칸을 왼쪽부터 차례로 따라갑니다.

| 칸 | MPNet이 하는 일 | Path의 상태 |
|---|---|---|
| (a) Global planning | 출발과 goal에서 자란 두 path가 만납니다 | 성긴 waypoint 사슬입니다. 두 구간이 장애물 모서리를 가로지르고, 그 구간의 양 끝점이 노란색으로 표시됩니다 |
| (b) Neural replanning | 노란 점 쌍을 새 출발과 goal로 삼아 bidirectional planner에 넘깁니다 | 끊긴 곳에 초록색 state가 새로 생깁니다 |
| (c) Steering | 새로 생긴 짧은 구간을 `steerTo`로 확인합니다 | 이제 모든 구간에 충돌이 없지만 waypoint가 많습니다 |
| (d) Lazy states contraction | 이웃하지 않은 waypoint끼리 바로 이어 봅니다 | 중간 state 대부분을 건너뜁니다 |
| (e) 결과 | | 출발, 중간 waypoint 두 개, goal |

이 예에서는 고전적인 planner가 필요하지 않았습니다. (b)가 여러 번 실패했다면 노란 state 두 개 사이에서만 RRT\*를 실행했을 것입니다.

**2부. 테스트 문제 여덟 개의 실제 숫자.** Figure 4는 개별 문제에서 MPNet의 path(빨강)를 RRT\*의 path(파랑) 위에 겹쳐 그리고, 각각의 시간 t와 cost c를 적어 놓았습니다.

![Figure 4의 윗줄. Simple 2D 문제 두 개(a, b)와 complex 2D 문제 두 개(c, d)에서 MPNetPath(빨강)와 그 선생인 RRT*(파랑)를 비교한 그림. 각 그림 아래의 t_R, c_R은 RRT*의 시간과 path cost이고 t_MP, c_MP는 MPNet의 값입니다. (논문 그림)](fig5.jpg)

![Figure 4의 아랫줄. 같은 비교를 complex 3D(e, f)와 SE(2)의 rigid body(g, h)에서 한 것입니다. (g, h)의 사각형은 path를 따라가는 물체의 pose입니다. 빨강이 MPNet, 파랑이 RRT*입니다. (논문 그림)](fig7.jpg)

| 사례 | RRT\*의 시간 / cost | MPNet의 시간 / cost | 속도 차이, cost 변화 |
|---|---|---|---|
| (a) simple 2D | 4.96 s / 38.23 | 0.02 s / 39.17 | 약 250배, 2.5% 더 긺 |
| (b) simple 2D | 5.35 s / 34.09 | 0.02 s / 34.31 | 약 270배, 0.6% 더 긺 |
| (c) complex 2D | 6.83 s / 45.52 | 0.03 s / 44.31 | 약 230배, 2.7% 더 짧음 |
| (d) complex 2D | 6.22 s / 40.93 | 0.04 s / 41.79 | 약 160배, 2.1% 더 긺 |
| (e) complex 3D | 8.37 s / 49.38 | 0.07 s / 51.37 | 약 120배, 4.0% 더 긺 |
| (f) complex 3D | 9.70 s / 43.35 | 0.08 s / 43.12 | 약 120배, 0.5% 더 짧음 |
| (g) rigid body SE(2) | 26.61 s / 42.98 | 0.38 s / 43.69 | 약 70배, 1.7% 더 긺 |
| (h) rigid body SE(2) | 27.81 s / 39.08 | 0.37 s / 39.71 | 약 75배, 1.6% 더 긺 |

마지막 열은 우리가 계산한 값입니다. 세 가지가 눈에 띕니다. (c)와 (f)에서는 두 path가 서로 다른 길로 가고 MPNet의 path가 오히려 더 짧습니다. 유한한 시간에서 멈춘 RRT\*도 최적은 아니기 때문입니다. 속도 차이는 문제가 어려워질수록 줄어듭니다. 2D의 점 로봇에서 약 250배이던 것이 rigid body에서는 약 70배입니다. 그리고 아랫줄의 (g)와 (h)에서는 빨간 사각형과 파란 사각형이 거의 같은 통로를 따라갑니다. Network가 선생의 끝점만이 아니라 지나가는 길까지 배웠다는 뜻입니다.

## 결과

고전적인 planner는 OMPL 구현을 썼고, 실험 장비는 3.4 GHz Core i7, 32 GB RAM, GTX 1080입니다. MPNet의 network는 PyTorch로 학습한 뒤 TorchScript로 내보내 OMPL 안에서 실행합니다. 네 가지 설정이 같은 절차를 따릅니다. 점 로봇을 쓰는 simple 2D, complex 2D, complex 3D와 SE(2)의 rigid body입니다. 설정마다 workspace 100개에서 RRT\* path를 4,000개씩 만들어 학습합니다. **Seen** 테스트는 같은 workspace 100개에 새로운 출발–goal 쌍을 200개씩 준 것입니다. **Unseen** 테스트는 새 workspace 10개에 쌍을 2,000개씩 준 것입니다.

지표는 평균 planning 시간, path cost (Euclidean 길이), 성공률(테스트 문제 중 푼 비율)입니다. NP는 neural replanning만 쓴 것, HP는 hybrid replanning입니다. B, C, AC는 세 가지 학습 방식입니다.

**평균 planning 시간(초), seen workspace** (Table I). Informed-RRT\*와 BIT\*는 path cost가 MPNetPath의 path cost와 5% 이내로 좁혀질 때까지 실행했습니다. 다섯 번 시행한 평균입니다.

| Planner | 2D simple / complex | 3D complex | SE(2) |
|---|---|---|---|
| Informed-RRT\* | 1.06 / 1.60 | 2.99 | 15.58 |
| BIT\* | 0.59 / 1.79 | 0.19 | 7.16 |
| MPNetSMP + RRT\* (B) | 0.13 / 0.29 | 0.25 | 0.49 |
| MPNetPath NP (C) | 0.02 / 0.05 | 0.07 | 0.41 |
| MPNetPath NP (AC) | 0.03 / 0.06 | 0.08 | 0.53 |
| MPNetPath NP (B) | 0.02 / 0.04 | 0.06 | 0.38 |
| MPNetPath HP (B) | 0.04 / 0.13 | 0.09 | 0.42 |

**평균 planning 시간(초), unseen workspace** (Table I의 괄호 안 값)

| Planner | 2D simple / complex | 3D complex | SE(2) |
|---|---|---|---|
| Informed-RRT\* | 1.10 / 1.49 | 2.76 | 14.80 |
| BIT\* | 0.65 / 1.61 | 0.20 | 6.52 |
| MPNetSMP + RRT\* (B) | 0.13 / 0.23 | 0.23 | 0.39 |
| MPNetPath NP (C) | 0.02 / 0.05 | 0.08 | 0.39 |
| MPNetPath NP (AC) | 0.03 / 0.06 | 0.08 | 0.42 |
| MPNetPath NP (B) | 0.02 / 0.04 | 0.07 | 0.37 |
| MPNetPath HP (B) | 0.07 / 0.14 | 0.12 | 0.41 |

**성공률 %, seen (unseen)** (Table II)

| Planner | 2D simple / complex | 3D complex | SE(2) |
|---|---|---|---|
| MPNetPath NP (C) | 93.33 (93.18) / 83.44 (83.78) | 89.88 (90.86) | 83.77 (86.18) |
| MPNetPath NP (AC) | 96.70 (97.83) / 84.36 (84.08) | 96.60 (95.28) | 87.08 (87.64) |
| MPNetPath NP (B) | 99.30 (98.30) / 99.71 (98.80) | 99.11 (97.76) | 94.21 (95.18) |
| MPNetPath HP (B) | 100 (100) / 100 (100) | 100 (100) | 100 (100) |
| MPNetSMP | 100 (100) / 100 (100) | 100 (100) | 100 (100) |

**7-DOF Baxter** (Table III). 물건이 어지럽게 놓인 테이블 장면 10개이고, 장면마다 L자 모양 테이블 위에 일상 물건 다섯 개가 놓여 있습니다. 학습에는 장면마다 path 900개를 쓰고, 테스트에는 장면마다 새로운 출발–goal 쌍 100개를 씁니다.

| 방법 | 시간 (s) | Path cost | 성공률 % |
|---|---|---|---|
| BIT\*, 첫 path | 0.94 | 13.91 | 83.0 |
| BIT\*, MPNet cost의 40% 이내가 될 때까지 실행 | 9.20 | 10.78 | 56.0 |
| MPNetPath, continual 학습 | 0.81 | 6.98 | 78.6 |
| MPNetPath, batch 학습 | 0.59 | 7.86 | 87.8 |

![Figure 9의 아래 절반. Baxter 테스트 장면 10개 중 2개. 각 줄은 출발 configuration(왼쪽)에서 goal configuration(오른쪽)까지의 과정이고, 마지막에 팔이 테이블 위 물건들 사이의 파란 오리에 닿습니다. (논문 그림)](fig6.jpg)

**SE(3)의 rigid body.** 좁은 통로가 있는 OMPL의 집 안 모양 환경이고, 학습 path 2,000개, 테스트 쌍 500개입니다.

| 방법 | 첫 path까지의 시간 (s) | 평균 path cost |
|---|---|---|
| BIT\* | 2.84 | 836.85 |
| MPNet, continual 학습 | 1.61 | 512.73 |
| MPNet, batch 학습 | 0.96 | 457.80 |

![Figure 12 (두 사례 중 하나). 벽, 문, 기둥이 있는 집 안 모양 환경에서 rigid body를 옮깁니다. Waypoint마다 물체를 빨간색으로 그렸습니다. 빨간 자취는 방과 방 사이의 문을 지나가는 MPNet의 path 하나입니다. (논문 그림)](fig10.jpg)

숫자를 읽는 법은 다음과 같습니다.

- **비교 기준이 MPNet 자신의 path입니다.** 시간 표는 고전적인 planner가 MPNet의 cost를 5% 이내로 따라잡는 데 걸리는 시간을 잰 것입니다. 선생인 RRT\*와 비교하면 MPNetPath가 100배 이상 빠르고 cost는 10% 이내라고 논문은 보고합니다. 다만 Figure 4의 rigid body 사례는 약 70배이므로, "이상"은 "대체로" 정도로 읽는 편이 맞습니다.
- **본문과 표가 완전히 일치하지는 않습니다.** 본문은 simple 2D에서 MPNetPath가 BIT\*보다 80배 이상, Informed-RRT\*보다 30배 이상 빠르다고 적습니다. 표의 값으로 계산하면 0.59 / 0.02 ≈ 30배, 1.06 / 0.02 ≈ 53배입니다. 같은 문장에서 MPNetSMP는 8배와 5배라고 하는데, 표로 계산하면 BIT\* 대비 약 4.5배, Informed-RRT\* 대비 약 8배입니다. 본문에서 두 planner의 이름이 서로 바뀐 것으로 보입니다(우리의 해석입니다).
- **BIT\*가 항상 뒤지는 것은 아닙니다.** Complex 3D에서 BIT\*는 0.19 s로 MPNetSMP(0.25 s)보다 빠릅니다.
- **Network만 썼을 때의 성공률은 높지만 100%는 아닙니다.** Batch 학습 기준으로 94–99%입니다. Hybrid replanning과 MPNetSMP는 네 설정 모두에서 100%입니다. Unseen workspace에서도 성공률은 거의 같습니다(batch 학습 기준 95–99%).
- **Oracle은 평균적으로는 싸지만 항상 그렇지는 않습니다.** Hybrid replanning은 평균 시간을 0.02–0.09 s 늘립니다. 그런데 SE(2)에서 표준편차는 평균 0.42 s에 0.30 s이고, neural replanning은 0.04 s입니다. RRT\*가 불려 나온 문제는 훨씬 오래 걸린다는 뜻입니다.
- **Replanning의 몫이 큽니다.** Replanning이 없으면 성공률은 약 60–70%에 그칩니다.
- **Baxter.** MPNet의 path cost는 BIT\* 첫 path의 절반을 조금 넘는 수준입니다. BIT\*에 시간을 더 줘도 MPNet cost의 40% 이내에 들어오는 문제는 56%뿐입니다. 별도의 pick-and-place 과제에서 BIT\*가 MPNet cost의 10% 이내에 들어오는 데는 약 3분이 걸렸습니다.
- **SE(3).** 성공률은 약 85%입니다. MPNet의 첫 해는 BIT\*의 첫 해보다 빨리 나오고 훨씬 짧습니다. 저자들은 BIT\*가 비슷한 cost에 도달하려면 길게는 몇 분이 걸린다고 덧붙입니다.

## 한계

- **Steering이 직선뿐입니다.** `steerTo`는 configuration space에서 선형 보간을 합니다. 실험은 모두 기하학적인 문제입니다. Kinodynamic이나 nonholonomic 시스템은 없고, kinodynamic planning은 후속 연구에서만 언급됩니다.
- **Completeness는 빌려 온 것입니다.** Network만으로는 잘해야 94–99%를 풉니다. 보장은 RRT\*에서 나오고, 최악의 경우 실행 시간도 RRT\*를 따릅니다.
- **Path 품질의 상한은 선생이 정합니다.** 논문도 path 품질이 "학습 데이터의 품질에 달려 있다"고 적습니다. MPNetPath에는 optimality 보장이 없습니다. RRT\*를 거치는 MPNetSMP에만 있습니다.
- **"Unseen"도 비슷한 환경입니다.** 새 workspace를 같은 생성기에서 뽑습니다. Baxter 테스트는 학습에 쓴 장면 10개를 그대로 쓰고 출발–goal 쌍만 새로 줍니다. SE(3) 테스트도 학습한 그 환경 하나에서 합니다.
- **모든 결과가 1초 미만은 아닙니다.** 논문은 모든 실험에서 평균 시간이 1초 미만이라고 주장하지만, continual learning 모델은 SE(3)에서 1.61 s가 걸립니다.
- **Baxter 결과는 neural replanning만 쓴 것이고** 성공률이 78.6–87.8%입니다. Hybrid replanning이 가장 필요한 실험인데 그 결과는 실려 있지 않습니다.
- **사소한 불일치가 있습니다.** 복잡도를 다루는 절은 network가 oracle 없이 "최대 90%"의 문제에서 성공한다고 적는데, Table II의 batch 모델은 94–99%입니다. 속도 차이를 말하는 문장도 위에서 본 대로 Table I과 맞지 않습니다.
- **세부 사항이 논문 밖에 있습니다.** Network 크기, Dropout 비율, N, N_r, N_smp, 검사 간격, memory 크기는 project page의 supplementary material에 있습니다.
- **환경 encoding은 아직 풀리지 않은 문제입니다.** 저자들도 이를 후속 연구의 첫 번째 항목으로 꼽습니다.

## 궁금할 만한 질문

**Q. Network는 왜 path 전체가 아니라 waypoint를 하나씩 예측하나요?**
한 step만 예측하는 network는 path 길이와 상관없이 입력과 출력의 크기가 고정되어 있고, 어느 state에서든 어느 목표를 향해서든 부를 수 있습니다. 알고리즘의 나머지 부분에 꼭 필요한 성질입니다. Bidirectional planner는 양쪽 끝에서 이 network를 부르고, replanning은 지도 한가운데의 beacon state 두 개 사이에서 부릅니다. Path 전체를 출력하는 network라면 작은 문제에 이렇게 쉽게 다시 쓸 수 없습니다. 논문은 이를 one-step look-ahead 전략이라고 부르고, path 전체를 예측하는 방식과 비교하지는 않습니다.

**Q. 테스트할 때 Dropout을 켜면 noise를 넣는 셈인데, 왜 도움이 되나요?**
Pnet이 결정적이라면 같은 입력에 늘 같은 waypoint를 내므로, 실패한 구간을 다시 시도해도 똑같이 실패합니다. Dropout을 켜면 호출할 때마다 조금 다른 부분 network가 쓰이고, 출력이 근처의 그럴듯한 waypoint들로 퍼집니다. 논문은 이 퍼짐을 두 번 씁니다. Neural replanning에서는 재시도 수단으로, MPNetSMP에서는 sample 생성기로 씁니다. Dropout 비율이 성공률에 미치는 영향은 분석하지 않습니다.

**Q. Fallback이 RRT\*라면 속도 이득은 어디에서 나오나요?**
세 군데에서 나옵니다. 대부분의 문제는 fallback까지 가지 않습니다(batch 모델 기준 94–99%). Fallback까지 가더라도 RRT\*는 문제 전체가 아니라 beacon state 두 개 사이의 짧은 구간만 받습니다. 그리고 그 앞의 과정은 network 호출 몇 번과 충돌 검사뿐입니다. 결과는 Table I에 나와 있습니다. Fallback을 켠 상태의 평균 시간이 0.04–0.42 s입니다.

**Q. MPNetSMP는 Informed-RRT\*와 무엇이 다른가요?**
둘 다 RRT\*의 sample을 한곳으로 모읍니다. Informed-RRT\*는 첫 해가 있어야 하고, 그 뒤에 더 짧은 해가 들어 있을 수 있는 타원 안에서 sampling합니다. 그래서 첫 path를 찾는 데는 도움이 되지 않습니다. MPNetSMP는 첫 해가 필요 없습니다. 학습 때 본 비슷한 환경을 바탕으로, network가 첫 반복부터 path가 지나갈 법한 곳을 제안합니다. 대신 Informed-RRT\*에는 필요 없는 학습 데이터가 필요합니다.

**Q. 한 번도 본 적 없는 환경에서도 동작하나요?**
논문이 말하는 뜻으로는 그렇습니다. 새 workspace 10개에서 batch 모델은 neural replanning만으로 95–99%의 성공률을 유지하고, 이는 seen workspace와 거의 같습니다. 다만 새 workspace는 학습 workspace와 같은 생성기에서 나옵니다(장애물의 종류는 같고 배치만 다릅니다). Baxter와 SE(3) 테스트는 출발과 goal만 바꿉니다. 종류가 아예 다른 장면에서 어떻게 되는지는 시험하지 않았습니다. 우리의 해석으로는 beacon state와 oracle 호출이 늘어나겠지만 틀린 답이 나오지는 않습니다. Collision checker가 여전히 모든 것을 검증하기 때문입니다.

**Q. Mean squared error는 평균을 냅니다. 장애물을 돌아가는 좋은 길이 두 개라면 어떻게 되나요?**
그러면 MSE를 최소로 하는 예측은 두 길 사이에 놓이고, 그곳은 장애물 안일 수 있습니다. 논문은 이 문제를 다루지 않고, adversarial loss 같은 다른 loss도 쓸 수 있다고만 언급합니다. MPNet에서는 나쁜 waypoint가 치명적이지 않습니다. 충돌하는 구간은 `steerTo`가 잡아내고, 다른 Dropout mask로 다시 계획합니다. 문제의 30–40%에서 replanning이 필요한 데는 이 평균화 현상의 영향이 크다고 봅니다(우리의 해석입니다).

**Q. 내 로봇에서 재현하려면 무엇이 필요한가요?**
Workspace마다 전문가 path를 수천 개 만들어 줄 planner(논문은 workspace 100개에 4,000개씩, 모두 400,000개), 각 workspace의 point cloud 또는 voxel grid, collision checker, 그리고 직선(또는 다른 방식의) steering 함수가 필요합니다. Network는 TorchScript로 OMPL 안에서 돌릴 수 있을 만큼 작습니다. 정확한 layer 크기와 hyperparameter는 논문이 아니라 project page에 있습니다.

## 실전 관점

**주차 스택에서의 위치.** MPNetSMP는 learned-sampling 주차 planner의 생각과 가깝습니다. Network가 trajectory가 지나갈 곳을 제안하고 RRT\*가 주도권을 가집니다. MPNetPath는 그런 planner들이 택하지 않은, 더 과감한 선택입니다. Bidirectional neural planner는 bidirectional planning의 특성을 활용한 learning-based sampling 연구(JKRS 2026)와도 맞닿아 있습니다. 주차는 본래 양방향 문제이고, TargetTree-RRT\*는 이미 goal 쪽을 continuous-curvature path의 tree로 만들어 둡니다.

**실제 차에서 문제가 될 부분.**

- **`steerTo`가 더 이상 직선이 아닙니다.** 기어 변경을 포함한 continuous-curvature 또는 Reeds–Shepp 연결로 바꿔야 합니다. 충돌 없는 두 pose 사이에 짧은 연결이 아예 없을 수도 있으므로, beacon state가 논문의 2D 지도에서보다 훨씬 자주 나올 것입니다.
- **Shortcutting에도 비용이 듭니다.** Waypoint를 건너뛰려면 남은 waypoint 사이를 잇는 주행 가능한 곡선이 있어야 합니다. 주차 칸 근처에서는 그런 곡선이 들어갈 공간이 없을 수 있습니다.
- **Pose를 MSE로 예측하는 문제.** Heading은 한 바퀴 돌면 제자리로 오는 값이고, 주차 칸 하나에도 가능한 기동이 여러 개 있습니다. 좋은 기동 두 개의 평균은 좋은 기동이 아닙니다. Dropout의 noise만으로는 이 여러 갈래를 구분하기에 부족할 수 있습니다.
- **Encoder는 고정된 workspace를 봅니다.** 주차장에서의 입력은 차가 움직일 때마다 바뀌는 local LiDAR 또는 AVM occupancy입니다.

**일주일 안에 해 볼 실험.** 기존 sampling 기반 planner가 찾은 주차 해에서 (x, y, cos θ, sin θ) waypoint를 뽑아 작은 Pnet을 학습합니다. 조건은 local occupancy grid와 주차 칸 pose입니다. 기존 steering과 collision check를 그대로 두고 MPNetSMP 방식으로만 씁니다. 첫 해까지 걸린 시간과 최종 cost를 uniform sampling, 그리고 learned committed-trajectory sampler와 비교합니다. 예측한 pose가 아예 연결되지 않는 빈도도 함께 기록합니다. 이 숫자를 보면 MPNetPath를 시도할 가치가 있는지 판단할 수 있습니다.

**논문 아이디어.** "Nonholonomic oracle을 쓰는 hybrid replanning"입니다. Network가 기동 전체의 성긴 pose를 제안하고, 연결에 실패한 구간에서만 TargetTree-RRT\*를 실행합니다. Oracle이 probabilistically complete하기만 하면 MPNet의 completeness 논증이 그대로 성립합니다. 아직 아무도 답하지 않은 질문은 차량형 시스템에서 beacon state 쌍이 얼마나 많이 생기는지, 그리고 oracle 호출이 속도 이득을 다 깎아 먹지는 않는지입니다.

**2026년의 독자가 가져갈 것.** 오래 남는 것은 역할 분담입니다. 흔한 경우는 network가 처리하고, 고전적인 planner는 **실패한 구간에만** 쓰며, 증명은 고전적인 planner의 보장을 물려받습니다. 논문은 불편한 숫자도 숨기지 않습니다. Replanning이 없으면 network만으로는 60–70%만 성공합니다. 구조가 무엇이든 새로운 neural planner를 볼 때는 같은 질문 두 가지를 던져야 합니다. Fallback이 없을 때의 성공률은 얼마인가, 그리고 fallback은 무엇인가.

## 용어 정리

- **Enet / Pnet**: 장애물을 Z로 바꾸는 encoder, 그리고 Z와 현재 state, goal을 받아 다음 configuration을 예측하는 network.
- **MPNetPath / MPNetSMP**: network가 path를 출력하는 방식, 그리고 network가 RRT\*에 sample만 대 주는 방식.
- **steerTo**: 두 configuration 사이의 직선을 작은 간격으로 따라가며 각 점의 충돌을 검사하는 함수.
- **Beacon state**: 직선으로 이으면 충돌하는 연속한 두 waypoint. MPNet은 이 둘 사이를 다시 계획합니다.
- **Lazy states contraction**: shortcutting. 바로 이을 수 있는 waypoint 사이의 중간 waypoint를 지우는 과정.
- **Hybrid replanning**: neural replanning으로 잇지 못한 beacon state 사이에서만 고전적인 "oracle" planner(이 논문에서는 RRT\*)를 부르는 것.
- **Gradient Episodic Memory (GEM)**: 저장해 둔 과거 예제의 loss가 커지지 않도록 gradient를 투영하는 continual learning 규칙.
- **Active continual learning**: stream으로 배우되, 현재 network가 실패했을 때만 전문가에게 시연을 요청하는 학습 방식.
