> **TL;DR** PRESTO는 물건이 가득한 선반 사이로 로봇 팔의 동작을 두 단계로 계획합니다. 먼저 diffusion model이 후보 trajectory 네 개를 만들고, 이어서 trajectory optimization을 몇 번 반복해 아직 충돌하는 부분을 고칩니다. 후보의 품질이 좋은 이유는 두 가지입니다. 장면을 point cloud가 아니라 "미리 정해 둔 이 configuration에서 로봇이 충돌하는가?"에 대한 예/아니오 1,025개로 network에 알려 주고, 일반적인 diffusion loss에 충돌 비용과 매끄러움 비용을 더해 학습합니다. 가장 어려운 단계에서 1초 안에 성공률 90.6%를 내고, 같은 조건에서 Bi-RRT는 46.7%에 그칩니다.

| 한눈에 보기 | |
|---|---|
| **과제** | 처음 보는 물체가 놓인 3단 선반 안에서, Franka Panda 팔이 임의의 시작 configuration에서 목표 configuration까지 충돌 없이 가는 joint 공간 trajectory 찾기 |
| **입력 → 출력** | 시작 configuration, 목표 configuration, 충돌 비트 1,025개(key configuration마다 하나) → joint waypoint로 이루어진 trajectory |
| **핵심 아이디어** | 장면을 key configuration으로 configuration space에서 표현하고, diffusion model을 TrajOpt 방식의 비용과 함께 학습하며, 그 샘플을 trajectory optimization의 초기 해로 씁니다 |
| **실험 환경** | 시뮬레이션만 사용. 난이도 4단계 × 180문제. 비교 대상은 Bi-RRT, TrajOpt (cuRobo), SceneDiffuser, Motion Planning Diffusion |
| **대표 결과** | Level 4, 시간 예산 1초에서 성공률 90.6% (Bi-RRT 46.7%). 성공률 90%에 도달하는 시간은 1.0초 (Bi-RRT 2.3초) |
| **코드** | 프로젝트 페이지 https://kiwi-sherbet.github.io/PRESTO (영상과 추가 자료). 코드 공개 여부는 논문에 적혀 있지 않습니다 |

## 왜 이 논문인가

학습 기반 planner를 만들 때 가장 먼저 정해야 하는 것이 있습니다. **장면을 network에 어떻게 보여 줄 것인가**입니다. Diffusion planner는 대부분 point cloud나 occupancy grid처럼 세상의 모습을 그대로 넣습니다. 그런데 계획은 세상에서 이루어지지 않습니다. Joint 각도의 공간, 차량이라면 pose (x, y, θ)의 공간인 **configuration space**에서 이루어집니다. 그러면 선반 위 물체 하나가 joint 각도 공간에서 어떤 금지 영역이 되는지를 network가 스스로 배워야 하고, 바로 그 부분이 어렵습니다.

PRESTO는 놀랄 만큼 단순한 다른 길을 택합니다. 과거 계획에서 중요했던 로봇 configuration의 목록을 고정해 둡니다. 새 장면이 오면 그 configuration을 하나씩 충돌 검사하고, 결과로 나온 0과 1의 나열을 network에 줍니다. 이렇게 하면 장면을 계획이 이루어지는 바로 그 공간에서 표현하게 됩니다.

학습 기반 주차 planner에서 흔히 쓰는 구조, 즉 **"학습이 제안하고 고전적인 planner가 마무리한다"**는 구조를 깔끔하게 보여 주는 논문이기도 합니다. Network가 충돌 없는 해를 낸다고 믿지 않습니다. Trajectory optimization이 거의 맞는 지점에서 출발하게만 해 주면 됩니다. 학습한 샘플로 RRT\*를 도와 본 사람이라면 익숙한 구조이고, 각 구성 요소가 얼마만큼 기여하는지는 논문의 ablation이 알려 줍니다.

## 먼저 알아둘 것

- **Configuration space (C-space, 형상 공간).** Configuration q는 로봇의 자세 전체를 결정하는 joint 각도의 목록입니다(Panda 팔은 joint가 7개인데, 논문은 그냥 "d차원"이라고 씁니다). 모든 q가 이루는 공간이 C-space입니다. 방 안의 장애물은 C-space에서 하나의 영역이 되고, 이를 **C-space obstacle**이라고 부릅니다. 어떤 link든 그 장애물에 닿게 되는 joint 각도의 집합입니다. 선반 위 상자는 세상에서는 단순한 모양이지만 C-space에서는 뒤틀려서 식으로 쓰기 어려운 영역이 됩니다.
- **Trajectory optimization (궤적 최적화, TrajOpt).** 추측한 trajectory(흔히 joint 공간의 직선)에서 시작해 waypoint를 비용이 줄어드는 쪽으로 조금씩 옮깁니다. 비용은 안전 여유보다 장애물에 가까워지면 붙는 벌점과, 길거나 덜컹거리는 동작에 붙는 벌점의 합입니다. 빠르지만 출발한 골짜기 안에서만 해를 찾습니다. 선반 판을 뚫고 가는 직선처럼 초기 추측이 나쁘면 충돌한 채로 local optimum에 갇힙니다.
- **Bi-RRT (RRT-Connect).** 시작점과 목표점에서 각각 무작위 tree를 키워 둘이 만날 때까지 탐색하는 sampling 기반 planner입니다. 해가 있고 충분히 기다리면 찾아내지만, 좁은 통로에서는 무작위 샘플 대부분이 버려져 느립니다.
- **추론할 때의 diffusion model (확산 모델).** 순수한 Gaussian noise로 된 trajectory에서 시작합니다. Network가 noise를 조금씩 N번 걷어 내면 깨끗한 trajectory가 남습니다. Noise가 다르면 trajectory도 달라지므로, 이 모델은 그럴듯한 계획의 **분포**를 표현합니다. **DDIM**은 학습 때보다 적은 횟수로 크게 건너뛰며 denoising하는 sampler입니다.
- **Conditioning (조건 입력).** Denoiser가 지금 어떤 문제를 풀고 있는지 알려 주는 추가 입력입니다. 여기서는 장면, 시작, 목표가 해당합니다. 조건이 없으면 모델은 학습 장면에서 "흔했던" trajectory만 만들 수 있습니다.

## 문제

물건이 가득한 선반에서 장애물 사이의 자유 공간은 7차원 공간 안의 좁은 통로들입니다. 기존 planner 계열은 여기서 저마다 약점을 보입니다.

| 접근 | 작동 방식 | 실패하는 지점 |
|---|---|---|
| Sampling 기반 (Bi-RRT, PRM) | 무작위 샘플로 tree나 roadmap을 만듭니다 | 탐색 공간은 넓고 해가 차지하는 부피는 작아서, 좁은 통로에서 계산 비용이 큽니다 |
| Optimization 기반 (CHOMP, TrajOpt) | 초기 추측에서 gradient descent | 초기값에 민감합니다. Local optimum에 갇혀 실행 가능한 path를 못 찾는 일이 잦습니다 |
| Workspace를 조건으로 받는 diffusion (SceneDiffuser) | 장면의 point cloud가 denoiser의 조건이 됩니다 | Workspace → C-space 대응을 모델이 배워야 합니다. 새롭고 복잡한 C-space에서는 생성한 trajectory가 자주 충돌합니다 |
| 조건 없는 diffusion + 실행 시점 guidance (Motion Planning Diffusion, MPD) | 장면을 모르는 모델을 sampling 중에 비용 gradient로 밀어 줍니다 | 장면이 학습 때와 크게 다르면 학습한 분포 자체가 엉뚱한 곳에 있습니다 |

논문은 diffusion planner의 학습 방식에도 불만을 제기합니다. 표준 DDPM loss는 network에 시연을 **복원**하라고만 요구합니다. "장애물에는 닿지 말 것"이라는 항이 없습니다. 복원이 1 cm 어긋나면 loss로는 작은 값이지만 실제로는 충돌일 수 있습니다.

## 핵심 아이디어

세 가지이고, 번호는 Figure 1과 같습니다.

1. **Key configuration의 충돌 검사로 장면을 표현합니다.** 과거 해에서 configuration K = 1,025개를 골라 둡니다. 새 장면의 표현은 key configuration마다 비트 하나를 갖는 이진 벡터 ϕ입니다. 그 configuration에서 로봇이 충돌하면 1, 아니면 0입니다.
2. **Planning 비용을 넣어 diffusion model을 학습합니다.** Diffusion loss에 TrajOpt 방식의 충돌 벌점과 매끄러움 벌점을 더해, 좋은 계획이 무엇인지 모델에 직접 알려 줍니다.
3. **샘플을 답이 아니라 초기 해로 씁니다.** 작은 batch를 뽑아 전부를 병렬로 몇 번 trajectory optimization에 돌리고 가장 좋은 것을 고릅니다.

![Figure 1. PRESTO의 세 부분. (1, 파랑) Key configuration q̄₁…q̄₆이 C-space에 흩어져 있습니다. 회색 C-space obstacle 안에 있는 것은 1(빨강), 자유로운 것은 0(파랑)으로 표시되어 벡터 ϕ가 됩니다. (2, 초록) 학습 loss는 장애물에 d_safe보다 가까운 waypoint에 hinge 형태의 벌점을 줍니다. d_safe 밖에서는 0이고 안쪽에서는 선형으로 커집니다. (3, 주황) 샘플한 trajectory에는 아직 충돌하는 waypoint(빨강)가 몇 개 남아 있고, trajectory optimization이 이를 밖으로 밀어냅니다. (논문 그림)](fig1.jpg)

**비유.** 같은 계단으로 소파를 백 번 날라 본 이삿짐 기사가 있습니다. 오늘 계단의 사진을 보내 줄 수도 있습니다. 그러면 기사는 사진을 보고 소파가 어디서 들어가는지를 스스로 따져야 합니다. 아니면 기사가 이미 외우고 있는 점검 목록을 물어볼 수도 있습니다. "첫 번째 층계참에서 소파를 기울인 자세, 오늘 막혀 있습니까? 꺾이는 곳에서 세운 자세, 오늘 막혀 있습니까?" 이 답은 기사가 계획할 때 쓰는 언어, 즉 **소파의 자세**로 이미 적혀 있습니다. Key configuration이 그 점검 목록이고, ϕ가 오늘의 답입니다.

| | 일반적인 diffusion planner | PRESTO |
|---|---|---|
| 장면 입력 | Point cloud나 grid (workspace) | Key configuration 1,025개의 충돌 비트 (C-space) |
| 학습 loss | 시연 복원 | 복원 + 충돌 hinge + 매끄러움 |
| 실행 시점의 충돌 회피 | Sampling 중 guidance gradient, 또는 없음 | Sampling 뒤 trajectory optimization (guidance는 선택) |
| 출력 | 샘플이 곧 계획 | 최적화한 작은 batch 중 가장 좋은 것 |

## 작동 방식

```flow
1. Planning 데이터 수집 | cuRobo가 무작위 선반 장면 5,000개에서 문제 50,000개를 풉니다.
2. Key configuration 선택 | 그 해에서 configuration 1,025개를 뽑습니다. 서로 충분히 떨어져 있고, 어떤 장면에서는 자유롭고 어떤 장면에서는 막히는 것만 남깁니다.
3. 장면 encoding | 새 장면에서 key configuration을 모두 충돌 검사해 비트 벡터 ϕ를 얻습니다.
4. Diffusion model 학습 | ϕ, 시작, 목표를 조건으로 받는 Diffusion Transformer를 diffusion + 충돌 + 매끄러움 loss로 학습합니다.
5. 초기 trajectory sampling | Noise trajectory B = 4개를 DDIM N = 64 step으로 denoising하고, step마다 양 끝점을 고정합니다.
6. 최적화와 선택 | cuRobo에서 batch 전체에 TrajOpt를 정해진 횟수만큼 돌리고 충돌이 가장 적은 trajectory를 고릅니다.
```

![Figure 2 위쪽 절반. 실행 시점의 파이프라인. 왼쪽: 새 장면에서 key configuration을 하나씩 검사해 ϕ를 만듭니다(빨간 팔 자세는 충돌, 파란 자세는 자유). 가운데: noise가 낀 trajectory B개를 step마다 denoising합니다. 작고 어두운 사각형은 C-space를 2D로 그린 만화이고 노랑-초록 부분이 장애물입니다. 오른쪽: 후보 B개가 후처리를 거쳐 최종 trajectory τ_best 하나가 나옵니다. (논문 그림)](fig2.jpg)

### 1단계: Planning 데이터 수집

과제는 고정되어 있습니다. 3단 선반 앞에 Franka Panda 팔이 놓여 있고, 문제마다 달라지는 것은 선반 위에 놓인 물체입니다. 학습 영역은 환경 5,000개로 이루어집니다. 환경마다 선반 칸 하나에 물체 1–6개(직육면체, 원기둥, 구)를 무작위 pose로 놓습니다. 저자들은 장면마다 충돌 없는 시작·목표 joint 위치를 뽑고 GPU trajectory optimizer인 cuRobo로 문제를 풉니다. 이렇게 환경–trajectory 쌍 50,000개를 모읍니다. Trajectory 하나의 길이는 T = 1,000 waypoint입니다.

논문은 가정 두 가지를 분명히 밝힙니다. 첫째, **고정 구조물은 모든 문제에서 같습니다**(같은 로봇 base, 같은 선반). 물체의 모양과 위치만 달라집니다. 둘째, **장면의 형상을 정확히 압니다.** 3단계에서 정확한 충돌 검사가 필요하기 때문입니다.

### 2단계: Key configuration 선택

이 단계는 offline에서 한 번만 합니다. 논문의 Algorithm 1은 configuration K개가 모일 때까지 도는 rejection loop입니다.

```
buffer에 configuration이 K개 모일 때까지 반복:
    풀어 둔 문제 하나를 무작위로 고르고, 그 trajectory 위의 configuration q를 무작위로 고름
    d_q = q에서 buffer까지의 가장 짧은 C-space 거리
    d_x = q에서 buffer까지의 가장 짧은 workspace 거리 (end-effector 끝점 기준)
    p_c = 학습 장면 M개 가운데 q가 충돌하는 비율
    d_q > d_q_min  이고  d_x > d_x_min  이고  c < p_c < 1 − c  이면 q를 buffer에 넣음
```

세 가지 검사는 각각 역할이 있습니다.

- **풀어 둔 trajectory에서 뽑기 때문에** 모든 key configuration은 이 과제를 할 때 로봇이 실제로 지나가는 자세입니다. Joint 각도를 무작위로 뽑으면 대부분 아무도 관심 없는 자세가 됩니다. 제목의 "task-related"가 이 뜻입니다.
- **거리 검사 두 개**는 거의 같은 configuration이 중복되는 것을 막습니다. C-space 검사는 joint 각도를 서로 떨어뜨리고, workspace 검사는 end-effector 끝점을 서로 떨어뜨립니다. 그래서 손이 같은 곳에 놓이는 configuration 두 개가 함께 뽑히지 않습니다.
- **충돌 비율 검사**는 정보가 있는 configuration만 남깁니다. 어떤 장면에서도 충돌하지 않는 configuration은 항상 0이라고 답하므로 그 비트는 장면에 대해 아무것도 알려 주지 않습니다. 논문의 각주가 정확히 이 점을 말합니다. (범위가 대칭이라 거의 항상 충돌하는 configuration도 함께 빠집니다.)

임의로 정한 기준값으로 예를 들어 보겠습니다. c가 0.1이라면 학습 장면의 3%에서 충돌하는 configuration은 버리고(거의 항상 자유), 40%에서 충돌하는 것은 남기고, 98%에서 충돌하는 것은 버립니다. 논문은 d_q_min, d_x_min, c의 값을 주지 않습니다.

K는 근사의 해상도를 정합니다. 논문은 K = 1,025를 쓰고, K가 크면 C-space를 더 세밀하게 표현하지만 query 시간이 늘어난다고 적습니다.

### 3단계: 장면 encoding

새 문제가 오면 새 장면에서 key configuration K개에 충돌 검사를 돌립니다.

```
ϕ = ( collides(q̄₁), collides(q̄₂), …, collides(q̄_K) )   ∈ {0, 1}^K
```

풀어 쓰면 ϕ는 1,025비트짜리 답안지입니다. k번째 비트는 로봇이 key configuration q̄_k 자세로 멈춰 있을 때 무언가에 닿는지를 말합니다. Figure 1의 예는 ϕ = (1, 1, 0, 0, 1, 0, …)이고, 오늘은 첫째, 둘째, 다섯째 key configuration이 막혀 있다는 뜻입니다.

이 표현이 도움이 되는 이유는 ϕ가 C-space obstacle 자체를 듬성듬성 샘플한 값이기 때문입니다. Network는 "이 위치의 원기둥"이 "이 joint 각도들은 금지"로 바뀌는 기하를 더 이상 배울 필요가 없습니다. 로봇의 모양을 이미 정확히 아는 충돌 검사기가 그 일을 대신합니다. 이 단계는 평균 0.658 ms가 걸려(appendix B) 무시할 만합니다.

### 4단계: Diffusion model 학습

**구조.** Denoiser는 Diffusion Transformer (DiT)입니다. 입력은 noise가 낀 trajectory τ_i, diffusion step i, 장면 벡터 ϕ, 시작·목표 configuration q_s와 q_g입니다(아래 Figure 2 아래쪽 절반).

![Figure 2 아래쪽 절반. Denoiser의 구조. Noise가 낀 trajectory τ_i를 patch로 자르고("patchify") positional encoding을 더해 token으로 DiT에 넣습니다. 장면 비트 ϕ, 시작 q_s, 목표 q_g, diffusion step i는 condition embedding을 거쳐 모든 DiT block을 조절합니다. 출력 token을 다시 펼치면 noise가 줄어든 trajectory τ_{i−1}이 됩니다. (논문 그림)](fig3.jpg)

- Trajectory를 연속한 waypoint 묶음인 patch로 자르고, DiT가 이미지 patch에 하듯이 MLP로 patch마다 token을 만듭니다.
- Step i와 configuration q_s, q_g는 고차원 frequency embedding(여러 주파수의 sine과 cosine)으로 바꿉니다. Joint 각도가 조금만 변해도 입력에 뚜렷한 변화가 생기게 하려는 것입니다.
- Transformer block은 여섯 개입니다. 각 block은 **Adaptive Layer Normalization**(AdaLN)으로 조건을 주입합니다.

논문에 적힌 AdaLN 식은 다음과 같습니다.

```
γ, g, b = MLP(i, ϕ, q_s, q_g)
x̂ = x + γ ⊙ ( (1 + g) ⊙ LN(x) + b )
```

x는 block의 출력 feature, LN은 일반적인 layer normalization, ⊙는 원소별 곱입니다. 풀어 쓰면 조건은 추가 token으로 들어가지 않습니다. 작은 MLP가 장면, 양 끝점, step을 벡터 세 개로 바꾸고, 이 벡터가 모든 block의 feature를 늘리고(g), 옮기고(b), 여닫습니다(γ). γ = 0이면 그 block은 아무 일도 하지 않습니다. 각 block이 얼마만큼 기여할지를 조건이 채널마다 정하는 셈입니다. 채널 하나로 예를 들면 LN(x) = 0.5, g = 1, b = 0.1, γ = 0.2일 때 x에 더해지는 보정은 0.2 × (2 × 0.5 + 0.1) = 0.22입니다.

모델은 **v-prediction**을 씁니다(network가 noise만이 아니라 noise와 깨끗한 신호를 섞은 값을 예측합니다). 논문은 이것이 샘플 품질을 높인다고 말합니다.

**Loss.** 항이 세 개입니다.

```
L = w₁ · L_diffusion + w₂ · L_coll + w₃ · L_smooth        w₁ = 1.0, w₂ = 0.05, w₃ = 0.005
```

**L_diffusion**은 표준 DDPM 목적 함수입니다. 가장 단순한 형태(appendix D)는 ‖ε_θ(τ_i, i) − ε_i‖²입니다. 시연에 이미 아는 noise ε_i를 더하고, 어떤 noise가 더해졌는지 network에 물어본 뒤 차이에 벌점을 줍니다. 샘플이 시연과 닮게 만드는 항입니다.

**L_coll**은 TrajOpt의 충돌 벌점입니다.

```
L_coll = Σ_{i,j} | d_safe − sd(A_i, O_j) |₊  +  Σ_{i≠j} | d_safe − sd(A_i, A_j) |₊
```

- A_i는 로봇의 i번째 link, O_j는 j번째 물체입니다. 첫째 합은 로봇과 물체 사이, 둘째 합은 서로 다른 두 link 사이의 self-collision입니다.
- sd는 **signed distance** (부호 있는 거리)이고 sd = distance − penetration입니다. 두 물체가 떨어져 있으면 양수, 겹치면 파고든 깊이만큼 음수가 됩니다.
- |·|₊ = max(·, 0)은 hinge이고, d_safe = 0.01 m는 안전 여유입니다.
- 이 loss는 "trajectory의 swept volume을 기준으로" link와 물체에 대해 합산합니다. 그래서 waypoint뿐 아니라 두 waypoint 사이의 움직임도 계산에 들어갑니다.

풀어 쓰면 이렇습니다. Link가 모든 것에서 1 cm 넘게 떨어져 있는 동안에는 벌점이 없습니다. 그 여유 안으로 들어오면, 그리고 파고들면 더 많이, 다시 빠져나오려면 움직여야 하는 거리에 비례해 벌점을 받습니다. Link–물체 한 쌍에 대한 세 가지 경우를 보겠습니다.

| 상황 | sd | 벌점 max(0.01 − sd, 0) |
|---|---|---|
| 5 cm 떨어짐 | +0.05 | 0 |
| 4 mm 떨어짐 | +0.004 | 0.006 |
| 물체 안으로 2 cm 파고듦 | −0.02 | 0.03 |

Figure 1 초록 상자의 오른쪽 절반이 이 hinge를 그린 것입니다.

**L_smooth** = Σ_t ‖q_t − q_{t−1}‖²은 이웃한 waypoint 사이 거리의 제곱에 벌점을 줍니다. 더 짧고 매끄러운 trajectory를 선호하게 만듭니다. (논문 문장은 L2 norm이라고 부르지만 식에는 제곱이 붙어 있습니다.)

가중치 w₂와 w₃는 일부러 작게 잡았습니다. 논문은 모델이 이 값에 크게 민감하지는 않지만 학습 안정성을 위해 w₂를 작게 둔다고 말합니다. 충돌 항과 매끄러움 항을 어떤 trajectory에서 계산하는지는 논문에 적혀 있지 않습니다. 우리 해석으로는 학습 중 network가 예측한 깨끗한 trajectory에 적용합니다. 충돌 여부가 network weight에 따라 달라지는 trajectory는 그것뿐이기 때문입니다.

어차피 optimization이 충돌을 고치는데 왜 이렇게까지 할까요? 복원 loss는 장애물 쪽으로 1 cm 틀린 것과 반대쪽으로 1 cm 틀린 것을 똑같이 취급합니다. 충돌 항은 이 둘 가운데 안전한 쪽을 고르게 만들고, 덜 파고든 초기 해에서는 6단계가 더 빨리 수렴합니다.

학습 시간, optimizer, 학습 때의 diffusion step 수는 논문에 나오지 않습니다.

### 5단계: 초기 trajectory sampling

Algorithm 2의 2–9행입니다.

```
순수한 noise trajectory B개를 뽑음:   τ_N ~ N(0, I)
i = N, …, 1 에 대해 (B개를 병렬로):
    τ_{i−1} ~ N( μ_θ(τ_i, ϕ, i), σ_i )      장면을 조건으로 한 denoising 한 step
    q_0 ← q_s,  q_T ← q_g                    양 끝점을 덮어씀
```

μ_θ는 noise가 줄어든 trajectory에 대한 network의 추정이고 σ_i는 i번째 step의 noise 크기입니다. 끝점을 덮어쓰는 방법은 Diffuser에서 가져온 것이고, network가 그 자리에 무엇을 출력하든 모든 샘플이 정말로 시작점에서 출발해 목표점에서 끝나도록 보장합니다.

논문은 B = 4, DDIM N = 64 step을 씁니다. Batch를 쓰는 데에는 이유가 있습니다. Sampler가 확률적이어서 한 번보다 네 번 시도할 때 좋은 초기 해가 하나라도 들어 있을 가능성이 훨씬 높고, GPU에서는 네 개의 비용이 하나와 크게 다르지 않습니다. Denoising 전체는 NVIDIA A5000에서 평균 0.345초가 걸립니다(appendix B).

### 6단계: 최적화와 선택

초기 해 B개를 trajectory optimization에 넘깁니다. TrajOpt baseline과 같은 TrajOpt 방식이고, cuRobo에서 돌리기 때문에 장치 사이에 데이터를 옮기지 않고 batch 전체를 GPU에서 처리합니다. 반복 횟수는 미리 정합니다. 실험에서는 이 횟수를 바꿔 가며 시간과 성공률을 맞바꿉니다. 마지막에 충돌이 가장 적은 trajectory를 돌려줍니다.

시간은 다음과 같이 쌓입니다(아래 Figure 7. 평균값 두 개를 뺀 나머지는 우리가 그래프에서 읽은 값입니다).

![Figure 7, Level 3과 4. Trajectory optimization 반복 횟수(x축)에 따른 시간 구성이고 y축은 초입니다. 아래의 보라색 띠는 diffusion sampling으로 약 0.35초에서 일정합니다. 그 위의 파란 영역은 trajectory optimization이고 선형으로 늘어납니다. Key configuration query(x축 위의 분홍 선)는 이 눈금에서는 보이지 않습니다. (논문 그림)](fig9.jpg)

- Key configuration query: 평균 0.658 ms.
- Diffusion sampling: 평균 0.345초이고 장면과 무관합니다.
- Trajectory optimization: 반복 횟수에 비례합니다. Figure 7에서 읽으면 8번 반복했을 때 전체 시간이 Level 1에서 약 1.5초, Level 4에서 약 1.9초이므로 한 번에 대략 0.15–0.2초가 듭니다.

### 선택 사항: sampling 중 guidance

Appendix는 본문 방법에 포함되지 않는 요소를 하나 더 시험합니다. Denoising step마다 trajectory를 비용의 gradient 반대 방향으로 조금 밉니다(Algorithm 3).

```
τ̃ = Gaussian kernel (σ = 4.0)로 τ를 부드럽게 함
c_coll = min( CollisionCost(τ̃), d_max )           d_max = 0.1
c_guide = k_smooth · GPCost(τ) + k_coll · c_coll     k_smooth = 1e−9, k_coll = 1e−2
g = clamp( ∇_τ c_guide, g_max )                    g_max = 1.0, 양 끝점에서는 0
τ ← τ − g
```

풀어 쓰면, waypoint 하나의 충돌이 이웃 waypoint도 함께 움직이도록 trajectory를 흐리게 만들고, 상한을 둔 충돌 비용과 Gaussian process 매끄러움 비용을 계산한 뒤, 크기를 제한한 gradient step을 한 번 밟습니다. MPD는 전적으로 이 방법에 기대고, PRESTO는 이를 덧붙이는 용도로만 씁니다. 효과는 결과 절에 정리했습니다.

## 예시로 따라가기

**1부. ϕ는 어떻게 생겼나.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. Figure 1의 만화처럼 평면 팔 하나와 key configuration 여섯 개를 생각합니다.

| Key configuration | 그 자세에서 팔이 하는 일 | 장면 A: 빈 선반 | 장면 B: 가운데 단에 키 큰 원기둥 |
|---|---|---|---|
| q̄₁ | 손이 가운데 단 깊숙이, 왼쪽 | 0 | 1 |
| q̄₂ | 손이 가운데 단 깊숙이, 중앙 | 0 | 1 |
| q̄₃ | 손이 가운데 단 앞쪽 가장자리 | 0 | 0 |
| q̄₄ | 손이 맨 위 단 | 0 | 0 |
| q̄₅ | 팔꿈치를 낮추고 아래팔이 가운데 단을 지남 | 0 | 1 |
| q̄₆ | 선반 앞에서 팔을 접은 자세 | 0 | 0 |

장면 B에서는 ϕ = (1, 1, 0, 0, 1, 0)입니다. Network는 이 원기둥을 본 적이 없지만, 1, 2, 5번 비트가 켜진 장면은 많이 보았습니다. 그런 장면의 시연은 앞쪽 가장자리(3번 비트가 자유)를 거쳐 가운데 단에 도달했습니다. 모델은 그 경험을 다시 쓸 수 있습니다. Point cloud 모델이라면 이 특정한 원기둥이 이 특정한 위치에서 저 팔 자세들을 막는다는 사실을 알아봐야 합니다.

**2부. Level 4 query 하나를 시간 순으로.** 굵은 숫자는 논문에 적힌 값이고 나머지는 우리가 Figure 4(왼쪽)와 Figure 7에서 읽은 값입니다.

| Query 이후 시간 | 일어나는 일 | 그 시점의 품질 (Level 4, 180문제) |
|---|---|---|
| 0 → **0.658 ms** | Key configuration 1,025개를 충돌 검사해 ϕ 생성 | |
| → 약 0.35초 | Noise trajectory 4개에 DDIM 64 step (평균 **0.345초**) | 초기 해만으로 성공률 **51.1%**, 최대 penetration **0.037 m** |
| → 약 0.57초 | Optimization 1회 | 성공률 약 74% |
| → 약 0.95초 | 3회 | 시간 예산 1초에서 성공률 **90.6%** |
| → 약 1.9초 | 8회 | 성공률 약 97–98% |

하나의 이야기로 읽어 보겠습니다. 초기 해의 절반은 이미 충돌이 없습니다. 나머지 절반은 **거의** 맞습니다. 가장 깊이 파고든 곳이 평균 3.7 cm입니다. Trajectory optimization은 waypoint 몇 개를 몇 cm 밀어내기만 하면 되고, 반복 몇 번이면 끝납니다. 같은 모델의 point cloud 변형을 Level 4에서 비교해 보면 초기 해의 성공률은 거의 같지만(47.2%) 가장 깊은 penetration이 12.3 cm입니다. 실패한 초기 해가 장애물 깊숙이 들어가 있어서 optimizer가 꺼내는 데 반복이 더 필요하거나 끝내 꺼내지 못합니다.

## 결과

**실험 구성.** 모든 실험은 시뮬레이션입니다. 평가 장면은 학습 장면과 같은 방식으로 만들지만 새로운 장면이고, 네 단계로 나뉘며 단계마다 180문제입니다.

![Figure 3 맨 위 줄. 난이도 네 단계를 왼쪽부터 보여 줍니다. Level 1: 빈 선반. Level 2: 칸마다 물체 하나. Level 3: 칸마다 물체 둘. Level 4: 칸마다 물체 3–4개로, 팔이 지나갈 통로가 좁아집니다. (논문 그림)](fig4.jpg)

지표는 세 가지입니다.

- **Success rate**: 충돌 없는 trajectory의 비율입니다(논문은 "batch 안에서"라고 씁니다). 높을수록 좋습니다.
- **Collision rate**: trajectory마다 충돌하는 구간이 차지하는 비율의 평균입니다. 장애물을 잠깐만 스치면 실패한 trajectory라도 collision rate는 낮을 수 있습니다. 낮을수록 좋습니다.
- **Penetration depth**: trajectory마다 **가장 깊은** penetration을 구해 평균한 값이고 단위는 m입니다. 가장 심한 충돌이 얼마나 나쁜지를 봅니다. 낮을수록 좋습니다.

Baseline은 다음과 같습니다. **Bi-RRT**는 RRT-Connect이고 AMD Ryzen 9 5900X CPU에서 timeout을 바꿔 가며 돌립니다. **TrajOpt**는 cuRobo의 GPU 구현으로, PRESTO의 6단계와 같은 optimizer에서 diffusion 초기 해만 뺀 것이고 반복 횟수를 바꿔 가며 돌립니다. **SceneDiffuser**는 Point Transformer로 encoding한 point cloud를 조건으로 받는 diffusion model이고, 원저자의 network를 이 데이터셋으로 다시 학습했습니다. **MPD**는 조건 없는 diffusion model에 guidance를 쓰는 방법으로, 이 실험에 맞게 고쳐 썼습니다. Bi-RRT를 뺀 나머지는 모두 NVIDIA A5000에서 돌립니다.

논문에는 숫자 표가 없습니다. 모든 결과는 곡선(Figure 3–7)과 본문에 인용된 숫자이고, 아래에 그 숫자를 모았습니다.

![Figure 3, Level 1과 2. 위에서부터 success rate, collision rate, penetration depth (m)이고 x축은 log 눈금의 시간(초)입니다. 파랑: PRESTO. 검은 점(diffusion만)에서 출발해 optimization 반복 횟수마다 점이 하나씩 찍힙니다. 진한 빨강: Bi-RRT. 올리브: TrajOpt. 주황 점선과 보라 점선: SceneDiffuser와 MPD(점 하나이고 점선은 비교를 위해 늘인 것). 파란 곡선이 가장 먼저 위쪽에 도달합니다. (논문 그림)](fig5.jpg)

![Figure 3, Level 3과 4. 배치와 색은 같습니다(잘려 나간 행 이름은 위에서부터 success rate, collision rate, penetration depth). 물체가 많아질수록 Bi-RRT(진한 빨강)는 1.0에 가까워지는 데 몇 초가 걸리고 TrajOpt(올리브)는 그보다 한참 아래에서 멈추는데, PRESTO(파랑)는 여전히 1초 부근에서 0.9를 넘습니다. SceneDiffuser(주황)는 모든 단계에서 성공률이 거의 0입니다. (논문 그림)](fig6.jpg)

**Diffusion model만, 후처리 없음 (Level 3)**

| 방법 | Success rate |
|---|---|
| SceneDiffuser | 0.6% |
| MPD | 12.2% |
| PRESTO, diffusion만 | 52.2% |

**Planner와 비교, 시간 예산 1초**

| | Level 1 | Level 4 |
|---|---|---|
| PRESTO | 97.8% | 90.6% |
| Bi-RRT | 70.6% | 46.7% |
| TrajOpt와의 격차 (논문 수치) | 26.7%p | 37.3%p |

본문에 나오는 다른 비교도 있습니다. Level 4에서 성공률 90%에 도달하는 시간은 PRESTO가 1.0초, Bi-RRT가 2.3초입니다. Level 2에서 PRESTO는 1.0초에 97.2%에 도달하지만 TrajOpt는 같은 시간에 60% 아래에 머뭅니다.

**Ablation: 각 아이디어의 기여** (PRESTO에서 변형을 뺀 값. 논문이 보고한 평균 그대로)

| 뺀 요소 | Level 1–2 | Level 3–4 |
|---|---|---|
| Key configuration → point cloud (점 1,024개, patch transformer) | 성공률 +1.4%p, collision rate −0.3%p, penetration −0.001 m | +3.6%p, −1.4%p, −0.013 m |
| Loss의 planning 비용 → diffusion loss만 | 성공률 +1.81%p, collision rate −0.2%p | +2.7%p, −0.7%p |

![Figure 4 왼쪽, Level 3과 4. Optimization 반복 횟수(x축, 1–8)에 따른 ablation입니다. 행은 위에서부터 success rate, collision rate, penetration depth (m). 파랑: PRESTO. 회청색: planning 비용 없이 학습. 분홍: point cloud 조건. Level 4에서 분홍색 penetration 곡선은 8회 반복 뒤에도 0보다 한참 위에 있고, 파란 곡선은 3회 뒤에 거의 0입니다. (논문 그림)](fig7.jpg)

![Figure 4 오른쪽. Optimization을 하기 전 diffusion 샘플 자체의 품질을 단계별로 보여 줍니다. 색은 같습니다(분홍 = point cloud, 회청색 = planning 비용 없음, 파랑 = PRESTO). 맨 위 줄: 초기 해의 성공률은 셋 다 0.5 부근으로 비슷합니다. 맨 아래 줄: 차이가 나는 것은 penetration depth이고 Level 4에서 가장 큽니다(분홍 0.123 m, 파랑 0.037 m). (논문 그림)](fig8.jpg)

**Sampling 중 guidance (appendix A)**

| | Guidance 없음 | Guidance 있음 |
|---|---|---|
| Level 4, optimization 전 초기 해의 성공률 | 51.1% | 92.8% |
| PRESTO와 point cloud 변형의 격차, Level 1–4 | 2.4%p | 4.0%p |
| 추가 시간 (Level 3 평균) | | +0.38초 |

![Figure 6, Level 3과 4. Guided sampling을 쓴 PRESTO(하늘색, 회색 점에서 출발)와 쓰지 않은 PRESTO(진한 파랑, 검은 점에서 출발)를 시간(초)에 따라 비교합니다. 행은 위에서부터 success rate, collision rate, penetration depth (m). Guidance를 쓰면 약 0.75–0.85초로 늦게 출발하지만 첫 점부터 성공률이 0.9 부근이고, 약 1초 뒤로는 두 곡선이 비슷합니다. (논문 그림)](fig10.jpg)

이 숫자들을 읽는 법:

- **속도는 초기 해에서 나옵니다.** PRESTO와 TrajOpt baseline은 같은 optimizer를 돌립니다. 1초 시점의 27–37%p 격차는 전적으로 optimizer가 어디서 출발하느냐에서 나오고, PRESTO가 처음 3분의 1초를 diffusion에 쓰는데도 이만큼 벌어집니다.
- **물체가 많을수록 격차가 커집니다.** Bi-RRT와의 1초 시점 격차는 Level 1의 27.2%p에서 Level 4의 43.9%p로 늘어납니다(논문 수치를 우리가 뺀 값). 좁은 통로의 효과입니다. 무작위 sampling은 나빠지지만 학습한 prior는 그렇지 않습니다.
- **시간이 충분하면 결국 Bi-RRT가 따라잡습니다.** Figure 3에서 진한 빨강 곡선은 시간이 늘수록 1.0을 향해 계속 올라갑니다. PRESTO의 장점은 처음 1–2초에 있지, 극한에 있지 않습니다.
- **순수 학습 baseline 둘은 한참 뒤처지지만**, SceneDiffuser의 0.6%는 조심해서 읽어야 합니다. 다른 과제를 위해 설계한 network를 waypoint 1,000개짜리 trajectory로 다시 학습한 것입니다. 표현 방식만 깔끔하게 비교한 실험은 논문 자체의 ablation입니다.
- **Ablation의 격차는 크지 않습니다.** Key configuration을 point cloud로 바꾸면 optimization을 돌린 뒤의 성공률이 쉬운 장면에서 1.4%p, 어려운 장면에서 3.6%p 떨어집니다. 표현 방식의 효과는 성공률보다 penetration depth에서 훨씬 뚜렷합니다(Figure 4 오른쪽). 초기 해의 성공률만 보면 Level 2에서 point cloud 변형이 PRESTO와 같은 수준입니다(막대 그래프를 우리가 읽은 값).
- **Guidance는 좋지만 공짜가 아닙니다.** Level 4에서 초기 해의 성공률을 거의 두 배로 올리지만 약 0.4초가 더 듭니다. 그래서 논문 표현으로는, 시간이 정해져 있으면 "때때로 성능을 떨어뜨릴 수 있습니다".

## 한계

- **형상을 안다고 가정합니다.** 저자들이 직접 밝힌 한계입니다. Key configuration의 충돌 상태를 구하려면 장면의 실제 형상이 필요합니다. 일부만 관측되는 경우는 future work로 남겼습니다.
- **로봇 하나, 고정 구조물 하나.** Key configuration은 이 선반 앞에 놓인 이 팔의 trajectory에서 나왔습니다. 선반을 옮기거나 로봇을 바꾸면 key configuration과 모델을 모두 다시 만들어야 합니다. 이 논문에서 "unseen"은 처음 보는 물체와 배치를 뜻합니다.
- **시뮬레이션만 있습니다.** 실제 로봇 실험이 없고, 인식 noise가 있는 실험도 없습니다.
- **보장이 없습니다.** 성공률은 100%에 가까워질 뿐 100%가 되지 않습니다. 파이프라인에 fallback planner가 없고 completeness에 대한 논의도 없습니다.
- **충돌만 측정합니다.** Path 길이, 매끄러움, 속도·가속도 한계, 실행 시간은 보고하지 않아서, 빨리 나온 계획이 좋은 계획이기도 한지는 알 수 없습니다.
- **하드웨어가 다릅니다.** Bi-RRT는 CPU에서, 나머지는 GPU에서 돌립니다. "워크스테이션 한 대로 얻을 수 있는 결과"로는 공정한 비교이지만 알고리즘끼리의 비교로는 그렇지 않습니다.
- **빠진 세부 사항.** 선택 기준값 d_q_min, d_x_min, c와 학습 일정, 모델 크기, 학습 때의 diffusion step 수가 논문에 없습니다. 각주에서 K가 해상도와 query 시간을 맞바꾼다고 하면서도 K를 바꿔 본 실험은 없습니다.
- **작은 불일치.** Ablation 설명에서는 매끄러움 항을 "Distance Loss"라고 부릅니다. 본문은 diffusion model의 "초기 overhead 0.2초"를 말하지만 appendix B의 평균은 0.345초이고, Figure 3에서 PRESTO의 첫 점도 약 0.35–0.4초에 있습니다. 그림 caption에는 "(%)"라고 적혀 있지만 축은 0–1 사이의 비율입니다. Appendix D는 classifier-free guidance 모델을 쓴다고 하는데, guidance weight나 조건 dropout은 다른 어디에도 나오지 않습니다.

## 궁금할 만한 질문

**Q. 1,025비트로 3D 장면을 계획에 쓸 만큼 표현할 수 있나요?**
비트는 장면을 표현하지 않습니다. 이 과제에서 중요한 configuration에서 장면이 이 로봇에 어떤 영향을 주는지를 표현합니다. Key configuration은 과거 해에서 뽑고, 서로 떨어져 있으며 정보가 있는 것만 남기기 때문에, 비트는 trajectory가 실제로 지나가는 영역에서 자유 공간과 막힌 공간의 경계를 샘플합니다. 비트가 놓친 부분은 전체 형상을 쓰는 trajectory optimization이 맡습니다.

**Q. Network가 충분히 크면 point cloud에서 workspace → C-space 대응을 배울 수 있을 텐데, 왜 그렇게 하지 않나요?**
어느 정도는 배웁니다. 논문의 point cloud 변형은 optimization 뒤 성공률이 1.4–3.6%p 낮을 뿐입니다. 하지만 Level 4에서 샘플 자체가 장애물을 세 배 더 깊이 파고들고(0.123 m 대 0.037 m), 이것이 optimizer를 느리게 만듭니다. Key configuration 입력은 더 싼 입력으로 더 나은 결과를 냅니다. 충돌 검사 0.658 ms면 되고 point cloud encoder가 필요 없습니다.

**Q. Trajectory optimization이 어차피 충돌을 고치는데 왜 학습에 충돌 loss를 넣나요?**
고치는 범위가 국소적이고 반복마다 시간이 들기 때문입니다. 장애물을 1 cm 스치는 초기 해는 한두 번 반복하면 고쳐지지만, 장애물 한가운데를 지나는 초기 해는 충돌한 채 local optimum에 머물 수 있습니다. Planning 비용을 뺀 ablation은 같은 반복 횟수에서 성공률이 1.81–2.7%p 낮습니다.

**Q. Diffusion model만으로는 절반 정도만 성공합니다. 약한 planner 아닌가요?**
단독 planner로는 그렇고, 논문도 다르게 주장하지 않습니다. 다만 성공률은 전부 아니면 전무입니다. Waypoint 1,000개 중 하나만 닿아도 실패입니다. Collision rate와 penetration 그래프를 보면 실패한 초기 해도 거의 맞는 수준이고, 초기 해는 그 정도면 충분합니다. Optimization이 없는 baseline은 훨씬 낮다는 점도 함께 보아야 합니다(Level 3에서 0.6%와 12.2%).

**Q. Diffusion과 충돌 비용을 섞는다는 점에서 Motion Planning Diffusion (MPD)과 무엇이 다른가요?**
MPD는 조건 없는 모델을 학습하고 denoising step마다 비용을 guidance gradient로 적용합니다. PRESTO는 모델에 장면을 조건으로 주고, 비용을 학습 loss에 넣으며, sampling이 끝난 뒤 제대로 된 optimizer로 비용을 한 번 더 적용합니다. Appendix는 두 방법이 서로 보완한다는 것을 보여 줍니다. PRESTO에 MPD 방식의 guidance를 더하면 Level 4에서 초기 해의 성공률이 51.1%에서 92.8%로 오릅니다.

**Q. 학습한 모델을 다른 선반이나 다른 로봇에 쓸 수 있나요?**
그대로는 안 됩니다. Key configuration은 이 구조물에서 얻은 이 팔의 joint 각도 벡터이고, k번째 비트는 그 configuration에 대해서만 의미가 있습니다. 논문은 "고정 구조물이 일정하다"고 가정합니다. 새 작업 공간에는 새 데이터, 새 key configuration, 새 모델이 필요하고, 논문은 다른 환경으로 옮기는 실험을 하지 않았습니다.

**Q. 직접 돌려 보려면 무엇이 필요한가요?**
자기 작업 공간에서 풀어 둔 문제 수만 개를 만들 GPU planner(논문은 cuRobo로 50,000개), key configuration query에 쓸 정확한 충돌 검사기, block 여섯 개짜리 DiT, 후처리에 쓸 같은 GPU optimizer가 필요합니다. 논문의 시간 측정값은 NVIDIA A5000 기준입니다.

## 실전 관점

**주차 스택에서의 위치.** PRESTO와 learned sampling 주차 planner는 구조가 같습니다. Network가 제안하고 고전적인 planner가 유효한 해로 만듭니다. IROS 2023의 committed trajectory planner와 LA3T\*에서는 network가 sampling 기반 planner에 어디를 샘플할지 알려 주고, 여기서는 trajectory optimizer에 초기 추측을 건넵니다. 가져올 만한 것은 장면 encoding입니다. 주차라면 "key configuration"은 어떤 주차 칸에 대한 과거 해에 나오는 차량 pose (x, y, θ)입니다. 후진 직전에 차를 틀어 놓는 pose나 cusp에서의 pose가 그런 예입니다. 이런 pose 천 개를 occupancy grid와 대조하는 일은 사각형과 grid의 겹침 검사이고, 논문의 팔 충돌 검사보다 훨씬 쌉니다. TargetTree-RRT\*와도 닮은 점이 있습니다. 둘 다 문제와 무관하게 미리 만들어 둔 구조를 목표 근처에 두고, 오늘의 장애물과 대조만 합니다.

**실제 차에서 문제가 될 부분.**

- **고정 구조물 가정.** 전역 좌표계의 key configuration은 한 작업 공간에서만 의미가 있습니다. 주차장은 저마다 다른 "선반"입니다. Key pose를 목표 주차 칸 좌표계나 ego 차량 좌표계에서 정의해야 하는데, 그렇게 바꿔도 아이디어가 유지된다는 근거는 논문에 없습니다.
- **Nonholonomic 운동.** 매끄러움 loss ‖q_t − q_{t−1}‖²와 joint 공간의 TrajOpt는 곡률 한계나 기어 변경을 모릅니다. Cusp가 있는 주차 trajectory는 그런 의미에서 "매끄럽지" 않고, 조향 한계를 무시한 초기 해는 조금 고쳐서 실행 가능해지는 수준이 아닙니다.
- **연산량.** Optimization을 시작하기도 전에 A5000에서 diffusion에만 0.345초가 듭니다. 차량 탑재 컴퓨터의 10 Hz replanning 주기를 이미 넘습니다.
- **형상을 안다는 가정.** 차에서 occupancy는 가림이 있는 LiDAR나 AVM에서 나옵니다. 기둥 뒤의 key pose는 0도 1도 아니고 "모름"입니다.
- **Fallback이 없습니다.** 8회 반복 뒤 성공률이 약 97%이니 계획 백 개 중 세 개는 여전히 충돌합니다. 뒤에 RRT\*나 target tree를 그대로 둘 필요가 있습니다.

**일주일 안에 해 볼 실험.** 직각 주차에 대한 TargetTree-RRT\* 또는 LA3T\*의 해 로그를 가져옵니다. 주차 칸 좌표계에서 pose에 Algorithm 1을 돌려 key pose 약 1,000개를 얻습니다. 학습 기반 sampling network의 이미지 입력을 비트 벡터 ϕ(와 시작, 목표)로 바꿔 다시 학습합니다. 학습에 쓰지 않은 배치에서 이미지 조건과 ϕ 조건의 첫 해 탐색 시간을 비교합니다. Diffusion model 없이도 할 수 있고, 논문의 핵심 주장을 주차 영역에서 확인하는 실험입니다.

**논문 아이디어.** 빈틈이 두 군데 있습니다. 첫째, **배치가 바뀌는** 환경의 이동 로봇을 위한 key configuration입니다. 주차 칸 기준 또는 ego 기준 key pose를 쓰고, 가림을 다루기 위해 ϕ를 세 값(자유, 막힘, 모름)으로 둡니다. 둘째, 논문이 가지 않은 조합입니다. Diffusion 초기 해를 local optimizer가 아니라 completeness가 보장되는 sampling 기반 planner에 넘깁니다. 초기 해를 얼마나 믿을지 정하는 데에는 LA3T\*의 adaptive biasing ratio가 자연스럽게 맞습니다.

## 용어 정리

- **Configuration space (C-space)**: 로봇의 모든 configuration(joint 각도 벡터)이 이루는 공간. 장애물은 그 안에서 금지 영역으로 나타납니다.
- **Key configuration**: 과거 해에서 뽑은, 과제와 관련된 configuration의 고정된 작은 집합의 원소. 여기서는 K = 1,025.
- **Environment representation ϕ**: 현재 장면에서 key configuration들이 충돌하는지를 담은 이진 벡터.
- **Signed distance**: 두 물체가 떨어져 있으면 그 거리, 겹치면 penetration depth에 음수 부호를 붙인 값.
- **Hinge 충돌 loss**: max(d_safe − signed distance, 0). 안전 여유 밖에서는 0이고 안쪽에서는 선형으로 커집니다.
- **Seed trajectory**: trajectory optimization에 넘기는 초기 추측. 여기서는 diffusion 샘플입니다.
- **DDIM**: 학습 때보다 적은 denoising step으로 추론하는 diffusion sampler.
- **AdaLN**: adaptive layer normalization. 조건이 각 transformer block의 feature에 적용할 scale, shift, gate를 정합니다.
