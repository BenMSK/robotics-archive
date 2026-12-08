> **TL;DR** DCORA는 여러 로봇이 모든 데이터를 한 컴퓨터로 모으지 않고도 range-aided SLAM(odometry, loop closure, UWB 같은 거리 측정을 함께 쓰는 SLAM)을 풀게 해 줍니다. 그리고 eigenvalue 하나로 그 해가 local optimum이 아니라 global optimum인지 확인합니다. 기존 방법 두 가지를 합친 결과입니다. range 측정을 다루는 CORA의 convex relaxation과 DC2-PGO의 분산 solver입니다. 실제 다중 로봇 데이터셋 5개에서 모든 해가 인증되었고, translation 오차는 중앙집중식 CORA와 0.04 m 이내로 같았습니다.

| 한눈에 보기 | |
|---|---|
| **과제** | 여러 로봇이 relative pose 측정과 range 측정만으로 모든 pose와 landmark 위치를 중앙 서버 없이 함께 추정하고, 그 추정이 전역 최적인지 검증합니다 |
| **입력 → 출력** | Relative pose 측정 + 점 대 점 range 측정(각각 precision, 즉 가중치 포함) → 공통 좌표계의 pose와 landmark, 그리고 도달 가능한 최소 비용의 하한 f\*_SDP |
| **핵심 아이디어** | CORA의 semidefinite relaxation을 DC2-PGO의 분산 Riemannian Staircase로 풉니다. 블록별 local descent, 전역 eigenvalue 검사, 검사가 실패하면 차원을 하나 늘리는 순서입니다 |
| **실험 환경** | TIERS(지상 로봇 5대, UWB), UTIAS MR.CLAM 세션 2, 4, 6, 7(로봇 5대, landmark 15개), smallGrid3D와 sphere2500을 변형한 합성 문제 24개 |
| **대표 결과** | 실제 데이터 5개 모두 인증 성공. Translation ATE는 0.04–0.31 m로, 중앙집중식 CORA의 0.04–0.27 m와 최대 0.04 m 차이 |
| **코드** | 공개: https://github.com/adthoms/dcora |

## 왜 이 논문인가

차 다섯 대가 같은 지하 주차장의 지도를 함께 만든다고 생각해 봅시다. GNSS는 없고, 차마다 odometry (주행 거리 추정)는 drift가 쌓입니다. 차와 벽면 anchor 몇 개에 달린 UWB 무선기가 서로의 거리를 알려 줍니다. 논문은 이런 환경에서 range 측정이 매력적인 이유를 두 가지로 듭니다. 숫자 하나만 보내면 되니 대역폭이 거의 들지 않고, 누구와 잰 거리인지를 무선기가 알려 주므로 **data association이 이미 정해져 있습니다**. 두 기둥이 같은 기둥인지 따질 필요가 없습니다.

문제는 solver에 있습니다. 거리는 "이 원 위 어딘가"만 알려 줄 뿐 방향을 알려 주지 않습니다. 이런 측정으로 만든 비용 함수에는 골짜기가 여러 개 생기고, Gauss–Newton이나 Levenberg–Marquardt 같은 일반 solver는 초기값에서 가장 가까운 골짜기로 내려갑니다. 그러고는 훨씬 좋은 해가 다른 곳에 있다는 신호 없이 "수렴했다"고 보고합니다.

Certifiable (최적성 인증 가능) 방법은 바로 이 부분을 해결합니다. 해와 함께 "더 좋은 해는 없다"는 **증명**을 돌려주거나, 증명하지 못했다고 솔직하게 알려 줍니다. 이 논문 이전에는 range-aided SLAM용 certifiable 방법이 중앙집중식(CORA)으로만 있었고, 분산 방식은 range가 없는 pose graph용(DC2-PGO)만 있었습니다. DCORA는 이 둘을 합칩니다. 논문이 짧고 각 단계가 Algorithm 1의 한 줄에 대응하므로, "certifiably correct SLAM"의 전체 레시피를 한 번에 익히기에도 좋습니다.

## 먼저 알아둘 것

- **Range-aided SLAM (RA-SLAM).** 일반 pose graph SLAM은 "pose j는 pose i보다 1 m 앞에 있고 5° 돌아가 있다" 같은 relative pose 측정을 씁니다. RA-SLAM은 여기에 "pose i와 점 j 사이 거리가 4.8 m다" 같은, 방향 없는 range 측정을 추가합니다. 미지수는 로봇의 pose와 landmark(예: UWB anchor)의 위치입니다.
- **Maximum likelihood (최대 우도)와 local minimum.** 노이즈가 Gaussian이면 가장 그럴듯한 추정은 측정 오차 제곱의 가중합을 최소로 만드는 값입니다. Rotation과 거리 때문에 이 합은 non-convex가 되어 "골짜기"가 여러 개 생길 수 있습니다. Local solver는 한 골짜기의 바닥(gradient가 0인 **critical point**)을 찾지만, 그곳이 가장 깊은 골짜기인지는 알지 못합니다.
- **Convex relaxation과 하한.** Relaxation은 제약 일부를 풀어서 문제를 convex로 만들고, 그 문제의 진짜 최솟값을 구하는 방법입니다. 완화한 문제는 후보가 더 많으므로 최적값이 원래 문제의 최적값보다 작거나 같습니다. 즉 **하한(lower bound)** 을 줍니다. 원래 문제의 어떤 해도 이 값보다 비용이 낮을 수 없습니다. 실제 해가 이 하한에 닿으면 전역 최적임이 증명됩니다. 여기서 쓰는 convex 문제는 **semidefinite program (SDP)** 으로, 미지수가 positive semidefinite(모든 eigenvalue ≥ 0)인 대칭 행렬 Z입니다.
- **Manifold.** Rotation 행렬은 아무렇게나 바꿀 수 없고, 열들이 항상 orthonormal이어야 합니다. 이렇게 허용되는 값 전체는 휘어진 곡면을 이루는데, 이를 manifold라고 합니다. **Riemannian optimization**은 이 곡면 위에 머무르는 gradient descent입니다. Gradient를 구하고, 곡면을 따라가는 성분(Riemannian gradient)만 남겨 한 걸음 움직인 뒤, 다시 곡면 위로 되돌립니다.
- **중앙집중식과 분산식.** 중앙집중식 solver는 모든 측정을 한 컴퓨터에 모읍니다. 분산 solver에서는 로봇마다 자기 변수만 계산하고, 이웃에게 필요한 정보만 주고받습니다. 대역폭을 아끼고 대부분의 데이터를 로봇 안에 둘 수 있지만, 각 로봇은 문제의 일부만 보게 됩니다.

## 문제

논문의 관련 연구 정리는 아래 표로 요약됩니다. 모든 방법이 세 가지 성질 가운데 적어도 하나를 갖추지 못했습니다.

| 접근 | 작동 방식 | 빠진 것 |
|---|---|---|
| Local search back-end (GTSAM의 Gauss–Newton, Levenberg–Marquardt 등) | 초기값에서 출발해 내리막으로 이동 | 크게 suboptimal한 critical point에서 아무 경고 없이 멈출 수 있습니다 |
| 일반 factor graph용 분산 back-end (DDF-SAM, Gaussian belief propagation, consensus ADMM 등) | 로봇마다 local search를 하고 메시지를 교환 | Local search의 약점이 그대로 남습니다. 논문은 Gaussian belief propagation에는 수렴 보장조차 없다고 덧붙입니다 |
| 분산 range 융합 시스템 (UWB swarm, relative pose 추정기) | 특정 센서 조합에 맞춘 추정기 | 모든 상태와 측정 조합을 하나로 다루지 못하고, 해의 품질 보장도 없습니다 |
| SE-Sync | Pose graph optimization의 SDP relaxation을 Riemannian Staircase로 풉니다 | Certifiable하지만 중앙집중식이고 range를 다루지 않습니다 |
| DC2-PGO | SE-Sync의 분산 버전 | Certifiable하고 분산이지만 pose graph 전용입니다 |
| CORA | Range까지 포함하는 SDP relaxation | Range와 인증을 모두 갖췄지만 중앙집중식입니다 |

결국 비어 있는 칸은 "분산 + range + 인증"입니다. 논문에 따르면 저자들이 아는 한 DC2-PGO가 로봇 perception 분야에서 유일한 분산 certifiably correct 알고리즘이고, RA-SLAM에서는 DCORA가 처음입니다.

Figure 1이 이 설정을 보여 줍니다. Agent 세 대가 각각 pose 사슬(원)과 landmark(별)를 갖고 있습니다. 검은 선은 relative pose 측정, 파란 선은 range 측정이고, 점선은 agent 사이를 잇습니다.

![Figure 1. (a) Agent 세 대 A_α, A_β, A_γ. 원은 pose, 별은 landmark입니다. 검은 선은 relative pose 측정, 파란 선은 range 측정입니다. 실선은 odometry, 일점쇄선은 한 agent 안의 loop closure, 점선은 agent 사이의 loop closure입니다. 빨간 상태는 "public"(측정을 통해 다른 agent의 상태와 연결됨), 검은 상태는 "private"입니다. (b) 통신 그래프로, 누가 누구와 통신할 수 있는지를 나타냅니다. (논문 그림)](fig1.jpg)

## 핵심 아이디어

DCORA는 새로운 relaxation이나 새로운 optimizer를 만들지 않습니다. 이미 있는 두 조각이 서로 맞물린다는 점이 아이디어입니다.

1. **CORA의 정식화**는 range 측정마다 unit vector 하나를 추가해, 다루기 까다로운 range 항을 이차식으로 바꿉니다. 그러면 문제 전체를 SDP로 완화할 수 있고, 이 SDP는 단순한 manifold들의 곱 위에서 매끄러운 최적화 문제로 싸게 풀 수 있습니다.
2. **DC2-PGO의 도구들**(manifold 위의 block coordinate descent, 분산 eigenvalue 검사, 분산 saddle escape)은 "임의의 매끄러운 Riemannian manifold의 곱"에서 동작합니다. CORA의 manifold도 여기에 해당합니다.
3. 새로 한 일은 2번을 1번 위에서 돌리기 위한 정리 작업입니다. Landmark와 range vector가 생겼을 때 **어떤 변수를 누가 소유하는가**, 그리고 **어떤 변수를 공유해야 하는가**를 정했습니다.

**비유.** 여러 사람이 큰 직소 퍼즐 하나를 각자 다른 책상에서 맞춥니다. 각자 자기 구역만 맞추고, 이웃에게는 서로 맞닿는 가장자리 조각만 보여 줍니다. 모두가 "내 구역은 더 못 고치겠다"고 말하면, 검사관이 퍼즐 전체에 대해 숫자 하나를 계산합니다. 이 숫자가 음수가 아니면 더 좋은 배치가 없다는 사실이 증명됩니다. 음수라면 검사관이 배치를 개선할 수 있는 방향도 함께 알려 주는데, 그 방향은 조각을 책상에서 들어 올려 차원을 하나 더 써야만 갈 수 있습니다. 모두 거기서부터 다시 맞춰 나갑니다.

| | 기존 | DCORA |
|---|---|---|
| 로봇 간, 로봇과 landmark 간 range | 중앙 컴퓨터 한 대에서만 인증 가능 (CORA) | 로봇마다 자기 블록을 최적화하면서 인증 가능 |
| 분산 certifiable solver | Relative pose만 (DC2-PGO) | Relative pose + range + landmark |
| 주고받는 정보 | 전부 (중앙집중식) | Public state와 공유 range의 unit vector만 |
| 돌려받는 것 | 추정값 | 추정값 + 하한 f\*_SDP + 인증 여부 |

## 작동 방식

```flow
1. 비용 함수 세우기 | Pose와 landmark에 대한 maximum likelihood 비용입니다. Range마다 unit vector를 추가해 모든 항을 이차식으로 만듭니다 (Problem 1–2).
2. 완화와 분해 | 큰 행렬 Z에 대한 SDP로 완화한 뒤, 열들이 Stiefel manifold, 구면, 일반 벡터 위에 놓이는 얇은 인수 X로 풉니다 (Problem 3–5).
3. Agent별로 나누기 | 모든 변수에 소유자가 하나씩 있습니다. 다른 agent와 맞닿는 상태는 public, 나머지는 private입니다.
4. 초기화와 하강 | Rank p = d에서 시작해 rank p0로 올린 뒤, gradient가 사라질 때까지 Riemannian block coordinate descent (RBCD)를 돌립니다.
5. 인증하거나 올라가기 | Certificate 행렬 S를 만들고 최소 eigenvalue를 구합니다. 0 이상이면 멈춥니다. 아니면 차원을 하나 늘리고 eigenvector 방향으로 탈출한 뒤 4단계로 돌아갑니다.
6. Rounding | 해를 실제 pose인 SE(d)로 투영하고 하한 f\*_SDP와 함께 돌려줍니다.
```

### 1단계: 비용 함수 세우기

출발점(논문의 Problem 1)은 maximum likelihood 비용입니다. 미지수는 모든 pose i의 rotation R_i와 위치 t_i입니다. Landmark는 rotation을 쓰지 않는 pose로 취급해 표기를 단순하게 했습니다.

```
R_i ∈ SO(d), t_i ∈ R^d 에 대해 최소화:
    Σ pose edge (i,j):   κ_ij · ‖ R_j − R_i · R̃_ij ‖²_F
  + Σ pose edge (i,j):   τ_ij · ‖ t_j − t_i − R_i · t̃_ij ‖²
  + Σ range edge (i,j):  ρ_ij · ( ‖ t_j − t_i ‖ − r̃_ij )²
```

- d는 2 또는 3입니다. SO(d)는 rotation 행렬의 집합입니다.
- R̃_ij와 t̃_ij는 pose i에서 pose j로 가는 relative rotation과 translation의 측정값이고, r̃_ij는 측정한 거리입니다.
- κ, τ, ρ는 precision으로, 각 측정을 얼마나 믿는지를 나타냅니다(분산의 역수). 합성 실험에서 논문은 ρ = 100 /m²를 쓰는데, range 표준편차로 0.1 m에 해당합니다.
- ‖·‖_F는 Frobenius norm으로, 행렬 원소 제곱합의 제곱근입니다.

말로 풀면 이렇습니다. 첫 줄은 "j의 rotation은 i의 rotation에 측정한 relative rotation을 이어 붙인 것과 같아야 한다"입니다. 둘째 줄은 "j의 위치는 i의 위치에, i 좌표계로 표현한 측정 이동량을 더한 것과 같아야 한다"입니다. 셋째 줄은 "i와 j 사이 거리는 측정한 range와 같아야 한다"입니다.

문제를 일으키는 것은 셋째 줄입니다. 앞의 두 줄은 미지수에 대해 이차식입니다. 셋째 줄에는 ‖t_j − t_i‖, 즉 제곱근이 들어 있어 이차식이 아니고, SDP 레시피에 맞지 않습니다.

**Unit vector 트릭 (Problem 2).** Range마다 길이가 1인 새 미지수 r_ij를 도입합니다. 센서가 측정하지 못한 "i에서 j로 향하는 방향"이라고 생각하면 됩니다. Range 항은 다음과 같이 바뀝니다.

```
ρ_ij · ‖ t_j − t_i − r̃_ij · r_ij ‖²        단, ‖ r_ij ‖² = 1
```

말로 풀면 "j는 i에서 어떤 단위 방향으로 측정 거리만큼 떨어진 곳에 있어야 하고, 그 방향은 optimizer가 자유롭게 고른다"입니다. 가장 좋은 방향은 항상 i에서 j를 향하는 방향이고, 그렇게 고르면 새 항은 원래 항과 값이 같습니다.

숫자로 확인해 봅니다. t_j − t_i = (3, 4)이면 실제 거리는 5이고, 측정한 range가 4.8이라고 합시다. 가장 좋은 unit vector는 (0.6, 0.8)입니다. 그러면 r̃·r = (2.88, 3.84), 남는 벡터는 (0.12, 0.16), 그 길이는 0.2 = 5 − 4.8입니다. 두 형태 모두 오차가 0.2입니다.

Problem 2는 한 가지를 더 바꿉니다. Rotation 제약 R ∈ SO(d)를 R^T R = I(직교 행렬, 반사도 포함)로 느슨하게 합니다. 이제 비용은 이차식이고 모든 제약은 이차 등식입니다. 이런 형태를 **QCQP** (quadratically constrained quadratic program)라고 합니다. 아직 non-convex입니다.

### 2단계: 완화와 분해

**QCQP에서 SDP로 (Problem 3).** 모든 미지수를 옆으로 나란히 쌓아 넓은 행렬 하나로 만듭니다.

```
X = [ R_1 … R_n | r_1 … r_l | t_1 … t_n ]
```

행은 d개, 열은 k = n(d + 1) + l개입니다. n은 pose 수, l은 range 측정 수입니다. 비용의 모든 항과 모든 제약은 X의 열끼리의 내적으로만 이루어지므로, k × k 행렬 Z = X^T X로 전부 쓸 수 있습니다.

```
최소화  tr(Q · Z)     제약  tr(A_i · Z) = b_i  (i = 1 … m),   Z는 positive semidefinite
```

Q에는 모든 측정 가중치가 모여 있고, (A_i, b_i) 쌍은 "각 R의 열이 orthonormal이다"와 "각 r의 길이가 1이다"를 표현합니다. 논문은 Q와 A_i를 CORA 논문의 부록에서 가져오고 다시 싣지는 않습니다.

여기서 버리는 것은 "Z의 rank가 d여야 한다"(즉 Z가 정말로 행이 d개인 X에서 나왔어야 한다)는 조건 하나뿐입니다. 이 조건이 없으면 문제는 convex입니다. 이 단계가 **Shor's relaxation**이고, 그 최적값이 하한 f\*_SDP입니다.

**SDP를 그대로 풀지 않는 이유는 크기입니다.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 3D에서 pose가 n = 1,000개, range가 l = 500개면 k = 1,000 × 4 + 500 = 4,500이고, Z의 원소는 약 2천만 개입니다. 범용 SDP solver로는 이 규모를 감당하기 어렵습니다.

**Burer–Monteiro 분해 (Problem 4).** 논문은 이 SDP가 "흔히 low-rank 해를 가진다"는 관찰에 기대고, CORA 논문에서 실제로 그렇게 확인되었다고 말합니다. 그래서 Z 대신 행이 p개인 얇은 인수 X를 최적화하고 Z = X^T X로 둡니다. p는 d 이상인 작은 수입니다. 이렇게 하면 rank(Z) ≤ p가 강제되고 Z는 자동으로 positive semidefinite가 됩니다. 위의 예에서 p = 4이면 X의 원소는 2천만 개가 아니라 4 × 4,500 = 18,000개입니다.

**X에서 본 제약 (Problem 5).** 행이 p개일 때 X의 각 블록은 단순한 집합 위에 놓입니다.

| 블록 | 놓이는 곳 | 의미 |
|---|---|---|
| R_i (p × d) | Stiefel manifold St(p, d): p차원 안의 orthonormal한 열 d개 | 여분의 차원으로 기울어질 수 있는 rotation frame |
| r_ij (p × 1) | p차원의 단위 구면 | 길이 1인 방향 |
| t_i (p × 1) | 일반 R^p | 좌표가 더 붙은 위치 |

비용은 앞의 세 합 그대로이고, 변수만 이렇게 올려진(lifted) 것으로 바뀝니다. 그래서 Problem 5는 "원래 문제와 같지만 모든 것이 p ≥ d 차원에 살아도 된다"로 읽을 수 있습니다. p = d이면 1단계의 QCQP와 정확히 같습니다. 이 집합들의 곱이 논문에서 M_RA-SLAM(p, n, l)이라고 부르는 manifold이고, DCORA가 실제로 최적화하는 문제가 이것입니다.

분해의 대가로 X에 대한 문제는 다시 non-convex가 됩니다. 그래서 solver가 SDP 최적점이 아닌 critical point에서 멈출 수 있습니다. 5단계가 이 문제를 처리합니다.

### 3단계: Agent별로 나누기

4단계의 block coordinate descent를 쓰려면 X를 agent마다 한 블록씩으로 잘라야 합니다. DC2-PGO에서는 간단했습니다. 로봇이 자기 trajectory의 pose를 소유하면 됩니다. Landmark와 range vector가 생기면 "덜 분명해진다"고 논문은 말하고, 소유 규칙 세 가지를 정합니다.

| 변수 | 소유자 |
|---|---|
| Pose (R_i, t_i) | 그 pose가 속한 trajectory의 로봇 (DC2-PGO와 동일) |
| Landmark | Agent들 사이의 consensus 단계로 정한 한 agent |
| Range의 unit vector r_ij | 그 range를 자기 센서로 측정한 agent |

합성 실험에서는 consensus 규칙이 구체적입니다. Landmark는 그 landmark에 연결된 range 측정이 가장 많은 agent가 소유하며, 이렇게 하면 통신이 최소가 됩니다.

**Public과 private (Definition 1).** 측정을 통해 다른 agent의 상태와 연결된 상태는 **public**이고, 나머지는 모두 **private**입니다. Agent는 자기 local step을 밟기 전에 이웃의 public state 사본만 갖고 있으면 됩니다. 공유하는 측정이 상대 agent가 잰 range라면 그 range의 unit vector도 함께 저장합니다. Private state, 한 agent 안의 loop closure, odometry는 로봇 밖으로 나가지 않습니다.

Figure 1(a)에서 빨간 원과 빨간 별이 public입니다. 각각 다른 agent로 가는 점선이 붙어 있습니다. 검은 것은 모두 다른 agent에게 보이지 않습니다.

### 4단계: 초기화와 하강

**초기화와 lifting (Algorithm 1, 1–2행).** 초기값 X_init을 rank p = d에서 분산 초기화로 구합니다. 그다음 St(p0, d)에서 뽑은 임의 행렬 Y_rand를 곱해 staircase의 시작 rank p0 ≥ d로 올립니다.

```
X = Y_rand · X_init
```

말로 풀면 "d차원 초기값을 p0차원 공간 안의 임의의 d차원 단면에 놓는다"입니다. Y_rand의 열이 orthonormal이므로 X^T X는 변하지 않고, 비용도 그대로입니다. 해가 움직일 공간만 넓어집니다.

**RBCD (4행).** Riemannian block coordinate descent는 DC2-PGO에서 가져온 optimizer입니다. X 전체를 한 번에 갱신하지 않고, 다른 블록은 마지막으로 전달받은 값에 고정한 채 한 agent의 블록만 갱신합니다. 이때 agent에게 필요한 것은 자기 측정과 이웃의 public state 사본뿐이므로, 갱신은 로봇 안에서 끝나는 계산입니다. 문제 전체의 Riemannian gradient가 (거의) 0이 될 때까지 agent들이 번갈아 이 과정을 반복합니다. 결과 X\*는 **first-order critical point**입니다.

논문이 DC2-PGO를 인용해 RBCD에 대해 말하는 내용은 다음과 같습니다. 임의의 매끄러운 Riemannian manifold의 곱 위에서 동작하고, first-order critical point로 수렴함이 증명되어 있으며, 전역 수렴 속도는 sublinear(끝으로 갈수록 느림)이고, agent들이 동기화되어 있다고 가정합니다. 차례를 정하는 세부 규칙과 가속 버전 RBCD++는 DC2-PGO 논문에 있고 여기서는 반복하지 않습니다.

"Sublinear"는 뒤에서 중요해집니다. CORA의 trust-region solver 같은 second-order 방법은 해 근처에서 정확도의 자릿수를 빠르게 늘립니다. RBCD는 gradient를 계속 줄이지만 느리기 때문에, 최종 X\*가 critical point로서 덜 정확합니다.

### 5단계: 인증하거나 올라가기

이 부분이 Riemannian Staircase입니다 (Algorithm 1, 5–12행).

**Certificate 행렬 (6행).** Critical point X\*에서 다음을 계산합니다.

```
S(X*) = Q + Σ_i λ_i · A_i
```

λ_i는 X\*에서의 제약들의 Lagrange multiplier입니다. Lagrange multiplier는 제약의 "가격"으로, 그 제약을 조금 느슨하게 했을 때 비용이 얼마나 변하는지를 나타냅니다. 따라서 S는 비용 행렬 Q를 모든 제약의 가격으로 보정한 행렬입니다.

**검사 (7–9행).** S의 최소 eigenvalue λ_min과 그 eigenvector v를 구합니다.

- λ_min ≥ 0이면 S는 positive semidefinite이고, SDP의 KKT 조건(CORA 논문의 Theorem 1)에 따라 Z = X\*^T X\*는 convex SDP의 **전역** 최적해입니다. 여기서 멈춥니다.
- λ_min < 0이면 X\*는 SDP의 최적해가 아니고, v가 개선 방향을 알려 줍니다.

왜 이것으로 최적성이 증명될까요? 논문은 정리를 인용만 합니다. 배경 지식으로 표준적인 논증을 적으면 짧습니다. Critical point에서는 S·X\*^T = 0입니다. 다른 어떤 feasible Z에 대해서도 비용 차이는 tr(S·Z)로 정리되고, positive semidefinite 행렬 두 개의 곱의 trace는 음수가 될 수 없습니다. 따라서 더 싼 feasible Z는 없습니다.

실제로는 반올림 오차 때문에 eigenvalue가 정확히 0이 되지 않으므로, 논문은 **certification tolerance ε > 0**으로 S를 "regularize"합니다. 우리 해석으로는 λ_min이 −ε보다 작지 않으면 해를 받아들인다는 뜻입니다. 기본값은 ε = 1e-3입니다.

**탈출 (5, 11, 12행).** X\*에 0으로 된 행 하나를 추가합니다. 같은 해를 rank p + 1에서 쓴 것이고 비용은 변하지 않습니다. 이제 다음 방향을 만듭니다.

```
Ẋ+ = [ 0 ; v^T ]        (처음 p개 행은 0, 새 행에 eigenvector)
```

말로 풀면 "기존 차원에서는 모든 것을 그대로 두고, 새 차원 쪽으로 v가 정하는 만큼 변수들을 밀어낸다"입니다. 논문은 이를 **second-order descent direction**이라고 부릅니다. 이 방향의 기울기는 0이지만(새 rank에서도 X\*는 여전히 critical point입니다) 곡률은 음수, 즉 v^T S v < 0입니다. 그래서 X\*는 rank p + 1에서 saddle point입니다. Ẋ+ 방향으로 line search를 하면 비용이 확실히 더 낮은 점을 찾을 수 있고, 거기서 RBCD를 다시 시작합니다.

"하강 → 검사 → 차원 추가"의 반복은 검사를 통과할 때까지 이어집니다. 계단을 한 칸 오를 때마다 solver는 자신을 가두던 벽을 돌아갈 차원을 하나 더 얻습니다. 논문은 초기값이 좋으면 "rank를 여러 번 올릴 필요"를 피할 수 있다고 적습니다.

DC2-PGO에서는 eigenvalue 계산과 탈출도 분산 절차입니다(그 논문의 Algorithm 6과 7). DCORA는 이를 그대로 씁니다.

### 6단계: Rounding

검사를 통과하면 알고리즘은 다음 값을 기록합니다.

```
f*_SDP = ⟨ Q, X*^T X* ⟩_F  = tr(Q · X*^T X*)
```

이 값은 SDP의 최적값이고, 따라서 원래 문제 비용의 하한입니다. 그다음 행이 p개인 X\*를, CORA에서 가져온 분산 rounding 단계(CORA의 Algorithm 3)로 실제 pose T ∈ SE(d)^n에 투영합니다. Rotation은 SO(d), 위치는 R^d에 놓입니다.

보장의 논리는 다음 부등식 사슬입니다.

```
f*_SDP  ≤  Problem 2의 최소 비용  ≤  Problem 1의 최소 비용  ≤  rounding한 T의 비용
```

맨 앞과 맨 뒤의 값이 같으면 T는 원래 maximum likelihood 문제의 전역 최적해입니다. 논문은 이 경우 relaxation이 **tight**하다고 부르고, 실제로 그런 경우가 많다고 말합니다. 두 값이 다르면 그 차이가 T가 최적에서 최대 얼마나 떨어져 있을 수 있는지를 알려 줍니다. 어느 쪽이든 local solver가 절대 알려 주지 않는 정보를 얻습니다.

**실험에서 실제로 분산인 부분.** 논문은 이 점을 숨기지 않습니다. 평가용 코드는 편의상 두 단계를 중앙에서 처리합니다. 초기화(1행)와 최소 eigenpair 계산(7행, Lanczos 기반 방법)입니다. 저자들은 이것이 실행 시간만 바꾸고 측정한 품질은 바꾸지 않는다고 주장합니다. 인증된 해는 초기값에 의존하지 않고, 중앙집중식 eigen-solver의 점근 수렴 속도가 분산 버전과 같기 때문입니다. 실행 시간은 아예 평가하지 않았습니다.

## 예시로 따라가기

**Part 1. 인증이 왜 중요한가.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 로봇이 2D에서 UWB anchor 옆을 지나갑니다. Odometry로 얻은 위치는 (0, 0), (1, 0), (2, 0.2) 세 개입니다. Anchor의 실제 위치는 (1, 2)이므로, 노이즈 없는 range 세 개는 2.236 m, 2.000 m, 2.059 m입니다. ρ = 1이고 odometry는 완전히 믿는다고 가정하면, 미지수는 anchor 위치뿐입니다.

| Local solver의 초기값 | 수렴한 위치 | 비용 |
|---|---|---|
| Anchor를 (1, 1)로 추정, 경로의 올바른 쪽 | (1.00, 2.00) | 0 |
| Anchor를 (1, −1)로 추정, 반대쪽 | (1.40, −1.84) | 0.024 |

두 번째 실행도 깔끔하게 수렴합니다. Gradient는 0이고 range residual은 모두 0.16 m 미만입니다. Anchor가 차의 반대편에, 실제 위치에서 4 m 가까이 떨어져 있다는 사실은 solver의 출력 어디에도 나타나지 않습니다. 거의 직선인 경로에서 range를 잴 때 생기는 거울 대칭 모호성입니다.

Certifiable 방법은 여기에 다음을 더합니다.

1. 하한입니다. 여기서 SDP 하한은 0일 것이고(데이터에 노이즈가 없으므로), 틀린 해의 비용은 0.024 > 0입니다. 인증은 실패하고, S에 음의 eigenvalue가 나옵니다.
2. 탈출입니다. 2D에서는 anchor가 반대편으로 가려면 경로를 가로질러야 하고, 그 과정에서 비용이 올라갑니다. 차원이 하나 더 있으면(p = 3) anchor는 경첩에 달린 문처럼 경로 **위로** 넘어갈 수 있고, 그동안 range는 거의 만족된 채로 유지됩니다. Eigenvector v가 그 방향을 가리킵니다.
3. 탈출한 뒤 RBCD가 내려간 곳을 2D로 rounding하면 (1, 2)이고 비용은 0, 즉 하한과 같습니다. 인증됩니다.

**Part 2. Table I의 실제 한 행: MR.CLAM 세션 7.** 지상 로봇 5대와 landmark 15개가 있고, range는 바코드 fiducial까지의 거리입니다(순수한 RA-SLAM 문제로 만들기 위해 bearing은 버립니다). Odometry는 open-loop 바퀴 속도 명령에서 얻습니다.

| 단계 | 일어나는 일 |
|---|---|
| 풀기 | DCORA가 staircase를 수행합니다. CORA는 second-order trust-region solver로 같은 일을 합니다 |
| 기본값 ε = 1e-3으로 인증 | 두 solver 모두 통과하지 못합니다 |
| ε을 5e-3, 1e-2, 5e-2로 완화 | CORA는 1e-2에서 통과합니다. DCORA는 집합에서 가장 느슨한 5e-2에서야 통과합니다 |
| 보고 | f\*_SDP는 3091.4(DCORA)와 3038.4(CORA). Translation ATE는 0.31 m 대 0.27 m, rotation ATE는 0.14° 대 0.13° |

다섯 사례 가운데 가장 어려운 경우이고, 두 solver의 차이가 가장 큰 경우입니다. 우리 해석은 이렇습니다. 두 f\*_SDP 값은 같은 convex 문제의 최적값이어야 하는데 약 1.7% 다릅니다. 따라서 이 정도로 느슨한 tolerance에서 "인증됨"은 "tolerance 범위 안에서 최적"이라는 뜻이고, 두 solver는 조금 다른 점에서 멈춘 것입니다.

## 결과

**실험 구성.** 실험은 두 가지입니다. (1) 실제 데이터에서는 TIERS와 UTIAS MR.CLAM의 네 세션으로 DCORA와 CORA를 비교합니다. 저자들은 이 둘이 공개된 실제 다중 agent RA-SLAM 데이터셋의 전부라고 말합니다. 지표는 absolute trajectory error (ATE)입니다. Umeyama 정렬 뒤 추정 pose와 ground truth 사이의 RMSE를 evo 도구로 계산하며, translation과 rotation을 따로 냅니다. 공정한 비교를 위해 CORA를 DCORA와 같은 Riemannian trust-region back-end(ROPTLIB) 위에 다시 구현했고, 파라미터는 원래 CORA의 기본값을 썼습니다. (2) 합성 데이터에서는 agent 수, landmark 수, range 측정 밀도를 바꿔 가며 parameter sweep을 합니다.

데이터셋은 다음과 같습니다.

| 데이터셋 | 로봇과 센서 |
|---|---|
| TIERS | 지상 로봇 5대. Stereo visual odometry와 로봇 간 UWB ranging. 한 대는 정지해 landmark 역할을 하고, 네 대는 서로 겹치지 않는 기하학적 패턴으로 움직였습니다 |
| MR.CLAM (세션 2, 4, 6, 7) | 지상 로봇 5대와 landmark 15개. 모두 바코드 fiducial을 달았고, 카메라로 range를 얻습니다(bearing은 무시). Odometry는 open-loop 바퀴 속도 명령에서 얻습니다. 나머지 세션은 ground truth 누락이 커서 제외했습니다 |

**Table I, 인증.** f\*_SDP는 인증된 하한이고, ε은 인증에 필요했던 tolerance입니다.

| 데이터셋 | f\*_SDP (DCORA / CORA) | 필요한 ε (DCORA / CORA) |
|---|---|---|
| TIERS | 1920.4 / 1921.9 | 1e-2 / 1e-3 |
| MR.CLAM 2 | 7032.9 / 7034.6 | 5e-3 / 1e-3 |
| MR.CLAM 4 | 4173.2 / 4173.1 | 5e-3 / 1e-3 |
| MR.CLAM 6 | 3124.8 / 3124.5 | 5e-3 / 1e-3 |
| MR.CLAM 7 | 3091.4 / 3038.4 | 5e-2 / 1e-2 |

**Table I, 정확도.**

| 데이터셋 | Translation ATE m (DCORA / CORA) | Rotation ATE ° (DCORA / CORA) |
|---|---|---|
| TIERS | 0.04 / 0.04 | 0.05 / 0.05 |
| MR.CLAM 2 | 0.15 / 0.17 | 0.12 / 0.12 |
| MR.CLAM 4 | 0.13 / 0.13 | 0.10 / 0.10 |
| MR.CLAM 6 | 0.27 / 0.26 | 0.14 / 0.14 |
| MR.CLAM 7 | 0.31 / 0.27 | 0.14 / 0.13 |

이 숫자를 읽는 법:

- **해 10개가 모두 인증되었습니다.** 다만 DCORA는 항상 더 느슨한 tolerance가 필요합니다. 모든 데이터셋에서 CORA보다 5–10배 느슨합니다.
- **정확도는 사실상 같습니다.** Translation 차이는 최대 0.04 m(MR.CLAM 7)이고, MR.CLAM 2에서는 DCORA가 0.02 m 더 좋습니다. Rotation 차이는 최대 0.01°입니다.
- **같아야 하는 이유.** 논문의 설명은 이렇습니다. 두 알고리즘은 같은 SDP를 풀고, optimizer의 차수(first-order인 RBCD와 second-order인 trust region)는 최적값을 바꾸지 않습니다. 작은 차이는 RBCD의 sublinear 수렴에서 나옵니다. Critical point가 덜 정확하므로 더 느슨한 ε이 필요하고, f\*_SDP와 ATE가 조금 달라집니다.
- **이 표는 local solver와의 비교가 아닙니다.** GTSAM의 Levenberg–Marquardt와의 비교는 CORA 논문을 보라고 저자들이 안내합니다. 따라서 여기서의 주장은 "solver를 분산시켜도 정확도 손실이 거의 없다"이지 "certifiable이 local search를 이긴다"가 아닙니다.
- Rotation 단위는 표에 도(°)로 인쇄되어 있습니다. Translation 오차가 0.04–0.31 m인 것에 비하면 0.05–0.14°는 작은 값인데, 인쇄된 그대로 옮겼습니다.

**Parametric study.** 표준 합성 pose graph 데이터셋 두 개를 변형해 RA-SLAM 문제 24개를 만듭니다(데이터셋 2 × agent 수 3 × landmark 수 2 × range 밀도 2). Pose는 2, 4, 8대의 agent에게 균등하고 연속되게 나눕니다. Landmark는 8개 또는 16개로 고정합니다. 각 pose에서 확률 0.5 또는 1.0으로 (i) 임의 agent의 임의 pose와 (ii) 임의의 landmark까지 range를 생성합니다. 둘 다 r_max = 100 m 이내여야 하고, precision은 ρ = 100 /m²입니다.

![Figure 2. 변형한 두 합성 데이터셋. (a) smallGrid3D는 폭이 몇 m인 격자이고, (b) sphere2500은 지름이 약 100 m인 구입니다. 빨강에서 노랑으로 이어지는 선이 원래 trajectory입니다. 파란 원과 초록 원은 trajectory 주위에 추가한 landmark입니다. Agent와 range 측정은 그리지 않았습니다. (논문 그림)](fig2.jpg)

Rank p = 3에서 RBCD iteration마다 두 값을 추적합니다.

- **Normalized relative suboptimality upper bound**, (f(X_k) − f\*_SDP) / f\*_SDP. 이 곡선이 평평해지는 높이는 rank 3 해가 SDP 하한보다 얼마나 위에 머무는지, 즉 relaxation이 얼마나 tight한지를 보여 줍니다. 낮을수록 tight합니다.
- **Riemannian gradient norm.** RBCD가 critical point에 얼마나 정확히 도달했는지를 나타냅니다. 낮을수록 정확하고, 떨어지는 속도가 수렴 속도입니다.

![Figure 3, panel (a). smallGrid3D. 윗줄은 suboptimality bound, 아랫줄은 gradient norm이고, 둘 다 RBCD iteration(0–500)에 대한 log 축입니다. 열은 (i) landmark 8개, range 확률 0.5, (ii) 16개, 0.5, (iii) 8개, 1.0, (iv) 16개, 1.0입니다. 파랑은 agent 2대, 주황은 4대, 초록은 8대입니다. 아랫줄을 보면 파랑이 가장 먼저, 초록이 가장 늦게 평평해집니다. (논문 그림)](fig3.jpg)

Figure 3(a)에서는 모든 열에서 순서가 깔끔합니다. Agent가 많을수록 RBCD에 필요한 iteration이 늘어납니다. 그림에서 읽으면 agent 2대의 gradient norm은 100 iteration이 되기 한참 전에 바닥에 닿고, 4대는 대략 150–200 iteration이 필요하며, 8대는 500 iteration 근처에서도 여전히 내려가는 중입니다. Suboptimality bound는 모든 경우에 대략 1e-3에서 1e-2의 몇 배 사이에서 평평해집니다(그림에서 읽은 값).

![Figure 3, panel (b). sphere2500, 같은 배치, 0–1000 iteration. 가능한 모든 range를 생성하는 (iii)과 (iv) 열에서는 실행 후반에 초록 곡선(8대)이 주황 곡선(4대) 아래로 내려갑니다. 윗줄과 아랫줄 모두에서 그렇습니다. (논문 그림)](fig4.jpg)

Figure 3(b)는 더 큰 문제입니다. Agent가 2대일 때 gradient norm은 꾸준히 떨어져 대략 500–850 iteration 안에 바닥에 닿습니다. 4대와 8대는 1,000 iteration 뒤에도 그보다 100–1,000배 높은 수준에 머뭅니다(그림에서 읽은 값). 논문이 짚는 예외는 range 확률이 1.0인 (iii), (iv) 열입니다. 여기서는 8대 시스템이 4대 시스템보다 수렴과 정밀도가 모두 좋게 끝납니다.

저자들의 결론은 다음과 같습니다.

- **Agent 수가 수렴 속도와 해의 정밀도를 좌우하는 주된 요인입니다.** Agent가 많으면 블록이 늘고, 문제의 더 많은 부분이 블록 경계 뒤에 가려집니다.
- **Range 밀도가 이를 보완할 수 있습니다.** 저자들의 추측은 이렇습니다. 그래프를 더 많은 agent에게 나누면 한 agent 안의 loop closure가 agent 사이의 loop closure로 바뀌어 각 agent 자신의 pose graph가 약해지는데, 조밀한 range 측정이 이렇게 잃은 연결성을 메웁니다.
- **Tightness는 연결성을 따라갑니다.** Agent 수가 늘어날 때 range 밀도를 높이면 SDP tightness가 좋아집니다.

"추측(conjecture)"이라는 단어에 주의해야 합니다. 논문은 이 설명을 전용 실험 없이 제시합니다.

## 한계

- **평가한 구현은 완전한 분산이 아닙니다.** 초기화와 eigenvalue 검사를 중앙에서 실행했습니다. 완전한 분산 구현은 future work입니다.
- **실행 시간도 통신 비용도 없습니다.** 논문은 실행 시간을 평가하지 않는다고 명시합니다. 교환한 메시지 수, 전송한 바이트, wall-clock 시간이 없는데, 다중 로봇 시스템을 설계하는 사람이 가장 먼저 찾는 숫자들입니다.
- **수렴이 느립니다.** RBCD는 sublinear입니다. sphere2500에서 agent가 4대나 8대이면 1,000 iteration 뒤에도 gradient가 0과 거리가 멉니다. 저자들도 RBCD에 second-order 정보를 넣어야 한다고 말합니다.
- **느슨한 인증.** DCORA는 기본값의 50배인 5e-2까지 ε을 풀어야 했습니다. 그 정도 tolerance의 인증이 얼마나 의미 있는지는 논문이 다루지 않고, MR.CLAM 7에서는 "인증된" 두 하한이 약 1.7% 다릅니다(Table I로 우리가 계산한 값).
- **실제 데이터 평가가 작습니다.** 로봇 5대, 데이터셋 계열 2개, 문제 5개입니다. 더 큰 팀과 다른 노이즈 수준은 future work로 남겼습니다.
- **Tightness는 보장되지 않습니다.** 인증은 SDP가 tight할 때 성립합니다. 논문은 실제로는 흔히 그렇다고 말하면서, "bounded noise에서 exact함을 보장하는 충분조건"을 미해결 과제로 꼽습니다.
- **Outlier 처리가 없습니다(우리 관찰).** 비용이 일반 least squares입니다. 벽에 반사된 UWB range도 가중치를 그대로 갖고 들어가고, 나쁜 측정이 섞인 비용의 인증된 최적해는 여전히 나쁜 추정입니다.
- **Batch이고 동기식입니다.** 알고리즘은 동기화된 agent들로 고정된 문제 하나를 풉니다. Incremental 갱신과 비동기 통신은 범위 밖입니다.
- **Baseline이 CORA뿐입니다.** 같은 데이터에서 다른 분산 back-end와 비교하지 않았습니다.

## 궁금할 만한 질문

**Q. "Certifiably correct"면 지도가 맞다는 보장인가요?**
아닙니다. Relaxation이 tight한 경우에, 돌려준 추정이 주어진 측정에 대한 maximum likelihood 비용의 전역 최솟값임이 증명된다는 뜻입니다. 측정에 outlier가 있거나 노이즈 모델이 틀리면, 그 측정에 가장 잘 맞는 해도 실제와 크게 다를 수 있습니다. 이 보장은 실패 원인 가운데 "solver가 갇히는 것" 하나를 없애 줄 뿐이고 나머지는 그대로입니다.

**Q. 초기값을 잘 주고 Gauss–Newton을 돌리면 안 되나요?**
대개는 잘 됩니다. 문제는 잘 안 된 경우를 알 수 없다는 점입니다. Local solver는 어떤 critical point에서든 수렴했다고 보고합니다. Range가 있으면 초기값이 나쁠 때 (위 예시처럼) 거울상 해나 반대편 해가 흔히 나옵니다. DCORA의 결과는 초기값에 의존하지 않습니다. 논문에 따르면 좋은 초기값은 rank를 올리는 횟수를 줄여 줄 뿐입니다.

**Q. 2D나 3D 문제를 푸는데 차원을 늘리는 것이 어떻게 도움이 되나요?**
Local minimum은 사방이 벽인 구덩이입니다. 더 높은 차원의 공간에서는 같은 배치에 전에 없던 출구가 생길 수 있습니다. 예시에서 anchor를 경로 위로 넘기는 것이 그런 출구입니다. Certificate 행렬의 eigenvector가 그 출구를 알려 줍니다. 마지막에는 해를 d차원으로 다시 투영하는데, relaxation이 tight하면 고차원 해가 이미 d차원 단면 안에 놓여 있어서 투영으로 잃는 것이 없습니다.

**Q. CORA나 DC2-PGO와 비교해 정확히 무엇이 새로운가요?**
Relaxation은 CORA의 것이고 solver는 DC2-PGO의 것입니다. 새로운 부분은 landmark와 range unit vector의 소유 규칙, 무엇을 전송할지 정하는 public/private 구분, 오픈소스 구현, 분산 solver가 중앙집중식과 거의 같은 인증된 해에 도달함을 보인 직접 비교, 그리고 agent 수와 landmark 수, range 밀도가 수렴과 tightness에 주는 영향을 살핀 실험입니다.

**Q. DCORA는 왜 CORA보다 느슨한 tolerance가 필요한가요?**
Optimizer가 first-order이기 때문입니다. Certificate 행렬은 X\*에서의 Lagrange multiplier로 만드는데, 이 값의 정확도는 X\*가 critical point로서 얼마나 정확한지에 달려 있습니다. RBCD는 trust-region 방법보다 gradient가 더 많이 남은 상태에서 멈추므로, 순전히 부정확함 때문에 S에 작은 음의 eigenvalue가 생기고 ε이 이를 흡수해야 합니다. 논문 스스로 내놓은 설명입니다.

**Q. Relaxation이 tight하지 않으면 어떻게 되나요?**
그래도 알고리즘은 rounding한 추정 T와 하한 f\*_SDP를 돌려줍니다. T의 비용을 계산해 하한과 비교하면, 그 차이가 T가 최적에서 벗어난 정도의 상한입니다. 따라서 tight하지 않아도 품질 척도는 얻습니다. 최적성 증명만 없을 뿐입니다. 논문은 실제 데이터에서 그런 사례를 보여 주지 않습니다.

**Q. 직접 돌려 보려면 무엇이 필요한가요?**
공개된 코드, precision이 붙은 relative pose 측정, 양 끝점을 아는 range 측정, 그리고 pose를 agent에 배정한 정보가 필요합니다. 입력이 batch 문제이므로 프레임마다 도는 추정기보다는 오프라인 지도 작성이나 주기적으로 도는 back-end에 맞습니다. 실행 시간에 대해서는 논문에서 얻을 정보가 없습니다.

## 실전 관점

**주차 스택에서의 위치.** 이 논문은 back-end이고, 그중에서도 다중 로봇용입니다. 차 한 대라면 중앙집중식인 원조 CORA가 더 직접적으로 해당합니다. DCORA는 여러 차량(또는 차량과 인프라 노드)이 주차장 지도 하나를 함께 만들 때 의미가 있습니다. 측정 종류는 GNSS가 없는 주차장과 잘 맞습니다. 바퀴, 카메라, AVM 기반 odometry에서 나온 relative pose는 precision과 함께 pose edge로 들어가고, 기둥에 붙인 UWB anchor는 이 논문의 "range edge가 달린 landmark" 그대로입니다. 자연스러운 쓰임새는 오프라인이나 저주기 실행입니다. 여러 세션으로 주차장 지도를 만들 때, 인증은 "optimizer가 지도를 잘못 접힌 형태로 수렴시키지 않았는가"라는 질문에 답해 줍니다.

**실제 차에서 문제가 될 부분.**

- **Non-line-of-sight range.** 기둥과 주차된 차가 가득한 주차장에서는 직선 경로가 막혀 UWB range가 실제보다 길게 나오는 일이 잦습니다. 이 논문의 비용에는 robust kernel이 없으므로 그런 range가 인증된 해를 휘게 만듭니다.
- **실시간 사용.** 실행 시간 수치가 없고, 합성 실험에서 RBCD는 수백에서 수천 iteration이 필요하며, 문제를 batch 하나로 풉니다.
- **동기화와 통신.** Agent가 동기화되어 있다고 가정하고, 통신량은 측정하지 않았습니다.
- **Vision 기반 loop closure.** Range의 data association은 주어지지만, 같은 그래프에 들어가는 relative pose loop closure는 그렇지 않습니다. 반복되는 기둥과 주차선은 잘못된 loop closure를 만들고, 잘못된 loop closure가 든 그래프의 전역 최적해는 여전히 틀린 지도입니다.

**일주일 안에 해 볼 실험.** 주차장 주행 기록 하나와 그 odometry를 가져와, 벽면 anchor 4–8개와 노이즈 0.1 m(논문의 ρ = 100 /m²)의 range를 시뮬레이션해 batch 문제를 만듭니다. 공개된 DCORA/CORA 코드와 Levenberg–Marquardt solver를 일부러 나쁜 초기값(anchor를 통로 반대편에 둠)에서 돌립니다. Local solver가 반대편 해로 끝나는 빈도와, 인증이 그런 경우를 모두 잡아내는지를 셉니다. 그다음 non-line-of-sight를 흉내 내어 range의 10%에 양의 bias를 더하고, ATE와 인증에 필요한 tolerance가 어떻게 변하는지 봅니다.

**논문 아이디어.** 빈자리가 두 군데 보입니다. 첫째는 non-line-of-sight 오차에 강건한 range 비용을 갖춘 certifiable RA-SLAM을 주차장에서 평가하는 것입니다. 이 논문의 future work에는 "다양한 노이즈 수준"은 있지만 outlier는 없습니다. 둘째는 인증을 실행 중 모니터로 쓰는 것입니다. 인증이 실패하거나 느슨할 때(큰 ε, f\*_SDP와 rounding한 비용 사이의 큰 차이) "이번 지도 갱신은 믿지 말라"는 신호로 삼을 수 있습니다. Robust SLAM과 안전한 planning을 잇는 고리인데, 이 논문은 다루지 않습니다.

## 용어 정리

- **RA-SLAM (range-aided SLAM)**: relative pose에 더해 점 대 점 거리 측정을 쓰는 SLAM.
- **Certifiably correct 알고리즘**: 제한적이지만 실용적으로 의미 있는 범위의 문제에서, 해와 함께 전역 최적성 증명을 돌려주는 알고리즘.
- **SDP relaxation**: rank 제약을 버려 얻는, positive semidefinite 행렬에 대한 convex 문제. 최적값이 원래 문제의 하한이 됩니다.
- **Burer–Monteiro 방법**: SDP를 전체 행렬 Z 대신 Z = X^T X를 만족하는 얇은 인수 X로 푸는 방법.
- **Stiefel manifold St(p, d)**: 열이 orthonormal한 p × d 행렬의 집합. 더 높은 차원에 놓인 rotation frame입니다.
- **Riemannian Staircase**: rank p에서 최적화하고 인증을 검사한 뒤, 실패하면 eigenvector를 하강 방향으로 삼아 rank p + 1로 올라가는 절차.
- **RBCD (Riemannian block coordinate descent)**: 다른 블록은 고정한 채 agent들이 번갈아 자기 블록을 manifold 위에서 개선하는 방법.
- **Dual certificate 행렬 S**: Q에 Lagrange multiplier로 가중한 제약을 더한 행렬. 최소 eigenvalue가 0 이상이면 해가 SDP의 전역 최적입니다.
- **Public / private state**: 측정을 통해 다른 agent의 상태와 연결된 상태(공유) / 그 밖의 상태(로봇 안에만 보관).
