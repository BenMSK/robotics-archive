> **TL;DR** Covariance (공분산) 타원은 pose가 "아마" 어디쯤 있는지를 알려 줍니다. 이 논문은 3D-3D landmark SLAM에서 실제 pose와 landmark를 반드시 포함한다고 증명할 수 있는 polytope (다면체, 평평한 면으로 둘러싸인 도형)를 계산합니다. 조건은 점마다 주어진 측정 오차 범위가 지켜지는 것이고, 이 범위는 conformal prediction이 데이터로부터 원하는 확률에 맞춰 정합니다. 시뮬레이션에서 ground truth pose와 landmark는 모두 집합 안에 있었고, 99% Gaussian baseline은 pose 20개 중 9개를 놓쳤습니다. 느리고(MATLAB에서 frame당 수 초) loop closure (루프 폐합)가 없으면 집합이 빠르게 커지지만, 보장이 있는 집합을 pose 하나에서 SLAM 파이프라인 전체로 넓혔습니다.

| 한눈에 보기 | |
|---|---|
| **과제** | SLAM 주행의 모든 pose와 모든 landmark에 대해, 참값을 "아마" 포함하는 covariance가 아니라 반드시 포함한다고 증명된 영역을 구합니다 |
| **입력 → 출력** | Frame마다 대응된 3D 점(stereo, RGB-D, LiDAR) + ground truth가 있는 calibration 데이터 → pose마다 polytope 하나(R과 t의 숫자 12개에 대한 것), landmark마다 polytope 하나 |
| **핵심 아이디어** | 측정한 점마다 conformal prediction으로 범위를 정하고, 그 범위를 세 가지 집합 연산(forward UQ, backward UQ, pose compound)으로 전파합니다. 각 연산은 입력이 참값을 포함하면 출력도 참값을 포함합니다 |
| **실험 환경** | 연산별 무작위 trial, 원형 trajectory의 합성 SLAM, loop closure 없는 렌더링 실내 데이터셋(Replica) 하나 |
| **대표 결과** | Ground truth pose와 landmark가 전부 집합 안에 있었습니다. 99% Gaussian baseline은 pose 20개 중 9개, 지도 점 120개 중 26개를 놓쳤습니다 |
| **코드** | 공개(MATLAB 연구용 prototype): github.com/LIAS-CUHKSZ/Polytopic-SLAM-Uncertainty-Quantification |

## 왜 이 논문인가

마지막 주차 기동을 시작하기 전에 planner가 localization (위치 추정)에 묻고 싶은 것은 하나입니다. 차가 SLAM이 말하는 위치에서 정말로, 예컨대 10 cm와 1° 안에 있는가 하는 것입니다. 일반적인 SLAM은 최적해에서의 Hessian으로 구한 covariance로 답합니다. 이 값은 근사이고 실제보다 자신만만한 경우가 많으며, 참값이 타원 안에 있다는 증명은 어디에도 없습니다.

이 논문은 다른 종류의 답을 줍니다. 증명이 붙은 영역입니다. 측정한 점 하나하나가 주어진 범위 안에 있다면 실제 pose는 그 영역 안에 있습니다.

로보틱스에서 점점 많이 쓰이는 두 도구, set-membership estimation과 conformal prediction을 처음 접하기에도 좋은 논문입니다. 이 글을 다 읽으면 측정한 점의 범위가 어떻게 pose의 범위가 되는지, 왜 SDP가 등장하는지, 보장이 어디서 멈추는지를 설명할 수 있을 것입니다.

## 먼저 알아둘 것

- **Covariance는 왜 보장이 아닌가.** Localization이 x = 10.00 m, 표준편차 σ = 0.05 m라고 보고했다고 합시다. 종 모양 분포를 뜻하는 값이고, x는 약 99.7%의 확률로 [9.85, 10.15](±3σ) 안에 있어야 합니다. 3D에서는 같은 개념이 타원체가 됩니다. SLAM에서 σ는 보통 추정값에서의 Hessian(또는 Fisher information)의 역행렬에서 나오는데, 오차가 Gaussian이라고 가정한 값이고 참값을 포함한다는 형식적인 보장이 없습니다.
- **Set-membership estimation (SME).** 측정 오차가 어떤 범위를 넘지 않는다는 것만 가정하고, 측정과 모순되지 않는 상태를 모두 모은 집합을 계산합니다. x를 두 번 측정해 10.10 ± 0.20과 9.95 ± 0.20을 얻었다면 각각 [9.90, 10.30]과 [9.75, 10.15]입니다. 참값은 두 구간에 모두 들어 있어야 하므로 [9.90, 10.15] 안에 있습니다. 분포를 가정할 필요가 없고, 범위가 맞다면 결과는 확실합니다.
- **Conformal prediction (CP).** 그런 범위를 데이터에서 얻는 절차입니다. Ground truth가 있는 보정용(calibration) 오차 L개를 모아 크기순으로 정렬하고, ⌈(1−δ)(L+1)⌉번째로 작은 값을 범위로 삼습니다. L = 99, δ = 0.1이면 90번째로 작은 값입니다. Calibration 데이터와 test 데이터가 **exchangeable**하면, 다시 말해 대략 같은 과정에서 만들어진 데이터라면, 다음 오차가 이 범위보다 작을 확률이 1−δ 이상입니다. Gaussian 가정은 쓰지 않습니다.
- **Polytope.** Ax ≤ b를 만족하는 점 x의 집합입니다. 세공한 보석처럼 평평한 면으로 잘라 낸 영역이라고 보면 됩니다. A의 각 행은 면 하나의 방향(바깥을 향하는 단위 벡터)이고, b의 대응하는 원소는 그 면이 얼마나 바깥에 놓이는지를 나타냅니다. 가장 단순한 예는 면이 6개인 box입니다. Polytope는 선형 변환, 합, 교집합, projection을 해도 다시 polytope가 됩니다.
- **Rigid transformation으로서의 pose.** Pose T = (R, t)는 로봇 좌표계의 점 p를 world 좌표계로 옮깁니다. q = R·p + t이고, R은 3×3 rotation 행렬, t는 translation입니다. 두 pose는 곱으로 이어집니다(T₃ = T₁·T₂). 두 rotation 사이의 "거리"는 한쪽을 다른 쪽으로 돌리는 rotation의 각도입니다.
- **SDP relaxation은 안전한 쪽으로 넉넉하게 잡습니다.** 이 논문에 나오는 최대화 문제 일부는 non-convex입니다. Semidefinite program (SDP) relaxation은 더 풀기 쉬운 convex 문제이고, 그 답은 진짜 최댓값보다 작아지지 않습니다. 바깥 경계를 구할 때는 이것이 안전한 방향입니다. 면을 조금 더 바깥에 놓더라도 참값은 여전히 안에 있기 때문입니다.

## 문제

범위가 있는 측정과 모순되지 않는 pose의 정확한 집합은 식으로 쓰기는 쉽지만 계산하기는 어렵습니다. Rotation 때문에 non-convex가 되기 때문입니다. 논문의 표기로는 "모든 residual yᵢ − f(T, xᵢ)가 허용된 집합 안에 있는 모든 T"입니다(식 1). 보장을 주는 기존 방법은 pose 하나만 다룹니다. 그런데 SLAM에서는 모든 것이 사슬처럼 이어집니다. 점이 pose를 정하고, 그 pose가 새 landmark의 위치를 정하고, 그 landmark가 다음 pose를 정하며, pose는 trajectory를 따라 계속 곱해집니다.

| 접근 | 동작 방식 | 한계 |
|---|---|---|
| Probabilistic UQ (Hessian이나 Fisher information으로 구한 covariance) | Gaussian noise 모델, 추정값 주위의 타원체 | Noise가 Gaussian이 아닌 경우가 많고, 불확실성을 과소평가하며, 참값을 포함한다는 보장이 없습니다 |
| Interval 기반 set-membership SLAM | 모든 양의 범위를 구간(box)으로 잡습니다 | 보장은 있지만 box로는 rotation 오차와 translation 오차가 서로 어떻게 얽히는지 표현하지 못합니다(우리의 해석. 논문은 많은 연구가 interval을 선호한다는 점만 언급합니다) |
| CP + pose 집합, inner approximation (CLOSURE) | 실제 pose 집합 안쪽의 영역을 sampling으로 구합니다 | 실제 집합의 일부를 놓칠 수 있고, pose 추정만 다룹니다 |
| CP + pose 집합, outer approximation (GRCC) | Translation에 ball 하나, rotation에 별도의 ball 하나 | 보장은 있지만 pose만 다루고, rotation과 translation의 범위를 따로 잡습니다 |

## 핵심 아이디어

모든 불확실성 집합을 polytope로 표현하고, polytope에 대한 세 가지 연산으로 SLAM을 구성합니다. 각 연산은 **입력 집합이 참값을 포함하면 출력 집합도 참값을 포함하도록** 설계됩니다. 이 연산들을 이어 붙이면 보장이 파이프라인 끝까지 유지됩니다.

1. **Forward UQ (mapping).** Pose 집합 + local 점 집합 → world 점 집합.
2. **Backward UQ (pose tracking).** Local 점 집합 + world 점 집합 → pose 집합.
3. **Pose compound.** Pose 집합 두 개 → 두 pose를 곱한 결과의 집합.

Pose는 R의 원소 9개와 t의 원소 3개, 모두 12개의 숫자로 쓰고, 이 12개 숫자에 대한 polytope 하나로 pose의 범위를 잡습니다. 이렇게 하면 rotation 오차와 translation 오차가 서로 얽힌 관계가 유지됩니다. 각각에 ball을 하나씩 두면 둘을 독립인 것처럼 다루게 됩니다.

**비유.** 기계 도면에서는 부품마다 50 ± 0.1 mm 같은 공차를 줍니다. 부품을 쌓으면 조립품의 최악 공차를 부품 공차로부터 계산할 수 있고, 각 부품이 자기 공차를 지키는 한 그 값은 보장됩니다. 이 논문은 SLAM에서 공차 누적 계산을 하는 셈입니다. 약점도 작업장에서와 같습니다. 최악의 경우를 계속 쌓으면 공차가 금방 커집니다.

| | Hessian으로 구한 covariance | 이 논문 |
|---|---|---|
| 가정 | Gaussian noise | 점마다 오차가 범위 안에 있음 |
| 모양 | 타원체 | Polytope |
| 의미 | "아마 안에 있다" (근사) | "점의 범위가 지켜지면 안에 있다" |
| 비용 | 거의 없음 | Frame마다 SDP 여러 개 |

이 framework는 점의 범위를 어디서 가져오는지에 대해 모듈식입니다. CP로 범위를 정하면 범위가 1−δ의 확률로 성립하고 결과도 마찬가지입니다. 센서 사양에서 나온 확정적인 범위가 있다면 그것을 넣으면 되고, 그때 결과는 확정적입니다. 세 연산은 범위의 출처를 신경 쓰지 않습니다.

## 작동 방식

```flow
1. Local 점의 범위 정하기 | Conformal prediction이 calibration 오차로부터 coverage 1−δ인 타원체를 만들고, 이를 polytope로 감쌉니다.
2. Landmark 등록: forward UQ | Pose 집합 + local 점 집합 → world 점 집합. 면 방향마다 SDP를 풀어 world 점이 어디까지 닿을 수 있는지 구합니다.
3. Pose 추적: backward UQ | 대응된 점들이 pose의 숫자 12개에 대한 선형 제약을 줍니다. 두 frame 사이(relative)에서도, 지도에 대해서도(global) 쓸 수 있습니다.
4. Pose 잇기: pose compound | Relative framework에서만 씁니다. 새 global pose 집합은 직전 pose 집합과 relative pose 집합의 곱입니다.
5. Frame마다 반복 | 3단계(와 4단계)로 위치를 구하고, 새로 보인 landmark를 2단계로 지도에 등록합니다.
6. Loop closure에서 smoothing | Forward UQ와 backward UQ를 최대 세 번 번갈아 수행합니다. 집합은 줄어들기만 합니다.
```

![Figure 1. 파이프라인. 왼쪽 아래: local 점과 그 집합(초록). 보라색 점선 경로: backward UQ로 relative pose를 추적한 뒤 pose compound를 거칩니다. 주황색 점선 경로: 지도에 대해 backward UQ를 수행하는 global pose tracking. 가운데: trajectory를 따라 놓인 pose 집합(파랑)과 지도 점 집합(초록). 오른쪽: loop closure가 생기면 pose와 지도 점을 함께 다듬습니다. (논문 그림)](fig1.jpg)

Figure 1에서 점선 경로 두 개가 새 frame의 위치를 구하는 두 가지 방법입니다. 나머지(위쪽의 mapping, 오른쪽의 smoothing)는 공통입니다.

아래에서 쓰는 표기입니다. Pose T를 x(T) = (R의 원소 9개, 그다음 t의 원소 3개)라는 숫자 12개짜리 벡터로 폅니다. Pose 집합은 {T : H·x(T) ≤ d}로 쓰고, 이 12개 숫자에 대한 polytope와 "R은 rotation이다"라는 조건의 교집합입니다.

### 1단계: Local 점의 범위 정하기

**입력**은 로봇 좌표계에서 측정한 3D 점 p̂과 calibration 데이터입니다. **출력**은 1−δ 이상의 확률로 실제 점을 포함하는 polytope입니다. **이유**는 이후의 모든 단계가 범위가 정해진 입력 집합을 필요로 하고, 파이프라인에서 데이터를 보는 곳은 여기뿐이기 때문입니다.

CP 규칙(식 2)은 한 줄입니다.

```
C = calibration score 중 p번째로 작은 값,   p = ⌈(1 − δ)(L + 1)⌉
Prob( 다음 score ≤ C ) ≥ 1 − δ
```

L은 calibration 표본의 수이고, score는 참값을 아는 표본 하나에 대해 "측정이 얼마나 틀렸는가"를 나타내는 값입니다. 작은 예를 들면, score가 L = 19개이고 δ = 0.1이면 p = ⌈0.9·20⌉ = 18이므로 C는 19개 중 18번째로 작은 값입니다. Replica에서 쓴 δ = 0.01이라면 calibration 표본이 적어도 99개 있어야 합니다. 그보다 적으면 p가 L을 넘어서 범위가 무한대가 됩니다.

논문은 stereo camera의 score를 자세히 유도합니다. Calibration 표본 하나는 매칭된 feature 한 쌍(왼쪽과 오른쪽 영상)과 실제 3D 점으로 이루어집니다. 점을 triangulation으로 구하고, triangulation한 점을 영상 좌표 네 개로 미분한 Jacobian J로 scaled covariance Σ = J·Jᵀ를 계산합니다. Score는 이 covariance를 기준으로 잰 오차입니다(식 36).

```
s = ‖ p̂ − p_true ‖_Σ
```

말로 하면, 점 자신의 예상 퍼짐을 단위로 잰 오차입니다. 스케일을 맞추는 이유는 triangulation한 점의 오차가 depth에 크게 좌우되기 때문입니다. 먼 점은 가까운 점보다 noise가 훨씬 큽니다. 예상 퍼짐으로 나누면 score끼리 비교할 수 있게 되고, exchangeability가 성립하려면 그래야 합니다(논문의 Remark 1).

그러면 CP에 따라 새 점은 1−δ 이상의 확률로 타원체 ‖p̂ − p‖_Σ ≤ C 안에 있습니다. 이 타원체를 면 방향 a₁ … a_M이 미리 정해진 polytope 중 가장 작은 것으로 감쌉니다. 방향 a_m의 면은 다음 위치에 놓입니다.

```
b_m = a_mᵀ·p̂  +  C·√( a_mᵀ·Σ·a_m )
```

말로 하면, 측정한 점에서 출발해 그 방향의 표준편차의 C배만큼 바깥으로 나간 곳입니다. 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. C = 3이고, 시선 방향의 퍼짐이 0.10 m, 옆 방향이 0.01 m라면 면은 depth 방향으로 0.30 m, 옆으로 0.03 m 떨어진 곳에 놓입니다. 이 polytope는 카메라에서 멀어지는 쪽으로 길쭉한 얇은 판 모양이고, 실제 stereo 오차도 그렇게 생겼습니다.

LiDAR나 RGB-D로 직접 측정한 점에 대해서는 CLOSURE 논문이 CP로 타원체를 유도해 두었고, 같은 방식으로 감싸면 polytope가 됩니다.

### 2단계: Landmark 등록, forward UQ

**입력**은 pose 집합 {T : H·x(T) ≤ d}와 local 점 polytope {p : A₁p ≤ b₁}입니다. **출력**은 가능한 모든 world 점 q = R·p + t를 포함하는 polytope입니다. **이유**는 landmark가 이 방법으로 지도에 들어가야, 그 landmark를 본 pose의 불확실성까지 포함한 정직한 범위를 갖기 때문입니다.

World 점의 정확한 집합(식 8)은 표현하기 어렵습니다. 곱 R·p는 bilinear(미지수 × 미지수)이고, "R은 rotation이다"는 non-convex 제약입니다. 그래서 논문은 출력 polytope의 면 방향 a₁ … a_M을 미리 정해 두고, 방향마다 "**q가 어디까지 닿을 수 있는가**"를 묻습니다(식 9).

```
b_m = T와 p에 대한 최댓값   a_mᵀ·(R·p + t)
      제약                   H·x(T) ≤ d,   A₁·p ≤ b₁,   T는 rigid transformation
```

두 가지 요령으로 이 문제를 풀 수 있게 만듭니다.

**요령 1: 점 집합의 꼭짓점만 보면 됩니다(Lemma 2).** Pose를 고정하면 목적 함수는 p에 대해 선형이고, polytope 위의 선형 함수는 꼭짓점에서 최대가 됩니다. 그래서 p는 local 점 polytope의 꼭짓점 N개(box라면 8개)만 확인하면 됩니다.

**요령 2: rotation 제약을 SDP로 relaxation합니다(식 11).** p를 꼭짓점 하나에 고정하면 목적 함수는 pose의 숫자 12개에 대해 선형입니다. 이 숫자들을 원소가 13개인 벡터 y = (x(T), 1)에 넣고 13×13 행렬 X = y·yᵀ를 둡니다. 그러면 모든 것을 X로 쓸 수 있습니다.

- 목적 함수 a_mᵀ·(R·v + t)는 X의 선형 함수입니다.
- "R의 열은 길이가 1이고 서로 수직이다"는 X에 대한 선형 등식 6개입니다.
- H·x(T) ≤ d의 각 행은 X에 대한 선형 부등식 하나입니다.

남은 non-convex 조건은 "어떤 y에 대해 X = y·yᵀ"라는 것 하나입니다. Relaxation은 이를 "X는 positive semidefinite이고 오른쪽 아래 원소가 1"로 바꿉니다. 그러면 MOSEK 같은 기성 solver로 풀 수 있는 convex 문제가 됩니다. Relaxation한 문제는 원래 문제보다 허용하는 것이 많으므로, 그 최댓값 b̂_m은 진짜 b_m보다 작지 않습니다. 따라서 다음이 성립합니다(Theorem 1).

```
실제 world 점 집합  ⊆  P(A₂, b₂)  ⊆  P(A₂, b̂₂)
```

첫 번째 포함 관계는 polytope를 진짜 최댓값으로 만들었기 때문에 성립하고, 두 번째는 모든 면이 안쪽이 아니라 바깥쪽으로만 움직였기 때문에 성립합니다. Relaxation을 거쳐도 보장은 살아남고, 잃는 것은 tightness뿐입니다. 논문은 자동으로 생성한 중복 제약을 더해 relaxation을 더 tight하게 만들 수 있다고 덧붙입니다.

비용은 landmark 하나당 면 방향 하나, 꼭짓점 하나마다 SDP 하나, 즉 SDP N·M개입니다. Forward UQ가 느린 단계인 이유입니다.

![Figure 3. 무작위 trial 두 개에서 forward UQ를 확인한 결과. 검은 점: world 점의 실제 집합에서 뽑은 표본 1,000개. 파랑: 계산한 polytope. 점이 모두 안에 있고 면 근처에는 빈 여유가 있습니다. Polytope가 정확한 집합이 아니라 바깥 경계이기 때문입니다. (논문 그림)](fig2.jpg)

Figure 3에서 점 구름과 파란 면 사이의 틈을 보세요. 그 틈이 면 방향을 미리 고정하고 relaxation을 쓴 대가입니다. 바깥으로 나간 점이 하나도 없다는 것이 중요한 성질입니다.

### 3단계: Pose 추적, backward UQ

**입력**은 대응된 점마다의 local polytope S와 world polytope Q = {q : A₂q ≤ b₂}입니다. **출력**은 S의 어떤 점을 Q 안으로 보낼 수 있는 pose를 모두 포함하는 pose polytope입니다. **이유**는 이것이 localization이기 때문입니다. SDP가 필요 없어서 가장 싼 단계이기도 합니다.

여기서도 어려운 점은 p가 불확실한 상태에서의 곱 R·p입니다. 논문의 요령은 local 점의 불확실성을 없애는 것입니다(Theorem 2). S 안에서 대표점 s 하나를 고릅니다. **Chebyshev center**, 즉 S를 감싸는 가장 작은 ball의 중심이고, 그 반지름을 r이라고 합시다. 실제 local 점이 p라면 다음이 성립합니다.

```
R·s + t  =  (R·p + t)  +  R·(s − p)
```

첫째 항은 실제 world 점이므로 Q 안에 있습니다. 둘째 항은 길이가 r 이하인 벡터입니다. Rotation은 길이를 바꾸지 않고, s는 S의 모든 점에서 r 이내에 있기 때문입니다. 따라서 R·s + t는 Q를 모든 방향으로 r만큼 키운 집합 안에 있습니다. Polytope는 키우기 쉽습니다. 모든 면을 r만큼 바깥으로 밀면 됩니다(Lemma 3). 그러면 world polytope의 면 m마다 다음을 얻습니다.

```
a_mᵀ·(R·s + t)  ≤  b_m + r
```

이제 s는 알려진 상수이므로 좌변은 pose의 숫자 12개에 대해 선형입니다. 모든 면과 모든 대응점에 대해 이 행을 쌓으면 pose 집합이 됩니다(식 18).

```
{ T :  H·x(T) ≤ d },     H = [ A₂·(sᵀ ⊗ I₃),  A₂ ],     d = b₂ + r·1
```

말로 하면 "pose가 local 집합의 중심을 어디로 보내든, 그 위치는 조금 부풀린 world 집합 안에 있어야 한다"입니다. 기호 ⊗는 R·s를 R의 원소 9개에 행렬을 곱한 꼴로 쓰도록 s의 원소를 배열하는 역할만 합니다.

r의 크기를 숫자로 느껴 봅시다. Local 집합이 한 변 0.2 m인 box라면 Chebyshev center는 box의 중심이고 r은 대각선의 절반인 0.1·√3 ≈ 0.17 m입니다. 이 대응점 때문에 world polytope의 모든 면이 17 cm씩 바깥으로 밀립니다. 부풀리는 데 box보다 큰 감싸는 ball을 쓰므로, 이것이 보수성의 한 원인입니다.

논문에는 사실 두 가지가 더 있습니다. Theorem 3은 이 집합이 그 형태(그 면 방향)로 쓸 수 있으면서 유효한 pose를 모두 포함하는 집합 가운데 가장 작다는 것을 증명합니다. 형태를 고른 것 말고는 낭비가 없다는 뜻입니다. 또 Chebyshev center를 구하지 않는 더 싼 변형도 있습니다. S 안의 아무 점이나 s로 고르고, 반지름 대신 S의 지름만큼 부풀리는 것인데 더 느슨합니다. Backward UQ는 평균 3.6 ms가 걸립니다.

대응점이 많을수록 H의 행이 늘어나고, 행 하나하나는 집합을 줄이기만 합니다. "Landmark가 많을수록 localization이 좋아진다"를 set-membership으로 표현한 것입니다.

### 4단계: Pose 잇기, pose compound

**입력**은 T₁(직전 global pose)과 T₂(새 frame까지의 relative pose)의 pose 집합 두 개입니다. **출력**은 가능한 모든 곱 T₃ = T₁·T₂를 포함하는 집합입니다. **이유**는 relative framework가 frame k의 위치를 T_k = T_(k−1)·T_rel로 구하기 때문입니다. Pose polytope 두 개의 곱은 polytope가 아니므로 다시 바깥에서 감싸야 합니다.

**Direct 방법.** T₃의 숫자 12개에 대한 polytope의 면 방향을 정해 두고, 방향마다 T₁과 T₂에 대해 최대화합니다(식 23). 곱 T₁·T₂는 bilinear이므로 2단계와 같은 relaxation을 쓰는데, 이번에는 y = (x(T₁), x(T₂), 1)이 원소 25개, 행렬은 25×25입니다(식 24). Rotation 등식은 12개(pose마다 6개)이고, 두 입력 집합의 부등식이 더해집니다. 12차원 polytope에는 면이 많이 필요하므로 SDP도 많아서 평균 12 s가 걸립니다.

**Indirect 방법.** Pose 집합을 translation polytope와 rotation 집합으로 나누고, rotation을 **geodesic ball**로 감쌉니다. 중심 rotation R̄에서 각도 θ′ 이내에 있는 모든 rotation의 집합입니다. 중심은 rotation polytope의 Chebyshev center를 유효한 rotation으로 projection해서 얻습니다. 반지름 θ′는 R̄와 집합 안의 rotation 사이의 가장 큰 각도이고, 10×10 크기의 작은 SDP로 그 상한을 구합니다(Proposition 1). (논문에는 이 SDP가 최대화로 인쇄되어 있지만, 증명은 가장 큰 각도에 해당하는 trace(R·R̄ᵀ)의 최솟값을 씁니다. 그래서 "max"는 오타로 읽습니다.)

Geodesic ball을 쓰면 rotation을 잇는 계산이 정확하고 간단합니다(Lemma 5).

```
R̄₃ = R̄₁·R̄₂          θ′₃ = θ′₁ + θ′₂
```

말로 하면 중심끼리 곱하고 각도끼리 더합니다. Translation은 t₃ = R₁·t₂ + t₁입니다. R₁·t₂ 항은 "polytope 안의 벡터를 불확실한 rotation으로 돌린 것"입니다. 면 방향 a_m으로 이 항이 닿는 거리는 closed form으로 나옵니다(식 35). t₂ polytope의 꼭짓점 v마다 다음과 같습니다.

```
닿는 거리 = ‖v‖                          a_m과 v 사이 각도가 θ′₁ 이하일 때
닿는 거리 = ‖v‖·cos( 각도 − θ′₁ )         그 밖의 경우
```

![Figure 2. 돌린 벡터가 닿는 거리의 closed form. 검정: 면 방향 a_m. 파랑: 꼭짓점 v. 회색 부채꼴: 각도 θ′₁ 이내에서 a_m을 돌릴 수 있는 모든 방향. 왼쪽: v가 부채꼴 안에 있으므로 a_m을 v 쪽으로 정확히 돌릴 수 있고, 닿는 거리는 v의 길이 전체입니다. 오른쪽: v가 부채꼴 밖에 있으므로 a_m을 부채꼴 끝(빨강)까지 돌리는 것이 최선입니다. (논문 그림)](fig7.jpg)

숫자 예시(우리가 만든 것)를 봅시다. 길이 2 m인 꼭짓점 v가 면 방향에서 30° 떨어져 있습니다. Rotation 불확실성이 없으면 닿는 거리는 2·cos 30° = 1.73 m입니다. θ′₁ = 10°이면 2·cos 20° = 1.88 m입니다. Rotation 불확실성 10°가 이 면을 15 cm 바깥으로 밀어낸 것입니다. T₃의 translation 집합은 이렇게 돌린 polytope에 t₁ polytope를 더한 것(Minkowski sum)입니다.

| 방법 | 방식 | 장단점 |
|---|---|---|
| Direct | 12차원 출력 polytope의 면마다 25×25 행렬에 대한 SDP를 하나씩 풉니다 | Pose 전체 집합이 더 tight합니다. 평균 12 s |
| Indirect | Rotation은 geodesic ball(각도가 더해짐), translation의 면은 closed form | 0.5 s. 더 느슨하고 trajectory를 따라 더 빨리 커집니다 |

### 5단계: Frame마다 반복

전체 반복 과정(논문의 Algorithm 5)은 다음과 같습니다.

| 단계 | 하는 일 |
|---|---|
| Frame 1 | Pose를 identity로 정확히 고정합니다(한 점으로 줄어든 polytope). CP로 local 점의 범위를 정하고, forward UQ로 지도에 넣습니다 |
| 새 frame마다, relative framework | 직전 frame과 feature를 매칭합니다. CP로 양쪽 점의 범위를 정합니다. Backward UQ로 relative pose 집합을 구하고, pose compound(direct 또는 indirect)로 global pose 집합을 구합니다 |
| 새 frame마다, global framework | 이 frame의 점을 이미 지도에 있는 landmark와 매칭합니다. 지도 집합에 대한 backward UQ로 global pose 집합을 바로 구합니다. Compound는 없습니다 |
| Mapping | 새 pose 집합을 써서 새로 관측한 점을 forward UQ로 등록합니다 |

두 framework의 차이가 결과에서 중요합니다. Relative framework에서는 pose마다 앞선 사슬의 불확실성을 모두 물려받습니다. Global framework에서는 pose가 landmark에 직접 묶이고, 그 landmark 중 일부가 pose 집합이 아직 작던 초반에 등록되었다면 새 pose를 단단히 잡아 줍니다.

### 6단계: Loop closure에서 smoothing

Loop가 감지되면 loop 안의 pose와 지도 점에 대해 두 가지 갱신을 번갈아 수행합니다. Forward UQ는 지도 점마다 그 점을 본 모든 frame을 써서 집합을 다듬고, backward UQ는 pose마다 그 pose에서 보이는 모든 점을 써서 집합을 다듬습니다. 논문은 pose 집합과 지도 점 집합이 모두 단조롭게 줄어들기 때문에 반복이 수렴한다고 말합니다. 최대 세 번, 또는 개선이 무시할 만해지면 그 전에 멈춥니다.

부수 효과도 있습니다. 틀린 loop closure는 집합을 엉뚱한 곳으로 줄이거나 공집합으로 만들 수 있습니다. 공집합은 참값을 포함할 수 없으므로 그 loop closure를 기각하라는 신호가 됩니다. 논문은 틀린 loop closure가 공집합을 만들지 않고 집합을 잘못 줄이기만 할 수도 있으며, 그러면 아무 신호 없이 포함이 깨진다는 점도 분명히 적습니다.

## 예시로 따라가기

**1부. 1차원 SLAM.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 차가 직선 위를 달립니다. 1차원에서 polytope는 그냥 구간이고 rotation이 없어서 SDP도 필요 없지만, 세 연산은 똑같습니다. Local 측정의 오차 범위는 모두 ±0.1 m입니다.

| 단계 | 연산 | 입력 | 출력 집합 |
|---|---|---|---|
| Frame 1 | 시작 | Pose 고정 | x₁ = 0 (정확) |
| Landmark A 등록 | Forward UQ | A를 4.0 ± 0.1에서 관측 | A ∈ [3.9, 4.1] |
| Landmark C 등록 | Forward UQ | C를 6.0 ± 0.1에서 관측 | C ∈ [5.9, 6.1] |
| Frame 2, A 사용 | Backward UQ | A를 2.0 ± 0.1에서 관측 | x₂ ∈ [1.8, 2.2] |
| Frame 2, C 사용 | Backward UQ | C를 4.05 ± 0.1에서 관측 | x₂ ∈ [1.75, 2.15] |
| 합치기 | 교집합 | 둘 다 성립해야 함 | x₂ ∈ [1.8, 2.15] |
| 새 landmark B 등록 | Forward UQ | B를 3.0 ± 0.1에서 관측 | B ∈ [4.7, 5.25] |

3D에서도 그대로 통하는 교훈이 세 가지 있습니다. 첫째, backward 단계는 논문의 요령을 그대로 줄여 놓은 것입니다. Local 집합의 중심이 2.0이고 반지름이 0.1이므로, world 집합 [3.9, 4.1]을 [3.8, 4.2]로 부풀리고 x₂ + 2.0이 그 안에 있어야 한다고 둡니다. 둘째, landmark가 많을수록 pose 집합이 줄어듭니다. Landmark 하나하나가 제약을 더하기 때문입니다. 셋째, 사슬을 따라 내려갈수록 폭이 커집니다. A는 0.2 m, pose는 0.35 m, B는 0.55 m입니다. 만약 잘못된 매칭이 x₂ ∈ [3.0, 3.4]라고 주장한다면 교집합이 공집합이 됩니다. 틀린 loop closure는 바로 이런 식으로 드러납니다.

3D에서 더해지는 것은 rotation입니다. 1차원에서 forward 단계는 구간의 단순한 합입니다. 3D에서는 pose가 점을 돌릴 수도 있으므로, rotation 불확실성이 1°인 pose에서 5 m 떨어진 landmark를 보면 다른 모든 오차에 더해 옆 방향으로 약 9 cm(5 m × 0.017 rad, 우리의 계산)의 불확실성이 생깁니다. 이 lever arm 효과 때문에 먼 landmark는 집합이 커지고, SDP가 필요해집니다.

**2부. 논문의 Replica 실험.** Replica는 사진처럼 렌더링한 실내 공간 데이터셋입니다. 카메라 pose를 정하면 RGB 영상과 dense depth map을 주고, depth map을 역투영해서 point cloud를 만듭니다.

![Figure 9. Replica 결과. 왼쪽: direct pose compound를 쓴 relative framework. 하늘색 도형이 trajectory 집합, 초록 도형이 landmark 집합입니다. 오른쪽: global framework. 파랑이 trajectory 집합, 빨강이 landmark 집합입니다. 빨간 점선은 ground truth trajectory이고 집합들 안을 지나갑니다. 경로를 따라갈수록 집합이 커집니다. (논문 그림)](fig3.jpg)

| 단계 | 논문에서 한 일 |
|---|---|
| Calibration | 수백 frame짜리 무작위 trajectory 세 개. 연속한 frame 사이에서 ORB feature를 매칭합니다. 3D correspondence의 score는 ground truth relative pose를 넣었을 때의 residual ‖q − R·p − t‖입니다 |
| 범위 | δ = 0.01로 CP 적용 |
| Test | 같은 feature 파이프라인, frame 쌍마다 correspondence 15개를 무작위로 남김, loop closure 없음 |
| Relative framework | Frame 사이 backward UQ, direct compound, 지도에는 forward UQ |
| Global framework | 지도에 대한 backward UQ, 지도에는 forward UQ |
| 결과 | 두 framework 모두 trajectory 집합과 지도 집합이 ground truth를 포함하고, 둘 다 빠르게 커집니다 |

눈여겨볼 점이 하나 있습니다. Global framework는 relative framework보다 지도는 더 tight한데 translation 집합은 더 큽니다. 논문의 설명은 이렇습니다. Translation 집합은 projection일 뿐이고, 12차원 pose 집합 전체로 보면 global framework 쪽이 더 작습니다. Rotation과 translation의 얽힘을 유지하기 때문입니다. 두 집합에서 pose를 sampling해 보면 실제로 그렇다는 것이 확인됩니다.

![Figure 10, pose 9와 10. Pose 집합 전체를 눈으로 보는 방법입니다. 중심이 (0, 0, 1)이고 반지름이 0.02 m인 ball을 각 집합에서 sampling한 pose 1,000개로 옮겼습니다. 파랑이 relative framework, 주황이 global framework입니다. Figure 9에서는 global framework의 translation polytope가 더 커 보였지만, 파란 구름이 확실히 더 큽니다. (논문 그림)](fig10.jpg)

Figure 10의 작은 구 하나하나는 sampling한 pose 하나가 시험용 ball을 옮겨 놓은 위치입니다. Rotation이 느슨한 pose 집합은 translation 범위가 좁더라도 ball을 넓은 곳에 흩뿌리고, 파란 구름이 바로 그 모습입니다. 이 집합을 쓰려는 사람에게 주는 교훈은, pose 집합을 translation box만 보고 판단하지 말라는 것입니다.

또 하나 볼 점이 있습니다. 이 실험에서는 feature를 연속한 frame 사이에서만 매칭하므로, global framework가 예전의 tight한 landmark를 다시 쓸 수 없습니다. 논문은 이 경우 아래 Figure 7(d)의 ablation처럼 동작한다고 말합니다. Replica에서 두 framework 모두 집합이 빠르게 커지는 이유 중 하나가 이것이라고 우리는 해석합니다.

## 결과

**기본 연산 각각의 검증.** 연산마다 무작위 trial 여섯 번을 수행하고, 실제 집합에서 뽑은 표본 1,000개로 확인했습니다.

| 연산 | 실험 설정 | 포함 여부 |
|---|---|---|
| Forward UQ | 점에 크기 0.08–0.2 m의 box, pose에 box(rotation 원소 0.01–0.02, translation 0.05–0.1 m), 출력 면 사이 각도 45° | 모든 표본이 안에 있음 |
| Backward UQ | Local 점은 정확, world 점에는 반축 0.01–0.05 m의 타원체를 polytope로 감싸서 사용 | 모든 표본이 안에 있음(아래 표) |
| Pose compound | Forward UQ와 같은 방식으로 불확실성 생성, direct와 indirect | 두 방법 모두 모든 표본이 안에 있음 |

Backward UQ는 pose만 다루는 방법 두 가지와 비교했습니다. 아래 숫자는 실제 집합의 표본 중 추정한 집합 안에 들어간 비율입니다.

| 방법 | Trial 1–6 |
|---|---|
| CLOSURE (inner approximation) | 87.1, 59.6, 32.8, 71.3, 73.2, 10.4% |
| GRCC (outer approximation) | 여섯 번 모두 100% |
| **이 논문** | **여섯 번 모두 100%** |

CLOSURE는 hyperparameter를 조정하지 않고 기본 설정으로 돌렸습니다. 숫자가 낮고 들쭉날쭉한 것은 inner approximation이라면 원래 그렇습니다. 실제 집합 안쪽 영역을 그리는 방법이므로 실제 pose가 그 밖에 있을 수 있습니다.

포함 여부는 크기에 대해서는 아무것도 말해 주지 않으므로, 논문은 집합의 크기도 두 가지 방식으로 비교합니다.

![Figure 4. Backward UQ의 첫 trial을 translation(왼쪽 열)과 rotation(오른쪽 열)으로 projection한 것. 윗줄은 CLOSURE, 아랫줄은 GRCC와의 비교입니다. 파랑이 이 논문, 주황이 baseline입니다. Projection에서는 이 논문의 집합이 더 큽니다. 예외는 GRCC와 비교한 translation으로, 주황 ball이 파란 polytope 밖으로 삐져나옵니다. (논문 그림)](fig8.jpg)

![Figure 5의 첫째 열. Pose 집합 전체를 보여 주기 위해, 중심이 (1, 0, 0)이고 반지름이 0.01 m인 ball을 sampling한 pose 1,000개로 옮겨 그린 것입니다. 위: 이 논문(파랑)과 CLOSURE(주황)가 덮는 부피는 비슷합니다. 아래: 이 논문(파랑)이 GRCC(주황) 안쪽에 넉넉히 들어가 있어 더 tight합니다. (논문 그림)](fig5.jpg)

Figure 4와 5는 같은 trial인데 서로 어긋나 보입니다. Translation 집합과 rotation 집합으로 따로 projection하면(Figure 4) 이 방법이 느슨해 보입니다. Pose 집합 전체로 보면(Figure 5) CLOSURE와 비슷하고 GRCC보다 tight합니다. 논문의 설명은, projection하고 baseline 형식에 맞추려고 rotation polytope를 ball로 감싸는 과정에서 12차원 polytope가 유지하던 얽힘이 사라진다는 것입니다.

Pose compound에 대해 논문은(Figure 6과 8) direct 방법이 translation projection은 더 크지만 rotation 집합은 더 tight하고, sampling으로 보면 pose 집합 전체도 더 tight하다고 보고합니다.

**SLAM 시뮬레이션.** Landmark를 50 m × 50 m × 50 m 공간에 흩어 놓고, 로봇은 원형 trajectory를 따라 움직입니다. Field of view는 60° × 60°, depth 범위는 0.5–5 m입니다. 점의 범위는 box로 주고, 그 크기는 거리에 비례해 커집니다.

![Figure 7(a)–(b). 왼쪽, relative framework: direct compound의 pose 집합(자홍), indirect compound의 pose 집합(노랑), 지도 집합(초록)이 원을 따라 커집니다. 오른쪽, 같은 데이터에 대한 global framework: pose 집합(파랑)과 지도 집합(빨강)이 작게 유지됩니다. (논문 그림)](fig4.jpg)

![Figure 7(d). Global framework의 ablation. 보이는 landmark를 frame마다 전부 다시 등록하므로, 예전의 tight한 landmark 집합이 더 새롭고 느슨한 것으로 바뀝니다. Pose 집합(파랑)과 지도 집합(빨강)이 Figure 7(b)보다 눈에 띄게 크고, trajectory가 출발점으로 돌아오는 곳에서 가장 큽니다. (논문 그림)](fig9.jpg)

![Figure 7(c). Relative framework 결과에 loop closure smoothing을 적용한 뒤의 모습. 집합이 너무 작아서 논문은 확대한 그림 두 개(오른쪽 위)를 따로 넣어 보여 줍니다. (논문 그림)](fig6.jpg)

세 그림은 하나의 이야기로 읽으면 됩니다. 7(a)에서 노란 집합(indirect compound)이 자홍 집합(direct)보다 빨리 부풀어 오릅니다. 7(b)에서 global framework는 로봇이 초반에 등록한 landmark를 계속 다시 보기 때문에 모든 것을 작게 유지합니다. 7(d)는 바로 그 이점을 없앤 것이고, 집합이 커집니다. 7(c)는 loop closure가 무엇을 해 주는지 보여 줍니다.

**Gaussian baseline과의 비교** (SE(3) 제약 없는 linear-Gaussian 모델의 정확한 posterior, 99% 타원체, frame당 점 약 15개, global framework, frame 20까지)

| | 참값을 포함한 pose | 참값을 포함한 지도 점 |
|---|---|---|
| Gaussian baseline | 20개 중 11개 | 120개 중 94개 |
| 이 논문 | 20개 중 20개 | 120개 중 120개 |

**실행 시간** (MATLAB, RAM 32 GB, Intel Core Ultra 7 265, frame당 점 약 19개)

| 모듈 | 시간 |
|---|---|
| Backward UQ | 0.0036 s |
| Indirect pose compound | 0.5 s |
| Forward UQ | 9.3 s |
| Direct pose compound | 12 s |
| Loop closure smoothing | Frame당 29.55 s (20 frame에 591 s) |

이 숫자는 이렇게 읽으면 됩니다.

- **핵심은 참값을 포함하는가이고, 실험한 모든 경우에서 포함했습니다.** 시뮬레이션의 ground truth pose와 landmark는 전부 자기 집합 안에 있었습니다.
- **99% 타원체는 pose의 절반 가까이를 놓쳤습니다.** 20개 중 9개, 지도 점은 120개 중 26개입니다. Baseline의 집합은 대체로 더 작았는데, 논문이 경고하는 과신이 바로 이것입니다.
- **보장이 있다고 해서 꼭 집합이 거대한 것은 아닙니다.** Relative framework에서 frame당 점이 5개 정도뿐일 때, frame 30에서 baseline의 translation 타원체 부피는 3.12이고 polytope는 1.2입니다. Baseline이 rotation 제약을 무시하기 때문입니다.
- **얼마나 tight한지는 어떻게 보느냐에 따라 다릅니다.** Translation과 rotation 집합으로 따로 projection하면 CLOSURE보다 느슨하고, rotation에서는 GRCC보다도 느슨합니다. Pose 집합 전체로 보면 CLOSURE와 비슷하고 GRCC보다 tight합니다.
- **집합을 작게 유지하는 것은 예전 landmark의 재관측입니다.** Global framework가 relative framework보다 훨씬 tight한 이유는, 초반에 등록되어 범위가 좁은 landmark가 이후의 pose를 잡아 주기 때문입니다. Figure 7(d)의 ablation에서는 그런 효과가 없으니 집합이 훨씬 크게 자랍니다.
- **병목은 SDP입니다.** Backward UQ는 SDP가 필요 없어서 밀리초 단위로 끝납니다. Forward UQ와 direct compound는 SDP를 많이 풀어야 해서 초 단위가 걸립니다.

## 한계

- **Real-time이 아닙니다.** 저자들도 MATLAB 코드를 uncertainty-aware mapping 같은 offline 용도의 연구용 prototype이라고 말합니다.
- **Loop closure가 없으면 집합이 빨리 커집니다.** 저자들도 이를 인정하고, sliding-window bundle adjustment와 더 tight한 SDP를 future work로 꼽습니다. 집합이 얼마나 빨리 커지는지에 대한 이론도 아직 없습니다.
- **보장에는 조건이 붙습니다.** 모든 점의 범위가 지켜져야 성립합니다. CP는 점 하나하나에 대해 1−δ의 확률로 범위를 줍니다. 논문은 점별 coverage만 제시하고, 한 frame의 점 전체 또는 주행 전체의 점이 동시에 범위 안에 있을 확률은 계산하지 않습니다. 그 확률은 더 낮습니다. 이 부분은 우리의 해석입니다.
- **Outlier (이상치).** 논문은 outlier가 calibration과 test에서 같은 방식으로 생긴다면 exchangeability가 깨지지 않으며, 대신 집합이 느슨해진다고 설명합니다. Replica 실험에서는 RANSAC으로 매칭을 걸러 내고, feature의 depth와 ground truth relative pose를 써서 outlier를 제거합니다. 실제 시스템에는 그 단계에 쓸 ground truth pose가 없습니다.
- **Calibration에는 같은 조건에서 얻은 ground truth가 필요합니다.** 센서, front-end, 환경이 달라지면 범위가 아무 경고 없이 무효가 됩니다.
- **틀린 loop closure.** 집합을 틀린 답 쪽으로 줄여서 참값을 놓치게 만들 수 있습니다. 공집합이 되어 드러나는 경우도 있지만 전부 그렇지는 않습니다.
- **고정된 면 방향.** 출력 polytope는 미리 정한 면 방향을 씁니다. 면의 개수에 따라 tightness와 실행 시간이 어떻게 바뀌는지는 다루지 않습니다.
- **적용 범위와 평가.** 3D-3D landmark SLAM만 다루고 IMU나 wheel odometry는 없습니다. 근거는 시뮬레이션과 loop closure가 없는 렌더링 데이터셋 하나입니다. Replica 결과는 그림으로만 제시되고, 포함 여부나 부피를 정리한 표는 없습니다. 1단계의 stereo calibration은 유도만 하고, 실험에서는 box 범위(시뮬레이션)와 depth camera residual(Replica)을 씁니다.

## 궁금할 만한 질문

**Q. 보장은 확정적인가요, 확률적인가요?**
점의 범위를 어디서 가져오느냐에 따라 둘 다입니다. 세 연산 자체는 확정적입니다. 입력 집합이 참값을 포함하면 출력 집합도 포함합니다. CP로 범위를 정하면 입력 집합 하나하나가 1−δ 이상의 확률로 참값을 포함하므로 최종 결론도 확률적입니다. 센서 사양에서 나온 확정적인 범위를 쓰면 최종 결론도 확정적입니다.

**Q. 점마다 99% 확률로 범위 안에 있으면 pose도 99%인가요?**
꼭 그렇지는 않고, 논문은 이를 계산하지 않습니다. Pose 집합이 유효하려면 그 계산에 쓴 점이 모두 범위 안에 있어야 합니다. δ = 0.01로 대응점 15개를 쓰면, 단순한 union bound로 frame 쌍 하나에 대해 적어도 1 − 15·0.01 = 85%이고, trajectory 전체로는 더 낮아집니다. 이 계산은 우리가 한 것입니다. Frame 하나에 99%를 얻으려면 더 작은 δ로 calibration해야 하고, 그러면 모든 집합이 커집니다.

**Q. Relaxation한 문제를 풀었는데 왜 증명이 깨지지 않나요?**
Relaxation을 최댓값을 구하는 데만 쓰고, relaxation은 너무 큰 값만 돌려줄 수 있기 때문입니다. 면을 너무 바깥에 놓아도 실제 집합은 여전히 그 안에 있습니다. 만약 이 방법이 최소 거리나 안쪽 경계를 필요로 했다면 relaxation은 안전하지 않았을 것입니다. 이렇게 한쪽 방향으로만 틀린다는 점이 집합이 보수적인 이유이기도 합니다.

**Q. 왜 타원체나 단순한 box가 아니라 polytope인가요?**
Polytope는 선형 부등식의 목록이고, 이 방법의 핵심 사실 세 가지가 모두 선형입니다. 위치를 아는 점을 pose로 옮기는 것은 pose의 숫자 12개에 대해 선형이고, polytope를 ball만큼 키운 집합은 면을 옮긴 같은 polytope로 감쌀 수 있으며, 여러 점의 제약을 교집합하는 것은 행을 쌓기만 하면 됩니다. (R, t)에 대한 polytope 하나는 rotation과 translation 사이의 의존 관계도 유지하는데, ball을 따로 쓰면 이를 잃습니다. Box는 면이 6개뿐인 polytope이므로 거친 특수한 경우입니다.

**Q. 시뮬레이션에서는 global framework가 훨씬 tight한데 Replica에서는 왜 그렇지 않나요?**
시뮬레이션에서는 로봇이 처음 몇 frame에서, 즉 pose 집합이 아주 작을 때 등록한 landmark를 다시 보고, 그 landmark가 이후의 pose를 잡아 줍니다. Replica에서는 feature를 연속한 frame 사이에서만 매칭하므로 global framework가 그런 초반의 tight한 landmark에 기댈 수 없습니다. 논문은 이 설정이 Figure 7(d)의 ablation처럼 동작한다고 말합니다. 그 이유에 대한 설명은 우리의 해석입니다.

**Q. 내 covariance를 5σ쯤으로 부풀리면 같은 안전성을 얻을 수 있나요?**
논문은 이를 시험하지 않았습니다. 논문이 보여 주는 것은 정확한 linear-Gaussian posterior에서 구한 99% 타원체가 pose 20개 중 9개를 놓쳤다는 것이고, 명목상의 신뢰 수준이 크게 빗나갔다는 뜻입니다. 시험 데이터에서 놓치는 경우가 사라질 때까지 부풀릴 수는 있지만, 그 배율은 경험적으로 정한 것이고 증명이 붙지 않습니다. 우리의 해석으로는 두 방식이 서로 다른 질문에 답합니다. 하나는 평균적으로 맞도록 맞춘 것이고, 다른 하나는 점의 범위가 허용하는 최악의 경우에도 맞도록 만든 것입니다.

**Q. 직접 돌려 보려면 무엇이 필요한가요?**
Metric 3D 점을 주는 센서, 그 점을 매칭하는 front-end, 같은 센서와 같은 종류의 환경에서 얻은 ground truth가 있는 calibration 데이터, 그리고 SDP solver(논문은 MOSEK을 씁니다)가 필요합니다. 코드는 MATLAB으로 공개되어 있습니다. Mapping에 frame당 수 초, loop closure smoothing에 frame당 수십 초가 걸리므로 offline 용도로 생각해야 합니다.

## 실전 관점

**주차 스택에서의 위치.** 마지막 주차 기동 직전의 진행 여부 판단에 쓸 수 있습니다. Covariance는 "아마 10 cm 안"이라고 말합니다. Polytope는 "점의 범위가 지켜진다면 이 영역 안"이라고 말합니다. Pose 집합을 지면에 projection해서 주차 칸의 여유와 비교합니다. 최악의 경우의 횡방향 오차와 heading 오차가 TargetTree-RRT\* path에 필요한 여유 안에 들어오면 진입합니다. 그렇지 않으면 천천히 전진하면서 landmark(기둥 모서리, 주차선 모서리)를 더 모아 집합이 줄어들기를 기다립니다. Polytope는 선형 제약이어서 planner와도 잘 맞습니다. 차량 footprint를 pose 집합만큼 부풀리면 보수적인 충돌 검사가 됩니다.

**실제 차에서 문제가 될 부분.**

- **실행 시간.** Frame마다 forward UQ에 9.3 s, direct compound에 12 s가 걸리면 차량 탑재 컴퓨터의 시간 예산과는 거리가 멉니다.
- **Calibration 데이터.** CP에는 같은 종류의 주차장에서 얻은, ground truth 대비 오차가 필요합니다. 따라서 일부 주행에는 기준이 되는 localization(offline LiDAR 지도나 측량 장비)이 있어야 합니다.
- **틀린 correspondence.** 반복되는 주차선 모서리와 기둥 때문에 잘못된 매칭이 흔합니다. Robust한 front-end가 먼저 있어야 하고, 없으면 보장은 의미가 없습니다.
- **Loop closure 사이의 증가.** 긴 통로에서는 주차 칸에 도착하기 전에 집합이 주차 허용 오차를 넘어설 수 있습니다.

**일주일 안에 해 볼 실험.** 차는 SE(2)에서 움직이고, AVM은 지면 위 점의 metric bird's-eye 좌표를 줍니다. 비용이 싼 단계 하나만 구현합니다. 주차 칸 근처의 주차선 모서리를 landmark로 쓰는 2D backward UQ이고, CP 범위는 기준 pose가 있는 주행 로그에서 얻습니다. Calibration에 쓰지 않은 주행에서 pose polytope를 weighted GICP 기반 AVM SLAM의 covariance와 비교합니다. 어느 쪽이 더 큰지, 그리고 각각이 기준 pose를 얼마나 자주 포함하는지를 봅니다.

**논문 아이디어.** "주차를 위한 보장된 localization 집합"입니다. AVM landmark를 쓰는 SE(2) real-time 버전을 만들어, 마지막 기동의 엄격한 진행 조건이자 robust한 제약으로 씁니다. 자유도가 3이면 SDP가 훨씬 작아지므로 real-time이 가능해 보이지만, 이것은 우리의 추정이고 실제로 보여야 합니다. 이 연구는 이 논문이 남겨 둔 질문에도 답해야 합니다. Outlier가 있고 그것을 걸러 낼 ground truth가 없을 때 보장을 어떻게 유지하느냐 하는 것입니다.

## 용어 정리

- **Set-membership estimation (SME)**: 범위가 있는 측정 오차와 모순되지 않는 모든 상태의 집합을 계산하는 추정.
- **Conformal prediction (CP)**: 분포를 가정하지 않고, calibration 오차로부터 1−δ 이상의 확률로 성립하는 범위를 만드는 방법.
- **Exchangeability**: calibration 데이터와 test 데이터가 같은 과정에서 나와서 순서가 아무 정보도 주지 않는다는 성질. CP가 필요로 하는 가정입니다.
- **Polytope**: 평평한 면으로 둘러싸인 유계 집합 {x : Ax ≤ b}.
- **Chebyshev center**: 집합을 감싸는 가장 작은 ball의 중심.
- **Forward / backward UQ**: pose 집합에서 world 점 집합을 구하는 것 / 점 집합들에서 pose 집합을 구하는 것.
- **Pose compound**: T₁과 T₂가 각자의 집합 안에서 움직일 때 가능한 모든 곱 T₁·T₂의 집합.
- **Geodesic ball**: 중심 rotation에서 주어진 각도 이내에 있는 모든 rotation의 집합.
