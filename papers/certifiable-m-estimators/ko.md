> **TL;DR** Robust SLAM backend는 graduated non-convexity (GNC)로 outlier (이상치)를 걸러 냅니다. GNC는 weighted least squares를 반복해서 푸는 구조인데, 매번의 풀이가 보통 local solver라서 엉뚱한 골짜기에 멈춰도 알 길이 없습니다. 이 논문은 그 풀이를 일반 GTSAM factor로 구성한 certifiable solver로 바꿔, 단계마다 전역 최적 여부를 확인합니다. Certi-GNC는 무작위 초기값에서 출발해도 pose graph에서는 좋은 odometry 초기값을 준 local GNC와 같은 결과를 내고, 틀린 edge가 10–30% 섞인 landmark SLAM에서는 확실히 앞섭니다. 다만 local GNC가 몇 초 만에 푸는 문제에 몇 분이 걸립니다.

| 한눈에 보기 | |
|---|---|
| **과제** | Loop closure나 landmark edge의 10–30%가 틀린 pose graph / landmark SLAM graph를 최적화하고, 풀이 하나하나를 믿어도 되는지까지 확인하기 |
| **입력 → 출력** | 틀린 측정이 섞인 factor graph + 임의의 초기값(무작위여도 됨) → pose와 landmark, 측정마다 [0, 1] 범위의 weight 하나, 그리고 내부 풀이마다 certificate와 비용의 하한 |
| **핵심 아이디어** | GNC 바깥 반복은 그대로 두고 내부 weighted least squares 문제를 Certi-FGO로 풉니다. Factor graph를 더 높은 rank로 lifting해 GTSAM의 LM으로 풀고, certificate 행렬을 검사하고, 통과하지 못하면 rank를 올립니다 |
| **실험 환경** | Intel (pose graph)과 Trees의 처음 1,600개 pose (landmark SLAM), 무작위 outlier edge 10 / 20 / 30%, 설정마다 10회, 노트북 CPU |
| **대표 결과** | Trees에서 무작위 초기값으로 translation 오차 중앙값 ≈ 0.5–2 m. 좋은 odometry 초기값을 준 local GNC는 ≈ 12–29 m (box plot에서 읽은 값). 대신 시간은 약 10 s 대 100–350 s |
| **코드** | 공개됨: github.com/NEU-RAL/Certi-GNC |

## 왜 이 논문인가

실내 주차장에서는 기둥도 주차선도 다 비슷하게 생겼습니다. 그래서 place recognition (장소 인식)이 그럴듯하지만 틀린 loop closure (루프 폐합)를 만들어 내고, 그런 edge 하나만으로도 least squares (최소제곱)로 만든 지도가 접혀 버릴 수 있습니다.

표준적인 대응은 robust loss를 GNC로 푸는 것이고, 대부분은 잘 동작합니다. 약점은 두 가지입니다. 여전히 어느 정도 괜찮은 초기값이 필요하고, 실패했을 때도 성공했을 때와 똑같이 태연하게 지도를 내놓습니다.

이 논문은 GNC를 그대로 두고 그 안에 수학적 증명서(certificate)를 발급하는 solver를 넣습니다. "Certifiable optimization"이 실제로 무엇을 뜻하는지 짧은 분량으로 배우기에도 좋은 논문입니다. 이 글을 다 읽으면 QCQP, SDP relaxation, Burer–Monteiro factorization, certificate 행렬이 각각 무엇인지, 그리고 이것들이 왜 별도 코드 없이 factor graph 라이브러리 안에 들어가는지 설명할 수 있어야 합니다.

## 먼저 알아둘 것

- **Least squares와 outlier.** 센서 다섯 개가 벽까지의 거리를 2.0, 2.1, 1.9, 2.0, 9.0 m로 측정했다고 합시다. Least squares의 답은 평균인 3.4 m입니다. 오차를 제곱하기 때문에 잘못된 측정 하나의 비용이 나머지를 모두 합친 것보다 커지기 때문입니다. Least squares는 **breakdown point**가 0입니다. Outlier가 아주 조금만 섞여도 답이 얼마든지 나빠질 수 있다는 뜻입니다.
- **M-estimator와 robust loss.** 제곱 r² 대신, residual (잔차)이 클 때 더 천천히 커지는 loss ρ(r)를 씁니다. Residual r은 "측정값에서 현재 추정값이 예측하는 값을 뺀 것"입니다. **Truncated least squares**(TLS)는 임계값 c까지는 제곱이고 그 뒤로는 평평합니다. 그래서 7 m 틀린 측정이나 c만큼 틀린 측정이나 비용이 같습니다. 그 대가로 loss가 더 이상 convex가 아닙니다. 비용 함수에 골짜기가 여러 개 생기고, local solver(Gauss–Newton, Levenberg–Marquardt)는 출발점에서 가장 가까운 골짜기에 멈춥니다.
- **Reweighting: IRLS와 GNC.** Black–Rangarajan duality에 따르면, 상태 x에 대해 Σ ρ(rᵢ)를 최소화하는 문제는 x와 측정마다 하나씩 둔 weight wᵢ ∈ [0, 1]에 대해 Σ [wᵢ·rᵢ² + Φ(wᵢ)]를 최소화하는 문제와 같습니다. 그래서 두 단계를 번갈아 풉니다. Weight를 고정하고 weighted least squares (WLS) 문제를 풀고, 그다음 x를 고정하고 weight를 하나씩 closed form으로 갱신합니다(residual이 크면 weight가 작아집니다). 이 방법이 iteratively reweighted least squares (IRLS)입니다. GNC는 여기에 제어 변수 μ를 더합니다. Loss의 convex한 버전에서 시작해 한 단계씩 조여 가며 실제 TLS loss로 바꿉니다.
- **Factor graph.** 추정 문제를 그림으로 나타낸 것입니다. Variable node는 미지수(pose, landmark)이고, factor node는 미지수 몇 개를 서로 묶는 측정입니다. GTSAM 같은 라이브러리는 이런 조각으로 조립한 graph라면 무엇이든 풀어 줍니다.
- **QCQP와 SDP.** Quadratically constrained quadratic program (QCQP)은 비용도 2차식이고 등식 제약도 2차식인 문제입니다. Pose graph와 landmark SLAM이 여기에 해당합니다. "R은 회전 행렬이다"라는 조건을 RᵀR = I로 쓸 수 있고, 이 식은 R의 원소에 대한 2차식이기 때문입니다. 대칭이고 음의 고유값이 없는 행렬을 positive semidefinite (PSD)라고 하고 Z ⪰ 0으로 씁니다. Semidefinite program (SDP)은 PSD 행렬 위에서 푸는 convex 문제입니다. Convex이면 골짜기가 하나뿐이므로 solver가 엉뚱한 곳에 갇히지 않습니다.
- **Manifold와 Riemannian optimization.** Manifold는 단위원이나 회전 행렬의 집합처럼 매끄럽게 휘어진 집합입니다. Riemannian optimization은 Gauss–Newton이나 LM을 이런 집합에 맞게 바꾼 것입니다. 현재 점의 평평한 접평면(tangent space)에서 한 걸음을 계산하고, 그 결과를 다시 휘어진 집합 위로 옮깁니다(retraction). GTSAM은 pose를 이미 이렇게 다룹니다.

Figure 8은 GNC의 발상을 한 줄로 보여 줍니다. 작은 그래프 하나하나가 residual에 따른 loss입니다. 왼쪽은 μ가 작을 때로, 넓은 그릇 모양의 곡선(빨강)이어서 최소화하기 쉽습니다. 오른쪽은 μ가 클 때로, 어깨가 평평한 TLS 모양이 되어 큰 residual은 더 이상 영향을 주지 않습니다.

![Figure 2의 점선 상자. μ 값 세 가지에서의 truncated least squares GNC surrogate(빨간 곡선)이고, 회색은 같은 계열의 다른 곡선들입니다. 왼쪽에서 오른쪽으로 갈수록 μ가 커지고 loss가 convex한 그릇 모양에서 잘린 모양으로 바뀝니다. (논문 그림)](fig8.jpg)

## 문제

GNC는 어려운 robust 문제 하나를 weighted least squares 문제 여러 개로 바꿉니다. 이 방법은 그 문제 하나하나를 제대로 풀 때에만 효과가 있습니다. SLAM에서는 그것이 보장되지 않습니다. 회전은 휘어진 공간 위에 있어서, outlier가 하나도 없어도 WLS 문제가 nonconvex이기 때문입니다. 내부 풀이가 나쁜 골짜기에 빠지면 residual이 틀리고, 그 residual로 계산한 weight도 틀리고, 다음 단계는 그 틀린 상태에서 출발합니다.

| 접근 | 동작 방식 | 한계 |
|---|---|---|
| 전역 최적화 (branch and bound, polynomial optimization) | 전체 공간을 탐색 | 진짜 최적해를 찾지만 SLAM 규모의 문제에는 너무 비쌉니다(robust 문제는 일반적으로 NP-hard) |
| Robust loss에 바로 local search | Σ ρ(rᵢ)에 LM을 직접 적용 | 초기값에 좌우되고, outlier가 있으면 좋은 초기값을 얻기가 더 어렵습니다 |
| Local solver를 쓰는 GNC (GNC-Local) | WLS 문제를 차례로 LM으로 풉니다 | 내부 풀이가 local minimum에 멈춰도 아무 표시가 없습니다 |
| 손으로 만든 certifiable solver를 쓰는 GNC (예: SE-Sync) | 내부 풀이에 convex relaxation을 씁니다 | 잘 되지만, 누군가 solver를 유도해 둔 몇몇 문제에서만 쓸 수 있습니다 |

![Figure 1. 아무 표시 없이 실패한 모습. Loop closure의 30%가 틀렸습니다(회색 선). 왼쪽 빨강: local solver를 쓴 GNC는 pose graph(위, M3500)와 landmark SLAM(아래, Trees) 모두에서 엉킨 지도를 내놓습니다. 오른쪽 파랑: Certi-GNC는 같은 데이터에서 격자 구조와 건물 윤곽을 복원합니다. (논문 그림)](fig1.jpg)

Figure 1에서 왼쪽 열을 먼저 보세요. Solver의 출력만으로는 이 빨간 지도를 좋은 지도와 구별할 수 없습니다. 두 경우 모두 LM은 수렴했다고 보고했습니다. 회색 선이 틀린 edge입니다. 올바른 해(오른쪽 열)에서는 이 edge의 weight가 0이 되었기 때문에, 선이 지도를 가로질러 늘어진 채로 남아 있을 뿐입니다. (Figure 1은 예시 그림입니다. 위 줄의 M3500 graph는 정량 실험에 쓰이지 않았고, 정량 실험은 Intel과 Trees로 했습니다.)

## 핵심 아이디어

GNC 반복 구조는 그대로 두고, 내부 WLS 문제를 매번 **Certi-FGO**로 풉니다. Certi-FGO는 같은 그룹이 먼저 발표한 certifiable factor graph optimizer입니다. 이 둘을 합친 것이 **Certi-GNC**입니다.

Certifiable optimization은 세 단계로 이루어집니다.

1. **풀어 주기(relax).** 미지수를 모두 세로로 긴 행렬 X에 쌓습니다. QCQP의 비용과 제약은 곱 XXᵀ에만 의존합니다. **Shor's relaxation**은 XXᵀ 자리에 임의의 positive semidefinite 행렬 Z를 놓고, Z의 rank가 낮아야 한다는 조건을 버립니다. 그러면 convex한 SDP가 되고, 그 최적값은 원래 문제의 최적값보다 클 수 없습니다. 즉 f_SDP ≤ f_QCQP입니다.
2. **작게 풀기.** SDP는 직접 풀기에는 너무 큽니다. 그래서 Z = YYᵀ로 쓰고 Y의 열을 p개로 제한합니다(**Burer–Monteiro** factorization). 문제가 다시 nonconvex가 되지만 크기가 작고, manifold 위의 매끄러운 최적화 문제가 됩니다.
3. **증명하거나 올리기.** 구한 해로 **certificate 행렬** S = Q + Σ λᵢAᵢ를 만듭니다. Q는 비용 행렬, Aᵢ는 제약 행렬, λᵢ는 Lagrange multiplier입니다. S에 음의 고유값이 없으면(S ⪰ 0) 그 해가 SDP의 전역 최적해입니다. 음의 고유값이 있으면 그 고유벡터가 비용을 더 낮출 수 있는 방향입니다. 이때는 Y에 열을 하나 더하고(p → p + 1) 그 방향으로 움직인 뒤 다시 풉니다. 이 반복을 **Riemannian Staircase**라고 부릅니다.

**비유.** 안개 낀 산맥에서 가장 낮은 지점을 찾는다고 해 봅시다. 지형 아래에 매끈한 그릇 모양의 천을 팽팽하게 받칩니다. 천의 최저점은 찾기 쉽고, 지형의 최저점보다 높을 수 없습니다. 내가 서 있는 골짜기가 천의 최저점에서 천과 맞닿아 있다면 그보다 낮은 곳은 없고, 그 사실을 증명할 수 있습니다. 틈이 있다면 천이 어느 쪽이 더 낮은지 알려 줍니다.

| | GNC-Local | Certi-GNC (이 논문) |
|---|---|---|
| 내부 WLS 풀이 | 직전 추정값에서 LM | Lifting한 factor graph + Riemannian Staircase |
| 풀고 나서 알 수 있는 것 | "LM이 수렴했다" | Certificate S ⪰ 0과 하한 f_SDP |
| 초기값 | 결과를 크게 좌우합니다 | 실험에서는 무작위 초기값으로 충분했습니다 |
| 비용 | 몇 초 | 몇 분 |

구현이 쉽다는 점도 그만큼 중요합니다. SE-Sync는 행렬을 손으로 유도하고, manifold를 직접 지정하고, gradient와 Hessian 코드를 따로 짜야 했습니다. 여기서는 GTSAM에 이미 있는 LM solver와 GNC가 lifting한 graph 위에서 그대로 돌아갑니다.

## 작동 방식

```flow
1. 시작 | 모든 weight wᵢ = 1, 초기 상태는 무작위, μ는 surrogate loss가 convex가 되도록 작게 둡니다.
2. WLS 문제를 QCQP로 쓰기 | Weight를 고정하면 graph는 2차 비용과, 변수마다 하나씩 붙은 작은 제약 블록으로 표현됩니다.
3. Lifting해서 풀기 | 모든 변수의 열을 d개에서 p개로 늘리고, lifting한 factor graph를 GTSAM의 Riemannian LM으로 풉니다.
4. 증명하거나 rank 올리기 | S를 만듭니다. S ⪰ 0이면 통과입니다. 아니면 빠져나갈 방향을 따라 p를 하나 올리고 다시 풉니다.
5. Weight 갱신 | 상태를 고정하고, 현재 surrogate ρ_μ에서의 residual로 wᵢ를 closed form으로 정합니다.
6. μ 조이기 | μ를 키워 surrogate를 truncated least squares 쪽으로 옮기고 2번으로 돌아갑니다.
7. 종료와 rounding | Weight가 0 또는 1이 되거나 비용이 더 변하지 않으면 Y를 올바른 pose로 되돌립니다.
```

![Figure 2. Certi-GNC 반복 구조. 1번 상자(파랑): Riemannian Staircase로 증명이 붙는 변수 갱신. 2번 상자(초록): closed form weight 갱신. 3번: μ가 커지면서 surrogate loss(점선 상자 안의 빨간 곡선)가 넓은 convex 그릇 모양에서 위가 평평한 TLS 모양으로 바뀝니다. 아래: 같은 세 단계가 시간에 따라 반복되며 비용이 내려갑니다. (논문 그림)](fig2.jpg)

Figure 2는 논문이 직접 그린 전체 구조입니다. 그림의 1번 상자가 이 글의 2–4단계, 2번 상자가 5단계, 동그라미 3이 6단계에 해당합니다. GTSAM에 이미 들어 있는 GNC와 다른 부분은 1번 상자 안의 계단 아이콘 하나뿐입니다.

### 1단계: 시작

**입력**은 factor graph입니다. **출력**은 GNC가 반복할 수 있는 형태로 쓴 robust 문제와 초기값입니다.

GNC가 풀려는 것은 M-estimation 문제입니다(논문의 Eq. 1).

```
x* = argmin over x of   Σᵢ ρ( rᵢ(x) )
```

x는 추정하려는 전부(모든 pose와 landmark)이고, rᵢ(x)는 측정 i의 residual, ρ는 robust loss입니다. 논문의 두 문제에서 제곱 residual은 다음과 같습니다.

```
pose graph edge (i, j):      κ · ‖R_j − R_i·R̃_ij‖²  +  τ · ‖t_j − t_i − R_i·t̃_ij‖²
pose–landmark edge (i, k):   τ · ‖l_k − t_i − R_i·l̃_ik‖²
```

R_i와 t_i는 pose i의 회전과 위치, l_k는 landmark k의 위치이고, 물결표는 측정값, κ와 τ는 측정의 precision(분산의 역수)입니다. 말로 풀면 이렇습니다. 상대 pose edge는 pose j가 "pose i에 측정된 이동을 더한 자리"에 있을 때 비용이 0이 되고, landmark edge는 landmark가 pose i에서 관측된 자리에 있을 때 0이 됩니다.

Black–Rangarajan duality(논문의 Theorem 1)는 측정마다 weight를 하나씩 더해 robust 문제를 다시 씁니다.

```
min over x and w ∈ [0, 1]ⁿ of   Σᵢ [ wᵢ · rᵢ²(x)  +  Φ(wᵢ) ]
```

Φ는 **outlier process**입니다. w = 1에서 0이고 weight를 낮출수록 커지는 벌점이어서, solver가 모든 측정을 공짜로 꺼 버리지 못하게 합니다. 이 duality는 loss가 세 조건을 만족할 때 성립합니다(φ(z) = ρ(√z)로 두었을 때 0에서 φ′ → 1, 무한대에서 φ′ → 0, φ″ < 0). 논문은 흔히 쓰는 robust loss 대부분이 이를 만족한다고 말합니다. 덤으로 얻는 것도 있습니다. 최적 weight를 부드러운 inlier 표시로 읽을 수 있습니다. 1이면 "이 edge를 믿는다", 0이면 "버렸다"입니다.

초기값은 이렇습니다. 모든 weight는 1, μ는 작게(convex surrogate), 상태는 feasible set에서 무작위로 뽑습니다. Baseline인 GNC-Local은 odometry 초기값으로도 실행하지만, Certi-GNC는 그렇게 하지 않습니다.

### 2단계: Weight를 고정한 문제를 QCQP로 쓰기

**입력**은 weight가 고정된 graph, **출력**은 행렬 Q, Aᵢ와 숫자 bᵢ입니다. 이 단계가 필요한 이유는 certificate를 만드는 이론이 이 형태의 문제에만 있기 때문입니다.

Weight를 고정하면 변수 갱신은 `min over x of Σ wᵢ·rᵢ²(x)`입니다. Pose graph와 landmark SLAM에서는 이것을 다음과 같이 쓸 수 있습니다(Eq. 3).

```
f_QCQP = min over X ∈ ℝ^(n×d) of   ⟨Q, XXᵀ⟩
         subject to                ⟨Aᵢ, XXᵀ⟩ = bᵢ   for i = 1 … m
```

X는 모든 미지수를 블록 행으로 쌓은 행렬입니다(pose라면 회전 행렬과 translation, d는 2 또는 3). ⟨A, B⟩는 두 행렬을 원소끼리 곱해 모두 더한 값이므로, ⟨Q, XXᵀ⟩는 X의 원소에 대한 2차식일 뿐입니다. Q에는 모든 측정 항이 weight까지 곱해진 채로 모여 있습니다. 제약은 "회전 블록 하나하나가 orthonormal이다"를 뜻합니다. RRᵀ = I의 원소마다 ⟨Aᵢ, XXᵀ⟩ = bᵢ 식이 하나씩 나옵니다.

Factor graph의 두 가지 성질이 이 QCQP에 그대로 넘어가고, 방법 전체가 이 두 성질에 기대고 있습니다(Eq. 8).

- **Sparse한 비용.** Factor 하나는 변수 몇 개에만 연결되므로, Q에서 그 factor가 차지하는 부분은 해당 변수 블록에서만 0이 아닙니다. Q의 sparsity 패턴이 graph와 같습니다.
- **블록 단위로 분리되는 제약.** Feasible set은 Cartesian product입니다. 각 변수가 다른 변수와 독립적으로 움직일 수 있다는 뜻입니다. 그래서 제약 하나는 정확히 변수 하나에만 걸리고, Aᵢ는 0이 아닌 블록이 하나뿐인 block-diagonal 행렬입니다.

이 문제는 여전히 nonconvex이고(제약 집합이 휘어져 있습니다) 일반적으로 NP-hard입니다. Shor's relaxation(Eq. 4)이 이를 convex로 바꿉니다.

```
f_SDP = min over Z ⪰ 0 of   ⟨Q, Z⟩     subject to   ⟨Aᵢ, Z⟩ = bᵢ
```

XXᵀ는 어떤 X에 대해서든 rank가 d 이하인 PSD 행렬입니다. Relaxation은 "PSD"는 남기고 "rank가 d 이하"를 버립니다. 탐색 공간이 넓어졌으니 최솟값은 내려갈 수만 있습니다. 그래서 f_SDP ≤ f_QCQP입니다. 그리고 최적해 Z*가 마침 열이 d개인 X*로 X*X*ᵀ처럼 분해된다면, X*는 QCQP의 전역 최적해입니다. 기존 연구에 따르면 측정 노이즈가 작을 때 이런 "정확한 복원"이 자주 일어납니다(논문의 Remark 1).

### 3단계: Lifting해서 풀기

**입력**은 QCQP와 rank p, **출력**은 lifting한 문제의 local 해 Y입니다. SDP 자체는 직접 풀기에 너무 크기 때문에 이 단계가 필요합니다.

Z는 n × n 행렬입니다. 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 평면 pose 1,000개가 각각 3행씩 차지하면 n = 3,000이고 Z의 원소는 900만 개입니다. Burer–Monteiro factorization은 Y ∈ ℝ^(n×p), d < p ≪ n으로 두고 Z = YYᵀ로 씁니다(Eq. 5).

```
min over Y ∈ ℝ^(n×p) of   ⟨Q, YYᵀ⟩     subject to   ⟨Aᵢ, YYᵀ⟩ = bᵢ
```

p = 4이면 위 예시의 미지수는 900만 개가 아니라 12,000개입니다. 논문은 이를 "대략 n²에서 np로" 줄어든다고 표현합니다. YYᵀ는 만들어지는 방식 때문에 항상 PSD이므로 그 제약은 사라집니다. 대가는 문제가 다시 nonconvex가 된다는 것입니다. p = d로 두면 원래 QCQP와 같습니다. 그러니 lifting은 **같은 문제를 풀되 변수마다 움직일 수 있는 열을 몇 개 더 주는 것**입니다. 2D 회전은 2 × 2 행렬 대신, 행이 orthonormal인 2 × p 행렬이 됩니다. p = d에서 solver를 가두던 saddle이나 local minimum도, 추가된 차원 쪽으로는 빠져나갈 길이 있는 경우가 많습니다.

![Figure 3. Lifting한 문제도 여전히 factor graph인 이유. 왼쪽 아래: 작은 factor graph. 왼쪽 패널: 제약이 있는 형태로 쓴 Burer–Monteiro 문제입니다. 비용 행렬(색칠된 사각형)의 sparsity는 graph와 같고, 제약 하나는 블록 Yᵢ 하나에만 작용합니다. 오른쪽 패널: 블록마다 그 제약이 작은 manifold 하나를 정의하고, 전체 문제는 이 manifold들의 곱 위에서 제약 없이 푸는 최적화가 됩니다. 오른쪽 아래: 증명하거나 올리는 반복. (논문 그림)](fig5.jpg)

Figure 3은 이 구조를 그림으로 보여 줍니다. 색 하나를 따라가 보세요. 작은 graph(왼쪽 아래)에서 x₁과 x₃ 사이의 빨간 factor가 비용 행렬(왼쪽 위)의 빨간 사각형입니다. 제약(왼쪽의 회색 묶음)은 각각 블록 Yᵢ 하나에만 걸리므로, 오른쪽에서는 블록마다 자기 manifold(파란 공)를 갖습니다.

```
M_i(p) = { Yᵢ ∈ ℝ^(dᵢ×p) :  ⟨(A_ℓ)ᵢᵢ, YᵢYᵢᵀ⟩ = b_ℓ  (변수 i에 걸린 제약 ℓ 모두) }
```

말로 풀면, 변수 i가 lifting된 상태에서 가질 수 있는 값의 집합입니다. 전체 feasible set은 이들의 곱 M(p) = M_1(p) × … × M_K(p)이고, 문제는 그 위에서 제약 없는 최적화가 됩니다(Eq. 11). 식으로는 `min over Y ∈ M(p) of ⟨Q, YYᵀ⟩`입니다.

Lifting한 비용도 graph의 sparsity를 유지하므로 변수와 factor가 원래 graph와 일대일로 대응합니다. 즉 lifting한 문제도 "lifting된" 변수 타입과 "lifting된" factor로 이루어진 factor graph입니다. 그래서 GTSAM의 Riemannian LM이 tangent space 계산과 retraction으로 별도 코드 없이 이 문제를 풉니다. Lifting한 factor를 하나하나 어떻게 만드는지는 이 논문에 없고, Certi-FGO 논문을 참고하라고 되어 있습니다. LM 설정은 relative error 10⁻⁸, absolute error 10⁻⁸, 최대 100 iteration이고, Certi-GNC와 GNC-Local이 똑같이 씁니다.

### 4단계: 증명하거나 rank 올리기

**입력**은 rank p에서의 local 해 Y입니다. **출력**은 "증명됨"과 하한이거나, rank p + 1에서 쓸 더 나은 출발점입니다. LM은 gradient가 0이라는 것만 압니다. 더 나은 해가 어딘가에 있는지는 이 단계가 알아냅니다.

Certificate 행렬(Eq. 6)은 다음과 같습니다.

```
S = Q + Σᵢ λᵢ · Aᵢ
```

λᵢ는 제약마다 하나씩 있는 Lagrange multiplier입니다. 거칠게 말해, 해를 feasible하게 유지하려고 제약 i가 얼마나 세게 밀어야 하는지를 나타냅니다. 이 값은 least squares 문제를 풀어 구합니다. 제약 하나가 변수 하나에만 걸리므로 이 문제는 변수마다 하나씩, K개의 작고 독립적인 연립방정식으로 나뉩니다. 그래서 S를 만드는 비용이 작고 graph 구조를 그대로 따릅니다.

판정은 S의 가장 작은 고유값으로 합니다.

- **S ⪰ 0인 경우.** Z = YYᵀ가 SDP의 전역 최적해이고, 그 비용이 하한 f_SDP입니다. p = d에서 이렇게 되었다면 Y는 QCQP 자체의 전역 최적해이기도 합니다.
- **음의 고유값이 있는 경우.** 그 고유벡터가 negative curvature 방향, 즉 더 높은 rank에서만 보이는 내리막길입니다. Y에 열을 하나 더하고(p → p + 1) 그 방향으로 한 걸음 옮긴 뒤(saddle escape) 거기서 LM을 다시 돌립니다.

이 반복이 Riemannian Staircase입니다(논문의 Algorithm 2: lift, lifting한 factor 구성, local 최적화, 검증, 그리고 반환 또는 탈출). 깨끗한 문제에서는 "staircase 한두 단계면 대개 충분하다"고 논문은 말합니다. 실제 판정은 작은 허용 오차 η를 둔 S + ηI ⪰ 0이고, rank는 p_max = 30까지만 올립니다. η 값은 논문에 나와 있지 않습니다. Remark 4는 η를 크게 잡으면 느슨한 근사 certificate가 되지만 그래도 거의 최적인 해를 얻을 수 있는 경우가 있다고 적고 있습니다.

"예시로 따라가기" 1부의 작은 문제에서 이 판정을 손으로 해 봅니다.

### 5단계: Weight 갱신

**입력**은 4단계에서 나온 상태, **출력**은 새 weight입니다. Outlier가 실제로 걸러지는 곳이 이 단계입니다.

x를 고정하면 weight는 각자 1차원 문제 `wᵢ = argmin over w ∈ [0, 1] of Φ_μ(w) + w·rᵢ²`를 closed form으로 풉니다. 논문은 TLS loss를 쓰지만 식을 싣지 않고 Yang et al.의 GNC 논문을 가리킵니다. 참고로 그 논문에 나온 TLS weight 갱신은 다음과 같습니다.

```
wᵢ = 1                           if rᵢ² ≤ μ/(μ+1) · c²
wᵢ = (c / |rᵢ|)·√(μ(μ+1)) − μ    in between
wᵢ = 0                           if rᵢ² ≥ (μ+1)/μ · c²
```

c는 truncation 임계값으로, inlier라면 이 정도까지는 나올 수 있다고 보는 가장 큰 residual입니다. c = 1로 두고 숫자를 넣어 보면 이렇습니다.

| | Residual 0.5 (r² = 0.25) | Residual 1 (r² = 1) | Residual 2 (r² = 4) |
|---|---|---|---|
| μ = 1 (구간 0.5 … 2) | w = 1 | w = √2 − 1 ≈ 0.41 | w = 0 |
| μ = 100 (구간 0.99 … 1.01) | w = 1 | w ≈ 0.5 | w = 0 |

μ가 작을 때는 "아직 판정하지 않은" 구간이 넓어서 많은 edge가 0과 1 사이의 weight를 받습니다. μ가 커지면 이 구간이 c² 주변으로 좁아지고 weight는 통과 아니면 탈락으로 갈립니다. Figure 8의 빨간 곡선을 weight 쪽에서 본 모습입니다.

### 6단계: μ 조이기

**입력**은 현재 μ, **출력**은 더 큰 μ이고 2단계로 돌아갑니다. TLS loss로 한 번에 건너뛰면 그 loss의 local minimum이 한꺼번에 되살아나기 때문에 조금씩 조입니다.

Surrogate loss ρ_μ는 μ가 작을 때 convex이고, μ → ∞이면 truncated loss와 정확히 같아집니다. 논문은 μ schedule을 밝히지 않습니다. 이 논문이 바탕으로 삼은 GNC 논문(논문이 쓰는 GTSAM 구현의 원전)은 iteration마다 μ에 1.4를 곱합니다. 여기서도 이 기본값을 썼으리라는 것은 우리의 해석입니다.

비용과 관련해 알아 둘 점이 하나 있습니다. 논문의 Algorithm 1에는 μ 반복 안에 내부 반복(변수 갱신과 weight 갱신을 수렴할 때까지 번갈아 수행)이 있습니다. 실제로는 이를 **μ 값 하나마다 변수 갱신 한 번, weight 갱신 한 번**으로 줄입니다. μ를 조금씩 바꾸므로 한 단계의 최적해가 다음 단계의 최적해와 가깝고, 직전 해가 좋은 warm start가 되기 때문입니다. 논문은 Certi-GNC의 경우 내부 풀이가 어차피 전역 최적에 도달하므로 더 다듬을 것이 없다고 덧붙입니다.

### 7단계: 종료와 rounding

| 설정 | 값 |
|---|---|
| GNC 종료 조건 | 모든 wᵢ가 0 또는 1에서 ε 이내이거나, 비용 변화가 10⁻⁶ 이하이거나, 최대 반복 횟수에 도달 |
| 내부 풀이 종료 조건 | 비용 변화가 10⁻⁵ 이하이거나, p_max = 30 또는 최대 반복 횟수에 도달하거나, S + ηI ⪰ 0 (staircase에만 해당) |
| LM (두 방법 공통) | relative error 10⁻⁸, absolute error 10⁻⁸, 최대 100 iteration |
| 하드웨어 | 노트북, Intel Core i7-11800H, RAM 32 GB, Ubuntu 22.04 |

Certi-GNC와 GNC-Local은 바깥 반복의 종료 조건과 LM solver를 똑같이 씁니다. 따라서 결과의 차이는 내부 풀이에 증명이 붙는지 여부에서만 나옵니다. ε과 최대 반복 횟수의 값은 나와 있지 않습니다.

반복이 끝나면 lifting된 해 Y(변수마다 열 p개)를 feasible한 X(열 d개, 실제 회전 행렬)로 되돌립니다. Algorithm 2는 이를 ROUNDSOLUTION이라고 부를 뿐 더 설명하지 않습니다. 출력은 rounding한 추정값 X̂와 하한 f_SDP입니다. 그래서 **상대 suboptimality gap** (f_QCQP − f_SDP) / f_SDP를 언제든 계산할 수 있습니다. 여기서 f_QCQP는 rounding한 추정값의 비용입니다. Gap이 0이면 그 추정값이 해당 weighted 문제의 최적해임이 증명된 것이고, gap이 1%이면 어떤 해도 그보다 1% 넘게 싸질 수 없다는 뜻입니다.

**주의할 점 하나.** 기존 이론에 따르면 relaxation은 측정 노이즈가 작을 때 정확합니다. Outlier는 작은 노이즈와 정반대입니다. 그러니 틀린 edge의 weight가 아직 1에 가까운 GNC 초반에는 relaxation이 정확하리라 기대할 수 없습니다. 논문의 기대는 이렇습니다. GNC가 inlier와 outlier를 갈라놓고 나면 남은 weighted 문제는 깨끗한 문제와 비슷해지고, relaxation도 다시 정확해진다는 것입니다. 아래 Figure 5가 이를 확인합니다.

## 예시로 따라가기

**1부. Certificate가 확인하는 것.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 가장 작은 "회전" 문제를 생각해 봅시다. 2D heading을 단위 벡터 x = (x₁, x₂)로 쓰고, 비용은 x₁² + 3·x₂², 제약은 x₁² + x₂² = 1입니다. 행렬로 쓰면 Q = diag(1, 3), A = I, b = 1입니다. 부호만 다른 점을 하나로 치면 local solver의 gradient가 0이 되는 점은 두 개입니다. 그런 점에서는 Qx + λx = 0이 성립하고, 여기서 multiplier가 나옵니다.

| 후보 | 비용 | Multiplier λ | S = Q + λI | 판정 |
|---|---|---|---|---|
| x = (0, 1) | 3 | −3 | diag(−2, 0) | 음의 고유값 −2, 고유벡터 (1, 0). 최적이 아니며 (1, 0) 쪽으로 가야 합니다 |
| x = (1, 0) | 1 | −1 | diag(0, 2) | S ⪰ 0. 증명 완료 |

S ⪰ 0이 왜 증명이 될까요? 단위원 위의 모든 x에서 비용은 xᵀSx − λ와 같습니다. 둘째 행에서는 xᵀSx + 1이고, S ⪰ 0이면 xᵀSx는 음수가 될 수 없습니다. 따라서 비용이 1보다 작은 feasible한 점은 없고, 이 후보의 비용이 바로 1입니다.

이 문제의 relaxation은 "Z₁₁ + Z₂₂ = 1인 PSD 행렬 중에서 Z₁₁ + 3·Z₂₂를 최소화하라"입니다. 최적해는 Z = diag(1, 0)이고 값은 1입니다. 이 Z는 rank가 1이고 x = (1, 0)의 xxᵀ와 같습니다. 그러니 이 예시에서는 relaxation이 정확합니다. f_SDP = f_QCQP = 1이고 gap은 0입니다.

Pose가 수천 개여도 논리는 같습니다. S는 "여기서 gradient가 0이다"를 "어디에도 더 나은 해가 없다"로 바꿔 주고, 그 말이 거짓일 때는 고유벡터로 어디로 가야 하는지 알려 줍니다.

**2부. 논문의 실제 실행 한 건.** Figure 5는 Intel pose graph에서의 Monte Carlo trial 하나를 따라갑니다. 그중 틀린 loop closure가 20%인 곡선을 봅니다. 무작위 초기값, rank 2에서 출발합니다. 아래 값은 그래프에서 읽은 것입니다.

![Figure 5. Outlier가 0%, 10%, 20%, 30%일 때 Intel에서의 trial 하나. 위: GNC iteration마다 Riemannian Staircase가 멈춘 rank(높을수록 계산이 많습니다). 아래: rounding한 해와 SDP 하한 사이의 상대적인 차이(%, 로그 축). 노란색 20% 곡선을 따라가 보세요. GNC가 edge를 아직 가려내는 동안에는 rank가 높고, 그 뒤 두 곡선이 모두 떨어집니다. (논문 그림)](fig6.jpg)

| GNC iteration | Staircase가 멈춘 rank | 하한과의 차이 | 우리의 해석 |
|---|---|---|---|
| 1 | 약 8 | 약 1% | 모든 weight가 1입니다. 틀린 edge 때문에 relaxation이 느슨합니다. |
| 2–4 | 14 | 약 1% | Outlier가 아직 반영되고 있어서 staircase가 높이 올라갑니다. |
| 5–6 | 4 | 약 1% | 일부 weight가 내려갔습니다. |
| 7–9 | 11, 14, 9 | 약 1% | 마지막까지 애매한 edge를 판정하느라 한 번 더 올라갑니다. |
| 10–13 | 2 | 10⁻¹⁰ % 미만 | Weight가 확정됐습니다. 내부 문제는 깨끗한 pose graph가 되고 relaxation이 정확해집니다. |

10% 곡선은 iteration 8에서, 30% 곡선은 iteration 11에서 정확해집니다. Outlier가 없으면 GNC는 첫 iteration에 수렴하고 차이는 10⁻¹²입니다(위 그래프의 점선이 그 실행이 끝난 rank, 약 4를 나타냅니다). Outlier가 있는 실행은 모두 GNC iteration 13에서 끝납니다. 논문은 이 trial들의 최대 rank를 p = 15라고 적었는데, 그래프에서 읽을 수 있는 가장 높은 값은 14입니다. 어느 쪽이든 한도인 30에 한참 못 미칩니다.

이 실행에서 두 가지를 가져갈 수 있습니다. 첫째, "느슨한" 구간에서도 gap은 약 1%입니다. 그러니 내부 풀이마다 의미 있는 한계가 따라옵니다. 그 weight에서 가능한 최선의 비용과 약 1% 이내라는 뜻입니다. 둘째, 계산이 많이 드는 iteration은 GNC가 어느 edge를 버릴지 아직 정하지 못한 바로 그 구간입니다. Rank는 계산량을 대신 보여 주는 값이므로, 비용을 치르게 만드는 것은 outlier입니다.

## 결과

**실험 구성.** 문제는 두 가지입니다. Intel 데이터셋의 pose graph optimization (PGO)과, Trees 데이터셋의 처음 1,600개 pose와 그 pose들의 landmark 관측으로 만든 landmark SLAM입니다. Loop closure(PGO) 또는 pose–landmark edge(landmark SLAM)의 10%, 20%, 30%를 data association 실패를 흉내 낸 무작위 edge로 오염시킵니다. Odometry (주행 거리 추정)는 건드리지 않습니다. 설정마다 outlier를 바꿔 가며 10번 실행했고, Intel Core i7-11800H와 RAM 32 GB를 갖춘 노트북을 썼습니다.

**Baseline.** GNC-Local은 같은 GTSAM GNC와 같은 LM solver를 쓰되 lifting을 하지 않습니다. 무작위 초기값에서 출발하는 경우와, outlier가 없는 유리한 odometry 초기값에서 출발하는 경우 두 가지로 실험합니다. Certi-GNC는 항상 무작위 초기값에서 출발합니다. **Metric.** Absolute trajectory error (ATE)의 RMSE입니다. 추정한 trajectory가 ground truth에서 얼마나 떨어져 있는지를 translation (m)과 rotation (rad)으로 나타냅니다.

논문에는 box plot만 있습니다. 그래서 아래 숫자는 모두 Figure 4에서 읽은 중앙값이고 대략적인 값입니다. Box plot에서 상자 안의 선은 trial 10개의 중앙값이고, 상자에는 가운데 절반이 들어가고, whisker가 나머지 범위를 나타내며, "+"는 따로 떨어진 trial 하나하나입니다.

![Figure 4의 왼쪽 열. Outlier 비율(10, 20, 30%)에 따른 translation 오차(RMSE-ATE, m). 위: Intel PGO. 아래: Trees landmark SLAM. 파랑: 무작위 초기값의 Certi-GNC. 하늘색: odometry 초기값의 GNC-Local. 검정: 무작위 초기값의 GNC-Local. 아래 그래프에서는 파랑만 0 근처에 머뭅니다. (논문 그림)](fig3.jpg)

![Figure 4의 가운데 열. Rotation 오차(RMSE-ATE, rad)이고 배치와 색은 같습니다. 위(Intel): 파랑과 하늘색은 0에 있고, 검정은 1.2 rad 근처이며 trial 몇 개는 약 3.1 rad입니다. 아래(Trees): 파랑은 0 가까이에 머물고, 하늘색은 30%에서 약 1.2 rad까지 올라가며, 검정은 약 2.4 rad에 이릅니다. (논문 그림)](fig7.jpg)

**Intel PGO, outlier 10 / 20 / 30%에서의 오차 중앙값**

| 방법 | Translation (m) | Rotation (rad) |
|---|---|---|
| GNC-Local, 무작위 초기값 | ≈ 6.5 / 6.3 / 6.7 | ≈ 1.2 / 1.2 / 1.2 |
| GNC-Local, odometry 초기값 | ≈ 0 / 0 / 0 | ≈ 0 / 0 / 0 |
| **Certi-GNC, 무작위 초기값** | ≈ 0 / 0 / 0 | ≈ 0 / 0 / 0 |

**Trees landmark SLAM, outlier 10 / 20 / 30%에서의 오차 중앙값**

| 방법 | Translation (m) | Rotation (rad) |
|---|---|---|
| GNC-Local, 무작위 초기값 | ≈ 35 / 40 / 41 | ≈ 1.4 / 1.5 / 2.4 |
| GNC-Local, odometry 초기값 | ≈ 12 / 25 / 29 | ≈ 0.4 / 1.1 / 1.2 |
| **Certi-GNC, 무작위 초기값** | **≈ 0.5 / 2 / 1.5** | **≈ 0.1 이하** |

**풀이 시간 중앙값**

| 방법 | Intel | Trees |
|---|---|---|
| GNC-Local, odometry 초기값 | ≈ 5–6 s | 10 s 안팎 |
| GNC-Local, 무작위 초기값 | ≈ 20 s | ≈ 10–20 s |
| **Certi-GNC, 무작위 초기값** | ≈ 200–350 s | ≈ 100–300 s |

![Figure 4의 오른쪽 열. 풀이 시간(초, 로그 축)이고 색과 배치는 같습니다. Certi-GNC(파랑)는 두 local 방식보다 10배에서 100배쯤 위에 있고, outlier 비율이 높을수록 편차가 커집니다. (논문 그림)](fig4.jpg)

이 숫자는 이렇게 읽으면 됩니다.

- **쉬운 문제에서는 초기값에 기대지 않아도 됩니다.** Intel에서 무작위 초기값의 Certi-GNC는 좋은 odometry 초기값의 GNC-Local과 결과가 같습니다. 같은 무작위 초기값에서 출발한 GNC-Local은 지도를 만드는 데 실패합니다(약 6–7 m, 1.2 rad). 좋은 초기값을 줘도 outlier 30%에서는 GNC-Local의 몇몇 trial이 1–2 m, 0.3–0.5 rad 정도까지 튑니다. 논문은 이를 GNC-Local의 "변동성이 더 크다"고 표현합니다.
- **Rotation 오차 1.2 rad는 조금 나쁜 지도가 아닙니다.** 약 70°이고, 검정 "+" 표시가 찍힌 약 3.1 rad는 π에 가깝습니다. Trajectory가 반대 방향으로 뒤집힌 것입니다. Figure 1의 접힌 지도가 바로 이런 경우입니다.
- **어려운 문제에서는 정확도가 올라갑니다.** Trees에서는 좋은 odometry 초기값만으로는 GNC-Local이 버티지 못합니다. Outlier가 10%에서 30%로 늘어나면 오차 중앙값이 약 12 m에서 약 29 m로 커집니다. 논문은 landmark SLAM이 차원이 더 높고 local 방법이 실패할 여지가 더 많기 때문이라고 설명합니다.
- **Certi-GNC도 완벽하지는 않습니다.** Trees의 outlier 20%, 30%에서는 box가 7–10 m 부근까지, whisker는 13–15 m까지 올라가고, 10%에서도 trial 하나가 12 m 근처에 있습니다. 내부 풀이를 증명했다고 해서 GNC가 weight를 옳게 골랐다는 보장은 없습니다.
- **대가는 시간입니다.** 몇 초가 아니라 몇 분이 걸리고, 30%에서는 중앙값보다 훨씬 오래 걸린 trial도 있습니다(Intel의 한 trial은 수천 초대입니다). 논문은 전역 문제를 푸는 비용과 certificate 계산의 overhead 때문이라고 설명하고, 신뢰성을 생각하면 감수할 만하다고 봅니다.
- **비교의 눈높이.** Baseline의 "odometry 초기값"은 가장 유리한 경우입니다. Odometry에 outlier가 전혀 없기 때문입니다. 그러니 공정한 요약은 "무작위 초기값의 Certi-GNC ≥ 가장 유리한 조건의 local GNC"이지, "Certi-GNC가 보통의 local 실행보다 20 m 낫다"가 아닙니다.

## 한계

- **느립니다.** Local GNC가 10초 안팎에 푸는 문제에 수백 초가 걸립니다. 주행을 마친 뒤 지도를 만드는 용도에는 맞지만 10 Hz backend에는 맞지 않습니다.
- **Certificate는 내부 WLS 문제 각각에 붙을 뿐, robust 문제 전체에 붙는 것이 아닙니다.** Weight를 정하는 GNC는 여전히 heuristic입니다. 논문이 주장하는 것은 "단계별(stagewise)" certificate와 더 높은 신뢰성이지, 전역 최적인 M-estimate가 아닙니다.
- **초반 단계에서는 relaxation이 정확하지 않습니다.** Figure 5에서 실행의 대부분 동안 차이가 약 1%입니다. 그 구간의 추정값은 원래 문제의 최적해라고 증명된 것이 아닙니다.
- **Outlier는 무작위이고 odometry는 깨끗합니다.** 무작위로 만든 edge는 서로 어긋나기 때문에 비교적 쉽게 걸러집니다. 비슷하게 생긴 장소에서 나온 틀린 loop closure는 서로 일치해서 더 어렵습니다. 이 경우는 실험하지 않았고, odometry를 오염시킨 실험도 없습니다.
- **평가 규모가 작습니다.** 데이터셋 두 개(하나는 1,600 pose로 줄인 것), trial 10번, 표 없이 box plot뿐입니다. Switchable constraints, DCS, PCM 같은 다른 robust backend와 비교하지 않았고, 손으로 만든 certifiable solver를 GNC에 넣은 경우와도 비교하지 않았습니다. Outlier 비율도 30%까지만 봅니다.
- **Tightness 분석은 trial 하나입니다.** Figure 5는 더 쉬운 데이터셋(Intel)에서의 Monte Carlo 실행 한 건입니다. 이 방법의 가장 나쁜 trial이 나온 Trees에 대해서는 같은 분석이 없습니다.
- **QCQP 형태여야 합니다.** PGO와 landmark SLAM은 해당합니다. IMU preintegration이나 scan matching 같은 factor는 다루지 않습니다.
- **빠진 설정값.** η, ε, truncation 임계값 c, μ schedule, 최대 반복 횟수가 나와 있지 않고, η나 p_max에 대한 민감도 분석도 없습니다. 논문 스스로도 outlier 패턴에 따라 파라미터를 "튜닝할 수 있다"고 적었습니다.
- **실행 시간의 내역이 없습니다.** 몇 분이라는 시간이 높은 rank에서의 LM, 고유값 검사, GNC iteration 수 사이에 어떻게 나뉘는지 알 수 없습니다.

## 궁금할 만한 질문

**Q. 내부 풀이가 모두 증명됐다면 최종 지도는 robust 문제의 전역 최적해인가요?**
아닙니다. Certificate는 weight를 고정한 weighted least squares 문제 하나에 대한 것입니다. GNC가 어떤 weight에 도달하는지는 여전히 heuristic한 continuation이 정하고, 논문도 "단계별" certificate만 주장합니다. Trees 결과에 그 영향이 보입니다. 내부 풀이가 증명됐는데도 Certi-GNC의 trial 몇 개는 오차가 10 m를 넘습니다.

**Q. GNC-Local에 좋은 초기값을 주면 되지 않나요?**
Intel에서는 그것으로 충분합니다. 하늘색과 파란색 상자가 모두 0에 있습니다. Trees에서는 충분하지 않고, 논문의 odometry 초기값은 outlier가 전혀 없는 가장 유리한 경우입니다. 실제 주차장에서는 odometry 자체가 나쁠 수 있고(바퀴 미끄러짐, loop closure 없이 긴 주행), 그러면 초기값이 충분히 좋았는지 알 수 없습니다. Certi-GNC는 초기값이 필요 없으므로 이 고민 자체가 사라집니다.

**Q. GNC 논문도 이미 SE-Sync 같은 certifiable solver를 GNC 안에 썼습니다. 무엇이 새로운가요?**
범용성과 구현 부담입니다. 손으로 만든 certifiable solver는 특정 문제에만 있고, 문제마다 행렬과 manifold와 미분을 따로 유도해야 했습니다. Certi-FGO는 factor 자체를 lifting하므로 같은 GTSAM LM과 같은 GTSAM GNC가 lifting한 graph에서 그대로 돌아갑니다. 이 논문에서는 landmark SLAM이 그 예입니다. PGO와 같은 코드 경로로 풉니다.

**Q. 초반 iteration의 "gap 1%"는 실제로 무엇을 알려 주나요?**
그때도 staircase는 (η 범위 안에서) S ⪰ 0으로 끝나므로 f_SDP는 그 weighted 문제의 유효한 하한입니다. Gap 1%는 rounding한 추정값의 비용이 가능한 어떤 해보다도 1% 넘게 비싸지 않다는 뜻입니다. 최적이라는 증명은 아니지만 local solver가 주는 정보보다는 훨씬 많습니다. 이 설명은 우리의 해석이고, 논문은 gap 값만 보고합니다.

**Q. 추가 시간은 어디에 쓰이나요?**
논문은 내역을 밝히지 않습니다. Figure 5를 보고 우리가 해석하면 이렇습니다. GNC iteration이 13번쯤이고, 그중 여러 번은 staircase가 rank 10–14까지 올라갑니다. Rank마다 LM을 따로 풀어야 하고 크고 sparse한 행렬의 최소 고유값도 계산해야 합니다. 논문은 이 고유값 계산을 빠르게 하는 연구를 관련 overhead로 인용합니다.

**Q. 내가 만든 factor에도 쓸 수 있나요?**
Weighted 문제가 QCQP이고, 제약이 변수 하나씩에만 걸리며, lifting한 변수 집합이 매끄러운 manifold일 때만 가능합니다(논문의 Remark 3과 Eq. 10 아래의 조건). 상대 pose factor와 pose–landmark factor는 해당합니다. 그 밖의 경우에는 lifting한 factor를 직접 작성해야 하는데, 그 방법은 이 논문이 아니라 Certi-FGO 논문의 주제입니다.

**Q. Outlier가 30%를 넘거나 서로 일치하면 어떻게 되나요?**
실험하지 않았습니다. 실험은 30%까지이고 무작위로 만든 edge만 씁니다. Figure 5의 실행을 보면 outlier가 많을수록 rank가 높은 iteration이 늘어납니다(30% 곡선이 가장 늦게 정확해집니다). 그러니 비용이 계속 늘어날 것으로 예상되지만, 이는 우리의 추정입니다.

## 실전 관점

**주차 스택에서의 위치.** 지도 backend이고, offline으로 쓰는 것이 가장 자연스럽습니다. 마지막 주차 기동 직전을 떠올려 봅시다. TargetTree-RRT\*는 지도 위의 차량 pose에서 주차 칸까지 continuous-curvature path를 계획합니다. Aliasing으로 생긴 loop closure 하나가 지도를 슬그머니 접어 놓았다면, planner는 아무 경고 없이 기둥을 향하는 path를 만듭니다. Certificate가 있으면 "아마 괜찮을 것"이라는 짐작이 planner가 쓸 수 있는 신호로 바뀝니다. 마지막 지도 최적화가 아주 작은 차이로 증명됐고 GNC weight가 깔끔하게 0 또는 1이면, 접근 구간에서 전역 지도를 믿습니다. 그렇지 않으면 속도를 줄이거나, 주변 센서만으로 localization하거나, 의심스러운 loop closure를 뺍니다.

**실제 차에서 문제가 될 부분.**

- **실행 시간.** 한 번 푸는 데 몇 분이 걸리므로 online backend로는 쓸 수 없습니다. 현실적인 쓰임새는 지도 작성 주행을 마친 뒤 주차장 지도를 한 번 증명하거나 background thread에서 keyframe 단위로 돌리고, 그 지도를 automated valet parking의 사전 지도로 쓰는 것입니다.
- **Front-end의 factor.** AVM SLAM(Sensors 2023)의 weighted GICP 정합 같은 front-end는 QCQP로 쓸 수 있는지 분명하지 않습니다. 따라서 이 부분은 local 단계로 남고, 그 출력으로 만든 pose graph만 증명할 수 있습니다.
- **Outlier의 구조.** 기둥과 주차선이 만드는 틀린 loop closure는 서로 일치합니다. 그런 경우에 GNC가, 증명이 붙든 안 붙든, 어떻게 동작하는지는 논문에 나와 있지 않습니다.
- **Odometry.** 실험은 outlier 없는 odometry를 가정하는데, 주차장에서는 그렇다고 장담할 수 없습니다.

**일주일 안에 해 볼 실험.** 주차장 주행 한 번의 pose graph를 내보냅니다. 무작위 edge 대신, 비슷하게 생긴 장소(기둥 패턴은 같고 통로나 층이 다른 곳) 사이에 틀린 loop closure를 10–30% 넣습니다. 공개 코드로 GNC-Local과 Certi-GNC를 돌려 ATE, 실행 시간, 최종 차이(gap), 최종 weight를 비교합니다. 무작위 outlier에는 속지 않던 Certi-GNC가 구조적인 aliasing에는 속는지, 그리고 그때 gap이나 weight에 그 흔적이 드러나는지가 궁금한 점입니다.

**논문 아이디어.** "지도를 증명한 다음 계획한다." 최종 optimality gap과 GNC weight를 주차 planner의 관문으로 쓰고, local GNC는 통과시키는 지도 실패를 이 관문이 잡아낸다는 것을 실제 주차장 데이터로 보입니다. 관문이 닫혔을 때 차가 무엇을 해야 하는지는 planning 문제이고, 아직 열려 있는 질문입니다.

## 용어 정리

- **M-estimator**: r² 대신 robust loss ρ(r)를 최소화해, 큰 residual의 영향을 줄이는 추정기.
- **Graduated non-convexity (GNC)**: robust loss의 convex한 버전에서 시작해 실제 loss로 조금씩 바꿔 가며, 단계마다 측정의 weight를 다시 매기는 방법.
- **Outlier process Φ(w)**: Black–Rangarajan 형태에서 weight를 1 아래로 낮출 때 붙는 벌점. Solver가 모든 측정을 버리지 못하게 막습니다.
- **QCQP**: 비용과 등식 제약이 모두 2차식인 문제. Pose graph와 landmark SLAM을 이 형태로 쓸 수 있습니다.
- **Shor's relaxation**: XXᵀ를 임의의 positive semidefinite 행렬 Z로 바꾸는 것. 이렇게 얻은 convex SDP가 원래 문제의 하한을 줍니다.
- **Burer–Monteiro factorization**: Z = YYᵀ로 쓰고 Y를 얇게 잡아, SDP를 빠른 local 최적화로 푸는 방법.
- **Certificate 행렬 S**: 비용 행렬, 제약 행렬, Lagrange multiplier로 만든 행렬. S ⪰ 0이면 relaxation 문제의 전역 최적해임이 증명됩니다.
- **Riemannian Staircase**: rank p에서 풀고 S를 검사한 뒤, certificate가 통과할 때까지 p를 하나씩 올리는 방법.
