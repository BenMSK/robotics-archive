> **TL;DR** Graduated non-convexity (GNC)는 weighted least squares 문제를 전역적으로 풀 수 있는 solver라면 무엇이든, 초기값이 필요 없는 robust solver로 바꿔 줍니다. Robust cost의 convex한 버전에서 출발해 실제 non-convex cost로 한 단계씩 되돌리고, 그 과정에서 측정마다 weight를 closed form으로 다시 계산합니다. Registration, pose graph optimization, 물체 pose 추정에서 outlier (이상치) 70–80%를 견디고, outlier 80%의 point cloud registration에서는 RANSAC보다 약 10배 빠릅니다(22 ms 대 218 ms).

> **고전인 이유:** 이미 있는 solver를 몇 줄로 감싸기만 하면 무엇이든 robust하게 만들 수 있다는 것을 보였습니다. Truncated least squares cost를 쓰는 GNC는 이후 robust SLAM back-end와 certifiable perception 파이프라인의 표준 부품이 됐습니다.

| 한눈에 보기 | |
|---|---|
| **과제** | 측정의 대부분이 틀렸을 수도 있는 상황에서, 초기값 없이 변환, 물체 pose, trajectory 전체를 추정하기 |
| **입력 → 출력** | Outlier가 섞인 측정 + outlier가 없을 때의 문제(weighted least squares)를 전역적으로 푸는 solver + inlier 임계값 c̄ 하나 → 추정값 x와 측정마다 [0, 1] 범위의 weight 하나 |
| **핵심 아이디어** | Robust cost를 "weighted least squares + weight에 대한 벌점"으로 다시 쓰고, convex한 surrogate에서 출발해 "weight를 고정하고 전역적으로 풀기"와 "closed form으로 weight 갱신"을 번갈아 하면서 non-convex cost를 천천히 되살립니다 |
| **실험 환경** | Point cloud registration (Bunny), mesh registration (PASCAL+ car-2), pose graph optimization (INTEL, CSAIL), shape alignment (FG3DCar, 영상 600장). Outlier는 모두 인공적으로 생성 |
| **대표 결과** | 네 문제 모두에서 outlier 70–80%까지 robust. Outlier 80%의 point cloud registration에서 22 ms, RANSAC은 218 ms |
| **코드** | 논문에 언급 없음 |

## 왜 이 논문인가

SLAM 시스템은 언젠가 반드시 틀린 측정을 만납니다. 생김새만 같은 주차장 기둥 두 개가 loop closure (루프 폐합)로 묶이기도 하고, scan matching의 correspondence가 이미 떠난 차 위에 잡히기도 합니다. 이런 **outlier** 하나가 least squares (최소제곱) 해를 참값에서 멀리 끌고 갑니다. Least squares는 모든 측정을 똑같이 믿기 때문입니다.

기존 대응책에는 저마다 약점이 있습니다. RANSAC은 작은 무작위 부분집합으로 답을 추측하는데, outlier 비율이 높아질수록 실행 시간이 폭발적으로 늘어납니다. Robust cost는 빠르지만 non-convex라서 좋은 초기값이 필요하고, 초기값이 나쁘면 아무 경고 없이 틀린 답으로 수렴합니다.

GNC는 spatial perception의 거의 모든 추정 문제에서, 이미 있던 solver만으로, 초기값 없이 robust하게 푸는 방법을 보였습니다. SLAM back-end를 다루기 전에 outlier 제거에 관한 논문을 하나만 읽는다면 이 논문을 권합니다. 알고리즘 전체가 열 줄 안에 들어가고, 이 글을 다 읽으면 그 열 줄을 직접 쓸 수 있어야 합니다.

## 먼저 알아둘 것

- **Least squares와 residual.** 추정 문제는 측정 yᵢ를 가장 잘 설명하는 미지수 x(pose, trajectory)를 찾습니다. **Residual** (잔차) r(yᵢ, x)는 x로 예측한 값과 실제 측정의 차이입니다. Least squares는 residual 제곱의 합 Σ r²를 최소화합니다.
- **Outlier와 robust cost.** Outlier는 모델에 전혀 맞지 않는 측정이고, 대개 data association이 틀려서(측정을 엉뚱한 대상에 대응시켜서) 생깁니다. **Robust cost** ρ(r)는 r² 대신 쓰는 함수로, 큰 residual의 영향을 줄입니다. 이 논문은 두 가지를 씁니다. **Truncated least squares**(TLS)는 임계값 c̄까지는 r²이고 그 뒤로는 c̄²에 머뭅니다. **Geman-McClure**(GM)는 ρ(r) = c̄²r² / (c̄² + r²)이고, 같은 일을 매끄럽게 합니다. 둘 다 residual이 커지면 평평해지는데, 평평해지는 cost는 convex일 수 없습니다.
- **Convex와 non-convex.** Convex한 cost에는 골짜기가 하나뿐이어서, 내리막을 따라가는 방법은 어디서 출발하든 전역 최솟값에 도착합니다. Non-convex한 cost에는 골짜기가 여러 개이고, 내리막을 따라가면 출발점에서 가장 가까운 골짜기에 멈춥니다. "초기값이 필요하다"와 "non-convex이다"는 같은 문제를 다르게 말한 것입니다.
- **Minimal solver와 non-minimal solver.** Minimal solver는 가능한 가장 적은 수의 측정으로 x를 계산합니다(3D 강체 변환이라면 점 3쌍). **Non-minimal solver**는 측정을 모두 써서 least squares의 전역 최적해를 돌려줍니다. Closed form인 경우도 있고(point cloud용 Horn's method), convex relaxation으로 최적성 증명까지 주는 경우도 있습니다(pose graph용 SE-Sync).
- **RANSAC.** Minimal 부분집합을 무작위로 뽑아 풀고, 그 해에 동의하는 측정이 몇 개인지 센 뒤, 이를 반복해서 가장 좋은 해를 남깁니다. 전부 inlier인 부분집합을 뽑는 데 필요한 시도 횟수는 outlier 비율이 높아지면 매우 빠르게 늘어납니다.
- **Local과 global.** Local 방법(robust kernel을 쓴 Gauss–Newton)은 초기값을 다듬어 나가고, cost에서 가장 가까운 골짜기에 멈춥니다. 이 논문에서 "global"은 초기값이 필요 없다는 뜻입니다.

## 문제

2019년 무렵에는 좋은 도구가 두 가지 있었지만 함께 쓸 수가 없었습니다. Non-minimal solver는 최적임이 증명된 답을 주지만 least squares 전용이라 outlier 하나에 무너졌습니다. Robust cost는 outlier를 다룰 수 있지만 문제를 non-convex로 만들어서 non-minimal solver를 쓸 수 없게 했습니다.

| 접근 | 동작 방식 | 한계 |
|---|---|---|
| Non-minimal solver만 사용 | 모든 측정으로 least squares를 전역적으로 풉니다 | Robust하지 않습니다. Outlier를 제거한 뒤에만 쓸 수 있습니다 |
| Non-minimal solver + convex한 robust cost (Huber, ℓ1) | Convex가 유지되므로 global solver를 그대로 쓸 수 있습니다 | Convex한 loss는 breakdown point가 낮아서 심한 outlier에는 여전히 민감합니다 |
| RANSAC | 무작위 minimal 부분집합 중 동의하는 측정이 가장 많은 해를 고릅니다 | 실행 시간이 outlier 비율에 따라 지수적으로 늘고, minimal solver가 있어야 하며, 최적성 보장이 없습니다 |
| Local robust 방법 (robust kernel, DCS, switchable constraints) | Robust cost를 반복적으로 줄여 갑니다 | 초기값이 필요하고, 초기값이 나쁘면 쉽게 실패합니다 |
| 특정 문제 전용 global robust solver (TEASER, robust cost를 넣은 SDP relaxation) | 특정 robust 문제 하나를 전역적으로 풉니다 | 다른 문제에 그대로 쓸 수 없고, 큰 SDP는 규모가 커지면 풀기 어렵습니다 |

GNC 자체는 새로운 것이 아니었습니다. 1980년대부터 early vision(stereo, 영상 복원, optical flow)에서 쓰였고, Fast Global Registration이 point cloud에 쓴 적도 있습니다. 논문은 GNC가 그동안 널리 퍼지지 못한 이유를 짚습니다. GNC에는 weighted 문제를 푸는 global solver가 필요한데, spatial perception용 non-minimal solver는 대부분 이 논문 직전 5년 사이에야 나왔습니다.

## 핵심 아이디어

1990년대 computer vision의 아이디어 두 가지에 최근에 가능해진 사실 하나를 더합니다.

1. **Black–Rangarajan duality.** Robust cost Σ ρ(rᵢ)를 최소화하는 문제는, x와 측정마다 하나씩 둔 weight wᵢ ∈ [0, 1]에 대해 Σ [wᵢ·rᵢ² + Φ(wᵢ)]를 최소화하는 문제와 같습니다. 페널티 Φ는 **outlier process**라고 부르며, 측정을 꺼 버리는 데 비용을 매깁니다. 결국 outlier의 wᵢ는 0 근처, inlier의 wᵢ는 1 근처가 됩니다.
2. **Graduated non-convexity.** ρ 대신 surrogate ρ_μ의 모음을 씁니다. μ의 한쪽 끝에서는 surrogate가 convex여서 골짜기가 하나뿐입니다. 반대쪽 끝에서는 진짜 robust cost가 됩니다. Convex한 문제를 먼저 풀고, μ를 조금씩 바꿔 가며 매번 직전 해에서 출발합니다.
3. **새로 가능해진 사실.** Weight를 고정하면 남는 것은 weighted least squares 문제이고, 이것이 바로 non-minimal solver가 전역적으로 푸는 문제입니다. 따라서 반복의 어느 단계에서도 초기값이 필요 없습니다.

**비유.** 카메라로 산맥에 초점을 맞추는 장면을 떠올려 봅시다. 초점이 완전히 나가 있으면 풍경은 넓고 완만하게 꺼진 곳 하나로 보이고, 그 바닥은 누구나 찾습니다. 초점을 조금 맞추면 꺼진 곳이 골짜기 몇 개로 갈라지지만, 나는 이미 가장 깊은 지역 안에 서 있습니다. 초점을 계속 맞추면서 계속 아래로 내려가면 주된 골짜기를 따라 선명한 사진까지 갈 수 있습니다. 구멍이 숭숭 뚫린 지형 한복판에 아무 데나 떨어지는 것과는 다릅니다.

| | Local solver + robust kernel | GNC (이 논문) |
|---|---|---|
| 출발점 | 초기값 | 모든 weight 1, convex surrogate |
| 내부 단계 | Gauss–Newton 한 step | Weighted least squares의 전역 풀이 |
| Robust cost가 적용되는 방식 | 처음부터 그대로 | μ로 조절하며 점진적으로 |
| Weight | Kernel 안에 암묵적으로 들어 있습니다 | 명시적이고 closed form으로 갱신합니다 |
| 보장 | 초기값 근처의 local minimum | 이론적 보장은 없고, 실험에서는 outlier 70–80%까지 견딥니다 |

## 작동 방식

```flow
1. Cost를 weight로 다시 쓰기 | Black–Rangarajan duality로 Σ ρ(r)를 측정마다 weight가 하나씩 붙은 Σ [w·r² + Φ(w)]로 바꿉니다.
2. Surrogate 모음 만들기 | ρ 대신 ρ_μ를 씁니다. μ의 한쪽 끝에서는 convex이고 반대쪽 끝에서는 진짜 robust cost입니다.
3. 첫 풀이와 첫 μ | 모든 weight를 1로 두고 일반 least squares를 전역적으로 푼 뒤, 가장 큰 residual 제곱 r²_max로 μ를 정합니다.
4. Weight 갱신 | x를 고정하고 각 wᵢ를 residual로부터 closed form으로 계산합니다.
5. 변수 갱신 | Weight를 고정하고 non-minimal solver로 weighted least squares 문제를 풉니다.
6. Non-convexity 높이기와 종료 | μ를 1.4배만큼 바꾸고 4번으로 돌아갑니다. GM은 μ가 1 아래로 내려가면, TLS는 weighted residual의 합이 더 변하지 않으면 멈춥니다.
```

### 1단계: Cost를 weight로 다시 쓰기

**입력**은 robust 문제 `min over x of Σᵢ ρ(r(yᵢ, x))`(Eq. 2)이고, **출력**은 weight가 명시적으로 드러난 동등한 문제입니다. Robust cost에서는 non-convexity가 ρ 안에 숨어 있습니다. 다시 쓴 형태에서는 기존 solver가 풀 수 있는 부분(weight를 고정한 부분)이 따로 떨어져 나옵니다.

Black–Rangarajan duality(Lemma 1)에 따르면 위 문제는 다음 문제와 해가 같습니다.

```
min over x and wᵢ ∈ [0, 1] of   Σᵢ [ wᵢ · r²(yᵢ, x)  +  Φ(wᵢ) ]        (Eq. 3)
```

wᵢ는 측정 i의 weight이고 Φ는 outlier process입니다. ρ가 세 조건을 만족하면 성립합니다(φ(z) = ρ(√z)로 두었을 때 0에서 φ′ → 1, 무한대에서 φ′ → 0, φ″ < 0). 논문은 흔히 쓰는 robust cost가 모두 이를 만족한다고 말합니다. Black과 Rangarajan은 ρ에서 Φ를 계산하는 절차도 함께 제시했습니다.

Φ가 하는 일은 TLS에서 가장 쉽게 보입니다. TLS에서는 다음과 같습니다(μ는 2단계에서 설명할 surrogate의 제어 변수입니다).

```
Φ(w) = μ·(1 − w) / (μ + w) · c̄²
```

w = 1이면 벌점이 0이고, 그 측정은 r²을 그대로 비용으로 냅니다. w = 0이면 벌점이 c̄²이고, 그 측정의 residual은 더 이상 영향을 주지 않습니다. 즉 측정마다 선택지가 둘입니다. r²을 내고 참여하거나, 정액 c̄²을 내고 무시당하는 것입니다. r²이 c̄²보다 훨씬 큰 측정은 정액을 내는 쪽이 낫습니다. 이것이 truncated cost min(r², c̄²)를 "선택"의 형태로 쓴 것입니다. GM의 벌점은 Φ(w) = μc̄²·(√w − 1)²이고, 마찬가지로 w = 1에서 0이고 w = 0에서 가장 큽니다.

논문은 switchable constraints나 DCS 같은 SLAM 방법이 이미 이 weighted 형태를 쓰고 있었다고 지적합니다. 다만 벌점 항을 손으로 설계했고, robust estimation과의 연결을 밝히지 않았다는 것입니다.

### 2단계: Surrogate 모음 만들기

**입력**은 robust cost ρ, **출력**은 제어 변수 μ가 붙은 ρ_μ의 모음입니다. 다시 쓴 문제도 여전히 non-convex입니다. Convex한 버전에서 출발하면 반복의 첫걸음을 안전하게 뗄 수 있습니다.

![Figure 1. Surrogate cost ρ_μ(r). (a) Geman-McClure: 맨 위 곡선은 거의 포물선입니다(μ가 큼). μ가 줄어들수록 곡선이 눌려 robust한 모양이 됩니다. (b) Truncated least squares: μ가 작으면 넓고 거의 convex한 그릇 모양입니다. μ가 커질수록 위가 평평하게 잘린 포물선으로 날카로워집니다. (논문 그림)](fig1.jpg)

Figure 1에서 각 패널의 화살표를 따라가 보세요. GNC가 곡선을 거쳐 가는 순서입니다.

**Geman-McClure (Eq. 4).**

```
ρ(r) = c̄²·r² / (c̄² + r²)        ρ_μ(r) = μ·c̄²·r² / (μ·c̄² + r²)
```

c̄가 모양을 정합니다. Cost는 c̄²에서 평평해집니다. Surrogate에서는 μ가 c̄²에 곱해지므로, μ가 크면 평평해지는 지점이 멀리 밀려납니다. μ → ∞이면 surrogate는 그냥 r²(convex)이고, μ = 1이면 진짜 GM cost입니다. 그래서 GNC-GM은 μ를 **줄여** 갑니다.

**Truncated least squares (Eq. 5, 6).**

```
ρ(r)   = r²  if r² ≤ c̄²,   c̄²  otherwise

ρ_μ(r) = r²                                  if r² ≤ μ/(μ+1)·c̄²
       = 2·c̄·|r|·√(μ(μ+1)) − μ·(c̄² + r²)     in between (the "bridge")
       = c̄²                                  if r² ≥ (μ+1)/μ·c̄²
```

Surrogate는 세 구간으로 이루어집니다. Residual이 작으면 포물선, 크면 상수, 그 사이는 둘을 매끄럽게 잇는 연결 구간(bridge)입니다. c̄ = 1, μ = 1로 숫자를 넣어 보면 연결 구간은 r²이 0.5부터 2까지입니다. r = 1에서 surrogate는 2·√2 − 2 ≈ 0.83으로, 진짜 TLS 값 1보다 조금 작습니다. 연결 구간의 양 끝에서는 포물선(0.5), 상수(1)와 정확히 만납니다.

μ가 0에 가까우면 연결 구간이 거의 모든 residual을 덮고, 그 곡률은 −2μ로 0에 가깝습니다. 그래서 cost가 거의 convex입니다. μ가 커지면 연결 구간이 r² = c̄² 한 점으로 줄어들고, 그것이 원래의 truncation입니다. 그래서 GNC-TLS는 μ를 **키워** 갑니다.

### 3단계: 첫 풀이와 첫 μ

**입력**은 측정, **출력**은 첫 추정값 x⁽⁰⁾와 μ의 시작값입니다.

모든 weight가 1에서 시작하므로 첫 변수 갱신은 일반 least squares 문제이고, non-minimal solver가 전역적으로 풉니다. Outlier가 있으니 이 첫 추정값은 좋지 않습니다. 그래도 괜찮습니다. 이 풀이의 역할은 residual이 얼마나 큰지 알려 주는 것뿐입니다. 이 풀이 뒤의 가장 큰 residual 제곱을 r²_max라고 하면, 논문은 다음과 같이 정합니다(Remark 5).

| | GNC-GM | GNC-TLS |
|---|---|---|
| 첫 μ | 2·r²_max / c̄² | c̄² / (2·r²_max − c̄²) |

왜 이 값일까요? 4단계의 식에 넣어 보면 이 값이 무엇을 해 주는지 알 수 있습니다(이 확인은 우리가 한 것이고, 논문에는 값만 나와 있습니다). TLS에서는 연결 구간의 위쪽 끝 (μ+1)/μ·c̄²이 정확히 2·r²_max가 됩니다. 지금까지 나온 모든 residual이 그 아래에 있으므로 **weight가 0에서 시작하는 측정이 하나도 없습니다.** GM에서는 가장 나쁜 측정의 weight가 (2/3)² ≈ 0.44이고 나머지는 그보다 큽니다. 두 경우 모두 반복이 일반 least squares에 가까운 상태에서 출발하고, 추정값이 나아질 기회를 얻기도 전에 버려지는 측정은 없습니다.

### 4단계: Weight 갱신

**입력**은 현재 x와 μ, **출력**은 새 weight입니다. Outlier가 걸러지는 곳이 이 단계입니다.

x를 고정하면 residual r̂ᵢ는 상수이고, weight는 각자 1차원 문제 `min over w ∈ [0, 1] of w·r̂ᵢ² + Φ(w)`를 풉니다. 답은 closed form으로 나옵니다(Proposition 3, 4).

| Cost | Residual 제곱이 r̂²인 측정의 weight |
|---|---|
| GNC-GM | w = ( μc̄² / (r̂² + μc̄²) )² |
| GNC-TLS, r̂²이 μ/(μ+1)·c̄²보다 작을 때 | w = 1 |
| GNC-TLS, r̂²이 (μ+1)/μ·c̄²보다 클 때 | w = 0 |
| GNC-TLS, 그 사이 | w = (c̄ / r̂)·√(μ(μ+1)) − μ |

TLS 규칙이 어디서 나오는지 보겠습니다(supplementary material). `w·r̂² + Φ(w)`를 w로 미분하면 `r̂² − μ(μ+1)/(μ+w)²·c̄²`입니다. w = 0에서 이 값이 이미 양수이면 weight를 올릴수록 비용만 늘어나므로 w = 0입니다. r̂² ≥ (μ+1)/μ·c̄²일 때가 정확히 그 경우입니다. w = 1에서도 아직 음수이면 weight는 허용된 최댓값을 택하므로 w = 1입니다. 그 사이에서는 미분을 0으로 두면 가운데 식이 나옵니다.

c̄ = 1로 두고 숫자를 넣어 보면 이렇습니다.

| | Residual 0.5 | Residual 1 | Residual 3 |
|---|---|---|---|
| GNC-GM, μ = 100 | 0.995 | 0.98 | 0.84 |
| GNC-GM, μ = 1 | 0.64 | 0.25 | 0.01 |
| GNC-TLS, μ = 0.01 | 0.19 | 0.09 | 0.02 |
| GNC-TLS, μ = 1 | 1 | 0.41 | 0 |
| GNC-TLS, μ = 100 | 1 | 0.50 | 0 |

GNC가 거쳐 가는 순서대로 행을 읽으면 됩니다. GM은 모든 weight가 1 근처인 상태에서 시작해 매끄럽게 줄어드는 형태로 끝납니다. TLS는 모든 weight가 작지만 0은 아닌 상태에서 시작해(solver에는 비율만 중요합니다) 분명한 판정으로 끝납니다. Inlier는 1, outlier는 0이고, residual이 정확히 임계값 위에 놓인 측정만 소수 weight를 받습니다.

### 5단계: 변수 갱신

**입력**은 weight, **출력**은 새 추정값 x입니다. Weight를 고정하면 다시 outlier가 없는 문제이므로 global solver가 있습니다.

```
x = argmin over x of   Σᵢ wᵢ · r²(yᵢ, x)        (Eq. 9)
```

벌점 Φ는 x와 무관하므로 빠집니다. 논문은 응용마다 다른 non-minimal solver를 썼습니다.

| 문제 | Residual | 내부 global solver |
|---|---|---|
| Point cloud registration | 옮긴 점과 대응점 사이의 거리 | Horn's method (closed form) |
| Mesh registration | 옮긴 점과 대응하는 점, 선, 면 사이의 거리 | Briales와 Gonzalez-Jimenez의 certifiably optimal SDP relaxation |
| Pose graph optimization | 두 node의 상대 pose와 측정된 상대 pose의 차이 | SE-Sync |
| Shape alignment | 2D feature와 투영한 3D 모델 점 사이의 영상 위 거리 | 이 논문이 새로 제안한 sum-of-squares relaxation |

**새로 만든 solver.** GNC에는 non-minimal solver가 필요한데, shape alignment에는 그런 solver가 없었습니다. Shape alignment는 weak perspective projection 아래에서 2D 영상 feature로부터 3D 모델의 scale s, rotation R, 2D translation t를 추정하는 문제입니다(모델을 회전시키고, 깊이를 버리고, 크기를 조절한 뒤 옮깁니다). Weighted 문제는 다음과 같습니다(Eq. 15).

```
min over s > 0, R, t of   Σᵢ wᵢ · ‖ zᵢ − s·Π·R·Bᵢ − t ‖²
```

zᵢ는 2D feature, Bᵢ는 3D 모델 점이고, Π는 앞의 두 좌표만 남깁니다. 저자들은 이 문제를 세 단계로 풉니다. 첫째, (s, R)이 정해지면 최적의 t는 closed form으로 나옵니다(feature의 가중 중심에서 모델의 가중 중심을 투영한 것을 뺀 값). 그래서 t를 소거합니다. 둘째, rotation을 unit quaternion q로 쓰고 v = √s·q로 정의합니다. 그러면 scale이 v의 길이가 되고, 단위 길이 제약이 사라지며, 비용은 제약 없는 변수 4개에 대한 4차 다항식 f(v)가 됩니다(Eq. 16). 셋째, sum-of-squares (SOS) programming으로 relaxation합니다. f(v) − γ를 다항식 제곱의 합으로 쓸 수 있는 가장 큰 수 γ를 찾는 것입니다(Eq. 17). 제곱의 합은 음수가 될 수 없으므로 γ는 f의 하한이고, γ를 찾는 문제는 작은 SDP입니다. 저자들은 실제로 relaxation이 항상 정확했고, 데스크톱 컴퓨터(Matlab, GloptiPoly 3)에서 한 번 푸는 데 약 80 ms가 걸린다고 보고합니다. 풀고 나면 s = ‖v‖²이고 R은 v/‖v‖에 해당하는 rotation입니다.

### 6단계: Non-convexity 높이기와 종료

| | GNC-GM | GNC-TLS |
|---|---|---|
| 갱신 | μ ← μ / 1.4 | μ ← 1.4·μ |
| 종료 | μ < 1 | Σ wᵢ·r̂ᵢ²가 수렴 |

μ 값 하나마다 변수 갱신 한 번, weight 갱신 한 번만 수행합니다. 사용자가 정해 줘야 하는 값은 c̄ 하나이고, inlier에서 나올 수 있는 가장 큰 오차로 둡니다.

이 schedule은 모든 실험에서 나타나는 결과 하나를 설명해 줍니다. GNC의 iteration 수가 outlier 비율과 거의 무관하다는 것입니다. GM에서 2·r²_max/c̄²부터 1까지 1.4배씩 내려가려면 log(2·r²_max/c̄²) / log(1.4)번이 필요합니다. 첫 풀이에서 가장 나쁜 residual이 c̄의 10배라면 log(200)/log(1.4) ≈ 16번입니다(우리가 계산한 값입니다). 횟수는 가장 나쁜 residual이 c̄에 비해 얼마나 큰지에 달려 있고, 틀린 측정이 몇 개인지와는 상관이 없습니다.

알고리즘 전체를 논문의 순서대로 쓰면 다음과 같습니다.

```
w ← 1 for all i
x ← global_solve(w)                  # plain least squares
μ ← first μ from r²_max
repeat:
    w ← weight_update(residuals(x), μ)
    x ← global_solve(w)              # weighted least squares
    μ ← 1.4·μ   (TLS)   or   μ / 1.4   (GM)
until stop
```

무작위 sampling이 없으므로 같은 입력에는 항상 같은 출력이 나옵니다. 논문은 이 결정론적(deterministic) 성질을 RANSAC 대비 장점의 하나로 꼽습니다.

## 예시로 따라가기

**1부. 숫자 다섯 개로 보는 GNC-TLS.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 벽까지의 거리를 다섯 번 측정해 2.0, 2.1, 1.9, 2.0, 9.0 m를 얻었습니다. Inlier의 오차는 c̄ = 0.5 m 이내라고 봅니다. 여기서 "global solver"는 가중 평균입니다. 수식과 배율 1.4는 논문의 것을 그대로 썼습니다.

| Round | μ | 정상 측정 네 개의 weight | 9.0의 weight | 추정값 |
|---|---|---|---|---|
| 0 | – | 1, 1, 1, 1 | 1 | 3.40 m |
| 1 | 0.0040 | 0.019, 0.020, 0.017, 0.019 | 0.0017 | 2.16 m |
| 2 | 0.0056 | 0.23, 0.66, 0.14, 0.23 | 0 | 2.04 m |
| 3 | 0.0078 | 1, 0.75, 0.31, 1 | 0 | 2.01 m |
| 8 | 0.042 | 1, 1, 1, 1 | 0 | 2.00 m |

눈여겨볼 점은 세 가지입니다. Round 0에서 단순 평균은 3.40 m이므로 r²_max = 5.6²이고, 첫 μ는 0.25 / (2·31.36 − 0.25) = 0.004입니다. Round 1에서는 weight가 전부 아주 작지만, 가중 평균에서 중요한 것은 비율입니다. 잘못된 측정은 정상 측정보다 약 11배 덜 신뢰받고, 그것만으로 추정값이 3.40 m에서 2.16 m로 움직입니다. Round 2부터는 잘못된 측정이 연결 구간의 위쪽 경계를 넘어서 weight가 정확히 0이 되고, 남은 round에서는 어느 측정이 완전한 inlier인지만 정리됩니다. 벽이 2 m 근처에 있다고 미리 알려 준 사람은 아무도 없습니다.

Round 1의 계산을 측정값 2.0 m에 대해 풀어 쓰면 이렇습니다. 3.40 m에 대한 residual이 1.4이므로 w = (0.5 / 1.4)·√(0.004·1.004) − 0.004 = 0.357·0.0634 − 0.004 ≈ 0.019입니다. 측정값 9.0 m는 residual이 5.6이므로 w = (0.5 / 5.6)·0.0634 − 0.004 ≈ 0.0017입니다.

**2부. 논문의 실제 사례: point cloud를 자동차 mesh에 정합하기.** "car-2" mesh 모델에서 point cloud를 뽑고, 무작위 rotation과 translation으로 옮긴 뒤 Gaussian noise(σ = 0.05)를 더합니다. 후보 correspondence는 200개이고, point-to-point 40개, point-to-line 80개, point-to-plane 80개로 구성됩니다. 이 실험에서는 그중 70%가 틀렸으므로 맞는 것은 60개 정도뿐입니다.

![Figure 3(d)–(f). Outlier가 70%인 mesh registration. (d) Point cloud(짙은 파랑)와 mesh(하늘색), 그리고 후보 correspondence. 초록 선이 inlier, 빨간 선이 outlier입니다. (e) GNC-TLS는 point cloud를 mesh에 맞게 정렬합니다. (f) RANSAC은 틀린 pose를 내놓아 point cloud가 mesh와 어긋나 기울어져 있습니다. (논문 그림)](fig2.jpg)

| 단계 | 일어나는 일 |
|---|---|
| 입력 | Correspondence 200개, 그중 약 140개가 틀렸습니다(패널 d의 빨간 선) |
| 첫 풀이 | 모든 weight가 1입니다. SDP solver는 200개 전부에 가장 잘 맞는 pose를 돌려줍니다. 틀린 pose이지만 r²_max를 알 수 있습니다 |
| GNC round | Residual이 아주 큰 correspondence부터 weight를 잃습니다. Pose가 매번 조금씩 깨끗해지므로 다음 residual은 더 잘 갈립니다 |
| 출력 | Weight가 0 또는 1이 되고, pose는 point cloud를 mesh에 맞춥니다(패널 e) |
| 같은 입력에 RANSAC | Minimal solver를 쓰려면 한 번에 맞는 correspondence 12개를 뽑아야 합니다. Outlier가 70%이면 10,000번을 시도해도 그런 일이 거의 일어나지 않고, 결과는 틀립니다(패널 f) |

논문이 보여 주는 것은 입력(d)과 두 출력(e, f)뿐입니다. 가운데 행들은 알고리즘의 구조상 일어나는 일을 설명한 것이고, RANSAC에 대한 설명은 우리의 해석입니다. 논문이 보고한 결과는 이 문제에서 RANSAC이 outlier 50%에서 무너지고 GNC는 80%까지 버틴다는 것입니다.

RANSAC 행은 표준 공식으로 정확히 계산해 볼 수 있습니다(논문에 없는, 우리가 한 계산입니다). Outlier가 70%일 때 무작위로 뽑은 correspondence 12개가 모두 맞을 확률은 0.3¹² ≈ 5·10⁻⁷입니다. 99% 신뢰도를 얻으려면 약 900만 번을 뽑아야 하는데 상한은 10,000번입니다. Outlier가 50%이면 확률이 0.5¹² ≈ 2.4·10⁻⁴이고 약 19,000번이 필요해서 이미 상한을 넘습니다. 논문에서 RANSAC이 무너지는 outlier 비율과 맞아떨어집니다.

## 결과

**실험 구성.** 문제는 네 가지이고 outlier는 모두 인공적으로 만들었습니다. Registration과 shape alignment의 metric은 rotation 오차와 translation 오차이고, pose graph의 metric은 average trajectory error(추정한 pose가 실제 pose에서 평균적으로 얼마나 떨어져 있는지)입니다. Baseline은 RANSAC, ADAPT(마찬가지로 non-minimal solver를 쓰는 adaptive trimming 방법), TEASER(point cloud 전용 global solver), shape alignment용인 Zhou의 convex relaxation이고, pose graph에서는 g2o(robust하지 않음), DCS (dynamic covariance scaling), PCM (pairwise consistent measurement set maximization)을 씁니다.

| 문제 | 데이터와 outlier | Baseline 설정 |
|---|---|---|
| Point cloud registration | 단위 정육면체 안에 들어가도록 크기를 맞춘 Bunny, correspondence 100개, inlier noise σ = 0.01, outlier는 무작위 점으로 교체, 20회, outlier 60–95% | RANSAC: Horn의 3-point solver, 최대 1,000 iteration, 신뢰도 99%, 이후 consensus set으로 다듬기 |
| Mesh registration | PASCAL+ "car-2", correspondence 200개, noise σ = 0.05, 20회, 10–90% | RANSAC: 12-point solver, 최대 10,000 iteration, 신뢰도 99% |
| Pose graph optimization | INTEL과 CSAIL. Odometry는 그대로 두고 무작위 pose 쌍 사이에 무작위 loop closure를 추가, 10회, 10–90% | DCS는 Φ ∈ {1, 10, 100}, PCM은 임계값 {5%, 10%, 15%}를 시험하고 가장 좋은 설정만 그래프에 표시 (DCS 100, PCM 5%) |
| Shape alignment | FG3DCar의 영상 600장 전부, ground-truth 3D 모델과 2D landmark, 무작위로 틀린 대응, 10–80% | RANSAC: 4-point solver(논문의 SOS solver), 최대 100 iteration, 신뢰도 99% |

**방법별로 무너지는 지점 (논문에 적힌 내용)**

| 문제 | GNC가 견디는 범위 | Baseline |
|---|---|---|
| Point cloud registration | 90% 미만 (RANSAC, GNC, ADAPT 모두 90%에서 무너집니다) | TEASER가 더 robust하지만 큰 문제에서는 5분 넘게 걸리고 다른 registration 문제로 확장되지 않습니다 |
| Mesh registration | 80% | RANSAC은 50%에서 무너집니다 |
| Pose graph optimization | 40%까지 영향이 없고 70–80%까지 쓸 만합니다. CSAIL에서 GNC-TLS는 90%까지 robust합니다 | g2o는 전 구간에서 나쁘고, DCS와 PCM은 오차가 꾸준히 커집니다 |
| Shape alignment | 70% | RANSAC은 60%에서 무너지고, Zhou의 convex relaxation은 빠르게 나빠집니다 |

**Point cloud registration.** Figure 2(a)를 보면 "90%에서 무너진다"가 무슨 뜻인지 알 수 있습니다. 이런 box plot에서 상자 안의 선은 여러 번 실행한 결과의 중앙값이고, 상자에는 가운데 절반이 들어가며, "+"는 따로 떨어진 실행 하나하나입니다.

![Figure 2(a). Bunny에서의 point cloud registration. Outlier 비율에 따른 rotation 오차(도, 로그 축)입니다. 80%까지는 다섯 방법 모두 중앙값이 1° 아래입니다. 90%에서는 RANSAC(빨강), GNC-GM(하늘색), GNC-TLS(자홍), ADAPT(파랑)의 상자가 100°까지 늘어나는데, 실패한 실행이 많다는 뜻입니다. TEASER(초록)는 95%에서도 1°와 2° 사이에 머뭅니다. (논문 그림)](fig7.jpg)

![Figure 2(c). Point cloud registration에서 outlier 비율에 따른 iteration 수(로그 축). RANSAC(빨강)은 60%에서 약 100번이던 것이 90%부터는 상한인 1,000번에 닿습니다. GNC-GM(하늘색)과 GNC-TLS(자홍)는 어느 outlier 비율에서든 수십 번에 머뭅니다. (논문 그림)](fig4.jpg)

**Outlier 80%일 때 point cloud registration의 속도**

| 방법 | 평균 실행 시간 |
|---|---|
| RANSAC | 218 ms |
| GNC-GM | 22 ms |
| GNC-TLS | 23 ms |

**Mesh registration.** Figure 3(a)는 위 예시의 정량적인 결과입니다.

![Figure 3(a). car-2에서의 mesh registration. Rotation 오차(도, 로그 축)입니다. RANSAC(빨강)은 처음부터 조금 나쁘고, 50%부터 올라가서 70–80%에서는 대략 10–20°에 이릅니다. GNC-TLS(자홍), GNC-GM(하늘색), ADAPT(파랑)는 80%까지 1°에 한참 못 미치고 90%에서야 퍼집니다. (논문 그림)](fig8.jpg)

**Pose graph optimization.** 아래 표의 값은 Figure 4(a)에서 읽은 중앙값이고 대략적인 값입니다.

| 방법 | INTEL, 10% / 50% / 80% (m) | INTEL, 90% (m) |
|---|---|---|
| g2o | ≈ 1.4 / 5.3 / 7.7 | ≈ 8 |
| PCM (5%) | ≈ 0.8 / 2.5 / 6 | ≈ 6.5 |
| DCS (100) | ≈ 0.7 / 2.2 / 2.7 | ≈ 3.4 |
| ADAPT | ≈ 0.2 / 0.7 / 2.2 | ≈ 3.4 |
| GNC-GM | ≈ 0.2 / 0.5 / 1.8 | ≈ 2.5 |
| **GNC-TLS** | **≈ 0.2 / 0.3 / 0.6** | **≈ 1.2** |

![Figure 4(a). INTEL에서의 pose graph optimization. 틀린 loop closure의 비율에 따른 average trajectory error입니다. g2o(검정)와 PCM(빨강)은 수 m까지 커집니다. GNC-TLS(자홍)는 전 구간에서 그래프 바닥 근처에 머뭅니다. (논문 그림)](fig3.jpg)

![Figure 4(b). CSAIL에서의 같은 실험. g2o(검정)는 처음부터 수 m이고 50%부터는 대략 8–12 m입니다. GNC-TLS(자홍)는 90%까지 약 2 m 이내에 머물고, GNC-GM(하늘색)과 ADAPT(파랑)는 70%부터 상자가 길어집니다. (논문 그림)](fig9.jpg)

![Figure 4(c). CSAIL에서의 풀이 시간(로그 축). g2o(검정)와 DCS(노랑)는 1초에 훨씬 못 미치고 PCM(빨강)은 1초 정도입니다. GNC-TLS(자홍)는 수십 초, GNC-GM(하늘색)은 최대 백여 초, ADAPT(파랑)는 outlier 비율이 높을 때 수백 초가 걸립니다. (논문 그림)](fig5.jpg)

**Shape alignment.**

![Figure 5(a). FG3DCar에서의 shape alignment. Rotation 오차(도, 로그 축)입니다. Zhou의 방법(검정)은 outlier 비율에 따라 꾸준히 올라갑니다. RANSAC(빨강)은 60%부터 상자가 길어지고 80%에서는 아주 길어집니다. GNC-GM(하늘색), GNC-TLS(자홍), ADAPT(파랑)는 70%까지 같은 낮은 중앙값을 유지하고, 80%에서는 GNC-TLS도 위로 퍼집니다. "+" 표시가 많은 것은 영상이 600장이기 때문입니다. (논문 그림)](fig10.jpg)

![Figure 5(d)–(f). Outlier가 70%인 shape alignment. 노란 뼈대는 추정한 pose로 투영한 3D 자동차 모델입니다. (d) GNC-GM은 뼈대를 차 위에 정확히 올립니다. (e) RANSAC의 결과는 밀리고 찌그러져 있습니다. (f) Zhou의 방법은 모델이 작은 덩어리로 쪼그라듭니다. (논문 그림)](fig6.jpg)

이 숫자는 이렇게 읽으면 됩니다.

- **Iteration 수가 RANSAC에 대한 가장 강한 반론입니다.** RANSAC의 iteration은 outlier 비율에 따라 매우 빠르게 늘고 ADAPT는 선형으로 늘지만, GNC는 거의 일정합니다. μ schedule이 outlier 개수와 무관하기 때문입니다(6단계).
- **"무너진다"는 중앙값이 아니라 퍼짐에 관한 말입니다.** Figure 2(a)의 90%에서 GNC와 RANSAC의 중앙값은 아직 몇 도 수준이지만 상자는 100°까지 올라갑니다. 네 번에 한 번 실패하는 방법은 로봇에 쓰기에는 무너진 것입니다.
- **GNC가 모든 문제에서 가장 robust한 것은 아닙니다.** Point cloud registration에서 TEASER는 GNC가 무너지는 90% 이상에서도 동작합니다. GNC의 장점은 범용성과 속도입니다.
- **Pose graph에서는 GNC-TLS가 비교한 방법 가운데 가장 정확합니다.** 논문은 두 데이터셋 모두에서 GNC-TLS가 다른 방법을 "압도한다"고 표현합니다. INTEL에서 GNC-GM과 ADAPT는 약 40%까지는 비슷하다가 그 뒤로 뒤처집니다.
- **그 정확도의 대가는 시간입니다.** Figure 4(c)에서 읽으면 GNC-TLS는 CSAIL에서 대략 15–30 s가 걸리고, g2o와 DCS는 1초에 한참 못 미칩니다. Round마다 SE-Sync를 호출하기 때문입니다. 그래도 outlier 비율이 높을 때는 GNC-GM과 ADAPT보다 빠릅니다. 이 시간 비교에서는 모든 방법을 C++로 구현했습니다.
- **DCS와 PCM에는 가장 좋은 파라미터를 줬습니다.** 논문은 두 방법이 파라미터 선택에 "꽤 민감하다"고 적고 가장 좋은 설정만 그렸습니다. 따라서 GNC와의 차이는 튜닝이 부족해서 생긴 것이 아닙니다.
- **Point cloud registration에서 GNC-GM은 사실상 Fast Global Registration과 같습니다.** 저자들도 그렇게 적었습니다. 이 논문의 기여는 같은 방법을 non-minimal solver가 있는 곳이면 어디든 쓸 수 있게 했다는 데 있습니다.

## 한계

- **보장이 없습니다.** 저자들은 GNC의 전역 최적성을 보장할 수 없다고 분명히 밝힙니다. 어떤 조건에서 전역 최적해로 수렴하는지는 future work로 남겼습니다.
- **"초기값이 필요 없다"는 말은 내부 solver에 달려 있습니다.** Weighted 문제를 매번 전역적으로 풀기 때문에 성립하는 주장입니다. 대부분의 SLAM back-end처럼 내부에 Gauss–Newton을 쓰면, GNC는 수렴 영역을 넓혀 줄 뿐 초기값이 필요하다는 사실은 그대로입니다. 이 부분은 우리의 해석이고, 논문은 global 내부 solver만 실험했습니다.
- **Outlier가 무작위뿐입니다.** 틀린 correspondence와 틀린 loop closure를 무작위로 만들었으므로 서로 어긋납니다. Perceptual aliasing은 서로 일치하는 틀린 측정을 무더기로 만들어 내는데, 더 어려운 이 경우는 실험하지 않았습니다.
- **c̄를 알아야 합니다.** 임계값은 inlier에서 예상되는 최대 오차로 정합니다. c̄를 잘못 잡았을 때의 실험도, 배율 1.4를 바꾼 실험도 없습니다.
- **입력이 작거나 이상적입니다.** Registration은 correspondence 100개 또는 200개를 씁니다. Shape alignment는 실제 detector가 아니라 ground-truth 2D landmark에 틀린 대응을 인위적으로 섞어서 씁니다.
- **Pose graph 실험에서 odometry (주행 거리 추정)는 오염시키지 않았습니다.**
- **내부 solver의 비용.** Round마다 global 풀이를 한 번씩 합니다. Horn's method라면 싸지만 SE-Sync나 SDP라면 비쌉니다.
- **실행 시간 보고가 고르지 않습니다.** Point cloud에 대한 실행 시간 숫자 하나(outlier 80%)와 CSAIL의 시간 그래프 하나가 전부입니다. Mesh registration과 shape alignment는 iteration 수만 보고합니다.
- **TLS와 GM의 차이를 분석하지 않습니다.** Pose graph에서는 GNC-TLS가 낫고 다른 문제에서는 둘이 비슷한데, 어느 쪽을 골라야 하는지에 대한 기준은 없습니다.

## 궁금할 만한 질문

**Q. g2o나 Ceres에서 이미 쓰고 있는 robust kernel과 무엇이 다른가요?**
Robust kernel은 첫 iteration부터 non-convex cost를 그대로 적용하고 초기값에서 Gauss–Newton step을 밟아 가므로, 초기값에서 가장 가까운 골짜기에 멈춥니다. GNC는 convex한 버전의 cost에서 출발해 non-convexity를 점차 되살리고, (이 논문에서는) weighted 문제를 매번 전역적으로 풉니다. Weight라는 대상 자체는 양쪽이 같습니다. 다른 것은 어려움을 들여오는 순서와 내부 단계의 solver입니다.

**Q. Outlier가 늘면 RANSAC은 느려지는데 GNC는 왜 그렇지 않나요?**
RANSAC은 outlier가 하나도 없는 부분집합을 뽑아야 합니다. 3-point solver에 outlier가 80%이면 한 번 뽑을 때의 성공 확률이 0.2³ = 0.008이므로 99% 신뢰도에는 약 570번이 필요하고, 90%이면 약 4,600번이 필요합니다(표준 공식으로 우리가 계산한 값이고, 논문은 RANSAC의 상한을 1,000번으로 둡니다). GNC는 sampling을 하지 않습니다. 정해진 μ schedule을 따라갈 뿐이고, 그 길이는 outlier 개수가 아니라 가장 나쁜 residual의 크기에 달려 있습니다. Figure 2(c)의 평평한 선이 그것입니다.

**Q. TLS와 GM 중 무엇을 써야 하나요?**
논문은 기준을 제시하지 않습니다. 실험에서 registration과 shape alignment는 둘이 비슷하고, pose graph에서는 GNC-TLS가 확실히 더 정확하고 빠릅니다. TLS는 weight가 정확히 0 또는 1로 끝나므로 inlier 집합이 명시적으로 나오고, c̄가 "inlier의 최대 오차"라는 직접적인 의미를 갖습니다. SLAM back-end에서 TLS가 흔히 쓰이게 된 이유가 이것이라고 우리는 해석합니다.

**Q. c̄는 어떻게 정하나요?**
논문은 inlier에서 예상되는 최대 오차로 두라고 하고, 자세한 내용은 같은 그룹의 이전 논문을 참고하라고 합니다. 흔히 쓰는 방법(이 논문의 내용은 아닙니다)은 측정 노이즈에서 유도하는 것입니다. Residual을 표준편차로 정규화했다면 c̄는 몇 시그마 정도입니다. 너무 작으면 좋은 측정이 버려지고, 너무 크면 가벼운 outlier가 남습니다. 이 민감도에 대한 실험은 논문에 없습니다.

**Q. 내부 solver가 Gauss–Newton 같은 local solver뿐이면 어떻게 되나요?**
반복 자체는 그대로 돌아가고, 초반 단계가 거의 convex이므로 점진적인 schedule도 여전히 도움이 됩니다. 하지만 "초기값이 필요 없다"는 논문의 주장은 weighted 문제를 매번 전역적으로 푼다는 데 기대고 있고, 그 성질은 사라집니다. 논문은 이 경우를 실험하지 않았고, 이 설명은 우리의 해석입니다.

**Q. GNC가 아무 표시 없이 실패할 수도 있나요?**
있습니다. 최종 weight가 옳다는 증명서는 없습니다. Bunny의 outlier 90%에서는 GNC의 여러 실행이 100° 가까운 rotation 오차를 내는데, 알고리즘은 아무 이상도 보고하지 않습니다. 경고가 필요하면 직접 더해야 합니다. 예를 들어 inlier로 남은 측정이 몇 개인지 확인하거나, 받아들인 집합에 consistency check를 하는 방법이 있습니다.

**Q. 직접 돌려 보려면 무엇이 필요한가요?**
내 weighted least squares 문제를 푸는 solver, 거기서 나오는 residual, c̄ 값, 그리고 6단계의 열 줄입니다. 논문은 코드 공개 여부를 언급하지 않습니다. Pose graph나 factor graph라면 직접 짤 필요가 없습니다. GTSAM에 GNC optimizer가 들어 있습니다.

## 실전 관점

**주차 스택에서의 위치.** 두 곳입니다. Back-end에서는 GNC-TLS가 loop closure를 안전하게 만드는 기본 선택지이고, GTSAM에 바로 쓸 수 있는 optimizer로 들어 있습니다. Front-end를 보면, Sensors 2023의 AVM SLAM은 이미 weighted GICP 정합을 풀고 있고 이것은 GNC의 변수 갱신과 형태가 같습니다. GNC가 더해 주는 것은 원칙 있는 weight 갱신입니다. 왜곡이 큰 원거리 픽셀이나 이미 움직인 차 위에 잡힌 correspondence는, 손으로 맞춘 제거 규칙 없이도 residual에 따라 weight가 0으로 내려갑니다.

**실제 차에서 문제가 될 부분.**

- **서로 일치하는 outlier.** 주차장은 기둥과 주차선의 반복입니다. 비슷하게 생긴 통로 사이의 틀린 loop closure는 서로 일치하고, 이렇게 일관된 틀린 edge 무리가 다수를 차지하면 inlier로 남을 수 있습니다.
- **흔히 쓰는 내부 solver는 local입니다.** GICP와 Gauss–Newton back-end는 global solver가 아니므로 "초기값이 필요 없다"는 성질을 잃습니다. 대개 그렇듯 odometry에서 초기값을 얻어야 합니다.
- **c̄ 하나로는 부족합니다.** AVM 왜곡 오차는 차에서 멀어질수록 커집니다. 임계값 하나로는 먼 곳에서는 너무 엄격하고 가까운 곳에서는 너무 느슨합니다.
- **실행 시간.** Pose graph 하나에 수십 초라면 loop closure가 들어올 때마다 돌리기에는 괜찮지만 매 frame 돌릴 수는 없습니다.

**일주일 안에 해 볼 실험.** 녹화해 둔 주차장 pose graph를 하나 가져옵니다. 틀린 loop closure를 10–60% 넣되 두 종류로 넣습니다. 하나는 무작위이고, 다른 하나는 aliasing을 흉내 낸 것입니다(기둥 i를 기둥 i+1에 대응시키고, 한 무리 전체에 같은 어긋남을 줍니다). GTSAM에서 Levenberg–Marquardt, DCS, PCM, GNC-TLS를 비교하고, Figure 4(a)처럼 outlier 비율에 따른 trajectory 오차를 그립니다. 눈여겨볼 것은 aliasing 쪽 곡선입니다.

**논문 아이디어.** GNC-TLS 안에서 c̄ 하나 대신 correspondence마다 다른 임계값 c̄ᵢ를 쓰고, 그 값을 AVM 왜곡 모델에서 가져옵니다. 원거리 점에는 근거리 점보다 큰 inlier 오차를 허용하는 것입니다. AVM SLAM용 weighted GICP 방식을 곧바로 확장하는 주제입니다. Weight가 기하 구조만으로 고정되지 않고, 왜곡 모델과 데이터를 함께 반영하게 됩니다.

**2026년의 독자가 가져갈 것.** Weighted 문제를 풀 수 있다면 몇 줄만 더해서 robust하게 만들 수 있고, GNC가 어디에나 쓰이는 이유가 그것입니다. 다만 약점 두 가지는 알아 두어야 합니다. 증명서가 없고, outlier끼리 서로 짜고 들어오지 않는다고 가정합니다. 높은 확률이 아니라 증명이 필요하다면 certifiable한 내부 solver나 PCM 같은 consistency check와 함께 쓰는 것이 좋습니다.

## 용어 정리

- **Outlier**: 모델에 전혀 맞지 않는 측정. 대개 data association이 틀려서 생깁니다.
- **Truncated least squares (TLS)**: 임계값 c̄까지는 r²이고 그 뒤로는 일정한 robust cost.
- **Geman-McClure (GM)**: residual이 작을 때는 r²처럼 커지다가 c̄²에서 평평해지는 매끄러운 robust cost.
- **Black–Rangarajan duality**: robust cost가 weighted least squares에 weight에 대한 페널티(outlier process)를 더한 것과 같다는 성질.
- **Outlier process Φ(w)**: weight를 낮출 때 내는 벌점. TLS에서는 측정을 완전히 끄는 비용이 정확히 c̄²입니다.
- **Graduated non-convexity (GNC)**: convex surrogate를 먼저 풀고, 직전 해에서 출발하면서 surrogate를 실제 non-convex cost 쪽으로 조금씩 옮겨 가는 방법.
- **Non-minimal solver**: 모든 측정을 쓰는 global solver(Horn's method, SE-Sync). RANSAC 안에서 쓰는 minimal solver와 대비됩니다.
- **제어 변수 μ**: surrogate가 얼마나 non-convex한지를 정하는 값.
