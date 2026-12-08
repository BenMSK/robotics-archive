> **TL;DR** 실시간 3D Gaussian Splatting SLAM은 카메라를 feature matching으로 추적하거나 G-ICP로 추적합니다. 앞의 방식은 무늬 없는 벽에서, 뒤의 방식은 평평한 바닥에서 실패합니다. Spectral GS-SLAM은 G-ICP로 추적하면서 매 프레임 Hessian의 eigenvalue를 확인하고, 정보가 부족한 방향에만 계산이 가벼운 ORB feature 기반 pose 추정을 더합니다. TUM RGB-D의 "no structure"와 "no texture" 장면 양쪽에서 추적을 끝까지 유지한 실시간 방법은 이 방법뿐이고, 속도는 40 FPS입니다(바닥에 포스터를 깐 장면에서 오차 7.79 cm, GS-ICP SLAM은 194.93 cm). 대신 일반 장면에서는 정확도를 조금 잃습니다.

| 한눈에 보기 | |
|---|---|
| **과제** | 기하 구조가 없는 곳(평평한 바닥)과 texture가 없는 곳(무늬 없는 벽) 모두에서 실시간 3DGS-SLAM tracker가 추적을 유지하게 하기 |
| **입력 → 출력** | RGB-D 프레임 → 프레임별 카메라 pose, 그리고 손대지 않은 mapper가 만드는 3D Gaussian 지도 |
| **핵심 아이디어** | G-ICP를 돌리고, Hessian의 eigen-direction 가운데 eigenvalue가 최댓값의 1/200보다 작은 방향에만 ORB 프레임 간 pose의 정보를 더합니다. 더하는 양은 Gaussian에서 읽은 planarity score로 조절합니다 |
| **실험 환경** | TUM RGB-D structure/texture 시퀀스, Replica 8개 장면, 표준 TUM 시퀀스 3개. i9-13900K + RTX 4090 |
| **대표 결과** | 두 종류의 장면 모두에서 pose의 100%를 추적하고 40.14 FPS. Photo-SLAM은 68.4%, GS-ICP SLAM은 41.0% |
| **코드** | 논문에 언급 없음 |

## 왜 이 논문인가

포스터가 깔린 평평한 바닥을 카메라가 내려다본다고 해 봅시다. 볼거리는 많지만 기하학적으로는 평면 하나입니다. 이번에는 가운데가 꺾인 하얀 벽을 생각해 봅시다. 형상은 분명한데 무늬가 없습니다. 한 종류의 단서에만 기대는 SLAM은 이 둘 중 한 곳에서 실패합니다.

이 논문은 robust SLAM에서 계속 마주치게 될 패턴을 작고 깔끔하게 보여 줍니다. **첫 번째 정보원이 보지 못하는 곳에만 두 번째 정보원을 더한다**는 것입니다. 여기서는 첫 번째가 기하(ICP)이고 두 번째가 영상 feature이지만, 수식 자체는 어떤 센서에서 온 정보인지를 가리지 않습니다.

미묘한 사실 하나도 설명해 줍니다. Gaussian 지도를 쓰면 일반 point cloud를 쓸 때보다 ICP degeneracy (퇴화)가 더 심해집니다. 언젠가 차에 3DGS 지도를 올린다면 알아 두어야 할 내용입니다.

## 먼저 알아둘 것

- **3D Gaussian Splatting (3DGS).** 장면을 작은 3D Gaussian, 즉 경계가 부드러운 타원체 여러 개로 저장합니다. Gaussian마다 mean(위치), covariance(크기와 모양), 색, opacity가 있습니다. 이들을 rendering하면 사실적인 영상을 빠르게 얻습니다. Mapper thread는 rendering 결과가 카메라 영상과 맞도록 Gaussian을 계속 조정합니다.
- **ICP와 G-ICP.** ICP는 새 scan을 지도에 정합하는 방법입니다. 각 점을 가장 가까운 점과 짝짓고, 그 쌍들이 가까워지는 pose를 푸는 과정을 반복합니다. Generalized ICP (G-ICP)는 점 대신 작은 국소 분포끼리 맞춥니다. 각 쌍에는 covariance의 역행렬이 가중치로 붙으므로, 그 쌍이 가장 확실한 방향으로 가장 크게 기여합니다.
- **Hessian과 degeneracy.** Pose에는 미지수가 여섯 개 있습니다. Pose를 풀 때 6×6 행렬 H, 즉 Hessian이 나옵니다. H의 eigenvector 여섯 개는 서로 독립인 움직임 방향 여섯 개이고, 각 eigenvalue는 대응점들이 그 방향에 대해 정보를 얼마나 주는지를 나타냅니다. Eigenvalue가 0에 가깝다면 "카메라가 이 방향으로 움직였는지 데이터로는 알 수 없다"는 뜻입니다. 이것이 degeneracy입니다.
- **작은 eigenvalue가 해로운 이유.** Solver가 한 eigen-direction으로 움직이는 양은, 데이터가 그 방향으로 당기는 힘을 eigenvalue로 나눈 값입니다. 아주 작은 수로 나누면 작은 노이즈가 큰 점프로 바뀝니다. Gauss-Newton의 표준적인 해석이고, 그래서 약한 방향은 단순히 "모르는 채로" 남는 것이 아니라 노이즈로 채워집니다.
- **Condition number.** 가장 큰 eigenvalue를 가장 작은 eigenvalue로 나눈 값입니다. 이 값이 크면 어떤 방향이 다른 방향보다 훨씬 약하게 구속되어 있다는 뜻입니다.
- **ORB feature.** Binary descriptor를 쓰는 빠른 keypoint이고 ORB-SLAM에서 사용합니다. 두 영상 사이에서 matching하면 상대 pose를 구할 수 있습니다. 눈에 보이는 texture가 있어야 합니다.

## 문제

초기 3DGS-SLAM은 지도를 rendering해서 영상과 비교하는 방식으로 카메라를 추적했습니다. 정확하지만 느립니다. 실시간 시스템은 tracker를 고전적인 방법으로 바꿨고, 그 방법의 약점도 함께 물려받았습니다.

| Tracker | 시스템 | 이 논문에서 잰 속도 | 실패하는 곳 |
|---|---|---|---|
| Dense photometric | SplaTAM, MonoGS | 0.54, 1.89 FPS | 로봇에 쓰기에는 너무 느립니다 |
| ORB feature | Photo-SLAM | 31.48 FPS | 무늬 없는 면. Keypoint가 없어 추적을 놓칩니다 |
| Gaussian에 대한 G-ICP | GS-ICP SLAM | 67.90 FPS | 평평한 장면. Hessian이 ill-conditioned가 됩니다 |

![Figure 1. 왼쪽("No Texture"): 하얀 면에서 Photo-SLAM(주황)은 초반에 추적을 놓치고, 제안한 방법(파랑)은 정답(초록)을 따라갑니다. 오른쪽("No Structure"): 평평한 바닥에 포스터가 놓인 장면에서 GS-ICP SLAM(빨강)은 ill-conditioned 상태가 되어 한쪽 구석에서 무너지고, 제안한 방법은 한 바퀴를 끝까지 따라갑니다. (논문 그림)](fig1.jpg)

Figure 1에 두 가지 실패가 모두 나옵니다. 두 장면이 어떻게 생겼는지 봐 두세요. "No texture" 장면은 접힌 하얀 벽이고(형상은 풍부하지만 아무것도 인쇄되어 있지 않습니다), "no structure" 장면은 바닥에 테이프로 붙인 포스터들입니다(인쇄된 무늬는 많지만 평면 하나입니다).

**평평한 바닥에서 ICP가 무너지는 이유.** 표면의 모든 점이 같은 normal을 가집니다. Scan을 평면에 맞추면 평면으로부터의 높이와 기울기는 정해집니다. 하지만 평면을 따라 미끄러지거나 normal을 축으로 회전해도 정합 결과는 달라지지 않습니다. 그래서 여섯 방향 가운데 세 방향에는 정보가 거의 없습니다.

**Gaussian 때문에 더 심해지는 부분.** Mapper는 여러 시점에 걸쳐 각 Gaussian을 다듬는데, 그 과정에서 Gaussian이 납작해집니다. 논문은 Gaussian의 scale을 S = diag(s∥,1, s∥,2, ε)로 씁니다. 표면을 따라가는 두 방향의 크기는 크고, 표면 normal 방향의 두께 ε은 mapper가 최솟값 쪽으로 밀어붙입니다. Covariance는 Σ = R S Sᵀ Rᵀ이므로(R은 Gaussian의 방향) normal 방향의 eigenvalue는 ε²이고, information matrix Λ = Σ⁻¹은 그 방향으로 1/ε²라는 eigenvalue를 가집니다. G-ICP는 이 information으로 가중치를 줍니다. 그래서 납작한 Gaussian은 "평면에서 얼마나 떨어져 있는가"는 아주 잘 알려 주지만 "평면 위의 어디인가"는 거의 알려 주지 않습니다. 예를 들어 두께 1 mm, 너비 5 cm인 Gaussian이라면 두 방향의 정보 비율이 2,500배입니다(이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다). 시야를 평면 하나가 차지하면 H가 극단적으로 한쪽에 치우칩니다.

저자들은 이 납작함이 다른 상황에서는 장점이라는 점도 짚습니다. 실제 구조가 있는 장면에서 ICP가 날카롭게 수렴하는 것은 바로 이 납작함 덕분입니다. 그래서 납작함을 없애고 싶어 하지 않습니다.

**쉽게 떠오르는 해결책은 통하지 않습니다.** 저자들은 최소 scale을 depth 노이즈에 맞춰 Gaussian이 더 두껍게 유지되도록 강제해 보았습니다. Tracking과 mapping이 모두 나빠졌습니다. Mapper가 tracker와 충돌하면서 이를 보상하려고 Gaussian을 더 많이 만들고, 그 결과 대응점의 품질이 떨어집니다.

## 핵심 아이디어

지도는 건드리지 않고 tracker를 고칩니다.

1. ICP Hessian의 eigenvalue로 약한 방향을 **검출**합니다.
2. Feature 기반 pose 추정의 정보를 그 방향에만 **주입**합니다.
3. 얼마나 주입할지는 Gaussian에서 거의 공짜로 얻는 planarity score로 **조절**합니다.

ICP가 강한 방향은 ICP만으로 풉니다. 따라서 일반 장면에서는 GS-ICP SLAM처럼 동작할 것으로 기대할 수 있습니다.

**비유.** 안개 낀 날 얼어붙은 호수 위에 서 있다고 합시다. 발의 감각은 내가 얼마나 높은 곳에 있는지 정확히 알려 줍니다. 얼음 위입니다. 하지만 호수의 어디쯤인지는 전혀 알려 주지 않습니다. 그래서 얼음 위의 긁힌 자국과 표시를 봅니다. 다만 발이 답하지 못하는 질문에만 씁니다. 높이에 관해서는 자국이 발의 감각을 뒤집게 두지 않습니다.

| | GS-ICP SLAM | Photo-SLAM | Spectral GS-SLAM |
|---|---|---|---|
| 주된 단서 | 기하 | Texture | 기하 |
| 보조 단서 | 없음 | 없음 | Texture, 약한 방향에만 |
| 평평하고 무늬 있는 장면 | 무너짐 | 잘 동작 | 동작 |
| 형상은 있고 무늬 없는 장면 | 잘 동작 | 추적 실패 | 잘 동작 |

## 작동 방식

```flow
1. Gaussian에 대한 G-ICP | 새 프레임의 Gaussian을 지도에서 가장 가까운 Gaussian과 짝짓고 6×6 Hessian H_ICP를 만듭니다.
2. Spectral 검사 | H_ICP를 eigen-decomposition합니다. λmax / λk > 200이면 방향 k는 약한 방향입니다.
3. Planarity score | Gaussian의 가장 얇은 축에서 normal을 읽고, 보이는 normal들이 퍼진 정도로 점수 η를 계산합니다.
4. Feature prior | ORB match와 robust loss로 프레임 간 pose를 추정합니다. Match가 너무 적으면 "움직임 없음"으로 대체합니다.
5. 주입 | 약한 eigenvector마다 그 방향으로 prior의 정보를 더하고, planarity score로 만든 soft gate로 크기를 조절합니다.
6. 풀이와 mapping | 보정한 Hessian으로 pose를 갱신합니다. Mapper는 그대로입니다.
```

![Figure 2. 파이프라인. 왼쪽에서 RGB-D 프레임이 들어옵니다. 초록 상자에서 ICP Hessian을 검사합니다. 납작한 빨간 타원은 한 방향의 정보가 거의 없는 Hessian을 나타냅니다. 보라 상자에서는 feature matching의 정보(H_prior, 파란 구)를 H_ICP와 합치고, 보이는 Gaussian의 surface normal(지도에서 오는 초록 화살표)로 그 양을 조절합니다. 오른쪽의 mapping 모듈은 바뀌지 않습니다. (논문 그림)](fig2.jpg)

Figure 2에서 빨간 화살표와 파란 화살표를 따라가 보세요. 빨간 쪽은 ICP Hessian으로, 어떤 방향은 강하고 한 방향은 비어 있어서 가는 타원으로 그렸습니다. 파란 쪽은 feature prior로, 모든 방향을 조금씩 알기 때문에 둥근 공으로 그렸습니다. 이 방법은 타원이 얇은 곳에만 공을 채워 넣습니다.

### 1단계: Gaussian에 대한 G-ICP

GS-ICP SLAM과 마찬가지로 Gaussian 하나는 G = {μ, Σ, c, α}, 곧 mean, covariance, 색, opacity로 이루어집니다. Mapper와 tracker가 같은 Gaussian을 씁니다. Tracking은 작은 수식 세 개로 정리됩니다.

짝짓기. 새 프레임의 source Gaussian(mean은 μˢ_i)마다 지도에서 가장 가까운 Gaussian을 고릅니다.

```
π(i) = argmin over j of ‖ μˢ_i − μᵗ_j ‖²
```

π(i)는 source Gaussian i와 짝지어진 지도 Gaussian의 번호일 뿐입니다.

Cost. 추정하려는 pose를 T = (R, t)라고 하면 다음과 같습니다.

```
d_i = μᵗ_π(i) − T · μˢ_i                  (residual)
Σ_i = Σᵗ_π(i) + R · Σˢ_i · Rᵀ            (its uncertainty)
T*  = argmin over T of  Σ_i  d_iᵀ Σ_i⁻¹ d_i
```

d_i는 새 프레임을 T만큼 옮긴 뒤 두 mean 사이에 남는 차이입니다. Σ_i는 두 Gaussian의 covariance를 더한 것입니다(source 쪽은 지도 좌표계로 회전시킵니다). Cost d_iᵀ Σ_i⁻¹ d_i는 Mahalanobis distance로, 차이를 그 차이 자체의 불확실성 단위로 잰 값입니다.

숫자로 보면 이렇습니다(이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다). 바닥 위의 한 쌍이 바닥을 따라가는 방향으로 표준편차 5 cm, normal 방향으로 0.1 cm를 가진다고 합시다. 바닥 방향으로 2 cm 어긋나면 cost는 (2 / 5)² = 0.16입니다. Normal 방향으로 0.2 cm 어긋나면 (0.2 / 0.1)² = 4입니다. Solver는 10배 큰 옆 방향 오차보다 아주 작은 수직 오차를 25배 더 중요하게 다룹니다.

Hessian. 작은 pose 변화 δξ(이동 3개, 회전 3개로 숫자 여섯 개)에 대해 residual을 d_i(δξ) ≈ d_i + J_i δξ로 선형화합니다. Jacobian J_i는 pose가 움직일 때 residual i가 어떻게 변하는지를 나타냅니다. 그러면 다음 식을 얻습니다.

```
H_ICP = Σ_i  J_iᵀ Σ_i⁻¹ J_i          (a 6×6 matrix)
```

짝지어진 쌍마다 pose에 대한 정보를 더하되, 그 쌍이 방향별로 얼마나 확실한지에 따라 가중치를 준다는 뜻입니다. 바닥 위의 쌍들은 높이와 기울기에 대해서는 정보를 많이 더하고, 미끄러지는 방향에 대해서는 거의 더하지 않습니다.

### 2단계: Spectral 검사

H_ICP는 대칭이고 positive semi-definite이므로 다음과 같이 쓸 수 있습니다.

```
H_ICP = V · diag(λ₁, …, λ₆) · Vᵀ
```

V의 열 v₁…v₆는 pose 공간에서 서로 수직인 여섯 방향이고, λ_k는 v_k 방향의 정보량입니다.

LiDAR 쪽의 고전적인 검사(Zhang et al., 2016)는 고정된 절대 threshold τ에 대해 λ_k < τ이면 방향 k를 약하다고 판정합니다. 문제는 eigenvalue가 대응점 개수에 따라 커지고 장면의 규모에 따라 달라진다는 점입니다. τ 하나로 모든 장면을 다룰 수 없습니다. 이 논문은 비율을 씁니다.

```
direction k is weak   if   λmax / λ_k > τdeg,      τdeg = 200
```

K는 현재 프레임에서 약하다고 판정된 방향의 집합입니다. 지어낸 eigenvalue (9000, 8000, 6000, 30, 25, 20)으로 계산해 보면 비율은 1, 1.1, 1.5, 300, 360, 450이므로 뒤의 세 방향이 약한 방향입니다. 바닥에서 나타나는 "두 방향으로 미끄러지고 한 축으로 도는" 패턴과 정확히 같습니다. 논문의 모든 실험에서 τdeg = 200으로 고정합니다.

### 3단계: Planarity score

Eigenvalue 검사는 어떤 방향이 약하다는 사실을 알려 줍니다. 저자들은 prior를 얼마나 쓸지 정하려고 지도에서 계산하는 두 번째 척도를 더합니다.

Gaussian은 세 축의 길이를 이미 저장하고 있으므로, normal n_i는 가장 얇은 축을 읽으면 됩니다. Gaussian 하나당 O(1)입니다. Point cloud라면 같은 normal을 얻으려고 점마다 이웃 탐색(kd-tree 질의)을 해야 합니다. 시스템은 보이는 normal들에 opacity로 가중치를 주어 covariance를 계산합니다.

```
C = ( 1 / Σ_i α_i ) · Σ_i  α_i · (n_i − n̄)(n_i − n̄)ᵀ
```

n̄은 평균 normal이고 α_i는 opacity입니다. 불투명한 Gaussian이 희미한 Gaussian보다 크게 반영됩니다. C는 normal들이 어떻게 퍼져 있는지를 나타내는 3×3 행렬입니다. Eigenvalue를 ℓ₁ ≤ ℓ₂ ≤ ℓ₃ 순으로 정렬하고 planarity score를 다음과 같이 정의합니다.

```
η ∝ ℓ₃ / (ℓ₂ + ε)
```

논문은 η를 장면의 거시적인 기하를 나타내는 척도라고 설명하고, 그래프에서 η는 0과 1 사이의 값을 가집니다. 포스터 바닥 시퀀스에서는 대부분 정확히 1.0이고, 접힌 하얀 벽에서는 많아야 약 0.1이고, 물건이 많은 책상에서는 대체로 약 0.15에서 0.65 사이입니다(Figure 5–7에서 읽은 값).

논문이 밝히지 않은 부분이 있습니다. 수식은 비례 관계로만 주어지고, 정규화 방법도, 비율을 0–1 범위로 옮기는 규칙도 없습니다. 본문에는 "planarity ratio가 너무 높으면 prior 전체를 그대로 더한다"는 문장만 있는데, 1에서 잘라 낸다는 뜻으로 보입니다. 다시 구현하려면 정규화 방법을 직접 정하고 위의 세 그래프와 맞는지 확인해야 합니다. 이 부분은 우리의 해석입니다.

### 4단계: Feature prior

ORB match로 가벼운 프레임 간 pose를 추정합니다.

```
T*_prior = argmin over T of  Σ_{i ∈ X}  ρ( ‖ u_i − π(T · P_i) ‖²_Σi )
```

X는 match된 feature의 집합, P_i는 feature i의 3D 점, π(·)는 카메라 투영(논문은 여기서 π라는 기호를 다시 씁니다), u_i는 그 feature가 실제로 관측된 픽셀, ‖·‖²_Σi는 feature의 불확실성으로 가중치를 준 픽셀 거리, ρ는 잘못된 match의 영향을 제한하는 robust loss입니다. 이전 프레임의 feature 점들을 지금 관측된 픽셀 위치로 옮겨 놓는 움직임을 찾는다는 뜻입니다. Robust loss의 종류와 matching 설정은 논문에 없습니다.

이 추정에는 information matrix Ω_prior가 딸려 옵니다(Figure 2에는 H_prior로 그려져 있습니다). 어떻게 계산하는지는 논문에 나와 있지 않습니다. 이 reprojection 문제의 Hessian일 것으로 보입니다(우리의 해석).

Match가 너무 적으면 추정값을 버리고 "움직임 0"으로 대체합니다. 저자들은 잘못된 RANSAC 결과를 받아들이는 것보다 이쪽이 낫다고 봅니다.

### 5단계: 주입

이 방법의 핵심입니다. 약한 방향의 집합 K에 대해 다음과 같이 계산합니다.

```
H = H_ICP + Σ_{k ∈ K}  w_k · ( v_kᵀ Ω_prior v_k ) · v_k v_kᵀ
w_k = exp( −α · (1 − η) )            between 0 and 1
```

조각별로 읽어 봅시다.

- `v_kᵀ Ω_prior v_k`는 숫자 하나입니다. Feature prior가 약한 방향 v_k에 대해 정보를 얼마나 가지고 있는지를 나타냅니다.
- `v_k v_kᵀ`는 v_k 방향으로만 작용하는 6×6 행렬입니다. 2차원에서 v = (0, 1)이면 오른쪽 아래 칸만 1인 행렬입니다.
- `w_k`는 soft gate입니다. η = 1이면 정확히 1이고 prior가 전부 들어갑니다. η가 낮으면 덜 들어갑니다. α 값은 논문에 없습니다.

Eigenvector들이 서로 수직이기 때문에 효과를 간단히 말할 수 있습니다. 약한 방향의 eigenvalue는 λ_k에서 λ_k + w_k · (v_kᵀ Ω_prior v_k)로 올라가고, 다른 eigenvalue는 전혀 바뀌지 않습니다. 강한 방향에는 아무것도 더하지 않으므로, ICP가 이미 잘 아는 부분을 prior가 흐트러뜨릴 수 없습니다.

Gate가 하는 일을 α = 2라고 가정하고 계산해 보겠습니다(논문에는 값이 없어 지어낸 숫자입니다). η = 1이면 w = 1, η = 0.65이면 w = exp(−0.7) ≈ 0.50, η = 0.2이면 w = exp(−1.6) ≈ 0.20입니다. η가 0.2 근처에 머무는 책상 시퀀스라면, prior가 켜지더라도 원래 크기의 5분의 1 정도만 들어갑니다.

**검사가 왜 두 가지일까요?** Eigenvalue 비율은 어떤 방향에 도움을 줄지를 정합니다. Planarity score는 얼마나 줄지를 정합니다. Planarity score가 없으면 주입은 eigenvalue에만 좌우되는 켜고 끄기가 되고, ablation을 보면 평평한 장면에서 결과가 뚜렷하게 나빠집니다(아래 결과 참고).

### 6단계: 풀이와 mapping

보정한 H로 pose 갱신량을 계산합니다. 표준 Gauss-Newton 형태로 쓰면(논문은 H가 "update step을 계산하는 데 쓰인다"고만 적었습니다) δξ = −H⁻¹ g이고, g는 모든 residual이 당기는 힘을 모은 것입니다. 한 eigen-direction에서 보면 당기는 힘을 eigenvalue로 나눈 값이고, 보정은 바로 여기에 작용합니다.

숫자로 보면 이렇습니다(지어낸 숫자). 약한 방향에서 노이즈가 당기는 힘이 40이라고 합시다. ICP만 쓰면 eigenvalue가 20이므로 step은 40 / 20 = 2이고, 전부 노이즈입니다. 400을 주입하면 step은 40 / 420 ≈ 0.1입니다.

Mapper는 GS-ICP SLAM과 똑같이 돕니다. Tracker 때문에 모양이 바뀌는 Gaussian은 없습니다. 보정을 optimizer 안에서 하는 이유가 이것입니다.

논문이 보여 주지 않는 것이 하나 있습니다. Prior의 pose 추정값이 g에 어떻게 들어가는지입니다. H만 바꾸면 약한 방향은 feature 추정값 쪽으로 당겨지는 것이 아니라 "변화 없음" 쪽으로 억제됩니다. 이 점은 한계에서 다시 다룹니다.

## 예시로 따라가기

**1부. 2×2 문제에서의 주입.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 방향을 두 개만 남깁니다. 바닥을 향하는 z와 바닥을 따라가는 x입니다.

| 단계 | 계산 | 결과 |
|---|---|---|
| ICP Hessian | H_ICP = diag(10000, 20) | z는 강하고 x는 약합니다 |
| 검출 | 10000 / 20 = 500 > 200 | x가 약한 방향으로 판정됩니다 |
| Feature prior | Ω_prior = diag(300, 400) | x에 대해 400만큼의 정보를 가지고 있습니다 |
| 주입, η = 1 | w = 1, x 방향으로 400을 더함 | H = diag(10000, 420), 비율 24 |
| 주입, η = 0.5, α = 2 | w = exp(−1) ≈ 0.37, 147을 더함 | H = diag(10000, 167), 비율 60 |

두 가지를 눈여겨볼 만합니다. Prior가 z 방향으로 가진 300은 쓰이지 않습니다. z는 ICP가 훨씬 더 잘 알고 있기 때문입니다. 그리고 gate는 prior를 켜고 끄는 것이 아니라 크기를 조절합니다.

**2부. 논문에 나온 실제 시퀀스 세 개.** Figure 5, 6, 7은 구성이 같습니다. 맨 위에 지도와 추정 trajectory(파랑), 정답(초록)이 있고, 그 아래에 "Tracking" 막대(prior가 켜진 곳은 파랑, ICP만 쓰는 곳은 빨강), log scale로 그린 condition number와 threshold 200(빨간 점선), planarity score가 차례로 있습니다.

![Figure 5. "nostructure near" 시퀀스(바닥에 깔린 포스터). 위: 추정 trajectory(파랑)와 정답(초록). "Tracking" 막대에서 파랑은 prior가 켜져 있다는 뜻이고, 시퀀스 내내 켜져 있습니다. 가운데: condition number(보라)가 threshold 200(빨간 점선) 위에 머뭅니다. 아래: planarity score가 시퀀스 대부분에서 1.0입니다. (논문 그림)](fig3.jpg)

![Figure 6. "notexture near" 시퀀스(접힌 하얀 벽). "Tracking" 막대가 처음부터 끝까지 빨강입니다. Prior가 한 번도 켜지지 않습니다. Condition number는 100 근처에 머물러 점선 threshold 아래에 있습니다. Planarity score는 전반부에 0이고 약 0.1을 넘지 않습니다. (논문 그림)](fig9.jpg)

![Figure 7. 일반 장면인 fr1/desk 시퀀스. Condition number가 threshold를 계속 넘나들기 때문에 "Tracking" 막대가 파랑(prior 켜짐)과 빨강(ICP만 사용) 사이를 오갑니다. Planarity score가 낮아서 켜질 때마다 prior가 조금만 주입됩니다. (논문 그림)](fig4.jpg)

| | "nostructure near" (Figure 5) | "notexture near" (Figure 6) | fr1/desk (Figure 7) |
|---|---|---|---|
| 장면 | 평평한 바닥의 포스터 | 접힌 하얀 벽 | 물건이 많은 책상 |
| Condition number | 약 300–1,000 사이이고 항상 200보다 큽니다 | 100 근처이고 200보다 작습니다 | 200 근처를 오르내리며 여러 번 넘나듭니다 |
| Prior | 모든 프레임에서 켜져 있습니다 | 한 번도 켜지지 않습니다 | 켜졌다 꺼지기를 반복합니다 |
| Planarity score | 약 100번째 프레임부터 950번째까지 1.0이고, 그 뒤 약 0.65까지 내려갑니다 | 0이다가 550–900번째 프레임에서 약 0.1 | 최고 약 0.65였다가 0.2 근처에 머뭅니다 |
| 결과 (ATE) | 7.79 cm. GS-ICP SLAM은 194.93 cm | 1.55 cm. GS-ICP SLAM도 1.55 cm | 3.05 cm. GS-ICP SLAM은 3.07 cm |

가운데 세 줄의 값은 그래프에서 읽은 것입니다.

세 열은 이 방법이 동작하는 세 가지 상황입니다. 바닥에서는 prior가 시퀀스 내내 평면 내 움직임을 책임지고, 실패하던 실행을 추적에 성공한 실행으로 바꿉니다. 하얀 벽에서는 detector가 조용하고, 방법은 GS-ICP SLAM 그대로이며, 오차도 같습니다. 책상에서는 detector가 켜졌다 꺼졌다 하지만 planarity score가 낮아 주입량이 매번 작고, 결과는 baseline과 0.02 cm 이내로 같습니다.

**3부. 두 단서가 모두 실패할 때.** "nostructure far"의 끝부분에서 카메라는 아무것도 없는 바닥을 봅니다. 평평하면서 무늬도 없습니다.

![Figure 9. "nostructure far" trajectory를 위에서 본 그림과 카메라 영상 두 장. 아래쪽 영상은 바닥에 포스터가 깔린 곳으로 feature가 풍부합니다. 위쪽 영상은 케이블 하나만 있는 빈 바닥으로 structure도 texture도 없습니다. 이 구간에서 추정값(파랑)은 한 지점에 뭉쳐 있고 정답(주황 점선)은 계속 나아갑니다. (논문 그림)](fig6.jpg)

Feature prior는 match가 너무 적어 움직임 0으로 설정되고, ICP에도 옆 방향 정보가 없습니다. 둘을 합친 결과는 pose를 제자리에 고정합니다. 저자들은 이를 안전한 pose lock이라고 부릅니다. 하지만 카메라가 실제로 멈춰 있을 때만 안전합니다. Figure 9에서 정답은 계속 움직이는데 추정값은 한곳에 뭉쳐 있습니다. 저자들은 "nostructure far"의 오차(16.85 cm)가 큰 이유로 바로 이 구간을 듭니다.

## 결과

**실험 구성.** TUM RGB-D의 "structure vs. texture" 시퀀스(손에 든 카메라, 표면에서 가까운 "near"와 먼 "far", 각각 두 번째 녹화인 "val" 포함)를 쓰고, 일반 조건으로는 Replica(합성 실내)와 표준 TUM 시퀀스 세 개를 씁니다. 지표는 ATE RMSE(cm)이고, 추정 trajectory와 정답 trajectory 사이 거리의 제곱평균제곱근입니다. "% tracked"는 오차가 1.0 m를 넘지 않은 pose의 비율입니다. FPS는 tracker와 mapper를 합친 시스템 전체 기준입니다. 실험은 모두 i9-13900K와 RTX 4090에서 수행했고, baseline은 해당 논문에 숫자가 이미 있는 경우를 빼면 공개 코드를 기본 설정으로 돌렸습니다.

**비교한 다섯 시스템**

| 방법 | Tracker | FPS | % tracked |
|---|---|---|---|
| SplaTAM | Photometric | 0.54 | 100 |
| MonoGS | Photometric | 1.89 | 100 |
| Photo-SLAM | ORB | 31.48 | 68.4 |
| GS-ICP SLAM | ICP | 67.90 | 41.0 |
| **Spectral GS-SLAM** | ICP + ORB | 40.14 | 100 |

SplaTAM, MonoGS, Photo-SLAM은 bundle adjustment나 그와 비슷한 window 단위 pose 보정도 수행합니다. GS-ICP SLAM과 제안한 방법은 하지 않습니다.

**"No Structure" (바닥의 포스터): ATE RMSE (cm)**

| 방법 | near / near val | far / far val |
|---|---|---|
| SplaTAM | 4.49 / 3.65 | 9.49 / 5.32 |
| MonoGS | 11.86 / 5.37 | 4.10 / 3.68 |
| Photo-SLAM | 2.27 / 3.31 | 5.36 / 3.83 |
| GS-ICP SLAM | 194.93 / 197.65 | 116.16 / 143.16 |
| **Spectral GS-SLAM** | 7.79 / 9.66 | 16.85 / 12.96 |

**"No Texture" (무늬 없는 접힌 벽): ATE RMSE (cm), X는 추적 실패**

| 방법 | near / near val | far / far val |
|---|---|---|
| SplaTAM | 2.27 / 2.81 | 4.54 / 4.14 |
| MonoGS | 26.91 / 28.74 | 10.39 / 18.63 |
| Photo-SLAM | X / X | X / X |
| GS-ICP SLAM | 1.55 / 1.10 | 6.07 / 4.53 |
| **Spectral GS-SLAM** | **1.55 / 1.09** | **2.19 / 3.89** |

![Figure 3. 추정 trajectory(파랑)와 정답(주황 점선)을 위에서 본 그림. 행은 Photo-SLAM, GS-ICP SLAM, 제안한 방법입니다. 왼쪽 열은 지름이 몇 m인 한 바퀴 경로 "nostructure near", 오른쪽 열은 약 4 m 길이의 경로 "notexture far"입니다. 빨간 상자가 실패한 곳입니다. GS-ICP SLAM의 추정값은 한 바퀴 경로의 출발점 근처에 작게 뭉쳐 있고, Photo-SLAM은 벽을 조금 따라가다 멈춥니다. 맨 아랫줄은 두 경로를 모두 따라가지만 한 바퀴 경로에서는 흔들림이 눈에 보입니다. (논문 그림)](fig7.jpg)

Figure 3은 숫자가 무엇을 뜻하는지 보여 줍니다. 왼쪽 열을 위에서 아래로 비교해 보세요. Photo-SLAM의 경로는 정답 위에 정확히 겹치고(2.27 cm), 제안한 방법의 경로는 정답 주변에서 흔들리고(7.79 cm), GS-ICP SLAM의 경로는 구석을 벗어나지 못합니다(194.93 cm).

**Ablation: ATE RMSE (cm), near / far** (Table V, VI)

| 구성 | No Structure | No Texture |
|---|---|---|
| 전체 방법 | 7.79 / 16.85 | 1.55 / 2.19 |
| Soft gating 제거 (켜고 끄기만) | 7.91 / 22.43 | 1.88 / 2.52 |
| Planarity score 제거 | 18.49 / 75.78 | 1.63 / 2.37 |
| Gaussian 최소 두께 강제 ("Scale") | 8.24 / 22.64 | 3.58 / 2.57 |
| Feature prior만 사용 | 6.77 / 45.29 | 103.67 / 21.18 |
| Prior를 constant velocity model로 대체 | 131.18 / 55.87 | 1.68 / 2.43 |

"Scale"은 모든 Gaussian이 depth 노이즈에 맞춘 최소 두께를 유지하도록 강제한 구성입니다. 바닥 장면의 숫자가 GS-ICP SLAM보다 훨씬 작은 것을 보면, 이 구성은 prior를 그대로 두고 두께 규칙만 추가한 것으로 보입니다(우리의 해석이고 논문에는 설명이 없습니다). "Feature prior만 사용"은 프레임 간 ORB pose를 그대로 tracking 결과로 씁니다. "Constant velocity model"은 주입은 그대로 두고 ORB 추정값을 "카메라가 직전 프레임과 같은 속도로 계속 움직인다"는 가정으로 바꾼 것입니다.

**일반 장면, Replica: ATE RMSE (cm)**

| 방법 | R0 / R1 / R2 | O0 / O1 / O2 / O3 / O4 | 평균 |
|---|---|---|---|
| SplaTAM | 0.29 / 0.35 / 0.28 | 0.49 / 0.21 / 0.31 / 0.34 / 0.57 | 0.36 |
| GS-SLAM | 0.48 / 0.53 / 0.33 | 0.52 / 0.41 / 0.59 / 0.46 / 0.70 | 0.50 |
| MonoGS | 0.48 / 0.36 / 0.34 | 0.44 / 0.52 / 0.23 / 0.16 / 2.53 | 0.58 |
| Point-SLAM | 0.59 / 0.51 / 0.32 | 0.45 / 0.46 / 0.48 / 0.61 / 0.87 | 0.54 |
| Photo-SLAM | 보고 없음 | 보고 없음 | 0.60 |
| GS-ICP SLAM (재현) | 0.15 / 0.16 / 0.11 | 0.19 / 0.12 / 0.16 / 0.18 / 0.21 | 0.16 |
| **Spectral GS-SLAM** | 0.15 / 0.16 / 0.10 | 0.19 / 0.12 / 0.57 / 0.47 / 0.19 | 0.24 |

**일반 장면, TUM: ATE RMSE (cm)**

| 방법 | fr1/desk | fr2/xyz | fr3/office |
|---|---|---|---|
| SplaTAM | 3.35 | 1.24 | 5.16 |
| MonoGS | 1.48 | 1.45 | 1.50 |
| GS-SLAM | 3.30 | 1.30 | 6.60 |
| Point-SLAM | 4.34 | 1.31 | 3.48 |
| Photo-SLAM | 2.60 | 0.35 | 1.00 |
| GS-ICP SLAM | 3.07 | 1.79 | 2.46 |
| **Spectral GS-SLAM** | 3.05 | 1.75 | 3.82 |

**어려운 장면에서의 지도 품질** (Table IV. PSNR(dB)과 SSIM은 높을수록, LPIPS는 낮을수록 좋습니다. Photo-SLAM은 tracking에 실패해서 빠졌습니다)

| "No Structure" | PSNR near / far | SSIM near / far | LPIPS near / far |
|---|---|---|---|
| MonoGS | 20.97 / 26.59 | 0.811 / 0.863 | 0.337 / 0.220 |
| SplaTAM | 20.71 / 21.36 | 0.827 / 0.903 | 0.249 / 0.124 |
| GS-ICP SLAM | 18.02 / 18.17 | 0.741 / 0.750 | 0.507 / 0.452 |
| **Spectral GS-SLAM** | 22.61 / 24.62 | 0.768 / 0.867 | 0.260 / 0.163 |

| "No Texture" | PSNR near / far | SSIM near / far | LPIPS near / far |
|---|---|---|---|
| MonoGS | 20.82 / 21.95 | 0.895 / 0.902 | 0.447 / 0.363 |
| SplaTAM | 26.71 / 30.70 | 0.924 / 0.949 | 0.184 / 0.136 |
| GS-ICP SLAM | 27.97 / 28.15 | 0.931 / 0.929 | 0.135 / 0.137 |
| **Spectral GS-SLAM** | 29.19 / 30.32 | 0.948 / 0.942 | 0.138 / 0.127 |

![Figure 4. 완성된 지도를 rendering한 영상. 행은 ground truth, MonoGS, GS-ICP SLAM, 제안한 방법입니다. 왼쪽 두 열은 "nostructure near", 오른쪽 두 열은 "notexture far"입니다. 빨간 상자는 MonoGS의 색 오류(청록색과 검은색 얼룩)를 가리킵니다. GS-ICP SLAM의 바닥은 비어 있습니다. Tracking에 실패해서 포스터가 지도에 들어가지 못했습니다. 맨 아랫줄은 포스터와 벽을 제대로 재현합니다. (논문 그림)](fig8.jpg)

숫자를 읽는 법은 다음과 같습니다.

- **두 종류의 장면을 모두 버틴 실시간 시스템은 이것뿐입니다.** Photo-SLAM은 pose의 68.4%, GS-ICP SLAM은 41.0%만 추적했습니다.
- **바닥 장면에서 가장 정확하지는 않습니다.** "No structure"에서는 feature만 쓰는 tracking이 여전히 약 세 배 정확하고(near에서 2.27 대 7.79 cm, far에서 5.36 대 16.85 cm), 느린 SplaTAM도 더 정확합니다. 저자들은 국소 정확도를 내주고 강인성을 얻는 의도적인 선택이라고 설명합니다.
- **하얀 벽에서는 느린 방법까지 포함한 다섯 시스템 가운데 가장 좋거나 공동 1위입니다.** 네 시퀀스 모두 그렇습니다. "Near"에서는 GS-ICP SLAM과 같은 값(1.55 cm)인데, prior가 한 번도 켜지지 않았으니 당연한 결과입니다.
- **속도는 GS-ICP SLAM의 67.90 FPS에서 40.14 FPS로 떨어집니다.** 프레임당 약 10 ms가 더 드는 셈입니다(우리 계산). 시간이 어디에 쓰이는지에 대한 분석은 논문에 없습니다.
- **성능 향상은 두 정보원을 조합한 데서 나옵니다.** Feature prior만 쓰면 "no texture"에서 실패하고(103.67 cm), constant velocity prior를 쓰면 "no structure"에서 실패합니다(131.18 cm). 예외가 하나 있습니다. "No structure near"에서는 prior만 쓴 쪽(6.77 cm)이 전체 방법보다 조금 좋습니다.
- **Planarity score는 가장 어려운 경우에 가장 중요합니다.** 이것을 빼면 "no structure far"가 16.85 cm에서 75.78 cm로 나빠집니다. Gate를 켜고 끄기만 하도록 바꾸면 손해가 더 작습니다(22.43 cm).
- **Gaussian을 두껍게 하면 네 열 모두에서 나빠집니다.** "No texture near"에서 가장 뚜렷합니다(1.55 → 3.58 cm). ICP가 모든 일을 하고 납작한 Gaussian의 덕을 보는 장면입니다.
- **일반 장면에서는 대가를 치릅니다.** Replica 평균은 0.16 cm에서 0.24 cm로 올라갑니다. Detector가 잠깐 작동한 방 두 개(O2: 0.16 → 0.57, O3: 0.18 → 0.47) 때문입니다. 나머지 여섯 개 방은 0.02 cm 이내로 같습니다. Prior가 자주 켜지고 꺼지는 fr3/office에서는 오차가 2.46 cm에서 3.82 cm로 커집니다.
- **지도 품질은 trajectory를 따라갑니다.** "No structure near"에서 PSNR은 22.61 dB이고 GS-ICP SLAM은 18.02 dB입니다. 모든 칸에서 가장 좋은 것은 아닙니다. "No structure far"의 PSNR은 MonoGS가 더 높고(26.59 대 24.62 dB), "no structure" 두 시퀀스의 SSIM은 SplaTAM이 더 높습니다.

![Figure 8. Threshold τdeg에 따른 ATE. 시퀀스마다 τdeg = 200일 때의 ATE로 정규화했습니다. 점선은 prior에 의존하는 시퀀스, 실선은 G-ICP가 지배하는 시퀀스입니다. Threshold를 500 이상으로 올리면 prior가 더 이상 작동하지 않아 "no structure" 시퀀스가 5배에서 20배 넘게 나빠집니다. 50이나 100으로 낮추면 거의 변화가 없습니다. (논문 그림)](fig5.jpg)

Figure 8은 하나뿐인 threshold에 대한 민감도 실험입니다. 그래프에서 읽으면 "no structure near"(보라)는 τdeg = 500에서 약 10배, 1,000에서 약 25배 나빠집니다. "No structure far"(갈색)는 300에서 이미 약 2배 나빠지고 약 5배에서 더 올라가지 않습니다. Replica 평균과 "no texture far"는 전 구간에서 1 근처에 머뭅니다. "No texture near"(초록)는 300–500에서 거의 2까지 올라갔다가 다시 1로 돌아오는데, 논문은 이유를 설명하지 않습니다. 저자들의 정리는 이렇습니다. 실패는 threshold가 너무 높아서 메커니즘이 작동하지 않을 때 생기고, threshold를 너무 낮게 잡아서 생기지는 않습니다. (범례에는 "fr1/xyz"라는 시퀀스가 있는데 Table III에 나오는 것은 fr2/xyz입니다.)

## 한계

- **작은 실내 장면뿐입니다.** TUM과 Replica에서 손에 든 RGB-D 카메라로 평가했습니다. 넓은 공간, 차량, LiDAR는 없습니다.
- **잘못 작동할 때마다 정확도를 잃습니다.** Replica와 fr3/office의 숫자가 보여 주는 대로입니다. 본문은 Replica의 오차 증가를 "미미하다"고 하고 그곳에서는 prior가 꺼진 채로 있다고 하면서도, O2와 O3는 threshold를 잠깐 넘었기 때문이라고 설명합니다. 그 두 방에서는 오차가 약 세 배가 됩니다.
- **Threshold가 고정이고, 이런 종류의 데이터에서 정한 값입니다.** 논문은 τdeg = 200이 튜닝이 필요 없는 값이라고 하지만, Figure 8을 보면 이 값을 올릴 때 "no structure" 결과가 크게 나빠집니다.
- **빠진 세부 사항이 있습니다.** Prior가 Hessian에 어떻게 들어가는지는 나와 있지만, prior pose가 update 식의 우변에 어떻게 들어가는지는 나와 있지 않습니다. H만 바꾸면 약한 방향의 움직임을 억제하는 효과만 생깁니다(우리의 해석). Planarity score는 비례 관계로만 주어지고, α, robust loss, 최소 match 수도 보고되지 않습니다.
- **다른 degeneracy 대응 기법과 비교하지 않았습니다.** Degeneracy를 고려한 LiDAR ICP 연구들을 인용하지만 실험으로 비교하지는 않습니다.
- **추적 성공 기준이 느슨합니다.** "% tracked"는 오차 1.0 m까지를 유효한 pose로 세는데, 책상 크기의 장면에서는 큰 값입니다.
- **일반 장면에서 도움이 된다는 주장은 노이즈 범위 안입니다.** 본문은 fr1/desk가 이 방법의 "덕을 볼 수 있다"고 하지만 차이는 3.05 대 3.07 cm이고, 실행 간 편차는 제시되지 않았습니다.
- **두 단서가 모두 실패하면 pose가 멈춥니다.** 저자들은 IMU를 추가하는 방법을 제안합니다.

## 궁금할 만한 질문

**Q. Feature 추정값과 ICP를 항상, 모든 방향에서 융합하면 안 되나요?**
ICP가 잘 구속하는 방향에서는 ICP가 프레임 간 ORB pose보다 훨씬 정밀합니다. 둘을 섞으면 좋은 추정값이 노이즈가 더 큰 추정값 쪽으로 끌려갑니다. 숫자도 같은 방향을 가리킵니다. Feature prior만 쓰면 "no texture near"에서 103.67 cm가 나오고, Replica O2와 O3에서는 prior가 잠깐 켜진 것만으로 오차가 세 배가 됩니다. 논문에 "항상 융합" ablation은 없으므로, 이것은 논문의 증거를 우리가 해석한 것입니다.

**Q. LiDAR 논문처럼 절대 threshold를 쓰지 않고 왜 eigenvalue의 비율을 쓰나요?**
Hessian의 eigenvalue는 짝지어진 쌍의 개수에 따라 커지고 장면의 규모에 따라 달라집니다. 한 장면에 맞춘 절대 threshold는 다른 장면에서 잘못 작동합니다. 가장 큰 eigenvalue로 나누면 이런 공통 요인이 사라집니다. 논문이 다루지 않은 주의점이 하나 있습니다. 여섯 방향에는 회전과 이동이 섞여 있고 둘의 eigenvalue는 단위가 다릅니다. 그래서 비율도 장면 크기에 어느 정도는 영향을 받습니다(우리의 해석).

**Q. 납작한 Gaussian이 문제라면 두껍게 만들면 되지 않나요?**
저자들이 해 보았습니다. Depth 노이즈에 비례하는 최소 두께를 주었더니 모든 숫자가 나빠졌습니다(예를 들어 "no texture near"에서 1.55 → 3.58 cm). Mapper는 선명한 표면을 rendering하려고 얇은 Gaussian을 원하므로, 두께를 강제하면 Gaussian을 더 많이 만들어 보상하고, 그 결과 nearest neighbor 대응의 품질이 떨어집니다. 실제 구조가 있는 장면에서 ICP가 정밀한 것도 이 얇음 덕분입니다.

**Q. Prior로 간단한 motion model을 쓰면 안 되나요?**
안 됩니다. ORB 추정값을 constant velocity model로 바꾸면 "no structure" 두 시퀀스에서 131.18 cm와 55.87 cm가 나옵니다. 바닥에서는 약한 방향이 시퀀스 내내 약하므로 실제 측정이 필요합니다. Motion model은 직전 추정값을 되풀이할 뿐이라서 오차가 쌓입니다. "No texture"에서는 같은 구성도 괜찮습니다(1.68 cm, 2.43 cm). 거기서는 prior가 거의 쓰이지 않기 때문입니다.

**Q. 하얀 벽 장면에는 texture가 없는데, 왜 Photo-SLAM처럼 실패하지 않나요?**
주 tracker가 ICP이고, 접힌 벽에서는 ICP가 well-conditioned이기 때문입니다. Figure 6에서 condition number는 200 아래에 머물고 prior는 한 번도 켜지지 않습니다. 그래서 feature가 없어도 feature에 무언가를 요구할 일이 없습니다. Feature 파이프라인은 보조 수단일 뿐이고, 호출되지 않는 보조 수단은 시스템을 망가뜨릴 수 없습니다.

**Q. 다시 구현하려면 무엇이 필요한가요?**
바탕이 되는 GS-ICP SLAM, ORB extractor와 matcher, information matrix까지 돌려주는 robust 프레임 간 pose solver, 프레임마다의 6×6 eigen-decomposition, 보이는 Gaussian의 normal이 필요합니다. 논문이 빠뜨린 값은 직접 정해야 합니다. α, η의 정규화, 최소 match 수, 그리고 prior pose가 update에 들어가는 방식입니다. 논문에 코드 링크는 없습니다.

## 실전 관점

**주차 스택에서의 위치.** TUM의 "no structure" 장면은 AVM으로 본 주차장 바닥과 비슷합니다. 평면 위에 주차선, 화살표, 칸 번호가 있습니다. Texture는 풍부한데 기하 구조는 없습니다. 가져갈 것은 주입 수식 H = H_main + Σ w (vᵀΩv) v vᵀ입니다. 어떤 Gauss-Newton tracker에든 몇 줄이면 넣을 수 있고, 두 정보원이 무엇인지는 상관이 없습니다. Weighted GICP를 쓰는 AVM SLAM(Sensors 2023)에서는 그 가중치가 AVM 측정 하나하나를 얼마나 믿을지를 이미 정합니다. 이 논문은 거기에 질문 하나를 더합니다. 어느 방향에 도움이 필요한가입니다.

**실제 차에서 문제가 될 부분.**

- **Threshold.** τdeg = 200은 책상 크기의 RGB-D 데이터에서 정한 값입니다. 넓은 주차장에서의 정합 Hessian은 규모가 다르고, 이 비율은 단위가 서로 다른 회전 방향과 이동 방향을 함께 비교합니다. 다시 튜닝해야 할 것입니다.
- **반복 구조는 평면과 다릅니다.** 똑같이 생긴 기둥과 주차선에서는 cost가 평평한 골짜기 하나가 아니라 그럴듯한 최솟값 여러 개를 가집니다. Eigenvalue 검사로는 이것을 알아낼 수 없습니다.
- **Planarity gate.** 납작해진 Gaussian에 기대는 방법입니다. 일반 점을 쓴다면 normal을 따로 계산하거나, 계산이 가벼운 다른 장면 통계를 찾아야 합니다.
- **Pose lock.** 손에 든 카메라가 잠깐 멈추는 상황이라면 pose를 고정해도 괜찮습니다. 달리는 차에서는 겉으로 드러나지 않는 실패가 됩니다. 그래서 대체값은 움직임 0이 아니라 wheel odometry여야 합니다.
- **전환 비용.** fr3/office에서는 prior가 자주 켜지고 꺼진 것만으로 오차가 2.46 cm에서 3.82 cm로 커졌습니다. 주차장은 개방된 층, 경사로, 기둥이 늘어선 구간이 번갈아 나오므로 전환이 잦을 것으로 봐야 합니다.

**일주일 안에 해 볼 실험.** 주차장을 한 바퀴 돌면서 GICP Hessian의 λmax / λk를 기록하고, threshold를 넘는 곳을 표시합니다. 개방된 층, 경사로, 긴 통로가 후보입니다. 그다음 wheel odometry를 prior로 써서 주입 항을 추가합니다. 이 경우 feature 파이프라인이 필요 없습니다. 주입 항이 있을 때와 없을 때의 drift를 비교합니다.

**논문 아이디어.** "주차장을 위한 AVM texture와 기하 정합의 방향 선택적 융합"입니다. AVM에 보이는 바닥 표시는, 바닥이 대부분을 차지하는 거리 scan으로는 잘 결정되지 않는 평면 내 방향(x, y, yaw)을 정확히 구속해 줍니다. 언제 이 정보를 쓸지는 gate가 알려 줍니다. 이 논문에 없는 반복 구조 검사를 더하면 주차장에 특화된 연구가 됩니다.

## 용어 정리

- **3D Gaussian Splatting (3DGS)**: 여러 개의 3D Gaussian으로 장면을 표현하고 사실적인 영상으로 빠르게 rendering하는 방법.
- **G-ICP**: generalized ICP. 점 하나하나가 아니라 국소 Gaussian 분포끼리 정합합니다.
- **Hessian (information matrix)**: Pose를 풀 때 나오는 6×6 행렬. Eigenvalue가 각 움직임 방향이 얼마나 잘 구속되는지를 나타냅니다.
- **Condition number**: Hessian의 λmax / λmin. 이 논문에서는 λmax / λk가 200을 넘으면 그 방향을 약하다고 봅니다.
- **Degenerate (weak) subspace**: Hessian의 eigen-direction 가운데 정보가 거의 없는 방향들.
- **Planarity score (η)**: Gaussian normal이 퍼진 정도로 계산하는 0과 1 사이의 값. 포스터 바닥에서는 1.0이고 접힌 벽에서는 0에 가깝습니다.
- **Soft gating**: 추가 정보를 켜고 끄는 대신 0과 1 사이의 가중치로 서서히 섞는 방식.
- **ORB feature**: ORB-SLAM에서 쓰는 빠른 binary keypoint. 눈에 보이는 texture가 있어야 합니다.
