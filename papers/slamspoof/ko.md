> **TL;DR** LiDAR로 위치를 추정하는 자율주행차는 scan을 덮어쓰는 길가 레이저 하나로 차선 밖으로 밀려날 수 있습니다. 이 논문의 기여는 레이저가 아니라 겨냥하는 방법입니다. Scan Matching Vulnerability Score (SMVS)는 localization의 Hessian을 읽어, 경로에서 공격자 한 명이 가장 큰 피해를 줄 수 있는 지점 하나를 찾습니다. SMVS로 겨냥하면 아무 데나 두는 것보다 위치 오차가 12.6–15.4배 커졌고, 실제 길가 공격으로 인기 있는 LiDAR localizer 세 가지(KISS-ICP, A-LOAM, hdl-localization)를 차선 너비보다 넓은 4.2 m에서 8.4 m까지 밀어냈습니다.

| 한눈에 보기 | |
|---|---|
| **과제** | LiDAR로 위치를 추정하는 차량을 어디서 차선 밖으로 속일 수 있는지 찾고 증명하기 |
| **입력 → 출력** | 피해 차량 경로의 point cloud 지도 → spoofing 레이저 하나를 둘 최적의 길가 위치 |
| **핵심 아이디어** | Hessian으로 각 점이 scan matching의 가장 약한 방향을 얼마나 떠받치는지 점수를 매기고, 그런 점들이 레이저 하나가 닿는 범위 안에 모이는 frame과 길가 위치를 찾습니다 |
| **실험 환경** | localizer 3종 × 공격 모델 3종 시뮬레이션, 그리고 Velodyne VLP-32c와 추적 레이저를 쓴 실제 지상 차량 |
| **대표 결과** | SMVS 겨냥이 무작위 배치보다 오차 12.6–15.4배. 실제 환경에서 세 localizer 모두 오차 4.2 m 이상 |
| **코드** | 공개: github.com/Keio-CSG/slamspoof |

## 왜 이 논문인가

주차장과 캠퍼스 도로에서 실제 차량을 운용하는 팀이라면, AVP와 robust SLAM 작업 전체가 하나의 가정 위에 서 있습니다. Localizer가 내놓는 pose가 정직하다는 가정입니다. 이 논문은 그 가정을 정면으로 공격합니다. 길가의 값싼 레이저가 LiDAR에 가짜 geometry를 먹일 수 있고, localizer가 그것을 믿고 차를 옆 차선으로 몰아간다는 것을 보여 줍니다.

읽을 가치가 있는 부분은 장비가 아닙니다. LiDAR 점을 주입하거나 지우는 레이저는 이미 있습니다. 새로운 것은, 공격을 하기 전에 경로의 어느 구간이 약한지를 측정하는 방법이고, SLAM degeneracy 분석이 쓰는 바로 그 수학(scan matching Hessian)을 사용합니다. 방어자에게 이 수학은 양날의 칼입니다. 공격자가 약한 지점을 찾는 데 쓰는 바로 그 지표를, 방어자는 자기 localizer가 곧 믿을 수 없게 될 순간을 감지하는 데 쓸 수 있습니다. 방어자의 눈으로 읽으면 LiDAR localization이 어디서 얇아지는지 배우게 됩니다.

## 먼저 알아둘 것

- **LiDAR와 point cloud.** LiDAR는 레이저 빔을 돌리며 반사를 측정해 주변 표면의 3D 점 구름을 만듭니다. Localization은 매 frame마다 이 구름을 읽습니다.
- **Scan matching.** 차량의 pose를 찾기 위해 현재 scan을 기준(사전 지도나 이전 scan들)에 정렬합니다. 두 구름이 가장 잘 겹치게 하는 회전과 이동을 찾습니다. ICP, NDT, feature matching이 대표적인 세 방법입니다.
- **LiDAR spoofing.** 공격자가 피해 LiDAR의 펄스에 맞춰, 실제 반사보다 센 레이저를 쏩니다. **Injection** 공격은 가짜 점을 더하고(없는 벽), **removal** 공격은 실제 점을 지웁니다(보행자를 지움). 두 공격 모두 실제 센서에서 입증되었고, 한 번에 수평 시야의 약 80°까지 덮을 수 있습니다.
- **Hessian과 degeneracy.** Scan matching이 pose를 풀 때 6×6 행렬 H(Hessian)를 만드는데, 각 방향으로 pose를 조금 밀었을 때 정렬 오차가 얼마나 가파르게 오르는지를 나타냅니다. 큰 eigenvalue를 가진 방향은 잘 구속되고(geometry가 붙잡음), 작은 eigenvalue를 가진 방향은 **degenerate**합니다(긴 직선 터널은 그 축 방향 위치를 알려 주지 못합니다). 가장 작은 eigenvalue의 eigenvector가 가장 약한 방향입니다. 이것은 표준적인 SLAM degeneracy 분석이고, 논문은 이를 공격 안내서로 바꿉니다.
- **APE와 RPE.** Absolute Pose Error는 추정 trajectory가 참값에서 전체적으로 얼마나 벗어났는지, Relative Pose Error는 짧은 구간에서의 오차입니다. 둘 다 표준적인 trajectory 지표입니다.

## 문제

LiDAR localization은 자율주행이 요구하는 센티미터 정확도에 도달하는 유일한 기술이고, 그래서 단일 실패 지점이 됩니다. 그런데 지금까지 움직이는 차량에서 이것을 공격하려던 시도는 성공하지 못했습니다.

| 기존 시도 | 한 일 | 여기서 부족한 점 |
|---|---|---|
| Injection/removal 레이저 (Cao, Sato 등) | 실제 센서에서 LiDAR 점을 더하거나 지울 수 있음을 입증 | 물체 *검출*(차가 보행자를 놓치게 함)을 노렸고 *localization*은 아님 |
| Yoshida 등 | 2D-LiDAR SLAM을 조작할 수 있음을 보임 | 2D LiDAR, 실험실 상황이고 조작을 어떻게 실현하는지 말하지 않음. 2D LiDAR로는 차를 몰 수 없음 |
| Fukunaga 등 | 무작위 spoofing으로 사전 지도를 오염 | 주행 중 online localization이 아니라 offline 지도 생성을 공격. 무작위 공격은 x/y 위치를 거의 못 움직인다고 인정 |

공통된 실패는 마지막 줄에 있습니다. **무작위 spoofing은 통하지 않습니다.** Localization이 부분 가림에 견디도록 만들어졌기 때문입니다. Scan의 아무 조각이나 건드려도 나머지 geometry가 pose를 붙잡습니다. 차를 움직이려면 pose를 떠받치는 *특정* 점들을 건드려야 하는데, 길가 레이저 하나로는 한 번에 scan의 제한된 각도 쐐기만 닿을 수 있습니다. 그래서 공격자의 진짜 문제는 탐색 문제입니다. 경로 전체에서 약한 점들이 어디 있고, 그 가운데 충분히 많은 점이 레이저 하나가 함께 맞출 수 있는 하나의 쐐기에 모여 있는가? 기존 연구는 이 질문에 답하지 못했고, SLAMSpoof가 그 빈자리를 채웁니다.

![Figure 2. Spoofing이 LiDAR scan에 미치는 효과. 왼쪽 위: 카메라 영상으로 보행자, spoofer, LiDAR가 보입니다. 왼쪽 아래: 깨끗한 scan(흰 상자 둘이 보행자). 오른쪽 위: injection 공격이 조밀한 가짜 벽(빨간 점)을 scan에 그려 넣습니다. 오른쪽 아래: removal 공격이 보행자의 점을 노이즈로 덮어(점선 상자) 지워 버립니다. (논문 그림)](fig2.jpg)

## 핵심 아이디어

각 점을 그 점을 오염시키면 pose 추정이 얼마나 손상되는지로 점수 매기고, 그 높은 점수의 점들이 레이저 하나의 쐐기 안에 줄지어 서는 지점을 경로에서 찾습니다.

이 점수가 바로 **Scan Matching Vulnerability Score (SMVS)**, 두 층으로 이루어집니다.

- **Point-wise SMVS**는 각 점에 묻습니다. 이 점이 pose의 가장 약하게 구속된 방향을 떠받치고 있는가? 그렇다면 그 점은 이미 흔들리는 pose 부분의 "하중을 받는" 점이고, 오염시키면 그 방향이 무너집니다.
- **Frame-wise SMVS**는 경로의 각 순간에 묻습니다. 하중을 받는 점들이 하나의 각도 쐐기(레이저 하나가 닿는 범위)에 모여 있는가, 아니면 사방에 흩어져 있어 레이저 하나로는 몇 개밖에 못 맞추는가?

**비유.** Pose를 여러 방향으로 뻗은 다리가 떠받치는 탁자라고 생각해 봅시다. Scan matching은 이미 한 방향(degenerate 방향)으로 흔들립니다. 똑똑한 파괴자는 아무 다리나 차지 않습니다. 흔들리는 쪽을 받치고 있는 그 다리를 찾아 찹니다. Point-wise SMVS가 그 다리를 찾고, frame-wise SMVS는 차고 싶은 받침들이 탁자의 같은 쪽, 한 발로 닿는 곳에 모여 있는지 확인합니다.

| | 무작위 spoofing (기존 연구) | SLAMSpoof |
|---|---|---|
| 어디를 공격하나 | 피해 차량이 지나는 아무 곳 | Frame-wise SMVS가 가장 높은 frame과 길가 지점 |
| 무엇을 노리나 | 무작위 각도 조각 | 가장 약한 pose 방향을 받치는 점들 |
| x/y 위치에 대한 결과 | 거의 안 움직임(부분 조작에 강함) | 실제 환경에서 4.2–8.4 m |

## 작동 방식

```flow
1. 경로 복제 | 공격자가 피해 차량 경로를 한 번 주행하며 point cloud 지도를 기록합니다.
2. Point-wise SMVS | 각 점이 가장 약하게 구속된 pose 방향을 얼마나 떠받치는지 Hessian으로 점수를 냅니다.
3. Frame-wise SMVS | 각 frame의 점을 각도로 묶어, 레이저 쐐기 안의 점수는 보상하고 밖의 점수는 깎습니다.
4. 공격 frame 선택 | Trajectory에서 frame-wise SMVS가 가장 높은 frame들을 남깁니다.
5. 핵심 물체 찾기 | 그 frame들의 핵심 방향으로 반직선을 그어 교차점에서 중요한 실제 물체를 찾습니다.
6. Spoofer 배치 | Trajectory에 직선을 맞추고 핵심 물체 상자를 지나는 수직선을 내려, 레이저를 경로에서 10-15 m 떨어뜨려 둡니다.
```

![Figure 3. 세 단계. 왼쪽: 경로를 주행해 지도 위에서 point-wise SMVS를 계산합니다(빨간 선이 trajectory). 가운데: trajectory를 따라가는 frame-wise SMVS를 낮음(파랑, 강건)에서 높음(빨강, 취약)으로 색칠합니다. 오른쪽: 높은 SMVS frame에서 핵심 방향으로 그은 반직선들이 중요한 물체에서 교차하고, 이것이 spoofer를 둘 위치를 정합니다. (논문 그림)](fig3.jpg)

### 1단계: 경로 복제와 지도 확보

위협 모델은 "환경에 놓인 spoofer"입니다. 공격자는 차에 손댈 수 없지만, 피해 차량이 지날 길가에 레이저를 둘 수 있습니다. 공격자는 정해진 경로(자율 셔틀을 떠올리면 됩니다)와 피해 차량이 어떤 LiDAR 모델을 쓰는지(외관이나 사양서로)는 안다고 가정하지만, 안에서 어떤 localization 알고리즘이 도는지는 **모른다**고 가정합니다. 그래서 공격자는 먼저 자기 LiDAR로 경로를 한 번 주행해 point cloud 지도를 기록하고 offline에서 분석합니다.

### 2단계: Point-wise SMVS, 어떤 점이 약한 방향을 떠받치나

여기가 수학적 핵심입니다. Scan matching은 각 source 점 pᵢ와 가장 가까운 target 점 사이의 정렬 잔차 e(T·pᵢ)를 최소화하는 pose T를 추정합니다. 최적화는 Gauss-Newton을 씁니다.

```
Jᵢ = ∂/∂T  e(T·pᵢ)                 (점 i의 잔차가 pose에 따라 어떻게 변하는가)
H_global = Σᵢ Jᵢᵀ Jᵢ                (모든 점을 합한 전체 Hessian)
b_global = Σᵢ Jᵢᵀ e(T·pᵢ)
δT = H_global⁻¹ · b_global          (pose 갱신량)
```

- **Jᵢ**는 점 i 잔차의 Jacobian입니다. 이 점 하나가 구속하는 pose 방향을 가리킵니다.
- **H_global**은 6×6 Hessian(3D pose 기준)입니다. 각 점이 rank-1 조각 JᵢᵀJᵢ를 기여합니다.
- **δT**는 갱신량입니다. 핵심은 마지막 줄입니다. 갱신에는 H_global⁻¹이 필요합니다. H_global에 거의 0인 eigenvalue가 있으면 그 역행렬이 발산하고, pose 갱신이 그 방향으로 **발산**합니다. 그 거의 0인 방향이 바로 geometry가 pose를 구속하지 못하는 곳이고, 공격자가 밀고 싶은 곳입니다.

그래서 공격 계획은 이렇습니다. Frame의 가장 약한 방향을 찾고, 그 방향을 떠받치는 점들을 찾는 것입니다. eigen 계산 두 번이 이를 해냅니다(논문 Algorithm 1).

```
x_min_global = H_global의 가장 작은 eigenvalue의 eigenvector   (frame의 가장 약한 pose 방향)
각 점 pᵢ에 대해:
    i_H_local = Jᵢᵀ Jᵢ                                          (그 점 자신의 Hessian)
    x_max_pi  = 그 점의 가장 큰 eigenvalue의 eigenvector          (pᵢ가 가장 강하게 구속하는 방향)
    I_pi = | x_min_global · x_max_pi |                           (point-wise SMVS)
```

말로 풀면, **I_pi는 한 점이 가장 강하게 구속하는 방향(x_max_pi)이 frame 전체가 가장 약하게 구속하는 방향(x_min_global)과 일치할 때 커집니다.** 그런 점은 혼자서 흔들리는 방향을 떠받치고 있으므로, 지우거나 밀어내는 것이 pose를 발산시키는 가장 싼 방법입니다. 한 방향과 그 반대 방향은 같은 축이므로 절댓값을 취합니다.

식을 읽을 때 주의할 점이 있습니다. 논문 본문은 이것을 `I_pi = |x_max_global · x_min_pi|`로 적어, Algorithm 1(`|x_min_global · x_max_pi|`)과 비교하면 위첨자가 서로 바뀌어 있습니다. 둘은 같지 않고, 양쪽을 둘러싼 설명("H_global의 최소 eigenvalue의 eigenvector가 가장 약한 구속 방향을 나타내고... 각 점의 최대 eigenvalue의 eigenvector가 그 점의 가장 강한 구속을 나타낸다")은 **Algorithm 1**과 맞습니다. 우리는 본문 식을 오타로 보고 Algorithm 1의 식을 따릅니다.

숫자로 감을 잡아 봅시다. 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. Frame의 가장 약한 방향이 x축이라서 x_min_global = (1, 0, 0)이라고 합시다. x 방향을 향한 벽 위의 점은 x를 강하게 구속하므로 x_max_pi ≈ (1, 0, 0)이고 I_pi ≈ |1| = 1입니다. 하중을 받는 점, 높은 점수입니다. y 방향을 향한 벽 위의 점은 x_max_pi ≈ (0, 1, 0)이고 I_pi ≈ 0입니다. 이미 멀쩡했던 방향을 받치고 있어서 오염시켜도 소용없습니다.

논문은 구체적인 잔차가 방법마다 다르다고 밝히면서, 대표로 Generalized ICP (GICP)의 distribution-to-distribution 형태를 씁니다. 모든 방법이 국소 geometry를 맞추므로 비슷하게 행동한다고 가정합니다.

### 3단계: Frame-wise SMVS, 그 약점을 레이저 하나로 닿을 수 있나

길가 레이저 하나는 한 번에 scan의 한 각도 쐐기만 덮어쓸 수 있습니다. 그래서 높은 점수의 점이 가득한 frame이라도 그 점들이 차 주위에 흩어져 있으면 공격하기 어렵습니다. Frame-wise SMVS는 핵심 점들이 하나의 쐐기에 몰려 있는 frame에 보상을 줍니다.

먼저 각 점을 수평 azimuth 각도로 묶습니다.

```
θ_pi = arctan( y_pi / x_pi )
```

차 주위 360°를 n개 쐐기 R_k로 나눕니다. 논문은 n = 72를 써서 쐐기 하나가 5°입니다. 각 쐐기는 그 안의 point-wise 점수의 합을 받습니다.

```
score_Rk = Σ (쐐기 R_k 안의 점 pm에 대한 I_pm)
```

점수가 가장 높은 쐐기가 자연스러운 조준점이고, 그 index를 k_center라고 합니다. 다른 쐐기의 조준점으로부터의 각도 거리는 d_k = |k_center − k| (mod n)입니다. 레이저는 조준점 주위 약 ±40°, 즉 양쪽으로 8쐐기에 닿으므로 논문은 임계값 d_th = 8을 두고 feasibility 가중치를 정의합니다.

```
f(d_k) = −d_k + d_th          ( = d_th − d_k )
```

이 가중치는 닿는 범위 안(d_k < 8)에서 양수, 경계에서 0, 그 너머에서 음수입니다. Frame 점수는 각 쐐기의 점수에 feasibility를 곱해 더합니다.

```
Frame-wise SMVS = Σ_k  score_Rk · f(d_k)
```

- 중요하면서(score_Rk 높음) 닿는(d_k 작음, f 양수) 쐐기는 크게 더합니다.
- 중요하지만 닿지 않는(d_k 큼, f 음수) 쐐기는 뺍니다. 그 점수는 레이저가 못 건드리는 점들의 것이고, 건드리지 못한 점들이 pose를 계속 바로잡기 때문입니다.

결과적으로 **열려 있고 한쪽으로 치우친 장면은 높은 점수(취약)를, 둘러싸이고 사방이 균일한 장면은 낮은 점수(강건)를 받습니다.** 보고된 점수는 음수입니다(취약한 frame은 −20, 강건한 frame은 −9975 같은 값). 더 음수일수록 중요한 geometry가 레이저 쐐기 바깥에 더 많이 있다는 뜻입니다.

![Figure 4. 왼쪽: 한 frame의 point-wise 점수(score_Rk)를 각도별로 그린 극좌표 그림이고, 색이 칠해진 돌출부가 핵심 점이 몰린 곳입니다. 오른쪽: feasibility 개념. 취약한 돌출부가 공격 쐐기 안(초록, Ang < Ang_th)에 들면 점수를 보상하고, 밖(파랑)에 들면 깎습니다. Frame-wise SMVS는 쐐기마다 score_Rk × (Ang − Ang_th)를 더합니다. (논문 그림)](fig4.jpg)

![Figure 5. 두 frame. 왼쪽, SMVS = −9975(강건): point cloud가 여러 방향으로 퍼져 있어, 공격 쐐기 밖의 점들이 여전히 pose를 붙잡습니다. 오른쪽, SMVS = −20(취약): geometry가 한쪽으로 치우쳐(열린 공간) 레이저 하나가 하중을 받는 점 거의 전부를 건드릴 수 있습니다. (논문 그림)](fig5.jpg)

Figure 5가 두 극단을 분명히 보여 줍니다. 왼쪽에서는 scan이 차 주위를 한 바퀴 감싸므로(모든 방향에 점), 어느 쐐기를 오염시켜도 나머지가 위치를 잡습니다. 매우 음수인 SMVS, 강건합니다. 오른쪽에서는 쓸모 있는 geometry가 한쪽에 몰려 있어 레이저 하나가 그것을 덮습니다. SMVS가 0에 가깝고, 취약합니다.

### 4-5단계: Frame 선택과 핵심 물체 찾기

Trajectory를 따라 frame-wise SMVS를 읽으면 약한 구간이 나옵니다. 높은 SMVS frame에 대해 공격자는 각 frame에서 핵심 점 무리의 방향을 추정합니다. 각 frame 위치에서 그 방향으로 반직선을 긋고 여러 frame에 걸쳐 교차시키면, 그 frame들이 모두 의존하는 **물리적 물체**(특정 벽, 기둥, 건물)를 가리킵니다. 그 물체의 반사를 건드리면 여러 frame을 한꺼번에 손상시킵니다.

### 6단계: Spoofer 배치

핵심 물체를 레이저 위치로 바꾸는 방법은 이렇습니다. 교차점의 이상치를 버리고(평균 ±2σ 안의 점만 남김), 남은 교차점의 bounding box를 잡고, top-SMVS 점들에 최소제곱으로 trajectory에 직선 f(x) = m·x + n을 맞춥니다. Spoofer는 box 중심 (C_x, C_y)를 지나는 수직선 위에 둡니다.

```
g(x) = (−1/m)·x + (−m·C_x + C_y)
```

실제로 레이저는 경로에서 10-15 m 떨어뜨립니다. 효과를 낼 만큼 가깝고, 피해 차량을 빔 안에 충분히 오래 둘 만큼 먼 절충점입니다. Box 중심을 쓰면 넓은 중앙 영역이 덮여서 실제 배치에 여유가 생깁니다.

## 예시로 따라가기

**논문에 실린 실제 경로.** Figure 1이 실외 시연입니다. 피해 차량, 즉 Velodyne VLP-32c를 단 지상 차량이 흰색 benign trajectory를 따라 "start"에서 "goal"로 주행합니다. 공격자는 SMVS로 경로를 점수 매기고, frame-wise SMVS가 정점을 찍는 "Spoofer" 지점에 추적 레이저 하나를 두었습니다.

![Figure 1. 실제 환경 시연. 흰 선이 start에서 goal까지의 깨끗한 trajectory입니다. 점선 빨간 선들이 공격받은 trajectory이고 localizer마다 하나씩입니다. Spoofer 하나(표시됨)가 높은 SMVS 길가 지점에 있습니다. 삽입된 표는 HFR 공격의 유발 오차(APE)를 줍니다. KISS-ICP 8.379 m, A-LOAM 6.127 m, hdl-localization 4.217 m. (논문 그림)](fig1.jpg)

| 단계 | 일어나는 일 |
|---|---|
| 정찰 | 공격자가 경로를 주행하고 지도를 만들고 SMVS를 계산해, 한 열린 구간이 거의 0(취약)인 frame-wise SMVS를 가진다는 것을 알아냅니다. |
| 조준 | 취약한 frame들의 반직선이 길가 물체에서 교차하고, 레이저를 수직선 위 경로에서 10-15 m 떨어진 곳에 둡니다. |
| 공격 | 피해 차량이 그 구간에 들어오면 레이저가 각 scan의 핵심 쐐기를 덮어씁니다. |
| 효과 | 각 localizer의 pose가 약한 방향으로 흘러갑니다. KISS-ICP는 8.4 m, A-LOAM은 6.1 m, hdl-localization은 4.2 m 벗어나고 모두 차선을 넘습니다. |

공격자는 피해 차량이 어떤 알고리즘을 쓰는지 몰랐는데도 세 가지 모두 무너졌습니다. SMVS가 측정하는 같은 geometric 약점을 공유하기 때문입니다. 이것이 논문의 핵심 주장입니다. 취약함은 한 구현의 성질이 아니라 *장면 geometry와 scan matching 원리*의 성질입니다.

**하드웨어.** Figure 6이 장비를 보여 줍니다. EPC 9126HC 보드 위의 laser diode(SPL PL90_3)를 2인치 f = 50 mm plano-convex 렌즈로 collimate하고, servo 회전대 위 IR 카메라 tracker가 최대 50 m 떨어진 움직이는 피해 차량을 조준합니다.

![Figure 6. (a) 실외 설정: spoofer와 피해 차량이 최대 50 m 떨어짐. (b) 레이저 보드: 피해 LiDAR 파장의 laser diode를 렌즈로 collimate. (c) Tracker: IR 카메라가 피해 LiDAR를 찾고 servo 회전대가 빔을 계속 맞춤. (d) 피해 차량, VLP-32c를 실은 Whill CR2 휠체어형 차량. (논문 그림)](fig6.jpg)

## 결과

**실험 구성.** 세 가지 연구입니다. (1) SMVS가 취약함을 예측하는가? Figure 1 같은 코스를 따라 16가지 spoofer 배치를 시뮬레이션하고 각각 10회 돌려, APE(전체 trajectory 오차)와 peak RPE(짧은 구간 오차)를 측정했습니다. (2) 배치 방법이 baseline을 이기는가? 무작위 단일 spoofer 배치 200회, 그리고 top-10 SMVS frame을 단순히 고르는 방법과 비교했습니다. (3) 실제로 통하는가? 위 실외 장비를 지상 차량에서 돌렸습니다. Localizer 세 가지를 시험했습니다. KISS-ICP(local map에 ICP), A-LOAM(edge/plane feature), hdl-localization(사전 지도에 NDT, 지도는 A-LOAM을 먼저 돌려 만듦). 기존 연구의 공격 모델 세 가지를 시뮬레이션했습니다. Salt-and-pepper 노이즈를 남기는 HFR removal, 노이즈를 지운 HFR removal, 80° injection 벽입니다. SMVS는 쐐기 n = 72(각 5°)와 d_th = 8(±40° 도달)을 쓰고, 점 중요도는 GICP로 계산했습니다.

**SMVS와 유발 오차** (Table I. APE는 m, 평균 ± 표준편차, SMVS로 구간을 나눔. 맨 위 구간이 가장 취약)

| SMVS 구간 | KISS-ICP, injection | A-LOAM, injection | hdl, injection |
|---|---|---|---|
| −10000 < S < −6000 | 0.623 ± 0.182 | 0.124 ± 0.069 | 0.328 ± 0.159 |
| −6000 < S < −3000 | 0.946 ± 0.069 | 0.089 ± 0.014 | 0.394 ± 0.017 |
| −3000 < S < −1000 | 7.732 ± 0.947 | 0.357 ± 0.080 | 0.346 ± 0.115 |
| −1000 < S (가장 취약) | 16.74 ± 2.071 | 4.094 ± 3.595 | 2.954 ± 5.132 |

HFR 공격에서도 같은 도약이 나타납니다. KISS-ICP의 경우 HFR(노이즈 유지)은 0.19 m(매우 음수인 SMVS)에서 8.80 m(S > −1000)로, HFR(노이즈 제거)은 0.16 m에서 1.32 m로 오릅니다.

**배치 방법** (Table II. APE는 m, Figure 1 같은 코스)

| 공격 | 무작위 | Top-10 SMVS | SLAMSpoof |
|---|---|---|---|
| HFR (노이즈) | 1.122 ± 3.029 | 0.375 ± 0.190 | 14.13 ± 3.684 |
| Injection | 0.714 ± 1.759 | 0.401 ± 0.164 | 11.00 ± 3.684 |

**실제 환경** (Table III. 유발 위치 오차, m)

| 공격 | KISS-ICP | A-LOAM | hdl-localization |
|---|---|---|---|
| HFR | 8.379 | 6.127 | 4.217 |
| Injection | 4.781 | 4.075 | 2.777 |

표를 읽는 법은 다음과 같습니다.

- **SMVS가 취약함을 순서대로 정렬합니다.** −1000 아래에서는 오차가 1 m 미만으로 머물다가, −1000을 넘으면 몇 m로 뛰고 회전 오차가 폭발합니다(KISS-ICP injection에서 1.8° → 30.8°). −1000은 실질적인 위험 경계선이고, 논문도 사이트가 이 값을 넘으면 다른 센서를 더하라고 제안합니다.
- **겨냥이 전부입니다.** SLAMSpoof의 배치가 무작위를 HFR에서 12.6배, injection에서 15.4배 이겼습니다. 무작위 spoofing은 차를 거의 못 움직였는데(약 1 m), 바로 이것이 기존 공격이 실패한 이유입니다.
- **Top-10만으로는 부족합니다.** 교차/geometry 단계 없이 높은 SMVS *frame*만 고르면(Top-10 SMVS) 약 0.4 m에 그쳤습니다. 공격이 통하려면 취약한 frame을 물리적 레이저 위치로 바꿔야 합니다(5-6단계).
- **시뮬레이션에서는 injection이, 실제에서는 removal이 더 셉니다.** 시뮬레이션에서는 단단한 가짜 벽이 (가림 처리로 이미 견디는) 빠진 점보다 SLAM이 거부하기 어렵습니다. 실제 시연에서는 순서가 뒤집혔습니다. 충분한 injection 점을 동기화하기 어려워, LiDAR의 32개 layer 중 8-10개만 주입할 수 있었기 때문입니다.
- **Salt-and-pepper 노이즈를 남기는 것이 더 해로웠습니다.** KISS-ICP와 hdl에서는 HFR 노이즈를 (깨끗이 제거된 것으로 모델링하지 않고) 남기는 쪽이 더 큰 피해를 주었습니다. 그러니 좋은 denoising 전처리 자체가 부분적인 방어입니다.
- **세 localizer 모두 무너졌습니다.** 세 가지 다른 matching 원리(ICP, feature, NDT)와 두 가지 방식(local map, 사전 지도)에 걸쳐 4.2-8.4 m 벗어났습니다. 약점은 공유됩니다.

## 한계

- **고정되고 알려진 경로.** 방법 전체가 공격자가 피해 차량의 경로를 미리 알고 지도를 만들 수 있다고 가정합니다. 정해진 셔틀에는 맞지만 아무 차에는 맞지 않습니다.
- **LiDAR만 쓰는 피해 차량, fusion 없음.** 위협 모델은 피해 차량이 IMU나 GNSS 없이 LiDAR만 쓴다고 가정합니다. 논문이 직접 권하는 방어인 IMU/GNSS fusion이 공격을 무디게 하겠지만, 얼마나 줄이는지는 측정하지 않습니다.
- **실제 코스 하나, 차량 하나.** 물리 시연은 느린 휠체어형 차량 위에서 ≤50 m 거리의 실외 경로 하나이고, 도로 속도의 차가 아닙니다. 일반성은 대부분 시뮬레이션이 떠받칩니다.
- **Injection은 실현하기 어렵습니다.** 32개 layer 중 8-10개만 주입할 수 있어, 가장 강한 시뮬레이션 공격이 실제에서는 가장 약합니다. 진짜 위협은 removal/노이즈 공격입니다.
- **식의 불일치.** Point-wise SMVS가 두 가지로 적혀 있습니다(Algorithm 1 대 본문 식, 위첨자가 바뀜). 공개된 코드를 보면 어느 쪽을 돌렸는지 알 수 있을 것입니다. 우리는 Algorithm 1을 따랐습니다.
- **지표가 GICP 같은 거동을 가정합니다.** 점 중요도를 GICP 잔차로 계산하고 A-LOAM의 feature matching과 hdl의 NDT에도 그대로 옮겨진다고 가정합니다. 결과가 가정을 뒷받침하지만, 공격자가 계산하는 Hessian은 피해 차량의 정확한 Hessian이 아닙니다.
- **임계값이 손으로 정해졌습니다.** n = 72, ±40° 도달, d_th = 8, 10-15 m 거리가 특정 레이저에서 나온 값입니다. 다른 장비에는 다시 맞춰야 합니다.
- **방어는 논의만 하고 시험하지 않습니다.** Pulse-signature LiDAR와 IMU fusion을 방어책으로 언급하지만 평가하지 않습니다.

## 궁금할 만한 질문

**Q. 무작위 레이저는 실패하는데 왜 겨냥한 레이저는 통하나요?**
Localization이 부분 가림에 일부러 강하게 만들어졌기 때문입니다. Scan의 무작위 조각을 잃어도 나머지 geometry가 pose를 잡습니다. Pose를 움직이려면 가장 약한 방향을 구속하는 특정 점들을 오염시켜야 하는데, 그 점들은 작고 특정한 집합입니다. SMVS가 그것을 찾고, 무작위로 뿌리면 대부분 상관없는 점을 맞춥니다. 기존 무작위 공격이 x/y를 거의 못 움직인 이유입니다(Table II, 약 1 m 대 11-14 m).

**Q. 어떤 알고리즘이 도는지 모르는데 어떻게 공격자 하나가 세 가지를 다 깨나요?**
세 가지 모두 같은 종류의 문제(국소 geometry 정렬)를 풀기 때문에, 주어진 장면에서 같은 degenerate 방향을 공유합니다. SMVS는 대표(GICP) Hessian을 통해 *장면 geometry*의 성질을 측정하고, 그 성질이 ICP, feature, NDT 방법 모두의 실패를 예측합니다(Table I). 공격자는 코드가 아니라 장면을 노립니다.

**Q. SMVS는 그냥 SLAM degeneracy 분석에 새 이름을 붙인 것 아닌가요?**
같은 대상, 즉 scan matching Hessian의 가장 작은 eigenvalue/eigenvector 위에 서 있습니다. Degeneracy 검출이 이미 믿을 수 없는 방향을 표시하는 데 쓰는 것입니다. SMVS는 두 가지를 더합니다. 어떤 점이 그 약한 방향을 받치는지에 대한 점별 점수, 그리고 그 점들이 레이저가 닿는 쐐기 하나에 모여 있는지에 대한 frame별 점수입니다. 둘째는 공격에 특화된 것이고, 첫째는 기존 observability 연구에 가깝습니다.

**Q. Point-wise와 frame-wise SMVS의 차이를 한 줄씩 말하면?**
Point-wise: *어떤 점*이 흔들리는 pose 방향에 가장 중요한가. Frame-wise: *경로의 어느 순간*에 그 점들이 레이저 하나로 맞출 수 있는 곳에 모여 있는가. 둘 다 필요합니다. 중요한 점이 사방에 흩어져 있으면(Figure 5 왼쪽) spoofer 하나로부터 안전합니다.

**Q. 차를 방어한다면 이 논문은 무엇을 하라고 알려 주나요?**
세 가지입니다. 운용 사이트에 SMVS를 돌려 −1000을 넘는 구간을 고위험으로 보십시오(논문 자체의 조언). IMU와 GNSS를 fusion해, 오염된 LiDAR 방향을 dead reckoning으로 교차 확인하십시오. 그리고 denoising 전처리를 두십시오. Salt-and-pepper 변형은 노이즈를 남겼을 때 더 큰 피해를 주었기 때문입니다.

**Q. AVM이나 카메라 기반 localization이 더 안전할까요?**
*이* 레이저에 대해서는 부분적으로 그렇습니다. 공격은 LiDAR 반사를 콕 집어 덮어씁니다. 하지만 더 깊은 교훈은 센서가 아니라 geometric degeneracy입니다. 같은 열린 한쪽 장면에서는 카메라나 AVM 시스템도 자기만의 약한 방향(feature가 적고 질감이 반복됨)을 가집니다. 안전한 답은 단일 센서를 다른 단일 센서로 바꾸는 것이 아니라, 약한 방향이 겹치지 않는 여러 센서를 겹쳐 쓰는 redundancy입니다.

## 실전 관점

**주차 스택에서의 위치.** AVP와 robust SLAM이 의존하는 localization 층을 직접 stress test하는 논문입니다. SMVS의 Hessian 분석은 LiDAR SLAM에서 degeneracy를 검출하는 바로 그 observability 수학이므로, 공격이 있든 없든 "지금 내 pose를 믿어도 되는가?"를 묻는 online monitor에 그대로 꽂힙니다. 주차장은 Figure 5의 취약한 경우에 가깝습니다. 길게 반복되는 기둥 열이 한쪽으로 치우친 정보 적은 geometry를 주므로, 적이 없어도 주차장은 취약하게 점수가 나올 가능성이 큽니다.

**실제 차에서 문제가 될 부분.** 실내 주차 차량은 흔히 LiDAR와 AVM을 함께 쓰는 쪽이고, AVM 경로가 여기에 걸립니다. 주차장의 AVM 기반 localization은 반복되는 주차선과 똑같은 기둥을 보는데, 이것이 바로 SMVS가 보상하는 degenerate geometry입니다. 레이저도 필요 없이 나쁜 통로 하나만 있으면 pose가 약한(통로) 방향으로 밀립니다. 실내에서 LiDAR만 돌린다면, 엉뚱한 자리의 반사면 하나로도 localization을 믿을 수 없게 만들 수 있다고 SLAMSpoof는 말합니다. weighted GICP를 쓴 AVM SLAM(Sensors 2023)은 LiDAR 방향이 degenerate할 때 AVM 채널이 버티는지 시험할 자연스러운 자리입니다.

**일주일 안에 해 볼 실험.** 공개된 SMVS 코드를 직접 모은 주차장 로그에 옮기고, 기록된 AVP 경로를 따라 frame-wise SMVS를 계산합니다. 레이저는 필요 없습니다. −1000을 넘는 frame을 표시하고, localizer의 covariance가 실제로 치솟는 지점과 맞춰 보기만 하면 됩니다. SMVS가 그 localizer 자신의 degeneracy 취약 지점을 예측한다면, LiDAR/AVM이 얇아지는 바로 그곳에서 planner에게 속도를 줄이거나 wheel odometry에 기대라고 알려 주는, 공짜이고 원리에 기반한 "저신뢰 구역" 검출기를 얻는 셈입니다.

**논문 아이디어.** 이 논문은 공격합니다. 방어 쪽은 활짝 열려 있습니다. "SMVS 기반 적응형 센서 가중" 방식, 즉 높은 SMVS frame에서만 LiDAR를 낮추고 IMU/wheel odometry/AVM을 높이는 방식은 깔끔한 robust localization 기여가 되고, AVM-GICP SLAM을 실제 안전 이야기로 잇습니다. IMU/GNSS fusion이 SMVS가 예측하는 오차를 얼마나 줄이는지 주장만 하지 말고 측정하는 것이, 저자들이 남겨 둔 또 하나의 열린 질문입니다.

## 용어 정리

- **Scan matching**: 현재 LiDAR scan을 지도나 이전 scan에 정렬해 차량 pose를 추정하는 일.
- **LiDAR spoofing (injection / removal)**: 피해 차량의 scan에 가짜 점을 더하거나 실제 점을 지우는 레이저.
- **Hessian (scan matching의)**: 각 pose 방향이 얼마나 잘 구속되는지를 eigenvalue로 나타내는 6×6 행렬. 거의 0인 eigenvalue는 degenerate하고 구속되지 않은 방향을 뜻합니다.
- **Degeneracy**: 어떤 방향으로 pose를 결정하지 못하는 geometry(축 방향의 직선 터널).
- **Point-wise SMVS**: 한 점이 frame의 가장 약하게 구속된 pose 방향을 얼마나 강하게 떠받치는지에 대한 점별 점수.
- **Frame-wise SMVS**: 높은 점수의 점들이 레이저 하나의 각도 범위 안에 드는지에 대한 frame별 점수.
- **APE / RPE**: 전체 trajectory에 대한 absolute pose error / 짧은 구간에 대한 relative pose error.
- **Spoofer-in-environment 위협 모델**: 공격자가 피해 차량의 알려진 경로 길가에 장치를 두되 차량에는 손대지 않는 모델.
