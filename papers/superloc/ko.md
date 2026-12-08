> **TL;DR** SuperLoc은 LiDAR와 IMU로 기존 3D 지도 위에서 로봇의 위치를 추정하는 시스템이고, scan을 정합하기 전에 "이 scan이 정합될 수 있는가"부터 확인합니다. 매칭된 point와 표면 법선만 보고 여섯 개 pose 방향마다 constraint가 몇 개씩 걸리는지 센 다음 0과 1 사이의 confidence로 바꾸고, confidence가 낮은 방향에만 다른 odometry를 끌어다 씁니다. 동굴, 계단, 긴 복도에서 주행한 7개 run에서 지도 point 중 잘못 놓인 비율은 0.50–23.99%였고, HDL localization은 2.15–58.49%, FAST-LIO localization은 13.70–95.89%였습니다.

| 한눈에 보기 | |
|---|---|
| **과제** | Scan이 일부 방향만 구속하는 곳(복도, 동굴, 계단)에서도 기존 LiDAR 지도 위의 위치를 놓치지 않기 |
| **입력 → 출력** | LiDAR scan + IMU + 기존 지도 + 다른 odometry의 상대 pose → 6-DoF pose, 그리고 x, y, z, roll, pitch, yaw 각각의 confidence(0–1) |
| **핵심 아이디어** | 최적화 전에 point-to-plane 매칭마다 가장 강하게 구속하는 방향을 label로 붙이고, label 개수를 세어 방향별로 (1 − confidence)만큼 pose prior에 가중치를 줍니다 |
| **실험 환경** | 자체 7개 run(동굴 4, 다층 건물 1, 복도 2, 각 270–690 m)과 FARO ground-truth 지도, 그리고 SubT-MRS 8개 sequence |
| **대표 결과** | 7개 run 모두에서 outlier 비율 최저(예: Cave01에서 0.50% vs 2.87%). SubT-MRS 평균 ATE 0.272, 차순위는 0.588 |
| **코드** | 코드와 8개 환경의 데이터셋을 공개한다고 밝혔고, 논문 첫 페이지에 프로젝트 페이지 superodometry.com/superloc이 적혀 있습니다 |

## 왜 이 논문인가

LiDAR 지도가 이미 있는 지하 주차장을 차가 달린다고 생각해 봅시다. 양쪽이 맨벽인 60 m 통로를 지나는 동안 scan은 매번 똑같이 보입니다. 벽 두 개, 바닥, 천장뿐입니다. 이 scan은 양쪽 벽까지의 거리는 아주 정확하게 알려 주지만, 통로를 따라 얼마나 나아갔는지는 거의 알려 주지 않습니다. 이런 통로에서 scan matching 기반 localization은 요란하게 실패하지 않습니다. 벽을 따라 앞이나 뒤로 조용히 미끄러지고, optimizer는 수렴했다고 보고하며, 다음 기둥이 보일 때쯤에는 pose가 50 cm쯤 틀어져 있습니다.

흔히 쓰는 대책은 최적화 문제를 만든 뒤에 Hessian 행렬의 eigenvalue (고유값)를 살펴보고, 어떤 eigenvalue가 threshold 아래로 내려가면 그 방향을 믿지 않는 것입니다. 문제는 이 threshold를 센서와 장소가 바뀔 때마다 다시 맞춰야 한다는 점입니다.

Carnegie Mellon의 Super Odometry 팀이 만든 SuperLoc은 이 검사를 front end로 옮깁니다. 매칭 자체를 보고 "이 point들이 실제로 어느 방향을 구속하는가"라는 더 단순한 질문을 던지고, 개수를 세어 답합니다. 답은 방향마다 0과 1 사이의 값 하나이고 장소별 조정이 필요 없습니다. 같은 값이 두 번째 odometry를 얼마나 믿을지도 정합니다. 기존 ICP 파이프라인에 덧붙일 수 있을 만큼 작은 아이디어라서 꼼꼼히 읽어 볼 가치가 있습니다.

## 먼저 알아둘 것

- **지도 기반 localization과 odometry의 차이.** Odometry (주행 거리 추정)는 직전 frame 이후 로봇이 얼마나 움직였는지를 추정하므로 오차가 끝없이 쌓입니다. 지도 기반 localization (위치 추정)은 scan을 매번 미리 만든 지도에 정합하므로, 정합이 맞는 한 오차가 일정 범위 안에 머뭅니다. 이 논문은 후자를 다룹니다. 지도와 초기 pose는 주어집니다.
- **Point-to-plane ICP.** ICP는 두 단계를 반복해 scan을 지도에 맞춥니다. Scan의 point p마다 가까운 지도 point q를 찾고, 어긋남이 줄어들도록 scan을 움직입니다. Point-to-plane 방식에서는 어긋남을 q의 표면 법선 n 방향으로만 잽니다. 즉 p가 그 표면에서 얼마나 떠 있는지만 봅니다. 표면을 따라 미끄러지는 움직임에는 비용이 없습니다. 평평한 벽에는 맞는 모델이지만 바로 이 성질이 문제의 뿌리입니다.
- **Degeneracy (퇴화).** 보이는 표면이 모두 한 방향(복도의 긴 축)과 평행하면 그 방향의 움직임을 막아 주는 매칭이 하나도 없습니다. 문제가 **under-constrained** 상태가 되어 여러 pose가 scan에 똑같이 잘 맞습니다. 논문은 이것이 constraint가 부족해서 생기는 문제이지 잘못된 매칭 때문이 아니라고 강조합니다. 그래서 outlier (이상치) 제거로는 해결되지 않습니다.
- **Hessian과 eigenvalue.** 정합을 least squares로 풀 때 H = JᵀJ 행렬(J는 각 residual을 pose로 미분한 것을 쌓은 행렬)은 pose의 방향마다 cost가 얼마나 가파르게 올라가는지를 나타냅니다. Eigenvalue가 아주 작으면 그 방향으로는 cost가 평평하다는 뜻입니다. 고전적인 degeneracy 검출은 이 eigenvalue에 threshold를 겁니다.
- **Factor graph와 prior factor.** Factor graph는 추정 문제를 오차 제곱 항("factor")들의 합으로 쓰고 항마다 가중치를 둡니다. **Pose prior** factor는 "이 두 frame 사이의 움직임은 다른 센서가 잰 값과 비슷해야 한다"는 항입니다. 가중치에 따라 이 항이 결과를 좌우할 수도 있고 무시될 수도 있습니다.

## 문제

논문은 기존 시스템이 degeneracy에 대응하는 방식과 각각의 한계를 다음과 같이 정리합니다.

| 접근 | 동작 방식 | 한계 (논문의 설명) |
|---|---|---|
| 수동적인 tight coupling | 모든 센서를 하나의 큰 최적화에 넣고 서로 보완해 주기를 기대합니다 | 계산량이 크고, 센서 종류 사이의 가중치를 맞추기 어렵습니다 |
| Solution remapping (Zhang 등, 2016)과 유사 기법 | Hessian을 eigen-decomposition하고 eigenvalue가 threshold보다 큰 방향으로만 pose를 갱신합니다 | 검사가 최적화 도중에 이루어져 임박한 실패를 막기에는 "너무 늦습니다". Threshold를 환경마다 다시 맞춰야 합니다. Degeneracy가 생긴 바로 그 상황에서 Hessian이 수치적으로 불안정합니다 |
| Robust kernel | Outlier처럼 보이는 residual의 가중치를 낮춥니다 | Degeneracy는 constraint가 틀린 것이 아니라 없는 것입니다 |
| 기존 지도 기반 localization (HDL localization, localization으로 쓴 FAST-LIO, PALoc 등) | Scan-to-map 정합, 일부는 global factor graph 사용 | 표준적인 조건에서만 검증했고 robustness보다 정확도에 맞춰져 있습니다 |

방법 절에서는 Hessian 기반 불확실성 추정의 한계를 네 가지로 압축합니다. (i) 너무 늦게 알게 되고, (ii) 환경마다 threshold가 달라야 하며, (iii) 수치적으로 불안정할 수 있고, (iv) 다른 센서에 가중치를 얼마나 줄지 알려 주지 않습니다. SuperLoc의 세 모듈이 이 순서대로 대응합니다. Alignment risk 예측이 (i)을, 개수를 세는 방식의 confidence가 (ii)와 (iii)을, active sensor fusion이 (iv)를 맡습니다.

![Figure 1. 계단에서 본 아이디어 요약. 왼쪽 위: 같은 scan 정합을 세 시점에서 본 모습으로, 주황색은 잘 맞은 부분이고 빨간색은 scan이 어긋나기 시작한 부분입니다. 왼쪽 아래: 각 시점의 x, y, z, roll, pitch, yaw confidence 막대입니다. 정합이 완전히 실패하는 T = n보다 훨씬 전에 z 막대가 줄어듭니다. 가운데: 기존 알고리즘에서는 계단 지도가 기울어져 벗어나고(빨강), SuperLoc에서는 실제 계단 위에 머뭅니다(주황). 오른쪽: 세 종류의 실험 장소. (논문 그림)](fig1.jpg)

Figure 1이 논문의 주장을 보여 줍니다. 계단에서는 센서에 벽이 주로 보여서 수직 방향을 결정하기 어려워집니다. T = 1에서 지도는 아직 대체로 맞아 보이지만 z confidence는 이미 눈에 띄게 낮습니다. 최적화가 틀어지기를 기다리는 시스템은 T = n이 되어서야 반응하고, 그때는 이미 늦습니다.

## 핵심 아이디어

매칭된 point 하나하나를 증인이라고 생각하면 됩니다. 법선이 y를 향하는 벽 위의 point는 y 방향 움직임에 대해서는 증언할 수 있지만 x 방향 움직임은 전혀 모릅니다. **모든 매칭에 "가장 강하게 구속하는 pose 방향"이라는 label을 하나씩 붙이고 label 개수를 셉니다.** 여섯 방향이 label을 약 1/6씩 나눠 가지면 건강한 scan입니다. 어느 한 방향에 label이 거의 없으면 그 방향이 곧 drift한다는 뜻이고, ICP를 한 번도 돌리지 않고 이 사실을 알 수 있습니다.

그리고 이 값을 두 번 씁니다. **어디에** 도움을 넣을지(label이 부족한 방향)와 **얼마나** 넣을지(부족할수록 외부 odometry에 더 큰 가중치)를 같은 값이 정합니다.

**비유.** 재판을 시작하기 전에 판사가 증인 명단을 봅니다. 답해야 할 질문은 여섯 개입니다. 2번 질문에 대해 말할 수 있는 증인은 200명인데 1번 질문은 3명뿐이라면, 증언을 듣지 않아도 1번 질문의 판결이 부실할 것을 알 수 있습니다. 그래서 1번 질문에 한해 외부 전문가를 부르고, 증인이 부족한 만큼 발언권을 줍니다. 이 그림에서 Hessian 기반 방법은 재판을 다 치른 뒤에 판결문을 검토하는 쪽입니다.

| | Hessian eigenvalue 방식 | SuperLoc |
|---|---|---|
| 시점 | 최적화 도중 또는 이후 | 최적화 전, 매칭만 보고 |
| 재는 것 | H의 eigenvalue 절댓값 | 각 방향을 뒷받침하는 매칭의 비율 |
| Threshold | 센서와 장소마다 선택 | [0, 1] 범위의 상대값. 논문은 대부분의 장면에서 0.2 미만이면 위험 신호라고 보고합니다 |
| 대응 | 약한 방향의 갱신을 막습니다 | 다른 odometry의 상대 pose prior를 1 − confidence 가중치로 추가합니다 |

## 작동 방식

```flow
1. Feature 추출과 매칭 | LiDAR scan에서 point, line, plane feature를 뽑아 KD-tree로 지도와 매칭합니다. Plane 매칭마다 point p와 법선 n이 나옵니다.
2. Alignment risk 예측 | 매칭마다 6차원 벡터 (p × n, n)이 회전과 병진을 얼마나 구속하는지 알려 줍니다. 최적화는 필요 없습니다.
3. Observability 추정 | 매칭마다 가장 강한 방향을 label로 붙이고 방향별 개수를 센 뒤 비율을 [0, 1] 범위의 confidence로 바꿉니다.
4. Pose prior 구성 | 다른 odometry가 준 상대 pose에 방향별로 I − (confidence) 가중치를 줍니다.
5. Joint optimization | Factor graph가 LiDAR residual, IMU preintegration factor, pose prior를 함께 최소화합니다.
```

![Figure 2. 시스템 개요. 아래 줄: LiDAR, IMU, 선택 사항인 camera가 feature 추출(point-to-point, point-to-plane, point-to-line)로 들어가고, 빨간 테두리의 새 모듈 세 개가 차례로 이어집니다. 위 줄: 이 모듈들이 하는 일입니다. 법선이 붙은 평면 조각에서 point-plane correspondence가 나오고, "PCA Computation" 아래의 식이 매칭 하나의 Jacobian이며, 막대 그래프가 그 결과인 confidence(여기서는 x가 거의 비어 있음), 오른쪽의 색칠된 point cloud가 "observability scan"입니다. (논문 그림)](fig2.jpg)

SuperLoc은 같은 팀의 이전 odometry 시스템인 Super Odometry를 기존 지도 위의 localization으로 확장한 것입니다. 논문은 Figure 2의 빨간 상자 세 개만 설명하고, 나머지(feature 추출, LiDAR residual의 정확한 형태, IMU 처리)는 Super Odometry 논문을 참고하라고 합니다.

### 1단계: Feature 추출과 매칭

Scan을 feature로 줄여 지도와 매칭합니다. KD-tree(최근접 이웃을 찾는 탐색 구조)로 k개의 쌍 (p_i, q_i)를 찾습니다. p_i는 scan의 point, q_i는 매칭된 지도 point, n_i는 q_i에서의 표면 법선입니다. Figure 2 위 줄의 다음 블록에는 "PCA computation"이라고 적혀 있습니다. Point 조각에 principal component analysis를 하면 조각이 가장 얇은 방향, 즉 법선 방향을 얻습니다.

ICP가 찾으려는 것은 point-to-plane 오차를 최소화하는 회전 R과 병진 t(LiDAR frame 기준)입니다.

```
E = Σ_i ( (R·p_i + t − q_i) · n_i )²          (Eq. 1)
```

풀어 쓰면 이렇습니다. 모든 scan point를 (R, t)만큼 옮기고, 옮긴 point가 지도 표면에서 법선 방향으로 얼마나 떨어져 있는지 재고, 제곱해서 더합니다.

### 2단계: Alignment risk 예측

핵심은 매칭 하나가 무엇을 느끼고 무엇을 느끼지 못하는지를 보는 것입니다. 회전이 작으면 R은 단위행렬에 작은 회전 벡터 r을 더한 것에 가깝고, R·p ≈ p + r × p가 됩니다(Eq. 2). 이를 대입하면 다음과 같습니다.

```
E = Σ_i ( (p_i − q_i)·n_i  +  r·(p_i × n_i)  +  t·n_i )²      (Eq. 3)
```

첫 항은 현재의 간격입니다. 나머지 두 항은 pose가 움직일 때 간격이 어떻게 변하는지를 나타냅니다. Pose가 Δx = (Δr, Δt)만큼 조금 변하면 매칭 i의 거리는 다음만큼 변합니다.

```
Δd_i = Δr · (p_i × n_i) + Δt · n_i                 (Eq. 4)
```

따라서 6차원 벡터 J_i = (p_i × n_i, n_i)가 그 매칭의 전부입니다. 뒤의 세 값은 법선입니다. 매칭은 자기 법선 방향의 병진만 느낍니다. 앞의 세 값은 p × n입니다. 매칭은 회전을 지렛대 길이에 비례해서 느낍니다.

작은 예를 들어 보겠습니다. 복도가 x 방향으로 뻗어 있고, 벽 위의 point가 p = (5, 2, 0.5) m, 법선이 n = (0, 1, 0)이라고 합시다.

- 병진은 Δt·n입니다. y로 10 cm 움직이면 거리가 10 cm 변합니다. x로 10 cm 움직이면 0만큼 변합니다. 이 point는 x 방향을 전혀 보지 못합니다.
- 회전은 p × n = (−0.5, 0, 5)입니다. 작은 yaw 회전은 지렛대 길이 5로 느끼고(point가 5 m 앞에 있으므로), 작은 roll 회전은 0.5로 느끼며, pitch는 전혀 느끼지 못합니다.

논문이 Eq. 4를 "crucial"이라고 부르는 이유가 여기에 있습니다. p와 n만 있으면 최적화를 하기 전에 그 매칭이 어느 pose 방향을 뒷받침하는지 알 수 있습니다. 모든 매칭에 대해 더하면 6 × 6 행렬이 됩니다.

```
C_l = Σ_i  J_i · J_iᵀ          여기서 J_i = (p_i × n_i, n_i)        (Eq. 5)
C_w = R_w · C_l · R_wᵀ                                              (Eq. 6)
```

C_l은 LiDAR frame에서 각 방향, 그리고 방향 쌍이 받는 지지의 양을 모은 행렬입니다. Eq. 6은 이를 world frame으로 회전시켜 scan이 바뀌어도 "x", "y", "z"가 같은 뜻을 갖게 합니다. 이 구성은 논문이 인용하는 Gelfand 등의 ICP용 "geometrically stable sampling"에서 가져온 것입니다. 우리가 덧붙이자면, C는 Hessian 기반 방법이 eigen-decomposition하는 바로 그 JᵀJ입니다. SuperLoc이 바꾼 것은 그다음 단계입니다. Eigenvalue를 계산하지 않고 개수를 셉니다.

### 3단계: 개수를 세어 observability 추정

매칭마다 {X, Y, Z, Roll, Pitch, Yaw} 중 **observability label**을 정확히 하나 붙입니다. 그 매칭이 가장 강한 방향입니다. 논문의 Table I은 방향마다 어떤 양을 쓰는지 알려 줍니다(world frame 기준이고 p = (x, y, z), n = (n_x, n_y, n_z)입니다).

| 방향 | Label에 쓰는 양 |
|---|---|
| X, Y, Z 병진 | n_x, n_y, n_z |
| Roll (x축 회전) | y·n_z − z·n_y |
| Pitch (y축 회전) | z·n_x − x·n_z |
| Yaw (z축 회전) | x·n_y − y·n_x |

J_i의 여섯 성분 그대로입니다. 회전의 세 줄은 p × n의 성분이고, 그래서 위의 벽 point가 (roll, pitch, yaw)에서 (−0.5, 0, 5)를 받았습니다.

방향별 label 개수를 N_x, …, N_yaw, 그 합을 N_total이라고 합시다. Confidence는 각 방향의 비율에 6을 곱한 값입니다.

```
γ_trans = 6 · ( N_x / N_total,    N_y / N_total,     N_z / N_total )       (Eq. 7)
γ_rot   = 6 · ( N_roll / N_total, N_pitch / N_total, N_yaw / N_total )     (Eq. 8)
Σ_cov   = diag(γ_trans, γ_rot)                                             (Eq. 9)
```

6(방향의 수)을 곱하기 때문에 label이 완전히 고르게 나뉘면 모든 방향이 1이 됩니다. 각 방향이 1/6을 가지므로 6 × 1/6 = 1입니다. Label이 부족한 방향은 0에 가까워집니다.

이 값에 대해 알아 둘 점이 세 가지 있습니다.

- **상대적인 값입니다.** 정보의 절대량이 아니라 한 방향이 전체 매칭에서 차지하는 비율을 잽니다. 논문은 구조가 잘 갖춰진 환경이라면 constraint가 모든 방향에 고르게 퍼진다는 가설을 명시합니다. 환경별 threshold가 필요 없는 이유가 이것입니다.
- **0.2 미만이면 위험합니다.** 저자들은 여러 환경에서 Σ_cov를 평가했고, 어떤 성분이 0.2보다 작으면 "그 방향으로 degradation이 생길 가능성이 높다"고 보고합니다. 이 값은 장면이 달라져도 "대개 조정할 필요가 없다"고 합니다.
- **논문이 밝히지 않은 세부 사항이 있습니다.** 가장 강한 방향을 고를 때 병진 쪽 양(단위가 없고 최대 1)과 회전 쪽 양(단위가 m이고 거리에 따라 커짐)을 어떻게 비교하는지, 비율이 1/6을 넘으면 어떻게 하는지는 나와 있지 않습니다. Figure 3의 막대가 1.000에서 멈추는 것을 보면 값을 1에서 자르는 것으로 보입니다(우리의 해석).

![Figure 3. 실제 세 장소의 confidence. 위: 동굴. 가운데: 다층 건물. 아래: 긴 복도. 왼쪽: 약 10초 동안의 point를 구속 방향에 따라 색칠한 "observability scan"입니다(빨강 x, 초록 y, 파랑 z). 오른쪽: 그 순간의 confidence 여섯 개입니다. 동굴에서는 x가 0.101, 복도에서는 x가 0.010이고 왼쪽 그림에 빨간 point가 거의 없습니다. 나머지는 1에 가깝습니다. (논문 그림)](fig3.jpg)

Figure 3은 이 값이 실제로 어떻게 나오는지 보여 줍니다. 동굴과 복도에서 플랫폼은 앞(x)으로 움직이고, x confidence는 각각 0.101과 0.010인 반면 y는 둘 다 1.000입니다. 이유는 왼쪽 열에서 볼 수 있습니다. Point cloud가 초록(옆벽)과 파랑(바닥과 천장)이고 빨강은 거의 없습니다. 다층 건물의 경우 본문은 파란(z) point가 적다고 설명하지만, 해당 행의 막대 그래프는 z = 1.000이고 낮은 값은 y(0.115)와 roll(0.457)입니다. 그림에 실린 순간과 본문의 설명이 같은 시점이 아닙니다.

### 4단계: Pose prior 구성

이제 confidence를 사용합니다. 다른 odometry가 연속한 두 frame i, j 사이의 상대 움직임을 병진 Δp와 회전 Δq로 알려 준다고 합시다. 논문은 이 odometry가 무엇인지 특정하지 않고 "alternative odometry sources"라고만 쓰며, Figure 2에는 선택 사항인 camera가 입력으로 그려져 있습니다. Joint optimization이 추정하는 상대 움직임은 (α̂, γ̂)입니다. Prior factor는 둘의 차이입니다.

```
e_prior = (Δp, Δq) ⊖ (α̂, γ̂)                  (Eq. 10)
Cov_prior = I_6×6 − Σ_cov
```

⊖는 "두 pose의 차이"를 뜻합니다(병진은 뺄셈, 회전은 상대 회전). 이 factor의 의미는 이렇습니다. 우리가 추정한 움직임은 다른 odometry가 본 움직임과 일치해야 하고, 그 강도는 방향마다 Cov_prior가 정합니다.

Figure 3의 복도 값을 넣어 보면, x confidence가 0.010이므로 x에는 1 − 0.010 = 0.990이, y confidence가 1.000이므로 y에는 0이 들어갑니다. 외부 odometry를 복도 방향으로는 거의 전부 쓰고 복도를 가로지르는 방향으로는 전혀 쓰지 않는 것입니다. 논문도 의도한 동작을 직접 적어 두었습니다. Constraint가 고르게 분포한 환경에서는 "pose prior의 가중치가 최소"가 되고, 이 regularization이 constraint를 "state 방향들에 고르게 분포"시킨다고 합니다.

이름에 관해 주의할 점이 하나 있습니다. 논문은 Σ_cov와 Cov_prior를 covariance 행렬이라고 부릅니다. Covariance는 보통 불확실성을 뜻하고, 값이 **클수록** 가중치가 **작아집니다**. 그런데 여기서 설명하는 동작은 반대입니다. I − Σ_cov의 성분이 클수록 prior가 더 강하게 들어갑니다. 따라서 이 행렬들은 교과서적인 covariance가 아니라 가중치(information) 역할을 합니다. 이것은 본문을 읽고 내린 우리의 해석이고, 정확한 것은 구현 코드에서 확인해야 합니다.

### 5단계: Joint optimization

모든 항이 하나의 factor graph에 들어가 최신 pose T_i+1을 풉니다.

```
T_i+1에 대해 최소화:
    Σ ‖ e_lidar ‖²  (cov로 가중)
  + Σ ‖ e_imu ‖²
  + Σ ‖ e_prior ‖²  (Cov_prior로 가중)          (Eq. 11)
```

- `e_lidar`: scan-to-map residual입니다. 논문은 세 종류(point-to-point, point-to-line, point-to-plane)를 들고, Figure 2의 "Multi Metric ICP" 상자에 해당합니다.
- `e_imu`: IMU preintegration factor입니다. Preintegration은 두 LiDAR frame 사이에 들어온 수백 개의 IMU 샘플을 상대 움직임 constraint 하나로 요약하는 기법입니다.
- `e_prior`: 4단계의 factor입니다.

논문에서 LiDAR 항에는 "cov"라는 아래 첨자가 붙어 있습니다. Confidence 자체로 가중한다는 뜻으로 보이고, 그렇다면 prior를 더 믿는 바로 그 방향에서 LiDAR를 덜 믿게 됩니다. 논문이 이 부분을 명시하지는 않습니다.

**속도.** 논문은 AMD Ryzen 7 3700X 8-core CPU에서 초당 22 frame, frame당 45 ms라고 보고합니다.

## 예시로 따라가기

**1부. 주차장 통로.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 차가 맨벽 통로를 따라 달립니다(x가 전방). Scan 하나에서 plane 매칭 1,200개가 나왔고 label은 다음과 같습니다.

| 방향 | Label 수 | 비율 × 6 | Confidence | Prior 가중치 (1 − confidence) |
|---|---|---|---|---|
| X | 12 | 0.06 | 0.06 | 0.94 |
| Y | 380 | 1.90 | 1 (상한) | 0 |
| Z | 300 | 1.50 | 1 (상한) | 0 |
| Roll | 160 | 0.80 | 0.80 | 0.20 |
| Pitch | 148 | 0.74 | 0.74 | 0.26 |
| Yaw | 200 | 1.00 | 1.00 | 0 |

1,200개 가운데 x에 대해 무언가 말할 수 있는 매칭은 12개(멀리 있는 끝벽, 배관)뿐입니다. x confidence는 0.06으로 0.2보다 훨씬 낮고, ICP를 시작하기 전에 이 사실을 압니다.

이제 wheel odometry는 직전 frame 이후 차가 앞으로 0.50 m 움직였다고 하고, scan matching만 쓰면 벽이 자유롭게 미끄러져 0.10 m로 수렴한다고 합시다. 가중치의 효과를 대략 그려 보면(실제 optimizer에는 IMU factor와 수많은 residual도 있습니다) 두 값을 0.06과 0.94로 섞어 0.06 × 0.10 + 0.94 × 0.50 ≈ 0.48 m가 됩니다. x 방향에서는 바퀴가 이깁니다. Prior 가중치가 0인 y 방향은 벽만으로 결정되므로 바퀴가 옆으로 미끄러져도 영향이 없습니다.

**2부. 실제 run인 Cave01.** Pittsburgh 근교의 Laurel Caverns에서 416 m를 이동한 run입니다. 벽이 매끄럽고 반복적이며 조명이 나쁜 동굴입니다.

![Figure 4. Cave01. 위: HDL localization과 FAST-LIO localization이 만든 지도입니다. 초록 point는 ground-truth 지도에서 10 cm 이내이고 빨간 point는 그렇지 않습니다. 가운데: SuperLoc의 지도와 현장 사진 세 장. 아래: 시간에 따른 x(빨강), y(초록), z(파랑) confidence입니다. 분홍 구간에서 x confidence가 낮고, SuperLoc은 이 구간에서 x 방향에 다른 odometry를 fusion합니다. (논문 그림)](fig4.jpg)

| 시간 (Figure 4의 그래프에서 읽은 값) | 일어나는 일 |
|---|---|
| 0–약 140초 | x confidence가 대체로 0.6보다 높습니다. Prior의 가중치는 작습니다. |
| 약 140–340초 | 통로가 관처럼 좁아집니다. x confidence가 0.1–0.2 수준으로 내려가고 z는 1 근처를 유지합니다. 첫 번째 분홍 구간이고, x 방향은 prior가 주도합니다. |
| 약 410–600초 | 두 번째 긴 관 구간으로, x confidence가 다시 0.1–0.2 근처입니다. 두 번째 분홍 구간입니다. |
| 약 660초, 830초 부근 | 짧게 두 번 떨어지고 짧은 분홍 구간이 두 개 생깁니다. |
| Run 종료 | SuperLoc 지도 point 가운데 FARO ground truth에서 10 cm 넘게 벗어난 비율은 0.50%입니다. HDL localization은 2.87%, FAST-LIO localization은 61.48%입니다. |

y 곡선(초록)도 가끔 떨어지지만 z는 떨어지지 않는다는 점도 볼 만합니다. 동굴의 관 구간에서는 바닥과 천장이 가까워서 높이가 항상 잘 관측됩니다.

## 결과

**실험 구성.** 플랫폼 세 가지(handheld 장치, legged robot, RC car)를 세 종류의 장소에서 썼습니다. 좁고 어디나 비슷하게 생긴 동굴, 여러 층으로 된 폐병원, 평평한 야외 공간과 이어진 긴 복도입니다. FARO laser scanner로 정밀도 2 mm 미만의 ground-truth 지도를 만들었습니다. 모든 방법에 ground-truth 지도와 초기 pose를 줍니다. 평가 지표는 지도 기반입니다. 각 localization 방법이 배치한 point를 ground-truth 지도와 비교해 10 cm 넘게 떨어진 point를 **outlier**로 셉니다. 낮을수록 좋습니다. Baseline은 HDL localization과, localization 용도로 돌린 FAST-LIO입니다.

**Outlier 비율 % (논문의 Table II)**

| Run (거리) | HDL LOC | FAST-LIO LOC | SuperLoc |
|---|---|---|---|
| Cave01 (416 m) | 2.87 | 61.48 | **0.50** |
| Cave02 (475 m) | 52.80 | 25.32 | **0.81** |
| Cave03 (490 m) | 2.15 | 13.70 | **1.50** |
| Cave04 (597 m) | 4.88 | 41.54 | **1.60** |
| Floor01 (270 m) | 58.49 | 67.57 | **8.03** |
| Corridor01 (617 m) | 27.83 | 95.89 | **3.55** |
| Corridor02 (690 m) | 42.45 | 73.99 | **23.99** |

![Figure 5. Floor01. Legged robot이 계단이 있는 폐병원을 다닙니다. 배치는 Figure 4와 같습니다. 아래 그래프의 파란 구간 두 곳(그래프에서 읽으면 약 40–80초와 270–350초)에서 z confidence가 0.1–0.4 정도로 떨어지고 SuperLoc은 z 방향에 다른 odometry를 fusion합니다. Outlier는 8.03%이고 baseline은 58.49%, 67.57%입니다. (논문 그림)](fig5.jpg)

![Figure 6. Corridor01. RC car가 최대 5 m/s로 실내 복도와 야외 공터를 달립니다. 분홍 구간은 x confidence가 낮은 곳, 초록 구간은 y confidence가 낮은 곳입니다. SuperLoc의 outlier는 3.55%입니다. 이 그림에는 HDL 아래에 95.889%, FAST-LIO 아래에 27.827%가 적혀 있어 Table II와 반대입니다. (논문 그림)](fig6.jpg)

**SubT-MRS에서의 odometry 정확도 (논문의 Table III).** 두 번째 평가는 이 팀의 odometry 시스템을 SubT-MRS 데이터셋에서 돌리고, 같은 데이터셋으로 열린 공개 SLAM challenge의 참가 결과와 비교합니다. 지표는 Absolute Trajectory Error (ATE)입니다. 추정 trajectory와 실제 trajectory를 정렬한 뒤의 평균 거리이고 낮을수록 좋습니다(표에 단위는 없습니다). 각 행은 팀원 이름으로 표기한 challenge 참가 결과이고, 인용 번호로 어떤 시스템을 기반으로 했는지 알 수 있습니다(참고문헌 목록을 보고 내린 우리의 해석). Liu와 Kim은 FAST-LIO2, Weitong은 Faster-LIO, Yibin은 KISS-ICP, Zhong은 Direct LiDAR Odometry, Zheng은 FAST-LIVO입니다. 별표는 loop closure (루프 폐합)를 썼다는 뜻이고 "–"는 run을 끝내지 못했다는 뜻입니다.

| 방법 | Final01 / Final02 / Final03 | Urban01 / Urban02 |
|---|---|---|
| Liu\* | 0.307 / 0.095 / 0.629 | 0.122 / 0.235 |
| Weitong\* | 0.26 / 0.096 / 0.617 | 0.120 / 0.222 |
| Kim\* | 0.331 / 0.092 / 0.787 | 0.123 / 0.270 |
| Yibin | 1.060 / 0.220 / 0.750 | 0.470 / 0.620 |
| Zhong\* | 1.205 / 0.695 / – | 1.175 / 1.72 |
| Zheng | – / – / – | – / – |
| **Ours** | **0.238 / 0.074 / 0.396** | **0.026 / 0.104** |

| 방법 | Cave03 / Corridor01 / Floor01 | 평균 |
|---|---|---|
| Liu\* | 0.260 / 1.454 / 0.401 | 0.588 |
| Weitong\* | 0.402 / 1.254 / 0.577 | 0.663 |
| Kim\* | 0.279 / 2.100 / 0.650 | 3.825 |
| Yibin | 9.140 / 2.990 / 5.500 | 4.312 |
| Zhong\* | 2.08 / – / – | 1.209 |
| Zheng | 3.786 / 55.205 / 19.769 | 26.254 |
| **Ours** | **0.204 / 0.817 / 0.315** | **0.272** |

앞의 다섯 sequence는 "geometric degradation"(point cloud만 열화), 뒤의 세 개는 "mixed degradation"(point cloud와 camera가 모두 열화)입니다.

**Robustness (논문의 Table IV).** ATE로는 도중에 멈춘 run을 평가할 수 없습니다. 그래서 논문은 SubT-MRS benchmark의 robustness 지표 R_p와 R_r도 보고합니다. 정확도와 완주 여부를 함께 반영하고 높을수록 좋습니다. 논문은 이 지표를 더 자세히 정의하지 않습니다. Figure 7을 보면 둘 다 오차 threshold에 대한 F1 score 곡선의 아래 면적입니다.

R_p:

| 방법 | Final01 / 02 / 03 / Urban01 / 02 | Cave03 / Corridor01 / Floor01 | 평균 |
|---|---|---|---|
| Weitong\* | 0.922 / 0.929 / 0.906 / 0.933 / 0.919 | 0.830 / 0.889 / 0.909 | 0.905 |
| Liu\* | 0.922 / 0.929 / 0.906 / 0.933 / 0.919 | 0.830 / 0.885 / 0.905 | 0.904 |
| Kim\* | 0.884 / 0.929 / 0.906 / 0.933 / 0.915 | 0.830 / 0.890 / 0.252 | 0.817 |
| Yibin | 0.849 / 0.897 / 0.827 / 0.875 / 0.795 | 0.751 / 0.502 / 0.738 | 0.779 |
| Zhong\* | 0.278 / 0.910 / 0.827 / 0.905 / 0.877 | – / – / – | 0.759 |
| Zheng | – / – / – / – / – | 0.618 / 0.579 / 0.389 | 0.529 |
| **Ours** | 0.929 / 0.933 / 0.916 / 0.937 / 0.925 | 0.973 / 0.899 / 0.891 | **0.925** |

R_r:

| 방법 | Final01 / 02 / 03 / Urban01 / 02 | Cave03 / Corridor01 / Floor01 | 평균 |
|---|---|---|---|
| Weitong\* | 0.931 / 0.931 / 0.907 / 0.938 / 0.924 | 0.848 / 0.890 / 0.914 | 0.911 |
| Liu\* | 0.931 / 0.931 / 0.908 / 0.938 / 0.924 | 0.848 / 0.885 / 0.908 | 0.909 |
| Kim\* | 0.923 / 0.931 / 0.908 / 0.938 / 0.920 | 0.848 / 0.890 / 0.260 | 0.827 |
| Yibin | 0.924 / 0.928 / 0.898 / 0.933 / 0.914 | 0.846 / 0.874 / 0.886 | 0.900 |
| Zhong\* | 0.296 / 0.921 / 0.851 / 0.922 / 0.905 | – / – / – | 0.779 |
| Zheng | – / – / – / – / – | 0.629 / 0.882 / 0.489 | 0.667 |
| **Ours** | 0.938 / 0.942 / 0.925 / 0.943 / 0.941 | 0.964 / 0.944 / 0.924 | **0.940** |

![Figure 7. 모든 challenge 참가 결과의 robustness 곡선. 각 곡선은 오차 threshold(exp(−10·threshold)로 변환)에 대한 F1 score이고, 곡선 아래 면적이 robustness 점수입니다. 파란 곡선(이 논문)이 거의 전 구간에서 가장 위에 있고, 오른쪽의 R_r에서 차이가 가장 뚜렷합니다. (논문 그림)](fig7.jpg)

이 숫자들을 읽는 법은 다음과 같습니다.

- **SuperLoc은 7개 run 모두에서 outlier 비율이 가장 낮지만** 격차는 run마다 크게 다릅니다. 표로 계산하면 Cave01에서 약 5.7배(논문은 "6-fold"로 반올림), Floor01에서 7.3배(논문은 "7.2-fold"), Corridor01에서 7.8배이고, Cave03에서는 1.4배, Corridor02에서는 1.8배에 그칩니다.
- **Corridor02는 해결되지 않았습니다.** 지도 point의 거의 4분의 1(23.99%)이 여전히 10 cm 넘게 벗어나 있습니다. 논문은 이 run을 따로 다루지 않습니다.
- **두 baseline 중 어느 쪽도 꾸준히 2위가 아닙니다.** 둘 중 HDL이 나은 run이 여섯 개이고 Cave02에서는 FAST-LIO가 낫습니다. 두 baseline 모두 LiDAR와 IMU만 쓰고, 기댈 수 있는 두 번째 odometry가 없습니다.
- **54%라는 주장**은 평균 ATE 0.272(본문에는 0.271)를 차순위의 0.588과 비교한 값입니다. (0.588 − 0.272) / 0.588 ≈ 54%입니다. SuperLoc의 odometry는 8개 sequence 모두에서 가장 좋고, loop closure 없이 online으로 돌았습니다. 비교 대상 여섯 개 중 네 개는 loop closure를 썼습니다.
- **Baseline의 평균이 각 행의 값과 맞지 않습니다.** 표에 적힌 Liu의 여덟 값을 평균하면 0.588이 아니라 0.438이고, Weitong은 0.663이 아니라 약 0.44, Kim은 3.825가 아니라 0.579입니다(우리가 계산한 값). 이 논문의 행은 맞고(0.272), Zheng의 행도 맞습니다(완주한 run 세 개). 다른 참가 결과의 평균은 challenge leaderboard에서 가져온 값이고 다른 범위를 포함할 수 있지만, 논문에는 설명이 없습니다. 다시 계산한 0.438과 비교하면 개선 폭은 약 38%입니다.
- **Robustness.** 두 지표 모두 평균이 가장 높고, Cave03에서 특히 두드러집니다(바로 아래 세 참가 결과가 각각 0.830일 때 0.973). Floor01의 R_p는 0.891로 Weitong(0.909)과 Liu(0.905)보다 낮습니다.
- **Figure 6과 Table II가 두 군데에서 다릅니다.** 그림에는 HDL 아래에 95.889%, FAST-LIO 아래에 27.827%가 적혀 있지만 표에서는 HDL이 27.83, FAST-LIO가 95.89입니다. 캡션은 3.55%를 기록한 run이 690 m였다고 하지만 표에서 Corridor01은 617 m, Corridor02가 690 m입니다. 어느 쪽이든 2위 값(27.83%)과 7.8배라는 비율은 같습니다.
- **Figure 7과 Table IV에서 이 논문 자신의 값이 서로 다릅니다.** Figure 7의 범례에는 "Our"의 면적이 0.909(R_p)와 0.926(R_r)으로 적혀 있고, 표에는 0.925와 0.940입니다. Baseline의 값은 둘이 일치합니다.

## 한계

- **Ablation이 없습니다.** Prior를 항상 켠 SuperLoc, Hessian threshold로 prior를 켜고 끄는 SuperLoc, prior를 뺀 SuperLoc을 돌린 결과가 없습니다. 두 localization baseline에는 두 번째 odometry가 아예 없습니다. 그래서 표가 보여 주는 것은 "좋은 LiDAR-inertial localization + 두 번째 odometry + 이 가중치 방식"이 "LiDAR-inertial만 쓴 방법"을 이긴다는 사실입니다. 위험을 **예측**하는 것과 개수 기반 가중치가 각각 얼마나 기여했는지는 분리되지 않습니다.
- **두 번째 odometry가 무엇인지 밝히지 않습니다.** 실험마다 어떤 source가 상대 pose를 제공했는지, 그 source마저 나빠지면 어떻게 되는지 논문에 없습니다. 어두운 동굴에서 camera는 안전한 대안이 아닙니다.
- **상대적인 지표는 모든 방향이 똑같이 부족한 상황을 보지 못합니다.** 여섯 방향이 모두 비슷하게 약하게 구속되면(넓고 빈 공터에서 반사점이 몇 개뿐일 때) 비율은 여전히 고르고 confidence는 높게 나옵니다. 이것은 우리의 관찰입니다. 논문의 가설은 구조가 좋은 장면이 constraint를 고르게 퍼뜨린다는 것이고, 그 역은 검증하지 않습니다.
- **축에 정렬된 label.** Label은 world의 x, y, z 축을 기준으로 셉니다. World frame에서 대각선으로 뻗은 복도는 x도 y도 아닌 방향으로 degenerate하고, 부족분이 두 label로 나뉩니다. 논문은 이 경우를 다루지 않습니다.
- **매칭당 label 하나, 크기는 반영하지 않습니다.** Yaw를 강하게, x를 약하게 구속하는 매칭은 yaw에만 들어갑니다. 측정 노이즈, 거리, 입사각은 반영되지 않습니다. 병진 점수와 회전 점수를 어떻게 비교하는지도 나와 있지 않습니다.
- **"Covariance"가 covariance가 아닙니다.** Σ_cov는 정규화한 개수로 만든 대각 행렬입니다. 가중치로는 쓸 만하지만 통계적으로 보정된 불확실성이 아니므로 그런 값으로 뒷단에 넘기면 안 됩니다.
- **평가의 빈틈.** Localization 실험은 10 cm threshold 하나에서의 지도 outlier 비율만 보고하고 trajectory 오차는 없습니다. ATE와 robustness 표는 SubT-MRS에서 odometry 시스템을 평가한 것이고, 새 모듈 중 무엇이 켜져 있었는지 논문이 정확히 밝히지 않습니다. 본문, 표, 그림 사이에 어긋나는 숫자도 여럿 있습니다(위 참고).
- **적용 범위.** 기존 지도와 초기 pose가 필요합니다. 위치를 잃은 뒤의 re-localization(kidnapped robot 문제)은 future work로 남겼습니다.

## 궁금할 만한 질문

**Q. C 행렬이 곧 Hessian JᵀJ라면 eigenvalue 방식과 비교해 실제로 새로운 것은 무엇인가요?**
재료는 같고 요약하는 통계량이 다릅니다. Eigenvalue 방식은 "가장 약한 방향의 곡률이 얼마나 큰가"를 묻는데, 이 값은 point 수, 거리, 센서에 따라 달라지므로 threshold가 장소마다 바뀝니다. SuperLoc은 "매칭 중 몇 퍼센트가 각 축을 뒷받침하는가"를 묻고, 비율이므로 스케일의 영향을 덜 받습니다. 결과를 쓰는 방식도 다릅니다. 방향을 막는 데 쓰지 않고 외부 측정의 가중치를 정하는 데 씁니다.

**Q. "최적화 전"이 "최적화 도중"보다 왜 좋은가요? Hessian도 첫 iteration에서 구할 수 있는데요.**
논문의 논거는 시점과 안정성입니다. Hessian 분석은 solver 안에서, ill-conditioned 문제가 이미 만들어진 뒤에 이루어지고, degenerate한 바로 그 경우에 수치적으로 불안정합니다. 개수를 세는 단계는 point와 법선만 있으면 되므로 solver를 돌리기 전에 prior를 graph에 넣을 수 있습니다. 우리가 보기에 실질적인 차이는 몇 ms의 문제라기보다 구조의 문제입니다. 판단이 front end에서 내려지고 solver의 상태에 의존하지 않습니다.

**Q. 정말 threshold가 없는 방법인가요? 본문에 0.2가 나오는데요.**
가중치 자체는 연속적입니다. Prior 가중치는 1 − confidence이고 스위치가 없습니다. 0.2는 "degradation 가능성이 높다"는 경험적 기준으로 제시되고, 저자들은 장면에 따라 이 값을 바꿀 필요가 없었다고 합니다. Figure 4–6의 색칠된 구간은 켜고 끄는 구간처럼 보이지만, 구현이 0.2에서 prior를 켜는지 작은 가중치로 항상 넣는지는 논문에 나와 있지 않습니다.

**Q. 다른 odometry가 틀리면 어떻게 되나요?**
그 오차가 degenerate한 방향의 pose에 그대로 들어갑니다. 그 방향은 LiDAR가 아무 말도 못 하는 곳이기 때문입니다. 이 방법은 두 번째 source를 **언제, 어느 방향에서** 믿을지를 정할 뿐, 그 source가 **믿을 만한지**는 판단하지 않습니다. 논문은 이 경우를 평가하지 않았습니다.

**Q. X-ICP와는 어떻게 다른가요?**
논문은 X-ICP를 "degeneracy는 constraint 부족"이라는 문장의 근거로만 인용합니다. 다음은 이 논문이 아니라 일반적으로 알려진 내용입니다. X-ICP도 correspondence 하나하나의 기여를 분석하지만 Hessian의 eigenvector 방향을 기준으로 하고, 외부 odometry에 가중치를 주는 대신 localizable하지 않은 방향으로 최적화를 구속해 degeneracy를 처리합니다. SuperLoc의 고정 축 개수 세기는 더 거칠고 더 쌉니다. 이 논문에 둘을 실험으로 비교한 결과는 없습니다.

**Q. 직접 돌려 보려면 무엇이 필요한가요?**
기존 point cloud 지도, 초기 pose, IMU가 달린 LiDAR, 그리고 상대 움직임을 주는 두 번째 source가 필요합니다. 논문은 코드와 ground-truth 지도가 포함된 8개 환경의 데이터셋을 공개한다고 밝혔고 첫 페이지에 프로젝트 페이지를 적어 두었습니다. 측정된 속도는 데스크톱 8-core CPU에서 초당 22 frame이고, embedded 환경의 수치는 없습니다.

## 실전 관점

**주차 스택에서의 위치.** 자동 발레 주차 스택의 localization 계층에 해당합니다. LiDAR와 IMU를 단 차가 기존 주차장 지도 위에 있고, 통로가 곧 복도입니다. 여기서 가장 중요한 점은 차에는 "alternative odometry"가 이미 공짜로 있다는 것입니다. Wheel odometry는 짧은 거리에서 정확하고, 통로에서 관측되지 않는 바로 그 전진 방향에 강합니다. "측정이 실제로 알려 줄 수 있는 만큼만 가중치를 준다"는 생각은 AVM distortion을 다룬 weighted GICP 연구(Sensors 2023)와 결이 같습니다. 그때는 가중치를 측정마다 주었고 여기서는 pose 방향마다 줍니다.

**실제 차에서 문제가 될 부분.**

- **반복되는 기둥.** 기둥과 주차된 차는 통로 방향 법선을 가진 매칭을 만들어 주므로 x 개수가 적지 않습니다. 하지만 기둥은 몇 m마다 반복되고, 엉뚱한 기둥에 붙은 매칭은 확신에 찬 잘못된 constraint입니다. SuperLoc은 constraint의 개수를 셀 뿐 모호함을 검출하지 않습니다. 주차장은 confidence가 높은 상태에서도 aliasing이 생길 수 있습니다.
- **바뀐 지도.** 기존 지도에 있던 주차 차량은 다음 날이면 없습니다. 그 차량에 붙는 매칭은 outlier이고, 논문은 degeneracy 처리가 outlier 문제가 아니라고 분명히 말합니다.
- **대각선 통로.** World 축 기준 label에서는 45°로 놓인 통로의 degeneracy가 x와 y로 나뉩니다. 차량 frame 기준으로 세면 이 문제를 피할 수 있습니다.
- **평면 운동.** 평평한 바닥 위의 차는 z, roll, pitch가 지면으로 거의 정해집니다. 여섯 label이 하나의 합계를 나눠 갖기 때문에 바닥에서 나오는 많은 z 매칭이 다른 방향의 비율을 모두 낮춥니다. 차에는 label을 세 개(x, y, yaw)로 줄인 버전이 맞을 수 있습니다.

**일주일 안에 해 볼 실험.** 이미 가지고 있는 주차장 로그에서 법선을 계산하고, 경로를 따라 confidence 여섯 개를 ICP Hessian의 최소 eigenvalue와 나란히 그려 봅니다. 0.2라는 기준이 주차장을 바꿔도 재조정 없이 drift하는 통로와 그렇지 않은 통로를 실제로 가르는지 확인합니다. 그다음 scan matching back end에 1 − confidence로 가중한 wheel odometry 상대 pose factor를 넣고, 같은 로그에서 세 가지를 비교합니다. Prior 없음, prior 항상 켬, 가중 prior입니다. 이 논문에 빠져 있는 바로 그 ablation입니다.

**논문 아이디어.** Confidence는 point와 법선만 있으면 계산되므로 **기존 지도 위의 모든 pose에 대해 오프라인으로** 구할 수 있습니다. 차가 주행하기도 전에 주차장의 localizability 지도가 생기는 셈입니다. Planner는 x, y, yaw가 모두 관측되는 경로와 주차 기동을 선호하거나, 좁은 기동 전에 특징이 뚜렷한 구조물 근처를 지나도록 순서를 짤 수 있습니다. "주차를 위한 localizability-aware planning"은 sampling 기반 주차 planning(예를 들어 TargetTree-RRT\*, T-ASE 2022와 후속 연구)과 robust SLAM을 잇는 주제이고, 이 논문은 sampling-based planner의 cost에 넣을 수 있을 만큼 값싼 지표를 제공합니다.

## 용어 정리

- **Map-based localization**: 초기 pose가 주어진 상태에서 scan을 미리 만든 지도에 정합해 pose를 추정하는 일.
- **Point-to-plane residual**: scan point에서 지도 표면까지의 거리를 표면 법선 방향으로 잰 값.
- **Degeneracy**: 장면이 하나 이상의 pose 방향을 구속하지 못해 여러 pose가 똑같이 잘 맞는 상태.
- **Alignment risk**: scan 정합이 실패할 가능성을 가리키는 논문의 용어로, 최적화 전에 매칭만 보고 예측합니다.
- **Observability label**: 매칭 하나가 가장 강하게 구속하는 pose 방향 하나(x, y, z, roll, pitch, yaw).
- **Confidence (γ)**: 한 방향이 차지하는 label 비율에 6을 곱한 값. 고르게 나뉘면 1, label이 부족한 방향은 0에 가깝습니다.
- **Pose prior factor**: 두 frame 사이의 추정 움직임을 다른 odometry가 보고한 움직임에 묶어 두는 factor.
- **Active sensor fusion**: 모든 센서를 고정 가중치로 fusion하지 않고, 이 prior를 방향별로 1 − confidence 가중치로 추가하는 방식.
- **Outlier rate**: 만들어진 지도의 point 중 ground-truth 지도에서 10 cm 넘게 떨어진 비율.
