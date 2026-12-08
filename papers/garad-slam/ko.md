> **TL;DR** GARAD-SLAM은 3D Gaussian splatting 지도를 쓰는 RGB-D SLAM 시스템이고, 사람이 장면 안을 걸어 다녀도 계속 동작합니다. Segmentation network는 쓰지 않습니다. 기하학적 단서로 만든 conditional random field가 지도의 어떤 Gaussian이 dynamic인지 정하고, 그 label을 tracker의 feature point에 넘기고, 억울하게 지목된 점은 sparse optical flow로 되살리고, dynamic Gaussian은 opacity 페널티로 서서히 흐리게 만든 뒤에 지웁니다. 평균 ATE는 TUM walking sequence 8개에서 0.0194 m, BONN sequence 8개에서 0.0268 m입니다. DDN-SLAM(0.0205 m, 0.0300 m)보다 조금 낮고, 정적인 세계를 가정하는 시스템(Photo-SLAM은 0.34 m, 0.63 m)보다는 훨씬 낮습니다. Rendering 품질은 그림으로만 보여 주고 수치는 없습니다.

| 한눈에 보기 | |
|---|---|
| **과제** | 사람과 물체가 움직이는 실내에서의 dense RGB-D SLAM(카메라 tracking + 사실적인 지도) |
| **입력 → 출력** | RGB-D 영상 stream → 카메라 pose + 정적인 장면만 담은 3D Gaussian 지도 |
| **핵심 아이디어** | 픽셀이 아니라 지도의 Gaussian에 CRF로 dynamic label을 붙이고, 그 label을 tracker에 넘기고, sparse optical flow로 다시 확인하고, 지우기 전에 dynamic Gaussian의 opacity에 페널티를 줍니다 |
| **실험 환경** | TUM RGB-D fr3/walking(8개 sequence), BONN RGB-D dynamic(8개 sequence). i9-14900K와 "RTX 4080 Ti" |
| **대표 결과** | ATE 0.0194 m(TUM), 0.0268 m(BONN). DDN-SLAM은 0.0205 m, 0.0300 m. Tracking 속도는 56.4 FPS로 보고 |
| **코드** | 언급이 없습니다. 논문에 링크가 없습니다 |

## 왜 이 논문인가

차가 주차장 지도를 만드는 동안 다른 차가 빠져나가고 보행자가 통로를 건넙니다. 세계가 정적이라고 가정하는 SLAM 시스템에서는 두 가지가 잘못됩니다. 첫째, 움직이는 물체 위의 feature를 고정된 점처럼 매칭해서 추정한 pose가 drift합니다. 둘째, 지도 자체가 더러워집니다. 움직이던 물체가 번진 잔상으로 지도에 남습니다.

고전적인 dynamic SLAM은 대부분 첫째 문제만 고칩니다. 검출한 사람이나 차 위의 feature를 버리는 방식입니다. 3D Gaussian으로 만든 지도에서는 이것으로 부족합니다. 이런 지도는 사람까지 포함한 영상 전체를 재현하도록 학습되기 때문입니다. 이 논문은 두 문제를 결정 하나로 다루는 방법을 간결하게 보여 줍니다. 그 결정을 지도 요소 자체에 대해 내리고, semantic network는 쓰지 않습니다. 그래서 Gaussian 지도를 만들 계획이 없는 팀에게도 쓸모가 있습니다. "픽셀이 아니라 지도의 점에 label을 붙인다"는 아이디어는 landmark를 쓰는 어떤 지도에도 적용할 수 있습니다.

## 먼저 알아둘 것

- **3D Gaussian splatting (3DGS).** 장면을 부드럽고 색이 있는 타원체("Gaussian")의 큰 집합으로 저장합니다. Gaussian마다 위치, 모양과 방향, opacity (불투명도), 보는 방향에 따라 달라지는 색(spherical harmonics 계수, SH)이 있습니다. 영상을 rendering할 때는 Gaussian들을 카메라에 투영하고 앞에서부터 차례로 섞습니다. Rendering한 영상이 실제 영상과 같아지도록 gradient descent로 파라미터를 학습합니다.
- **3DGS SLAM.** 이런 지도를 실시간으로 만들면서 카메라 pose도 추정하는 SLAM입니다. 어떤 시스템(SplaTAM, MonoGS)은 rendering한 영상과 실제 영상을 비교해서 카메라를 tracking합니다. 다른 시스템(Photo-SLAM)은 고전적인 ORB feature point로 tracking하고 Gaussian은 지도에만 씁니다.
- **움직이는 물체가 문제인 이유.** Tracking과 mapping 모두 세계가 가만히 있다고 가정합니다. 걸어가는 사람 위의 feature는 틀린 pose 제약을 줍니다. 사람이 찍힌 영상은 지도에 "여기에 사람이 있다"고 가르치는데, 다음 영상에서는 사람이 다른 곳에 있으므로 반투명하게 번진 흔적이 남습니다. 이것을 artifact라고 부릅니다.
- **Reprojection error와 epipolar distance.** Reprojection error는 카메라 pose로 계산했을 때 3D 지도 점이 보여야 할 위치와 feature가 실제로 검출된 위치 사이의 픽셀 거리입니다. Epipolar constraint는 한 영상에서 본 정적인 점이 다음 영상에서는 카메라 움직임으로 정해지는 특정한 직선 위에 있어야 한다는 조건입니다. 그 직선까지의 거리가 epipolar distance입니다. 둘 다 정적인 점에서는 작고 움직이는 점에서는 커지는 경향이 있습니다.
- **Conditional random field (CRF).** 여러 항목에 label을 한꺼번에 붙이는 방법입니다. 항목마다 자기 자신의 증거가 있고(**unary** 항), 서로 비슷한 두 항목이 다른 label을 받으면 비용을 냅니다(**pairwise** 항). 전체 비용이 가장 낮은 label 조합을 고릅니다. "Fully connected" CRF는 모든 쌍을 연결하고, 두 항목이 덜 비슷할수록 연결 가중치가 약해집니다.
- **Sparse optical flow.** 고른 점 몇 개에 대해, 각 점 주변의 작은 영상 조각이 두 프레임 사이에 어디로 움직였는지 찾습니다(Lucas-Kanade 방법). 결과는 점마다 2D 이동 벡터 하나입니다.
- **Gaussian pyramid.** 3D Gaussian과는 관계없는 영상 처리 용어입니다. 같은 영상을 blur와 downsampling을 반복해 여러 해상도로 만든 것입니다. 작은 영상에 먼저 맞추고 원본 크기에 마지막으로 맞추면 coarse-to-fine 학습이 됩니다.

## 문제

| 접근 | 움직이는 물체를 다루는 방식 | 실패하는 지점(논문의 설명) |
|---|---|---|
| 정적 세계를 가정하는 SLAM(ORB-SLAM3, Photo-SLAM, SplaTAM, MonoGS) | 다루지 않습니다 | 잘못된 feature 매칭이나 픽셀 어긋남 때문에 tracking이 실패하고, dynamic 입력이 지도에 artifact를 남깁니다 |
| 고전적인 semantic dynamic SLAM | 검출한 물체 위의 front-end feature를 지우고, 이어서 픽셀 단위 segmentation을 합니다 | Feature 제거는 tracking만 고칩니다. 3DGS 지도에서 픽셀 단위 segmentation은 비용이 크고 정적인 Gaussian을 실수로 지울 수 있습니다 |
| DN-SLAM | Optical flow로 front end의 dynamic feature point를 지웁니다 | Back end의 rendering artifact를 다루지 않습니다 |
| DDN-SLAM | Detection network + depth segmentation + 추가 rendering 페널티 | 여러 시점을 합성할 때 생기는 artifact를 근본적으로 해결하지 못한다고 합니다 |
| RoDyn-SLAM, NID-SLAM | Optical flow mask를 만들어 dynamic ray를 버리거나 배경을 채웁니다 | 실시간 성능과 기하 정확도가 제한적이고, tracking과 mapping이 느슨하게만 결합되어 있습니다 |
| Dynamic으로 label된 Gaussian을 바로 pruning | 검출하면 삭제합니다 | 되돌릴 수 없습니다. Label이 틀리면 실제 구조가 지워지고 구멍이 남습니다 |

논문의 주장은, 저자들이 아는 한 GARAD-SLAM이 dynamic 장면을 위해 설계한 첫 3DGS 기반 SLAM 시스템이라는 것입니다.

![Figure 1. 이 시스템이 하려는 일. 위: 사람이 찍힌 BONN dataset의 입력 프레임 두 장. 아래: GARAD-SLAM의 Gaussian 지도를 같은 시점에서 rendering한 결과. 사람은 사라졌고, 사람 뒤에 있던 책상, 의자, 바닥은 다른 프레임에서 본 정보로 채워졌습니다. (논문 그림)](fig1.jpg)

Figure 1이 목표를 보여 줍니다. 아래 줄은 편집한 사진이 아니라 지도를 rendering한 것이고, 지도에는 가만히 있던 것만 들어 있습니다.

## 핵심 아이디어

"정적인가 dynamic인가"라는 판단을 **지도의 Gaussian에 대해 한 번만** 내립니다. 여러 프레임의 증거가 쌓이는 곳이 Gaussian이기 때문입니다. 이 결정 하나를 tracking과 mapping이 함께 씁니다.

1. **CRF로 Gaussian에 label을 붙입니다.** 기하학적 단서 네 가지가 Gaussian마다 얼마나 정적으로 보이는지 알려 주고, 서로 비슷한 이웃 Gaussian은 같은 label을 받도록 유도합니다.
2. **Label을 앞단으로 보냅니다.** Gaussian마다 tracker의 feature point 하나와 묶여 있습니다. Dynamic Gaussian의 feature point는 pose 추정에서 뺍니다.
3. **지목된 점을 한 번 더 심사합니다.** Dynamic으로 label된 점을 sparse optical flow로 모두 확인합니다. 정적인 배경처럼 움직이면 그 Gaussian의 label을 static으로 되돌립니다.
4. **먼저 흐리게 하고, 그다음에 지웁니다.** Dynamic Gaussian을 바로 지우지 않습니다. 지도 학습 중에 opacity에 페널티를 주고, 일정한 프레임 window 동안 계속 dynamic으로 label된 뒤에야 삭제합니다.

**비유.** 삼각대를 세워 놓고 오후 내내 붐비는 광장의 빈 사진을 만들려는 사진가를 생각해 봅시다. 사람이 무엇인지 알아볼 필요는 없습니다. 여러 장 사이에서 계속 바뀌는 부분이 어디인지 보면 되고, 붙어 있으면서 비슷하게 변하는 부분은 함께 판단합니다. 변하는 부분을 곧바로 지우지도 않습니다. 먼저 옅게 만들고, 사진들 사이에서 나머지 장면이 움직이는 방식과 비교해 다시 확인한 뒤, 계속 이상하게 움직일 때만 완전히 지웁니다. 누가 앞을 지나가는 바람에 잘못 의심받은 벤치는 되살립니다.

| | 일반적인 방식 | GARAD-SLAM |
|---|---|---|
| 판단을 내리는 곳 | 영상의 픽셀이나 front-end feature | 지도의 Gaussian |
| 필요한 것 | Segmentation 또는 detection network | 기하학적 단서만 |
| Tracking과 mapping | 따로따로 보정 | Label 하나가 둘 다에 쓰임 |
| "Dynamic" label이 틀렸을 때 | 구조가 영영 지워짐 | 시간 window + optical flow 복구 + 부드러운 페널티 |

## 작동 방식

```flow
1. 초기화 | 처음 10프레임은 정적이라고 가정하고 첫 Tagged Gaussian을 만듭니다.
2. CRF로 Gaussian에 label 붙이기 | 기하학적 단서 네 가지로 static 확률을 구하고, 비슷한 이웃은 같은 label을 받도록 유도합니다.
3. Label을 tracker로 보내기 | Dynamic Gaussian과 묶인 feature point를 가립니다.
4. Sparse optical flow로 재확인 | 정적인 점들의 flow를 기준으로 chi-square 검정을 해서 잘못 label된 점을 되살립니다.
5. 카메라 tracking | Levenberg-Marquardt로 static Gaussian의 reprojection error만 최소화합니다.
6. Dynamic 페널티를 넣어 지도 학습 | Coarse-to-fine rendering loss에 dynamic Gaussian의 opacity 페널티를 더하고, label이 일관될 때만 삭제합니다.
```

![Figure 2. 전체 시스템. 왼쪽: RGB-D stream이 tracking 과정(optical flow 검증, 카메라 tracking, keyframe 결정)으로 들어갑니다. 가운데 위: keyframe과 Tagged Gaussian은 tracking과 mapping이 함께 씁니다. 오른쪽: Gaussian mapping thread(CRF segmentation, 초기화, 다중 해상도 영상, mapping). 점선 상자 세 개는 dynamic 제거, optical flow 복구, mapping loss를 확대한 것이고, 아래 그림 세 장에서 크게 다시 보여 줍니다. (논문 그림)](fig2.jpg)

Figure 2는 빽빽해서, 점선 상자 세 개를 해당 단계에서 확대해 다시 보여 줍니다.

### 1단계: 초기화

시스템은 **Tagged Gaussian**이라고 부르는 것을 관리합니다. Tagged Gaussian은 ORB로 매칭된 feature point `p`, 3D 위치 `P`, 회전 `r`, density `σ`, spherical harmonics 색 계수 `SH`를 가진 지도 점입니다. 같은 대상이 tracker에게는 feature이고 renderer에게는 Gaussian이므로, 여기에 붙인 label은 두 thread 모두에서 보입니다. 논문이 말하는 "tight coupling"이 이것입니다.

처음 10프레임 동안은 장면이 정적이라고 가정합니다. 이 구간에서는 누적 오차가 아직 아주 작아서 pose가 지도를 초기화하기에 충분히 정확하다는 것이 논문의 설명입니다.

우리의 해석으로는 이 설계가 Photo-SLAM(ORB feature tracking + Gaussian pyramid 지도 학습)에 dynamic 처리를 더한 것처럼 보입니다. 논문에 그런 말은 없지만, ablation의 "CRF 없음" 변형은 TUM 평균이 Photo-SLAM과 정확히 같습니다(ATE 0.3418 m, STD 0.1759 m).

### 2단계: CRF로 Gaussian에 label 붙이기

Mapping thread에서 Tagged Gaussian i마다 label `x_i`를 붙입니다. 0이면 static, 1이면 dynamic입니다. Label은 전체 비용인 Gibbs energy를 최소화하도록 고릅니다.

```
E(X) = Σ_i ψ_u(x_i)  +  Σ_{i<j} ψ_p(x_i, x_j)
```

- `ψ_u(x_i)`는 unary 항입니다. Gaussian i 자신의 증거가 label과 얼마나 어긋나는지 나타냅니다.
- `ψ_p(x_i, x_j)`는 pairwise 항입니다. 서로 닮은 두 Gaussian이 다른 label을 받을 때의 비용입니다.
- 두 번째 합은 모든 쌍에 대해 계산하므로 그래프가 fully connected입니다.

말로 풀면, Gaussian 각자의 증거를 존중하면서 닮은 이웃끼리는 일관되게 만드는 label 조합을 고르라는 것입니다.

**Unary 항.** 논문은 dynamic Gaussian에 대해 네 가지를 가정합니다.

| 단서 | Dynamic Gaussian의 모습 | 이유 |
|---|---|---|
| Reprojection error | 더 큽니다 | 점이 정적인 지도가 말하는 위치에 없습니다 |
| Depth 변화 | 더 큽니다 | 물체가 카메라 쪽으로 다가오거나 멀어집니다 |
| 관측 횟수 | 더 적습니다 | 많은 프레임에서 RANSAC이 outlier로 버립니다 |
| Epipolar distance | 더 큽니다 | 정적인 점이라면 있어야 할 직선에서 벗어납니다 |

단서마다 "static일 때의 값"을 나타내는 Gaussian 모델을 두고, 네 개를 mixture로 합칩니다.

```
P_static(i) = Σ_{k=1…4} π_k · N(x | μ_k, σ_k²)          Σ π_k = 1
ψ_u(x_i)    = − log P_static(i)
```

- `N(x | μ_k, σ_k²)`는 평균 `μ_k`, 분산 `σ_k²`인 종 모양 곡선입니다. 단서 k의 측정값이 정적인 점의 값으로 얼마나 그럴듯한지 나타냅니다.
- `π_k`는 단서 k의 가중치입니다.

말로 풀면, 단서마다 "얼마나 static처럼 보이는가"로 바꾸고, 네 개를 가중 평균한 뒤, 음의 로그를 취합니다. 그러면 static일 가능성이 높은 Gaussian은 static이라고 부르는 비용이 싸고, 가능성이 낮은 Gaussian은 비쌉니다.

작은 예시입니다. 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 가중치는 모두 0.25로 둡니다.

- 벽 위의 Gaussian이 네 단서에서 0.9, 0.8, 0.7, 0.9를 받습니다. P_static = 0.825이고 static이라고 부르는 비용은 −log 0.825 ≈ 0.19입니다.
- 걸어가는 사람 위의 Gaussian이 0.1, 0.2, 0.3, 0.05를 받습니다. P_static ≈ 0.16이고 비용은 ≈ 1.82로 거의 열 배입니다.

Unary 항에 대해 논문에 나오는 식은 이것 하나뿐입니다. "Dynamic" label의 비용이 무엇인지(아마 여사건일 것입니다), 평균과 분산과 가중치를 어떻게 구하는지, 값이 얼마인지는 나와 있지 않습니다.

**Pairwise 항.**

```
ψ_p(x_i, x_j) = μ(x_i, x_j) · Σ_m ω_m · k_m(f_i, f_j)

k_1 = exp( − |α_i − α_j|² / 2σ_α²  −  |γ_i − γ_j|² / 2σ_γ² )
k_2 = exp( − |P_i − P_j| / 2σ_P²   −  |p_i − p_j| / 2σ_p² )
```

- `μ(x_i, x_j)`는 Potts model입니다. 두 label이 다르면 1, 같으면 0입니다. 그래서 쌍이 갈라질 때만 비용이 생깁니다.
- `k_1`은 feature kernel입니다. `α`는 Gaussian의 평균 reprojection error이고 `γ`는 관측 횟수입니다. 두 Gaussian의 이력이 비슷하면 k_1이 1에 가깝습니다.
- `k_2`는 position kernel입니다. `P`는 3D 위치이고 `p`는 픽셀 좌표입니다. 두 Gaussian이 공간에서도 영상에서도 가까우면 k_2가 1에 가깝습니다. (논문은 k_1과 달리 k_2의 거리에는 제곱을 붙이지 않았습니다.)
- `ω_m`은 kernel 가중치이고 σ들은 비슷함이 얼마나 빨리 사라지는지 정합니다. 값은 하나도 나와 있지 않습니다.

말로 풀면, 바로 옆에 있고 비슷하게 행동해 온 두 Gaussian은 같은 label을 받아야 한다는 것입니다. Gaussian 하나의 단서 하나가 noise로 튀어도 이웃들이 다수결로 눌러 줍니다. 우리가 지어낸 숫자로 보면, 같은 재킷 위에서 5 cm 떨어진 두 Gaussian은 k_2 ≈ 1이므로 하나를 dynamic, 다른 하나를 static으로 두면 ω만큼의 비용을 고스란히 냅니다. 3 m 떨어진 두 Gaussian은 k_2 ≈ 0이라 서로 달라도 됩니다.

이 CRF는 Krähenbühl과 Koltun의 fully connected 방식(논문의 참고문헌 [19])을 따릅니다. 모든 쌍에 대한 inference를 효율적으로 하는 것으로 알려진 방식입니다. Inference 절차 자체는 논문에 설명되어 있지 않습니다.

**아직 지우지 않습니다.** Label을 붙인 뒤에는 static Gaussian만 최적화합니다. Dynamic으로 label된 Gaussian은 한동안 남겨 두고, n프레임 window 동안의 label을 지켜봅니다.

```
S_i(i+n) = 1 − (1/n) · Σ_{k=i…i+n} ( 1 − L_i(k) )          "S = 0이면 제거"
```

여기서 `L_i(k)`는 프레임 k에서 Gaussian i의 label입니다. 의도는 본문에서 분명합니다. Gaussian은 "오랫동안 일관되게" dynamic으로 label된 뒤에만 삭제하므로, 나쁜 프레임 하나 때문에 구조가 사라지지는 않습니다. 그런데 논문 자신의 규칙(1 = dynamic)을 그대로 넣으면, 항상 dynamic이었던 Gaussian은 S = 0이 아니라 S = 1이 됩니다. 이 식 안에서 label이 뒤집혀 있거나 제거 조건이 뒤집혀 있는 것입니다. Window 길이 n은 나와 있지 않습니다.

### 3단계: Label을 tracker로 보내기

Dynamic Gaussian을 찾아내면 시스템은 Gaussian mask를 만들고 "Gaussian pyramid network를 통해" front-end feature point로 되돌려 보냅니다. Dynamic Gaussian과 묶인 feature point는 pose 추정에서 빠집니다.

![Figure 2의 일부, "Remove Dynamic Gaussians & Keypoints". 왼쪽 영상: 초록색 feature point가 방과 걸어가는 사람 모두에 찍혀 있습니다. 오른쪽 영상: CRF label을 되돌려 보낸 뒤로, 사람 위의 점은 사라지고 책상과 벽 위의 점은 남았습니다. 위쪽의 Keyframe과 Tagged Gaussians 상자는 tracking과 mapping이 함께 쓰는 것입니다. (논문 그림)](fig3.jpg)

위의 Figure 2 확대 그림에서 작은 영상 두 장을 비교해 봅시다. 걸어가는 사람에게 왼쪽에서는 초록 점이 있고 오른쪽에서는 없습니다.

되돌려 보내는 과정에 대해 논문은 더 설명하지 않습니다. 우리의 해석으로는 대부분 단순한 대응 관계입니다. Tagged Gaussian이 이미 자기 feature point를 가지고 있으므로 label을 그대로 옮기면 됩니다.

### 4단계: Sparse optical flow로 재확인

CRF는 두 종류의 실수를 하고, 논문은 둘 다 언급합니다. Epipolar line을 **따라** 움직이는 dynamic 점은 epipolar distance가 0이어서 놓칠 수 있습니다. 물체 경계 근처의 static 점은 dynamic으로 label될 수 있습니다. 지도에는 두 번째가 더 위험합니다. Static Gaussian을 지우면 구멍이 남기 때문입니다.

재확인은 Tagged Gaussian에 대응하는 feature point에 대해 합니다.

1. 프레임 i와 j 사이에서 feature point를 매칭합니다(2D-2D 매칭).
2. Static이라고 보는 점들을 고르고, 각각의 Lucas-Kanade optical flow 벡터 `V_k`를 계산합니다.
3. 그 static flow들에 2D Gaussian을 맞춥니다.

```
μ = (1/n) Σ_k V_k
Σ = 1/(n−1) · Σ_k (V_k − μ)(V_k − μ)ᵀ
```

4. 검사할 점에 대해, 그 flow가 이 분포에서 얼마나 떨어져 있는지 계산합니다.

```
χ² = (V_k − μ)ᵀ Σ⁻¹ (V_k − μ)
```

- `μ`는 static 점들의 평균 flow입니다. 카메라가 움직여서 두 프레임 사이에 배경이 얼마나 이동했는지를 나타냅니다.
- `Σ`는 2×2 covariance입니다. Static flow가 평균 주변에서 얼마나, 어느 방향으로 흩어지는지 나타냅니다.
- `χ²`는 Mahalanobis distance의 제곱입니다. 벗어난 정도를 그 흩어짐을 단위로 잰 값입니다.

말로 풀면, 믿을 수 있는 점들로부터 "배경처럼 움직인다"가 무엇인지 배우고, 의심받는 점 하나하나에 대해 그 움직임이 통계적으로 배경과 구별되지 않는지 묻습니다. 이 통계량은 자유도가 2이고 논문은 임계값으로 χ²_0.05를 씁니다. 표준 chi-square 표에서 5.99입니다(논문에는 기호만 나옵니다). 임계값보다 작은 점은 static으로 표시하고, 그 Gaussian의 label도 static으로 되돌립니다.

작은 예시입니다. 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. Static flow의 평균이 μ = (3, 0) px이고 covariance가 단위 행렬(각 방향으로 1 px 흩어짐)이라고 합시다.

- Flow가 (3.8, 0.6)인 점은 χ² = 0.8² + 0.6² = 1.0입니다. 5.99보다 작으므로 static으로 복구됩니다.
- Flow가 (9, −2)인 점은 χ² = 6² + 2² = 40입니다. 5.99보다 훨씬 크므로 dynamic으로 남습니다.

![Figure 2의 일부, "Check Dynamic Gaussians". 왼쪽: CRF로 가린 뒤의 feature point. 오른쪽: 같은 프레임에서 optical flow 검증을 한 뒤. 노란 점은 dynamic으로 label되었다가 static으로 복구된 점입니다. (논문 그림)](fig4.jpg)

Figure 2의 두 번째 확대 그림에서 오른쪽 영상의 노란 점이 복구된 점입니다. 사람이 아니라 방 쪽에 있습니다.

두 가지를 덧붙입니다. 둘 다 우리의 해석입니다. 첫째, 설명된 대로라면 이 검정은 점을 dynamic에서 static으로만 옮깁니다. 개요 문장에는 feature point를 "추가로 걸러낸다"고도 적혀 있지만 반대 방향의 규칙은 나와 있지 않습니다. 둘째, 전체에 Gaussian 하나를 쓰는 것은 모든 static 점의 flow가 대략 같다고 가정하는 것입니다. 카메라가 조금만 움직이거나 장면의 depth가 고를 때는 맞습니다. Parallax가 크면 가까운 static 점과 먼 static 점의 flow가 크게 달라져서 Σ가 넓어지고 검정이 느슨해집니다.

### 5단계: 카메라 tracking

Label이 정해지면 Levenberg-Marquardt 알고리즘을 쓰는 graph 기반 최적화로 pose를 구합니다.

```
{R, t} = argmin  Σ_{i ∈ X}  ρ( ‖ p_i − π(R · P_i + t) ‖²_Σ )
```

- `P_i`는 static Gaussian의 3D 위치이고 `p_i`는 그 feature가 검출된 픽셀입니다. X는 매칭된 feature의 집합입니다.
- `R`과 `t`는 카메라의 회전과 이동입니다.
- `π`는 3D 점을 영상에 투영하고, `Σ`는 feature의 covariance이고, `ρ`는 남아 있는 outlier의 영향을 제한하는 robust kernel입니다.

말로 풀면 reprojection error를 쓰는 보통의 feature 기반 tracking입니다. 달라진 것은 어떤 점을 넣느냐뿐입니다. Static Gaussian만 넣고, 4단계에서 복구된 것도 포함합니다.

### 6단계: Dynamic 페널티를 넣어 지도 학습

지도는 다음 loss로 학습합니다.

```
L        = λ_p-ssim · L_p-ssim  +  λ_dyn · L_dyn
L_p-ssim = (1 − λ) · |I_r − I_gt|  +  λ · (1 − SSIM(I_r, I_gt))
L_dyn    = Σ_{i ∈ G_D} α_i²
```

- `I_r`은 rendering한 영상이고 `I_gt`는 실제 영상입니다. L_p-ssim의 앞부분은 밝기 차이이고 뒷부분은 구조적 유사도(SSIM)를 높이는 항입니다.
- `G_D`는 지금 dynamic으로 label된 Gaussian의 집합이고 `α_i`는 Gaussian i의 opacity입니다.
- 논문의 가중치는 λ_p-ssim = 0.8, λ_dyn = 0.2, λ = 0.2입니다.

말로 풀면, rendering 결과를 사진과 맞추면서 동시에 dynamic으로 label된 모든 Gaussian의 opacity를 0 쪽으로 밀어내라는 것입니다.

왜 삭제가 아니라 페널티일까요? 우리가 지어낸 숫자로 보면, opacity가 0.8인 dynamic Gaussian은 L_dyn에 0.64를 더하고, opacity를 낮추는 방향으로 2 × 0.8 = 1.6의 gradient를 받습니다. Label이 틀렸고 두 프레임 뒤에 optical flow가 static으로 되돌린다면, 그 Gaussian은 조금 옅어진 채로 여전히 남아 있고 photometric loss가 다시 살려 냅니다. Pruning해 버렸다면 그 뒤의 벽을 처음부터 다시 찾아야 합니다.

시스템은 효율을 위해 opacity가 낮고 크기가 큰 Gaussian도 pruning합니다. 논문은 이 일반적인 pruning도 되돌릴 수 없다는 점을 짚는데, 2단계에서 삭제를 늦추는 이유가 이것입니다.

Rendering은 표준 3DGS의 합성 식을 따릅니다.

```
C = Σ_{i=1…N} c_i · α_i · Π_{j<i} (1 − α_j)
```

`c_i`는 SH에서 얻은 색이고, 곱은 앞쪽 Gaussian들을 지나 남은 빛의 비율이며, N은 "static Gaussian의 개수"입니다. 즉 loss에 쓰는 영상은 static Gaussian을 keyframe pose에서 rendering한 것입니다.

학습은 영상 pyramid를 따라 coarse에서 fine으로 진행합니다.

```
level i = n, …, 1, 0 순서로:    L( I_r^i , GP^i(I_gt) ) 최소화
```

`GP^i(I_gt)`는 pyramid level i의 실제 영상입니다. 논문은 3개 level(n = 2)을 씁니다. Gaussian을 먼저 가장 작은 영상에 맞추고 점점 큰 영상에 맞춥니다. 최적화에는 stochastic gradient descent를 씁니다.

![Figure 2의 일부, Gaussian mapping 부분. 왼쪽에서 오른쪽으로: 시각 t_0 … t_n의 Gaussian 파라미터(r, σ, P, SH)가 Encoder와 Decoder라고 적힌 블록을 지나고, 영상이 rendering되고, Gaussian pyramid의 각 level에서 두 loss L_p-ssim과 L_dyn으로 실제 영상과 비교됩니다. 위쪽 render 영상은 초기의 흐릿한 결과이고 아래쪽은 학습한 뒤의 결과입니다. (논문 그림)](fig5.jpg)

Figure 2의 mapping 부분에는 "Encoder"와 "Decoder" 블록이 그려져 있고 본문에는 "Gaussian pyramid network"라는 말이 나옵니다. 둘 다 논문에 더 이상의 설명이 없어서, 이 network들이 무엇으로 이루어져 있는지는 알 수 없습니다.

## 예시로 따라가기

**1부. 주차장의 Gaussian 세 개.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. RGB-D 카메라가 콘크리트 기둥 옆을 지나가며 돌아가고, 그 사이 보행자가 화면을 가로질러 걷습니다. Tagged Gaussian 세 개를 따라가 봅니다. A는 기둥 면에, B는 보행자의 재킷에, C는 기둥 모서리에 있고, C는 보행자에게 잠깐 가려집니다.

| 단계 | A (기둥 면) | B (재킷) | C (기둥 모서리) |
|---|---|---|---|
| 네 단서의 점수 | 0.9, 0.8, 0.7, 0.9 | 0.1, 0.2, 0.3, 0.05 | 0.3, 0.2, 0.5, 0.6 |
| P_static (가중치 동일) | 0.825 | 0.16 | 0.40 |
| "Static"의 unary 비용 | 0.19 | 1.82 | 0.92 |
| 이웃을 반영한 CRF label | Static | Dynamic | Dynamic (오류. 가려지면서 depth와 reprojection 단서가 나빠졌습니다) |
| Optical flow (배경 평균 (3, 0) px, 단위 covariance) | 검사하지 않음 | (9, −2) → χ² = 40 | (3.8, 0.6) → χ² = 1.0 |
| 재확인 후 | Static | Dynamic | **Static으로 복구** |
| Pose 추정에 쓰는가 | 예 | 아니오 | 예 |
| 지도 학습에서 | Photometric loss | Opacity 0.8에 페널티. Window 내내 dynamic이면 삭제 | Photometric loss |

B는 pose에 한 번도 기여하지 않고 지도에서 서서히 사라집니다. "검출하면 삭제" 방식이었다면 C 때문에 기둥에 홈이 파였을 것입니다. 여기서는 살아남습니다.

**2부. 실제 sequence, BONN synchronous2.** 격차가 가장 큰 행입니다.

![Figure 4의 오른쪽 절반(BONN crowd와 synchronous2). 위에서 아래로 ground-truth 프레임, Photo-SLAM, SplaTAM, NID-SLAM, DDN-SLAM, GARAD-SLAM입니다. 각 영상은 맨 위 프레임의 시점에서 지도를 rendering한 것이고, 노란 점선 상자는 사람이 있던 자리입니다. 오른쪽 열에서 Photo-SLAM에는 사람이 그대로 남아 있고 SplaTAM은 뿌옇게 뭉개져 있습니다. 맨 아래 줄에는 깨끗한 책상과 의자가 보입니다. (논문 그림)](fig9.jpg)

| 방법 | synchronous2의 ATE | Figure 4 오른쪽 열에서 지도의 모습 |
|---|---|---|
| ORB-SLAM3 | 1.3425 m | (dense 지도 없음) |
| Photo-SLAM | 1.3229 m | 사람이 장면에 그대로 박혀 있습니다 |
| SplaTAM | tracking 실패 | 갈색으로 뭉개져 있습니다 |
| NID-SLAM | tracking 실패 | 의자 주변에 어두운 얼룩이 있습니다 |
| DDN-SLAM | 0.0194 m | 방은 보이지만 상자 안이 회색으로 뿌옇습니다 |
| GARAD-SLAM | 0.0069 m | 책상과 의자가 깨끗하게 보입니다 |

오른쪽 열의 설명은 그림을 보고 판단한 우리의 해석이고, 숫자는 Table II의 값입니다. 자릿수에 주목할 만합니다. Dynamic을 다루는 두 시스템은 센티미터 수준이거나 그보다 작고, 정적인 세계를 가정하는 시스템은 방 하나 안에서 1 m 넘게 틀립니다.

## 결과

**실험 구성.** 움직이는 사람이 있는 공개 RGB-D dataset 두 개를 씁니다. TUM RGB-D fr3/walking은 카메라 움직임 네 가지(xyz, static, rpy, half)와 각각의 validation 버전으로 8개 sequence입니다. BONN RGB-D dynamic은 crowd, person_tracking, synchronous, balloon이 두 개씩입니다. Metric은 absolute trajectory error(ATE)이고, RMSE(m)와 표준편차(STD)를 함께 보고합니다. Baseline은 ORB-SLAM3(고전적인 feature 방식), Photo-SLAM과 SplaTAM(3DGS, 정적 세계 가정), DDN-SLAM과 NID-SLAM(neural implicit, dynamic 대응. NID-SLAM은 저자들이 재구현)입니다. "X"는 tracking 실패입니다. 이 장면들에는 정적인 ground-truth reconstruction이 없어서 저자들은 PSNR이나 SSIM을 계산하지 않고, rendering은 눈으로 비교합니다.

**Table I: TUM, ATE / STD (m).** 정적 세계를 가정하는 시스템입니다.

| Sequence | ORB-SLAM3 | Photo-SLAM | SplaTAM |
|---|---|---|---|
| walking/xyz | 0.3623 / 0.1855 | 0.2862 / 0.1591 | 0.4216 / 0.2538 |
| walking/xyz val | 0.6514 / 0.4354 | 0.6041 / 0.4025 | 0.8798 / 0.7954 |
| walking/static | 0.1500 / 0.0850 | 0.1127 / 0.0209 | 0.4612 / 0.2883 |
| walking/static val | 0.2856 / 0.0605 | 0.2762 / 0.0615 | 0.7418 / 0.4571 |
| walking/rpy | 0.6058 / 0.2781 | 0.5782 / 0.2687 | X |
| walking/rpy val | 0.3331 / 0.1769 | 0.3258 / 0.1698 | X |
| walking/half | 0.2291 / 0.1013 | 0.2051 / 0.1201 | 0.7321 / 0.6127 |
| walking/half val | 0.3236 / 0.1820 | 0.3458 / 0.2048 | 1.1425 / 1.0410 |
| **평균** | 0.3676 / 0.1881 | 0.3418 / 0.1759 | 0.5474 / 0.4310 |

Dynamic에 대응하는 시스템입니다(가장 낮은 ATE를 굵게 표시).

| Sequence | DDN-SLAM | NID-SLAM | GARAD-SLAM |
|---|---|---|---|
| walking/xyz | **0.0140** / 0.0085 | 0.0623 / 0.0372 | 0.0155 / 0.0080 |
| walking/xyz val | 0.0132 / 0.0063 | 0.0471 / 0.0146 | **0.0129** / 0.0057 |
| walking/static | 0.0100 / 0.0052 | 0.0581 / 0.0368 | **0.0061** / 0.0027 |
| walking/static val | 0.0113 / 0.0076 | 0.0230 / 0.0089 | **0.0104** / 0.0081 |
| walking/rpy | 0.0390 / 0.0252 | 0.6080 / 0.4107 | **0.0360** / 0.0224 |
| walking/rpy val | 0.0291 / 0.0176 | X | **0.0280** / 0.0184 |
| walking/half | 0.0230 / 0.0132 | 0.6080 / 0.4107 | **0.0229** / 0.0124 |
| walking/half val | 0.0243 / 0.0157 | 0.0821 / 0.0477 | **0.0236** / 0.0139 |
| **평균** | 0.0205 / 0.0124 | 0.1861 / 0.1208 | **0.0194** / 0.0115 |

**Table II: BONN, ATE / STD (m).**

| Sequence | ORB-SLAM3 | Photo-SLAM | SplaTAM |
|---|---|---|---|
| crowd | 0.4244 / 0.3035 | 0.4568 / 0.3514 | 1.945 / 1.182 |
| crowd2 | 0.9257 / 0.5681 | 0.9425 / 0.5735 | 3.582 / 1.9664 |
| person_tracking | 0.6176 / 0.3291 | 0.5715 / 0.2912 | 0.2598 / 0.2883 |
| person_tracking2 | 0.6724 / 0.3254 | 0.6518 / 0.3073 | 0.5117 / 0.4571 |
| synchronous | 0.7824 / 0.4365 | 0.8071 / 0.4536 | X |
| synchronous2 | 1.3425 / 0.4865 | 1.3229 / 0.4695 | X |
| balloon | 0.0592 / 0.0418 | 0.0340 / 0.0166 | 2.4199 / 1.0138 |
| balloon2 | 0.2030 / 0.1377 | 0.2369 / 0.0735 | 1.3569 / 0.0724 |
| **평균** | 0.6284 / 0.3286 | 0.6279 / 0.3171 | 1.2594 / 0.6225 |

| Sequence | DDN-SLAM | NID-SLAM | GARAD-SLAM |
|---|---|---|---|
| crowd | **0.0180** / 0.0108 | 0.1804 / 0.1021 | 0.0182 / 0.0091 |
| crowd2 | **0.0230** / 0.0114 | 0.3701 / 0.2559 | 0.0244 / 0.0123 |
| person_tracking | **0.0430** / 0.0171 | 0.1002 / 0.0612 | 0.0462 / 0.0150 |
| person_tracking2 | **0.0380** / 0.0130 | 0.1473 / 0.0988 | 0.0387 / 0.0133 |
| synchronous | 0.0398 / 0.0267 | X | **0.0248** / 0.0207 |
| synchronous2 | 0.0194 / 0.0128 | X | **0.0069** / 0.0038 |
| balloon | **0.0180** / 0.0094 | 0.0355 / 0.0186 | 0.0296 / 0.0119 |
| balloon2 | 0.0410 / 0.0267 | 0.0304 / 0.0177 | **0.0254** / 0.0118 |
| **평균** | 0.0300 / 0.0160 | 0.1080 / 0.0693 | **0.0268** / 0.0122 |

![Figure 3의 왼쪽 절반(TUM). 위 줄은 ORB-SLAM3, 아래 줄은 GARAD-SLAM입니다. 열은 walking/xyz, walking/half, walking/static입니다. 검은색이 ground truth, 파란색이 추정값이고, 빨간 선 하나하나가 추정 위치와 실제 위치를 잇습니다. 빨간색이 많을수록 오차가 큽니다. 위 줄은 거의 빨간색으로 덮여 있고, 아래 줄에서는 빨간색이 경로를 따라 얇게만 붙어 있습니다. 두 줄의 축 범위는 서로 다릅니다. (논문 그림)](fig6.jpg)

![Figure 3의 오른쪽 절반(BONN). 배치는 같습니다. 위가 ORB-SLAM3, 아래가 GARAD-SLAM이고 열은 person_tracking, crowd, balloon입니다. 여기서도 빨간 오차 선이 ORB-SLAM3에서는 그림 전체로 퍼지고 GARAD-SLAM에서는 trajectory에 바짝 붙어 있습니다. (논문 그림)](fig7.jpg)

Figure 3은 아래의 첫 번째 해석을 눈으로 보여 줍니다. 사람이 걸어 다니면 정적 세계를 가정하는 tracker는 조금 나빠지는 것이 아니라 길을 잃습니다.

**Table III: ablation, dataset별 평균 (m).** "w/o Full"은 논문이 완전한 시스템(CRF + optical flow + back-end mapping)에 붙인 이름입니다.

| 변형 | TUM ATE / STD | BONN ATE / STD |
|---|---|---|
| w/o CRF | 0.3418 / 0.1759 | 0.6287 / 0.3183 |
| w/o Flow (CRF만) | 0.0232 / 0.0154 | 0.0306 / 0.0156 |
| w/o Mapping (front end에서만 dynamic 점 제거) | 0.0212 / 0.0125 | 0.0274 / 0.0127 |
| 전체 | **0.0194 / 0.0114** | **0.0267 / 0.0122** |

**Table IV: fr3/walking/xyz에서의 속도**, 초당 프레임 수이고 같은 GPU에서 쟀습니다.

| | NID-SLAM | DDN-SLAM | SplaTAM | GARAD-SLAM |
|---|---|---|---|---|
| Tracking FPS | 2.7 | 20.5 | 52.6 | **56.4** |
| Mapping FPS | 3.1 | 50.1 | 45.5 | **54.5** |

![Figure 4의 왼쪽 절반(TUM walking/xyz val과 walking/static). 위에서 아래로 ground-truth 프레임, Photo-SLAM, SplaTAM, NID-SLAM, DDN-SLAM, GARAD-SLAM입니다. 노란 점선 상자는 사람이 앉거나 서 있던 자리입니다. Photo-SLAM은 앉아 있는 사람을 지도에 그대로 남기고, SplaTAM과 NID-SLAM과 DDN-SLAM은 그 자리에 회색이나 줄무늬 같은 잔여물을 남깁니다. GARAD-SLAM에서 의자와 책상이 가장 깨끗하게 보입니다(그림을 보고 판단한 우리의 해석입니다). (논문 그림)](fig8.jpg)

![Figure 5. 프레임 하나로 본 mapping ablation. 왼쪽: 책상 앞에 사람이 있는 실제 프레임. 가운데("w/o Mapping"): dynamic feature point를 front end에서만 지운 경우로, 노란 상자 안에 어두운 잔상이 남습니다. 오른쪽("w/o Full", 완전한 시스템): 잔상이 사라지고 책상 모서리가 보입니다. (논문 그림)](fig10.jpg)

표를 읽는 법은 다음과 같습니다.

- **정적 세계를 가정하는 시스템은 완전히 실패합니다.** ORB-SLAM3와 Photo-SLAM의 평균은 TUM에서 0.34–0.37 m, BONN에서 0.63 m이고, 방의 크기는 몇 미터입니다. SplaTAM은 16개 sequence 중 4개에서 tracking에 실패합니다.
- **DDN-SLAM과의 차이는 작고, BONN에서는 엇갈립니다.** TUM에서는 GARAD-SLAM이 8개 중 7개 sequence에서 ATE가 더 낮지만 차이는 대개 1 mm 정도입니다(예를 들어 walking/half에서 0.0229 m 대 0.0230 m). BONN에서는 8개 중 5개 sequence에서 DDN-SLAM이 더 좋습니다. GARAD-SLAM의 BONN 평균이 더 낮은 것은 세 sequence 덕분입니다. Synchronous(0.0248 m 대 0.0398 m), synchronous2(0.0069 m 대 0.0194 m), balloon2(0.0254 m 대 0.0410 m)입니다. DDN-SLAM은 같은 그룹의 이전 연구로 보입니다(참고문헌의 저자에 M. Li와 H. Wang이 있습니다). 그래서 이 비교는 어느 정도 한 방법과 그 전신을 비교한 것입니다.
- **SplaTAM과 NID-SLAM의 평균은 실패를 0으로 계산한 값입니다.** SplaTAM의 TUM 평균 0.5474 m는 성공한 6개 sequence의 합을 8로 나눈 값입니다. 6개만으로 평균을 내면 약 0.73 m입니다. NID-SLAM도 마찬가지이고(표에는 0.1861 m, TUM에서 성공한 7개만으로는 약 0.21 m) 두 방법 모두 BONN에서도 그렇습니다. 이득을 보는 쪽은 제안 방법이 아니라 baseline이지만, 표에 적힌 평균끼리는 그대로 비교할 수 없습니다. 이것은 우리가 직접 계산해 본 결과입니다.
- **Baseline 칸 일부는 복사 실수로 보입니다.** NID-SLAM은 walking/rpy와 walking/half의 값이 똑같습니다(0.6080 / 0.4107). SplaTAM의 BONN person_tracking STD(0.2883)는 ATE(0.2598)보다 큰데, ATE가 RMSE라면 있을 수 없는 일입니다. 그리고 SplaTAM의 STD 값 0.2883과 0.4571은 TUM 표와 BONN 표에 모두 나옵니다. 이 행들은 믿지 않는 편이 좋겠습니다.
- **Tracking 향상의 거의 전부는 CRF에서 나옵니다.** CRF를 빼면 TUM ATE가 0.0194 m에서 0.3418 m로 돌아가고, 이 값은 Photo-SLAM의 행과 정확히 같습니다. Optical flow 검증과 back-end 처리를 합친 효과는 약 4 mm입니다(TUM에서 0.0232 m → 0.0194 m, BONN에서 0.0306 m → 0.0267 m). Table III에 나온 전체 시스템의 평균은 Table I, II와 마지막 자리가 다릅니다(0.0267 m 대 0.0268 m, 0.0114 m 대 0.0115 m).
- **Back end는 pose에는 조금, 그림에는 많이 도움이 됩니다.** "w/o Mapping"은 TUM에서 ATE가 0.0018 m 나쁠 뿐이지만, Figure 5를 보면 지도에 잔상을 남깁니다.
- **속도.** Tracking 56.4 FPS와 mapping 54.5 FPS는 sequence 하나에서, 데스크톱 i9-14900K와 논문이 "RTX 4080 Ti"라고 부르는 GPU로 잰 값입니다. SplaTAM의 52.6 FPS는 반복적인 rendering으로 tracking하는 시스템치고는 우리가 예상하는 것보다 훨씬 높습니다. FPS를 어떻게 쟀는지는 논문에 나와 있지 않습니다.
- **Rendering에 대한 주장은 정성적입니다.** "Artifact가 더 적다"는 근거는 Figure 1, 4, 5뿐이고 뒷받침하는 숫자가 없습니다.

## 한계

논문에는 한계를 다루는 절이 없습니다. 앞으로의 계획으로 모바일 환경과 경량화를 언급할 뿐입니다. 우리가 보기에는 다음과 같은 한계가 있습니다.

- **지도를 정량적으로 평가하지 않았습니다.** 기여의 일부가 rendering 품질인데 PSNR, SSIM, depth 오차가 없습니다. 영상의 정적인 영역에 대해서조차 없습니다.
- **적힌 대로는 재현할 수 없습니다.** CRF의 가중치와 kernel 폭, mixture 파라미터, 보존 window n, flow 모델에 쓸 "static 점"을 고르는 방법, Figure 2의 encoder/decoder가 모두 빠져 있습니다. 코드 링크도 없습니다.
- **보존 규칙의 식이 그 설명과 맞지 않습니다.** 논문의 label 규칙을 따르면 그렇습니다(2단계).
- **처음 10프레임이 정적이어야 합니다.** 붐비는 장면에서 시스템을 켜면 오염된 지도로 시작하게 되는데, 논문은 이 경우를 시험하지 않았습니다.
- **Dynamic의 종류가 한 가지뿐입니다.** 두 dataset 모두 방 하나 크기의 실내 RGB-D이고, 사람들이 대부분의 시간 동안 움직입니다. 오래 멈춰 있는 물체나 가만히 있다가 움직이기 시작하는 물체는 다루지 않습니다.
- **Epipolar line을 따라가는 움직임**은 CRF가 실패하는 경우로 언급되어 있는데, 설명된 optical flow 단계는 잘못된 "dynamic" label만 복구합니다. 놓친 dynamic 점을 다시 확인하는 장치는 없어 보입니다.
- **Static 점 전체에 flow 모델 하나**를 쓰므로 parallax를 반영하지 못합니다(4단계).
- **Baseline 표에 오류가 있고 실패를 0으로 계산했으며**(결과 참고), 고전적인 dynamic SLAM 시스템(논문이 인용한 DynaSLAM 계열)과는 비교하지 않았습니다.
- **실행 시간은 고사양 데스크톱에서 sequence 하나로 쟀습니다.**

## 궁금할 만한 질문

**Q. 그냥 segmentation network로 사람을 가려내면 안 되나요?**
그것이 고전적인 방법이고, 움직이는 대상이 알려진 class에 속하면 잘 통합니다. 논문이 드는 반대 이유는 비용(매 프레임 픽셀 단위 segmentation)과 부수적인 피해(mask와 함께 지워지는 static Gaussian)입니다. 기하학적인 방법은 class에 의존하지 않는다는 장점도 있습니다. 풍선이나 들고 가는 상자를 위한 학습 데이터가 필요 없습니다. 대가는 반대 경우입니다. 가만히 서 있는 사람은 기하학적 단서로는 static으로 보입니다. 논문은 segmentation 기반 3DGS 파이프라인과 비교하지 않았으므로, 이 trade-off는 주장일 뿐 측정된 것은 아닙니다.

**Q. Label을 왜 픽셀이나 feature가 아니라 Gaussian에 붙이나요?**
Gaussian은 여러 프레임에 걸쳐 존재하므로 "평균 reprojection error"나 "관측 횟수" 같은 단서는 그 수준에서만 정의됩니다. 그리고 Tagged Gaussian은 tracker의 feature이기도 해서, 결정 하나로 pose 추정과 지도를 함께 정리할 수 있습니다. 픽셀 mask는 영상마다 다시 계산해야 하고 과거의 이력을 전혀 모릅니다.

**Q. 어차피 지울 Gaussian인데 왜 opacity에 페널티를 주나요?**
Label이 틀렸을 수 있고 삭제는 되돌릴 수 없기 때문입니다. 페널티를 주면 증거가 더 들어오는 동안 의심받는 Gaussian의 영향이 줄어듭니다. Optical flow나 이후의 CRF 결과가 혐의를 풀어 주면 그 Gaussian은 지도에 그대로 있습니다. Window 내내 dynamic으로 남으면 제거됩니다. Back-end 처리가 front-end 제거만 할 때보다 무엇을 더하는지는 Figure 5와 "w/o Mapping" 행에서 볼 수 있습니다.

**Q. 움직이던 물체가 멈추거나 가만히 있던 물체가 움직이기 시작하면 어떻게 되나요?**
논문은 말하지 않습니다. 우리의 해석은 이렇습니다. 네 단서 모두 지도에 대한 상대적인 움직임을 재므로, 오래 앉아 있는 사람은 점점 static으로 보이게 되고 지도에 들어갑니다. 옮겨진 의자는 먼저 큰 reprojection error를 만들고 원래 자리에서 dynamic으로 label됩니다. 이것은 바라는 동작입니다. 하지만 같은 물체가 다른 곳에 다시 나타났다는 것을 추적하는 장치는 이 방법에 없습니다.

**Q. 정확도는 실제로 어디에서 나오나요?**
Dynamic 점을 pose 추정에서 빼는 데서 나오고, 그 일은 거의 CRF 혼자 합니다. TUM에서 CRF가 없으면 0.3418 m, 있으면 0.0232 m입니다. 시스템의 나머지는 이것을 몇 mm 다듬고, 주로 지도 품질을 위해 있습니다. DDN-SLAM이 detection network로 거의 같은 ATE에 도달하므로, 이 tracking 결과는 이 dataset들에서는 기하학적 단서와 CRF만으로 학습한 detector만큼 할 수 있다는 것을 말해 줍니다.

**Q. 56 FPS면 로봇에서 실시간이라고 할 수 있나요?**
시험한 데스크톱에서는 30 Hz 카메라에 충분합니다. 임베디드 컴퓨터에서는 알 수 없습니다. 이 숫자는 sequence 하나에 대한 값이고, 논문 스스로 경량화를 향후 과제로 꼽습니다.

**Q. 재현하려면 무엇이 필요한가요?**
RGB-D 카메라, map point를 Gaussian splatting mapper와 공유하는 ORB feature tracker(우리의 해석으로는 Photo-SLAM이 가장 가까운 출발점입니다), fully connected CRF solver, 그리고 Lucas-Kanade flow입니다. CRF와 mixture의 파라미터는 모두 직접 정해야 하고, 보존 규칙을 어떻게 읽을지도 스스로 결정해야 합니다.

## 실전 관점

**주차 스택에서의 위치.** 주차장에서 움직이는 차와 보행자는 잘 알려진 어려움 가운데 하나이고, 이 논문은 지도 쪽에서 내놓은 답입니다. Gaussian 지도 자체는 주차 스택에서 선택 사항입니다. 가져올 수 있는 부분은 **지도의 점**에 점수를 매기는 방식입니다. Landmark 기반 SLAM이라면 어느 것이든 landmark마다 평균 reprojection error, 관측 횟수, depth 일관성, epipolar distance를 이미 가지고 있거나 싸게 유지할 수 있습니다. 이것들을 static 확률로 바꾸고, 이웃끼리 평활화하고, tracking과 지도 갱신 양쪽에서 걸러내는 데 쓰는 일에는 GPU도 detector도 필요 없습니다. 주차장의 사실적인 정적 지도는 별개의 이점이고, 시각화나 시뮬레이션 자산으로 쓸 수 있습니다.

**실제 차에서 문제가 될 부분.**

- **전진 주행.** 차는 대부분 직진하고, 통로에서 앞서가는 차도 거의 같은 방향으로 움직입니다. 논문이 CRF의 사각지대라고 밝힌 "epipolar line을 따라가는 움직임"이 바로 이 경우입니다.
- **주차된 차.** 주차장에서 움직일 수 있는 물체의 대부분은 주차되어 있습니다. 몇 시간 동안 정적이다가 떠납니다. 움직임 단서는 이런 차를 구조물로 지도에 넣게 되고, 이 방법에는 "지금은 정적이지만 나중에 움직일 수 있다"는 개념이 없습니다.
- **혼잡한 곳에서의 시작.** 주차장 입구에서는 시작할 때 정적인 10프레임을 보장할 수 없습니다.
- **반복 구조.** 똑같이 생긴 기둥과 주차선에서 생기는 잘못된 매칭도 reprojection error가 크고 관측 횟수가 적습니다. 이 단서들로는 정적인 기둥의 mismatch와 움직이는 물체를 구별할 수 없어서, 실제 구조물이 dynamic으로 표시될 수 있습니다.
- **센서와 규모.** 이 방법에는 dense depth가 필요합니다. 실내용 RGB-D의 측정 거리는 주차장에는 짧고, 방 하나를 넘는 규모에서는 시험된 것이 없습니다.
- **연산량.** 측정된 시간은 데스크톱 GPU 기준입니다.

**일주일 안에 해 볼 실험.** 보행자와 움직이는 차가 있는 주차장 로그에서 기존 feature 기반 SLAM을 돌리면서, 네 단서를 landmark별 static 점수로 추가합니다. 처음에는 CRF 없이 합니다. 손으로 label한 움직이는 landmark와 정적인 landmark의 점수 분포를 그려서, 차의 속도에서도 둘이 갈리는지 확인합니다. 그다음 chi-square flow 검정을 넣고, masking을 했을 때와 안 했을 때의 ATE를 비교합니다. 코드 몇백 줄이면 되고, 논문의 단서들이 방 밖에서도 통하는지 알 수 있습니다.

**논문 아이디어.** 주차장에 있는 것은 두 종류가 아니라 세 종류입니다. 구조물, 지금 움직이는 물체, 그리고 주차되어 있지만 움직일 수 있는 물체입니다. 이 세 번째 label을 가진 지도는 두 번 쓸모가 있습니다. SLAM에서 주차된 차는 단기적으로는 좋은 landmark이고 장기적으로는 나쁜 landmark입니다. Planning에서는 오늘은 장애물이지만 내일은 그 칸이 비어 있을 수 있습니다. 이 논문과 같은 CRF에 주차 칸 점유 prior(표시된 주차 칸 안의 landmark는 기본적으로 움직일 수 있는 것으로 봄)를 더하는 것은 작고 구체적인 확장이고, 이 논문도 baseline들도 시도하지 않은 것입니다.

## 용어 정리

- **3D Gaussian splatting (3DGS)**: 색이 있는 반투명 3D 타원체들을 투영하고 섞어서 영상을 rendering하는 장면 표현.
- **Tagged Gaussian**: 이 논문의 지도 요소. ORB feature point와 묶인 Gaussian이어서 tracking과 mapping이 이 요소와 그 label을 함께 씁니다.
- **Conditional random field (CRF)**: 항목별 증거(unary)와 쌍 사이의 일관성 비용(pairwise)으로 여러 항목에 label을 한꺼번에 붙이는 모델.
- **Potts model**: 두 label이 같으면 0, 다르면 양수인 pairwise 비용.
- **Epipolar distance**: 매칭된 점이, 정적인 점이라면 있어야 할 직선에서 떨어진 거리.
- **Sparse optical flow**: 고른 점들이 두 프레임 사이에 영상에서 움직인 2D 벡터. 여기서는 Lucas-Kanade 방법을 씁니다.
- **Chi-square (Mahalanobis) 검정**: 벡터가 어떤 Gaussian 분포와 맞는지를, covariance로 정규화한 평균과의 제곱 거리로 확인하는 검정.
- **Gaussian pyramid**: 같은 영상을 여러 해상도로 만든 것. 여기서는 지도를 coarse에서 fine으로 학습하는 데 씁니다.
- **ATE**: absolute trajectory error. 정렬한 추정값과 ground truth 사이 위치 차이의 RMSE.
- **Artifact (잔상)**: rendering한 지도에 남은, 움직이던 물체의 번지고 반투명한 흔적.
