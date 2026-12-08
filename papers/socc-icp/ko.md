> **TL;DR** SOCC-ICP는 localization용 point cloud 지도를 따로 두지 않고, planner가 이미 쓰는 종류의 지도인 3D semantic occupancy grid 위에서 바로 LiDAR odometry를 계산합니다. Voxel마다 평균, 공분산, 고정된 anchor 점 하나, 점유 확률, class 분포를 저장하고, ICP는 평평한 voxel에는 plane residual을, 나머지에는 point residual을 씁니다. KITTI에서 drift는 semantic label 없이 0.51%, label을 쓰면 0.49%입니다(KISS-ICP는 0.50%). 실내 복도 sequence 두 개에서는 GenZ-ICP의 평균 위치 오차 0.18–0.19 m를 0.07–0.08 m로 줄입니다.

| 한눈에 보기 | |
|---|---|
| **과제** | Semantic occupancy grid 하나만 지도로 쓰는 LiDAR 단독 odometry (IMU 없음, loop closure 없음) |
| **입력 → 출력** | 점마다 timestamp가 있는 LiDAR scan, 선택적으로 점마다 class label → 6자유도 센서 pose와 3D semantic occupancy grid |
| **핵심 아이디어** | Occupancy grid의 voxel마다 통계량을 저장하고 거기에 ICP를 맞춥니다. 평평한 voxel에는 plane residual, 나머지에는 point residual을 쓰고, ray가 지나간 voxel을 비워 움직이는 물체를 지웁니다 |
| **실험 환경** | KITTI (11개 sequence), MulRan, Newer College, 복도 sequence 3개 (Ground-Challenge, SubT-MRS) |
| **대표 결과** | KITTI 평균 RTE가 semantic 없이 0.51%, 있으면 0.49% (KISS-ICP 0.50%, SAGE-ICP 0.49%). MulRan 4개 sequence 모두에서 1위 |
| **코드** | 공개: github.com/josch14/socc_icp (Radix 지도 라이브러리 포함) |

## 왜 이 논문인가

자율주행 스택은 보통 같은 장소의 지도를 두 벌 들고 다닙니다. Odometry (주행 거리 추정) 모듈은 다음 scan을 맞춰 볼 local point cloud를 유지합니다. Planner는 차가 어디로 갈 수 있는지 알려 주는 occupancy grid (점유 격자)를 유지합니다. 둘 다 같은 LiDAR 점으로 만들고, 둘 다 메모리를 쓰며, 서로 내용이 어긋날 수도 있습니다. 지나간 차가 한쪽 지도에서는 사라졌는데 다른 쪽에는 잔상으로 남아 있는 식입니다.

이 논문의 질문은 단순합니다. Planner의 occupancy grid가 어차피 있다면 odometry를 그 위에서 바로 계산할 수 있을까요? 논문의 답은 "가능하다"입니다. 정확도는 가장 좋은 ICP 파이프라인들과 같은 수준이고, 주차장에서 반가운 부수 효과도 있습니다. Occupancy grid는 **free space** (빈 공간)를 알기 때문에, 떠난 물체가 "이것이 차인가?" 같은 규칙 없이도 지도에서 지워집니다.

주차와 SLAM을 함께 다루는 팀에게는 두 가지 면에서 쓸모가 있습니다. 첫째, KISS-ICP와 GenZ-ICP의 아이디어를 가져와 짧고 읽기 쉽게 구성한 LiDAR odometry라서 요즘 ICP 기법들을 한 번에 훑어볼 수 있습니다. 둘째, planner의 grid를 localization에도 쓰려면 voxel에 무엇을 저장해야 하는지 보여 줍니다.

## 먼저 알아둘 것

- **ICP와 scan-to-map odometry.** Iterative Closest Point (ICP)는 새 LiDAR scan을 기준 데이터에 정렬하는 알고리즘입니다. 두 단계를 반복합니다. Scan의 각 점에서 가장 가까운 기준 점을 찾아 correspondence (대응 쌍)를 만들고, 모든 쌍의 거리를 줄이는 작은 강체 운동을 구합니다. LiDAR odometry는 scan이 들어올 때마다 이전 scan들로 만든 지도에 이 과정을 수행하고(scan-to-map), 구한 운동을 이어 붙여 trajectory를 만듭니다. Loop closure (루프 폐합)가 없으므로 오차가 쌓여 **drift**가 됩니다.
- **Point-to-point와 point-to-plane.** Point-to-point residual (잔차)은 scan 점과 지도 점 사이의 3D 벡터 전체입니다. Point-to-plane residual은 표면의 법선 방향 거리만 재므로, 점이 표면을 따라 미끄러지는 것은 자유입니다. 벽이나 바닥에서는 plane residual이 더 정확합니다. 덤불처럼 의미 있는 법선이 없는 곳에서는 point residual밖에 쓸 수 없습니다.
- **Degeneracy (퇴화).** 긴 복도에서는 벽, 바닥, 천장의 법선이 모두 복도 방향과 수직입니다. 그러면 plane residual은 복도 **방향**의 움직임에 대해 아무 정보도 주지 않고, 최적화는 scan을 앞뒤로 마음대로 밀 수 있습니다. 벽에 point residual을 쓰면 반대 문제가 생깁니다. 각 점을 저장된 가장 가까운 점으로 끌어당겨서 실제로 미끄러진 움직임까지 막습니다. GenZ-ICP는 장면이 얼마나 평면적인지에 따라 두 residual을 섞으면 어느 한쪽만 쓸 때보다 이런 장면을 잘 처리한다는 것을 보였습니다.
- **Occupancy grid와 log-odds.** 공간을 정육면체(voxel)로 나누고, voxel마다 점유되어 있을 확률을 저장합니다. LiDAR beam 하나는 두 종류의 증거를 줍니다. Beam이 끝난 voxel은 **hit**이고(점유 가능성이 올라감), beam이 도중에 지나간 voxel은 모두 **miss**입니다(비어 있을 가능성이 올라감). Beam을 따라가며 그 voxel들을 찾는 작업이 **raycasting**입니다. 확률은 log-odds, 즉 log(p / (1 − p))로 저장합니다. 그러면 관측 하나를 반영하는 일이 덧셈 한 번으로 끝납니다.
- **LiDAR semantic segmentation (의미 분할).** Neural network가 LiDAR 점마다 road, building, car, pole 같은 class label을 붙입니다. 논문은 기존 network인 LSK3DNet을 쓰며, 이 network는 19개 class의 SemanticKITTI test set에서 mIoU 75.6%를 기록합니다. SOCC-ICP에서 label은 있어도 되고 없어도 되는 입력입니다.

## 문제

요즘 LiDAR odometry는 정확합니다. 다만 localization에 쓰는 지도가 registration만을 위해 만들어져 있습니다. 논문이 정리한 대표적인 지도 표현과 부족한 점은 다음과 같습니다.

| Odometry에 쓰는 지도 | 예 | 부족한 점 |
|---|---|---|
| Voxel hash에 담은 downsampling된 점 | KISS-ICP, GenZ-ICP | Free space라는 개념이 없습니다. 움직이는 차가 남긴 점의 흔적이 지도에 그대로 남습니다. Planning에는 grid가 따로 필요합니다. |
| Surfel, feature, voxel별 Gaussian | SuMa, LOAM, NDT-LOAM, VoxelMap | 마찬가지로 표면만 표현합니다. 논문은 NDT 계열이 Gaussian voxel은 있지만 확률적 occupancy가 없어서 free space를 명시적으로 표현하지 못한다고 지적합니다. |
| 위 방식에 class 기반 필터링 추가 | SuMa++, SA-LOAM, SAGE-ICP | "동적" class의 점을 label만 보고 억제합니다. 그런데 주차된 차와 움직이는 차는 label이 같습니다. 필터는 움직이는 차를 남기거나, 멀쩡한 정적 구조를 버리게 됩니다. 논문은 class 단위 필터링이 정확도를 떨어뜨릴 수 있다는 관찰을 SuMa++에서 인용합니다. |
| Occupancy grid | 2D 기법들, 미리 만든 3D grid에서의 localization, pose 추정 뒤에 grid를 만드는 KISS-SLAM | 3D에서 grid는 odometry의 출력물이거나 고정된 사전 지도였습니다. Online odometry가 registration 대상으로 삼는 지도는 아니었습니다. |

논문의 Figure 2가 잔상 문제를 보여 줍니다. 차 한 대가 4.5초에 걸쳐 센서 앞을 지나갑니다.

![Figure 2, 왼쪽 두 열. 행은 위에서부터 t = 0.5, 2.0, 3.5, 5.0 s입니다. 왼쪽: 입력 scan이고 움직이는 차를 빨간 원으로 표시했습니다. 오른쪽: 같은 시각의 KISS-ICP local map입니다. 행이 내려갈수록 길어지는 옅은 파란 줄을 보세요. 차가 지나온 모든 위치가 지도에 남아 있습니다. (논문 그림)](fig3.jpg)

위 그림 오른쪽 열에서 도로를 가로지르는 줄이 과거 위치들에 남은 차입니다. 다음 scan이 이 낡은 점들에 맞춰질 수 있습니다. 논문은 이런 흔적이 "odometry 정확도를 떨어뜨릴 수 있다"고 말합니다.

## 핵심 아이디어

두 가지 일에 자료구조 하나를 씁니다. 지도는 3D occupancy grid이고, 각 voxel은 "점유됨/아님"보다 조금 더 많은 것을 저장합니다. ICP의 대상이 될 만큼의 기하 정보와, 그 voxel을 얼마나 믿을지 판단할 만큼의 semantic 정보입니다.

이 선택에서 세 가지가 따라옵니다.

1. **Voxel 통계량이 residual 종류를 정합니다.** Voxel에 들어온 점들의 공분산을 보면 그 안의 표면이 평평한지 알 수 있습니다. 평평한 voxel에는 point-to-plane residual을, 나머지에는 point-to-point를 쓰고, 두 그룹을 correspondence 수의 비율로 섞습니다(GenZ-ICP의 방식).
2. **Free space가 지도를 청소합니다.** Beam은 지나간 voxel의 점유 확률을 낮춥니다. 1초 전에 차가 있던 voxel을 이제는 뒤쪽 도로까지 닿는 beam들이 통과하므로, 점유 확률이 떨어져 ICP 대상에서 빠집니다. Class 규칙이 필요 없고, 주차된 차는 주차되어 있는 동안 지도에 그대로 남습니다.
3. **Semantic은 선택적인 미세 조정입니다.** Label이 있으면 class별로 점을 얼마나 촘촘히 남길지, miss가 들어올 때 얼마나 빨리 흐려질지, 점과 voxel의 label이 다를 때 그 correspondence를 얼마나 반영할지를 조절합니다. Label이 없어도 전체가 그대로 동작합니다.

**비유.** 주차장 안내원이 주차 칸마다 네모 하나씩 그려진 종이 배치도를 들고 있다고 해 봅시다. 네모마다 그 칸이 차 있다고 얼마나 확신하는지, 무엇이 있는지, 그리고 처음 무언가를 본 지점에 찍은 핀 하나를 적어 둡니다. 칸 너머 뒤쪽 벽까지 훤히 보이면 그 칸이 차 있다는 확신을 낮춥니다. 자기가 어디 서 있는지 알아낼 때는 확신이 높은 네모의 핀과 지금 보이는 것을 맞춰 봅니다. 이때 길고 평평한 것(벽)으로는 옆 방향 거리를, 모양이 특이한 것(기둥, 카트)으로는 통로 방향의 위치를 판단합니다. 길을 찾으려고 수첩을 하나 더 들고 다닐 필요가 없습니다.

| | 일반적인 ICP odometry | SOCC-ICP |
|---|---|---|
| 지도 | Voxel hash에 담은 점, registration 전용 | 통계량을 담은 3D occupancy grid, planning에도 사용 가능 |
| 움직이는 물체 | 잔상으로 남거나 class label로 제거 | Beam이 그 voxel을 통과하면 지워짐 |
| Residual 종류 | 한 종류, 또는 지도 점들로 평면성을 계산 | Voxel에 저장된 공분산으로 voxel마다 선택 |
| Correspondence 가중치 | Robust kernel | Robust kernel × 점유 확률 × semantic 일치 |
| Semantic | 필수이거나 아예 쓰지 않음 | 선택 사항 |

## 작동 방식

```flow
1. Scan에 label 붙이고 deskew | 선택적으로 network가 점마다 label을 붙이고, 등속 가정으로 scan의 움직임 왜곡을 폅니다.
2. Class별 downsampling | Class마다 다른 voxel 크기로 downsampling해서 pole과 지면은 촘촘히 남기고 사람은 뺍니다.
3. Correspondence 찾기 | 각 점을 점유된 voxel의 anchor 점 중 가장 가까운 것과 짝짓고, 적응형 거리 기준 안에 든 쌍만 남깁니다.
4. Residual 선택 | 평평한 voxel(τ < 0.1)은 point-to-plane, 나머지는 point-to-point를 쓰고 두 그룹을 개수 비율로 섞습니다.
5. 가중치를 주고 풀기 | 쌍마다 robust kernel × 점유 확률 × semantic 일치로 가중치를 주고, 3–5단계를 수렴할 때까지 반복합니다.
6. Grid 갱신 | Label이 붙은 전체 scan을 새 pose로 넣습니다. Hit은 점유 확률을 올리고 ray는 낮추며, 통계량과 class 분포를 갱신합니다.
```

![Figure 1, 위쪽 절반. 왼쪽: label이 붙은 LiDAR scan 하나(색이 class). 오른쪽: scan을 정렬할 대상인 semantic occupancy grid로, 0.5 m 크기의 색 정육면체로 그렸습니다. Grid 위의 원 세 개는 다음 그림에서 확대해 보여 주는 voxel입니다. (논문 그림)](fig1.jpg)

단계를 보기 전에 지도에 무엇이 들어 있는지부터 봅니다. 모든 단계가 이 지도를 읽거나 씁니다.

**Voxel 하나가 저장하는 것.** Grid는 저자들이 공개한 라이브러리 Radix가 관리합니다. Radix는 Bonxai 위에 만들었고, Bonxai는 데이터가 있는 영역만 저장하면서 거의 상수 시간에 접근할 수 있는 sparse voxel grid입니다. 논문은 grid가 "rolling" 방식이라고 하지만 범위는 밝히지 않습니다. Voxel i는 일곱 가지를 저장합니다.

```
V_i = ( μ_i, Σ_i, q_i⁽¹⁾, n_i, p_occ_i, p_i, c_i )
```

| 기호 | 내용 | 쓰임 |
|---|---|---|
| μ_i | 지금까지 voxel에 들어온 모든 점의 평균 | 기하 요약 |
| Σ_i | 그 점들의 3×3 공분산 | 평면성 판정과 표면 법선 |
| q_i⁽¹⁾ | Voxel에 **처음** 들어온 점. 바꾸지 않습니다 | ICP의 대상("anchor") |
| n_i | 누적된 점의 수 | 평면성 판정에는 5개 이상이 필요합니다 |
| p_occ_i | 점유 확률, 0에서 1 | ICP 대상이 될 voxel 선택과 가중치 |
| p_i | K + 1개 class 각각의 확률, 합은 1 | Semantic 가중치 |
| c_i | 확률이 가장 높은 class | Label 일치 판정 |

Class 0은 "label 없음"입니다. Segmentation network를 쓰지 않으면 모든 점이 class 0이 되고, 방법 전체가 순수하게 기하 정보만 쓰는 방식이 됩니다.

### 1단계: Scan에 label 붙이고 deskew

원본 scan Q를 segmentation network에 넣어 label이 붙은 scan S를 얻습니다. S는 3D 점과 class의 쌍 (q_j, c_j)로 이루어집니다.

회전식 LiDAR는 한 바퀴 도는 데 0.1초쯤 걸리고 그동안 차가 움직이므로 scan이 조금 번집니다. KISS-ICP와 마찬가지로 **constant-velocity model** (등속 모델)을 씁니다. 센서가 직전 두 scan 사이에 움직인 대로 계속 움직인다고 가정하는 것입니다. 이 예측은 두 가지 일을 합니다. 점마다 timestamp를 써서 모든 점을 같은 한 시각의 위치로 옮기고(deskew), ICP의 초기 pose가 됩니다.

### 2단계: Class별 downsampling

ICP에 모든 점이 필요하지는 않습니다. Voxel downsampling은 scan 위에 임시 격자를 씌우고 칸마다 점 하나만 남깁니다. SOCC-ICP는 class c마다 칸 크기를 달리해서 따로 수행합니다.

```
v_c = α_c · v_adapt
```

v_adapt는 KISS-ICP에서 가져온 적응형 voxel 크기이고(정하는 방법은 이 논문에 다시 나오지 않습니다), α_c는 class별 계수입니다. α_c가 작으면 칸이 작아지고 그 class의 점이 더 많이 남습니다.

| Class 그룹 | α_c | 효과 |
|---|---|---|
| person, bicyclist, motorcyclist | 0.0 | 전부 제거합니다. "안정적인 기하 구속을 주는 일이 드물다"는 이유입니다 |
| pole, traffic-sign | 0.75 | 더 촘촘히 남깁니다. 작지만 구별이 잘 되는 구조물입니다 |
| road, parking, sidewalk, terrain | 0.8 | 더 촘촘히 남깁니다. 지면에서 돌아오는 점은 수직 구조물에 비해 드뭅니다 |
| 그 밖의 class | 1.0 | 기본값 |

숫자로 감을 잡아 보면, 칸 한 변을 기본의 0.75배로 줄이면 같은 부피 안의 칸 수는 최대 1 / 0.75³ ≈ 2.4배, 표면 위의 칸 수는 최대 1 / 0.75² ≈ 1.8배가 됩니다(우리가 계산한 값입니다). Pole의 발언권이 대략 두 배가 되는 셈입니다.

기존 연구와 다른 점이 두 가지 있습니다. 차는 여기서 **제거하지 않습니다**. 움직이는 차는 뒤에서 free space가 처리합니다. 그리고 칸마다 원래 점 하나를 고르는 대신 점들의 **평균**을 남깁니다. 저자들은 이 방식이 점 하나를 남기는 KISS-ICP 방식보다 낫다고 보고합니다. Class별 결과를 합친 것이 downsampling된 scan S\*입니다.

### 3단계: Correspondence 찾기

p_occ ≥ 0.5인 voxel만 후보입니다. S\*의 각 점에 대해 nearest-neighbour 탐색으로 후보 voxel들의 **anchor** q⁽¹⁾ 중 가장 가까운 것을 찾습니다. 거리가 적응형 기준보다 작은 쌍만 남깁니다. 이 기준은 KISS-ICP에서 가져온 것으로, 최근 움직임을 예측하기 어려웠으면 커지고 매끄러웠으면 작아집니다.

왜 voxel 중심이나 누적 평균이 아니라 처음 들어온 점에 맞출까요? 0.5 m 정육면체의 중심은 그 안에서 표면이 실제로 어디 있는지와 아무 상관이 없습니다. 누적 평균은 표면 위에 있지만 새 점이 들어올 때마다 움직이므로, ICP가 겨냥하는 대상이 계속 바뀝니다. 처음 들어온 점은 실제 측정값이고 움직이지 않습니다. 논문은 이를 "안정적인 기하 뼈대"라고 부르고, ablation이 이를 뒷받침합니다. KITTI에서 오차는 첫 점을 쓰면 0.491%, 누적 평균을 쓰면 0.508%, voxel 중심을 쓰면 0.985%입니다.

### 4단계: Residual 선택

짝지어진 voxel에 점이 5개 이상 있으면 공분산 Σ의 고유값 세 개 λ1 > λ2 > λ3를 계산합니다. Voxel 안 점 구름의 세 주축 방향 분산입니다. 논문은 여기서 **surface variation**을 씁니다.

```
τ = λ3 / (λ1 + λ2 + λ3)
```

전체 퍼짐 가운데 가장 얇은 방향이 차지하는 비율입니다. 완전한 평면은 두께가 없으므로 τ = 0입니다. 둥근 덩어리는 모든 방향으로 똑같이 퍼지므로 τ = 1/3이고, 이 값이 최댓값입니다. τ < τ_planar = 0.1이면 그 voxel을 평면으로 봅니다.

간단히 계산해 봅니다(이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다). 0.5 m voxel을 꽉 채운 벽 조각은 평면 안의 두 방향으로 분산이 각각 약 0.5² / 12 ≈ 0.021 m²입니다. 거리 노이즈가 2 cm라면 벽에 수직인 방향의 분산은 0.0004 m²입니다. 그러면 τ = 0.0004 / (0.021 + 0.021 + 0.0004) ≈ 0.01로, 분명한 평면입니다. 분산이 0.020, 0.015, 0.010인 덤불은 τ = 0.010 / 0.045 ≈ 0.22로, 평면이 아닙니다.

![Figure 1, 아래쪽 절반: 실제 0.5 m voxel 세 개. 점은 voxel 안의 label이 붙은 점들, 빨간 점은 평균, 분홍 타원체는 공분산, 빨간 화살표는 고유벡터입니다. 왼쪽: 흩어진 초록 점들, τ = 0.216 > 0.1로 평면이 아닙니다. 가운데: 수직으로 선 노란 점의 얇은 판, τ = 0.037로 평면입니다. 오른쪽: 거의 수평인 보라색과 자홍색 점의 판, τ = 0.023으로 평면입니다. (논문 그림)](fig2.jpg)

위의 Figure 1 아래쪽 절반은 실제 지도의 voxel 세 개에 이 판정을 적용한 모습입니다. 왼쪽 voxel은 점들이 흩어져 있고 타원체가 거의 둥글며, τ = 0.216으로 판정을 통과하지 못합니다. 가운데와 오른쪽 voxel은 얇은 판 모양이고(하나는 수직, 하나는 거의 수평) τ = 0.037과 0.023으로 통과합니다. 색은 흔히 쓰는 SemanticKITTI 색상표를 따르는 것으로 보이며, 우리는 각각 vegetation, building, road 또는 sidewalk로 읽었습니다. 논문에 범례는 없습니다.

Residual은 판정 결과에 따라 달라집니다. 논문은 식을 직접 쓰지 않고 GenZ-ICP를 참조하라고 합니다. 표준적인 형태는 다음과 같습니다.

```
평면 voxel:        e_pl = n · (T s − q⁽¹⁾)       숫자 하나
평면이 아닌 voxel:  e_po = T s − q⁽¹⁾             3D 벡터
```

s는 scan 점, T는 추정하려는 pose, q⁽¹⁾은 anchor, n은 voxel의 단위 법선입니다. 법선은 Σ의 가장 작은 고유값 λ3에 해당하는 고유벡터입니다. Plane residual의 뜻은 "점이 anchor를 지나고 법선이 n인 평면 위에 있어야 한다. 평면 위 어디인지는 상관없다"입니다. Point residual의 뜻은 "점이 anchor 위치에 있어야 한다"입니다. 점이 5개 미만인 voxel을 어떻게 처리하는지는 논문에 없습니다. 우리는 평면이 아닌 것으로 처리한다고 읽었습니다.

Σ를 저장해 둔 보람이 여기서 나옵니다. 0.5 m voxel마다 anchor가 하나뿐이라는 것은 point-to-point 매칭의 대상으로는 아주 듬성듬성합니다. 하지만 평평한 voxel에서 anchor는 평면의 위치(offset)만 정하면 되고, 법선은 그 voxel이 지금까지 본 모든 점에서 나옵니다.

두 그룹은 cost 하나로 섞입니다.

```
J(ΔT) = α · Σ_평면 ‖e_pl‖²  +  (1 − α) · Σ_비평면 ‖e_po‖²
α = N_pl / (N_pl + N_po)
```

N_pl과 N_po는 평면 쌍과 비평면 쌍의 개수이고, ΔT는 이번 ICP iteration의 pose 증분입니다. 평면 쌍이 900개, 비평면 쌍이 100개라면 α = 0.9이므로 plane 항에는 0.9, point 항에는 0.1이 곱해집니다. 숲에서는 대부분이 비평면 쌍이라 α가 작고, point-to-point ICP처럼 동작합니다. 건물 벽과 도로가 있는 거리에서는 α가 크고 point-to-plane ICP처럼 동작합니다. 그 사이에서는 매끄럽게 바뀌며, 따로 조정할 스위치가 없습니다.

표기에 주의할 점이 있습니다. 논문은 α라는 글자를 세 군데에 서로 다른 뜻으로 씁니다. 여기의 혼합 가중치, 2단계의 class 계수 α_c, 6단계의 class 분포 평활 계수입니다. 서로 관계가 없습니다.

### 5단계: 가중치를 주고 풀기

쌍마다 0에서 1 사이의 가중치를 주고, 이 가중치는 세 요소의 곱입니다.

```
w = w_gm · w_occ · w_sem
```

**w_gm, robust kernel.** KISS-ICP와 같은 Geman–McClure kernel입니다. Residual이 작은 쌍은 가중치가 1 근처에 머뭅니다. Residual이 큰 쌍은 잘못 짝지어졌을 가능성이 높으므로 0 쪽으로 밀립니다. 논문은 kernel의 식과 scale을 적지 않고 둘 다 KISS-ICP를 참조하라고 합니다.

**w_occ, 점유 확률 가중치.**

```
w_occ = (p_occ)^γ        γ = 1.5
```

여러 번 hit되고 beam이 통과한 적이 거의 없는 voxel은 p_occ가 1에 가깝고 가중치를 온전히 받습니다. 겨우 점유로 분류되는 voxel은 덜 받습니다. γ = 1.5일 때 p_occ = 0.9이면 0.85, p_occ = 0.55(정확히 한 번 hit된 voxel, 6단계 참조)이면 0.41, 후보로 인정되는 가장 낮은 값인 p_occ = 0.5이면 0.35입니다. 즉 갓 생긴 voxel이 끌어당기는 힘은 자리 잡은 voxel의 절반쯤입니다.

**w_sem, semantic 가중치.** 먼저 일치 여부를 봅니다. Scan 점의 label c와 voxel의 label c_i가 같거나 둘 중 하나가 "label 없음"이면 일치입니다. 그다음 식은 다음과 같습니다.

```
w_sem = w_lower + match · (1 − w_lower) · p_i        w_lower = 0.25
```

match는 1 또는 0이고, 여기서 p_i는 voxel에서 가장 가능성이 높은 class의 확률입니다. 세 경우를 보면 이렇습니다.

| 경우 | w_sem |
|---|---|
| Label 일치, voxel이 자기 class를 90% 확신 | 0.25 + 0.75 × 0.9 = 0.925 |
| Label 일치, voxel의 확신이 60%뿐 | 0.25 + 0.75 × 0.6 = 0.70 |
| Label 불일치 | 0.25 |

Label이 달라도 그 쌍을 버리지는 않고 4분의 1로 줄이기만 합니다. 논문은 w_lower를 "label이 일치하지 않을 때의 고정 가중치"라고만 설명합니다. 우리가 읽은 이유는 이렇습니다. Segmentation network는 꽤 자주 틀리기 때문에, 불일치를 무조건 버리면 멀쩡한 기하 정보까지 잃습니다. Segmentation network가 없으면 모든 label이 0이고 모든 쌍이 일치합니다. 이때 class 분포는 전부 class 0에 몰려 있을 것이므로 w_sem = 1이 된다고 우리는 읽었습니다.

ICP iteration 한 번의 최종 cost는 4단계의 혼합식에서 합 안에 가중치를 넣은 것입니다.

```
J(ΔT) = α · Σ_평면 w_i ‖e_pl,i‖²  +  (1 − α) · Σ_비평면 w_i ‖e_po,i‖²
```

J를 최소화하면 증분 ΔT가 나옵니다. 이를 적용하고 correspondence를 다시 찾으며, 수렴할 때까지 반복합니다.

### 6단계: Grid 갱신

Pose가 정해지면 label이 붙은 **전체** scan(downsampling한 것이 아닙니다)을 지도 좌표계로 변환해서 넣습니다. 세 가지가 갱신됩니다.

**기하 정보.** 새 점들로 μ_i, Σ_i, n_i를 점진적으로 갱신합니다. 새로 생긴 voxel이면 첫 점이 anchor q⁽¹⁾이 됩니다.

**점유 확률.** OctoMap의 log-odds 규칙을 씁니다. L = log(p_occ / (1 − p_occ))라고 쓰겠습니다. Voxel은 p_occ = 0.5, 즉 L = 0에서 출발합니다.

```
hit:   L ← L + ℓ(p_hit)        ℓ(p) = log(p / (1 − p))
miss:  L ← L + ℓ(p_miss)       p_miss < 0.5이므로 음수
```

Hit은 scan의 점이 그 voxel 안에 떨어졌다는 뜻입니다. Miss는 센서에서 더 먼 점으로 가는 ray가 그 voxel을 통과했다는 뜻입니다. 설정값은 기본 p_hit = 0.55, p_miss = 0.49입니다. Semantic을 쓰면 정적 class(building 등)에는 p_miss = 0.498을, 움직일 수 있는 class(car 등)에는 0.475를 씁니다.

자연로그 기준으로 이 숫자들이 뜻하는 바는 다음과 같습니다(우리가 계산한 값입니다).

| 사건 | L의 변화 | Hit 한 번을 되돌리는 데 필요한 miss 수 |
|---|---|---|
| Hit, p_hit = 0.55 | +0.20 | |
| Miss, 기본 0.49 | −0.040 | 약 5 |
| Miss, 움직일 수 있는 class 0.475 | −0.10 | 약 2 |
| Miss, 정적 class 0.498 | −0.008 | 약 25 |

Hit은 강한 증거이고 miss 한 번은 약한 증거입니다. 덕분에 얇은 구조물이나 비스듬히 보이는 표면이, voxel 모서리를 스치는 ray 때문에 지워지는 일을 막을 수 있습니다. Car로 label된 voxel은 label이 없는 voxel보다 두 배 넘게 빨리 흐려지고, building voxel은 지우기가 다섯 배 어렵습니다. 여기서 semantic이 동적 물체 처리에 기여하는 방식이 바로 이것입니다. 차를 지우는 것이 아니라, 내용물이 움직일 수 있는 곳에서는 "비었다"는 증거를 더 빨리 믿습니다. Voxel을 scan마다 한 번 갱신하는지 ray마다 한 번 갱신하는지는 논문에 없습니다.

**Semantic.** Voxel i에 새로 들어온 점 N_i개에서 class별 비율 p̂_i,k를 셉니다. 그리고 exponential moving average (EMA, 지수 이동 평균)로 기존 분포와 섞습니다.

```
p′_i,k = α · p_i,k + (1 − α) · p̂_i,k        α = 0.8
```

Scan 한 번이 20%를 차지하고 과거가 80%를 유지합니다. 예를 들어 어떤 voxel이 100% "vegetation"이었는데 이제부터 새 점이 전부 "fence"라고 합시다. Fence의 비율은 0.20, 0.36, 0.49, 0.59로 올라가므로 네 번째 scan에서 label c_i가 바뀝니다. 저자들이 Bayesian 누적 대신 EMA를 고른 이유는 기억하는 길이가 제한되기 때문입니다. 개수를 그대로 누적하면 500 scan 동안 vegetation이었던 voxel은 label이 바뀌는 데 아주 오래 걸립니다. "엄밀하게 Bayesian 최적은 아니다"라는 점은 저자들도 인정합니다.

이 단계를 마친 grid는 다음 scan의 registration 대상이면서 planner가 읽을 지도입니다.

**설정값.** Voxel 크기 0.5 m, τ_planar = 0.1, γ = 1.5, w_lower = 0.25, EMA α = 0.8, p_hit = 0.55입니다. 주행 환경에 맞춰 고르고 "KITTI에서 확인"한 값입니다. Semantic 없이 돌린 실험에는 예외가 둘 있습니다. MulRan에서는 p_miss = 0.475를 쓰고, 복도 sequence에서는 voxel 크기 0.2 m와 p_miss = 0.485를 씁니다. 시스템은 ROS 2 Humble에서 돌아가며, Radix는 별도 node이고 registration은 Python으로 작성되어 있습니다.

## 예시로 따라가기

**1부. 차가 지나가는 voxel 하나.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 갱신 규칙과 확률값은 논문의 것입니다. Scan마다 한 번 갱신하고 LiDAR가 10 Hz라고 가정합니다. 차 한 대가 주차장 통로를 가로질러 가고, voxel A 안에는 scan 1 때만 있습니다. Voxel B는 뒤쪽 벽에 있고 매 scan마다 hit됩니다.

| Scan | Voxel A (car로 label됨, miss = −0.10) | Voxel B (벽, hit = +0.20) |
|---|---|---|
| 1 | Hit: L = 0.20, p_occ = 0.55, w_occ = 0.41 | L = 0.20, p_occ = 0.55 |
| 2 | 벽으로 가는 ray가 통과: L = 0.10, p_occ = 0.525 | L = 0.40, p_occ = 0.60 |
| 3 | Miss: L ≈ 0.00, p_occ ≈ 0.50, 아직 간신히 ICP 대상 | L = 0.60, p_occ = 0.65 |
| 4 | Miss: L = −0.10, p_occ = 0.475. 이제 ICP 대상이 아님 | L = 0.80, p_occ = 0.69 |
| 10 | 비어 있음 | L = 2.0, p_occ = 0.88, w_occ = 0.83 |

차의 흔적은 차가 떠난 지 0.3초 만에 지도에서 빠지고, 지도에 남아 있던 동안에도 가중치는 자리 잡은 벽 voxel의 절반이었습니다. Label이 없으면 miss가 −0.04이므로 같은 voxel이 빠지는 데 scan 6번(0.6초)이 걸립니다. 이번에는 차가 voxel A에 주차했다고 해 봅시다. 매 scan마다 hit되므로 점유 확률이 벽과 똑같이 올라가고, 떠나는 날까지 훌륭한 landmark 역할을 합니다.

**2부. 두 쌍의 가중치.** 역시 지어낸 숫자입니다. "building"으로 label된 scan 점이 벽 voxel B와 짝지어졌습니다. B의 최상위 class는 확률 0.9의 "building"이고 residual은 작습니다(w_gm = 0.95). "vegetation"으로 label된 두 번째 점은 갓 생긴 차 voxel A와 짝지어졌습니다.

| | 벽과의 쌍 | 낡은 차 흔적과의 쌍 |
|---|---|---|
| Residual 종류 | τ가 작으므로 point-to-plane | Point-to-point |
| w_gm | 0.95 | 0.95 |
| w_occ | 0.88^1.5 = 0.83 | 0.55^1.5 = 0.41 |
| w_sem | 0.25 + 0.75 × 0.9 = 0.925 | 0.25 (label 불일치) |
| **w** | **0.73** | **0.10** |

두 번째 쌍의 영향력은 7분의 1입니다. Robust kernel이 이상을 알아채기도 전에 이미 그만큼 줄어 있습니다.

**3부. Figure 2의 실제 사례.** 논문은 앞의 그림과 같은 장면을 SOCC-ICP 자신의 지도에서 free-space update가 있을 때와 없을 때로 나눠 보여 줍니다. 아래 표는 그림에 보이는 내용을 우리가 풀어 쓴 것입니다.

![Figure 2, 오른쪽 두 열. 행은 마찬가지로 t = 0.5, 2.0, 3.5, 5.0 s입니다. 왼쪽: free-space update를 끈 SOCC-ICP. 차가 지나가면서 자홍색 도로 위에 파란(car) voxel의 줄이 길어집니다. 오른쪽: 전체 방법. 모든 행에서 도로가 깨끗하고, 따로 떨어진 파란 덩어리(움직이지 않는 차)는 그대로 남아 있습니다. (논문 그림)](fig4.jpg)

| 시각 | Free-space update 없음 | Free-space update 있음 |
|---|---|---|
| 0.5 s | 차가 막 장면에 들어왔습니다. 지도에는 따로 떨어진 파란(car) 덩어리 몇 개만 보입니다 | 같음 |
| 2.0 s | 지나온 구간의 앞쪽 절반에 "car" voxel의 파란 막대가 놓입니다 | 막대 없음 |
| 3.5 s | 막대가 도로를 가로지르고 왼쪽 아래에 두 번째 조각이 나타납니다 | 막대 없음 |
| 5.0 s | 차가 지나간 경로 전체가 voxel 벽으로 지도에 굳어 있습니다 | 도로가 비어 있고, 따로 떨어진 차 덩어리는 그대로입니다 |

KITTI benchmark 전체에서 free-space update를 끄면 평균 translational error가 0.491%에서 0.501%로 올라갑니다. Drift 수치에 미치는 영향은 작습니다. 지도에 미치는 영향은 작지 않습니다. Planner는 굳어 버린 막대를 막힌 도로로 읽을 것입니다(우리의 해석입니다).

## 결과

**실험 구성.** 데이터는 네 묶음입니다. KITTI odometry(주행 sequence 11개), MulRan(다른 LiDAR로 한국에서 주행. Sequence마다 세 번 기록한 것을 평균), Newer College(캠퍼스에서 손에 들고 찍은 LiDAR), 그리고 GenZ-ICP가 degeneracy 시험에 쓴 복도 sequence 3개입니다. Semantic label은 KITTI에서만 씁니다. 논문의 표는 MULLS, CT-ICP, SuMa, SuMa++를 SLAM 시스템(loop closure 포함)으로 표시하고, KISS-ICP, GenZ-ICP, LOAM, SA-LOAM, SAGE-ICP를 odometry로 싣습니다. SOCC-ICP는 KISS-ICP, GenZ-ICP처럼 loop closure 없이 scan registration만 합니다. Baseline 수치는 대부분 원 논문에서 가져왔고, KITTI의 KISS-ICP만 저자들이 다시 돌렸습니다.

**Metric.** RTE (relative translational error, %)는 KITTI의 drift 척도입니다. 100–800 m 길이의 부분 구간에서 위치 오차를 구간 길이로 나눈 값입니다. 0.5%는 100 m마다 0.5 m씩 벗어난다는 뜻입니다. RRE는 회전에 대한 같은 값으로, 단위는 100 m당 도(°)입니다. 복도 실험에서는 APE (absolute pose error, 전체 주행에서 추정 위치가 ground truth에서 얼마나 떨어져 있는가)와 RPE (relative pose error, 가까운 pose 사이 움직임의 오차)를 translation 성분만 미터 단위로 보고합니다.

**KITTI, 11개 sequence 평균.** 별표(\*)는 semantic label을 쓰는 방법입니다.

| 방법 | SLAM으로 표시 | 평균 RTE % | 평균 RRE °/100 m |
|---|---|---|---|
| MULLS | 예 | 0.52 | 0.13 |
| CT-ICP | 예 | 0.53 | 없음 |
| SuMa | 예 | 0.83 | 0.36 |
| SuMa++ \* | 예 | 0.70 | 0.29 |
| LOAM | 아니오 | 0.84 | 없음 |
| SA-LOAM \* | 아니오 | 0.76 | 0.31 |
| KISS-ICP | 아니오 | 0.50 | 0.15 |
| GenZ-ICP | 아니오 | 0.51 | 없음 |
| SAGE-ICP \* | 아니오 | 0.49 | 0.15 |
| SOCC-ICP, semantic 없음 | 아니오 | 0.51 | 0.15 |
| **SOCC-ICP \*** | 아니오 | **0.49** | **0.14** |

**KITTI sequence별, 기하 정보만 쓰는 방법** (RTE % / RRE. GenZ-ICP는 RTE만 보고).

| Sequence | KISS-ICP | GenZ-ICP | SOCC-ICP, semantic 없음 |
|---|---|---|---|
| 00 urban | 0.51 / 0.19 | 0.56 | 0.51 / 0.20 |
| 01 highway | 0.72 / 0.11 | 0.80 | 0.86 / 0.12 |
| 02 urban | 0.52 / 0.15 | 0.50 | 0.55 / 0.16 |
| 03 country | 0.66 / 0.16 | 0.68 | 0.56 / 0.21 |
| 04 country | 0.35 / 0.14 | 0.40 | 0.39 / 0.10 |
| 05 country | 0.30 / 0.14 | 0.28 | 0.29 / 0.15 |
| 06 urban | 0.26 / 0.08 | 0.28 | 0.27 / 0.08 |
| 07 urban | 0.32 / 0.16 | 0.35 | 0.30 / 0.15 |
| 08 urban | 0.82 / 0.18 | 0.81 | 0.79 / 0.21 |
| 09 urban | 0.49 / 0.13 | 0.49 | 0.42 / 0.13 |
| 10 country | 0.54 / 0.19 | 0.50 | 0.62 / 0.19 |

**KITTI sequence별, semantic 사용** (RTE % / RRE).

| Sequence | SAGE-ICP \* | SOCC-ICP \* | SOCC-ICP에 semantic을 더했을 때 RTE 변화 |
|---|---|---|---|
| 00 | 0.51 / 0.19 | 0.50 / 0.20 | −0.01 |
| 01 | 0.67 / 0.11 | 0.71 / 0.09 | −0.15 |
| 02 | 0.51 / 0.16 | 0.51 / 0.15 | −0.04 |
| 03 | 0.64 / 0.17 | 0.65 / 0.19 | +0.09 |
| 04 | 0.33 / 0.13 | 0.37 / 0.10 | −0.02 |
| 05 | 0.29 / 0.14 | 0.26 / 0.13 | −0.03 |
| 06 | 0.26 / 0.09 | 0.27 / 0.09 | 0 |
| 07 | 0.32 / 0.15 | 0.30 / 0.16 | 0 |
| 08 | 0.81 / 0.18 | 0.80 / 0.20 | +0.01 |
| 09 | 0.47 / 0.14 | 0.45 / 0.12 | +0.03 |
| 10 | 0.55 / 0.17 | 0.56 / 0.17 | −0.06 |

마지막 열은 논문 Table I의 SOCC-ICP 두 행을 우리가 뺀 값입니다.

**MulRan** (RTE %, semantic 없음).

| 방법 | KAIST | DCC | Riverside | Sejong |
|---|---|---|---|---|
| MULLS (SLAM) | 2.94 | 2.96 | 5.42 | 5.93 |
| KISS-ICP | 2.28 | 2.34 | 2.89 | 4.69 |
| GenZ-ICP | 2.27 | 2.39 | 3.01 | 4.62 |
| **SOCC-ICP** | **2.17** | **2.11** | **2.74** | **4.25** |

**Newer College** (RTE %, semantic 없음).

| 방법 | Short experiment | Long experiment |
|---|---|---|
| MULLS (SLAM) | 0.82 | 1.23 |
| CT-ICP (SLAM) | 0.48 | 0.58 |
| KISS-ICP | 0.51 | 0.96 |
| GenZ-ICP | 0.46 | 0.94 |
| **SOCC-ICP** | **0.45** | 0.94 |

**복도** (translation 오차, 미터, semantic 없음). APE는 평균 / 최대 / RMSE, RPE는 평균 / RMSE입니다.

| Ground-Challenge Corridor1 (zigzag) | APE | RPE |
|---|---|---|
| CT-ICP | 0.44 / 1.05 / 0.54 | 0.05 / 0.06 |
| KISS-ICP | 1.70 / 4.76 / 2.17 | 0.12 / 0.15 |
| GenZ-ICP | 0.19 / 0.49 / 0.24 | 0.04 / 0.06 |
| **SOCC-ICP** | **0.08 / 0.22 / 0.09** | **0.02 / 0.04** |

| Ground-Challenge Corridor2 (straight) | APE | RPE |
|---|---|---|
| CT-ICP | 1.04 / 2.36 / 1.30 | 0.12 / 0.14 |
| KISS-ICP | 0.54 / 1.34 / 0.68 | 0.14 / 0.16 |
| GenZ-ICP | 0.18 / 0.41 / 0.20 | 0.12 / 0.14 |
| **SOCC-ICP** | **0.07 / 0.21 / 0.08** | **0.02 / 0.03** |

| SubT-MRS Long Corridor | APE | RPE |
|---|---|---|
| CT-ICP | 44.18 / 60.14 / 45.66 | 0.19 / 0.68 |
| KISS-ICP | 6.83 / 19.05 / 8.72 | 0.10 / 0.14 |
| **GenZ-ICP** | **1.69 / 4.32 / 1.99** | **0.06 / 0.09** |
| SOCC-ICP | 1.72 / 4.41 / 2.00 | 0.07 / 0.10 |

**KITTI ablation** (평균 RTE % / RRE, 모두 semantic 사용).

| 변형 | RTE / RRE |
|---|---|
| 전체 SOCC-ICP | 0.491 / 0.144 |
| Anchor = voxel 중심 | 0.985 / 0.480 |
| Anchor = 누적 평균 | 0.508 / 0.151 |
| Anchor = 평균, 평균과 공분산에 지수 감쇠 적용 | 0.494 / 0.148 |
| Free-space update 없음 | 0.501 / 0.145 |
| 점유 확률 가중치 w_occ 없음 | 0.494 / 0.144 |
| Semantic 가중치 w_sem 없음 | 0.495 / 0.142 |
| Semantic 없이 downsampling | 0.498 / 0.149 |

표를 읽는 법은 다음과 같습니다.

- **핵심 주장은 성립합니다. Grid만으로 충분합니다.** Label이 전혀 없어도 SOCC-ICP의 KITTI 평균은 0.51%로, KISS-ICP(0.50%)와 GenZ-ICP(0.51%) 사이입니다. 여기서 더 낫지는 않습니다. 같은 수준이면서 planner가 바로 쓸 지도를 함께 내놓는다는 것이 요점입니다. Sequence별로 보면 03, 07, 08, 09에서는 둘 다 이기고, 01(highway, KISS-ICP 0.72 대 0.86)과 10(country, 0.54 대 0.62)에서는 둘 다에게 집니다.
- **Semantic의 이득은 작고, 대부분 두 sequence에서 나옵니다.** 평균이 0.51%에서 0.49%로 내려갑니다. 논문 말대로 6개 sequence가 좋아지고 3개가 나빠지며 2개는 그대로입니다. 논문은 나빠진 3개를 "사소하다"고 하지만, sequence 03은 0.56에서 0.65로 올라갑니다. 가장 크게 좋아진 곳은 highway인 01(−0.15)과 10(−0.06)으로, 기하 정보만 쓴 버전이 KISS-ICP에 가장 크게 뒤졌던 두 sequence입니다.
- **MulRan이 가장 분명한 승리입니다.** 모든 sequence에서 RTE가 KISS-ICP보다 대략 5–10% 낮습니다(예: DCC 2.11 대 2.34). 다만 이 데이터셋에서는 p_miss를 0.475로 바꿨다는 점을 기억해야 합니다.
- **복도.** Ground-Challenge 복도 두 곳에서 평균 절대 오차가 GenZ-ICP의 절반 아래로 내려갑니다(0.08 대 0.19 m, 0.07 대 0.18 m). 긴 SubT-MRS 복도에서는 둘이 2% 이내로 같고(1.72 대 1.69 m), 둘 다 KISS-ICP(6.83 m)보다 네 배 좋습니다. 이 부분에서 논문은 신중합니다. SOCC-ICP가 GenZ-ICP의 적응형 residual에서 강건성을 "물려받았다"고 표현합니다.
- **큰 차이를 만드는 ablation은 하나뿐입니다.** Voxel 중심을 anchor로 쓰면 오차가 두 배(0.985%)가 됩니다. 나머지 항목은 평균을 0.003–0.017%p 움직일 뿐입니다. 구성 요소 하나하나의 기여가 작다는 점은 논문도 스스로 밝힙니다.

마지막으로 지도입니다. 논문은 KITTI sequence 07에서 SOCC-ICP가 만든 grid(추정한 pose, 예측한 label)와 ground-truth pose 및 SemanticKITTI의 ground-truth label로 만든 grid를 비교합니다.

![Figure 3, (a)와 (b). 왼쪽: KITTI 07 지역의 위성 사진. 오른쪽: 두 지도의 road voxel을 겹친 것으로, 분홍색 SOCC-ICP 위에 흰색 ground truth를 덮어 그렸습니다. 흰 도로 가장자리에 분홍색이 보이는 곳이 두 지도가 다른 곳이고, 얇은 테두리 정도입니다. (논문 그림)](fig5.jpg)

![Figure 3, (c)와 (d). 왼쪽: ground-truth pose와 label로 만든 semantic grid. 오른쪽: loop closure 없이 SOCC-ICP만으로 만든 grid. 자홍색이 도로, 노란색이 건물, 초록색이 식생입니다. 두 지도 모두 도로망이 어긋남 없이 닫힙니다. (논문 그림)](fig6.jpg)

(b)에서 분홍 테두리는 얇고, loop closure를 쓰지 않았는데도 도로가 이중으로 겹쳐 보이는 곳 없이 한 바퀴가 닫힙니다. 다만 sequence 하나를 눈으로 확인한 것이지 수치 평가는 아닙니다.

## 한계

- **실행 시간 수치가 없습니다.** Registration은 Python으로 작성되어 있고, 저자들 스스로 "proof of concept이며 효율을 최적화하지 않았다"고 말합니다. 실시간 동작은 "native 구현이면 가능하다"는 주장일 뿐 측정값이 아닙니다. Odometry 논문으로서는 가장 큰 빈자리입니다.
- **메모리 주장도 측정하지 않았습니다.** 중복된 지도를 없앤다는 것이 동기인데, KISS-ICP에 grid를 따로 둔 경우와 메모리 사용량을 비교한 표가 없습니다.
- **Semantic의 이득이 작고 한 곳에서만 시험했습니다.** Label이 있는 데이터는 KITTI뿐입니다. Segmentation network는 SemanticKITTI로 학습했는데, SemanticKITTI의 학습 split이 여기서 평가하는 KITTI sequence 00–10과 같은 sequence들입니다(08은 validation split). 그래서 label 품질이 새로운 도시에서보다 좋았을 가능성이 높습니다. 이것은 우리의 관찰이고 논문은 다루지 않습니다.
- **0.01–0.02%p 차이를, 반복 실험 없이 비교합니다.** Anchor 선택을 뺀 ablation들은 서로 0.017 이내에 있고, parameter를 확인한 바로 그 데이터셋에서 잰 값입니다. 분산은 보고하지 않습니다.
- **적응형 residual에 대한 ablation이 없습니다.** 복도에서의 주장은 point/plane 혼합에 기대고 있는데, SOCC-ICP 자체를 "point-to-point만" 또는 "point-to-plane만"으로 돌린 결과가 없습니다.
- **데이터셋마다 parameter를 바꿨습니다.** MulRan에서는 p_miss를, 복도에서는 voxel 크기와 p_miss를 바꿨습니다. 복도의 baseline 수치는 GenZ-ICP 논문에서 가져온 것이고, 거기서는 모든 방법을 sequence별로 튜닝했습니다.
- **Free-space update에는 시야가 필요합니다.** Beam이 voxel을 통과해서 그 뒤의 무언가에 맞고 돌아와야 voxel이 비워집니다. 다른 물체 뒤에 가려진 흔적이나, 뒤에 아무것도 없는 하늘 방향의 흔적은 남습니다(raycasting의 원리에서 우리가 추론한 것입니다. 논문은 성공 사례만 보여 줍니다).
- **빠진 세부 사항.** Rolling grid의 범위, 적응형 voxel 크기, kernel의 scale, 그리고 voxel이 비워졌다가 다시 점유될 때 anchor를 어떻게 하는지가 나와 있지 않습니다. 코드가 공개되어 있으니 찾아볼 수는 있습니다.
- **IMU와 loop closure가 없습니다.** 둘 다 future work로 적혀 있습니다.

## 궁금할 만한 질문

**Q. NDT와 VoxelMap도 voxel마다 Gaussian을 저장합니다. 무엇이 새로운가요?**
그 지도들은 표면만 표현합니다. 점유 확률도 free space도 없어서 떠난 물체를 지울 수 없고, planner가 그대로 쓸 수도 없습니다. 또 SOCC-ICP는 NDT처럼 Gaussian likelihood를 최대화하지 않습니다. Voxel에서 보통의 점 하나(anchor)와 보통의 법선 하나를 꺼내 표준 ICP residual을 계산합니다.

**Q. GenZ-ICP와는 무엇이 다른가요?**
Point-to-plane과 point-to-point residual을 α = N_pl / (N_pl + N_po)로 섞는 방식은 GenZ-ICP에서 가져왔고, 논문도 그렇게 밝힙니다. 다른 것은 지도입니다. GenZ-ICP는 point cloud local map을 유지합니다. SOCC-ICP는 grid의 voxel에 저장된 공분산에서 평면성을 읽고, 점유 확률과 semantic 가중치를 더하며, raycasting으로 동적 물체를 제거합니다.

**Q. Anchor는 왜 첫 점인가요? 임의로 고른 노이즈 섞인 점 아닌가요?**
노이즈가 있는 측정값 하나인 것은 맞습니다. 하지만 실제 표면 위에 있고 절대 움직이지 않으며, 평면 voxel에서는 그 노이즈가 법선 방향으로만 영향을 줍니다. 대안도 시험했습니다. Voxel 중심은 RTE 0.985%, 누적 평균은 0.508%, 첫 점은 0.491%입니다. 저자들의 설명은, 측정이 들어올 때마다 대상이 움직이면 scan registration의 일관성이 떨어진다는 것입니다.

**Q. 주차된 차는 지도에서 지워지나요?**
아닙니다. 빼는 것은 person, bicyclist, motorcyclist뿐이고, 그것도 registration에 쓰는 downsampling된 scan에서만 뺍니다. 주차된 차는 계속 hit되므로 voxel이 점유 상태로 남고 정렬에 쓰입니다. Label의 역할은, 차가 떠나서 그 자리를 beam이 통과하기 시작했을 때 더 빨리 흐려지게 하는 것뿐입니다(p_miss가 0.498이 아니라 0.475).

**Q. Segmentation network가 없으면 정확히 어떻게 되나요?**
모든 점이 class 0이 됩니다. α_c는 모두 1.0이고, 모든 voxel에 기본값 p_miss = 0.49를 쓰며, 모든 쌍이 semantic 일치로 처리됩니다. 표의 "Ours (w/o sem.)" 행이 이 경우입니다. KITTI에서 0.51%이고, MulRan, Newer College, 복도에서는 이 버전만 시험했습니다.

**Q. Label의 효과가 왜 이렇게 작은가요?**
논문은 분석하지 않습니다. 우리의 해석은 이렇습니다. Label을 흔히 쓰는 두 가지 용도를 기하 파이프라인이 이미 처리합니다. 움직이는 물체는 free space가, outlier (이상치)는 robust kernel이 걸러 냅니다. Semantic에 남는 몫은 pole과 지면을 더 잘 sampling하는 것과 class가 섞인 voxel의 가중치를 조금 낮추는 것이고, 이는 sequence 01의 highway처럼 기하 정보가 빈약한 곳에서 가장 효과가 큽니다.

**Q. 지금 내 로봇에서 돌릴 수 있나요?**
코드와 Radix 라이브러리가 공개되어 있고 ROS 2 Humble에서 돌아갑니다. Deskew를 하려면 점마다 timestamp가 있는 LiDAR가 필요하고, label은 선택 사항입니다. Registration이 Python이라 KISS-ICP보다 느릴 가능성이 높지만, 논문에 실행 시간은 없습니다.

## 실전 관점

**주차 스택에서의 위치.** Sampling 기반 주차 planner(예를 들어 TargetTree-RRT\*, T-ASE 2022와 그 후속 연구)에는 occupancy map이 필요하고, localization에는 registration 대상이 필요합니다. 이 논문은 둘이 하나의 자료구조일 수 있다고 말합니다. 가중치를 주는 방식은 AVM SLAM 연구(Sensors 2023)와도 결이 비슷합니다. 그 연구는 AVM distortion error에 대응하려고 GICP에 가중치를 주었고, 여기서는 지도가 스스로 w_occ와 w_sem을 통해 각 칸을 얼마나 믿을 수 있는지 알려 줍니다. 동적 물체 처리도 주차장과 잘 맞습니다. 주차된 차는 좋은 landmark이고 빠져나간 차는 사라져야 하는데, free-space update가 정확히 그렇게 동작합니다. 복도 실험 결과는 긴 주차장 통로와 관련이 깊습니다.

**실제 차에서 문제가 될 부분.**

- **속도.** Python registration loop에서 다른 node로 ROS 2 service를 호출하는 구조를 그대로 차량 컴퓨터에 올릴 수는 없고, 계획의 근거로 삼을 실행 시간 수치도 없습니다.
- **해상도.** 0.5 m voxel은 도로에서 drift 0.5%를 내기에는 충분하지만, 여유 공간이 수십 cm인 주차 planner가 읽을 지도로는 너무 거칩니다. 저자들은 복도에서 0.2 m를 썼습니다. 그 크기에서 메모리와 시간이 얼마나 드는지는 보고하지 않습니다.
- **Label.** Semantic 부분은 실외 주행 class로 학습한 network에 의존합니다. 주차장에는 기둥, 벽, 램프, 주차된 차가 있고, 논문의 class 표(road, sidewalk, terrain, traffic-sign)는 그대로 쓸 수 없습니다. 우선은 semantic 없이 돌리는 것이 맞습니다.
- **느리게 가거나 멈춰 선 차.** 통로에서 30초 동안 기다린 차는 확신이 높은 voxel 덩어리가 됩니다. Planning 관점에서는 맞는 동작이지만, 그 차가 마침내 떠났을 때 지우려면 miss가 많이 필요합니다. 논문은 이런 경우를 시험하지 않습니다.
- **IMU와 loop closure가 없음.** 층 사이 램프나 반복되는 기둥 열은 LiDAR 단독 scan matching이 어려움을 겪을 만한 곳인데, 이 방법에는 반복 구조를 다루는 장치가 없습니다.

**일주일 안에 해 볼 실험.** 공개된 코드를 semantic 없이, 논문의 복도 설정(voxel 0.2 m, p_miss = 0.485)으로 주차장 LiDAR 로그에 돌리고 KISS-ICP, GenZ-ICP와 나란히 비교합니다. 볼 것은 세 가지입니다. 긴 통로 방향의 drift, 지나가는 차의 흔적이 grid에 몇 scan 동안 남는지, 그리고 결과 grid를 손대지 않고 주차 planner에 넘길 수 있을 만큼 깨끗한지입니다. 논문에 없는 scan당 처리 시간도 측정합니다.

**논문 아이디어.** 이 논문은 "grid가 후속 작업에 적합하다"에서 멈추고, planner까지 연결해서 검증하지는 않습니다. 주차에 특화한 버전이라면 그 부분을 채울 수 있습니다. 주차장에서 의미 있는 class(기둥, 벽, 주차된 차, 움직이는 차)마다 p_miss를 따로 두고, 점유 확률의 확신도를 딱 자른 threshold 대신 cost로 planner에 넘기고, 지도 하나를 공유하는 구성과 지도 두 벌을 쓰는 일반적인 스택의 주차 성공률을 비교하는 것입니다. 또 하나의 빈자리는 반복 구조입니다. 여기의 가중치는 voxel이 얼마나 **믿을 만한지**를 나타낼 뿐 얼마나 **구별되는지**는 나타내지 않습니다. 똑같이 생긴 열 번째 기둥의 가중치를 낮추는 방법은 새로운 기여가 될 수 있습니다.

## 용어 정리

- **Occupancy grid**: 공간을 정육면체(voxel)로 나누고 칸마다 점유 확률을 저장한 지도. Planner의 표준 입력입니다.
- **Log-odds update**: log(p / (1 − p))를 저장해서 hit마다 일정한 값을 더하고 miss마다 일정한 값을 빼는 갱신 방식.
- **Raycasting / free-space update**: LiDAR beam을 따라가며 beam이 지나간 모든 voxel의 점유 확률을 낮추는 것.
- **Anchor (first-inserted point, q⁽¹⁾)**: Voxel에 처음 들어온 측정 점. 고정해 두고 ICP의 대상으로 씁니다.
- **Surface variation τ**: λ3 / (λ1 + λ2 + λ3). Voxel 공분산의 가장 작은 고유값을 고유값의 합으로 나눈 값으로, 평면이면 0, 둥근 덩어리면 1/3입니다.
- **Point-to-plane / point-to-point residual**: 표면 법선 방향으로만 잰 지도까지의 거리 / 지도 점까지의 3D 거리 전체.
- **Geman–McClure kernel**: residual이 클수록 가중치가 0에 가까워지는 robust kernel. 잘못된 짝이 결과를 좌우하지 못하게 합니다.
- **RTE / RRE**: translation drift(이동 거리 대비 %)와 rotation drift(100 m당 도). 100–800 m 부분 구간에서 평균합니다.
