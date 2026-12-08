> **TL;DR** SG-SLAM은 LiDAR만 쓰는 SLAM 시스템으로, 보통의 point cloud 옆에 물체(주차된 차량, pole, 나무 trunk)로 이루어진 작은 graph를 함께 유지합니다. 이 graph는 세 가지 일을 합니다. Scan 정합이 틀어졌을 때 pose를 되찾고, loop closure를 검출하고, 그 자체로 가벼운 지도가 됩니다. 점마다 semantic label이 주어지면 CPU에서 10 Hz 넘게 온라인으로 동작하고, 평균 ATE는 KITTI 1.10 m, MulRAN 4.59 m, Apollo 0.43 m입니다. 200 scan마다 연속 10 scan을 버리는 실험에서 relocalization을 쓰면 odometry 오차가 3.43%에 머물고, 같은 odometry에서 relocalization을 빼면 10.39%가 됩니다.

| 한눈에 보기 | |
|---|---|
| **과제** | Odometry가 실패해도 복구하고 semantic 지도까지 만드는 LiDAR 단독 SLAM |
| **입력 → 출력** | 점마다 semantic label이 붙은 LiDAR scan(label은 외부 segmentation network가 제공) → pose, semantic point cloud 지도, 물체 단위 graph 지도 |
| **핵심 아이디어** | Semantic 정보의 단위를 점이 아니라 물체로 잡습니다. Scan과 지도의 물체 node를 매칭해 relocalization과 loop closing을 하고 지도에 중복이 생기지 않게 하며, ICP 안에서는 label을 부드러운 가중치로만 씁니다 |
| **실험 환경** | KITTI(11개 sequence), MulRAN(9개), Apollo(5개 sequence, 6,600 scan). 시간 측정은 AMD Ryzen 3960X CPU |
| **대표 결과** | 평균 ATE가 KITTI 1.10 m(차점 1.17 m), MulRAN 4.59 m(차점 5.41 m), Apollo 0.43 m(차점 0.55 m) |
| **코드** | 공개: github.com/nubot-nudt/SG-SLAM |

## 왜 이 논문인가

LiDAR odometry(주행 거리 추정)는 새 scan을 이전 scan들로 만든 지도에 맞춰 넣는 방식으로 동작합니다. 정합이 매번 성공하는 동안에는 정확합니다. 하지만 실제 시스템은 가끔 scan 몇 개를 잃습니다. 프로세서가 바쁘거나 센서가 잠깐 멈추는 경우입니다. 그러면 다음 정합은 나쁜 초기값에서 출발해 엉뚱한 자리에 맞춰질 수 있습니다. 그 순간부터 이후의 모든 scan이 틀린 위치로 지도에 들어가는데, 별도 장치가 없는 odometry 파이프라인은 이를 알아챌 방법도 고칠 방법도 없습니다.

Semantic label("이 점은 pole, 저 점은 차")은 자연스러운 해결책처럼 보입니다. 이전의 semantic SLAM은 label을 점 단위로 썼습니다. 두 점의 label이 같을 때만 매칭을 허용하는 식입니다. 이렇게 하면 시스템이 segmentation network가 맞는지에 기대게 됩니다. 새로운 도시나 다른 LiDAR에서는 network 성능이 떨어지고 SLAM도 함께 나빠집니다.

이 논문은 semantic 정보를 더 조심스럽게 쓰는 방식을 보여 줍니다. Label을 **물체**로 묶고, 물체를 **graph**로 묶은 뒤, 거칠지만 강건한 표현이 꼭 필요한 곳에 graph를 씁니다. 초기값 없이 pose를 다시 찾는 일이 바로 그런 곳입니다. 단순한 KISS-ICP 방식의 odometry 위에 만든 오픈소스 시스템이어서 실험의 출발점으로 삼기에도 현실적입니다.

## 먼저 알아둘 것

- **ICP odometry(KISS-ICP 방식).** ICP(Iterative Closest Point)는 scan을 지도에 정합합니다. Scan의 점마다 가장 가까운 지도 점을 찾고, 그 쌍들이 가장 잘 겹치는 강체 변환을 계산해 적용한 뒤, 보정량이 아주 작아질 때까지 반복합니다. 정답 근처에서 출발해야만 정답을 찾습니다. 출발점은 보통 **constant-velocity model**(등속 모델)이 줍니다. 차량이 직전 구간과 똑같이 움직였다고 가정하는 것입니다.
- **Deskewing과 voxel map.** 회전식 LiDAR는 한 바퀴 도는 데 약 0.1초가 걸리고, 그동안 차량이 움직여 scan이 휩니다. Deskewing은 이 왜곡을 되돌립니다. 속도를 위해 공간을 작은 정육면체(voxel)로 나눠 voxel마다 점 하나만 남기도록 scan을 솎아 내고, 지도는 voxel의 hash table로 저장해 최근접 탐색을 빠르게 합니다.
- **LiDAR 점의 semantic segmentation(의미 분할).** 신경망이 점마다 car, pole, trunk, road, building 같은 class를 붙입니다. 이런 network는 한 dataset(여기서는 SemanticKITTI)으로 학습되고, 다른 센서나 다른 장소에서는 정확도가 떨어집니다.
- **Semantic graph.** 같은 class이면서 서로 가까운 점들을 하나의 **instance**(차 한 대, pole 하나)로 묶습니다. Instance마다 위치와 bounding box를 가진 **node**가 됩니다. **Edge**가 node들을 잇고, node마다 graph 안에서의 주변 관계를 요약한 벡터인 **descriptor**가 붙습니다. 점 10만 개짜리 scan이 node 수십 개짜리 graph가 됩니다.
- **매칭된 점으로 구하는 강체 정렬(SVD)과 RANSAC.** 3D 점 a₁이 b₁에, a₂가 b₂에 대응한다는 것을 알면, 한 집합을 다른 집합에 가장 잘 옮기는 회전과 이동을 singular value decomposition(SVD)으로 한 번에 계산할 수 있습니다. 초기값이 필요 없습니다. RANSAC은 여기에 잘못된 매칭에 대한 강건성을 더합니다. 작은 부분집합을 무작위로 여러 번 뽑아 각각 변환을 계산하고, 가장 많은 매칭이 동의하는 변환을 남깁니다.
- **Pose graph와 loop closure(루프 폐합).** 궤적을 pose가 node인 graph로 저장합니다. Scan이 정합될 때마다 "odometry factor"(직전 scan 이후 차량이 움직인 양)가 추가됩니다. 차량이 아는 장소로 돌아오면 "loop factor"가 현재 pose를 예전 pose에 묶고, optimizer(여기서는 gtsam 라이브러리의 iSAM2)가 쌓인 drift를 궤적 전체에 나눠 줍니다.

## 문제

논문은 기존 semantic LiDAR SLAM의 약점 세 가지를 듭니다.

| 접근 | 동작 방식 | 한계 |
|---|---|---|
| 기하 정보만 쓰는 SLAM(LOAM 계열, MULLS, CT-ICP, KISS-ICP) | Semantic 정보 없이 점이나 기하 feature를 정합합니다 | 지도가 점뿐입니다. 정합이 실패하면 복구하지 못합니다 |
| Label consistency check를 쓰는 점 단위 semantic SLAM(SuMa++) | 매칭된 두 점의 label이 다르면 그 쌍을 버립니다 | 새 환경에서 segmentation이 나빠지면 올바른 쌍도 많이 버려집니다. MulRAN에서 SuMa++는 sequence 세 개에서 실패합니다 |
| Semantic 보조 odometry(SAGE-ICP) | Semantic에 맞춰 조정되는 voxel map으로 드물지만 중요한 class를 보존합니다 | Odometry만 다룹니다. 오차가 KITTI의 0.49%에서 MulRAN의 3.69%로 커집니다 |
| SA-LOAM | LOAM에 semantic 정보를 넣고 학습 기반 graph loop detector를 붙였습니다 | Deep learning loop detector는 온라인으로 돌리기 어렵습니다. 여러 번 관측한 물체를 합치지 않아 지도에 중복이 생깁니다 |
| Semantic point cloud나 surfel 지도 | 모든 점이나 surfel에 label이 붙습니다 | 저장 용량이 크고, navigation이나 task planning에 바로 쓰기 어렵습니다 |

여기에 더해, 이 시스템들 가운데 어느 것도 가끔 생기는 tracking 실패를 복구하는 장치가 없습니다. 오픈소스로 공개된 강건한 semantic LiDAR SLAM이 드물다는 점도 논문은 지적합니다.

## 핵심 아이디어

Semantic 정보를 **물체** 단위로, 그리고 부드럽게 씁니다.

1. **엄격한 검사 대신 부드러운 가중치.** ICP에서 모든 대응 쌍을 남깁니다. Pole 종류의 물체 위에 있는 점을 조금 더 무겁게 셀 뿐입니다(가중치 1.2 대 1). Label이 틀려도 가중치가 조금 달라질 뿐이고 측정값이 버려지지 않습니다.
2. **Relocalization을 위한 물체 graph.** Scan마다 semantic graph를 만듭니다. 그 node를 descriptor로 local graph map의 node와 매칭합니다. Odometry 결과가 그럴듯하지 않으면, 매칭된 node 위치에 RANSAC과 SVD를 적용해 초기값 없이 pose를 바로 구합니다. 그다음 dense ICP가 이를 다듬습니다.
3. **같은 graph를 loop closing과 지도에도 사용.** Loop closure는 저자들의 이전 연구인 graph 기반 방법(SGLC)으로 검출합니다. Node를 시간에 따라 추적하고 합치므로, 실제 물체 하나는 최종 graph 지도에 한 번만 나타납니다.

**비유.** 넓은 주차장을 휴대폰을 보며 걷다가 고개를 들었더니 어디인지 모르겠습니다. 이럴 때 아스팔트의 금을 하나하나 기억과 비교하지는 않습니다. 가로등 하나, 나무 두 그루, 그 옆의 흰색 승합차 같은 눈에 띄는 것 몇 개를 찾습니다. 그 몇 개의 배치만 봐도 어디에 서 있는지 바로 알 수 있고, 정확한 자리까지 걸어갈 때에야 세부를 봅니다. Point cloud가 아스팔트이고 semantic graph가 눈에 띄는 것들입니다.

| | 점 단위 semantic SLAM | SG-SLAM |
|---|---|---|
| Semantic 정보의 단위 | 점 각각의 label | 물체 instance(graph node) |
| ICP 안에서의 label | 엄격한 규칙: label이 다른 쌍은 버립니다 | 부드러운 규칙: pole 종류는 가중치 1.2, 나머지는 1 |
| Odometry가 실패하면 | 대책이 없고 시스템이 무너집니다 | Motion model로 실패를 감지하고 graph로 relocalization합니다 |
| 지도 | Label이 붙은 점 또는 surfel | Label이 붙은 point cloud와 물체 graph |
| Segmentation network | 시스템의 일부 | 외부에 있고 교체 가능. Label은 입력입니다 |

![Figure 1. SG-SLAM이 KITTI의 한 지역에서 만든 두 지도입니다. 색이 칠해진 점들이 semantic point cloud 지도입니다(자홍색 도로, 노란색 건물, 초록색 식생). 확대한 원 안에는 그 위에 semantic graph 지도가 그려져 있습니다. 파란 점은 vehicle node, 갈색 점은 trunk node, 연노란 점은 pole node이고 회색 선은 edge입니다. (논문 그림)](fig1.jpg)

Figure 1을 보면 두 표현의 크기가 얼마나 다른지 알 수 있습니다. 확대한 영역에 점은 수천 개가 있지만 node는 스무 개 남짓입니다.

## 작동 방식

시스템은 thread 두 개로 돌아갑니다. Front-end thread는 scan이 들어올 때마다 처리합니다(1–5단계). Back-end thread는 loop를 닫고, pose graph를 최적화하고, 전역 지도를 관리합니다(6–7단계).

```flow
1. Scan에 label 붙이고 graph 만들기 | Segmentation network가 모든 점에 label을 붙입니다. 차량, pole, trunk를 instance로 묶어 descriptor가 있는 graph node로 만듭니다.
2. 가중 ICP로 정합 | Deskewing 후 0.5 m voxel로 downsampling하고, 등속 가정으로 pose를 예측한 뒤, pole 종류의 점에 1.2의 가중치를 주는 point-to-point ICP를 돌립니다.
3. 물체 node 추적 | Descriptor에 대한 KD-tree로 scan의 node를 local graph map과 매칭하고, 잘못된 매칭을 걸러냅니다.
4. 실패 감지와 relocalization | ICP 결과와 motion model의 차이가 0.12 또는 0.01을 넘으면, node 매칭에 RANSAC + SVD를 적용해 pose를 구하고 ICP로 다듬습니다.
5. Local map 갱신 | Scan을 voxel map에 추가합니다. 추적된 node를 갱신하고 새 node를 넣은 뒤 descriptor를 다시 계산합니다.
6. Keyframe에서 loop closing | 5번째 scan마다 descriptor database를 조회합니다. 후보가 geometric verification을 통과하면 loop factor를 추가합니다.
7. 최적화와 지도 관리 | iSAM2가 모든 pose를 다듬습니다. 전역 graph 지도는 같은 물체의 반복 관측을 하나로 합칩니다.
```

![Figure 2. 전체 구조입니다. 왼쪽(파랑)은 원본 scan을 semantic graph로 바꾸는 전처리입니다. 가운데 위(초록)는 odometry 흐름이고, "Failed"라고 적힌 화살표가 graph 기반 relocalization으로 이어집니다. 가운데에서는 정합된 scan마다 pose graph에 odometry factor가 추가되고, 아래의 loop closing(주황)이 loop factor를 추가합니다. 오른쪽은 출력되는 두 지도입니다. (논문 그림)](fig2.jpg)

### 1단계: Scan에 label 붙이고 graph 만들기

**입력**은 원본 LiDAR scan이고, **출력**은 점마다 label이 붙은 scan과 semantic graph G = {V, E}입니다. V는 instance node 집합, E는 edge 집합입니다.

![Figure 2의 왼쪽 부분. 전처리입니다. 위에서부터 원본 scan, semantic segmentation을 거친 scan(색이 class), 그리고 결과 graph입니다. Graph에서 점 하나가 물체 하나이고 선이 edge입니다. (논문 그림)](fig3.jpg)

논문은 segmentation network를 시스템 바깥에 둡니다. "Semantic label은 기존 segmentation 방법에서 얻을 수 있다고 가정한다"고 적혀 있습니다. SLAM 코드를 가볍게 유지하고 어떤 segmentation front end든 끼워 쓸 수 있게 하려는 의도적인 선택입니다. 실험에서는 SemanticKITTI로 사전 학습한 SegNet4D의 label을 쓰고, 한 비교에서는 RangeNet++의 label을 씁니다.

Graph는 저자들의 이전 연구인 SGLC의 방법으로 만듭니다. 이 논문은 구성 과정을 다시 설명하지 않으므로 여기서는 윤곽만 적습니다. Label이 붙은 점들을 instance로 묶습니다(위 그림의 "Instance Cluster" 상자). Node로는 주로 세 class를 씁니다. **정지한 차량, pole, trunk**입니다. Node마다 3D 좌표, bounding box, label, 그리고 매칭에 쓰는 descriptor가 있습니다. Descriptor는 node의 인접 관계, 즉 어떤 node들과 연결되어 있는지로 계산합니다. 정확한 descriptor와 edge 규칙은 SGLC 논문이나 코드를 봐야 합니다.

왜 이 세 class일까요? Pole과 trunk는 가늘고 수직이며 고정되어 있어 어느 방향에서 보아도 중심이 분명합니다. 주차된 차량은 거리에 많습니다. (이 설명은 저희 해석입니다. 논문은 선택 결과만 적었습니다.)

### 2단계: 가중 ICP로 정합

**입력**은 label이 붙은 scan과 local point cloud map이고, **출력**은 scan의 pose T_t입니다.

먼저 scan을 deskewing하고 voxel 크기 v = 0.5 m로 downsampling합니다. 남은 점 하나는 p = [x, y, z, l], 즉 좌표 세 개와 label l입니다.

그다음 차량이 있을 것으로 예상되는 위치로 scan을 옮깁니다.

```
T_p,t = T_{t−2}⁻¹ · T_{t−1}
p′ = T_{t−1} · T_p,t · p        scan의 모든 점 p에 대해
```

`T_{t−1}`과 `T_{t−2}`는 직전 두 pose입니다. `T_p,t`는 그 사이의 움직임이고, 이것을 `T_{t−1}` 위에 한 번 더 적용합니다. 차량이 직전 구간의 움직임을 그대로 반복했다고 가정하는 것입니다. 도로를 따라 10.0 m에 있다가 11.0 m에 있었다면, scan을 12.0 m에서 찍은 것처럼 놓습니다.

이제 ICP가 local map Q_p를 기준으로 이 추정을 보정합니다.

```
T_t = argmin over T of   Σ over pairs (p′, q) in C   w(l) · ‖ T · p′ − q ‖²
```

`C`는 대응 쌍의 집합이고, 예측된 scan 점 p′마다 가장 가까운 지도 점 q가 짝이 됩니다. `T`는 구하려는 보정 변환, `w(l)`은 label에만 의존하는 가중치입니다. Scan 점들을 가장 가까운 지도 점 위로 끌어당기는 작은 추가 움직임을 찾되, 일부 class가 더 세게 당긴다는 뜻입니다. 논문은 w(pole 종류) = 1.2, w(그 밖의 모든 것) = 1로 둡니다. 보정량이 γ = 0.0001보다 작아질 때까지 이 단계를 반복합니다(최근접 점을 다시 찾고 T를 다시 구합니다).

두 줄짜리 예입니다. Pole 점 하나와 도로 점 하나가 각각 짝에서 0.10 m 떨어져 있습니다. 도로 점은 합에 1 × 0.10² = 0.010을, pole 점은 1.2 × 0.10² = 0.012를 더합니다. Pole이 20% 더 세게 당기고, 버려지는 점은 없습니다.

SuMa++의 label consistency check를 쓰지 않는 이유는 무엇일까요? 그 검사는 두 label이 다르면 쌍을 지웁니다. Segmentation이 좋으면 잘못된 매칭이 제거됩니다. Segmentation이 나쁘면 scan마다 label이 바뀌고, 멀쩡한 쌍이 대량으로 지워져 정합에 쓸 측정값이 모자라게 됩니다. 가중치는 부드러운 제약입니다. Label이 틀려도 가중치가 1.2에서 1로 바뀔 뿐 다른 일은 일어나지 않습니다.

### 3단계: 물체 node 추적

**입력**은 현재 scan의 graph G_t와 local graph map Q_g이고, **출력**은 매칭 목록 M = {(v_c1, v_g1), …, (v_cm, v_gm)}입니다. v_c는 현재 scan에서의 node 위치, v_g는 지도에서 그와 매칭된 node의 위치입니다.

Local graph map에는 local mapping 영역 안의 모든 instance node와 그 사이의 edge가 들어 있습니다. Scan의 node 가운데 어느 것이 이미 지도에 있는지 찾기 위해, 지도 node 전체의 descriptor로 KD-tree(최근접 탐색을 빠르게 해 주는 탐색 구조)를 만듭니다. Scan node의 descriptor를 query로 넣어 비슷한 후보를 찾습니다. Descriptor가 비슷하다고 매칭이 맞다는 보장은 없으므로, SGLC의 outlier pruning 알고리즘으로 서로 모순되는 쌍을 제거합니다.

두 가지를 기억해 둘 만합니다. 첫째, 이 매칭은 위치가 아니라 descriptor를 쓰므로 2단계에서 구한 pose가 맞는지와 무관합니다. 둘째, 결과를 두 번 씁니다. Relocalization(4단계)과 지도 갱신(5단계)입니다.

### 4단계: 실패 감지와 relocalization

**입력**은 ICP가 구한 pose T_t, motion model의 예측, node 매칭 M이고, **출력**은 확인된 T_t 또는 고쳐진 pose입니다.

![Figure 2의 가운데 부분. 위는 odometry 흐름이고, 정합이 실패했다고 판단되면 scan이 graph 기반 relocalization으로 넘어갑니다. Relocalization 상자에서 위쪽 점들이 현재 scan의 node, 아래쪽 점들이 local graph map의 node이고, 초록 선 하나가 매칭 하나입니다. 오른쪽은 odometry factor(초록)와 loop factor(주황)가 있는 pose graph입니다. 아래는 keyframe에서 하는 loop closing입니다. (논문 그림)](fig4.jpg)

**실패 감지.** 차량은 scan 한 주기 안에 움직임을 크게 바꿀 수 없습니다. 그러니 ICP가 등속 모델이 놓아 준 위치에서 멀리 떨어진 곳에서 끝났다면 무언가 잘못된 것입니다. 논문은 그 차이를 다음과 같이 잽니다.

```
T_error = ( T_{t−1} · T_p,t )⁻¹ · T_t   =  ( R_error , t_error )
```

`T_{t−1} · T_p,t`가 예측 pose, `T_t`가 정합된 pose이고, `T_error`는 둘 사이의 움직임을 회전 `R_error`와 이동 `t_error`로 나눈 것입니다. ICP가 scan을 예측 위치에서 얼마나 멀리 옮겨야 했는지를 나타냅니다. `t_error`의 길이가 t_o = 0.12를 넘거나 `R_error`의 각도가 r_o = 0.01을 넘으면 odometry가 부정확하다고 판정합니다. 논문은 단위를 적지 않았습니다. m와 rad로 읽는 것이 자연스럽습니다.

두 줄짜리 예입니다. 이해를 돕기 위해 지어낸 숫자입니다. 예측은 도로를 따라 12.00 m, ICP는 12.05 m라고 합니다. 차이가 0.05 < 0.12이므로 정상입니다. ICP가 12.60 m라고 하면 차이 0.60은 차량이 0.1초짜리 scan 한 주기 안에 속도를 6 m/s 바꿨다는 뜻인데, 그런 차는 없습니다. Relocalization이 시작됩니다.

**Relocalization(재위치 추정).** 3단계의 매칭 M은 3D 위치의 쌍입니다. RANSAC과 SVD로 scan의 node 위치를 지도의 node 위치로 가장 잘 옮기는 강체 변환 T_r을 계산합니다. 그다음 얼마나 많은 매칭이 이 변환에 동의하는지 확인합니다.

```
I = (1/m) · Σ over (v_c, v_g) in M   𝟙( ‖ T_r · v_c − v_g ‖ < τ )
```

`m`은 매칭 개수, `τ` = 0.2는 inlier 거리 임계값이고, 𝟙(·)은 조건이 참이면 1, 아니면 0입니다. T_r을 적용한 뒤 짝에서 0.2 안에 들어오는 물체의 비율이 I입니다. I가 I_r = 0.43을 넘으면 relocalization이 성공한 것으로 봅니다.

지어낸 숫자로 예를 들면, node 14개가 매칭되었고 T_r을 적용한 뒤 그중 8개가 짝에서 0.2 m 안에 있습니다. I = 8/14 = 0.57 > 0.43이므로 성공입니다. 5개만 들어오면 I = 0.36이고 이 시도는 기각됩니다.

성공하면 T_r을 dense point 기반 ICP의 초기값으로 써서 정밀한 pose를 구하고 tracking을 이어 갑니다. 논문이 잰 relocalization 시간은 약 12.5 ms입니다.

ICP가 실패한 곳에서 이 방법이 통하는 이유는 이렇습니다. ICP는 정답 근처의 출발 pose가 필요합니다. Graph 정렬은 필요 없습니다. 쌍은 descriptor에서 나오고 변환은 닫힌 형태로 한 번에 계산되기 때문입니다. 게다가 점 수만 개가 아니라 node 수십 개만 다루므로 RANSAC이 쌉니다. Graph가 pose를 대략 맞추고 ICP가 정확하게 만듭니다.

Inlier ratio가 I_r 아래에 머물 때 시스템이 어떻게 하는지는 논문에 없습니다.

### 5단계: Local map 갱신

**입력**은 최종 pose와 scan이고, **출력**은 갱신된 local point cloud map Q_p와 local graph map Q_g입니다.

Local map은 두 가지이고 목적이 다릅니다.

- **Point cloud map**은 ICP가 정합하는 대상입니다. Scan을 pose로 변환해 추가합니다. 점은 hash table에 담긴 voxel에 저장됩니다. Voxel 하나에는 최대 N_max = 20개의 점이 들어가고, 현재 위치에서 d_max = 100 m보다 먼 voxel은 해제합니다. 점마다 label이 유지됩니다.
- **Graph map**은 relocalization에 쓰이고 전역 graph 지도의 바탕이 됩니다. 점과 달리 node는 **추적**해야 합니다. 지금 본 pole이 1초 전에 본 그 pole이라는 것을 시스템이 알아야 합니다. 매칭된 node(3단계)는 3D 좌표와 bounding box를 갱신합니다. 매칭이 없는 scan node는 새 node로 넣습니다. 그다음 Q_g의 모든 node에 대해 새 인접 관계로 descriptor를 다시 계산해 다음 scan에 대비합니다.

여러 번의 관측으로 속성을 갱신하는 것이 중요한 이유는, 차를 한 번 보면 한쪽 면만 보이기 때문입니다. 차량이 옆을 지나가면서 bounding box와 중심이 점점 온전해집니다.

### 6단계: Keyframe에서 loop closing

**입력**은 keyframe(n = 5번째 scan마다)이고, **출력**은 경우에 따라 loop factor, 즉 "현재 pose와 저 예전 pose는 이 변환으로 이어진다"는 제약입니다.

저자들의 SGLC 방법이고 back-end thread에서 돕니다. 과거 keyframe 하나하나를 descriptor 벡터 하나로 표현하고, 전부를 KD-tree로 관리하는 database에 넣어 둡니다. 현재 keyframe의 descriptor가 query입니다.

1. **검색.** 가장 가까운 descriptor를 찾습니다. Query와 찾은 descriptor 사이의 Euclidean 거리가 l_v = 0.1보다 작을 때만 후보가 다음 단계로 넘어갑니다.
2. **Geometric verification.** 두 frame을 자세히 비교합니다. Semantic graph의 유사도가 l_g = 0.5를 넘고 background 점의 유사도가 l_b = 0.58을 넘어야 합니다.
3. **Loop 추가.** 두 검사를 모두 통과하면 두 frame 사이의 상대 변환을 추정해 pose graph에 loop factor로 추가합니다.

모든 scan 대신 5번째 scan마다 쓰는 것은 중복 계산을 피하기 위해서입니다. 다른 keyframe 규칙(예를 들어 이동 거리나 회전 각도 기준)으로 바꿔도 된다고 논문은 적었습니다.

### 7단계: 최적화와 지도 관리

**입력**은 odometry factor와 loop factor이고, **출력**은 모든 scan의 다듬어진 pose, 전역 graph 지도, 전역 point cloud 지도입니다.

Pose graph는 gtsam으로 만듭니다. Scan이 정합될 때마다 odometry factor, 즉 연속한 두 pose 사이의 상대 pose 제약을 추가합니다. Relocalization으로 pose를 구한 scan도 보통의 odometry factor로 추가합니다. Loop가 검출되면 그 factor를 넣고, 영향을 받는 부분만 다시 푸는 증분 solver인 iSAM2가 모든 pose를 다듬습니다.

두 전역 지도는 다르게 다룹니다.

- **전역 point cloud 지도.** 메모리를 아끼기 위해 온라인으로 갱신하지 않습니다. 모든 pose가 확정된 뒤 마지막에 한 번 만듭니다.
- **전역 graph 지도.** Instance node의 좌표, label, edge를 저장합니다. Local map에서 추적되지 않은 node는 새로 넣고, 추적된 node는 속성을 갱신합니다. Loop closure가 일어나면 현재 scan의 node 가운데 loop scan의 node와 매칭된 것은 다시 넣지 **않습니다**. 그래서 차량이 같은 물체를 두 번째로 지나가도 그 물체는 node 하나로 남습니다.

논문 Table I에 실린 전체 파라미터입니다.

| 파라미터 | 값 | 의미 |
|---|---|---|
| v | 0.5 | Downsampling voxel 크기 |
| N_max | 20 | 지도 voxel 하나에 넣는 최대 점 개수 |
| d_max | 100 | Local map의 범위 |
| γ | 0.0001 | ICP 수렴 임계값 |
| t_o / r_o | 0.12 / 0.01 | Relocalization을 시작하는 거리 / 각도 임계값 |
| τ | 0.2 | Relocalization의 inlier 거리 임계값 |
| I_r | 0.43 | Relocalization 성공에 필요한 inlier ratio |
| l_v | 0.1 | 이 값보다 descriptor 거리가 작으면 geometric verification 수행 |
| l_g / l_b | 0.5 / 0.58 | Loop 판정용 graph / background 유사도 임계값 |
| n | 5 | Keyframe 간격 |

표에는 단위가 없습니다. 길이는 m가 분명해 보이고 위 단계 설명에서도 그렇게 적었습니다. 각도 임계값은 rad로 보입니다. KITTI와 Apollo는 같은 설정을 씁니다. MulRAN에서는 loop 파라미터를 l_v = 0.18, l_b = 0.3으로 바꾸고, segmentation 성능이 떨어져서 차량을 graph에서 뺍니다.

## 예시로 따라가기

**1부. 캠퍼스 도로에서 scan 다섯 개를 잃었을 때.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다.

차가 가로수와 주차된 차가 늘어선 도로를 10 m/s로 달립니다. LiDAR는 10 Hz이므로 scan 하나에 1.0 m씩 움직입니다. 그러다 scan 다섯 개를 잃습니다.

| 시점 | 일어나는 일 | 숫자 |
|---|---|---|
| 마지막으로 정상인 두 scan | 도로를 따라 잰 pose | 100.0 m, 그다음 101.0 m |
| 다음에 도착한 scan | 실제로는 여섯 구간 뒤입니다 | 실제 위치 107.0 m |
| 등속 가정에 따른 추정 | 정상적인 한 구간만 움직였다고 가정합니다 | 102.0 m. 5.0 m 모자랍니다 |
| ICP(2단계) | 몇 m마다 똑같아 보이는 도로에서 5 m 어긋난 채 출발해 잘못된 정렬에 머뭅니다 | 103.1 m |
| 실패 검사(4단계) | ICP와 예측의 차이 | 1.1 m > 0.12이므로 odometry에 이상 표시 |
| Node 매칭(3단계) | Scan의 graph에는 node가 9개 있습니다(pole 4, trunk 3, 주차된 차 2). Pruning 후 7개가 지도 node와 매칭됩니다 | m = 7 |
| RANSAC + SVD | 7쌍으로 구한 강체 변환 | 차량 위치 106.9 m |
| Inlier ratio | Node 7개 중 6개가 짝에서 0.2 m 안에 들어옵니다 | I = 0.86 > 0.43, 채택 |
| T_r에서 출발한 dense ICP | 이제 정답에서 0.1 m 떨어진 곳에서 출발해 수렴합니다 | 107.0 m |

4단계가 없으면 이 scan은 제자리에서 4 m 떨어진 103.1 m 위치로 지도에 기록되고, 이후의 모든 scan이 오염된 지도에 정합됩니다.

**2부. 논문의 실험.** 저자들은 프로세서 멈춤이나 센서 고장을 흉내 내려고 KITTI sequence 00에서 r_m = 200 scan마다 연속 r_n개의 scan을 제거하고, odometry의 relative translational error를 보고합니다.

| 200 scan당 제거한 scan 수 | KISS-ICP | Relocalization을 뺀 SG-SLAM | SG-SLAM |
|---|---|---|---|
| 0 (전체 데이터) | 0.52% | 0.51% | 0.51% |
| 2 | 0.78% | 0.75% | 0.67% |
| 5 | 3.31% | 3.37% | 1.45% |
| 10 | 10.52% | 10.39% | 3.43% |

Scan 두 개를 잃는 것은 거의 문제가 되지 않습니다. 등속 추정이 여전히 ICP가 수렴할 만큼 가깝기 때문입니다. 다섯 개를 잃으면 복구 장치가 없는 두 시스템 모두 오차가 여섯 배 넘게 커지고, 열 개를 잃으면 논문 표현대로 거의 제대로 동작하지 못합니다. Relocalization이 있으면 열 개를 잃었을 때의 오차가 3.43%로, 없을 때 10.39%의 약 3분의 1입니다.

## 결과

**실험 구성.** 센서가 서로 다른 주행 dataset 세 개입니다. KITTI odometry(Velodyne HDL-64, 도심·교외·고속도로, 11개 sequence). MulRAN(Ouster OS1-64, KAIST 캠퍼스 주변, 대전컨벤션센터, 강변 도로, 9개 sequence). MulRAN에서는 다른 센서들이 LiDAR 시야의 약 70°를 가리고 sequence도 더 깁니다. Apollo(Velodyne HDL-64, San Francisco Bay 남부, 5개 sequence 6,600 scan으로 이루어진 부분집합). KITTI에서는 segmentation network가 테스트 sequence를 학습 때 본 적이 없도록 cross-validation을 합니다.

**Metric.** ATE(Absolute Trajectory Error)는 추정 궤적과 실제 궤적의 위치 차이 RMSE이고 단위는 m입니다. Loop closing까지 거친 전역 정확도를 봅니다. Odometry만 평가할 때는 relative translational error를 %로 보고합니다. 이동 거리 대비 drift의 비율입니다. 둘 다 낮을수록 좋습니다.

**Baseline.** 기하 기반은 MULLS, CT-ICP, BALM2, SLIM, HBA입니다. Semantic 보조 방식은 SuMa++, SA-LOAM, SELVO입니다. 온라인 semantic SLAM baseline이 드물어서 저자들이 하나를 직접 만들었습니다. SAGE-ICP odometry에 자신들의 SGLC loop closing을 붙여 **오프라인** pose graph optimization으로 묶은 것이고, SAGE-ICP-SGLC라고 부릅니다. 모든 방법이 loop closure를 씁니다. (HBA는 baseline 목록에 있지만 MulRAN 표에만 나옵니다.)

**KITTI, loop가 있는 sequence, ATE RMSE (m).**

| 방법 | 00 / 02 / 05 / 06 / 07 / 08 / 09 | 평균 |
|---|---|---|
| MULLS | 1.09 / 5.42 / 0.97 / 0.31 / 0.44 / 2.93 / 2.12 | 1.90 |
| CT-ICP | 1.68 / 4.06 / 0.76 / 0.34 / 0.40 / 2.52 / 0.91 | 1.52 |
| BALM2 | 0.84 / 5.06 / 0.62 / 0.21 / 0.30 / 2.59 / 1.48 | 1.59 |
| SLIM | 0.95 / 1.99 / 0.61 / 0.24 / 0.33 / 2.31 / 3.12 | 1.36 |
| SuMa++ | 1.19 / 8.99 / 0.63 / 0.49 / 0.37 / 2.68 / 1.27 | 2.23 |
| SA-LOAM | 0.99 / 9.24 / 0.75 / 0.64 / 0.36 / 3.24 / 1.20 | 2.34 |
| SELVO | 1.06 / 4.03 / 0.44 / 0.63 / 0.38 / 2.75 / 1.13 | 1.49 |
| SAGE-ICP-SGLC (오프라인) | 0.82 / 2.27 / 0.28 / 0.28 / 0.29 / 2.00 / 1.84 | 1.11 |
| SG-SLAM (RangeNet++ label) | 0.80 / 1.78 / 0.27 / 0.27 / 0.28 / 2.00 / 1.55 | 0.99 |
| **SG-SLAM (SegNet4D label)** | 0.79 / 1.83 / 0.27 / 0.26 / 0.27 / 1.98 / 1.50 | **0.99** |

**KITTI, loop가 없는 sequence와 11개 전체 평균.** SA-LOAM과 SELVO는 이 값을 보고하지 않았습니다.

| 방법 | 01 / 03 / 04 / 10 | 11개 전체 평균 |
|---|---|---|
| MULLS | 1.96 / 0.74 / 0.89 / 1.13 | 1.64 |
| CT-ICP | 2.25 / 0.67 / 0.67 / 0.83 | 1.37 |
| BALM2 | 1.83 / 0.57 / 0.64 / 0.78 | 1.36 |
| SLIM | 3.72 / 0.79 / 0.28 / 1.07 | 1.40 |
| SuMa++ | 14.25 / 0.99 / 0.31 / 1.32 | 2.95 |
| SAGE-ICP-SGLC (오프라인) | 3.58 / 0.48 / 0.26 / 0.82 | 1.17 |
| SG-SLAM (RangeNet++ label) | 3.70 / 0.43 / 0.27 / 0.82 | 1.11 |
| **SG-SLAM (SegNet4D label)** | 3.72 / 0.43 / 0.27 / 0.81 | **1.10** |

![Figure 3의 왼쪽 패널. KITTI sequence 00의 3D 궤적입니다. 짙은 회색이 ground truth, 초록이 SuMa++, 파랑이 SAGE-ICP-SGLC, 빨강이 SG-SLAM입니다. 확대한 상자에서 빨간 선과 파란 선은 회색 선 가까이에서 함께 가고, 초록 선은 거기서 떨어져 있습니다. (논문 그림)](fig5.jpg)

**MulRAN, ATE RMSE (m).** 모든 sequence에 loop가 있습니다. 평균은 괄호 안에 적었습니다.

| 방법 (평균) | KAIST 01 / 02 / 03 | DCC 01 / 02 / 03 | Riverside 01 / 02 / 03 |
|---|---|---|---|
| MULLS (22.74) | 19.72 / 15.26 / 6.93 | 14.95 / 11.31 / 6.00 | 41.25 / 45.05 / 44.18 |
| HBA (5.41) | 3.36 / 3.75 / 3.53 | 5.19 / 3.20 / 2.54 | 8.92 / 7.94 / 10.26 |
| SuMa++ (32.41) | 48.20 / 29.14 / 40.41 | 29.22 / 22.11 / 25.37 | 실패 / 실패 / 실패 |
| SAGE-ICP-SGLC (8.62) | 4.93 / 4.70 / 3.42 | 5.92 / 3.93 / 2.97 | 14.23 / 19.28 / 18.24 |
| **SG-SLAM (4.59)** | 2.68 / 2.77 / 2.64 | 5.48 / 2.85 / 2.19 | 6.28 / 8.52 / 7.90 |

![Figure 3의 가운데 패널. MulRAN sequence KA01입니다. 색은 같습니다. 회색이 ground truth, 초록이 SuMa++, 파랑이 SAGE-ICP-SGLC, 빨강이 SG-SLAM입니다. 초록 궤적은 실제 경로에서 크게 벗어납니다. 확대한 상자에서 빨간 선은 회색 선 위에 머물고 파란 선은 그 바깥으로 돕니다. (논문 그림)](fig6.jpg)

**Apollo, ATE RMSE (m).** Sequence 00, 01, 04에 loop가 있습니다.

| 방법 | 00 / 01 / 02 / 03 / 04 | 평균 |
|---|---|---|
| SuMa++ | 0.33 / 0.13 / 3.37 / 0.35 / 0.36 | 0.91 |
| SAGE-ICP-SGLC | 0.41 / 0.19 / 1.65 / 0.24 / 0.26 | 0.55 |
| **SG-SLAM** | 0.35 / 0.16 / 1.22 / 0.19 / 0.22 | **0.43** |

![Figure 3의 오른쪽 패널. Apollo sequence 00입니다. 세 추정 결과(초록, 파랑, 빨강)가 거의 겹쳐 있고, 확대해 보면 셋 모두 회색 ground truth와 높이 방향으로 어긋나 있습니다(Z축 범위가 ±20 m뿐이라는 점에 유의하세요). (논문 그림)](fig7.jpg)

**Odometry만 평가**(loop closing과 pose graph optimization을 끈 "LO"), relative translational error (%).

| 방법 | KITTI | MulRAN | Apollo |
|---|---|---|---|
| KISS-ICP (기하 정보만 사용) | 0.50 | 2.50 | 0.60 |
| SuMa++ | 0.70 | 6.81 | 0.79 |
| SA-LOAM-LO | 0.76 | – | – |
| SELVO-LO | 0.75 | – | – |
| SAGE-ICP | 0.49 | 3.69 | 0.69 |
| **SG-SLAM-LO** | 0.50 | 2.49 | 0.58 |

**실행 시간** (AMD Ryzen 3960X, segmentation 제외).

![Figure 4. (a) KITTI 00, (b) MulRAN KA01, (c) Apollo 00에서 frame당 실행 시간입니다. 파랑이 odometry thread, 주황이 loop closing, 초록이 pose graph optimization과 지도 갱신입니다. 회색 점선은 10 Hz LiDAR의 시간 예산인 100 ms입니다. 파랑은 어디서나 선보다 한참 아래에 있습니다. 초록은 긴 sequence의 뒷부분에서 올라가고 (a)와 (b)에서는 선을 넘는 순간이 있습니다. (논문 그림)](fig8.jpg)

Odometry thread는 평균 약 30 ms로 안정적입니다. Loop closing은 논문 표현대로 loop closure가 검출될 때만 실행되므로 시간이 적게 듭니다. Pose graph optimization과 지도 갱신은 pose가 쌓일수록 느려지지만 평균은 100 ms보다 한참 낮습니다. Figure 4에서 초록색이 치솟는 높이는 KITTI 00의 끝부분에서 약 120 ms, MulRAN KA01의 뒷부분에서는 200 ms 이상입니다(그래프의 축이 200에서 끝납니다. 모두 그래프에서 읽은 값입니다). 이 계산은 back-end thread에서 돌기 때문에 odometry를 늦추지 않습니다.

이 숫자들을 읽는 법은 다음과 같습니다.

- **평균에서는 가장 좋지만 모든 sequence에서 그런 것은 아닙니다.** KITTI에서 BALM2는 sequence 01(1.83 대 3.72 m), 06, 10에서 더 좋고, CT-ICP는 09(0.91 대 1.50 m)에서 더 좋습니다. MulRAN에서는 HBA가 DCC 01과 Riverside 02에서 더 좋습니다. Apollo에서는 SuMa++가 00과 01에서 더 좋습니다. 논문 본문은 "일관되게"라고 쓰지만, 표가 말하는 것은 "대부분의 sequence와 모든 평균에서"입니다.
- **KITTI에서 가장 가까운 baseline과의 차이는 작습니다.** SAGE-ICP-SGLC가 1.17 m, SG-SLAM이 1.10 m입니다. 같은 segmentation label과 같은 loop closing 방법을 쓰므로, 이 비교가 보여 주는 것은 주로 odometry의 차이와 SG-SLAM이 온라인으로 돈다는 사실입니다.
- **설계의 효과가 드러나는 곳은 MulRAN입니다.** 센서가 다르고 시야가 가려져 segmentation이 나빠집니다. 엄격한 label 검사를 쓰는 SuMa++는 Riverside sequence 세 개 모두에서 실패하고 odometry 오차가 6.81%입니다. SAGE-ICP의 odometry 오차는 3.69%로 커집니다. SG-SLAM은 2.49%를 유지합니다.
- **Semantic 가중치 자체는 정확도에 거의 보탬이 되지 않습니다.** SG-SLAM의 odometry와 KISS-ICP의 차이는 최대 0.02%p입니다(0.50 대 0.50, 2.49 대 2.50, 0.58 대 0.60). 논문은 이를 "성능 향상"이라고 부르지만, 저희가 보기에는 "해가 되지 않는다" 정도입니다. 전체 시스템의 정확도는 loop closing과 pose graph optimization에서, 강건성은 relocalization에서 나옵니다.
- **KITTI에서는 label을 어디서 얻든 차이가 거의 없습니다.** RangeNet++ label로 1.11 m, SegNet4D label로 1.10 m입니다. 두 network 모두 SemanticKITTI로 학습했으므로, 이것만으로는 정말 나쁜 label에 강하다고 말하기 어렵습니다. 그 점은 MulRAN 결과가 더 나은 근거입니다.
- **Sequence 01이 약점입니다.** 3.72 m는 KITTI에서 SG-SLAM의 가장 큰 오차이고 BALM2의 두 배입니다. KITTI 01은 고속도로 sequence로, 차량은 움직이고 pole과 trunk는 드물어서 graph가 도울 것이 별로 없습니다(저희 해석입니다. 논문은 언급하지 않습니다).
- **캡션의 작은 오류 두 가지.** Table V의 캡션은 "KITTI dataset"이라고 되어 있지만 표는 세 dataset을 모두 다룹니다. 그리고 MulRAN에서 SuMa++의 평균(32.41 m)은 실패하지 않은 sequence 여섯 개만의 평균입니다.

## 한계

논문에는 한계를 다룬 절이 없습니다. 아래는 저희가 보기에 아쉬운 점입니다.

- **Semantic label이 주어진다고 가정하고 그 비용을 세지 않습니다.** "CPU에서 10 Hz 넘게 실시간"이라는 주장은 SLAM thread에 대한 것입니다. Label을 만드는 segmentation network는 시간 측정에서 빠져 있고, 그 속도나 하드웨어에 대한 언급이 없습니다.
- **알맞은 종류의 물체가 있어야 합니다.** Node는 정지한 차량, pole, trunk입니다. 고속도로나 터널처럼 이런 물체가 적은 장면에서는 graph가 성기고, relocalization과 loop closing이 쓸 정보가 거의 없습니다. Node가 몇 개나 필요한지에 대한 실험은 없습니다.
- **Dataset마다 조정이 필요합니다.** MulRAN에서는 loop 임계값 두 개를 바꾸고, segmentation이 나빠서 vehicle class를 graph에서 뺐습니다. 즉 누군가 label이 나빠졌다는 것을 알아채고 해당 class를 꺼 준 뒤에야 나쁜 label에 강건한 시스템입니다.
- **실패 감지는 단순한 경험적 규칙입니다.** ICP 결과를 등속 추정과 비교하고, 단위가 적히지 않은 고정 임계값을 씁니다. ICP가 추정에서 멀리 움직인 실패는 잡아냅니다. 하지만 ICP가 틀린 추정 **근처에** 갇히면 차이가 작아서 아무것도 표시되지 않습니다(저희 해석입니다). Relocalization이 얼마나 자주 시작되고, 성공하고, 기각되었는지에 대한 통계가 없고, 기각된 뒤에 어떻게 하는지도 적혀 있지 않습니다.
- **Relocalization 실험은 인위적이고 sequence 하나뿐입니다.** KITTI 00에서 scan을 제거한 실험입니다. Relocalization이 있어도 scan 열 개를 잃었을 때의 오차(3.43%)는 전체 데이터를 쓸 때(0.51%)의 일곱 배에 가깝습니다.
- **가중치에 대한 ablation이 없습니다.** Pole 종류의 점에 준 1.2라는 값을 바꿔 보지 않았고, odometry 수치는 KISS-ICP와 구별되지 않습니다.
- **Graph 지도의 이점은 주장만 있고 측정이 없습니다.** 저장 용량을 보고하지 않았고, graph 위에서 navigation이나 planning 과제를 돌려 보지도 않았습니다.
- **실외 주행만 다룹니다.** Dataset 세 개 모두 도로 위 차량에 실린 64채널 LiDAR입니다. 실내, 비포장, 저해상도 LiDAR 실험이 없고 IMU도 쓰지 않습니다.

## 궁금할 만한 질문

**Q. SuMa++처럼 label이 다른 점 쌍을 그냥 버리면 안 되나요?**
그 규칙은 label이 좋은 만큼만 좋기 때문입니다. Segmentation network를 새 센서나 새 도시에 쓰면 label에 noise가 많아지고, 규칙이 올바른 쌍을 많이 버려서 정합에 필요한 측정값이 사라집니다. MulRAN에서 SuMa++의 odometry 오차는 6.81%이고 sequence 세 개에서 실패합니다. SG-SLAM은 모든 쌍을 남기고 가중치만 바꾸며, 2.49%를 유지합니다.

**Q. ICP는 못 하는데 relocalization은 어떻게 초기 pose 없이 동작하나요?**
ICP는 가까운 점끼리 짝을 짓는데, 이것은 scan이 이미 거의 정렬되어 있을 때만 의미가 있습니다. Graph는 물체를 descriptor로 짝짓습니다. Descriptor는 물체의 주변 관계를 나타내므로 scan이 어디에 놓여 있는지와 무관합니다. 물체의 짝이 정해지면 강체 변환은 SVD로 한 번에 계산되고, RANSAC이 잘못된 짝을 걸러냅니다. 결과는 거칩니다(물체 중심, 임계값 0.2). 그래서 뒤이어 dense ICP를 돌립니다.

**Q. Relocalization과 loop closing 모두 graph를 매칭합니다. 무엇이 다른가요?**
Relocalization은 현재 scan을 **local** graph map, 즉 방금 전까지 본 물체들과 비교합니다. 목적은 틀어진 odometry 한 단계를 고치는 것이고, 고친 pose는 보통의 odometry factor로 pose graph에 들어갑니다. Loop closing은 keyframe을 **모든** 과거 keyframe의 database와 비교합니다. 목적은 loop factor를 추가해 긴 주행 동안 쌓인 drift를 없애는 것입니다. 둘은 서로 다른 thread에서 돕니다.

**Q. 정확도 향상은 실제로 어디서 나오나요?**
가중 ICP에서 나오는 것은 아닙니다. Odometry만 보면 KISS-ICP와 0.02%p 이내로 같습니다. ATE 향상은 SGLC를 이용한 loop closing과 pose graph optimization에서 나오고, 어려운 데이터에서는 label이 나빠져도 무너지지 않는다는 점에서 나옵니다. Relocalization은 scan 유실에 대한 강건성을 더하는데, 표준 benchmark는 이를 시험하지 않습니다.

**Q. Pole, 나무, 주차된 차가 거의 없는 곳에서는 어떻게 되나요?**
논문은 이를 직접 실험하지 않았습니다. 저희 해석으로는 graph가 너무 성겨서 node 매칭을 믿기 어려워지고, relocalization은 inlier 검사를 거의 통과하지 못하며, loop 검출은 background 점의 유사도에 기대게 될 것입니다. 그러면 시스템은 KISS-ICP 방식의 odometry와 비슷하게 동작합니다. KITTI 01의 약한 결과가 이 방향을 시사합니다.

**Q. 정말 CPU에서 실시간으로 도나요?**
SLAM 부분은 그렇습니다. Odometry가 scan당 약 30 ms, relocalization이 약 12.5 ms이고, back end는 평균 100 ms보다 한참 낮습니다. 하지만 점별 label은 어딘가에서 와야 하고 논문은 그 시간을 세지 않습니다. 실제로는 segmentation network가 하드웨어 요구 사항을 결정합니다.

**Q. 직접 돌려 보려면 무엇이 필요한가요?**
공개 코드(github.com/nubot-nudt/SG-SLAM), LiDAR scan, 그리고 SegNet4D나 RangeNet++ 같은 network가 SemanticKITTI class 체계로 낸 점별 semantic 예측이 필요합니다. Graph 구성과 loop closing은 SGLC에서 옵니다. 모든 임계값은 MulRAN용 변경 사항까지 포함해 논문 Table I에 있습니다.

## 실전 관점

**주차 스택에서의 위치.** 캠퍼스 도로를 달리는 LiDAR 탑재 차량이라면 거의 그대로 얹을 수 있는 강건성 계층입니다. KISS-ICP 방식의 odometry는 그대로 두고, 4단계의 실패 검사와 복구용 물체 graph를 더하면 됩니다. Node class도 이런 환경과 잘 맞습니다. 주차장과 캠퍼스 도로에는 pole 종류의 물체, 나무, 주차된 차가 많습니다. 다만 graph 지도는 주차 planner가 장애물 지도로 쓸 수 있는 형태가 아닙니다. TargetTree-RRT\*나 LA3T\* 같은 planner에는 빈 공간과 정확한 장애물 윤곽이 필요합니다. 그래서 여기서 이 graph는 planning 지도가 아니라 localization 보조 수단입니다.

**실제 차에서 문제가 될 부분.**

- **실내 주차장.** Segmentation network는 실외 도로로 학습했습니다. 콘크리트 기둥에 "pole" label을 붙이는지는 논문에서 알 수 없고, 실내에는 trunk가 없습니다.
- **반복 구조.** 일정한 간격의 기둥과 비슷한 주차 차량이 늘어선 줄에서는 주변 관계가 거의 같은 node가 많이 생깁니다. 인접 관계로 만든 descriptor는 한 칸 옆의 닮은 node와 매칭될 수 있고, 그러면 RANSAC이 일관되지만 한 칸 밀린 pose를 높은 inlier ratio로 찾을 수 있습니다. 이것은 저희의 우려이고, 논문에는 그런 장면이 없습니다.
- **Landmark로 쓰는 주차 차량.** "정지한 차량"은 지금만 정지해 있습니다. 두 번 방문하는 사이에 차가 바뀌므로, 주차된 차로 만든 graph 지도는 금방 낡습니다. 저자들도 MulRAN에서는 vehicle class를 뺐습니다.
- **부분 관측.** Inlier 검사는 물체 중심을 임계값 0.2로 비교합니다. 한쪽에서 본 차와 반대쪽에서 본 같은 차는 중심이 다릅니다. 좁은 통로에서는 올바른 매칭이 기각될 수 있습니다(저희 해석입니다).
- **연산.** SLAM thread는 가볍지만, segmentation network를 차량 컴퓨터에서 돌릴 자원이 따로 필요합니다.

**일주일 안에 해 볼 실험.** (1) 공개 코드를 KITTI에서 돌려 숫자를 확인한 뒤, 캠퍼스 도로에서 얻은 LiDAR 로그(없으면 새로 기록)에 사전 학습된 segmentation network의 label을 붙여 돌려 봅니다. (2) 그 로그에서 Table VI의 scan 제거 실험을 반복합니다. 200 scan마다 2, 5, 10개를 버리고 기본 KISS-ICP와 비교합니다. (3) 주차장 로그에서 scan당 node 개수를 세고, node 매칭이 기둥 한 칸만큼 밀리는 일이 얼마나 자주 생기는지 확인합니다. 이 숫자 하나로 graph 아이디어가 실내에서도 통하는지 알 수 있습니다.

**논문 아이디어.** 주차장을 위한 semantic graph입니다. "pole, trunk, vehicle"을 주차장에 확실히 있는 것으로 바꿉니다. 기둥, 벽 모서리, 그리고 AVM 영상에서 얻는 주차 칸 표시가 후보이고, 이는 AVM 기반 visual SLAM(Sensors 2023)과 이어집니다. 연구 질문은 위에서 말한 aliasing 문제입니다. 환경이 규칙적인 격자일 때 graph 매칭이 모호해지지 않게 하는 방법을 찾아야 합니다. 두 번째 방향은 오래 쓰는 graph 지도입니다. 주차 차량 node에 "아직 거기 있을 확률"을 붙여 두면 지도를 여러 날에 걸쳐 다시 쓸 수 있습니다.

## 용어 정리

- **Semantic graph**: 물체 instance(여기서는 정지한 차량, pole, trunk)가 node이고 edge가 node를 잇는 graph. Node마다 이웃 관계로 만든 descriptor가 있습니다.
- **Instance node**: Graph 안의 물체 하나. 좌표, bounding box, label, descriptor를 가집니다.
- **Label consistency check**: 두 label이 다르면 점 쌍을 버리는 점 단위 semantic SLAM의 규칙. 여기서는 label에 따른 가중치로 대체했습니다.
- **Constant-velocity model**: 차량이 직전 움직임을 반복한다고 보는 예측. ICP의 출발 pose이자 실패 감지의 기준으로 씁니다.
- **Relocalization**: Odometry가 실패했다고 판단된 뒤 초기값 없이 pose를 다시 계산하는 것. 여기서는 매칭된 graph node에 RANSAC과 SVD를 적용합니다.
- **Inlier ratio**: 추정한 변환을 적용한 뒤 짝에서 τ = 0.2 안에 들어오는 매칭 node의 비율. 0.43을 넘으면 성공입니다.
- **Pose graph optimization**: Odometry factor와 loop factor가 최대한 서로 맞도록 모든 pose를 조정하는 것. 여기서는 iSAM2로 증분 계산합니다.
- **ATE / relative translational error**: 궤적의 전역 위치 오차(m) / 이동 거리 대비 odometry drift의 비율(%).
