> **TL;DR** 카메라, IMU, wheel encoder만으로 지하 주차장 지도를 만드는 논문입니다. 지도 안에서 주차 칸 하나하나가 독립된 객체로 저장됩니다. 핵심은 주차 칸을 SLAM의 factor graph에 넣고, 주차장이라면 지키는 두 규칙으로 서로 묶는 것입니다. 이웃한 칸은 틈 없이 맞닿아 있고, 칸의 줄은 서로 평행하거나 수직이라는 규칙입니다. 실제 주차장 두 곳(379 m, 438 m 주행)에서 trajectory 오차는 1.8 m와 2.3 m였고, 공개된 baseline 중 가장 좋은 것은 4.3 m와 6.4 m였습니다. 다시 방문할 때는 저장한 지도 위에서 더 가벼운 두 번째 시스템이 위치를 추정합니다.

| 한눈에 보기 | |
|---|---|
| **과제** | 첫 방문 때 실내 주차장을 칸 단위로 지도화하고(GCSLAM), 다음 방문부터는 그 지도 안에서 위치를 추정합니다(SF-Loc) |
| **입력 → 출력** | Surround-view fisheye 카메라 4대 + 전방 카메라 + IMU + wheel encoder → 차량의 3-DoF pose와 주차 칸·노면 표시가 담긴 전역 지도 |
| **핵심 아이디어** | 주차 칸을 factor graph의 node로 둡니다. "이웃한 칸은 변을 공유한다"와 "칸은 하나의 전역 방향을 따른다"를 error term으로 넣고, 너무 드물게 관측된 칸은 지웁니다 |
| **실험 환경** | 약 100 m × 80 m 크기의 지하 주차장 두 곳, 379 m와 438 m 주행, NVIDIA Jetson AGX Xavier |
| **대표 결과** | ATE RMSE 1.846 m / 2.286 m. Ground-Fusion은 4.342 m / 6.387 m, 입력으로 쓰는 VIW odometry는 4.926 m / 12.04 m |
| **코드** | 공개하지 않았고 논문에 링크도 없습니다 |

## 왜 이 논문인가

자율주차 localization 문제를 거의 그대로 적어 놓은 논문입니다. 차가 지하 주차장에 들어가면 GNSS가 끊깁니다. 기둥, 조명, 바닥의 선은 어느 통로에서나 똑같이 생겨서, feature 기반 visual SLAM은 tracking을 놓치거나 엉뚱한 곳과 매칭합니다. 센서 조건도 "카메라, IMU, wheel encoder만"입니다. 양산차에 달려 있는 것이 그것뿐이기 때문입니다.

게다가 차에 필요한 것은 일반적인 point cloud가 아닙니다. Automated valet parking (AVP, 자동 발레 주차)에는 "37번 칸이 여기 있고, 이 방향을 보고 있으며, 폭이 2.5 m다"라고 알려 주는 지도가 필요합니다. 주차 planner가 목표로 받는 정보가 바로 그것입니다. 이 논문은 그런 지도를 만들고, odometry가 수백 미터에 걸쳐 drift할 때 지도가 어떻게 망가지는지 보여 줍니다. 칸의 줄이 휘고, 이웃한 칸이 겹치거나 벌어지고, 잘못된 검출이 유령 칸으로 남습니다.

이 글에서 얻을 것은 세 가지입니다. 주차 칸을 factor graph에 넣는 방법, error term 네 개와 각각의 효과, 그리고 표에서는 좋아 보이지만 "10 cm 안에 주차"와는 아직 거리가 먼 숫자를 어떻게 읽어야 하는지입니다.

## 먼저 알아둘 것

- **Factor graph.** 추정 문제를 그래프로 적는 방법입니다. **Node**는 구하려는 미지수이고(여기서는 차량 pose와 주차 칸 위치), **edge**(factor 또는 error term이라고도 부릅니다)는 미지수들이 어떤 관계여야 하는지 알려 주는 측정입니다("pose 2는 pose 1보다 0.5 m 앞에 있다"). Optimizer는 오차 제곱의 합이 가장 작아질 때까지 모든 node를 함께 움직입니다. 새로운 지식을 넣고 싶으면 새로운 종류의 edge를 추가하면 됩니다.
- **Surround-view 카메라로 만든 BEV 영상.** Fisheye 카메라 네 대가 아래쪽과 바깥쪽을 봅니다. Calibration 값을 알고 바닥이 평평하다고 가정하면 네 영상을 위에서 내려다본 한 장의 그림으로 펼 수 있습니다. 이것이 bird's-eye view (BEV) 영상이고 around-view monitor (AVM) 영상이라고도 부릅니다. 바닥에 칠한 선이 실제 모양 그대로 보이기 때문에 주차 인식에 자주 씁니다. 반대로 평평한 바닥 위에 있지 않은 것(과속방지턱, 차체가 기울어진 순간)은 틀린 위치에 그려집니다.
- **Odometry (주행 거리 추정)와 drift.** Odometry는 바퀴, IMU, 카메라에서 얻은 작은 움직임을 계속 더해 갑니다. 한 걸음마다 오차가 조금씩 있고 그 오차가 쌓여서, 400 m를 달리면 위치가 몇 미터 틀어질 수 있습니다. 지도에는 heading이 몇 도 틀어지는 것이 더 치명적입니다. Heading이 틀어지면 일직선이어야 할 주차 칸 줄이 비스듬해집니다.
- **3-DoF pose.** 이 논문은 주차장 바닥이 평면이라고 가정하므로 차량 pose는 (x, y, θ), 즉 바닥 위의 위치와 heading뿐입니다. SE(2)라고 부르는 군입니다. 두 pose 사이의 상대 움직임은 T_a⁻¹ · T_b로 쓰고, "pose a에서 본 pose b"라는 뜻입니다.
- **ICP (iterative closest point).** 두 점 집합을 정렬하는 방법입니다. 각 점을 상대 집합에서 가장 가까운 점과 짝지은 뒤, 짝들이 가장 잘 겹치는 강체 변환을 구하고, 변화가 없을 때까지 반복합니다. 초깃값이 좋아야 하고 점들에 구조가 충분해야 합니다. **Semantic ICP**는 같은 class의 점끼리만 짝짓습니다(주차선 점은 주차선 점하고만).

## 문제

범용 visual SLAM은 주차장에서 잘 동작하지 않고, 주차장 전용으로 나온 기존 시스템도 저마다 빈틈이 있습니다. 논문의 설명을 정리하면 다음과 같습니다.

| 접근 | 동작 방식 | 부족한 점 (논문의 설명) |
|---|---|---|
| ORB-SLAM, DSO, VINS-Mono, DM-VIO 등 | 영상의 feature나 밝기 패치를 추적하고 필요하면 IMU를 함께 씁니다 | 실내에는 구별되는 feature가 적고 조명이 까다롭습니다. 카메라 한 대로는 scale을 복원하지 못합니다 |
| AVP-SLAM | BEV 영상에서 노면 표시를 segmentation해 semantic point cloud로 쌓고, 여기에 registration해서 위치를 추정합니다 | 지도가 point cloud뿐입니다. 칸을 하나씩 저장하지 않아서 칸마다의 위치와 각도가 없습니다 |
| Zhao et al. | 칸의 entry point를 검출해 odometry와 함께 localization factor로 씁니다 | 전체 주차 칸 지도를 유지하지 않고, 지도는 localization을 돕는 용도로만 씁니다 |
| VISSLAM, MOFISSLAM | 칸 사이의 제약과 칸 관리 단계를 추가했습니다(MOFISSLAM은 sliding-window 최적화도 추가) | 인식 노이즈에 민감하고, 큰 주차장에서는 지도가 어긋나고 뒤틀립니다 |

논문은 두 가지를 더 지적합니다. 첫째, 기존 시스템은 칸이 몇 줄뿐인 단순한 장면에서 시험했지만 실제 주차장은 칸이 빽빽하고 주행 거리도 깁니다. 둘째, 노이즈가 섞이거나 잘못된 칸 검출을 제대로 다루는 시스템이 없습니다. 지도에 틀린 칸이 들어가면 지도도 나빠지고 그 지도를 쓰는 localization도 나빠집니다.

따라서 목표는 세 가지입니다. (a) 반복적인 주차장을 길게 달려도 지도가 곧게 유지되고, (b) 칸마다 위치와 방향을 가진 객체로 저장되며, (c) 검출기가 틀려도 버티는 시스템입니다.

## 핵심 아이디어

주차장은 아무렇게나 생긴 공간이 아니라 격자 위에 지은 공간입니다. 논문은 이 사실을 세 가지 방식으로 수식에 넣습니다.

1. **칸을 변수로 둡니다.** 각 칸은 차량 pose와 나란히 factor graph의 node가 됩니다. 같은 칸을 여러 pose에서 관측하면 그 pose들이 서로 묶입니다. 일반적인 SLAM에서 landmark가 하는 역할과 같습니다.
2. **칸끼리 서로 구속합니다.** 나란히 보인 두 칸은 틈도 겹침도 없이 맞닿아야 하고(Adjacent Error Term), 두 칸을 잇는 선은 주행 초반에 정해 둔 하나의 전역 방향과 평행하거나 수직이어야 합니다(Global Vertical Error Term).
3. **칸은 자격을 얻어야 지도에 남습니다.** 새로 검출된 칸은 keyframe 10개 이상에서 관측된 뒤에야 "stable"한 칸이 되고, 만들어진 지 keyframe 31개가 지나도록 그러지 못하면 삭제됩니다. 또 모든 관측에는 믿을 만한 정도에 따라 가중치가 붙습니다.

**비유.** 먹줄을 따라 바닥 타일을 까는 일을 떠올려 보세요. 먹줄은 작업을 시작할 때, 아직 아무것도 틀어지지 않았을 때 한 번 튕깁니다. 새 타일은 옆 타일에 딱 붙여야 하고, 모든 줄은 먹줄을 따르거나 먹줄과 직각으로 만나야 합니다. 이 두 습관이 없으면 타일마다 생긴 아주 작은 각도 오차가 쌓여서, 스무 장쯤 깔고 나면 줄이 방을 가로질러 휘어 있습니다. Figure 7의 baseline 지도가 바로 그 휘어진 줄입니다.

| | 기존 (논문의 설명) | 이 논문 |
|---|---|---|
| 지도 내용 | Semantic point cloud, 또는 전역 제약이 없는 칸 | 모든 칸이 3-DoF pose를 가진 node |
| Drift를 잡는 수단 | Odometry와, 만들고 있는 지도에 대한 registration | 칸 관측, 칸과 칸 사이의 이웃 관계, 하나의 전역 방향 |
| 잘못된 검출 | 지도에 그대로 들어감 | 관측 횟수로 걸러 냄 |
| 재방문 | 같은 파이프라인 또는 registration만 사용 | 별도의 가벼운 factor graph. Odometry + 10 frame마다 semantic ICP |

## 작동 방식

```flow
1. 센서 입력과 odometry | Fisheye 영상 네 장을 BEV 영상 한 장으로 만들고, visual-inertial-wheel odometry(VIW)가 keyframe마다 초기 pose를 줍니다.
2. BEV 인식 | Network 하나가 노면 표시 segmentation과 칸의 entry edge(끝점 두 개와 방향)를 출력합니다.
3. 칸 association과 필터 | 검출을 가장 가까운 지도 칸에 연결하거나, 새 칸으로 만들거나, 버립니다. 너무 드물게 보인 칸은 삭제합니다.
4. Factor graph 최적화 | Pose node와 slot node를 odometry, registration, adjacent, global vertical error term으로 묶습니다.
5. 칸 갱신 | Pose가 바뀌면 각 칸을 관측들의 가중 평균으로 다시 계산합니다.
6. 재방문 시 localization | SF-Loc이 현재 BEV 점들을 저장된 지도의 30 m × 30 m 조각에 정렬하고 odometry와 융합합니다.
```

![Figure 2. 전체 시스템. 왼쪽(분홍 상자): Global Slot Management가 fisheye 영상을 BEV 영상으로 바꾸고 BEV 인식을 거쳐 칸을 association하고 갱신합니다. 가운데: GCSLAM의 factor graph가 odometry term과 semantic term을 받아 pose와 전역 지도를 출력합니다. 오른쪽(초록 상자): SF-Loc이 local map을 잘라 내고 semantic ICP로 현재 frame을 정렬한 뒤, 두 번째 factor graph에서 ICP term과 odometry term을 융합합니다. (논문 그림)](fig2.jpg)

Figure 2에서 파란 화살표를 따라가 보세요. 인식 결과인 semantic 정보가 지도로 들어가는 길입니다. 초록 상자 두 개가 두 factor graph입니다. GCSLAM(첫 방문)과 SF-Loc(재방문)은 동시에 돌지 않습니다.

### 1단계: 센서 입력과 odometry

![Figure 1. 왼쪽 위: 센서를 단 차량(1: surround-view fisheye 카메라 4대, 2: 전방 카메라, 3: IMU, 4: wheel encoder). 오른쪽 위: 완성된 전역 지도. 청록색 사각형이 주차 칸이고 초록 선이 주행 경로입니다. 아래: fisheye 영상 네 장과 BEV 인식 결과, 전방 카메라 영상, IMU와 wheel encoder. (논문 그림)](fig1.jpg)

센서 구성은 Figure 1에 나와 있습니다.

| 센서 | 주기 | 해상도 |
|---|---|---|
| Surround-view fisheye 카메라 4대 | 30 Hz | 각 960 × 540 |
| 전방 카메라 | 30 Hz | 1920 × 1080 |
| IMU | 200 Hz | |
| Wheel encoder | 400 Hz | |

시험 차량에는 LiDAR도 있지만 ground truth를 만드는 데만 씁니다. 모든 센서는 offline으로 calibration했고, 전체 시스템은 NVIDIA Jetson AGX Xavier에서 돕니다.

Odometry 모듈은 공개된 visual-inertial-wheel odometry인 VIW-Fusion입니다. 별도 thread에서 돌고 **loosely coupled** 방식으로 붙어 있습니다. GCSLAM은 VIW가 내놓는 pose만 받아 쓰므로 다른 odometry로 바꿔 끼울 수 있습니다. 결과를 읽을 때 이 점이 중요합니다. VIW 단독도 baseline 중 하나이기 때문입니다.

**Keyframe**은 odometry 기준으로 차가 일정 거리를 움직일 때마다 만듭니다. 그 거리가 얼마인지는 논문에 나와 있지 않습니다.

### 2단계: BEV 인식

Fisheye 영상 네 장을 이어 붙여 BEV 영상을 만듭니다. Multi-task network(논문은 PP-LiteSeg, YOLOX, Ultralytics YOLO를 바탕으로 했다고 합니다)는 backbone 하나를 공유하고 head가 둘입니다.

- 노면 표시(선, 화살표 등. Figure 1에서 색으로 칠해진 픽셀)의 **semantic segmentation**.
- **칸 검출**. 보이는 칸마다 **entry edge**(통로 쪽으로 열린 변)의 끝점 두 개와 방향을 픽셀 좌표로 출력합니다.

왜 사각형 전체가 아니라 entry edge일까요? 차가 가득 찬 주차장에서 통로 쪽에서 계속 보이는 부분이 entry edge이기 때문이라고 보입니다(우리의 해석입니다). 논문은 이유를 따로 설명하지 않고, 칸을 entry edge의 중점으로 정의할 뿐입니다.

이 network의 정확도나 학습 방법은 논문에 없습니다. 뒤따르는 모든 단계는 이 network가 틀릴 수 있다는 전제로 설계되어 있습니다.

### 3단계: 칸 association과 필터

**픽셀에서 world 좌표로.** Keyframe i에서는 먼저 지금의 가장 좋은 pose가 필요합니다. 마지막으로 최적화된 pose에, 그 뒤로 odometry가 잰 움직임을 더합니다.

```
T_i = T_node(i−1) · T_odo(i−1)⁻¹ · T_odo(i)
```

`T_node(i−1)`은 직전 keyframe의 최적화된 pose이고, `T_odo(i−1)⁻¹ · T_odo(i)`는 odometry가 본 i−1에서 i까지의 한 걸음입니다. 말로 하면, 어디에 있었는지는 optimizer를 믿고 마지막 한 걸음만 odometry를 믿는다는 뜻입니다. 예를 들어 optimizer가 직전 keyframe을 x = 10.0 m라고 하고, odometry 원본 값은 그때 10.4 m, 지금 10.9 m라면 새 pose는 10.9 m가 아니라 10.0 + 0.5 = 10.5 m입니다.

T_i와 BEV 영상의 가상 intrinsic K를 써서, 검출한 entry edge의 중점을 world 좌표로 옮깁니다. 이 점을 `S_obs`라고 부릅니다.

**세 가지 결과.** kd-tree(최근접 이웃을 빨리 찾는 자료 구조)로 `S_obs`에서 가장 가까운 지도 칸을 찾습니다. 두 중점 사이의 거리 d에 따라 처리가 갈립니다.

![Figure 4. 새 관측 S_obs(파랑)를 가장 가까운 지도 칸 S_k(초록)와 비교해 처리하는 방법. (a) 거의 겹침: 같은 칸입니다. (b) 한 칸만큼 떨어짐: 새 칸입니다. (c) 절반쯤 겹침: 실제 주차장에서는 있을 수 없으므로 잘못된 검출입니다. (d) 두 칸 S_p와 S_k가 이웃한 경우. 노란 화살표 w_p, w_k가 각 칸의 entry edge이고 빨간 화살표가 두 중점을 잇는 벡터입니다. (논문 그림)](fig4.jpg)

| 가장 가까운 지도 칸까지의 거리 d | 처리 | 그렇게 하는 이유 |
|---|---|---|
| d ≤ 1 | 그 칸과 연결(associate) | 같은 칸을 다시 본 것입니다 |
| 1 < d < 2 | 잘못된 검출로 보고 버림 | 실제 칸 둘이 절반씩 겹칠 수는 없습니다(Figure 4c) |
| d ≥ 2 | 새 지도 칸으로 생성 | 칸 폭만큼 또는 그 이상 떨어져 있습니다 |

Figure 4에는 이 숫자들의 단위가 없습니다. 본문에서 이웃 판정 기준이 2.5 m이므로 문맥상 미터입니다. "이유" 열은 Figure 4를 보고 우리가 해석한 것이고, 논문은 그림만 보여 줍니다.

**Unstable slot 필터.** 새로 만든 칸은 "unstable" 상태로 시작합니다. Unstable한 칸 k마다 counter 두 개를 둡니다. `c_E`는 칸이 만들어진 뒤 지나간 keyframe 수이고, `c_O`는 그 칸이 관측된 keyframe 수입니다. Keyframe이 올 때마다 다음을 수행합니다.

```
unstable한 칸 k마다:
    c_E ← c_E + 1
    이번 keyframe에서 칸 k가 관측됐으면:  c_O ← c_O + 1
    c_O > 9이면:        칸 k를 stable로 표시
    아니고 c_E > 30이면:  칸 k를 삭제
```

정리하면, 칸은 keyframe 10개 이상에서 관측되어야 하고 그 기한은 keyframe 31개입니다. 진짜 칸은 차가 옆을 지나가는 동안 계속 다시 보입니다. 검출기가 잘못 만들어 낸 칸은 한두 번 나타났다가 사라집니다. 예를 들어 keyframe 1, 2, 5에서만 검출된 유령 칸은 c_E가 31이 될 때 c_O = 3이므로 삭제됩니다. 처음 12개 keyframe 중 10개에서 보인 진짜 칸은 12번째 keyframe에서 stable이 됩니다. 논문은 이 기준값들이 "종합적인 실험 데이터"에서 나왔다고만 하고 그 데이터는 보여 주지 않습니다.

### 4단계: Semantic-constrained factor graph 최적화

![Figure 3. GCSLAM의 factor graph. 주황색 원 T가 차량 pose, 초록색 원 S가 주차 칸입니다. 파란 사각형: 연속한 pose 사이의 odometry. 진한 초록 사각형: 어떤 pose에서 어떤 칸을 관측함(registration). 연한 초록 사각형: 두 칸이 이웃함. 노란 사각형: 같은 칸 쌍에 걸린 global vertical term. 회색 prior factor는 첫 pose를 고정합니다. (논문 그림)](fig3.jpg)

Figure 3이 그래프의 구조입니다. Node는 두 종류입니다.

- **Pose node** `T_node(i)`: keyframe i의 world 기준 3-DoF pose (x, y, θ)이고 odometry 값으로 초기화합니다.
- **Slot node** `S_k`: 칸 k의 entry edge 중점의 world 기준 3-DoF pose입니다.

Prior factor가 첫 pose를 고정하고, 나머지 일은 네 종류의 edge가 합니다.

**1. Odometry Error Term (OET).** 두 pose node i와 j 사이에 겁니다.

```
E_odo(i, j) = [ T_node(i)⁻¹ · T_node(j) ]  −  [ T_odo(i)⁻¹ · T_odo(j) ]
```

최적화된 두 pose 사이의 상대 움직임이 odometry가 잰 상대 움직임과 같아야 한다는 뜻입니다. Trajectory를 국소적으로 매끄럽게 유지합니다. 참고로 논문에는 첫 대괄호가 `T_node(i)⁻¹ · T_node(j)⁻¹`로 인쇄되어 있습니다. 위와 같은 꼴이어야 같은 종류의 양끼리 비교가 되므로, 두 번째 역행렬 표시는 오타로 보입니다.

**2. Registration Error Term (RET).** Pose i와 칸 k 사이에 겁니다.

```
E_reg(k, i) = T_i · O(i, k)  −  S_k
```

`O(i, k)`는 keyframe i의 차량 좌표계에서 본 칸 k의 중점입니다. 이 관측을 차량 pose로 world에 옮기면 slot node 위에 떨어져야 한다는 뜻이고, 표준적인 landmark factor입니다. 한 칸을 여러 pose에서 보기 때문에 그 pose들이 서로 맞춰집니다. 예를 들어 차량 pose로 옮긴 관측이 (20.3, 5.1)에 떨어지고 slot node가 (20.0, 5.0)에 있으면, 잔차 (0.3, 0.1)이 pose는 뒤로, 칸은 앞으로 밀어 둘이 만나게 합니다.

**3. Adjacent Error Term (AET).** 두 칸 k와 p 사이에 겁니다. Keyframe이 오면 그 안에서 관측된 칸을 둘씩 짝지어 확인하고, 두 관측 사이의 거리가 2.5 m 미만이면 이웃으로 봅니다. (Figure 4의 캡션은 "2 ≤ d ≤ 2.5이면 이웃"이라고 해서 본문의 "2.5 m 미만"보다 조금 좁습니다.)

```
E_adj(k, p) = (w_k + w_p) / 2  −  [ S_k(x, y) − S_p(x, y) ]
```

`w_k`는 칸 k의 entry edge 벡터입니다(Figure 4d의 노란 화살표. 길이는 칸의 폭이고 방향은 칸이 늘어선 방향입니다). 한 칸의 중점에서 옆 칸의 중점까지의 한 걸음이 평균 칸 폭과 같고 entry edge 방향을 향해야 한다는 뜻입니다. 걸음이 더 길면 틈이 있는 것이고, 짧으면 칸이 겹친 것이며, 방향이 다르면 칸이 비뚤어진 것입니다. 예를 들어 두 entry edge가 모두 (2.5, 0)이면 기대하는 걸음은 (2.5, 0)입니다. 지금 지도에서 두 중점이 (2.62, 0.10)만큼 떨어져 있다면 잔차는 (2.5, 0) − (2.62, 0.10) = (−0.12, −0.10)입니다. 12 cm의 틈을 메우고 10 cm의 옆 방향 어긋남을 없애라는 뜻입니다.

**4. Global Vertical Error Term (GVET).** 같은 이웃 쌍에 겁니다. 먼저 **global slot direction** `d_global`을 처음 관측한 칸 다섯 개의 entry edge 벡터 평균으로 정의합니다. 처음 다섯 개를 쓰는 이유는, 논문의 표현으로 SLAM이 초반에는 drift가 쌓이지 않아 비교적 정확하기 때문입니다.

```
E_vert(k, p) = min(  | [S_k(x, y) − S_p(x, y)] · d_global | ,
                     | [S_k(x, y) − S_p(x, y)] · d_global⊥ |  )
```

`d_global⊥`은 `d_global`을 90° 돌린 벡터이고 `·`는 내적입니다. 이웃한 두 칸을 잇는 벡터는 전역 방향과 정확히 나란하거나 정확히 직각이어야 한다는 뜻입니다. 두 벡터가 평행하면 수직 벡터와의 내적이 0이 되므로, 방향이 올바른 쌍이라면 두 값 중 하나가 0이 되고 `min`이 해당하는 경우를 고릅니다. 예를 들어 `d_global` = (1, 0)이라고 합시다(정규화하는지는 논문에 없어서 계산이 쉽게 단위 벡터로 두었습니다). 중점 사이 걸음이 (2.5, 0.2)인 쌍은 |2.5|와 |0.2|가 나오므로 오차는 0.2이고, optimizer는 0.2가 사라질 때까지 이 쌍을 돌립니다. 직각 방향 줄에 있어서 걸음이 (0.1, 2.5)인 쌍은 다른 쪽 항에서 0.1이 나옵니다.

왜 이웃한 쌍에만 걸까요? 논문에 따르면 일부 주차장에는 다른 칸과 평행하지 않은 비스듬한 칸이 있고, 그런 칸은 대개 따로 떨어져 있습니다. 그래서 모든 칸에 전역 규칙을 걸면 틀립니다.

두 term의 역할 분담은 논문의 표현으로 이렇습니다. GVET는 "긴 직선 주행에서 생기는 기울어짐과 뒤틀림을 크게 줄이고", AET는 "odometry의 누적 drift를 효과적으로 보정"합니다.

네 term 각각의 노이즈 가중치, 사용한 optimizer나 라이브러리, 그래프 전체를 최적화하는지 window만 최적화하는지는 논문에 없습니다.

### 5단계: 칸 갱신

Optimizer가 pose를 움직일 때마다, 그 pose로 계산해 둔 칸 위치는 낡은 값이 됩니다. 그래서 각 칸을 관측들의 가중 평균으로 유지하고, 칸 k의 관측 i마다 세 요소로 만든 가중치를 줍니다.

- `conf_bev`: 인식 network가 준 검출 confidence입니다.
- `dist_IC`: 칸에서 영상 중심까지의 픽셀 거리입니다. 논문은 중심에 가까운 칸일수록 카메라에 가깝고 더 선명하게 보인다고 설명합니다.
- `w_rp`: 과속방지턱을 넘을 때처럼 평면 가정이 깨지는 순간을 위한 각도 가중치입니다.

```
w_rp = exp( −10 · (|roll| + |pitch|) / 2 )
```

차가 많이 기울수록 그 순간의 BEV 영상을 덜 믿는다는 뜻입니다. 평지에서는 w_rp = 1입니다. 평균 기울기가 0.04 rad(약 2.3°)이면 w_rp = exp(−0.4) ≈ 0.67입니다. 논문은 단위를 밝히지 않았습니다. 도(°)라면 1°에서 가중치가 거의 0이 되므로 radian이라고 가정했습니다. Roll과 pitch를 어디서 얻는지도 나와 있지 않습니다. 그래프 자체는 3-DoF이므로 아마 odometry에서 가져올 것입니다.

세 요소는 실험으로 정했다는 계수로 합칩니다.

```
w(i, k) = 0.2 · conf_bev + 0.5 · dist_IC + 0.3 · w_rp
```

식을 인쇄된 그대로 읽으면 영상 중심에서 **멀수록** 가중치가 **커집니다**. 바로 위의 설명과 반대입니다. 여기서의 `dist_IC`는 이미 뒤집어서 정규화한 점수(중심에 가까울수록 1에 가까움)일 것이라고 보지만, 논문에는 그런 설명이 없습니다.

칸과 그 누적 가중치는 다음과 같이 갱신합니다.

```
S_k′ = [ S_k · w_k · (c_O − 1) + S_obs · w(i, k) ]  /  [ w_k · (c_O − 1) + w(i, k) ]
w_k′ = [ w_k · (c_O − 1) + w(i, k) ]  /  c_O
```

기존 추정값(평균 가중치 w_k인 이전 관측 c_O − 1개를 대표합니다)과 새 관측의 가중 평균입니다. 예를 들어 이전 관측 3개로 x = 12.00 m, 평균 가중치 0.8인 칸에, 영상 가장자리에서 보여 가중치가 0.4인 새 관측 12.10 m가 들어온다고 합시다. 새 x는 (12.00 · 2.4 + 12.10 · 0.4) / 2.8 ≈ 12.014 m입니다. 단순 평균이라면 2.5 cm 움직였을 칸이 1.4 cm만 움직입니다. 새 평균 가중치는 2.8 / 4 = 0.7입니다.

주행이 끝나면 칸과 나머지 semantic 정보를 point cloud로 바꿔 전역 지도로 저장합니다.

### 6단계: 재방문 시 SF-Loc으로 localization

주차장의 지도가 생기면 GCSLAM은 끄고 SF-Loc이 일합니다. 이제 칸은 추정하지 않고 pose만 추정합니다.

![Figure 5. SF-Loc의 factor graph. Pose node만 남습니다. 파란 사각형은 연속한 pose 사이의 odometry term입니다. 초록 사각형은 ICP term으로, pose 하나를 semantic ICP가 구한 절대 pose에 붙입니다. 모든 pose에 달리지는 않습니다(T2에는 없습니다). (논문 그림)](fig5.jpg)

**Semantic ICP.** 직전 pose를 기준으로 전역 지도에서 30 m × 30 m 크기의 local map을 잘라 냅니다. 현재 BEV segmentation 결과는 point cloud로 바꿉니다. 현재 점마다 kd-tree로 **같은 semantic label을 가진** 가장 가까운 지도 점을 찾고, 짝들을 가장 잘 정렬하는 강체 변환을 구하고, 수렴할 때까지 반복합니다. 결과는 지도 기준의 절대 pose `T_ICP(i)`입니다.

**그래프**(Figure 5)는 pose node, 앞과 같은 OET, 그리고 unary ICP term으로 이루어집니다.

```
E_ICP(i) = T_ICP(i) − T_node(i)
```

이 pose는 지도 registration이 알려 준 위치에 있어야 한다는 뜻입니다. "Unary"는 edge가 node 하나에만 닿는다는 뜻으로, 실외에서 GNSS 측정값이 하는 역할과 같습니다.

**안전장치 두 가지.** 논문은 unary edge가 강한 제약이고 segmentation에는 노이즈가 많다고 보고 그 영향을 제한합니다.

- ICP term은 **10 frame마다** 한 번만 추가합니다.
- **Jump detection**: ICP 결과가 직전 ICP 결과에서 **2 m** 넘게 떨어져 있으면 부정확하다고 보고 그 frame에는 term을 추가하지 않습니다.

두 정보는 서로를 보완합니다. ICP는 odometry의 느린 drift를 바로잡고, odometry는 ICP가 갑자기 튀는 것을 눌러 줍니다.

## 예시로 따라가기

**1부. 통로에서의 keyframe 하나.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 차가 폭 2.5 m인 칸들이 늘어선 줄을 따라 달립니다. 지도에는 이미 stable한 칸 A와 B가 있습니다.

| 이번 keyframe에서 일어나는 일 | 결과 |
|---|---|
| Pose 예측: 마지막 최적화 값 x = 10.0 m, odometry 한 걸음 0.5 m | T_i는 x = 10.5 m |
| 검출 1이 칸 B에서 0.3 m 떨어진 곳에 떨어짐 | d ≤ 1: B와 연결, B의 c_O 증가, B를 다시 가중 평균(5단계) |
| 검출 2가 가장 가까운 칸 B에서 2.45 m 떨어진 곳에 떨어짐 | d ≥ 2: 새 unstable 칸 C 생성, c_E = 1, c_O = 1 |
| 검출 3(젖은 바닥의 반사)이 A에서 1.4 m 떨어진 곳에 떨어짐 | 1 < d < 2: 버림 |
| 이 frame에서 B와 C가 2.45 m 간격으로 관측됨 | 2.5 m 미만이므로 이웃. B와 C 사이에 AET와 GVET 추가 |
| 최적화 | AET가 C를 B에서 정확히 한 칸 폭 떨어진 곳으로 당기고, GVET가 B→C 걸음을 전역 방향에 맞추며, RET가 두 관측이 모두 맞도록 pose를 당깁니다 |
| Keyframe 9개 뒤 C의 c_O = 10 | C가 stable이 됨 |

검출 3이 모든 칸에서 2.2 m 떨어진 곳에 떨어졌다면 unstable 칸이 되었다가, 두어 번 더 보이고는 c_E = 31에서 삭제되었을 것입니다.

**2부. 실제 지도.** Figure 7은 논문이 두 주차장에서 직접 보여 주는 비교입니다.

![Figure 7. 두 주차장의 전역 지도. 왼쪽 열: GCSLAM. 오른쪽 열: MOFISSLAM*(저자들이 직접 재구현하고 wheel 제약을 추가한 것). 위 행: Dataset 1(사각형 loop). 아래 행: Dataset 2(자유 주행). 청록색 사각형이 주차 칸입니다. 오른쪽 아래를 보세요. 칸의 줄이 부채꼴로 벌어지고 지도 전체가 돌아가고 찌그러져 있습니다. 왼쪽에서는 같은 줄이 곧고 서로 직각입니다. (논문 그림)](fig7.jpg)

- **Dataset 1**은 출발점으로 돌아오는 379 m짜리 사각형 loop입니다. MOFISSLAM\* 지도에서는 좌우의 칸 열이 기울어 있고 줄끼리 평행하지 않습니다. GCSLAM 지도에서는 네 변이 모두 곧습니다.
- **Dataset 2**는 출발점으로 돌아오지 않는 438 m 자유 주행입니다. 여기서는 baseline 지도가 눈에 띄게 뒤틀려 있습니다. 평행해야 할 줄들이 부채꼴로 벌어지고 가운데에서 칸이 뒤엉킵니다. Heading drift가 눈에 보이는 형태로 나타난 것입니다. GCSLAM 지도는 직사각형 배치를 유지합니다.

여기에 해당하는 숫자는 아래 mapping 표에 있습니다. Dataset 2에서 adjacent error가 4.279 cm에서 0.776 cm로 줄었습니다.

## 결과

**실험 구성.** 약 100 m × 80 m 크기의 지하 주차장 두 곳에서 저자들의 차량으로 기록했습니다(Figure 6). 지하에는 GNSS가 없어서 ground truth는 LiDAR odometry인 LeGO-LOAM으로 만들었습니다. 기존 주차장 SLAM은 코드가 공개되어 있지 않아서, tracking은 공개된 범용 시스템과 비교합니다. DM-VIO(visual-inertial), ORB-SLAM3, VIW(GCSLAM이 입력으로 쓰는 바로 그 visual-inertial-wheel odometry), Ground-Fusion(wheel을 융합하는 지상 차량용 SLAM)입니다. 학습 기반 SLAM은 Jetson에서 돌릴 수 없어서 뺐다고 합니다.

![Figure 6. 왼쪽: 시험 차량. 지붕의 LiDAR는 ground truth용으로만 씁니다. 오른쪽: 전방 카메라로 본 주차장. 똑같이 생긴 기둥과 반사가 심한 바닥이 보입니다. 작은 사진은 전방 카메라의 장착 위치입니다. (논문 그림)](fig6.jpg)

**Metric.** **ATE RMSE**는 trajectory 전체의 위치 오차를 ground truth와 비교한 제곱평균제곱근이고 단위는 미터입니다. 이 논문의 **NEES**는 RMSE를 trajectory 길이로 나눈 백분율, 즉 drift 비율입니다. (보통 NEES는 covariance의 일관성을 보는 지표를 가리키는데, 여기서는 그 뜻이 아닙니다.)

**첫 방문 시의 tracking (논문 Table I)**

| 방법 | Dataset 1 (379 m): RMSE m / NEES % | Dataset 2 (438 m): RMSE m / NEES % |
|---|---|---|
| DM-VIO | 실패 | 실패 |
| ORB-SLAM3 | 13.130 / 3.462 | 실패 |
| VIW | 4.926 / 1.299 | 12.04 / 2.747 |
| Ground-Fusion | 4.342 / 1.145 | 6.387 / 1.457 |
| **GCSLAM** | **1.846 / 0.487** | **2.286 / 0.522** |

**Mapping (논문 Table II).** **Slot Width Error**(SWE)는 지도에 있는 칸의 평균 폭과 실제 칸 폭의 차이입니다. **Adjacent Error**(AE)는 metric으로 표에 나오지만 본문에 정의가 없습니다. 이름으로 보면 이웃한 칸 사이의 틈이나 겹침을 재는 값입니다.

| 방법 | Dataset 1: SWE cm / AE cm | Dataset 2: SWE cm / AE cm |
|---|---|---|
| MOFISSLAM\* | 0.703 / 4.224 | 1.729 / 4.279 |
| **GCSLAM** | **0.044 / 2.146** | **0.492 / 0.776** |

**저장된 지도에서의 localization (논문 Table III).** 여기서의 ground truth는 LiDAR가 아니라 GCSLAM의 trajectory입니다.

| 방법 | Dataset 1: RMSE m / NEES % | Dataset 2: RMSE m / NEES % |
|---|---|---|
| ICP (semantic 없음) | 2.593 / 0.688 | 실패 |
| Semantic ICP | 2.055 / 0.545 | 2.124 / 0.498 |
| **SF-Loc** | **2.013 / 0.534** | **1.925 / 0.451** |

**Ablation (정성적 비교만 있음).**

![Figure 8. 열마다 모듈 하나를 뺐습니다. 위 행이 뺀 결과, 아래 행이 넣은 결과입니다. (a) Adjacent Error Term이 없으면 칸이 겹치고 서로 기댑니다. (b) Unstable slot 필터가 없으면 겹치는 칸이 더 생깁니다. (c) Global Vertical Error Term이 없으면 긴 줄이 서서히 기울면서 비스듬한 두 줄로 갈라집니다. (논문 그림)](fig8.jpg)

표를 읽는 법은 다음과 같습니다.

- **공정한 비교 대상은 VIW입니다.** GCSLAM은 VIW의 pose를 받아 그 위에 칸 그래프를 얹습니다. 그 한 단계로 오차가 Dataset 1에서 4.926 m에서 1.846 m로(63% 감소), Dataset 2에서 12.04 m에서 2.286 m로(81% 감소) 줄어듭니다. Semantic 제약으로 얻는 효과가 이만큼입니다.
- **나머지 중 가장 좋은 Ground-Fusion과 비교하면** 오차가 57%와 64% 낮습니다.
- **DM-VIO는 둘 다, ORB-SLAM3는 하나에서 실패합니다.** 논문은 DM-VIO의 실패를 wheel encoder가 없기 때문이라고 설명합니다. 실내에서 카메라는 믿기 어렵고, 바닥이 평평하고 미끄러짐이 거의 없어 wheel이 정확하다는 것입니다.
- **표기 실수가 하나 있습니다.** 본문은 baseline 목록에 ORB-SLAM2를 적었지만 Table I과 그 설명은 ORB-SLAM3입니다.
- **AVP-SLAM과의 비교는 간접적입니다.** 논문은 자신의 0.487%를 AVP-SLAM의 1.33%와 견주지만, 1.33%는 AVP-SLAM 논문이 다른 주차장에서 보고한 값입니다.
- **Mapping 숫자는 센티미터 단위이고 작습니다.** 평균 칸 폭 오차가 0.044 cm라는 것은 지도의 **scale**이 맞다는 뜻입니다. 모든 칸이 1 mm 안에 있다는 뜻은 아닙니다. 칸마다 양쪽으로 틀려도 평균은 상쇄될 수 있습니다.
- **SF-Loc이 semantic ICP보다 나아진 폭은 크지 않습니다.** 2.055 → 2.013 m(2%), 2.124 → 1.925 m(9%)입니다. 큰 차이는 일반 ICP에서 semantic ICP로 갈 때 생깁니다. Dataset 2에서 실패하던 것이 2.124 m가 됩니다. 논문은 일반 ICP의 실패 원인을 지도가 sparse한 영역에서 수렴하지 못한 것으로 설명합니다.
- **계산이 조금 맞지 않습니다.** Table III의 RMSE를 379 m와 438 m로 나누면 인쇄된 NEES가 나오지 않습니다(예: 1.925 / 438 = 0.44%인데 0.451%로 인쇄). 인쇄된 값은 대략 377 m와 427 m에 맞습니다. Localization 주행의 길이가 조금 달랐던 것으로 보이지만 논문에 설명은 없습니다.
- **Ablation에는 숫자가 없습니다.** Figure 8은 각 모듈이 지도에 주는 효과를 분명히 보여 주지만, term 하나를 뺐을 때의 ATE나 AE를 적은 표는 없습니다.

## 한계

논문에는 한계를 다룬 절이 없습니다. 아래는 우리가 본 것입니다.

- **미터 수준이지 주차 수준이 아닙니다.** RMSE 1.8–2.3 m는 baseline보다는 좋지만, 칸에 들어가려면 그 10분의 1 정도가 필요합니다. SF-Loc의 2 m도 마찬가지입니다.
- **Ground truth 자체가 odometry입니다.** LeGO-LOAM도 주차장에서 drift합니다. 그 정확도가 얼마인지, loop closure (루프 폐합)를 켰는지 논문은 말하지 않습니다.
- **SF-Loc은 GCSLAM을 기준으로 채점됩니다.** Ground truth가 GCSLAM의 trajectory이고 localization에 별도의 주행을 썼는지도 나와 있지 않으므로, Table III은 실제 정확도라기보다 mapping 주행과 얼마나 일치하는지를 잰 값에 가깝습니다. 지도를 만든 trajectory와 2 m나 차이가 난다는 것은 의외로 큰 값인데 논문은 이를 다루지 않습니다.
- **명시적인 loop closure가 없습니다.** 방법 어디에도 차가 아는 곳에 돌아왔음을 알아채는 장치가 없습니다. "Globally consistent"는 칸 제약에서 나옵니다. 예전에 본 칸을 다시 보는 것이 도움이 되려면 drift가 1 m 미만이어야 합니다. 1–2 m이면 관측을 버리고, 2 m를 넘으면 칸이 중복으로 생깁니다(association 규칙을 우리가 해석한 것입니다).
- **주차장 두 곳, 주행 두 번입니다.** 두 주차장의 크기가 비슷하고, 각각 한 번만 달렸으며, 조명이나 주차 대수를 바꿔 반복한 실험이 없습니다.
- **손으로 정한 기준값이 많습니다.** 1 m, 2 m, 2.5 m, 관측 10회, keyframe 31개, 가중치 0.2 / 0.5 / 0.3, 각도 가중치의 계수 10이 모두 손으로 맞춘 값이고, 이 주차장의 칸 크기와 이 검출기에 묶여 있습니다.
- **평평한 단층만 다룹니다.** Pose가 3-DoF입니다. 층 사이의 경사로나 여러 층에 걸친 지도는 모델 밖에 있습니다.
- **배치에 대한 가정이 있습니다.** GVET는 줄들이 처음 다섯 칸과 평행하거나 수직이라고 가정합니다. 줄이 곡선이거나 두 구역이 어중간한 각도로 만나는 주차장에서는 지도가 틀린 방향으로 당겨질 것입니다.
- **빠진 세부 사항이 많습니다.** Factor 가중치, optimizer, keyframe 간격, 인식 정확도가 없고, "real-time"이라는 주장을 뒷받침하는 실행 시간도 없습니다. 코드도 없습니다.

## 궁금할 만한 질문

**Q. Loop closure가 없는데 지도가 어떻게 "globally consistent"한가요?**
논문은 주차장 전체에 걸쳐 칸이 정렬되어 있고 뒤틀리지 않은 지도를 그렇게 부릅니다. 이를 만드는 것은 이웃한 칸 쌍마다 작용하는 AET와 GVET이고, global direction이 heading의 공통 기준이 됩니다. 그 결과 지도의 **모양**이 바로잡힙니다. 줄이 곧고 서로 직각을 유지합니다. 다만 통로 방향으로 생긴 위치 오차는 이것만으로 없어지지 않고, 남은 오차가 여전히 2 m 안팎인 이유 중 하나가 여기에 있다고 봅니다. 이 부분은 우리의 해석이고, 논문은 두 종류의 오차를 구분하지 않습니다.

**Q. 칸 다섯 개로 정한 방향이 왜 그렇게 큰 효과를 내나요?**
지도를 휘게 하는 것이 heading drift이기 때문입니다. Heading이 2° 틀어져도 가까이에서는 티가 나지 않지만 100 m 뒤에서는 점이 옆으로 3.5 m 옮겨집니다. Global direction은 drift가 아직 쌓이지 않았다고 보는 출발 직후에 한 번 재고, 그 뒤로 모든 이웃 쌍을 이 방향과 비교합니다. 바닥의 페인트로 만든 지도용 나침반인 셈입니다. 위험도 분명합니다. 처음 다섯 칸의 검출이 나쁘면 지도 전체가 그 오차를 물려받습니다.

**Q. 아는 칸에서 1–2 m 떨어진 관측을 왜 쓰지 않고 버리나요?**
칸 폭이 2.5 m 안팎이므로, 중점이 가장 가까운 칸의 중점에서 1.5 m 떨어진 검출은 그 칸과 거의 절반이 겹칩니다(Figure 4c). 실제 칸이 그 자리에 있을 수는 없으니 검출기나 현재 pose 중 하나가 틀린 것이고, 어느 쪽이든 지도에 넣으면 안 됩니다. 대신 pose가 1–2 m drift한 상태에서는 올바른 검출까지 함께 버려집니다.

**Q. GCSLAM과 SF-Loc은 왜 별개의 시스템인가요?**
Mapping과 localization은 미지수가 다릅니다. 첫 방문에서는 칸의 위치를 모르므로 칸이 node여야 합니다. 재방문에서는 지도가 고정되어 있으므로 그래프에 pose만 있으면 되고, 지도에 대한 registration을 절대 측정값으로 씁니다. 논문은 두 번째 시스템이 장면에 대한 사전 지식을 쓰기 때문에 보통 더 정확하고 빠르다고 말합니다. 다만 두 시스템 어느 쪽도 속도를 보고하지 않습니다.

**Q. 측정이 많을수록 좋을 텐데 왜 ICP 결과를 10 frame마다만 넣나요?**
Unary edge는 pose를 절대 위치에 고정하므로, 틀린 값이 들어오면 trajectory 전체가 끌려갑니다. 그리고 semantic segmentation에는 노이즈가 많습니다. ICP를 드물게 쓰고 2 m 넘게 튄 결과를 버리면, 짧은 구간의 움직임은 odometry가 맡고 긴 구간의 drift는 ICP가 없애는 구조가 됩니다. 이 절충이 최선인지는 확인되지 않았습니다. 다른 간격으로 한 실험이 없습니다.

**Q. 직접 구현하려면 무엇이 필요한가요?**
Calibration된 surround-view 카메라와 BEV 합성, 노면 표시 segmentation과 칸의 entry edge를 출력하는 network, keyframe마다 pose를 주는 odometry, 그리고 factor graph 라이브러리입니다. Error term 네 개와 칸 관리 로직은 이 글만 보고도 쉽게 짤 수 있습니다. 직접 찾아야 하는 것은 term별 노이즈 가중치, keyframe 간격, 그리고 `dist_IC`의 실제 정의입니다.

**Q. 주차장이 차로 가득 차 있어도 동작하나요?**
실험 영상에 차가 주차된 칸이 보이고, 방법은 주차된 차가 가리지 않는 entry edge만 씁니다. 하지만 논문은 주차 대수를 밝히지 않았고 그에 따라 결과를 나눠 보여 주지도 않아서 직접적인 근거는 없습니다.

## 실전 관점

**주차 스택에서의 위치.** AVP planner 아래에 놓이는 mapping·localization 층이고, 센서 구성이 양산차와 같습니다. 출력도 주차 planner가 입력으로 필요로 하는 바로 그것입니다. TargetTree-RRT\*(T-ASE 2022) 같은 target-tree planner는 목표 pose에서 거꾸로 target tree를 만드는데, 그 목표 pose가 곧 지도 속 칸의 위치와 방향입니다. "칸 k: 중점, 방향, 폭"을 저장하는 지도라면 그대로 넘겨줄 수 있고, 주차 도로를 모두 도는 Rural Postman 경로는 첫 방문 때 지도를 만드는 주행이 될 수 있습니다. Weighted GICP를 쓰는 AVM visual SLAM(Sensors 2023)과도 맞닿아 있습니다. 그 논문은 제목 그대로 AVM distortion error를 점 단위의 weighted GICP로 다룹니다. 이 논문은 distortion을 칸 단위에서, 영상 중심까지의 거리와 roll/pitch로 만든 가중치로 다룹니다. 같은 고민을 두 가지 크기에서 푼 것이어서 함께 쓸 수 있습니다.

**실제 차에서 문제가 될 부분.**

- **마지막 1 m의 정확도.** RMSE 1.8–2.3 m면 차를 맞는 통로까지는 데려가지만 칸 안에 넣지는 못합니다. 마지막 접근은 여전히 지도상의 pose가 아니라 차 기준으로 직접 검출한 칸에 의존해야 합니다.
- **Loop closure가 없습니다.** 실제 주차장에서는 차가 같은 통로를 여러 번 돕니다. Place recognition (장소 인식) 단계가 없으면, 돌아왔을 때 drift가 2 m를 넘는 순간 칸이 중복으로 생깁니다. 반복되는 기둥과 선이 있는 곳이 바로 이 부분을 조심해야 하는 곳입니다.
- **경사로와 여러 층.** 3-DoF 단일 평면 지도로는 B1과 B2를 표현할 수 없습니다. 각도 가중치는 경사에서의 관측을 **덜 믿게** 할 뿐 경사 자체를 모델링하지는 않습니다.
- **칸 크기.** 이웃 판정 범위 2–2.5 m는 한 가지 칸 폭에 맞춰져 있습니다. 일반 칸 옆의 넓은 칸(장애인용, 가족용)은 범위를 벗어나 AET도 GVET도 걸리지 않습니다.
- **닳은 페인트와 젖은 바닥.** 모든 것이 BEV 검출기에 달려 있는데 논문은 그 정확도를 한 번도 보고하지 않습니다.
- **동적 객체.** 움직이는 차와 보행자에 대한 언급이 없습니다. 노면 표시는 영상 feature보다 영향을 덜 받지만, 표시가 가려지는 문제는 남습니다.

**일주일 안에 해 볼 실험.** AVM 영상, wheel odometry, LiDAR ground truth가 있는 주차장 로그 하나를 고릅니다. 기존 칸 검출기를 돌린 뒤 factor graph 라이브러리로 작은 pose graph를 만듭니다. Odometry factor, 칸 registration factor, 그리고 위에 적은 AET와 GVET를 넣습니다. 네 가지 설정, 즉 odometry만, + RET, + AET, + GVET에 대해 ATE와 slot width error, adjacent error를 보고합니다. 이 논문에 없는 숫자 ablation이 나옵니다. 이어서 처음 다섯 칸에 노이즈가 있을 때 `d_global`이 얼마나 틀어지는지 확인합니다.

**논문 아이디어.** 빈자리가 세 군데 보입니다. (1) **반복적인 주차장에서의 칸 단위 loop closure**. 몇 미터 drift한 뒤 다시 본 칸의 줄을 맞는 줄과 연결하는 문제입니다. 최근접 매칭은 실패하고 옆 줄이 똑같이 생겼습니다. 칸의 배열 패턴에 대한 robust 또는 certifiable한 association이라면 분명한 기여가 됩니다. (2) **AVM 칸 관측의 근거 있는 관측 모델**. 손으로 맞춘 0.2 / 0.5 / 0.3 가중치를 BEV 투영 기하에서 유도한 covariance로 바꿉니다. Weighted GICP 방식의 distortion 가중치를 쓸 수 있는 자리입니다. (3) **Planner가 견딜 수 있는 지도 오차**. Continuous-curvature planner가 지도를 목표로 쓸 때 칸 지도의 오차(SWE, AE, heading)가 최종 주차 오차로 어떻게 이어지는지 측정합니다. SLAM과 planning을 잇는 주제이고, 이 계열 논문 어디에도 그 결과는 없습니다.

## 용어 정리

- **AVP (automated valet parking)**: 차가 주차장 입구에서 칸까지 스스로 주행해 주차하는 기능.
- **BEV / AVM 영상**: Surround-view fisheye 카메라 영상을 이어 붙인 위에서 본 영상. 평평한 바닥 위의 점에만 정확합니다.
- **Entry edge**: 주차 칸에서 통로 쪽으로 열린 변. 논문은 이 변의 중점과 방향으로 칸을 표현합니다.
- **Slot node**: 칸 하나의 entry edge 중점의 3-DoF pose를 담는 factor graph 변수.
- **RET (Registration Error Term)**: 관측한 칸을 차량 pose로 world에 옮기면 그 칸의 slot node 위에 떨어져야 한다는 제약.
- **AET (Adjacent Error Term)**: 이웃한 두 칸 사이의 걸음이 평균 entry edge 벡터와 같아야 한다는 제약.
- **GVET (Global Vertical Error Term)**: 이웃한 두 칸 사이의 걸음이 global slot direction과 평행하거나 수직이어야 한다는 제약.
- **Semantic ICP**: 같은 semantic class의 점끼리만 짝짓는 ICP.
