> **TL;DR** LIO-SAM은 LiDAR odometry, IMU preintegration, GPS, loop closure를 factor graph 하나에 넣고 iSAM2로 점진적으로 최적화합니다. 새 keyframe을 최근 keyframe 몇 장으로 만든 작은 지도에만 맞추기 때문에 노트북 CPU에서도 실시간으로 돌아갑니다. 캠퍼스 1.4 km를 걸어 출발점으로 돌아왔을 때의 오차는 0.12 m입니다. GPS와 loop closure를 뺀 경우는 9.44 m, LOAM은 192 m입니다.

> **고전인 이유:** Factor graph를 오픈소스 LiDAR-inertial SLAM의 기본 구조로 자리 잡게 했고, 공개된 ROS 코드는 가장 많이 쓰이는 출발점 가운데 하나가 되었습니다. "센서가 하나 늘면 factor가 하나 는다"는 생각은 이제 LiDAR 융합의 기본 사고방식입니다.

| 한눈에 보기 | |
|---|---|
| **과제** | 추정기를 다시 설계하지 않고도 GPS와 loop closure까지 받아들일 수 있는 실시간 LiDAR-inertial SLAM |
| **입력 → 출력** | 3D LiDAR scan + IMU (+ 선택적으로 GPS) → 로봇 trajectory(keyframe마다 pose, 속도, IMU bias)와 point cloud 지도 |
| **핵심 아이디어** | Keyframe 위에 factor graph 하나를 만듭니다. LiDAR는 최근 keyframe 25장에만 scan matching한 상대 pose로 들어가므로, 지도가 커져도 비용이 늘지 않습니다 |
| **실험 환경** | VLP-16으로 직접 모은 데이터셋 다섯 개. Handheld(0 m, 801 m, 1,437 m), 지상 로봇(2,898 m), 보트(19,065 m). 노트북 CPU |
| **대표 결과** | End-to-end error 0.12 m(Campus), 0.04 m(Park), 0.17 m(Amsterdam). LOAM은 192 m, 122 m, 실패. Scan당 42–101 ms |
| **코드** | 오픈소스: github.com/TixiaoShan/LIO-SAM |

## 왜 이 논문인가

주차장 지도를 만드는 차에는 LiDAR, IMU, 휠 encoder, 카메라가 달려 있고, 실외에서는 GNSS도 쓸 수 있습니다. 센서마다 잘하는 일과 못하는 일이 다릅니다. 실제로 중요한 문제는 이 센서들을 어떻게 엮느냐입니다. 센서들이 서로를 보정해야 하고, 내년에 센서를 하나 추가하더라도 추정기를 처음부터 다시 짜는 일은 없어야 합니다.

LIO-SAM 이전에 널리 쓰인 LiDAR 시스템은 LOAM이었습니다. 국소적으로는 정확하지만 모든 것을 global voxel map 하나에 저장합니다. 이 구조에서는 loop closure (루프 폐합)나 GPS를 추가하기 어렵고, 지도가 촘촘해질수록 최적화가 느려지며, 오래 주행하면 drift가 쌓입니다.

LIO-SAM은 LiDAR 파이프라인을 **factor graph** 위에 다시 구성했습니다. 요즘 LiDAR-inertial SLAM 시스템이 어떻게 짜여 있는지 이해하고 싶다면 가장 먼저 읽을 논문입니다.

![Figure 2. 데이터셋 수집에 쓴 세 가지 플랫폼입니다. (a) Velodyne VLP-16을 단 handheld 장치, (b) 지상 로봇 Clearpath Jackal, (c) 전기 보트. 세 플랫폼 모두에서 같은 시스템이 돌아갑니다. (논문 그림)](fig6.jpg)

Figure 2를 보면 저자들이 왜 robustness를 중요하게 여기는지 알 수 있습니다. 같은 센서 상자를 손에 들고 흔들고, 서스펜션 없는 로봇에 실어 진동시키고, 보트에 실어 다리 밑을 지나갑니다.

## 먼저 알아둘 것

- **LOAM 방식의 scan matching.** Scan마다 roughness 점수를 계산해 **edge** 점(날카로운 모서리)과 **planar** 점(평평한 면)을 고릅니다. Edge 점은 지도의 선에, planar 점은 지도의 평면에 대응시키고, 이 거리들이 작아지는 pose를 최적화로 찾습니다. 모든 점을 쓰는 것보다 계산량이 훨씬 적습니다.
- **IMU와 bias.** IMU는 각속도와 가속도를 초당 수백 번 측정합니다. 이를 적분하면 움직임이 나오지만, 측정값에는 **bias**라고 부르는 천천히 변하는 offset이 섞여 있습니다. Bias를 보정하지 않으면 적분한 위치가 몇 초 만에 크게 틀어집니다. 가속도계 offset이 0.05 m/s²뿐이어도 10 s 뒤에는 위치 오차가 ½ · 0.05 · 10² = 2.5 m가 됩니다.
- **IMU preintegration.** 두 시점 사이의 IMU 측정값 전체를 상대 운동 하나(ΔR, Δv, Δp)로 압축하는 방법입니다. 그러면 최적화에서는 수백 개의 샘플 대신 제약 하나만 다루면 됩니다.
- **Factor graph.** 추정 문제를 그림으로 나타낸 것입니다. **Node**는 구하려는 미지수이고, 여기서는 선택한 시점의 로봇 state입니다. **Factor**는 node들을 서로 묶거나 node 하나를 고정하는 측정값입니다. Graph를 푼다는 것은 모든 factor와 가장 잘 맞는 state를 찾는다는 뜻입니다. 논문은 이를 maximum a posteriori (MAP) 문제라고 부르고, Gaussian noise를 가정하면 nonlinear least squares 문제가 됩니다.
- **Smoothing과 filtering.** Filter(Kalman filter 등)는 현재 state만 유지하고 과거를 고칠 수 없습니다. Smoother는 trajectory 전체를 문제 안에 남겨 두므로, loop closure처럼 지금 들어온 측정값으로 10분 전의 pose까지 고칠 수 있습니다. 제목의 "SAM"은 smoothing and mapping의 줄임말입니다.
- **Loop closure와 drift.** Odometry (주행 거리 추정)는 작은 오차를 계속 더해 가므로 추정값이 서서히 drift합니다. 로봇이 전에 지나간 장소를 알아보면 "지금"과 "그때" 사이에 제약을 추가할 수 있고, 그러면 trajectory 전체가 바로잡힙니다.

## 문제

| 접근 | 방식 | 한계 |
|---|---|---|
| LiDAR만 사용 | 연속한 scan끼리 맞춥니다 | Scan 하나에 0.1 s가 걸려 센서가 움직이면 point cloud가 휘어집니다. 휘어진 point cloud를 맞추면 drift가 커집니다. |
| Loosely coupled (LOAM, LeGO-LOAM) | IMU로 scan을 deskewing하고 초기값을 얻습니다 | IMU가 최적화에 들어가지 않아 LiDAR로 IMU bias를 보정할 수 없습니다. Global voxel map 하나를 쓰기 때문에 loop closure와 GPS를 추가하기 어렵습니다. |
| EKF를 쓴 loosely coupled | Filter가 LiDAR, IMU, 필요하면 GPS까지 융합합니다 | 여전히 loosely coupled입니다. 논문은 tightly coupled 쪽이 대체로 더 정확하다고 봅니다. |
| Tightly coupled filter (R-LINS) | Error-state Kalman filter가 state를 재귀적으로 보정합니다 | 다른 센서가 없어 오래 주행하면 drift합니다. |
| 모든 데이터를 쓰는 tightly coupled (LIOM) | LiDAR와 IMU 측정값 전체를 함께 최적화합니다 | 너무 느립니다. 저자들의 실험에서 실시간의 약 0.6배 속도였습니다. |

표에 나온 두 용어를 정리하고 넘어가겠습니다. **Loosely coupled**는 센서마다 따로 추정한 뒤 결과를 합치는 방식입니다. **Tightly coupled**는 센서들을 하나의 최적화 안에 함께 넣는 방식입니다. 그래야 LiDAR가 IMU의 bias를 알려 주는 식의 상호 보정이 가능합니다.

논문은 세 가지를 동시에 얻으려 합니다. Tightly coupled 구조, 실시간 속도, 그리고 절대 측정값과 loop closure를 쉽게 추가할 수 있는 구조입니다.

## 핵심 아이디어

문제 전체를 graph 하나로 다루고, 그 graph를 작게 유지합니다.

- **Node** 하나는 keyframe 시점의 로봇 state x = (회전 R, 위치 p, 속도 v, IMU bias b)입니다.
- **Factor** 하나는 센서 하나에서 나온 제약입니다. 센서를 추가하는 일은 factor 종류를 하나 추가하는 일일 뿐입니다.
- 속도를 위해 LiDAR의 점들을 graph에 그대로 넣지 않습니다. 작은 local map에 대해 scan matching을 먼저 수행하고, 그 결과인 상대 pose 하나만 graph에 넣습니다.

**비유.** State를 구슬, factor를 용수철이라고 생각해 봅시다. IMU 용수철과 LiDAR 용수철이 이웃한 구슬을 차례로 잇습니다. GPS 용수철은 구슬 하나를 벽에 박힌 못에 묶습니다. Loop closure 용수철은 구슬 하나를 한참 전의 구슬과 잇습니다. 뻣뻣한 용수철은 믿는 측정값이고, 무른 용수철은 덜 믿는 측정값입니다. 손을 놓으면 목걸이는 모든 용수철이 가장 덜 늘어나는 모양으로 자리를 잡습니다. 그 모양이 추정한 trajectory입니다.

![Figure 1. Factor graph입니다. 원 x는 keyframe 시점의 로봇 state입니다. 주황색 호는 IMU preintegration factor이고, 위쪽의 주황색 눈금으로 표시된 수많은 IMU 측정값으로 만듭니다. 초록색 선은 LiDAR odometry factor입니다. 노란색 GPS factor는 x3을 절대 위치에 고정합니다. 검은색 loop closure factor는 x(i+1)을 x3과 잇습니다. 점선 상자는 새 keyframe을 맞출 대상인 sub-keyframe들입니다. (논문 그림)](fig1.jpg)

Figure 1은 아래에서 위로 읽으면 됩니다. 맨 아래 줄은 들어오는 LiDAR frame입니다. 진한 마름모가 keyframe으로 남긴 것이고, 그 사이의 흐린 마름모는 버린 frame입니다. Keyframe마다 위쪽의 state node x로 화살표가 이어집니다. 이웃한 두 node 사이에는 항상 factor가 정확히 두 개 있습니다. 주황(IMU) 하나와 초록(LiDAR) 하나입니다. 점선 상자는 각 keyframe을 무엇에 맞췄는지 보여 줍니다. F_(i+1)의 경우 window F_(i−n) … F_i입니다. GPS와 loop closure는 가끔 추가되는 factor입니다.

| | LOAM | LIO-SAM |
|---|---|---|
| IMU | Deskewing과 초기값에만 사용 | Graph 안의 factor이고, bias까지 추정 |
| Matching에 쓰는 지도 | Global voxel map 하나 | 최근 keyframe 25장 |
| 과거 pose | 한 번 계산하면 고정 | Factor가 들어올 때마다 다시 최적화 |
| GPS, loop closure | 추가하기 어려움 | 각각 factor 하나 추가 |

## 작동 방식

```flow
1. IMU 적분 | Scan 사이의 IMU 측정값으로 움직임을 예측합니다. 이 예측으로 scan을 deskewing하고 초기값으로도 씁니다.
2. Feature 추출 | Roughness를 기준으로 scan에서 edge 점과 planar 점을 고릅니다.
3. Keyframe 판단 | Pose가 1 m 또는 10° 넘게 변했을 때만 scan을 남기고, 아니면 버립니다.
4. Sub-keyframe에 matching | 최근 keyframe 25장으로 만든 local map에 keyframe을 맞춥니다. 그 결과가 LiDAR odometry factor입니다.
5. 나머지 factor 추가 | IMU preintegration은 항상, GPS는 추정이 불확실할 때, loop closure는 과거 state가 15 m 안에 있을 때 추가합니다.
6. iSAM2로 최적화 | 모든 state와 IMU bias를 갱신합니다. 새 bias는 1번으로 되돌아갑니다.
```

Keyframe마다 구하려는 미지수는 다음 state입니다.

```
x = [ R, p, v, b ]
```

R은 자세(회전 행렬), p는 위치, v는 속도, b는 IMU bias(gyroscope용 하나, accelerometer용 하나)입니다. Pose는 T = [R | p]입니다. 로봇 body frame B는 IMU frame과 같다고 가정하고, W는 world frame입니다.

### 1단계: IMU 적분

**입력:** gyroscope와 accelerometer의 raw 측정값, 현재 bias 추정값. **출력:** 움직임 예측(세 가지 용도로 사용)과, keyframe 쌍마다 preintegration factor 하나.

**센서 모델.**

```
ω̂ = ω + b_ω + n_ω
â = R_BW · (a − g) + b_a + n_a
```

Gyroscope 측정값 ω̂는 실제 각속도에 천천히 변하는 bias와 white noise가 더해진 값입니다. Accelerometer 측정값 â는 실제 가속도에서 중력 g를 뺀 값을 R_BW로 world에서 body frame으로 회전시킨 뒤 bias와 noise를 더한 값입니다. 측정값 안에 중력이 들어 있기 때문에 자세 오차가 곧바로 위치 오차가 됩니다. 추정 자세가 1°만 기울어도 중력 가운데 약 0.17 m/s²가 수평축으로 새어 들어옵니다(9.81 · sin 1°, 우리가 계산한 값).

**적분.** 짧은 시간 Δt 동안 각속도와 가속도가 일정하다고 가정합니다.

```
v ← v + g·Δt + R·(â − b_a)·Δt
p ← p + v·Δt + ½·g·Δt² + ½·R·(â − b_a)·Δt²
R ← R · exp( (ω̂ − b_ω)·Δt )
```

Bias를 빼고, 가속도를 world frame으로 회전시키고, 중력을 다시 더한 뒤, 한 번 적분해 속도를, 두 번 적분해 위치를 구합니다. 자세는 bias를 뺀 각속도만큼 진행시킵니다. (논문 식에 있는 noise 항은 여기서 뺐습니다. Noise는 알 수 없는 값이고 불확실성으로 반영됩니다.)

**Preintegration.** Keyframe i와 j 사이에는 IMU 샘플이 수백 개 있습니다. 이를 keyframe i의 좌표계에서 본 상대 운동 하나로 요약합니다.

```
ΔR_ij = R_iᵀ · R_j
Δv_ij = R_iᵀ · ( v_j − v_i − g·Δt_ij )
Δp_ij = R_iᵀ · ( p_j − p_i − v_i·Δt_ij − ½·g·Δt_ij² )
```

ΔR은 body가 얼마나 돌았는지입니다. Δv는 속도 변화에서 중력의 영향을 뺀 값입니다. Δp는 위치 변화에서 "관성으로 간 거리" v_i·Δt와 중력 항을 모두 뺀 값입니다. 이렇게 남은 양은 i와 j 사이의 IMU 측정값에만 의존하고, i 시점에 로봇이 어디에 있었는지, 어느 쪽을 향했는지와는 무관합니다. 그래서 한 번만 계산해 두면 최적화가 x_i를 계속 바꾸는 동안에도 다시 쓸 수 있습니다. 논문은 이 방법을 Forster et al.에서 가져왔고, 유도 과정은 그 논문을 참고하라고 합니다.

**같은 블록의 세 가지 용도.**

- x_i와 x_j를 잇는 **factor**가 됩니다. 두 state는 (ΔR, Δv, Δp)와 맞아야 합니다.
- LiDAR scan을 **deskewing**합니다. 논문은 "nonlinear motion model"을 가정하고, 0.1 s 동안 sweep하는 사이의 센서 움직임을 raw IMU 측정값으로 추정합니다.
- Scan matching의 **초기값** T̃_(i+1)을 줍니다.

### 2단계: Feature 추출

**입력:** deskewing한 scan 하나. **출력:** LiDAR frame F = {F_e, F_p}. Body frame에서 표현한 edge 점 집합과 planar 점 집합입니다.

점마다 작은 이웃 영역에서 **roughness** 값을 계산합니다. 값이 큰 점은 edge, 작은 점은 planar입니다. 논문에는 식이 없고, LOAM을 참고하라고 합니다(range image를 쓰는 경우는 LeGO-LOAM). LOAM의 방식으로 말하면 이렇습니다. 같은 scan ring 위에서 한 점을 이웃 점들과 비교합니다. 평평한 벽에서는 왼쪽 이웃과 오른쪽 이웃이 그 점을 중심으로 균형을 이룹니다. 모서리에서는 그렇지 않습니다.

모든 점이 아니라 feature를 쓰는 이유는 계산량입니다. 고른 일부만 맞추는 편이 전체 point cloud를 맞추는 것보다 훨씬 쌉니다. 논문은 LOAM의 feature matching을 고른 이유로 계산 효율과 robustness를 명시합니다.

### 3단계: Keyframe 판단

**입력:** 새 frame과 예측 pose. **출력:** 남길지 버릴지의 결정.

직전 state x_i와 비교해 pose가 **1 m 또는 10°** 넘게 변했을 때만 frame을 keyframe F_(i+1)로 삼고 state node x_(i+1)을 새로 만듭니다. 그 사이의 frame은 버립니다.

이유는 논문에 나와 있습니다. 모든 LiDAR frame으로 factor를 계산해 graph에 넣는 것은 계산량 면에서 감당할 수 없습니다. Keyframe을 쓰면 graph가 sparse하게 유지되고 지도가 필요 이상으로 촘촘해지지 않습니다. Visual SLAM에서 빌려 온 생각입니다. Park 데이터셋에서는 scan 24,691개에서 node가 4,573개 나오므로, scan 다섯 개 가운데 하나쯤이 남습니다(우리가 계산한 값).

### 4단계: Sub-keyframe에 matching

**입력:** 새 keyframe F_(i+1), 최근 keyframe n장과 그 pose, IMU 예측. **출력:** pose T_(i+1), 그리고 x_i와 x_(i+1) 사이의 상대 pose ΔT.

**4a. Local map 만들기.** 최근 keyframe n = 25장, 즉 **sub-keyframe** {F_(i−n), …, F_i}를 현재 pose {T_(i−n), …, T_i}로 world frame에 옮겨 voxel map M_i로 합칩니다. 지도는 두 개입니다. Edge 점용 M_e는 0.2 m로, planar 점용 M_p는 0.4 m로 downsampling합니다. Downsampling은 같은 voxel에 들어온 중복 feature를 없앱니다.

속도가 빠른 가장 큰 이유가 여기에 있습니다. 새 keyframe을 global map이 아니라 이 window에 맞추므로, 탐사한 영역이 넓어져도 matching 비용이 늘지 않습니다. 논문은 이를 pose 최적화에서 오래된 scan을 "marginalize"한다고 표현합니다.

**4b. Correspondence 찾기.** 새 keyframe을 IMU 예측 T̃_(i+1)으로 world frame에 옮깁니다. 그다음 edge 점은 M_e에서 선(지도 점 두 개 u, v)을, planar 점은 M_p에서 평면 조각(지도 점 세 개 u, v, w)을 찾습니다. 탐색 절차는 LOAM의 것이고 논문에서는 다시 설명하지 않습니다.

**4c. 거리 최소화.**

```
edge:    d_e = ‖ (p_k − p_u) × (p_k − p_v) ‖ / ‖ p_u − p_v ‖

planar:  d_p = | (p_k − p_u) · n | / ‖n‖ ,     n = (p_u − p_v) × (p_u − p_w)

T_(i+1) 에 대해 최소화:   Σ d_e  +  Σ d_p        (Gauss-Newton)
```

d_e는 점 p_k에서 p_u와 p_v를 지나는 선까지의 거리입니다. 외적은 두 벡터가 만드는 평행사변형의 넓이이고, 이를 밑변 길이로 나누면 높이가 됩니다. d_p는 p_k에서 u, v, w를 지나는 평면까지의 거리입니다. n이 평면의 법선이고, 내적은 p_k가 법선 방향으로 얼마나 튀어나와 있는지를 잽니다.

숫자로 확인해 보겠습니다. x축 위의 p_u = (−1, 0, 0)과 p_v = (1, 0, 0)을 지나는 선과 점 p_k = (0, 0.1, 0)이 있습니다. 외적은 (0, 0, 0.2), 그 크기는 0.2, 밑변은 2이므로 d_e = 0.1 m입니다. 예상대로 점이 선에서 10 cm 떨어져 있습니다.

**4d. Factor 만들기.**

```
ΔT_(i,i+1) = T_i⁻¹ · T_(i+1)
```

Keyframe i에서 본, keyframe i에서 i+1까지의 움직임입니다. 이 상대 pose 하나가 LiDAR odometry factor입니다. (논문에는 T_iᵀ로 적혀 있는데, rigid transform에서는 역변환으로 읽어야 합니다.)

논문은 다른 방법도 언급합니다. Local map을 처음부터 x_i의 좌표계에서 만들면 matching 결과로 ΔT를 바로 얻습니다. 그래도 world frame 방식을 쓰는 이유는 변환해 둔 feature를 여러 번 다시 쓸 수 있기 때문입니다.

### 5단계: 나머지 factor 추가

**IMU preintegration factor.** x_i와 x_(i+1) 사이에 항상 넣습니다(1단계).

**GPS factor.** GPS 측정값을 local Cartesian 좌표계로 바꿉니다. Node를 추가할 때 GPS factor를 그 node에 붙이고, GPS가 LiDAR와 하드웨어로 동기화되어 있지 않으면 frame의 timestamp에 맞춰 선형 보간합니다. GPS factor는 **추정한 위치 covariance가 받은 GPS 위치 covariance보다 클 때만** 추가합니다. 논문이 든 이유는 이렇습니다. LiDAR-inertial odometry의 drift는 아주 천천히 커지므로 GPS를 매번 넣을 필요가 없습니다. 쉽게 말해, graph가 자기 위치를 GPS보다 덜 확신할 때만 GPS에 묻습니다.

**Loop closure factor.** 검출기는 일부러 단순하게 만들었고, 논문도 "naive"하다고 표현합니다.

1. 새 state x_(i+1)이 추가되면 Euclidean 거리로 **15 m** 안에 있는 과거 state를 graph에서 찾습니다.
2. Figure 1의 x3 같은 후보가 나오면 그 주변의 sub-keyframe {F_(3−m), …, F_3, …, F_(3+m)}을 모읍니다. m = 12이므로 25장입니다.
3. F_(i+1)을 여기에 scan matching합니다(양쪽 모두 먼저 world frame으로 옮깁니다).
4. 얻은 상대 pose ΔT_(3,i+1)을 factor로 추가합니다.

논문은 이 거리 탐색을 Scan Context 같은 place recognition descriptor로 바꿔도 된다고 밝힙니다.

GPS가 있어도 loop closure는 중요합니다. GPS의 고도 값은 매우 부정확해서, 저자들의 실험에서 loop closure가 없으면 고도 오차가 100 m 가까이 커졌습니다.

Compass나 altimeter 같은 다른 절대 센서도 같은 방식으로 들어갑니다. 논문은 언급만 하고 실험하지는 않았습니다.

### 6단계: iSAM2로 최적화

**입력:** 새 node와 factor가 추가된 graph. **출력:** IMU bias를 포함한 모든 state의 갱신값.

Node를 추가할 때마다 graph를 최적화합니다. iSAM2는 incremental solver이고, 새 측정값이 영향을 주는 부분만 다시 풉니다. 새 odometry 고리는 최근 state 몇 개에만 영향을 줍니다. Loop closure는 양 끝 사이의 모든 state에 영향을 줍니다.

**Tightly coupled가 실제로 일어나는 곳.** Bias b는 graph 안의 변수입니다. 두 node 사이의 LiDAR factor와 IMU factor가 서로 어긋나면, 최적화는 그 차이의 일부를 b를 바꿔서 설명할 수 있습니다. 보정된 bias는 1단계로 돌아가 다음 예측과 다음 deskewing을 개선합니다. 즉 LiDAR가 IMU를 계속 calibration하고, IMU는 LiDAR에 더 좋은 초기값을 줍니다.

**설정 한눈에 보기.**

| 설정 | 값 |
|---|---|
| Keyframe threshold | 1 m 또는 10° |
| Sub-keyframe window n | keyframe 25장 |
| Local map voxel 크기 | 0.2 m (edge), 0.4 m (planar) |
| Loop 탐색 반경 | 15 m |
| Loop window m | 12 (즉 2m + 1 = 25장) |
| 센서 | Velodyne VLP-16 (10 Hz), MicroStrain 3DM-GX5-25 IMU, Reach M GPS |
| 컴퓨터 | 노트북, Intel i7-10710U, CPU만 사용, 병렬 연산 없음, ROS |

## 예시로 따라가기

**1부. 고리 하나: LiDAR가 IMU를 보정하는 방식.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 두 keyframe 사이의 간격이 1 s입니다. IMU factor는 차가 앞으로 1.05 m 갔다고 하고, LiDAR factor는 1.00 m라고 합니다. LiDAR 용수철이 더 뻣뻣합니다. 최적화가 둘을 모두 만족시키는 방법은 두 가지입니다. IMU 용수철을 늘리거나, bias를 바꾸는 것입니다. 주행 방향으로 accelerometer bias가 0.1 m/s² 있다고 하면 정확히 ½ · 0.1 · 1² = 0.05 m가 설명됩니다. 같은 5 cm 차이가 고리마다 계속 나타난다면 bias를 옮기는 쪽이 훨씬 부담이 적은 설명이고, 최적화는 그렇게 합니다. 그 뒤로는 IMU 예측이 초당 5 cm씩 더 정확해집니다.

**2부. 건물을 한 바퀴 도는 경로를 용수철로 보기.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 차가 건물 둘레 400 m를 한 바퀴 돌아 출발점으로 돌아옵니다. 1 m마다 keyframe을 만들면 graph의 node는 약 400개입니다.

| 시점 | Graph에 들어오는 것 | 결과 |
|---|---|---|
| Keyframe마다 | 직전 node와 잇는 IMU factor 1개, LiDAR odometry factor 1개 | 사슬이 길어집니다. 고리마다 아주 작은 오차가 있습니다. |
| 400 m 주행 후 | 아직 없음 | 작은 오차가 쌓여 2 m가 되었습니다(drift 0.5%). 차는 출발점에 있는데 추정값은 출발점에서 2 m 떨어져 있다고 합니다. |
| Loop 검출 | Loop closure factor 1개: "node 400은 node 0에서 0.1 m 떨어져 있다" | 용수철 하나가 양 끝을 서로 끌어당깁니다. |
| iSAM2 갱신 | 새 측정값 없음 | 2 m가 고리 400개에 나뉘어 고리마다 약 5 mm씩 조정됩니다. 어느 고리도 크게 늘어나지 않고 지도가 닫힙니다. |

Loop closure가 특정 odometry 고리 하나가 틀렸다고 증명하는 것은 아닙니다. 최적화가 오차를 가장 부담이 적은 곳에 나눠 배분하게 해 줄 뿐입니다. **잘못된** loop closure가 그토록 위험한 이유도 같습니다. 틀린 용수철 하나가 사슬 전체를 휘게 만듭니다.

표의 셋째 줄에서 일어난 일도 짚어 둘 만합니다. 검출기가 node 0을 찾은 것은 추정값이 node 0에서 2 m 떨어져 있어서, 15 m 탐색 반경 안에 충분히 들어왔기 때문입니다. Drift가 20 m였다면 아무것도 찾지 못했을 것입니다.

**3부. 논문의 Campus 데이터셋.** 한 사람이 handheld 장치를 들고 MIT 캠퍼스 1,437 m를 걸어 출발점으로 돌아옵니다. 건물과 나무 때문에 대부분의 구간에서 GPS를 받지 못합니다. 논문은 factor를 하나씩 끈 채로 시스템을 돌려 봅니다.

![Figure 5(a). Campus trajectory입니다. 빨간 점에서 출발해 시계 방향으로 돌아 같은 점에서 끝납니다. LOAM(빨강)은 멀리 벗어납니다. LIO-odom(분홍)은 서서히 drift합니다. LIO-GPS(검정)는 GPS가 잡히는 초록색 구간에서만 보정됩니다. 확대한 그림을 보면 끝에서 빨간 점에 정확히 도착하는 것은 LIO-SAM(청록)뿐입니다. (논문 그림)](fig2.jpg)

| 버전 | Graph에 넣은 factor | 도착 지점 오차 |
|---|---|---|
| LOAM | (factor graph가 아님) | 192.43 m |
| LIO-odom | IMU + LiDAR | 9.44 m |
| LIO-GPS | IMU + LiDAR + GPS | 6.87 m |
| LIO-SAM | IMU + LiDAR + GPS + loop closure | 0.12 m |

위에서 아래로 읽으면 됩니다. LOAM에서 tightly coupled graph로 바꾸면 오차가 192 m에서 9 m로 줄어들고, 이는 경로 길이의 0.66%입니다(우리가 계산한 값). GPS의 효과는 작습니다. 경로 뒷부분에서 GPS가 잡히지 않아 거기서 쌓인 drift를 보정하지 못하기 때문입니다. 이 drift는 맨 마지막의 loop closure factor가 없앱니다.

이제 Figure 5(a) 안쪽의 확대 그림을 보겠습니다. 마지막 20 m를 확대한 것입니다. 경로는 왼쪽에서 들어와 (0, 0)의 빨간 점에서 끝나야 합니다. 청록 선(LIO-SAM)은 휘어 들어가 점에 닿습니다. 검정 선(LIO-GPS)은 점에서 약 7 m 못 미친 곳에서, 분홍 선(LIO-odom)은 약 9 m 못 미친 곳에서 끝납니다(그래프에서 읽은 값). 이 간격이 표의 6.87 m와 9.44 m입니다. 큰 그래프에서는 오른쪽 아래 모서리에서 분홍 선과 청록 선이 눈에 띄게 갈라지는데, 논문도 LIO-odom이 여기서부터 drift하기 시작한다고 설명합니다.

![Figure 5(b). 위성 사진 위에 올린 캠퍼스의 LIO-SAM 지도(색이 있는 점)입니다. 촘촘한 빨간 띠는 걸어간 길을 따라 나 있고, point cloud는 블록을 한 바퀴 도는 내내 건물 윤곽을 따라갑니다. 논문은 지도가 위성 사진과 "잘 정렬된다"고 표현합니다. (논문 그림)](fig7.jpg)

Figure 5(b)는 닫힌 trajectory가 그저 닫힌 것이 아니라 올바르다는 점을 확인하는 그림입니다. Loop closure 뒤에 지도의 벽이 네 변 모두에서 위성 사진의 벽 위에 놓입니다.

## 결과

**실험 구성.** Velodyne VLP-16, MicroStrain 3DM-GX5-25 IMU, Reach M GPS를 씁니다. 모든 계산은 노트북(Intel i7-10710U)의 CPU만으로 합니다. Baseline은 LOAM과 LIOM입니다. LOAM과 LIO-SAM은 실시간으로 돌려야 하므로, 처리 시간이 100 ms를 넘으면 scan을 버립니다(LiDAR 회전 속도가 10 Hz입니다). LIOM에는 시간 제한을 두지 않습니다.

| 데이터셋 | 플랫폼 | 길이 | 어려운 점 |
|---|---|---|---|
| Rotation | Handheld | 0 m | 제자리에 서서 격하게 회전 |
| Walking | Handheld | 801 m | 빠르게 걸으며(최대 1.8 m/s) 회전 |
| Campus | Handheld | 1,437 m | GPS가 거의 잡히지 않음 |
| Park | Jackal 로봇 | 2,898 m | 숲길 40분 주행, 진동 |
| Amsterdam | 보트 | 19,065 m | 3시간 주행, 다리, 지면이 없음 |

| 데이터셋 | Scan 수 | 고도 변화 | 최대 회전 속도 |
|---|---|---|---|
| Rotation | 582 | 0 m | 213.9 °/s |
| Walking | 6,502 | 0.3 m | 133.7 °/s |
| Campus | 9,865 | 1.0 m | 124.8 °/s |
| Park | 24,691 | 19.0 m | 217.4 °/s |
| Amsterdam | 107,656 | 0 m | 17.2 °/s |

두 번째 표는 논문의 Table I을 옮긴 것입니다. 본문에는 가장 큰 두 값이 반대로 적혀 있습니다. Rotation이 133.7 °/s, Walking이 213.9 °/s로 나옵니다.

**Metric.** 주된 지표는 **end-to-end translation error**입니다. 모든 경로가 출발점으로 돌아오므로, 처음 추정 위치와 마지막 추정 위치 사이의 간격을 잽니다. Ground truth가 필요 없지만 trajectory의 한 점만 평가합니다. Park에서는 **GPS 대비 RMSE**도 보고합니다. 추정값과 전체 GPS 궤적 사이의 수평 거리를 제곱 평균해 제곱근을 취한 값입니다.

![Figure 3. Rotation 실험입니다. (a) 실험 장소. (b) LOAM의 지도는 번져 있습니다. (c) LIO-SAM의 지도에서는 기둥과 대각선 보강재가 선명합니다. LIOM은 이 데이터에서 초기화하지 못했습니다. (논문 그림)](fig4.jpg)

![Figure 4. 위에서 내려다본 Walking 실험입니다. (a) 위성 사진. (b) LOAM: 격하게 회전한 곳에서 지도가 휘고 어긋납니다. (c) LIOM: 더 낫지만 벽이 흐릿합니다. (d) LIO-SAM: GPS 없이도 통로가 곧게 나오고 위성 사진과 맞습니다. (논문 그림)](fig3.jpg)

Rotation과 Walking에서는 IMU factor와 LiDAR factor만 쓰므로, Figure 3과 4는 tightly coupled front end가 혼자서 해내는 일을 보여 줍니다. Figure 3에서 (b)와 (c)의 대각선 보강재를 비교해 보십시오. 빠르게 회전할 때는 deskewing과 초기값이 좋으냐에 따라 scan이 지도 위에 놓이느냐 옆에 놓이느냐가 갈립니다.

**End-to-end translation error** (단위 m)

| 방법 | Campus | Park | Amsterdam |
|---|---|---|---|
| LOAM | 192.43 | 121.74 | 실패 |
| LIOM | 실패 | 34.60 | 실패 |
| LIO-odom | 9.44 | 36.36 | 실패 |
| LIO-GPS | 6.87 | 2.93 | 1.21 |
| **LIO-SAM** | **0.12** | **0.04** | **0.17** |

**Park에서 GPS 대비 RMSE** (수평 성분만, 단위 m)

| 방법 | RMSE [m] |
|---|---|
| LOAM | 47.31 |
| LIOM | 28.96 |
| LIO-odom | 23.96 |
| LIO-GPS | 1.09 |
| **LIO-SAM** | **0.96** |

![Figure 6(a). Park trajectory입니다. 빨간 점에서 출발해 시계 방향으로 돌아 같은 점에서 끝납니다. GPS는 초록색 구간에서만 사용했습니다. LOAM(빨강), LIOM(파랑), LIO-odom(분홍)은 나머지와 점점 벌어지고, 맨 왼쪽과 위쪽에서 가장 잘 보입니다. LIO-GPS(검정)는 LIO-SAM(청록) 밑에 가려 있습니다. 수평면에서는 둘이 겹칩니다. (논문 그림)](fig5.jpg)

![Figure 6(b). 위성 사진 위에 올린 공원의 LIO-SAM 지도입니다. 길은 숲을 지나 운동장 옆을 돌아옵니다. 점의 색이 경로를 따라 오른쪽의 빨강에서 왼쪽의 파랑으로 부드럽게 바뀝니다. (논문 그림)](fig8.jpg)

Figure 6(a)에서 절대 보정이 없는 세 방법은 모양은 같지만 청록 곡선에서 서서히 회전하고 늘어나며 멀어집니다. 맨 왼쪽에서는 수십 미터 떨어져 있습니다(그래프에서 읽은 값). 검정색 LIO-GPS 선은 LIO-SAM 밑에 깔려 보이지 않는데도, 표에서 LIO-GPS의 도착 지점 오차는 2.93 m입니다. 차이는 그래프에 나타나지 않는 방향, 즉 높이에서 납니다. Figure 6(b)에서 경로를 따라 색이 부드럽게 바뀌는 것이 그 높이라고 우리는 해석합니다. 논문은 색의 의미를 밝히지 않지만, 이 경로의 고도 변화는 19 m입니다.

![Figure 7. 위성 사진 위에 올린 Amsterdam 운하의 LIO-SAM 지도입니다. 3시간 동안 19 km를 주행했습니다. 지도에 그려진 운하(색 띠)가 동심원 모양의 운하 고리를 따라 물 위에 그대로 놓이고, 경로가 교차하는 곳에서 다시 만납니다. (논문 그림)](fig9.jpg)

**Scan 하나를 처리하는 시간** (단위 ms). LIO-SAM 뒤의 괄호는 stress test 결과이고, 실패 없이 비슷한 결과를 유지하는 최대 재생 속도입니다.

| 데이터셋 | LOAM | LIOM | LIO-SAM (stress test) |
|---|---|---|---|
| Rotation | 83.6 | 실패 | 41.9 (13배) |
| Walking | 253.6 | 339.8 | 58.4 (13배) |
| Campus | 244.9 | 실패 | 97.8 (10배) |
| Park | 266.4 | 245.2 | 100.5 (9배) |
| Amsterdam | 실패 | 실패 | 79.3 (11배) |

숫자를 읽는 법은 다음과 같습니다.

- **Odometry 자체가 크게 좋아진 것은 아닙니다.** Park에서 LIO-odom(36.36 m, 우리가 계산하면 경로의 1.25%)과 LIOM(34.60 m)은 비슷한 정도로 벗어납니다. LIO-SAM이 LIOM보다 나은 점은 속도와 강인성입니다. LIOM은 실시간의 0.56–0.67배 속도로 돌았고, Rotation과 Campus에서는 초기화에 실패했습니다. Visual-inertial 시스템의 초기화 파이프라인을 그대로 쓰기 때문입니다.
- **수평 drift는 GPS가, 고도는 loop closure가 바로잡습니다.** Park에서 LIO-GPS와 LIO-SAM은 수평면에서 서로 겹칩니다(RMSE 1.09 m 대 0.96 m). 그런데도 LIO-GPS는 고도 drift 때문에 2.93 m 어긋난 채로 끝납니다. Amsterdam에서도 마찬가지입니다(1.21 m 대 0.17 m).
- **GPS 대비 RMSE는 독립적인 평가가 아닙니다.** Park에서 GPS는 기준값이면서, 초록색 구간에서는 입력이기도 합니다. 저자들은 GPS 측정값을 전부 주면 오차가 적어도 한 자릿수는 더 줄어든다고 밝힙니다. GPS가 끊기는 구간을 흉내 내려고 일부러 제한한 것입니다.
- **Amsterdam에서는 degeneracy가 드러납니다.** 다리 밑에는 feature가 거의 없어 "feature가 없는 긴 복도를 지나는 것과 비슷"하고, 지면이 없어 planar feature도 부족합니다. 주행 시간의 약 20% 동안은 직사광선이 센서 시야에 들어와 잘못된 검출이 생겼습니다. GPS도 간헐적으로만 잡혔습니다. GPS를 쓰지 않은 버전은 모두 실패했습니다.
- **속도는 작은 지도에서 나옵니다.** 실행 시간은 graph 크기가 아니라 feature map의 밀도에 좌우됩니다. Park는 node 4,573개, factor 9,365개이고 100.5 ms가 걸립니다. Amsterdam은 node 23,304개, factor 49,617개인데 79.3 ms가 걸립니다. 식생에서는 운하 벽보다 feature가 훨씬 많이 나오기 때문입니다.
- **Node 하나에 factor 두 개.** 두 graph 모두 factor 수가 node 수의 거의 정확히 두 배입니다. IMU factor와 LiDAR factor 한 쌍입니다. GPS factor와 loop closure factor는 나머지 소수이고, Park에서 수백 개, Amsterdam에서 약 3천 개입니다(node 수와 factor 수로 우리가 계산한 값).
- **여기서 LOAM은 실시간이 아닙니다.** Scan당 250 ms는 100 ms 예산을 크게 넘으므로, 실시간 규칙에 따라 scan을 버리게 됩니다. LIO-SAM도 Campus와 Park에서는 97.8 ms와 100.5 ms로 예산에 딱 걸쳐 있습니다.
- **Stress test.** 기록한 데이터를 9–13배 빠르게 재생해도 LIO-SAM은 동작합니다. 처리하는 scan당 약 100 ms가 걸리는데 이것이 가능하려면 대부분의 scan이 mapping 단계까지 가지 않아야 합니다. 우리가 보기에 이 시간은 keyframe을 기준으로 한 것이고, 그 사이의 scan은 적은 비용으로 버려집니다.

## 한계

- **대표 지표가 loop closure에 유리합니다.** End-to-end error는 loop가 닫히는 바로 그 지점에서 잽니다. 0.04 m라고 해서 경로 전체에서 4 cm 정확도라는 뜻은 아닙니다.
- **공개 benchmark가 없고 ground truth가 약합니다.** 데이터셋 다섯 개 모두 저자들이 직접 모은 것입니다. 기준값은 GPS뿐이고 그것도 Park에만 있는데, Park에서는 GPS의 일부가 시스템 입력으로도 들어갑니다.
- **LiDAR가 상대 pose 하나로만 들어갑니다.** Graph가 관여하기 전에 scan matching이 이미 끝납니다. Graph는 잘못된 점 하나하나의 weight를 낮출 수 없고, 틀린 matching 결과는 확신에 찬 틀린 factor가 됩니다. 이 factor의 covariance를 어떻게 정하는지도 논문에 나와 있지 않습니다.
- **Loop closure가 단순합니다.** 15 m Euclidean 탐색은 현재 추정값을 그대로 믿습니다. Drift가 크면 후보를 찾지 못합니다. 비슷한 구조가 반복되는 곳에서는 틀린 match를 받아들일 수 있습니다. Loop match의 품질을 확인하는 절차나 loop factor의 outlier를 걸러 내는 장치는 논문에 없습니다.
- **Degeneracy를 검출하지 않습니다.** Amsterdam처럼 GPS가 있을 때만 버텨 냅니다.
- **Threshold와 feature를 손으로 정했습니다.** Keyframe 간격, window 크기, voxel 크기는 직접 정한 고정값이고, LOAM 방식의 roughness feature는 회전형 LiDAR를 전제로 만들어졌습니다(우리의 의견).
- **설계 선택에 대한 ablation이 없습니다.** Window 크기 n이나 keyframe threshold를 바꿔 본 실험이 없고, 추정한 bias도 보여 주지 않습니다.
- **세부 내용이 다른 논문과 코드에 있습니다.** Feature 추출, correspondence 탐색, preintegration, noise 모델은 참고 문헌으로만 언급하고 설명하지 않습니다. 논문만으로는 시스템을 다시 구현하기에 부족하고, 오픈소스 코드를 봐야 합니다.

## 궁금할 만한 질문

**Q. LiDAR가 상대 pose로만 graph에 들어가는데, 정말 "tightly coupled"인가요?**
한 가지 구체적인 의미에서는 맞습니다. IMU bias, 속도, pose를 LiDAR 제약과 같은 최적화 안에서 추정하므로, LiDAR가 IMU를 보정하고 IMU가 LiDAR에 초기값을 줍니다. 하지만 LiDAR와 IMU 측정값 전체를 함께 최적화하는 LIOM처럼 점 단위로 결합된 것은 아닙니다. LIOM이 실시간의 약 0.6배로 돈 이유가 바로 그 깊은 결합입니다. LIO-SAM은 그 부분을 속도와 맞바꿨습니다.

**Q. 왜 지도 전체가 아니라 keyframe 25장에만 맞추나요?**
비용 때문입니다. Scan matching 시간은 탐색할 지도 feature의 수에 좌우되는데, window 크기를 고정하면 로봇이 아무리 멀리 가도 그 수가 일정 수준을 넘지 않습니다. 두 번째 장점도 있다고 우리는 봅니다. Local map을 매번 keyframe과 그 **현재** pose로 다시 만들기 때문에, loop closure로 과거 pose가 움직이면 matching에 쓰는 지도도 보정된 trajectory와 저절로 맞게 됩니다. LOAM처럼 한 번 쌓아 둔 global map 하나는 그렇게 고칠 수 없습니다.

**Q. GPS가 잡힐 때마다 넣으면 안 되나요?**
논문의 답은 LiDAR-inertial odometry의 drift가 아주 천천히 커지므로 GPS를 매번 넣을 필요가 없다는 것입니다. Graph의 위치 불확실성이 GPS의 불확실성보다 커졌을 때만 GPS factor를 넣습니다. 실험에서는 이에 더해 GPS를 트인 구간에서만 쓰도록 일부러 제한했습니다.

**Q. 건물 안처럼 GPS가 전혀 없으면 어떻게 되나요?**
그러면 시스템은 LIO-odom에 loop closure를 더한 것이 됩니다. 논문의 LIO-odom 결과는 1,437 m에서 9.44 m, 2,898 m에서 36.36 m이므로, loop가 닫히기 전까지 drift는 경로의 약 0.7–1.3%입니다(우리가 계산한 값). 그 뒤는 loop closure를 찾아내는지, 그리고 그것이 맞는지에 전부 달려 있는데, 15 m 거리 탐색이 이 시스템에서 가장 약한 부분입니다.

**Q. Scan matching은 LOAM과 무엇이 다른가요?**
Matching 자체는 같습니다. Edge와 선 사이, planar 점과 평면 조각 사이의 거리를 Gauss-Newton으로 최소화합니다. 달라진 것은 그 주변 전부입니다. Scan을 무엇에 맞추는지(keyframe의 sliding window), 초기값과 deskewing이 어디서 오는지(bias를 추정하는 IMU preintegration), 결과가 어떻게 쓰이는지(여러 factor 가운데 하나)가 바뀌었습니다.

**Q. Loop closure가 맞는지는 어떻게 아나요?**
논문에는 나와 있지 않습니다. 15 m 안에 있는 과거 state가 후보가 되고, keyframe을 그 주변 25장에 scan matching한 뒤, 결과를 factor로 추가합니다. 받아들일지 판단하는 기준은 설명되어 있지 않습니다. Loop closure 검증은 직접 추가해야 하는 부분이라고 생각하는 편이 좋습니다.

**Q. 직접 돌리려면 무엇이 필요한가요?**
회전형 3D LiDAR, 거기에 단단히 고정되고 extrinsic을 아는 IMU(논문은 IMU frame이 body frame이라고 가정합니다), 그리고 선택적으로 GPS입니다. 코드는 GitHub에 있고 ROS 위에서 노트북 CPU로 돌아갑니다. 논문이 실험한 LiDAR는 16채널 Velodyne 하나뿐입니다.

## 실전 관점

**주차 스택에서의 위치.** 이 논문은 여러 센서를 꽂아 쓰는 배선판과 같습니다. 주차용 차의 LiDAR-inertial SLAM은 Figure 1에서 두 가지만 바꾼 모습이 될 것입니다. GPS factor는 실외에서만 쓰고, 차에 이미 있는 센서로 새 factor를 만듭니다. Keyframe 사이의 wheel odometry factor는 "옆으로 미끄러지지 않는다"는 nonholonomic 제약과 함께 바로 넣을 수 있습니다. 주차선 registration에서 나오는 AVM factor도 마찬가지입니다. AVM용 weighted GICP SLAM(Sensors 2023)이 바로 그런 factor가 될 수 있습니다.

**실제 차에서 문제가 될 부분.**

- **실내에는 GPS가 없습니다.** 주차장에서 남는 전역 보정 수단은 loop closure뿐입니다. 모든 것이 loop closure가 맞는지에 달려 있습니다.
- **잘못된 loop closure.** 똑같은 기둥과 주차 칸이 줄지어 있는 곳은 15 m Euclidean 탐색이 틀린 후보를 내놓기 쉬운 환경입니다. 여러 층으로 된 주차장에서는 위층도 15 m 안에 들어옵니다. 틀린 loop factor 하나가 지도를 접어 버릴 수 있는데, LIO-SAM에는 이를 걸러 내는 장치가 없습니다.
- **Degenerate한 통로.** Amsterdam의 다리 밑이 주차장에서는 통로입니다. LiDAR factor는 관측할 수 없는 방향에 대해서도 확신에 찬 pose를 내놓습니다. 여기서는 GPS 대신 wheel odometry를 쓰는 것이 자연스럽습니다.
- **주차 속도에서는 keyframe이 너무 적습니다.** Threshold가 1 m 또는 10°이면 조심스럽게 후진하는 동안 node가 몇 개밖에 생기지 않습니다. 마지막 몇 미터를 위해 threshold를 다시 맞춰야 합니다.
- **경사로.** IMU가 제 몫을 하는 구간입니다. Wheel odometry만으로는 pitch를 알 수 없습니다.

**일주일 안에 해 볼 실험.** 경사로로 이어진 두 층을 도는 주차장 경로에서 오픈소스 LIO-SAM을 돌립니다. Loop closure 후보와 matching 점수를 모두 기록합니다. 받아들인 loop 가운데 틀린 것(층을 혼동한 경우, 통로 하나만큼 밀린 경우)이 몇 개인지 셉니다. 그다음 wheel odometry factor를 추가하고, loop closure가 일어나기 전까지의 drift를 비교합니다.

**논문 아이디어.** 주차장을 위한 loop closure 검증입니다. LiDAR 기하 정보와 AVM 정보(주차선 패턴, 바닥에 적힌 칸 번호)가 서로 일치할 때만 loop를 받아들이고, loop factor에는 robust kernel을 씌웁니다. "구조가 반복되고 여러 층으로 이루어진 GNSS-denied 주차장에서의 robust loop closure"는 실제 차로 직접 실험할 수 있는 구체적인 빈자리입니다.

**2026년의 독자가 가져갈 것.** 세 가지입니다. 첫째, factor graph는 robust SLAM의 배선판입니다. 이 구조를 갖추고 나면 robustness는 어떤 factor를 언제 믿을지의 문제가 됩니다. 둘째, keyframe과 sliding window로 matching을 국소 범위에 한정했기 때문에 graph를 실시간으로 감당할 수 있습니다. 셋째, 이 논문의 약점인 pose 단위의 LiDAR factor, 단순한 loop closure, 검출하지 않는 degeneracy는 이후 연구들이 무엇을 고치려 했는지 보여 주는 지도입니다.

## 용어 정리

- **Factor graph**: 미지의 state(node)를 센서 제약(factor)으로 이은 graph. 최적화하면 가장 그럴듯한 state를 얻습니다.
- **IMU preintegration**: 두 keyframe 사이의 IMU 샘플을 상대 운동 제약 하나로 요약하는 방법.
- **IMU bias**: gyroscope와 accelerometer 측정값에 섞인 천천히 변하는 offset. 여기서는 state의 일부로 추정합니다.
- **iSAM2**: 새 측정값이 영향을 주는 graph의 일부만 갱신하는 incremental solver.
- **Keyframe / sub-keyframe**: graph의 node로 남기는 scan / local map으로 쓰는 최근 keyframe 묶음.
- **Tightly / loosely coupled**: 센서들을 함께 최적화해 서로 보정하게 하는 방식 / 따로 추정한 뒤 합치는 방식.
- **Loop closure**: 현재 state와 같은 장소를 지났던 한참 전의 state 사이에 거는 제약. 쌓인 drift를 없앱니다.
- **End-to-end error**: 출발점으로 돌아오는 경로에서 처음 추정 위치와 마지막 추정 위치 사이의 간격.
