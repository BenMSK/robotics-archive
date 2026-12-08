> **TL;DR** Doppler-SLAM은 4D radar 또는 FMCW LiDAR 중 하나와 IMU로 동작하는 오픈소스 SLAM 시스템입니다. 두 센서 모두 점마다 radial velocity(Doppler)를 측정합니다. 시스템은 이 값을 세 군데에 씁니다. IMU로 예측한 Doppler와 점마다 비교해 움직이는 점을 걸러 내고, scan matching에 속도 residual을 추가하고, 센서–IMU extrinsic을 주행 중에 보정합니다. Snail-Radar의 4.6 km 주행에서 radar만으로 오차 1.53 m를 기록했는데, 그다음으로 좋은 radar 방법은 18.2 m이고 LiDAR를 쓴 FAST-LIO2는 1.87 m입니다.

| 한눈에 보기 | |
|---|---|
| **과제** | 점마다 Doppler를 측정하는 센서(4D radar 또는 FMCW LiDAR)와 IMU로, 교통량이 있는 도로에서 차량 SLAM을 수행합니다 |
| **입력 → 출력** | 점마다 radial velocity가 붙은 point cloud + IMU 데이터 → odometry, ego velocity, 지도, 센서–IMU extrinsic |
| **핵심 아이디어** | 정지한 점이 보여야 할 Doppler를 IMU로 전파한 속도에서 예측하고, 측정값과의 차이를 한 번은 filter로(움직이는 점 제거), 한 번은 iterated EKF에서 point-to-plane과 나란히 놓는 residual로 씁니다 |
| **실험 환경** | Snail-Radar, HeRCULES, NTU4DRadLM, 저자들이 새로 만든 IMADAR 데이터셋(최고 110 km/h). AMD Ryzen 5600X CPU |
| **대표 결과** | Snail-Radar 20240113/3 (4.6 km)에서 radar로 APE 1.532 m. 다른 radar 방법 중 최고는 18.24 m, LiDAR를 쓴 FAST-LIO2는 1.870 m |
| **코드** | IMADAR 데이터셋과 함께 공개: github.com/Wayne-DWA/Doppler-SLAM (C++, ROS1, GTSAM) |

## 왜 이 논문인가

주차장에서 robust SLAM을 고민할 때 늘 나오는 질문은 "움직이는 차가 지도에 섞이지 않게 하려면 어떻게 할까?"입니다. 흔한 답은 검출(semantic segmentation), RANSAC, robust kernel입니다. Doppler 센서는 훨씬 직접적인 답을 줍니다. 모든 점에 센서 쪽으로 다가오거나 멀어지는 속도가 함께 붙어 나오기 때문입니다. 내 속도를 알고 있다면, 정지한 점에서 나와야 할 Doppler와 맞지 않는 점은 움직이는 점입니다. Scan 한 번이면 충분하고 학습도 tracking도 필요 없습니다.

이 논문은 이 아이디어를 중심으로 SLAM 파이프라인 전체를 만들고, 야간 주차장 시퀀스를 포함한 네 개 데이터셋에서 실험합니다. 2025년 7월에 RA-L에 채택된 논문입니다.

Figure 1은 제목이 말하는 바를 그대로 보여 줍니다. 같은 소프트웨어가 4D radar로도(왼쪽), FMCW LiDAR로도(오른쪽) 지도를 만들고, 두 경우 모두 IMU를 함께 씁니다.

![Figure 1. 같은 시스템으로 HeRCULES "Sports Complex"를 두 번 매핑한 결과. 왼쪽은 radar 지도와 trajectory(파랑), 오른쪽은 FMCW LiDAR 지도와 trajectory(초록)이고 빨강이 ground truth입니다. Radar 지도가 얼마나 성긴지, 그리고 아래쪽에 확대한 모퉁이에서 radar 경로가 빨간 선과 살짝 벌어지는 모습을 보면 됩니다. (논문 그림)](fig4.jpg)

## 먼저 알아둘 것

- **Doppler velocity는 radial 방향 성분뿐입니다.** 센서는 점의 속도 전체가 아니라 그 점까지의 거리가 얼마나 빨리 변하는지를 측정합니다. 벽을 향해 10 m/s로 달리면 정면의 벽은 10 m/s로 가까워지고, 60° 옆의 벽 위 한 점은 5 m/s(10 × cos 60°)로 가까워지며, 정확히 옆에 있는 점은 0으로 측정됩니다.
- **4D radar와 FMCW LiDAR.** 4D radar는 점마다 거리, 방위각, 고도각, Doppler를 돌려줍니다. 비, 안개, 어둠 속에서도 동작하지만 point cloud가 성기고 노이즈가 많으며, 벽에 반사된 신호 때문에 가짜 "ghost" 점이 생깁니다. FMCW (frequency-modulated continuous-wave) LiDAR는 점마다 Doppler까지 측정하는 LiDAR이고, 일반적인 time-of-flight LiDAR에는 이 기능이 없습니다.
- **IMU propagation.** Scan과 scan 사이에 IMU의 각속도와 가속도를 적분해 새 pose와 속도를 예측합니다. 오래 적분하면 drift가 쌓이지만 scan 사이의 짧은 시간 동안에는 충분히 정확합니다.
- **Point-to-plane scan matching.** 새 scan을 지도에 맞추려면 scan의 점마다 지도에서 가까운 점 몇 개를 찾아 작은 평면을 맞추고, scan 점이 그 평면에서 얼마나 떨어져 있는지를 잽니다. 이 거리들이 모두 작아지는 pose가 올바른 pose입니다. LiDAR는 정확히 같은 지점을 두 번 맞히지는 못해도 같은 벽은 맞히기 때문에, 점끼리 맞추는 방식보다 잘 동작합니다.
- **Iterated extended Kalman filter (IEKF).** IMU 예측에서 출발해 측정 residual로 보정하되, state가 더 변하지 않을 때까지 선형화를 몇 번 반복하는 filter입니다. 이 논문의 LiDAR-inertial baseline인 FAST-LIO2가 point-to-plane residual로 이 방식을 씁니다. "Tightly coupled"는 scan matching이 끝난 pose가 아니라 점 하나하나의 residual이 filter에 직접 들어간다는 뜻입니다.
- **Extrinsic calibration (외부 파라미터 보정).** 센서와 IMU 사이의 강체 변환(rotation과 translation)입니다. "IMU의 속도"를 "센서의 속도"로 바꾸려면 이 값이 필요합니다.
- **Loop closure (루프 폐합)와 pose graph.** Odometry에는 drift가 쌓입니다. 차가 전에 본 장소로 돌아오면 place recognition 방법(여기서는 ScanContext)이 이를 알아채고 "이 두 pose는 같은 자리"라는 제약을 추가합니다. Pose graph는 이런 제약으로 연결된 pose들의 집합이고, 여기서는 GTSAM 라이브러리로 풀어서 보정량을 trajectory 전체에 나눠 줍니다.

## 문제

| 접근 | 동작 방식 | 한계 |
|---|---|---|
| Radar 점 정합 (Radar-ICP, 4DRadarSLAM, radar에 적용한 KISS-ICP) | Radar 점에 ICP나 GICP를 적용합니다 | 점이 성기고 노이즈가 많아, 넓거나 동적인 장면에서 잘못 정합됩니다. Snail-Radar에서 오차가 18–490 m입니다 |
| Least squares로 ego velocity 추정 | 모든 Doppler 측정값에 ego velocity 하나를 맞추고, 그 곡선 위의 점을 "정지"로 봅니다 | 대부분의 점이 정지해 있다고 가정합니다. 트램이나 줄지어 달리는 차가 곡선을 끌고 갈 수 있습니다 |
| Radar-inertial 방법 (Graph-RIO, RIV-SLAM) | IMU를 운동 제약으로 추가합니다 | 여전히 오차가 수십 m입니다. 논문은 동적인 장면에서 loop closure를 찾지 못하기 때문이라고 설명합니다 |
| LiDAR-inertial (FAST-LIO2) | Point-to-plane residual을 쓰는 IEKF | LiDAR가 Doppler를 제공해도 쓰지 않습니다. 움직이는 물체가 지도에 들어갑니다 |
| 학습 기반 radar 특징과 place recognition | Network가 특징이나 장면 descriptor를 뽑습니다 | 학습 데이터가 많이 필요하고 새로운 환경에 일반화되지 않을 수 있습니다 |

둘째 행은 이 논문이 대체하려는 방법이므로 조금 더 자세히 봅니다. 센서가 속도 v_S로 움직이고 어떤 점이 정지해 있다면, 그 점의 Doppler는 v_S 가운데 그 점을 향하는 광선 방향 성분입니다. 그래서 정지한 점 하나가 미지수 세 개(v_S의 세 성분)에 대한 식 하나를 줍니다. 점이 수백 개 있으면 least squares로 v_S를 풀 수 있고, 보통은 RANSAC 안에서 풉니다. 그리고 그 해에 맞는 점을 모두 "정지"라고 부릅니다. 문제는 이 방식이 다수결이라는 점입니다. 추정은 다수를 따라갑니다. Radar에 보이는 것 대부분이 움직이는 큰 물체 하나라면 다수가 틀립니다.

논문이 지적하는 빈틈이 두 가지 더 있습니다. 기존 방법은 저마다 한 종류의 센서만 다루고, radar-inertial 방법은 센서–IMU calibration이 정확해야 하는데 보통 사전에 한 번만 수행합니다.

## 핵심 아이디어

정지한 점이라면 Doppler가 **얼마로 나와야 하는지**를 scan이 아니라 IMU로 예측하고, 점마다 측정값과 비교합니다.

이 비교는 두 번 쓰입니다. 한 번은 통과 여부를 가르는 검사로 쓰여서 움직이는 점과 radar ghost point를 제거합니다(**velocity filter**). 또 한 번은 scan matching의 비용 항으로 들어갑니다(**Doppler residual**). 추정한 state는 점들이 어디에 있는지뿐 아니라 얼마나 빠르게 움직이는 것처럼 보이는지도 설명해야 합니다.

**비유.** 기차에 앉아 있고, 출입문 위 화면에서 기차 속도를 알 수 있다고 합시다. 그러면 창밖의 전봇대가 얼마나 빨리 지나가야 하는지 알 수 있습니다. 선로 옆 도로의 자동차는 전봇대와 다른 속도로 지나가므로 스스로 움직이고 있다는 것을 알 수 있습니다. Least squares 방법에는 이 화면이 없습니다. 창밖의 대다수가 어떻게 움직이는지를 보고 기차 속도를 짐작합니다. 탁 트인 들판에서는 잘 맞지만, 옆 선로의 기차가 창을 가득 채우면 틀립니다.

| | Least squares ego velocity | Doppler-SLAM |
|---|---|---|
| 기준 속도 | 그 scan 자체에 맞춰 구합니다 | IMU로 예측합니다 |
| 가정 | 대부분의 점이 정지해 있습니다 | Scan 한 주기 동안은 IMU 예측이 정확합니다 |
| 움직이는 점이 많을 때 | 추정이 그 점들을 따라갑니다 | 점마다 하나씩 걸러 냅니다 |
| Scan matching에서의 Doppler | 쓰지 않는 경우가 많습니다 | 점마다 residual로 씁니다 |
| 센서–IMU extrinsic | 사전에 한 번 보정합니다 | Filter state에 들어 있고 factor graph에서 다듬습니다 |

## 작동 방식

```flow
1. IMU propagation | 새 scan 시각까지 IMU 데이터를 적분해 body velocity를 포함한 state를 예측합니다.
2. Velocity filter | 점마다 예측 Doppler와 측정 Doppler를 비교하고, 차이가 Υ보다 크면 그 점을 버립니다.
3. Motion compensation | FMCW LiDAR에만 적용합니다. 모든 점과 그 Doppler 값을 scan 종료 시각 기준으로 옮깁니다.
4. State estimation | Iterated EKF가 점마다 point-to-plane residual과 Doppler residual을 함께 최소화합니다.
5. Loop closure | ScanContext로 다시 방문한 장소를 찾고, GTSAM의 pose graph로 drift를 없앱니다.
6. Online calibration | Factor graph로 센서–IMU extrinsic을 보정하며, loop가 닫힐 때 가장 크게 개선됩니다.
```

![Figure 2 (왼쪽 부분). 파이프라인. 왼쪽에서 오른쪽으로 입력, velocity filter, motion compensation, state estimation, 그리고 loop closure와 online calibration 순서입니다. "Predicted Velocity" 화살표를 따라가 보면, scan matching을 하기 전에 IMU propagation의 결과가 "Dynamic Outlier Removal"로 들어갑니다. 위쪽의 분홍 타원 네 개가 출력입니다. (논문 그림)](fig1.jpg)

1–4단계는 front-end이고 scan마다 실행됩니다. 5단계와 6단계는 back-end입니다.

### 1단계: IMU propagation

**입력**은 직전 scan 이후의 state와 그 뒤로 들어온 IMU 샘플 전부이고, **출력**은 새 scan 시각에서의 예측 state x̂와 covariance P̂입니다.

**IMU가 측정하는 것** (Eq. 1). 자이로 측정값은 참 각속도에 천천히 변하는 bias와 백색 노이즈가 더해진 값입니다. ω̂ = ω + b_ω + n_ω. 가속도계 측정값은 참 가속도에서 중력을 빼고 IMU 좌표계로 회전시킨 값에 역시 bias와 노이즈가 더해진 것입니다. Bias는 알 수 없고 천천히 변하므로 pose와 함께 추정해야 합니다.

**State** (Eq. 3)는 3차원 블록 여덟 개, 모두 24차원입니다.

| 블록 | 의미 |
|---|---|
| R_b, p_b, v_b | World 좌표계에서 본 body(IMU)의 rotation, 위치, 속도 |
| b_g, b_a | 자이로와 가속도계의 bias |
| g | 중력 벡터 |
| R_sb, p_sb | 센서–IMU extrinsic의 rotation과 translation |

World 좌표계는 맨 처음의 body 좌표계입니다. Extrinsic이 state에 들어 있으므로 filter가 scan마다 이 값을 조정할 수 있고, 6단계의 online calibration이 여기에 기대고 있습니다.

**Propagation** (Eq. 4). IMU 샘플마다 다음을 계산합니다. Δt는 IMU 샘플 주기입니다.

```
x ← x ⊞ ( f(x, u, w) · Δt )
```

f는 운동 모델(IMU 측정값 u와 노이즈 w가 주어졌을 때 rotation, 위치, 속도가 어떻게 변하는가)이고, ⊞는 "manifold 위에서의 덧셈"입니다. 벡터는 그냥 더하고 rotation은 합성합니다. 풀어 말하면, IMU 한 주기 동안 측정한 각속도만큼 돌고 측정한 가속도만큼 가속하는 것입니다. 예를 들어 10.00 m/s로 달리다가 전진 가속도 1 m/s²가 측정되면 0.05 s 뒤의 예측 속도는 10.05 m/s입니다. Covariance도 함께 커집니다(Eq. 8). P̂ ← F·P̂·Fᵀ + F_w·Q·F_wᵀ이고, F와 F_w는 운동 모델의 Jacobian, Q는 IMU calibration에서 얻은 IMU 노이즈 covariance입니다. 불확실성을 다음 시각으로 넘기면서 매번 조금씩 더한다는 뜻입니다.

이 단계가 다른 시스템에서보다 더 중요한 이유가 있습니다. 여기서 나온 v_b가 velocity filter의 기준이 되기 때문입니다. 2단계 전체가 "scan 한 주기 동안은 이 예측이 정확하다"는 전제 위에 서 있습니다.

### 2단계: Velocity filter

**입력**은 scan(점마다 위치와 측정 Doppler v_j)과 예측 state이고, **출력**은 움직이는 점과 ghost 점을 뺀 scan입니다.

**센서의 속도** (Eq. 6). IMU와 센서는 차의 서로 다른 위치에 달려 있으므로, 차가 회전하면 둘의 속도가 달라집니다.

```
v̂_S = R_sbᵀ · ( Rᵀ · v_b  +  (ω − b_ω) × p_sb )
```

- Rᵀ·v_b는 예측한 body velocity를 world 좌표계에서 body 좌표계로 회전시킵니다.
- (ω − b_ω) × p_sb가 **lever-arm 항**입니다. Bias를 뺀 각속도와, IMU에서 센서까지의 offset의 외적입니다.
- R_sbᵀ는 둘의 합을 센서 좌표계로 회전시킵니다.

Lever arm을 숫자로 보면 이렇습니다. 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 차가 0.5 rad/s로 회전하고 radar가 IMU보다 1.5 m 앞에 달려 있다고 합시다. IMU 자신은 옆 방향 속도가 없어도 radar는 0.5 × 1.5 = 0.75 m/s로 옆으로 움직입니다. Radar 바로 옆에 있는 정지한 기둥의 Doppler는 0.75 m/s로 나옵니다. Lever-arm 항이 없으면 예측값이 0이 되고, 임계값이 빡빡하면 이 기둥을 "움직이는 점"으로 보고 버리게 됩니다.

**점의 예측 Doppler** (Eq. 5, 7). 센서에서 점 j를 향하는 단위 벡터를 r_j라고 하면

```
v̂_j = r_j · v̂_S
```

입니다. 예측 Doppler는 센서 속도 가운데 광선 방향 성분이라는 뜻입니다. "먼저 알아둘 것"에서 본 cosine 규칙 그대로입니다. 정면은 10 m/s, 60° 방향은 5 m/s, 90° 방향은 0입니다. (부호에 대해 한 가지 덧붙입니다. 논문의 Eq. 5는 측정 Doppler에 음수 부호를 붙였고 Eq. 7과 Eq. 11에는 부호가 없으며, Figure 3의 그래프에서는 앞쪽 점이 양수로 나옵니다. 중요한 것은 예측과 측정이 같은 부호 규약을 쓴다는 점입니다.)

**검사.**

```
| v̂_j − v_j | ≤ Υ   이면 점 j를 남깁니다
```

Υ는 센서 노이즈 때문에 생기는 작은 흔들림을 흡수하려고 미리 정해 두는 임계값입니다. 논문에 구체적인 값은 나오지 않습니다. 검사를 통과하지 못한 점은 움직이는 물체 위의 점이거나 ghost이고, 둘 다 정합을 하기 전에 제거됩니다.

이렇게 하는 이유는 다수결이 필요 없기 때문입니다. 점 하나하나를 다른 센서에서 온 기준과 따로 비교하므로, 시야의 대부분이 움직이고 있어도 동작합니다. 대신 그 기준이 정확해야 합니다.

### 3단계: Motion compensation

Radar는 모든 점과 Doppler를 한순간에 얻으므로 이 단계를 건너뜁니다. 회전식 LiDAR는 차가 움직이는 동안 점을 하나씩 모으기 때문에, 한 scan 안의 위치와 Doppler 값이 조금씩 다른 시각의 값입니다.

- **Geometry compensation** (FAST-LIO와 같은 방식). IMU 샘플을 scan 종료 시각에서 거꾸로 적분해 각 점의 측정 시각에서의 센서 pose를 구합니다. 그리고 점의 측정 시각과 scan 종료 시각 사이의 상대 pose만큼 점을 옮깁니다. 이렇게 하면 모든 점을 같은 순간에 측정한 것처럼 됩니다. 이 보정이 없으면 20 m/s로 달리는 차는 0.1 s짜리 scan 한 번 동안 2 m를 움직이므로 벽이 비스듬히 밀려 보입니다(우리가 든 예입니다).
- **Doppler compensation** (FMCW-LIO에서 착안). 같은 backward propagation으로 점의 측정 시각과 scan 종료 시각 사이에 센서 속도가 변한 양을 구합니다. 이를 광선 방향으로 투영해 측정 Doppler에서 빼면, 모든 Doppler 값이 scan 종료 시각의 속도를 기준으로 맞춰집니다. 동적인 점은 2단계에서 이미 제거됐으므로 남은 값에는 ego motion만 들어 있습니다.

### 4단계: State estimation

**입력**은 걸러 내고 보정한 점들과 예측 state이고, **출력**은 보정된 state x̄와 covariance P̄입니다. 이것이 곧 odometry 출력입니다.

살아남은 점마다 residual 두 개를 계산합니다. Figure 4가 이를 그린 것입니다.

![Figure 4. Scan 점 하나(빨강)의 두 가지 residual. Geometry residual(ᵍr)은 주변 지도 점(초록, 파랑)에 맞춘 평면까지의 거리입니다. Doppler residual(ᵈr)은 점에서 센서(검은 삼각형)로 향하는 광선 위에 있고, 예측한 radial velocity와 측정한 값의 차이입니다. (논문 그림)](fig3.jpg)

**Geometry residual** (Eq. 9–10). 점을 world 좌표계로 변환합니다. m_W = T_wb · T_bs · m_S, 즉 extrinsic으로 센서에서 body로, 현재 pose로 body에서 world로 옮깁니다. 지도에서 가장 가까운 점 다섯 개를 ikd-Tree(FAST-LIO2의 incremental k-d tree)로 찾아 작은 평면을 맞추고, 그 normal을 u_j, 중심을 q_j라고 합니다. 그러면

```
ᵍr_j = u_jᵀ · ( T_wb · T_bs · m_S − q_j )
```

입니다. Scan 점에서 주변 평면까지의 부호 있는 거리입니다. Pose와 extrinsic이 완벽하고 노이즈가 없다면 0이 됩니다. 예를 들어 이웃 점들이 만드는 벽보다 8 cm 앞에 놓인 점의 residual은 0.08 m입니다.

**Doppler residual** (Eq. 11).

```
ᵈr_j = σ · ( r_j · R_sbᵀ · ( Rᵀ·v_b + (ω − b_ω) × p_sb )  −  v_j )
```

괄호 안은 velocity filter의 비교와 똑같습니다. 예측 Doppler에서 측정 Doppler를 뺀 값입니다. σ는 이번 scan과 직전 scan 사이의 시간 간격입니다. 예를 들어 차이가 0.2 m/s이고 scan 간격이 0.1 s이면 residual은 0.02 m입니다. σ를 곱하는 이유는 이렇게 볼 수 있습니다(우리 해석입니다). 속도 오차를 scan 한 주기 동안 쌓일 거리 오차로 바꿔서 geometry residual과 단위를 맞추는 것입니다.

움직이는 점은 이미 제거했는데 이 residual은 왜 더할까요? 관측하는 state가 다르기 때문입니다. Geometry residual은 pose와 extrinsic에 의존합니다. Doppler residual은 속도, rotation, 자이로 bias, extrinsic에 의존합니다. Geometry만 쓰면 속도는 scan마다 pose가 변하는 모습을 거쳐 간접적으로만 관측됩니다. Doppler가 있으면 점 하나하나가 속도를 직접 측정합니다. Radar 점이 적거나 특징 없는 도로처럼 geometry가 약한 장면에서도 속도는 정해집니다.

**합치기** (Eq. 12). Filter는 다음을 최소화하는 보정량 x̃를 찾습니다.

```
‖ x ⊟ x̂ ‖²_P̂   +   Σ_j ‖ ᵍr_j + ᵍH_j·x̃ + ᵈr_j + ᵈH_j·x̃ ‖²_R
```

- 첫째 항은 **prior**입니다. IMU 예측 x̂에서 멀어지지 말라는 항이고 covariance P̂로 가중합니다(⊟는 "manifold 위에서의 뺄셈"입니다).
- 둘째 항은 점 m개 전체에 대한 합입니다. ᵍH_j와 ᵈH_j는 두 residual의 Jacobian, 즉 state가 조금 변할 때 residual이 어떻게 변하는지를 나타냅니다. R은 측정 노이즈입니다.
- 인쇄된 식에서는 점 하나의 두 residual과 Jacobian을 더해서 항 하나로 만듭니다(쌓은 행렬이 H = [ᵈH_1 + ᵍH_1, …, ᵈH_m + ᵍH_m]ᵀ입니다). 둘을 별개의 행으로 두는 방식이 더 일반적인데, 공개된 코드가 어느 쪽인지는 확인하지 않았습니다.

해는 표준적인 Kalman 갱신이고(Eq. 13), gain은 다음과 같습니다.

```
K = ( Hᵀ·R⁻¹·H + P⁻¹ )⁻¹ · Hᵀ·R⁻¹
```

K는 residual을 얼마나 받아들일지를 정합니다. Prior가 불확실하고(P가 큼) 측정이 정밀하면(R이 작음) state가 크게 움직이고, 반대의 경우에는 거의 움직이지 않습니다. "Iterated"는 보정한 state에서 residual과 Jacobian을 다시 계산해 갱신을 수렴할 때까지 반복한다는 뜻입니다. 평면 대응과 선형화가 모두 state에 따라 달라지기 때문입니다. 수렴한 뒤의 covariance는 P̄ = (I − K·H)·P입니다(Eq. 14).

### 5단계: Loop closure

Front-end가 추정한 pose는 GTSAM graph의 odometry factor가 됩니다. ScanContext는 scan을 주변 환경을 요약한 작은 descriptor로 만들고 이전 keyframe들의 descriptor와 비교하는 place recognition 방법으로, loop 후보를 제안합니다. 검출된 loop는 상대 pose를 담은 factor가 되어 drift를 줄입니다. 그다음 graph를 최적화합니다.

논문이 설명하지 않는 것이 두 가지 있습니다. ScanContext를 성긴 radar point cloud에 어떻게 적용했는지, 그리고 loop 후보를 어떻게 검증하는지입니다. 그래도 효과는 측정되어 있습니다. 표의 "Doppler-Odometry"가 이 단계를 뺀 시스템입니다.

### 6단계: Online calibration

센서–IMU extrinsic을 이미 알고 있다면 back-end는 5단계의 loop closure 최적화만 수행합니다. Online calibration을 켜면 같은 graph에 factor가 세 종류 더 들어가 모두 다섯 종류가 됩니다.

![Figure 2 (오른쪽 부분). 시간축 위에 그린 online calibration의 factor graph. 위쪽 점선 궤적이 IMU frame, 아래쪽 파선 궤적이 radar frame입니다. Δt만큼 떨어진 두 시각 사이에 IMU pre-integration factor(빨간 호, 위), ego velocity factor(노란 호, 아래), odometry factor(파란 마름모)가 있습니다. R, T라고 적힌 청록 화살표가 두 frame을 잇는 extrinsic이고, 이것이 최적화하는 변수입니다(초록 상자). 진한 파란 호는 loop closure입니다. (논문 그림)](fig6.jpg)

| Factor | 구속하는 대상 | 항상 쓰는가 |
|---|---|---|
| Odometry | 연속한 keyframe 사이의 상대 pose. Front-end에서 옵니다 (Eq. 14) | 예 |
| Loop closure | 어떤 keyframe과 이전 keyframe 사이의 상대 pose (ScanContext) | 예 |
| IMU pre-integration | IMU가 본 keyframe 사이의 움직임 | Calibration을 켤 때만 |
| Ego velocity | Doppler에 least squares를 맞춰 구한 센서 속도. Velocity filter를 통과한 점만 씁니다 | Calibration을 켤 때만 |
| Extrinsic transform | 센서–IMU의 rotation과 translation. Front-end 추정값에서 가져옵니다 (Eq. 14) | Calibration을 켤 때만 |

논리를 우리 말로 풀면 이렇습니다. IMU factor는 IMU가 어떻게 움직였는지를, ego velocity factor는 센서가 어떻게 움직였는지를 말해 줍니다. 이 둘을 서로 맞아떨어지게 할 수 있는 것은 둘 사이의 강체 변환뿐입니다. 여기서 least squares가 다시 등장하지만 이번에는 안전한 자리입니다. Velocity filter를 거친 뒤, 정지한 것으로 확인된 점에만 적용하므로 "다수가 정지해 있다"는 가정이 처음부터 성립합니다. 논문은 loop closure가 extrinsic 추정을 전역적으로 구속한다고 덧붙이고, Figure 2에서도 추가 보정은 "Loop Detection: Yes"에서 시작됩니다.

저자들의 IMADAR 데이터셋에서 radar–IMU extrinsic은 전부 이 절차로 구한 값입니다. LiDAR–IMU extrinsic은 LI_Init으로 보정했습니다.

**설정 한눈에 보기.**

| 항목 | 값 |
|---|---|
| State | 24차원 (1단계) |
| 평면 맞추기 | 지도에서 가장 가까운 점 5개, ikd-Tree |
| 속도 임계값 Υ | 나와 있지 않음 |
| Doppler residual 가중 | σ = 연속한 scan 사이의 시간 |
| 측정 노이즈 R, IMU 노이즈 Q | 나와 있지 않음 (Q는 "IMU calibration에서 얻음") |
| Place recognition / graph solver | ScanContext / GTSAM |
| 구현 | C++, ROS1 |
| 컴퓨터 | AMD Ryzen 5600X (4.6 GHz), RAM 32 GB. GPU 언급은 없음 |

## 예시로 따라가기

**1부. Scan 하나에 들어 있는 점 다섯 개.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 차는 10 m/s로 직진하고, IMU 예측은 정확하며, Υ = 0.5 m/s라고 합시다. Doppler는 가까워지는 속도를 양수로 셉니다.

| 점 | 예측 (m/s) | 측정 (m/s) | 차이 | 판정 |
|---|---|---|---|---|
| 정면의 벽 | 10.0 | 10.1 | 0.1 | 정지, 유지 |
| 왼쪽 60° 방향의 기둥 | 5.0 | 4.9 | 0.1 | 정지, 유지 |
| 6 m/s로 멀어지는 앞차 | 10.0 | 4.0 | 6.0 | 동적, 제거 |
| 정면에서 20° 벗어난 방향에서 8 m/s로 마주 오는 차 | 9.4 | 16.9 | 7.5 | 동적, 제거 |
| 정면에서 1.5 m/s로 옆으로 걷는 보행자 | 10.0 | 10.0 | 0.0 | **정지로 판정되어 유지** |

각 행은 이렇게 계산합니다. 예측 = 10 × cos(각도). 측정 = (내 속도 − 대상이 나에게서 멀어지는 속도) × cos(각도). 마주 오는 차는 (10 + 8) × cos 20° = 16.9입니다.

마지막 행이 이 방법의 사각지대입니다. 광선을 가로지르는 움직임에는 radial 성분이 없습니다.

**2부. 논문에 실린 트램 장면.** Figure 3은 역 앞의 붐비는 교차로에서 기록한 장면입니다.

![Figure 3. 위: 카메라 영상. 차 앞에 트램(빨간 상자)과 차량 세 대(파란 상자)가 있습니다. 왼쪽 아래: velocity filter를 거친 radar 점. 보라색이 동적, 초록색이 정지입니다. 오른쪽 아래: least squares 방법. 파란 곡선은 방위각에 따라 맞춘 ego velocity이고, 초록 점은 inlier, 빨간 점은 outlier입니다. 점선 화살표는 트램과 차량을 각각의 radar 점과 이어 줍니다. (논문 그림)](fig2.jpg)

먼저 least squares 쪽을 확대해서 봅니다.

![Figure 3의 오른쪽 아래 패널. 점 하나가 radar 점 하나입니다. 가로축은 방위각(rad), 세로축은 측정 Doppler(m/s)입니다. 파란 곡선은 least squares로 구한 ego velocity 모델입니다. 초록은 이 방법이 inlier(정지)로 본 점, 빨강은 outlier입니다. 빨간 상자가 트램의 점들이고 곡선 위에 놓여 있습니다. (논문 그림)](fig10.jpg)

모델이 왜 곡선일까요? 정지한 점은 cosine 규칙을 따르므로, 방위각에 대해 그리면 정면에서 가장 높은 호 모양이 됩니다. 그래프에서 읽어 보면 맞춘 호는 방위각 0에서 약 6.5 m/s로 가장 높습니다. 즉 이 추정에 따르면 차는 대략 6.5 m/s로 전진하고 있습니다. 그래프에 있는 다른 것들도 살펴봅니다.

- **트램의 점들**(빨간 상자)은 호 위에 놓여 inlier로 분류됩니다. 곡선을 정하는 데 함께 쓰입니다.
- 방위각 0 근처에 약 2.5 m/s인 빨간 점이 한 줄 있고, 약 −3–−4 m/s인 점들도 있습니다. 추정이 예상하는 것보다 거리가 천천히 줄거나 오히려 늘어나는 물체입니다(파란 상자의 차량들로 보입니다. 우리 해석입니다).
- 0 m/s 근처의 작은 초록 무리는 곡선에서 멀리 떨어져 있는데도 "inlier"로 표시되어 있습니다. 논문에 설명은 없습니다.

이번에는 같은 scan을 velocity filter로 본 결과입니다.

![Figure 3의 왼쪽 아래 패널. 위에서 내려다본 radar 점을 velocity filter의 판정에 따라 색칠했습니다. 초록이 정지, 보라가 동적입니다. 빨간 상자가 트램이고 파란 상자 세 개가 앞의 차량들입니다. 그 사이에도 보라색 무리가 여럿 있습니다. (논문 그림)](fig9.jpg)

| 단계 | Least squares (오른쪽) | Velocity filter (왼쪽) |
|---|---|---|
| 기준 | 이 scan의 Doppler 측정값에 맞춘 곡선 | IMU 속도로 예측한 Doppler |
| 트램 | 트램의 점들이 곡선 위에 놓여(빨간 상자) 곡선을 결정하는 데 쓰입니다 | 보라색으로 표시되어 제거됩니다 |
| 곡선 아래의 점 무리 | 일부는 outlier(빨강), 일부는 inlier(초록)로 분류됩니다 | 앞의 차량들이 보라색으로 표시되어 제거됩니다(파란 상자) |
| 결과 | 논문의 표현으로, 트램의 Doppler를 "잘못 반영"합니다 | Scan matching에 쓸 정지 점 집합이 남습니다 |

이 그림을 읽을 때 주의할 점이 하나 있습니다(우리 해석입니다). 오른쪽 패널에 그려진 것은 least squares로 맞춘 곡선이지 IMU 예측이 아닙니다. 그래서 트램의 Doppler가 IMU 예측값에서 얼마나 벗어나는지는 이 그림만으로 알 수 없습니다. 그 부분은 왼쪽 패널의 보라색 표시와 논문의 서술을 믿는 수밖에 없습니다. 예측 Doppler와 측정 Doppler를 함께 그린 그래프가 있었다면 논증이 완결됐을 것입니다.

**3부. 시퀀스 하나에서 모듈을 하나씩 빼 보기.** 논문이 Snail-Radar 20240113/3(4.6 km, radar)에서 한 ablation은 각 단계가 무엇을 벌어 주는지 보여 주는 기록으로 읽을 수 있습니다. APE이고 단위는 m입니다.

| 구성 | APE (m) | 빠진 것 |
|---|---|---|
| 전체 시스템 | 1.532 | – |
| Loop closure 제외 (5단계) | 3.378 | 쌓인 drift를 없애지 못합니다 |
| Online calibration 제외 (6단계) | 4.140 | Extrinsic이 초기값에 머뭅니다 |
| Doppler residual 제외 (4단계) | 5.671 | 점마다 속도를 측정하지 못합니다 |
| Velocity filter 제외 (2단계) | 16.07 | 움직이는 점과 ghost가 정합과 지도에 들어갑니다 |

피해가 커지는 순서가 파이프라인의 순서와 같습니다. 앞에 있는 단계일수록 더 많은 것이 그 단계에 의존합니다.

## 결과

**실험 구성.** 데이터셋은 네 가지입니다.

| 데이터셋 | 사용한 센서 | 특징 |
|---|---|---|
| Snail-Radar | Continental ARS548 radar (FAST-LIO2는 이 데이터셋의 LiDAR 사용) | 0.5–8.5 km의 긴 주행 |
| HeRCULES | ARS548 radar와 Aeva FMCW LiDAR | 산길, 캠퍼스, 야간 주차장, 비 |
| NTU4DRadLM | Oculii Eagle radar | 손수레와 차량 |
| IMADAR (신규) | Altos V2 radar (77 GHz). Baseline용으로 Livox Mid-70 LiDAR 두 대 | 도심과 고속도로, 최고 110 km/h. 공개 데이터셋은 대부분 50 km/h 이하 |

IMADAR의 ground truth는 U-Blox F9 RTK-GNSS와 관성 항법을 결합해 얻었고, 논문은 cm 수준의 정확도라고 설명합니다. Figure 5가 실험 차량입니다.

![Figure 5. IMADAR 데이터를 기록한 플랫폼. 왼쪽은 시험 차량 지붕의 루프 랙(빨간 상자), 오른쪽은 CAD 모델로 Altos V2 radar, Livox Mid-70 LiDAR 두 대, IMU, 카메라, GNSS 안테나 두 개가 보입니다. (논문 그림)](fig7.jpg)

Metric은 두 가지입니다. **APE** (absolute pose error)는 trajectory 전체가 ground truth에서 벗어난 거리이고, 쌓인 drift를 보여 줍니다. **RPE** (relative pose error)는 한 frame에서 다음 frame으로의 움직임 오차이고 m와 °로 나타내며, 국소적인 정확도를 보여 줍니다. 둘 다 낮을수록 좋습니다. Snail-Radar와 HeRCULES는 수평면에서만 평가했고, NTU4DRadLM과 IMADAR는 3D로 평가했습니다. Baseline 숫자의 일부는 다른 논문(RAI-SLAM)에서 가져왔습니다. "Doppler-Odometry"는 loop closure를 뺀 버전입니다.

**Snail-Radar, APE (m), 긴 시퀀스** (첫 행만 LiDAR, 나머지는 radar)

| 방법 | 113/3 (4.6 km) | 115/2 (6.6 km) | 123/2 (8.5 km) |
|---|---|---|---|
| FAST-LIO2 + loop closure, LiDAR 사용 | 1.870 | 1.183 | 9.889 |
| KISS-ICP | 68.40 | 147.1 | 167.8 |
| Radar-ICP | 18.24 | 31.62 | 37.47 |
| 4DRadarSLAM | 53.23 | 491.2 | 454.5 |
| Graph-RIO | – | 763.4 | – |
| RIV-SLAM | 30.17 | 33.1 | 35.51 |
| Doppler-Odometry | 3.375 | 9.391 | 10.59 |
| **Doppler-SLAM** | **1.532** | **5.651** | **5.810** |

**Snail-Radar, APE (m), 짧은 시퀀스**

| 방법 | 113/1 (0.5 km) | 123/3 (2.2 km) |
|---|---|---|
| FAST-LIO2 + loop closure, LiDAR 사용 | 0.359 | 0.693 |
| KISS-ICP | 4.389 | 45.86 |
| Radar-ICP | 3.946 | 7.893 |
| 4DRadarSLAM | 8.908 | 142.1 |
| Graph-RIO | 9.523 | 497.0 |
| RIV-SLAM | 4.131 | 6.120 |
| Doppler-Odometry | 0.285 | 2.608 |
| **Doppler-SLAM** | 0.316 | 1.556 |

**Snail-Radar 113/3에서의 국소 정확도** (frame당 RPE)

| 방법 | RPE (m) | RPE (°) |
|---|---|---|
| FAST-LIO2 + loop closure, LiDAR 사용 | 0.007 | 0.011 |
| KISS-ICP (radar) | 0.240 | 0.155 |
| Radar-ICP | 0.238 | 0.156 |
| 4DRadarSLAM | 0.737 | 1.170 |
| RIV-SLAM | 0.213 | 0.142 |
| Doppler-SLAM (radar) | 0.150 | 0.111 |

**HeRCULES, APE (m)**

| 시퀀스 | FAST-LIO2 + LC (LiDAR) | Doppler-SLAM (FMCW LiDAR) | Doppler-SLAM (radar) |
|---|---|---|---|
| Mountain (4 km) | 4.595 | 4.498 | 43.05 |
| Library (1.6 km) | 5.234 | 3.365 | 13.24 |
| Sports Complex (1.4 km) | 2.114 | 2.069 | 2.718 |
| Parking Lot 3 Night (0.5 km) | 1.828 | 1.642 | **0.717** |
| Street (1 km, 비) | 2.966 | 2.813 | 7.448 |

**HeRCULES, radar 방법만, APE (m)**

| 시퀀스 | RIV-SLAM | Radar-ICP | Doppler-SLAM (radar) |
|---|---|---|---|
| Mountain | 206.9 | 118.6 | 43.05 |
| Library | 4.175 | 10.23 | 13.24 |
| Sports Complex | – | 7.125 | 2.718 |
| Parking Lot 3 Night | 2.380 | 3.414 | 0.717 |
| Street | 10.74 | 11.66 | 7.448 |

**NTU4DRadLM, APE (m)**

| 방법 | cp (손수레, 0.25 km) | loop2 (차량, 4.79 km) | loop3 (차량, 4.23 km) |
|---|---|---|---|
| 4DRadarSLAM | 0.861 | 43.67 | 334.7 |
| Go-RIO | 1.035 | – | 52.74 |
| Doppler-Odometry | 3.267 | 50.56 | 48.34 |
| **Doppler-SLAM** | 1.508 | 4.278 | 8.182 |

**IMADAR (고속 주행), APE (m), 괄호 안은 RPE (m)**

| 시퀀스 | FAST-LIO2, LiDAR 한 대 | FAST-LIO2-Multi, LiDAR 두 대 | Doppler-SLAM, radar |
|---|---|---|---|
| WoehrSee (7.1 km) | 24.89 (0.22) | 18.65 (0.115) | 30.55 (0.178) |
| HBF (4.7 km) | 15.56 (0.29) | 2.50 (0.104) | 8.46 (0.21) |
| N4 (15.4 km) | 138.77 (0.252) | 58.75 (0.153) | 102.9 (0.216) |

![Figure 7. IMADAR "HBF". 중앙역 주변을 도는 도심 경로입니다. 노랑은 radar를 쓴 Doppler-SLAM, 초록은 LiDAR 한 대를 쓴 FAST-LIO2, 파랑은 LiDAR 두 대를 쓴 FAST-LIO2, 검은 점선은 ground truth입니다. 가운데의 긴 도로와 오른쪽의 작은 loop에서 초록 경로가 나머지와 벌어집니다. (논문 그림)](fig5.jpg)

![Figure 6. IMADAR "WoehrSee". 호수를 한 바퀴 도는 경로이고 색은 같습니다. 여기서는 radar 결과(노랑)가 셋 중 가장 나쁩니다. 아래쪽에서 바깥으로 부풀고, 왼쪽 아래의 작은 우회 구간에서 모양이 다릅니다. (논문 그림)](fig8.jpg)

**Ablation: 모듈을 하나씩 뺐을 때** (APE m, 괄호 안은 RPE m / °)

| 구성 | Radar, Snail-Radar 113/3 | FMCW LiDAR, HeRCULES Street |
|---|---|---|
| Velocity filter 제외 | 16.07 (0.216 / 0.373) | 11.06 (0.112 / 0.102) |
| Doppler residual 제외 | 5.671 (0.149 / 0.111) | 3.350 (0.071 / 0.080) |
| Online calibration 제외 | 4.140 (0.159 / 0.111) | 3.476 (0.052 / 0.038) |
| Loop closure 제외 | 3.378 (0.151 / 0.113) | 2.940 (0.046 / 0.039) |
| 전체 시스템 | **1.532** (0.150 / 0.111) | **2.813** (0.029 / 0.024) |

**Scan당 계산 시간 (ms)**

| 모듈 | Radar (113/3) | FMCW LiDAR (Street) |
|---|---|---|
| Velocity filter | 0.024 | 0.175 |
| Doppler residual | 1.877 | 10.8 |
| Online calibration | 0.036 | 0.097 |
| Loop closure | 37.72 | 137 |

숫자를 읽는 법은 다음과 같습니다.

- **Radar 방법끼리 비교하면 격차가 큽니다.** Snail-Radar의 긴 시퀀스 세 개에서 Doppler-SLAM의 오차는 다른 radar 방법 중 가장 좋은 것의 5분의 1에서 12분의 1 수준이고, loop closure를 빼도 다른 radar 방법을 모두 앞섭니다. Graph-RIO는 다섯 시퀀스 중 두 개에서 아예 실패합니다.
- **Snail-Radar에서 radar와 LiDAR를 비교하면 3 대 2입니다.** Radar를 쓴 Doppler-SLAM이 113/3, 123/2, 그리고 짧은 113/1(0.316 m 대 0.359 m)에서 LiDAR를 쓴 FAST-LIO2보다 좋습니다. 115/2와 123/3(0.693 m 대 1.556 m)에서는 LiDAR가 확실히 좋습니다.
- **국소적으로는 radar가 여전히 LiDAR보다 스무 배쯤 거칩니다.** 113/3에서 frame 사이 RPE는 radar Doppler-SLAM이 0.150 m, LiDAR가 0.007 m인데 APE는 radar 쪽이 조금 더 좋습니다. Radar의 frame 사이 오차는 쌓이는 bias가 아니라 평균하면 상쇄되는 노이즈에 가깝고, Doppler 측정이 속도가 drift하지 않게 잡아 주기 때문으로 보입니다(우리 해석입니다).
- **Loop closure가 항상 이득은 아닙니다.** 0.5 km짜리 113/1에서는 loop closure를 뺀 쪽이 조금 더 좋습니다(0.285 m 대 0.316 m). NTU4DRadLM의 긴 차량 loop에서는 결정적입니다. 50.56 → 4.278 m, 48.34 → 8.182 m입니다.
- **FMCW LiDAR에서는 개선이 분명하지만 크지는 않습니다.** HeRCULES의 다섯 시퀀스 모두에서 FAST-LIO2보다 좋고, 개선 폭은 2%(Sports Complex, Mountain)에서 36%(Library) 사이입니다. RPE가 항상 더 좋은 것은 아닙니다(Mountain에서 0.128 m 대 0.085 m).
- **HeRCULES의 radar 결과는 엇갈립니다.** 표 전체에서 가장 좋은 숫자가 Parking Lot 3 Night의 radar 결과(0.717 m)입니다. 반면 Mountain은 43 m이고(다른 radar 방법은 119 m와 207 m), Library에서는 radar Doppler-SLAM(13.24 m)이 RIV-SLAM(4.175 m)과 Radar-ICP(10.23 m) 둘 다에 뒤집니다.
- **NTU4DRadLM.** 차량으로 달린 loop 두 개에서는 4.278 m와 8.182 m를 기록했고, 가장 좋은 baseline은 43.67 m와 52.74 m입니다. 0.25 km의 손수레 시퀀스에서는 오히려 나쁩니다(1.508 m, 4DRadarSLAM은 0.861 m).
- **고속 주행에서는 LiDAR 두 대가 여전히 모든 시퀀스에서 가장 좋습니다.** 논문은 갱신 주기가 더 빠르고 시야각이 더 넓기 때문이라고 설명합니다. Radar는 HBF와 N4에서 LiDAR 한 대를 쓴 FAST-LIO2를 앞서고 WoehrSee에서는 뒤집니다(Figure 6). 15.4 km에서 102.9 m는 작은 오차가 아닙니다.
- **가장 중요한 모듈은 velocity filter입니다.** 이것을 빼면 오차가 radar에서 약 10배, FMCW LiDAR에서 약 4배로 커집니다. 나머지 모듈은 각각 radar에서 대략 2–4배의 차이를 만들고, LiDAR에서는 차이가 훨씬 작습니다.
- **계산 비용이 작습니다.** Doppler와 관련된 부분은 radar scan당 2 ms 미만, LiDAR scan당 약 11 ms입니다(LiDAR의 point cloud가 더 조밀합니다). 가장 비싼 모듈은 loop closure이고, 논문은 그래도 실시간 범위 안이라고 말합니다. Scan당 전체 시간과 센서의 frame rate는 나와 있지 않습니다.

## 한계

- **Doppler 센서가 있어야 합니다.** 4D radar는 차량에 점점 많이 쓰이지만 FMCW LiDAR는 아직 드뭅니다. Time-of-flight LiDAR로는 이 방법을 전혀 쓸 수 없습니다.
- **절대적인 정확도에서는 radar가 여전히 LiDAR에 크게 못 미칩니다.** 길거나 경사가 있는 경로에서 그렇습니다(Mountain 43 m, N4 103 m).
- **Filter가 IMU 예측을 그대로 믿습니다.** 예측 속도가 틀리면(bias가 나쁘거나 시작할 때 extrinsic이 틀린 경우) 정지한 점을 버리거나 움직이는 점을 남깁니다. Υ는 사람이 정하는 값인데 논문에 값이 없고 민감도 분석도 없습니다.
- **Doppler로는 radial 방향 움직임만 보입니다.** 광선을 가로질러 움직이는 물체는 Doppler가 거의 0이어서 정지한 것으로 통과합니다.
- **동적인 점은 버릴 뿐 tracking하지 않습니다.** 움직인다는 사실은 알지만 어떻게 움직이는지는 추정하지 않습니다.
- **평가 방식.** Snail-Radar와 HeRCULES는 평면에서만 평가했고, baseline 숫자의 일부는 다른 논문에서 가져왔습니다. Ablation은 센서마다 시퀀스 하나만 사용했습니다.
- **Online calibration의 정확도를 직접 측정하지 않았습니다.** 논문은 이 기능을 켜면 trajectory가 좋아진다는 것만 보여 주고, 추정한 extrinsic이 얼마나 정확한지는 보고하지 않습니다(우리가 확인한 점입니다).
- **Radar에서의 loop closure는 내부를 알 수 없습니다.** ScanContext를 성긴 radar 점에 어떻게 썼는지, 잘못된 loop를 얼마나 자주 찾는지 논문은 다루지 않습니다.
- **논문 안에 작은 불일치가 있습니다.** Eq. 5의 Doppler 부호가 Eq. 7, 11과 다릅니다. 113/3에서 loop closure를 뺀 결과가 ablation 표에는 3.378 m, 본 표에는 3.375 m(Doppler-Odometry)로 적혀 있습니다. 본문은 HeRCULES 시퀀스 세 개를 꼽아 Doppler-SLAM이 FAST-LIO2보다 좋다고 하는데, 표에서는 다섯 개 모두 좋습니다.

## 궁금할 만한 질문

**Q. IMU 없이 Doppler 측정값만으로 ego velocity를 구하면 안 되나요?**
그것이 least squares 방법이고, 점 대부분이 정지해 있으면 잘 동작합니다. 이 방법은 모든 점에 속도 하나를 맞추고 그 위에 놓인 점을 정지로 보기 때문에, Figure 3의 트램처럼 큰 움직이는 물체가 추정을 끌고 갈 수 있습니다. IMU는 장면에 무엇이 있는지와 무관한 기준을 줍니다. Doppler-SLAM도 least squares를 쓰기는 하지만 back-end에서만, 그리고 velocity filter를 이미 통과한 점에만 씁니다.

**Q. IMU 예측 자체가 틀리면 어떻게 되나요?**
그러면 filter가 좋은 점을 버리거나 나쁜 점을 남깁니다. 논문은 이 경우를 분석하지 않습니다. 위험을 줄여 주는 요소는 두 가지입니다. 예측은 scan 한 주기 동안만 맞으면 되고, bias와 extrinsic이 state에 들어 있어서 scan마다 residual로 보정됩니다. 가장 취약한 순간은 시작 직후로 보입니다(우리 해석입니다). 초기 extrinsic이나 bias가 나쁘면 그것을 바로잡아 줄 점들을 filter가 버리기 때문입니다. 이런 경우까지 감당하도록 Υ를 어떻게 정하는지는 논문에 없습니다.

**Q. Doppler residual에 scan 간격 σ를 곱하는 이유는 무엇인가요?**
논문은 σ를 "이번 frame과 직전 frame 사이의 시간 간격"이라고 정의할 뿐입니다. 우리 해석은 이렇습니다. 속도 오차에 시간을 곱하면 거리가 되므로, Doppler residual이 함께 쓰이는 point-to-plane 거리와 같은 단위가 됩니다. 그 결과 Doppler 항의 비중이 scan rate에 따라 달라지는데, 논문은 이 부작용을 다루지 않습니다.

**Q. 움직이는 점은 filter가 제거하는데, Doppler residual은 어디에 쓰이나요?**
이 residual은 움직이는 물체와 상관이 없습니다. 정지한 점의 Doppler는 광선 하나의 방향으로 센서 자신의 속도를 직접 측정한 값입니다. 서로 다른 방향에 있는 정지 점 수백 개가 scan 한 번에 속도 벡터 전체를 측정하고, 이 측정은 지도와 무관합니다. Ablation에서 이 residual을 빼면 radar 오차가 1.532 m에서 5.671 m로 커집니다.

**Q. 일반적인(time-of-flight) LiDAR에도 도움이 되나요?**
아니요. 이 방법의 모든 부분이 점마다 측정한 Doppler를 필요로 합니다. FMCW LiDAR에서는 HeRCULES 기준으로 FAST-LIO2보다 APE가 2–36% 좋아집니다. 큰 개선은 점 정합만으로는 약한 radar 쪽에서 나옵니다.

**Q. Calibration target 없이 extrinsic을 어떻게 보정하나요?**
같은 움직임을 두 가지로 기술한 것을 비교합니다. IMU는 body가 어떻게 움직였는지 알려 주고, 정지한 점들의 Doppler는 센서가 어떻게 움직였는지 알려 줍니다. 둘 사이의 rotation과 lever arm이 맞아야만 이 둘이 일치합니다(translation은 Eq. 6의 lever-arm 항에서 드러나고, 차가 회전할 때만 관측됩니다). 논문은 여기에 loop closure를 전역 제약으로 더합니다. Calibration을 켜면 trajectory가 좋아진다는 것은 보고하지만(113/3에서 4.140 → 1.532 m), 추정한 extrinsic 자체의 정확도는 제시하지 않습니다.

**Q. 직접 돌려 보려면 무엇이 필요한가요?**
점마다 Doppler 값을 출력하는 4D radar 또는 FMCW LiDAR, 그것과 시간 동기가 맞는 IMU, ROS1, 그리고 공개된 C++ 코드와 GTSAM입니다. CPU만 있으면 됩니다. 센서–IMU extrinsic의 초기 추정값과, 센서의 속도 노이즈에 맞는 Υ 값이 필요합니다. Υ에 대해서는 논문에 정하는 방법도 숫자도 없습니다.

## 실전 관점

**주차 스택에서의 위치.** 학습한 detector도, 여러 frame에 걸친 tracking도 없이 점마다 "움직이는가?"를 알려 주는 정보는 주차 스택에서 두 번 쓸모가 있습니다. SLAM은 더 깨끗한 지도를 얻습니다. Planner 입장에서는 걸러진 점이 노이즈가 아니라 radial velocity까지 측정된 이동 장애물입니다. 이 점들을 clustering하면 이동 장애물 후보를 싸게 얻을 수 있고, tracker가 확정하기 전에도 sampling-based planner가 속도를 고려한 비용으로 다룰 수 있습니다. 논문에서 radar 결과가 가장 좋은 곳도 주차 스택이 관심을 두는 환경입니다. 야간 주차장에서 0.717 m를 기록했고, 그 시퀀스의 모든 LiDAR 방법보다 좋습니다. 다만 0.5 km짜리 시퀀스 하나이므로 지나치게 큰 의미를 두어서는 안 됩니다.

**실제 차에서 문제가 될 부분.**

- **주차 속도.** 걷는 속도로 움직이면 Doppler 값이 모두 작아서 센서의 속도 분해능에 가까워집니다. 50 km/h로 달릴 때보다 Υ의 영향이 훨씬 크고, 주차 칸에서 천천히 빠져나오는 차는 노이즈에 묻힐 수 있습니다.
- **급한 회전.** 주차에서는 저속에서 yaw rate가 큽니다. 그러면 예측 Doppler에서 Eq. 6의 lever-arm 항이 차지하는 비중이 커지고, extrinsic translation의 오차가 곧바로 잘못된 "동적" 판정으로 이어집니다.
- **Multipath.** 콘크리트 벽과 기둥은 강한 radar ghost를 만듭니다. Filter는 Doppler가 맞지 않는 ghost는 제거하지만, 우연히 정지한 것처럼 보이는 ghost는 남습니다.
- **가로지르는 움직임.** 주차된 차 사이에서 걸어 나오는 보행자는 대부분 광선을 가로질러 움직입니다. 1부에서 본 사각지대입니다.
- **센서.** 흔한 AVM 기반 SLAM 스택에는 Doppler 센서가 없습니다. 이 방법을 쓰려면 4D radar를 추가해야 하고, 이것은 소프트웨어 수정이 아니라 하드웨어 결정입니다.

**일주일 안에 해 볼 실험.** 코드와 IMADAR 데이터셋이 공개되어 있습니다. HeRCULES의 Parking Lot 3 Night과 Snail-Radar 시퀀스 하나에 Doppler-SLAM을 돌린 뒤, Υ를 바꿔 가면서 ego 속도가 낮을 때 움직이는 차량의 점이 얼마나 걸러지지 않고 남는지 셉니다. 붐비는 scan 하나를 골라 예측 Doppler와 측정 Doppler를 함께 그려 보는 것도 좋습니다. Figure 3에 빠져 있는 바로 그 그래프입니다. 하드웨어를 고민하기 전에 이 아이디어가 주차 속도에서도 통하는지 알 수 있습니다.

**논문 아이디어.** 저속 주차장 SLAM을 위해 Doppler ego velocity와 **wheel odometry**를 융합합니다. 두 속도 정보는 실패하는 방식이 다릅니다(바퀴는 미끄러지고 radar는 ghost를 봅니다). 그리고 저속에서는 노이즈가 큰 IMU 예측 대신 wheel 신호가 기준 속도 역할을 할 수 있습니다. 걸러 낸 동적 cluster를 이동 장애물로 planner에 넘기는 것까지 포함하면 robust SLAM과 motion planning을 한 시스템 안에서 연결하게 됩니다.

## 용어 정리

- **Doppler velocity**: 센서를 기준으로 한 점의 radial 방향 속도. 4D radar와 FMCW LiDAR가 직접 측정합니다.
- **4D radar**: 점마다 거리, 방위각, 고도각, Doppler를 돌려주는 차량용 radar.
- **FMCW LiDAR**: frequency-modulated continuous-wave 방식의 LiDAR. Time-of-flight LiDAR와 달리 점마다 Doppler를 측정합니다.
- **Velocity filter**: 측정한 Doppler가 IMU 기반 ego velocity로 예측한 Doppler와 맞는 점만 남기는 장치.
- **Doppler residual**: 점의 예측 Doppler에서 측정 Doppler를 뺀 값. Scan matching의 비용 항으로 씁니다.
- **Lever-arm 항**: 센서가 IMU에서 떨어진 곳에 달려 있고 차량이 회전할 때 센서에 추가로 생기는 속도.
- **Ghost point**: multipath 반사 때문에 생기는 가짜 radar 점.
- **Online extrinsic calibration**: 주행 중에 센서와 IMU 사이의 변환을 추정하는 것. 이 논문에서는 loop closure가 일어날 때 보정됩니다.
