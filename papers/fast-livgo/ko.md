> **TL;DR** FAST-LIVO2(LiDAR + IMU + 카메라 odometry)는 좁은 범위에서는 매우 정확하지만, 먼 거리를 가면 drift가 쌓이고 기하 구조와 texture가 함께 빈약한 곳에서는 실패할 수 있습니다. FAST-LIVGO는 GNSS의 raw Doppler와 time-differenced carrier phase를 같은 Kalman filter에 넣습니다. 핵심은 심판을 정하는 규칙입니다. Odometry Hessian의 가장 작은 eigenvalue를 보고, odometry가 GNSS를 검사할지 아니면 GNSS를 믿고 odometry를 바로잡을지 결정합니다. 하늘이 트인 시퀀스 5개에서 오차가 0.09–0.23 m로 줄고(FAST-LIVO2는 0.16–1.44 m), 이 규칙을 빼면 GNSS가 나쁜 곳에서 filter가 발산합니다.

| 한눈에 보기 | |
|---|---|
| **과제** | 길고 빠른 주행에서도 전역적으로 일관되고, LiDAR·카메라·GNSS 중 하나가 무너지는 구간도 버티는 odometry와 mapping |
| **입력 → 출력** | LiDAR + 카메라 + IMU + GNSS raw 측정값(Doppler, carrier phase, pseudorange) → ESIKF 하나에서 pose, 속도, 지도 |
| **핵심 아이디어** | Doppler와 time-differenced carrier phase를 tight하게 융합하고, LiDAR-visual odometry의 degeneracy 수준에 따라 GNSS를 odometry로 검사할지 그 검사 없이 받아들일지 정합니다 |
| **실험 환경** | M3DGR(시퀀스 7개, RTK ground truth), 자체 고정익 UAV 비행(20 m/s)과 실내외를 오가는 handheld 보행(정성 평가) |
| **대표 결과** | 하늘이 트인 5개 시퀀스에서 ATE 0.09–0.23 m(FAST-LIVO2는 0.16–1.44 m). Rejection 모듈을 빼면 GNSS가 나쁜 두 시퀀스에서 filter가 발산 |
| **코드** | 코드 공개 여부는 나와 있지 않습니다. UAV와 handheld 데이터셋은 공개하겠다고 밝혔습니다 |

## 왜 이 논문인가

지하 주차장을 빠져나오는 차를 생각해 봅시다. 안에서는 GNSS가 없었고 odometry (주행 거리 추정)는 몇 분째 drift가 쌓였습니다. 출구 경사로에서 GNSS가 다시 잡히지만, 처음 들어오는 신호는 건물에 반사된 것입니다. 같은 순간 LiDAR는 아무것도 없는 콘크리트 벽만 보고 있을 수 있습니다.

Filter는 어느 센서를 믿어야 할까요? Odometry가 항상 GNSS를 거부할 수 있게 하면, drift가 쌓인 odometry가 자신을 고쳐 줄 측정값을 버립니다. GNSS를 항상 받아들이면 반사된 신호가 trajectory를 옆으로 끌고 갑니다.

Degeneracy (퇴화)를 다루는 논문은 대부분 degenerate한 registration을 어떻게 복구할지 묻습니다. 이 논문은 degeneracy 신호를 다른 용도로 씁니다. **누구를 믿을지 정하는 데** 씁니다. 논문은 짧고 평가도 빈약하지만, 이 아이디어는 어떤 센서 쌍에도 적용할 수 있고 실내 주차 차량이 쓰는 센서도 예외가 아닙니다.

GNSS의 raw 측정값(수신기가 내놓는 위치가 아니라)이 LiDAR filter에 어떻게 들어가는지 배우기에도 좋은 짧은 논문입니다. "Doppler", "carrier phase", "RAIM"이 아직 낯선 단어라면, 아래에서 논문의 식을 따라가며 하나씩 설명합니다.

## 먼저 알아둘 것

- **ESIKF와 FAST-LIVO2.** Error-state iterated Kalman filter는 state(pose, 속도, IMU bias) 하나와 그 공분산을 유지합니다. IMU로 예측하고, 센서마다 자신의 residual로 그 예측을 보정합니다. FAST-LIVO2는 LiDAR의 point-to-plane residual과 카메라의 photometric residual로 이 과정을 수행하며, 이 논문의 기반 시스템입니다.
- **GNSS의 raw 측정값 세 가지.** **Pseudorange**는 신호 전파 시간으로 구한 위성까지의 거리이고 노이즈가 미터 수준입니다. **Doppler shift**는 상대 속도 때문에 생기는 주파수 변화여서, 위성을 향한 방향의 속도를 알려 줍니다. **Carrier phase**는 전파 자체의 위상입니다. 정밀도는 밀리미터 수준이지만 파장이 정수로 몇 개 들어가는지 모릅니다(integer ambiguity).
- **수신기 clock.** 세 측정값 모두 수신기의 값싼 clock으로 잽니다. Clock의 오프셋과 drift는 미지수여서 움직임과 함께 추정해야 합니다. 위성 시스템이 여러 개(GPS, BeiDou, Galileo, GLONASS)면 시스템마다 오프셋이 하나씩 있습니다.
- **Multipath와 NLOS.** 건물 근처에서는 신호가 직접 오는 것과 반사된 것이 함께 들어오거나(multipath), 반사된 것만 들어옵니다(non-line-of-sight). 그러면 측정한 거리가 실제보다 길어지는데, 신호만 봐서는 이를 알 수 없습니다.
- **Chi-square gating.** Kalman filter에서 outlier (이상치)를 거르는 표준적인 검사입니다. 현재 state로 측정값을 예측하고, 실제 측정값과의 차이(residual)를 filter가 예상하는 불확실성과 비교합니다. Residual이 그 불확실성에 비해 너무 크면 측정값을 버립니다. 이 검사는 예측이 정확한 만큼만 믿을 수 있습니다.
- **상태 진단 신호로서의 Hessian eigenvalue.** Registration 문제의 Hessian은 각 움직임 방향이 얼마나 강하게 구속되는지 나타냅니다. 가장 작은 eigenvalue가 가장 약하게 구속된 방향에 해당합니다. 이 값이 0에 가까우면 scan이 그 방향으로 미끄러져도 residual이 알아채지 못합니다. 이것이 degeneracy입니다.

## 문제

| 접근 | 작동 방식 | 실패하는 지점 |
|---|---|---|
| LIVO만 사용 (FAST-LIVO2) | LiDAR + 카메라 + IMU, 전역 기준 없음 | 거리에 따라 drift가 커지고 특히 높이(Z)에서 심합니다. 기하 구조와 texture가 함께 빈약하면 실패합니다. |
| Loose coupling GNSS (LIO-SAM + GPS) | 수신기가 계산한 위치를 factor로 추가 | 수신기의 해에 의존하므로 심한 multipath가 그대로 들어옵니다. |
| Tight coupling, pseudorange + Doppler (GVINS, GLIO) | Raw 측정값을 융합 | Pseudorange의 미터 수준 노이즈가 국소 정밀도를 제한합니다. |
| Tight coupling, carrier phase (LIGO) | LiDAR-inertial 시스템에 time-differenced carrier phase 추가 | 기하 구속에 의존하고, **어느** 센서가 실패하고 있는지에 따라 대응을 바꾸는 장치가 없습니다. |

**닭과 달걀 문제.** 나쁜 GNSS를 걸러 내려면 odometry의 예측과 비교해야 합니다. 이 방법은 odometry가 맞을 때만 통합니다. LIVO가 degenerate해지면 그 예측은 더 이상 심판 노릇을 할 수 없습니다. Odometry가 틀렸는데도 확신하고 있으면 gate가 좋은 GNSS를 버리고, 공분산이 부풀어 있으면 gate가 모든 것을 통과시킵니다. 그렇다고 gate를 아예 꺼 버리면, GNSS 환경이 나쁜 곳에서 multipath가 tightly coupled filter에 그대로 들어가고 filter는 여기에 매우 취약합니다.

**시간 동기 문제.** GNSS 수신기는 별도의 clock으로 동작합니다. 논문의 비행 속도인 20 m/s에서는 10 ms만 어긋나도 20 cm 오차가 됩니다(우리가 계산한 값).

**좌표계 문제.** Odometry는 시스템을 켠 자리에서 시작하는 local 좌표계에서 동작하고, GNSS는 지구 기준 좌표계에서 동작합니다. Raw 측정값을 state와 비교하려면 두 좌표계 사이의 회전과 이동, 그리고 IMU에서 안테나까지의 오프셋(lever arm)을 먼저 알아야 합니다.

## 핵심 아이디어

**LIVO의 degeneracy 수준**에 따라 outlier 제거 모드를 고릅니다.

LIVO update마다 Hessian의 가장 작은 eigenvalue λmin을 구합니다. 모드가 자꾸 바뀌지 않도록 sliding window로 평균을 냅니다(논문은 이 현상을 ping-pong effect라고 부릅니다). 그 평균을 임계값 λth와 비교합니다.

- **Mode A, LIVO가 정상일 때** (평균 λmin ≥ λth). Odometry가 심판입니다. 모든 GNSS 측정값은 LIVO 예측을 기준으로 한 chi-square test를 통과해야 합니다. 작은 multipath 오차까지 걸러 냅니다.
- **Mode B, LIVO가 나빠졌을 때** (평균 λmin < λth). Odometry는 더 이상 믿을 만한 심판이 아닙니다. Chi-square test를 건너뛰고, 수신기 수준의 검사를 통과한 GNSS 측정값을 모두 받아들입니다.

**비유.** 두 사람이 함께 산길을 갑니다. 한 사람은 걸음 수를 세고 나침반을 보며(odometry), 다른 사람은 휴대폰 GPS를 봅니다. 길이 잘 보일 때는 걸음을 세는 사람이 현재 위치를 알고 있으므로, 휴대폰 위치가 갑자기 50 m 튀면 "그럴 리 없다"며 무시합니다. 짙은 안개 속에서 걸음 수를 놓쳤다면 반대로 하는 것이 맞습니다. 휴대폰 신호가 쓸 만한지만 확인하고 GPS를 따라갑니다.

| | 일반적인 tightly coupled GNSS 융합 | FAST-LIVGO |
|---|---|---|
| GNSS를 판정하는 주체 | 항상 odometry의 예측 | Odometry가 정상일 때는 odometry, 아닐 때는 수신기 수준의 검사만 |
| Carrier phase | 과거 state를 추정기에 추가로 유지하거나 아예 쓰지 않음 | 직전 추정값을 anchor로 고정해 state를 늘리지 않음 |
| GNSS와의 시간 오프셋 | 알고 있다고 가정하거나 online으로 추정 | 속력 곡선 두 개를 한 번 맞춰서 구함(DTW) |

GNSS 쪽을 싸고 정밀하게 만드는 보조 아이디어가 두 가지 더 있습니다. Carrier phase는 두 epoch 사이의 **차이**만 써서 integer ambiguity를 풀 필요를 없애고, 직전 추정값을 상수로 취급해서 filter state가 커지지 않게 합니다.

## 작동 방식

```flow
1. 예측과 LIVO update | IMU propagation 뒤 ESIKF에서 FAST-LIVO2의 카메라, LiDAR update를 수행하고 Hessian의 가장 작은 eigenvalue를 기록합니다.
2. 위성 선별 | 신호가 약하거나 고도각이 낮은 위성을 빼고, single-point 해와 맞지 않는 위성도 뺍니다(RAIM).
3. 시간과 좌표계 정렬 | 한 번만 수행합니다. DTW로 clock 오프셋을, least squares로 local 좌표계에서 ENU로 가는 변환과 안테나 lever arm을 구합니다.
4. 모드 선택 | λmin의 window 평균을 λth와 비교해 chi-square gate(Mode A) 또는 전부 수용(Mode B)을 고릅니다.
5. Doppler update | 위성마다의 Doppler로 속도와 수신기 clock drift를 보정합니다.
6. TDCP update | 두 epoch 사이의 carrier phase 변화로 직전 GNSS epoch 이후의 이동량을 보정합니다.
```

![Figure 1. 시스템 구조입니다. 위쪽 줄들에서는 LiDAR, IMU, 카메라가 초록색 "EKF Process" 블록 안에서 FAST-LIVO2 update를 수행합니다. 맨 아래 줄(빨강)이 GNSS 경로입니다. 짙은 초록색 "Odometry" 선은 LIVO의 결과를 GNSS 검사 쪽으로 되돌려 보내는 경로입니다. (논문 그림)](fig1.jpg)

![Figure 1의 맨 아래 줄을 확대한 그림. GNSS 측정값은 outlier rejection을 거친 뒤, GNSS가 초기화될 때까지 "DTW & Yaw Online Alignment"를 반복하고("No"가 되돌아가는 선), 초기화가 끝난 뒤에야 filter에 들어갈 residual을 만듭니다("Yes"). 아래에서 올라오는 초록 화살표 두 개가 rejection과 정렬이 모두 기대는 odometry입니다. (논문 그림)](fig8.jpg)

**State.** 모든 값을 벡터 하나로 추정합니다.

```
x = [ R, p, v, b_g, b_a, g, γ, c·δt_r, δṫ_r ]
```

R, p, v는 local 좌표계에서 본 IMU의 자세, 위치, 속도이고, b_g와 b_a는 자이로와 가속도계의 bias, g는 중력입니다. δt_r은 수신기 clock 오프셋 **네 개**로 이루어진 벡터입니다. GPS, BeiDou, Galileo, GLONASS에 하나씩이고, 광속 c를 곱해 m 단위로 둡니다. δṫ_r은 clock drift입니다. 논문은 state를 정의하는 자리에서 γ를 설명하지 않습니다. 카메라 residual에서 γ가 노출 보정 파라미터로 쓰이므로, FAST-LIVO2에서 물려받은 노출 state일 것으로 보입니다(우리의 해석).

저자들이 직접 만든 플랫폼의 **하드웨어**는 Figure 3에 있습니다.

![Figure 3. 센서 구성입니다. (a) Handheld 장치로, 위에 GNSS 안테나, 그 아래에 RGB 카메라와 Livox Avia LiDAR, 옆에 u-blox ZED-F9P 수신기가 있습니다. (b) 같은 장치를 고정익 드론 아래에 단 모습입니다. (c, d) 드론을 위와 아래에서 본 사진입니다. (논문 그림)](fig6.jpg)

Livox Avia solid-state LiDAR, 산업용 global-shutter RGB 카메라, u-blox ZED-F9P GNSS 수신기를 씁니다. 하드웨어 trigger 동기화에는 PPS(pulse-per-second) 신호를 만드는 microcontroller를 씁니다. 어떤 컴퓨터에서 돌렸는지는 나와 있지 않습니다.

### 1단계: 예측과 LIVO update

**입력**은 IMU, LiDAR scan, 카메라 영상입니다. **출력**은 갱신된 state와 공분산, 그리고 숫자 λmin입니다.

이 단계는 FAST-LIVO2 그대로입니다.

- **Propagation.** 마지막 update 이후의 IMU 측정값을 적분해 state x̂와 공분산 P̂를 예측합니다. 수신기 clock 오프셋은 drift가 일정하다는 모델로 전파합니다(오프셋이 drift × 시간만큼 늘어납니다). 역방향으로 한 번 더 전파해서 모든 LiDAR 점을 scan이 끝나는 시각으로 옮겨 motion distortion을 없앱니다.
- **LiDAR update.** 왜곡을 보정한 점을 예측 pose로 local 좌표계에 놓고 VoxelMap에서 찾습니다. VoxelMap은 voxel마다 법선 n과 중심 q를 가진 평면을 저장하는 voxel map입니다. Residual은 점에서 그 평면까지의 거리입니다.

```
r_L = nᵀ · ( T · p − q )
```

- **Visual update.** Feature matching이 없는 direct 방법입니다. 기준 영상 patch가 저장된 지도 점을 새 영상에 투영하고, 두 patch의 밝기 차이를 residual로 씁니다. 원근 차이는 affine warp로, 노출 차이는 계수 γ로 보정합니다.

ESIKF는 카메라 update와 LiDAR update를 차례로 적용합니다. 그 과정에서 update의 Hessian이 만들어집니다. 논문은 그 **가장 작은 eigenvalue λmin**을 "국소적인 기하/texture 구속의 세기를 나타내는 믿을 만한 척도"로 씁니다. 4단계가 LIVO에서 필요로 하는 것은 이 숫자 하나뿐입니다.

### 2단계: 위성 선별

**입력**은 한 epoch의 GNSS raw 관측값입니다. **출력**은 GNSS 정보만으로 봤을 때 정상으로 보이는 부분집합입니다. 논문은 이 단계를 RAIM(receiver autonomous integrity monitoring)이라고 부릅니다.

거르는 기준은 세 가지입니다.

1. Carrier-to-noise density C/N0가 35 dB-Hz 미만인 신호를 뺍니다. 약한 신호는 반사되었거나 가려진 신호인 경우가 많습니다.
2. 고도각이 15° 미만인 위성을 뺍니다. 지평선 가까이에서 오는 신호는 대기를 더 길게 지나고 건물에 더 많이 부딪힙니다.
3. 남은 위성의 pseudorange로 least squares를 풀어 single-point position (SPP)을 계산합니다. Pseudorange residual이 "전체 분포에서 크게 벗어나는" 위성은 제외합니다. 정확한 규칙은 나와 있지 않습니다.

이 단계가 필요한 이유는, odometry에 의존하지 않는 유일한 보호 장치이기 때문입니다. Mode B(4단계)에서는 이것이 **유일한** 보호 장치입니다.

이 모든 과정에 앞서 위성 위치와 GNSS 관측값을 지구 중심 좌표계(ECEF)에서 local East-North-Up (ENU) 좌표계로 바꿉니다. 아래의 GNSS 식은 모두 ENU에서 씁니다.

### 3단계: 시간과 좌표계 정렬 (초기화)

**입력**은 일정 구간의 LIVO 출력과 GNSS 출력입니다. **출력**은 두 clock 사이의 시간 오프셋, local 좌표계에서 ENU로 가는 변환, 안테나 lever arm입니다. GNSS가 "초기화"될 때까지 수행합니다(확대한 Figure 1의 마름모). 논문의 설명으로는 그 뒤에는 이 값을 다시 추정하지 않고 사용만 합니다.

**시간: Dynamic Time Warping (DTW).** LiDAR, 카메라, IMU는 하드웨어로 동기화되어 있지만 GNSS는 그렇지 않습니다. 여기서 이용하는 성질은 **속력**, 즉 속도 벡터의 크기가 좌표계가 어떻게 회전해 있든 같은 숫자라는 점입니다. 그래서 좌표계 정렬을 모르는 상태에서도 두 곡선을 비교할 수 있습니다.

```
시간에 따른 LIVO 속력:   ‖v_LIVO(t)‖
시간에 따른 GNSS 속력:   ‖v_GNSS(t)‖   (Doppler에서 구함)
```

DTW는 한 곡선을 다른 곡선에 대응시키는 가장 좋은 방법을 찾습니다. 한 곡선을 통째로 밀어 보는 단순한 cross-correlation과 달리 DTW는 대응 관계가 국소적으로 늘어나는 것을 허용하므로, 샘플링 간격이 고르지 않거나 clock이 조금씩 밀려도 잘 버팁니다. 이렇게 구한 지연 시간 δt를 GNSS timestamp에서 빼 줍니다. 여기서 알아 둘 점이 있습니다. 플랫폼이 가속하고 감속해야 합니다. 속력이 일정하면 두 곡선이 모두 평평한 직선이어서 지연을 볼 수 없습니다(우리의 해석).

**좌표계: least squares.** 동기화된 epoch k마다, GNSS가 측정한 안테나 위치는 LIVO가 구한 IMU 위치를 lever arm만큼 옮기고 ENU로 변환한 것과 같아야 합니다.

```
p_antenna,k (ENU) = R_EG · ( p_I,k + R_I,k · t_r ) + p_EG
```

p_I,k와 R_I,k는 LIVO가 구한 IMU의 위치와 자세, t_r은 IMU 좌표계에서 본 IMU에서 안테나까지의 lever arm, (R_EG, p_EG)는 local 좌표계에서 ENU로 가는 회전과 이동입니다. R_EG, p_EG, t_r을 미지수로 두고 N개 epoch에 대한 오차 제곱의 합을 최소화합니다. 말로 하면, odometry 궤적을 GNSS 궤적 위에 가장 잘 포개는 강체 변환 하나와 안테나 오프셋 하나를 찾는 것입니다.

Lever arm이 왜 중요한지 숫자로 보겠습니다(지어낸 숫자입니다). 안테나가 IMU에서 0.3 m 떨어져 있고 회전 속도가 0.5 rad/s면 안테나는 IMU와 0.15 m/s 다르게 움직입니다. Doppler의 정밀도보다 훨씬 큰 값이어서, 무시하면 회전할 때마다 체계적인 오차가 들어갑니다.

### 4단계: 모드 선택

**입력**은 LIVO update마다 나오는 λmin입니다. **출력**은 현재 GNSS epoch에 적용할 Mode A 또는 Mode B입니다.

```
λ̄min = sliding window 안의 λmin 평균
Mode A  :  λ̄min ≥ λth      (LIVO가 잘 구속됨)
Mode B  :  λ̄min < λth      (LIVO가 나빠짐)
```

**Mode A.** 2단계를 통과한 GNSS 측정값 z_j는 다음을 만족할 때만 남깁니다.

```
r_jᵀ · ( H_j · P̂ · H_jᵀ + V_j )⁻¹ · r_j  <  χ²th
```

r_j는 측정값과, LIVO로 예측한 state가 말하는 값 사이의 residual입니다. H_j는 측정 Jacobian, P̂는 예측된 state 공분산, V_j는 측정 노이즈입니다. 따라서 괄호 안은 filter가 이 residual에 대해 **예상하는** 분산입니다. 풀어 쓰면, residual의 제곱을 예상 분산 단위로 잰 값이 임계값보다 작아야 합니다.

스칼라로 예를 들어 보겠습니다(지어낸 숫자입니다. 3.84는 자유도 1일 때 교과서에 나오는 95% 임계값이고, 논문은 χ²th 값을 밝히지 않습니다). Residual의 예상 표준편차가 1.1 cm, 즉 분산이 1.25 cm²라고 합시다.

- 깨끗한 위성, residual 0.5 cm: 0.25 / 1.25 = 0.2 → 통과.
- 약한 multipath가 낀 위성, residual 3 cm: 9 / 1.25 = 7.2 → 거부.

Mode A가 "미세한 multipath 편차"까지 걸러 낼 수 있는 이유가 이것입니다. LIVO가 정확한 동안에는 예상 분산이 아주 작아서 3 cm짜리 이상도 두드러집니다.

**Mode B.** LIVO가 나빠지면 같은 검사가 두 가지 방식으로 실패합니다. 공분산 P̂가 부풀어서 예상 표준편차가 예컨대 30 cm가 되면, multipath가 낀 위성의 점수가 9 / 900 = 0.01이 되어 그냥 통과합니다. Gate가 열려 있는데 검사하는 척만 하는 셈입니다. 반대로 filter가 틀렸는데도 확신하고 있으면 좋은 위성이 거부됩니다. 논문의 답은 검사하는 척을 그만두는 것입니다. 이 검사를 "적응적으로 중단"하고 RAIM을 통과한 측정값을 모두 융합합니다. 논문이 드는 이유는 feature가 부족해지면 "prior 공분산이 부풀어 오른다"는 것이고, 그런 상황에서는 치명적인 drift를 막기 위해 GNSS를 전적으로 믿어야 한다는 것입니다.

**논문에 없는 값.** λth, window 길이, χ²th, 그리고 정확히 어떤 Hessian인지(LiDAR만인지, LiDAR와 카메라를 합친 것인지)가 나와 있지 않습니다. 이 방법을 다시 구현하려면 꼭 필요한 값들입니다.

### 5단계: Doppler update

**입력**은 통과한 위성마다의 Doppler shift D(Hz)입니다. **출력**은 속도와 수신기 clock drift에 대한 보정입니다.

측정 모델은 다음과 같습니다.

```
D = −(1/λ) · uᵀ · ( v_sat − v_ant )  −  (c/λ) · ( δṫ_r − δṫ_sat )  +  노이즈
```

λ는 carrier 파장, u는 수신기에서 위성을 향하는 단위 벡터(line of sight), v_sat는 위성 속도(방송 궤도 정보로 압니다), v_ant는 안테나 속도, δṫ_r과 δṫ_sat는 수신기와 위성의 clock drift입니다. 풀어 쓰면, 주파수 변화는 위성과 안테나가 시선 방향으로 서로 가까워지는 속도에, 수신기 clock이 빠르거나 느려서 생기는 겉보기 변화를 더한 것입니다.

크기를 가늠해 보면(일반적인 GNSS 지식이고 논문에 나오는 값은 아닙니다), GPS L1의 파장이 약 19 cm이므로 Doppler 1 Hz는 시선 방향 속도 0.19 m/s에 해당합니다.

Residual은 측정한 쪽과 state로 예측한 쪽을 비교합니다.

```
r_D = [ −λ·D + c·δṫ_sat ]  −  [ uᵀ · ( v_sat − R_EG · v_ant ) + c·δṫ_r ]
v_ant = v_I + R_I · ( ω × t_r )
```

둘째 줄이 3단계에서 본 lever arm 보정입니다. 안테나 속도는 IMU 속도에, 회전 속도 ω와 lever arm의 외적을 더한 것입니다. 위성 하나가 자신의 시선 방향으로 식 하나를 줍니다. 방향이 서로 다른 위성이 네 개 이상이면 속도 세 성분과 clock drift가 정해집니다.

이 update로 얻는 것은 지구 기준 좌표계에서의 **절대** 속도이고, 매 epoch마다 적분 없이 얻습니다. 속도 오차가 쌓일 수 없습니다.

### 6단계: TDCP update

**입력**은 통과한 위성마다의 직전 GNSS epoch과 현재 epoch의 carrier phase입니다. **출력**은 두 epoch 사이 이동량에 대한 밀리미터 수준의 보정입니다.

![Figure 2. Time-differenced carrier phase의 원리입니다. 같은 위성을 시각 t와 t+1에 관측합니다. 측정한 위상 차이에 파장 λ를 곱하면 측정된 거리 변화량이 되고, filter state로는 예측된 거리 변화량을 구합니다. 둘의 차이가 residual입니다. Clock 변화, multipath(M), 노이즈(ε)는 오차로 남습니다. (논문 그림)](fig3.jpg)

**차이를 쓰는 이유.** Epoch k에서 위성 j의 carrier phase 모델은 다음과 같습니다.

```
λ·Φ_k = ‖p_sat,k − p_ant,k‖ + T_k − I_k + c·(δt_r,k − δt_sat,k) + λ·(κ − N) + M_k + 노이즈
```

Φ는 cycle 단위로 측정한 위상입니다. 우변은 실제 거리, 대류권 지연 T, 전리층 지연 I, 두 clock 오프셋, phase wind-up 항 κ, 모르는 정수 N, multipath 오차 M입니다. 걸림돌은 N입니다. 파장이 정수로 몇 개인지 모르는 상수이고, 움직이는 플랫폼에서 이를 푸는 것은 어렵습니다.

Epoch k+1의 식에서 epoch k의 같은 식을 뺍니다(Figure 2를 왼쪽에서 오른쪽으로 따라가 보세요). 수신기가 신호를 놓치지 않는 한("cycle slip"이 없는 한) N은 상수이므로 상쇄됩니다. 짧은 GNSS 주기 하나 동안에는 대기 지연이 거의 변하지 않으므로 논문은 ΔT ≈ 0, ΔI ≈ 0으로 둡니다. 남는 것은 다음과 같습니다.

```
λ·(Φ_k+1 − Φ_k) ≈ (ρ_k+1 − ρ_k) + c·(Δδt_r) − c·(Δδt_sat) + ΔM + 노이즈
```

ρ는 안테나에서 위성까지의 기하학적 거리입니다. 풀어 쓰면, 위상 변화에 파장을 곱한 값은 거리 변화에 clock 변화와 multipath 변화를 더한 것입니다.

크기를 가늠해 보면(일반적인 GNSS 지식이고 논문에 나오는 값은 아닙니다), 수신기는 19 cm짜리 cycle의 작은 일부까지 위상을 잴 수 있습니다. "밀리미터 수준"이라는 정밀도가 여기서 나옵니다.

**Residual.**

```
r_TDCP = [ λ·(Φ_k+1 − Φ_k) + c·(δt_sat,k+1 − δt_sat,k) ]
       − [ ρ_k+1 − ρ_k + c·(δt_r,k+1 − δt_r,k) ]

ρ_τ = ‖ p_sat,τ − ( R_EG · (p_I,τ + R_I,τ · t_r) + p_EG ) ‖
```

첫 대괄호는 측정한 거리 변화에 이미 아는 위성 clock을 보정한 값입니다. 둘째 대괄호는 두 epoch의 state로 예측한 거리 변화에 수신기 clock 변화를 더한 값입니다.

지어낸 숫자로 예를 들면, 측정값이 3.412 m, state로 예측한 값이 3.409 m입니다. Residual은 3 mm이고, filter는 현재 위치를 시선 방향으로 그 정도만큼 조정합니다. 두 epoch 사이에 반사 신호가 끼어들어 8 cm가 더해지면 residual이 8.3 cm로 튑니다. Mode A에서는 chi-square gate가 바로 이 튀는 값을 잡아냅니다. 논문도 똑같이 설명합니다. 제거되지 않은 multipath가 residual에 "비정상적인 peak"를 만들고, 이것이 "LIVO prior 기반 outlier 제거를 쉽게 해 준다"는 것입니다.

**Fixed anchor.** Residual에는 k와 k+1의 pose 두 개가 들어갑니다. 교과서적인 방법은 이전 pose도 state에 남겨 두는 것인데("state augmentation", sliding-window filter 방식), 그러면 state와 공분산이 커집니다. FAST-LIVGO는 직전에 **update한** 추정값(epoch k의 위치, 자세, clock 오프셋)을 상수로 취급합니다. 그러면 ρ_k와 δt_r,k는 그냥 숫자이고, residual은 현재 error state에 대해서만 선형화됩니다. TDCP는 직전 GNSS epoch부터 지금까지의 "고정밀 odometry 구속처럼 동작"하고 state 크기는 늘지 않습니다.

이 지름길이 포기하는 것도 있습니다(우리의 해석). 직전 추정값은 완벽하지 않은데, 그 불확실성과 현재 state와의 상관관계를 무시합니다. 그래서 filter는 TDCP update를 실제보다 조금 더 확신하게 됩니다.

**GNSS가 기여하는 것을 정리하면.** Doppler는 속도를, TDCP는 epoch 사이의 이동량을 줍니다. 어느 쪽도 절대 위치는 아닙니다. GNSS의 **위치**가 들어가는 곳은 3단계의 일회성 정렬뿐입니다. 따라서 논문의 설명대로라면 GNSS는 drift를 아주 강하게 늦추지만(지구에 고정된 좌표계에서 이동량을 밀리미터 수준으로 알기 때문입니다), RTK처럼 위치를 고정해 주지는 않습니다(우리의 해석). 결과와도 맞아떨어집니다. 오차가 cm 단위가 아니라 0.1–0.2 m입니다.

## 예시로 따라가기

**1부. Gate 하나로 두 상황을 모두 처리할 수 없는 이유.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 한 방향만 생각하고, σ = 2 cm일 때 3σ, 즉 6 cm를 넘는 residual을 버리는 gate를 가정합니다.

| | LIVO가 정상 | LIVO가 밋밋한 복도에서 미끄러지는 중 |
|---|---|---|
| GNSS epoch 하나 동안의 실제 이동 | 1.00 m | 1.00 m |
| LIVO의 예측 | 1.00 m | 0.70 m인데 여전히 σ = 2 cm라고 주장 |
| 깨끗한 위성의 residual | 0.3 cm → 통과 | 30 cm → **거부** |
| Multipath가 낀 위성의 residual | 15 cm → 거부 | 45 cm → 거부 |
| Gate를 항상 켜 두면 | 올바르게 동작 | 좋은 측정값이 버려지고 계속 미끄러집니다 |
| FAST-LIVGO | Mode A, 위와 같음 | Mode B: gate를 건너뛰고, 깨끗한 측정값이 state를 제자리로 당깁니다 |

오른쪽 열에는 Mode B의 대가도 드러납니다. Multipath가 낀 위성이 수신기 수준 선별을 통과했다면 그 측정값도 함께 융합됩니다.

**2부. 논문의 handheld 실험.** Figure 3의 handheld 장치를 들고 한 번 걸으면서 세 종류의 어려운 구간을 지납니다.

![Figure 7. Handheld 실험입니다. View 1(위): 야외 구간으로, LiDAR가 degenerate한 구간(빨간 화살표)과 카메라가 밋밋한 벽을 보는 구간(파란 화살표)이 있습니다. View 2(아래): (d) 영역이 GNSS가 막힌 실내 복도입니다. 확대 그림에서 번호 1이 FAST-LIVGO, 2가 FAST-LIVO2입니다. (a1)/(a2)의 벽과 (b1)/(b2)의 기계가 얼마나 또렷한지 비교해 보세요. (논문 그림)](fig2.jpg)

| 위치 | 약한 부분 | 논문이 보고한 결과 | 모드 (우리의 해석) |
|---|---|---|---|
| (a)–(c) 영역, 야외 | LiDAR에 기하 구속이 부족하고, 카메라는 texture 없는 벽과 급격한 조명 변화를 마주합니다 | FAST-LIVO2는 drift가 쌓여 지도에 ghosting이 생깁니다. FAST-LIVGO는 야외의 정상적인 GNSS를 융합해 경계가 또렷한 지도를 만듭니다. | B: λ̄min이 낮고, RAIM을 통과한 GNSS를 수용 |
| (d) 영역, 실내 복도 | GNSS가 심하게 가려집니다 | Rejection이 믿을 수 없는 GNSS를 걸러 냅니다. 지도는 FAST-LIVO2만큼 평평하고 깨끗합니다. | A: LIVO가 정상이고 chi-square gate가 GNSS를 거부 |

논문은 어느 구간에서 어떤 모드가 켜졌는지 기록하지 않았습니다. 따라서 마지막 열은 본문을 보고 우리가 해석한 것입니다. (d) 영역의 좋은 결과가 무엇에 기대고 있는지도 눈여겨봐야 합니다. **그곳에서** LIVO가 정상이었다는 점입니다. 복도는 논문 스스로 LIVO가 나빠지는 곳의 예로 드는 장소이기도 합니다.

## 결과

**Benchmark.** M3DGR은 RTK ground truth가 있는 공개 데이터셋입니다. 시퀀스 7개를 썼고, 5개는 하늘이 트인 환경, 2개(Dark01, Dark02)는 논문이 GNSS-denied로 분류한 환경으로 신호가 심하게 가려집니다. Metric은 ATE RMSE, 즉 trajectory 전체에 대한 위치 오차의 제곱평균제곱근이고 단위는 m입니다.

**Baseline.** RTKLIB(GNSS만 쓰는 해), GPS를 넣은 LIO-SAM(loose coupling), FAST-LIVO2(GNSS 없음), LIGO(LiDAR-inertial + TDCP)입니다. "w/o rejection"은 FAST-LIVGO에서 dual-mode 모듈을 끄고 사전 선별을 통과한 측정값을 모두 융합한 버전입니다. 여기에 있을 법한 항공 데이터셋 MARS-LVIG는 LIO-SAM을 초기화할 수 없어서 뺐다고 합니다.

| 방법 | Varying-illu 03 / 04 / 05 | Outdoor 01 / 04 | Dark 01 / 02 |
|---|---|---|---|
| RTKLIB | 7.50 / 7.97 / 5.62 | 2.08 / 3.45 | 16.39 / 40.88 |
| LIO-SAM-GPS | 1.93 / 1.01 / 4.83 | 0.45 / 0.58 | 1.85 / 3.62 |
| FAST-LIVO2 | 1.44 / 0.35 / 0.16 | 0.27 / 0.25 | **0.31 / 0.18** |
| LIGO | 0.98 / 0.26 / 0.28 | 0.33 / 0.36 | 2.45 / 4.12 |
| w/o rejection | 1.05 / 0.28 / 0.13 | 0.18 / 0.20 | 발산 |
| **FAST-LIVGO** | **0.23 / 0.19 / 0.09** | **0.11 / 0.13** | 0.34 / 0.27 |

**프레임당 실행 시간 (ms)**

| 모듈 | 시간 |
|---|---|
| LIVO, LiDAR update | 23.36 |
| LIVO, visual update | 2.64 |
| LIVO 소계 | 25.99 |
| GNSS 전처리 (DTW와 정렬) | 4.15 |
| 무결성 검사 (RAIM과 χ² test) | 3.42 |
| GNSS state update (Doppler와 TDCP) | 4.21 |
| GNSS 소계 | 11.78 |
| **합계** | **37.77** |

표를 읽는 법은 다음과 같습니다.

- **하늘이 트인 환경.** 전체 시스템이 5개 시퀀스 모두에서 가장 정확합니다. FAST-LIVO2와 비교하면 오차가 44–84% 낮습니다(예: Varying-illu03에서 0.23 m 대 1.44 m).
- **GNSS만으로는 부족합니다.** RTKLIB가 하늘이 트인 곳에서 2–8 m, Dark 시퀀스에서 16–41 m라는 것은 융합 결과가 odometry에 얼마나 기대고 있는지 보여 줍니다. GNSS를 그냥 믿으면 되는 데이터셋이 아닙니다.
- **Rejection은 하늘이 트인 곳에서도 도움이 됩니다.** Rejection이 없으면 오차가 0.13–1.05 m이고 있으면 0.09–0.23 m입니다. 저자들은 가끔 섞이는 약한 multipath 때문이라고 설명합니다. 차이가 가장 큰 Varying-illu03(1.05 → 0.23 m)을 따로 논의하지는 않습니다.
- **Rejection 없이 GNSS를 융합해도 GNSS가 없는 것보다는 대체로 낫습니다.** 하늘이 트인 5개 시퀀스 모두에서 FAST-LIVO2보다 오차가 낮습니다(예: Outdoor01에서 0.18 m 대 0.27 m).
- **가장 중요한 결과는 ablation입니다.** Rejection을 빼면 Dark 시퀀스 두 개에서 모두 filter가 **발산합니다**. Tightly coupled filter에서는 걸러지지 않은 나쁜 GNSS가 state와 공분산을 오염시키고, 한번 그렇게 되면 되돌릴 방법이 없습니다. 더 느슨하게 결합된 LIO-SAM과 LIGO는 멈추지는 않지만 오차가 1.85–4.12 m에 이릅니다.
- **융합의 대가.** Dark 시퀀스에서 FAST-LIVGO는 GNSS를 쓰지 않는 FAST-LIVO2보다 조금 나쁩니다. 0.34 대 0.31 m, 0.27 대 0.18 m입니다. 나쁜 GNSS가 조금은 새어 들어온다는 뜻입니다. 논문은 이를 "센티미터 수준의 차이"라고 부르는데, Dark02에서는 9 cm, 비율로는 오차가 50% 더 큽니다.
- **실행 시간.** 합계 37.77 ms는 10 Hz LiDAR의 주기인 100 ms보다 훨씬 짧습니다. 다만 두 가지를 감안해야 합니다. 논문은 어떤 컴퓨터를 썼는지 밝히지 않습니다. 그리고 LIVO 부분을 "보고된 FAST-LIVO2-RC baseline"(FAST-LIVO2의 저사양 플랫폼용 변형)이라고 부르고 있어서, 이 숫자가 직접 측정한 것인지 인용한 것인지 분명하지 않습니다(우리의 해석). LIVO 두 행을 더하면 25.99가 아니라 26.00 ms인데, 반올림 차이입니다.

**고정익 드론.** 저자들은 같은 센서 구성을 고정익 드론에 싣고 20 m/s로 비행했습니다. 오차 수치는 없고 지도와 그래프만 있습니다.

![Figure 4. 위성 사진 위에 겹친 드론 비행입니다. 지도로 만든 영역의 폭이 약 1072 m입니다(흰 화살표). (a), (b), (c)는 논문이 어려운 기동 구간으로 꼽은 곳이고, 아래의 작은 그림 세 개가 그 자리의 point cloud입니다. 그림에는 "High: 80 m"라고 적혀 있는데 본문은 75 m라고 합니다. (논문 그림)](fig7.jpg)

![Figure 5. 드론 비행으로 만든 지도입니다. 윗줄(a1, b1)이 FAST-LIVGO, 아랫줄(a2, b2)이 FAST-LIVO2입니다. (a2)에서는 같은 밭이 어긋난 채 두 번 나타나고(주황색 "drift" 화살표), (b2)에서는 겹치는 영역이 흐릿하게 여러 겹으로 보입니다. (논문 그림)](fig4.jpg)

Figure 5에서 (a1)과 (a2)의 점선 상자를 비교해 보세요. 주황색 윤곽이 밭 하나를 표시합니다. FAST-LIVO2의 지도에서는 이 밭이 두 번 그려져 있습니다. 드론이 그 위를 두 번 지나갔는데, 두 번째 통과가 drift로 어긋난 위치에 놓였기 때문입니다.

![Figure 6. 두 비행 구간의 시간에 따른 위치이며 East, North, Up 순서입니다. 검은 점선이 RTK ground truth, 초록이 FAST-LIVGO, 자주색이 FAST-LIVO2입니다. (a)의 확대 상자에서 "Up" 줄을 보면 FAST-LIVO2가 실제보다 몇 미터 낮고, East와 North는 실제에 가깝습니다. (논문 그림)](fig5.jpg)

Figure 6(a)의 확대 상자에서 읽으면(그래프에서 우리가 읽은 값), 95–105 s 부근에서 실제 높이는 약 73–75 m이고 FAST-LIVO2는 약 67–69 m입니다. 100 s 비행한 뒤 대략 5–6 m 낮은 것입니다. FAST-LIVGO는 점선과 겹칩니다. 서론이 말한 "Z축 drift"가 이것이고, Doppler와 TDCP가 이를 없앱니다.

## 한계

- **핵심 설정값이 빠져 있습니다.** 임계값 λth, window 길이, chi-square 임계값이 어디에도 나오지 않고 코드 공개 계획도 없습니다. 논문만으로는 재현할 수 없습니다.
- **모드 전환 자체에 대한 근거가 없습니다.** 시간에 따른 λmin이나 활성 모드를 보여 주는 그래프가 없고, "Mode A만 쓰는" ablation도 없습니다. 유일한 ablation은 모듈 전체를 뺀 것이어서, **어떤 식으로든** gating이 필요하다는 것은 보여 주지만 **전환**이 필요하다는 것은 보여 주지 못합니다.
- **전부 아니면 전무이고, 스칼라 하나에 의존합니다.** λmin 하나에는 회전과 이동이 섞여 있고, **무언가** 약하다는 것만 알려 줄 뿐 어느 방향인지는 알려 주지 않습니다. Mode B에서는 RAIM을 통과한 측정값을 모든 방향에서 신뢰합니다.
- **최악의 경우를 실험하지 않았습니다.** LIVO가 degenerate하면서 **동시에** multipath가 심한 상황(도심 빌딩 숲, 주차장 출구)은 RAIM에만 맡겨집니다. 논문이 Mode B의 예로 드는 "texture 없는 긴 복도"도 GNSS가 나쁘기 쉬운 곳입니다.
- **초기화 뒤에는 절대 위치 정보가 없습니다**(우리의 해석). Doppler와 TDCP는 속도와 이동량을 구속합니다. 일회성 좌표계 정렬에 오차가 있으면 결과에 그대로 남습니다.
- **초기화에는 좋은 조건이 필요합니다.** 정렬에는 속력이 변하는 구간의 GNSS 위치와 LIVO 위치가 쓰입니다. 얼마나 걸리는지, GNSS가 나쁜 곳에서 시작하면 어떻게 되는지는 논의하지 않습니다.
- **정량 근거가 얇습니다.** 수치는 M3DGR 시퀀스 7개에만 있습니다. 드론과 handheld 결과는 그림뿐입니다.
- **Cycle slip.** TDCP는 cycle slip이 없다고 가정하고, 이를 검출하는 방법은 설명하지 않습니다.
- **사소한 불일치.** 비행 고도가 본문에는 75 m, Figure 4에는 80 m로 적혀 있습니다. Carrier phase 구속의 정밀도를 어떤 곳에서는 밀리미터 수준, 다른 곳에서는 밀리미터 이하라고 합니다. LIVO 자체도 "밀리미터 이하 정확도의 local odometry"라고 부르는데, 바로 옆 표에서 LIVO의 오차는 0.16–1.44 m입니다. Figure 6의 캡션은 FAST-LIVO2 곡선이 회색이라고 하지만 그래프에서는 자주색입니다.

## 궁금할 만한 질문

**Q. 수신기가 내놓는 위치(또는 RTK)를 그냥 filter에 넣으면 안 되나요?**
위치 해는 수신기가 스스로 푼 결과입니다. Multipath가 있으면 filter가 보기도 전에 이미 틀려 있고, filter는 어느 위성이 원인인지 알 수 없습니다. Raw 측정값을 쓰면 위성 하나가 residual 하나여서 따로따로 받아들이거나 버릴 수 있습니다. 논문의 RTKLIB 행(오차 2–41 m)이 이 데이터셋에서 위치 수준의 해가 얼마나 나쁜지 보여 줍니다.

**Q. Pseudorange는 절대 위치를 주는데, 왜 filter는 Doppler와 carrier phase를 쓰나요?**
Pseudorange의 노이즈는 미터 수준이어서, 짧은 거리에서는 LiDAR odometry보다 훨씬 나쁩니다. 넣으면 국소 정확도가 떨어집니다. 논문이 GVINS와 GLIO를 비판하는 지점이 이것입니다. Doppler와 time-differenced carrier phase는 LiDAR 시스템에 도움이 될 만큼 정밀합니다. 그 대가로, 우리가 읽기에는 융합되는 GNSS 항이 모두 상대적인 값이어서 결과는 "전역적으로 고정된" 것이 아니라 "drift가 아주 작은" 것입니다. 이 논문에서 pseudorange는 RAIM의 single-point 검사 안에서만 쓰입니다.

**Q. Integer ambiguity는 어디로 가나요?**
상쇄됩니다. 수신기가 신호를 끊김 없이 추적하는 동안에는 두 epoch에서 ambiguity가 같은 미지수이므로, 위상 측정값 두 개를 빼면 사라집니다. 남는 것은 거리의 **변화량**입니다. 추적이 끊기면(cycle slip, 나무나 다리 아래에서 흔합니다) 차이가 파장의 정수배만큼 틀립니다. 논문은 이런 일이 없다고 가정하고 outlier rejection에 맡깁니다.

**Q. LIVO가 나빠지면 공분산이 부풀어서 chi-square gate가 저절로 열릴 텐데, 왜 Mode B를 따로 두나요?**
논문은 이 점을 따로 논증하지 않습니다. 우리의 해석은 이렇습니다. Filter의 공분산은 믿을 만한 degeneracy 검출기가 아닙니다. 복도를 따라 미끄러지는 registration이 여전히 확신하고 있을 수 있고(예시 1부), 그러면 gate가 도움이 될 바로 그 측정값을 거부합니다. λmin은 현재 update의 기하 구조를 직접 봅니다. 명시적인 전환이 일반 gate보다 실제로 나은지는 "Mode A만 쓰는" ablation이 없어서 확인되지 않았습니다.

**Q. LiDAR, 카메라, GNSS가 한꺼번에 나쁘면 어떻게 되나요?**
Mode B가 켜지고 RAIM이 유일한 필터가 됩니다. RAIM은 위성끼리 비교하는 검사여서, 좋은 위성 여럿 사이에 낀 나쁜 위성 한두 개는 잡지만 신호 대부분이 반사된 상황은 잡지 못합니다. 나쁜 GNSS가 이 filter에 무슨 일을 하는지는 "w/o rejection" 행에 있습니다. 발산입니다. 논문은 이 조합을 실험하지 않았습니다.

**Q. LIGO와는 무엇이 다른가요?**
둘 다 TDCP를 LiDAR-inertial odometry와 tight하게 융합합니다. FAST-LIVGO는 여기에 카메라(FAST-LIVO2를 거쳐), Doppler 항, fixed-anchor 단순화, DTW 시간 정렬, degeneracy에 따른 rejection을 더합니다. 표에서 LIGO는 하늘이 트인 곳에서는 비슷한 수준이지만(0.26–0.98 m) Dark 시퀀스에서는 2.45 m와 4.12 m까지 올라가고, FAST-LIVGO는 0.34 m와 0.27 m를 유지합니다.

**Q. 직접 해 보려면 무엇이 필요한가요?**
Raw 관측값을 출력하는 GNSS 수신기(논문은 u-blox ZED-F9P), 하드웨어로 동기화한 LiDAR·카메라·IMU, 기반이 되는 FAST-LIVO2, 그리고 정렬을 위해 하늘이 잘 보이고 속력이 변하는 출발 구간이 필요합니다. λth, window 길이, χ²th는 직접 정해야 합니다.

## 실전 관점

**주차 스택에서의 위치.** 주차장 안에서 GNSS 부분은 쓸모가 없지만 논리는 그대로 쓸 수 있습니다. "Degeneracy 수준을 보고 누가 누구를 심판할지 정한다"는 원칙은 어떤 두 정보원에도 적용됩니다. GNSS 자리에 wheel odometry나 AVM의 주차 칸 검출 결과를 넣어 보면 됩니다. LiDAR registration이 잘 구속될 때는 LiDAR 예측을 기준으로 이들을 gating하고, 긴 통로나 경사로에서 LiDAR Hessian이 약해지면 wheel이나 AVM이 주도하게 합니다. 또 하나 쓸모 있는 곳은 주차장 경계입니다. 캠퍼스 도로와 주차장을 오가는 차는 들어갈 때와 나올 때 모두 GNSS와 odometry 사이에서 주도권을 넘겨야 합니다.

**실제 차에서 문제가 될 부분.**

- **실내에서 출발하는 경우.** 시간 정렬과 좌표계 정렬에는 GNSS가 좋은 구간이 필요합니다. 주차장 안에서 출발한 차는 밖으로 나와 한동안 달리기 전까지 ENU 좌표계가 없고, 그 정렬에 쓰이는 한쪽 데이터는 drift가 쌓인 odometry입니다.
- **출구 경사로가 바로 실험되지 않은 경우입니다.** 밋밋한 벽과 경사 때문에 LiDAR와 카메라가 약해지는 바로 그 자리에서 건물이 multipath를 만듭니다. Mode B는 RAIM을 통과한 것을 모두 받아들일 것입니다.
- **스칼라 임계값.** 통로에서는 통로 방향만 약합니다. **모든** 방향을 다른 센서에 넘기면 LiDAR가 가진 좋은 횡방향 정보와 heading 정보를 버리게 됩니다.
- **임계값이 환경에 따라 달라집니다.** λmin은 센서, 점 개수, 장면에 따라 변합니다. 빈 주차장에서 맞춘 값이 차가 가득 찬 주차장에서는 맞지 않을 것입니다.
- **일정한 속력.** 속력 곡선을 DTW로 맞추려면 속력이 변해야 합니다. 주차장을 시속 5 km로 꾸준히 서행하는 차에서는 맞출 단서가 거의 없습니다.

**일주일 안에 해 볼 실험.** 비용이 적은 것 두 가지입니다. 첫째, DTW 기법만 따로 써 봅니다. Wheel 속력과 LiDAR odometry 속력(둘 다 방향과 무관합니다)을 정렬해서 실제 차의 wheel과 LiDAR 사이 시간 오프셋을 추정합니다. 둘째, 주차장에 들어갔다 나오는 경로에서 LiDAR registration의 λmin을 기록하고, 고정된 임계값을 쓴다면 어디서 모드가 바뀔지 표시해 봅니다. 이 논문이 보여 주지 않은 바로 그 그래프입니다.

**논문 아이디어.** 실내외를 오가는 주차를 위한 "방향별 degeneracy-aware 무결성 감시"입니다. 스칼라 하나 대신 Hessian의 eigen 방향을 씁니다("Informed, Constrained, Aligned" 항목 참고). 약한 방향만 골라 실외에서는 GNSS에, 실내에서는 wheel odometry와 AVM에 넘기고, LiDAR가 여전히 구속하는 방향은 LiDAR가 계속 심판하게 합니다. FAST-LIVGO는 같은 아이디어를 스칼라 하나로, 전부 아니면 전무로 구현한 버전이어서 baseline으로 쓰기에 알맞습니다. 이 논문에 없는 "Mode A만 쓰는" ablation은 어차피 해야 할 실험이기도 합니다.

## 용어 정리

- **TDCP (time-differenced carrier phase)**: 두 epoch 사이에서 carrier phase를 뺀 값. Integer ambiguity가 상쇄되고 밀리미터 수준의 거리 변화량이 남습니다.
- **Fixed anchor**: 직전 추정값을 상수로 취급해서 TDCP에 추가 state가 필요 없게 하는 방식.
- **Doppler shift**: 상대 운동 때문에 생기는 주파수 변화. 각 위성을 향한 방향의 속도를 측정합니다.
- **Multipath / NLOS**: 반사되어 들어오거나 반사된 것만 들어오는 신호. 건물 근처에서 GNSS 오차의 주된 원인입니다.
- **RAIM**: receiver autonomous integrity monitoring. GNSS 측정값만으로 하는 일관성 검사.
- **Chi-square gating**: residual이 예측된 불확실성에 비해 너무 큰 측정값을 버리는 검사.
- **λmin**: odometry update의 Hessian에서 가장 작은 eigenvalue. 값이 작으면 어떤 방향이 약하게 구속되어 있다는 뜻입니다.
- **DTW (Dynamic Time Warping)**: 시간이 밀려 있거나 샘플링 간격이 고르지 않은 두 시계열을 정렬하는 방법.
- **Lever arm**: IMU에서 GNSS 안테나까지의 고정된 오프셋. 플랫폼이 회전하면 이 때문에 안테나가 IMU와 다르게 움직입니다.
- **ESIKF**: error-state iterated Kalman filter. FAST-LIO와 FAST-LIVO2의 기반이 되는 추정기.
