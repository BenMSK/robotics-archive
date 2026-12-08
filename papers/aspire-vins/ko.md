> **TL;DR** ASPIRE-VINS는 카메라와 IMU로 움직임을 추정하는 odometry backend입니다. Trajectory를 keyframe pose의 목록이 아니라 시간에 대한 매끄러운 곡선(B-spline)으로 저장합니다. 움직임이 빠르게 변하는 구간에는 곡선의 knot을 촘촘히(0.03 s 간격) 두고 잔잔한 구간에는 넓게(최대 0.25 s) 두며, 그 위에 크기가 제한된 세부 보정 층을 얹습니다. 영상 관측은 픽셀 오차 대신 3D 점이 카메라 ray에서 몇 미터 떨어져 있는지로 평가합니다. 실내 benchmark 9개 sequence의 평균 ATE RMSE는 0.212 m로 OKVIS-CT의 0.224 m보다 낮고, 더 어려운 handheld와 Hilti-Oxford sequence 6개에서는 0.454 m 대 0.650 m입니다. 다만 소형 CPU에서 프레임당 56 ms가 걸려 30 Hz 카메라를 따라가지 못합니다.

| 한눈에 보기 | |
|---|---|
| **과제** | Visual-inertial odometry. 빠른 움직임과 나쁜 영상 조건에서 카메라와 IMU로 6-DoF trajectory를 추정합니다 |
| **입력 → 출력** | 30 Hz 카메라의 feature track + 400 Hz IMU 샘플 → continuous-time SE(3) trajectory, 속도, IMU bias, 3D landmark |
| **핵심 아이디어** | 움직임의 세기에 따라 knot을 배치하는 B-spline trajectory(AKP), 크기가 제한된 다중 해상도 보정(MRS), 3D 점과 ray 사이 거리를 쓰는 visual residual(3D-MSR) |
| **실험 환경** | VIO benchmark dataset(3.15 × 3.60 × 2.50 m 방 안의 9개 sequence), 직접 수집한 handheld sequence 2개, Hilti-Oxford sequence 4개 |
| **대표 결과** | Benchmark 평균 ATE RMSE 0.212 m, OKVIS-CT는 0.224 m(5.36% 낮음). 더 어려운 6개 sequence에서는 0.454 m 대 0.650 m |
| **코드** | 언급이 없습니다. 논문에 링크가 없습니다 |

## 왜 이 논문인가

주차장 안의 차를 떠올려 봅시다. 직선 통로를 일정한 속도로 10초 동안 달리다가, 브레이크를 밟고, 과속방지턱을 넘고, 주차 칸으로 천천히 들어갑니다. 대부분의 시간에는 거의 아무 일도 일어나지 않다가 0.5초 사이에 많은 일이 일어납니다. 카메라 프레임마다 pose를 하나씩 저장하는 추정기는 지루한 10초와 중요한 0.5초에 똑같은 노력을 씁니다.

Continuous-time estimation (연속 시간 추정)은 trajectory를 시간의 함수로 다루는 방법들입니다. 이렇게 하면 어떤 센서 샘플이든 그 샘플이 찍힌 시각의 trajectory와 직접 비교할 수 있습니다. 센서들의 시각이 서로 맞지 않을 때(카메라 여러 대, 회전하는 LiDAR, rolling shutter) 표준적으로 쓰는 도구입니다. 약점은 곡선의 해상도가 어디서나 똑같다는 점입니다.

이 논문은 따로따로 알아 둘 만한 세 가지 아이디어를 짧게 묶어 보여 줍니다. B-spline trajectory를 IMU 원시 샘플에 맞춰 최적화하는 방법, 해상도가 움직임을 따라가게 만드는 방법, 그리고 visual residual을 픽셀이 아니라 카메라 ray 위에서 쓰는 방법입니다. 세 번째가 가장 가져다 쓰기 쉽고, AVM fisheye처럼 광각 카메라를 쓰는 경우에 흥미롭습니다.

## 먼저 알아둘 것

- **VIO와 VINS.** Visual-inertial odometry(VIO)는 카메라와 IMU(자이로와 가속도계)로 센서 장치가 어떻게 움직였는지 추정합니다. IMU는 빠르지만(여기서는 400 Hz) 몇 초 안에 drift가 쌓입니다. 카메라는 느리지만(30 Hz) 장면 속 고정된 점들을 보면서 drift를 잡아 줍니다. VINS(visual-inertial navigation system)는 같은 일을 하는 전체 시스템을 가리킵니다.
- **Discrete time과 continuous time.** Discrete-time 추정기는 프레임이나 keyframe마다 pose를 두고, 두 프레임 사이의 IMU 샘플을 상대 운동 제약 하나로 압축합니다(IMU preintegration). Continuous-time 추정기는 임의의 시각 t에 pose를 돌려주는 곡선 T(t)를 가지고 있습니다. 그래서 IMU 샘플 하나하나와 영상 하나하나를 그 시각의 곡선과 비교할 수 있습니다.
- **B-spline, knot, coefficient.** B-spline은 coefficient(또는 control point)라고 부르는 숫자 몇 개의 가중합으로 만든 곡선입니다. 가중치는 basis function이라는, 시간에 대한 봉우리 모양의 고정된 함수입니다. 봉우리 하나는 이웃한 시간 구간 몇 개에서만 0이 아니므로, coefficient 하나를 움직이면 곡선은 그 근처에서만 휩니다. 구간의 경계가 **knot**입니다. 어떤 시간대에 knot이 많으면 그곳에 coefficient도 많아서 곡선이 더 많이 휠 수 있습니다. Order k = 4(3차)이면 2차 도함수까지 연속(C2)이므로 가속도가 잘 정의됩니다.
- **SE(3)와 retraction.** Pose(회전과 이동)는 SE(3)라는 휘어진 공간 위에 있습니다. Pose 행렬은 보통 숫자처럼 평균을 낼 수 없습니다. 그래서 숫자 6개(회전 3, 이동 3)로 된 local coordinate에서 계산한 뒤 exponential map으로 다시 올바른 pose로 되돌립니다. 이 되돌리는 단계를 retraction이라고 합니다.
- **Reprojection error와 bearing vector.** 고전적인 visual residual (잔차)은 3D landmark를 영상에 투영하고, feature가 검출된 위치와의 거리를 픽셀로 잽니다. **Bearing vector**는 반대 방향으로 갑니다. 검출된 픽셀을 카메라 calibration으로 카메라 중심에서 나가는 단위 3D 방향(ray)으로 바꿉니다. "landmark가 이 ray 위 어딘가에 있다"는 뜻이고, depth에 대해서는 아무 말도 하지 않습니다.
- **ATE.** Absolute trajectory error입니다. 추정한 trajectory를 ground truth에 정렬한 뒤 각 시각의 위치 차이를 잽니다. RMSE는 sequence 전체의 제곱평균제곱근이고 Max는 가장 나쁜 한 점입니다.

## 문제

논문은 기존 VINS의 약점을 두 군데에서 찾습니다. Trajectory 표현과 visual residual입니다.

| 접근 | 작동 방식 | 부족한 점(논문의 설명) |
|---|---|---|
| Discrete-time filter와 optimizer(MSCKF, VINS-Mono, PL-VINS, √VINS) | State가 프레임이나 keyframe 시각에만 있고, 그 사이의 IMU는 적분합니다 | 정확하고 빠르지만 갱신이 이산 시각에 묶여 있습니다. Residual을 센서 고유의 시각에서 평가하거나 움직임에 따라 해상도를 바꾸기에는 유연하지 않습니다 |
| 균일한 continuous-time spline(OKVIS-CT, Ctrl-VIO) | Knot 간격이 일정한 SE(3) B-spline | 빠른 움직임은 제대로 표현하지 못하고, 정지 구간에는 불필요한 파라미터가 생깁니다 |
| 비균일 spline(CT-UIO) | Knot 간격이 국소 움직임을 따라갑니다 | UWB-inertial odometry용입니다. Visual feature residual이 없고, Euclidean 공간 표현과 분리된 fitting 과정을 씁니다 |
| 2D reprojection residual(VINS-Mono, PL-VIO, PL-VINS, UV-SLAM) | 영상 평면에서의 픽셀 거리 | 픽셀 noise, feature 위치 오차, 빠른 움직임 중의 영상 열화에 민감합니다 |
| 다른 3D residual(DiT-SLAM, A, B, VINS) | Graph 안의 implicit depth 또는 Euclidean residual | DiT-SLAM은 실시간 부담이 커집니다. A, B, VINS는 최소한의 설계라서 비선형 움직임이나 영상 열화에서 덜 robust할 수 있다고 합니다 |

논문이 주장하는 빈자리는 이렇습니다. 움직임에 적응하는 비균일 spline과 ray 기반 3D visual residual을 tightly coupled visual-inertial 최적화 하나 안에서 결합한 시스템이 없다는 것입니다.

## 핵심 아이디어

구성 요소는 세 가지이고, 각각 질문 하나에 답합니다.

1. **AKP (adaptive knot placement): 곡선의 어디를 세밀하게 할까?** 속도가 얼마나 빨리 변하는지 잽니다. 많이 변하는 곳에는 knot을 촘촘히 두고, 그렇지 않은 곳에는 넓게 둡니다. 간격은 0.03 s와 0.25 s 사이로 제한합니다.
2. **MRS (multi-resolution splines): 국소적인 세부를 얼마나 더할까?** Spline coefficient를 세 level로 쌓습니다. Coarse level은 trajectory 전체를 매끄럽게 유지합니다. 더 세밀한 level에는 "refinement" 가중치가 추가로 붙는데, 0과 1 사이의 gate γ가 이것을 켭니다. γ도 국소 속도 변화로 정합니다.
3. **3D-MSR (3D measurement-space residual): 영상 관측을 어떻게 평가할까?** Landmark를 관측 시각의 카메라 좌표계로 옮기고, 관측 ray까지의 수직 거리를 미터 단위로 잽니다.

**비유.** 휘어지는 자를 핀으로 눌러 가며 지도 위의 도로를 따라 그린다고 해 봅시다. 긴 직선에서는 수백 미터마다 핀 하나면 됩니다. 급커브에서는 몇 미터마다 하나가 필요합니다. 균일한 spline은 핀을 일정한 간격으로 꽂기 때문에 직선에서 핀을 낭비하거나 커브를 잘라먹습니다. AKP는 도로가 얼마나 급하게 꺾이는지 보고 핀 간격을 정합니다. MRS는 첫 그림 위에 트레이싱지를 올리고 까다로운 커브만 다시 그리는 것과 같습니다. 3D-MSR은 그림을 검사하는 방법을 바꿉니다. Landmark의 그림자가 화면의 어디에 떨어지는지 비교하는 대신, 카메라에서 관측 방향으로 실을 팽팽하게 당겨 놓고 landmark가 실에서 얼마나 떨어져 있는지 잽니다.

| | 일반적인 continuous-time VIO | ASPIRE-VINS |
|---|---|---|
| Knot 간격 | 고정된 값 하나 | 0.03–0.25 s, 속도 변화로 결정 |
| Trajectory | Spline 하나 | Coarse level + refinement level 두 개, gate γ는 [0, 1] |
| Visual residual | 2D 픽셀 reprojection error | 옮긴 3D 점에서 관측 ray까지의 3D 거리 |
| IMU | 원시 샘플을 spline의 도함수와 비교 | 같음 |

## 작동 방식

```flow
1. State와 입력 설정 | 30 Hz 카메라의 feature track과 400 Hz IMU가 입력이고, 미지수는 spline coefficient, 속도, bias, landmark입니다.
2. 움직임 세기 측정 | IMU 샘플 5개에 걸쳐 속도를 평활화하고 이웃 샘플 사이의 변화를 구합니다.
3. Knot 배치 (AKP) | Knot 간격 = gain / 움직임 세기, 0.03–0.25 s로 제한합니다.
4. Spline 구성 (MRS) | 세 level의 coefficient를 local coordinate에서 더한 뒤 SE(3)로 옮깁니다. Refinement gate는 0과 1 사이입니다.
5. Residual 구성 | 자이로와 가속도계는 spline 도함수와 비교하고, 영상 관측마다 점과 ray 사이 거리를 구하고, smoothness prior를 더합니다.
6. 최적화 | Ceres가 모든 coefficient, 속도, bias, landmark를 함께 조정합니다.
```

![Figure 1. Backend 전체 그림. 위: 두 가지 입력. 왼쪽 회색 상자: Lie group 위의 state와 loss function. 오른쪽 초록 상자는 아래에서 위로 읽습니다. AKP가 knot 시각을 정하고, MRS가 그 knot 위에서 trajectory를 계산하고, 3D-MSR이 영상 관측 하나하나를 residual로 바꿉니다. 아래: 두 가지 출력인 continuous-time trajectory와 landmark 위치. (논문 그림)](fig1.jpg)

Figure 1은 논문의 개요 그림입니다. 오른쪽 화살표는 위로 올라갑니다. Knot이 먼저, 그다음 spline, 그다음 visual residual이고, 이 모두가 왼쪽의 loss로 들어갑니다. 아래 단계들도 이 순서를 따릅니다.

### 1단계: State와 입력 설정

미지수는 다음과 같습니다.

```
X = { T(t), v(t), b_a(t), b_g(t), P }        P = { P_1, …, P_N }
```

- `T(t)`는 시각 t에 world 좌표계에서 본 센서 좌표계의 pose입니다. 프레임마다 저장하지 않고 spline coefficient로 저장합니다(4단계).
- `v(t)`는 선속도이고, `b_a(t)`와 `b_g(t)`는 가속도계와 자이로의 bias입니다.
- `P`는 관측된 3D landmark N개입니다.

각속도는 별도의 미지수가 **아닙니다**. Spline의 회전 부분을 시간에 대해 한 번 미분해서 얻습니다. 따로 저장하면 중복이기 때문입니다.

최적화 중의 갱신은 local coordinate에서 합니다.

```
x ⊕ δξ = exp(δξ) · x
```

말로 풀면 이렇습니다. Optimizer가 숫자 6개짜리 작은 step δξ(속도와 bias용 9개가 더 붙습니다)를 제안하면, exponential map이 이것을 작은 강체 운동으로 바꾸고, 그 운동을 현재 state에 곱합니다. 이렇게 하면 모든 pose가 항상 올바른 회전과 이동으로 유지됩니다. 논문은 이 Lie group 계산 방식을 저자들의 이전 filter인 MSCKF-DVIO에서 가져왔습니다.

Front end에 대한 설명은 논문에 없습니다. 어떤 feature detector와 tracker를 쓰는지, mono인지 stereo인지, RealSense의 depth 영상을 쓰는지 알 수 없습니다. 모든 실험에서 같은 설정을 쓴다는 것과, landmark가 multi-view triangulation (삼각측량)으로 만들어지고 bundle adjustment로 다듬어진다는 것만 나와 있습니다.

### 2단계: 움직임 세기 측정

AKP와 MRS는 둘 다 "지금 움직임이 얼마나 활발한가?"를 나타내는 숫자 하나가 필요합니다. 논문은 평활화한 속도의 변화를 씁니다.

```
ṽ_i = Σ_{s = −R … R}  κ_s · v_{i+s}          ρ = ‖ ṽ_{i+1} − ṽ_i ‖
```

- `v_i`는 i번째 IMU 시각의 속도입니다(논문에 따르면 propagation으로 얻은 속도 추정값입니다).
- `κ_s`는 합이 1인 평활화 가중치이고 R은 창의 절반 크기입니다. R = 2(Table I)이면 창은 IMU 샘플 5개이고, 400 Hz에서 약 10 ms 분량입니다. Kernel의 모양은 논문에 나와 있지 않습니다.
- `ρ`는 평활화한 속도가 한 샘플에서 다음 샘플로 넘어가며 변한 크기입니다.

말로 풀면 ρ는 작은 low-pass filter를 거친 가속도를 IMU 샘플 하나당 속도 변화로 표현한 값입니다. 우리가 지어낸 숫자로 보면, 2 m/s 등속이면 ρ는 거의 0입니다. 4 m/s²로 제동하면 속도가 샘플마다 4 × 0.0025 s = 0.01 m/s씩 변하므로 ρ ≈ 0.01입니다.

평활화를 하는 이유는 noise가 낀 샘플 하나 때문에 knot이 한꺼번에 생기는 일을 막기 위해서입니다.

### 3단계: Knot 배치 (AKP)

Knot 시각은 구간을 하나씩 쌓아서 만듭니다.

```
t_q = t_0 + Σ_{r = 1 … q} Δt_r
Δt_r = clip( α / (ρ_r + ε),  Δt_min,  Δt_max )
```

- `t_q`는 q번째 knot의 시각이고 `t_0`는 첫 knot입니다.
- `Δt_r`은 r번째 구간의 길이입니다.
- `ρ_r`은 그 지점에서 2단계로 구한 움직임 세기입니다.
- `α`는 움직임 세기를 초 단위로 바꾸는 gain입니다. `ε = 10⁻⁶`은 0으로 나누는 일을 막습니다.
- `clip(x, lo, hi)`는 x가 lo와 hi 사이에 있으면 x를, 아니면 가까운 쪽 경계를 돌려줍니다.

말로 풀면 구간 길이는 속도가 변하는 빠르기에 반비례합니다. 가속도가 두 배가 되면 knot 간격은 절반이 되고, 하한이나 상한에 닿으면 거기서 멈춥니다.

논문의 설정은 Δt_min = 0.03 s, Δt_max = 0.25 s입니다. 하한은 대략 카메라 프레임 하나(30 Hz에서 33 ms)이고 상한은 프레임 7.5개입니다. 따라서 spline에는 초당 4개에서 약 33개의 knot이 들어갑니다. 논문은 이 경계를 카메라 rate, IMU rate, 예상되는 움직임의 대역폭으로 정했고 sequence마다 따로 튜닝하지 않았다고 말합니다. α의 값은 "normalized"라고만 적혀 있고 모든 sequence에 "같은 정규화 규칙"을 썼다고 하므로, 실제 숫자는 알 수 없습니다.

작은 예시입니다. 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. α = 0.0005로 둡니다.

| 움직임 | ρ | α / ρ | clip 후의 Δt |
|---|---|---|---|
| 정속 주행, 작은 진동 | 0.001 | 0.5 s | 0.25 s (상한) |
| 4 m/s² 제동 | 0.01 | 0.05 s | 0.05 s |
| 10 m/s² 충격 | 0.025 | 0.02 s | 0.03 s (하한) |

경계가 필요한 이유는 이렇게 볼 수 있습니다(우리의 해석입니다). 하한이 없으면 심하게 흔들릴 때 카메라 프레임보다 더 촘촘하게 knot이 생기고, 프레임 사이의 coefficient는 IMU만으로 구속됩니다. 상한이 없으면 멈춰 있는 센서에는 knot이 거의 생기지 않아서, 움직임이 다시 시작될 때 spline이 따라가지 못합니다.

앞선 비균일 spline인 CT-UIO와의 차이에 대해, 논문은 AKP가 "bounded cumulative intervals"를 써서 visual-inertial backend에 맞는 매끄러운 비균일 knot 열을 만든다고 설명합니다. CT-UIO의 knot-span 규칙은 UWB + IMU용으로 설계되었습니다. Ablation에는 CT-UIO 규칙으로 바꿔 넣은 행이 하나 있습니다(결과 참고).

### 4단계: Spline 구성 (MRS)

Trajectory는 해상도 level들에 대한 합입니다. Local coordinate에서 더한 뒤 pose로 옮깁니다.

```
T(t) = Retract_SE(3) (  Σ_{h ∈ H}  Σ_{μ = 0 … n_h − 1}   w^h_μ(t) · c^h_μ  )
```

- `h`는 level입니다. h = 0이 가장 coarse하고, h가 커지면 refinement level입니다. Table I은 3개 level을 씁니다. Coarse 하나와 refinement 둘입니다.
- `c^h_μ`는 level h의 μ번째 coefficient이고 6차원 벡터(local pose coordinate)입니다. Optimizer가 바꾸는 값이 이것입니다.
- `w^h_μ(t)`는 시각 t에서 그 coefficient의 가중치입니다.
- `n_h`는 level h의 coefficient 개수입니다.
- `Retract_SE(3)`는 1단계의 exponential map입니다.

말로 풀면, 시각 t의 pose를 얻으려면 6차원 벡터 몇 개의 가중합을 구하고(봉우리가 t를 덮는 것들만 가중치가 0이 아닙니다) 그 결과를 pose로 바꿉니다. 4×4 행렬끼리는 절대 더하지 않습니다. 그렇게 하면 올바른 pose가 나오지 않기 때문입니다.

"Multi-resolution"은 가중치에서 들어옵니다.

```
w^h_μ(t) = B^h_{μ,k}(t)
         + γ^h_μ   · (t − t_μ) / (t_{μ+1} − t_μ) · B^h_{μ,k−1}(t)
         + γ^h_{μ+1} · (t_{μ+1} − t) / (t_{μ+1} − t_μ) · B^h_{μ+1,k−1}(t)
```

- `B_{μ,k}(t)`는 그 level의 knot vector 위에서 정의한 order k(여기서는 k = 4, 3차)의 일반적인 B-spline basis function입니다. 첫 줄만 있으면 표준적인 비균일 B-spline입니다.
- `B_{μ,k−1}`과 `B_{μ+1,k−1}`은 order가 하나 낮은(2차) basis function입니다. 폭이 더 좁고 덜 매끄러워서 더 급한 변화를 표현할 수 있습니다.
- `t_μ`와 `t_{μ+1}`은 coefficient μ에 묶인 연속한 두 knot입니다.
- `γ_μ`와 `γ_{μ+1}`은 0과 1 사이의 gate입니다.

말로 풀면, coefficient마다 원래의 매끄러운 봉우리가 있고 여기에 더 뾰족한 봉우리 두 개가 γ만큼 섞여 들어옵니다. γ = 0이면 그 level은 그냥 3차 B-spline입니다. γ = 1이면 뾰족한 봉우리가 완전히 켜져서 그 knot 근처에서 곡선이 더 빨리 변할 수 있습니다. 추가된 두 항은 order (k−1) basis 두 개로 order k basis를 만드는 교과서의 재귀식 절반 두 개와 닮았고, knot 구간만 다릅니다(우리의 관찰입니다. 논문은 이 식을 유도하지 않으며, gate가 켜진 뒤에도 가중치의 합이 1인지도 말하지 않습니다).

Gate는 2단계와 같은 속도 변화 통계로 정합니다.

```
δ^h_μ = ‖ ṽ_{i(μ,h)+1} − ṽ_{i(μ,h)} ‖
M^h   = 현재 최적화 window 안, level h의 모든 δ의 95번째 백분위수
γ^h_μ = clip( δ^h_μ / (M^h + ε),  γ_min,  γ_max )        γ_min = 0, γ_max = 1
```

- `i(μ,h)`는 level h의 coefficient μ에 대응하는 IMU 샘플 번호입니다.
- `M^h`는 이 window에서 "큰 값"이 어느 정도인지 나타내는 robust한 기준입니다.

말로 풀면 γ는 국소 속도 변화를 현재 window에서 큰 속도 변화로 통하는 값으로 나눈 것입니다. 우리가 지어낸 숫자로 보면, M = 0.01이고 국소 변화가 0.002이면 γ = 0.2입니다. 국소 변화가 0.025이면 비율이 2.5이고 γ는 1로 잘립니다.

눈여겨볼 설계 선택이 세 가지 있습니다.

- **절대값이 아니라 상대값입니다.** γ를 window 자신의 95번째 백분위수로 정규화하기 때문에 "활발하다"는 언제나 "최근 몇 초에 비해 활발하다"는 뜻입니다. 걸어서 찍은 sequence든 drone sequence든 γ의 전체 범위를 씁니다.
- **최댓값이 아니라 95번째 백분위수입니다.** 극단적인 spike 하나 때문에 다른 gate가 모두 0 근처로 줄어들지 않습니다(우리의 해석입니다. 논문은 M을 "robust upper scale"이라고 부릅니다).
- **한 번 풀 때는 고정합니다.** γ는 linearization마다 propagation으로 얻은 속도로 계산한 뒤 고정합니다. 그래서 optimizer는 고정된 basis function을 보고 coefficient만 움직입니다. 푸는 도중에 γ가 바뀌면 optimizer 발밑에서 cost 곡면이 움직이게 됩니다.

대가도 있습니다. 논문은 refinement 항이 더 낮은 order의 basis function을 쓰기 때문에 trajectory의 매끄러움이 "가장 낮은 order의 활성 refinement 항의 매끄러움으로 제한된다"고 적습니다. 우리의 해석으로는, γ > 0인 곳에서는 곡선이 순수한 3차 spline만큼 매끄럽다고 보장되지 않습니다. Table I은 order 4를 "C2 trajectory interpolation"이라고 설명하는데도 그렇습니다. 논문은 pose, 속도, 가속도를 여전히 같은 spline에서 해석적으로 계산한다고 말합니다.

논문에 빠져 있는 것도 있습니다. 세 level의 knot vector가 서로 어떤 관계인지(예를 들어 coarse level이 AKP knot을 하나 걸러 하나씩 쓰는지), 그리고 window 하나에 coefficient가 보통 몇 개 들어가는지입니다.

### 5단계: Residual 구성

모든 것을 loss 하나를 최소화해서 맞춥니다.

```
J(X) =   Σ_i  ( ‖ ω_i − ω̂_i ‖²_Σω  +  ‖ a_i − â_i ‖²_Σa )
       + Σ_j  ‖ f_P( P_mj, P_r ; T^mj_r, T(t_j) ) ‖²_ΣP
       + λ ∫ ( ‖ ω̇(t) ‖²_Σω̇  +  ‖ p̈(t) ‖²_Σp̈ ) dt
```

‖e‖²_Σ는 "오차 e를 제곱하되 성분마다 분산으로 나눈다"는 뜻입니다. 예상되는 noise가 작은 residual일수록 더 크게 반영됩니다.

**첫째 줄, IMU.** i는 모든 IMU 샘플에 대한 번호입니다. `ω_i`와 `a_i`는 시각 t_i에서 bias를 보정한 자이로와 가속도계 측정값입니다. `ω̂_i`와 `â_i`는 같은 시각에 spline이 예측하는 값입니다. 각속도는 회전 spline의 도함수에서, 가속도는 spline의 이동 부분을 센서 좌표계로 표현해서 얻습니다. 말로 풀면 곡선의 도함수가 IMU가 느낀 값과 샘플마다 맞아야 한다는 것입니다. Continuous time의 이점이 여기서 나옵니다. Preintegration이 없고, 초당 400개의 샘플이 모두 곡선을 직접 당깁니다.

**둘째 줄, 카메라(3D-MSR).** j는 영상 관측에 대한 번호입니다. 이 논문의 두 번째 기여입니다.

```
f_P = (I − V) · ( R^m_r · P_r + t^m_r )
V   = r rᵀ / ‖r‖²          r = P_m / ‖P_m‖
```

- `P_r`은 기준 카메라 좌표계 r에서 본 landmark의 3D 위치입니다. Depth는 앞서 수행한 multi-view triangulation과 bundle adjustment에서 옵니다.
- `T^m_r = T_m⁻¹ · T_r`은 점을 기준 좌표계 r에서 측정 좌표계 m으로 옮기는 상대 pose입니다. `T_r`과 `T_m`은 둘 다 각자의 시각에 spline에서 읽어 옵니다. `R^m_r`과 `t^m_r`은 그 회전과 이동입니다.
- `P_m`은 좌표계 m에서 관측된 feature를 back-projection한 ray입니다. 방향만 담고 있습니다. `r`은 그 방향을 단위 길이로 만든 것입니다.
- `V`는 어떤 벡터든 ray 방향으로 투영합니다. `I − V`는 ray와 나란한 성분을 지우고 수직인 성분만 남깁니다.

말로 풀면 이렇습니다. Landmark를 그것이 관측된 카메라 좌표계로 옮깁니다. Pose와 landmark가 맞다면 옮긴 점은 관측 ray 위에 정확히 놓입니다. Residual은 ray에서 수직으로 벗어난 정도이고, 미터 단위의 3차원 벡터입니다.

![Figure 2. 3D-MSR의 개념. 회색 곡선이 spline trajectory이고 흰 원은 AKP knot입니다. 노란 원 두 개는 spline에서 읽은 pose인 T_r(기준)과 T_m(측정)입니다. 초록 별은 landmark입니다. 파란 화살표 r은 T_m에서 나가는 관측 ray입니다. 좌표계 m으로 옮긴 landmark는 ray와 나란한 성분 V(…)와 수직인 성분 (I − V)(…)로 나뉩니다. "Proposed 3D-MSR"이라고 표시된 수직 성분이 residual입니다. 아래쪽 영상 평면 안의 짧은 선분은 비교를 위해 그린 기존의 2D reprojection error입니다. (논문 그림)](fig2.jpg)

Figure 2에서 T_m의 카메라로부터 r을 따라 위로 올라가는 점선을 따라가 봅시다. 옮긴 landmark는 그 선에서 약간 오른쪽에 있습니다. 그 점과 선을 잇는 짧은 선분이 최소화 대상입니다. 회색 곡선 위의 흰 원이 knot인데, 노란 pose는 둘 다 knot 위에 있지 않습니다. Continuous-time trajectory를 쓰는 이유가 바로 이것입니다.

작은 예시입니다. 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. Ray가 정면인 r = (0, 0, 1)이고 예측한 점이 x = (0.10, 0, 2.00) m라고 합시다.

- Ray와 나란한 성분은 (r · x) r = (0, 0, 2.00)입니다. Residual은 x에서 이것을 뺀 (0.10, 0, 0)입니다. 점이 ray에서 10 cm 벗어나 있습니다.
- 같은 오차를 reprojection residual로 쓰면 정규화 영상 좌표로 0.10 / 2.00 = 0.05이고, focal length가 400 px이면 20 px입니다.
- 이제 각도 오차는 그대로 두고 점을 다섯 배 멀리 보냅니다. x = (0.50, 0, 10.0)입니다. Reprojection error는 여전히 20 px입니다. 3D-MSR residual은 0.50 m가 됩니다.

즉 두 residual은 단위만 다른 같은 양이 아닙니다. 각도 오차가 같으면 3D-MSR은 depth에 비례해 커집니다. 다르게 말하면 Σ_P가 보정하지 않는 한 먼 landmark에 더 큰 가중치를 줍니다. 논문은 이 가중 효과를 다루지 않고 Σ_P를 어떻게 정하는지도 말하지 않습니다. 이 부분은 우리의 관찰입니다.

3D-MSR이 **하지 않는** 일도 논문이 직접 밝히고 있습니다.

- Ray 방향은 구속하지 않으므로 depth 정보를 더하지 않습니다. 순수 회전이거나 parallax가 부족하면 depth는 여전히 관측되지 않습니다.
- 관측이 calibration되어 있다고 가정하며 "calibration 오차나 feature mismatch를 보상하지 않습니다".

성질이 하나 더 있는데, 이것은 우리의 해석입니다. 이 residual은 depth로 나누지 않으므로 옮긴 점에 대해 선형이고, 영상 평면이 필요 없습니다. 픽셀을 ray로 바꿀 수 있는 카메라 모델이면 어디에나 정의되고, 화각이 180°를 넘는 fisheye 렌즈도 포함됩니다.

**셋째 줄, smoothness prior.** `ω̇`는 곡선의 각가속도이고 `p̈`는 선가속도입니다. 적분은 trajectory 전체에서 둘 다에 페널티를 주며 가중치는 λ = 0.05입니다. 말로 풀면, 데이터를 설명하는 곡선들 가운데 가장 덜 흔들리는 것을 고르라는 뜻입니다. Knot이 0.03 s 간격까지 촘촘해지면 spline은 noise까지 따라갈 만큼 자유로워지는데, 이 항이 그것을 붙잡습니다. Visual feature가 끊기는 순간에 trajectory를 이어 주는 역할도 합니다.

### 6단계: 최적화

Loss는 Ceres solver로 최소화합니다. 변수는 모든 level의 spline coefficient, 속도, bias, landmark 위치입니다. 논문은 이 결과를 MSCKF-DVIO의 Lie group retraction을 비균일 다중 해상도 spline으로 확장한 것이라고 설명합니다.

Table I의 설정은 다음과 같습니다.

| 파라미터 | 값 |
|---|---|
| 카메라 / IMU rate | 30 Hz / 400 Hz |
| Spline order k | 4 |
| 해상도 level | 3개 (coarse + refinement 2개) |
| Knot 간격 범위 | 0.03 s ~ 0.25 s |
| AKP gain α | "normalized" (숫자 없음) |
| Gate 범위 γ_min, γ_max | 0.0, 1.0 |
| 평활화 창의 절반 크기 R | IMU 샘플 2개 |
| Gate용 기준값 M | 95번째 백분위수 |
| ε | 10⁻⁶ |
| Smoothness 가중치 λ | 0.05 |

나와 있지 않은 것은 최적화 window의 길이, 오래된 state를 marginalize하는 방법, residual의 covariance, 시스템 초기화 방법, visual residual에 robust loss를 쓰는지 여부입니다.

## 예시로 따라가기

**1부. 주차장 주행을 AKP와 MRS에 넣어 보기.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 차에 카메라 + IMU 장치를 달았고 IMU는 400 Hz, gain은 α = 0.0005라고 합시다. 6.3 s의 주행은 네 구간으로 나뉩니다.

| 구간 | 가속도 | IMU 샘플당 ρ | clip 후의 Δt | Knot 수 |
|---|---|---|---|---|
| 0–3.0 s: 통로를 정속으로 주행 | 진동 약 0.4 m/s² | 0.001 | 0.25 s (상한) | 12 |
| 3.0–4.0 s: 제동 | 4 m/s² | 0.01 | 0.05 s | 20 |
| 4.0–4.3 s: 과속방지턱 | 10 m/s² | 0.025 | 0.03 s (하한) | 10 |
| 4.3–6.3 s: 반경 4 m, 1 m/s로 천천히 돌아 주차 칸으로 진입 | 0.25 m/s² | 0.000625 | 0.25 s (상한) | 8 |

모두 50개의 knot입니다. 0.1 s 간격의 균일한 spline이라면 knot을 63개 쓰면서도 과속방지턱에는 3개만 놓습니다. AKP는 그곳에 10개를 놓습니다.

같은 window에서 MRS gate를 구해 봅니다. 과속방지턱은 6.3 s 중 0.3 s로 샘플의 약 4.8%입니다. 그래서 ρ의 95번째 백분위수는 제동 구간의 값에 걸립니다. M = 0.01입니다.

| 구간 | ρ / M | Gate γ |
|---|---|---|
| 정속 주행 | 0.1 | 0.1 |
| 제동 | 1.0 | 1.0 |
| 과속방지턱 | 2.5 | 1.0 (clip) |
| 천천히 회전 | 0.06 | 0.06 |

Refinement 항은 정속 주행과 느린 회전에서는 사실상 꺼져 있고, 제동과 과속방지턱에서는 완전히 켜집니다.

이 예시에서 한 가지가 드러납니다. 주차 칸으로 천천히 들어가는 구간은 **planner**에게는 가장 어려운 부분이지만 이 **추정기**에게는 잔잔한 구간입니다. 차의 움직임 통계는 대부분의 시간 동안 조용합니다.

**2부. 논문의 실제 sequence, Hilti-Oxford exp18.** 논문이 따로 골라 설명하는 sequence입니다.

![Figure 5. Hilti-Oxford exp18. 가운데 (a): 모든 방법의 추정 trajectory를 XY 평면에 그린 것이고 ground truth는 검은색, ASPIRE-VINS는 굵은 빨간 점선입니다. 주변은 추적된 feature(빨간 점)가 표시된 카메라 영상이고, 점선으로 trajectory 위의 위치와 이어져 있습니다. (b)는 왼쪽 고리 부분의 좁은 나선 계단으로 원본 영상과 왜곡 보정 영상입니다. (c)와 (d)는 자연광 때문에 명암 대비가 심한 곳, (e)는 오른쪽 고리 부분의 어두운 구석입니다. (논문 그림)](fig6.jpg)

| 상황 | 그림과 표에서 보이는 것 |
|---|---|
| 좁은 나선 계단, 패널 (b) | 기하 구조가 심하게 반복됩니다. 논문은 이것이 강한 구조적 degeneracy를 만든다고 말합니다 |
| 개구부로 햇빛이 들어옴, 패널 (c)와 (d) | 영상의 일부는 포화되고 일부는 어둡습니다. 안정적인 feature가 적습니다 |
| 어두운 구석, 패널 (e) | Feature 자체가 거의 없습니다 |
| Sequence 전체 | ATE RMSE: MSCKF-DVIO 1.136 m, PL-VINS 0.984 m, √VINS 0.805 m, Ctrl-VIO 0.681 m, OKVIS-CT 0.568 m, ASPIRE-VINS 0.379 m |
| 가장 나쁜 한 점 | Max error는 ASPIRE-VINS가 0.690 m, OKVIS-CT가 1.020 m |

패널 (a)에서 baseline들은 trajectory 양 끝의 고리 부분에서 가장 많이 벌어지고, 빨간 선은 그곳에서 검은 선에 가장 가깝게 붙어 있습니다(그림을 보고 판단한 우리의 해석입니다). 논문은 이 결과를 AKP와 MRS가 "움직임에 따른 시간 해상도"를 주고, feature 관측이 불안정할 때 3D-MSR이 bearing 일관성을 주기 때문이라고 설명합니다. 다만 이 sequence에서 knot 밀도나 γ가 어떻게 변했는지는 보여 주지 않으므로, 어느 구성 요소가 실제로 효과를 냈는지는 확인할 수 없습니다.

## 결과

**실험 구성.** 데이터는 세 가지입니다. (1) Jeon 등의 VIO benchmark dataset(RA-L 2021). UAV 방식의 trajectory(circle, infinity, square, pure rotation)를 normal, fast, head-turning으로 변형한 것이고, 모두 조명이 안정적이고 feature가 풍부한 3.15 × 3.60 × 2.50 m 방 안에서 찍었습니다. Fast는 약 3.0 m/s에 이릅니다. (2) 저자들의 캠퍼스에서 직접 찍은 handheld sequence 2개. (3) 나선 계단, 반복 구조, 좁은 복도가 있는 Hilti-Oxford sequence 4개(exp04, exp05, exp06, exp18).

Baseline은 MSCKF-DVIO(저자들의 이전 discrete-time filter), PL-VINS(점 + 선), √VINS(최근의 square-root filter), 그리고 knot이 균일한 continuous-time 시스템 두 개인 Ctrl-VIO와 OKVIS-CT입니다. Baseline마다 자기 front end를 쓰므로 시스템 수준의 비교입니다. 모든 sequence는 고정된 파라미터로 **한 번씩만** 돌렸습니다. 숫자는 단일 실행의 통계이고, 반복 실행의 평균이나 표준편차는 없습니다.

![Figure 3. 직접 수집한 sequence에 쓴 handheld 장치. Intel RealSense D435 RGB-D 카메라(30 Hz), Xsens MTi-300 IMU(400 Hz), Velodyne VLP-16 LiDAR(10 Hz)를 단단히 고정하고 하드웨어 수준에서 동기화했습니다. 화살표는 세 센서의 좌표계입니다. LiDAR는 ASPIRE-VINS가 쓰지 않고, PALoc으로 ground truth를 만드는 데 씁니다. (논문 그림)](fig3.jpg)

Figure 3이 그 장치입니다. 직접 수집한 sequence의 ground truth는 PALoc에서 나옵니다. PALoc은 LiDAR + IMU + prior map을 쓰는 localization 방법이고, 그 결과를 VIO 시각에 맞춰 보간했습니다.

**Table II: VIO benchmark, ATE (m), RMSE / Max.** 먼저 discrete-time 방법입니다.

| Sequence | MSCKF-DVIO | PL-VINS | √VINS |
|---|---|---|---|
| square-normal | 0.083 / 0.217 | 0.093 / 0.245 | 0.086 / 0.231 |
| square-fast | 0.188 / 0.463 | 0.204 / 0.500 | 0.169 / 0.436 |
| square-head | 0.322 / 0.897 | 0.347 / 0.947 | 0.286 / 0.817 |
| circle-normal | 0.093 / 0.254 | 0.100 / 0.277 | 0.089 / 0.241 |
| circle-fast | 0.212 / 0.553 | 0.233 / 0.588 | 0.190 / 0.507 |
| circle-head | 0.388 / 1.124 | 0.414 / 1.181 | 0.347 / 1.040 |
| infinity-normal | 0.366 / 1.524 | 0.399 / 1.533 | 0.338 / 1.448 |
| infinity-fast | 0.472 / 1.634 | 0.502 / 1.697 | 0.424 / 1.535 |
| infinity-head | 0.593 / 1.893 | 0.633 / 1.967 | 0.535 / 1.750 |
| **평균** | 0.302 / 0.951 | 0.325 / 0.993 | 0.274 / 0.889 |

Continuous-time 방법입니다.

| Sequence | Ctrl-VIO | OKVIS-CT | ASPIRE-VINS |
|---|---|---|---|
| square-normal | **0.072 / 0.189** | 0.078 / 0.196 | 0.074 / 0.191 |
| square-fast | 0.145 / 0.391 | 0.135 / 0.372 | **0.111 / 0.345** |
| square-head | 0.254 / 0.738 | 0.231 / 0.693 | **0.215 / 0.688** |
| circle-normal | 0.085 / 0.222 | **0.076 / 0.208** | 0.078 / 0.211 |
| circle-fast | 0.163 / 0.447 | 0.152 / 0.423 | **0.137 / 0.400** |
| circle-head | 0.309 / 0.965 | 0.290 / 0.920 | **0.259 / 0.888** |
| infinity-normal | 0.291 / 1.342 | **0.269 / 1.239** | 0.273 / 1.250 |
| infinity-fast | 0.377 / 1.417 | **0.339 / 1.317** | 0.343 / 1.321 |
| infinity-head | 0.494 / 1.600 | 0.450 / 1.520 | **0.418 / 1.479** |
| **평균** | 0.243 / 0.812 | 0.224 / 0.765 | **0.212 / 0.753** |

**Table III: 조건을 통제한 ablation, ATE RMSE (m).** 여기서는 모든 변형이 같은 feature track, 같은 triangulation 결과, 같은 outlier 제거를 씁니다. Backend만 다릅니다. DT는 preintegration을 쓰는 discrete-time backend, CT는 continuous-time backend, "uniform"은 균일한 knot, A/M은 AKP + MRS입니다. Rotation 열은 같은 dataset의 pure-rotation sequence입니다.

| 변형 | square-normal / square-fast | rot-normal / rot-fast |
|---|---|---|
| DT + 2D reprojection | 0.092 / 0.204 | 0.814 / 0.872 |
| DT + 3D-MSR | 0.087 / 0.179 | 0.746 / 0.803 |
| CT uniform + 2D reprojection | 0.090 / 0.187 | 0.823 / 0.889 |
| CT uniform + 3D-MSR | 0.083 / 0.156 | 0.681 / 0.736 |
| CT A/M + 2D reprojection | 0.085 / 0.166 | 0.728 / 0.782 |
| CT + CT-UIO knot span + 3D-MSR | 0.080 / 0.143 | 0.639 / 0.699 |
| **전체 (CT A/M + 3D-MSR)** | **0.076 / 0.126** | **0.552 / 0.612** |

**Table IV: 실행 시간.** Benchmark 9개 sequence의 평균이고, 모두 같은 Intel Core i7-7567U, 메모리 32 GB(Ubuntu 22.04, ROS 2 Humble)에서 쟀습니다.

| 방법 | 프레임당 시간 | FPS | Continuous time 여부 |
|---|---|---|---|
| MSCKF-DVIO | 38 ms | ≈26 | 아니오 |
| PL-VINS | 44 ms | ≈23 | 아니오 |
| √VINS | **18 ms** | ≈56 | 아니오 |
| Ctrl-VIO | 63 ms | ≈16 | 예 |
| OKVIS-CT | 87 ms | ≈11 | 예 |
| ASPIRE-VINS | 56 ms | ≈18 | 예 |

**Table V: handheld와 Hilti-Oxford, ATE (m), RMSE / Max.**

| Sequence | MSCKF-DVIO | PL-VINS | √VINS |
|---|---|---|---|
| Multistory Stairs | 0.680 / 0.954 | 0.480 / 0.720 | 0.408 / 0.846 |
| Indoor-to-Outdoor | 0.707 / 1.004 | 0.491 / 0.754 | 0.418 / 0.774 |
| Hilti-Oxford exp04 | 1.709 / 3.175 | 1.481 / 2.854 | 1.234 / 2.490 |
| Hilti-Oxford exp05 | 1.571 / 2.995 | 1.362 / 2.047 | 1.136 / 2.115 |
| Hilti-Oxford exp06 | 2.091 / 4.057 | 1.812 / 3.229 | 1.512 / 2.865 |
| Hilti-Oxford exp18 | 1.136 / 2.544 | 0.984 / 1.764 | 0.805 / 1.435 |
| **평균** | 1.316 / 2.455 | 1.102 / 1.895 | 0.919 / 1.754 |

| Sequence | Ctrl-VIO | OKVIS-CT | ASPIRE-VINS |
|---|---|---|---|
| Multistory Stairs | 0.320 / 0.500 | 0.340 / 0.540 | **0.240 / 0.420** |
| Indoor-to-Outdoor | 0.333 / 0.524 | **0.308** / 0.500 | 0.312 / **0.448** |
| Hilti-Oxford exp04 | 1.025 / 1.589 | 0.854 / 1.635 | **0.570 / 0.964** |
| Hilti-Oxford exp05 | 0.943 / 1.728 | 0.786 / 1.894 | **0.524 / 0.784** |
| Hilti-Oxford exp06 | 1.255 / 1.954 | 1.046 / 1.671 | **0.697 / 1.136** |
| Hilti-Oxford exp18 | 0.681 / 1.065 | 0.568 / 1.020 | **0.379 / 0.690** |
| **평균** | 0.760 / 1.227 | 0.650 / 1.210 | **0.454 / 0.740** |

![Figure 4, 패널 (a)와 (b). 직접 수집한 Multistory Stairs sequence. 왼쪽 (a): 여러 층에 걸친 3D trajectory이고, feature가 적은 홀과 좁은 계단의 사진이 함께 있습니다. ASPIRE-VINS는 굵은 빨간 점선, ground truth는 검은색입니다. 오른쪽 (b): 50 s부터 300 s까지 50초 구간 다섯 개의 translation error box plot입니다. 방법마다 색이 다르고 ASPIRE-VINS는 빨간색입니다. 빨간 box는 모든 구간에서 낮게 유지되고 주황색 MSCKF-DVIO box는 점점 올라갑니다. (논문 그림)](fig4.jpg)

![Figure 4, 패널 (c)와 (d). 직접 수집한 Indoor-to-Outdoor sequence. 왼쪽 (c): 3D trajectory이고, 실내 계단과 장치가 걸어 나간 실외 구역의 사진이 함께 있습니다. 오른쪽 (d): 100 s부터 500 s까지 100초 구간별 translation error입니다. ASPIRE-VINS(빨강)는 모든 구간에서 0.2–0.3 m 근처에 머뭅니다(그림에서 읽은 값). 보라색 OKVIS-CT box도 앞쪽 구간에서는 비슷해서, Table V에서 두 방법이 거의 비긴 것과 맞습니다. (논문 그림)](fig5.jpg)

표를 읽는 법은 다음과 같습니다.

- **Benchmark에서의 향상은 실제로 있지만 작습니다.** ASPIRE-VINS는 9개 중 5개 sequence에서 RMSE가 가장 낮습니다. 나머지 4개에서는 0.002–0.004 m 차이로 2위입니다. Square-normal은 Ctrl-VIO가, circle-normal, infinity-normal, infinity-fast는 OKVIS-CT가 가장 낮습니다. 평균은 0.224 m에서 0.212 m로 낮아지는데, 12 mm이고 논문이 말하는 5.36%입니다.
- **향상은 방법이 노린 곳에서 나옵니다.** OKVIS-CT와의 차이가 가장 큰 곳은 fast와 head-turning sequence입니다. Square-fast는 0.111 m 대 0.135 m(약 18% 낮음), circle-head는 0.259 m 대 0.290 m(약 11% 낮음)입니다. Normal sequence에서는 사실상 차이가 없습니다. 해상도를 적응시키는 방법이라면 나올 법한 결과입니다.
- **가장 많은 것을 알려 주는 표는 ablation입니다.** Feature가 같을 때 2D reprojection을 3D-MSR로 바꾸면 어느 backend에서든 좋아집니다. Square-fast는 discrete time에서 0.204 m에서 0.179 m로, 균일 spline에서 0.187 m에서 0.156 m로 내려갑니다. 여기에 AKP + MRS를 더하면 0.126 m가 됩니다.
- **Continuous time만으로는 얻는 것이 거의 없습니다.** "CT uniform + 2D reprojection"은 두 rotation sequence에서 "DT + 2D reprojection"보다 오히려 조금 **나쁩니다**(0.823 m 대 0.814 m, 0.889 m 대 0.872 m). 향상은 residual과 적응성에서 나옵니다.
- **AKP와 MRS를 따로 떼어 본 실험은 없습니다.** "A/M"은 둘을 함께 켜고 끕니다. 가장 가까운 것은 AKP 규칙을 CT-UIO의 knot span으로 바꾼 행이고, square-fast에서 0.143 m로 전체 방법의 0.126 m보다 높습니다. 이 행에서 MRS가 켜져 있는지는 본문에 분명하게 나와 있지 않습니다.
- **Pure rotation은 여전히 어렵습니다.** 전체 backend도 rotation sequence에서 RMSE가 0.552 m와 0.612 m인데, 방의 크기가 3 m 남짓입니다. 논문도 3D-MSR이 여기서 개선하는 것은 ray 일관성이고 depth를 관측 가능하게 만들지는 않는다고 분명히 말합니다.
- **이 CPU에서는 카메라 rate로 실시간이 아닙니다.** 프레임당 56 ms는 약 18 FPS이고 카메라는 30 Hz입니다. Continuous-time 시스템 셋 중에서는 가장 빠르지만 √VINS보다 세 배 느립니다. 논문은 이를 "실용적인 처리 속도"라고 부르며, 프레임을 건너뛰는지는 말하지 않습니다.
- **더 어려운 데이터에서는 격차가 큽니다.** Table V의 6개 sequence에서 평균 RMSE는 0.650 m(OKVIS-CT)에서 0.454 m로 약 30% 낮아지고, ASPIRE-VINS는 Hilti-Oxford sequence 네 개 모두에서 RMSE와 Max가 가장 낮습니다. Indoor-to-Outdoor에서는 RMSE는 OKVIS-CT가 더 낮고(0.308 m 대 0.312 m) Max는 ASPIRE-VINS가 더 낮습니다(0.448 m 대 0.500 m).
- **Hilti-Oxford 행에는 우리가 설명하지 못하는 규칙성이 있습니다.** 네 sequence 모두에서 여섯 방법의 RMSE가 서로 거의 같은 비율을 유지합니다. OKVIS-CT를 1로 두면 MSCKF-DVIO 2.00, PL-VINS 1.73, √VINS 1.45(exp18에서는 1.42), Ctrl-VIO 1.20, ASPIRE-VINS 0.67이고, sequence가 바뀌어도 소수 둘째 자리 정도까지 일치합니다. Max 열과 benchmark 행에는 이런 규칙성이 없습니다. 이것은 인쇄된 표를 우리가 직접 계산해 본 결과입니다. 논문은 이에 대해 언급하지 않습니다. 서로 독립적인 시스템의 오차가 이렇게 고르게 비례하는 경우는 드물기 때문에, "33% 낮다"는 숫자에 기대기 전에 이 네 행을 직접 재현해 보고 싶습니다.

Figure 4 (b)의 box plot을 읽어 보면(그림에서 읽은 대략적인 값입니다) 빨간 ASPIRE-VINS box는 다섯 구간 모두 대략 0.15 m와 0.3 m 사이에 있고, MSCKF-DVIO의 중앙값은 약 0.6 m에서 마지막 구간의 약 0.9 m까지 올라갑니다. 논문은 AKP가 계단참과 조명이 바뀌는 지점 근처에서 해상도를 높인다고 설명하면서 이 그림을 근거로 듭니다. 다만 그림에 나오는 것은 오차이고 knot은 보이지 않습니다.

## 한계

저자들이 밝힌 것은 다음과 같습니다.

- 이 프레임워크는 "knot 초기화와 긴 trajectory에서의 수치적 conditioning에 여전히 민감"합니다.
- 순수 회전이거나 parallax가 부족하면 depth 관측 가능성이 여전히 제한됩니다.
- 3D-MSR은 calibration된 관측을 가정하고, calibration 오차나 feature mismatch를 보상하지 않습니다.
- 보충 영상은 "설명용 시각화"이지 매끄러움, 미분 가능성, calibration에 대한 robust함의 증거가 아닙니다.
- 향후 과제로는 안정성을 높이기 위한 Chebyshev-based barycentric rational interpolation을 들고 있습니다.

우리가 보기에 더 있는 한계는 다음과 같습니다.

- **단일 실행입니다.** Sequence마다 한 번씩만 돌렸습니다. Benchmark 평균의 12 mm 차이에는 오차 막대가 없습니다.
- **효율에 대한 주장을 측정하지 않았습니다.** 균일한 knot이 파라미터를 낭비한다는 것이 동기인데, AKP가 균일 spline에 비해 knot이나 coefficient를 몇 개 쓰는지, 시간에 따른 knot 밀도가 어떤지는 한 번도 보고하지 않습니다.
- **AKP와 MRS를 따로 ablation하지 않았고**, Δt_min, Δt_max, level 수, 95번째 백분위수, λ에 대한 민감도 실험도 없습니다.
- **재구현하기에는 정보가 부족합니다.** Front end, window 길이, marginalization, α의 값, 평활화 kernel, covariance, level 사이 knot vector의 관계, 초기화 방법이 모두 빠져 있고 코드 링크도 없습니다.
- **Refinement가 켜졌을 때의 매끄러움.** Refinement 항이 켜진 곳에서는 보장되는 매끄러움이 낮아집니다. 2차 도함수가 필요한 가속도계 residual에 어떤 영향을 주는지는 분석하지 않았습니다.
- **3D-MSR이 왜 더 robust한지 직접 보여 주지 않습니다.** 이 residual은 reprojection error와 같은 픽셀 검출 결과를 씁니다. Ablation에서 도움이 된다는 것은 보이지만, 픽셀 noise나 blur, calibration 오차를 일부러 넣어 원리를 설명하는 실험은 없습니다.
- **시스템 수준의 baseline 비교입니다.** Table II와 V에서는 baseline마다 자기 front end를 쓰므로, 격차의 일부는 backend가 아니라 feature tracking에서 왔을 수 있습니다. 이를 통제한 것은 Table III뿐이고 sequence는 네 개입니다.
- **Hilti-Oxford 행의 규칙적인 비율**(결과 참고).
- **차량 데이터, loop closure, 동적 물체가 없습니다.** 모든 데이터가 handheld이거나 UAV 방식입니다.

## 궁금할 만한 질문

**Q. 그냥 균일한 spline의 knot 간격을 전체적으로 작게 잡으면 안 되나요?**
됩니다. OKVIS-CT나 Ctrl-VIO를 꼼꼼히 쓰는 사람이라면 그것부터 해 볼 것입니다. 대신 window마다 최적화할 coefficient가 늘어나고, 잔잔하거나 feature가 적은 구간에서는 늘어난 coefficient가 약하게만 구속되어 smoothness prior에 기대게 됩니다. 논문의 주장은 AKP가 필요한 곳에만 높은 해상도를 준다는 것입니다. 다만 knot 개수도, 0.03 s 간격의 균일 spline을 baseline으로 한 결과도 없어서 얼마나 절약되는지는 알 수 없습니다.

**Q. 3D-MSR과 reprojection error는 둘 다 같은 픽셀 검출에서 출발하는데, 실제로 무엇이 다른가요?**
측정값은 같고 오차를 재는 척도가 다릅니다. Reprojection error는 depth로 나눈 뒤 픽셀로 재는, 각도에 가까운 양입니다. 3D-MSR은 예측한 3D 점에서 관측 ray까지의 거리를 미터로 재고, depth로 나누지 않습니다. 각도 오차가 같으면 landmark가 멀수록 커지고(5단계의 예시 참고), 옮긴 점에 대해 선형입니다. 우리의 해석으로는 가중 방식이 다르다는 점과 비선형성이 약하다는 점, 이 두 성질에서 ablation의 향상이 나옵니다. 논문은 둘을 구분해서 보여 주지 않습니다.

**Q. 3D-MSR이 pure rotation 문제를 해결하나요?**
아닙니다. 논문도 그렇게 직접 말합니다. 이 residual은 ray에 수직인 두 방향만 구속합니다. Ray 방향의 depth는 앞선 triangulation과 bundle adjustment에서 물려받습니다. Ablation에서 pure-rotation 오차가 줄기는 하지만(rot-normal에서 0.814 m → 전체 backend 0.552 m) 여전히 논문 전체에서 가장 큰 오차입니다.

**Q. 움직임 통계는 이동뿐 아니라 회전도 반영하나요?**
식에는 "velocity" ṽ가 쓰이고, state에 있는 velocity는 선속도 v(t)뿐입니다. 그 뜻이 맞다면 제자리에서 회전하는 센서는 AKP에게 잔잔하게 보이고 가장 긴 knot 간격을 받게 됩니다. 그런데 논문은 head-turning과 rotation sequence에서 상대적으로 가장 큰 향상을 보고합니다. 손에 들었거나 날아다니는 카메라는 IMU를 정확히 중심으로 회전하는 일이 없으므로 회전에는 보통 선가속도가 따라오고, 그것으로 충분할 수도 있습니다. 논문은 이 점을 밝히지 않았고, 구현한다면 가장 먼저 확인할 부분입니다.

**Q. IMU preintegration과는 어떻게 다른가요?**
Preintegration은 두 keyframe 사이의 IMU 샘플을 모두 합쳐 상대 운동 제약 하나로 만들기 때문에, optimizer는 keyframe의 state만 있으면 됩니다. 여기서는 자이로와 가속도계 샘플 하나하나가 spline의 1차, 2차 도함수와 비교되는 residual입니다. 프레임 사이에 센서가 어떻게 움직였는지 가정할 필요가 없고, 다른 센서를 그 센서의 시각 그대로 추가하기도 쉽습니다. 대신 초당 residual 수가 훨씬 많아지고, 프레임당 56 ms가 걸리는 이유의 일부가 여기에 있습니다.

**Q. Refinement 항이 켜져도 trajectory가 매끄럽게 유지되나요?**
순수한 3차 spline보다는 덜 매끄럽습니다. Refinement 항은 order가 하나 낮은 basis function으로 만들어지고, 논문도 매끄러움이 "가장 낮은 order의 활성 refinement 항"으로 제한된다고 말합니다. γ를 한 번 푸는 동안 고정하므로 최적화 한 번 안에서는 값이 튀지 않지만, 다음에 풀 때는 γ가 달라질 수 있습니다. 논문은 λ = 0.05의 smoothness prior도 더하는데, 이 항은 반대 방향으로 작용합니다.

**Q. 직접 돌려 보려면 무엇이 필요한가요?**
시간 동기화가 잘 된 calibration된 카메라 + IMU, triangulation이 포함된 feature tracker, 임의의 시각에 pose, 속도, 가속도를 돌려주는 비균일 B-spline 라이브러리, 그리고 Ceres입니다. 3D-MSR cost function은 몇 줄이면 됩니다. AKP 규칙은 clip을 씌운 나눗셈 하나입니다. 직접 설계해야 하는 부분은 논문에 빠져 있는 것들입니다. Window와 marginalization 방식, 세 level이 knot을 어떻게 나눠 쓰는지, 그리고 α의 값입니다.

## 실전 관점

**주차 스택에서의 위치.** Odometry 수준의 연구입니다. 주차장 SLAM 시스템 아래에서, 지도로 보정하는 시점 사이의 카메라 + IMU 움직임 추정을 맡는 자리에 들어갑니다. 구성 요소 가운데 두 가지는 나머지와 상관없이 주차에 쓸모가 있습니다. Continuous-time trajectory는 서로 다른 시각에 측정하는 센서들, 예를 들어 AVM 카메라 네 대, 휠 엔코더, IMU, de-skew가 필요한 LiDAR를 깔끔하게 융합하는 방법입니다. 그리고 ray 기반 residual은 fisheye 렌즈와 잘 맞습니다. "픽셀 → ray" 변환만 있으면 되고 왜곡을 보정한 pinhole 영상이 필요 없기 때문입니다. 마지막 내용은 우리의 해석입니다. 논문은 영상을 먼저 왜곡 보정하며(Figure 5의 패널 (b)) fisheye ray를 그대로 쓰는 실험은 하지 않습니다.

**실제 차에서 문제가 될 부분.**

- **차는 움직임이 잔잔한 플랫폼입니다.** Benchmark의 "normal" sequence에서는 향상이 없었고, 예시의 주차장 주행을 보면 차는 대부분의 시간을 knot 간격 상한에서 보냅니다. AKP가 반응하는 것은 주로 제동, 과속방지턱, 경사로일 것입니다.
- **Calibration.** 3D-MSR은 calibration 오차를 다루지 않는다고 명시합니다. AVM 영상의 약점이 바로 이것이고, 차에서 멀어질수록 왜곡 오차가 커집니다. 기존 AVM SLAM 연구(weighted GICP, Sensors 2023)는 AVM 왜곡을 가중치로 다뤘지만 이 논문에는 그런 장치가 없습니다.
- **Mismatch와 움직이는 물체.** 반복되는 기둥과 주차선은 잘못된 feature 매칭을 만들고, 다른 차와 보행자는 움직입니다. 논문은 feature mismatch를 보상하지 않는다고 밝혔고, 동적 물체 처리와 loop closure가 없습니다.
- **평면 운동.** 일정한 속도로 직진하는 차에 달린 카메라 + IMU는 관측 가능성 문제가 있다는 것이 잘 알려져 있습니다. 이 논문의 식에는 휠 odometry 항도 평면 운동 항도 없습니다.
- **연산량.** 소형 CPU에서 프레임당 56 ms이면 스택의 다른 부분을 돌리기도 전에 카메라 rate에 못 미칩니다.

**일주일 안에 해 볼 실험.**

1. Residual만 바꿔 봅니다. 오픈소스 최적화 기반 VIO나 기존 visual SLAM backend에서 픽셀 reprojection factor를 f = (I − r rᵀ)(R·P + t)로 바꾸고, 주차장 로그 하나에서 ATE를 비교합니다. 그다음에는 왜곡 보정 단계 없이 fisheye 모델에서 바로 얻은 ray로 한 번 더 돌립니다.
2. 움직임 통계를 기록해 봅니다. 녹화해 둔 주차장 주행에서 ρ를 계산하고, 차가 잔잔한 영역을 벗어나는 시간이 얼마나 되는지 그려 봅니다. 답이 "과속방지턱에서 2%"라면 adaptive knot은 차에서 그만한 복잡도를 들일 가치가 없습니다.

**논문 아이디어.** AKP는 해상도를 **움직임**에 맞춥니다. 주차장의 차에서 크게 변하는 것은 움직임이 아니라 **측정 품질**입니다. 거리에 따른 AVM 왜곡, 주차장 입구의 눈부심, feature가 없는 벽이 그렇습니다. Ray 기반 residual의 가중치를 왜곡 불확실성에 따라 정하는 continuous-time AVM + 휠 + IMU odometry라면, 이 논문의 residual과 weighted-GICP AVM SLAM의 가중치 아이디어를 결합할 수 있습니다. 저자들이 명시적으로 남겨 둔 실패 요인인 calibration 오차를 바로 겨냥하는 주제이기도 합니다.

## 용어 정리

- **VIO / VINS**: 카메라와 IMU로 움직임을 추정하는 것. VINS는 그 전체 시스템입니다.
- **Continuous-time trajectory**: pose를 시간의 함수로 저장해서 임의의 시각에 값을 구할 수 있는 trajectory.
- **B-spline knot**: spline의 다항식 조각 두 개가 만나는 시각. 초당 knot이 많을수록 곡선이 더 자유롭게 휩니다.
- **Coefficient (control point)**: 가중합으로 pose를 만드는 6차원 벡터. Optimizer가 조정하는 변수입니다.
- **AKP (adaptive knot placement)**: knot 간격을 속도 변화에 반비례하게 정하고 0.03–0.25 s로 제한하는 규칙.
- **MRS (multi-resolution splines)**: coefficient를 여러 level로 두고, 0과 1 사이의 γ가 낮은 order의 refinement 항을 켜고 끄는 구조.
- **3D-MSR (3D measurement-space residual)**: 카메라 좌표계로 옮긴 landmark가 관측 ray에서 수직으로 벗어난 3D 거리.
- **Bearing vector**: 카메라 중심에서 검출된 픽셀을 지나는 단위 ray. Calibration으로 구합니다.
- **Retraction**: 숫자 6개의 local coordinate를 exponential map으로 올바른 pose로 되돌리는 연산.
- **ATE**: ground truth에 정렬한 뒤의 absolute trajectory error. RMSE는 평균적인 수준, Max는 가장 나쁜 한 점입니다.
