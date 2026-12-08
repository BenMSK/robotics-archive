> **TL;DR** MUSE는 어떤 visual odometry나 visual–inertial odometry에도 덧붙일 수 있는 작은 학습 모델입니다. 최근 100 frame의 카메라 특징, IMU 데이터, 그리고 odometry가 내놓은 pose를 보고 두 가지를 예측합니다. 하나는 pose 보정값이고 다른 하나는 6×6 covariance (공분산) 전체입니다. EuRoC에서 VINS-Fusion의 오차를 45.7% 줄이고(0.164 → 0.089 m), 기존 학습 기반 방법보다 calibration이 잘된 불확실성을 내며, window 하나를 처리하는 데 3 ms가 채 걸리지 않습니다.

| 한눈에 보기 | |
|---|---|
| **과제** | 추정기는 건드리지 않고, VO/VIO pose가 얼마나 틀렸는지(bias와 불확실성)를 알려 주기 |
| **입력 → 출력** | 100 frame window의 stereo 영상, 200 Hz IMU 데이터, odometry의 pose(추정기가 covariance를 주면 그것도 함께) → frame마다 숫자 6개짜리 오차 평균 μ와 6×6 covariance Σ |
| **핵심 아이디어** | 세 흐름을 각각 encoding하고, 모든 token을 sequence 하나에 넣어 Mamba state-space model이 읽게 한 뒤, pose 오차에 대해 평균이 0이 아닌 Gaussian을 예측합니다 |
| **실험 환경** | EuRoC Machine Hall(MH 01–04로 학습, MH 05로 평가)에서 VINS-Fusion, MSCKF, ORB-SLAM3, DPVO. 새 드론 데이터셋 UnCal-Flight(145회 비행)에서 ZED 내장 VO |
| **대표 결과** | VINS-Fusion RMSE 0.164 → 0.089 m. Calibration 오차(ENCE)는 0.300으로, empirical covariance의 0.497과 D-DICE의 0.704보다 낮습니다. Window당 3 ms 미만 |
| **코드** | 코드와 데이터셋을 github.com/hungdche/MUSE 에 공개했습니다 |

## 왜 이 논문인가

"나는 여기 있다"고만 말하는 localization 시스템은 절반만 쓸모가 있습니다. Planner는 "오차는 5 cm 이내라고 확신한다"거나 "지금은 40 cm쯤 틀렸을 수 있다"는 정보도 필요합니다. 고전적인 추정기도 covariance를 내놓기는 하지만, 영상이 흐려지거나 IMU 패킷이 빠지거나 추정값이 갑자기 튀는 것처럼 정작 중요한 순간에 틀리는 경우가 많습니다.

![Figure 1. 논문의 요약 그림. 왼쪽: 입력(카메라 sequence, IMU sequence, VIO pose). 가운데: EuRoC 비행 하나에서 VIO 추정값(주황)이 ground truth(초록)에서 벗어나 drift합니다. MUSE가 보정한 pose(파랑)는 ground truth 가까이에, 예측한 covariance 띠(하늘색) 안에 머뭅니다. 오른쪽: EuRoC에서 VINS-Fusion에 대한 calibration 오차(ENCE, 낮을수록 좋음)와 위치 오차(RMSE, m, 낮을수록 좋음). 둘 다 MUSE(초록 막대)가 가장 낮습니다. (논문 그림)](fig1.jpg)

우리가 읽는 불확실성 추정 방법은 대부분 기하 정보(Hessian, particle 분포)에서 불확실성을 계산합니다. MUSE는 반대로 데이터에서 불확실성을 **학습**하고, 손대고 싶지 않은 기존 추정기 옆에 plug-in으로 붙습니다. 이미 동작하는 SLAM 스택과 주행 로그를 많이 가진 연구실에는 매력적인 방식입니다. 이 논문은 학습한 불확실성이 무엇을 잘하는지(기하 정보로는 알 수 없는 센서 이상), 그리고 어디서 약한지(학습 때 본 조건만 안다는 점)도 함께 보여 줍니다. 짧고 깔끔해서 calibration을 어떻게 측정하는지 익히는 입문용으로도 좋습니다.

## 먼저 알아둘 것

- **VO와 VIO.** Visual odometry (VO)는 영상에서 카메라의 움직임을 추정하고, visual–inertial odometry (VIO)는 여기에 IMU를 더합니다. 둘 다 작은 움직임을 누적하기 때문에 오차가 쌓여 drift가 생깁니다. 이 논문에 나오는 예는 VINS-Fusion과 ORB-SLAM3(최적화 기반), MSCKF(Kalman filter), DPVO(학습 기반 VO)입니다.
- **Heteroscedastic (이분산).** 오차의 크기가 조건에 따라 달라진다는 뜻입니다. 텍스처가 좋고 움직임이 부드러우면 오차가 작고, 영상이 흐리거나 어둡거나 급하게 회전하면 오차가 큽니다. 그래서 고정된 covariance 하나를 쓰면 쉬운 구간에서는 너무 크고 어려운 구간에서는 너무 작습니다.
- **Calibration.** 예측한 불확실성이 실제 오차와 맞는다는 뜻입니다. 모델이 어떤 frame 묶음에 대해 σ = 10 cm라고 했다면 그 묶음의 실제 오차도 RMS로 10 cm 근처여야 합니다. RMS가 15 cm라면 모델이 과신하고 있는 것이고, 5 cm라면 지나치게 조심스러운 것입니다.
- **Lie algebra se(3).** Pose 오차는 rotation과 translation으로 이루어지는데, rotation 행렬은 항상 orthonormal이어야 해서 직접 예측하기 까다롭습니다. Logarithm map을 쓰면 pose 오차가 숫자 여섯 개짜리 벡터 ξ(rotation 3개, translation 3개)로 바뀌고, exponential map을 쓰면 ξ가 다시 pose로 돌아갑니다. 이 여섯 숫자 위에서는 Gaussian을 쉽게 정의할 수 있습니다.
- **State-space model과 Mamba.** Sequence model은 긴 token 열을 읽는 모델입니다. Transformer는 모든 token을 서로 비교하므로 계산량이 길이의 제곱으로 늘어납니다. State-space model은 hidden state 하나를 유지하면서 token을 차례로 읽어 갱신하므로 계산량이 길이에 비례합니다. Mamba는 이 갱신이 입력에 따라 달라지게 만들어("selective") 어떤 입력을 기억하고 어떤 입력을 잊을지를 학습합니다.

## 문제

| 접근 | 불확실성을 얻는 곳 | 한계 |
|---|---|---|
| Filter 기반 VIO (MSCKF) | Filter가 covariance를 전파합니다 | 선형화 오차, 모델 불일치, drift 때문에 일관성이 깨집니다. 과신하거나 지나치게 조심스러워집니다 |
| 최적화 기반 (VINS-Fusion, ORB-SLAM3) | 최종 해에서 사후에 계산합니다 | 국소적인 값이고 calibration이 좋지 않습니다 |
| 학습 기반 VO (DeepVO, TartanVO, DPVO) | Network가 냅니다 | 정확하지만 과신하고, distribution shift가 있을 때 가장 심합니다 |
| 영상으로 학습한 불확실성 (DICE, D-DICE, DPC-Net) | CNN이 현재 영상을 보고 오차 분포나 보정값을 예측합니다 | 한 시점, 한 센서만 봅니다 |

MUSE의 직접적인 비교 대상은 마지막 행이고, 논문이 이 방식을 비판하는 근거가 Figure 2에 담겨 있습니다.

![Figure 2. 영상 한 장으로는 부족한 이유. 왼쪽: VIO 추정값(초록 점선)이 ground truth(빨강)에서 두 번 벗어납니다. 파란 상자: 영상은 멀쩡한데 IMU 데이터가 빠졌습니다(신호가 끊긴 구간). 보라 상자: IMU는 멀쩡한데 영상이 흐립니다. (논문 그림)](fig2.jpg)

오차가 커질 조짐은 영상(blur, 어둠)에 나타날 수도 있고, IMU(샘플 누락, 튀는 값)에 나타날 수도 있고, odometry 자체(IMU와 맞지 않는 급격한 변화)에 나타날 수도 있습니다. 영상만 보는 모델은 셋 중 하나만 볼 수 있고, 과거 정보가 없으니 무언가 **달라졌다**는 사실도 알아채지 못합니다.

![Figure 3. 학습 기반 불확실성 추정의 세 가지 유형. 왼쪽: zero-mean 방법은 추정 pose 둘레에 타원만 그립니다. 가운데: non-zero-mean 방법은 pose도 옮기지만 여전히 카메라 frame 하나만 봅니다. 오른쪽: MUSE는 센서 데이터와 pose의 sequence를 읽어 모든 pose를 옮기고, 불확실성이 시간에 따라 커지고 작아지게 합니다. 체크 표시는 각 방식이 다루는 항목(여러 센서, pose 보정, 조건에 따라 변하는 불확실성)입니다. (논문 그림)](fig3.jpg)

## 핵심 아이디어

Odometry를 black box로 둡니다. 그 오차를 **평균이 0이 아닌** Gaussian, ξ ~ N(μ, Σ)로 모델링하고, sequence model이 영상, IMU, odometry 출력이라는 세 흐름을 보고 100 frame window의 모든 frame에 대해 μ와 Σ를 예측하게 합니다.

- **평균 μ**는 오차 가운데 예측할 수 있는 부분, 즉 bias입니다. 이 값을 적용하면 pose가 보정됩니다.
- **Covariance Σ**는 예측할 수 없이 남는 부분입니다. Planner가 이 값을 받아 쓸 수 있습니다.

**비유.** 스마트폰 지도 앱의 파란 점과 그 둘레의 원을 떠올려 보면 됩니다. MUSE는 최근 몇 초 동안의 카메라, 모션 센서, 파란 점의 움직임을 지켜본 조수입니다. 조수는 점을 살짝 옮기고("이런 상황에서는 추정이 왼쪽으로 조금 처진다"), 원의 크기를 바꿉니다("방금 화면이 어두워졌으니 원을 키우자"). 사진 한 장만 본 조수는 둘 다 잘 해내기 어렵습니다.

| | 영상만 쓰는 학습 기반 UQ | MUSE |
|---|---|---|
| 입력 | 현재 영상 또는 영상 쌍 | 100 frame 분량의 영상, IMU, odometry |
| 센서 | 카메라 | 카메라, IMU, odometry. 다른 센서도 추가할 수 있습니다 |
| 시간 | 한 시점 | Sequence를 보므로 변화가 보입니다 |
| 출력 | Covariance, 방법에 따라 보정값 | 모든 frame의 보정값과 covariance |
| 추정기 | Black box로 취급 | Black box로 취급하지만 그 pose를 입력으로 씁니다 |

## 작동 방식

```flow
1. 오차 정의 | Ground truth에 추정값의 역을 곱한 것을 숫자 6개 ξ로 쓰고, window의 첫 pose를 기준으로 잽니다.
2. Window 구성 | 최근 T = 100개의 pose, stereo 영상, 그리고 연속한 pose 사이의 200 Hz IMU 샘플을 모읍니다.
3. 흐름별 encoding | 고정한 SuperPoint + MLP (256차원), 고정한 RoNIN + MLP (128차원), odometry용 linear layer 하나 (128차원).
4. 연결하고 Mamba 통과 | 모든 token을 sequence 하나로 잇고, Mamba block 네 개가 시간과 센서에 걸쳐 token을 서로 관련짓습니다.
5. μ와 Σ decoding | MLP 하나가 μ의 숫자 6개를(원래 odometry에서 오는 skip을 더해), 다른 하나가 Σ를 만드는 숫자 21개를 냅니다.
6. 학습 | Motion capture ground truth를 기준으로, μ는 geodesic + smoothness loss로, Σ는 negative log-likelihood로 학습합니다.
7. 사용 | 보정된 pose = exp(μ) · 추정 pose이고 Σ가 그 불확실성입니다. Window당 3 ms 미만.
```

![Figure 4. MUSE 구조. 세 흐름(카메라 sequence, IMU sequence, 추정 pose)이 각자의 encoder(E_image, E_imu, E_odom)를 거치고, 앞의 둘은 linear projection을 한 번 더 거칩니다. 출력을 하나로 연결해 Mamba module과 decoder D에 통과시킵니다. 아래쪽 선은 원래 pose에서 출력으로 가는 skip connection입니다. 오른쪽: 원래 odometry(회색 점선), 보정된 trajectory(빨간 점선), 그리고 covariance(분홍 띠). 띠는 window가 진행될수록 넓어집니다. (논문 그림)](fig4.jpg)

### 1단계: 오차 정의

Frame i에서 ground truth pose를 T_gt,i, odometry의 추정값을 T̂ᵢ라고 하면(둘 다 SE(3)의 강체 pose입니다) 오차는 다음과 같습니다.

```
T_err,i = T_gt,i · T̂ᵢ⁻¹                 (식 1)
ξᵢ = log(T_err,i)  ∈ ℝ⁶
```

말로 풀면, 오차는 추정값을 정답 위로 옮기는 강체 운동입니다. 4 × 4 pose 행렬을 직접 예측하면 rotation 부분이 orthonormal이어야 해서 불안정합니다. 그래서 logarithm으로 오차를 숫자 여섯 개짜리 ξ로 바꿉니다. 두 trajectory는 같은 pose에서 출발한다고 가정하므로(T_gt,0 = T̂₀) ξ는 window가 시작된 뒤로 쌓인 drift입니다. Figure 4에서 불확실성 띠가 처음에는 가늘다가 뒤로 갈수록 넓어지는 이유가 이것입니다.

MUSE는 D-DICE를 따라 이 오차를 평균이 있는 Gaussian으로 모델링합니다.

```
ξᵢ ~ N(μᵢ, Σᵢ),   μᵢ ∈ ℝ⁶,  Σᵢ ∈ ℝ⁶ˣ⁶   (식 2)
```

그리고 평균으로 pose를 보정합니다.

```
T̂′ᵢ = exp(μᵢ) · T̂ᵢ                      (식 3)
T′_err,i = T_gt,i · T̂′ᵢ⁻¹ = T_err,i · exp(−μᵢ)   (식 4)
ξ′ᵢ ~ N(0, Σᵢ)  (근사)                   (식 5)
```

말로 풀면, 예측한 bias만큼 추정값을 옮기는 것입니다. 1차 근사에서는(Baker–Campbell–Hausdorff 근사, 둘 다 작으면 exp(a)·exp(b) ≈ exp(a + b)라는 뜻입니다) 남는 오차가 ξ − μ이므로 평균은 0이고 covariance는 Σ 그대로입니다. 작은 예를 들어 보겠습니다. Window의 100번째 frame에서 drift가 ξ = 앞쪽으로 30 cm이고 MUSE가 μ = 앞쪽으로 25 cm, σ = 6 cm를 예측했다면, 보정된 pose는 5 cm 틀렸고 "± 6 cm"는 이를 정직하게 표현한 값입니다. 오차가 몇 cm, 몇 mrad 수준이면 이 근사는 아주 잘 맞습니다.

그러면 MUSE가 푸는 문제는 함수 하나로 정리됩니다.

```
μ₀:T , Σ₀:T = f_θ( Z_T , T̂₀:T )          (식 6)
```

Z_T는 센서 관측(영상과 IMU)의 흐름이고 T̂₀:T는 window 동안의 odometry pose이며, f_θ가 network입니다.

### 2단계: Window 구성

Window 하나는 연속한 odometry pose T = 100개입니다. 여기에 stereo 영상(RGB를 grayscale로 변환)과 IMU 샘플(선가속도와 각속도)이 함께 들어옵니다. IMU는 200 Hz로 다시 sampling하고, 이어지는 pose의 timestamp에 맞춰 구간별로 자릅니다. 그래서 pose 간격 하나마다 영상 한 장(쌍)과 IMU 묶음 하나가 대응합니다. MSCKF처럼 추정기가 pose마다 6 × 6 covariance도 제공하면 pose와 함께 입력합니다.

EuRoC의 카메라 주기 20 Hz에서는 window 하나가 약 5 s의 비행이고, UnCal-Flight의 15 Hz에서는 약 6.7 s입니다(우리가 계산한 값이고, 논문은 T = 100과 센서 주기만 밝힙니다).

### 3단계: 흐름별 encoding

흐름마다 자기 encoder가 있습니다.

| 흐름 | Encoder | 학습 여부 | 특징 크기 |
|---|---|---|---|
| 카메라 | SuperPoint (keypoint 검출/기술 network) + 작은 MLP | SuperPoint는 고정, MLP는 학습 | d_image = 256 |
| IMU | RoNIN (inertial navigation용 network) + 작은 MLP | RoNIN은 고정, MLP는 학습 | d_imu = 128 |
| Odometry | Pose(와 covariance)에 대한 fully connected layer 하나 | 학습 | d_odom = 128 |

큰 encoder 두 개를 고정하면 학습 비용이 줄어듭니다. 왜 이 둘일까요? SuperPoint는 keypoint를 찾고 기술하도록 학습된 network이므로, 그 특징에는 텍스처, blur, 어둠에 관한 정보가 담겨 있을 것입니다. 바로 visual tracking을 실패하게 만드는 요인들입니다(우리의 해석입니다). RoNIN은 IMU 데이터를 움직임으로 바꾸도록 학습된 network이므로, 그 특징에는 플랫폼이 어떻게 움직이고 있는지와 신호가 정상으로 보이는지가 반영될 것입니다.

### 4단계: 연결하고 Mamba 통과

세 token 열을 **sequence** 차원을 따라 차례로 이어 붙입니다.

```
f_input = E_image(Z_image) ⊕ E_imu(Z_imu) ⊕ E_odom(T̂₀:T)      (식 7)
```

여기서 ⊕는 "옆으로 나란히 쌓는다"가 아니라 "sequence 뒤에 덧붙인다"는 뜻입니다. 흐름끼리 주기가 같거나 동기화되어 있을 필요가 없습니다. 어느 token이 어느 token과 관련되는지는 sequence model이 학습합니다. (폭이 256인 token과 128인 token이 어떻게 한 sequence에 들어가는지, 어떤 출력 token에서 frame별 예측 100개를 읽어 내는지는 논문에 나와 있지 않습니다. 공통 폭으로 projection한 뒤 odometry token 위치에서 읽어 낸다는 것이 우리의 추측이고, 논문에 적힌 내용은 아닙니다.)

이 sequence는 Mamba block N = 4개를 통과합니다. 4는 효율과 성능 사이의 균형으로 고른 값입니다. Block 하나는 작은 linear layer, 1D convolution, SiLU activation, selective state-space layer (SSM), 그리고 또 하나의 작은 linear layer로 이루어집니다. 병렬 갈래(linear layer와 SiLU)의 출력을 SSM 출력에 원소별로 곱하는데, gMLP에서 가져온 gating 기법입니다.

SSM이 하는 일을 표준적인 Mamba 형태로 쓰면 다음과 같습니다(배경 지식이고, 이 논문에 식으로 적혀 있지는 않습니다). SSM은 hidden state h를 유지하면서 token x_t마다 이렇게 갱신합니다.

```
h_t = Ā_t · h_{t−1} + B̄_t · x_t
y_t = C_t · h_t
```

Ā, B̄, C는 현재 token에서 계산합니다. 이것이 "selective"의 의미입니다. 중요한 token(IMU 누락, 어두운 frame)은 state에 강하게 기록되고, 정보가 없는 token은 거의 무시됩니다. 계산량이 sequence 길이에 비례하기 때문에 token 수백 개짜리 window를 3 ms 안에 처리할 수 있습니다.

### 5단계: μ와 Σ decoding

MLP decoder 두 개가 Mamba 출력을 읽습니다. 첫째 decoder는 μᵢ의 숫자 6개를 예측합니다. Skip connection이 원래 odometry를 폭 6의 얕은 MLP에 통과시켜 이 평균에 더합니다. 둘째 decoder는 frame마다 covariance를 만드는 숫자 21개를 예측합니다.

**구조상 항상 유효한 covariance.** 6 × 6 covariance는 대칭이고 positive definite여야 합니다. 숫자 36개를 자유롭게 예측하면 이 조건이 깨지고 학습이 불안정해지므로, decoder는 숫자 6개 d와 숫자 15개 l을 예측해서 다음과 같이 조립합니다.

```
Σᵢ = Lᵢ · Dᵢ · Lᵢᵀ = trilu(lᵢ) · diag(exp(dᵢ)) · trilu(lᵢ)ᵀ      (식 8)
```

trilu(l)은 대각 원소가 1이고 그 아래에 l의 값 15개가 들어가는 하삼각 행렬이고, diag(exp(d))는 양수 원소를 가진 대각 행렬입니다. 말로 풀면, exponential이 대각 원소를 양수로 만들고, 그러면 곱 L·D·Lᵀ(LDL decomposition)는 언제나 유효한 covariance가 되며 분해도 유일합니다.

2 × 2로 줄인 예를 봅시다(우리가 넣은 숫자입니다). d = (0, ln 4)이면 D = diag(1, 4)이고, l = 0.5이면 L = [[1, 0], [0.5, 1]]입니다. 그러면 Σ = [[1, 0.5], [0.5, 4.25]]입니다. Determinant는 4.25 − 0.25 = 4 = 1 × 4이고, network가 어떤 값을 내든 양수입니다. 비대각 원소 0.5는 두 오차 성분이 서로 상관되어 있다는 뜻입니다. 6차원에서는 이런 상관이 중요합니다. Yaw 오차와 횡방향 위치 오차는 대개 함께 커집니다.

### 6단계: 학습

Loss는 두 가지입니다. 저자들은 둘을 함께 최적화하는 것보다 따로 최적화하는 편이 더 안정적이었다고 합니다. 다만 논문은 전체 loss를 하나의 합 L = L_geo + L_nll로도 적어 두었고, AdamW로 최적화합니다.

**평균(bias) loss.** DPC-Net을 따라, 보정된 추정값이 geodesic 거리 기준으로 ground truth에 가까워야 합니다.

```
L_geo = 1/(2T) · Σᵢ ( ‖log(exp(ξ̂ᵢ) · T_gt,i⁻¹)‖²_P − ‖log(T_gt,i⁻¹)‖²_P ) + λ_s · L_s      (식 9)
```

ξ̂ᵢ는 network가 예측한 오차이고, ‖v‖²_P = vᵀ·P·v이며 P는 경험적으로 정한 가중 행렬입니다(rotation과 translation의 균형을 맞춥니다). L_s는 smoothness 페널티입니다. 보정된 trajectory의 frame 간 변화가 ground truth의 frame 간 변화와 맞아야 한다는 조건이고, 보정값이 떨리지 않게 합니다. λ_s = 100입니다. 인쇄된 식 9는 어딘가 잘못된 것으로 보입니다(추정값 T̂ᵢ가 나오지 않고, 둘째 항은 network와 무관합니다). 의도한 loss는 보정된 pose exp(ξ̂ᵢ)·T̂ᵢ와 T_gt,i 사이의, P로 가중한 제곱 거리일 것이라는 것이 우리의 해석입니다.

**Covariance loss.** 예측한 Gaussian에서 실제 오차가 관측될 negative log-likelihood입니다.

```
L_nll = Σᵢ − log p( ξᵢ | μᵢ, Σᵢ )        (식 10)
      = Σᵢ [ ½ (ξᵢ − μᵢ)ᵀ Σᵢ⁻¹ (ξᵢ − μᵢ) + ½ log det Σᵢ ] + 상수
```

(둘째 줄은 표준적인 Gaussian 형태이고, 논문에는 첫째 줄만 있습니다.) 첫째 항은 오차에 비해 너무 작은 타원에 벌을 주고, 둘째 항은 쓸데없이 큰 타원에 벌을 줍니다. 1차원 예를 봅시다(우리가 만든 예입니다). 오차가 10 cm입니다. σ = 1 cm이면 loss는 ½ · 10² + ln 1 = 50입니다. σ = 10 cm이면 ½ · 1 + ln 10 ≈ 2.8입니다. σ = 100 cm이면 ½ · 0.01 + ln 100 ≈ 4.6입니다. 최솟값은 정확히 오차 크기인 σ = 10 cm에서 나옵니다. NLL로 학습하면 calibration이 맞는 covariance가 나오는 이유입니다. 단, 학습 데이터가 평가 데이터와 비슷해야 합니다.

**설정.** Learning rate는 평균 쪽이 1e-6, covariance 쪽이 1e-4입니다. Effective batch는 128(NVIDIA RTX 6000 GPU 네 대에 GPU당 32)이고, 학습에 약 한 시간이 걸립니다. Decoder의 마지막 layer와 skip MLP는 0으로 초기화합니다. 그래서 학습은 "보정 없음" 상태에서 출발하고, network는 데이터가 필요하다고 알려 주는 곳에서만 pose를 옮기도록 배웁니다.

### 7단계: 사용

실행 시점에 MUSE는 가장 최근의 100 frame window를 읽고 frame마다 μ와 Σ를 출력합니다. 보정된 pose는 exp(μ)·T̂이고 Σ가 그 불확실성입니다. 세 modality를 모두 넣은 window 하나를 처리하는 데 RTX 6000 한 대에서 3 ms가 채 걸리지 않습니다.

모드는 두 가지입니다. 이미 정확한 추정기(EuRoC의 ORB-SLAM3, DPVO)에는 Σ만 출력하고 pose는 그대로 두는 **zero-mean** 버전을 씁니다. 덜 정확한 추정기나 어려운 조건에서는 pose 보정까지 하는 **non-zero-mean** 버전을 씁니다.

## 예시로 따라가기

**1부. ENCE를 손으로 계산해 보기.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 논문의 calibration metric인 ENCE (expected normalized calibration error)는 이렇게 계산합니다. 샘플 t마다 예측 불확실성을 숫자 하나 u_t = √tr(Σ_t)로 줄입니다(분산 여섯 개를 더한 값의 제곱근입니다). 샘플을 같은 크기의 bin M개로 나눕니다(보통 u로 정렬한 뒤 나눕니다). Bin j마다 다음을 계산합니다.

```
RMV(j)  = √( bin 안 u_t²의 평균 )                 예측한 퍼짐
RMSE(j) = √( bin 안 ‖ξ_t − μ_t‖²의 평균 )         실제 퍼짐
ENCE    = (1/M) · Σⱼ |RMSE(j) − RMV(j)| / RMV(j)
```

| Bin | 예측 RMV | 실제 RMSE | 상대 차이 |
|---|---|---|---|
| 쉬운 frame | 2 cm | 2.2 cm | 0.10 |
| 중간 frame | 5 cm | 6 cm | 0.20 |
| 어려운 frame (blur) | 10 cm | 15 cm | 0.50 |

ENCE는 마지막 열의 평균입니다. (0.10 + 0.20 + 0.50) / 3 = 0.27이고, 0이면 완벽합니다. 이 모델은 쉬운 frame에서는 괜찮지만 어려운 frame에서 과신하는데, 실제로도 가장 흔한 실패 유형입니다. Covariance가 상수라면 모든 frame이 한 bin에 들어가서 이런 차이가 드러나지 않습니다. 논문은 heteroscedasticity가 드러나도록 frame 단위가 아니라 서로 겹치는 100 frame chunk 단위로 metric을 계산합니다.

둘째 metric인 **log-likelihood**(LL)는 예측한 Gaussian에서 실제 오차가 갖는 log 확률의 평균이므로 높을수록 좋습니다. ENCE와 달리, covariance의 모양(상관관계, 타원의 방향)이 오차와 맞을 때도 점수가 올라갑니다.

**2부. 논문의 EuRoC MH 05.** 드론이 어두운 기계실을 비행하고, odometry는 VINS-Fusion입니다. Figure 6은 두 부분으로 나뉘고, 각 부분은 VIO가 drift하는 두 순간을 확대해 보여 줍니다.

![Figure 6, 왼쪽 절반. 왼쪽: 위에서 본 trajectory. 파랑은 ground truth, 검은 점선은 VIO 출력, 빨강은 MUSE, 초록은 D-DICE, 하늘색은 DPC-Net입니다. 원 두 개는 VIO가 drift하는 지점을 확대한 것입니다. 오른쪽: 그 순간의 입력(노란 테두리와 보라 테두리). 위는 자이로와 가속도계 신호, 아래는 카메라 영상이고, 두 영상 모두 어둡습니다. (논문 그림)](fig5.jpg)

![Figure 6, 오른쪽 절반. 같은 비행의 다른 구간. 확대한 원 안에서 D-DICE(초록)는 VIO 선 주위를 지그재그로 오가고, MUSE(빨강)는 ground truth(파랑)에 더 가깝게 지나갑니다. 주황 테두리에서는 자이로 신호가 크게 흔들리고, 회색 테두리에서는 자이로가 흔들리는 데다 화면도 복잡합니다. (논문 그림)](fig6.jpg)

| 단계 | 일어나는 일 |
|---|---|
| 입력 | 테두리로 표시한 순간들에 영상이 어둡거나 복잡하고 자이로 신호가 크게 흔들립니다 |
| VIO | 확대한 원 안에서 검은 점선이 파란 ground truth에서 멀어집니다 |
| 영상만 쓰는 방법 | D-DICE(초록)와 DPC-Net(하늘색)은 VIO 선에 머물거나 그 주위를 지그재그로 오갑니다 |
| MUSE | 빨간 선이 파란 선에 가장 가깝습니다 |
| 논문의 설명 | MUSE는 inertial 신호와 odometry 신호도 함께 보기 때문에 drift를 감지하고 보정할 수 있습니다 |

숫자로 보면, 시퀀스 전체의 translation RMSE는 원래 0.164 m, D-DICE 0.161 m, DPC-Net 0.162 m, MUSE 0.089 m입니다. Rotation 오차는 같은 순서로 0.014, 0.020, 0.012, 0.009 rad입니다.

**3부. Window 하나를 처음부터 끝까지.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 100 frame window가 frame 0에서 오차 0으로 시작합니다. Frame 60 무렵 카메라가 어두운 벽 앞을 지나고 자이로 신호가 흔들립니다.

| Frame | MUSE가 보는 것 | 예측 μ (앞쪽) | 예측 σ (앞쪽) | 실제 오차 |
|---|---|---|---|---|
| 0–40 | 텍스처가 있는 영상, 부드러운 IMU, 부드러운 odometry | ≈ 0 | 1–2 cm, 천천히 증가 | 1 cm |
| 60 | 어두운 영상 token, 자이로 spike, IMU가 뒷받침하지 않는 odometry의 급변 | 8 cm | 5 cm | 9 cm |
| 100 | 다시 정상이지만 drift는 이미 쌓여 있습니다 | 25 cm | 6 cm | 30 cm |

보정하고 나면 frame 100의 pose는 5 cm 틀렸고, 이는 σ 6 cm 안에 들어옵니다. MUSE가 없다면 planner는 30 cm 틀린 pose를, VINS-Fusion이 내놓는 covariance가 무엇이든 그것과 함께 받게 됩니다.

## 결과

**실험 구성.** EuRoC Machine Hall에서는 MH 01–04로 학습하고 MH 05로 평가하며, 추정기 네 개(VINS-Fusion, MSCKF, ORB-SLAM3, DPVO)를 씁니다. UnCal-Flight는 저자들이 새로 만든 데이터셋입니다. 3 × 5 × 7 m 크기의 Vicon 실험장에서 드론을 145회 비행시켰고, ZED 2i stereo 카메라(RGB, 15 Hz), IMU(200 Hz), 100 Hz ground truth를 기록했습니다. 속도를 바꾸고 yaw를 역동적으로 움직였으며, 조명을 바꾸고 사람이 화면 안팎을 걸어 다니게 했습니다. 이 데이터셋의 odometry는 ZED 카메라에 내장된 비공개 VO("ZED-VO")입니다.

![Figure 5. UnCal-Flight 데이터셋. 드론, 그물을 친 실험장, 그리고 2D 비행 모양(rectangle, line, circle, figure 8, clover, complex)과 3D 비행 모양(3D line, vertical figure 8, 3D figure 8, spiral)입니다. 빨간 테두리로 표시한 두 모양("Complex"와 "3D Fig 8")은 평가용으로 따로 떼어 둔 것입니다. (논문 그림)](fig7.jpg)

**Baseline.** DICE(영상에서 zero-mean covariance를 예측하는 CNN, 48 × 64 영상으로 재구현), D-DICE(보정값도 예측, 80 × 128 영상), DPC-Net(보정값만 예측하고 covariance는 없음, 80 × 128)입니다. Zero-mean 설정에는 **empirical** covariance도 있습니다. MSCKF에서는 filter가 스스로 내놓는 covariance이고, 나머지 추정기에서는 chunk 안의 시점마다 모든 chunk에 걸쳐 맞춘 Gaussian입니다. Drift는 chunk 안에서 시간이 갈수록 커지므로, 이 baseline에는 "오차는 시간에 따라 커진다"는 사실이 이미 담겨 있습니다. 논문도 이 baseline이 "꽤 경쟁력 있다"고 말합니다.

**Metric.** Pose에는 translation RMSE (m)와 rotation 오차 GEO (rad, R_est·R_gtᵀ의 각도인 arccos((tr(R_est·R_gtᵀ) − 1)/2))를 쓰고, 불확실성에는 ENCE(낮을수록 좋음)와 LL(높을수록 좋음)을 씁니다.

**Table I. EuRoC의 pose 보정 (RMSE m / GEO rad)**

| Odometry | 원래 값 | D-DICE | DPC-Net | MUSE |
|---|---|---|---|---|
| VINS-Fusion | 0.164 / 0.014 | 0.161 / 0.020 | 0.162 / 0.012 | **0.089 / 0.009** |
| MSCKF | 0.063 / 0.008 | 0.066 / 0.010 | 0.063 / 0.008 | **0.062** / 0.008 |
| ORB-SLAM3 | 0.027 / 0.002 | 0.032 / 0.010 | 0.027 / 0.002 | 0.028 / 0.002 |
| DPVO | 0.048 / 0.005 | 0.070 / 0.020 | 0.048 / 0.005 | 0.048 / 0.005 |

**Table II (a). EuRoC의 calibration, zero-mean 설정 (LL / ENCE)**

| Odometry | Empirical | DICE | D-DICE | MUSE |
|---|---|---|---|---|
| VINS-Fusion | 36.26 / 0.497 | 26.11 / 0.765 | 21.74 / 0.704 | **37.95 / 0.300** |
| MSCKF | 25.08 / 0.904 | 33.54 / 0.439 | 28.34 / 0.611 | **44.33 / 0.138** |
| ORB-SLAM3 | 57.03 / **0.080** | 44.97 / 0.432 | 38.08 / 0.561 | 57.03 / 0.097 |
| DPVO | 48.92 / 0.135 | 37.00 / 0.473 | 31.14 / 0.601 | **49.09 / 0.123** |

**Table II (b). EuRoC의 calibration, non-zero-mean 설정 (LL / ENCE)**

| Odometry | D-DICE | MUSE |
|---|---|---|
| VINS-Fusion | 21.33 / 0.331 | **40.46 / 0.278** |
| MSCKF | 28.69 / 0.500 | **43.51 / 0.145** |
| ORB-SLAM3 | 31.46 / 0.639 | **54.83 / 0.087** |
| DPVO | 24.06 / 0.646 | **49.06 / 0.239** |

**Table III. UnCal-Flight (RMSE m / GEO rad / LL / ENCE)**

| 방법 | Constant yaw | Yaw forward |
|---|---|---|
| 원래 ZED-VO | 0.045 / 0.022 / – / – | 0.065 / 0.042 / – / – |
| D-DICE | 0.044 / 0.022 / 24.36 / 0.631 | 0.062 / 0.042 / 22.13 / 0.522 |
| DPC-Net | 0.045 / 0.022 / – / – | 0.059 / 0.041 / – / – |
| MUSE | **0.035** / 0.022 / **32.00 / 0.421** | **0.040 / 0.033 / 29.46 / 0.379** |

![Figure 7, 패널 열 개 중 두 개. 위에서 본 UnCal-Flight 구간 두 개(축 단위는 m). 파랑은 ground truth, 검은 점선은 VO 출력, 빨강은 MUSE와 그 1σ 타원, 초록은 D-DICE와 그 1σ 타원입니다. 초록 선은 들쭉날쭉하고 타원이 크고 길쭉합니다. 빨간 선은 매끄럽고 파란 선에 더 가까우며 타원이 더 작습니다. (논문 그림)](fig8.jpg)

![Figure 7, 다른 패널 두 개. 왼쪽: 곡선 구간. 두 보정 모두 굽은 방향을 따라가지만 D-DICE 선은 흔들립니다. 오른쪽: 거의 직선인 구간. MUSE의 타원은 drift가 쌓이는 window 끝으로 갈수록 커지는 반면, D-DICE의 타원은 처음부터 끝까지 크기가 비슷합니다. (논문 그림)](fig9.jpg)

**Table IV. 어떤 입력이 중요한가 (UnCal-Flight, yaw forward)**

| 입력 | RMSE m / GEO rad | LL / ENCE |
|---|---|---|
| 카메라 | 0.061 / 0.043 | 26.13 / 0.677 |
| 카메라 + IMU | 0.058 / 0.043 | 25.62 / 0.628 |
| 카메라 + odometry | 0.050 / 0.038 | 26.25 / **0.359** |
| 카메라 + IMU + odometry | **0.040 / 0.033** | **29.46** / 0.379 |

숫자를 읽는 법은 다음과 같습니다.

- **보정 효과가 큰 쪽은 가장 부정확한 추정기입니다.** VINS-Fusion은 위치가 45.7% 개선되고 rotation은 0.014 rad에서 0.009 rad가 됩니다. MSCKF, ORB-SLAM3, DPVO에서는 보정할 것이 거의 없고, MUSE는 이들을 사실상 그대로 둡니다(ORB-SLAM3는 0.027 m에서 0.028 m가 됩니다). D-DICE를 쓰면 넷 중 셋이 오히려 나빠지고, DPVO가 가장 심합니다(0.048 → 0.070 m).
- **Filter가 스스로 내놓는 covariance는 calibration이 크게 어긋날 수 있습니다.** MSCKF의 ENCE는 0.904이고, MUSE를 쓰면 0.138이 됩니다.
- **영상만 쓰는 학습 기반 방법은 단순한 baseline보다 못합니다.** DICE와 D-DICE는 추정기 넷 중 셋(MSCKF를 뺀 전부)에서 empirical covariance보다 나쁩니다. 저자들은 sequence와 여러 센서를 함께 모델링하지 않기 때문이라고 봅니다.
- **MUSE가 모든 경우에 가장 좋은 것은 아닙니다.** ORB-SLAM3에서는 empirical covariance의 ENCE가 조금 더 좋고(0.080 대 0.097) LL은 같습니다(57.03). DPVO에서는 non-zero-mean 버전(ENCE 0.239)이 zero-mean 버전(0.123)보다 calibration이 나쁩니다. 이미 정확한 추정기를 보정하려다 calibration이 나빠질 수 있다는 뜻입니다.
- **새 데이터셋에서는** RMSE가 22.2%와 38.4% 줄고(논문이 제시한 수치), ENCE는 D-DICE보다 27–33% 낮습니다(우리가 계산한 값). Rotation은 yaw forward subset에서만 개선됩니다(0.042 → 0.033 rad).
- **Calibration에 가장 크게 기여하는 입력은 odometry입니다.** 카메라에 odometry를 더하면 ENCE가 0.677에서 0.359로 떨어지지만, 카메라에 IMU를 더해서는 거의 달라지지 않습니다(0.628). 세 입력을 모두 쓰면 보정 성능(0.040 m)과 LL(29.46)은 가장 좋지만 ENCE가 가장 낮지는 않습니다(0.379 대 0.359). 논문은 세 입력을 모두 쓰는 것이 "대체로 가장 좋은 성능으로 이어진다"고 요약하는데, 타당하지만 예외가 없는 것은 아닙니다.
- **속도.** RTX 6000 GPU 한 대에서 window당 3 ms 미만입니다.

## 한계

- **EuRoC 평가 시퀀스가 하나뿐입니다.** 학습에 쓰지 않은 trajectory는 MH 05 하나이고, 학습 데이터와 같은 기계실에서 찍은 것입니다.
- **실내 드론만 다룹니다.** 차량도, 실외 장면도, 긴 trajectory도 없습니다. UnCal-Flight 실험장은 폭이 몇 m에 불과하고, 평가용으로 떼어 둔 것은 장소가 아니라 trajectory 모양입니다.
- **처음부터 학습 분포 안에서만 검증하는 설계입니다.** Calibration은 학습 비행과 비슷한 비행에서 측정했습니다. 환경이나 센서 구성이 바뀌면 ground truth를 새로 모아야 하는데, 논문은 그런 변화를 실험하지 않습니다. NLL로 학습한 calibration은 평가 때의 오차가 학습 때의 오차와 비슷할 때만 유지됩니다.
- **Gaussian 하나이고 보장이 없습니다.** "두 곳 중 한 곳에 있다"는 상황을 표현할 수 없고, Σ가 얼마나 틀릴 수 있는지에 대한 한계도 없습니다.
- **Ablation 결과가 한쪽으로 깔끔하게 나오지 않습니다.** 위에서 본 대로이고, 그나마 한 subset에 대해서만 보고합니다. Transformer나 LSTM backbone과의 비교도 없어서, Mamba를 고른 근거는 계산 비용에 대한 논리일 뿐 실험으로 확인한 것이 아닙니다.
- **학습에 ground truth가 필요합니다.** 적용할 때마다 motion capture나 그에 준하는 기준이 있어야 합니다.
- **Metric이 단위를 섞습니다.** u = √tr(Σ)는 rotation 분산(rad²)과 translation 분산(m²)을 숫자 하나로 더합니다. 그래서 ENCE는 둘을 숫자 크기대로 가중하게 됩니다(우리가 관찰한 점입니다).
- **불분명한 세부 사항이 있습니다.** 논문은 두 loss를 따로 최적화한다고 하면서 하나로 합친 loss 식도 함께 적어 두었습니다. 인쇄된 식 9에는 추정값 T̂ᵢ가 빠져 있습니다. 폭이 256인 token과 128인 token이 어떻게 한 sequence를 이루는지, frame별 출력을 어떻게 읽어 내는지도 나와 있지 않습니다. 또 DICE와 D-DICE baseline은 저자들이 작은 영상(48 × 64, 80 × 128)으로 다시 구현한 것입니다.

## 궁금할 만한 질문

**Q. 추정기가 이미 내놓는 covariance를 그냥 쓰면 안 되나요?**
Calibration이 크게 어긋난 경우가 많기 때문입니다. MSCKF의 filter covariance는 EuRoC에서 ENCE가 0.904로, MUSE의 0.138보다 훨씬 나쁩니다. 최적화 기반 시스템은 국소 근사에서 사후에 covariance를 계산하고, 학습 기반 VO는 과신하는 경향이 있습니다. 그렇다고 단순한 방법이 다 나쁜 것은 아닙니다. 대충 만든 empirical covariance(window 안의 시점마다 Gaussian 하나)는 이 실험에서 강한 baseline이고, ORB-SLAM3에서는 MUSE보다 좋습니다.

**Q. Pose 보정은 실제로 어디에서 나오나요? 오차를 예측할 수 있다면 VINS-Fusion이 스스로 고치지 않을 이유가 있나요?**
추정기가 모델링하지 않는 체계적인 오차에서 나옵니다. 예를 들어 특정한 움직임이나 조명에서 일관되게 생기는 drift이고, 같은 기계실의 MH 01–04에서 학습한 것입니다. 잘 튜닝된 추정기에는 그런 bias가 거의 남아 있지 않습니다. MUSE가 ORB-SLAM3, MSCKF, DPVO의 결과를 많아야 1 mm밖에 바꾸지 못하는 이유입니다. VINS-Fusion에서 얻은 45.7% 개선은 MUSE의 성능만큼이나 EuRoC에서의 VINS-Fusion 튜닝 상태를 보여 주는 숫자라는 것이 우리의 해석입니다.

**Q. 왜 Transformer나 LSTM이 아니라 Mamba인가요?**
논문의 근거는 계산 비용입니다. Transformer는 sequence 길이의 제곱에 비례하지만, Mamba는 길이에 비례하고 입력을 선택적으로 기억하거나 잊을 수 있습니다. Token 100개짜리 흐름이 세 개이므로 window는 token 수백 개 길이이고, MUSE는 3 ms 안에 돌아갑니다. 논문은 다른 backbone을 시험하지 않았습니다. 그래서 Mamba가 싸기만 한 것이 아니라 더 좋기도 한지는 알 수 없습니다.

**Q. 처음 보는 건물에서도 동작할까요?**
논문은 보여 주지 않습니다. EuRoC의 학습과 평가는 같은 기계실에서 이루어지고, UnCal-Flight는 같은 실험장 안에서 trajectory 모양만 따로 떼어 둡니다. 학습한 오차 모델은 학습 때 본 것과 비슷한 오차에 대해서만 calibration이 맞습니다. 새 장소라면 적어도 Σ를 다시 확인하거나 다시 calibration할 수 있도록 그곳의 ground truth가 어느 정도 필요하다고 가정하는 편이 안전합니다.

**Q. IMU를 더해도 왜 거의 도움이 되지 않고, 세 입력을 모두 쓰면 왜 ENCE가 조금 나빠지나요?**
논문은 설명하지 않습니다. 우리의 해석은 이렇습니다. 중요한 IMU 사건은 아마 odometry pose에 이미 반영되어 있어서, IMU 흐름이 calibration에 새로 보태는 정보가 적습니다. 반면 보정에는 도움이 됩니다(0.050 → 0.040 m). ENCE 차이(0.359 대 0.379)는 작고 subset 하나에서 나온 값이므로 노이즈일 수도 있습니다.

**Q. D-DICE와는 무엇이 다른가요?**
둘 다 평균이 0이 아닌 Gaussian을 예측합니다(이 정식화가 D-DICE에서 왔습니다). D-DICE는 현재 영상 쌍에 CNN을 적용하고, MUSE는 100 frame 분량의 영상, IMU, odometry에 sequence model을 적용합니다. 결과를 보면 D-DICE의 보정은 pose를 오히려 나쁘게 만드는 경우가 많고(Table I), non-zero-mean 비교 전부에서 불확실성의 calibration도 더 나쁩니다(Table II b).

**Q. 내 시스템에서 돌리려면 무엇이 필요한가요?**
공개된 코드, 센서 흐름과 추정기 pose를 기록한 데이터셋, 그리고 같은 주행의 ground truth(motion capture 또는 offline 기준 trajectory)가 필요합니다. 학습은 RTX 6000 GPU 네 대로 약 한 시간이 걸리고, inference는 window당 3 ms 미만입니다. 카메라 영상이 SuperPoint의 학습 영상과 많이 다르다면 고정한 영상 encoder를 바꿔야 할 수 있습니다.

## 실전 관점

**주차 스택에서의 위치.** 눈여겨볼 부분은 plug-in 구조입니다. 이미 돌아가는 AVM 기반 SLAM, 예를 들어 weighted GICP를 쓰는 SLAM(Sensors 2023)은 다시 짜고 싶지 않은 대상입니다. MUSE 같은 모델을 그 옆에 두고 AVM 특징, 바퀴 속도, IMU, SLAM pose를 읽어 보정값과 covariance를 내게 할 수 있습니다. 여러 센서를 함께 봐야 한다는 논문의 주장은 차량에도 그대로 들어맞습니다. 도색된 바닥에서 바퀴가 미끄러지는 것, 천장 조명 때문에 AVM 영상이 번쩍이는 것, pose가 갑자기 튀는 것은 서로 다른 흐름에 나타나는 서로 다른 단서입니다. Covariance를 쓸 곳도 분명합니다. 마지막 주차 기동의 진입 조건으로 쓸 수 있습니다. 예측한 횡방향과 heading의 σ가 주차 칸에 들어가기에 충분히 작으면 진행하고, 값이 치솟으면 기다리거나 다시 관측합니다. LA3T\*의 adaptive biasing에도 넣어 볼 수 있습니다. Localization이 불확실할 때는 학습한 sample을 덜 믿게 하는 것입니다.

**실제 차에서 문제가 될 부분.**

- **Ground truth.** EuRoC와 UnCal-Flight에는 motion capture가 있지만 주차장에는 없습니다. 학습에 쓸 주차장마다 기준 trajectory가 필요합니다. 예를 들면 offline LiDAR 지도 기반 localization이나 측량해 둔 marker를 쓸 수 있습니다.
- **Distribution shift.** 모델이 본 적 없는 주차장에서는 예측값을 보장해 줄 장치가 없습니다. 현실적인 설계는 주차장마다 주행 몇 번으로 conformal calibration을 추가하는 것입니다. 논문도 관련 연구로 인용하는 방법이고, 학습한 σ를 coverage가 명시된 bound로 바꿔 줍니다.
- **오차 양상의 차이.** 차량은 드론보다 훨씬 느리고 부드럽게 움직입니다. 그리고 차량에서 흔한 실패 원인(반복되는 기둥, 움직이는 차)은 blur처럼 센서 흐름에 미리 드러나지 않을 수 있습니다. 또 일반적인 차량 카메라 주기에서 100 frame window는 몇 초에 불과한데, 주차 기동은 1분쯤 걸릴 수 있습니다.
- **고정한 encoder.** SuperPoint는 일반적인 perspective 영상으로 학습한 것이고, 왜곡이 있는 AVM 합성 영상으로 학습한 것이 아닙니다. 이 encoder는 아마 바꿔야 할 것입니다. RoNIN도 차량이 아니라 보행자의 IMU 데이터로 학습한 것입니다.
- **평면 운동.** 차량의 오차는 대부분 x, y, yaw에서 생깁니다. 6차원 covariance와 trace 기반 metric은 거의 움직이지 않는 성분에 좌우될 것입니다. 3차원(SE(2)) 버전이 더 깔끔합니다.

**일주일 안에 해 볼 실험.** 좋은 offline 기준 trajectory가 있는 주차장 주행 로그를 골라, 100 frame window마다 SLAM의 pose 오차를 계산합니다. AVM 특징, wheel odometry, SLAM pose를 입력으로 받아 오차의 평균과 covariance를 예측하는 작은 sequence model을 학습합니다(첫 실험은 GRU로 충분합니다). Loss와 covariance 구성은 논문의 NLL loss와 LDL parameterization을 그대로 씁니다. 논문의 empirical baseline(window 안의 위치마다 Gaussian 하나)과 비교하고, 학습에 쓰지 않은 주행에서 ENCE를 측정한 다음 학습에 쓰지 않은 주차장에서도 측정합니다.

**논문 아이디어.** 자동 발레 주차를 위한 학습 + conformal 방식의 localization 불확실성입니다. 여러 주차장에서 학습하고, 주차장마다 다시 calibration한 뒤, 예측한 σ가 주차 칸에서의 최종 주차 오차를 미리 알려 주는지 시험합니다. 주차장이 바뀔 때의 성능은 이 논문이 실험하지 않은 바로 그 부분입니다. 최종 주차 오차와 연결하면 TargetTree-RRT\* 계열의 planning과도 이어집니다. Calibration이 맞는 σ가 있으면 planner가 여유 거리를 얼마나 둘지를 그 값으로 정할 수 있습니다.

## 용어 정리

- **Heteroscedastic**: 노이즈 수준이 시간이나 조건에 따라 달라지는 성질.
- **Calibration**: 예측한 불확실성이 실제 오차의 크기와 맞는 것.
- **ENCE (expected normalized calibration error)**: bin별로 예측한 퍼짐(RMV)과 실제 RMSE의 상대 차이를 구해 평균한 값. 0이면 완벽합니다.
- **Log-likelihood (LL)**: 예측한 Gaussian에서 실제 오차가 관측될 가능성. 높을수록 좋습니다.
- **Non-zero-mean error model**: 평균까지 예측하는 오차 분포. 그 평균으로 pose를 보정할 수 있습니다.
- **Mamba**: 긴 sequence를 길이에 비례하는 시간에 처리하는 selective state-space model.
- **Lie algebra se(3)**: pose 변화를 숫자 여섯 개짜리 벡터로 나타낸 것. Gaussian 오차를 정의하기 쉽습니다.
- **LDL decomposition**: covariance를 L·D·Lᵀ 형태로 쓰는 것. Network가 positive definite 조건을 어기지 않고 covariance를 출력할 수 있게 합니다.
