> **TL;DR** SVN-ICP는 LiDAR scan matching을 pose 하나가 아니라 pose "particle" 여러 개로 풉니다. Newton 방식의 step이 particle을 잘 맞는 정합 쪽으로 끌어당기고 반발 항이 particle끼리 떨어져 있게 하므로, 마지막에 particle이 퍼진 정도가 그 ICP 결과 하나의 covariance (공분산)가 됩니다. 이 값을 IMU와 결합한 단순한 Kalman filter의 측정 노이즈로 쓰면 긴 복도에서 filter가 알아서 IMU를 더 믿게 되고, SubT-MRS 평균 오차가 2.995 m(고정 ICP 노이즈)에서 1.369 m로 줄어듭니다.

| 한눈에 보기 | |
|---|---|
| **과제** | ICP scan matching 결과마다 믿을 만한 6차원 covariance를 붙여, 융합 filter가 LiDAR를 언제, 어느 방향으로 믿을지 알게 합니다 |
| **입력 → 출력** | Prior pose와 covariance(IMU 또는 등속 모델) + LiDAR scan 하나 + 주변 지도 → pose 보정량 + 6×6 ICP covariance |
| **핵심 아이디어** | Pose particle 30개를 manifold 위에서 Stein Variational Newton(Newton step + 서로 밀어내는 힘)으로 움직여 ICP를 풀고, particle이 퍼진 정도를 불확실성으로 씁니다 |
| **실험 환경** | SubT-MRS(11개 시퀀스), GEODE(6개 시퀀스). Intel i7-8086K와 GTX 1080 Ti를 단 데스크톱 |
| **대표 결과** | 같은 Kalman filter에서 SubT-MRS 평균 APE가 고정 ICP 노이즈 2.995 m → 추정 노이즈 1.369 m. Scan당 약 0.5 s |
| **코드** | 공개: github.com/LIS-TU-Berlin/SVN-ICP (C++, ROS2, GPU 연산은 LibTorch) |

## 왜 이 논문인가

LiDAR-inertial 시스템에는 누구나 다루기 싫어하는 설정값이 하나 있습니다. Filter가 scan matcher를 얼마나 믿을 것인가입니다. 너무 믿으면 특징 없는 복도에서 ICP가 미끄러질 때 추정값도 같이 끌려갑니다. 너무 안 믿으면 멀쩡한 LiDAR 데이터를 버리게 됩니다. 대부분의 시스템은 이 값을 사람이 한 번 정해 두고 계속 씁니다.

주차 로봇이 다니는 바로 그곳, 즉 주차장의 긴 통로와 경사로, 평평한 벽에서 이 값이 맞지 않게 됩니다. 이 논문은 고정된 값 대신 scan마다, 방향마다 불확실성을 새로 추정해서 씁니다.

Figure 1 한 장에 논문 전체가 담겨 있습니다. RC카가 이어진 복도를 달립니다(위). 제안한 방법은 복도 방향으로 넓은 불확실성 범위를 내놓고(가운데), filter가 "ICP를 얼마나 믿는가"를 나타내는 Kalman gain은 기하 구조가 나빠지는 곳에서 저절로 내려갑니다(아래). 이를 위해 누가 임계값을 조정한 것이 아닙니다. 각 패널은 "예시로 따라가기"에서 하나씩 살펴봅니다.

![Figure 1. Long Corridor 시퀀스에서의 SVN-ICP. (a) 시각이 표시된 LiDAR 지도. 차가 갔다가 되돌아오므로 장소마다 시각이 두 개씩 있습니다. (b, c) 음영은 translation과 rotation의 추정 3σ, 점은 실제 오차입니다. (d) x(초록)와 yaw(보라)의 Kalman gain. 높으면 ICP를, 낮으면 IMU를 믿는다는 뜻입니다. 회색 막대는 (a)에서 원으로 표시한 모퉁이 구간입니다. (논문 그림)](fig1.jpg)

이 글을 다 읽으면 Stein particle 갱신이 무엇인지, 2차 방법이 복도에서 왜 더 빨리 수렴하는지, particle 분포가 어떻게 Kalman filter의 측정 노이즈가 되는지, 그리고 이 방법이 어디서 여전히 실패하는지 설명할 수 있어야 합니다.

## 먼저 알아둘 것

- **ICP (Iterative Closest Point).** 새 scan과 지도가 주어지면 ICP는 두 단계를 반복합니다. Scan의 각 점을 지도에서 가장 가까운 점과 짝짓고, 짝지은 점 사이 거리의 제곱합이 최소가 되는 강체 운동을 구합니다. 결과는 pose 하나이고, 불확실성 정보는 따라오지 않습니다.
- **Pose의 covariance.** Pose에는 자유도가 여섯 개 있습니다. 위치 셋, 자세 셋입니다. Pose의 covariance는 6×6 행렬이고, 방향마다 얼마나 불확실한지와 방향끼리 어떻게 얽혀 있는지를 나타냅니다. "σ"는 표준편차, 즉 분산의 제곱근입니다. Covariance가 정직하다면 오차는 거의 다 "3σ" 범위 안에 들어와야 합니다.
- **Kalman gain.** Kalman filter는 예측(여기서는 IMU)과 측정(여기서는 ICP pose)을 섞습니다. 섞는 비율인 Kalman gain은 두 covariance로 정해집니다. 측정 covariance가 작으면 "측정을 따라가라"는 뜻이 됩니다. 그래서 측정 covariance가 틀리면 섞는 비율도 그대로 틀립니다.
- **Degeneracy (퇴화).** 긴 복도에서는 벽 덕분에 좌우 위치와 heading은 정해지지만, 복도 방향 위치를 정해 줄 구조물이 없습니다. Scan을 앞뒤로 밀어도 똑같이 잘 맞기 때문입니다. 그 방향으로는 ICP 비용 함수가 길고 평평한 골짜기 모양이 됩니다.
- **Posterior 분포 (사후 분포).** Bayesian 추정은 "어느 pose가 가장 좋은가?" 대신 "scan을 봤을 때 각 pose가 얼마나 그럴듯한가?"를 묻습니다. Pose 전체에 대한 이 함수가 posterior입니다. 뾰족한 봉우리 하나라면 답이 확실하다는 뜻입니다. 길게 이어진 능선이라면 그 방향으로는 데이터만으로 결정할 수 없다는 뜻입니다.
- **Particle로 나타낸 분포.** Pose의 분포는 수식(Gaussian)으로 저장할 수도 있고, particle이라고 부르는 표본 pose 여러 개로 저장할 수도 있습니다. Particle은 봉우리가 두 개이거나 꼬리가 긴 분포처럼 Gaussian으로는 표현할 수 없는 모양도 나타냅니다. Particle의 표본 covariance를 구하면 노이즈 모델 없이도 불확실성을 추정할 수 있습니다.
- **Gradient step과 Newton step.** Gradient step은 가장 가파른 내리막으로 움직입니다. 좁은 골짜기에서는 "내리막"이 대부분 맞은편 벽을 향하므로 지그재그로 움직이게 됩니다. Newton step은 곡률(Hessian)까지 써서, 비용이 가파른 방향으로는 짧게, 평평한 방향으로는 길게 움직입니다.
- **Pose는 manifold 위에 있습니다.** Rotation은 보통의 벡터처럼 더할 수 없습니다. Rotation 행렬 두 개를 더하면 rotation이 아니게 됩니다. 그래서 pose T는 행렬로 두고, 작은 변화만 6차원 벡터 Δξ(translation 셋, rotation 셋)로 표현합니다. 이 벡터를 exponential map exp(Δξ)로 작은 운동으로 바꿔 T에 곱합니다. "Manifold 위에서 계산한다"는 말은 바로 이 방식을 가리킵니다.

## 문제

ICP는 짝지은 점들(scan의 pₙ, 지도의 qₙ)에 대해 Σ‖qₙ − (R·pₙ + t)‖²를 최소화합니다. 쉽게 말해, 짝지은 점들이 서로 겹칠 때까지 scan을 움직입니다. 이렇게 얻는 것은 점 추정값 하나인데, 센서 융합에는 그 covariance도 필요합니다. 논문은 불확실성의 원인을 두 갈래로 나눕니다. 관측(센서 노이즈, 나쁜 기하 구조)과 알고리즘(local minimum, 틀린 초기값)입니다. 먼지 낀 동굴에서는 여러 원인이 한꺼번에 작용하고, 대부분은 미리 모델로 만들어 둘 수 없습니다.

아래에 확대한 Figure 1(a)를 보면 기하 구조가 나쁘다는 것이 실제로 어떤 모습인지 알 수 있습니다. LiDAR 지도는 벽의 점들이 만든 가는 선 두 줄뿐이고, 카메라 사진 세 장에는 진행 방향으로 붙잡을 것이 없는 매끈한 벽만 보입니다.

![Figure 1의 패널 (a). 위에서 본 Long Corridor의 LiDAR 지도. 흰 숫자는 시각입니다. 차는 가로로 뻗은 복도를 오른쪽에서 왼쪽으로 달리다가 원으로 표시한 모퉁이(92.8 s)에서 대각선 복도로 들어가고, 끝에서(124.8 s와 141.0 s 사이) 돌아서 같은 길로 되돌아옵니다. 어안 카메라 사진은 밋밋한 복도 벽을 보여 줍니다. (논문 그림)](fig5.jpg)

| 접근 | ICP 불확실성을 구하는 방법 | 한계 |
|---|---|---|
| 고정 노이즈 | 모든 scan에 사람이 정한 covariance 하나를 씁니다 | 장면이 바뀌면 틀립니다. 복도에서는 과신합니다 |
| 비용 함수의 Hessian (Censi) | 해에서 ICP 비용의 곡률을 봅니다 | 지나치게 낙관적인 것으로 알려져 있습니다. 틀린 대응, local minimum, 초기값의 영향을 무시합니다 |
| 닫힌 형태 또는 학습 모델 (COV-3D, CELLO-3D) | 주요 오차 원인을 수식 항이나 network로 표현합니다 | 새로운 장면에 일반화되지 않을 수 있고, 여전히 과신하는 경우가 많습니다 |
| Degeneracy 검출 (X-ICP, GenZ-ICP) | Normal, residual, Hessian으로 약한 방향을 찾아 가중치를 낮춥니다 | 환경마다 임계값을 조정해야 하거나 추가 센서가 필요합니다 |
| Bayesian ICP (MCMC) | Pose posterior에서 표본을 많이 뽑습니다 | 계산량이 큽니다 |
| Stein ICP (SVGD) | Gradient와 반발력으로 particle을 움직입니다 | 1차 방법이어서 degeneracy 장면에서 지그재그로 느리게 수렴합니다 |

Stein ICP가 이 논문의 직계 선행 연구입니다. Stein ICP는 pose의 posterior 분포를 particle K개로 나타냅니다. Stein variational gradient descent (SVGD)는 두 가지 힘으로 각 particle을 움직입니다. 하나는 log-posterior의 gradient를 따라 잘 맞는 정합 쪽으로 끌어당기는 **인력**이고, 다른 하나는 모든 particle이 가장 좋은 pose 한 점으로 몰리지 않게 하는 particle 사이의 **반발력**입니다. Particle이 자리를 잡으면 그 퍼진 정도가 곧 불확실성입니다. 논문은 Stein ICP의 약점을 세 가지로 정리합니다.

1. SVGD는 1차 방법입니다. 복도처럼 ill-conditioned인 문제에서는 느리게, 지그재그로 수렴하고 step size에 민감합니다.
2. Pose를 Euclidean 값으로 저장하기 때문에 translation과 rotation의 gradient를 따로 계산하고 kernel도 따로 설계해야 합니다. 논문은 이 때문에 SE(3) manifold에서 벗어나 수렴이 나빠질 수 있다고 봅니다.
3. 점을 무작위 mini-batch로 나눠 frame-to-frame으로 정합하며, 논문의 실험에서는 어려운 환경의 odometry에 "적합하지 않다"는 결과가 나옵니다.

## 핵심 아이디어

Particle과 반발력은 그대로 두고, gradient step을 Newton step으로 바꿉니다. 이것이 **Stein Variational Newton**(SVN)입니다. 각 particle의 갱신 방향을 kernel로 가중한 Hessian으로 preconditioning합니다. 그리고 모든 계산을 **manifold 위에서** pose의 작은 6차원 perturbation으로 수행해서, rotation과 translation이 gradient 하나와 kernel 하나를 함께 쓰게 합니다. 여기에 미리 골라 둔 sub-target과 조기 종료를 더해 odometry에 쓸 만한 속도를 냅니다.

**비유.** 안개 낀 들판에서 가장 낮은 지점을 찾으라고 측량사 서른 명을 보내면서, 서로 어느 정도 떨어져 있으라고 일러 둡니다. 들판이 그릇 모양이면 모두 한곳에 촘촘히 모입니다. 답이 확실하다는 뜻입니다. 들판이 긴 배수로 모양이면 측량사들이 배수로를 따라 길게 늘어섭니다. 배수로를 가로지르는 방향은 확실하지만 배수로 방향은 불확실하다는 뜻입니다. SVGD 측량사는 발밑의 기울기만 느끼기 때문에 배수로 안에서 양쪽 벽 사이를 오가며 헤맵니다. SVN 측량사는 땅이 얼마나 휘었는지도 느끼므로, 가로 방향으로는 조금, 배수로 방향으로는 크게 움직여서 더 빨리 자리를 잡습니다.

| | Stein ICP | SVN-ICP (이 논문) |
|---|---|---|
| Particle 갱신 | 1차 (SVGD) | 2차 (SVN), step size 1 |
| Pose 표현 | Euclidean. Translation과 rotation의 gradient와 kernel이 따로입니다 | Manifold 위의 6차원 right-hand perturbation. Gradient 하나, kernel 하나 |
| 사용하는 점 | 무작위 mini-batch, frame-to-frame | KNN sub-target, frame-to-map, 조기 종료 |
| 평가 | Point cloud 쌍 | 긴 실제 시퀀스의 odometry 전체, 그리고 IMU 융합 |

Particle이 퍼진 정도가 왜 의미를 가질까요? 방향을 하나씩 따로 생각해 보면 됩니다. 복도를 가로지르는 방향은 비용이 가파릅니다. 벗어난 particle은 강하게 되돌려지고, 반발력은 particle 사이를 조금 벌려 놓는 정도밖에 못 합니다. 복도 방향은 비용이 거의 평평합니다. Particle을 한데 모으는 힘이 거의 없으니 반발력이 particle을 넓게 퍼뜨립니다. 결국 particle 분포는 장면이 pose를 구속하는 방향으로는 얇고, 구속하지 못하는 방향으로는 길어집니다. "여기는 복도다"라고 따로 검출할 필요가 없습니다.

## 작동 방식

```flow
1. 예측 | IMU(LiDAR만 쓸 때는 등속 모델)가 prior pose와 그 covariance를 줍니다.
2. Particle 뿌리기 | 평균 0, 미리 정한 분산의 Gaussian에서 작은 6차원 pose perturbation K = 30개를 뽑습니다.
3. Target 줄이기 | Scan의 점마다 지도에서 가까운 점(KNN)만 scan당 한 번 골라 둡니다.
4. Particle별 ICP 항 | Particle마다 scan을 변환하고 대응점을 찾은 뒤 gradient `b`와 Hessian `H`를 계산합니다.
5. SVN 갱신 | Kernel로 particle들의 gradient를 섞고, 반발력을 더하고, Hessian으로 preconditioning한 뒤 움직입니다.
6. 조기 종료 | 평균 step이 임계값 아래로 내려가거나 100번 반복하면 멈춥니다.
7. 출력과 융합 | Particle 평균이 pose 보정량이고, particle covariance가 Kalman filter에 넣는 ICP 노이즈입니다.
```

이 논문에는 구조도가 없습니다. Algorithm 1이 곧 파이프라인이고, 아래 단계는 그 알고리즘을 한 줄씩 따라갑니다.

### 1단계: 예측

**입력**은 직전 state이고, **출력**은 새 scan을 찍은 시점의 prior pose Ť와 그 covariance Σ̌입니다.

논문은 두 가지 모드를 실험합니다. LiDAR만 쓰는 odometry(LO)에서는 등속 모델로 prior를 만듭니다. 직전 두 scan 사이에 움직인 만큼 계속 움직인다고 가정하는 것입니다. LiDAR-inertial odometry(LIO)에서는 IMU로 state를 전파하고, IMU mechanization은 LIO-EKF의 것을 그대로 씁니다.

Prior가 필요한 이유는 이렇습니다. ICP는 가까운 초기 pose에서 출발해야 수렴하고, 2단계의 particle도 이 prior 주변에 뿌립니다. Prior가 좋을수록 반복 횟수가 줄고, 결과에서 보듯 극단적으로 큰 불확실성 값도 줄어듭니다.

### 2단계: Particle 뿌리기

Particle 하나는 6차원 벡터입니다.

```
ξ = [x, y, z, θx, θy, θz]
```

Prior pose 위에 덧붙이는 작은 translation (x, y, z)와 작은 rotation(θx, θy, θz, axis-angle 형식)입니다. Particle k는 후보 pose Ť·exp(ξₖ)를 뜻합니다.

평균이 0이고 분산을 미리 정해 둔 Gaussian에서 particle K개를 뽑습니다(Algorithm 1의 1행). 논문은 모든 실험에서 K = 30을 쓰고, 초기 분산의 값은 밝히지 않습니다. Particle은 참 pose 보정량에 대한 "추측"들이고, 이후 모든 단계는 이 추측 30개를 움직이는 일입니다.

### 3단계: Target 줄이기

**입력**은 scan P와 지도 Q이고, **출력**은 scan의 점 pₙ마다 골라 둔 가까운 지도 점들의 작은 집합 Qₙ입니다.

연속한 scan 사이에서는 pose가 조금만 변하므로 지도의 대부분은 필요 없습니다. Scan의 점마다 K-nearest-neighbor (KNN) 검색을 한 번 해서 고른 지도 점들을 이후 모든 반복에서 target으로 씁니다(Algorithm 1의 2–4행). 반복 안에서는 각 particle이 Qₙ 안에서만 대응점을 찾습니다. Particle 30개가 최대 100번씩 지도 전체를 검색하는 것보다 훨씬 쌉니다.

Stein ICP의 무작위 mini-batch를 대신하는 장치입니다. 논문은 이 방식이 계산량을 크게 줄이면서 variational inference의 품질은 더 높인다고 설명합니다. 품질이 좋아지는 이유는 이렇게 볼 수 있습니다(우리 해석입니다). Mini-batch를 쓰면 반복마다 다른 무작위 부분집합을 보게 되어 gradient에 노이즈가 섞이지만, 여기서는 매 반복 같은 점들을 봅니다. 이웃을 몇 개 남기는지는 논문에 나와 있지 않습니다. 서론에는 voxel 기반 point sampling도 쓴다는 언급이 있지만 자세한 설명은 없습니다.

### 4단계: Particle별 ICP 항

이 단계는 일반적인 ICP 계산이고, 모든 particle에 대해 병렬로 한 번씩 수행합니다.

**Residual.** Rotation이 R이고 translation이 p인 particle 하나를 생각합니다. Scan의 점 n을 지도로 옮긴 뒤 대응점과 비교합니다.

```
eₙ = (R · pₙ + p) − qₙ
```

eₙ은 3차원 벡터로, 변환한 scan 점이 지도 점에서 아직 얼마나 떨어져 있는지를 나타냅니다. 비용은 residual 제곱의 합 L(ξ) = Σ ‖eₙ‖²입니다(논문의 Eq. 9).

**Perturbation.** Pose를 개선하려면, pose를 작은 Δξ만큼 건드렸을 때 L이 어떻게 변하는지 알아야 합니다. 논문은 이 Δξ를 오른쪽에 곱합니다.

```
T̂ = T̄ · exp(Δξ)
```

T̄는 particle의 현재 pose이고 T̂는 개선한 pose입니다. "오른쪽에 곱한다"는 것은 작은 변화를 지도 좌표계가 아니라 센서 자신의 좌표계에서 표현한다는 뜻입니다. 저자들은 이 방식이 더 흔한 left-hand 방식보다 translation과 rotation을 잘 분리하고, 초기 translation이 크거나 먼 점을 다룰 때 수치적으로 더 안정적이라고 말합니다. 직관적으로 보면 이렇습니다. Left-hand 방식에서는 아주 작은 rotation도 지도 원점을 중심으로 적용되므로, 원점에서 200 m 떨어진 로봇은 크게 휘둘립니다. Right-hand 방식에서는 센서 자신을 중심으로 회전합니다.

**Jacobian, gradient, Hessian.** 점마다 다음을 계산하고(Eq. 13)

```
Jₙ = ∂eₙ / ∂ξ        3×6 행렬
bₙ = −Jₙᵀ · eₙ        6차원 벡터
Hₙ = Jₙᵀ · Jₙ         6×6 행렬
```

모든 점에 대해 더합니다. b = Σ bₙ, H = Σ Hₙ (Eq. 12).

- **Jacobian** Jₙ은 pose를 여섯 방향으로 각각 조금 건드릴 때 점 n의 residual이 어떻게 움직이는지를 나타냅니다. Translation 부분은 rotation R 그대로입니다. Pose를 밀면 모든 점이 같은 만큼 밀리기 때문입니다. Rotation 부분은 점의 위치에 따라 달라집니다. 센서에서 먼 점은 작은 rotation에도 크게 움직이므로, 먼 점일수록 rotation을 강하게 구속합니다.
- **Gradient** b는 6차원 pose 좌표에서 비용을 가장 빨리 줄이는 방향입니다.
- **Hessian** H(Gauss–Newton 근사 JᵀJ)는 비용의 곡률입니다. 장면이 잘 구속하는 방향으로는 크고, 구속하지 못하는 방향으로는 0에 가깝습니다.

일반 ICP라면 여기서 H · Δξ = b를 풀고 끝납니다. 복도에서 H가 어떤 모양인지 작은 예로 봅시다.

이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. x 방향으로 뻗은 두 벽 위에 대응점이 1,000쌍 있다고 합시다. 가장 가까운 점끼리 짝지으면, scan을 매끈한 벽을 따라 밀어도 residual은 거의 변하지 않고, 옆으로 밀면 모든 residual이 민 만큼 변합니다. 이 두 방향만 보면 Hessian은 대략 다음과 같습니다.

```
H ≈ [ 2      0   ]     (복도 방향: 곡률이 거의 없음)
    [ 0    1000  ]     (복도를 가로지르는 방향: 곡률이 큼)
```

Hessian 기반 covariance는 H⁻¹로 만들기 때문에 x 방향 분산을 가로 방향보다 훨씬 크게 내놓기는 합니다. 약점은 이 계산을 pose 한 점에서만 하고, 대응이 모두 맞으며 비용이 완벽한 그릇 모양이라고 가정한다는 것입니다. SVN-ICP도 같은 H를 쓰지만, 각자 대응점을 다시 찾는 particle 30개의 step 크기를 정하는 데 씁니다.

### 5단계: SVN 갱신

Particle들이 서로 정보를 주고받는 단계입니다. Particle k에 대해 세 가지를 계산합니다.

**(a) Kernel: 누가 내 이웃인가**

```
k(ξₗ, ξₖ) = exp( −‖ξₗ − ξₖ‖² / h )
```

Bandwidth가 h인 RBF (radial basis function) kernel입니다. Particle l과 k가 겹치면 1이고 멀어질수록 0에 가까워집니다. (논문에 인쇄된 식에는 음수 부호가 빠져 있습니다. RBF kernel에는 음수 부호가 있어야 하므로 오타로 봅니다. h의 값은 나와 있지 않습니다.)

이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. h = 0.01일 때 0.05만큼 떨어진 두 particle은 k = exp(−0.0025 / 0.01) ≈ 0.78로 가까운 이웃입니다. 0.2만큼 떨어진 두 particle은 exp(−4) ≈ 0.02로 사실상 남입니다.

**(b) SVGD 방향: 인력 + 반발력** (Eq. 17)

```
φ(ξₖ) = (1/K) · Σₗ [ k(ξₗ, ξₖ) · b  +  ∇k(ξₗ, ξₖ) ]
```

합은 모든 particle l에 대해 계산합니다.

- 첫째 항은 **인력**입니다. ICP gradient b에 kernel 가중치를 곱한 것입니다. 각 particle은 자기 gradient만 따르는 것이 아니라 이웃들의 gradient를 kernel로 가중 평균한 방향을 따르므로, 개별 정합에서 생기는 노이즈가 완화됩니다. (논문에는 gradient가 b(ξₖ)로 인쇄되어 있습니다. 표준 SVGD 식과 논문의 Eq. 7에서는 이웃 ξₗ에서 계산한 gradient를 씁니다. 공개된 코드가 어느 쪽으로 구현되어 있는지는 확인하지 않았습니다.)
- 둘째 항은 **반발력**으로, kernel을 이웃의 위치로 미분한 값입니다. RBF kernel에서는 (2/h) · (ξₖ − ξₗ) · k(ξₗ, ξₖ)가 되고, particle l에서 particle k를 향하는 벡터입니다. 즉 모든 이웃이 particle k를 자기에게서 멀어지는 방향으로 밉니다. 가까울수록 세게 밀고 멀면 거의 밀지 않습니다.

반발력이 없으면 모든 particle이 같은 최솟값으로 모여 퍼진 정도가 0이 됩니다. 일반 ICP를 30번 복사한 것과 같습니다. 반발력이 있으면 particle은 인력과 반발력이 균형을 이루는 자리에 멈추고, 그 자리는 방향마다 비용이 얼마나 가파른지에 따라 달라집니다. 이론적으로는(논문의 Eq. 2–7) 이 갱신이 particle 분포와 참 posterior 사이의 KL divergence를 가장 빨리 줄이는 방향입니다.

**(c) SVN Hessian과 Newton step** (Eq. 16, 18)

```
H̃(ξₖ) = (1/K) · Σₗ [ H · k(ξₗ, ξₖ)²  +  ∇k · ∇kᵀ ]

ξₖ ← ξₖ + H̃⁻¹ · φ(ξₖ)
```

H̃는 ICP Hessian을 kernel로 가중 평균한 값에, 반발력에서 나오는 곡률 항을 더한 것입니다(∇k·∇kᵀ는 kernel gradient로 만든 6×6 행렬입니다). Particle은 step size 1로 H̃⁻¹·φ만큼 움직입니다. SVGD라면 사람이 고른 작은 step size ϵ으로 ϵ·φ만큼 움직입니다.

Hessian이 왜 도움이 되는지 작은 예로 봅시다. 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 비용이 ½·(1·x² + 100·y²)라고 합시다. x 방향(복도)으로는 평평하고 y 방향으로는 가파릅니다. Particle이 (x, y) = (1.0, 0.1)에 있습니다. 내리막 방향은 (−1, −10)입니다.

- **Gradient step, step size 0.02.** y는 −0.2만큼 움직여 −0.1에 떨어집니다. 골짜기 맞은편 벽으로 건너뛴 것입니다. x는 −0.02밖에 움직이지 않아 0.98입니다. 다음 step에서는 다시 반대로 건너뜁니다. 이것이 지그재그이고, 50번을 움직여도 x는 아직 0.36입니다. Step size를 줄이면 튀는 것은 멈추지만 x는 더 느려집니다.
- **Newton step.** 성분마다 곡률로 나눕니다. (−1/1, −10/100) = (−1.0, −0.1). Particle은 한 번에 (0, 0)에 도착합니다.

실제 ICP는 완벽한 2차 함수가 아닙니다. Particle이 움직이면 대응점이 바뀌기 때문입니다. 그래서 SVN도 한 번이 아니라 수십 번 반복해야 합니다. 그래도 원리는 같습니다. Step이 복도 방향으로는 길고 가로 방향으로는 짧게 저절로 정해지고, 조정할 step size가 없습니다. 논문은 비교 대상인 SVGD를 Adam optimizer로 풀었다는 점도 밝힙니다. Adam이 이미 step size를 조절해 주므로 구조가 좋은 장면에서는 SVGD도 꽤 잘 동작합니다.

대응점 찾기, Jacobian, kernel 합, 6×6 선형계 풀이는 모두 GPU에서 particle과 점에 대해 병렬로 수행합니다.

### 6단계: 조기 종료

매 반복이 끝나면 particle들의 step 크기를 평균합니다.

```
(1/K) · Σₖ ‖Δξₖ‖  <  ϵ     →  종료
```

Particle이 사실상 멈췄다면 더 반복해 봐야 시간 낭비입니다. 조건을 만족하지 못하면 100번 반복한 뒤 끝납니다. ϵ의 값은 본문에 나와 있지 않습니다. Figure 3(e)("예시로 따라가기"에 있습니다)에서 검은 임계값 선은 0.0005 눈금 근처에 있습니다(그래프에서 읽은 값입니다).

조기 종료는 실제로 자리를 잡는 방법에만 도움이 됩니다. Long Corridor에서 particle 30개 기준으로 SVN은 평균 65번 반복하고 멈추지만, SVGD는 허용된 100번 중 99번을 씁니다. 논문 표현으로는 조기 종료 조건을 "자주 만족하지 못합니다".

### 7단계: 출력과 융합

**Particle에서 pose와 covariance로** (Algorithm 1의 23–24행)

```
ξ̄     = (1/K) · Σₖ ξₖ                          평균 perturbation
Σ̄icp  = (1/K) · Σₖ (ξₖ − ξ̄)(ξₖ − ξ̄)ᵀ          표본 covariance, 6×6
T̂     = Ť · exp(ξ̄)                             최종 pose
```

이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. Particle 다섯 개가 복도 방향으로 −0.3, −0.1, 0, 0.1, 0.3 m, 가로 방향으로 −0.02, −0.01, 0, 0.01, 0.02 m에서 멈췄다고 합시다. 평균은 둘 다 0입니다. 복도 방향 분산은 (0.09 + 0.01 + 0 + 0.01 + 0.09) / 5 = 0.04 m²이므로 σ = 0.20 m입니다. 가로 방향 분산은 0.0002 m²이므로 σ ≈ 0.014 m입니다. 이 covariance는 "복도 방향으로는 20 cm, 가로 방향으로는 1.4 cm만큼 의심스럽다"고 말하고, filter에 필요한 정보가 바로 이것입니다.

그다음 prior pose의 adjoint로 covariance를 센서 좌표계에서 global 좌표계로 옮깁니다(Ad는 작은 운동을 한 좌표계에서 다른 좌표계로 바꿔 주는 6×6 행렬입니다). LiDAR만 쓰는 모드에서 posterior covariance는 Σ̂ = Σ̌ + Ad·Σ̄icp·Adᵀ입니다. Prior의 불확실성에 좌표계를 바꾼 ICP 불확실성을 더한 값입니다.

**바깥을 감싸는 Kalman filter.** 저자들은 이 covariance가 쓸모 있다는 것을 보이려고 일부러 단순한 LiDAR-inertial odometry를 만듭니다. State는 pose, 속도, 가속도계 bias, 자이로 bias이고 IMU 중심에서 정의합니다. Filter는 15차원 error state(위치, 속도, 자세, 두 bias가 각각 3차원)를 다룹니다. Scan 사이에는 IMU가 state와 covariance Σ̌를 전파합니다. 그다음 ICP가 보정량 ξ̄와 그 covariance를 주면 다음과 같이 갱신합니다(Eq. 21).

```
Kg = Σ̌ · Cᵀ · ( C · Σ̌ · Cᵀ + Σ̄icp )⁻¹
Δx = Kg · ξ̄
```

- C는 0과 1로 이루어진 6×15 행렬로, 15개 error state 가운데 위치와 자세만 골라냅니다. ICP가 측정하는 것이 그 둘이기 때문입니다.
- 따라서 C·Σ̌·Cᵀ는 filter 자신이 pose에 대해 가진 불확실성이고, 줄여서 P라고 부르겠습니다.
- **Kalman gain** Kg는 대략 P / (P + Σ̄icp)입니다. ICP 보정량 가운데 받아들이는 비율입니다.
- Δx는 속도와 bias를 포함한 15개 state 전체에 적용하는 보정량입니다.

식의 뜻은 간단합니다. 어떤 방향으로 Σ̄icp가 커지면 그 방향의 gain이 작아지고 IMU 예측이 우세해집니다. 여기서 ξ̄가 무엇인지도 눈여겨볼 만합니다. SVN-ICP는 IMU 예측에서 출발했으므로, 평균 perturbation이 곧 "측정 − 예측", 즉 Kalman filter에서 innovation이라고 부르는 값입니다.

이런 구조를 **loosely coupled** 융합이라고 합니다. Filter가 ICP가 계산을 마친 pose를 받아 융합하는 방식이고, FAST-LIO2 같은 tightly coupled 시스템은 점 하나하나의 residual을 filter에 넣습니다. 비교 대상인 "KF-fix"는 같은 filter에 ICP 노이즈를 상수로 준 것입니다. 분산이 위치 1e-4, rotation 1e-5이고, 논문은 흔히 쓰는 값이라고 설명합니다.

**설정 한눈에 보기.**

| 항목 | 값 |
|---|---|
| Particle 수 K | 모든 실험에서 30 (온라인으로는 5–10개를 권장) |
| 최대 반복 횟수 | 100 |
| SVN step size | 1 |
| Kernel | Bandwidth가 h인 RBF (값은 나와 있지 않음) |
| 초기 particle 분산, 종료 임계값 ϵ, KNN 이웃 수 | 나와 있지 않음 |
| 고정 노이즈 baseline | 분산 1e-4(위치), 1e-5(rotation) |
| 하드웨어 | Intel i7-8086K, RAM 32 GB, NVIDIA GTX 1080 Ti |
| 소프트웨어 | C++, ROS2, GPU 연산은 LibTorch |

## 예시로 따라가기

**1부. Covariance가 왜 중요한가.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 1차원에서 Kalman gain은 K = P / (P + R)입니다. P는 IMU 예측의 분산이고 R은 ICP 측정의 분산입니다.

| 상황 | P (m²) | Filter가 믿는 R (m²) | Gain K | 결과 |
|---|---|---|---|---|
| 모서리가 있는 방, R이 맞음 | 0.04 | 0.01 | 0.80 | ICP를 따라갑니다. 올바른 동작입니다. |
| 복도 방향, R은 여전히 고정 | 0.04 | 0.01 | 0.80 | 미끄러지는 ICP를 따라갑니다. 잘못된 동작입니다. |
| 복도 방향, R을 추정 | 0.04 | 1.0 | 0.04 | IMU를 따라갑니다. 올바른 동작입니다. |

세 행 모두 filter는 같고 R만 다릅니다. SVN-ICP가 할 일은 셋째 행의 R을 필요한 순간에 내놓는 것입니다. 논문이 실제로 쓴 위치의 고정값 R = 1e-4 m²를 이 예에 넣으면 gain은 0.04 / 0.0401 ≈ 0.998입니다. 장면이 어떻든 filter가 ICP를 거의 그대로 따라간다는 뜻입니다.

**2부. 논문의 Long Corridor.** RC카가 이어진 복도를 280.1 s 동안 달리고 같은 길로 돌아옵니다(지도는 "문제"에 있는 Figure 1(a)입니다). 아래 세 패널은 시간축이 같고(0–280 s), 눈금은 마지막 패널 아래에 있습니다. 2부의 값은 모두 그래프에서 눈으로 읽은 것입니다.

![Figure 1의 패널 (b). Translation. 음영은 x(초록), y(주황), z(보라)의 추정 3σ이고 점은 실제 오차입니다. 초록색 x 범위가 눈에 띄게 가장 넓습니다. 회색 막대는 모퉁이를 지나는 두 구간입니다. (논문 그림)](fig6.jpg)

패널 (b)의 초록 범위를 봅니다. 직선 구간에서 대략 ±0.3–0.6 m까지 커지는데, 보라색 z 범위는 ±0.1–0.25 m 근처에 머물고 주황색 y 범위는 대부분 다른 범위에 가려 보이지 않습니다. 이것이 복도입니다. 진행 방향 위치는 약하게 구속되고 나머지는 그렇지 않습니다. 점(실제 오차)은 범위 안에 머물고, 논문도 이를 명시합니다.

![Figure 1의 패널 (c). Rotation. 구성은 같습니다. Roll(초록), pitch(주황), yaw(보라)의 3σ 범위와 오차 점입니다. Yaw 범위는 회색 막대에서 부풀고, roll 범위는 주행 대부분에서 넓습니다. (논문 그림)](fig7.jpg)

패널 (c)에서 보라색 yaw 범위는 직선 복도에서 좁습니다. 길고 평행한 두 벽이 heading을 잡아 주기 때문입니다. 차가 두 복도 사이의 모퉁이를 도는 회색 막대 근처에서는 넓어집니다. 초록색 roll 범위는 주행 대부분에서 넓습니다(그래프 경계인 ±0.05 rad에 닿습니다). 논문은 이 점을 따로 언급하지 않습니다.

![Figure 1의 패널 (d). 위의 covariance로 계산한 Kalman gain을 부드럽게 한 곡선입니다. 초록은 x의 gain, 보라는 yaw의 gain입니다. 값이 높으면 filter가 ICP를, 낮으면 IMU를 따릅니다. 회색 막대 옆에서 보라색 곡선이 두 번 깊이 내려가는 곳을 보면 됩니다. (논문 그림)](fig8.jpg)

| 위치 | Particle이 알려 주는 것 | Filter의 반응 |
|---|---|---|
| 직선 복도 안 | x의 3σ가 대략 ±0.5 m까지 커지고 y와 z는 좁게 유지됩니다 | x gain이 0.5–0.6 근처에 머뭅니다. 전진 방향 추정의 상당 부분을 IMU가 맡습니다 |
| 두 복도가 만나는 모퉁이 (약 93–105 s, 돌아올 때 약 175–188 s) | yaw 범위가 넓어집니다 | yaw gain이 약 0.8에서 약 0.2로 떨어집니다 |
| 주행의 시작과 끝 | 범위가 좁아집니다 | 두 gain 모두 가장 높습니다 (yaw는 0.9 이상) |

불확실성 곡선은 시간축에서 좌우 대칭이기도 합니다(패널 (b)의 "symmetric distribution shape" 표시). 우리 해석으로는, 차가 같은 장소를 반대 순서로 지나가므로 불확실성이 장소를 따라 정해진다는 뜻이고, 실제 기하 구조에서 생긴 효과라면 그렇게 나와야 합니다. 이 범위가 optimizer가 만든 허상이라면 돌아오는 길에 같은 모양이 반복될 이유가 없습니다.

**3부. Scan 하나를 확대해서 보기.** 이제 같은 주행의 scan 하나, 1136번 frame에서 particle이 어떻게 움직이는지 봅니다.

![Figure 3 (a–d). 복도 scan 하나에서 반복 1, 25, 75, 100번째의 particle. 가로축은 Δx(복도 방향, 0.1–1 m), 세로축은 Δy(±0.06 m를 조금 넘는 범위)입니다. 초록은 SVN particle, 보라는 SVGD particle, 빨간 별은 ground truth, 십자는 두 방법의 추정값(particle 평균)입니다. (논문 그림)](fig2.jpg)

- **반복 1 (패널 a).** 두 particle 집합 모두 흩어져 있습니다. 축 범위를 보면 particle이 Δx로는 수십 cm에 걸쳐 퍼져 있지만 Δy로는 몇 cm뿐입니다. 이렇게 길게 늘어난 모양이 바로 복도를 나타냅니다. 두 축의 배율이 크게 달라서 그림에서는 둥글게 보이지만, 실제로는 폭보다 길이가 몇 배 긴 분포입니다.
- **반복 25 (패널 b).** SVN 추정값(초록 십자)은 빨간 별 바로 옆에 있습니다. SVGD 추정값(보라 십자)은 Δx로 아직 0.1 m쯤 떨어져 있습니다(그래프에서 읽은 값입니다). 논문은 SVN이 "처음 30번 반복 안에 빠르게" 수렴한다고 설명합니다.
- **반복 59.** SVN particle이 모두 자리를 잡습니다(그림의 표시와 본문 기준이고, 캡션에는 "75번째 무렵"이라고 적혀 있습니다).
- **반복 75와 100 (패널 c, d).** 초록 particle은 더 변하지 않습니다. SVGD particle은 최대 반복 횟수인 100번째에도 계속 움직입니다. 다만 그 평균은 이제 별 근처에 와 있습니다.

여기서 **일어나지 않은 일**에 주목해야 합니다. 초록 particle은 별 위로 모여들지 않았습니다. Δx로 대략 0.2–0.9 m에 걸쳐 퍼진 채로 남아 있습니다. 이렇게 남은 퍼짐이 바로 이 방법이 내놓으려는 답입니다.

![Figure 3 (e). 반복에 따른 각 particle의 step 크기. 초록(SVN)은 검은 조기 종료 임계값까지 빠르게 내려갑니다. 보라(SVGD)는 천천히 줄어들고, 빨간 상자는 40–100번째 반복에서 나타나는 지그재그 step을 표시합니다. (논문 그림)](fig4.jpg)

Figure 3(e)는 같은 이야기를 particle마다 곡선 하나로 그린 것입니다. 초록 곡선 다발은 30–60번째 반복쯤이면 검은 임계값 선에 붙습니다. 보라 곡선 다발은 100번째에도 선 위에 떠 있고, 빨간 상자 안에서는 보라 곡선 하나하나가 오르내립니다. 5단계의 숫자 예처럼 particle이 골짜기를 가로질러 튀면서 step 크기가 진동하는 것입니다.

Particle 30개 기준으로 시퀀스 전체를 평균하면 SVN은 scan당 65번 반복에 0.469 s가 걸리고, SVGD는 99번 반복에 0.611 s가 걸립니다.

## 결과

**실험 구성.** 공개 데이터셋 두 개를 씁니다. SubT-MRS는 11개 시퀀스이고(지상 로봇 5개, 시뮬레이션 드론 비행 3개, 핸드헬드 1개, RC카 1개, 보행 로봇 1개) 대부분 실내가 섞인 환경입니다. GEODE는 6개 시퀀스입니다(비포장 도로, 울퉁불퉁한 터널, 수로를 다니는 요트, 계단, 다리). Metric은 evo 패키지로 계산합니다.

- **APE** (absolute pose error): 추정한 trajectory가 ground truth에서 벗어난 거리(m). 낮을수록 좋습니다.
- **RPE** (relative pose error): 짧은 구간에서의 움직임 오차, 즉 구간별 drift. 낮을수록 좋습니다.
- **Runtime**: LiDAR scan 하나를 처리하는 평균 시간.

비교 방법은 세 부류입니다. "System"은 여러 방법을 엮은 파이프라인이고, 대회를 위해 loop closure까지 넣어 튜닝한 경우가 많습니다. System과 LIO-EKF의 숫자는 SubT-MRS benchmark 논문에서 가져온 값입니다. "Odom"은 LiDAR만 쓰거나 LiDAR-inertial인 순수 odometry입니다. 저자들의 방법은 네 가지입니다. **SVGD-ICP**(Stein ICP를 보강한 버전으로, SVN-ICP 파이프라인에서 갱신만 SVGD로 바꾼 것), **SVN-ICP**(LiDAR만 사용), **SVN-ICP+KF-fix**(고정 ICP 노이즈를 쓴 Kalman filter), **SVN-ICP+KF**(추정 노이즈를 쓴 Kalman filter)입니다. 줄표(–)는 여러 번 돌려도 실패했거나 APE가 100 m를 넘은 경우입니다.

**SubT-MRS, 평균과 실행 시간**

| 방법 | 평균 APE / RPE (m) | Scan당 시간 (s) |
|---|---|---|
| Liu et al. (system) | 0.588 / 0.091 | 51.31 |
| Weitong et al. (system) | 0.663 / 0.097 | 0.125 |
| Kim et al. (system) | 3.825 / 0.219 | 0.268 |
| LIO-EKF | 4.312 / 0.186 | 0.006 |
| KISS-ICP (LiDAR만 사용) | – | 0.005 |
| GenZ-ICP (LiDAR만 사용) | – | 0.042 |
| Stein ICP 원본 | – | 0.935 |
| SVGD-ICP | – | 0.669 |
| SVN-ICP | – | 0.483 |
| SVN-ICP+KF-fix | 2.995 / 0.055 | 0.568 |
| **SVN-ICP+KF** | **1.369 / 0.046** | 0.515 |

평균은 11개 시퀀스를 모두 완주한 방법에만 적혀 있습니다. 우리가 확인해 보니 가져온 행들의 평균값은 표에 실린 11개 열의 평균과 일치하지 않습니다(예를 들어 LIO-EKF는 열 평균이 4.58 m인데 표에는 4.312 m로 적혀 있습니다). Benchmark가 다른 시퀀스 구성으로 평균을 냈기 때문으로 보이므로 대략적인 비교로만 보는 것이 좋습니다. KF 두 행은 열 평균과 일치합니다.

**LiDAR만 쓰는 odometry, 시퀀스별 APE (m)**

| 시퀀스 | KISS-ICP / GenZ-ICP | SVGD-ICP / SVN-ICP |
|---|---|---|
| Urban (지상 로봇) | 13.16 / 0.600 | 0.562 / 0.551 |
| Tunnel | 7.739 / 0.101 | 0.077 / 0.110 |
| Cave | 26.90 / 0.564 | 0.764 / 0.562 |
| Nuclear1 | 0.143 / 0.555 | 0.141 / 0.131 |
| Nuclear2 | 31.13 / – | – / – |
| Factory (드론, 시뮬레이션) | – / – | – / – |
| Ocean (드론, 시뮬레이션) | – / – | 22.57 / 21.97 |
| Sewerage (드론, 시뮬레이션) | – / – | 20.88 / 20.42 |
| Laurel Caverns (핸드헬드) | 31.57 / 0.399 | 16.79 / 8.911 |
| Long Corridor (RC카) | 6.204 / 1.746 | 1.334 / 1.321 |
| Multi Floor (보행 로봇) | 15.41 / 20.49 | 14.89 / 11.15 |

Stein ICP 원본은 Urban만 완주하고 APE는 23.26 m입니다.

**IMU를 함께 쓸 때, 시퀀스별 APE (m)**

| 시퀀스 | LIO-EKF | KF-fix → KF (이 논문) | 가장 좋은 "system" |
|---|---|---|---|
| Urban | 1.060 | 2.365 → 0.478 | 0.260 |
| Tunnel | 0.220 | 0.081 → 0.085 | 0.092 |
| Cave | 0.750 | 5.260 → 0.532 | 0.617 |
| Nuclear1 | 0.470 | 0.058 → 0.059 | 0.120 |
| Nuclear2 | 0.620 | 0.464 → 0.441 | 0.222 |
| Factory (드론) | 4.920 | 4.570 → 4.836 | 0.889 |
| Ocean (드론) | 0.280 | 1.173 → 0.047 | 0.757 |
| Sewerage (드론) | 24.46 | 11.51 → 2.933 | 0.978 |
| Laurel Caverns (핸드헬드) | 9.140 | 5.197 → 4.089 | 0.279 |
| Long Corridor (RC카) | 2.990 | 1.567 → 0.650 | 1.254 |
| Multi Floor (보행 로봇) | 5.500 | 0.692 → 0.911 | 0.401 |

"가장 좋은 system"은 그 시퀀스에서 system 네 행 가운데 APE가 가장 낮은 값입니다(논문의 표에서 우리가 골랐습니다).

**GEODE, APE (m)**

| 방법 | Offroad1 | Uneven Tunnel5 | Waterway Short |
|---|---|---|---|
| LIO-SAM (system) | 0.23 | 0.16 | – |
| LVI-SAM (system) | – | 0.30 | – |
| R3LIVE (system) | – | 11.44 | 4.80 |
| RELEAD (system) | 0.22 | 0.17 | 8.5 |
| FAST-LIO2 | 0.18 | 0.19 | 10.27 |
| DLIO | 0.23 | 0.13 | 2.59 |
| GenZ-ICP | – | 0.11 | – |
| SVGD-ICP | 7.06 | 0.14 | 1.80 |
| SVN-ICP | 0.25 | 0.15 | 2.97 |
| SVN-ICP+KF-fix | 0.13 | 0.22 | 1.82 |
| **SVN-ICP+KF** | 0.12 | 0.21 | 1.28 |

| 방법 | Waterway Long | Stair | Bridge1 |
|---|---|---|---|
| LIO-SAM (system) | – | 6.30 | – |
| LVI-SAM (system) | – | – | – |
| R3LIVE (system) | – | 4.54 | – |
| RELEAD (system) | 67.40 | 0.57 | – |
| FAST-LIO2 | 70.26 | 4.69 | – |
| DLIO | 68.04 | 4.89 | – |
| GenZ-ICP | – | – | – |
| SVGD-ICP | 39.28 | 10.1 | – |
| SVN-ICP | 29.86 | 7.90 | 92.23 |
| SVN-ICP+KF-fix | 36.80 | 2.89 | 45.08 |
| **SVN-ICP+KF** | 15.58 | 2.80 | 44.27 |

**Covariance는 믿을 만한가?** 저자들은 Long Corridor에서 COV-3D 논문의 방식대로 Monte Carlo ICP 표본 1,000개로 참값에 가까운 기준 분포를 만듭니다. 각 방법의 covariance를 이 기준과 두 가지 척도로 비교합니다.

- **NNE** (normalized norm error): 실제 오차를 예측한 불확실성으로 나눈 값입니다. 1 근처면 일관됩니다. 1보다 훨씬 크면 과신한다는 뜻입니다. 오차가 covariance가 말하는 것보다 훨씬 크다는 것입니다. 1보다 작으면 조금 보수적입니다.
- **KL divergence**: 추정한 분포와 Monte Carlo 분포 사이의 거리입니다. 0이면 같은 분포이고 낮을수록 좋습니다.

표의 값은 translation / rotation 순서입니다.

| Covariance 출처 | NNE | KL |
|---|---|---|
| Censi (Hessian) | 126.5 / 565.4 | 1.2e5 / 5.8e5 |
| COV-3D (닫힌 형태) | 1.486 / 2.292 | 62.21 / 6.3e3 |
| SVGD-ICP | 1.288 / 1.284 | 2.067 / 272.9 |
| SVN-ICP | 1.281 / 1.855 | 1.996 / 93.36 |
| Filter, 고정 노이즈 | 27.56 / 19.02 | 1.2e3 / 1.1e3 |
| Filter, 추정 노이즈 | 1.196 / 1.559 | 2.181 / 25.37 |

논문에는 불안정한 Monte Carlo 추정값을 90번째 백분위수에서 잘라 낸 버전도 함께 실려 있습니다.

| Covariance 출처 | NNE (잘라 낸 뒤) | KL (잘라 낸 뒤) |
|---|---|---|
| Censi (Hessian) | 101.2 / 336.6 | 1.0e5 / 2.8e5 |
| COV-3D (닫힌 형태) | 1.088 / 1.644 | 12.68 / 385.8 |
| SVGD-ICP | 0.997 / 0.637 | 1.580 / 79.10 |
| SVN-ICP | 0.995 / 0.852 | 1.532 / 41.72 |
| Filter, 고정 노이즈 | 15.90 / 9.004 | 590.7 / 465.0 |
| Filter, 추정 노이즈 | 0.939 / 0.675 | 1.713 / 10.06 |

**Particle은 몇 개가 필요한가?** Long Corridor에서 LiDAR만 쓴 결과이고, KL과 NNE는 잘라 낸 뒤의 값이며 translation, rotation 순서입니다. 실행 시간은 전처리와 후처리를 뺀 Algorithm 1만 잰 것입니다. K = 1은 밀어낼 이웃이 없는 particle 하나이므로 covariance가 없습니다.

| K | SVGD-ICP: APE m / 시간 s / 반복 횟수 | SVN-ICP: APE m / 시간 s / 반복 횟수 |
|---|---|---|
| 1 | 1.165 / 0.486 / 96 | 1.205 / 0.251 / 33 |
| 5 | 1.267 / 0.500 / 98 | 1.256 / 0.337 / 56 |
| 10 | 1.484 / 0.667 / 99 | 1.270 / 0.369 / 65 |
| 30 | 1.324 / 0.611 / 99 | 1.321 / 0.469 / 65 |
| 50 | 1.378 / 0.771 / 99 | 1.268 / 0.519 / 64 |
| 100 | 1.349 / 1.209 / 96 | 1.383 / 0.691 / 62 |

| K | SVGD-ICP: KL / NNE | SVN-ICP: KL / NNE |
|---|---|---|
| 5 | 5.00, 928.5 / 1.30, 1.46 | 3.94, 1073 / 1.37, 1.76 |
| 10 | 1.59, 209 / 1.19, 1.03 | 1.58, 207 / 1.21, 1.22 |
| 30 | 1.58, 79.1 / 0.99, 0.64 | 1.53, 41.7 / 0.99, 0.85 |
| 50 | 1.62, 48.3 / 0.93, 0.58 | 1.58, 48.3 / 0.97, 0.77 |
| 100 | 1.66, 7.28 / 0.88, 0.53 | 1.60, 13.7 / 0.88, 0.70 |

![Figure 2. Long Corridor 주행 전체에서 추정한 x 방향 1σ의 분포를 particle 수 K = 5–100에 대해 그린 것입니다. 바이올린마다 왼쪽(초록) 절반이 SVN, 오른쪽(보라) 절반이 SVGD이고, 점선은 중앙값, 점은 극단값입니다. 마지막은 filter 안에서 쓴 SVN-ICP입니다. 볼록한 부분이 두 개라는 점, 위쪽으로 긴 꼬리가 있다는 점, K가 바뀌어도 모양이 거의 그대로라는 점을 보면 됩니다. (논문 그림)](fig3.jpg)

숫자를 읽는 법은 다음과 같습니다.

- **노이즈를 추정해서 쓰면 평균 오차가 대략 절반이 됩니다**(2.995 → 1.369 m). 개선은 LiDAR가 나빠지는 시퀀스에 몰려 있습니다. Ocean(1.173 → 0.047 m), Sewerage(11.51 → 2.933 m), Cave(5.260 → 0.532 m), Urban(2.365 → 0.478 m), Long Corridor(1.567 → 0.650 m)입니다.
- **모든 시퀀스에서 나아지는 것은 아닙니다.** Factory와 Multi Floor에서는 고정 노이즈가 조금 더 좋고, Tunnel과 Nuclear1에서는 사실상 차이가 없습니다. LiDAR가 멀쩡한 곳에서는 작은 고정 covariance가 이미 대체로 맞기 때문입니다.
- **단순한 filter도 covariance만 정직하면 꽤 멀리 갑니다.** Loop closure 없이도 11개 시퀀스 중 5개(Tunnel, Cave, Nuclear1, Ocean, Long Corridor)에서 가장 좋은 대회용 system보다 낫습니다. Factory, Sewerage, Laurel Caverns에서는 확실히 뒤집니다.
- **LiDAR만 쓰는 방법은 이 benchmark에서 버티지 못합니다.** KISS-ICP와 GenZ-ICP는 드론 시퀀스 세 개에서 모두 실패하고, Stein ICP 원본은 Urban만 완주하며, LiDAR만 쓰는 SVN-ICP는 Nuclear2와 Factory에서 실패합니다. 논문의 설명은 이렇습니다. 부드럽게 움직이는 지상 차량에서는 LiDAR만으로도 되지만, 드론이나 핸드헬드처럼 거칠게 움직이면 IMU가 필요합니다. Filter를 붙인 SVN-ICP는 11개를 모두 완주합니다.
- **Odometry로서 SVGD와 SVN은 비슷합니다.** 구조가 좋은 장면에서는 거의 같습니다(Tunnel은 0.077 m 대 0.110 m로 오히려 SVGD가 낫습니다). "Mixed degradation" 그룹에서는 SVN이 확실히 낫습니다. Laurel Caverns가 16.79 m 대 8.911 m, Multi Floor가 14.89 m 대 11.15 m입니다.
- **GEODE는 더 쉬워서 개선 폭이 작습니다.** 예외는 Waterway Long으로 36.80 → 15.58 m이고, 여기서 FAST-LIO2, DLIO, RELEAD는 67–70 m입니다. Stair(RELEAD 0.57 m)와 Uneven Tunnel5(GenZ-ICP 0.11 m, 이 논문 0.21 m)에서는 baseline이 더 좋습니다. 저자들은 울퉁불퉁한 터널 바닥 때문에 IMU 노이즈가 커진 탓으로 추정합니다. 특징이 없고 구조가 반복되는 데다 고속으로 달리는 Bridge1에서는 44.27 m로 정확도가 나쁘지만, baseline은 모두 발산합니다.
- **고전적인 Hessian covariance는 100배 넘게 과신합니다**(NNE 126.5). 고정 노이즈를 쓴 filter도 과신합니다(27.56). Particle 방법은 1 근처입니다. SVGD와 SVN 사이의 우열은 항목마다 다릅니다. K = 30에서 KL은 SVN이 낮습니다. Rotation NNE는 잘라 내기 전에는 SVGD가, 잘라 낸 뒤에는 SVN이 1에 더 가깝습니다. 비교 조건도 같지 않습니다. Censi, COV-3D, Monte Carlo 기준은 ground truth pose에서 출발하고, particle 방법은 부정확한 예측에서 출발합니다.
- **Particle을 늘리면 분포는 좋아지지만 pose는 그대로입니다.** K가 커질수록 KL이 줄어듭니다(SVN의 rotation KL은 K = 5에서 1073, K = 30에서 41.7, K = 100에서 13.7). 하지만 APE는 좋아지지 않고 모든 K에서 1.2–1.4 m 사이입니다.
- **융합에는 particle이 적어도 충분합니다.** Figure 2의 분포 모양은 K에 따라 거의 변하지 않습니다. 볼록한 부분 두 개와 긴 꼬리가 그대로입니다. Particle을 5개나 10개로 줄이면 SVN의 scan당 시간이 0.469 s에서 0.337 s나 0.369 s로 줄어들기 때문에, 저자들은 온라인으로 쓸 때 5–10개를 권합니다. Figure 2에서는 SVGD의 극단값이 SVN보다 크다는 것도 보입니다(모든 바이올린에서 보라 점이 초록 점보다 높이 올라갑니다). Filter 안에서 쓴 버전(마지막 바이올린)은 꼬리가 가장 짧고, 논문은 IMU가 주는 정확한 초기값 덕분이라고 설명합니다.

## 한계

- **10 Hz LiDAR 기준으로 실시간이 아닙니다.** 데스크톱 GPU(GTX 1080 Ti)에서 scan당 약 0.5 s가 걸리고, KISS-ICP는 0.005 s입니다. Particle 하나만 써도 0.251 s이므로 particle 수만이 비용의 원인은 아닙니다.
- **Loosely coupled이고 구조가 단순합니다.** Kalman filter가 기본적이고 지도 관리가 단순하다는 점은 저자들도 인정합니다. 구조가 없는 환경에서 거칠게 움직이거나(Laurel Caverns), LiDAR가 나빠지는 환경에 움직이는 물체가 있으면(Urban Tunnel) 지도가 망가집니다. 이때 covariance는 커지지만 그것만으로는 추정을 살릴 수 없습니다. 저자들은 이런 경우 속도 같은 추가 관측과 더 정교한 지도 관리가 꼭 필요하다고 말합니다.
- **Point-to-point ICP만 다루고, filter에는 Gaussian 요약만 전달합니다.** Point-to-plane이나 GICP 버전은 실험하지 않았습니다. Particle 집합은 여러 봉우리와 긴 꼬리를 표현할 수 있지만 filter가 받는 것은 평균과 covariance뿐입니다.
- **"튜닝이 필요 없다"는 말은 상대적입니다.** Kernel bandwidth, 초기 particle 분산, 종료 임계값, IMU 노이즈는 여전히 사람이 정하고, 앞의 세 값은 논문에 나와 있지도 않습니다. 논문도 현실적인 IMU 노이즈 설정이 "매우 중요하다"고 적고, kernel parameterization을 진행 중인 과제로 꼽습니다.
- **퍼짐의 절대 크기가 무엇으로 정해지는지 다루지 않습니다.** 인쇄된 식을 보면 인력 항은 센서 노이즈 항 없이 ICP gradient를 그대로 씁니다. 그러면 반발력과의 균형, 즉 covariance의 크기는 bandwidth와 대응점 개수에 따라 달라집니다(우리 해석입니다).
- **불확실성 검증은 시퀀스 하나에서만 했습니다.** Long Corridor뿐이고, 기준으로 삼은 Monte Carlo 분포도 저자들 표현으로 근사값입니다.
- **고정 노이즈 baseline은 설정 하나뿐입니다.** 단위가 m²와 rad²라면 표준편차 1 cm와 약 0.18°에 해당하고, 상당히 자신만만한 값입니다. 상수를 더 잘 고르면 격차가 줄어들 수도 있습니다(우리 해석이고, 논문에서 실험하지는 않았습니다).
- **논문 안에 작은 불일치가 있습니다.** Figure 3 캡션은 SVN이 "75번째 반복 무렵" 수렴한다고 하지만 그림과 본문은 59번째라고 합니다. Long Corridor에서 SVGD-ICP의 APE가 Table I에는 1.334 m, Table IV에는 1.324 m로 적혀 있습니다. 본문은 일관성 표에서 filter 버전이 "가장 낮은 오차"를 낸다고 하지만, translation KL은 filter 버전(2.181)이 LiDAR만 쓰는 SVN-ICP(1.996)보다 높습니다.

## 궁금할 만한 질문

**Q. 모든 particle이 같은 ICP 비용을 최소화하는데 왜 한 pose로 모이지 않나요?**
반발 항 때문입니다. 각 particle은 이웃에게서 밀려나고, 가까울수록 더 세게 밀립니다. 그래서 비용이 당기는 힘과 이웃이 미는 힘이 균형을 이루는 자리에서만 멈출 수 있습니다. 가파른 방향에서는 당기는 힘이 금방 이기므로 particle이 가까이 모입니다. 평평한 방향에서는 당기는 힘이 거의 없어 넓게 퍼집니다. Stein variational 이론에서는 이 균형 덕분에 particle 집합이 posterior의 봉우리 한 점이 아니라 분포 자체를 근사하게 됩니다.

**Q. Hessian의 역행렬은 공짜로 얻고 약한 방향도 알려 주는데, 그걸 쓰면 안 되나요?**
단순한 경우 **모양**은 맞지만 **크기**가 틀립니다. 논문의 실험에서 Censi covariance는 translation NNE가 126.5입니다. 실제 오차가 covariance가 말하는 것보다 백 배쯤 크다는 뜻입니다. 최종 pose에서의 곡률만 보고, 대응점이 모두 맞다고 가정하기 때문입니다. SVN particle은 저마다 다른 pose에서 대응점을 다시 찾으므로, 틀린 대응이나 초기 pose에서 생기는 오차가 퍼짐에 반영됩니다.

**Q. SVN이 SVGD보다 더 정확한가요?**
그렇다고 하기는 어렵고, 논문도 그렇게 말합니다. Pose 오차는 모든 particle 수에서 "비슷하고", 구조가 좋은 장면에서는 둘이 같습니다. 분명한 차이는 수렴 속도(K = 30에서 65번 대 99번 반복, 0.469 s 대 0.611 s), step size를 조정할 필요가 없다는 점, 그리고 mixed degradation 시퀀스에서의 odometry 성능입니다. 불확실성 척도에서는 K와 잘라 내기 여부에 따라 우열이 바뀝니다.

**Q. IMU가 ICP covariance를 바꾸나요?**
논문에 따르면 IMU 노이즈 설정은 SVN-ICP의 불확실성 추정에 영향을 주지 않습니다. Σ̌를 거쳐 Kalman gain에만 들어갑니다. 다만 IMU는 particle에 더 좋은 출발 pose를 주므로 간접적으로 도움이 됩니다. Figure 2에서 filter 버전의 꼬리가 더 짧은 것이 그 예입니다. 그리고 Stein ICP의 Eq. 8과 달리, 인쇄된 SVN-ICP 갱신 식에는 gradient에 prior 항이 없습니다. Particle의 퍼짐은 scan과 지도의 맞음새만 반영하고, prior는 나중에 filter가 결합한다고 보는 것이 맞아 보입니다(우리 해석입니다).

**Q. Particle을 줄이면 실시간으로 돌릴 수 있나요?**
Particle 5개일 때 SVN은 GTX 1080 Ti에서 scan당 0.337 s가 걸립니다. 약 3 Hz이고, 10 Hz LiDAR에는 여전히 못 미칩니다. 논문은 온라인으로 쓸 때 5–10개를 권하지만 실시간 구성을 실제로 보여 주지는 않습니다. 더 새로운 GPU, 점 개수 줄이기, 반복 횟수 상한 낮추기, 일부 scan에서만 SVN-ICP 돌리기 같은 방법은 논문에서 시험하지 않았습니다.

**Q. 구조가 반복되어 두 정합이 똑같이 잘 맞으면 어떻게 되나요?**
그러면 참 posterior에 봉우리가 두 개 생깁니다. 원리상 particle은 두 봉우리에 나뉘어 앉을 수 있습니다. 하지만 particle은 prior 근처에서 출발해 각자 주변의 비용을 따라가므로 가장 가까운 봉우리를 찾습니다. 게다가 filter는 평균과 covariance만 받기 때문에 "여기 아니면 저기"를 표현할 수 없습니다. 논문은 이 경우를 따로 시험하지 않았습니다. 구조가 반복되는 Bridge1이 정확도가 나쁜 시퀀스입니다(44.27 m).

**Q. 직접 돌려 보려면 무엇이 필요한가요?**
LiDAR, 선택 사항인 IMU, NVIDIA GPU가 달린 컴퓨터, ROS2와 LibTorch, 그리고 공개된 C++ 코드입니다. IMU 노이즈는 직접 정해야 하고(논문이 강조하는 부분입니다), kernel bandwidth, 초기 particle 분산, 종료 임계값은 논문에 없으므로 코드에 들어 있는 값을 확인해야 합니다.

## 실전 관점

**주차 스택에서의 위치.** AVM SLAM은 정합에 weighted GICP를 쓸 수 있습니다(Sensors 2023). 가중치는 **점 하나하나**를 얼마나 반영할지 정합니다. SVN-ICP는 그다음 질문, 즉 **정합 결과 전체**를 wheel odometry와 IMU에 견주어 얼마나 믿을지에 답합니다. 주차장은 이 논문이 겨냥하는 degeneracy로 가득합니다. 긴 통로, 경사로, 평평한 벽이 있고, 반복되는 기둥 때문에 거의 똑같이 잘 맞는 정합이 여러 개 생깁니다. Particle 분포는 이런 상황을 보여 줄 수 있지만 Hessian 하나로는 알 수 없습니다. Planning 쪽에서는 NNE가 1 근처인, 어느 정도 믿을 만한 covariance를 마지막 주차 기동의 진입 조건으로 쓸 수 있습니다. 주차 칸 근처에서 횡방향과 heading의 σ가 주차 planner에 필요한 수준보다 작으면 진행하고, particle 분포가 길게 늘어지거나 봉우리가 둘이면 구조물이 더 보일 때까지 속도를 줄입니다.

**실제 차에서 문제가 될 부분.**

- **실행 시간.** GTX 1080 Ti에서 scan당 0.3–0.5 s이면 차량에서 10 Hz로 돌리기에는 너무 느립니다. Particle을 5개로 줄이거나 keyframe에서만 실행하는 것부터 시도해 볼 만합니다.
- **비용 함수.** 왜곡이 있는 AVM 점에 point-to-point ICP를 쓰면 weighted GICP보다 나쁠 가능성이 큽니다. GICP는 그대로 두고 그 비용 함수에 SVN particle을 씌우는 편이 낫습니다. 이 방법에 필요한 것은 particle마다 gradient b와 Hessian H뿐이고, GICP도 둘 다 줍니다.
- **움직이는 물체와 반복되는 기둥.** 논문이 스스로 밝힌 실패 사례가 LiDAR가 나빠지는 환경에 움직이는 물체가 있는 경우인데, 차가 빠져나가는 주차장이 바로 그런 환경입니다. 또 똑같은 기둥이 늘어서 있으면 posterior에 기둥 간격만큼 떨어진 봉우리가 여러 개 생길 수 있는데, prior 근처에서 출발한 particle은 가장 가까운 봉우리만 봅니다.
- **저속 주행.** 주차하는 차는 scan 사이에 몇 cm밖에 움직이지 않습니다. 짧은 거리에서는 wheel odometry가 아주 정확하므로 filter 자신의 P가 작고 gain이 이미 낮습니다. 그래서 R을 추정해서 얻는 이득이 논문의 드론이나 RC카 주행에서보다 작을 수 있습니다(우리 해석입니다).

**일주일 안에 해 볼 실험.** 공개된 코드를 LiDAR와 IMU가 있는 주차장 로그에 돌려 봅니다. 통로와 경사로에서 추정된 σ를 그려, ICP가 미끄러진다고 알고 있는 구간에서 σ가 커지는지 확인합니다. Figure 1의 대칭 시험도 해 봅니다. 통로를 갔다가 되돌아오면서 σ 곡선이 같은 모양으로 반복되는지 보는 것입니다. 그다음 고정 ICP 노이즈와 추정 노이즈를 기준 trajectory에 대해 비교하되, particle 30개와 5개로 각각 해 봅니다.

**논문 아이디어.** 주차를 위한 "SVN-GICP" + wheel odometry입니다. Weighted GICP에 particle 기반 불확실성을 붙이고, 주차장의 AVM과 LiDAR 데이터로 평가하며, 추정한 covariance를 마지막 주차 기동 전의 localization 진입 조건으로 씁니다. 이 논문에는 GICP 버전이 없고, covariance를 Kalman gain 계산에만 쓰며, particle 집합을 Gaussian 하나로 줄여 버립니다. "가능한 pose가 둘이고 기둥 한 칸만큼 떨어져 있다"는 정보에 반응하는 planner라면 이 논문이 쓰지 않고 남겨 둔 부분을 활용하게 됩니다.

## 용어 정리

- **ICP (Iterative Closest Point)**: scan과 지도 사이에서 점을 짝짓는 단계와, 둘을 맞추는 강체 운동을 구하는 단계를 번갈아 반복하는 방법.
- **Degeneracy**: 장면이 pose의 어떤 방향(예: 복도 방향)을 구속하지 못해 ICP가 그 방향으로 미끄러질 수 있는 상태.
- **Posterior**: scan이 주어졌을 때 그럴듯한 pose들의 분포. 그 폭이 곧 불확실성입니다.
- **SVGD (Stein variational gradient descent)**: gradient 인력과 kernel 반발력으로 particle 집합을 움직여 분포를 근사하는 방법.
- **Stein Variational Newton (SVN)**: 같은 particle을 쓰되, Hessian으로 preconditioning한 Newton 방식으로 갱신하는 방법.
- **RBF kernel**: 두 particle이 얼마나 가까운지를 나타내는 값. 겹치면 1이고 멀어질수록 0에 가까워지며, bandwidth h가 "가깝다"의 기준을 정합니다.
- **Kalman gain**: Kalman filter가 자신의 예측에 견주어 측정에 주는 가중치. 측정 covariance가 커지면 작아집니다.
- **NNE (normalized norm error)**: 추정 오차를 예측한 불확실성으로 나눈 값. 1 근처면 불확실성이 일관되다는 뜻입니다.
