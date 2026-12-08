> **TL;DR** FAST-LIO2는 feature를 뽑지 않고 LiDAR의 raw point를 지도에 바로 registration하며, iterated Kalman filter로 IMU와 융합합니다. 새로 만든 incremental k-d tree인 ikd-Tree 덕분에 큰 지도를 scan마다 갱신하면서도 빠르게 검색할 수 있습니다. 100 Hz handheld 실험에서 전체 파이프라인이 scan당 1.82 ms에 끝나고, 19개 sequence로 구성한 benchmark에서는 대부분의 sequence에서 LIO-SAM, LILI-OM, LINS보다 정확하면서 6–10배 빠릅니다.

> **고전인 이유:** 지도를 담는 자료구조만 제대로 만들면 "빠르게"와 "모든 점을 쓴다"를 동시에 얻을 수 있다는 것을 보였습니다. 회전형 LiDAR와 solid-state LiDAR에서 별도 튜닝 없이 돌아가고, 이후 시스템들이 기반으로 삼거나 비교 대상으로 쓰는 대표적인 LiDAR-inertial front end가 되었습니다.

| 한눈에 보기 | |
|---|---|
| **과제** | 작은 온보드 컴퓨터에서 실시간으로 LiDAR-inertial odometry와 mapping 수행. 회전형과 solid-state LiDAR 모두 대상 |
| **입력 → 출력** | 점마다 timestamp가 붙은 LiDAR raw point + IMU → 24차원 state(pose, 속도, IMU bias, 중력, LiDAR–IMU extrinsic)를 10–100 Hz로 출력하고, 촘촘한 point 지도도 함께 만듦 |
| **핵심 아이디어** | Feature 없이 모든 raw point를 incremental k-d tree에 담긴 큰 지도에 registration하고, 24×24 역행렬만 필요한 iterated Kalman filter로 융합 |
| **실험 환경** | 공개 데이터셋 5개(lili, utbm, ulhk, nclt, liosam)의 19개 sequence, 자체 UAV flip·빠른 handheld·항공 mapping 실험. Intel i7 보드와 ARM 보드 |
| **대표 결과** | 100 Hz에서 Intel 기준 scan당 1.82 ms(ARM 5.23 ms). 대부분의 sequence에서 가장 정확하고, LINS, LILI-OM, LIO-SAM보다 약 6–10배 빠름 |
| **코드** | 공개: github.com/hku-mars/FAST_LIO(시스템), github.com/hku-mars/ikd-Tree(자료구조) |

## 왜 이 논문인가

차량의 온보드 컴퓨터는 localization, 인식, planning을 한꺼번에 돌려야 합니다. 그래서 LiDAR-inertial odometry (주행 거리 추정)는 CPU 코어 하나를 통째로 쓰는 것이 아니라 몇 밀리초 안에 끝나야 하고, LiDAR 기종이 바뀌어도 다시 튜닝할 필요가 없어야 합니다.

LIO-SAM은 factor graph와 LOAM 방식의 feature로 융합 문제를 풉니다. FAST-LIO2는 두 가지 모두 반대로 갑니다. Graph 대신 **filter**를, feature 대신 **raw point**를 씁니다. 그런데도 속도에서 앞서고, 대부분의 sequence에서 정확도도 앞섭니다. 임베디드 컴퓨터에서 돌릴 LiDAR-inertial odometry의 기준이 되는 설계입니다.

시스템 엔지니어링 자체가 기여인 논문이기도 합니다. Filter 수식은 대부분 이전 버전인 FAST-LIO에서 가져왔습니다. 새로운 것은 "10 ms마다 모든 점을 큰 지도에 registration한다"를 감당할 수 있게 만든 자료구조입니다. 이 글을 다 읽고 나면 Figure 1의 블록 하나하나를 설명하고, filter 갱신 식을 직접 쓰고, 트리 전체를 다시 만들지 않는 k-d tree가 왜 이 시스템의 핵심인지 말할 수 있어야 합니다.

## 먼저 알아둘 것

- **Kalman filter와 iterated Kalman filter.** Kalman filter는 두 단계를 번갈아 수행합니다. **예측** 단계에서는 motion model로 state를 앞으로 진행시키고, 여기서는 IMU가 그 입력입니다. **갱신** 단계에서는 측정값으로 예측을 보정하고, 여기서는 LiDAR scan이 측정값입니다. LiDAR 측정 모델은 pose에 대해 비선형이어서 한 번 선형화해 갱신하는 것으로는 정확하지 않습니다. **Iterated** Kalman filter는 새 추정값에서 다시 선형화하며 갱신을 반복하고, 추정값이 더 변하지 않으면 멈춥니다. "예측에서 멀어지지 말 것"이라는 항이 붙은 작은 최소제곱 문제를 Gauss–Newton으로 푸는 것과 같습니다.
- **Manifold 위의 state와 ⊞ 연산.** 회전은 벡터가 아니어서 회전 행렬 두 개를 더할 수 없습니다. 논문은 "state에 작은 변화 δ를 적용한다"를 x ⊞ δ로 씁니다. 회전 부분에서는 R · Exp(δθ), 즉 작은 회전 벡터 δθ만큼 돌리는 것이고, 벡터 부분에서는 그냥 더하기입니다. x₁ ⊟ x₂는 반대로 "x₂를 x₁으로 옮기는 작은 변화"입니다. Filter는 이런 작은 변화 위에서 계산하므로 회전을 다시 정규화할 필요가 없습니다.
- **k-d tree와 kNN search.** k-d tree는 점들을 이진 트리에 저장합니다. Node 하나가 공간을 한 축 방향으로 둘로 나눕니다. 트리가 균형 잡혀 있으면 한 점의 최근접 이웃 k개를 찾는 kNN search가 log n 정도의 단계로 끝납니다. 점을 넣고 빼다 보면 트리가 한쪽으로 치우치고, 그러면 다시 만들어야 합니다.
- **Feature 기반 방식과 direct 방식, 그리고 point-to-plane.** Feature 기반 LiDAR odometry(LOAM 계열)는 국소적인 매끄러움을 보고 edge 점과 plane 점을 먼저 고른 뒤 그 점들만 registration합니다. **Direct** 방식은 raw point를 그대로 registration합니다. FAST-LIO2는 **point-to-plane** residual을 씁니다. 새 점 주변의 지도 점 몇 개에 작은 평면을 맞추고, 새 점이 그 평면에서 얼마나 떨어져 있는지를 잽니다.
- **Solid-state LiDAR와 motion distortion.** Livox 제품처럼 회전하는 헤드가 없는 LiDAR입니다. FoV (시야각)가 좁고 scan 패턴이 반복되지 않는 경우가 많아서, 회전형 LiDAR에 맞춰 만든 feature 추출기를 쓸 수 없습니다. 어떤 LiDAR든 움직이는 동안 점을 하나씩 차례로 측정하므로 "scan" 하나가 10–100 ms에 걸쳐 번져 있습니다. 이 번짐을 바로잡는 일을 **deskewing**이라고 합니다.

## 문제

LiDAR는 초당 수십만에서 수백만 개의 점을 만들어 내고, 이 점들은 센서가 움직이는 동안 하나씩 차례로 측정됩니다. 점을 맞춰 볼 지도는 크고 촘촘해야 하며, 검색과 갱신이 동시에 빨라야 합니다. 기존 설계는 이 가운데 무언가를 포기합니다.

| 접근 | 방식 | 한계 |
|---|---|---|
| LOAM 방식의 feature | 계산량을 줄이려고 edge 점과 plane 점만 남깁니다 | 큰 평면이나 긴 모서리가 없는 환경, FoV가 좁은 센서에서는 feature가 거의 남지 않습니다. Scan 패턴이 달라지면 추출 과정을 손으로 다시 튜닝해야 합니다. |
| 작은 local map (LIO-SAM, LILI-OM, LINS) | 최근 scan이나 keyframe 몇 장에만 registration합니다 | Odometry가 빨리 drift해서, 더 느린 mapping back end를 따로 두어야 합니다. |
| FAST-LIO (이전 버전) | Scan-to-map registration을 하되 매 단계 static k-d tree를 새로 만듭니다 | 지도가 커질수록 트리를 만드는 시간이 늘어납니다. 수백 미터 규모의 작은 환경에서만 쓸 수 있습니다. |
| 기존의 동적 자료구조 | Octree, R\*-tree, nanoflann k-d tree | 검색이 느리거나(octree, R\*-tree), downsampling을 자료구조 밖에서 따로 해야 하거나, 드물지만 아주 긴 삽입 지연이 생깁니다(nanoflann). |

논문은 구체적인 어려움 네 가지를 듭니다. 점의 개수 자체가 많다는 것, feature 추출이 환경과 LiDAR 기종에 따라 달라진다는 것, scan 안에서 motion distortion이 생긴다는 것, 그리고 먼 거리에서 LiDAR 점이 성기기 때문에 크고 촘촘한 지도를 실시간으로 검색하고 갱신해야 한다는 것입니다. 진짜 병목은 마지막입니다. 지도를 몇 밀리초 안에 검색하고 갱신할 수 있어야 raw point를 모두 registration하는 방식을 감당할 수 있습니다.

## 핵심 아이디어

"큰 지도에 raw point를 모두 registration한다"를 값싸게 만드는 요소는 두 가지입니다.

1. **ikd-Tree.** 점을 하나씩 넣고 뺄 수 있는 k-d tree입니다. 점을 넣으면서 동시에 지도를 downsampling하고, 한쪽으로 치우친 sub-tree만 골라 다시 만듭니다. 큰 sub-tree는 두 번째 thread에서 다시 만들고, 그동안 main thread는 기존 사본으로 계속 검색합니다.
2. **State 크기의 Kalman gain 계산.** Filter가 역행렬을 구하는 행렬은 24×24이고, 점 개수만큼 큰 행렬이 아닙니다. 이 식은 FAST-LIO에서 가져왔고 기존 식과 수학적으로 동등합니다.

이 둘이 있으면 점을 버릴 이유가 없습니다. Feature 추출기가 지워 버렸을 미세한 구조, 예를 들어 나무의 수관이나 멀리 있는 건물도 registration에 도움이 됩니다.

**비유.** 지도를 서랍에 정리한 카드 색인이라고 생각해 봅시다. 예전 방식은 새 카드가 올 때마다 서랍을 전부 비우고 모든 카드를 다시 정렬합니다. ikd-Tree 방식은 새 카드를 제자리에 끼워 넣습니다. 어느 서랍이 지저분해지면 그 서랍만 다시 정리합니다. 지저분해진 서랍이 아주 크면 조수가 뒷방에서 사본을 정리합니다. 그동안 우리는 원래 서랍을 계속 쓰고, 조수는 그사이 추가된 카드를 모두 적어 두었다가 사본에 반영한 뒤 서랍을 바꿔 끼웁니다.

| | FAST-LIO | FAST-LIO2 |
|---|---|---|
| 사용하는 점 | 추출한 feature | Raw point (시간 방향으로 4개 중 1개) |
| 지도 자료구조 | 현재 FoV 안의 점으로 만든 static k-d tree, scan마다 새로 만듦 | 한 변 1,000 m 정육면체를 담는 ikd-Tree, 점진적으로 갱신 |
| 지도 downsampling | 트리 밖에서 | 트리 위에서, 0.5 m 정육면체 단위 |
| LiDAR–IMU extrinsic | 고정 | State에 넣어 online으로 추정 |
| Scan당 mapping 시간 (100 Hz 실험) | 13.81 ms | 0.13 ms |

## 작동 방식

```flow
1. 점 누적 | Raw point를 10 ms(100 Hz)에서 100 ms(10 Hz) 동안 모아 scan 하나로 만들고, 4개 중 1개만 남깁니다.
2. Forward propagation | IMU 샘플이 들어올 때마다 24차원 state와 covariance를 scan 종료 시각까지 진행시킵니다.
3. Backward propagation | 각 점을 자신의 timestamp에 맞춰 scan 종료 시각 기준으로 옮깁니다(deskewing).
4. Residual 계산 | 각 점마다 ikd-Tree에서 가장 가까운 지도 점 5개를 찾아 평면을 만들고, 점과 평면 사이 거리를 residual로 삼습니다.
5. Iterated update | Filter가 IMU 예측과 모든 residual을 결합하고, 다시 선형화하며 수렴할 때까지 반복합니다.
6. 지도 갱신 | Registration이 끝난 scan을 on-tree downsampling과 함께 ikd-Tree에 넣고, 오래된 영역을 지우고, 치우친 sub-tree를 다시 만듭니다.
```

![Figure 1. 시스템 개요입니다. 빨간 점선 상자는 state estimation이고, Residual Computation → State Update → "Converged?" 고리를 Y가 나올 때까지 반복합니다. 파란 점선 상자는 ikd-Tree 위에서 이루어지는 mapping입니다. 점 단위 삽입(on-tree downsampling 포함), 지도가 이동할 때의 box-wise delete, sub-tree 균형이 깨졌을 때의 tree rebuild가 들어 있습니다. 지도에서 filter로 가는 연결은 "kNN Search" 화살표 하나뿐입니다. 두 상자 모두 10–100 Hz로 돕니다. (논문 그림)](fig1.jpg)

**State.** 24차원이고 manifold SO(3) × R¹⁵ × SO(3) × R³ 위에 있습니다.

```
x = [ R_I, p_I, v_I, b_ω, b_a, g, R_L, p_L ]
      3    3    3    3    3    3   3    3   = 24
```

R_I, p_I, v_I는 전역 좌표계에서 본 IMU의 자세, 위치, 속도입니다. b_ω와 b_a는 gyroscope bias와 accelerometer bias입니다. g는 중력 벡터입니다. R_L과 p_L은 LiDAR와 IMU 사이의 extrinsic(회전과 이동)입니다. 전역 좌표계는 그냥 첫 IMU 좌표계이므로, 처음에는 그 좌표계에서 중력이 어느 방향인지 모릅니다. 그래서 g를 추정합니다. Extrinsic이 state에 들어 있으므로 주행 중에 online으로 calibration되며, 이 부분은 FAST-LIO에 없던 기능입니다.

### 1단계: 점 누적

LiDAR는 점을 연속된 흐름으로 내보냅니다. FAST-LIO2는 이 흐름을 10 ms(100 Hz 출력)에서 100 ms(10 Hz 출력) 길이의 "scan"으로 자릅니다. Scan 주기는 센서 회전에 묶여 있지 않고 자유롭게 고를 수 있습니다. 논문의 자체 실험에서 Livox Avia를 100 Hz로 돌릴 수 있는 이유입니다. 기본 설정에서는 점 4개 중 1개만 남기고(temporal downsampling), 남긴 점을 바로 filter에 넣습니다. Feature 추출은 없고, 데이터 수신 말고는 전처리도 없습니다. 전처리는 Intel에서 scan당 약 0.03 ms입니다(논문 Table VII).

Scan을 왜 이렇게 짧게 자를까요? Scan이 짧을수록 그 안의 움직임이 작고, IMU 예측이 정확하며, pose를 받아 쓰는 controller의 지연도 줄어듭니다. 대가는 scan당 점이 적어진다는 것입니다. Feature 기반 방식은 여기서 크게 손해를 봅니다. 논문에 따르면 LILI-OM은 100 Hz Avia sequence에서 scan마다 찾는 feature가 너무 적어 실패합니다.

### 2단계: Forward propagation

예측은 IMU가 이끕니다. 연속 시간 모델은 다음과 같습니다.

```
d/dt R_I = R_I ⌊ω_m − b_ω − n_ω⌋∧         (자세는 측정된 각속도를 따름)
d/dt p_I = v_I                            (위치는 속도를 따름)
d/dt v_I = R_I (a_m − b_a − n_a) + g      (속도는 회전시킨 가속도 + 중력을 따름)
d/dt b_ω = n_bω,  d/dt b_a = n_ba         (bias는 천천히 움직이는 random walk)
d/dt g = 0,  d/dt R_L = 0,  d/dt p_L = 0  (중력과 extrinsic은 상수)
```

ω_m과 a_m은 gyroscope와 accelerometer의 측정값이고, n_ω와 n_a는 그 노이즈입니다. ⌊·⌋∧는 3차원 벡터를 외적을 나타내는 skew-symmetric 행렬로 바꿉니다. 말로 풀면 이렇습니다. 측정값마다 bias를 빼고, 가속도를 전역 좌표계로 돌리고, 중력을 더한 뒤 적분합니다.

IMU 주기 Δt로 이산화하면 x_{i+1} = x_i ⊞ (Δt · f(x_i, u_i, w_i))가 됩니다. u = (ω_m, a_m)은 입력이고 w는 노이즈입니다. IMU 샘플이 들어올 때마다 filter는 노이즈를 0으로 두고 이 식을 적용하며, covariance를 키웁니다.

```
x̂_{i+1} = x̂_i ⊞ ( Δt · f(x̂_i, u_i, 0) )
P̂_{i+1} = F_x P̂_i F_xᵀ + F_w Q_i F_wᵀ
```

F_x와 F_w는 이전 오차와 노이즈에 대한 오차 state의 Jacobian이고, Q_i는 IMU 노이즈의 covariance입니다. 첫 줄은 가장 그럴듯한 추정값을 앞으로 옮기고, 둘째 줄은 dead reckoning을 한 step 더 했으니 확신이 얼마나 줄었는지를 나타냅니다. Propagation은 직전 갱신 결과(x̄_{k−1}, P̄_{k−1})에서 시작해 새 scan의 종료 시각에서 멈추고, 예측값 (x̂_k, P̂_k)를 내놓습니다.

간단한 예를 들어 보겠습니다(이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다). IMU가 200 Hz(Δt = 5 ms)이고 차가 2 m/s로 달리면, step마다 예측 위치가 1 cm씩 움직이고 100 ms scan 하나에 20 step이 들어갑니다. 논문이 쓴 데이터의 IMU 주파수는 50 Hz(nclt), 100 Hz(utbm, ulhk), 200 Hz(lili), 1,000 Hz(liosam)까지 다양합니다.

### 3단계: Backward propagation (deskewing)

이번에는 같은 IMU 샘플을 거꾸로 씁니다. 점마다 scan 안에서의 측정 시각이 붙어 있습니다. Scan 종료 시각에서 출발해 IMU를 거꾸로 적분하면, 각 점을 측정한 순간의 센서 pose를 scan 종료 시각 pose 기준으로 알 수 있습니다. 각 점을 이 상대 pose만큼 옮겨, scan 종료 시각에 보였을 위치로 바꿉니다. 그러고 나면 scan 전체를 한순간에 측정한 것처럼 다룰 수 있습니다. 정확한 식은 FAST-LIO 논문에 있고, FAST-LIO2는 그대로 가져다 씁니다.

왜 중요한지 숫자로 보겠습니다(이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다). 차가 30°/s로 회전하는 중에 scan 종료 60 ms 전에 측정한 점은, scan 종료 시점보다 1.8° 돌아가 있던 센서가 본 점입니다. 20 m 거리에서 이 차이는 옆으로 약 20 × tan(1.8°) ≈ 0.63 m이고, 지도 해상도 0.5 m보다 큽니다. Deskewing을 하지 않으면 4단계의 평면 매칭이 그만큼 틀어집니다.

### 4단계: Residual 계산, point-to-plane 측정

Deskewing을 마친 각 점 p_j(LiDAR 좌표계)를 현재 추정한 pose와 extrinsic으로 지도 좌표계에 옮깁니다. ikd-Tree가 가장 가까운 지도 점 5개를 돌려주고, 여기에 법선 u_j와 중심 q_j를 가진 작은 평면을 맞춥니다. 모델의 가정은 노이즈가 없는 점이라면 정확히 그 평면 위에 있다는 것입니다.

```
0 = u_jᵀ ( T_I · T_L · (p_j + n_j) − q_j )
```

T_I = (R_I, p_I)는 scan 종료 시각의 IMU pose, T_L = (R_L, p_L)은 extrinsic, n_j는 LiDAR의 거리 측정 노이즈와 빔 방향 노이즈입니다. 말로 풀면 이렇습니다. 점을 지도로 옮기고, 법선 방향으로 평면까지의 거리를 재면, 노이즈를 빼고는 0이어야 합니다.

![Figure 2. 측정 모델입니다. 빨간 점이 새 scan의 점입니다. 파란 점과 하늘색 점은 지도에서 찾은 최근접 이웃이고, 법선 u_j를 가진 "corresponding plane"을 정합니다. q_j는 그 평면 위의 한 점입니다. Residual은 빨간 점선 화살표의 길이, 즉 빨간 점에서 평면까지 u_j 방향으로 잰 거리입니다. (논문 그림)](fig2.jpg)

현재 추정값 x̂^κ 주변에서 선형화하면(κ는 5단계의 반복 횟수), 점 하나가 스칼라 방정식 하나를 만듭니다.

```
0 ≈ z_j + H_j · x̃ + v_j        여기서   z_j = u_jᵀ ( T̂_I · T̂_L · p_j − q_j )
```

z_j가 **residual**입니다. 현재 추정값으로 계산한, 점과 평면 사이의 부호 있는 거리입니다. H_j는 1×24 행벡터이고, 작은 state 보정량 x̃에 대한 이 거리의 미분입니다. 거리는 pose와 extrinsic에만 의존하므로 H_j에서 0이 아닌 값은 그 12개 성분뿐입니다. 속도, bias, 중력은 covariance 안에서 pose와 얽혀 있는 상관관계를 통해 보정됩니다. v_j ~ N(0, R_j)는 측정 노이즈입니다.

이웃 검색은 **ranged** kNN입니다. 정해진 거리보다 먼 이웃은 세지 않습니다. 잘못된 매칭을 걸러 내는 동시에 검색도 빨라집니다(논문은 이 threshold 값을 밝히지 않습니다). 이웃과 평면은 5단계의 반복마다 다시 계산합니다. Pose가 좋아지면 더 좋은 이웃을 찾을 수 있기 때문입니다.

### 5단계: Iterated update

2단계의 예측은 prior입니다. 현재 반복값을 기준으로 쓰면 다음과 같습니다.

```
x ⊟ x̂ = (x̂^κ ⊟ x̂) + J^κ · x̃   ~  N(0, P̂)
```

J^κ는 오차 x̃를 예측값 x̂가 아니라 x̂^κ에서 재기 때문에 넣는 보정 항입니다. 두 회전 블록(자세와 extrinsic 회전)에서만 단위 행렬과 다르고, 첫 번째 반복에서는 정확히 단위 행렬입니다.

Prior와 측정값을 합치면 maximum a posteriori (MAP) 문제가 됩니다.

```
x̃에 대해 최소화:   ‖ x ⊟ x̂ ‖²  (P̂⁻¹로 가중)   +   Σ_j ‖ z_j + H_j x̃ ‖²  (R_j⁻¹로 가중)
```

말로 풀면 이렇습니다. Scan의 평면들이 다른 말을 하지 않는 한 IMU가 예측한 값 근처에 머물고, 양쪽을 각자의 신뢰도만큼 가중합니다. Iterated Kalman filter는 이 문제를 다음과 같이 풉니다. 모든 행을 쌓아 H는 m×24, R = diag(R_1, …, R_m), z는 residual m개, P = (J^κ)⁻¹ P̂ (J^κ)⁻ᵀ로 둡니다.

```
K       = ( Hᵀ R⁻¹ H + P⁻¹ )⁻¹ Hᵀ R⁻¹
x̂^(κ+1) = x̂^κ ⊞ ( −K z − (I − K H) (J^κ)⁻¹ (x̂^κ ⊟ x̂) )
```

첫 항 −K z는 residual을 줄이는 방향으로 state를 옮깁니다. 둘째 항은 scan이 구속하지 못하는 방향에서 IMU 예측 쪽으로 되돌립니다. 첫 번째 반복에서는 x̂^κ = x̂이므로 둘째 항이 0입니다. Residual 계산과 갱신을 변화량 ‖x̂^(κ+1) ⊟ x̂^κ‖가 작은 ε(값은 나와 있지 않음)보다 작아질 때까지 반복합니다. 그다음은 이렇습니다.

```
x̄_k = x̂^(κ+1),        P̄_k = (I − K H) P
```

사후 covariance는 평면이 측정한 방향으로는 줄어들고, 나머지 방향으로는 크게 남습니다.

**이 gain 식이 속도의 비결인 이유.** 교과서의 gain은 K = P Hᵀ (H P Hᵀ + R)⁻¹이고, 점 하나에 한 행씩인 m×m 행렬의 역행렬을 구합니다. 위의 식은 Hᵀ R⁻¹ H + P⁻¹의 역행렬을 구하는데, m과 관계없이 24×24이고, R은 대각 행렬이라 R⁻¹은 거의 공짜입니다. 두 식은 대수적으로 같습니다. 논문의 100 Hz 실험에서는 scan당 m = 756개의 점을 씁니다. 756×756 행렬의 역행렬은 대략 756³ ≈ 4.3 × 10⁸번의 연산이 들고, 24×24는 24³ ≈ 1.4 × 10⁴번입니다(우리가 계산한 값). Hᵀ R⁻¹ H를 만드는 데는 점마다 작은 외적 하나가 들므로, 이 부분은 m에 비례합니다.

**1차원으로 본 융합** (이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다). 주차장 통로 방향의 위치 x만 봅시다. IMU 예측은 x̂ = 10.00 m, 분산 0.04 m²(σ = 20 cm)입니다. Scan이 통로 끝 벽에서 점 100개를 봅니다. 벽의 법선이 통로 방향이므로 각 점의 H = 1이고, 노이즈는 σ = 2 cm(R = 0.0004 m²)이며, 점들은 모두 "5 cm 덜 왔다"고 말합니다.

- Prior의 정보량은 1 / 0.04 = 25이고, 점들의 정보량은 100 / 0.0004 = 250,000입니다. Scan에 주는 gain은 250,000 / 250,025 ≈ 0.9999이므로 추정값이 거의 정확히 5 cm 움직이고, 새 분산은 1 / 250,025 ≈ 4 × 10⁻⁶ m²(σ ≈ 2 mm)가 됩니다.
- 이제 끝 벽을 없애 봅시다. 남은 평면(옆벽, 바닥, 천장)은 법선이 모두 통로와 수직이므로 x 방향으로 H = 0입니다. Scan이 주는 정보가 없고, gain은 0이며, 통로 방향 추정은 순수한 IMU dead reckoning이 됩니다. FAST-LIO2에는 이 경우를 따로 처리하는 장치가 없습니다. 실전 관점에서 다시 다룹니다.

수렴하고 나면 모든 점을 최종 pose로 변환해 p_global = T̄_I · T̄_L · p_j를 만들고 지도로 넘깁니다.

### 6단계: ikd-Tree 위의 지도 갱신

**지도 영역.** 트리에는 센서 주변의 한 변 L인 정육면체 안의 점만 담습니다(기본값 L = 1,000 m). LiDAR가 닿는 범위는 반지름 r = γR인 구로 모델링합니다. R은 LiDAR의 측정 거리이고 γ > 1은 여유 계수입니다. 구가 정육면체의 한 면에 닿으면 정육면체를 그 면에서 멀어지는 방향으로 d = (γ − 1)R만큼 옮기고, 뒤에 남은 판 모양 영역은 box-wise delete 한 번으로 지웁니다. 논문은 R과 γ 값을 밝히지 않습니다. 예를 들어 R = 100 m, γ = 1.5로 두면(지어낸 값) 구의 반지름은 150 m이고 정육면체는 한 번에 50 m씩 옮겨 갑니다.

![Figure 3. 지도 영역 관리를 2D로 그린 그림입니다. 왼쪽: 처음의 지도 영역(한 변이 L인 파란 사각형)과 시작점 p₀ 주변 LiDAR의 감지 영역(반지름 r인 빨간 원). 오른쪽: 센서가 p′으로 이동해 감지 원이 경계에 닿았고, 지도 영역이 두 방향으로 d만큼 이동했습니다(초록 사각형). 영역 밖으로 밀려난 주황색 L자 띠는 box-wise 연산 한 번으로 ikd-Tree에서 삭제됩니다. (논문 그림)](fig3.jpg)

**트리 node.** 대부분의 k-d tree 라이브러리는 leaf에만 점 "bucket"을 두지만, ikd-Tree는 내부 node든 leaf든 모든 node가 점 하나를 저장합니다. 각 node는 그 밖에도 다음을 저장합니다. 분할 축, 자기 sub-tree의 node 수인 `treesize`, 그중 삭제 표시된 node 수인 `invalidnum`, lazy 표시 두 개인 `deleted`(이 점)와 `treedeleted`(sub-tree 전체), 그리고 sub-tree의 모든 점을 감싸는 축 정렬 bounding box인 `range`입니다. 새 트리는 static k-d tree처럼 만듭니다. 가장 긴 축 방향의 중앙값에서 나누는 일을 점이 하나 남을 때까지 재귀적으로 반복합니다.

**On-tree downsampling을 겸한 삽입** (Algorithm 2). 공간을 한 변 l = 0.5 m인 정육면체로 나눕니다. 새 점 p가 오면 다음과 같이 처리합니다.

1. p가 속한 정육면체 C_D와 그 중심을 찾습니다.
2. 트리에서 C_D 안에 이미 있는 점을 모두 box-search로 찾고, 그 목록에 p를 더합니다.
3. 정육면체 중심에 가장 가까운 점 하나만 남깁니다. C_D를 box-delete하고, 남은 점을 삽입합니다.
4. 삽입은 root에서 출발해 각 node의 분할 축 기준으로 p를 비교하며 내려가다가 빈 자리를 만나면 붙입니다. 돌아 올라오면서 `treesize`와 `range`를 갱신하고, 지나온 sub-tree마다 균형을 확인합니다.

예를 들어 보겠습니다(지어낸 숫자). 어떤 정육면체에 이미 중심에서 0.20 m 떨어진 점이 있습니다. 중심에서 0.10 m 떨어진 새 점이 들어옵니다. 기존 점을 지우고 새 점을 넣으므로, 정육면체에는 여전히 점이 딱 하나 있고 이제는 더 대표성 있는 점입니다. 로봇이 아무리 오래 머물러도 지도는 0.5 m 정육면체마다 점 하나를 유지합니다. 다른 자료구조에서는 이 downsampling을 트리에 넣기 전에 바깥에서 따로 해야 합니다.

**Lazy 표시를 쓰는 box-wise delete** (Algorithm 3). 상자 C_O 안의 점을 모두 지우려면 트리를 내려가면서 C_O를 각 node의 `range`와 비교합니다.

- 겹치지 않으면 멈춥니다. 그 아래에는 C_O 안의 점이 없습니다.
- `range`가 C_O 안에 완전히 들어가면 이 node에 lazy 표시 두 개를 모두 켜고 멈춥니다. Sub-tree 전체가 O(1)에 지워집니다.
- 일부만 겹치면 이 node의 점이 C_O 안에 있을 때 표시하고, 두 child로 재귀합니다.

아직 메모리를 해제하지는 않습니다. 표시된 node는 검색에서 건너뛰고, 다음에 트리를 다시 만들 때 실제로 버립니다. 다른 라이브러리처럼 "radius search로 점을 찾은 뒤 하나씩 지우는" 방식과 달리, 지울 점을 하나하나 건드리지 않아도 됩니다.

**언제 다시 만드는가.** 삽입이나 삭제를 할 때마다 지나온 각 sub-tree(root T)를 두 기준으로 확인합니다. S(T)는 sub-tree의 크기, I(T)는 그 안의 삭제된 node 수입니다.

```
α-balanced:  S(T.left) < α_bal · (S(T) − 1)   그리고   S(T.right) < α_bal · (S(T) − 1)
α-deleted:   I(T) < α_del · S(T)
```

논문은 α_bal = 0.6, α_del = 0.5를 씁니다. 첫 기준은 트리를 얕게 유지합니다. α-balanced 트리의 높이는 최대 log_{1/α_bal}(n)입니다. 둘째 기준은 죽은 node가 쌓이지 않게 합니다. 지어낸 숫자로 보면, node 100개짜리 sub-tree는 한쪽 child가 60개 이상을 가지면(한계는 0.6 × 99 = 59.4) 균형이 깨진 것이고, 50개 이상이 삭제 표시되면 정리 대상입니다. 점 n = 10⁶개인 지도라면 높이 상한은 log(10⁶) / log(1/0.6) ≈ 27단계이고, 완전히 균형 잡힌 트리는 약 20단계입니다.

![Figure 4. 균형이 깨진 sub-tree를 다시 만드는 과정입니다. 왼쪽: 파란 sub-tree 𝒯가 한쪽으로 치우쳐 있습니다(α = 0.75로 표시, 한쪽 child가 node의 약 4분의 3을 가짐). 가운데: 삭제 표시된 node를 버리면서 점 배열 V로 펼칩니다. 오른쪽: V로 완전히 균형 잡힌 새 sub-tree 𝒯′(α = 0.5)를 만들어 제자리에 넣습니다. 주황색 부분은 건드리지 않습니다. (논문 그림)](fig4.jpg)

**다시 만들기, 그리고 병렬로 다시 만들기** (Algorithm 4). Rebuild는 sub-tree를 배열로 펼치고(Figure 4), 삭제된 점을 버리고, 완전히 균형 잡힌 sub-tree를 만듭니다. N_max = 1,500개보다 작은 sub-tree는 main thread에서 바로 다시 만듭니다. 큰 sub-tree를 그렇게 하면 odometry가 멈추므로 두 번째 thread로 보냅니다.

1. 그 sub-tree에 대한 갱신만 잠그고(검색은 허용), 유효한 점을 배열로 복사한 뒤 잠금을 풉니다. Main thread는 기존 sub-tree로 계속 검색합니다.
2. 두 번째 thread가 새 sub-tree를 만듭니다. 그동안 main thread가 그 영역에 하는 삽입과 삭제는 기존 sub-tree에 적용되는 동시에 **operation logger**에 기록됩니다.
3. 두 번째 thread가 기록된 연산을 새 sub-tree에 다시 적용합니다. 이제 새 sub-tree는 정확히 같은 점을 담습니다.
4. 포인터 하나를 바꾸는 동안만 모든 접근을 잠그고, 기존 sub-tree를 새것으로 바꾼 뒤 해제합니다.

그래서 검색은 오래되거나 만들다 만 지도를 보는 일이 없고, main thread는 큰 rebuild를 기다리지 않습니다. 대가는 교체 전까지 덜 균형 잡힌 트리를 검색한다는 것뿐입니다.

**kNN search.** 표준적인 k-d tree 검색에 가지치기 두 가지를 더합니다. 질의 점에서 sub-tree의 `range` 상자까지의 거리가 지금까지 찾은 k번째 거리보다 멀거나, ranged search의 threshold보다 멀면 그 sub-tree를 건너뜁니다. 여러 thread로 동시에 검색할 수도 있습니다.

**시간 복잡도 (논문에서 증명).** On-tree downsampling을 겸한 삽입은 O(log n)입니다. 0.5 m downsampling 상자가 지도에 비해 아주 작아서 box-search와 box-delete가 O(log n) 구간에 들어가기 때문입니다. kNN search도 높이 상한 덕분에 O(log n)입니다. Rebuild는 단일 thread에서 O(n log n)이고, 병렬 rebuild는 main thread 입장에서 O(n)의 펼치기와 O(1)의 교체만 부담합니다. 결과 절의 Figure 5 두 패널이 이를 실험으로 확인합니다. 지도가 10⁴개에서 수백만 개로 커져도 삽입 시간과 검색 시간이 거의 평평합니다.

시스템 전체는 ROS 위에서 C++로 구현했고, filter는 저자들의 IKFOM toolbox로 만들었습니다. 기본 설정은 L = 1,000 m, 1:4 temporal downsampling, l = 0.5 m, α_bal = 0.6, α_del = 0.5, N_max = 1,500, 점마다 이웃 5개입니다.

## 예시로 따라가기

**1부. 주차장에서의 scan 하나.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 차가 지하 주차장을 2 m/s로 달립니다. LiDAR는 100 ms마다 scan 하나를, IMU는 5 ms마다 샘플 하나를 내보냅니다.

| 단계 | 일어나는 일 |
|---|---|
| 점 누적 | Raw point 24,000개가 들어옵니다. 기본 설정인 1:4 temporal downsampling을 거치면 6,000개가 남습니다. |
| Forward propagation | IMU 샘플 20개로 예측을 20번 합니다. Scan 종료 시각의 예측 pose는 직전 pose보다 20 cm 앞에 있고, 위치 분산은 조금 커졌습니다. |
| Backward propagation | Scan의 첫 점은 경로상 20 cm 뒤에서 측정한 점이므로 그 움직임만큼 옮깁니다. 마지막 점은 옮기지 않습니다. |
| Residual 계산 | kNN search를 6,000번 하고, 매번 이웃 5개를 찾습니다. 기둥 위의 한 점이 맞춘 평면보다 3 cm 앞에 있으면 residual은 0.03 m입니다. 점마다 H의 한 행(0이 아닌 값 12개)이 생깁니다. |
| Iterated update | Filter는 6,000×6,000 행렬이 아니라 24×24 행렬의 역행렬을 구합니다. 바닥이 높이, roll, pitch를 정하고, 기둥이 옆 방향 위치와 yaw를 정하고, 끝 벽이 통로 방향 위치를 정합니다. 몇 번 반복하면 pose가 수렴합니다. |
| 지도 갱신 | 주변의 0.5 m 정육면체에는 대부분 이미 점이 있습니다. 새로 본 정육면체의 점이나, 저장된 점보다 중심에 더 가까운 점만 트리를 바꿉니다. 이번에는 다시 만드는 sub-tree가 없습니다. |

**2부. 논문의 100 Hz handheld 실험.** Livox Avia(FoV 70.4° × 77.2°, IMU 내장)를 손에 들고 대학 캠퍼스의 넓은 실내외 혼합 환경을 약 650 m 이동한 뒤 출발점으로 돌아옵니다. 100 Hz에서는 scan 하나에 쓸 수 있는 시간이 10 ms입니다.

![Figure 7. 대규모 handheld 실험입니다. 위: 실시간으로 만든 지도(빨간색)를 캠퍼스 위성 사진에 겹친 것으로, 윤곽이 맞습니다. 가운데: 옆에서 본 지도이며 높이에 따라 색을 칠했습니다. 아래: trajectory(하늘색 선)가 함께 그려진 3D 장면이고, 오른쪽 아래 작은 그림은 출발점이자 도착점 부근을 확대한 것입니다. (논문 그림. 패널 설명은 우리의 해석이며, 논문 caption은 "Large-scale scene experiment"뿐입니다.)](fig5.jpg)

Figure 7이 결과입니다. 지도가 위성 사진과 겹치고, 도착점은 출발점에서 0.14 m 떨어져 있습니다. 이런 LiDAR를 지원하는 다른 방법인 LILI-OM은 100 Hz에서 feature를 너무 적게 찾아 이 sequence에서 실패합니다. 아래 표는 구성 요소별 평균 시간입니다.

| 구성 요소 | FAST-LIO (Intel) | FAST-LIO2 (Intel) | FAST-LIO2 (ARM) |
|---|---|---|---|
| 전처리 | 0.03 ms | 0.03 ms | 0.05 ms |
| Feature 추출 | 0.90 ms | 0 ms | 0 ms |
| State estimation | 0.99 ms | 1.66 ms | 4.75 ms |
| Mapping | 13.81 ms | 0.13 ms | 0.43 ms |
| 합계 | 15.83 ms | 1.82 ms | 5.23 ms |
| Scan당 사용한 점 수 | 447 | 756 | 756 |
| Thread 수 | 4 | 4 | 2 |

(FAST-LIO의 항목을 더하면 15.73 ms인데 논문 표에는 15.83 ms로 적혀 있습니다.)

표를 열 단위로 읽어 보겠습니다. Feature 추출을 없애면 0.9 ms를 아끼지만, filter에 들어가는 점이 늘어서(447개에서 756개로) state estimation 시간이 길어집니다. 그래서 odometry 부분은 FAST-LIO 1.92 ms, FAST-LIO2 1.69 ms로 거의 같습니다. 차이는 전부 mapping 줄에서 나옵니다. FAST-LIO는 현재 FoV 안의 지도 점을 꺼내 매 단계 static k-d tree를 새로 만들고, 평균 13.81 ms가 들어 10 ms 예산을 넘깁니다. FAST-LIO2의 삽입, box-delete, 균형 조정은 0.13 ms면 끝납니다.

![Figure 8. 위: 350 s 동안의 scan당 처리 시간이며 세로축은 log scale입니다. Intel에서 돌린 FAST-LIO(초록 원본, 파랑 평균)는 지도가 커지면서 몇 ms에서 약 40 ms까지 올라갑니다. FAST-LIO2는 Intel(하늘색 원본, 검정 평균)에서 몇 ms 수준, ARM(보라 원본, 빨강 평균)에서 약 5 ms로 평평합니다. 아래: 지도의 점 개수입니다. FAST-LIO2(주황 점선)는 끝에 약 2.2 × 10⁵개로 점을 더 많이 담고 있으면서도 더 빠릅니다. FAST-LIO(파랑)는 FoV 안의 점만 유지하므로 개수가 오르내립니다. (논문 그림. 값은 그래프에서 읽은 것입니다.)](fig6.jpg)

Figure 8을 보면 평균값이 진짜 문제를 가린다는 것을 알 수 있습니다. FAST-LIO의 시간은 지도 크기를 따라갑니다. k-d tree를 만드는 비용이 시야 안 지도 점 개수에 대해 O(n log n)이기 때문입니다. FAST-LIO2는 지도가 더 큰데도 시간이 거의 변하지 않습니다. 갱신 한 번이 O(log n)이기 때문입니다. ARM에서는 가끔 10 ms 주기를 넘기는데, 논문은 드물고 그 짧은 틈에는 controller가 IMU로 propagation한 state를 쓸 수 있으므로 문제가 없다고 설명합니다. Intel에서는 항상 주기 안에 끝납니다.

## 결과

**실험 구성.** 자료구조는 18개 sequence에서, 전체 시스템은 19개 sequence에서 평가하며, 모두 공개 데이터셋 5개에서 가져옵니다.

| 데이터셋 | LiDAR | IMU |
|---|---|---|
| lili (LILI-OM 논문) | Livox Horizon, solid-state, FoV 81.7° × 25.1°, 10 Hz | 6축, 200 Hz |
| utbm | Velodyne HDL-32E(왼쪽 것만 사용), 최고 50 km/h로 달리는 차량 | 6축, 100 Hz |
| ulhk | Velodyne HDL-32E, 도심, 움직이는 차량이 많음 | 9축, 100 Hz |
| nclt | Velodyne HDL-32E, 캠퍼스 로봇, 아주 긴 주행 | 9축, 50 Hz (LIO-SAM이 돌아가도록 100 Hz로 보간) |
| liosam (LIO-SAM 논문) | Velodyne VLP-16 | 9축, 1,000 Hz |

nclt sequence는 깁니다. 최대 111분, 6.6 km입니다. 컴퓨터는 1.8 GHz quad-core Intel i7-8550U와 8 GB RAM이 들어간 DJI Manifold 2-C UAV 보드입니다. FAST-LIO2는 Khadas VIM3 ARM 보드(2.2 GHz quad-core Cortex-A73, 4 GB RAM)에서도 돌립니다. Baseline은 LILI-OM, LIO-SAM, LINS이고, FAST-LIO2에 loop closure (루프 폐합)가 없으므로 baseline의 loop closure도 끕니다. 나머지 back-end 최적화는 그대로 둡니다. Metric은 두 가지입니다. Ground truth가 좋은 12개 sequence에서는 absolute translational error의 **RMSE**(ground truth 대비 위치 오차의 제곱평균제곱근)를, 출발점으로 돌아오는 7개 sequence에서는 **end-to-end error**(시작 추정 위치와 끝 추정 위치 사이 거리)를 구합니다. Ablation도 두 가지를 함께 돌립니다. 지도 크기 L을 600, 800, 1,000, 2,000 m로 바꾼 것과, FAST-LIO2 앞에 FAST-LIO의 feature 추출기(solid-state용)나 BALM의 feature 추출기(회전형용)를 붙인 "Feature" 버전입니다.

**자료구조.** 네 가지 자료구조를 모두 FAST-LIO2에 붙이고, 질의마다 이웃 5개를 찾는 조건으로 시간을 잽니다. 논문의 Figure 5는 패널이 두 개인데, 아래에 따로 나누어 실었습니다.

![Figure 5, 위 패널. 트리에 담긴 점 개수(log scale)에 따른 점 하나당 kNN search 시간입니다. ikd-Tree(진한 빨강)는 수백만 개까지 5 µs 근처를 유지합니다. nanoflann(노랑)은 비슷하지만 큰 크기에서 조금 높습니다. R*-tree(초록)는 트리가 커지면서 약 5 µs에서 10 µs 넘게 느려집니다. Octree(파랑)는 14–15 µs 근처로 약 세 배 느립니다. (논문 그림. 값은 그래프에서 읽은 것입니다.)](fig7.jpg)

![Figure 5, 아래 패널. 트리 크기에 따른 점 하나당 삽입 시간(downsampling 포함)입니다. 넷 모두 평균은 몇 µs 안쪽이고 octree가 가장 빠릅니다. 노란 nanoflann 곡선에는 여기서 최대 약 30 µs까지 솟는 spike가 있는데, 여러 k-d tree를 합치는 구조 때문입니다. nanoflann의 트리는 삭제한 점을 표시만 하므로 10⁷개를 넘어서까지 커진다는 점도 보입니다. (논문 그림. 값은 그래프에서 읽은 것입니다.)](fig8.jpg)

**Scan당 평균 시간: kNN search와 점진적 갱신 전체 (ms)**, 18개 중 세 sequence

| 자료구조 | utbm 1 | nclt 1 | lili 1 |
|---|---|---|---|
| **ikd-Tree** | **18.42** | **15.64** | **10.61** |
| nanoflann | 19.22 | 20.41 | 11.13 |
| Octree | 45.00 | 42.57 | 27.15 |
| R\*-tree | 26.50 | 30.14 | 14.44 |

**nclt 1에서의 내역 (scan당 ms)**

| 자료구조 | 점진적 갱신 | kNN search | 합계 |
|---|---|---|---|
| **ikd-Tree** | 1.14 | **14.50** | **15.64** |
| nanoflann | 1.59 | 18.83 | 20.41 |
| Octree | **0.99** | 41.58 | 42.57 |
| R\*-tree | 2.07 | 28.07 | 30.14 |

- **검색이 시간을 좌우합니다.** 모든 sequence에서 kNN search가 갱신보다 4–14배 오래 걸리므로, 검색이 가장 빠른 자료구조가 전체에서 이깁니다. 논문 Table III의 18개 sequence 모두에서 ikd-Tree의 검색 시간과 합계 시간이 가장 짧습니다. 갱신은 18개 중 16개에서 octree가 가장 빠르지만(우리가 센 값) 전체 결과에는 도움이 되지 않습니다.
- **중요한 것은 최악의 경우입니다.** nanoflann은 평균으로는 비슷해 보이지만 점을 실제로 지우지 않습니다. 그래서 트리가 utbm에서 6 × 10⁶개, nclt에서 10⁷개를 넘었고, ikd-Tree는 각각 2 × 10⁶개, 3.6 × 10⁶개였습니다. nanoflann의 가장 긴 갱신 한 번은 utbm sequence 7개에서 3 s, nclt sequence 3개에서 7 s를 넘었습니다. ikd-Tree의 가장 긴 갱신은 214.4 ms(nclt 2)였고 나머지 17개에서는 150 ms 미만이었습니다. Feedback 제어를 받는 로봇에게 3초 멈춤은 곧 사고입니다.

**정확도: absolute translational error (RMSE, m), 1부.** "—"는 그 데이터셋에서 돌릴 수 없다는 뜻이고(LIO-SAM은 utbm에 없는 자세 데이터가 필요함), "×"는 완전히 실패했다는 뜻입니다.

| Sequence | FAST-LIO2 | FAST-LIO2 (Feature) | LILI-OM |
|---|---|---|---|
| utbm 8 | 27.29 | 27.21 | 59.48 |
| utbm 9 | 51.6 | 53.81 | 782.11 |
| utbm 10 | 16.8 | 22.59 | 17.59 |
| ulhk 4 | 2.57 | 2.61 | **2.29** |
| nclt 4 | 8.71 | 8.5 | 317.77 |
| nclt 5 | 6.68 | 7.82 | 12.42 |
| nclt 6 | 20.96 | 20.57 | 260.76 |
| nclt 7 | 6.58 | 6.77 | 12.17 |
| nclt 8 | 30.08 | 31.17 | 276.74 |
| nclt 9 | 5.56 | 6.09 | 7.39 |
| nclt 10 | 16.29 | 16.61 | 328.87 |
| liosam 1 | 4.58 | 7.85 | 18.78 |

**RMSE (m), 2부**

| Sequence | LIO-SAM | LINS |
|---|---|---|
| utbm 8 / 9 / 10 | — / — / — | 48.17 / 54.35 / 60.48 |
| ulhk 4 | 3.52 | 3.11 |
| nclt 4 | 9461 | 65.95 |
| nclt 5 | 7.15 | 1051 |
| nclt 6 | × | 243.87 |
| nclt 7 | 22.26 | 378.99 |
| nclt 8 | 44.83 | 106.03 |
| nclt 9 | 7.43 | 11.13 |
| nclt 10 | 1077.5 | 2995.9 |
| liosam 1 | 4.75 | 880.92 |

(여기서 FAST-LIO2는 기본값인 1,000 m 지도입니다. utbm 8에서는 2,000 m 버전이 25.3 m로 가장 좋습니다.)

**End-to-end error (m)**

| Sequence | FAST-LIO2 | FAST-LIO2 (Feature) | 다른 방법: LILI-OM / LIO-SAM / LINS |
|---|---|---|---|
| lili 6 | < 0.1 | 0.20 | 0.80 / — / — |
| lili 7 | 1.63 | 3.89 | 4.13 / — / — |
| lili 8 | 17.39 | 21.99 | **15.60** / — / — |
| ulhk 5 | 0.39 | **0.32** | 1.84 / 0.83 / 0.90 |
| ulhk 6 | < 0.1 | < 0.1 | 7.89 / 2.88 / 6.92 |
| liosam 2 | < 0.1 | < 0.1 | 1.95 / < 0.1 / × |
| liosam 3 | 9.50 | 12.11 | 13.79 / **8.61** / 29.90 |

(lili 7에서는 600 m 버전이 1.37 m로 가장 좋습니다.)

**Scan당 처리 시간 (ms): FAST-LIO2**

| Sequence | 1,000 m (Intel) | Feature (Intel) | 1,000 m (ARM) |
|---|---|---|---|
| lili 6 | 12.56 | 15.35 | 45.58 |
| lili 7 | 17.61 | 21.13 | 65.89 |
| lili 8 | 15.31 | 18.37 | 57.29 |
| utbm 8 | 22.05 | 21.16 | 100.00 |
| utbm 9 | 25.44 | 17.46 | 91.05 |
| utbm 10 | 22.48 | 15.30 | 94.62 |
| ulhk 4 | 20.14 | 29.35 | 91.12 |
| ulhk 5 | 23.90 | 28.70 | 68.04 |
| ulhk 6 | 31.56 | 31.94 | 92.38 |
| nclt 4 | 15.72 | 19.98 | 69.09 |
| nclt 5 | 16.60 | 13.54 | 68.95 |
| nclt 6 | 15.84 | 14.72 | 66.64 |
| nclt 7 | 16.87 | 15.16 | 70.24 |
| nclt 8 | 14.25 | 7.94 | 57.03 |
| nclt 9 | 13.65 | 10.30 | 54.82 |
| nclt 10 | 21.79 | 20.62 | 89.65 |
| liosam 1 | 14.77 | 15.93 | 60.60 |
| liosam 2 | 11.47 | 19.68 | 45.27 |
| liosam 3 | 16.64 | 12.37 | 44.26 |

**Scan당 처리 시간 (ms): baseline, odometry + mapping**

| Sequence | LILI-OM | LIO-SAM | LINS |
|---|---|---|---|
| lili 6 | 68.95 + 58.46 | — | — |
| lili 7 | 40.01 + 83.71 | — | — |
| lili 8 | 61.80 + 79.11 | — | — |
| utbm 8 | 65.29 + 84.76 | — | 37.44 + 153.92 |
| utbm 9 | 68.94 + 97.90 | — | 38.82 + 154.06 |
| utbm 10 | 66.10 + 97.29 | — | 33.61 + 166.12 |
| ulhk 4 | 52.40 + 74.80 | 39.50 + 95.29 | 34.72 + 93.70 |
| ulhk 5 | 53.56 + 47.68 | 25.68 + 127.63 | 28.01 + 99.13 |
| ulhk 6 | 64.46 + 70.43 | 15.16 + 164.36 | 41.54 + 199.96 |
| nclt 4 | 62.49 + 98.46 | 13.38 + 184.03 | 46.43 + 188.40 |
| nclt 5 | 67.64 + 83.34 | 19.09 + 184.46 | 47.83 + 198.88 |
| nclt 6 | 76.10 + 133.25 | × | 54.48 + 195.31 |
| nclt 7 | 67.65 + 81.69 | 29.50 + 211.18 | 56.94 + 197.71 |
| nclt 8 | 53.54 + 57.54 | 16.30 + 163.09 | 53.53 + 144.95 |
| nclt 9 | 42.84 + 68.86 | 12.79 + 118.35 | 46.12 + 149.45 |
| nclt 10 | 82.92 + 130.96 | 23.13 + 324.62 | 83.12 + 252.68 |
| liosam 1 | 48.45 + 84.28 | 13.47 + 135.39 | 24.13 + 179.44 |
| liosam 2 | 42.58 + 99.01 | 13.09 + 154.69 | 20.71 + 160.66 |
| liosam 3 | 38.42 + 64.02 | 11.32 + 124.35 | 40.47 + 117.25 |

숫자를 읽는 법은 다음과 같습니다.

- **몇 개 sequence에서 가장 좋은가?** 논문 본문은 FAST-LIO2 또는 그 변형이 19개 sequence 가운데 18개에서 가장 좋다고 말합니다. 그런데 논문의 표를 직접 세어 보면 RMSE는 12개 중 11개(ulhk 4는 LILI-OM), end-to-end error는 7개 중 5개(lili 8은 LILI-OM, liosam 3은 LIO-SAM)여서 19개 중 16개입니다. 어느 쪽으로 세든 분명히 앞서 있고, 한 번도 무너지지 않습니다.
- **긴 주행에서는 다른 방법들이 무너집니다.** 긴 nclt sequence 여러 개에서 LILI-OM, LIO-SAM, LINS의 오차가 수백에서 수천 미터에 이릅니다. 저자들은 아주 긴 데이터에서 back-end 최적화(sliding window나 factor graph)가 실패하고, 그 뒤로는 drift하는 front end만 남기 때문이라고 설명합니다. LINS는 회전이 빠르고 feature가 적은 liosam 2에서도 실패합니다.
- **자기 데이터에서도 LIO-SAM이 이기지 못합니다.** liosam 1은 LIO-SAM 논문의 데이터라 그 방법에 맞게 잘 튜닝되어 있는데도 FAST-LIO2가 조금 더 낫습니다(4.58 m 대 4.75 m). 마찬가지로 LILI-OM은 자기 lili 데이터에서 sequence마다 튜닝했지만, FAST-LIO2는 모든 곳에서 설정 하나를 썼습니다.
- **대체로 direct 방식이 feature 방식보다 좋습니다.** 논문은 RMSE sequence 가운데 nclt 4와 nclt 6을 빼고는 direct 방식이 feature 버전을 이기며, 그 두 개에서도 차이가 아주 작다고 말합니다. 기본값 1,000 m와 비교하면 utbm 8도 아주 작은 차이의 예외입니다(27.29 m 대 27.21 m). 차이가 가장 뚜렷한 경우는 liosam 1(4.58 m 대 7.85 m), utbm 10(16.8 m 대 22.59 m), 그리고 end-to-end error의 lili 7(1.63 m 대 3.89 m)입니다. lili 7은 나무와 넓은 공터가 많아 feature 추출이 쓸모 있는 점을 많이 버리는 환경입니다.
- **지도 크기는 거의 영향이 없습니다.** L을 600 m에서 2,000 m까지 바꿔도 정확도와 시간이 거의 달라지지 않습니다. 논문은 같은 장소를 다시 방문할 때 지도가 크면 도움이 된다고 말하지만, 2,000 m를 넘으면 이득이 일정하지 않습니다. Drift가 쌓인 오래된 점과 잘못 매칭될 수 있기 때문입니다. 우리가 표를 읽은 바로는 기본값 1,000 m가 RMSE sequence 12개 중 9개에서 가장 좋거나 공동 1위여서, 이 데이터에서 "클수록 좋다"는 근거는 약합니다.
- **속도.** 논문은 전체 처리 시간(odometry + mapping)이 LILI-OM보다 8배, LIO-SAM보다 10배, LINS보다 6배 빠르다고 요약합니다. FAST-LIO2 파이프라인 전체의 시간이 LIO-SAM의 odometry 부분만의 시간과 비슷합니다. 논문은 다른 방법의 odometry 부분과 비교해도 "네 개를 빼고는" FAST-LIO2가 빠르다고 쓰지만, 표를 우리가 세어 보면 LIO-SAM의 odometry만으로도 더 빠른 sequence가 다섯 개(ulhk 6, nclt 4, nclt 9, liosam 1, liosam 3)입니다.
- **Feature 버전의 시간.** Feature 추출에 시간이 들지만 kNN search와 filter에 들어가는 점이 줄어들어서, 두 버전의 합계는 비슷하고 sequence에 따라 어느 쪽이 빠른지가 바뀝니다.
- **ARM.** Scan당 합계가 44–100 ms이므로 10 Hz 실시간을 만족하지만, 한 sequence(utbm 8, 100.00 ms)에서는 한계에 딱 걸립니다. 논문은 ARM 보드에서 10 Hz를 보인 LIO 시스템은 이전에 없었다고 말합니다.

**실제 환경에서의 강건성.** 아래 실험은 모두 Livox Avia를 100 Hz로, Manifold 2-C에서 기본 설정으로 돌렸습니다.

![Figure 9. Flip 실험입니다. (a) 전방을 향한 Livox Avia와 FPV 카메라를 단 280 mm quadrotor. (b) Flip 중 회전 때문에 흐려진 온보드 카메라 영상. (c) 3인칭 시점에서 본 flip으로, 여러 순간의 기체를 겹쳐 그렸습니다. (d) FAST-LIO2가 추정한 pose(흰 경로와 좌표축)이며, 비행 controller가 이 값을 feedback으로 썼습니다. (논문 그림)](fig9.jpg)

- **격한 비행 (Figure 9).** Quadrotor가 1.2 m 높이에서 hovering하다가 flip을 하고 다시 hovering으로 돌아옵니다. 이때 model predictive controller가 FAST-LIO2의 state를 feedback으로 받습니다. 50.8 s에서 51.2 s 사이 각속도는 평균 912°/s, 최대 1,198°/s입니다. FAST-LIO2는 scan당 평균 2.01 ms를 씁니다.
- **빠른 handheld 움직임.** 센서를 들고 육교 위를 앞뒤로 뛰어다닙니다. 속도는 최대 7 m/s, 각속도는 ±100°/s 안팎입니다. 81 m를 이동한 뒤 end-to-end error는 0.06 m 미만입니다.
- **항공 mapping (Figure 14).** 아래를 향한 Avia를 단 더 큰 UAV가 습지 공원 위를 30 m와 50 m 높이로 날고, LiDAR는 10 Hz로 돌립니다. LiDAR와 그 내장 IMU만 씁니다. 세 비행의 평균 처리 시간은 scan당 19.6, 23.9, 23.7 ms입니다. LILI-OM은 땅을 향한 LiDAR에서 feature를 너무 적게 찾아 세 번 모두 실패합니다. GPS 기록을 쓸 수 없어서 trajectory는 UAV의 GPS/IMU 항법 결과와 눈으로만 비교했습니다.

![Figure 14. 홍콩 습지 공원에서 실시간으로 만든 항공 지도입니다. 흰 선은 FAST-LIO2가 추정한 비행 경로입니다. (a), (b)는 30 m, (c)는 50 m 높이 비행입니다. (c)의 빨간 상자는 도로를 확대한 것으로, point cloud에 차선 표시와 연석이 보입니다. Feature 추출기라면 버렸을 미세한 구조입니다. (논문 그림)](fig10.jpg)

## 한계

- **Odometry만 합니다.** Loop closure도 전역 최적화도 없습니다. 이런 긴 주행(utbm은 최대 6.4 km)에서 RMSE가 2.6–52 m인 것은 odometry로서는 정상이고, 이 값을 localization 정확도로 읽어서는 안 됩니다.
- **비교 실험에서 loop closure를 껐습니다.** Odometry 기법과 비교하는 조건으로는 공정하지만, LIO-SAM과 LILI-OM은 원래 loop closure와 함께 쓰도록 설계된 시스템입니다. 또 LIO-SAM을 돌리기 위해 nclt의 IMU 데이터를 50 Hz에서 100 Hz로 보간해야 했고, 이것이 LIO-SAM에 불리했을 수 있습니다.
- **Filter는 과거를 고치지 않습니다.** 평면을 잘못 매칭하는 등의 이유로 갱신이 한 번 틀리면 그 결과가 state와 지도에 그대로 남습니다. Smoother나 factor graph는 나중에 바로잡을 수 있습니다. (우리의 관찰입니다.)
- **모든 것을 평면으로 봅니다.** Residual은 전부 이웃 5개로 만든 point-to-plane 거리입니다. 긴 복도 같은 degenerate 환경을 확인하는 장치가 없고, 논문도 그런 환경을 실험하지 않았습니다. (우리의 관찰입니다.)
- **정적인 세계를 가정합니다.** 움직이는 물체나 주차된 물체도 벽과 똑같이 지도에 들어갑니다. 움직이는 차량이 많은 ulhk에서도 FAST-LIO2는 잘 동작하지만, 그런 물체를 지우는 장치는 없습니다.
- **IMU와 점별 timestamp가 반드시 필요합니다.** LiDAR만으로 동작하는 대체 경로가 없고, deskewing에는 모든 점의 측정 시각이 필요합니다.
- **빠진 세부 사항과 평가.** kNN 거리 threshold, 수렴 threshold ε, 반복 횟수, 노이즈 covariance, 지도 이동 파라미터 γ와 R이 논문에 나와 있지 않습니다. Online extrinsic calibration은 state에 들어 있지만 그 정확도를 평가한 적이 없습니다. 항공 실험에는 정량적인 ground truth가 없습니다.

## 궁금할 만한 질문

**Q. LIO-SAM처럼 factor graph를 쓰지 않고 왜 Kalman filter를 쓰나요?**
Filter는 현재 state만 들고 있으므로, 로봇이 얼마나 오래 달렸든 갱신 한 번의 비용이 같습니다. 이 예측 가능성 덕분에 UAV 보드에서 100 Hz가 가능합니다. Iterated update가 이미 Gauss–Newton처럼 다시 선형화하므로, scan 하나 안에서는 optimizer만큼 정확합니다. 잃는 것은 예를 들어 loop closure 뒤에 과거 state를 고치는 능력입니다. 논문의 답은 odometry를 충분히 좋게 만들어, 많은 용도에서 back end가 필요 없게 하는 것입니다.

**Q. Raw point를 쓰는데 왜 feature 기반 방식보다 느리지 않나요?**
논문에 근거한 이유가 세 가지입니다. 시간 방향으로 점 4개 중 1개만 남기고 지도는 0.5 m 정육면체마다 점 하나로 유지하므로, 점 개수가 적당한 수준에 머뭅니다(100 Hz 실험에서 scan당 756개, FAST-LIO의 feature는 447개). Gain 식 덕분에 filter 비용이 점 개수에 비례합니다. 그리고 feature 추출에 드는 0.9 ms를 아낍니다. 100 Hz 실험에서 odometry 시간은 FAST-LIO2 1.69 ms, feature 기반 FAST-LIO 1.92 ms였습니다.

**Q. Handheld 실험은 scan당 1.82 ms인데 benchmark는 왜 scan당 12–32 ms인가요?**
Scan이 다릅니다. Handheld 실험은 Livox Avia의 10 ms scan을 쓰고, benchmark는 16채널과 32채널 회전형 LiDAR의 100 ms scan(10 Hz)을 쓰며, 후자에 점이 훨씬 많습니다. 논문은 benchmark의 scan당 점 개수를 밝히지 않으므로 이것은 우리의 해석입니다. 두 숫자 모두 각자의 scan 주기(10 ms, 100 ms) 안에 충분히 들어옵니다.

**Q. 긴 복도나 특징 없는 주차 통로에서는 어떻게 되나요?**
논문은 실험하지 않았습니다. 갱신 식을 보면 답은 분명합니다. 모든 평면의 법선이 복도와 수직이면, pose가 복도를 따라 미끄러져도 residual이 변하지 않으므로 그 방향의 gain이 0이 되고, 복도 방향 위치는 IMU 적분에서만 나옵니다. 이 값은 accelerometer bias 때문에 시간의 제곱에 비례해 drift합니다. Degeneracy 검출 장치도 없고, 휠 속도 같은 다른 정보도 state에 들어오지 않습니다. 이후 시스템들이 바로 이 부분을 보강했습니다.

**Q. 일반 k-d tree를 background thread에서 다시 만들면 되지 않나요?**
FAST-LIO가 대략 그 일을 foreground에서 했고, 지도가 커지면서 mapping 시간이 수십 ms로 늘었습니다(Figure 8). Background로 옮겨도 O(n log n) 비용은 그대로이고, 새 트리를 만드는 동안 추가되는 scan이 트리에 빠지므로 registration이 오래된 지도를 쓰게 됩니다. ikd-Tree는 치우친 sub-tree만 다시 만들고, operation logger가 놓친 갱신을 다시 적용하므로 검색은 항상 모든 점을 봅니다.

**Q. Online LiDAR–IMU extrinsic calibration은 믿을 만한가요?**
State에 들어 있고 filter가 갱신하므로 작은 오차에는 적응합니다. 그러나 논문은 추정된 extrinsic 값이나 수렴 속도를 보고하지 않고, 언제 관측 가능한지도 말하지 않습니다(여러 방향의 회전이 필요합니다). 주로 평지를 달리는 차량에서는 좋은 offline calibration을 대신하는 것이 아니라 그 주변을 미세 조정하는 기능으로 보는 것이 맞습니다. (우리의 해석입니다.)

**Q. 직접 돌려 보려면 무엇이 필요한가요?**
점마다 timestamp를 주는 LiDAR driver, IMU(Livox 센서의 내장 IMU면 충분), 초기 extrinsic, 그리고 hku-mars GitHub의 공개 코드가 필요합니다. 논문의 설정은 6단계 끝에 정리한 기본값입니다. 논문 숫자로 판단하면 quad-core 노트북급 CPU에서 작은 solid-state LiDAR는 scan당 몇 ms, 10 Hz 32채널 회전형 LiDAR는 15–30 ms 정도를 예상할 수 있습니다.

## 실전 관점

**주차 스택에서의 위치.** 차량 온보드 컴퓨터에서 가장 먼저 시도해 볼 LiDAR-inertial front end입니다. 주차장에는 바닥, 천장, 기둥, 벽처럼 평면이 많고, 이 논문의 측정 모델이 바로 그런 환경에 맞습니다. 계산량이 적어서 CPU를 planning에 남겨 줄 수 있고, LA3T\*(T-ASE 2025) 같은 실시간 sampling 기반 planner는 주기 안에 남는 1 ms도 쓸모가 있습니다. 지도는 ikd-Tree 하나일 뿐이므로, 미리 만든 주차장 지도를 불러와 그 안에서 localization만 하도록 바꾸는 일도 크지 않아 보입니다(우리의 판단이며 논문에서 한 일은 아닙니다). 자동 발레 주차에 잘 맞는 구성입니다.

**실제 차에서 문제가 될 부분.**

- **Wheel odometry가 없습니다.** State에 휠 입력이 없습니다. 휠 속도를 차체 속도 측정값으로 넣고, nonholonomic pseudo-measurement(차체의 횡방향 속도와 수직 속도가 0)를 더하면 H에 행을 추가하는 방식으로 iterated update에 그대로 넣을 수 있습니다.
- **Degenerate한 통로.** 긴 통로에서는 point-to-plane residual이 통로 방향 위치에 대해 아무 정보도 주지 않습니다(5단계의 1차원 예시). 남는 정보는 IMU 예측뿐인데 IMU 예측은 몇 초 안에 drift합니다. 휠 측정값이 꼭 필요한 곳이 바로 여기입니다.
- **지도 해상도.** l = 0.5 m이면 지도에는 한 변 0.5 m 정육면체마다 점이 하나만 남습니다. 그런 점 5개로 맞춘 평면은 폭이 1 m를 넘습니다. 기둥, 연석, 주차 스토퍼는 그보다 작으므로 실내에서는 l을 더 작게 잡아야 합니다(우리의 판단).
- **주차된 차.** 주차된 차는 정적인 구조물로 지도에 들어갑니다. 다음에 왔을 때 차가 있던 칸이 비어 있으면 filter가 설명할 수 없는 불일치가 생깁니다.
- **경사로와 여러 층짜리 주차장.** 지도는 한 변 1,000 m 정육면체 하나이고 층 개념이 없습니다. 거의 똑같은 층이 이어지는 나선형 경사로에서는 drift가 커지면 다른 층의 평면과 잘못 매칭될 수 있습니다. (우리의 우려이며 논문에서 실험하지 않았습니다.)

**일주일 안에 해 볼 실험.** 주차장에서 기록한 데이터 하나에 대해 FAST-LIO2, KISS-ICP, LIO-SAM(loop closure를 끈 상태)을 온보드 컴퓨터에서 돌립니다. 도착 지점 drift와 scan당 처리 시간을 비교합니다. 그다음 FAST-LIO2의 filter에 휠 속도를 이용한 속도 갱신을 추가하고, 직선 통로와 경사로에서 drift가 어떻게 달라지는지 측정합니다. Scan마다 HᵀR⁻¹H의 고유값도 기록합니다. 작은 고유값이 degenerate한 통로를 직접 알려 줍니다.

**논문 아이디어.** 오래 쓸 수 있는 주차장 지도입니다. ikd-Tree에는 이미 box-wise delete가 있습니다. 여기에 free space 검사를 결합하면 떠난 차를 지도에서 지울 수 있고, 며칠이 지나도 prior map을 그대로 쓸 수 있습니다. "반복해서 방문하는 실내 주차장을 위한, 변화를 반영하는 LiDAR-inertial localization"은 실제 차량으로 바로 검증할 수 있는 구체적인 주제입니다.

**2026년의 독자가 가져갈 것.** 병목은 수식이 아니라 자료구조에 있는 경우가 많습니다. 잘 만든 iterated Kalman filter는 graph 기반 odometry와 같은 수준의 정확도를 훨씬 적은 계산량으로 낼 수 있습니다. 손으로 튜닝하던 모듈(여기서는 feature 추출)을 없애면 정확도와 범용성이 함께 좋아질 수 있습니다. 그리고 제어 루프 안의 로봇이 느끼는 것은 평균 지연이 아니라 최악의 지연입니다. 지금 쓰이는 LIO 시스템 가운데 FAST-LIO2에서 갈라져 나온 것이 많으므로 내부 구조를 알아 둘 가치가 있습니다.

## 용어 정리

- **Direct registration**: edge나 plane feature를 먼저 뽑지 않고 raw point를 지도에 바로 맞추는 방식.
- **Point-to-plane residual**: scan의 점과, 그 점의 최근접 지도 점들에 맞춘 작은 평면 사이의 거리.
- **Iterated Kalman filter**: 다시 선형화하며 수렴할 때까지 갱신을 반복하는 Kalman filter. Prior가 붙은 Gauss–Newton과 같습니다.
- **ikd-Tree**: 점 삽입, box-wise delete, on-tree downsampling을 지원하고, 두 번째 thread에서 부분적으로 re-balancing하는 incremental k-d tree.
- **Lazy delete**: 점이나 sub-tree에 삭제 표시만 해 두고, 다음 rebuild 때 실제로 제거하는 방식.
- **Backward propagation**: IMU 데이터로 scan의 각 점을 scan 종료 시각 기준으로 옮기는 과정(deskewing).
- **Solid-state LiDAR**: 회전하는 헤드가 없는 LiDAR. 대개 FoV가 좁고 scan 패턴이 반복되지 않습니다.
- **End-to-end error**: 출발점으로 돌아오는 경로에서 시작 추정 위치와 끝 추정 위치 사이의 간격.
