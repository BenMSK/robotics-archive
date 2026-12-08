> **TL;DR** Kinematic-ICP는 평평한 바닥을 달리는 바퀴 로봇을 위한 LiDAR odometry입니다. Wheel odometry에서 출발하고, ICP가 이를 고칠 때는 unicycle이 움직일 수 있는 두 가지, 즉 전후진과 회전으로만 고치게 합니다. 그래서 추정값이 옆이나 위로 튀는 일이 없습니다. Wheel odometry가 scan과 이미 얼마나 잘 맞는지를 보고 자동으로 세기를 정하는 regularizer가 있어서, 특징 없는 통로에서는 바퀴가 잰 이동 거리를 그대로 둡니다. 7개 테스트 sequence 모두에서 상대 오차가 가장 낮고(창고 세 곳에서 0.39–0.53%, 같은 곳에서 가장 좋은 fusion baseline은 0.61–0.85%), CPU core 하나에서 100 Hz로 돕니다.

| 한눈에 보기 | |
|---|---|
| **과제** | 3D LiDAR와 wheel encoder를 단 바퀴 로봇이 평면 위를 움직일 때의 odometry |
| **입력 → 출력** | LiDAR scan + 상대 wheel odometry + LiDAR-base calibration → odometry frame에서의 평면 로봇 pose |
| **핵심 아이디어** | ICP가 자유로운 6-DoF pose 대신 unicycle 모델의 "제어량" 보정 두 개(Δx, Δθ)를 풀게 하고, Δx에 1/β의 penalty를 겁니다. β는 wheel odometry 초기값에서의 scan 불일치입니다 |
| **실험 환경** | Dexory 창고 로봇으로 창고 3곳(464 m, 4,120 m, 9,500 m), Clearpath Husky로 캠퍼스 3회와 공원 1회 |
| **대표 결과** | RPE는 7개 중 7개, ATE는 7개 중 4개 sequence에서 최고. Warehouse Small에서 RPE 0.53%, ATE 0.26 m (Fuse는 0.61%, 0.40 m) |
| **코드** | 공개: github.com/PRBonn/kinematic-icp (논문 결과는 tag v0.0.1로 재현 가능) |

## 왜 이 논문인가

높이 12 m, 무게 500 kg의 재고 조사 로봇이 창고 통로를 달립니다. 양쪽에는 100 m 내내 똑같이 생긴 랙이 서 있습니다. Wheel encoder는 얼마나 굴러갔는지를 정확히 알려 주지만 heading은 바닥 이음매를 지날 때마다 조금씩 틀어지고, 긴 주행이 끝날 즈음에는 반듯하게 왕복한 경로의 wheel odometry 궤적이 실뭉치처럼 엉켜 있습니다(Figure 1 왼쪽). LiDAR odometry가 이것을 바로잡아 줘야 합니다. 그런데 표준적인 LiDAR odometry는 여기서 오히려 더 나쁩니다. 랙이 어디서나 똑같이 보여서 scan matching이 통로를 따라 미끄러지고, 옆으로 1 cm 이동하거나 z 방향으로 튀는 것처럼 무거운 바퀴 로봇이 할 수 없는 작은 움직임까지 보고합니다.

![Figure 1 (아래 절반). 왼쪽: 창고 주행의 wheel odometry 원본입니다. 국소적으로는 매끄럽지만 heading drift 때문에 경로가 엉킵니다. 가운데: Kinematic-ICP는 LiDAR scan과, 미지수가 Δx와 Δθ 두 개인 unicycle 모델을 씁니다. 오른쪽: 보정된 약 10 km의 trajectory로, 통로를 왕복한 경로가 또렷하게 보입니다. (논문 그림)](fig1.jpg)

"창고"를 "지하 주차장"으로 바꿔도 거의 그대로 성립합니다. 평평한 바닥, 길고 반복적인 통로, 차에 달린 wheel encoder, 옆으로 움직일 수 없는 차량이 모두 같습니다. Bonn의 KISS-ICP 팀과 창고 로봇 회사 Dexory가 함께 쓴 이 논문은 이 조건들을 모두 활용하도록 ICP를 가장 적게 고치는 방법을 보여 줍니다. Factor graph도, IMU도, filter도 없습니다. ICP update의 수식 몇 줄만 바뀌고, 실제 운영 중인 로봇들에 배포되어 있습니다. Motion model을 scan matching **옆**이 아니라 **안**에 넣는 방법을 배우기에 좋은 논문입니다.

## 먼저 알아둘 것

- **Wheel odometry.** 바퀴 회전수를 세면 각 바퀴가 굴러간 거리를 알 수 있고, 좌우 거리로부터 전진량과 회전량을 얻습니다. 매끄럽고 높은 주기로 얻을 수 있지만 작은 오차(미끄러짐, 바퀴 마모, 요철)가 쌓이고, 특히 heading에서 심합니다. Heading이 1° 틀리면 100 m 뒤에는 옆으로 1.7 m 벗어납니다.
- **Point-to-point ICP와 KISS-ICP.** ICP는 새 scan을 지도에 맞추기 위해 두 단계를 반복합니다. Scan point마다 가장 가까운 지도 point를 찾고, 거리가 줄어들도록 scan을 움직입니다. KISS-ICP는 이를 바탕으로 한 최소한의 LiDAR odometry입니다. Scan의 motion distortion을 없애고(de-skewing), voxel grid로 point를 줄이고, voxel grid에 담아 둔 local map에 정합한 뒤, 정합된 scan을 지도에 추가합니다. 보통은 자유로운 6-DoF pose를 추정합니다.
- **Unicycle 모델.** 바퀴 로봇의 가장 단순한 모델입니다. Heading 방향으로 전진하거나 후진할 수 있고 회전할 수 있으며, 그 밖의 움직임은 없습니다. 옆으로 미끄러지지 못합니다. 한 step은 이동 거리 Δx와 회전 Δθ 두 숫자로 표현됩니다. Differential drive 로봇이 이 모델을 따르고, 다른 플랫폼도 대부분 이에 가깝습니다.
- **Nonholonomic constraint (비홀로노믹 구속).** "옆으로 움직일 수 없다"를 가리키는 용어입니다. 로봇은 바닥 위의 어떤 pose에도 갈 수 있지만, 주차하는 차처럼 전진과 회전을 이어 붙여야만 갈 수 있습니다.
- **Degeneracy (퇴화)와 regularization (정규화).** 특징 없는 복도에서는 로봇이 복도 방향으로 얼마나 움직였는지를 scan이 알려 주지 않습니다. 최적화가 그 방향으로 평평해져서 노이즈가 답을 정합니다. Regularizer는 데이터가 아무 말도 못 할 때 답을 믿을 만한 기본값 쪽으로 끌어당기는 추가 penalty 항입니다.

![Figure 1 (위 절반). 두 실험 플랫폼. 왼쪽: Hesai XT32 LiDAR를 단 4륜 skid-steer 로봇 Clearpath Husky A200. 오른쪽: 랙 사이에 서 있는 Dexory 창고 로봇으로, 위로 늘어나는 타워가 달려 있습니다. (논문 그림)](fig2.jpg)

## 문제

논문의 출발점은 ICP가 원래 정적인 3D 형상을 정합하려고 만든 알고리즘이라는 점입니다. ICP는 센서를 싣고 다니는 기계에 대해 아무것도 모릅니다. 바퀴 로봇에서는 이 때문에 두 가지 문제가 생깁니다. 물리적으로 불가능한 움직임이 나오고, 기하 구조가 모호할 때 막아 줄 장치가 없습니다.

| 접근 | 동작 방식 | 한계 |
|---|---|---|
| Wheel odometry만 사용 | Encoder 값을 적분 | 매끄럽고 kinematics에 맞지만 drift합니다. 가장 큰 창고 run에서 절대 오차가 108.11 m입니다 |
| LiDAR만 쓰는 ICP (KISS-ICP) | 자유로운 6-DoF scan-to-map 정합 | Kinematics를 무시합니다. 반복적이고 특징 없는 통로에서 sparse한 센서를 쓰면 무너집니다(Warehouse Small에서 상대 오차 59.70%) |
| Wheel odometry를 초기값으로 주는 ICP (WO + 3D 또는 2D KISS-ICP) | 같은 ICP에 더 좋은 출발점. 2D 버전은 pose를 평면으로 제한 | Optimizer는 여전히 자유롭게 미끄러지고 떨립니다. Trajectory가 휘고 매끄럽지 않습니다 |
| LiDAR odometry와 wheel odometry를 나중에 fusion (EKF, fixed-lag smoother) | 추정기 두 개와, 이를 합치는 세 번째 블록 | 잘 동작하지만 단계가 하나 더 있어서 CPU, 메모리, 지연이 늘어납니다(논문 측정으로 Fuse는 약 10 Hz) |
| Ground segmentation으로 평면 가정 (LeGO-LOAM과 후속 연구) | 지면을 추출해 지면 정렬과 평면 운동을 차례로 추정 | 평면인 **환경**을 모델링할 뿐이고, 추정한 움직임이 플랫폼이 할 수 있는 움직임에 묶이지는 않습니다 |

설계 뒤에는 요구 사항이 하나 더 있습니다. 로봇 소프트웨어의 통상적인 규약(논문이 인용하는 REP-105)에서 odometry frame의 pose는 drift해도 되지만 점프 없이 매끄럽게 변해야 합니다. Controller가 이 값을 받아 쓰기 때문입니다. 가끔 pose를 옆으로 몇 cm씩 옮기는 ICP는 이 기대를 어깁니다.

## 핵심 아이디어

**ICP가 pose를 움직이게 두지 않고 제어량을 움직이게 합니다.** 표준 ICP는 "어떤 6-DoF 보정이 scan을 가장 잘 맞추는가"를 묻습니다. Kinematic-ICP는 "조금 더 전진하고 조금 더 회전하는 추가 주행 중 어떤 것이 scan을 가장 잘 맞추는가"를 묻습니다. 답이 무엇이든 보정된 pose는 로봇이 실제로 주행해서 갈 수 있는 pose입니다.

여기에 두 가지 선택이 더해져 방법이 완성됩니다.

1. **바퀴에서 출발합니다.** Scan마다 wheel odometry가 초기값을 줍니다. ICP는 작은 보정만 찾으면 됩니다.
2. **거리는 바퀴를, heading은 LiDAR를 믿습니다.** 보정의 전진 성분 Δx에 penalty를 걸고, penalty의 세기는 wheel odometry 초기값이 지도와 이미 얼마나 잘 맞는지를 보고 scan마다 자동으로 정합니다.

**비유.** 녹화된 주행 기록을 다듬는다고 해 봅시다. 한 가지 방법은 지도 위의 차 아이콘을 마우스로 잡고 그림이 더 좋아 보이는 곳으로 끌어다 놓는 것입니다. 이러면 차를 옆으로 밀어 벽 속에 넣을 수도 있고 도로 위에 띄울 수도 있습니다. 다른 방법은 주행을 다시 재생하면서 페달과 핸들을 조금씩 건드리는 것입니다. 두 번째 방법으로 나온 결과는 모두 실제로 일어날 수 있었던 주행입니다. Kinematic-ICP는 페달과 핸들로 주행을 고칩니다.

| | 표준 ICP odometry | Kinematic-ICP |
|---|---|---|
| Scan당 미지수 | 6개 (3D 병진과 회전) | 2개 (전진 Δx, 회전 Δθ) |
| 초기값 | 등속 가정 또는 없음 | Wheel odometry |
| 옆 방향, 수직 방향 보정 | 가능 | 구조상 불가능 |
| 특징 없는 통로에서 | 통로를 따라 미끄러짐 | 바퀴가 잰 거리를 유지하고 heading을 바로잡음 |
| Wheel odometry와의 결합 | 별도의 fusion 단계 (EKF, smoother) | ICP update 안에서 직접 |

## 작동 방식

```flow
1. Scan 준비 | De-skew하고 voxel로 줄인 뒤 LiDAR-base calibration으로 point를 로봇 body frame으로 옮깁니다.
2. 바퀴로 예측 | 초기값 = 이전 pose에 상대 wheel odometry를 합성한 것.
3. Point 매칭과 cost 계산 | Scan point마다 local voxel-grid map에서 가장 가까운 point와 짝을 짓습니다. Cost는 거리 제곱의 평균입니다.
4. Unicycle 보정 풀기 | 미지수 두 개(Δx, Δθ)의 least squares를 풀고, 결과를 body frame의 짧은 호로 적용합니다.
5. 자동 가중치로 regularization | Penalty Δx² / β를 더합니다. β는 wheel odometry 초기값에서의 cost이고 scan마다 계산합니다.
6. 반복과 지도 갱신 | 수렴할 때까지 매칭과 풀이를 반복한 뒤, 정합된 scan을 줄여서 지도에 추가합니다.
```

### 1단계: Scan 준비

들어오는 point cloud P는 센서 frame 기준입니다. KISS-ICP와 마찬가지로 de-skew(scan 전체를 한 순간에 찍었다면 있었을 위치로 point를 옮김)와 voxel downsampling을 합니다. 그다음 extrinsic calibration C, 즉 로봇 몸체에 대한 LiDAR의 고정 pose를 써서 **body frame**의 point cloud S로 변환합니다.

이 마지막 과정은 일반적인 LiDAR odometry에서보다 훨씬 중요합니다. 센서 중심 방법은 LiDAR의 움직임만 추정하면 되고 바퀴가 어디에 있는지는 신경 쓰지 않습니다. Kinematic-ICP는 **로봇 base**의 움직임을 추정합니다. "전진"과 "회전"이 의미를 갖는 frame이 base이기 때문입니다. 논문도 LiDAR-base calibration이 필수라고 명시합니다.

### 2단계: 바퀴로 예측

```
T̂_t = T_(t−1) · O_t          (Eq. 1)
```

T_(t−1)은 이전 pose 추정값, O_t는 그 뒤로 wheel odometry가 보고한 상대 움직임, T̂_t는 새 pose의 초기값입니다. Scan 한 주기(10 Hz에서 0.1초) 동안의 wheel odometry는 아주 정확하므로 초기값은 이미 정답에 가깝습니다.

### 3단계: Point 매칭과 cost 계산

Body frame의 scan point s가 지도 point q와 매칭되었을 때, pose T에서의 residual은 남아 있는 3D 차이이고 cost는 모든 매칭에 대한 residual 길이 제곱의 평균입니다.

```
r(T) = T·s − q                                     (Eq. 2)
χ(T̂_t) = (1 / |C|) · Σ (매칭 전체) ‖ r(T̂_t) ‖²      (Eq. 3)
```

C는 최근접 이웃 매칭의 집합이고 |C|는 그 개수입니다. 풀어 쓰면, scan을 추정한 pose에 놓고 각 point와 지도 속 짝 사이의 거리 제곱을 평균한 값입니다. ICP는 이 cost를 줄이는 작은 보정 Δu를 찾고(Eq. 4), 다시 매칭하고, 이를 반복합니다.

### 4단계: Unicycle 보정 풀기

여기서부터 KISS-ICP와 달라집니다. 보정 Δu는 다음과 같이 적용됩니다.

```
T̂_t ⊞ Δu = T̂_t · Exp( f(Δu) )          (Eq. 5)
```

`f`는 **integrated kinematic model**입니다. N개의 "적분된 제어 입력"을 6-DoF 움직임으로 바꾸고, Exp가 그 움직임 벡터를 강체 변환으로 바꿉니다. 변환을 오른쪽에 곱하므로 보정은 초기값 pose에서의 로봇 자신의 frame으로 표현됩니다. "바퀴가 생각하는 현재 위치에서 이만큼 더 주행하라"는 뜻입니다.

Unicycle에서는 Δu = (Δx, Δθ), 즉 직선 변위와 각 변위이고 f는 다음과 같습니다.

```
f(Δu) = ( Δx · sin(Δθ) / (Δθ + ε),
          Δx · (1 − cos(Δθ)) / (Δθ + ε),
          0, 0, 0,
          Δθ )                              (Eq. 6)
```

앞의 두 성분은 Δθ만큼 회전하면서 길이 Δx의 호를 따라 주행했을 때 도착하는 위치입니다. 앞으로 Δx·sin(Δθ)/Δθ, 옆으로 Δx·(1 − cos(Δθ))/Δθ입니다. 0 세 개는 z, roll, pitch이고 절대 보정하지 않습니다. 마지막 성분은 yaw입니다. ε은 Δθ = 0일 때 0으로 나누는 것을 막는 아주 작은 상수이고, 그 극한에서 호는 길이 Δx의 직선이 됩니다.

숫자로 확인해 보겠습니다. Δx = 0.10 m, Δθ = 0.2 rad(11.5°)이면 앞으로 0.10 × 0.1987 / 0.2 = 0.0993 m, 옆으로 0.10 × 0.0199 / 0.2 = 0.0100 m입니다. 완만한 좌회전 호입니다. 옆으로 간 1 cm는 자유 변수가 아니라 주행하면서 회전한 결과입니다.

논문의 설명 가운데 두 가지를 기억해 둘 만합니다.

- **모델이 묘사하는 것은 로봇이 아니라 보정입니다.** 두 scan 사이의 실제 움직임은 wheel odometry에서 옵니다. `f`는 그 위에 얹는 보정의 형태만 정합니다. 그래서 `f`의 kinematic model이 실제 구동 방식과 달라도 됩니다. Differential drive인 Dexory 로봇과 skid-steer인 Husky에 같은 unicycle 보정을 씁니다. 저자들은 대부분의 바퀴 로봇, humanoid, 심지어 배에도 폭넓게 적용할 수 있다고 덧붙입니다.
- **다른 모델도 같은 자리에 넣을 수 있습니다.** 이 틀은 N개의 제어량을 6-DoF 움직임으로 바꾸는 어떤 `f`든 받습니다. 논문에서 구현하고 실험한 것은 unicycle뿐입니다.

**Jacobian.** Least squares를 풀려면 각 residual이 Δu에 따라 어떻게 변하는지 알아야 합니다. Chain rule을 쓰면 두 부분의 곱입니다.

```
J = J_icp · J_kinematic
J_icp = R̂_t · [ I   −[s]× ]          (3 × 6)
J_kinematic = ∂f/∂Δu (Δu = 0에서)     (6 × 2)   (Eq. 7, 8)
```

J_icp는 일반적인 ICP Jacobian입니다. R̂_t는 초기값 pose의 회전, I는 단위행렬(병진은 point를 그대로 옮김), [s]×는 point의 skew-symmetric 행렬(회전은 point를 거리에 비례해 옮김)입니다. Unicycle의 J_kinematic은 6 × 2 행렬이고 첫 열이 (1, 0, 0, 0, 0, 0), 둘째 열이 (0, 0, 0, 0, 0, 1)입니다. Δx는 전진 방향에만, Δθ는 yaw에만 들어갑니다.

Point s = (s_x, s_y, s_z) 하나에 대해 곱해 보겠습니다. 간단히 로봇 heading이 지도의 x축과 나란하다고 하면 Δx 열은 (1, 0, 0), Δθ 열은 (−s_y, s_x, 0)입니다. 10 m 앞, 왼쪽 2 m에 있는 point는 0.01 rad 회전에 (−0.02, 0.10, 0) m만큼 움직이고, 0.05 m 전진 보정에는 (0.05, 0, 0) m만큼 움직입니다. 먼 point일수록 yaw에 크게 반응합니다. LiDAR가 heading을 잘 잡는 이유입니다.

실용적인 결론은 이렇습니다. 매칭 하나가 미지수 **두 개**에 대한 방정식 세 개를 주고, iteration마다 풀어야 하는 system이 6 × 6이 아니라 2 × 2입니다.

### 5단계: 자동 가중치로 regularization

논문은 바퀴 로봇에 비대칭이 있다고 말합니다. Encoder는 "병진은 믿을 만하게 추정하지만 회전은 덜 믿을 만한 경우가 많습니다". 미끄러짐, 마모, 고르지 않은 바닥 때문입니다. 따라서 LiDAR 보정은 주로 회전을 맡고 바퀴가 잰 병진은 건드리지 않는 편이 좋습니다. "직선의 특징 없는 복도"나 "좁은 통로를 지나 처음 보는 공간으로 들어갈 때" 같은 degenerate한 장면에서 특히 그렇습니다.

이상적인 cost는 추정값의 병진이 wheel odometry 초기값에서 벗어난 정도에 penalty를 더한 것입니다.

```
S(T̂_t) = χ(T̂_t) + (1/β_t) · ‖ Log_t( T_(t−1) · O_t · T̂_t⁻¹ ) ‖²          (Eq. 9)
```

괄호 안의 곱은 wheel odometry 초기값과 현재 추정값 사이의 차이 D_t이고, Log_t는 그 병진 부분을 꺼냅니다. 이 식은 비선형성이 심해서, 논문은 보정 자체의 전진 성분에 거는 penalty로 바꿉니다.

```
G(T̂_t ⊞ Δu) = χ(T̂_t ⊞ Δu) + (1/β_t) · Δx²          (Eq. 10)
```

풀어 쓰면, scan을 맞추되 전후진 보정을 할 때마다 값을 치르라는 뜻입니다. Δθ에는 penalty가 전혀 없습니다. β_t가 그 값을 정합니다. β가 작으면 Δx가 비싸고(바퀴를 믿음), β가 크면 Δx가 쌉니다(LiDAR를 믿음).

논문은 β를 손으로 맞추지 않고 scan마다 계산합니다.

```
β_t = χ( T_(t−1) · O_t )          (Eq. 11)
```

보정하기 전, wheel odometry 초기값에서 Eq. 3을 계산한 값입니다. Wheel odometry가 LiDAR 데이터와 얼마나 일관되는지를 잽니다.

- 바퀴와 LiDAR가 일치하면(초기값에 놓은 scan이 이미 지도와 잘 맞으면) β가 작고 1/β가 커서 Δx가 0 근처에 묶입니다.
- 둘이 어긋나면(바퀴 미끄러짐, 요철) β가 커져 penalty가 약해지고 LiDAR가 병진을 고칠 수 있습니다.

숫자를 넣어 보면, 초기값에서 point 거리의 RMS가 5 cm일 때 β = 0.05² = 0.0025이고 penalty 가중치는 400입니다. RMS가 30 cm이면 β = 0.09, 가중치는 약 11로 36배쯤 약해집니다.

다음 두 가지는 논문의 서술이 아니라 우리의 해석입니다. 첫째, Eq. 10의 penalty는 iteration마다의 step에 걸리므로 바퀴 값에 단단히 묶는 것이 아니라 전진 방향의 damper처럼 동작합니다. Scan이 여러 iteration에 걸쳐 계속 요구하면 추정값은 여전히 움직일 수 있습니다. 둘째, β가 복도를 **검출**하는 것은 아닙니다. 복도에서 잘 동작하는 이유는 더 단순합니다. 데이터가 Δx에 대해 아무 말도 못 할 때는 penalty가 조금만 있어도 Δx가 0에 머물고, 작은 β는 큰 penalty를 줍니다.

### 6단계: 반복과 지도 갱신

수렴할 때까지 매칭과 풀이를 반복해 새 pose T_t를 얻습니다. 그다음 정합된 scan을 downsampling해서 지도에 추가합니다. 논문은 10 Hz 센서를 쓰는 전체 시스템이 CPU core 하나에서 100 Hz로 돈다고 보고하고, LiDAR odometry를 먼저 계산한 뒤 fusion하는 방식보다 CPU와 메모리를 덜 쓴다고 설명합니다.

## 예시로 따라가기

**1부. 통로에서의 scan 하나.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 로봇이 두 랙 사이를 직진합니다. 두 scan 사이에 wheel odometry는 0.100 m 전진, 회전 없음을 보고합니다. 실제로는 바닥 이음매에서 yaw가 0.004 rad 틀어졌습니다.

| 단계 | 일어나는 일 | 숫자 |
|---|---|---|
| 예측 | 초기값 = 직전 pose에서 0.100 m 직진 | Heading이 0.004 rad 틀려 있음 |
| β 계산 | Scan을 초기값에 놓았을 때 지도까지 거리의 RMS가 8 cm | β = 0.0064, penalty 가중치 1/β ≈ 156 |
| 매칭 | 15 m 앞의 랙 기둥이 옆으로 밀려 보임 | 15 × 0.004 = 0.06 m |
| Δθ 풀기 | Δθ에는 penalty가 없고 먼 point가 긴 지렛대 역할을 함 | Δθ ≈ 0.004 rad |
| Δx 풀기, regularizer 없음 | 통로 방향으로는 cost가 거의 평평하고(곡률 0.002) 기울기는 노이즈(0.0004) | Δx = 0.0004 / 0.002 = 0.20 m, 실제 이동의 두 배나 되는 엉뚱한 점프 |
| Δx 풀기, regularizer 있음 | Penalty가 곡률에 156을 더함 | Δx = 0.0004 / 156.002 ≈ 0.000003 m |
| 적용 | 초기값 · 호(Δx ≈ 0, Δθ = 0.004) | 거리는 바퀴에서, heading은 LiDAR에서 오고, 옆이나 수직 방향 변화는 없음 |

**2부. 실제 run인 Warehouse Small.** 70 m × 50 m 크기의 현장에서 22분 동안 약 13,000 scan, 464 m를 랙 사이로 주행했고 지게차와 작업자가 주변을 오갑니다. 로봇이 곧은 랙을 따라 주행했다는 사실을 알고 있으므로, 올바른 trajectory라면 곧고 서로 평행한 왕복 경로로 보여야 합니다.

![Figure 3 ("Wheel Odometry" 패널). 회색 막대가 랙이고 빨간 선이 추정된 trajectory입니다. Wheel odometry는 매끄럽지만 heading drift로 왕복 경로가 모두 기울어, 경로가 랙을 비스듬히 가로지릅니다. (논문 그림)](fig3.jpg)

![Figure 3 ("WO + 3D KISS-ICP" 패널). Wheel odometry를 초기값으로 주고 6-DoF pose 전체를 추정하는 KISS-ICP입니다. 왕복 경로는 더 곧아졌지만 추정값이 통로를 따라 미끄러집니다. 경로 세 개가 건물 오른쪽 벽 밖으로 뻗어 나가고 선이 떨립니다. (논문 그림)](fig4.jpg)

![Figure 3 ("WO + 2D KISS-ICP" 패널). 같은 방법을 평면 운동으로 제한한 것입니다. 랙이 알아볼 만해졌지만 경로가 여전히 휘고 일부는 오른쪽 벽을 조금 넘어갑니다. (논문 그림)](fig5.jpg)

![Figure 3 ("Kinematic-ICP" 패널). 왕복 경로가 곧고 랙과 평행하며 건물 안에서 끝납니다. 무거운 로봇의 움직임답게 선이 매끄럽습니다. (논문 그림)](fig6.jpg)

같은 run의 수치는 다음과 같습니다(논문의 Table II와 III).

| 방법 | RPE % | ATE m |
|---|---|---|
| Wheel odometry | 2.35 | 1.74 |
| KISS-ICP (LiDAR만) | 59.70 | 7.36 |
| WO + 3D KISS-ICP | 5.32 | 5.40 |
| WO + 2D KISS-ICP | 2.02 | 1.01 |
| EKF fusion | 0.87 | 0.86 |
| Fuse (fixed-lag smoother) | 0.61 | 0.40 |
| Regularization 없는 Kinematic-ICP | 3.77 | 1.59 |
| **Kinematic-ICP** | **0.53** | **0.26** |

표를 이야기로 읽으면 이렇습니다. 여기서는 LiDAR만 쓰면 바퀴보다 훨씬 나쁩니다. 논문은 센서가 너무 sparse해서 공개된 KISS-ICP 구현이 이 sequence에서 실패한다고 말합니다. ICP에 바퀴 초기값을 주면 나아지고, 평면으로 제한하면 더 나아지며, 별도의 fusion 단계를 두면 한 번 더 나아집니다. Regularizer **없이** unicycle 구속만 쓴 경우(3.77%, 1.59 m)는 상대 오차에서 바퀴만 쓴 것보다 나을 것이 없습니다. 두 아이디어는 서로를 필요로 합니다. 구속이 불가능한 움직임을 없애고, regularizer가 통로 방향의 미끄러짐을 없앱니다.

## 결과

**실험 구성.** 플랫폼은 두 가지입니다. (1) Dexory 로봇은 앞뒤에 caster wheel이 달린 differential drive이고, 12 m까지 늘어나는 타워와 RoboSense Bpearl(90° × 360°의 반구형 32-beam LiDAR, 10 Hz)을 갖추고 있습니다. 정상 운영 중인 창고 세 곳에서 기록했기 때문에 데이터에 지게차와 사람이 들어 있습니다. 이 규모에서는 motion capture를 쓸 수 없어서 기준 trajectory는 Cartographer SLAM 시스템으로 만들었습니다. (2) Clearpath Husky A200은 4륜 skid steering 로봇이고 Hesai XT32(10 Hz)를 달았습니다. 평평한 캠퍼스 포장길(Campus 0, 1, 2)과 Bonn의 Poppelsdorf Palace 앞 공원(Palace)에서 주행했습니다. 공원은 잔디와 연석이 있어 평면 가정을 일부러 어기는 장소입니다. 기준은 로봇 위의 prism을 추적하는 Leica Nova MS60 total station이고, 각도 정확도 0.0003°, 거리 정확도 3 mm 이하입니다.

| Warehouse run | Scan 수 | 시간 | 면적 | 경로 길이 |
|---|---|---|---|---|
| Small | 13K | 22분 | 70 m × 50 m | 464 m |
| Mid | 50K | 80분 | 210 m × 110 m | 4,120 m |
| Large | 110K | 180분 | 450 m × 210 m | 9,500 m |

![Figure 2. 야외 run의 기준 시스템. 노란 삼각대 위의 Leica MS60 total station이 Husky의 Hesai LiDAR 옆에 달린 prism을 추적합니다. (논문 그림)](fig7.jpg)

**평가 지표.** RPE는 KITTI의 평균 상대 병진 오차(%)입니다. 일반적인 KITTI 구간 길이는 작은 로봇에게 너무 길어서 여기서는 1, 2, 5, 10, 20, 50, 100 m의 짧은 구간으로 계산합니다. 국소적인 drift를 잽니다. ATE는 trajectory를 정렬한 뒤의 절대 병진 오차의 RMS(m)이고 전역적인 drift를 잽니다.

**Baseline.** 공개된 그대로의 KISS-ICP, WO + 3D KISS-ICP와 WO + 2D KISS-ICP(wheel odometry를 초기값으로 주고 각각 자유로운 6-DoF, 평면으로 추정), 그리고 업계에서 흔히 쓰는 fusion 파이프라인 두 가지입니다. 둘 다 가장 좋은 KISS-ICP 버전(WO + 2D)과 wheel odometry를 입력으로 받습니다. 하나는 extended Kalman filter(robot_localization 패키지)이고 다른 하나는 kinematic constraint를 포함한 pose graph를 최적화하는 fixed-lag smoother인 Fuse입니다.

**RPE % (논문의 Table II)**

| 방법 | Campus 0 / 1 / 2 | Palace | Warehouse Small / Mid / Large |
|---|---|---|---|
| Wheel odometry | 4.93 / 4.71 / 2.63 | 2.98 | 2.35 / 0.89 / 4.86 |
| KISS-ICP | 4.90 / 5.37 / 8.82 | 3.75 | 59.70 / 18.99 / 164.78 |
| WO + 3D KISS-ICP | 4.64 / 3.82 / 5.97 | 4.14 | 5.32 / 5.85 / 1.48 |
| WO + 2D KISS-ICP | 4.43 / 3.94 / 6.77 | 4.63 | 2.02 / 1.01 / 1.13 |
| EKF | 6.28 / 5.84 / 6.13 | 4.98 | 0.87 / 0.90 / 0.85 |
| Fuse | 4.16 / 6.69 / 3.92 | 3.23 | 0.61 / 0.69 / 1.36 |
| **Kinematic-ICP** | **2.97 / 2.93 / 2.13** | **2.38** | **0.53 / 0.46 / 0.39** |

**ATE m (논문의 Table II)**

| 방법 | Campus 0 / 1 / 2 | Palace | Warehouse Small / Mid / Large |
|---|---|---|---|
| Wheel odometry | 3.25 / 6.52 / 1.87 | 4.66 | 1.74 / 16.62 / 108.11 |
| KISS-ICP | 0.31 / 0.50 / 0.29 | 0.69 | 7.36 / 54.70 / 23.50 |
| WO + 3D KISS-ICP | 0.34 / 0.32 / 0.31 | 0.29 | 5.40 / 28.71 / 17.52 |
| WO + 2D KISS-ICP | 0.32 / 0.26 / 0.25 | 0.29 | 1.01 / 6.48 / 4.11 |
| EKF | 0.47 / 1.61 / 0.38 | 0.78 | 0.86 / 9.53 / 13.85 |
| Fuse | 0.30 / 0.85 / 0.30 | 0.69 | 0.40 / 9.18 / 4.99 |
| **Kinematic-ICP** | 0.28 / 0.42 / 0.22 | 1.56 | 0.26 / 4.44 / 4.42 |

**Regularizer ablation (논문의 Table III)**

| Regularization | Palace: RPE % / ATE m | Warehouse Small: RPE % / ATE m |
|---|---|---|
| 고정 β = 0.01 | 2.39 / 1.70 | 0.39 / 0.20 |
| 고정 β = 0.1 | 1.79 / 1.41 | 1.81 / 0.59 |
| 고정 β = 1.0 | 2.56 / 0.44 | 3.00 / 0.62 |
| 고정 β = 10.0 | 3.71 / 0.33 | 3.03 / 1.75 |
| 고정 β = 100.0 | 3.99 / 0.31 | 4.36 / 1.30 |
| Regularization 없음 | 3.72 / 0.34 | 3.77 / 1.59 |
| **Adaptive β (Kinematic-ICP)** | 2.38 / 1.56 | 0.53 / 0.26 |

이 숫자들을 읽는 법은 다음과 같습니다.

- **국소 정확도에서 확실히 앞섭니다.** Kinematic-ICP는 7개 sequence 모두에서 RPE가 가장 낮습니다. 창고에서는 0.39–0.53%이고 현장이 클수록 격차가 벌어집니다. Warehouse Large에서 0.39%이고, EKF는 0.85%, WO + 2D KISS-ICP는 1.13%입니다.
- **전역 정확도는 좋지만 항상 최고는 아닙니다.** ATE는 7개 중 4개 sequence(Campus 0, Campus 2, Warehouse Small, Warehouse Mid)에서 가장 낮습니다. Campus 1에서는 3위(0.42 m, WO + 2D KISS-ICP가 0.26 m), Warehouse Large에서는 2위(4.42 m, 1위는 4.11 m), Palace에서는 끝에서 두 번째(1.56 m, KISS-ICP 변형들은 0.29 m)입니다.
- **본문의 주장이 표보다 조금 셉니다.** 본문은 "모든 sequence에서" KISS-ICP보다 좋고 두 지표 모두에서 EKF와 Fuse를 "일관되게 앞선다"고 합니다. Palace의 ATE(1.56 m, KISS-ICP와 Fuse는 0.69 m, EKF는 0.78 m)는 두 문장 모두의 예외이고, 논문도 한 문단 뒤에서 Palace를 약한 경우로 따로 다룹니다.
- **LiDAR만 쓰는 odometry는 실내에서 무너집니다.** KISS-ICP는 야외에서는 괜찮고(ATE 0.29–0.69 m) 창고에서는 쓸 수 없습니다(RPE 19–165%). 논문은 특징 없고 반복적인 통로에서 LiDAR만으로는 측정이 모호하기 때문이라고 설명합니다.
- **Wheel odometry는 국소적으로는 뛰어나고 전역적으로는 쓸 수 없습니다.** Warehouse Mid에서 RPE(0.89%)는 모든 KISS-ICP 변형보다 좋은데 ATE는 16.62 m입니다. 이 방법이 활용하는 비대칭이 바로 이것입니다.
- **Regularization은 장면이 모호한 곳에서 가장 중요합니다.** Warehouse Small에서 이를 빼면 RPE가 0.53%에서 3.77%로, ATE가 0.26 m에서 1.59 m로 나빠집니다. 논문은 거의 한 자릿수 차이라고 표현합니다.
- **Adaptive β는 경쟁력이 있지만 최적은 아닙니다.** Warehouse Small에서는 고정 β = 0.01이 더 좋고(0.39%, 0.20 m), Palace의 RPE는 β = 0.1이 더 좋습니다(1.79%). Adaptive 규칙의 가치는 현장마다 아무것도 맞출 필요가 없다는 데 있습니다. Adaptive 결과는 두 열 모두에서 β = 0.01 행에 가까운데, 계산된 β가 대체로 작다는 뜻으로 보입니다(우리의 추론).
- **Palace가 실제로 보여 주는 것.** Ablation에서 Palace의 ATE는 regularization이 약하거나 없을 때 0.31–0.34 m이고, 강하거나 adaptive일 때 1.41–1.70 m입니다. RPE는 반대 방향으로 움직입니다. 따라서 잔디 위에서 전역 오차의 대부분은 unicycle 구속 자체가 아니라 바퀴의 병진을 믿은 데서 나옵니다(Table III를 보고 내린 우리의 해석이고, 논문은 바퀴 미끄러짐, rolling, pitching을 함께 원인으로 듭니다).
- **속도.** Core 하나에서 100 Hz이고 Fuse는 약 10 Hz입니다.

## 한계

- **설계상 평평한 바닥 전용입니다.** 추정값은 순수하게 평면이고 z, roll, pitch는 보정하지 않습니다. 저자들은 Palace에서 그 대가를 보여 주고, 모델이 미끄러짐, rolling, pitching을 다루지 못한다고 말합니다. 두 층을 잇는 경사로는 모델 밖입니다.
- **복도 방향의 바퀴 미끄러짐은 보이지 않습니다.** β는 scan이 바퀴 초기값과 어긋날 때만 커집니다. 특징 없는 통로에서 바퀴가 미끄러지면 scan은 여전히 벽과 잘 맞고, β는 작게 유지되며, 틀린 거리가 그대로 남습니다. 이것은 우리의 관찰이고 논문에는 이에 대한 실험이 없습니다.
- **창고의 기준 trajectory가 또 다른 SLAM 시스템입니다.** 그 규모에서 Cartographer는 합리적인 선택이지만, 오차를 ground truth가 아니라 추정값과 비교해 잰 것입니다.
- **Baseline이 한 계열 안에 머뭅니다.** LiDAR baseline은 모두 KISS-ICP이거나 그 위에 만든 것입니다. LiDAR-inertial odometry나, related work에서 인용한 tightly coupled LiDAR-IMU-wheel 방법과의 비교는 없습니다.
- **스칼라 하나가 신뢰도를 정합니다.** 바퀴 초기값에서의 χ는 움직이는 물체, sparse한 반사점, 거친 지도 때문에도 커지는데, 이 중 어느 것도 바퀴가 틀렸다는 뜻이 아닙니다. 논문은 β가 시간에 따라 어떻게 움직이는지 분석하지 않습니다.
- **Adaptive 규칙은 의도한 cost의 근사입니다.** Eq. 10은 Eq. 9처럼 wheel odometry에서 벗어난 전체 양이 아니라 step마다의 양에 penalty를 줍니다.
- **Unicycle만 실험했습니다.** 틀은 다른 모델도 받지만 Ackermann이나 skid-steer용 `f`는 평가하지 않았습니다. 캠퍼스 run의 길이, 100 Hz를 측정한 하드웨어, voxel과 수렴 조건 설정은 논문에 없습니다(코드는 공개되어 있습니다).
- **Odometry일 뿐입니다.** Loop closure (루프 폐합)가 없습니다. 4–9.5 km를 달린 뒤의 ATE는 여전히 약 4.4 m입니다.

## 궁금할 만한 질문

**Q. WO + 2D KISS-ICP도 바퀴 초기값을 쓰고 평면에 머뭅니다. Unicycle이 더해 주는 것은 무엇인가요?**
평면 pose의 자유도는 x, y, yaw 세 개입니다. 그러면 optimizer가 로봇을 옆으로 밀 수 있는데, 바퀴 달린 base는 그렇게 움직일 수 없습니다. 노이즈를 따라갈 방향이 하나 더 있는 셈이기도 합니다. Kinematic-ICP의 미지수는 두 개이고 둘 다 로봇이 실제로 할 수 있는 움직임입니다. Warehouse Small에서 이 구속과 regularizer를 함께 쓰면 오차가 2.02%, 1.01 m에서 0.53%, 0.26 m로 줄어듭니다.

**Q. Skid-steer인 Husky는 회전할 때 실제로 옆으로 미끄러집니다. Unicycle은 그냥 틀린 모델 아닌가요?**
모델은 움직임이 아니라 **보정**에 적용됩니다. Husky의 실제 움직임은, encoder가 볼 수 있는 범위의 옆 미끄러짐까지 포함해서, wheel odometry 초기값으로 들어옵니다. Unicycle이 제한하는 것은 ICP가 그 초기값을 고치는 방식입니다. 횡방향 오차를 한 step에 없앨 수는 없지만, 차가 차선 안에서 횡방향 offset을 바로잡듯이 회전과 전진의 작은 보정을 여러 scan에 걸쳐 이어 가면 없앨 수 있습니다(우리의 해석). Husky의 캠퍼스 결과는 포장길에서는 이것으로 충분하다는 점을 뒷받침합니다.

**Q. 왜 병진에만 regularization을 거나요?**
두 센서의 강점이 반대이기 때문입니다. Encoder는 굴러간 거리를 잘 재고 heading을 잘 못 잽니다. LiDAR는 heading을 아주 잘 잽니다. 작은 yaw에도 먼 point가 크게 움직이기 때문입니다. 반면 특징 없는 통로 방향의 거리는 재지 못합니다. Δx에 penalty를 주고 Δθ를 자유롭게 두면 각 양을 그 양을 잘 재는 센서에 맡기게 됩니다.

**Q. 속도는 어디서 나오나요?**
논문이 직접 말하거나 함의하는 세 가지입니다. 초기값이 좋아서 iteration이 적게 필요하고, 6 × 6 대신 2 × 2 system을 풀며, 두 번째 추정기가 없습니다. Wheel odometry와 LiDAR를 나중에 EKF나 smoother에서 합치지 않고 같은 update 안에서 결합합니다. 논문은 전체 수치(100 Hz, Fuse는 약 10 Hz)만 제시하고 세부 내역은 주지 않습니다.

**Q. Heading에는 IMU를 쓰면 되지 않나요?**
논문은 IMU를 쓰지 않고 LiDAR-inertial 시스템과 비교하지도 않습니다. Gyroscope는 scan 사이의 heading에는 도움이 되지만 통로 방향으로 관측되지 않는 거리에는 아무 도움이 되지 않고, 센서 하나와 calibration, bias state가 더 필요합니다. 이 논문의 설계 목표는 분명히 그 반대입니다. 실제 로봇 여러 대에서 동작하는 가장 적은 부품입니다. Gyro를 더하면 나아지는지는 열린 질문입니다.

**Q. 직접 돌려 보려면 무엇이 필요한가요?**
3D LiDAR, scan 사이의 상대 움직임을 주는 wheel odometry, 그리고 LiDAR와 로봇 base 사이의 calibration이 필요합니다. 코드는 github.com/PRBonn/kinematic-icp에 있고, 논문의 reproducibility certificate에 발표 결과에 해당하는 tag v0.0.1이 적혀 있습니다. 바닥은 평면에 가까워야 합니다.

## 실전 관점

**주차 스택에서의 위치.** 주차장의 차는 조향 방식만 다른 이 논문의 로봇입니다. 평평한 바닥, 긴 통로, wheel encoder가 있고 옆으로 움직이지 못합니다. 이 방법은 지도 기반 localization 아래의 odometry 계층에 들어가고, 출력이 구조상 매끄러워서 path tracking controller가 원하는 형태입니다. Nonholonomic 주차 planner와 대칭을 이루는 점도 흥미롭습니다. TargetTree-RRT\*(T-ASE 2022) 같은 planner는 차가 주행할 수 있는 path만 만들고, Kinematic-ICP는 바퀴 로봇이 주행할 수 있는 pose 보정만 만듭니다. 같은 nonholonomic constraint를 추정 쪽에서 쓴 것입니다.

**실제 차에서 문제가 될 부분.**

- **경사로.** 여러 층으로 된 주차장에는 경사로가 있고, 이 추정값에는 z와 pitch가 없습니다. 층마다 별도의 평면 구간으로 다루고 층 사이의 전환은 다른 방법으로 처리해야 합니다.
- **저속 미끄러짐과 타이어 scrub.** 주차 기동은 핸들을 끝까지 꺾은 급회전이 많아서 "거리는 바퀴에서"라는 가정이 가장 약해지는 상황입니다. Palace에서 본 현상이 약하게 나타나는 셈입니다.
- **움직이는 물체와 바뀌는 장면.** 출차하는 차와 보행자는 바퀴 초기값에서의 χ를 키우고, 그러면 LiDAR가 방해받는 바로 그 순간에 바퀴에 대한 신뢰가 낮아집니다.
- **Ackermann 구조.** Unicycle 보정은 (보정 모델이므로) 아마 쓸 만하겠지만 차에서 시험한 사람은 없습니다. 차의 base frame 규약(뒤축)도 calibration과 맞춰야 합니다.

**일주일 안에 해 볼 실험.** 공개 코드를 기존 주차장 로그에 돌립니다. Wheel odometry는 차량 bus에서 가져오고, 지금 쓰는 LiDAR odometry와 비교합니다. 긴 통로와 경사로 입구부터 살펴봅니다. 그다음 논문의 Table III를 차량 데이터로 다시 만듭니다. 고정 β 값들과 adaptive β를 비교해서 adaptive 규칙이 차에서도 통하는지 확인합니다. β를 기동 종류와 함께 시간에 따라 기록해 두면 바퀴를 잘못 믿는 순간을 바로 알 수 있습니다.

**논문 아이디어.** 빈틈이 두 가지 보입니다. (1) 차 전용 `f`입니다. Bicycle 모델 기반 보정에, 핸들을 끝까지 꺾는 기동을 위한 slip 항을 더하고 주차 데이터로 평가하는 것인데, 이 논문은 시도하지 않았습니다. (2) **방향**을 아는 regularizer입니다. β는 전체 residual에서 나온 스칼라 하나라서 "바퀴가 미끄러졌다"와 "통로에 특징이 없다"를 구별하지 못합니다. 이를 SuperLoc(이 아카이브에 있는 논문)처럼 scan에서 계산한 방향별 observability 지표로 바꾸면, LiDAR가 보지 못하는 만큼만 Δx를 regularize할 수 있습니다. "Kinematic constraint와 observability 가중치를 결합한 주차용 LiDAR-wheel odometry"는 차량 모델링에서 출발할 수 있는 구체적인 robust SLAM 주제입니다.

## 용어 정리

- **Kinematic model**: 주어진 제어 입력으로 플랫폼이 어떤 움직임을 할 수 있는지를 정하는 규칙.
- **Unicycle model**: 전진 변위와 회전, 두 제어량만 있는 모델. 옆 방향 움직임이 없습니다.
- **Integrated kinematic model (f)**: 적분된 제어량 (Δx, Δθ)를 6-DoF 움직임으로 바꾸는 함수. 여기서는 평면 위의 호입니다.
- **Correction vector (Δu)**: ICP가 iteration마다 푸는 값. 여기서는 여섯 개가 아니라 두 개입니다.
- **Body frame**: 로봇 base에 고정된 좌표계. "전진"과 "회전"이 이 frame에서 정의됩니다.
- **Regularization**: 결정되지 않는 양을 믿을 만한 값 근처에 묶어 두는 penalty. 여기서는 Δx² / β입니다.
- **β**: wheel odometry 초기값에서의 point-to-point residual 제곱 평균. 바퀴와 LiDAR가 일치하면 작습니다.
- **RPE / ATE**: 짧은 구간에서의 상대 오차 %(국소 drift) / 정렬 후 절대 위치 오차의 RMS m(전역 drift).
