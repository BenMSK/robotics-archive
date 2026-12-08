> **TL;DR** 지하 탄광에서는 연기 때문에 카메라가 쓸모없어지고, 길고 어디나 비슷하게 생긴 터널 때문에 LiDAR가 쓸모없어집니다. FIRE-LIVWO는 LiDAR-visual-inertial filter를 기본으로 돌리면서 센서 두 개를 대기시켜 둡니다. 연기를 뚫고 보는 4D mmWave radar와, 기하 구조와 상관없이 동작하는 wheel odometry입니다. 두 가지 점수(영상의 투과율, LiDAR Hessian의 eigenvalue 비율)를 실시간으로 계산해서 각 센서를 언제 투입할지 정합니다. 약 280 m 길이의 탄광 경로를 끝까지 간 것은 전체 시스템뿐이고, 평균 오차는 5.7 m입니다. 멈추지 않고 버틴 다른 방법들은 15–45 m입니다.

| 한눈에 보기 | |
|---|---|
| **과제** | 연기가 짙고 특징 없는 긴 복도가 이어지는 탄광 터널에서 지상 로봇의 odometry와 mapping |
| **입력 → 출력** | LiDAR + IMU + 카메라 + 4D mmWave radar + wheel 속도 → 6자유도 pose와 색이 입혀진 point cloud 지도 |
| **핵심 아이디어** | 카메라용 점수(연기 투과율)와 기하용 점수(Hessian eigenvalue 비율)를 실시간으로 계산해, 필요할 때만 radar Doppler residual과 wheel 속도 residual을 iterated Kalman filter 하나에 투입합니다 |
| **실험 환경** | 이어진 탄광 터널 세 개를 Husky A200으로 0.3 m/s로 한 번 주행(약 280 m), total station ground truth 20개 지점 |
| **대표 결과** | 평균 오차 5.677 m. 그다음으로 좋은 것이 15.420 m(같은 시스템에서 wheel 제외). FAST-LIVO2와 radar를 뺀 버전은 연기 구간에서 실패 |
| **코드** | 공개한다고 밝힘: github.com/KJ-Falloutlast/FIRE-LIVWO |

## 왜 이 논문인가

사고가 난 탄광 터널로 로봇이 들어갑니다. 먼저 카메라 영상이 온통 회색이 될 만큼 짙은 연기를 만납니다. 100 m쯤 더 가면 연기는 사라지지만, 이번에는 터널이 매끈하고 곧은 관처럼 바뀌어 어디서 봐도 똑같습니다. 서로 다른 센서 두 개가 서로 다른 곳에서 서로 다른 이유로 실패합니다.

여기서 다루는 degeneracy (퇴화) 논문 가운데 주차 차량의 하드웨어와 가장 가까운 논문입니다. 지상 차량이고, wheel odometry가 있고, 긴 복도가 전부 비슷하게 생겼고, GNSS가 없습니다. "LiDAR Hessian이 어떤 방향이 약하다고 하면 wheel odometry를 투입한다"는 구체적인 처방을 제시하고, 실제 터널을 따라 Hessian eigenvector를 그려서 degeneracy가 나타나는 모습을 직접 보여 줍니다. "탄광 터널"을 "주차장 경사로"로 바꿔도 문제 정의가 거의 그대로 성립합니다.

![Figure 3. 실험 현장입니다. 위쪽은 왼쪽부터 터널 안의 Husky 로봇과 total station, 센서 구성, Tunnel1, Tunnel2, Tunnel3입니다. 아래쪽은 경로를 띠 모양으로 그린 것입니다. Tunnel1의 빨간 영역이 연기(visual degradation)이고, Tunnel3의 파란 영역이 geometric degeneration 구간입니다. (논문 그림)](fig4.jpg)

Figure 3 아래쪽 띠에서 문제 구간 두 곳이 멀리 떨어져 있다는 점을 봐 두세요. 연기는 출발점 근처에, degenerate한 구조는 마지막 터널에 있습니다. 이 점은 뒤에서 중요해집니다. 두 실패가 같은 순간에 겹치는 상황을 이 실험은 시험하지 않는다는 뜻이기 때문입니다.

## 먼저 알아둘 것

- **Residual을 끼웠다 뺐다 할 수 있는 filter.** 이 시스템은 FAST-LIO2와 같은 iterated error-state Kalman filter (IESKF)입니다. IMU로 state를 예측하고, 센서마다 residual("이 측정값과 state가 이만큼 어긋난다")을 내놓으면, 한 번의 update에서 이들을 모두 함께 최소화합니다. 센서를 투입하거나 빼는 것은 그 센서의 residual 항을 더하거나 빼는 일입니다.
- **Point-to-plane residual.** 이런 filter에서 LiDAR가 쓰는 표준 측정입니다. Scan 점을 현재 pose로 지도에 옮기면 지도에 이미 저장된 평면 위에 놓여야 합니다. 그 평면까지의 거리가 residual입니다. 평면을 **따라** 미끄러지는 움직임에 대해서는 아무것도 알려 주지 않습니다.
- **4D mmWave radar.** 점마다 거리, 방위각, 고도각, Doppler(시선 방향 속도)를 돌려주는 radar입니다. 밀리미터파는 빛이 통과하지 못하는 연기와 먼지를 통과합니다. 대신 point cloud가 성기고 노이즈가 많습니다.
- **속도계로 쓰는 Doppler.** Radar 점이 정지한 물체에서 왔다면, 측정된 시선 방향 속도는 오로지 radar 자신의 움직임 때문에 생깁니다. 그래서 점 하나하나가 "네 속도를 내 방향으로 투영하면 이 값이다"라고 알려 주는 셈입니다. 이런 점이 수십 개 있으면 지도 없이도 속도가 결정됩니다.
- **Wheel odometry와 non-holonomic constraint (NHC).** Encoder가 전진 속도를 알려 줍니다. NHC는 바퀴 달린 차량이 자기 좌표계에서 옆으로 미끄러지거나 위아래로 튀지 않는다는 가정이고, 따라서 그 방향의 속도 성분을 0으로 둡니다.
- **Degeneracy와 Hessian.** Scan registration에서 Hessian의 eigenvalue는 각 움직임 방향이 얼마나 강하게 구속되는지 나타냅니다. 매끈하고 곧은 터널에서는 모든 표면의 법선이 터널을 가로지르는 쪽을 향합니다. 그래서 터널 방향 움직임에 해당하는 eigenvalue가 급격히 작아지고 추정값이 그 방향으로 미끄러질 수 있습니다.
- **Direct (photometric) visual odometry.** Feature를 매칭하는 대신, 기준 영상과 현재 영상에서 작은 image patch의 밝기를 비교합니다. 밝기가 일정하게 유지되어야 하는데, 연기가 망가뜨리는 것이 바로 이 조건입니다.

## 문제

저자들은 탄광에서 함께 일어나는 문제를 세 가지로 정리합니다.

| 실패 | 원인 | 결과 |
|---|---|---|
| Visual degradation | 짙은 연기와 먼지 | 대비가 떨어지고 photometric consistency가 깨져서 direct visual odometry가 잘못된 residual을 넣습니다 |
| Geometric degradation | 벽이 매끈한 길고 곧은 복도 | LiDAR registration이 터널 방향으로 충분히 구속되지 않아 pose가 drift합니다 |
| 경직된 융합 | 센서 구성이 고정이거나 Hessian 임계값 하나에 의존 | 실패 유형에 맞는 보조 센서를 골라 쓰지 못합니다 |

쉽게 떠올릴 수 있는 보조 센서에도 저마다 약점이 있습니다.

| 보조 센서 | 장점 | 약점 |
|---|---|---|
| 4D radar | 연기 속에서도 동작하고 속도를 직접 측정합니다 | 점이 성기고 거리 정확도가 낮아서 radar만 쓰는 SLAM은 drift합니다 |
| Wheel odometry | 장면이 어떻게 생겼는지와 무관합니다 | 단독으로는 drift하고 바퀴 slip의 영향을 받습니다. 그래서 LiDAR가 정상일 때 주도권을 줄 센서는 아닙니다(우리의 해석) |

논문이 비교하는 기존 시스템도 각자 문제의 일부만 다룹니다.

| 시스템 | 센서 | 여기서 부족한 점 |
|---|---|---|
| FAST-LIVO2, R3LIVE | LiDAR + IMU + 카메라 | 연기 속에서 동작하는 센서가 없고, 영상 품질을 확인하지 않습니다 |
| GaRLIO | Radar + LiDAR + IMU | 연기는 버티지만 degenerate한 복도에 대한 대책이 없습니다 |
| 4DRadarSLAM | Radar만 사용 | 강건하지만 점이 너무 성기고 노이즈가 많아 정확하지 않습니다 |

## 핵심 아이디어

기본은 LiDAR-inertial-visual (LIV) 시스템으로 두고, **점수가 필요하다고 할 때만** 보조 센서를 추가합니다.

| 모드 | 조건 | 추가하는 것 |
|---|---|---|
| LIV | 카메라와 기하 구조가 모두 정상 | 없음 |
| LIVR | Visual 점수가 낮음(연기) | Radar Doppler 속도 |
| LIVW | Geometric 점수가 높음(degenerate) | Wheel 속도 |
| LIVRW | 둘 다 | 둘 다 |

**비유.** 운전을 생각해 봅시다. 맑은 날에는 눈에 보이는 대로 운전합니다. 안개가 끼면 눈을 덜 믿고 속도계를 봅니다. 벽 패널이 전부 똑같이 생긴 긴 터널에서는 앞이 잘 보이긴 하지만, 얼마나 왔는지는 구간 거리계만이 알려 줍니다. 운전을 잘하는 사람은 계기판만 계속 들여다보지 않고, 바깥 풍경이 더 이상 정보를 주지 않을 때 계기판을 봅니다. 두 점수는 운전자가 느끼는 "앞이 안 보인다"와 "어디나 똑같아 보인다"에 해당합니다.

![Figure 2. 터널을 따라 바뀌는 세 가지 모드입니다. (a) Feature가 풍부한 구간에서는 LIV 모드이고, 로봇 주위에 그린 ellipsoid(Hessian에서 구한 것)가 둥급니다. (b) 연기 구간에서는 visual detector가 투과율 감소를 감지하고 radar Doppler 측정값을 추가합니다(LIVR). (c) Feature가 없는 복도에서는 ellipsoid가 x 방향으로 길쭉해지고, 파란 화살표가 degenerate한 방향을 가리키며, wheel 속도가 추가됩니다(LIVW). (논문 그림)](fig1.jpg)

Figure 2에서 빨간 trajectory를 왼쪽에서 오른쪽으로 따라가면서 로봇 위와 주위에 그려진 "detector" 기호 두 개를 보세요. 세 장면 사이에 시스템에서 달라지는 것은 없습니다. 아래쪽 모드 상자 안의 측정값 점 종류만 늘어납니다.

| | 고정된 LIV 시스템 (FAST-LIVO2) | FIRE-LIVWO |
|---|---|---|
| 센서 구성 | 항상 같음 | 두 점수를 보고 프레임마다 선택 |
| 연기 속 | Photometric residual을 계속 넣습니다 | Vision의 비중을 낮추고 radar Doppler 속도를 추가합니다 |
| 특징 없는 복도 | 복도 방향으로 미끄러집니다 | Wheel 속도를 추가합니다 |
| 지도 | LiDAR 점과 visual patch | LiDAR 점, radar 점, visual patch를 voxel map 하나에 |

## 작동 방식

```flow
1. IMU로 예측 | Forward propagation으로 prior state와 공분산을 구하고, backward propagation으로 LiDAR scan의 왜곡을 보정합니다.
2. 카메라 점수 계산 | Dark channel prior로 연기의 투과율을 추정하고 영상 평균을 O_V로 둡니다. O_V ≤ 0.4이면 degraded입니다.
3. 기하 점수 계산 | Point-to-plane Hessian 블록의 eigenvalue 비율로 O_G를 구합니다. O_G ≥ 40이면 degenerate입니다.
4. 모드 선택 | 두 flag에 따라 LIV, LIVR, LIVW, LIVRW 중 하나를 고릅니다.
5. 한 번의 filter update | 활성화된 residual(LiDAR, radar 기하, radar Doppler, visual, wheel)을 IESKF에서 함께 최소화합니다.
6. 공유 지도 갱신 | LiDAR 점과 radar 점을 하나의 VoxelMap에 추가하고, visual patch를 map point에 붙입니다.
```

![Figure 1. 시스템 구조입니다. 왼쪽에서는 센서별로 residual을 계산합니다. 가운데 파란 블록이 degeneration 검출과 모드 전환을 맡아 어떤 update를 실행할지 정합니다. 오른쪽은 평면, LiDAR 점, radar 점, visual patch가 함께 들어 있는 공유 voxel map입니다. (논문 그림)](fig6.jpg)

Figure 1의 왼쪽 부분에는 각 센서 데이터가 filter에 들어가기 전에 거치는 과정이 나와 있어서 아래에 확대했습니다.

![Figure 1의 왼쪽 부분을 확대한 그림. 입력이 다섯 줄입니다. Radar는 ego-velocity estimation을 거쳐 Doppler velocity residual을 만듭니다. LiDAR는 전처리와 backward propagation을 거쳐 point-to-plane residual을 만듭니다. IMU는 forward propagation을 합니다. 카메라는 outlier rejection을 거쳐 photometric residual을 만듭니다. Wheel은 초기화를 거쳐 wheel residual을 만듭니다. 모든 화살표가 파란 전환 블록으로 들어갑니다. (논문 그림)](fig8.jpg)

**State**는 18차원입니다.

```
x = [ R, p, v, b_g, b_a, g ]
```

Global 좌표계에서 본 IMU의 자세 R, 위치 p, 속도 v, 자이로 bias b_g, 가속도계 bias b_a, 중력 g입니다. IMU 좌표계를 body 좌표계로 씁니다. Global 좌표계의 원점은 ground truth 측량에 쓴 total station에 둡니다.

**모든 것의 바탕이 되는 식 하나.** Update마다 다음 문제를 풉니다.

```
최소화     ‖x ⊟ x̂‖²_P̂
         + Σ ‖r_RV‖²   (radar Doppler 속도)
         + Σ ‖r_RG‖²   (radar point-to-plane)
         + Σ ‖r_L‖²    (LiDAR point-to-plane)
         + Σ ‖r_C‖²    (카메라 photometric)
         + Σ ‖r_W‖²    (wheel 속도)
```

첫 항은 "IMU 예측값 x̂에서, 공분산 P̂가 허용하는 만큼만 벗어나라"는 뜻입니다. 각 합은 "이 센서와 맞아라"는 뜻이고, residual마다 측정 공분산의 역행렬로 가중치를 줍니다. Gauss–Newton 반복으로 풀며, 이것은 iterated Kalman filter update와 같은 계산입니다. 모드 전환이란 이 합들 가운데 일부는 넣고 일부는 빼는 것입니다.

### 1단계: IMU로 예측

**입력**은 마지막 update 이후의 IMU 측정값입니다. **출력**은 예측 state x̂와 공분산 P̂, 그리고 왜곡이 보정된 LiDAR scan입니다.

FAST-LIO2의 방식을 그대로 가져왔습니다. Forward propagation은 IMU를 적분해 로봇이 지금 어디 있는지 예측합니다. Backward propagation은 모든 LiDAR 점을 scan이 끝나는 시각으로 옮겨서 scan을 한순간에 찍은 것처럼 다룰 수 있게 합니다. 논문은 다섯 센서 사이의 시간 오프셋을 알고 있다고 가정합니다. LiDAR, IMU, 카메라, radar는 하드웨어 synchronizer를 함께 쓰고, wheel 속도는 LiDAR timestamp에 맞춥니다.

### 2단계: 카메라 점수 계산

**입력**은 현재 영상입니다. **출력**은 visual observability score O_V와 flag D_V입니다.

연기는 고전적인 atmospheric scattering (haze) 모델로 표현합니다.

```
I(u) = J(u) · t(u) + A · (1 − t(u))          t(u) = exp(−β · d(u))
```

I(u)는 픽셀 u에서 관측한 밝기, J(u)는 연기가 없을 때의 장면, A는 "airlight"(연기 자체의 균일한 회색), t(u)는 0과 1 사이의 투과율입니다. β는 연기가 빛을 얼마나 강하게 산란시키는지, d(u)는 장면까지의 거리입니다. 풀어 쓰면, 모든 픽셀은 실제 장면과 밋밋한 회색이 섞인 값이고, t가 실제 장면이 얼마나 살아남는지를 나타냅니다. 지어낸 숫자로 예를 들면, β = 0.5 /m일 때 3 m 떨어진 벽은 t = exp(−1.5) ≈ 0.22입니다. 카메라가 그 자리에서 보는 것의 78%가 연기라는 뜻입니다.

시스템은 샘플링한 픽셀마다 **dark channel prior**로 t를 추정합니다. 영상 한 장으로 안개를 제거할 때 쓰는 표준 기법입니다. 원리는 이렇습니다. 안개가 없는 영상에서는 거의 모든 작은 patch 안에, 적어도 한 색 채널에서 아주 어두운 픽셀이 있습니다(그림자, 채도가 높은 색). Haze는 이 최솟값을 회색 쪽으로 끌어올립니다. 따라서 patch에서 가장 어두운 값을 보면 그 앞에 haze가 얼마나 끼어 있는지 알 수 있습니다. 논문은 이 방법을 인용만 하고 식은 다시 쓰지 않습니다.

점수는 샘플링한 픽셀 집합 U에 대한 평균입니다.

```
O_V = u ∈ U에 대한 t̂(u)의 평균            D_V = 1  (O_V ≤ 0.4일 때),  아니면 0
```

O_V가 높으면 영상이 맑고 photometric residual을 믿을 수 있습니다. O_V ≤ 0.4이면 그 프레임을 visually degraded로 판정합니다.

이 단계가 필요한 이유는, photometric residual이 자신이 비교하는 밝기가 연기라는 것을 알 방법이 없기 때문입니다. 품질 검사가 없으면 확신에 찬 틀린 residual이 filter에 들어갑니다. 논문은 FAST-LIVO2가 연기 속에서 실패한 이유를 이렇게 설명합니다.

### 3단계: 기하 점수 계산

**입력**은 LiDAR와 radar의 point-to-plane residual 전체의 Jacobian입니다. **출력**은 geometric observability score O_G, flag D_G, 그리고 약한 방향입니다.

LiDAR와 radar의 point-to-plane residual 전체의 Jacobian을 J_G로 쌓고 가중 Hessian을 만듭니다.

```
H_G = J_Gᵀ · W_G · J_G
```

W_G에는 측정 공분산의 역행렬이 들어갑니다. H_G는 state와 같은 18×18 크기이고, 여기서 필요한 것은 pose에 해당하는 6×6 부분뿐입니다. 이 부분을 3×3 rotation 블록 H_rr과 3×3 translation 블록 H_pp로 나누고 각각 따로 분해합니다.

```
H_pp = V_p · diag(λ_p1, λ_p2, λ_p3) · V_pᵀ          λ_p1 ≥ λ_p2 ≥ λ_p3
```

Eigenvalue는 "pose가 이 eigenvector 방향으로 움직이면 residual이 얼마나 반응하는가"입니다. 점수는 가장 강한 방향과 가장 약한 방향을 비교합니다.

```
s_p = λ_p1 / (λ_p3 + ε)        s_r = λ_r1 / (λ_r3 + ε)        O_G = max(s_p, s_r)
D_G = 1  (O_G ≥ 40일 때),  아니면 0
```

풀어 쓰면, 가장 잘 구속된 방향이 가장 약한 방향보다 몇 배나 강한가를 나타내는 값입니다. ε은 0으로 나누는 것을 막는 작은 상수입니다(값은 나와 있지 않습니다). 비율이 40에 이르면 registration을 degenerate로 판정하고, 가장 작은 eigenvalue의 eigenvector가 약한 방향, 예를 들어 "터널 방향 translation"을 알려 줍니다.

![Figure 6. 위치 x에 따른 geometric 점수 O_G입니다. 아래쪽 파란 곡선은 x = 135 m까지 임계값(40의 빨간 점선) 아래에 있다가 급격히 올라 x = 143 m에서 114.2로 정점을 찍습니다(노란 영역이 degenerate 구간). 위쪽은 다섯 위치에서 그린 translation Hessian의 eigenvector이고 화살표 길이가 eigenvalue입니다. 143 m에서는 화살표 하나가 거의 사라졌습니다. (논문 그림)](fig2.jpg)

Figure 6의 윗줄에서 10 m와 143 m의 빨간 화살표를 비교해 보세요. 10 m에서는 길이가 비슷한 화살표가 세 개 있습니다. 143 m에서는 두 개만 보입니다. 세 번째 eigenvalue가 너무 작아서 화살표에 길이가 없습니다. 사라진 그 화살표가 터널 축 방향입니다.

가장 작은 eigenvalue 자체가 아니라 비율을 쓰는 이유는 이렇습니다. Eigenvalue는 점의 개수와 가중치에 비례해 커지므로, λ3에 고정 임계값을 걸면 촘촘한 scan과 성긴 scan에서 다르게 동작합니다. 비율을 쓰면 이 scale이 사라집니다. 대신 정상이지만 한쪽으로 치우친 장면도 점수가 높게 나옵니다(결과 절 참고).

### 4단계: 모드 선택

**입력**은 두 flag입니다. **출력**은 5단계에서 어떤 residual 합을 켤지입니다.

| D_V | D_G | 모드 | 달라지는 것 |
|---|---|---|---|
| 0 | 0 | LIV | LiDAR, visual, IMU만 사용 |
| 1 | 0 | LIVR | Radar Doppler residual을 켜고, visual 항의 가중치를 낮추거나 끕니다 |
| 0 | 1 | LIVW | Wheel 속도 residual을 켭니다 |
| 1 | 1 | LIVRW | 둘 다 |

논문은 전환을 단순히 임계값을 넘는지로 설명합니다. Hysteresis도, 최소 유지 시간도, "가중치를 낮춘" visual 항의 가중치 값도 나와 있지 않습니다.

### 5단계: 한 번의 filter update

**입력**은 예측 state와 활성화된 residual입니다. **출력**은 갱신된 state와 공분산입니다. Residual 다섯 종류를 하나씩 보겠습니다.

**LiDAR point-to-plane.** 왜곡을 보정한 LiDAR 점 p가 법선 u와 그 위의 한 점 q로 표현되는 지도 평면에 매칭되었을 때 residual은 다음과 같습니다.

```
r_L = uᵀ · ( T_GI · T_IL · p − q )
```

T_IL은 고정된 LiDAR-IMU calibration이고 T_GI는 추정하려는 pose입니다. 풀어 쓰면, 점을 지도로 옮긴 뒤 평면에서 얼마나 떨어져 있는지 잽니다. Pose가 정확하면 0입니다.

**Radar point-to-plane.** 같은 식에 radar 점과 radar-IMU calibration T_IR을 씁니다. Radar 점도 같은 지도의 같은 평면에 매칭합니다. 논문이 드는 이유는, 짙은 연기 속에서는 LiDAR 점의 feature가 나빠질 수 있고 radar의 기하 정보가 data association을 유지하는 데 도움이 된다는 것입니다.

**Radar Doppler 속도.** 먼저 state가 주어졌을 때 radar 자신의 속도가 얼마여야 하는지 씁니다.

```
v_R = R_IRᵀ · ( R_GIᵀ · v + ω × p_IR )
```

v는 global 좌표계에서 본 IMU 속도입니다. R_GIᵀ가 이를 IMU 좌표계로 돌립니다. ω × p_IR은 radar가 IMU에서 p_IR만큼 떨어진 자리에 있어서, 차체가 ω로 회전할 때 추가로 갖게 되는 속도입니다. R_IRᵀ가 결과를 radar 좌표계로 돌립니다. 그다음 Doppler 속도 v̂가 측정된 radar 점 p마다 residual을 만듭니다.

```
r_RV = u(p)ᵀ · v_R − v̂          u(p) = p / ‖p‖
```

풀어 쓰면, radar의 속도를 그 점 방향으로 투영한 값을 radar가 거기서 측정한 값과 비교합니다. 논문의 주행 속도 0.3 m/s로 숫자를 대 보면, 정면에 있는 정지 점은 시선 방향 속도가 0.3 m/s, 옆으로 60° 방향의 점은 0.3 × cos 60° = 0.15 m/s, 정확히 옆에 있는 점은 0이어야 합니다. 여러 방향의 점이 많이 모이면 속도 벡터 전체가 정해집니다.

이에 앞서 **ego-velocity estimation** 단계가 같은 관계를 이용해, 하나의 센서 속도로 설명되지 않는 점(움직이는 물체, radar clutter)을 버립니다. 논문은 이 단계의 이름만 언급하고 자세히 설명하지 않습니다.

**Visual photometric.** 8×8 reference patch가 저장된 visual map point에 대해 residual은 다음과 같습니다.

```
r_C = I_k( u + Δu ) − I_r( u′ + A · Δu )
```

u는 현재 pose로 map point를 현재 영상 I_k에 투영한 위치, u′은 reference 영상 I_r에 투영한 위치, Δu는 patch 안의 픽셀 오프셋, A는 시점 변화를 보정하는 affine warp입니다. 풀어 쓰면, 그 점 주변 patch의 밝기가 처음 봤을 때와 지금 같아야 합니다. FAST-LIVO2의 sparse direct 방식입니다. 한 가지 달라진 점은 map point가 LiDAR에서 올 수도 있고 radar에서 올 수도 있다는 것입니다.

**Wheel 속도.**

```
r_W = v̂_W − R_IWᵀ · ( R_GIᵀ · v + ω × p_IW )
```

v̂_W는 wheel odometer 좌표계에서 측정한 속도이고, 괄호 안은 state의 속도를 그 좌표계로 옮긴 값입니다. Radar 때와 같은 lever arm 항이 들어갑니다(p_IW는 wheel 좌표계가 IMU에서 떨어진 오프셋). 논문의 주행 조건으로 크기를 가늠해 보면, 최대 회전 속도 0.2 rad/s에 오프셋을 0.3 m로 가정할 때(오프셋은 우리가 지어낸 숫자입니다) lever arm 항은 0.06 m/s로, 주행 속도 0.3 m/s의 5분의 1입니다. 이 항을 빼면 회전할 때마다 wheel이 state와 "어긋나게" 됩니다.

이 residual이 무엇인지 짚어 둘 필요가 있습니다. 3D 속도 벡터 전체에 대한 구속입니다. 초록은 non-holonomic constraint와 online lever-arm compensation을 말하지만, 논문에 나오는 식은 extrinsic이 고정된 이 식 하나뿐입니다. NHC는 측정 벡터 자체를 통해 들어가는 것으로 보입니다(encoder에서 나온 전진 속도, 옆과 위아래는 0). 이것은 우리의 해석입니다.

### 6단계: 공유 지도 갱신

**입력**은 갱신된 pose와 LiDAR 점, radar 점입니다. **출력**은 다음 프레임에 쓸 지도입니다.

지도는 root voxel 크기가 0.5 m인 적응형 octree 기반 VoxelMap입니다. Leaf voxel마다 평면(법선, 평면 위의 한 점, 그 공분산)과 점들을 저장합니다. LiDAR 점**과** radar 점을 이 지도 하나에 함께 추가합니다.

점들 가운데 일부에는 8×8 image patch도 붙어서 visual map point가 됩니다. 위치가 수렴한 점은 reference patch만 갖고, 수렴하지 않은 점은 그 점이 보였던 다른 patch도 함께 저장합니다. Visual map point는 두 곳에서 뽑습니다. 평면 위에 놓인 LiDAR 점과 평면 위에 놓인 radar 점입니다. FAST-LIVO2의 선택 방식을 확장해 radar의 시야각을 고려하고 두 종류의 점을 함께 다루게 했습니다. 논문이 밝힌 목적은 LiDAR 측정이 degenerate해져도 vision이 기댈 기준점을 남겨 두는 것입니다.

**사용한 하드웨어.** Husky A200, IMU가 내장된 Livox Avia LiDAR, Hikvision 카메라(MVS-CU013-A0UC), Oculii Eagle 4D mmWave radar, 차체의 wheel odometer입니다. 계산은 Intel i7, RAM 32 GB, GTX 1050 Ti를 단 산업용 PC에서 했습니다. 실행 시간은 보고되지 않았습니다.

## 예시로 따라가기

**1부. 숫자로 보는 eigenvalue 비율.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다.

| 장면 | H_pp의 eigenvalue | 비율 λ1/λ3 | 임계값 40으로 판정 |
|---|---|---|---|
| 옆 벽과 설비가 있는 교차 지점 | 900, 600, 300 | 3 | 정상 |
| 매끈하고 곧은 관 | 900, 600, 8 | 112 | Degenerate. 값이 8인 eigenvector가 터널 방향을 가리킵니다 |
| 같은 관, 점이 절반인 scan | 450, 300, 4 | 112 | 같은 판정 |

첫 두 행 사이에 벽과 바닥은 달라진 것이 없습니다(900과 600은 그대로). 터널 방향만 지지할 구조를 잃었습니다. 셋째 행은 비율을 쓰는 이유를 보여 줍니다. 점이 절반이 되면 모든 eigenvalue가 절반이 되는데, λ3만으로 임계값을 정했다면 다시 튜닝해야 했을 것입니다.

**2부. 실제 주행.** Husky는 x = −6.3 m에서 출발해 0.3 m/s로 일정하게 움직입니다. 아래 위치와 점수는 논문이 전체 시스템에 대해 보고한 값입니다.

![Figure 7. 위치 x에 따른 visual 점수 O_V입니다. 위쪽은 x = 4, 10, 25, 35, 53 m에서의 사진과 odometry 화면입니다. 아래쪽 보라색 곡선은 0.88에서 시작해 연기가 가장 짙은 25 m 부근에서 0.02까지 떨어지고, 35 m 무렵에 임계값(0.4의 초록 점선) 위로 다시 올라옵니다. 그 뒤로는 경로 끝까지 0.6–0.7 근처에 머뭅니다. (논문 그림)](fig5.jpg)

| 위치 x | 로봇이 만나는 상황 | 점수 | 모드 |
|---|---|---|---|
| 4 m | Tunnel1 초입, 공기가 맑음 | O_V = 0.88 | LIV |
| 약 10 m | 연기 구간에 들어감 | O_V가 0.4 아래로 떨어짐 | LIV → LIVR |
| 25 m | 연기가 가장 짙고 영상은 거의 쓸 수 없음 | O_V = 0.02 | LIVR |
| 35 m | 연기가 옅어짐 | O_V = 0.40 | LIVR |
| 53 m | 다시 맑아짐 | O_V = 0.66 | LIV로 복귀 |
| 135 m | Tunnel3 시작. 매끈하고 반복적인 구조 | O_G가 40에 도달 | LIV → LIVW |
| 143 m | 가장 심한 지점 | O_G = 114.2 | LIVW |
| 276 m | 터널 끝 | O_G = 9.2 | LIV로 복귀 |

Figure 7 윗줄의 작은 사진 (b1)–(f1)을 보세요. 25 m에서는 카메라 영상이 온통 회색입니다. 그 순간 filter는 LiDAR와 radar의 기하 정보, 그리고 radar Doppler 속도로 돌아가고 있습니다.

같은 지점에서 다른 시스템이 어떻게 되는지는 trajectory 그래프에서 볼 수 있습니다.

![Figure 5. 여덟 가지 방법의 시간에 따른 위치입니다. (a) x(터널 방향)이고 빨간 별이 측량한 ground truth 지점입니다. (a1) 연기 구간 확대: FAST-LIVO2 곡선(자주색)이 출렁이다가 멈추고 "Failed"로 표시되어 있습니다. (a2) Tunnel3 확대: FIRE-LIVR(초록)은 수십 m씩 앞뒤로 흔들리고 "Geometric degradation"으로 표시되어 있습니다. FIRE-Full(파랑)은 별을 계속 따라갑니다. (b) z: 4DRadarSLAM(주황)이 약 −15 m까지 내려갑니다. (논문 그림)](fig7.jpg)

연기 구간(a1)에서 FAST-LIVO2와 radar를 뺀 버전은 잘못된 visual residual을 계속 쓰다가 발산합니다. Tunnel3(a2)에서는 wheel을 뺀 버전의 x 추정값이 꾸준히 늘지 못하고 앞뒤로 튀고, R3LIVE와 GaRLIO도 터널 축 방향으로 drift합니다. 전체 시스템은 LIV → LIVR → LIV, LIV → LIVW → LIV 두 번의 전환을 거쳐 끝까지 도착합니다.

## 결과

**실험 구성.** 경로 하나가 이어진 터널 세 개를 지납니다. Tunnel1은 feature가 있지만 연기가 짙고, Tunnel2는 연기는 없지만 feature가 적고, Tunnel3는 feature가 극히 적고 반복적입니다. 로봇은 0.3 m/s 등속으로 전진하고 최대 각속도는 0.2 rad/s입니다. 지하라서 GNSS가 없으므로 total station으로 측량한 20개 지점을 ground truth로 씁니다.

**Metric.** AvgErr는 20개 지점에 대한 ‖추정 위치 − 측량 위치‖의 평균이고 단위는 m입니다. 중간에 멈추거나 발산해서 trajectory 전체를 내지 못한 방법은 실패로 표시합니다.

**Baseline과 ablation.** FAST-LIVO2와 R3LIVE(LiDAR + IMU + 카메라), GaRLIO(radar + LiDAR + IMU), 4DRadarSLAM(radar만 사용), 그리고 제안 방법에서 센서를 뺀 버전 세 가지입니다.

| 방법 | 센서 | 평균 오차 [m] |
|---|---|---|
| **FIRE-Full** | LiDAR + IMU + 카메라 + radar + wheel | **5.677** |
| FIRE-LIVR | Wheel 제외 | 15.420 |
| GaRLIO | Radar + LiDAR + IMU | 17.212 |
| FIRE-Base | LiDAR + IMU + 카메라 | 23.962 |
| R3LIVE | LiDAR + IMU + 카메라 | 31.596 |
| 4DRadarSLAM | Radar만 사용 | 45.453 |
| FIRE-LIVW | Radar 제외 | 실패 |
| FAST-LIVO2 | LiDAR + IMU + 카메라 | 실패 |

방법마다 어떤 일이 일어났는지 논문의 설명을 정리하면 다음과 같습니다.

| 방법 | 연기 구간 (Tunnel1) | Tunnel3 |
|---|---|---|
| FIRE-Full | LIVR로 전환해 통과 | LIVW로 전환해 끝까지 도달 |
| FIRE-LIVR | Radar로 통과 | x 방향으로 심한 geometric degeneration |
| FIRE-LIVW | 들어간 직후 실패 | – |
| FIRE-Base | 멈추지는 않지만 성능 저하 | Trajectory가 벗어나고 지도가 어긋남 |
| FAST-LIVO2 | 들어간 직후 실패 | – |
| R3LIVE | 멈추지는 않지만 성능 저하 | Trajectory가 벗어나고 지도가 어긋남 |
| GaRLIO | Radar로 통과 | 뚜렷한 geometric degeneration |
| 4DRadarSLAM | 통과 | 멈추지는 않지만 y, z 방향으로 최대 15 m drift |

지도도 같은 이야기를 합니다. 논문의 Figure 4는 휴대폰 화면에는 너무 넓어서, 먼저 전체를 보이고 그다음 반씩 나눠서 보입니다.

![Figure 4. 여덟 가지 방법이 만든 지도이고, 왼쪽이 출발점이며 Tunnel1 → Tunnel2 → Tunnel3 순서입니다. 끝까지 완성된 것은 (a) FIRE-Full뿐입니다. (논문 그림)](fig3.jpg)

![Figure 4의 왼쪽 절반: Tunnel1과 Tunnel2. 세로로 그은 빨간 점선이 Tunnel1의 첫 교차 지점입니다. (c) FIRE-LIVW와 (e) FAST-LIVO2의 지도는 그 근처에서 끝나고, 확대 그림 (c1), (e1)에 연기 속에서 망가진 지도가 보입니다. (a1)은 같은 구간을 FIRE-Full의 색 입힌 지도에서 본 것으로, 회색으로 뿌옇고 "Dense Smoke"라고 적혀 있습니다. (h) radar만 쓰는 4DRadarSLAM은 넓고 노이즈가 많은 띠입니다. (논문 그림)](fig9.jpg)

![Figure 4의 오른쪽 절반: Tunnel3. (a) FIRE-Full은 터널 끝까지 갑니다(확대 그림 a2). (b) FIRE-LIVR과 (d) FIRE-Base는 여기서 잘못됩니다. 확대 그림 (b1), (d2)에 추정값이 터널 방향으로 미끄러지면서 trajectory가 엉키고 벽이 번진 모습이 보입니다. (f2)와 초록색 확대 그림은 R3LIVE와 GaRLIO의 같은 현상입니다. (h2)는 4DRadarSLAM의 수직 방향 drift입니다. (논문 그림)](fig10.jpg)

표를 읽는 법은 다음과 같습니다.

- **보조 센서는 둘 다 제 몫을 합니다.** Wheel을 빼면 오차가 5.7 m에서 15.4 m로 커집니다. 둘 다 빼면 24.0 m입니다. Radar만 빼면 연기 구간에서 실패합니다.
- **Radar는 살아남기 위한 센서, wheel은 정확도를 위한 센서입니다.** Radar가 있는 버전은 연기 구간을 통과하고, 그 뒤 남는 터널 방향 drift의 대부분을 wheel 항이 없앱니다.
- **Ablation에 설명되지 않는 부분이 있습니다.** FIRE-Base(radar도 wheel도 없음)는 연기 구간을 버티고 24.0 m를 기록하는데, FIRE-LIVW(radar 없음, wheel **있음**)는 같은 연기 구간에서 실패합니다. 센서를 더했는데 더 나빠질 이유가 없습니다. 논문은 FIRE-LIVW에 "online 관측 품질 평가가 없다"고만 하고 이 차이를 설명하지 않습니다.
- **Radar만으로는 부족합니다.** 4DRadarSLAM은 멈추지는 않지만 y, z 방향으로 최대 15 m drift합니다. Radar 점이 성기고 부정확하기 때문입니다.
- **오차의 규모를 염두에 두어야 합니다.** 약 280 m 경로에서 5.7 m는 약 2%입니다(우리가 계산한 값). 연기 찬 탄광에서는 좋은 결과이지만 주차에 필요한 정확도와는 거리가 멉니다.
- **임계값의 여유가 작습니다.** Feature가 풍부하다는 Tunnel1에서도 x = 10 m, 20 m의 O_G가 34.7, 36.7로, 임계값 40 바로 아래입니다. 정상인 장면과 degenerate한 장면의 차이가 임계값의 10% 정도입니다.
- **20개 지점의 평균에는 오차의 모양이 드러나지 않습니다.** Figure 5에서 읽으면(그래프에서 우리가 읽은 것), FIRE-Full의 x는 끝까지 별을 잘 따라가고 z는 마지막 3분의 1 구간에서 1 m쯤 drift합니다. Baseline 곡선 몇 개는 830 s 전에 끝나는데, 이들의 20개 지점 평균을 어떻게 구했는지 논문은 밝히지 않습니다.

## 한계

논문에 한계를 다룬 절이 없으므로 아래는 모두 우리가 본 것입니다.

- **현장 하나, 주행 한 번, 느린 속도 하나.** 0.3 m/s 등속으로 한 번 주행한 결과를 20개 지점으로 평가했습니다. 반복 주행도 없고 다른 환경도 없습니다.
- **두 실패가 겹치는 모드는 한 번도 쓰이지 않았습니다.** 연기는 Tunnel1에, degenerate한 구조는 Tunnel3에 있습니다. 보고된 전환은 LIV → LIVR → LIV와 LIV → LIVW → LIV이고, 두 실패가 동시에 일어날 때의 모드인 LIVRW는 나타나지 않습니다.
- **임계값을 테스트 데이터에서 정했습니다.** 0.4와 40에 대한 민감도 분석이 없고, Tunnel1의 값은 40에 가깝습니다. Figure 6을 보면 약 210–250 m 구간에서도 곡선이 임계값을 여러 번 넘나드는 것으로 보이는데, 전환에 hysteresis를 쓰는지 논문은 밝히지 않습니다.
- **켜고 끄는 방식이고 방향을 가리지 않습니다.** Detector는 약한 방향을 찾아내지만, wheel 항은 그 방향만이 아니라 속도 벡터 전체를 구속합니다. 본문에는 degenerate한 방향의 믿을 수 없는 update를 "억제할 수 있다"는 말이 있지만 그런 장치는 설명되어 있지 않습니다.
- **식 없이 주장만 있는 부분.** 초록에서는 NHC와 "online lever-arm compensation"을 내세우지만, wheel에 관한 식은 extrinsic이 고정된 속도 residual 하나뿐입니다. Husky는 skid-steer 방식이어서 회전할 때 실제로 옆으로 미끄러지고, 거친 탄광 바닥에서의 slip도 분석하지 않았습니다.
- **불분명한 세부 사항.** 본문은 visual 항을 "가중치를 낮추거나 끈다"고만 하고 가중치 값은 주지 않습니다. Radar point-to-plane residual이 항상 켜져 있는지도 나와 있지 않습니다. 또 FIRE-LIVW에는 "online 품질 평가가 없다"고 쓰여 있어서, ablation에서 센서와 함께 detector까지 빠졌을 가능성이 있습니다.
- **사소한 불일치.** 본문은 x = 10 m에서 O_V가 임계값 아래로 떨어진다고 하지만 Figure 7의 캡션에는 그 지점의 O_V가 0.66으로 적혀 있습니다. 본문은 x ∈ [0, 135] m를 "Tunnel1"이라고 부르는데 이 구간에는 Tunnel2도 들어 있습니다. Figure 7의 캡션은 임계값 선이 빨간색이라고 하지만 그래프에서는 초록색입니다. Degeneracy 판정식은 translation과 rotation의 임계값을 따로 두고 O_G ≥ max(s_p_th, s_r_th)로 적혀 있는데, 나머지 부분에서는 모두 40이라는 값 하나만 씁니다.
- **빠진 ablation.** Radar의 기하 residual과 Doppler residual을 분리한 실험이 없고, wheel을 항상 켜 둔 경우와 필요할 때만 켠 경우를 비교한 실험도 없습니다. 실행 시간 수치도 없습니다.

## 궁금할 만한 질문

**Q. Radar와 wheel을 항상 켜 두면 안 되나요?**
논문이 이 경우를 실험하지 않았으므로 아래는 우리의 해석입니다. Radar 측정값은 노이즈가 많고(radar만 쓰는 baseline의 오차가 45 m입니다) 바퀴는 미끄러지므로, LiDAR와 카메라가 정상일 때 이들을 넣으면 좋은 추정값을 오히려 끌어내릴 수 있습니다. 한편 filter 안에서 둘 다 공분산으로 가중치가 정해지므로, 잘 튜닝해서 항상 켜 둔 융합도 비슷하게 동작할 수 있습니다. 표에 "항상 LIVRW" 행이 있었다면 답이 나왔을 텐데, 그 행이 없습니다.

**Q. Radar는 지도도 없이 어떻게 로봇의 속도를 측정하나요?**
정지한 점 하나하나가 radar 자신의 속도 가운데 그 점을 향한 방향의 성분을 돌려줍니다. 점 하나가 숫자 하나를 주고, 방향이 다른 점이 여럿이면 least squares로 3D 속도 전체가 나옵니다. 공통된 해에 맞지 않는 점(움직이는 물체, clutter)은 ego-velocity estimation 단계에서 버립니다. 이전 scan과 대응시킬 필요가 없어서, 카메라가 보이지 않을 때도 계속 동작합니다.

**Q. 기하 점수에 왜 eigenvalue 비율을 쓰나요?**
Eigenvalue가 점의 개수와 가중치에 비례해 커지기 때문입니다. 가장 큰 값을 가장 작은 값으로 나눈 비율은 이 scale과 무관하므로, 촘촘한 scan과 성긴 scan에 같은 임계값을 쓸 수 있습니다. 약점은 이 비율이 "약함"이 아니라 "치우침"을 잰다는 것입니다. 한 방향이 유난히 강하고 나머지가 보통인 장면도 점수가 높게 나옵니다. Tunnel1의 값이 34.7과 36.7로 임계값 40에 가깝다는 점을 보면, 그런 일이 멀지 않아 보입니다.

**Q. Wheel 항은 약한 방향만 보정하나요?**
아닙니다. Detector는 약한 방향(가장 작은 eigenvalue의 eigenvector)을 찾아내지만, wheel residual은 속도 벡터 전체를 구속합니다. 그래서 LiDAR가 여전히 잘 처리하는 방향에도 wheel 정보가 들어갑니다. 곧은 터널을 느리게 가는 로봇에서는 별 문제가 없지만, 횡방향 위치를 정밀하게 맞춰야 하는 경우에는 해가 될 수 있습니다(우리의 해석).

**Q. 연기는 LiDAR에도 영향을 주지 않나요?**
초록은 연기와 먼지가 "LiDAR point cloud의 feature를 저하시킨다"고 쓰고, 이것이 radar 점을 두 번째 기하 정보원으로 추가한 이유입니다. 하지만 논문은 그 정도를 수치로 보여 주지 않습니다. LiDAR는 있고 radar는 없는 FIRE-Base와 R3LIVE가 연기 구간에서 멈추지 않았으므로, 적어도 이 실험에서 LiDAR가 완전히 쓸모없어지지는 않았습니다.

**Q. X-ICP처럼 degeneracy를 검출만 하는 방법과는 무엇이 다른가요?**
X-ICP 계열은 약한 방향을 찾아 그 방향으로는 pose를 갱신하지 않습니다. 잘못된 갱신은 피하지만 그 방향은 IMU나 다른 prior에 맡겨집니다. FIRE-LIVWO는 방향이 약해지면 새 측정값, 즉 wheel 속도를 가져옵니다. 두 방식은 서로 보완할 수 있는 관계이고, 이 논문은 detector를 스위치로만 씁니다.

**Q. 직접 해 보려면 무엇이 필요한가요?**
코드는 GitHub에 공개한다고 적혀 있습니다. 센서 다섯 개와 extrinsic(LiDAR·카메라·radar와 IMU 사이, wheel 좌표계와 IMU 사이), 시간 동기화, 그리고 임계값 두 개(논문에서는 0.4와 40)가 필요합니다. 카메라, LiDAR, 환경이 달라지면 두 임계값 모두 다시 맞춰야 할 것입니다.

## 실전 관점

**주차 스택에서의 위치.** 주차 차량에 필요한 degeneracy 대비책과 거의 같습니다. 주차장의 긴 통로나 경사로가 곧 Tunnel3입니다. 기둥이 반복되고 벽이 매끈해서 통로 방향 translation이 약해집니다. 차에는 wheel odometry가 있고, 주차 속도로 움직이는 Ackermann 방식 차량은 skid-steer인 Husky보다 "옆으로 미끄러지지 않는다"는 가정을 훨씬 잘 만족하므로, wheel 항은 이 논문에서보다 차에서 더 잘 맞을 것입니다. Visual 점수에 대응하는 것도 있습니다. AVM + weighted GICP SLAM(Sensors 2023)은 영상 품질(어두운 구석, 조명 반사, 젖은 바닥)에 좌우되므로, O_V가 카메라 항을 제어하듯 프레임별 AVM 품질 점수로 AVM 항을 제어할 수 있습니다. Radar는 실내에서는 덜 중요하고, 나중에 실외에서 비나 먼지에 대한 강건성이 필요해지면 의미가 생깁니다.

**실제 차에서 문제가 될 부분.**

- **정확도 수준.** 5.7 m 오차로 평가한 시스템으로는 주차에 필요한 10–20 cm에 대해 아무것도 알 수 없습니다. 특히 wheel 속도 전체를 투입하면 LiDAR가 여전히 잘 잡고 있는 횡방향 정확도가 오히려 **나빠질** 수 있습니다.
- **모드가 계속 바뀌는 문제.** 주차장에서는 차가 기둥이나 주차된 차 사이의 빈틈을 지날 때마다 eigenvalue 비율이 튈 것입니다. Hysteresis가 없으면 모드가 끊임없이 바뀝니다.
- **주차된 차에 따라 점수가 달라집니다.** 차가 가득 찬 통로에는 통로 방향 구조가 풍부하지만 같은 통로가 비어 있으면 그렇지 않습니다. 탄광에서 정한 임계값 40을 그대로 쓸 수는 없습니다.
- **AVM에 연기 모델을 쓰는 문제.** Dark channel prior는 haze를 가정합니다. 조명 반사나 젖은 바닥의 반사는 다른 종류의 열화이므로 다른 점수가 필요합니다.

**일주일 안에 해 볼 실험.** 이미 가지고 있는 주차장 로그에서 LiDAR registration의 translation 블록 비율 λ1/λ3를 경로를 따라 계산하고, Figure 6처럼 그려서 임계값을 넘는 구간을 표시합니다. 그다음 그 구간에서만 뒤 차축 기준의 NHC를 넣은 wheel 속도 residual을 추가하고, wheel 융합을 항상 켠 경우와 항상 끈 경우와 비교해 끝점 drift를 봅니다. 항상 켠 경우가 이 논문에 빠져 있는 비교입니다.

**논문 아이디어.** "주차장을 위한 방향 선택적 degeneracy 기반 wheel/AVM 융합"입니다. Wheel 정보는 약한 eigenvector 방향(통로 방향)에만 넣고, 횡방향 위치와 yaw는 여전히 강한 LiDAR에 맡깁니다. 제대로 된 Ackermann 모델을 쓰고, 주차에 필요한 정확도 수준에서 평가합니다. FIRE-LIVWO는 자연스러운 baseline입니다. 켜고 끄는 이진 전환, 속도 전체를 구속하는 wheel 항, skid-steer 플랫폼이라는 점에서 그렇습니다.

## 용어 정리

- **4D mmWave radar**: 점마다 거리, 방위각, 고도각, Doppler 속도를 주는 radar. 연기와 먼지를 통과합니다.
- **Doppler velocity constraint**: radar 점마다 측정한 시선 방향 속도가 센서 속도를 그 점 방향으로 투영한 값과 같아야 한다는 구속.
- **Non-holonomic constraint (NHC)**: 바퀴 달린 차량은 자기 좌표계에서 옆이나 위아래로 움직이지 않는다는 가정.
- **Transmittance / dark channel prior**: 장면의 빛이 haze를 지나 얼마나 살아남는지를 나타내는 값. Dark channel prior는 영상 한 장으로 이 값을 추정합니다.
- **Observability score**: 여기서는 현재 측정값이 state를 얼마나 잘 구속하는지 나타내는 스칼라(vision은 O_V, 기하 구조는 O_G).
- **Eigenvalue 비율**: Hessian 블록의 가장 큰 eigenvalue를 가장 작은 eigenvalue로 나눈 값. 크면 한 방향이 다른 방향보다 훨씬 약하다는 뜻입니다.
- **Lever arm**: 센서와 IMU 사이의 오프셋. 차체가 회전하면 센서는 IMU에 대해 ω × 오프셋만큼 다르게 움직입니다.
- **IESKF**: iterated error-state Kalman filter. FAST-LIO2와 FAST-LIVO2가 쓰는 추정기.
