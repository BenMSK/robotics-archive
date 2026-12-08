> **TL;DR** Stereo 카메라와 IMU로 동작하면서 빈 공간과 막힌 공간을 촘촘하게 담은 지도까지 실시간으로 만드는 SLAM입니다. Depth network 두 개(좌우 stereo와 multi-view stereo)가 depth와 함께 픽셀마다 "얼마나 확신하는지"를 예측하고, 이 값 하나를 세 번 씁니다. 두 depth를 합칠 때, 각 픽셀이 occupancy map을 얼마나 강하게 바꿀지 정할 때, 그리고 estimator 안에서 submap을 정합하는 factor의 가중치를 정할 때입니다. EuRoC에서 mesh 오차가 0.144 m(SimpleMapping)에서 0.057 m로 줄었고, trajectory 정확도는 OKVIS2 수준을 유지하며, 지도는 13 Hz로 갱신됩니다.

| 한눈에 보기 | |
|---|---|
| **과제** | Pose와 함께 planner가 바로 쓸 수 있는 조밀한 volumetric occupancy map을 내놓는 visual-inertial SLAM |
| **입력 → 출력** | Stereo 영상 + IMU → 실시간 pose + voxel 크기 2.5 cm의 occupancy submap |
| **핵심 아이디어** | Stereo network와 multi-view depth network가 픽셀별 uncertainty를 예측하도록 학습시키고, 두 depth를 분산의 역수로 가중해 합친 뒤, 그 uncertainty를 occupancy 갱신과 지도 정합 factor의 가중치까지 그대로 전달합니다 |
| **실험 환경** | EuRoC(드론 sequence 11개, mesh 품질은 Vicon room 6개)와 Hilti-Oxford(손에 들고 찍은 challenge sequence 8개) |
| **대표 결과** | EuRoC mesh 오차 0.057 m (SimpleMapping 0.144 m). ATE는 causal 0.041 m / non-causal 0.030 m (OKVIS2 0.043 / 0.030) |
| **코드** | 논문에 언급이 없습니다 |

## 왜 이 논문인가

Sparse SLAM은 trajectory (궤적)와 landmark 점 구름을 줍니다. Planner는 이것만으로는 일할 수 없습니다. 주차 칸에 들어가거나 문을 통과하려면 공간을 잘게 나눈 칸 하나하나가 비어 있는지, 막혀 있는지, 아직 본 적이 없는지를 알아야 합니다. 이런 지도가 조밀한 **occupancy map** (점유 지도)입니다.

LiDAR가 있으면 만들기 쉽습니다. 거리 측정값 하나하나가 몇 cm 수준으로 정확하기 때문입니다. 카메라만 있으면 depth (깊이)를 neural network가 추정해야 하는데, 이 값은 픽셀에 따라 좋기도 하고 나쁘기도 합니다. 2 m 앞의 무늬 있는 선반은 잘 나오지만, 아무 무늬 없는 벽이나 기둥의 모서리는 그렇지 않습니다. 모든 픽셀을 똑같이 믿으면 나쁜 픽셀이 빈 공간에 있지도 않은 장애물을 만들고 벽을 뭉개 버립니다.

이 논문은 그런 나쁜 픽셀을 솔직하게 다루는 방법을 다룹니다. Network가 픽셀마다 얼마나 불확실한지를 스스로 말하게 하고, 그 값이 필요한 모든 곳에서 실제로 반영되게 합니다. Planning에서 SLAM으로 넘어가는 독자에게는, robust한 추정 전반에 나오는 원칙 하나를 짧게 보여 주는 좋은 예입니다. 모든 측정값을 믿는 만큼만 반영하되, 얼마나 믿을지는 경험 법칙이 아니라 데이터에서 얻으라는 원칙입니다.

## 먼저 알아둘 것

- **Factor graph로 푸는 visual-inertial SLAM.** 구하려는 값은 여러 시점의 로봇 state(위치, 자세, 속도, IMU bias)입니다. 측정값 하나가 **factor** 하나를 추가합니다. Factor는 state가 측정값과 일치하면 0이 되는 residual (잔차)과, 그 측정값이 얼마나 정밀한지를 나타내는 가중치로 이루어집니다. Estimator는 가중치를 곱한 residual 제곱의 합이 가장 작아지는 state를 찾습니다. 이 논문의 기반은 OKVIS2이고, 그 factor는 sparse landmark의 reprojection error, IMU pre-integration, relative pose입니다.
- **Stereo depth와 baseline.** 거리 b만큼 떨어진 두 카메라는 같은 점을 **disparity** (시차) u 픽셀만큼 어긋난 위치에서 봅니다. Depth는 d = f·b / u이고 f는 픽셀 단위 초점 거리입니다. 먼 점은 disparity가 아주 작아서 disparity가 조금만 틀려도 depth가 크게 틀립니다. Baseline이 넓으면 먼 곳의 depth가 좋아지지만 stereo 카메라의 baseline은 고정되어 있고 짧습니다.
- **Multi-view stereo (MVS).** 한 순간의 카메라 두 대 대신, 움직이는 카메라 한 대가 여러 순간에 찍은 영상을 씁니다. Baseline이 움직인 거리만큼 넓어지므로 먼 물체에 유리합니다. 단점도 있습니다. 카메라가 움직여야 하고 카메라 pose를 알아야 하므로 SLAM 추정값에 의존합니다. 논문은 이것을 "motion stereo", 고정된 카메라 쌍을 "static stereo"라고 부릅니다.
- **Occupancy와 log-odds.** Voxel마다 그 칸이 막혀 있을 확률 P를 저장합니다. 갱신하기 쉽도록 **log-odds** l = log(P / (1 − P))로 바꿔 저장합니다. 0은 "반반", 음수는 "아마 비어 있음", 양수는 "아마 막혀 있음"입니다. 물체의 표면은 이 값이 0을 지나는 곳입니다.
- **학습한 uncertainty (불확실성), aleatoric uncertainty.** Network가 픽셀마다 예측값과 그 퍼짐 정도 σ, 두 값을 출력하게 할 수 있습니다. 학습에 쓰는 loss는 틀리면 벌을 주되, σ가 크다고 인정하면 벌을 줄여 주고 그 대신 대가를 받습니다. 그 결과 예측이 자주 틀리는 바로 그 자리에서 σ가 커집니다. "Aleatoric"은 데이터 자체에서 오는 불확실성(무늬 없음, 가려짐 경계)을 뜻합니다. Network가 그런 장면을 본 적이 없어서 생기는 불확실성과는 다릅니다.

## 문제

| 접근 | 동작 방식 | 한계 |
|---|---|---|
| Sparse VI-SLAM (OKVIS2, ORB-SLAM3, OpenVINS, VINS-Fusion) | Landmark 수백 개를 추적하며 reprojection error와 IMU 오차를 최소화 | 지도가 점 구름입니다. 빈 공간과 막힌 공간을 표현하지 않아 planner가 쓸 수 없습니다. |
| 경험적 noise 모델을 쓰는 dense mapping (Supereight2) | Depth 영상을 voxel에 융합하되 depth noise가 depth에 비례하거나 그 제곱에 비례한다고 가정 | 제곱 모델은 모든 픽셀의 disparity 오차가 같다고 봅니다. 무늬 없는 벽이나 물체 경계에서는 맞지 않습니다. |
| SLAM 위에 얹은 dense mapping (SimpleMapping, SigmaFusion) | SLAM이 준 pose로 network depth를 지도에 융합 | 지도에서 estimator로 돌아가는 정보가 없습니다. 논문은 SigmaFusion이 메모리를 많이 쓴다는 점도 지적합니다. |
| Occupancy-to-point factor를 쓰는 LiDAR-visual-inertial SLAM (저자들의 이전 연구) | LiDAR 점을 factor graph 안에서 occupancy submap에 정합 | 정밀한 LiDAR 점을 전제로 만들었습니다. Network depth는 noise가 커서 점마다 가중치가 달라야 합니다. |
| Depth 출처가 하나뿐인 경우 | Stereo network만, 또는 MVS network만 사용 | Stereo는 먼 거리에 약합니다. MVS는 움직임과 정확한 pose가 필요합니다. |

모든 줄에서 빠져 있는 것은 같습니다. 통계적으로 의미 있는 픽셀별 depth uncertainty를 network에서 지도와 estimator까지 끝까지 전달하는 방법이 없었습니다.

## 핵심 아이디어

픽셀마다 uncertainty 하나를 예측하고, 그 값을 세 번 씁니다.

1. **융합.** 같은 픽셀에 대한 stereo depth와 MVS depth를 1/σ² 가중치로 평균합니다. 더 확신하는 network의 값이 더 많이 반영됩니다.
2. **지도 작성.** 융합한 depth를 occupancy map에 쓸 때, 불확실한 픽셀은 흐릿하고 약하게, 확신하는 픽셀은 날카롭게 갱신합니다.
3. **추정.** 조밀한 depth로 카메라 frame이나 submap을 다른 submap에 정합할 때, 각 점의 residual에 uncertainty에 따른 가중치를 줍니다. Noise가 큰 점이 pose를 끌고 가지 못하게 하는 것입니다.

**비유.** 두 사람이 벽까지의 거리를 잽니다. 한 사람은 짧은 줄자를 쓰고 언제든 잴 수 있습니다(static stereo). 다른 사람은 방 안을 걸어 다니며 삼각측량을 하는데, 먼 벽에는 잘 맞지만 걸어 다닐 공간이 있어야 합니다(motion stereo). 두 사람이 각자 "오차는 5 cm쯤" 또는 "오차는 50 cm쯤"이라고 함께 말해 준다면 두 값을 합리적으로 합칠 수 있습니다. 그다음 평면도에 벽을 그릴 때 자신 없는 곳은 굵은 연필로, 자신 있는 곳은 가는 펜으로 그립니다. 나중에 평면도 두 장을 겹쳐 맞출 때는 펜으로 그린 선부터 맞추고 연필 선은 거의 무시합니다.

| | 이전 | 이 논문 |
|---|---|---|
| Depth noise 모델 | Depth만으로 정해지는 식(비례 또는 제곱) | Network가 픽셀마다 예측 |
| Depth 출처 | Network 하나 | Stereo + MVS를 분산의 역수로 가중해 융합 |
| 지도 → estimator 피드백 | 없거나 LiDAR용 | 점마다 가중치가 다른 frame-to-map, map-to-map factor |
| 지도 구조 | 전역 volume 하나, 또는 사후에 정합하는 submap | Pose가 factor graph의 state인 submap |

![Figure 1 (위). Hilti-Oxford sequence에서의 출력. 추정한 trajectory(검은 선)와 occupancy submap을 보여 주며, submap마다 다른 색의 mesh로 그렸습니다. 오른쪽 아래 작은 사진은 카메라 영상 한 장으로, 계단이 보입니다. (논문 그림)](fig1.jpg)

Figure 1은 이 시스템이 만들어 내는 결과입니다. 색이 다른 조각 하나하나가 submap이고 검은 선이 trajectory입니다. Submap들은 서로 겹쳐 있고, estimator가 어떤 pose를 고치면 그 pose에 붙어 있는 submap 전체가 함께 움직입니다.

## 작동 방식

```flow
1. State 추정 | OKVIS2 factor graph가 reprojection error, IMU pre-integration, relative pose factor로 pose를 실시간 추정합니다.
2. Depth를 두 번 예측 | Stereo network는 좌우 영상 한 쌍에서, MVS network는 pose가 있는 왼쪽 영상 8장에서 depth와 픽셀별 σ를 출력합니다.
3. 두 depth 융합 | 픽셀마다 분산의 역수로 가중해 depth map 하나와 σ map 하나를 만듭니다.
4. Occupancy submap 갱신 | 기울기가 σ에 따라 달라지는 구간별 선형 sensor model로 2.5 cm voxel에 log-odds를 씁니다.
5. Submap 관리 | 최신 submap과의 겹침이 0.2 아래로 떨어지면 새 submap을 시작하고, 가장 오래된 covisible submap을 찾습니다.
6. 지도 factor 추가 | Frame-to-map과 map-to-map occupancy-to-point residual을 만들고 지도와 depth의 uncertainty로 가중합니다.
7. 최적화와 submap 이동 | Factor graph를 다시 풀고, 고쳐진 pose를 따라 submap이 함께 움직입니다.
```

![Figure 2. 블록 다이어그램. 영상과 IMU가 visual-inertial estimator(회색)로 들어갑니다. Stereo network(파랑)와 MVS network(주황, estimator가 준 pose와 sparse depth를 입력으로 받음)가 depth를 만들고, 이를 융합해 submap에 씁니다. Submap은 frame-to-map factor와 map-to-map factor가 되어 estimator로 돌아옵니다. (논문 그림)](fig3.jpg)

Figure 2는 같은 파이프라인을 고리 형태로 그린 것입니다. 오른쪽 화살표를 따라가 보면 depth가 submap으로 들어가고, submap이 factor가 되어 돌아옵니다. 여기서 말하는 "tightly coupled"는 바로 이 돌아오는 경로를 뜻합니다.

### 1단계: State 추정

각 시점의 state는 다음과 같습니다.

```
x = [ 위치, 자세(quaternion), 속도, gyro bias, accelerometer bias ]
```

모두 중력 방향에 맞춘 world frame W에서 본 sensor(IMU) frame S의 값입니다. Estimator는 OKVIS2이고, 다섯 묶음의 항으로 이루어진 cost를 최소화합니다.

```
c(x) = ½ Σ ρ_c( e_rᵀ W_r e_r )          sparse landmark의 reprojection, Cauchy robust loss
     + ½ Σ e_sᵀ W_s e_s                  연속한 state 사이의 IMU pre-integration
     + ½ Σ e_pᵀ W_p e_p                  pose graph의 relative pose factor
     + ½ Σ ρ_t( e_o2pᵀ W_o2p e_o2p )     frame-to-map occupancy-to-point factor, Tukey robust loss
     + ½ Σ ρ_t( e_o2pᵀ W_o2p e_o2p )     map-to-map occupancy-to-point factor, Tukey robust loss
```

`e`는 residual 벡터이고 `W`는 그 가중치 행렬, 즉 residual 공분산의 역행렬입니다. 앞의 세 줄은 OKVIS2 그대로입니다. `W_r`은 keypoint의 픽셀 noise에서, `W_s`는 IMU noise를 전파해서, `W_p`는 오래된 frame을 pose graph edge로 바꿀 때 landmark를 marginalize해서 얻습니다. Robust loss ρ는 정상적인 noise라고 보기에는 너무 큰 residual의 영향을 줄입니다.

마지막 두 줄이 이 논문이 학습한 uncertainty로 가중하는 부분이고, 6단계에서 설명합니다. 그 사이의 단계들은 이 두 줄에 필요한 depth와 지도를 만드는 과정입니다.

### 2단계: Depth를 두 번, 각각 uncertainty와 함께 예측

**Stereo network.** 기반은 Unimatch입니다. 사전 학습된 가중치에서 출발해 TartanAir 데이터셋으로 fine-tuning했고(문장을 이렇게 읽었습니다), 속도를 위해 post-refinement 단계는 뺐습니다. Unimatch는 disparity만 출력합니다. 저자들은 correlation volume 뒤에 MonoDepth2에서 가져온 decoder를 하나 더 붙여 픽셀별 σ_u를 출력하게 하고, 나머지 가중치는 고정한 채 이 decoder만 학습합니다. Loss는 다음과 같습니다.

```
L_st = L_u + L_∇ux + L_∇uy
L_u  = 픽셀에 대한 합  |u − u_gt| / σ_u  +  log σ_u
```

`u`는 예측한 disparity, `u_gt`는 정답, `σ_u`는 예측한 퍼짐 정도입니다. Laplace 분포의 negative log-likelihood입니다. 첫 항은 "오차가 σ의 몇 배 안에 들게 하라"는 뜻이고, 둘째 항은 "σ를 공짜로 키우지 말라"는 뜻입니다.

숫자로 보겠습니다. 어떤 픽셀의 disparity가 2 px 틀렸다고 합시다.

- Network가 σ = 0.5라고 주장하면 loss = 2/0.5 + log 0.5 = 4 − 0.69 = 3.31.
- σ = 2라고 주장하면 loss = 1 + 0.69 = 1.69.
- σ = 8이라고 주장하면 loss = 0.25 + 2.08 = 2.33.

σ가 오차의 전형적인 크기와 같을 때 loss가 가장 작습니다. 그래서 학습이 끝나면 σ_u는 network가 그 픽셀에서 자기 오차를 예보한 값이 됩니다.

나머지 두 항 `L_∇ux`와 `L_∇uy`는 같은 loss를 disparity map의 가로, 세로 방향 **차분**에 적용한 것이고, 논문은 "uncertainty 출력을 더 선명하게 하려고" 넣었다고 설명합니다. 두 픽셀의 차에 대한 퍼짐 정도는 다음과 같습니다.

```
σ_∇ux = sqrt( σ_u(x+1, y)² + σ_u(x−1, y)² )
```

y 방향도 같습니다. 독립인 두 값을 빼면 분산이 더해진다는 기본 규칙입니다.

그다음 disparity를 depth로 바꾸고, σ도 선형화해서 함께 바꿉니다.

```
d_st = f · b / u          σ_st = ( f · b / u² ) · σ_u
```

`f`는 rectify한 초점 거리, `b`는 stereo baseline입니다. 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다(EuRoC의 baseline 11 cm만 논문 Figure 3의 캡션에 나옵니다). f = 300 px이라고 하면 f·b = 33입니다.

- u = 16.5 px → d = 2.0 m. σ_u = 0.5 px이면 σ_st = 33 / 272 × 0.5 ≈ 0.06 m.
- u = 6.6 px → d = 5.0 m. σ_u가 같아도 σ_st = 33 / 43.6 × 0.5 ≈ 0.38 m.

똑같이 반 픽셀 틀렸는데 2 m에서는 6 cm, 5 m에서는 38 cm가 됩니다. 이 (5/2)² 배가 기존 시스템이 식으로 박아 넣는 "제곱 모델"입니다. 이 논문에서 달라진 점은 σ_u가 더 이상 모든 픽셀에서 같지 않다는 것입니다.

**MVS network.** 기반은 SimpleMapping의 network입니다. Factor graph에서 얻은 최신 pose가 붙은 왼쪽 카메라 영상 8장과, SLAM landmark로 만든 sparse depth map을 입력으로 받습니다. Sparse depth map은 network가 탐색할 depth 범위를 좁혀 줍니다. 논문은 8장을 "3 cm 또는 10 cm의 varying baseline"으로 고른다고 적었습니다. 선택한 view 사이의 최소 간격을 뜻하고 데이터셋마다 다르게 둔 것으로 보입니다(우리의 해석입니다). 논문 Figure 3에서는 8장 중 가장 넓은 baseline이 50 cm이고 stereo 카메라는 11 cm입니다.

저자들은 depth decoder와 구조가 같은 uncertainty decoder를 붙이고, 나머지를 고정한 채 ScanNet으로 학습합니다. 이 network는 log-depth로 계산합니다.

```
L_mvs = 픽셀에 대한 합  |log d − log d_gt| / σ_l  +  log σ_l
d_mvs = exp(log d)        σ_mvs = d_mvs · σ_l
```

`σ_l`은 log-depth의 uncertainty이고, 이는 **상대** 오차와 같습니다. σ_l = 0.02는 "depth의 약 2%"라는 뜻이므로 5 m에서는 0.10 m입니다.

**Calibration.** 학습을 마친 뒤 각 network의 σ에 상수 gain 하나를 곱합니다. Validation set에서 평균 Mahalanobis distance(오차를 σ로 나눈 값)가 1이 되도록 정한 값입니다. 이 과정이 없으면 일관되게 과신하거나 과소평가하는 network가 뒤의 모든 단계를 왜곡합니다.

두 network 모두 512 × 384로 줄인 영상을 10 Hz로 처리합니다.

### 3단계: 두 depth 융합

이제 픽셀마다 추정값이 두 개 있습니다. (d_st, σ_st)와 (d_mvs, σ_mvs)입니다. 두 오차가 독립이라고 가정하면 가장 좋은 결합은 다음과 같습니다.

```
σ_fuse² = 1 / ( 1/σ_st² + 1/σ_mvs² )
d_fuse  = σ_fuse² · ( d_st/σ_st² + d_mvs/σ_mvs² )
```

말로 풀면, 가중치가 1/σ²인 가중 평균이고, 융합한 분산은 두 입력 어느 쪽보다도 작습니다.

앞의 5 m 근처 픽셀로 계속해 보겠습니다. Stereo는 5.30 m ± 0.38 m, MVS는 5.00 m ± 0.10 m라고 합시다.

- 가중치: stereo는 1/0.38² ≈ 6.9, MVS는 1/0.10² = 100.
- d_fuse = (6.9 × 5.30 + 100 × 5.00) / 106.9 ≈ 5.02 m.
- σ_fuse = sqrt(1/106.9) ≈ 0.097 m.

여기서는 MVS 값이 거의 그대로 반영됩니다. 가까운 물체에서는 역할이 뒤바뀔 수 있고, MVS가 아주 큰 σ를 내놓는 곳(예를 들어 가려짐 경계)에서는 stereo 값이 거의 그대로 통과합니다.

![Figure 3. EuRoC의 한 frame. 왼쪽 열은 예측한 inverse depth(밝을수록 가까움), 오른쪽 열은 예측한 표준편차(파랑은 확신, 빨강은 불확실)입니다. 위: stereo network, baseline 11 cm. 가운데: MVS network, 8장에서 최대 baseline 50 cm. 아래: 융합 결과. 가운데의 선풍기와 배경을 보세요. (논문 그림)](fig4.jpg)

Figure 3은 논문이 이 단계를 설명하려고 넣은 그림입니다. 논문의 설명은 이렇습니다. 선풍기 스탠드는 stereo network의 depth가 더 세밀하고, 먼 물체는 MVS network가 더 선명하며, 융합은 양쪽에서 더 나은 쪽을 유지합니다. 오른쪽 열을 그림에서 읽어 보면, stereo의 σ는 배경 대부분에 중간 정도로 뿌옇게 깔려 있고, MVS의 σ는 표면에서는 아주 낮지만 선풍기 주변과 물체 윤곽을 따라 짙은 빨간 띠가 나타납니다. 융합한 σ는 거의 모든 곳에서 낮고 가는 윤곽선만 남습니다.

### 4단계: Occupancy submap 갱신

각 submap은 해상도가 적응적으로 바뀌는 octree(Supereight2)이고 가장 작은 voxel이 2.5 cm입니다. 픽셀마다 카메라 ray를 따라가며 지나는 voxel 하나하나에 **inverse sensor model**이 정한 log-odds 값 `l`을 줍니다. `d_r`을 ray 위에서 voxel부터 측정된 표면까지의 부호 있는 거리라고 합시다. 표면 앞쪽이 음수, 뒤쪽이 양수입니다.

```
l = l_min                       d_r < −3σ_d 일 때              확실히 표면 앞: 비어 있음
l = ( |l_min| / (3σ_d) ) · d_r  −3σ_d ≤ d_r < τ/2 일 때        표면에서 0을 지나는 경사 구간
l = l_max                       τ/2 ≤ d_r < τ 일 때            표면 바로 뒤: 막혀 있음
```

`l_min`은 "확실히 비어 있음"에 해당하는 값입니다(논문에서는 −5.015). `σ_d`는 그 픽셀의 depth 표준편차이고 여기서는 σ_fuse입니다. `τ`는 가정한 표면 두께로, 측정한 depth에 비례합니다(비례 계수는 논문에 없습니다). `l_max`는 경사 구간이 연속이 되도록 정해지며 |l_min| · τ / (6σ_d)가 됩니다. 표면보다 τ 넘게 뒤에 있는 voxel에 대해서는 이 모델이 아무 값도 주지 않습니다. 카메라가 볼 수 없는 곳이니 당연합니다.

Uncertainty의 효과는 모두 기울기 |l_min| / (3σ_d)에 들어 있습니다. 측정된 표면보다 3 cm 앞에 있는 voxel을 예로 들겠습니다.

- 확신하는 픽셀, σ_d = 2 cm: l = (5.015 / 0.06) × (−0.03) ≈ −2.5. "꽤 확실히 비어 있다."
- 불확실한 픽셀, σ_d = 10 cm: l = (5.015 / 0.30) × (−0.03) ≈ −0.5. "비어 있을 가능성이 조금 더 높다."

확신하는 픽셀은 얇고 날카로운 표면을 그립니다. 불확실한 픽셀은 표면 앞쪽 30 cm 폭에 걸쳐 의견을 넓게 퍼뜨리고, 어느 쪽으로도 강하게 단정하지 않습니다.

같은 voxel을 여러 번 관측하면 이동 평균으로 합칩니다.

```
L_k = ( L_{k−1} · w_{k−1} + l ) / ( w_{k−1} + 1 )       w_k = min( w_{k−1} + 1, w_max )
```

`L`은 저장된 값이고 `w`는 지금까지의 관측 횟수이며 `w_max`에서 멈춥니다(값은 논문에 없습니다). 예를 들어 어떤 voxel이 4번 관측된 뒤 L = −2.0이고 새 ray가 l = +1.0이라고 하면, 새 값은 (−8 + 1) / 5 = −1.4입니다. 상한이 있으므로 `w_max`번 관측한 뒤에도 새 관측이 1/(w_max + 1)만큼은 반영되어 지도가 계속 바뀔 수 있습니다.

Supereight2는 원래 σ_d를 depth에 대한 선형 또는 제곱 식으로 정합니다. 이 단계에서 논문이 바꾼 것은 말로는 간단하지만 효과가 큽니다. σ_d를 network가 픽셀마다 정해 준다는 점입니다.

### 5단계: Submap 관리

전역 volume 하나로 지도를 만들면 loop closure (루프 폐합) 뒤에 전부 다시 융합하지 않고는 고칠 수 없습니다. 그래서 지도를 **submap**으로 나누고, 각 submap을 그 submap을 시작한 순간의 sensor pose에 고정합니다. Estimator가 그 pose를 옮기면 submap도 함께 움직입니다.

- **새 submap을 시작하는 시점.** 현재 depth frustum(카메라가 보는 사각뿔 모양의 공간)이 최신 submap과 얼마나 겹치는지를 계속 추적합니다. Frustum 안에 점을 sampling해서 그 점들이 그 submap에서 이미 관측된 적이 있는지 확인하는 방식으로 근사합니다. 겹침이 ε_vol = 0.2 아래로 떨어지면 새 submap을 시작합니다. 이렇게 하면 submap이 고르게 분포하고, 정합하기에 충분하면서도 중복되지 않을 만큼만 겹칩니다.
- **어느 submap에 정합할지.** 최신 submap과 sparse landmark를 함께 관측한 다른 submap들을 기록해 둡니다(covisibility). 그중 landmark 점을 M_min = 100개 이상 공유하는 submap 가운데 **가장 오래된** 것을 고릅니다. 겹치는 submap 중 가장 오래된 것에 정합하기 때문에 기하학적인 loop closure가 됩니다. 로봇이 오래전에 지도를 만든 곳으로 돌아오면, 새 geometry가 바로 앞 submap뿐 아니라 옛 geometry에 묶입니다.

### 6단계: 지도 factor 추가

**Occupancy-to-point** residual은 3D 점 하나에 대해 이렇게 묻습니다. 지도에 따르면 이 점은 표면에서 얼마나 떨어져 있는가?

```
e_o2p = L( T · p ) / ‖∇L‖
```

`p`는 픽셀을 network depth로 back-projection해서 얻은 점입니다. `T`는 이 점을 측정된 frame에서 비교 대상 submap의 frame으로 옮기는 변환이고, 추정하려는 pose가 바로 이 `T` 안에 들어 있습니다. `L(·)`은 그 위치에서 submap의 log-odds이고 `∇L`은 그곳에서 log-odds의 공간 gradient입니다. 표면 위의 점은 정확히 L = 0인 곳에 있어야 합니다. Gradient 크기로 나누면 "log-odds 단위"가 미터로 바뀝니다.

예를 들어, 변환한 점에서 지도 값이 L = 0.8이고 그 근처에서 log-odds가 1 m당 40씩 변한다면 e = 0.8 / 40 = 0.02 m입니다. 점이 표면에서 막힌 쪽으로 2 cm 들어가 있다는 뜻이고, optimizer가 pose를 조금 움직여 되돌립니다. ICP와 달리 대응점을 찾는 과정이 없습니다. 지도에 값을 직접 물어봅니다.

두 가지 종류가 있습니다.

| Factor | 점의 출처 | 정합 대상 | 최대 점 수 |
|---|---|---|---|
| Frame-to-map | 현재 frame의 **stereo** depth | 그 frame과 가장 많이 겹치는 submap | 200 |
| Map-to-map | Submap m에 융합해 넣었던 **fused** depth | m과 가장 많이 겹치는 submap | 1000 |

현재 frame에는 왜 stereo를 쓸까요? Stereo network는 pose가 필요 없어서 최적화를 돌리기 전에 factor를 만들 수 있습니다. MVS depth는 최신 pose가 필요하므로 최적화가 끝난 뒤에야 나옵니다. 점이 상한보다 많으면 uncertainty가 가장 낮은 점들을 남깁니다(논문의 "we downsample the points with the lowest uncertainty"를 이렇게 읽었습니다).

이제 가중치입니다. Uncertainty가 estimator로 들어가는 지점입니다.

```
w_o2p = 1 / ( σ_map² + σ_d² )        σ_map = |l_min| / ( 3 · ‖∇L‖ )
```

`σ_d`는 그 점에 대한 network의 depth uncertainty입니다. `σ_map`은 지도에 이미 녹아 있는 uncertainty이고, 4단계의 경사 구간을 거꾸로 풀어서 얻습니다. 거기서 기울기가 |l_min| / (3σ)였으므로, 지도에서 잰 기울기 ‖∇L‖은 σ = |l_min| / (3‖∇L‖)에 해당합니다. 지도 속 표면이 가파르고 또렷하면 σ_map이 작고, 완만하고 흐릿하면 σ_map이 큽니다.

위와 같은 숫자로 ‖∇L‖ = 1 m당 40이면 σ_map = 5.015 / 120 ≈ 0.042 m입니다.

- 확신하는 점, σ_d = 0.03 m: w = 1 / (0.00175 + 0.0009) ≈ 378.
- 불확실한 점, σ_d = 0.15 m: w = 1 / (0.00175 + 0.0225) ≈ 41.

불확실한 점은 약 9분의 1만큼만 반영됩니다. 이 factor의 LiDAR 버전에서는 모든 점을 똑같이 정밀하다고 봤습니다. 카메라 depth에 그렇게 하면 가장 나쁜 픽셀이 pose를 좌우하게 됩니다.

### 7단계: 최적화와 submap 이동

1단계의 전체 cost를 Ceres로 최소화합니다. 실시간 estimator는 최근 frame과 keyframe에 대해 돌고, loop closure 최적화는 백그라운드에서 돕니다. 최적화가 끝날 때마다 submap pose를 갱신하므로 submap 전체가 전역적으로 일관되게 유지됩니다. 시각화나 평가에 쓰는 mesh는 submap마다 marching cubes로 뽑아 submap pose에 맞춰 배치합니다.

모든 실험은 Intel i7-13700 CPU와 Nvidia RTX 3080 GPU를 단 PC에서 수행했고, 데이터셋 안에서는 같은 파라미터를 썼습니다.

## 예시로 따라가기

**1부. 먼 벽의 픽셀 하나.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 차의 stereo 카메라가 주차장 통로 끝의 페인트칠한 벽을 보고 있습니다. 거리는 약 5 m이고 벽에는 무늬가 거의 없습니다.

| 단계 | 일어나는 일 | 값 |
|---|---|---|
| Stereo network | Disparity가 작고 무늬가 없어 σ가 큽니다 | 5.30 m ± 0.38 m |
| MVS network | 차가 40 cm 움직여서 baseline이 넓습니다 | 5.00 m ± 0.10 m |
| 융합 (3단계) | 가중치 6.9 대 100 | 5.02 m ± 0.097 m |
| Occupancy (4단계) | 벽 앞 29 cm부터 경사 구간 | 3 cm 앞의 voxel은 l ≈ −0.52 |
| Factor 가중치 (6단계) | σ_map = 0.042 m, σ_d = 0.097 m | w ≈ 90 |

제곱 모델을 쓰는 stereo 전용 시스템이라면 어떻게 될지 비교해 봅시다. 그 식이 이 픽셀에 σ = 0.10 m를 준다면, 실제 벽보다 28 cm 뒤인 5.30 m에 날카로운 벽을 그리고 정합에도 거의 온전한 가중치로 씁니다. 융합 파이프라인은 벽을 2 cm 이내에 놓고, 자신이 얼마나 확신하는지도 알고 있습니다.

**2부. 논문이 보여 주는 사례.** 논문 Figure 1의 아래쪽 절반이 실제 데이터에서의 이 비교입니다.

![Figure 1 (아래). 같은 계단을 두 가지 방식으로 복원한 결과. 왼쪽: stereo + MVS 융합과 학습한 uncertainty를 쓴 경우. 오른쪽: stereo depth와 경험적 uncertainty 모델을 쓴 경우. 오른쪽 mesh는 빈 공간에 떠 있는 조각이 더 많고 벽이 더 거칩니다. (논문 그림)](fig2.jpg)

Figure 1 (아래)에서 왼쪽 mesh는 융합한 depth를, 오른쪽 mesh는 stereo depth와 경험적 모델을 썼습니다. 논문은 왼쪽이 noise가 적고 더 완전하다고 설명합니다. 그림에서 읽어 보면, 오른쪽 mesh에는 계단 위쪽의 비어 있어야 할 공간에 작은 덩어리가 많이 떠 있습니다. Planner 입장에서 이 덩어리들은 실제로는 없는 장애물입니다.

이를 뒷받침하는 숫자는 EuRoC Vicon room sequence 여섯 개의 평균입니다(ablation 표).

| 구성 | Mesh 오차 | Completeness |
|---|---|---|
| Stereo network + 경험적 σ | 0.080 m | 50.38% |
| + 학습한 σ | 0.072 m | 50.31% |
| + MVS와 융합 | 0.057 m | 55.40% |

학습한 uncertainty만으로는 표면이 더 정확해지지만 복원되는 범위는 늘지 않습니다. MVS와 융합하면 둘 다 좋아집니다.

## 결과

**실험 구성.** 공개 데이터셋 두 개를 씁니다. **EuRoC**는 stereo 카메라와 IMU를 단 드론으로 찍은 sequence 11개이고, ground-truth trajectory가 있으며 Vicon room에는 mm 수준으로 정확한 point cloud도 있습니다. **Hilti-Oxford**는 카메라 5대와 IMU가 달린 장치를 손에 들고 찍었고, 듬성듬성한 ground-truth 위치와 mm 수준으로 정확한 조밀한 point cloud를 제공합니다. 카메라 5대는 모두 estimator에, 앞쪽 2대는 stereo network에, 앞쪽 왼쪽 카메라는 MVS network에 쓰며 camera-IMU extrinsic은 online으로 calibration합니다.

**Metric.**

- **ATE**(absolute trajectory error, RMSE, 단위 m): 추정한 trajectory를 SE(3)로 ground truth에 정렬한 뒤 계산합니다. 낮을수록 좋습니다.
- **Causal과 non-causal.** Causal은 각 pose를 그 시점에 추정된 값 그대로, 즉 과거 데이터만 쓴 값으로 평가합니다. Controller가 실제로 보게 되는 값입니다. Non-causal은 loop closure가 모두 끝난 최종 trajectory를 평가합니다.
- **Hilti 점수.** 논문은 위치 오차 구간 [1, 10] cm를 [0, 100]점으로 환산해 sequence마다 더한다고 설명합니다. 높을수록 좋습니다. 오차가 1 cm에 가까우면 점수가 가장 높고 10 cm를 넘으면 0점이라는 것은 우리의 해석입니다.
- **Mesh 정확도**: 추정한 mesh의 모든 vertex에서 ground truth까지의 평균 거리이고 outlier 임계값을 두지 않습니다. 단위는 m이고 낮을수록 좋습니다.
- **Completeness**: Ground-truth vertex 중 0.2 m 안에 추정 vertex가 있는 비율입니다. 높을수록 좋습니다.

**EuRoC, causal ATE (m)**

| Sequence | VINS-Fusion / DVI-SLAM | OKVIS2 | Ours |
|---|---|---|---|
| MH01 | 0.166 / 0.042 | 0.034 | 0.034 |
| MH02 | 0.152 / 0.046 | 0.029 | 0.031 |
| MH03 | 0.125 / 0.081 | 0.039 | 0.037 |
| MH04 | 0.280 / 0.072 | 0.065 | 0.072 |
| MH05 | 0.284 / 0.069 | 0.087 | 0.081 |
| V101 | 0.076 / 0.059 | 0.037 | 0.035 |
| V102 | 0.069 / 0.034 | 0.031 | 0.028 |
| V103 | 0.114 / 0.028 | 0.035 | 0.029 |
| V201 | 0.066 / 0.040 | 0.039 | 0.033 |
| V202 | 0.091 / 0.039 | 0.030 | 0.028 |
| V203 | 0.096 / 0.055 | 0.041 | 0.041 |
| **평균** | 0.138 / 0.051 | 0.043 | **0.041** |

**EuRoC, non-causal ATE (m)**

| Sequence | ORB-SLAM3 | OKVIS2 | Ours |
|---|---|---|---|
| MH01 | 0.036 | 0.021 | 0.019 |
| MH02 | 0.033 | 0.020 | 0.019 |
| MH03 | 0.035 | 0.032 | 0.029 |
| MH04 | 0.051 | 0.059 | 0.071 |
| MH05 | 0.082 | 0.061 | 0.066 |
| V101 | 0.038 | 0.035 | 0.035 |
| V102 | 0.014 | 0.014 | 0.014 |
| V103 | 0.024 | 0.020 | 0.021 |
| V201 | 0.032 | 0.023 | 0.024 |
| V202 | 0.014 | 0.019 | 0.016 |
| V203 | 0.024 | 0.027 | 0.022 |
| **평균** | 0.035 | 0.030 | 0.030 |

OKVIS2의 숫자는 저자들이 직접 돌려 얻은 값입니다. VINS-Fusion의 숫자는 ORB-SLAM3 논문에서, DVI-SLAM과 ORB-SLAM3의 숫자는 각 논문에서 가져왔습니다.

**EuRoC, mesh 품질.** SimpleMapping은 monocular-inertial 시스템입니다. 그래서 저자들은 **Ours-Mono**를 추가했습니다. 왼쪽 영상만 쓰고 stereo network를 뺀 구성입니다.

| Sequence | Mesh 오차 m (SimpleMapping / Ours-Mono / Ours) | Completeness % (SimpleMapping / Ours-Mono / Ours) |
|---|---|---|
| V101 | 0.176 / 0.076 / 0.042 | 40.58 / 41.74 / 44.28 |
| V102 | 0.123 / 0.073 / 0.041 | 55.07 / 54.96 / 58.38 |
| V103 | 0.161 / 0.093 / 0.048 | 47.74 / 55.92 / 68.48 |
| V201 | 0.155 / 0.090 / 0.072 | 41.93 / 39.62 / 43.64 |
| V202 | 0.156 / 0.073 / 0.069 | 56.37 / 54.79 / 57.66 |
| V203 | 0.090 / 0.089 / 0.072 | 62.58 / 58.42 / 59.96 |
| **평균** | 0.144 / 0.082 / **0.057** | 50.71 / 50.91 / **55.40** |

![Figure 4. 복원한 V102 방을 위에서 본 모습. Ground-truth point cloud까지의 거리를 색으로 표시했습니다(파랑 = 0 m, 빨강 = 0.4 m). 왼쪽: 이 논문. 오른쪽: SimpleMapping. 벽을 따라 보세요. 오른쪽 mesh는 방 가장자리에 빨강과 초록 띠가 있고 방 바깥으로 삐죽한 조각이 나와 있습니다. (논문 그림)](fig5.jpg)

Figure 4는 mesh 오차가 어디에서 생기는지 보여 줍니다. 두 mesh 모두 방 가운데 바닥은 파란색(정확함)입니다. 차이는 가장자리에 있습니다. SimpleMapping의 mesh(오른쪽)는 벽을 따라 굵은 빨강, 노랑 띠가 있고 방 바깥에 조각이 흩어져 있습니다. 이 논문의 mesh(왼쪽)는 가장자리에서도 대부분 파랑과 초록입니다. 논문도 개선이 "특히 방의 가장자리를 따라" 나타난다고 요약합니다.

**Hilti-Oxford, localization 점수 (높을수록 좋음)**

| Sequence | Causal: OKVIS2 / Ours | Non-causal: BAMF-SLAM / XR Penguin | Non-causal: OKVIS2 / Ours |
|---|---|---|---|
| exp01 | 8.46 / 4.62 | 15.38 / 40.00 | 45.38 / 55.38 |
| exp02 | 4.09 / 0.45 | 4.55 / 16.82 | 15.91 / 24.09 |
| exp03 | 0.00 / 0.00 | 8.24 / 16.47 | 0.00 / 0.00 |
| exp07 | 6.67 / 15.00 | 1.67 / 11.67 | 15.00 / 21.67 |
| exp09 | 5.00 / 2.50 | 1.25 / 15.00 | 10.62 / 16.88 |
| exp11 | 4.00 / 2.00 | 2.00 / 20.00 | 36.00 / 38.00 |
| exp15 | 14.44 / 20.00 | 7.78 / 24.67 | 47.78 / 43.33 |
| exp21 | 0.00 / 0.00 | 0.00 / 4.00 | 0.00 / 0.00 |
| **합계** | 42.66 / 44.57 | 40.86 / 150.62 | 170.70 / **199.35** |

논문은 여기에 덧붙여, "점수를 얻은 sequence에서" causal 점수는 평균 위치 오차 13.3 cm, non-causal 점수는 6.1 cm에 해당하고, 작성 시점에 leaderboard의 공개된 방법 가운데 1위였다고 밝힙니다. Ground-truth point cloud가 있는 exp04에서는 mesh 정확도 9.4 cm, completeness 62.2%를 얻었습니다. Figure 1의 장면이 이 sequence입니다.

**Ablation (EuRoC 평균)**

| 구성 | ATE causal / non-causal (m) | Mesh 오차 (m) | Completeness (%) |
|---|---|---|---|
| OKVIS2 baseline | 0.043 / 0.030 | – | – |
| + stereo network, 경험적 σ | 0.045 / 0.032 | 0.080 | 50.38 |
| + 학습한 uncertainty | 0.043 / 0.031 | 0.072 | 50.31 |
| + depth 융합 (전체 방법) | 0.041 / 0.030 | 0.057 | 55.40 |

**소요 시간 (평균 ± σ, ms)**

| 구성 요소 | OKVIS2 | Ours |
|---|---|---|
| VI 최적화 | 24.2 ± 5.3 | 34.3 ± 6.6 |
| Occupancy 갱신 | – | 11.6 ± 3.6 |
| Stereo network | – | 56.3 ± 24.1 |
| MVS network | – | 75.9 ± 9.7 |

표를 읽는 법은 다음과 같습니다.

- **좋아진 것은 trajectory가 아니라 지도입니다.** Mesh 오차는 SimpleMapping보다 60% 줄었습니다(0.144 → 0.057 m). ATE는 causal에서 0.043에서 0.041 m로 조금 줄었고 non-causal에서는 전혀 변하지 않았습니다(0.030 m). 논문도 이를 인정합니다. 융합한 depth가 "3 cm 수준의 정확도에 이르지 못해서" 이미 그만큼 정확한 trajectory를 더 좋게 만들지 못한다는 것입니다.
- **Sequence별로 보면 결과가 엇갈립니다.** Causal에서는 11개 중 7개에서 OKVIS2보다 좋고 2개는 같으며 2개(MH02, MH04)는 나쁩니다. Non-causal에서는 5개가 좋고 2개가 같으며 4개가 나쁩니다(MH04는 0.071 대 0.059).
- **Noise 모델이 나쁜 dense factor는 오히려 해롭습니다.** Ablation에서 경험적 σ로 stereo depth factor를 넣으면 ATE가 baseline보다 **나빠집니다**(causal 0.045 대 0.043). 학습한 uncertainty가 이를 원래 수준으로 되돌리고, 융합이 baseline보다 조금 더 낮춥니다. 가중치가 중요하다는 것을 이 논문에서 가장 분명하게 보여 주는 근거입니다.
- **"10%"와 "29%"의 의미.** 본문은 mapping 정확도가 학습한 uncertainty로 10%, depth 융합으로 29% 좋아졌다고 말합니다. 표에서 0.080 → 0.072가 10%이고 0.080 → 0.057이 29%입니다. 즉 29%는 stereo만 쓴 행을 기준으로 잰 값이어서 uncertainty 단계의 효과가 포함되어 있습니다. 학습한 uncertainty 위에 융합을 더한 효과(0.072 → 0.057)만 보면 21%입니다.
- **"가장 높은 정확도와 completeness"는 평균 기준입니다.** V203에서는 SimpleMapping의 completeness(62.58%)가 전체 방법(59.96%)보다 높습니다. Ours-Mono는 mesh 오차로는 모든 sequence에서 SimpleMapping을 이기지만 completeness는 6개 중 4개에서 더 낮습니다.
- **Hilti에서는 non-causal 결과가 강합니다.** 199.35점으로 OKVIS2의 170.70점, XR Penguin의 150.62점보다 높습니다. Causal에서는 차이가 작고(44.57 대 42.66) 그 차이는 sequence 두 개(exp07, exp15)에서 나옵니다. 다른 네 sequence에서는 causal 점수가 OKVIS2보다 낮습니다. exp03과 exp21에서는 OKVIS2와 이 방법 모두 0점인데, leaderboard의 두 방법은 점수를 얻었습니다.
- **표의 작은 불일치.** XR Penguin 열에 인쇄된 값을 더하면 148.63이고, 합계 행의 150.62와 맞지 않습니다. 다른 열은 합이 맞습니다.
- **속도.** 최적화 한 번에 34.3 ms가 논문이 말하는 29 Hz입니다(OKVIS2는 24.2 ms, 41 Hz). 75.9 ms가 걸리는 MVS network가 병목이고, 여기서 mapping 13 Hz가 나옵니다. 두 network는 GPU 메모리 3.51 GB를 씁니다. 본문에 따르면 시간은 MH01에서 쟀습니다.

## 한계

저자들이 향후 과제로 든 것은 다음과 같습니다.

- **동적 물체**를 다루지 않습니다. 움직이는 물체도 정적인 것처럼 지도에 융합됩니다.
- **Aleatoric uncertainty만 다룹니다.** Network는 영상 내용에서 오는 noise를 추정합니다. 학습 때 본 것과 전혀 다른 장면이라는 사실(epistemic uncertainty)은 알지 못합니다.
- **Planner와 연결하지 않았습니다.** Occupancy map을 planning과 control에 "바로 쓸 수 있다"고 설명하지만, 논문에서 실제로 그렇게 쓰지는 않았습니다.

우리가 보기에 눈에 띄는 점은 다음과 같습니다.

- **Localization은 거의 좋아지지 않았고** 일부 sequence에서는 나빠졌습니다. Tight coupling이 필요하다는 근거는 지도 품질과 ablation의 0.045 → 0.041에 기대고 있습니다.
- **독립 가정이 낙관적입니다.** Stereo network와 MVS network는 같은 왼쪽 영상을 봅니다. 무늬 없는 벽이나 반사에서 두 network의 오차는 서로 상관되어 있을 가능성이 높고, 그러면 융합한 σ가 실제보다 작아집니다. 논문은 이를 검증하지 않았습니다.
- **Uncertainty 자체를 평가하지 않았습니다.** Calibration plot이나 likelihood 점수가 없습니다. Calibration은 network마다 상수 gain 하나이고, 어떤 validation set에 맞췄는지는 밝히지 않았습니다.
- **지도 품질을 표면 mesh로만 측정했습니다.** Planning에서는 빈 공간을 잘못 판단하는 것도 표면 정확도만큼 중요한데, 빈 공간에 대한 metric은 없습니다.
- **장면이 작고 데스크톱 GPU를 씁니다.** EuRoC는 드론으로 찍은 machine hall과 Vicon room이고 Hilti-Oxford는 손에 들고 걸으며 찍었습니다. 차량 규모의 실험, 지도의 메모리 사용량, 임베디드 하드웨어에서의 시간은 없습니다.
- **빠진 세부 사항.** `w_max`, τ를 정하는 표면 두께 계수, Tukey와 Cauchy의 파라미터, 데이터셋별 MVS baseline이 없습니다. Frame-to-map factor와 map-to-map factor를 따로 떼어 본 ablation도 없습니다.
- **오타.** 구현 설명에서 MVS uncertainty를 "loss (13)"으로 학습한다고 적었습니다. 식 13은 log-depth를 depth로 바꾸는 식이고, MVS loss는 식 12입니다.

## 궁금할 만한 질문

**Q. Trajectory가 거의 좋아지지 않는데 왜 지도를 estimator에 묶나요?**
논문에서 근거를 찾을 수 있는 이유는 두 가지입니다. 첫째, submap pose가 factor graph의 state이므로 loop closure 뒤에 조밀한 지도가 추가 작업 없이 바로잡힙니다. 완성된 trajectory 위에 따로 만든 지도라면 다시 융합해야 합니다. 둘째, map-to-map factor가 새 geometry를 옛 geometry에 직접 묶어 주므로 sparse feature matching에 기대지 않는 loop closure 구속이 생깁니다. EuRoC보다 넓거나 feature가 부족한 곳에서 이것이 더 도움이 되는지는 논문에 나와 있지 않습니다.

**Q. 제곱 noise 모델은 물리적으로 근거가 있는데 왜 그대로 쓰지 않나요?**
근거가 있는 것은 맞고, 논문도 "좋은 근사"라고 부릅니다. 다만 이 모델은 모든 픽셀에서 disparity 오차가 같다고 가정합니다. 무늬 없는 벽이나 가려짐 경계에서는 같은 depth의 무늬 있는 표면보다 disparity 오차가 몇 배 큽니다. Ablation이 그 대가를 보여 줍니다. 경험적 모델을 학습한 σ로 바꾸면 mesh 오차가 0.080에서 0.072 m로 줄고, dense factor 때문에 생겼던 ATE 악화도 사라집니다.

**Q. 더 좋은 network 하나를 쓰면 되지 않나요? 왜 두 개인가요?**
두 network의 강점이 정반대이고, 고정된 baseline 하나로는 두 가지를 다 얻을 수 없기 때문입니다. Stereo는 로봇이 멈춰 있어도 동작하고 가까운 곳에 강합니다. MVS는 baseline이 넓어 먼 구조물에 강하지만 움직임과 정확한 pose가 필요합니다. 논문은 이 방법이 "특정 network에 의존하지 않는다"고 밝힙니다. Unimatch와 SimpleMapping의 MVS network는 저자들이 실제 장면에서 잘 동작한다고 확인한 조합일 뿐입니다.

**Q. Occupancy-to-point factor는 지도에 대한 ICP와 무엇이 다른가요?**
ICP는 측정한 점마다 가장 가까운 지도 점을 찾아 그 거리를 최소화하고, 대응점 찾기와 풀기를 번갈아 반복합니다. 여기에는 대응점을 찾는 단계가 없습니다. 지도가 연속적인 field이고, residual은 점 위치에서 읽은 field 값을 gradient로 나눠 미터로 바꾼 것입니다. 또 IMU 항, reprojection 항과 같은 최적화 안에 들어가므로 모든 센서가 각자의 공분산에 따라 한 번에 균형을 맞춥니다.

**Q. Network가 확신하면서 틀리면 어떻게 되나요?**
이 경우 방어 수단은 지도 factor에 걸린 Tukey robust loss뿐입니다. 나머지와 크게 어긋나는 residual의 영향을 제한하는 장치입니다. 확신하면서 틀린 depth는 occupancy map에도 날카롭게 반영됩니다. 지도의 이동 평균이 이를 희석하려면 이후의 관측이 다른 값을 내야 합니다. 저자들이 향후 과제로 든 epistemic uncertainty가 바로 이 빈자리입니다.

**Q. 직접 돌려 보려면 무엇이 필요한가요?**
Calibration된 stereo 카메라와 IMU, 두 network에 쓸 약 3.5 GB의 GPU 메모리, estimator인 OKVIS2, mapper인 Supereight2가 필요합니다. Uncertainty decoder 두 개도 직접 붙여 학습해야 합니다. Stereo 쪽은 ground-truth disparity가 있는 데이터셋으로, MVS 쪽은 논문처럼 ScanNet으로 학습하고 calibration gain도 맞춰야 합니다. 논문은 코드나 가중치를 공개하는지 밝히지 않았습니다.

## 실전 관점

**주차 스택에서의 위치.** 카메라 기반 SLAM과 sampling 기반 주차 planner 사이에 비어 있던 층입니다. 이런 planner에는 충돌 검사용 지도가 필요하고, GNSS가 닿지 않는 주차장에서 LiDAR 없이 가려면 그 지도를 카메라로 만들어야 합니다. 이 논문이 만드는 것이 바로 그것입니다. 미터 단위의 occupancy volume이고, loop closure 뒤에도 일관성을 유지하는 submap 구조입니다. AVM SLAM 논문(Sensors 2023)과도 생각이 통합니다. 그 논문은 AVM distortion error에 대응하려고 GICP의 점에 가중치를 주었습니다. 이 논문이 주는 교훈은 같은 방향에서 한 걸음 더 나아간 것입니다. 가중치를 픽셀마다 학습하고, 같은 가중치를 지도와 estimator 양쪽에 쓰라는 것입니다.

**실제 차에서 문제가 될 부분.**

- **동적 물체.** 빠져나가는 차와 보행자가 지도에 그대로 융합됩니다. 저자들도 다루지 않는다고 밝혔습니다.
- **주차장의 외관.** 페인트칠한 벽, 반짝이는 바닥, 반복되는 기둥은 depth network가 확신하면서 틀리기 쉬운 곳입니다. Uncertainty decoder는 주차장이 아니라 TartanAir와 ScanNet으로 학습했습니다. Aleatoric uncertainty만 모델링하므로 "이런 곳은 본 적이 없다"는 신호를 network가 낼 수 없습니다.
- **카메라 모델.** Network는 512 × 384의 rectify된 pinhole 영상을 받습니다. AVM fisheye 카메라에는 다른 depth front end가 필요하고, stereo 쪽은 실제 stereo 쌍이 있어야 합니다.
- **Loop 검출.** 정합할 submap을 함께 관측한 sparse landmark로 고릅니다. 기둥이 전부 똑같이 생긴 주차장에서는 이 선택이 틀릴 수 있고, 잘못된 map-to-map factor는 강한 구속으로 작용합니다.
- **연산량과 규모.** 데스크톱 RTX 3080과 방 크기의 장면에서 실험했습니다. 주차장 한 층 전체를 2.5 cm voxel로 담을 때의 메모리는 나와 있지 않습니다.

**일주일 안에 해 볼 실험.** 시스템을 다시 만들지 말고, 이 논문의 전제가 실제 주차장 데이터에서도 맞는지부터 확인합니다. Stereo 카메라와 IMU로 주차장을 한 바퀴 기록하고, 기준 depth로 쓸 LiDAR도 함께 기록합니다. 공개된 stereo network를 그대로 돌리고 LiDAR 점을 영상에 투영해 정답으로 삼은 뒤, disparity 오차를 depth에 대해 그려 봅니다. 무늬가 있는 영역과 없는 영역을 나눠서 그립니다. 같은 depth에서 영역에 따라 오차가 몇 배씩 다르다면 그 주차장에서는 제곱 모델이 맞지 않는 것이고, 학습한 σ에 공을 들일 가치가 있습니다. 다음 단계로 같은 depth 영상에서 occupancy grid를 두 개 만듭니다. 하나는 σ 식 하나로, 다른 하나는 측정한 오차에 맞춰 σ를 조정해서 만들고, 통로에 생긴 가짜 장애물 칸의 개수를 셉니다.

**논문 아이디어.** 저자들의 마지막 문장이 출발점입니다. Navigation까지 고리를 닫는 것입니다. Uncertainty를 아는 occupancy map이 있으면 planner가 "아마 비어 있음"과 "확실히 비어 있음"을 다르게 다룰 수 있습니다. 주차 planner가 장애물과 몇 cm 간격으로 움직이는 좁은 주차 공간에서, 지도의 σ_map이 클수록 커지는 clearance cost를 두면 path 길이와 depth 오차의 위험을 맞바꿀 수 있고, 카메라만 쓰는 주차장에서의 성공률이 평가 지표가 됩니다. SLAM 쪽에서 볼 수 있는 더 작은 주제도 있습니다. AVM 바닥 점에 대해 점별 uncertainty를 학습해 weighted GICP에 넣는 것으로, Sensors 2023 논문에서 손으로 설계한 가중치를 데이터 기반으로 바꾸는 후속 연구입니다.

## 용어 정리

- **Occupancy map**: voxel마다 막혀 있을 확률을 저장하는 volumetric 지도. 빈 공간을 명시적으로 표현합니다.
- **Log-odds**: occupancy 확률 P의 log(P / (1 − P)). 표면에서 0, 빈 공간에서 음수, 물체 안에서 양수입니다.
- **Inverse sensor model**: depth 측정값 하나를 그 ray 위 voxel들의 log-odds 값으로 바꾸는 규칙.
- **Aleatoric uncertainty**: 측정 자체에서 오는 불확실성(무늬 없음, 경계). Network가 픽셀마다 예측하도록 학습할 수 있습니다.
- **Multi-view stereo (MVS)**: pose를 아는 여러 영상으로 기준 영상의 depth를 구하는 방법. 움직이는 카메라 한 대의 영상을 쓰면 "motion stereo"입니다.
- **Inverse-variance fusion**: 두 추정값을 1/σ² 가중치로 합치는 방법. 결과의 분산은 두 입력 어느 쪽보다도 작습니다.
- **Submap**: pose 하나에 붙어 있는 국소 지도. 그 pose를 고치면 지도 전체가 함께 움직입니다.
- **Occupancy-to-point factor**: depth 점이 submap log-odds의 0 등위면에서 얼마나 떨어져 있는지를 재는 residual. Frame-to-map 정합과 map-to-map 정합에 씁니다.
- **Causal / non-causal 평가**: online으로 추정된 pose의 정확도 / loop closure가 끝난 최종 trajectory의 정확도.
