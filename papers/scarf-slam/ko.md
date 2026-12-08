> **TL;DR** ScaRF-SLAM은 일을 둘로 나눠 카메라 영상에서 dense 3D map을 만듭니다. Tracking은 전부 고전적인 feature 기반 SLAM(ORB-SLAM3 또는 OpenVINS)이 맡고, feed-forward depth 모델(Depth Anything 3)은 mapping에만 씁니다. SLAM의 pose는 고정된 값으로 두고, frame마다 하나, submap마다 하나씩 있는 scale 값만 최적화합니다. 저자들이 새로 만든 건물 규모 데이터셋에서 10 m 구간당 reconstruction 오차가 약 2 cm이고 precision이 80–83%입니다. 가장 좋은 비교 방법의 precision은 59–67%입니다. 지금의 depth foundation model은 dense geometry는 잘 만들지만 pose를 추정할 만큼 믿을 만하지는 않다는 것이 이 논문의 교훈입니다.

| 한눈에 보기 | |
|---|---|
| **과제** | 기존 SLAM 시스템 위에 얹어, 수동 카메라만으로 온라인 dense 3D reconstruction을 합니다 |
| **입력 → 출력** | 카메라 영상(SLAM이 쓴다면 IMU나 stereo도) → SLAM trajectory + scale이 일관된 dense point cloud map |
| **핵심 아이디어** | SLAM pose는 고정하고, pose가 붙은 keyframe을 작은 batch로 묶어 Depth Anything 3로 depth를 예측한 뒤, frame별 scale과 submap별 scale만 보정해 batch끼리 맞춥니다 |
| **실험 환경** | 새로 만든 ScaRF 데이터셋(실내 5개 sequence, fisheye + IMU, LiDAR ground truth), EuRoC, KITTI 00과 05, Oxford Spires 2개 sequence, ANYmal-D 로봇 |
| **대표 결과** | ScaRF 데이터셋 10 m 구간 기준 precision 80.4–82.9%, 오차 1.98–2.16 cm. Baseline은 precision이 최대 66.6%, 오차가 최소 3.39 cm입니다 |
| **코드** | 코드와 데이터셋 공개: github.com/ori-drs/ScaRF-SLAM |

## 왜 이 논문인가

Planner에는 dense geometry가 필요합니다. 벽, 기둥, 주차된 차, 빈 공간이 어디인지 알아야 합니다. 고전적인 visual SLAM은 pose는 정확하게 주지만 지도는 landmark 몇 개로 이루어진 sparse한 점 구름뿐입니다. 얼마 전까지 dense map을 얻는 현실적인 방법은 LiDAR나 depth 카메라였습니다.

VGGT, MASt3R, Depth Anything 3 같은 "geometric foundation model" (GFM)이 이 상황을 바꿨습니다. 영상 몇 장을 넣으면 forward pass 한 번으로 dense depth가 나옵니다. 그러자 MASt3R-SLAM과 VGGT-SLAM은 자연스럽게 다음 단계로 갔습니다. SLAM 시스템 전체를 이 모델 위에 세운 것입니다. Tracking, loop closure, mapping을 모두 모델의 예측으로 합니다.

이 논문은 적어도 지금은 그렇게 나누는 것이 틀렸다고 주장합니다. 제대로 초기화한 ORB-SLAM3가 GFM 기반 시스템보다 여전히 tracking을 잘한다는 것과, 모델을 pose 추정에서 떼어 놓으면 dense map이 나빠지기는커녕 더 좋아진다는 것을 숫자로 보여 줍니다. Planning에서 SLAM으로 넘어가는 사람에게는 쓸모 있는 설계 교훈입니다. 학습 모델은 성숙한 estimator에 모듈 하나로 붙일 수 있고, 둘을 잇는 데에는 아주 작은 최적화 문제면 충분합니다.

## 먼저 알아둘 것

- **Sparse map과 dense map.** Feature 기반 SLAM(ORB-SLAM3, OpenVINS)은 frame마다 눈에 띄는 점 수백 개를 추적하고 그것으로 카메라 pose를 추정합니다. 지도는 그 점들이 전부입니다. Localization에는 충분하지만 충돌 검사에는 쓸 수 없습니다. Dense map은 (거의) 모든 픽셀에 3D 점이 있는 지도입니다.
- **Geometric foundation model (GFM)과 feed-forward.** 방대한 3D 데이터로 학습한 큰 transformer입니다. "Feed-forward"는 실행할 때 최적화를 하지 않는다는 뜻입니다. 영상을 넣으면 depth map이(많은 경우 카메라 pose도) 바로 나옵니다. 이 논문이 쓰는 Depth Anything 3 (DA3)는 이미 알고 있는 카메라 intrinsics와 pose를 추가 입력으로 받아 예측에 반영할 수도 있습니다.
- **Back-projection (역투영).** 픽셀 u, 그 픽셀의 depth d, 카메라 intrinsics K가 있으면 카메라 좌표계의 3D 점을 얻습니다. 논문은 이것을 π⁻¹(u, d; K)로 씁니다. 여기에 카메라 pose T를 곱하면 world 좌표계의 점이 됩니다. 모든 픽셀에 이렇게 하면 depth map이 point cloud가 됩니다.
- **Scale, SE(3), Sim(3).** 강체 pose(rotation + translation, 숫자 6개)는 SE(3)의 원소입니다. Sim(3)는 여기에 scale 값 하나를 더한 것입니다. 영상에서 예측한 depth는 보통 모양은 맞지만 전체에 곱해지는 배율이 틀려 있고, 그 배율이 예측할 때마다 다를 수 있습니다. 그래서 예측들을 이어 붙일 때는 대개 둘 사이의 Sim(3)를 추정합니다.
- **Submap과 loop closure (루프 폐합).** GFM은 GPU 메모리 때문에 영상 수천 장을 한꺼번에 받을 수 없어서, 긴 sequence는 작은 batch로 나눠 처리합니다. Batch 하나가 지도의 한 조각, 즉 submap이 됩니다. SLAM 시스템이 전에 왔던 곳을 알아보면(loop closure) trajectory 전체를 바로잡고, 그러면 모든 submap도 함께 움직여야 합니다.

## 문제

| 접근 | 동작 방식 | 한계 |
|---|---|---|
| 고전적인 feature 기반 SLAM (ORB-SLAM3, OpenVINS, maplab) | Sparse keypoint와 기하 최적화 | 정확하고 유연하지만 dense reconstruction이 없습니다 |
| Depth 센서를 쓰는 dense SLAM (KinectFusion, ElasticFusion) | 측정한 depth를 TSDF나 surfel로 융합 | 능동형 거리 센서가 필요합니다 |
| GFM 이전의, SLAM이 이끄는 학습 depth (SimpleMapping, OKVIS2-X) | SLAM pose로 multi-view stereo network를 이끌고 depth를 volume에 융합 | Volume 융합은 메모리가 더 듭니다. 논문은 자신들의 point cloud 방식이 더 가볍고 확장하기 쉽다고 봅니다 |
| Chunk 단위 GFM reconstruction (VGGT-Long, DA3-Long) | GFM을 chunk마다 돌리고 Sim(3)로 정렬 | 완전한 SLAM 시스템이 아니고, 정렬이 GFM의 geometry를 그대로 믿습니다 |
| Tightly coupled GFM SLAM (MASt3R-SLAM, VGGT-SLAM 2.0, MASt3R-Fusion) | Tracking, loop closure, mapping을 모두 GFM 예측으로 수행 | 아래에서 설명합니다 |

논문은 tightly coupled 시스템의 문제를 세 가지로 구체적으로 짚습니다.

1. **오차가 pose로 흘러 들어갑니다.** GFM의 예측은 "scale을 빼고 보더라도 기하학적으로 완전히 정확하지 않습니다". 이런 예측을 정렬해서 pose를 구하면 pose가 그 오차를 물려받습니다.
2. **품질과 지연 사이의 trade-off.** 모델은 입력 view가 많고 시점이 다양할수록 geometry를 잘 예측합니다. 그런데 view가 많아지면 GPU 메모리가 더 들고 pose가 나오기까지 시간이 더 걸립니다. 로봇은 pose가 지금 필요합니다.
3. **확장이 어렵습니다.** GFM 기반 tracker에 IMU, fisheye 카메라, multi-camera rig를 붙이려면 그때마다 구조를 새로 설계해야 합니다. 고전적인 SLAM은 이 모두를 오래전부터 지원해 왔습니다. 게다가 지금의 GFM은 주로 시야각이 제한된 rectified pinhole 영상으로 학습했는데, 좁은 공간에서 tracking을 유지해 주는 것은 fisheye입니다.

저자들은 일부 논문에서 GFM 기반 SLAM이 monocular ORB-SLAM3를 이긴다고 보고하는 이유도 설명합니다. 그런 benchmark는 규모가 작고, 고전적인 monocular 방법에 꼭 필요한 초기화용 움직임이 없습니다. EuRoC에서 초기화 구간을 빼고 평가하면 순위가 뒤집힙니다(결과 절 참고).

## 핵심 아이디어

카메라가 어디 있는지를 depth 모델에 묻지 않습니다. SLAM 시스템에 묻고, 그 답을 믿습니다.

1. **Tracking은 고전적인 SLAM만 합니다.** Pose가 카메라 주기로 지연 없이 나옵니다. GFM은 pose에 손대지 않습니다.
2. **Mapping은 GFM만 합니다.** Pose가 붙은 keyframe을 작은 batch로 묶어 DA3에 넣으면 depth와 confidence가 나옵니다.
3. **둘을 잇는 것은 scale뿐입니다.** 각 depth map을 SLAM pose 자리에 놓습니다. 바꿀 수 있는 것은 scale 하나뿐입니다. Frame마다 숫자 하나, 그다음 submap마다 숫자 하나입니다. 논문은 GFM의 출력을 "측정값이 아니라 prior"라고 부릅니다.

**비유.** 측량 기사와 스케치 화가가 함께 건물 지도를 만든다고 해 봅시다. 측량 기사(SLAM)는 그림은 못 그리지만 스케치할 때마다 어디에 서 있었는지 정확히 압니다. 화가(GFM)는 방마다 풍부하고 세밀한 스케치를 그리지만 스케치마다 배율이 조금씩 다릅니다. Tightly coupled 방식은 화가에게 스케치들을 비교해서 자기가 서 있던 위치까지 알아내라고 합니다. ScaRF-SLAM은 스케치를 측량 기사가 알려 준 위치에 핀으로 고정하고, 두 스케치에 함께 나오는 모서리가 같은 자리에 올 때까지 배율만 조절합니다.

| | Tightly coupled GFM SLAM | ScaRF-SLAM |
|---|---|---|
| Pose를 추정하는 주체 | GFM 예측을 Sim(3)나 SL(4)로 정렬해서 추정 | 고전적인 SLAM 시스템 |
| 지도에서 최적화하는 것 | 예측 사이의 전체 변환(각각 숫자 7개 이상) | Frame마다 scale 하나, submap마다 scale 하나 |
| 센서 | 대부분 monocular pinhole | SLAM이 지원하는 것은 무엇이든: fisheye, IMU, stereo, multi-camera |
| 입력 batch가 작을 때 | Geometry와 tracking이 모두 나빠집니다 | Tracking은 영향이 없고 지도도 조금만 나빠집니다 |

## 작동 방식

```flow
1. 고전적인 SLAM으로 tracking | OpenVINS나 ORB-SLAM3가 원본 영상(과 IMU)으로 지연 없이 pose를 냅니다.
2. Mapping용 keyframe 선택 | 3 Hz 후보 가운데 충분히 이동했거나 회전한 frame을 고릅니다. 거리 기준은 장면의 depth에 따라 바뀝니다.
3. DA3로 depth 예측 | Pose가 붙은 rectified keyframe 6장을 넣으면 frame마다 depth map과 confidence map이 나옵니다.
4. Frame scale 보정 | Frame 사이의 LightGlue match로 3D 점 쌍을 만들고, 그 쌍이 겹치도록 frame별 scale을 GTSAM으로 최적화합니다.
5. 점 융합 | 여러 frame에서 온, 같은 표면을 나타내는 점을 confidence 가중 평균으로 합칩니다.
6. Submap scale 보정 | 이웃한 submap은 frame 하나를 공유합니다. Sliding window 안에서 submap별 scale을 최적화합니다.
7. Loop closure 반영 | SLAM이 trajectory를 고치면 submap이 anchor pose를 따라 움직이고, submap scale을 전체에 대해 다시 최적화합니다.
```

![Figure 1. 위: mapping 모듈로 복원한 2층짜리 사무실입니다(달성 가능한 최고 품질을 보이려고 ground truth pose를 썼습니다). Ground truth로 쓴 정합된 LiDAR scan(초록 점)과 겹쳐 그렸습니다. 작은 사진은 촬영 장비로, LiDAR mapping 장치 위에 Insta360 카메라를 올린 것입니다. 아래: 파이프라인. Fisheye 영상이 SLAM 시스템으로 들어가고, pose가 붙은 keyframe이 GFM으로 갑니다. Depth는 frame scale 보정과 융합, submap scale 보정을 차례로 거쳐 global map에 들어가고, SLAM이 loop를 닫으면 global map도 갱신됩니다. (논문 그림)](fig1.jpg)

### 1단계: 고전적인 SLAM으로 tracking

**입력**은 원본 카메라 영상이고 IMU나 두 번째 카메라가 더해질 수 있습니다. **출력**은 frame마다의 pose와, loop가 닫힐 때마다 나오는 보정된 trajectory입니다.

SLAM 시스템은 전혀 건드리지 않습니다. Mapping 모듈에 필요한 것은 trajectory뿐입니다. 논문은 이를 보이려고 세 가지 구성을 씁니다.

- **OV-SLAM**(OpenVINS에 pose graph optimization을 더한 것): ScaRF 데이터셋에서 원본 fisheye 영상으로 mono-inertial.
- **ORB-SLAM3 mono-inertial**: Oxford Spires sequence.
- **ORB-SLAM3 stereo**: KITTI.

Monocular SLAM과도 함께 쓸 수 있다고 하지만 reconstruction 실험에서는 쓰지 않았습니다.

### 2단계: Mapping용 keyframe 선택

**입력**은 pose가 붙은 영상 stream이고 **출력**은 GFM에 보낼 frame입니다.

입력 영상이 6장뿐인 GFM에는 그 6장을 잘 골라 줘야 합니다. 영상이 거의 똑같으면 baseline이 너무 짧아 먼 표면을 구분하지 못합니다. 너무 멀리 떨어져 있으면 겹치는 부분이 적어 reconstruction에 구멍이 생깁니다.

먼저 stream을 mapping 모듈이 감당할 수 있는 주기(논문에서는 3 Hz)로 줄입니다. 그다음 후보 frame k와 마지막으로 고른 keyframe k′에 대해 SLAM pose로 위치 변화 Δt와 회전 변화 ΔR을 계산하고, 다음 조건을 만족하면 그 frame을 고릅니다.

```
Δt > τ_t    또는    ΔR > τ_R
```

말로 풀면, 카메라가 충분히 멀리 움직였거나 충분히 돌았을 때 frame을 남깁니다. τ_R은 고정입니다. τ_t는 바뀝니다. Batch가 끝날 때마다 가장 최근 frame의 depth 중앙값 d_med를 구하고, d_med가 기준값 τ_d보다 크면 열린 공간이라고 보고 τ_t를 키웁니다(최대 1 m). 그렇지 않으면 가까운 곳을 세밀하게 복원하도록 τ_t를 작게 둡니다.

두 번째 규칙은 믿기 어려운 먼 점을 걸러 냅니다. 각 batch 안에서 depth가 아래 값을 넘는 점은 버립니다.

```
d_max = α · τ_t,    α = 20
```

τ_t = 1 m이면 20 m까지의 점을 남깁니다. τ_t = 0.3 m(ablation에서 비교 대상으로 쓴 고정값)이면 6 m까지만 남깁니다. Baseline이 짧으면 먼 geometry에 대해 믿을 만한 정보를 줄 수 없다는 생각입니다. τ_R과 τ_d의 값은 논문에 나와 있지 않습니다.

![Figure 4. 실외에서 홀을 지나 복도로 들어가는 한 sequence의 keyframe 선택. 초록 점 하나가 고른 keyframe 하나입니다. 실외와 홀에서는 점 사이가 멀고(열린 공간, 긴 baseline) 복도에서는 촘촘합니다(좁은 공간, 짧은 baseline). (논문 그림)](fig4.jpg)

### 3단계: DA3로 depth 예측

**입력**은 keyframe 영상 batch와 intrinsics K, SLAM pose T이고, **출력**은 frame마다의 depth map D와 confidence map C입니다. Batch 하나가 **submap** 하나를 이룹니다.

DA3는 pinhole 영상으로 학습했기 때문에 fisheye 영상을 먼저 pinhole 영상으로 rectify합니다. (Tracking에는 여전히 원본 fisheye를 씁니다.) 실험에서 batch 크기는 6이고, 그중 한 장은 이전 batch와 겹칩니다.

DA3에는 pose를 입력으로 받는 모드가 있습니다. 논문에 따르면 이때 모델은 내부에서 예측한 pose를 주어진 pose에 Sim(3) 변환으로 정렬하고, 그에 맞춰 depth의 scale을 조정한 뒤, 자신이 예측한 intrinsics와 pose를 주어진 K와 T로 덮어씁니다. 그래서 depth는 이미 SLAM의 scale에 대략 맞춰져 나옵니다. SLAM pose는 예측 자체를 좋게 만드는 prior 역할도 합니다. Pose를 넣지 않은 변형("w/o Ext.")은 결과가 조금 나쁩니다.

Confidence가 기준값보다 낮은 depth는 버립니다. 나머지를 back-projection해서 point cloud를 만듭니다.

그런데 왜 고칠 것이 남을까요? 그 Sim(3) 하나는 batch 전체에 대한 보정 한 번입니다. Batch 안의 depth map들은 여전히 서로 완벽하게 맞지 않고, 한 batch와 다음 batch도 맞지 않습니다. 이 두 수준을 4단계와 6단계가 각각 처리합니다.

### 4단계: Frame scale 보정

**입력**은 submap 하나의 depth map들과 SLAM pose이고, **출력**은 frame마다 양수 scale s_i 하나입니다.

Submap 안의 frame 쌍 (i, j)마다 LightGlue로 sparse feature match를 찾고 기하 검증을 거칩니다. Match 하나는 "frame i의 픽셀 u_i와 frame j의 픽셀 u_j가 같은 실제 점을 보고 있다"는 뜻입니다. 두 픽셀을 각자의 예측 depth로 back-projection하고 SLAM pose로 world 좌표계로 옮기면 같은 자리에 와야 합니다. 실제로는 정확히 겹치지 않습니다. 그래서 겹치도록 scale을 정합니다.

```
{s_i}에 대해 최소화:   Σ (frame 쌍 (i, j))   Σ (match (u_i, u_j))
   ‖ T_i · ( s_i · π⁻¹(u_i, D_i(u_i); K_i) )  −  T_j · ( s_j · π⁻¹(u_j, D_j(u_j); K_j) ) ‖²
```

기호는 다음과 같습니다. `D_i(u_i)`는 픽셀 u_i에서 예측한 depth입니다. `π⁻¹(…)`는 카메라 좌표계의 3D 점입니다. `s_i`는 그 점을 시선(ray)을 따라 늘이거나 줄입니다. `T_i`는 그 점을 world 좌표계로 옮기는, 고정된 SLAM pose입니다. 식 전체는 world에서 두 점 사이 거리의 제곱을 모든 match에 대해 더한 것입니다. Factor graph 라이브러리인 GTSAM으로 풉니다. Frame이 6장인 submap에서 미지수는 숫자 6개뿐이어서 0.05 s면 됩니다.

2D로 만든 작은 예를 봅시다(이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다). SLAM에 따르면 카메라 A는 (0, 0)에, 카메라 B는 (2, 0)에 있습니다. 둘 다 벽 모서리를 보고 있고, 그 모서리의 실제 위치는 (1, 4)입니다.

- A의 depth가 5% 길어서 A는 모서리를 1.05 × (1, 4) = (1.05, 4.20)에 놓습니다.
- B의 depth가 3% 짧아서 B는 모서리를 (2, 0) + 0.97 × (−1, 4) = (1.03, 3.88)에 놓습니다.
- 같은 모서리가 32 cm 떨어진 두 곳에 생깁니다. 벽이 두 겹으로 보이는 "double wall"입니다.
- 최적화 결과는 s_A = 0.952, s_B = 1.031입니다. 두 점이 모두 (1, 4)로 옮겨 갑니다.

답이 하나뿐이라는 점에 주목하세요. 점에 scale을 곱하면 그 점은 카메라에서 나가는 ray를 따라 움직이고, 두 ray는 한 곳에서만 만납니다. 카메라 위치가 고정되어 있고 이미 알고 있으므로, match된 점 한 쌍이 두 scale을 모두 정해 줍니다. 사실상 삼각측량입니다. Pose를 고정하면 이렇게 작은 최적화로 충분한 이유가 여기에 있습니다(우리의 해석). Baseline이 클수록 scale을 더 잘 관측할 수 있다는 논문의 언급도 같은 이유로 설명됩니다. 거의 평행한 ray는 어디서 만나는지가 불분명하기 때문입니다.

![Figure 2. Frame scale 최적화. 왼쪽: 설명을 위해 depth scale을 일부러 무작위로 흐트러뜨린 상태이고, 빨간 상자는 같은 물체가 두 번 나타나거나 어긋난 곳(시계, 선반, 의자)입니다. 가운데: 두 frame 사이의 LightGlue match. 오른쪽: 최적화 뒤에는 겹쳐 보이던 것들이 하나로 맞습니다. (논문 그림)](fig2.jpg)

### 5단계: 점 융합

**입력**은 submap 하나에서 scale을 보정한 frame별 point cloud이고, **출력**은 더 가볍고 깨끗한 point cloud 하나입니다.

이웃한 frame은 거의 같은 표면을 보기 때문에, 그대로 두면 submap 안에 같은 벽이 여러 번 들어 있습니다. MASt3R-SLAM은 모델이 주는 픽셀별 matching feature로 이런 중복을 합칩니다. DA3는 matching feature를 주지 않으므로, 논문은 geometry만으로 중복을 찾습니다.

Frame i의 점들을 K_j와 두 pose를 써서 기준 frame j로 투영합니다. 투영한 점은 frame j의 어느 픽셀 위에 떨어지고, j에서 본 depth 값을 갖습니다. 이 depth가 frame j가 그 픽셀에서 스스로 예측한 depth와 기준값 이내로 가까우면 두 점을 같은 표면 점으로 봅니다. 그리고 두 confidence로 가중 평균한 점 하나로 바꿉니다.

예를 들어(지어낸 숫자입니다) depth가 3.98 m(confidence 0.9)와 4.04 m(confidence 0.3)인 두 점은 (0.9 × 3.98 + 0.3 × 4.04) / 1.2 = 3.995 m가 됩니다.

이 단계는 4단계를 거친 뒤에만 제대로 동작합니다. Scale을 보정하기 전에는 같은 표면의 두 사본이 기준값보다 멀리 떨어져 있을 수 있어서 중복으로 인식되지 않습니다.

![Figure 3. Point cloud 융합. 왼쪽: 두 frame의 예측을 두 가지 색(주황과 파랑)으로 그렸고 대부분 겹칩니다. 오른쪽: 빨간 점은 두 frame에서 온 점을 합친 것이고, 점의 수가 41% 줄었습니다. (논문 그림)](fig3.jpg)

### 6단계: Submap scale 보정

**입력**은 융합을 마친 submap들이고 **출력**은 submap마다 양수 scale s_j 하나입니다.

각 submap의 point cloud는 가운데 frame의 SLAM pose에 anchor로 묶어 둡니다. 이웃한 submap은 **frame 하나가 겹치도록** 만듭니다. Submap j의 마지막 영상이 submap j+1의 첫 영상입니다. 이 영상은 두 batch에서 한 번씩, 모두 두 번 depth map을 받았으므로 모든 픽셀이 match된 점 쌍 (p, p′)을 그냥 줍니다.

```
{s_j}에 대해 최소화:   Σ (이웃한 submap (j, j+1))   Σ (match된 점 (p, p′))
   ‖ T_j · ( s_j · p )  −  T_(j+1) · ( s_(j+1) · p′ ) ‖²
```

4단계와 같은 생각을 한 수준 위에서 적용한 것입니다. p는 submap j의 local 좌표계에서 본 점, T_j는 submap의 anchor pose, s_j는 submap의 scale입니다. 공유하는 frame이 서로 맞을 때까지 각 submap을 anchor를 중심으로 늘이거나 줄입니다. 논문은 submap 사이의 baseline이 frame 사이보다 커서 scale을 더 잘 관측할 수 있다고 적었습니다.

속도를 위해, 새 submap이 생기면 최근 N개의 submap만 최적화합니다(sliding window, N의 값은 논문에 없습니다). SLAM이 trajectory를 갱신하면 모든 submap에 대한 global 최적화를 수행합니다.

### 7단계: Loop closure 반영

이 모듈은 후처리 도구가 아니라 incremental SLAM 시스템의 한 부분으로 설계되었습니다. 그래서 실시간으로 유지하는 지도가 SLAM trajectory를 따라가야 합니다. Loop closure가 검출되어 trajectory가 바뀌면 다음과 같이 처리합니다.

1. Loop에 관련된 frame을 가진 submap들 사이에서 LightGlue match를 계산합니다. 시간상 멀리 떨어진 submap 사이에 새 edge가 생깁니다.
2. 모든 submap을 anchor frame의 갱신된 pose로 강체 이동합니다.
3. 새 pose와 새 edge를 넣고 submap 수준의 scale 최적화를 다시 수행합니다.

지도가 pose에 매달린 submap들의 모음이기 때문에 loop closure 뒤의 보정이 쌉니다. Anchor를 옮기고 submap마다 숫자 하나씩만 다시 풀면 됩니다.

**연산 환경.** 모든 실험은 Intel Core Ultra 7 265HX와 메모리 12 GB의 NVIDIA RTX PRO 3000 Blackwell GPU가 달린 노트북에서 돌렸습니다. Frame 6장짜리 submap 하나에 1.5 s 정도 걸립니다(세부 시간은 결과 절에 있습니다).

## 예시로 따라가기

**1부. 주차장에서의 submap 하나.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 시간만 논문이 노트북에서 잰 값입니다.

| 단계 | 일어나는 일 |
|---|---|
| Tracking | 차가 주차장 통로를 따라 굴러갑니다. Visual-inertial SLAM이 영상마다 pose를 냅니다. |
| 선택 | 직전 batch의 depth 중앙값이 몇 m였으므로 τ_t는 0.3 m, d_max는 6 m로 유지됩니다. 새 keyframe 5장을 모으려면 차가 1.5 m쯤 가야 합니다. |
| 예측 | 그 5장과 이전 submap의 마지막 frame을 DA3에 넣습니다(0.93 s). Depth map 6장이 나옵니다. |
| Frame scale | LightGlue가 frame들을 matching합니다(0.32 s). 기둥 모서리가 한 frame의 point cloud에서는 4.00 m에, 다른 frame에서는 4.12 m에 있습니다. 최적화(0.05 s)가 frame들의 scale을 몇 % 조정하면 두 모서리가 합쳐집니다. |
| 융합 | 여러 frame이 본 바닥과 기둥 면을 합칩니다(0.10 s). 점의 수가 수십 % 줄어듭니다. |
| Submap scale | 공유하는 frame을 보니 새 submap이 이전 submap보다 2% 큽니다. Sliding window 최적화(0.12 s)가 이음매에서 바닥에 생긴 단차를 없앱니다. |
| 합계 | 마지막 keyframe이 들어오고 약 1.5 s 뒤에 dense map이 1.5 m만큼 늘어납니다. 그동안 pose 추정은 한 번도 지연되지 않았습니다. |

**2부. 논문의 실제 sequence, ScaRF 데이터셋의 R04.** 아래 숫자는 모두 논문의 표에서 가져왔습니다.

![Figure 9. 위에서 내려다본 sequence R04. 왼쪽: DA3 예측을 scale 최적화 없이 pose 자리에 그대로 놓은 결과. 오른쪽: ScaRF-SLAM. 빨간 점은 outlier, 즉 LiDAR ground truth에서 멀리 떨어진 점입니다. 왼쪽 지도는 벽과 바닥을 따라 빨간 영역이 넓게 퍼져 있고(두 겹으로 생긴 표면), 오른쪽에서는 대부분 사라졌습니다. (논문 그림)](fig9.jpg)

| 단계 | Precision (3 cm 기준) | Reconstruction 오차 |
|---|---|---|
| DA3 depth를 ground truth pose에 그대로 배치, 보정 없음 | 67.44% | 3.19 cm |
| Frame scale + 융합은 하고 submap scale은 뺌 | 74.83% | 2.62 cm |
| Frame scale + submap scale은 하고 융합은 뺌 | 83.96% | 1.83 cm |
| Submap scale + 융합은 하고 frame scale은 뺌 | 81.32% | 2.00 cm |
| Mapping 파이프라인 전체 (ground truth pose) | 84.88% | 1.78 cm |
| OV-SLAM pose를 쓴 전체 시스템, 10 m 구간별 평가 | 81.63% | 1.99 cm |

표를 위에서 아래로 읽어 봅시다. Pose가 완벽해도 DA3가 낸 점의 3분의 1은 실제 표면에서 3 cm 넘게 떨어져 있습니다. Figure 9 왼쪽의 빨간 부분이 그것입니다. Scale 보정을 거치면 precision이 67%에서 85%로 오르고(+17.44%p) 오차는 44% 줄어듭니다. 이 sequence에서는 submap scale의 영향이 가장 큽니다. Submap scale을 빼면 precision이 10%p 떨어집니다. 완성된 시스템에서는 pose가 OV-SLAM에서 오는데, tracking 표에서 OV-SLAM의 R04 trajectory 오차는 6.4 cm이고 결과는 거의 나빠지지 않습니다. R04에서 가장 좋은 baseline은 66.64%(Scal3R, offline)와 64.20%(VGGT(D)-SLAM2)입니다.

## 결과

**실험 구성.** 두 가지 질문을 시험합니다. (1) Tracking: GFM 기반 SLAM이 고전적인 SLAM보다 tracking을 잘하는가? Metric은 ground truth에 정렬하고 scale을 맞춘 뒤 계산한 **ATE** (absolute trajectory error)입니다. (2) Mapping: dense map이 얼마나 좋은가? Metric은 다음과 같습니다.

- **Precision**: 복원한 점 가운데 ground truth 점에서 기준 거리(실내 3 cm) 이내에 있는 점의 비율입니다. Precision이 낮으면 허공에 뜬 점이나 두 겹으로 생긴 표면이 많다는 뜻입니다.
- **Recall**: Ground truth 점 가운데 가까이에 복원한 점이 있는 점의 비율입니다. 지도가 얼마나 빠짐없이 채워졌는지를 나타냅니다.
- **Reconstruction 오차**: 복원한 점에서 가장 가까운 ground truth 점까지의 평균 거리입니다.

Mapping은 **구간별**(chunk-wise)로 평가합니다. Trajectory를 ground truth 길이가 일정한 구간(실내 10 m)으로 자르고, 구간마다 Sim(3)로 ground truth에 정렬한 뒤 ICP로 다듬고, metric을 구간에 대해 평균합니다. 이렇게 하면 전체 drift의 영향이 대부분 빠져서 국소적인 지도 품질을 비교할 수 있습니다. 모든 방법에 같은 처리를 합니다. Confidence 하위 25%의 점을 지우고 point cloud를 voxel downsampling합니다(실내 2 cm, 실외 10 cm). Baseline은 **DA3-Long**(DA3가 제공하는 긴 sequence용 스크립트), **MASt3R-SLAM**, **MASt3R-Fusion**(IMU 사용), **VGGT-SLAM2**, **VGGT(D)-SLAM2**(저자들이 VGGT-SLAM 2.0의 모델을 DA3로 바꾼 것), **Scal3R**(offline)입니다. 논문은 오차를 m로 적었지만 여기서는 cm로 옮겼습니다.

**EuRoC에서의 tracking, ATE (cm). 모두 monocular, rectified 영상, 초기화 구간 제외**

| 방법 | MH01 | MH02 | MH03 | MH04 | MH05 |
|---|---|---|---|---|---|
| DA3-Long | 34.81 | 52.70 | 60.23 | 33.33 | 59.18 |
| MASt3R-SLAM | 2.74 | 2.91 | 5.80 | 11.80 | 6.74 |
| VGGT-SLAM2 | 6.14 | 8.00 | 12.84 | 64.47 | 35.60 |
| VGGT(D)-SLAM2 | 9.62 | 7.18 | 6.20 | 34.56 | 22.46 |
| **ORB-SLAM3** | **2.06** | **1.93** | **2.98** | **9.96** | **4.59** |

**ScaRF 데이터셋에서의 tracking, ATE (cm). ∗는 monocular, †는 monocular-inertial**

| 방법 | R01 | R02 | R03 | R04 | R05 |
|---|---|---|---|---|---|
| DA3-Long∗ | 68.64 | 24.35 | 25.56 | 57.35 | 10.65 |
| MASt3R-SLAM∗ | 실패 | 9.54 | 8.55 | 39.95 | 9.09 |
| MASt3R-Fusion† | 12.78 | 24.96 | 11.83 | 15.61 | 14.03 |
| VGGT-SLAM2∗ | 105.73 | 90.97 | 86.94 | 76.67 | 44.23 |
| VGGT(D)-SLAM2∗ | 53.62 | 19.16 | 10.88 | 25.72 | 12.56 |
| ORB-SLAM3∗ | 11.14 | 9.30 | 7.73 | 9.15 | 4.96 |
| ORB-SLAM3† | **8.40** | 7.86 | 7.65 | **5.87** | 11.04 |
| OV-SLAM† | 10.75 | **4.44** | **3.16** | 6.44 | **3.09** |

표의 주석에는 MASt3R-SLAM이 GPU 메모리 부족으로 멈추기 때문에 처음 100 s만 썼다고 적혀 있습니다. 이 제한이 모든 방법에 적용된 것인지 MASt3R-SLAM에만 적용된 것인지는 논문만으로는 분명하지 않습니다.

**ScaRF에서의 mapping, 구간별 precision (%). 구간 10 m, 기준 3 cm**

| 방법 | R01 | R02 | R03 | R04 | R05 |
|---|---|---|---|---|---|
| Scal3R (offline) | 50.32 | 41.10 | 53.84 | 66.64 | 55.50 |
| DA3-Long | 65.64 | 50.32 | 62.52 | 55.46 | 56.58 |
| MASt3R-SLAM | 실패 | 58.80 | 64.01 | 54.25 | 64.61 |
| MASt3R-Fusion | 62.97 | 48.29 | 52.16 | 61.53 | 54.36 |
| VGGT-SLAM2 | 19.85 | 20.19 | 23.81 | 26.16 | 25.78 |
| VGGT(D)-SLAM2 | 60.61 | 44.13 | 61.18 | 64.20 | 52.38 |
| 제안 방법, DA3에 pose를 주지 않음 | 78.64 | 76.41 | 79.47 | 80.50 | 81.94 |
| **제안 방법** | **81.06** | **80.44** | **81.26** | **81.63** | **82.90** |

**구간별 reconstruction 오차 (cm)**

| 방법 | R01 | R02 | R03 | R04 | R05 |
|---|---|---|---|---|---|
| Scal3R (offline) | 5.55 | 8.86 | 5.53 | 3.65 | 6.61 |
| DA3-Long | 3.59 | 5.82 | 3.80 | 4.70 | 4.81 |
| MASt3R-SLAM | 실패 | 4.41 | 3.78 | 5.36 | 3.72 |
| MASt3R-Fusion | 4.37 | 7.23 | 5.82 | 3.82 | 7.81 |
| VGGT-SLAM2 | 17.47 | 19.54 | 16.86 | 15.22 | 15.13 |
| VGGT(D)-SLAM2 | 3.91 | 6.83 | 4.09 | 3.39 | 5.82 |
| 제안 방법, DA3에 pose를 주지 않음 | 2.30 | 2.42 | 2.04 | 2.18 | 2.10 |
| **제안 방법** | **2.16** | **2.09** | **1.98** | **1.99** | **1.98** |

**구간별 recall (%)**

| 방법 | R01 | R02 | R03 | R04 | R05 |
|---|---|---|---|---|---|
| Scal3R (offline) | 36.94 | 34.15 | 44.08 | 51.87 | 49.66 |
| DA3-Long | 51.84 | 38.34 | 51.41 | 46.28 | 51.42 |
| MASt3R-SLAM | 실패 | 46.95 | 48.73 | 38.67 | 48.58 |
| MASt3R-Fusion | 46.77 | 36.96 | 38.23 | 44.52 | 41.79 |
| VGGT-SLAM2 | 21.91 | 18.25 | 18.12 | 28.44 | 27.77 |
| VGGT(D)-SLAM2 | 40.08 | 31.82 | 50.12 | 52.07 | 53.08 |
| 제안 방법, DA3에 pose를 주지 않음 | 53.97 | 50.74 | 54.31 | **56.71** | **57.92** |
| **제안 방법** | **57.72** | **52.04** | **55.38** | 55.84 | 56.24 |

![Figure 5. ScaRF의 다섯 sequence에서 잰 global reconstruction 오차. 지도 전체를 ground truth에 한 번만 정렬하므로 trajectory drift까지 오차에 들어갑니다. 노란 막대(제안 방법)가 모든 sequence에서 가장 낮고, 논문은 그 평균을 2.9 cm라고 적었습니다. 다른 방법은 약 5 cm에서 약 35 cm 사이입니다(그래프에서 읽은 값). 빨간 ×는 MASt3R-SLAM이 R01에서 실패했다는 표시입니다. (논문 그림)](fig5.jpg)

![Figure 6. Sequence R03를 여섯 가지 방법으로 복원해 위에서 본 모습. VGGT-SLAM2(왼쪽 아래)는 눈에 띄게 휘었고 복도(파란 바닥)가 부채꼴로 퍼졌습니다. VGGT(D)-SLAM2(가운데 아래)는 비슷하게 나왔지만 빨간 상자로 표시한 곳에서 geometry가 국소적으로 틀렸습니다. 오른쪽 아래(제안 방법)는 벽이 곧고 한 겹입니다. (논문 그림)](fig6.jpg)

**실외.** 논문은 실외 결과를 막대 그래프로만 보고합니다.

![Figure 7. 실외에서의 구간별 reconstruction 오차. 왼쪽: Oxford Spires 두 sequence, 구간 30 m. 오른쪽: KITTI 00과 05, 구간 200 m. 네 경우 모두 노란 막대(제안 방법)가 가장 낮습니다. ×는 loop closure 뒤의 global 최적화가 실패해서 그 방법을 odometry 모드로 되돌린 실행을 뜻합니다. Depth가 20 m를 넘는 점은 버렸습니다. (논문 그림)](fig7.jpg)

| Sequence (길이, 구간) | 제안 방법 | 가장 좋은 baseline |
|---|---|---|
| Blenheim-Palace-01 (493 m, 30 m) | 11.35 cm | 약 18 cm, DA3-Long (그래프에서 읽은 값) |
| Christ-Church-02 (642 m, 30 m) | 8.63 cm | 약 16 cm, MASt3R-Fusion (그래프에서 읽은 값) |
| KITTI-00 (3,723 m, 200 m) | 약 8.5 cm (그래프에서 읽은 값) | 약 12.5 cm, DA3-Long (그래프에서 읽은 값) |
| KITTI-05 (2,205 m, 200 m) | 약 9 cm (그래프에서 읽은 값) | 약 13 cm, DA3-Long (그래프에서 읽은 값) |

제안 방법의 정확한 값 두 개는 논문의 keyframe ablation 표에서 가져왔습니다. KITTI에서 baseline인 DA3-Long과 VGGT(D)-SLAM2는 batch 크기 30, Scal3R은 60을 쓰는데 ScaRF-SLAM은 6을 그대로 씁니다. MASt3R-SLAM은 메모리 부족으로 실외 실험에서 빠졌고, MASt3R-Fusion은 IMU 데이터가 부족해 KITTI에서 빠졌습니다.

![Figure 8. ScaRF-SLAM의 실외 reconstruction. 왼쪽: 위에서 본 KITTI-00. Loop가 여러 개 있는 3.7 km 주행인데 도로가 두 겹으로 보이지 않고 잘 닫힙니다. 가운데와 오른쪽: Oxford Spires의 Blenheim-Palace-01과 Christ-Church-02. (논문 그림)](fig8.jpg)

**Ablation, 각 부분의 기여.** Ground truth pose, batch 크기 6, global 평가입니다. "DA3"는 DA3 예측을 그대로 모은 것입니다.

| 변형 | Precision % (R01 / R02 / R03 / R04 / R05) | 오차 cm (R01 / R02 / R03 / R04 / R05) |
|---|---|---|
| DA3 | 78.91 / 68.26 / 72.00 / 67.44 / 70.16 | 2.24 / 3.27 / 2.78 / 3.19 / 2.84 |
| Frame scale 없음 | 82.52 / 81.87 / 80.73 / 81.32 / 77.40 | 1.92 / 1.99 / 1.98 / 2.00 / 2.28 |
| Submap scale 없음 | 83.38 / 73.52 / 77.18 / 74.83 / 76.31 | 1.97 / 2.71 / 2.45 / 2.62 / 2.44 |
| 점 융합 없음 | 81.30 / 80.86 / 80.98 / 83.96 / 79.83 | 2.01 / 2.03 / 1.98 / 1.83 / 2.21 |
| **제안 방법** | 81.81 / 81.93 / 81.73 / 84.88 / 80.97 | 1.98 / 1.98 / 1.94 / 1.78 / 2.14 |
| DA3 대비 향상 | +2.90 / +13.67 / +9.73 / +17.44 / +10.81 %p | −11.6% / −39.4% / −30.2% / −44.2% / −24.6% |

**Ablation, 더 큰 batch (6장 대신 11장)**

| 변형 | Precision % (R01 / R02 / R03 / R04 / R05) | 오차 cm (R01 / R02 / R03 / R04 / R05) |
|---|---|---|
| DA3, batch 11 | 83.73 / 77.56 / 80.51 / 79.10 / 76.02 | 1.86 / 2.20 / 1.95 / 2.16 / 2.48 |
| 제안 방법, batch 11 | 85.13 / 82.64 / 84.93 / 85.28 / 81.36 | 1.73 / 1.86 / 1.70 / 1.72 / 2.14 |

**Ablation, adaptive keyframe (Oxford Spires, reconstruction 오차)**

| 설정 | Blenheim-Palace-01 | Christ-Church-02 |
|---|---|---|
| 고정 τ_t = 0.3 m, d_max = 20 m | 14.68 cm | 12.99 cm |
| Adaptive τ_t와 d_max | 11.35 cm | 8.63 cm |

**Frame 6장짜리 submap 하나의 실행 시간 (초)**

| 플랫폼 | DA3 | LightGlue | Frame 최적화 | 융합 | Submap 최적화 |
|---|---|---|---|---|---|
| 노트북 (12 GB GPU) | 0.9275 | 0.3196 | 0.0465 | 0.1014 | 0.1223 |
| Jetson AGX Orin | 4.6413 | 1.4319 | 0.2023 | 0.2571 | 0.4302 |

숫자를 읽는 법은 다음과 같습니다.

- **Tracking은 여전히 고전적인 방법이 이깁니다.** EuRoC에서 monocular ORB-SLAM3가 다섯 sequence 모두에서 오차가 가장 낮습니다. MASt3R-SLAM이 가장 가깝게 따라옵니다(MH01에서 2.74 대 2.06 cm). ScaRF에서는 모든 sequence에서 가장 좋은 결과를 고전적인 시스템이 냈고, OV-SLAM의 오차는 3–11 cm입니다. 전체 흐름에서 벗어나는 경우가 하나 있습니다. R05에서 IMU를 쓴 ORB-SLAM3(11.04 cm)가 MASt3R-SLAM(9.09 cm)보다 나쁩니다.
- **모델이 좋아지면 coupled 시스템도 좋아집니다.** VGGT-SLAM2에서 VGGT를 DA3로 바꾸면 EuRoC의 다섯 sequence 중 네 개와 ScaRF의 모든 sequence에서 오차가 줄어듭니다. 저자들은 완전한 GFM 기반 SLAM이 "여전히 유망한 방향"이라고 말합니다.
- **이 방법이 두드러지는 지표는 precision입니다.** 80.4–82.9%이고 baseline은 어느 것도 66.6%를 넘지 못합니다. 초록은 "10%–20%" 좋다고 적었습니다. 표로 계산하면 sequence별로 가장 좋은 baseline과의 차이는 15.0–21.6%p입니다(우리가 뺀 값).
- **오차는 10 m 구간당 약 2 cm입니다.** Sequence별로 가장 좋은 baseline(3.39–4.41 cm)보다 40–53% 낮습니다(우리의 계산).
- **Recall은 덜 좋아집니다.** 52–58%이고 baseline은 최대 53%입니다. 저자들은 이유를 두 가지 듭니다. Confidence 기준으로 점의 4분의 1을 지웠고, 두 겹으로 생긴 벽도 ground truth를 "덮기는" 하므로 precision이라면 벌을 받을 오차를 recall은 봐줍니다. R04와 R05에서는 pose를 입력하지 않은 변형의 recall이 오히려 조금 높습니다.
- **Pose가 완벽해도 scale 최적화는 실제로 효과가 있습니다.** Ablation에서 precision이 DA3를 그대로 쓴 것보다 2.9–17.4%p 오릅니다. Submap scale을 뺐을 때 가장 많이 떨어집니다(R02에서 81.93 → 73.52). R01은 그림이 덜 깔끔합니다. 일부만 적용한 두 변형이 전체 시스템보다 precision이 조금 높습니다(82.52와 83.38 대 81.81).
- **Batch가 작아도 잘 버팁니다.** 11장에서 6장으로 줄이면 DA3를 그대로 쓴 경우는 precision이 평균 8.03%p 떨어지고 ScaRF-SLAM은 1.60%p 떨어집니다. 6장을 쓴 ScaRF-SLAM(평균 82.3%)이 11장을 쓴 DA3(79.4%)보다 좋습니다(표의 행을 우리가 평균한 값).
- **Adaptive keyframe은 실외에서 중요합니다.** Oxford Spires 두 sequence에서 오차가 23%, 34% 줄어듭니다(우리의 계산).
- **실행 시간.** 노트북에서 submap 하나에 모두 1.52 s가 걸리고 그중 82%가 두 network의 몫입니다. 1.5 s마다 새 frame 5장이므로 논문이 실시간 최대 keyframe 주기로 제시한 3.3 Hz가 나옵니다. Jetson에서는 같은 submap에 6.96 s가 걸립니다. 초당 새 keyframe 약 0.7장에 해당하므로(우리의 계산), 거기서는 mapping이 3 Hz를 한참 따라가지 못합니다.

**로봇 실험.** Insta360을 실은 4족 로봇 ANYmal-D로 한 정성적 실험입니다.

![Figure 10. 앞뒤 fisheye 카메라와 IMU를 단 4족 로봇 ANYmal-D의 두 session(주황과 빨강 trajectory)으로 만든 dense map. 실외에서 실내로 들어가는 구간(오른쪽 위)이 포함되어 있습니다. 작은 사진은 두 fisheye 영상과 로봇입니다. 이 실험에는 수치가 없습니다. (논문 그림)](fig10.jpg)

## 한계

- **지도는 pose보다 좋아질 수 없습니다.** Pose는 고정된 입력입니다. Dense geometry에서 trajectory로 돌아가는 feedback이 없어서 SLAM이 실패하거나 drift가 생기면 그대로 지도에 반영됩니다. 논문은 이것을 장점으로 내세우지만 의존성이기도 합니다.
- **Frame마다 scale 하나는 약한 보정입니다(우리의 해석).** Depth map이 균일하게 큰 것이 아니라 휘었거나 기울었다면 곱하는 값 하나로는 고칠 수 없습니다. 3 cm를 벗어나는 나머지 17–20%의 점은 이런 경우일 가능성이 큽니다.
- **정적인 장면만 다룹니다.** 움직이는 물체에 대한 언급이 없습니다. Keyframe 사이에 움직인 사람이나 차는 그대로 지도에 융합될 것입니다.
- **빠짐없이 채워지지는 않습니다.** Confidence로 걸러 낸 뒤의 recall은 52–58%입니다. Planner가 보기에는 구멍이 많습니다.
- **평가 범위.** 대표 숫자는 저자들 자신의 데이터셋, 즉 사무실 건물 하나의 다섯 sequence에서 나왔습니다. 실외 결과는 KITTI 2개와 Oxford Spires 2개 sequence이고, 20 m를 넘는 점을 지운 뒤 막대 그래프로만 제시했습니다.
- **센서 조건이 같지 않습니다.** Mapping 비교에서 ScaRF-SLAM은 OV-SLAM이 fisheye + IMU로 구한 pose를 쓰는데, baseline은 대부분 monocular pinhole입니다. 그것이 바로 논문의 주장이지만, 그래서 향상분에는 "더 좋은 pose"와 "더 좋은 mapping"이 섞여 있습니다. Ground truth pose를 쓴 ablation이 둘을 분리해 주지만 비교 대상은 DA3를 그대로 쓴 경우뿐입니다.
- **가장 가까운 방법들과는 비교하지 않았습니다.** 고전적인 SLAM과 학습 depth를 결합한다는 점에서 같은 SimpleMapping과 OKVIS2-X는 관련 연구에서 다루기만 하고 평가하지는 않았습니다.
- **Baseline마다 주기와 batch 크기가 다릅니다.** MASt3R-SLAM과 MASt3R-Fusion은 10 Hz, 나머지는 3 Hz로 돌렸습니다. Baseline의 batch 크기는 12 GB에 들어가는 만큼으로 정했습니다.
- **임베디드 장비에서는 실시간이 아닙니다.** Jetson AGX Orin에서 submap 하나에 7 s쯤 걸립니다. 저자들은 LightGlue를 따로 돌리는 대신 SLAM 시스템이 이미 가진 feature track을 재사용하면 나아질 것이라고 적었습니다.
- **적혀 있지 않은 파라미터.** Confidence 기준값, 융합에 쓰는 depth 기준값, window 크기 N, τ_R, τ_d가 논문에 없습니다(코드는 공개되어 있습니다).
- **로봇 실험에 수치가 없습니다.** ANYmal 실험은 그림 한 장입니다.

## 궁금할 만한 질문

**Q. SLAM pose가 metric이고 DA3에 그 pose를 넣어 주는데 왜 scale이 여전히 틀리나요?**
DA3는 batch 전체에 Sim(3) 하나를 적용해 예측을 주어진 pose에 맞춥니다. Batch를 평균적으로는 맞춰 주지만, 그 안의 depth map들이 서로 맞게 해 주지는 않고 한 batch와 다음 batch 사이의 차이에는 아무 영향이 없습니다. 무엇이 남는지는 논문의 ablation이 보여 줍니다. Ground truth pose를 쓰고 pose를 입력해도 DA3를 그대로 쓰면 precision이 67–79%이고, scale 보정을 하면 81–85%로 오릅니다.

**Q. VGGT-SLAM처럼 submap마다 Sim(3) 전체를 최적화하지 않고 왜 scale만 최적화하나요?**
Sim(3)나 SL(4) 정렬은 GFM의 geometry에서 rotation과 translation을 추정합니다. 그런데 논문의 주장은 그 geometry가 그럴 만큼 정확하지 않다는 것입니다. Pose는 이미 있고 그쪽이 더 좋습니다. Pose를 고정하면 남는 것은 스칼라 하나이고, 이 값은 고정된 카메라 위치 덕분에 잘 구속됩니다(4단계의 삼각측량 설명). 대신 scale이 아닌 왜곡은 고치지 못한 채 남습니다(우리의 해석).

**Q. Dense map이 trajectory를 좋게 만들어 주나요?**
아닙니다. 정보는 SLAM에서 지도로, 한 방향으로만 흐릅니다. ScaRF-SLAM의 tracking 정확도는 그 아래에 있는 SLAM 시스템의 정확도 그대로입니다. 논문이 말하는 "더 나은 trajectory 정확도"는 고전적인 SLAM이 GFM 기반 tracking을 이긴다는 주장입니다.

**Q. ScaRF-SLAM은 IMU와 fisheye를 쓰고 baseline은 그렇지 않은데 공정한 비교인가요?**
시스템끼리의 비교로는 공정하고, mapping 알고리즘끼리의 비교로는 공정하지 않습니다. 논문도 어느 쪽 비교를 하는 것인지 숨기지 않습니다. MASt3R-Fusion은 IMU를 쓰는데도 크게 뒤처집니다(precision 48–63%). Mapping 부분에 대한 더 깔끔한 근거는 ground truth pose를 쓴 ablation과 "DA3에 pose를 주지 않음" 행입니다. 이 행도 모든 baseline을 이깁니다.

**Q. Loop가 닫히면 지도는 어떻게 되나요?**
SLAM 시스템이 trajectory를 갱신합니다. 각 submap은 anchor frame을 따라 강체 이동하고, loop의 양 끝에 있는 submap들이 새 LightGlue match로 이어지며, 모든 submap에 대해 submap별 scale을 다시 최적화합니다. Network로 다시 예측하는 것은 없습니다.

**Q. 로봇에서 돌릴 수 있나요?**
12 GB GPU가 달린 노트북에서는 가능합니다. Submap 하나에 1.5 s이므로 초당 keyframe 약 3.3장을 처리할 수 있고, mapping이 비동기로 돌기 때문에 pose 추정이 막히는 일이 없습니다. Jetson AGX Orin에서는 submap 하나에 7 s쯤 걸리므로, keyframe 간격을 더 넓히지 않으면 지도가 로봇을 따라가지 못합니다.

**Q. 직접 돌려 보려면 무엇이 필요한가요?**
코드와 데이터셋이 공개되어 있습니다(github.com/ori-drs/ScaRF-SLAM). Pose가 붙은 frame을 내주는 SLAM 시스템(이 모듈은 trajectory만 있으면 됩니다), calibration된 intrinsics, GFM에 넣을 pinhole rectified 영상, 그리고 저자들이 쓴 급(12 GB)의 GPU가 필요합니다. 구성 요소는 DA3, LightGlue, GTSAM입니다.

## 실전 관점

**주차 스택에서의 위치.** TargetTree-RRT\*나 LA3T\* 같은 planner는 기둥, 벽, 주차된 차가 어디 있는지 알아야 합니다. 이 논문은 지금 쓰고 있는 localization을 건드리지 않고 카메라만으로 그 geometry를 얻는 방법입니다. Mapping 모듈에는 trajectory만 있으면 되므로 LiDAR나 wheel odometry의 도움을 받은 pose를 포함해 어떤 pose 출처든 쓸 수 있습니다. Fisheye를 다루는 방식도 차량과 잘 맞습니다. Tracking은 원본 fisheye로 하고, depth 모델에 넣을 때만 pinhole로 rectify합니다. 여기서 말하는 영상은 합성한 AVM top view가 아니라 원본 surround 카메라 영상이라는 점에 주의해야 합니다.

**실제 차에서 문제가 될 부분.**

- **움직이는 차와 보행자.** 파이프라인 어디에도 동적 물체를 다루는 부분이 없습니다. 지나가는 차는 지도에 번진 자국으로 남고, planner는 그것을 장애물로 취급할 것입니다.
- **구멍.** Recall이 52–58%입니다. Planning에서는 "비어 있음"과 "모름"을 구별해야 하는데, 구멍이 있는 point cloud만으로는 구별할 수 없습니다.
- **주차장의 겉모습.** 반짝이는 바닥, 유리, 흰 벽, 똑같이 생긴 기둥은 depth 예측에도 LightGlue에도 어렵습니다. Match가 적으면 scale 구속이 약해집니다. ScaRF 데이터셋에 texture가 적은 복도는 있지만 주차장은 없습니다.
- **정확도 여유.** 실내에서 10 m 구간당 2 cm면 주차에는 충분합니다. 하지만 실외의 9–11 cm, 그리고 실내에서도 3 cm를 벗어나는 17–20%의 점은 충돌 검사 전에 걸러 내거나 장애물을 부풀려서 처리해야 합니다.
- **연산 자원.** 12 GB 노트북 GPU에서 submap 하나에 1.5 s, Jetson AGX Orin에서 7 s입니다. 주차 속도에서는 이 정도 지연을 받아들일 수도 있겠지만 GPU를 따로 써야 합니다.

**일주일 안에 해 볼 실험.** 코드가 공개되어 있습니다. 전방 fisheye 카메라로 주차장을 한 바퀴 도는 로그를 기록하고, 가장 믿을 만한 localization의 pose를 mapping 모듈에 넣어 dense map을 만듭니다. 같은 주차장의 LiDAR map이 있다면 그것을 기준으로 논문과 같은 10 m 구간별 precision과 오차를 계산합니다. 그다음 주차에 중요한 질문에 답합니다. 지도를 2D occupancy grid로 투영했을 때 기둥과 벽 cell이 얼마나 빠지거나 두 겹으로 생기는가?

**논문 아이디어.** "카메라만 쓴 foundation model 지도로 주차 기동을 계획해도 될 만큼 좋은가?"라는 질문입니다. 같은 주차장에서 ScaRF 방식의 지도와 LiDAR map 위에서 각각 sampling-based 주차 planner로 계획하고, 좁은 칸에서의 성공률과 여유 거리를 비교합니다. 장애물을 얼마나 부풀릴지는 DA3의 confidence로 정합니다. 이 논문이 남겨 둔 두 번째 빈자리는 동적 물체입니다. 융합 단계에서 움직이는 물체 위의 점을 알아보고 버리는 방법이 있다면 주차장에서 바로 쓸모가 있습니다.

## 용어 정리

- **Geometric foundation model (GFM)**: 영상 몇 장에서 dense 3D geometry(depth, 때로는 pose까지)를 예측하는 큰 feed-forward network.
- **Depth Anything 3 (DA3)**: 이 논문이 쓰는 GFM. 카메라 intrinsics와 pose를 추가 입력으로 받을 수 있습니다.
- **Decoupled design**: Tracking과 dense mapping을 서로 다른 모듈이 맡는 설계. 여기서는 고전적인 SLAM과 GFM입니다.
- **Submap**: Keyframe batch 하나로 만든 지도의 국소 조각. 가운데 frame의 SLAM pose에 anchor로 묶입니다.
- **Frame 수준 / submap 수준 scale 최적화**: Pose를 고정한 채 match된 3D 점이 겹치도록 frame마다, 그다음 submap마다 scale 하나를 구하는 최소제곱 문제.
- **Sim(3)**: 강체 변환에 scale 값 하나를 더한 것(자유도 7).
- **Precision / recall (reconstruction)**: 복원한 점 중 ground truth에 가까운 점의 비율 / ground truth 중 복원된 부분의 비율.
- **구간별(chunk-wise) 평가**: 지도를 trajectory 길이가 일정한 조각으로 나눠 정렬하고 채점하는 방식. 국소적인 지도 품질을 전체 drift와 분리해서 봅니다.
