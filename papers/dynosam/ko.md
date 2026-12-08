> **TL;DR** DynoSAM은 Dynamic SLAM을 위한 오픈소스 factor graph 프레임워크입니다. 움직이는 물체 위의 점을 버리지 않고 추적해서, 각 물체의 motion을 카메라 trajectory, 정적 지도와 함께 추정합니다. 물체 pose를 직접 추정하는 새 formulation과, 물체 motion을 더 공정하게 비교하는 오차 지표도 함께 제안합니다. 유일한 오픈소스 경쟁 시스템인 VDO-SLAM과 비교하면 물체 motion 오차가 회전에서 평균 28%, 이동에서 9% 낮습니다. 다만 back-end는 시퀀스 하나에 80–700 s가 걸려 실시간과는 거리가 멉니다.

| 한눈에 보기 | |
|---|---|
| **과제** | 카메라 trajectory, 정적 지도, 그리고 움직이는 모든 강체의 SE(3) motion과 pose를 최적화 한 번으로 함께 추정하기 |
| **입력 → 출력** | 프레임마다 RGB, dense depth(RGB-D 또는 스테레오), instance mask, dense optical flow, 필요하면 IMU → 카메라 pose, 정적 점, 물체별 프레임별 motion, 물체 pose, 물체별 점 구름 |
| **핵심 아이디어** | 물체마다 그 위의 모든 점을 옮기는 world frame 강체 motion H 하나로 움직임을 기술하고, 그 위에 factor를 만듭니다. H 자체를 추정하거나(WCME), H = L(k) · L(k−1)⁻¹로 묶인 물체 pose를 추정합니다(WCPE). 평가는 물체 좌표계 위치와 무관한 Motion Error로 합니다 |
| **실험 환경** | 물체 정답이 있는 KITTI tracking(9개 시퀀스), Outdoor Cluster(4개), OMD S4U(1개). 카메라만 평가하는 TartanAir Shibuya(7개)와 VIODE(6개) |
| **대표 결과** | 물체 Motion Error가 VDO-SLAM보다 평균적으로 회전 28%, 이동 9% 낮습니다. Full-batch back-end는 80–700 s가 걸립니다 |
| **코드** | 공개되어 있습니다. C++, ROS 2, GTSAM 4.2 기반이며 주소는 github.com/ACFR-RPG/DynOSAM입니다 |

## 왜 이 논문인가

차가 주차장 통로를 지나가는데, 앞쪽 주차 칸에서 다른 차가 후진해 나오고 보행자가 통로를 건넙니다. 대부분의 SLAM은 후진하는 차와 보행자를 노이즈로 취급합니다. 정적인 세계에 맞지 않는 점은 outlier (이상치)로 분류해 버립니다. 그러면 ego pose는 깨끗하게 유지되지만, planner에 가장 필요한 정보가 함께 사라집니다. 상대 차가 어디에 있고, 얼마나 빠르고, 어느 쪽으로 돌고 있는지입니다.

Dynamic SLAM은 그 점들을 버리지 않습니다. Ego 차량의 trajectory, 정적 지도, 움직이는 모든 물체의 trajectory를 최적화 한 번으로 함께 추정합니다. DynoSAM은 이 아이디어를 구현한 공개 시스템 가운데 지금까지 가장 완성도가 높습니다. "강체가 움직였다"는 사실을 factor로 어떻게 쓰는지에 대한 깔끔한 설명, Dynamic SLAM의 현재 수준을 보여 주는 benchmark, 그리고 바로 돌려 볼 수 있는 코드를 얻을 수 있습니다.

논문은 용어를 좁은 뜻으로 씁니다. 여기서 "Dynamic SLAM"은 로봇, 지도와 함께 **물체의 motion이나 pose까지 최적화하는** 시스템을 가리킵니다. 자기 pose를 지키려고 움직이는 것을 제거하기만 하는 시스템(ORB-SLAM3, DynaVINS)은 "동적 환경에서의 SLAM"이지 Dynamic SLAM이 아닙니다.

## 먼저 알아둘 것

- **Pose와 motion의 차이.** **Pose**는 어떤 좌표계가 어디에 있는지, 즉 위치와 방향을 나타내며 SE(3) 변환(3×3 회전과 3차원 이동을 담은 4×4 행렬)으로 씁니다. **Motion**은 두 시점 사이에 pose가 어떻게 바뀌었는지를 나타내고, 이것도 SE(3) 변환입니다. 같은 물리적 움직임이라도 어느 기준 좌표계에서 쓰느냐에 따라 숫자가 달라집니다. 이 논문의 대부분은 그 좌표계를 잘 고르는 이야기입니다.
- **곱하는 순서가 중요합니다.** SE(3) 행렬에서는 A · B와 B · A가 다릅니다. 변화를 움직이는 좌표계 자신의 기준으로 썼다면 **오른쪽**에 곱합니다. 즉 새 pose = 이전 pose · 변화입니다. 바깥의 고정 좌표계 기준으로 썼다면 **왼쪽**에 곱합니다. 즉 새 pose = 변화 · 이전 pose입니다. 논문에 나오는 두 종류의 motion이 정확히 이 점에서 갈립니다.
- **Factor graph.** **변수**는 구하려는 미지수(카메라 pose, 3D 점)입니다. **Factor**는 변수 몇 개를 묶는 측정이고, 저마다 0에 가까워야 하는 residual을 가집니다. 그래프를 푼다는 것은 모든 residual을 동시에 작게 만드는 값을 찾는 일, 즉 비선형 최소제곱 문제를 푸는 일입니다. "Smoothing and mapping"(DynoSAM과 GTSAM의 SAM)은 최신 pose 하나가 아니라 trajectory 전체를 최적화한다는 뜻입니다.
- **영상에서 얻는 입력.** **Instance segmentation**은 물체마다 mask를 줍니다("이 픽셀들은 3번 차"). **Optical flow**는 각 픽셀이 다음 영상에서 어디로 옮겨 갔는지 알려 줍니다. **Depth**가 있으면 픽셀이 3D 점이 되고, 그 점이 프레임 사이에 3D로 얼마나 움직였는지를 **scene flow**라고 부릅니다.
- **PnP와 RANSAC.** Perspective-n-Point(PnP)는 "3D 점들의 위치와 그 점들이 내 영상의 어디에 찍혔는지를 안다. 그러면 카메라는 어디에 있는가?"라는 질문에 답합니다. RANSAC은 이 계산을 강인하게 만듭니다. 무작위로 고른 대응점 몇 개로 풀고, 나머지 대응점 중 몇 개가 그 답에 동의하는지 세고, 이를 반복해서 가장 많은 동의를 얻은 답을 고릅니다. 끝까지 동의하지 않는 대응점이 outlier입니다.
- **ATE와 RPE.** Absolute Trajectory Error는 추정한 trajectory 전체가 정답에서 얼마나 벗어났는지(drift)를 잽니다. Relative Pose Error는 이 논문에서 연속한 두 프레임 사이의 상대 변환을 비교하는 지표이므로, 국소적인 정확도를 나타냅니다.

## 문제

기존 시스템이 움직이는 물체를 다루는 방식은 몇 가지로 나뉩니다.

| 접근 | 작동 방식 | 한계 |
|---|---|---|
| 동적 요소 제거 (ORB-SLAM3, DynaVINS) | 움직이는 점을 outlier로 보고 제거 | Ego pose는 강인하지만 물체에 대한 정보가 남지 않습니다 |
| 물체 pose + object-centric 점 (DynaSLAM II) | 물체마다 pose를 두고, 물체 위의 점은 body frame에서 상수로 둡니다. Pose 사이는 constant motion prior로 연결합니다 | 변수는 적지만 강체 운동학이 명시적으로 모델링되지 않습니다. 저자들의 이전 연구에서는 점을 조밀하게 써도 motion 정확도가 낮았습니다 |
| 형상 primitive나 학습된 prior (CubeSLAM, DSP-SLAM, TwistSLAM) | 물체를 직육면체, quadric, 학습된 형상, 또는 관절 구속이 있는 물체로 모델링 | 물체 종류나 제한된 움직임에 묶여 있어, 일반적인 SE(3) motion 추정이 아닙니다 |
| World-centric motion (VDO-SLAM) | 물체와 프레임마다 world frame 기준 motion 하나를 추정 | Motion은 정확하지만 pose를 직접 구하지 않고, 정식으로 출판된 적이 없습니다 |

결국 무엇을 추정할지에 대한 합의가 없습니다. Pose인지 motion인지, 물체 자신의 body frame에서 표현할지("object-centric") world frame에서 표현할지("world-centric")가 시스템마다 다릅니다. 저자들의 이전 연구는 이 선택에 따라 정확도와 수렴 특성이 모두 달라지고, "변수가 더 많이 필요한데도" world-centric 쪽이 낫다는 것을 보였습니다.

비교도 공정하지 않습니다. 이 논문이 비교한 Dynamic SLAM 시스템 가운데 오픈소스는 VDO-SLAM뿐입니다. 게다가 시스템마다 물체의 body frame을 다른 곳에 둡니다. 처음 관측한 점들의 중심에 두는 식입니다. 물체 평가에 흔히 쓰는 RPE는 이런 임의의 선택에 따라 값이 달라집니다.

## 핵심 아이디어

물체의 움직임을 **world frame에서 표현한 강체 motion 하나**, ᵂH(k−1→k)로 기술합니다. 논문은 이것을 observed motion 또는 absolute motion이라고 부릅니다. 가장 중요한 성질은 이 변환 하나가 강체 위의 모든 점을 시각 k−1에서 k로 옮긴다는 점입니다.

```
ᵂm(k) = ᵂH(k−1→k) · ᵂm(k−1)
```

풀어 쓰면, 이전 프레임에서 물체 위의 아무 점에나 H를 적용하면 현재 프레임의 같은 점이 나온다는 뜻입니다. 이 식에는 물체의 "중심"이 어디인지가 전혀 들어 있지 않습니다. 그래서 시스템이 body frame을 어디에 두든 상관이 없습니다.

![Figure 2. 강체가 timestep 1(왼쪽)에서 timestep 2(오른쪽)로 움직입니다. 물체에 body frame 두 개, {A}(초록)와 {B}(파랑)가 붙어 있고, 각 frame의 local motion(초록, 파랑 화살표)은 서로 다릅니다. 빨간 화살표는 고정된 frame {O}에서 본 observed motion으로, 물체의 모든 점에 똑같이 적용되는 변환 하나입니다. 오른쪽 아래는 A의 local motion을 B의 pose에 적용했을 때 잘못된 pose B̂₂가 나오는 것을 보여 줍니다. (논문 그림)](fig4.jpg)

Figure 2 한 장에 논문의 주장이 모두 담겨 있습니다. 초록 화살표(A에서 본 frame A의 움직임)와 파란 화살표(B에서 본 frame B의 움직임)는 서로 다른 변환입니다. A와 B가 같은 물체에 고정되어 있는데도 그렇습니다. A의 local motion을 B에 적용하면 점선으로 그린 pose B̂₂가 나오는데, 이는 B가 실제로 간 곳이 아닙니다. 빨간 화살표에는 이런 문제가 없습니다.

**비유.** 아이 둘이 회전목마를 탑니다. 한 명은 가장자리에, 한 명은 가운데 가까이에 있습니다. 각자에게 어떻게 움직였는지 물으면 대답이 다릅니다. 바깥쪽 아이는 몇 미터를 이동했고, 안쪽 아이는 거의 제자리였습니다. 밖에 서 있는 부모 눈에는 한 가지만 보입니다. 원판 전체가 4분의 1바퀴 돌았습니다. 이 설명은 두 아이에게도, 원판의 볼트 하나하나에도 그대로 들어맞습니다. 아이들의 대답이 local motion이고, 부모의 설명이 observed motion입니다.

논문은 이 기반 위에 back-end 두 가지와 지표 하나를 만듭니다.

| | 변수로 두는 것 | 나머지를 얻는 방법 |
|---|---|---|
| **WCME** (World-Centric Motion Estimator, VDO-SLAM에서 온 방식) | 모든 물체, 모든 프레임의 motion H | Pose: 첫 pose에서 motion을 차례로 곱해 구합니다. 첫 pose는 아무 데나 둘 수 있습니다(예: 처음 관측한 점들의 중심) |
| **WCPE** (World-Centric Pose Estimator, 이 논문에서 새로 제안) | 모든 물체, 모든 프레임의 물체 pose L | Motion: H = L(k) · L(k−1)⁻¹ |

두 방식 모두 동적 점을 **world** frame에 두고, 프레임마다 새 변수를 만듭니다. DynaSLAM II 계열의 pose 추정 방식과 다른 부분이 바로 여기이고, 덕분에 강체 모델이 명시적으로 유지됩니다.

| | 기존 (object-centric pose) | 이 논문 (world-centric) |
|---|---|---|
| 물체 위의 점 | 점마다 body frame의 상수 하나 | 점마다 **프레임마다** world frame의 변수 하나 |
| 프레임 사이의 연결 | Pose 사이의 motion prior | 강체 식 자체. 추적한 점마다 factor 하나 |
| Body frame 위치의 영향 | 받습니다 | 받지 않습니다 |
| 그래프 크기 | 작습니다 | 크고 촘촘합니다 |

지표는 **Motion Error**(ME)입니다. 추정한 world frame motion을 **정답** 물체 좌표계로 옮겨 표현한 뒤, 거기서 정답 motion과 비교합니다. 그러면 시스템이 자기 물체 좌표계를 어디에 두었든 모두 같은 좌표계에서 평가받습니다. 물체 RPE에는 이런 성질이 없고, world frame에서 오차를 바로 재면 물체가 원점에서 멀수록 오차가 커집니다.

## 작동 방식

```flow
1. 영상 네 장 전처리 | RGB와 dense depth(RGB-D 또는 스테레오), YOLOv8 instance mask, RAFT dense optical flow.
2. 특징점 추적 | 정적: sparse keypoint 800개 이상. 동적: 움직이는 물체마다 mask 안에서 약 800개.
3. 프레임 간 motion 추정 | PnP + RANSAC으로 정적 점에서 카메라 pose를, 물체의 점에서 그 물체의 motion을 구합니다.
4. 물체별 정제 | Optical flow와 함께 정제한 뒤 3D motion만 다시 정제합니다. 물체마다 스레드 하나를 씁니다.
5. Factor graph 구성 | 카메라 pose, 정적 점, 프레임마다의 동적 점, 물체 motion(WCME) 또는 pose(WCPE).
6. 최적화와 출력 | GTSAM 4.2의 Levenberg–Marquardt, full batch 또는 sliding window. 그 뒤 pose, motion, 지도로 변환합니다.
```

![Figure 5. 시스템 구성도에서 front-end와 back-end 부분만 잘랐습니다. 왼쪽: 입력 네 가지. 가운데: 정적 추적(초록)과 동적 추적(파랑)의 결과가 motion 추정으로 들어가고, PnP + RANSAC 뒤에 정제 단계가 두 번 이어집니다. 오른쪽: back-end가 선택한 formulation의 factor graph를 만들어 최적화합니다. (논문 그림)](fig5.jpg)

1–4단계가 **front-end**입니다. 프레임마다 돌면서 측정값과 초기 추정을 만듭니다. 5–6단계가 **back-end**입니다. 이 결과를 모두 받아 전체적으로 일관되게 맞춥니다. 논문의 기여는 주로 back-end에 있고, 물체 label이 붙은 3D 점 track을 주기만 하면 어떤 front-end와도 함께 쓸 수 있습니다.

아래에서 쓰는 표기는 따로 말하지 않으면 모두 world frame 기준입니다. `X(k)`는 프레임 k의 카메라 pose, `L(k)`는 물체의 pose, `H(k−1→k)`는 물체의 motion, `m(k)`는 프레임 k에서의 3D 점(정적 점에는 k가 없습니다), `z`는 측정값입니다.

### 1단계: 영상 네 장 전처리

**입력**은 RGB 프레임과 depth이고, **출력**은 시점마다 서로 정렬된 영상 네 장입니다.

- **RGB.** 왜곡을 보정하고 depth 영상과 정렬합니다.
- **Dense depth.** RGB-D 카메라나 스테레오에서 얻습니다.
- **Instance segmentation.** 배경 픽셀은 0, 물체 픽셀은 1 … n으로 표시합니다. 논문은 YOLOv8을 씁니다.
- **Dense optical flow.** 픽셀마다 2D 벡터 하나입니다. 논문은 RAFT를 씁니다.

Flow와 mask는 파이프라인 안에서 online으로 계산합니다. 논문에 따르면 depth와 flow는 dense하기만 하면 고전적인 방법으로 얻든 학습 기반 방법으로 얻든 상관없습니다.

Depth가 있으면 추적한 픽셀 하나하나가 카메라 좌표계의 3D 측정값이 됩니다.

```
z3D = π⁻¹(z2D, d)
```

z2D는 픽셀, d는 그 픽셀의 depth, π⁻¹은 카메라 모델(pinhole)의 역투영입니다. 픽셀을 지나는 광선을 쏘아 거리 d에서 멈추는 것입니다. 이 방법 전체가 3D 점 위에서 동작하고 매 프레임 depth가 필요한 이유가 여기에 있습니다.

### 2단계: 특징점 추적

**입력**은 영상 네 장이고, **출력**은 프레임마다의 정적 점 집합과 동적 점 집합입니다. 각 점은 2D 픽셀, 3D 점, 그리고 프레임이 바뀌어도 유지되는 track id를 가집니다.

**정적 추적.** Sparse keypoint(실내는 Shi-Tomasi corner, 실외는 ORB)를 Lucas-Kanade tracker로 추적한 뒤 기하학적으로 검증합니다. Adaptive non-maximal suppression(ANMS)으로 약한 keypoint를 걸러 내고 나머지를 영상 전체에 고르게 퍼뜨리면서 800개 이상을 유지합니다. Inlier track 수가 이보다 적어지면 keypoint를 새로 검출합니다.

**동적 추적.** 세 가지 일이 일어납니다.

- Segmentation network는 같은 물체에 시간이 지나도 같은 label을 준다는 보장이 없습니다. 그래서 mask를 먼저 추적해(multi-object tracker인 ByteTrack 사용) 물체마다 일관된 id j를 다시 붙입니다.
- Mask가 알려 주는 것은 "이것은 차"이지 "이 차가 움직인다"가 아닙니다. Scene flow 검사(VDO-SLAM 계열 연구에서 온 방법)로 움직이는 물체와 서 있는 물체를 가르고, 움직이는 물체만 추적합니다. 판정 기준값은 이 논문에 나와 있지 않습니다.
- 움직이는 물체의 mask 안에서 keypoint를 균일하게 뽑고 dense optical flow로 따라갑니다. 가능한 한 물체당 약 800개를 유지합니다. Motion을 안정적으로 추정하려면 보이는 부분 전체를 고르게 덮어야 하기 때문입니다. 이전 프레임에서 inlier였던 점만 이어서 추적합니다.

**왜 추적 방식이 둘로 나뉠까요?** 정적인 배경은 넓고 texture가 많아서 좋은 corner 몇백 개면 충분합니다. 물체는 영상의 작은 영역만 차지하고 texture가 적을 수 있으므로, 그 위에 점을 많이 잡고 dense flow로 대응점을 찾습니다.

모든 특징점은 처음에 inlier로 표시됩니다. 그중 일부는 다음 두 단계에서 outlier로 바뀝니다.

### 3단계: 프레임 간 motion 추정

**입력**은 프레임 k−1의 추적 점(3D)과 프레임 k의 추적 점(픽셀)이고, **출력**은 카메라 pose X(k)의 초기값과 움직이는 물체마다의 motion H(k−1→k) 초기값입니다.

**카메라 pose.** 정적 3D 점이 추적된 픽셀 위치에 떨어지게 하는 pose를 찾습니다.

```
r = z2D(k) − π( X(k)⁻¹ · m )
```

m은 world에 있는 정적 점, X(k)⁻¹ · m은 그 점을 카메라에서 본 것, π는 픽셀로의 투영, z2D(k)는 tracker가 찾은 픽셀 위치입니다. Residual r은 픽셀 단위의 재투영 오차입니다. RANSAC 안에서 P3P solver(OpenGV 구현)를 돌려 X(k)를 구하고 나쁜 track을 걸러 냅니다.

**물체 motion.** 움직이는 물체 위의 점은 두 프레임 사이에 점 자체가 이동했습니다. 이 점이 찍힐 픽셀을 예측하면 다음과 같습니다.

```
r = z2D(k) − π( X(k)⁻¹ · H(k−1→k) · m(k−1) )
  = z2D(k) − π( G · m(k−1) ),     G = X(k)⁻¹ · H(k−1→k)
```

첫 줄은 오른쪽에서 왼쪽으로 읽습니다. k−1의 점을 물체와 함께 옮기고(H), 프레임 k의 카메라 좌표계로 가져온 다음(X(k)⁻¹), 투영합니다. 둘째 줄이 요령입니다. 곱 G는 미지의 SE(3) 변환 하나이므로 식의 모양이 카메라 식과 같아집니다. 그래서 같은 PnP + RANSAC 코드를 물체 하나의 점에 적용해 G를 구하고, 이미 알고 있는 카메라 pose를 써서 motion을 꺼냅니다.

```
H(k−1→k) = X(k) · G
```

PnP solver의 눈에는, 위치를 아는 카메라가 본 움직이는 물체가 "가상의 카메라"가 본 정지한 물체와 똑같이 보입니다. 가상 카메라를 구한 뒤 실제 카메라의 pose를 걷어 내는 것입니다. 여기서도 RANSAC이 물체의 motion에 맞지 않는 track, 예를 들어 배경으로 미끄러져 넘어간 점을 outlier로 표시합니다.

### 4단계: 물체별 정제

PnP 결과는 최소 개수의 점으로 푼 추정입니다. 그 뒤에 정제를 두 번 하고, 그때마다 inlier 집합을 갱신합니다. 물체들이 서로 독립적으로 움직인다고 가정하므로 물체마다 별도 스레드에서 돌립니다.

**4a. Joint optical-flow 정제** (VDO-SLAM에서 가져온 단계). 프레임 k의 대응점은 optical flow에서 나왔고, flow에는 오차가 있습니다. 그래서 flow도 변수로 둡니다.

```
r_flow  = z2D(k−1) + f − π( θ · m(k−1) )
최소화   Σ_i ρ(‖r_flow‖²)  +  Σ_i ‖f − f_측정‖²
```

f는 점 i의 flow 벡터이므로 z2D(k−1) + f는 "프레임 k에서 그 점의 위치"입니다. θ는 정제하려는 변환으로, 정적 점에서는 X(k)⁻¹, 물체의 점에서는 G입니다. ρ는 robust cost입니다. 둘째 합은 각 flow 벡터를 측정값 근처에 묶어 두는 prior입니다. 풀어 말하면, 모든 대응점이 강체 변환 하나에 맞도록 각 대응점을 조금씩 옮기는 것은 허용하되, flow network가 준 값에서 멀리 벗어나지는 못하게 합니다. 재투영 오차가 큰 점은 제거합니다.

**4b. Motion만 다시 정제** (이 논문에서 추가한 단계). 3단계와 4a는 픽셀 오차를 줄입니다. 이 단계는 3D 강체 식을 직접 씁니다. 물체 하나와 두 프레임에 대해 작은 factor graph를 만듭니다.

![Figure 6. 프레임 k−1과 k 사이에서 물체 하나의 motion만 정제하는 그래프. 회색은 두 카메라 pose이고 각각 강한 prior(검은 사각형)로 고정됩니다. 주황은 k−1(왼쪽)과 k(오른쪽)에서의 물체 점이며, n개의 track 중 두 개만 그렸습니다. 초록은 정제하려는 motion H 하나입니다. 보라 사각형은 추적한 점마다 하나씩 생기는 3D motion factor이고 모두 같은 H에 연결됩니다. (논문 그림)](fig8.jpg)

Figure 6에서 한 줄을 따라가 보십시오. k−1의 점, 보라 factor, k의 점 순서입니다. 모든 줄이 가운데의 같은 초록 H에 연결됩니다. "모든 점이 motion 하나를 공유한다"는 말을 그래프로 그린 것입니다. Cost는 세 부분으로 이루어집니다.

```
최소화    ‖X(k−1)의 prior‖² + ‖X(k)의 prior‖²              (카메라 pose는 거의 고정)
        + Σ_점 ‖ z2D − π( X⁻¹ · m ) ‖²                     (각 점이 자기 픽셀과 맞아야 함)
        + Σ_점 ‖ m(k) − H · m(k−1) ‖²                      (각 점 쌍이 H 하나와 맞아야 함)
```

카메라 prior에 σ = 0.0001을 쓰므로 사실상 카메라는 움직이지 않고 H와 물체의 점만 조정됩니다. Solver는 Levenberg–Marquardt입니다. 저자들은 이 3D 단계가 "추정 정확도를 크게 높이고" 2D 단계에서 놓친 outlier까지 찾아낸다고 보고합니다. 다만 이 단계의 효과를 보여 주는 ablation 표는 없습니다. (논문의 식은 흰색 factor에 2D 재투영 residual을 쓰는데, 그림에는 φ3D,R로 적혀 있습니다. 여기서는 식을 따랐습니다.)

**뒤에 back-end가 있는데 왜 정제를 할까요?** 설계에 대한 우리의 해석으로는 이유가 두 가지입니다. 비선형 back-end에는 좋은 초기값이 필요합니다. 그리고 outlier는 변수가 수만 개인 그래프 안에서보다 물체별, 프레임별로 제거하는 편이 훨씬 쌉니다.

### 5단계: Factor graph 구성

**입력**은 front-end가 프레임마다 넘겨주는 카메라 pose, 물체 motion, 그리고 모든 inlier 측정값입니다. **출력**은 비선형 최소제곱 문제 하나입니다.

모든 factor에는 residual r과 covariance Σ가 있습니다. 노이즈가 Gaussian이라고 가정하면 가장 그럴듯한 상태는 모든 factor의 ‖r‖²_Σ 합을 최소로 만드는 상태입니다. ‖r‖²_Σ = rᵀ Σ⁻¹ r은 "예상되는 노이즈 크기를 단위로 잰 제곱 오차"라는 뜻입니다. 같은 0.1 m residual이라도 σ = 0.05 m일 때는 σ = 0.1 m일 때보다 네 배 크게 계산됩니다.

![Figure 3. 세 프레임에 걸친 WCME factor graph. 회색: 카메라 pose X. 파랑: 정적 점. 주황: 움직이는 물체 위의 점 하나이며, 프레임마다 변수가 따로 있습니다. 초록: 물체 motion H. 분홍 factor는 연속한 두 시점의 점 위치를 그 사이의 motion에 묶습니다. 맨 위의 파란 factor는 연속한 motion을 매끄럽게 만듭니다. (논문 그림)](fig2.jpg)

Figure 3은 아래에서 위로 읽습니다. 파란 정적 점은 여러 카메라에서 보는 변수 하나이고, 여느 SLAM과 같습니다. 주황색 동적 점은 프레임마다 한 번씩, 세 번 나옵니다. 프레임마다 world의 다른 곳에 있기 때문입니다. 이웃한 주황 점 사이의 분홍 factor가 물체 motion이 들어오는 자리입니다.

**WCME의 변수**는 모든 카메라 pose X(k), 모든 물체 motion H(k−1→k), 모든 정적 점, 그리고 프레임마다의 모든 동적 점입니다. 이 변수들을 네 종류의 factor가 연결합니다.

**(1) 점 측정 factor.** 정적 점과 동적 점에 똑같이 씁니다.

```
r_point = z3D(k) − X(k)⁻¹ · m(k)
```

z3D(k)는 카메라 좌표계에서 측정한 3D 점이고 X(k)⁻¹ · m(k)는 world의 점을 카메라 좌표계로 가져온 것입니다. 지도의 점을 카메라에서 보면 depth 카메라가 측정한 그 자리에 있어야 한다는 뜻입니다. 정적 점은 처음 관측될 때 m = X(k) · z3D(k)로 초기화합니다. 동적 점은 매 프레임 이 방식으로 초기화합니다.

**(2) Odometry (주행 거리 추정) factor.** 연속한 카메라 pose 사이에 둡니다.

```
r_odom = log( T(k−1→k)⁻¹ · X(k−1)⁻¹ · X(k) )
```

X(k−1)⁻¹ · X(k)는 현재 추정값에서 계산한 카메라의 상대 이동이고, T는 front-end(또는 IMU preintegration)가 측정한 상대 이동입니다. 둘의 "차이"는 identity여야 하는 변환입니다. log는 이 변환을 숫자 여섯 개(회전 셋, 이동 셋)로 바꾸며, identity에서는 모두 0입니다.

**(3) 물체 motion factor.** 추적한 점마다, 프레임 쌍마다 하나씩 생깁니다. 변수 세 개(점 둘과 motion 하나)를 묶으므로 논문은 ternary factor라고 부릅니다.

```
r_motion = m(k) − H(k−1→k) · m(k−1)
```

핵심 식을 residual로 바꾼 것입니다. 아래 예시의 숫자로 보면, H가 문손잡이를 (11, 6)에서 (9, 6)으로 옮긴다고 예측하는데 k 시점의 점 변수가 (9.05, 5.98)에 있다면 residual은 (0.05, −0.02) m입니다. 차 위에서 추적한 점이 800개라면 이런 factor 800개가 H의 숫자 여섯 개를 함께 결정합니다.

**(4) 물체 smoothing factor.** 같은 물체의 연속한 motion 사이에 둡니다.

```
r_smooth = log( H(k−2→k−1)⁻¹ · H(k−1→k) )
```

k−1에서 k로의 motion이 k−2에서 k−1로의 motion과 같아야 한다는 뜻입니다. Constant motion prior이고, 추정한 motion이 프레임 사이에 튀는 것을 막습니다. 차가 지난 프레임에 0.5 m, 이번 프레임에 0.3 m 나아갔다면 이 factor는 residual 0.2 m를 보고하고 두 motion을 서로 가깝게 당깁니다. Motion factor 800개는 반대쪽으로 당깁니다. (이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다.)

World frame에서 constant motion prior를 써도 될까요? Appendix B는 물체의 motion이 자기 body frame에서 일정하면 world frame motion도 일정하다는 것을 보입니다. 그래서 이 factor는 모순이 없습니다. 같은 부록이 문제점도 보여 줍니다. Body frame의 motion이 작은 변환 Δ만큼 **변하면**, world frame에서 보이는 변화는 L · Δ · L⁻¹입니다(L은 물체의 pose). 물체가 world 원점에서 멀수록 이 값이 크게 보입니다. 그래서 저자들은 규모가 작은 실험에서 smoothing factor의 covariance를 "충분히 큰 값"으로 두었다고 말합니다. 어느 factor든 covariance의 실제 값은 논문에 나와 있지 않습니다.

**WCME의 전체 cost**는 이들을 모두 더한 것입니다.

```
최소화    ‖X(0)의 prior‖²  +  Σ ‖r_odom‖²
        + Σ_정적 점  ρ(‖r_point‖²)
        + Σ_동적 점  ρ(‖r_point‖²)
        + Σ_물체 Σ_점 ρ(‖r_motion‖²)
        + Σ_물체 ‖r_smooth‖²
```

ρ는 Huber 함수입니다. Residual이 작을 때는 제곱으로, 클 때는 선형으로 커지므로 front-end에서 걸러지지 않은 나쁜 track이 결과를 좌우하지 못합니다. 첫 카메라 pose의 prior는 world frame을 고정합니다.

**WCPE: 같은 그래프를 pose로 쓴 것.**

![Figure 4. 같은 세 프레임에 대한 WCPE factor graph. Figure 3과 달라진 곳은 맨 위뿐입니다. 초록 motion 자리에 노란 물체 pose L이 프레임마다 하나씩 들어갑니다. 분홍 factor는 이제 pose 둘과 점 둘에 연결되고, 파란 smoothing factor는 pose 셋에 연결됩니다. (논문 그림)](fig7.jpg)

Figure 4를 Figure 3과 비교하면 맨 윗줄만 바뀌었습니다. WCPE는 물체 pose L(k)를 변수로 두고, factor (3)과 (4)에 H = L(k) · L(k−1)⁻¹를 대입합니다.

```
r_motion,LL = m(k) − L(k) · L(k−1)⁻¹ · m(k−1)
r_smooth,LL = log( ( L(k−1) · L(k−2)⁻¹ )⁻¹ · ( L(k) · L(k−1)⁻¹ ) )
```

첫째는 같은 motion residual이고 이제 변수 네 개를 묶습니다(quaternary). 둘째는 같은 constant motion prior이고 연속한 pose 세 개를 묶습니다. 점은 여전히 world frame에 있고, 이 점이 DynaSLAM II와 다릅니다. Absolute motion은 body frame 위치와 무관하므로 L을 물체의 어디에 초기화해도 됩니다. DynoSAM은 매 시점 그 프레임에서 보이는 점들의 중심으로 초기화하는데, 이것이 WCPE의 약점으로 드러납니다(결과 참고).

**이 설계의 비용.** 동적 점마다 프레임마다 새 변수가 생깁니다. 논문에 나온 계산은 아니고 우리가 해 본 계산입니다. 점 800개를 100프레임 동안 추적한 물체 하나는 점 변수가 최대 80,000개이고, object-centric formulation이라면 800개입니다. 그래프는 정적 SLAM보다 훨씬 크고 촘촘하며, ternary와 quaternary factor가 들어 있습니다.

### 6단계: 최적화와 출력

모든 문제는 GTSAM 4.2의 Levenberg–Marquardt로 풉니다. 모드는 두 가지입니다.

- **Full batch.** 시퀀스의 모든 프레임을 한 번에 최적화합니다. 따로 언급하지 않은 결과는 모두 이 모드입니다.
- **Sliding window.** w프레임마다 더 작은 batch 문제를 풀고, 겹치는 변수는 이전 window의 추정값으로 초기화합니다. 논문은 window 크기 20을 씁니다.

Formulation이 무엇을 추정하든, 마지막에 공통 출력인 카메라 pose, 물체 motion, 물체 pose, 지도로 변환합니다. WCME에서는 pose가 변수가 아니므로 첫 pose에서 motion을 차례로 곱해 복원합니다.

```
L(k) = H(k−1→k) · … · H(s→s+1) · L(s)
```

s는 그 물체가 처음 관측된 프레임입니다. 첫 pose L(s)는 trajectory의 기준점일 뿐이어서 어디에 두어도 됩니다. 기본값은 처음 관측한 점들의 중심이고 방향은 identity입니다. 평가에서는 추정 trajectory와 정답 trajectory가 같은 좌표계에서 시작하도록 L(s)를 정답에서 가져옵니다. WCPE에서는 pose로부터 H = L(k) · L(k−1)⁻¹로 motion을 계산합니다.

VIODE 실험에서는 표준적인 preintegration factor로 IMU를 back-end에 추가합니다. Loop closure (루프 폐합)는 없습니다. 실행 시간을 잰 컴퓨터 사양은 논문에 나와 있지 않습니다.

## 예시로 따라가기

**1부. 좌표계가 왜 중요한가.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 2D로 생각합니다. 차의 중심이 world 좌표 (10, 5) m에 있고, 두 프레임 사이에 제자리에서 왼쪽으로 90° 돕니다. 시스템 A는 body frame을 차의 중심에 두고, 시스템 B는 중심에서 2 m 앞인 앞 범퍼에 둡니다.

| 기술 방식 | 회전 | 이동 |
|---|---|---|
| Local motion, 시스템 A (중심) | 90° | 0 m |
| Local motion, 시스템 B (범퍼) | 90° | 2.83 m, (12, 5)에서 (10, 7)로 |
| Observed motion ᵂH, 어느 시스템이든 | 90° | (15, −5) m |

두 시스템 모두 맞게 추정했는데 하나는 "0 m", 다른 하나는 "2.83 m"라고 보고합니다. RPE의 문제가 바로 이것입니다. 반면 observed motion은 둘에서 똑같습니다. 세 점에 H·p = R·p + t를 적용해 확인해 보겠습니다. R은 90° 회전이고 t = (15, −5)입니다.

| 차 위의 점 | 이전 | H를 적용한 뒤 |
|---|---|---|
| 중심 | (10, 5) | (−5, 10) + t = (10, 5) |
| 앞 범퍼 | (12, 5) | (−5, 12) + t = (10, 7) |
| 문손잡이 | (11, 6) | (−6, 11) + t = (9, 6) |

변환 하나가 세 점을 모두 올바르게 옮깁니다. 추적한 점마다 motion factor가 하나씩 생기므로, 차 위의 점 800개가 같은 H 하나를 함께 결정합니다.

ᵂH의 이동 성분을 눈여겨보십시오. 차의 중심은 전혀 움직이지 않았는데 (15, −5) m입니다. World frame에서는 물체가 원점에서 얼마나 떨어져 있느냐에 따라 H의 숫자가 달라집니다. ME가 오차를 재기 전에 H를 정답 물체 좌표계로 옮기는 이유가 여기에 있습니다.

**2부. 같은 차를 세 가지 방식으로 채점하기.** 여기도 지어낸 숫자입니다. 어떤 시스템이 차 중심을 축으로 90°가 아니라 91° 돌았다고 추정했다고 합시다. 실제로 틀린 것은 회전 1°뿐입니다.

| 오차를 재는 곳 | 회전 오차 | 이동 오차 |
|---|---|---|
| World frame, 차가 (10, 5)에 있을 때(원점에서 11.2 m) | 1° | 0.20 m |
| World frame, 같은 차가 (100, 50)에 있을 때(원점에서 112 m) | 1° | 1.95 m |
| 정답 물체 좌표계 (ME) | 1° | 0 m |

World frame의 이동 오차는 원점까지의 거리에 2 · sin(0.5°)를 곱한 값입니다. 1°의 실수가 원점까지의 팔 길이 전체를 휘두르기 때문입니다. 같은 추정인데 차가 열 배 멀리 있다는 이유만으로 열 배 나빠 보입니다. ME는 추정한 motion을 먼저 정답 물체 좌표계로 옮겨서(식은 결과 절에 있습니다) 이 팔 길이를 없애고, 실제로 틀린 만큼만 보고합니다.

**3부. 논문에 나온 실제 물체, KITTI 00의 자전거 탄 사람.** 자전거 탄 사람("object 2")은 강체가 아닙니다. 다리가 움직입니다. 논문은 이 물체를 파이프라인 처음부터 끝까지 따라갑니다.

| 단계 | 하는 일 | 논문이 보여 주는 것 |
|---|---|---|
| Front-end | Mask 안의 점들을 추적합니다. PnP와 두 번의 정제로 프레임마다 H 하나를 얻습니다 | ME에 노이즈가 많습니다. 회전 오차가 ±5°를 넘게 튀고, 이동 오차는 최대 약 0.3 m입니다(Figure 8a에서 읽은 값) |
| Back-end (WCME) | 모든 프레임의 motion factor와 smoothing factor를 함께 최적화합니다 | 오차가 대략 ±2°, ±0.1 m 안으로 줄어듭니다(Figure 8b) |
| Pose 복원 | 첫 pose에서 motion을 차례로 곱합니다 | 정답을 따라가는 매끄러운 trajectory가 나옵니다(Figure 8c) |
| 예측 | Pose와 속도를 Trajectron++에 넣습니다 | 결과 절의 Figure 12 |

![Figure 8의 (a), (b) 패널. KITTI 00 자전거 탄 사람의 프레임별 Motion Error. 윗줄은 회전 오차, 아랫줄은 이동 오차입니다. 왼쪽은 최적화 전 front-end 추정값으로, 크게 튀는 곳이 많습니다. 오른쪽은 back-end 최적화 뒤로, 오차가 훨씬 작고 매끄럽습니다. (논문 그림)](fig6.jpg)

Figure 8에서 왼쪽 열과 오른쪽 열을 같은 세로축 눈금으로 비교해 보십시오. 왼쪽에서 튀는 곳은 front-end의 motion이 어긋난 프레임들입니다. 오른쪽에서는 smoothing factor와 더 긴 점 track 덕분에 이런 곳이 사라졌습니다. (논문 캡션에는 이동 오차가 윗줄이라고 적혀 있지만 축을 보면 윗줄이 회전 오차입니다.)

저자들은 물체가 완벽한 강체일 필요는 없다는 가설을 세웁니다. 지배적인 motion이 하나 있고 점을 충분히 추적할 수 있으면 전체 trajectory를 복원할 수 있다는 것입니다.

## 결과

**실험 구성.** 물체 정답이 있는 데이터셋은 세 가지입니다. KITTI tracking(주행 시퀀스 9개), Outdoor Cluster(시뮬레이션 주행 시퀀스 4개), 그리고 OMD의 "swinging 4 unconstrained"(S4U: 큐브 네 개가 자유롭게 흔들리고 카메라는 손에 들고 촬영, 정답은 Vicon으로 측정)입니다. 카메라 정답만 있는 데이터셋이 두 가지 더 있습니다. TartanAir Shibuya(걸어 다니는 사람 30명 이상)와 VIODE(도심과 주차장을 나는 UAV, 시야가 완전히 가려지는 구간과 어두운 장면 포함)입니다.

![Figure 7의 (a)–(c) 패널. 물체 정답이 있는 세 데이터셋. (a) KITTI tracking: 실제 주행. (b) OMD: 번호가 적힌 큐브 네 개가 방 안에서 흔들립니다. (c) Outdoor Cluster: 시뮬레이션 주행. (논문 그림)](fig9.jpg)

![Figure 7의 (d)–(e) 패널. 카메라만 평가하는 두 데이터셋. (d) TartanAir Shibuya: 걸어 다니는 사람이 많습니다. (e) VIODE: 트럭이 영상을 거의 다 가려서 정적 특징점이 거의 남지 않습니다. (논문 그림)](fig11.jpg)

Figure 7의 (e) 패널은 한 번 더 볼 만합니다. "움직이는 물체가 시야를 완전히 가린다"는 것이 바로 이런 장면이고, 아래 VIODE 숫자가 왜 그런지 설명해 줍니다.

물체 쪽 baseline은 VDO-SLAM(저자들이 같은 전처리 데이터로 직접 실행), MVO(MVO 저자들이 제공한 두 시퀀스 결과), ClusterSLAM과 DynaSLAM II(각 논문에 실린 숫자)입니다. 카메라 쪽에는 AirDOS, ORB-SLAM3, DynaVINS가 추가됩니다.

**오차 계산 방법.** 프레임마다 오차 변환 E(k)를 구하고, 이동 성분(길이, m)과 회전 성분(각도, °)을 따로 시퀀스 전체에 대해 RMSE로 보고합니다.

```
ATE(k) = M_gt(k)⁻¹ · M(k)
RPE(k) = ( M_gt(k−1)⁻¹ · M_gt(k) )⁻¹ · ( M(k−1)⁻¹ · M(k) )
ME(k)  = H_gt,local(k)⁻¹ · ( L_gt(k−1)⁻¹ · H(k−1→k) · L_gt(k−1) )
```

- **ATE**는 추정한 pose M을 같은 시각의 정답 pose와 비교합니다. 카메라에만 씁니다.
- **RPE**는 추정값의 프레임 간 상대 pose를 정답의 상대 pose와 비교합니다. 물체에 쓰면 서로 다른 두 body frame, 즉 시스템의 것과 정답의 것에서 표현한 local motion 두 개를 비교하게 되고, 이것이 결함입니다.
- **ME**는 추정한 world frame motion H를 L_gt(k−1)로 정답 물체 좌표계에 옮긴 뒤 정답 local motion과 비교합니다. 변환에는 정답 pose만 필요하므로, world frame motion을 출력할 수 있는 시스템이면 무엇이든 채점할 수 있습니다.

추정 trajectory는 Umeyama 방법으로 정답에 정렬하고, 연속 3프레임 이상 관측된 물체만 포함하며, 오차는 시퀀스의 모든 물체에 대해 평균합니다.

![Figure 1. OMD S4U에서 DynoSAM이 낸 결과. (a) 카메라 trajectory(초록), 정적 지도(검정), 큐브 네 개 각각의 점 구름. (b) 영상 위에 표시한 추적 특징점. (c) 카메라 시점에서 본 동적 지도와 큐브별 trajectory. (논문 그림)](fig1.jpg)

**KITTI의 물체 motion (ME, 회전 ° / 이동 m, 낮을수록 좋음)**

| 시퀀스 | VDO-SLAM | WCPE | WCME |
|---|---|---|---|
| 00 | 1.38 / 0.11 | 1.23 / 0.09 | 1.29 / 0.15 |
| 01 | 2.15 / 0.35 | 0.91 / 0.40 | 0.86 / 0.34 |
| 02 | 1.68 / 0.43 | 0.95 / 0.73 | 1.06 / 0.4 |
| 03 | 0.39 / 0.15 | 0.27 / 0.15 | 0.26 / 0.15 |
| 04 | 2.8 / 0.38 | 0.76 / 0.1 | 1.01 / 0.09 |
| 05 | 0.48 / 0.19 | 0.56 / 0.14 | 0.49 / 0.13 |
| 06 | 2.8 / 0.11 | 2.8 / 0.22 | 0.39 / 0.11 |
| 18 | 0.36 / 0.16 | 1.15 / 0.31 | 0.6 / 0.20 |
| 20 | 0.47 / 0.57 | 0.39 / 0.39 | 0.33 / 0.05 |

KITTI 00에서 MVO는 3.36° / 0.27 m입니다.

**Outdoor Cluster와 OMD의 물체 motion (ME, ° / m)**

| 시퀀스 | VDO-SLAM | WCPE | WCME |
|---|---|---|---|
| Outdoor Cluster L1 | – | 0.86 / 0.07 | 0.82 / 0.08 |
| Outdoor Cluster L2 | – | 0.74 / 0.08 | 0.70 / 0.06 |
| Outdoor Cluster S1 | – | 0.68 / 0.03 | 0.69 / 0.04 |
| Outdoor Cluster S2 | – | 2.40 / 0.13 | 2.36 / 0.15 |
| Outdoor Cluster 평균 | – | 1.17 / 0.08 | 1.14 / 0.08 |
| OMD S4U | 0.96 / 0.02 | 1.6 / 0.07 | 0.71 / 0.02 |

OMD S4U에서 MVO는 1.1° / 0.03 m입니다.

**OMD S4U의 큐브별 ME (WCME, 큐브 1–4는 왼쪽 위, 오른쪽 위, 왼쪽 아래, 오른쪽 아래)**

| 큐브 | VDO-SLAM | MVO | DynoSAM |
|---|---|---|---|
| 1 | 1.256° / 0.0243 m | 0.542° / 0.0169 m | 1.138° / 0.0214 m |
| 2 | 0.770° / 0.0234 m | 0.843° / 0.0269 m | 0.544° / 0.0233 m |
| 3 | 0.907° / 0.0148 m | 1.648° / 0.0232 m | 0.443° / 0.0086 m |
| 4 | 0.927° / 0.0293 m | 0.854° / 0.0309 m | 0.474° / 0.0291 m |

**물체 pose (RPE, 회전 ° / 이동 m)**

| 시퀀스 | VDO-SLAM | WCPE | WCME |
|---|---|---|---|
| KITTI 00 | 1.40 / 0.28 | 1.27 / 0.43 | 1.38 / 0.27 |
| KITTI 01 | 1.25 / 0.34 | 0.89 / 1.18 | 0.80 / 0.32 |
| KITTI 02 | 1.34 / 0.30 | 1.02 / 2.0 | 1.06 / 0.79 |
| KITTI 03 | 0.32 / 0.20 | 0.27 / 0.67 | 0.27 / 0.19 |
| KITTI 04 | 1.04 / 0.94 | 0.74 / 1.28 | 1.04 / 0.92 |
| KITTI 05 | 0.64 / 0.17 | 0.6 / 2.6 | 0.62 / 0.16 |
| KITTI 06 | 1.49 / 0.46 | 3.00 / 1.84 | 2.74 / 0.48 |
| KITTI 18 | 0.38 / 0.13 | 1.38 / 2.17 | 1.16 / 0.2 |
| KITTI 20 | 0.47 / 0.09 | 0.37 / 0.09 | 0.33 / 0.12 |
| Outdoor Cluster 평균 | – | 1.68 / 1.33 | 1.56 / 1.27 |
| OMD S4U | 3.3 / 0.06 | 4.1 / 0.06 | 3.2 / 0.04 |

다른 시스템을 보면, MVO는 KITTI 00에서 2.7° / 0.28 m, OMD에서 3.1° / 0.05 m입니다. ClusterSLAM의 Outdoor Cluster 평균은 10.3° / 8.65 m입니다.

**논문이 직접 정리한 요약: 각 시스템 대비 WCME의 평균 개선율**

| 지표 | VDO-SLAM 대비 | ClusterSLAM 대비 | MVO 대비 |
|---|---|---|---|
| ME 회전 | +28% | – | +49% |
| ME 이동 | +9% | – | +39% |
| RPE 회전 | −9% | +660% | −9% |
| RPE 이동 | +4% | +681% | +12% |

**KITTI의 카메라 trajectory (ATE, 단위 m, 낮을수록 좋음)**

| 시퀀스 | DynaSLAM II | VDO-SLAM | DynoSAM |
|---|---|---|---|
| 00 | 1.29 | 3.37 | 0.82 |
| 01 | 2.31 | 6.74 | 2.00 |
| 02 | 0.91 | 2.47 | 0.73 |
| 03 | 0.69 | 2.12 | 0.82 |
| 04 | 1.42 | 4.53 | 2.01 |
| 05 | 1.34 | 3.8 | 1.58 |
| 06 | 0.19 | 0.45 | 0.31 |
| 18 | 1.09 | 9.94 | 1.84 |
| 20 | 1.36 | 7.82 | 1.26 |

WCME와 WCPE는 KITTI, Outdoor Cluster, OMD의 모든 시퀀스에서 카메라 ATE가 같아서 한 열로 적었습니다. KITTI 00에서 MVO는 1.53 m입니다.

**그 밖의 카메라 trajectory (ATE, 단위 m)**

| 데이터셋 | DynoSAM | 다른 시스템 |
|---|---|---|
| Outdoor Cluster L1 / L2 / S1 / S2 | 0.61 / 0.52 / 0.09 / 0.13 (평균 0.34) | ClusterSLAM 평균 0.53 |
| OMD S4U | 0.11 | MVO 0.05, VDO-SLAM 0.19, DynaSLAM II 0.21 |

**TartanAir Shibuya (카메라 ATE, 단위 m)**

| 시퀀스 | AirDOS | VDO-SLAM | DynoSAM WCPE / WCME |
|---|---|---|---|
| Standing Human I | 0.06 | 0.10 | 0.03 / 0.02 |
| Standing Human II | 0.02 | 0.61 | 0.03 / 0.04 |
| Road Crossing (Easy) III | 0.10 | 0.38 | 0.02 / 0.02 |
| Road Crossing (Easy) IV | 0.03 | 0.39 | 0.02 / 0.02 |
| Road Crossing (Easy) V | 0.02 | 0.22 | 0.03 / 0.04 |
| Road Crossing (Hard) VI | 0.22 | 0.24 | 0.04 / 0.03 |
| Road Crossing (Hard) VII | 0.56 | 0.66 | 0.18 / 0.19 |

**VIODE, IMU 사용 (카메라 ATE, 단위 m. †는 IMU 없이는 DynoSAM이 발산하는 시퀀스)**

| 시퀀스 | DynaVINS | ORB-SLAM3 | DynoSAM |
|---|---|---|---|
| City Day, Mid | 0.104 | 0.217 | 2.515 |
| City Day, High † | 0.150 | 실패 | 2.128 |
| City Night, Mid | 0.194 | 1.693 | 1.360 |
| City Night, High † | 0.147 | 3.006 | 2.560 |
| Parking Lot, Mid † | 0.056 | 실패 | 1.377 |
| Parking Lot, High † | 0.065 | 실패 | 0.764 |

같은 여섯 시퀀스에서 DynoSAM의 프레임 간 RPE는 0.005–0.020 m, 0.036–0.190°이고 DynaVINS는 0.015–0.027 m, 0.087–0.126°입니다. 이동은 여섯 시퀀스 모두에서, 회전은 네 시퀀스에서 DynoSAM이 더 좋습니다.

숫자를 읽는 법은 다음과 같습니다.

- **강점은 물체 motion입니다.** 시퀀스 평균으로 WCME의 ME는 VDO-SLAM보다 회전 28%, 이동 9% 좋고, MVO보다는 49%, 39% 좋습니다. 논문은 동역학이 가장 까다로운 OMD에서의 개선(34%, 21%)을 강조합니다. 큐브 네 개를 따로 보면 DynoSAM이 VDO-SLAM을 모든 큐브에서 이기고, 회전에서는 MVO를 네 개 중 세 개에서 이깁니다.
- **모든 시퀀스에서 이기는 것은 아닙니다.** 본문은 KITTI 05, 06, 18에서 VDO-SLAM이 여전히 더 좋다고 쓰고, 추적 품질을 더 살펴보겠다고 합니다. 표에서 확인하면 18은 두 지표 모두에서 그렇고 05는 근소한 차이로 그렇습니다. 06은 RPE에서만 그렇습니다(1.49° 대 2.74°). ME로는 표에 WCME 0.39°, VDO-SLAM 2.8°로 적혀 있습니다. 이 부분은 본문과 표가 완전히 맞지 않습니다.
- **RPE와 ME는 다른 이야기를 합니다.** 물체 RPE의 회전 성분은 평균적으로 VDO-SLAM과 MVO보다 9% 나쁩니다. 저자들은 ME가 더 공정한 지표라고 주장하면서 두 지표를 모두 보고합니다.
- **VDO-SLAM은 motion formulation이 같습니다.** 성능 차이는 solver(GTSAM 대 g2o), front-end, 추적 방식에서 나옵니다. 오차를 모든 물체에 대해 평균하므로, 물체가 많은 시퀀스(KITTI 18)에서는 어떤 물체가 추적되었느냐에 따라 평균이 크게 달라집니다.
- **ClusterSLAM과 DynaSLAM II.** Outdoor Cluster에서 ClusterSLAM의 물체 RPE 평균은 10.3°, 8.65 m이고 WCME는 1.56°, 1.27 m입니다. 요약 표의 "+660%", "+681%"는 이 비율(6.6배, 6.8배)을 퍼센트로 적은 값과 같습니다. 본문은 "6배 이상"이라고 씁니다. DynaSLAM II가 논문에 보고한 값과 비교하면 물체 pose 오차가 회전 91%, 이동 36% 낮고, OMD 큐브 네 개의 물체별 ATE는 0.09 / 0.21 / 0.08 / 0.15 m 대 0.41 / 0.37 / 1.09 / 0.28 m입니다.
- **WCME 대 WCPE.** 논문은 평균 차이가 0.06 m, 0.11°이고 뚜렷하게 다른 시퀀스는 세 개(KITTI 03, 06, 20)뿐이라고 말합니다. 논문이 꼽는 원인은 초기화입니다. 새 pose를 그 프레임에서 보이는 점들의 중심으로 초기화하는데, 물체가 일부만 보이면 이 중심이 크게 흔들립니다. 표에 대한 우리의 해석은 이렇습니다. "비슷하다"는 주장은 ME에는 맞습니다. 하지만 KITTI에서 WCPE의 물체 RPE 이동 성분은 훨씬 나쁘고(시퀀스 05에서 2.6 m 대 0.16 m, 18에서 2.17 m 대 0.2 m), 본문은 이를 다루지 않습니다. 물체 pose가 필요하다면 WCPE를 고르기 전에 이 부분을 확인해야 합니다.
- **카메라 정확도는 비슷한 수준이지 더 좋지는 않습니다.** KITTI 00, 01, 02, 20에서는 DynoSAM의 ATE가 가장 낮고, 03, 04, 05, 06, 18에서는 DynaSLAM II가 더 낮습니다. 저자들은 자신들의 motion segmentation이 보수적이어서 물체가 많은 장면에서 정적 track이 적게 남는 것을 원인으로 듭니다. 프레임 간 RPE에 대해 논문은 DynoSAM이 다른 시스템보다 나쁜 경우에도 차이가 최대 0.02°, 0.02 m라고 말합니다. KITTI, Outdoor Cluster, OMD의 WCME에는 맞는 말이지만, VIODE의 두 시퀀스에서는 DynaVINS와의 회전 차이가 더 큽니다(City Night High에서 0.190° 대 0.096°).
- **VIODE가 한계를 보여 줍니다.** IMU preintegration을 넣은 DynoSAM은 여섯 시퀀스를 모두 끝까지 처리하지만(ORB-SLAM3는 세 개에서 실패), IMU 없이는 그중 네 개에서 발산합니다. ATE는 DynaVINS가 7–25배 낮은데, 시야가 완전히 가려지는 순간(Figure 7e)을 더 잘 버티기 때문입니다. DynoSAM의 국소 정확도(RPE)는 괜찮습니다. Drift는 그런 순간에 생깁니다.
- **후속 활용은 정성적 결과뿐입니다.** 추정 결과를 DynORecon(큐브별 mesh)과 Trajectron++(Figure 12)에 넣어 보였지만 수치는 없습니다.

**Full batch 대 sliding window (물체 ME 평균, WCME)**

| 시퀀스 | Full batch | Sliding window (20프레임) |
|---|---|---|
| KITTI 00 | 1.11° / 0.072 m | 1.039° / 0.065 m |
| OMD S4U | 0.729° / 0.022 m | 0.659° / 0.021 m |

평균으로는 sliding window가 근소하게 더 좋습니다. 저자들의 설명은 물체의 먼 과거 motion이 현재 motion에 대해 알려 주는 것이 적으므로 trajectory 전체를 최적화할 필요가 없을 수 있다는 것입니다. 프레임별 그래프(논문의 Figure 9)를 보면 full batch가 조금 더 일정합니다. KITTI 00의 프레임 70–85 구간, window가 겹치는 곳에서 sliding window의 오차가 더 큽니다. 한 가지 유의할 점은 이 표의 full-batch 숫자가 같은 시퀀스에 대한 앞의 표(1.29° / 0.15 m, 0.71° / 0.02 m)와 다르다는 것입니다. 논문은 이유를 설명하지 않습니다. 이 표는 프레임별 오차의 평균이고 앞의 표는 RMSE여서 그런 것으로 보입니다(우리의 해석입니다).

**실행 시간.**

![Figure 10. 프레임당 front-end 실행 시간. (a) 특징점 추적: tracker 전체가 대체로 50 ms 아래에 머뭅니다. (b) Motion 추정, 로그 축: PnP는 약 1 ms, optical flow 정제는 수십 ms, motion 정제(오른쪽, 초록)는 수백 ms이고 1초를 넘는 경우도 있습니다. (논문 그림)](fig10.jpg)

Figure 10의 (b) 패널을 볼 때는 축이 로그라는 점을 기억해야 합니다. 상자 하나가 왼쪽 상자보다 대략 열 배 느립니다.

| 단계 | 시간 |
|---|---|
| 특징점 추적(검출, 매칭, 검증) | 프레임당 50 ms 미만 |
| Motion 추정(카메라와 모든 물체) | 프레임당 평균 약 100 ms |
| Motion 정제(4b단계) | **물체 하나당** 약 250 ms, 점 개수에 따라 변동 |
| Back-end, full batch | 시퀀스당 80–700 s |
| Back-end, 20프레임 sliding window | 한 번 푸는 데 약 16 s |

![Figure 12. KITTI 00의 자전거 탄 사람에 대한 Trajectron++ 예측. DynoSAM이 낸 pose와 속도로 학습했습니다. 주황 점은 현재 위치, 보라 점은 30 step 뒤의 실제 위치, 빨간 점은 30 step 뒤의 예측 위치입니다. (a) 상태를 1개만 관측했을 때는 예측이 직선으로 뻗어 곡선 구간을 놓칩니다. (b) 상태 4개를 관측한 뒤에는 실제 미래와 가까운 곳을 예측합니다. (논문 그림)](fig3.jpg)

Figure 12에서는 두 패널의 빨간 점과 보라 점을 비교해 보십시오. 예측기(KITTI tracking에 대한 DynoSAM 출력으로 처음부터 학습)는 pose와 속도 이력이 몇 프레임 쌓인 뒤에야 도로를 따라 휘는 예측을 내놓습니다. 두 장면은 자전거 탄 사람 track의 프레임 67과 103입니다.

## 한계

- **실시간과 거리가 멉니다.** Motion 정제만 해도 물체 하나당 약 250 ms이고, back-end는 몇 초에서 몇 분이 걸립니다. 후속 논문(Online Dynamic SLAM with Incremental Smoothing and Mapping)이 바로 이 문제를 다룹니다.
- **Constant motion prior는 등속 모델입니다.** 가속하는 물체를 잘 표현하지 못한다는 점은 저자들도 인정합니다. 브레이크를 밟고, 멈추고, 후진하는 차가 최악의 경우인데, 주차가 바로 그런 움직임입니다.
- **Smoothing factor가 world frame에 있습니다.** Residual이 물체와 원점 사이의 거리에 비례해 커집니다(Appendix B). 논문의 해결책은 covariance를 느슨하게 두는 것인데, 손으로 정한 값이고 보고되지 않았습니다.
- **강체만 다룹니다.** 자전거 탄 사람이 되는 것은 지배적인 motion이 하나 있기 때문입니다. TartanAir에 보행자가 나오지만 거기서는 카메라만 평가합니다.
- **입력이 무겁습니다.** 매 프레임 dense depth, dense optical flow, instance mask가 필요합니다. Depth나 mask가 나쁠 때의 강인성은 이 논문의 범위 밖이라고 밝힙니다.
- **비교 조건이 고르지 않습니다.** 경쟁 시스템이 대부분 비공개라서, 표의 많은 줄이 다른 논문이 몇몇 시퀀스에 대해 보고한 숫자를 그대로 씁니다. 평가에서는 물체의 첫 pose도 정답에서 가져옵니다.
- **빠진 ablation과 세부 사항.** Motion만 정제하는 단계의 효과를 보여 주는 표가 없고, 물체를 넣었을 때와 뺐을 때 카메라 pose가 어떻게 달라지는지 비교한 실험도 없으며, factor covariance와 하드웨어 사양도 없습니다.
- **작은 불일치.** 위에서 짚은 KITTI 06에 대한 서술, WCPE의 물체 RPE, 서로 다른 두 full-batch 숫자가 여기에 해당합니다.
- **Loop closure가 없고, 예측 결과는 초기 단계입니다.** 물체 하나, 장면 두 개가 전부이고 수치가 없습니다.

## 궁금할 만한 질문

**Q. DynaSLAM II처럼 물체마다 pose를 두고 점은 body frame에 고정하면 되지 않나요?**
그러면 변수가 훨씬 적고 직관적이기도 합니다. 하지만 저자들의 이전 연구에 따르면 이 방식은 강체 운동학을 명시적으로 담지 못합니다. 연속한 pose를 잇는 것이 motion prior뿐이어서, 점을 조밀하게 써도 정확도가 낮았습니다. World-centric 형태에서는 추적한 점 하나하나가 motion을 직접 구속하는 factor를 추가합니다. 이전 연구는 그래프가 더 큰데도 수렴이 더 좋고 계산 시간도 짧은 경우가 많다는 것도 보였습니다.

**Q. WCME가 VDO-SLAM의 formulation이라면 실제로 새로운 것은 무엇인가요?**
세 가지입니다. 강체 factor를 유지하면서 물체 pose를 직접 주는 WCPE, Motion Error 지표, 그리고 시스템입니다. 시스템에는 front-end의 3D motion 정제, 물체별 멀티스레드 추적, g2o 대신 GTSAM, sliding window 지원, IMU 옵션, 평가 도구가 포함되고 모두 공개되어 있습니다. 따라서 VDO-SLAM 대비 개선(ME 28%, 9%)은 새 motion model이 아니라 구현과 front-end에서 나온 것입니다.

**Q. 동적 점마다 프레임마다 변수를 새로 만드는 이유가 무엇인가요?**
World frame에서 보면 움직이는 물체 위의 점은 프레임마다 실제로 다른 곳에 있기 때문입니다. Motion factor가 "두 번째 위치는 첫 번째 위치에 H를 곱한 것"이라고 말하려면 두 위치가 모두 변수여야 합니다. 대가는 그래프 크기이고, back-end가 몇 분씩 걸리는 주된 이유입니다. 후속 논문이 바로 이 비용을 줄입니다.

**Q. 물체를 추적하면 카메라 pose도 좋아지나요?**
논문은 이를 시험하지 않았습니다. WCME와 WCPE는 KITTI, Outdoor Cluster, OMD의 모든 시퀀스에서 카메라 ATE가 같고, 저자들은 두 방식의 visual odometry formulation이 같으므로 당연한 결과라고 말합니다. KITTI 9개 시퀀스 중 5개에서는 여전히 DynaSLAM II의 ATE가 더 낮습니다. 물체 factor를 끄고 돌린 실험이 없으므로, 물체가 카메라 추정에 도움이 되는지 해가 되는지는 이 논문으로 알 수 없습니다. 도움이 될 수 있다는 근거로 논문은 AirDOS를 인용합니다.

**Q. 보행자처럼 강체가 아닌 물체는 어떻게 되나요?**
모델은 물체 하나에 강체 motion 하나를 가정합니다. 자전거 탄 사람의 예는 지배적인 motion이 하나 있고 점을 충분히 추적하면 여전히 동작한다는 것을 보여 줍니다. 걷는 사람의 팔다리는 이 가정을 깨뜨립니다. RANSAC과 Huber cost가 팔다리를 outlier로 처리하고 몸통에 맞추거나, 추정에 노이즈가 많아질 것입니다. 보행자에 대한 물체 수준의 수치는 논문에 없습니다.

**Q. 내 시스템에도 ME를 계산할 수 있나요?**
물체별, 프레임별 world frame motion을 출력할 수 있으면 됩니다. 물체 pose를 출력한다면 H = L(k) · L(k−1)⁻¹로 계산하면 됩니다. 정답 물체 pose도 필요합니다. 비교하기 전에 motion을 정답 물체 좌표계로 옮기기 때문입니다. 평가 코드는 공개된 코드에 들어 있고 evo 패키지를 기반으로 합니다.

**Q. DynoSAM을 돌리려면 무엇이 필요한가요?**
Dense depth를 주는 RGB-D 또는 스테레오 카메라, RAFT와 YOLOv8을 돌릴 GPU, ROS 2, GTSAM 4.2가 필요합니다. Online에 가깝게 쓰려면 sliding window back-end를 써야 하는데, 논문 실험에서는 이것도 한 번 푸는 데 약 16 s가 걸립니다.

## 실전 관점

**주차 스택에서의 위치.** 주차장에서는 "outlier"가 오히려 중요한 정보입니다. Weighted GICP를 쓰는 AVM SLAM(Sensors 2023) 같은 robust SLAM front-end는 이런 측정의 가중치를 낮추고 넘어갑니다. DynoSAM은 이 측정을 같은 factor graph 안에 남겨 두고, 물체마다 SE(3) pose, 프레임별 motion(즉 속도), 누적된 점 구름을 돌려줍니다. Sampling-based planner가 동적 장애물에 대해 필요로 하는 pose, 속도, footprint가 바로 이것입니다.

**실제 차에서 문제가 될 부분.**

- **입력.** AVM 영상은 위에서 내려다본 합성 영상이지 스테레오 영상이 아닙니다. 전방 스테레오나 RGB-D 카메라, 또는 카메라에 투영한 LiDAR depth가 있어야 하고, RAFT와 YOLOv8을 돌릴 GPU도 필요합니다.
- **Motion model.** Prior가 제약 없는 6-DoF constant motion입니다. 통로를 지나는 차는 nonholonomic이고, 느리고, 진행 방향을 자주 바꿉니다. 이 일반적인 prior는 너무 느슨하고(옆으로 미끄러지는 움직임도 허용합니다) 기어를 바꿀 때마다 틀립니다.
- **주차된 차.** Scene flow 검사는 이미 움직이고 있는 물체만 추적합니다. 서 있던 차가 막 빠져나오기 시작하는 순간이 가장 위험한데, 이 파이프라인에는 바로 그 순간에 track이 아직 없습니다.
- **시간과 가림.** Back-end를 풀기도 전에 움직이는 물체 하나당 정제에 약 250 ms가 듭니다. 또 VIODE에서는 시야가 완전히 가려지는 구간을 IMU 없이는 버티지 못했는데, 기둥과 지나가는 차 때문에 주차장에서는 이런 가림이 늘 생깁니다.

**일주일 안에 해 볼 실험.** 공개 코드를 KITTI tracking과 VIODE Parking Lot에서 돌려 봅니다. 둘 다 논문 실험에 쓰인 데이터입니다. 물체 pose와 속도를 등속 예측기에 넣고, 주차 planner의 충돌 검사를 오프라인으로 다시 돌립니다. 같은 차들을 정적 장애물로 취급했을 때와 비교해 계획된 trajectory가 얼마나 자주 바뀌는지 셉니다.

**논문 아이디어.** 차로 분류된 물체에는 일반적인 smoothing factor 대신 **nonholonomic 차량 motion factor**(옆미끄러짐 없음, 곡률 제한, 명시적인 기어 전환)를 쓰고, 후진하는 차가 있는 주차장에서 ME로 평가합니다. Planning과 robust SLAM을 잇는 주제입니다. Planning에서 쓰는 motion model이 SLAM의 prior가 되고, SLAM의 출력은 planner로 들어갑니다.

## 용어 정리

- **Dynamic SLAM**: 로봇과 정적 지도뿐 아니라 움직이는 물체의 pose나 motion까지 추정하는 SLAM.
- **Local motion**: body frame의 pose 변화를 그 frame 자신에서 본 것. Frame을 물체의 어디에 두느냐에 따라 달라지고, pose의 오른쪽에 곱합니다.
- **Observed (absolute) motion**: 고정된 frame(여기서는 world)에서 표현한 SE(3) 변환 하나로, 강체의 모든 점을 두 시점 사이에서 옮깁니다. Pose의 왼쪽에 곱합니다.
- **World-centric / object-centric**: 물체의 점과 motion을 world frame에 두는 방식 / 물체 자신의 body frame에 두는 방식.
- **WCME / WCPE**: 두 가지 back-end. 하나는 프레임마다 world frame motion H를 추정하고, 다른 하나는 프레임마다 물체 pose L을 추정하면서 factor 안에서 H = L(k) · L(k−1)⁻¹를 씁니다.
- **Motion factor**: 추적한 점 하나에 대한 residual m(k) − H · m(k−1). 강체 모델을 factor로 쓴 것입니다.
- **Smoothing factor**: 한 물체의 연속한 motion이 같아지도록 하는 factor (등속 prior).
- **Motion Error (ME)**: 정답 물체 좌표계에서 잰 물체 motion 오차. 시스템이 물체 좌표계를 어디에 두었는지와 무관합니다.
