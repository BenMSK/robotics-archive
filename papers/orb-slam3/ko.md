> **TL;DR** ORB-SLAM3는 monocular, stereo, RGB-D 카메라와 pinhole, fisheye 렌즈를 모두 지원하면서 visual SLAM과 visual-inertial SLAM을 함께 제공하는 오픈소스 라이브러리입니다. ORB-SLAM2에 두 가지를 더했습니다. 하나는 2 s 만에 scale 오차를 5% 안으로 맞추는 IMU 초기화이고, 다른 하나는 tracking을 놓치면 새 지도를 시작했다가 나중에 다시 합치는 multi-map 시스템 Atlas입니다. EuRoC 드론 데이터셋에서 stereo-inertial 모드의 평균 오차는 3.5 cm이고, 함께 비교한 다른 stereo-inertial 시스템은 5.1–13.8 cm입니다.

> **고전인 이유:** Feature 기반 visual SLAM의 기준이 되는 시스템입니다. Short-term, mid-term, long-term, multi-map이라는 네 가지 data association으로 SLAM이 visual odometry보다 정확한 이유를 설명했고, 2021년 이후의 visual SLAM과 visual-inertial SLAM 논문은 대부분 이 코드를 baseline으로 삼아 비교합니다.

| 한눈에 보기 | |
|---|---|
| **과제** | IMU가 있든 없든 실시간으로 도는 카메라 SLAM. Tracking을 놓쳐도 버티고, session이 바뀌어도 지도를 다시 씁니다 |
| **입력 → 출력** | 영상(monocular, stereo, RGB-D / pinhole 또는 fisheye)과 선택 사항인 IMU 측정값 → 프레임마다의 카메라 pose, 그리고 sparse한 3D 점 지도들의 모음인 Atlas |
| **핵심 아이디어** | 지금까지 만든 지도를 모든 단계에서 다시 씁니다(네 가지 data association). IMU는 MAP 추정으로 초기화합니다. Tracking을 놓치면 새 지도를 시작하고 나중에 합칩니다 |
| **실험 환경** | EuRoC(드론 sequence 11개)와 TUM-VI(손에 든 fisheye 장비 sequence 28개). GPU 없이 Intel Core i7-7700 CPU |
| **대표 결과** | Stereo-inertial 기준 EuRoC 평균 RMS ATE 3.5 cm, TUM-VI room sequence 9 mm |
| **코드** | 공개되어 있습니다. https://github.com/UZ-SLAMLab/ORB_SLAM3 |

## 왜 이 논문인가

주차용 차에는 보통 AVM fisheye 카메라가 네 대 달려 있고, 실내 주차장에서는 GNSS를 쓸 수 없습니다. 이런 환경에 맞는 카메라 SLAM을 설계하려면, 가장 강력한 고전적 시스템이 무엇을 하는지, 왜 정확한지, 어디서부터 동작하지 않는지를 먼저 알아야 합니다.

ORB-SLAM3가 그 시스템입니다. 이 논문은 실패하는 경우도 유난히 분명하게 적어 두었는데, 그중 하나가 바로 주차 상황입니다. "평지를 달리는 차"에서는 IMU 초기화가 어려울 수 있다고 직접 말합니다.

저자들은 이 논문이 "본질적으로 시스템 논문"이고 가장 큰 기여는 라이브러리 자체라고 말합니다. 그래서 독자가 얻는 것은 새 수식 하나가 아닙니다. 실제로 동작하는 SLAM 시스템 전체의 레시피이고, 그것을 동작하게 만드는 threshold와 실행 시간입니다.

## 먼저 알아둘 것

- **Feature와 keyframe.** Feature 기반 시스템은 모든 픽셀을 쓰지 않습니다. 영상마다 코너처럼 눈에 띄는 점을 천 개 안팎 검출하고 영상 사이에서 대응시킵니다. 여기서는 ORB feature를 쓰고, 점마다 binary descriptor가 붙습니다. 두 descriptor는 서로 다른 비트 수, 즉 Hamming distance로 비교합니다. 지도에는 골라낸 프레임인 keyframe만 남깁니다. 여러 keyframe에서 triangulation한 3D 점을 **map point**라고 부릅니다.
- **Bundle adjustment (BA).** Visual SLAM의 중심에 있는 최적화입니다. 3D 점을 그 점을 본 영상에 투영했을 때 실제로 검출된 픽셀 위치에 오도록 카메라 pose와 3D 점을 함께 조정합니다. 그래도 남는 거리가 reprojection error입니다. 더 가벼운 방법으로 **pose-graph optimization**이 있습니다. 점은 빼고 pose 사이의 상대 pose constraint만으로 pose를 조정합니다.
- **Covisibility.** 두 keyframe이 같은 map point를 일부 함께 보고 있으면 covisible하다고 합니다. ORB-SLAM은 이 관계를 covisibility graph로 저장해 두고, "이 keyframe 근처에 어떤 keyframe이 있는가?"를 시간 순서와 무관하게 알아내는 데 계속 씁니다.
- **Scale과 IMU.** 카메라 한 대로는 가까이 있는 작은 방과 멀리 있는 큰 방을 구별할 수 없습니다. 그래서 monocular 지도는 scale을 알 수 없습니다. IMU는 가속도와 각속도를 측정하므로 scale과 중력 방향을 정해 줍니다. 다만 측정값에 천천히 변하는 offset(bias)이 있어서 이것도 함께 추정해야 합니다.
- **Bag-of-words place recognition (DBoW2).** Keyframe 하나를 "visual word"의 히스토그램으로 요약합니다. 그러면 비슷한 keyframe을 찾는 일이 빠른 데이터베이스 검색이 되고, 카메라 pose를 미리 알 필요가 없습니다. 성능은 precision(받아들인 loop 가운데 진짜의 비율)과 recall(진짜 loop 가운데 찾아낸 비율)로 잽니다. 틀린 loop 하나가 지도를 망칠 수 있으므로 SLAM 시스템은 precision 100%를 요구하고 recall은 그 안에서 얻을 수 있는 만큼만 얻습니다.

## 문제

2020년 무렵 visual SLAM에는 좋은 부품이 많았지만, 그것을 전부 쓰는 시스템은 없었습니다.

| 접근 | 작동 방식 | 한계 |
|---|---|---|
| Visual(-inertial) odometry: DSO, SVO, OKVIS, ROVIO | 최근 몇 초 동안 본 것만 대응시킵니다 | 시야에서 벗어난 장면은 잊어버립니다. 카메라가 한 방 안에만 있어도 drift가 계속 쌓입니다 |
| Odometry에 loop closing을 더한 방식: VINS-Mono, Kimera, BASALT | Place recognition을 추가해 trajectory를 보정합니다 | Local map은 여전히 다시 쓰지 않아서 loop 사이 구간의 정확도는 나아지지 않습니다 |
| ORB-SLAM2, ORB-SLAM-VI | 모든 단계에서 지도를 다시 씁니다 | Tracking을 놓치면 relocalization을 시도하는 것 말고는 방법이 없고, IMU 초기화가 느리며, pinhole 카메라만 지원합니다 |

논문의 Table I은 주요 시스템을 평가합니다. 아래는 줄인 표입니다. 정확도와 강건성 등급은 저자들이 자신의 실험을 바탕으로 매긴 정성적 평가입니다.

| 시스템 | 종류 | Loop closing | 정확도 / 강건성 |
|---|---|---|---|
| ORB-SLAM2 | SLAM | DBoW2, 이후 pose graph + BA | Excellent / very good |
| DSO | VO | 없음 | Fair / very good |
| DSM | SLAM | 없음 | Very good / very good |
| OKVIS, ROVIO | VO | 없음 | Good / very good |
| VINS-Fusion | VO | DBoW2, 이후 pose graph | Good / excellent |
| VI-DSO | VO | 없음 | Very good / excellent |
| BASALT | VO | ORB matching, 이후 BA | Very good / excellent |
| Kimera | VO | DBoW2, 이후 pose graph | Good / excellent |
| ORB-SLAM3 | SLAM | DBoW2, 이후 pose graph + BA | Excellent / excellent |

이 논문이 구체적으로 겨냥하는 약점은 세 가지입니다.

- **IMU 초기화가 느리거나 부정확했습니다.** ORB-SLAM-VI는 첫 scale 추정값을 얻는 데 15 s가 걸렸습니다. VI-DSO는 큰 scale 오차에서 시작해 1%에 도달하기까지 20–30 s가 필요합니다. 더 빠른 closed-form 방법은 센서 노이즈를 무시하고, reprojection error가 아니라 점의 3D 오차를 최소화합니다. 그 결과 "예측할 수 없는 큰 오차"가 생깁니다.
- **Place recognition이 늦게 반응했습니다.** DBoW2를 그대로 검색하면 precision과 recall이 50–80% 수준입니다. 그래서 DBoW2는 연속한 keyframe 세 개가 같은 장소를 가리켜야 loop를 받아들입니다. Precision은 100%가 되지만 recall은 30–40%에 그치고, 최소 keyframe 세 개만큼 늦어집니다. Multi-map 시스템에서는 이 지연 때문에 지도에 같은 영역이 중복해서 생겼습니다.
- **Fisheye를 pinhole처럼 다뤘습니다.** 화각이 180°에 가까운 렌즈를 rectify하면 가장자리는 늘어나고 가운데는 해상도가 떨어지며 영상을 잘라 내야 합니다. 지도를 빨리 만들고 가림에 강하다는, fisheye를 쓰는 이유가 사라집니다.

## 핵심 아이디어

**지금까지 만든 지도를 모든 단계에서 전부 다시 씁니다.** 논문은 data association (데이터 연관)을 네 종류로 나눕니다. 새로 관측한 점이 이미 지도에 있는 3D 점이라고 판단하는 방법이 네 가지라는 뜻입니다.

| 종류 | 대응시키는 대상 | 얻는 것 |
|---|---|---|
| Short-term | 최근 몇 초 동안 본 점 | Odometry. VO 시스템 대부분은 여기까지만 합니다. |
| Mid-term | 카메라 가까이 있고 drift가 아직 작은 map point | 이미 지도가 있는 영역 안에서 움직이는 동안 drift가 0이 됩니다 |
| Long-term | Place recognition으로 찾은, 오래전에 지나간 장소 | Loop closure (루프 폐합)와 relocalization. 쌓인 drift를 되돌립니다 |
| Multi-map | 다른 지도에 있는 점. 이전 session의 지도이거나 tracking을 놓치기 전의 지도입니다 | Map merging과 multi-session SLAM |

이 용어는 Cadena et al. survey의 short-term / long-term 구분에 "mid-term"을 더한 것입니다. 앞의 세 가지는 이전 ORB-SLAM 시스템들이 이미 쓰고 있었고, 네 번째가 이 논문에서 새로 나옵니다. 저자들의 주장은, feature 방식이냐 direct 방식이냐, 오래된 keyframe을 어떻게 marginalize하느냐 같은 흔한 설계 논쟁보다 이 네 가지를 모두 쓰는지가 정확도에 더 큰 영향을 준다는 것입니다.

사람들이 놓치기 쉬운 것이 mid-term입니다. Short-term과 mid-term 대응을 찾는 방법은 같습니다. Map point를 영상에 투영하고 몇 픽셀 안에서 찾습니다. 차이는 어떤 점을 시도하느냐입니다. Odometry 시스템은 최근 window 안의 점만 시도하고, ORB-SLAM은 카메라 근처의 모든 map point를 시도합니다. 10분 전에 만든 점도 포함됩니다. 카메라가 이미 지도가 있는 방으로 돌아오면 예전 점을 기준으로 위치를 잡으므로 drift가 새로 쌓이지 않습니다.

**비유.** 처음 와 본 병원 안을 돌아다닌다고 해 봅시다. Short-term은 방금 지나친 문 몇 개를 기억하는 것입니다. Mid-term은 지금 있는 병동을 계속 알아보는 것이고, 덕분에 그 안에 머무는 동안에는 더 헤매지 않습니다. Long-term은 한참 돌아다닌 끝에 정문을 다시 보고 머릿속 지도 전체를 바로잡는 것입니다. Multi-map은 이런 상황입니다. 정전이 되어 새 종이에 약도를 처음부터 다시 그리다가, 나중에 정문을 알아보고 두 장을 테이프로 이어 붙입니다. 그 종이들을 넣어 두는 폴더가 Atlas입니다.

| | ORB-SLAM2 / ORB-SLAM-VI | ORB-SLAM3 |
|---|---|---|
| Tracking을 놓쳤을 때 | Relocalization에 성공하지 못하면 실패 | 새 지도를 시작하고 나중에 합칩니다 |
| IMU 초기화 | 첫 scale 추정까지 15 s | 2 s에 scale 오차 5%, 15 s에 1% |
| Loop 검출 | 연속한 keyframe 3개를 기다립니다 | 이미 지도에 있는 keyframe으로 검증합니다 |
| 카메라 | Pinhole | 어떤 모델이든 가능하고, pinhole과 fisheye를 제공합니다 |
| Stereo | Rectify한 영상 쌍만 | 상대 pose가 고정된 카메라 두 대. Rectification이 필요 없습니다 |

## 작동 방식

```flow
1. 카메라 모델과 feature | ORB feature를 추출합니다. 카메라에 따라 달라지는 계산은 모듈 하나에 모아서, pinhole과 fisheye가 같은 파이프라인을 씁니다.
2. Tracking | Pose를 예측하고(IMU가 있으면 IMU로) active map과 대응시킨 뒤 pose를 최적화합니다. Keyframe으로 삼을지 정하고, 놓치면 새 지도를 시작합니다.
3. Local mapping | Keyframe을 넣고, 새 점을 만들고, 중복된 것을 지우고, keyframe window에서 local BA를 돌립니다.
4. IMU 초기화 | 먼저 vision만으로 지도를 만들고, inertial-only MAP으로 scale, 중력, bias, 속도를 구한 뒤 함께 다듬습니다.
5. Place recognition | 새 keyframe이 생길 때마다 모든 지도를 담은 DBoW2 database 하나를 검색하고 후보를 기하학적으로 검증합니다.
6. Map merging 또는 loop closing | 다른 지도이면 두 지도를 하나로 이어 붙이고, 같은 지도 안이면 loop를 닫습니다.
7. Full BA | Loop를 닫은 뒤 별도 thread에서 지도 전체를 다듬습니다.
```

![Figure 1. 시스템 구조입니다. 위쪽 회색 상자가 tracking thread이고 왼쪽에서 오른쪽으로 진행합니다. 오른쪽 회색 상자가 local mapping이고 위에서 아래로 진행합니다. 아래쪽 회색 상자가 loop & map merging입니다. 오른쪽에 place recognition이 있고, 왼쪽에 두 가지 결과(loop correction, map merging)가 있습니다. 가운데 파란 점선 상자가 Atlas이고, active map 하나와 겹쳐 그린 non-active map들, 그리고 이들 모두를 담는 DBoW2 keyframe database 하나가 들어 있습니다. (논문 그림)](fig1.jpg)

Figure 1이 이 장의 지도입니다. Thread 세 개가 병렬로 돕니다. Tracking은 프레임마다 돕니다. Local mapping과 loop & map merging은 keyframe마다 돕니다. Full BA는 몇 초가 걸리므로 네 번째 thread를 따로 씁니다. 모든 thread가 가운데의 **Atlas**를 읽고 씁니다. Atlas는 서로 연결되지 않은 지도들의 집합이고, 그중 정확히 하나가 **active map**입니다. 지도마다 keyframe, map point, covisibility graph, 그리고 모든 keyframe을 잇는 spanning tree가 들어 있습니다.

### 1단계: 카메라 모델과 feature

**입력**은 영상이고, **출력**은 렌즈 종류와 무관한 형태의 ORB keypoint와 descriptor입니다.

ORB-SLAM2는 모든 구성 요소에서 pinhole 카메라를 가정했습니다. ORB-SLAM3는 카메라에 따라 달라지는 것(3D 점을 픽셀로 보내는 projection, 픽셀을 ray로 보내는 unprojection, Jacobian)을 별도 모듈로 옮겼습니다. 새 카메라 모델은 이 함수들만 제공하면 됩니다. 라이브러리에는 pinhole 모델과 Kannala-Brandt fisheye 모델이 들어 있습니다.

이렇게 하려면 파이프라인의 두 부분을 바꿔야 했습니다.

- **Relocalization.** ORB-SLAM은 2D-3D 대응에서 카메라 pose를 구할 때 ePnP solver를 썼는데, ePnP는 calibration된 pinhole 카메라를 가정합니다. ORB-SLAM3는 MLPnP(Maximum Likelihood Perspective-n-Point)를 씁니다. Ray를 입력으로 받으므로 unprojection 함수만 있으면 어떤 모델이든 됩니다.
- **Rectification 없는 stereo.** 대부분의 stereo 시스템은 한 점이 두 영상의 같은 행에 오도록 영상을 먼저 변형합니다. Fisheye 쌍이나 서로 바깥을 향하는 카메라 쌍에서는 영상을 많이 잘라 내야 합니다. ORB-SLAM3는 stereo rig를 monocular 카메라 두 대로 봅니다. 조건은 (1) 둘 사이의 SE(3) 변환이 일정하고 (2) 겹치는 영역은 있어도 되고 없어도 된다는 것입니다. 겹치는 영역에서 본 점은 처음 본 순간 실제 scale로 triangulation합니다. 그 밖의 점은 monocular SLAM처럼 시간에 걸쳐 여러 시점에서 triangulation합니다. 시스템은 6-DoF body pose 하나를 추정하고(기준은 카메라나 IMU에 둡니다), 카메라들은 이 pose에 대한 상대 위치로 표현합니다.

실험 설정은 다음과 같습니다. EuRoC(752×480 영상, 20 Hz)에서는 monocular 계열에 영상당 ORB feature 1000개, stereo 계열에 1200개를 씁니다. TUM-VI에서는 monocular-inertial에 1500개, stereo-inertial에 1000개를 쓰고, 너무 어둡거나 밝은 영상에 대응하려고 CLAHE로 대비를 보정합니다.

### 2단계: Tracking

**입력**은 현재 프레임의 feature와 직전 프레임 이후의 IMU 측정값이고, **출력**은 active map 안에서의 프레임 pose와 keyframe으로 삼을지에 대한 결정입니다.

Figure 1 위쪽 상자를 따라가면 다음과 같습니다.

1. **초기 pose.** 카메라가 어디 있을지 예측합니다. 직전 프레임의 움직임을 쓰거나, IMU가 있으면 IMU를 적분합니다.
2. **Local map tracking.** 예측한 pose 근처의 map point를 영상에 투영하고 "몇 픽셀" 크기의 window 안에서 각각을 찾습니다. Short-term과 mid-term association이 여기서 일어납니다.
3. **Pose 최적화.** 대응된 점의 reprojection error를 최소화합니다. Visual-inertial 모드에서는 inertial residual도 함께 넣어 body 속도와 IMU bias까지 추정합니다. 속도를 위해 마지막 두 프레임의 state만 최적화하고 map point는 고정합니다.
4. **Keyframe 결정.**

**Reprojection error (논문의 식 3).**

```
r_ij = u_ij − Π( T_CB · T_i⁻¹ ⊕ x_j )
```

`x_j`는 점 j의 world 좌표입니다. `T_i`는 프레임 i에서의 body(IMU) pose이므로 `T_i⁻¹`은 점을 body 좌표계로 옮깁니다. `T_CB`는 body에서 카메라로 가는 고정 변환이고 calibration으로 압니다. `Π`는 1단계에서 말한 카메라 모델의 projection 함수이고, `u_ij`는 feature가 검출된 픽셀입니다. 말로 하면 "점이 보인 위치에서 점이 보여야 할 위치를 뺀 값"입니다. 예를 들어 점이 픽셀 (322, 239)에 보일 것으로 예측됐는데 (320, 240)에서 검출됐다면 residual은 (−2, 1)이고 거리는 약 2.2픽셀입니다.

**Tracking을 놓쳤을 때.** Tracking thread는 먼저 Atlas의 모든 지도에서 relocalization을 시도합니다. Visual-inertial 시스템은 두 단계로 대응합니다. 추적 중인 map point가 15개 미만이 되면 "visually lost" 상태입니다.

| 단계 | 시점 | 동작 |
|---|---|---|
| Short-term lost | 즉시 | IMU만으로 pose를 예측합니다. 그 pose로 map point를 투영하고 영상의 넓은 window에서 찾습니다. 찾은 대응은 visual-inertial 최적화에 넣습니다. 대개는 이 단계에서 tracking이 회복됩니다. |
| Long-term lost | 5 s가 지나도 회복되지 않을 때 | 새 visual-inertial 지도를 초기화하고 이것이 active map이 됩니다. 이전 지도는 non-active map으로 Atlas에 남습니다. |

규칙이 하나 더 있습니다. IMU 초기화 후 15 s 안에 다시 놓치면 그 지도는 버립니다. Atlas에 부정확한 조각 지도가 쌓이지 않게 하려는 것입니다.

왜 이렇게 설계했을까요? ORB-SLAM2에서는 놓친 카메라가 아는 장소를 다시 볼 때까지 기다릴 수밖에 없었습니다. EuRoC의 어려운 sequence에서는 그것으로 부족했습니다. Atlas가 있으면 시스템은 새 지도에서 계속 일하고, 나중에 예전 지도와 연결합니다(6단계).

### 3단계: Local mapping

**입력**은 새 keyframe이고, **출력**은 카메라 근처에서 갱신된 active map입니다.

Figure 1 오른쪽 상자를 따라가면 이렇습니다. Keyframe을 넣습니다. 최근에 만든 map point 가운데 믿을 수 없는 것을 지웁니다. 새 점을 triangulation합니다. **Local BA**를 돌립니다. 중복된 keyframe을 지웁니다. Inertial 모드에서는 4단계의 IMU 초기화와 scale 보정도 이 thread가 맡습니다.

**Visual-inertial state (식 1).** 순수 visual SLAM은 keyframe마다 카메라 pose만 추정합니다. IMU가 있으면 keyframe i의 state가 커집니다.

```
S_i = { T_i, v_i, b_g_i, b_a_i }
```

`T_i = [R_i, p_i]`는 body pose(rotation과 위치), `v_i`는 world 좌표계에서의 속도, `b_g_i`와 `b_a_i`는 gyroscope bias와 accelerometer bias입니다. Bias는 천천히 떠다닌다고(random walk) 가정합니다.

**IMU preintegration.** IMU는 카메라보다 훨씬 빠릅니다(EuRoC에서 200 Hz 대 20 Hz). 두 프레임 사이에 IMU 측정값이 여러 개 있고, 두 keyframe 사이에는 수십 개가 있습니다. 측정값마다 state를 두는 대신, keyframe i와 i+1 사이의 측정값을 한 번 적분해 세 값으로 만듭니다. Rotation 변화 ΔR, 속도 변화 Δv, 위치 변화 Δp이고, 셋을 묶은 covariance 행렬 하나가 따라옵니다. 이들은 측정값 하나처럼 쓰입니다. "i와 i+1 사이에 IMU가 보기에는 ΔR만큼 돌았고, 속도가 Δv만큼 변했고, Δp만큼 움직였다"는 측정값입니다.

**Inertial residual**(식 2)은 이 측정값을 두 state가 말하는 값과 비교합니다.

```
r_ΔR = Log( ΔRᵀ · R_iᵀ · R_i+1 )
r_Δv = R_iᵀ · ( v_i+1 − v_i − g·Δt ) − Δv
r_Δp = R_iᵀ · ( p_i+1 − p_i − v_i·Δt − ½·g·Δt² ) − Δp
```

세 줄 모두 같은 구조입니다. (state가 말하는 변화)에서 (IMU가 말하는 변화)를 뺍니다. `R_iᵀ`는 world 좌표계의 양을 IMU가 측정한 keyframe i의 body 좌표계로 돌립니다. `g`는 중력 벡터, Δt는 두 keyframe 사이의 시간입니다. `Log`는 작은 rotation 행렬을 각도 3개짜리 벡터로 바꿉니다. 중력을 따로 빼 줘야 하는 이유는 accelerometer가 중력과 가속도를 구별하지 못하기 때문입니다.

속도 줄을 숫자로 보면 이렇습니다(이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다). Keyframe 간격은 0.25 s, body는 회전하지 않았고, state에 따르면 속도가 (1.0, 0, 0)에서 (1.2, 0, 0) m/s로 바뀌었으며, 중력은 아래 방향으로 9.81 m/s²입니다.

- State로 계산하면 v_i+1 − v_i − g·Δt = (0.2, 0, 0) − (0, 0, −9.81 × 0.25) = (0.2, 0, 2.45)입니다.
- IMU를 preintegration한 Δv가 (0.21, 0, 2.45)라면 residual은 (−0.01, 0, 0)입니다. State와 IMU가 1 cm/s만큼 어긋납니다.

수직 성분의 2.45 m/s를 눈여겨보십시오. 0.25초 동안 중력이 만드는 값이 실제 움직임의 12배입니다. 중력 방향이 몇 도만 틀려도 이 2.45의 일부가 수평축으로 새어 들어가 실제 값 0.2를 덮어 버립니다. 중력과 bias를 잘 초기화해야 하는 이유입니다(4단계).

**Visual-inertial cost (식 4).**

```
min   Σ_i ‖ r_I(i−1, i) ‖²_Σ⁻¹   +   Σ_j Σ_i∈K_j  ρ_Hub( ‖ r_ij ‖_Σ⁻¹ )
```

첫 번째 합은 연속한 keyframe에 대한 inertial residual이고, 각각 preintegration covariance의 역행렬로 가중합니다. 두 번째 합은 모든 3D 점 j와, 그 점을 관측한 keyframe 집합 `K_j`의 모든 keyframe i에 대한 reprojection error입니다. 연속한 keyframe은 IMU가 말하는 대로 움직여야 하고, 모든 3D 점은 관측된 위치에 투영되어야 한다는 뜻입니다. `ρ_Hub`는 Huber 함수입니다. 오차가 작을 때는 제곱으로, 클 때는 선형으로 커지므로 틀린 대응 하나가 전체를 좌우하지 못합니다. Inertial 항에는 Huber가 없습니다. 논문 표현대로 IMU에는 잘못된 association이 존재하지 않기 때문입니다. IMU 측정값은 엉뚱한 대상과 대응될 일이 없습니다.

![Figure 2의 (a)와 (b). 두 최적화를 factor graph로 그린 것입니다. 원은 변수입니다. 빨간 T는 keyframe pose, 초록 v는 속도, 보라 b는 bias, 파란 타원은 map point 전체입니다. 작은 사각형은 residual입니다. 분홍은 reprojection, 노랑은 inertial(연속한 두 keyframe의 pose와 속도, 그리고 bias를 잇습니다), 보라는 이웃한 bias 사이의 random walk입니다. (a) 식 4의 전체 visual-inertial 문제. (b) Visual-only BA로, 속도도 bias도 inertial 연결도 없습니다. (논문 그림)](fig3.jpg)

Figure 2의 (a)는 식 4를 그림으로 옮긴 것입니다. 노란 사각형 하나가 inertial residual 하나입니다. Keyframe i와 i+1의 pose와 속도, 그리고 bias node에 연결되어 있고, 식 2에 나오는 변수와 정확히 같습니다. 보라색 사각형은 bias를 다음 bias와 묶습니다. "Bias는 천천히 떠다닌다"는 가정이 이것입니다. 분홍 사각형 하나는 pose와 map point 사이의 reprojection error 하나입니다.

지도 전체에 대해 식 4를 풀면 지도가 커졌을 때 감당할 수 없습니다. 그래서 local BA는 keyframe의 sliding window와 그 안의 점만 최적화합니다. Window 밖에 있지만 같은 점을 보는 covisible keyframe도 포함하되 pose는 고정합니다. 이렇게 해서 window가 지도의 나머지 부분에 묶여 있게 합니다.

### 4단계: IMU 초기화

**입력**은 처음 2 s의 영상과 IMU 측정값이고, **출력**은 식 4를 시작하기에 충분히 좋은 metric scale, 중력 방향, IMU bias, keyframe 속도입니다.

식 4는 nonconvex입니다. 좋은 출발점에서 시작해야만 올바른 답으로 수렴하는데, 시작 시점에는 inertial 변수의 초기값이 없습니다. VI-DSO 같은 시스템은 visual-inertial BA를 처음부터 그냥 돌리고 수렴까지 최대 30 s를 기다립니다. ORB-SLAM3의 방법은 세 가지 관찰에서 출발합니다.

1. Monocular SLAM만으로도 아주 정확한 지도를 얻을 수 있고, 문제는 scale을 모른다는 것뿐입니다. 그러니 vision 부분을 먼저 풉니다.
2. Scale을 BA 안에 암묵적으로 두지 않고 명시적인 최적화 변수로 두면 훨씬 빨리 수렴합니다.
3. 초기화에서 센서의 불확실성을 무시하면 예측할 수 없는 큰 오차가 생깁니다. 그러니 모든 단계를 제대로 된 MAP 추정으로 풉니다.

```flow
1. Vision-only MAP | Monocular SLAM을 2 s 동안 돌리고 keyframe을 4 Hz로 넣습니다. Pose 10개와 점 수백 개를 얻습니다. 정확하지만 scale은 모릅니다.
2. Inertial-only MAP | Trajectory를 고정합니다. IMU만으로 scale, 중력 방향, bias, 속도를 추정합니다.
3. Visual-inertial MAP | 이 값에서 출발해 전체를 함께 BA합니다. 5 s 뒤와 15 s 뒤에 다시 수행합니다.
4. Scale과 중력 보정 | 10 s마다 scale과 중력만 가볍게 최적화합니다. Keyframe 100개 또는 75 s까지 반복합니다.
```

![Figure 2의 (c)와 (d), 그리고 범례. (c) Inertial-only 최적화입니다. Scale을 모르는 pose T̄가 점선 상자 안에 있고, 고정되어 있다는 뜻입니다. 속도 v̄와, bias b, scale s, 중력 방향을 담은 공유 node 하나만 추정합니다. 작은 초록 사각형은 bias를 0 근처에 두는 prior입니다. (d) Scale과 중력 보정입니다. Pose, 속도, bias가 모두 고정이고 s와 중력 방향만 움직입니다. (논문 그림)](fig6.jpg)

**첫째, vision만 사용.** Monocular SLAM을 2 s 동안 돌리고 keyframe을 4 Hz로 넣습니다. Visual-only BA(Figure 2b)로 카메라 pose k = 10개와 점 수백 개를 얻습니다. 이 pose를 body pose로 바꿉니다. 모두 "up to scale"입니다. 모양은 맞지만 크기를 모릅니다. 논문은 이런 양에 막대를 붙여 T̄로 표기합니다.

**둘째, inertial만 사용.** 구할 값을 벡터 하나로 모읍니다(식 5).

```
Y_k = { s, R_wg, b, v̄_0:k }
```

- `s`는 scale factor입니다. Visual 지도에 s를 곱하면 미터 단위가 됩니다.
- `R_wg`는 중력 방향을 담은 rotation입니다. World 좌표계의 중력은 `g = R_wg · (0, 0, G)ᵀ`이고, G는 알려진 중력의 크기입니다.
- `b = (b_a, b_g)`는 accelerometer bias와 gyroscope bias이고, 이 2 s 동안은 일정하다고 가정합니다.
- `v̄_0:k`는 scale을 모르는 keyframe 속도입니다.

Pose T̄는 이 목록에 **없습니다**. 첫째 단계의 결과를 그대로 가져와 고정합니다(Figure 2c의 점선 상자).

MAP 문제(식 6–8)는 다음과 같습니다.

```
Y* = argmax  p(Y) · Π_i p( I_i−1,i | s, R_wg, b, v̄_i−1, v̄_i )

   = argmin  ‖ b ‖²_Σb⁻¹  +  Σ_i ‖ r_I(i−1, i) ‖²_Σ⁻¹
```

첫 줄의 뜻은 이렇습니다. 연속한 keyframe 사이의 IMU 측정값 `I`가 나올 확률에 prior를 곱한 값이 가장 커지는 inertial 파라미터를 찾습니다. 둘째 줄은 오차가 Gaussian이라고 보고 음의 로그를 취한 같은 식이고, 두 부분으로 이루어집니다. 합은 keyframe 쌍마다의 식 2 inertial residual입니다. `‖b‖²` 항은 prior입니다. Bias를 0 쪽으로 당기고, `Σ_b`는 bias가 얼마나 클 수 있는지를 나타냅니다. Reprojection 항은 하나도 없습니다. 식 4와 비교하면 vision 쪽을 얼려 둔 것입니다.

Scale은 어떻게 들어갈까요? Visual trajectory가 움직임의 모양을 주고 IMU가 크기를 준다는 것이 핵심입니다(우리의 요약이고, 자세한 식은 저자들의 이전 ICRA 2020 논문에 있습니다). 지어낸 예를 하나 들면, vision은 두 keyframe 사이에 카메라가 지도 단위로 1.0만큼 움직였다고 하고, IMU는 중력과 bias를 반영한 뒤 0.5 m라고 합니다. Residual을 작게 만드는 방법은 s ≈ 0.5뿐입니다.

최적화가 얌전하게 돌도록 하는 작은 장치가 두 가지 있습니다.

```
R_wg ← R_wg · Exp(δα, δβ, 0)          (식 9)
s    ← s · exp(δs)                     (식 10)
```

중력은 각도 두 개로만 갱신합니다. 중력 축 둘레로 돌려도 중력은 변하지 않으므로, 세 번째 각도는 관측할 수 없는 자유도가 되기 때문입니다. Scale은 지수함수를 곱해서 갱신하므로 음수가 될 수 없습니다. s = 0.5에서 δs = −0.1이면 0.5 × e^−0.1 ≈ 0.45가 됩니다.

둘째 단계가 끝나면 keyframe pose, 속도, map point에 s를 곱하고 z축이 중력 방향과 일치하도록 회전합니다. Bias를 갱신하고, 그 값으로 IMU preintegration을 다시 계산합니다.

**셋째, joint visual-inertial BA.** 이제 양쪽 모두 좋은 값이 있으므로 함께 최적화해 다듬습니다(Figure 2a와 같지만, 모든 keyframe이 bias 하나를 공유하고 같은 bias prior를 넣습니다).

논문은 이 2 s 뒤의 scale 오차가 5%라고 보고합니다. Visual-inertial BA를 초기화 5 s 뒤와 15 s 뒤에 다시 수행하면 scale 오차가 약 1%로 수렴합니다. 이 두 번을 거친 지도를 **mature**하다고 부릅니다. Scale, IMU 파라미터, 중력이 정확히 추정됐다고 본다는 뜻입니다. "Mature"라는 말은 뒤에서 중요해집니다. Place recognition과 merging이 mature하지 않은 지도에서는 다르게 동작하기 때문입니다.

**넷째, scale과 중력 보정.** 움직임이 느리면 inertial 파라미터를 관측하기 어려워서 15 s로는 부족할 수 있습니다. 그래서 local mapping thread가 10 s마다 아주 가벼운 최적화를 돌립니다. 지금까지 넣은 모든 keyframe을 대상으로 scale과 중력 방향만 추정합니다(Figure 2d). 여기서는 bias가 일정하다고 가정하지 않고, local BA가 추정한 값으로 고정합니다. 지도의 keyframe이 100개를 넘거나 초기화 후 75 s가 지날 때까지 반복합니다.

**Stereo-inertial**은 같은 절차를 쓰되 scale을 1로 고정하고 변수에서 뺍니다. 그만큼 수렴이 쉬워집니다.

### 5단계: Place recognition

**입력**은 active map의 새 keyframe Ka이고, **출력**은 "없음"이거나, Atlas 어딘가에 있는 대응 keyframe Km과 둘을 정렬하는 변환 T_am입니다.

Tracking과 달리 place recognition에는 pose 초기값이 없습니다. 이 논문의 방법은 검증에 쓰는 정보를 바꿔서 recall을 높입니다. 모든 기하학적 검증은 기본 연산 하나로 이루어집니다. 영상의 window 안에서 map point의 descriptor와 맞는 ORB keypoint를 찾고(Hamming distance가 threshold 미만), 후보가 여럿이면 가장 좋은 것이 두 번째보다 뚜렷이 좋을 때만 받아들입니다(ratio test).

1. **DBoW2 후보.** Ka로 Atlas database를 검색해 가장 비슷한 keyframe 세 개를 가져옵니다. Ka와 covisible한 keyframe은 뺍니다(loop가 아니라 이웃이기 때문입니다). 후보 하나하나가 Km입니다.
2. **Local window.** Km마다 Km, 그것과 covisibility가 가장 높은 keyframe들, 이들이 본 map point를 모읍니다. DBoW2가 Ka의 keypoint와 이 keyframe들의 keypoint 사이의 2D-2D 대응 후보를 줍니다. Keypoint마다 map point가 붙어 있으므로 이것은 3D-3D 대응이기도 합니다.
3. **3D 정렬 변환.** RANSAC으로 두 쪽의 map point를 가장 잘 정렬하는 변환 T_am을 찾습니다. 가설 하나는 3D-3D 대응 세 개(최소 집합)에 Horn 알고리즘을 적용해 만듭니다. 가설을 적용한 뒤 Ka에서의 reprojection error가 threshold보다 작은 대응은 그 가설에 표를 줍니다. 표가 가장 많고 그 수가 충분한 가설을 고릅니다.
4. **Guided matching으로 다듬기.** Local window의 모든 map point를 T_am으로 옮겨 Ka에서 대응을 더 찾습니다. 반대 방향으로도 Ka의 map point를 window의 keyframe들에서 찾습니다. 양방향 reprojection error를 Huber 함수와 함께 비선형 최적화해 T_am을 다듬습니다. Inlier가 충분히 남으면 더 작은 탐색 window로 한 번 더 반복합니다.
5. **Covisible keyframe 세 개로 검증.** Active map에서 Ka와 covisible하면서 local window의 점과 대응이 충분한 keyframe 두 개를 찾습니다. 찾지 못하면 새로 들어오는 keyframe으로 검증을 이어 가는데, 이때 bag-of-words가 다시 반응할 필요는 없습니다. Keyframe 세 개가 T_am을 검증하면 받아들이고, 새 keyframe이 연속 두 번 검증에 실패하면 포기합니다.
6. **중력 방향 검증 (visual-inertial만).** Active map이 mature하면 두 지도 모두 이미 중력 방향에 맞춰져 있습니다. 따라서 T_am의 pitch와 roll 각이 threshold보다 작아야 합니다.

**SE(3)인가 Sim(3)인가?** SE(3)는 rotation과 translation으로 이루어진 6자유도 변환입니다. Sim(3)는 여기에 scale factor가 더해진 7자유도 변환입니다. 두 지도의 scale이 다를 수 있으면(순수 monocular이거나, monocular-inertial인데 지도가 아직 mature하지 않은 경우) T_am을 Sim(3)로 구합니다. 그렇지 않으면 SE(3)로 구합니다.

핵심은 5번입니다. DBoW2는 미래를 기다렸습니다. 연속한 keyframe 세 개가 반응해야 했습니다. ORB-SLAM3는 논문이 "결정적인 통찰"이라고 부르는 사실을 씁니다. 검증에 필요한 정보는 대부분 이미 지도 안에, Ka와 covisible한 keyframe들에 있다는 것입니다. 그래서 loop를 처음 본 keyframe에서 바로 확인할 수 있습니다. 대가는 "조금 늘어난 계산량"입니다.

### 6단계: Map merging 또는 loop closing

**입력**은 Ka, Km, T_am이고, **출력**은 일관된 지도 하나입니다.

**Km이 다른 지도에 있으면 합칩니다.** Active map을 Ma, 저장된 지도를 Mm이라고 합시다. 목표는 tracking이 Mm을 최대한 빨리 다시 쓰게 하는 것입니다. 그래서 Ma를 Mm의 기준 좌표계로 가져오고, 작업을 빠른 국소 부분과 느린 전역 부분으로 나눕니다.

1. **Welding window 구성.** Ka와 그 covisible keyframe, Km과 그 covisible keyframe, 그리고 이들이 본 모든 map point를 모읍니다. Ma 쪽은 먼저 T_ma로 변환합니다.
2. **지도 합치기.** Ma와 Mm이 지도 하나가 되고 이것이 새 active map입니다. 중복된 점을 적극적으로 찾습니다. Ma의 점이 Mm keyframe에서 보이는 점과 대응되면 Ma의 점을 지우고, Mm의 점이 그 관측을 물려받습니다. 이렇게 공유하게 된 점 덕분에 covisibility graph와 essential graph에 Ma keyframe과 Mm keyframe을 잇는 edge가 생깁니다. Essential graph는 covisibility graph의 sparse한 부분 그래프이고, ORB-SLAM이 pose-graph optimization에 씁니다.
3. **Welding BA.** Welding window의 모든 keyframe과 이들이 본 map point를 local BA로 최적화합니다(Figure 3a).
4. **Essential graph 최적화.** 합쳐진 지도 전체의 essential graph로 pose-graph optimization을 수행합니다. Welding window는 고정하고, 보정량을 나머지 부분으로 전파합니다.

![Figure 3(a). Visual welding BA입니다. 위쪽 빨간 T 원들은 저장된 지도 Mm에서 Km 주변의 keyframe입니다. 아래쪽은 active map Ma에서 Ka 주변의 keyframe입니다. 파란 사각형은 공유하는 map point에 대한 reprojection error입니다. 왼쪽 점선 상자에는 같은 점을 보지만 window 밖에 있는 Mm의 keyframe이 들어 있고, 그 아래의 접지 기호는 pose가 고정이라는 뜻입니다. (논문 그림)](fig5.jpg)

Figure 3(a)에서 keyframe 일부를 고정하는 이유는 무엇일까요? BA에는 "gauge freedom"이 있습니다. Window 전체가 한 덩어리로 밀리거나 돌아도 reprojection error는 변하지 않습니다. 같은 점을 보는 Mm keyframe 몇 개를 고정하면 window가 저장된 지도에 묶입니다. 이 BA가 끝나면 welding 영역의 모든 keyframe을 tracking에 쓸 수 있습니다. 이 설계가 노리는 "빠른 재사용"입니다.

**IMU가 있으면** 같은 절차에서 두 가지가 달라집니다. 정렬에는 active map이 mature하면 SE(3)의 T_ma를, 아니면 Sim(3)의 T_ma를 씁니다. 그리고 welding BA가 visual-inertial이 됩니다(Figure 3b).

![Figure 3(b). Visual-inertial welding BA입니다. 이제 keyframe마다 pose T(빨강), 속도 v(초록), bias b(보라)가 있고, IMU preintegration 항(노란 사각형)과 bias random walk 항(보라 사각형)으로 시간 순서대로 이어집니다. 위는 저장된 지도의 Km 주변, 아래는 active map의 Ka 주변입니다. 점선 상자는 고정된 부분입니다. 저장된 지도 쪽은 첫 keyframe 전체가 고정이고, active map 쪽은 속도와 bias만 고정입니다. (논문 그림)](fig7.jpg)

Figure 3(b)에서 최적화하는 변수는 Ka와 Km, 그리고 각각의 시간상 직전 keyframe 다섯 개의 pose, 속도, bias입니다. Mm 쪽에서는 이 window 바로 앞의 keyframe을 포함하되 고정합니다. Ma 쪽에서는 같은 위치의 keyframe을 포함하지만 pose는 최적화 대상으로 남깁니다(Ma가 Mm의 좌표계로 옮겨지는 지도이기 때문이라는 것이 우리의 해석입니다). Km과 Ka의 covisible keyframe의 pose도 최적화하고, 이들은 reprojection error로만 연결됩니다.

**Km이 active map 안에 있으면 loop를 닫습니다.** 절차는 비슷합니다. 대응된 두 keyframe으로 welding window를 만들고, 중복된 점을 합쳐 covisibility graph와 essential graph에 연결을 추가한 뒤, pose-graph optimization으로 보정량을 지도 전체에 전파합니다.

### 7단계: Full BA

**입력**은 loop를 닫은 뒤의 지도이고, **출력**은 지도 전체의 MAP 추정입니다.

Loop correction이 끝나면 모든 keyframe과 점에 대한 global BA로, 새로 얻은 mid-term과 long-term 대응을 반영한 최선의 추정을 구합니다. Tracking과 mapping을 방해하지 않도록 별도 thread에서 돕니다. Visual-inertial 모드에서는 계산량이 너무 커지지 않도록 keyframe 수가 threshold보다 적을 때만 global BA를 수행합니다.

## 예시로 따라가기

**1부. IMU와 함께하는 첫 15초** (논문의 숫자입니다).

| 시점 | 일어나는 일 | Scale 오차 |
|---|---|---|
| 0–2 s | Monocular SLAM이 keyframe 10개(4 Hz)와 점 수백 개를 만듭니다 | Scale을 모름 |
| 2 s | Inertial-only MAP으로 s, 중력, bias, 속도를 구합니다. 지도의 scale을 맞추고 중력 방향에 정렬한 뒤 joint visual-inertial BA를 수행합니다 | 약 5% |
| 5 s 뒤 | Visual-inertial BA를 다시 수행 | |
| 15 s 뒤 | Visual-inertial BA를 다시 수행. 이제 지도가 "mature"합니다 | 약 1% |
| 10 s마다 | Scale과 중력 보정. Keyframe 100개 또는 75 s까지 | |

비교를 위해 논문에 나온 다른 시스템의 숫자를 적으면, ORB-SLAM-VI는 첫 scale 추정까지 15 s가 걸렸고 VI-DSO는 1%에 도달하는 데 20–30 s가 걸립니다.

**2부. 주차장에서 잠깐 앞이 안 보일 때.** 이해를 돕기 위해 지어낸 상황이고 논문에 나오는 실험이 아닙니다. Threshold는 논문 값입니다.

| 시점 | 상황 | ORB-SLAM3의 동작 |
|---|---|---|
| t = 40 s | 차가 아무 무늬 없는 벽 쪽으로 돌았고 맞은편 전조등 빛이 들어옵니다. 추적 중인 map point가 15개 아래로 떨어집니다. | "Visually lost"로 판단합니다. IMU로 pose를 예측하면서 넓은 window를 탐색합니다(short-term lost). |
| t = 45 s | 5 s가 지나도 대응을 찾지 못합니다. | Long-term lost입니다. 지도 A를 non-active로 저장합니다. 지도 B를 시작하고 IMU를 다시 초기화합니다. 쓸 만한 영상이 2 s 필요합니다. |
| t = 62 s | 지도 B의 IMU 초기화 후 15 s가 지났습니다. | B가 mature해졌고 이제 버려질 일이 없습니다. |
| t = 70 s | 차가 처음 지나간 통로로 다시 들어옵니다. 새 keyframe Ka가 만들어집니다. | DBoW2가 후보 세 개를 돌려줍니다. 그중 하나인 Km이 지도 A에 속합니다. |
| | | B가 mature하므로 RANSAC과 Horn 알고리즘으로 SE(3)의 T_am을 찾습니다. Guided matching으로 다듬습니다. Ka와 covisible한 keyframe 두 개가 이를 확인합니다. Roll과 pitch도 작습니다. |
| | | B를 A의 좌표계로 변환합니다. 중복된 점을 합칩니다. Welding BA가 Ka와 Km 주변에서 둘을 이어 붙입니다. Essential graph 최적화가 나머지를 보정합니다. 지도가 다시 하나가 되고 이것이 active map입니다. |

ORB-SLAM2였다면 t = 45 s 이후에도 relocalization만 계속 시도했을 것입니다. 그리고 지도 B의 IMU 초기화 후 15 s 안에 또 앞이 안 보였다면 지도 B는 버려졌을 것입니다.

**3부. 실제 sequence 하나, EuRoC V203.** 가장 어려운 sequence입니다. 움직임이 빠르고 한쪽 카메라의 프레임이 일부 빠져 있습니다(Table II의 RMS ATE).

| 시스템 | V203 |
|---|---|
| ORB-SLAM (monocular), ORB-SLAM2 (stereo) | 실패 |
| ORB-SLAM3 monocular | 실패 |
| ORB-SLAM3 stereo | 0.521 m |
| BASALT (stereo-inertial) | 실패 |
| VINS-Mono (monocular-inertial) | 0.244 m |
| ORB-SLAM3 monocular-inertial | 0.027 m |
| ORB-SLAM3 stereo-inertial | 0.024 m |

위의 단계들과 연결해서 읽어 봅시다. 순수 monocular에는 stereo depth도 IMU도 없어서 빠른 움직임에 무너집니다. Stereo는 새 지도를 시작하고 합치는 방식으로 버팁니다(논문은 "대부분의 실행에서" 해결된다고 적고, 실행마다 얼마나 달라지는지는 아래 Figure 4의 V203 열에서 볼 수 있습니다). IMU가 있으면 short-term lost 단계가 나쁜 프레임 구간을 메워 주고, 두 inertial 모드 모두 2–3 cm로 끝납니다.

## 결과

정확도 지표는 RMS absolute trajectory error (ATE)입니다. 추정한 trajectory를 ground truth에 정렬한 뒤 남는 위치 오차의 RMS 값입니다. Monocular 결과는 Sim(3) 변환으로(scale까지 맞춰서) 정렬하고, 나머지는 SE(3)로 정렬합니다. Scale 오차는 Sim(3) 정렬에서 얻은 scale s로 |1 − s|를 계산한 값입니다. 모든 실험은 GPU 없이 Intel Core i7-7700 CPU(3.6 GHz, 메모리 32 GB)에서 수행했습니다. ORB-SLAM3의 값은 EuRoC에서 10회, TUM-VI에서 3회, multi-session 실험에서 5회 실행한 결과의 중앙값입니다.

**EuRoC (드론 sequence 11개), 평균 RMS ATE**

| 센서 | ORB-SLAM3 | 다른 시스템 |
|---|---|---|
| Monocular | 0.041 m (V203 실패) | ORB-SLAM 0.047 (V103, V203 실패), DSM 0.126, SVO 0.294 (V103 실패), DSO 0.601 |
| Stereo | 0.084 m | ORB-SLAM2 0.044 (V203 실패), SVO 0.159, VINS-Fusion 0.424 (V103, V203 실패) |
| Monocular-inertial | 0.043 m | ORB-SLAM-VI 0.075 (V103 실패), VI-DSO 0.089, VINS-Mono 0.110, ROVIO 0.224, OKVIS 0.231, MSCKF 0.414 |
| Stereo-inertial | 0.035 m | BASALT 0.051 (V203 실패), Kimera 0.119, VINS-Fusion 0.138 |

**EuRoC, ORB-SLAM3의 sequence별 결과 (RMS ATE, m)**

| Sequence | Monocular / stereo | Mono-inertial / stereo-inertial |
|---|---|---|
| MH01 | 0.016 / 0.029 | 0.062 / 0.036 |
| MH02 | 0.027 / 0.019 | 0.037 / 0.033 |
| MH03 | 0.028 / 0.024 | 0.046 / 0.035 |
| MH04 | 0.138 / 0.085 | 0.075 / 0.051 |
| MH05 | 0.072 / 0.052 | 0.057 / 0.082 |
| V101 | 0.033 / 0.035 | 0.049 / 0.038 |
| V102 | 0.015 / 0.025 | 0.015 / 0.014 |
| V103 | 0.033 / 0.061 | 0.037 / 0.024 |
| V201 | 0.023 / 0.041 | 0.042 / 0.032 |
| V202 | 0.029 / 0.028 | 0.021 / 0.014 |
| V203 | 실패 / 0.521 | 0.027 / 0.024 |
| 평균 | 0.041 / 0.084 | 0.043 / 0.035 |

평균 scale 오차는 monocular-inertial이 0.9%, stereo-inertial이 0.6%입니다(VI-DSO 0.7%, ORB-SLAM-VI 1.1%).

![Figure 4. EuRoC에서의 강건성입니다. 작은 칸 하나가 한 sequence(열)를 열 번 실행한 것 중 한 번(행)의 RMS ATE입니다. 짙은 파랑은 0에 가깝고 짙은 빨강은 0.5 m 이상입니다. 왼쪽 위 monocular에서는 V203 열이 모든 실행에서 빨갛고 V103에도 빨간 실행이 두 번 있습니다. 왼쪽 아래 stereo에서는 V203 열이 실행에 따라 파랑에서 짙은 빨강까지 달라집니다. 오른쪽의 inertial 모드 두 개는 전부 파랗습니다. (논문 그림)](fig4.jpg)

**TUM-VI (손에 든 fisheye stereo-inertial 장비, sequence 28개), RMS ATE의 범위 (m)**

| 환경 (길이) | VINS-Mono / ORB-SLAM3 mono-inertial | BASALT / ORB-SLAM3 stereo-inertial |
|---|---|---|
| Room 6개 (67–146 m) | 0.04–0.20 / 0.01–0.04 | 0.02–0.13 / 여섯 개 모두 0.01 |
| Corridor 5개 (114–322 m) | 0.25–1.56 / 0.02–0.31 | 0.21–0.42 / 0.01–0.21 |
| Magistrale 6개 (458–918 m) | 0.40–5.12 / 0.13–4.89 | 0.60–3.23 / 0.16–1.86 |
| Outdoors 8개 (928–2656 m) | 16.5–133.6 / 7.6–70.8 | 4.1–255.0 / 4.6–54.8 |
| Slides 3개 (289–383 m) | 0.68–0.84 / 0.69–1.06 | 0.32–0.89 / 0.41–0.49 |

TUM-VI는 대부분의 sequence에서 시작과 끝에만 ground truth가 있습니다. 그래서 room sequence를 뺀 나머지에서 이 숫자는 전체 경로에서 쌓인 drift를 뜻합니다. 다른 시스템의 값은 TUM-VI benchmark 논문(2020년 3월 arXiv 판)에서 가져온 것입니다.

**TUM-VI room sequence, 네 가지 구성 모두 (평균 RMS ATE)**

| Monocular | Stereo | Mono-inertial | Stereo-inertial |
|---|---|---|---|
| 0.039 m | 0.068 m | 0.011 m | 0.009 m |

**EuRoC multi-session (한 환경의 모든 session에 대한 RMS ATE, m)**

| 구성 | MH01–03 / MH01–05 | V101–103 / V201–203 |
|---|---|---|
| ORB-SLAM3 monocular | 0.030 / 0.058 | 0.058 / 0.284 |
| ORB-SLAM3 stereo | 0.028 / 0.040 | 0.027 / 0.163 |
| ORB-SLAM3 mono-inertial | 0.037 / 0.065 | 0.040 / 0.048 |
| ORB-SLAM3 stereo-inertial | 0.041 / 0.047 | 0.031 / 0.046 |
| CCM-SLAM monocular | 0.077 / 보고 없음 | 보고 없음 |
| VINS-Mono mono-inertial | 보고 없음 / 0.210 | 보고 없음 |

![Figure 5. TUM-VI에서의 multi-session stereo-inertial 결과입니다. 같은 건물 안에서 따로 찍은 sequence 네 개(room1, magistrale1, magistrale5, slides1)가 지도 하나로 합쳐졌습니다. 같은 결과를 세 방향에서 본 그림이 한 plot에 함께 그려져 있습니다(캡션에 따르면 front, side, top view입니다). 복도 구간에서 파랑, 보라, 빨강 trajectory가 서로 겹쳐 있는 것을 보십시오. 따로 기록한 뒤 Atlas가 합친 것입니다. (논문 그림)](fig8.jpg)

![Figure 6. 위에서 본 TUM-VI outdoors1이고 항공 사진 위에 그렸습니다. 빨강: stereo-inertial single-session 결과로 drift가 약 60 m입니다(빨간 경로가 길에서 벗어나 있습니다). 파랑: magistrale2 다음에 multi-session으로 처리한 같은 sequence입니다. (논문 그림)](fig2.jpg)

**EuRoC V202에서의 실행 시간 (평균, ms)**

| | Monocular / stereo | Mono-inertial / stereo-inertial |
|---|---|---|
| ORB 추출 | 12.4 / 15.7 | 12.0 / 15.2 |
| Pose 예측 | 1.87 / 2.69 | 0.09 / 0.15 |
| Tracking 합계 (프레임당) | 21.5 / 31.5 | 23.2 / 33.1 |
| Local BA | 217 / 135 | 121 / 153 |
| Mapping 합계 (keyframe당) | 267 / 159 | 192 / 197 |

**Loop와 merge 시간, multi-session V201–V203 (평균, ms)**

| 연산 | Monocular / stereo | Mono-inertial / stereo-inertial |
|---|---|---|
| Place recognition (keyframe당) | 3.9 / 5.3 | 3.5 / 5.9 |
| Map merging 합계 | 222 / 121 | 287 / 188 |
| Loop closing (full BA 제외) | 570 / 119 | loop 없음 / 125 |
| Loop 뒤의 full BA | 4135 / 1132 | loop 없음 / 1530 |
| 검출된 merge 횟수 | 5 / 4 | 2 / 2 |

숫자를 읽는 법은 다음과 같습니다.

- **Stereo 평균은 그대로 비교하면 안 됩니다.** ORB-SLAM3 stereo는 V203을 0.521 m로 완주하고, 이 값 하나가 평균을 0.084 m로 끌어올립니다. ORB-SLAM2는 V203에서 실패하므로 0.044 m는 sequence 10개의 평균입니다. 같은 10개만 보면 ORB-SLAM3의 평균은 0.040 m입니다(Table II로 우리가 계산한 값). ORB-SLAM2보다 나은 것은 맞지만 차이는 작습니다.
- **EuRoC 표에는 서로 다른 평가 방식이 섞여 있습니다.** 표의 각주에 따르면 ORB-SLAM과 ORB-SLAM-VI의 값은 raw ground truth와 keyframe trajectory로 계산한 것이고, BASALT는 keyframe trajectory를 씁니다. VINS-Mono와 stereo-inertial VINS-Fusion의 값은 ORB-SLAM3 저자들이 기본 설정으로 직접 돌려 얻었고, MSCKF, OKVIS, ROVIO는 제3의 논문에서 가져왔습니다. 큰 차이는 믿어도 되지만 몇 mm 차이는 그렇지 않습니다.
- **Mid-term association의 효과는 loop가 없어도 나타납니다.** Monocular-inertial 결과는 single-session에서 VINS-Mono보다 2.6배(0.043 대 0.110 m), multi-session에서 3.2배(0.065 대 0.210 m) 정확합니다.
- **IMU로 얻는 것은 정확도보다 강건성입니다.** Figure 4에서 보이듯, IMU를 쓰면 어떤 sequence의 어떤 실행에서도 빨간 칸이 나오지 않습니다. 평균 정확도는 monocular(0.041 m, 실패 하나)와 monocular-inertial(0.043 m)이 거의 같습니다.
- **작은 불일치가 하나 있습니다.** 본문은 stereo-inertial이 monocular-inertial보다 덜 정확한 경우가 "Machine Hall sequence 두 개"라고 적습니다. Table II에서 우리가 찾은 것은 MH05 하나뿐입니다(0.082 대 0.057 m). 저자들이 추측한 원인은 장면이 깊어서 stereo triangulation이, 따라서 scale이 덜 정확해진다는 것입니다.
- **Room에서 monocular가 stereo보다 좋아 보이는 것은 착시입니다.** Room 표에서 monocular(0.039 m)가 stereo(0.068 m)보다 좋아 보입니다. 논문의 설명은 이렇습니다. Monocular는 7자유도로(scale을 자유롭게 두고) 정렬하고 stereo는 6자유도로 정렬하므로, monocular 숫자에는 scale 오차가 드러나지 않습니다.
- **야외에서는 여전히 odometry 수준입니다.** 가까운 feature가 부족하면 scale과 accelerometer bias가 drift하고 오차가 10–70 m에 이릅니다. 저자들은 야외에서 20 m보다 먼 점을 버려야 했습니다. Fisheye에 크게 잡히는 구름이 천천히 움직이면서 drift를 만들기 때문입니다. 본문은 ORB-SLAM3가 "outdoor sequence에서 가장 좋은 시스템"이라고 적지만, Table III에서 stereo-inertial 모드가 1등인 것은 여덟 개 중 다섯 개입니다(outdoors5와 outdoors7은 BASALT가 더 좋고, outdoors3은 OKVIS, ROVIO, BASALT가 모두 더 좋습니다).
- **Multi-session이 가장 도움이 되는 곳도 야외입니다.** magistrale2를 먼저 처리한 뒤 outdoors1을 처리하면 약 60 m이던 drift가 크게 줄어듭니다(Figure 6). EuRoC에서는 이전 session의 지도가 있으면 순수 visual 모드도 어려운 V103과 V203을 처리합니다. Figure 5에서는 작은 room sequence가 긴 sequence에 없던 loop closure를 제공합니다.
- **속도.** Tracking은 프레임당 22–33 ms(초당 30–40프레임)이고 mapping은 초당 keyframe 3–6개를 처리합니다. IMU가 있으면 pose 예측이 거의 공짜가 됩니다(1.87 ms 대 0.09 ms). Place recognition은 Table VII에서 keyframe당 평균 3.5–5.9 ms이고(본문은 "10 ms"라고 반올림해 적습니다), merge는 120–290 ms, loop 뒤의 full BA는 별도 thread에서 1–4 s가 걸립니다. IMU가 있을 때는 sequence 세 개를 잇는 데 필요한 merge 두 번만 일어났고, visual 모드에서는 tracking도 놓쳤기 때문에 네다섯 번이 필요했습니다.

## 한계

- **가장 큰 실패 원인은 texture가 부족한 환경입니다.** 저자들이 직접 밝힌 내용입니다. 무늬 없는 벽이나 어두운 장면에서는 ORB feature가 너무 적게 잡힙니다. TUM-VI의 어두운 slides sequence 세 개 중 두 개에서는 Lucas-Kanade로 추적하는 시스템(VINS-Mono, BASALT)이 더 정확했습니다.
- **느리고 평탄한 움직임.** 논문은 "움직임이 느리거나, 평지를 달리는 차처럼 roll과 pitch 회전이 없는 경우에는 IMU 초기화가 어려울 수 있다"고 적고, 가능하면 stereo를 쓰라고 권합니다.
- **탐색 중의 순수 회전.** Monocular-inertial 모드에서는 depth를 추정할 수 없습니다.
- **Static world 가정.** 움직이는 물체는 outlier로 걸러 내는 것 말고는 따로 다루지 않습니다(우리가 보기에 그렇습니다).
- **평가 범위.** 드론과 손에 든 장비로 찍은 데이터뿐입니다. 차량 데이터도, 카메라가 세 대 이상인 장비도 없습니다. 새 place recognition만의 효과를 따로 보여 주는 ablation이 없고(이 방법의 precision이나 recall을 측정한 값이 없습니다), 실행 시간을 다른 시스템과 비교하지도 않습니다. 저자들은 그 비교가 이 논문의 범위를 넘는다고 적습니다.
- **Threshold 값이 나와 있지 않습니다.** Hamming distance, RANSAC 득표 수, inlier 수, roll과 pitch 검사, full BA를 생략하는 keyframe 수에 대해 논문은 "threshold"라고만 적습니다. 값은 코드에 있습니다.
- **큰 지도.** Visual-inertial 모드에서는 keyframe 수가 기준을 넘으면 loop 뒤의 full BA를 생략합니다. 아주 큰 지도는 pose-graph optimization에 의존하게 됩니다.
- **초기화의 근거는 다른 논문에 있습니다.** "2 s에 5%"라는 주장은 저자들의 이전 논문 실험에 근거합니다. 이 논문에는 최종 scale 오차만 나옵니다.

## 궁금할 만한 질문

**Q. VINS-Mono도 loop를 닫는데, 왜 loop가 없는 sequence에서도 ORB-SLAM3가 더 정확한가요?**
Mid-term data association 때문입니다. VINS-Mono는 BASALT, Kimera와 마찬가지로 visual-inertial odometry에 loop closing을 붙인 구조입니다. Loop가 잡히는 순간을 빼면 최근 window 안의 점만 씁니다. ORB-SLAM3는 매 프레임을 카메라 근처의 모든 map point와 대응시키고, 아무리 오래된 점이라도 그 관측을 BA에 넣습니다. 논문은 이것과 빠른 초기화를 "더 나은 정확도의 핵심"으로 꼽습니다. 다만 이것은 저자들의 설명이고, mid-term matching을 끄고 비교한 ablation은 없습니다.

**Q. Scale을 명시적인 변수로 두면 왜 도움이 되나요?**
논문은 scale을 명시적으로 표현하면 훨씬 빨리 수렴한다는 사실을 이전 연구를 인용해 말할 뿐 더 설명하지 않습니다. 우리의 해석은 이렇습니다. 일반적인 BA에서는 scale이 모든 pose와 모든 점에 퍼져 있어서, scale을 바꾸려면 변수 수천 개를 한 방향으로 맞춰 움직여야 하고 solver가 거기에 느리게 도달합니다. Trajectory를 얼리고 숫자 s 하나만 두면 IMU residual이 그 숫자를 직접 당깁니다.

**Q. 평지를 달리는 차에서는 왜 IMU 초기화가 어렵나요?**
논문은 사실("움직임이 느리거나 roll, pitch 회전이 없는 경우")만 적고 이유는 설명하지 않습니다. 우리의 해석은 이렇습니다. Scale은 IMU가 본 가속도와 visual trajectory의 가속도를 비교해서 얻으므로, 일정한 속도로 달리면 정보가 거의 없습니다. 또 accelerometer bias와 중력을 분리하려면 센서가 기울어져야 하는데, 평평한 바닥 위의 차는 기울지 않습니다. 논문이 제시하는 대책은 10 s마다 하는 scale과 중력 보정, 그리고 가능하면 stereo를 쓰는 것입니다.

**Q. 새 place recognition이 loop를 더 일찍 받아들인다면 precision 100%는 어떻게 유지하나요?**
기하학적 검증을 여러 겹 쌓습니다. 충분한 표를 얻어야 하는 RANSAC 정렬, 더 좁은 window로 한 번 더 하는 guided matching, covisible keyframe 세 개의 일치, 그리고 IMU가 있으면 roll과 pitch가 작은지까지 확인합니다. 논문은 이 절차가 "precision 100%를 달성하기 위한 것"이라고 말하지만, 새 방법의 precision이나 recall을 측정한 값은 보고하지 않습니다. 주차장처럼 반복 구조가 많은 곳에서는 직접 시험해 봐야 할 주장입니다.

**Q. 새 지도를 시작하면 이전 지도는 버려지나요?**
아닙니다. Non-active map으로 Atlas에 남고, 그 keyframe들도 공유 DBoW2 database에 남습니다. Active map에 새 keyframe이 생길 때마다 모든 지도와 대조합니다. 대응을 찾으면 active map을 이전 지도의 좌표계로 변환하고 둘을 합칩니다. 어제 session에서 만든 지도도 같은 방식으로 처리합니다.

**Q. 어떤 센서 구성을 써야 하나요?**
논문의 답은 분명합니다. "Stereo-inertial SLAM이 가장 강건하고 정확한 해법"이고, IMU가 있으면 IMU 주기로 pose를 얻을 수 있습니다. Stereo 카메라가 너무 크거나 비싸면 monocular-inertial을 써도 잃는 것이 많지 않습니다. 움직임이 느리거나 평탄하면 stereo가 낫습니다. 실제 scale이 필요한 순수 monocular에 대해서는 영상 한 장으로 depth를 추정하는 network가 유망하다고 하되, network를 학습한 것과 비슷한 환경이라는 조건을 답니다.

**Q. 직접 돌리려면 무엇이 필요한가요?**
Calibration된 카메라(pinhole 또는 Kannala-Brandt fisheye), inertial 모드라면 카메라-IMU 변환과 노이즈 파라미터를 아는 IMU, DBoW2용 ORB vocabulary, 그리고 데스크톱급 CPU입니다. GPU는 쓰지 않습니다. 752×480 해상도에서 tracking thread는 논문의 컴퓨터 기준 프레임당 22–33 ms가 걸립니다.

## 실전 관점

**주차 스택에서의 위치.** 주차장 localization에서 카메라 쪽 baseline입니다. Atlas는 automated valet parking과 잘 맞습니다. 주차장 지도를 한 번 만들어 저장해 두고, 이후 방문할 때마다 relocalization하고 지도를 합치면 됩니다. 차의 pose가 들어 있는 재사용 가능한 지도는 TargetTree-RRT\* 같은 주차 planner에 필요한 입력이기도 합니다.

**실제 차에서 문제가 될 부분.**

- **평탄한 바닥에서의 IMU 초기화.** 논문이 이 경우를 직접 언급합니다. Wheel odometry는 처음 1 m부터 metric scale을 주므로 inertial-only 단계를 대신할 수 있습니다.
- **AVM fisheye 네 대.** Fisheye 원본 영상은 지원합니다. "변환이 알려진 카메라 두 대"라는 설계는 multi-camera 장비로 확장할 여지를 줍니다. 하지만 서로 거의 겹치지 않고 바깥을 향하는 카메라 네 대는 지금 코드로는 지원되지 않습니다. 합성한 top view 영상으로 하는 SLAM은 또 다른 문제이고, weighted GICP 기반 AVM SLAM 논문(Sensors 2023)이 다루는 쪽입니다.
- **반복되는 기둥과 주차선.** DBoW2 후보들이 서로 비슷하게 보일 것입니다. 기하학적 검증과 중력 검증이 도움이 되겠지만, 주차장에서도 precision 100%가 유지되는지는 확인된 적이 없습니다. 특히 중력 검증은 여기서 약합니다. 평평한 주차장의 두 통로는 roll과 pitch가 똑같습니다.
- **어두운 조명과 무늬 없는 벽.** 논문이 꼽은 가장 큰 실패 원인인데 주차장에는 둘 다 많습니다.
- **움직이는 차와 보행자.** 잘해야 outlier로 처리됩니다.

**일주일 안에 해 볼 실험.** 전방 fisheye 원본 영상과 IMU로 monocular-inertial ORB-SLAM3를 돌리며 주차장을 두 바퀴 돕니다. IMU 초기화에 걸린 시간, wheel odometry와 비교한 scale 오차, tracking을 놓친 횟수, 틀린 place recognition 횟수를 기록합니다. 그런 다음 두 번째 바퀴를 두 번째 session으로 돌려 Atlas가 지도를 합치는지 확인합니다.

**논문 아이디어.** 주차장의 AVM fisheye를 위한 wheel 기반 초기화와 multi-session Atlas입니다. 첫날부터 바퀴에서 metric scale을 얻고, 방문할 때마다 지도를 합치며, 주차 planner를 붙여 주차 정확도로 평가합니다. 논문의 구조로 말하면 inertial-only 단계의 미지수 s를 wheel odometry factor로 대체하는 것입니다.

**2026년의 독자가 가져갈 것.** 코드보다 오래 남은 생각이 두 가지 있습니다. 하나는 SLAM과 odometry를 가르는 것이 mid-term data association이라는 점입니다. 다른 하나는 "놓치면 새 지도를 시작하고 나중에 합친다"가 실패를 견디는 올바른 방법이라는 점입니다. DROID-SLAM 같은 학습 기반 시스템이 강건성에서는 앞서지만 대개 GPU가 필요하고, ORB-SLAM3는 CPU에서 돕니다. 지금도 넘어서야 할 baseline입니다.

## 용어 정리

- **Bundle adjustment (BA)**: reprojection error를 최소화하도록 카메라 pose와 3D 점을 함께 최적화하는 것.
- **Data association**: 어떤 관측들이 같은 3D 점인지 정하는 일. 최근 몇 초(short-term), local map(mid-term), 다시 방문한 장소(long-term), 다른 지도(multi-map)로 나뉩니다.
- **Atlas**: 서로 연결되지 않은 지도들의 집합. 하나가 active map이고, 공통 영역을 찾으면 합칩니다.
- **IMU preintegration**: 두 keyframe 사이의 IMU 측정값 전체를 상대 움직임 측정값 하나로 요약하는 것.
- **Mature map**: 5 s와 15 s 시점의 BA를 거쳐 scale, 중력, IMU 파라미터가 정확하다고 보는 visual-inertial 지도.
- **Sim(3) / SE(3)**: scale factor가 있는 / 없는 강체 변환(7 / 6자유도).
- **Welding BA**: merge나 loop의 양쪽에 있는 keyframe들을 대상으로 하는 local BA.
- **RMS ATE**: 추정 trajectory를 ground truth에 정렬한 뒤의 위치 오차를 RMS로 나타낸 값.
