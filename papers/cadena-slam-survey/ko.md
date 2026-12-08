> **TL;DR** 잘 알려진 SLAM 연구자 여덟 명이 지금의 SLAM 시스템이 어떻게 생겼는지 정리한 논문입니다. 센서 데이터를 측정값으로 바꾸는 front-end가 있고, factor graph 위에서 가장 그럴듯한 trajectory와 지도를 찾는 back-end가 있습니다. 이어서 이 분야를 성숙한 부분과 아직 남은 부분으로 나눕니다. 결론은 이렇습니다. 2D 실내 로봇이 10 cm보다 좋은 정확도로 지도를 만드는 일은 거의 풀렸지만, 강건하고 오래 동작하며 과제에 맞춰 움직이는 SLAM은 풀리지 않았습니다.

> **고전인 이유:** 이 분야가 함께 쓰는 용어를 정리한 논문입니다. Front-end와 back-end, short-term과 long-term data association, "SLAM은 factor graph 위의 MAP 추정"이라는 관점, 그리고 미해결 문제 목록은 이후 10년 동안 나온 robust SLAM 논문의 출발점이 되었습니다.

| 한눈에 보기 | |
|---|---|
| **과제** | Survey이자 position paper입니다. 현대 SLAM 시스템의 구조를 정리하고, 강건성, 확장성, 지도 표현, 이론, active SLAM, 새로운 센서와 학습에서 무엇이 남았는지 짚습니다 |
| **입력 → 출력** | 논문이 설명하는 시스템은 카메라, laser, IMU, 바퀴 데이터를 받아 로봇의 trajectory와 지도를 냅니다 |
| **핵심 아이디어** | 모든 SLAM 시스템은 센서마다 다른 front-end(feature와 data association)와 센서와 무관한 back-end(factor graph 위의 MAP 추정)로 이루어집니다. "SLAM은 풀렸는가?"는 로봇 / 환경 / 성능 요구 조합을 정해야만 답할 수 있습니다 |
| **실험 환경** | Survey이므로 실험이 없습니다 |
| **대표 결과** | 판정입니다. 10 cm 미만 정확도의 2D 실내 laser 지도 작성은 "거의 풀렸고", 학문적 과제로서 "SLAM은 풀리지 않았습니다" |
| **코드** | 없습니다(survey). BibTeX 참고문헌 목록과 SLAM 데이터셋 표가 https://slam-future.github.io/ 에 있습니다 |

## 왜 이 논문인가

차가 지하 주차장에 들어가는 장면을 떠올려 봅시다. GNSS는 끊깁니다. 한 바퀴 돌고 나면 wheel odometry는 차가 실제보다 1 m 더 동쪽에 있다고 말합니다. 기둥은 전부 똑같이 생겼습니다. 이 문제들을 소프트웨어의 어느 부분이 각각 해결해야 할까요?

이 survey가 답하는 것이 바로 그런 질문입니다. 새 방법을 제안하지 않고 분야 전체의 지도를 그립니다. 어느 블록이 무슨 일을 하는지, 어떤 문제에 좋은 답이 있는지를 보여 줍니다. Planning을 하다가 SLAM으로 넘어오는 연구자라면 개별 시스템보다 이 논문을 먼저 읽는 것이 좋습니다. ORB-SLAM3, LIO-SAM, FAST-LIO2, KISS-ICP 모두 이 논문의 구조도 어딘가에 자리가 있기 때문입니다.

학회 복도에서 자주 오가는 두 질문에도 답합니다. "로봇에 정말 SLAM이 필요한가?"와 "SLAM은 이미 풀린 문제 아닌가?"입니다.

이 논문은 RSS 2015(로마)에서 열린 workshop "The Problem of Mobile Sensors: Setting future goals and indicators of progress for SLAM"에서 출발했습니다. 저자들은 "커뮤니티 일부"의 관점이라고 밝히고, SLAM을 쓰는 사람을 위한 position paper이자 tutorial로 쓰이기를 바란다고 적습니다.

## 먼저 알아둘 것

다섯 가지만 알면 됩니다.

- **Pose, odometry (주행 거리 추정), drift.** Pose는 위치와 방향을 합친 것입니다. Odometry는 작은 움직임(바퀴 회전, 프레임 사이의 카메라 움직임)을 계속 더해서 pose를 추정합니다. 매 단계에 작은 오차가 있고 이 오차가 쌓입니다. 이렇게 커지는 오차를 drift라고 합니다. 논문은 바퀴 encoder만 쓰면 몇 미터만 가도 추정값을 쓸 수 없게 된다고 적습니다.
- **Loop closure (루프 폐합).** 로봇이 전에 왔던 곳을 알아보면 "지금"과 "그때"를 잇는 측정값이 하나 생깁니다. 이 연결이 있어야 쌓인 drift를 없앨 수 있습니다. 논문 표현대로 loop closure를 포기하면 SLAM은 odometry가 됩니다.
- **Data association (데이터 연관).** 어떤 측정값이 무엇에 대한 것인지 정하는 일입니다. "영상의 이 코너는 한 프레임 전에 본 3D 점이다", "이 scan은 10분 전에 지나간 통로다" 같은 판단입니다. 이 판단이 틀린 측정값을 outlier (이상치)라고 하고, false positive에 해당합니다. 반대로 맞는 측정값을 버리는 것은 false negative입니다. 더 안전하지만 쓰는 데이터가 줄어 추정 정확도가 떨어집니다.
- **Prior, likelihood, posterior, 그리고 least squares (최소제곱).** Likelihood는 상태가 어떤 값일 때 지금의 측정값이 나올 확률입니다. Prior는 측정하기 전에 알고 있던 것입니다. Posterior는 둘을 합친 것으로, 측정 후에 각 상태가 얼마나 그럴듯한지를 나타냅니다. 모든 센서 오차가 Gaussian(퍼진 정도 σ가 알려진 종 모양 분포)이면 "가장 그럴듯한 상태"는 "어긋난 정도의 제곱을 σ²로 나눈 값의 합이 가장 작은 상태"가 됩니다. 이것이 least squares이고, 어긋난 정도를 residual이라고 부릅니다.
- **Convex와 nonconvex.** Convex한 cost는 그릇 하나처럼 생겨서, 어디서 출발하든 내리막을 따라가면 최적해에 도착합니다. Nonconvex한 cost에는 골짜기가 여러 개 있습니다. 반복 solver는 초기값에서 가장 가까운 골짜기로 내려가는데, 그곳이 틀린 골짜기(local minimum)일 수 있습니다. 논문은 SLAM이 nonconvex 문제라고 분명히 적습니다.

## 문제

SLAM은 두 가지를 동시에 추정합니다. 로봇의 상태(pose, 그리고 보통 속도, 센서 bias, calibration까지)와 환경 모델, 즉 지도입니다. 지도의 쓸모는 두 가지입니다. 먼저 path planning이나 사람에게 보여 줄 화면 같은 다른 모듈에 지도가 필요합니다. 또 지도가 있으면 오차가 한없이 커지지 않습니다. 아는 곳을 다시 지나면서 drift를 되돌릴 수 있기 때문입니다.

SLAM은 사전 지도도 외부 기준도 없을 때 필요합니다. Landmark 위치를 미리 안다면(공장 바닥의 beacon, 또는 논문이 "위치가 알려진 움직이는 beacon"이라고 부르는 GPS 위성) localization만으로 충분합니다. SLAM이 실내 로봇과 함께 주목받은 이유가 여기에 있습니다. 실내에는 GPS가 없습니다.

저자들은 SLAM의 30년을 세 시대로 나눕니다.

| 시대 | 기간 | 다룬 내용 |
|---|---|---|
| 고전 시대 | 1986–2004 | EKF, Rao-Blackwellised particle filter, maximum likelihood 같은 확률적 정식화가 나왔습니다. 효율과 강건한 data association이라는 기본 과제도 이때 드러났습니다. |
| 알고리즘 분석 시대 | 2004–2015 | Observability, 수렴성, consistency를 연구했습니다. Sparsity의 역할을 이해했고 주요 오픈소스 라이브러리가 나왔습니다. |
| Robust-perception 시대 | 현재 | 로봇의 자원 안에서, 장면을 이해하면서, 오랫동안 믿을 만하게 동작하게 만드는 것이 목표입니다. |

이 논문이 다루는 문제는 질문 자체가 바뀌었다는 점입니다. 앞의 두 시대는 "trajectory와 지도를 추정할 수 있는가?"를 물었습니다. 조건이 좋으면 답은 "그렇다"입니다. 하지만 2016년의 시스템은 움직임이나 장면이 어려우면(빠른 움직임, 움직이는 물체가 많은 환경) "쉽게 실패하게 만들 수 있고", 빠른 closed-loop 제어에 쓸 고속 추정처럼 엄격한 요구를 맞추지 못하는 경우가 많습니다.

**SLAM은 풀렸는가?** 저자들은 **로봇 / 환경 / 성능 요구** 조합을 정해야만 이 질문이 의미를 갖는다고 말합니다.

| 항목 | 정해야 하는 것 |
|---|---|
| 로봇 | 움직임의 종류(동역학, 최고 속도), 센서(해상도, sampling rate), 탑재 컴퓨터의 계산 능력 |
| 환경 | 2D인지 3D인지, 자연 landmark인지 인공 landmark인지, 움직이는 것이 얼마나 있는지, 대칭이 얼마나 많고 perceptual aliasing(서로 다른 장소가 똑같아 보이는 현상) 위험이 큰지 |
| 성능 요구 | Pose 정확도, 지도의 종류와 정확도, 성공률, 지연 시간, 최대 운용 시간, 최대 지도 크기 |

이 표에서 눈여겨볼 점이 두 가지 있습니다. 첫째, perceptual aliasing은 센서와 장소의 조합에 따라 달라집니다. 2D laser scanner에는 똑같아 보이는 두 방을 카메라는 구별할 수 있습니다. 둘째, "성공률"은 정확도 기준을 만족한 시험의 비율로 정의됩니다. 강건성이 나중에 덧붙이는 항목이 아니라 요구 사양의 일부라는 뜻입니다.

바퀴 encoder와 laser scanner를 단 2D 실내 로봇이 10 cm보다 좋은 정확도와 낮은 실패율로 지도를 만드는 일은 "거의 풀렸다"고 봅니다(논문은 산업 제품인 Kuka Navigation Solution을 예로 듭니다). 느리게 움직이는 로봇의 vision 기반 SLAM과 visual-inertial odometry도 성숙했다고 봅니다. 나머지 조합은 대부분 그렇지 않습니다.

## 핵심 아이디어

지금은 누구나 인용하는 세 가지 생각이 이 논문에 들어 있습니다.

**1. 구조는 하나, front-end와 back-end입니다.** Front-end는 센서마다 다릅니다. 영상이나 scan을 추상적인 측정값으로 바꾸고 무엇이 무엇과 대응하는지 정합니다. Back-end는 센서와 무관합니다. 그 측정값으로 가장 그럴듯한 trajectory와 지도를 계산합니다.

**2. 정식화도 하나, factor graph 위의 MAP 추정입니다.** Back-end는 정해진 형태의 최적화 문제이고, 논문은 이를 "사실상의 표준 정식화"라고 부릅니다.

**3. 과제 목록도 하나, robust-perception 시대입니다.** 이제 SLAM 시스템은 네 가지 요구를 만족해야 합니다.

| 요구 | 뜻 |
|---|---|
| 강건한 성능 | 여러 환경에서 오랫동안 낮은 실패율로 동작하고, fail-safe 장치와 파라미터 자동 튜닝을 갖춥니다 |
| 높은 수준의 이해 | 점과 면을 넘어 고수준 기하 구조, 의미, 물리, affordance까지 파악합니다 |
| 자원 인식 | 쓸 수 있는 센서와 계산 자원에 맞춰 계산량을 조절합니다 |
| 과제 중심 인식 | 과제에 필요한 정보만 남기고 나머지는 걸러 내며, 지도의 복잡도도 과제에 맞춥니다 |

**비유.** GPS 없이 지도를 그리며 걷는 등산객을 생각해 봅시다. 걸음 수를 세는 것이 odometry입니다. 100 m까지는 괜찮지만 10 km를 걸으면 쓸모가 없어집니다. 등산객의 눈이 front-end입니다. "저건 아침에 지나간 그 약수터다"라고 알아봅니다. 지도를 고쳐 그리는 일이 back-end입니다. 약수터를 두 번 지난 지점이 한곳에 겹치도록, 그러면서 걸음 수 기록은 가능한 한 덜 고치도록 지도 전체를 조정합니다. 비슷하게 생긴 약수터 둘을 헷갈리면 고쳐 그린 지도는 크게 틀어집니다. 이 실수가 perceptual aliasing입니다.

**로봇에 SLAM이 필요한가?** 논문은 세 가지로 답하고, Figure 1이 두 번째 답을 보여 줍니다.

![Figure 1. 왼쪽: odometry만으로 만든 지도입니다. A에서 B까지 이어지는 긴 복도 하나와 같아서 자기 자신과 만나지 않고, 실제로는 가까운 B와 C가 멀리 떨어져 있습니다. 오른쪽: SLAM으로 만든 지도입니다. Loop closure 덕분에 실제 구조(블록 두 개)와 B, C 사이의 지름길이 드러납니다. (논문 그림)](fig1.jpg)

1. **Odometry는 모듈 하나를 끈 SLAM입니다.** 요즘 visual-inertial odometry의 drift는 이동 거리의 0.5%보다 작습니다. 하지만 이 기술 자체가 SLAM 연구에서 나왔습니다. Loop closure(place recognition) 모듈을 끈 축소판 SLAM이 바로 visual-inertial odometry입니다.
2. **실제 topology는 loop closure가 있어야 알 수 있습니다.** Loop closure가 없으면 로봇은 세상을 "끝없는 복도"로 이해합니다(Figure 1 왼쪽). Loop closure가 있으면 그 복도가 자기 자신과 만나고 B와 C가 이웃이라는 것을 알게 됩니다(Figure 1 오른쪽). 그렇다면 metric 지도를 버리고 place recognition만 하면 되지 않을까요? 그렇지 않습니다. Metric 지도가 있으면 place recognition이 더 쉽고 강건해집니다. 어디서 loop closure가 나올 법한지 알 수 있고, 맞지 않는 대응은 버릴 수 있기 때문입니다. 논문은 이를 "잘못된 data association과 perceptual aliasing을 막는 자연스러운 방어 수단"이라고 부릅니다.
3. **전역적으로 일관된 지도가 꼭 필요한 과제가 많습니다.** 탐사한 뒤 사람에게 지도를 보고하는 일, 건물이나 다리의 구조물 점검이 그렇습니다.

| 이전의 흔한 생각 | 이 survey의 입장 |
|---|---|
| "SLAM은 풀렸다." | 일부 로봇 / 환경 / 성능 조합에서만 그렇습니다. |
| "Odometry가 좋으면 SLAM은 필요 없다." | Odometry로는 topology를 알 수 없고 오차도 계속 커집니다. |
| "Robust SLAM은 outlier 필터만 잘 만들면 된다." | Fail-safe하면서 실패를 스스로 아는 시스템은 아직 없습니다. Front-end와 back-end를 더 긴밀하게 묶어야 하는데, 그 방법은 아직 아무도 모릅니다. |

## 작동 방식

Survey가 그리는 현대 SLAM 시스템은 다음과 같습니다. Survey 논문이므로 아래의 각 단계는 시스템의 블록 하나를 설명하고, 이어서 그 블록에서 무엇이 풀렸고 무엇이 남았는지를 정리합니다.

```flow
1. 센서 데이터 | 카메라 영상, laser scan, IMU, 바퀴 측정값이 들어옵니다.
2. Feature 추출 (front-end) | 원본 데이터를 모델링하기 쉬운 것으로 줄입니다. 예를 들면 눈에 띄는 점들의 픽셀 위치입니다.
3. Short-term data association | Feature를 프레임에서 다음 프레임으로 추적합니다. Odometry에 해당하는 부분입니다.
4. Long-term data association | Place recognition이 loop closure 후보를 내고, 기하학적 검증으로 확인합니다.
5. MAP 추정 (back-end) | 모든 pose와 landmark에 대한 sparse한 비선형 최소제곱 문제를 풉니다.
6. Feedback | 추정 결과를 front-end로 돌려보내 다음 loop closure를 찾고 검증하는 데 씁니다.
7. 지도 | 출력은 trajectory와 지도입니다. 지도는 sparse한 점일 수도, dense한 표면일 수도, 의미가 붙은 물체일 수도 있습니다.
```

![Figure 2. 표준 구조입니다. 왼쪽은 센서 데이터입니다(카메라와 IMU가 그려져 있습니다). 빨간 상자가 front-end이고, 위에 feature 추출, 아래에 data association이 있습니다. Data association은 short-term(feature tracking)과 long-term(loop closure)으로 나뉩니다. 초록 상자가 back-end, 즉 MAP 추정입니다. 오른쪽이 SLAM 추정 결과입니다. 아래쪽 파란 화살표는 back-end에서 front-end로 돌아가는 feedback입니다. (논문 그림)](fig2.jpg)

### 1단계: 센서 데이터

**입력**은 실제 세계이고, **출력**은 영상, laser scan, 관성 측정값, 바퀴 회전 같은 원본 데이터입니다.

Survey는 센서를 주어진 조건이 아니라 문제의 일부로 다룹니다. SLAM의 발전은 새 센서가 이끈 경우가 많았습니다. 2D laser range finder 덕분에 아주 강건한 시스템이 가능해졌고, 3D lidar는 자율주행차를 이끈 주된 동력입니다. IX장은 덜 흔한 센서 세 가지를 소개합니다.

| 센서 | 원리 | SLAM에서의 의미 |
|---|---|---|
| Range(depth) camera | 스스로 빛을 쏩니다. Structured light 방식은 투사한 패턴을 삼각측량하고, time-of-flight(ToF) 방식은 빛이 돌아오는 시간을 잽니다. | 어둡거나 texture가 없는 장면에서도 동작합니다. ToF의 거리 정확도가 가장 높습니다(수 미터 거리에서 sub-millimeter). 한계는 최대 거리와 햇빛 간섭입니다. |
| Light-field camera | Micro lens 배열로 빛의 세기와 함께 방향까지 기록합니다. | 한 번 찍어 depth를 얻고, motion 추정을 선형 문제로 쓸 수 있습니다. 아직 해상도가 낮습니다(1 MP 미만). |
| Event camera | 각 픽셀이 자기 밝기가 변한 순간에 그 변화만 내보냅니다. | 지연 1 ms, update rate 최대 1 MHz, dynamic range 최대 140 dB(일반 카메라는 60–70 dB), 소비 전력 20 mW(일반 카메라는 1.5 W). 빠른 움직임과 명암 차가 큰 장면에 맞습니다. |

Event camera에는 새 알고리즘이 필요합니다. 프레임 기반 computer vision은 event의 흐름에 그대로 쓸 수 없습니다. Event 하나에는 상태를 추정할 만큼의 정보가 없고, 카메라 한 대가 평균적으로 초당 약 100,000개의 event를 내므로 event마다 pose를 두는 것은 감당할 수 없습니다. 논문이 소개하는 해법은 continuous-time trajectory(부드러운 spline)를 event에 맞추는 것입니다.

Survey는 SLAM에서 거의 쓰이지 않은 센서도 나열합니다. 촉각, 후각, 소리, 자기장, 열, WiFi 신호입니다. "어떤 센서가 가장 좋은가?"에 대해서는 센서와 알고리즘 조합을 고르는 일반적인 방법을 아직 아무도 모른다고 답합니다. 인용된 한 연구는 필요에 따라 켜고 끄는 여러 센서를 쓰는 설계가 최선일 수 있다고 봅니다.

### 2단계: Feature 추출 (front-end)

**입력**은 원본 센서 데이터이고, **출력**은 back-end가 모델링할 수 있는 소수의 측정값입니다.

이 단계는 왜 필요할까요? Back-end(5단계)는 각 측정값을 상태의 알려진 함수로 써야 합니다. 원본 데이터로는 그것이 너무 어렵습니다. 모든 픽셀의 밝기를 카메라 pose와 일반적인 지도의 함수로 쓸 수 있는 사람은 없고, laser 빔 하나에서도 같은 어려움이 생깁니다. 일반적이면서 다룰 수 있는 지도 표현이 없다는 것이 근본 원인입니다.

그래서 front-end는 **feature**를 뽑습니다. 모델링하기 쉬운 몇 가지만 남기는 것입니다. Vision 기반 SLAM에서는 구별하기 쉬운 점 몇 개의 픽셀 위치가 feature입니다. "이 3D 점은 이 픽셀에 투영되어야 한다"는 단순한 함수이고, back-end가 받는 것이 바로 이것입니다.

Front-end의 일은 두 가지 더 있습니다. 각 측정값을 맞는 변수에 연결합니다(data association, 3단계와 4단계). 그리고 optimizer에 넘길 **초기값**을 만듭니다. Monocular SLAM에서 새 landmark를 여러 시점에서 삼각측량하는 것이 그 예입니다. 초기값은 생각보다 중요합니다. Back-end는 추측을 개선할 뿐, 아무것도 없는 상태에서 답을 찾지는 못하기 때문입니다(5단계 참고).

Front-end는 센서에 따라 달라집니다. 데이터의 종류가 바뀌면 무엇을 feature로 볼지도 바뀝니다. 카메라 시스템과 LiDAR 시스템이 가장 크게 갈리는 곳이 여기입니다.

### 3단계: Short-term data association

**입력**은 연속한 프레임의 feature이고, **출력**은 track입니다. 예를 들면 "프레임 t와 t+1의 이 두 픽셀 측정값은 같은 3D 점을 본 것이다"입니다.

Data association 가운데 쉬운 쪽입니다. 로봇의 움직임에 비해 센서가 빠르면 프레임 사이에 시점이 거의 변하지 않습니다. 그래서 시각 t+1의 feature는 시각 t의 위치 근처에 있고 생김새도 그대로입니다. Descriptor matching이나 optical flow로 안정적으로 추적할 수 있습니다.

Survey는 각주에서 깔끔한 결론을 냅니다. Short-term association이 long-term보다 훨씬 쉽고 믿을 만하다는 사실이 바로 odometry가 SLAM보다 단순한 이유라는 것입니다. Odometry 시스템은 이 단계만 씁니다.

### 4단계: Long-term data association (loop closure)

**입력**은 현재 측정값과 지금까지 본 모든 것이고, **출력**은 현재 pose를 지도의 오래된 부분과 잇는 loop closure 측정값입니다.

두 하위 단계로 이루어집니다.

- **Detection**은 대응 후보를 냅니다. 현재 영상을 지금까지 본 모든 feature와 비교하면 너무 느리므로 **bag-of-words**를 표준 도구로 씁니다. Feature descriptor 공간을 "visual word" 사전으로 나누고, 영상을 그 안에 들어 있는 단어 목록으로 바꾼 뒤, 단어 목록을 비교해 비슷한 영상을 찾습니다. Vocabulary tree를 쓰면 큰 데이터셋에서도 빠르게 찾을 수 있습니다. 이 방법은 한 번의 주행 안에서는 잘 동작하지만 조명이 크게 바뀌면 단어가 맞지 않아 실패합니다. 이후의 방법들은 영상 시퀀스를 통째로 맞추거나 한 장소의 여러 모습을 함께 저장합니다.
- **Validation**은 후보를 기하학적으로 확인합니다. 카메라에서는 RANSAC으로 대응점들이 하나의 강체 운동과 맞는지 봅니다. Laser에서는 scan matching의 residual이 얼마나 작은지 봅니다.

**강건성이 여기서 갈립니다.** Survey는 perceptual aliasing이 있으면 "틀린 loop closure가 back-end로 들어가는 것은 피할 수 없다"고 말합니다. 틀린 loop closure 하나가 추정을 크게 망가뜨릴 수 있습니다. Back-end 쪽 방어 수단은 두 부류입니다.

| 방어 수단 | 동작 시점 | 판단 방법 |
|---|---|---|
| Robust back-end | 최적화 도중 | Residual이 계속 큰 loop closure의 가중치를 낮추거나 끕니다 |
| 사전 검사 | 최적화 전 | Odometry가 뒷받침하지 않는 loop closure를 버립니다 |

Survey는 이들의 한계를 숨기지 않습니다. Robust 기법은 거의 모두 nonconvex cost를 반복 최적화합니다. 그래서 (1) outlier를 걸러 낼 수 있는지가 초기값에 달려 있고, (2) 시스템이 본질적으로 취약합니다. Outlier 하나를 받아들이면 추정이 나빠지고, 그러면 다음 outlier를 알아보기가 더 어려워집니다. 그 결과 잘못된 linearization point에 빠지고, 특히 incremental하게 도는 시스템에서는 거기서 회복하기가 "쉽지 않습니다".

**동적인 장면**은 두 종류의 association을 모두 흔듭니다. 대부분의 방법은 static world를 가정합니다. Landmark가 움직이지 않는다는 가정입니다. 작은 공간에서 짧게 한 번 도는 동안에는 맞지만, 시간이 길어지고 공간이 넓어지면 깨집니다. 시스템은 움직이는 것을 감지해서 버리거나 추적해야 하고, 영구적인 변화를 모델링해서 지도를 언제 어떻게 갱신할지 정해야 합니다. 기존 시스템은 같은 장소의 지도를 시간대별로 여러 개 두거나, 시간에 따라 변하는 파라미터를 가진 지도 하나를 씁니다.

**Survey가 꼽은 강건성의 미해결 문제는 다음과 같습니다.**

- **Fail-safe SLAM과 복구.** 시스템이 outlier나 degeneracy로 곧 실패할 것을 스스로 알고 복구해야 합니다. "기존 SLAM 기법 가운데 이 기능을 제공하는 것은 없습니다."
- **하드웨어 고장에 대한 강건성.** 센서 성능이 떨어지면 실제 노이즈가 back-end의 noise model과 맞지 않게 됩니다. 성능 저하를 어떻게 감지하고 covariance와 bias를 어떻게 조정할까요? 센서끼리 말이 다를 때는 어떻게 할까요? 논문은 자율주행차에서 이 문제가 결정적이라고 적습니다.
- **Metric relocalization.** Appearance 기반 방법은 낮과 밤, 계절 사이에서도 loop를 닫을 수 있지만 "같은 장소"라는 topological한 정보만 줍니다. Metric한 상대 pose를 얻으려면 여전히 feature descriptor가 필요한데, 그만큼 변화에 강하지 않습니다. 한 센서(3D lidar)로 지도를 만들고 다른 센서(카메라)로 localization하는 것도 유용한 방향으로 제시됩니다.
- **시간에 따라 변하고 변형되는 지도.** 큰 규모의 non-rigid 지도는 거의 연구되지 않았습니다.
- **파라미터 자동 튜닝.** Matching threshold, RANSAC 파라미터, factor를 추가하거나 loop closing을 시작하는 기준을 상황마다 손으로 맞춥니다. 논문은 이를 "수동 튜닝의 저주"라고 부릅니다.

### 5단계: MAP 추정 (back-end)

**입력**은 변수 몇 개에 연결된 측정값들과 초기값이고, **출력**은 모든 변수의 가장 그럴듯한 값입니다.

Survey의 수학적 핵심입니다. 식 네 개를 하나씩 따라가 볼 만합니다.

**준비.** 모르는 것 전부를 X라고 합시다. Trajectory 위의 로봇 pose, landmark 위치, 경우에 따라 calibration까지 포함합니다. 측정값은 m개이고 각각 다음과 같이 모델링합니다.

```
z_k = h_k(X_k) + ε_k
```

`z_k`는 측정된 값, `X_k`는 이 측정값과 관련된 일부 변수, `h_k`는 센서 모델(`X_k`가 참이라면 센서가 무엇을 읽어야 하는지 예측하는 함수), `ε_k`는 랜덤 노이즈입니다. Wheel odometry 측정값이라면 `X_k`는 연속한 pose 두 개이고 `h_k`는 "둘 사이의 움직임"입니다. 카메라 관측이라면 `X_k`는 pose 하나와 landmark 하나이고 `h_k`는 landmark를 영상에 투영하는 함수입니다.

**식 1: MAP 추정.**

```
X* = argmax p(X | Z) = argmax p(Z | X) · p(X)
```

모든 측정값 Z가 주어졌을 때 확률이 가장 높은 X를 고른다는 뜻입니다. Bayes 정리에 따라, 측정값을 가장 잘 설명하면서(`p(Z | X)`, likelihood) 미리 알던 것과도 맞는(`p(X)`, prior) X가 됩니다. MAP는 maximum a posteriori의 약자입니다. 사전 지식이 없으면 prior는 상수라서 빠지고, MAP는 maximum likelihood 추정이 됩니다.

**식 2: 곱으로 나뉩니다.**

```
X* = argmax p(X) · Π_k p(z_k | X_k)
```

측정 노이즈가 서로 독립이면 큰 likelihood는 측정값마다 하나씩인 작은 항들의 곱이 되고, 각 항은 변수 몇 개(`X_k`)에만 의존합니다. 이 항 하나하나를 **factor**라고 부릅니다. SLAM을 풀 수 있는 문제로 만드는 것이 이 단계입니다. 모든 변수가 한꺼번에 얽힌 항이 없기 때문입니다.

**식 3: Gaussian 노이즈를 가정합니다.**

```
p(z_k | X_k) ∝ exp( −½ · ‖h_k(X_k) − z_k‖²_Ωk )        여기서  ‖e‖²_Ω = eᵀ Ω e
```

예측 `h_k(X_k)`가 측정값 `z_k`에서 멀수록 그 측정값이 나올 확률이 낮다는 뜻입니다. `Ω_k`는 **information matrix**이고 노이즈 covariance의 역행렬입니다. 정밀한 센서는 covariance가 작으므로 Ω가 크고, 벌점이 가파르게 커집니다.

**식 4: 음의 로그를 취합니다.**

```
X* = argmin Σ_k ‖h_k(X_k) − z_k‖²_Ωk
```

지수함수의 곱을 최대화하는 것은 지수의 합을 최소화하는 것과 같습니다. 따라서 가장 그럴듯한 trajectory와 지도는 residual의 제곱합을 최소화하는 값이고, 각 항에는 그 센서를 얼마나 믿는지에 따라 가중치가 붙습니다. Prior는 k = 0번 항으로 들어갑니다. `h_k`가 비선형(rotation, projection)이므로 이 문제는 **비선형 최소제곱**입니다.

가중치를 숫자로 보면 이렇습니다(이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다). 두 센서가 모두 현재 추정과 0.2 m 어긋난다고 합시다.

- 센서 A는 σ = 0.1 m이므로 Ω = 1/0.1² = 100이고 cost는 0.2² × 100 = 4입니다.
- 센서 B는 σ = 0.4 m이므로 Ω = 6.25이고 cost는 0.2² × 6.25 = 0.25입니다.

Optimizer는 B보다 A를 맞추는 데 16배 더 힘을 씁니다. Noise model이 틀리면 왜 문제가 되는지도 여기서 보입니다. 실제로는 B가 정확한 센서라면 추정이 엉뚱한 쪽으로 끌려갑니다.

**노이즈가 Gaussian이 아니라면?** 식 4는 Gaussian 가정에서 나온 것입니다. Laplace 노이즈라면 제곱 norm 대신 ℓ1 norm이 됩니다. Outlier에 버티려면 제곱 대신 Huber나 Tukey 같은 **robust loss**를 쓰는 것이 일반적입니다. Residual이 클 때 더 천천히 커지는 함수입니다.

**푸는 방법.** Gauss-Newton이나 Levenberg-Marquardt처럼 선형화를 반복합니다. 초기값 X̂에서 출발합니다. X̂ 근처에서 cost를 이차식으로 근사합니다. 이차식의 최솟값은 **normal equation**이라는 선형 방정식을 풀면 바로 나옵니다. 그 최솟값으로 옮겨 가고 이를 반복합니다. 교과서에 흔히 나오는 형태로 쓰면(survey는 말로만 설명합니다) 한 번의 반복은 다음을 풉니다.

```
(Jᵀ Ω J) · δ = −Jᵀ Ω · r          그다음   X̂ ← X̂ + δ
```

r은 모든 residual을 쌓은 벡터, J는 Jacobian(각 변수가 변할 때 각 residual이 얼마나 변하는지), δ는 수정량입니다. Rotation처럼 smooth manifold 위에 있는 변수에도 같은 방법을 쓸 수 있습니다.

**Factor graph.** 같은 문제를 그래프로 그릴 수 있습니다. 변수가 node이고, factor는 관련된 변수들에 붙습니다.

![Figure 3. Factor graph로 나타낸 SLAM입니다. 파란 원은 연속한 시각의 로봇 pose x1, x2, x3입니다. 초록 원은 landmark l1, l2입니다. 빨간 원 K는 카메라 calibration입니다. 검은 사각형이 factor입니다. p는 x1의 prior, u는 연속한 pose 사이의 odometry, v는 pose와 landmark와 K를 잇는 카메라 관측, c는 x1과 x3 사이의 loop closure입니다. (논문 그림)](fig4.jpg)

Figure 3은 식 4를 그림으로 옮긴 것입니다. 합의 항 하나가 검은 사각형 하나이고, 그 항에 들어가는 변수로 선이 이어집니다. 논문은 장점 세 가지를 듭니다. 그림으로 문제를 한눈에 볼 수 있습니다. 일반적이어서 어떤 변수와 센서 조합이든 담을 수 있습니다. 그리고 그래프의 연결 구조가 문제의 sparsity를 정합니다.

**Sparsity가 핵심인 이유.** Normal equation의 행렬(JᵀΩJ)은 두 변수가 같은 factor에 묶여 있을 때만 그 자리에 0이 아닌 블록이 생깁니다. Pose 다섯 개가 사슬로 이어져 있고 첫 pose와 마지막 pose 사이에 loop closure가 하나 있다고 합시다(지어낸 예입니다). 0이 아닌 자리는 다음과 같습니다.

```
      x1 x2 x3 x4 x5
x1  [ ■  ■  ·  ·  ■ ]
x2  [ ■  ■  ■  ·  · ]
x3  [ ·  ■  ■  ■  · ]
x4  [ ·  ·  ■  ■  ■ ]
x5  [ ■  ·  ·  ■  ■ ]
```

25칸 중 13칸만 차 있습니다. Pose가 10,000개여도 한 줄에는 10,000칸이 아니라 세 칸 정도만 찹니다. 논문은 이것을 "현대 SLAM solver의 핵심 통찰"이라고 부릅니다. Sparsity 구조는 factor graph의 모양이 정합니다. 덕분에 빠른 선형 solver를 쓸 수 있고, 새 측정값이 들어올 때마다 추정을 갱신하는 incremental solver도 만들 수 있습니다. 논문이 꼽은 라이브러리(GTSAM, g2o, Ceres, iSAM, SLAM++)는 변수 수만 개짜리 문제를 몇 초 만에 풉니다.

**같은 것을 가리키는 이름들.** MAP estimation, factor graph optimization, graph-SLAM, full smoothing, smoothing and mapping(SAM)은 모두 이 정식화를 뜻합니다. **Pose graph optimization**은 변수가 pose뿐이고 모든 factor가 pose 두 개를 잇는 특수한 경우입니다.

**가까운 두 방법과의 차이.**

| 비교 대상 | 같은 점 | 다른 점 |
|---|---|---|
| Bundle adjustment (computer vision) | 둘 다 MAP 추정에서 나왔습니다 | SLAM의 factor는 카메라 투영에 한정되지 않습니다. 관성 센서, 바퀴, GPS, laser로 얻은 상대 pose, direct 방법의 픽셀 밝기 차이까지 들어갑니다. 또 SLAM은 로봇이 움직이는 동안 incremental하게 풀어야 합니다. |
| Kalman filtering | 선형 Gaussian 경우에는 답이 같습니다 | MAP에서는 "motion model"과 "observation model"을 따로 구분할 필요가 없습니다. 둘 다 factor일 뿐입니다. 일반적으로는 답이 다르고, MAP가 초기의 비선형 filtering 방식보다 정확하고 효율적이라는 것이 밝혀졌습니다. |

Survey는 filter에 대해 공정한 단서를 답니다. Multi-State Constraint Kalman Filter처럼 EKF 기반인데도 최고 수준의 성능을 내는 시스템이 있습니다. Filter의 linearization point가 정확할 때(visual-inertial navigation이 그렇습니다), sliding window를 쓸 때, 알려진 EKF inconsistency 원인을 처리했을 때는 filtering과 MAP의 차이가 줄어듭니다.

**확장성: 그래프가 끝없이 커질 때 (IV장).** 넓은 곳에서 오래 도는 로봇은 node와 factor를 계속 추가하지만 메모리와 계산 능력은 그대로입니다. 최악의 경우 direct 선형 solver의 메모리는 변수 수의 제곱에 비례해 늘고, conjugate gradient 같은 iterative solver는 변수 수에 비례해 늡니다. 같은 곳을 여러 번 지나면 상황이 더 나빠집니다. Node와 edge가 같은 영역에 쌓여 sparsity가 깨지기 때문입니다. Survey는 네 가지 대책을 정리합니다.

| 접근 | 아이디어 |
|---|---|
| Node와 edge sparsification | 정보가 많은 node와 측정값만 추가하거나, node를 marginalize한 결과를 sparse하게 근사합니다. 새 node를 만들지 않고 기존 node 사이에 constraint를 추가해, 그래프가 시간이 아니라 탐사한 면적에 따라 커지게 하는 방법도 있습니다. |
| Continuous-time trajectory | Trajectory를 파라미터가 적은 spline이나 Gaussian process로 표현합니다. 임의 시각의 pose는 보간으로 얻습니다. Rolling shutter 카메라, 회전하는 laser, event camera에 유용합니다. |
| Out-of-core (parallel) SLAM | 그래프를 submap으로 나눠 각각 최적화한 뒤 전체를 다듬습니다. 역할로 나누기도 합니다. PTAM은 tracking과 mapping을 두 thread로 돌립니다. |
| Distributed multi-robot SLAM | 중앙 집중식(로봇이 submap을 중앙으로 보냄)과 분산식(로봇끼리 통신해 합의)이 있습니다. Gaussian marginal을 주고받으면 통신량이 공유 변수 수의 제곱에 비례하고, Gauss-Seidel 방식은 선형입니다. |

확장성의 미해결 문제는 다음과 같습니다. 장기 운용을 위해 지도를 어떻게 저장할지(point cloud, voxel 지도, feature descriptor 모두 낭비가 큽니다), 지도의 일부를 언제 갱신하고 잊고 "내려놓을지", 로봇들이 기준 좌표계조차 공유하지 않을 때 outlier를 어떻게 걸러 낼지, 그리고 아주 작은 플랫폼에서 정확도와 계산량을 맞바꾸는 "손잡이"를 가진 알고리즘입니다.

**이론: solver를 믿어도 되는가 (VII장).** 식 4는 nonconvex이고, 반복 최적화는 local minimum으로 수렴한다는 것만 보장합니다.

![Figure 6. Nonconvex가 왜 문제인지 보여 줍니다. 로봇이 구(왼쪽 열)와 torus(오른쪽 열) 표면 위를 움직이는 두 시뮬레이션 benchmark입니다. 위(파랑): 올바른 trajectory 추정, 즉 global optimum입니다. 아래(빨강): 같은 데이터에서 solver가 local minimum으로 수렴한 결과입니다. 조금 어긋난 정도가 아니라 쓸 수 없을 만큼 구겨져 있습니다. (논문 그림)](fig3.jpg)

Figure 6이 이 점을 눈으로 보여 줍니다. Local minimum에 빠지면 대개 논문 표현대로 "완전히 틀려서 navigation에 쓸 수 없는" 결과가 나옵니다. 드문 일도 아닙니다. 최신 iterative solver도 "비교적 작은 노이즈 수준"에서 global minimum에 도달하지 못합니다.

논문은 대책 두 가지를 소개합니다.

- **더 좋은 초기값.** Rotation을 먼저 구하고 그 값으로 비선형 반복을 시작합니다. 실제로 매우 잘 통합니다. (2D에서는 rotation 추정에 closed-form 해가 있고 유일합니다.)
- **Convex relaxation.** Nonconvex 문제를 관련된 convex 문제인 semidefinite program(SDP)으로 바꿉니다. 그릇이 하나뿐인 문제입니다. **Strong duality**라는 조건이 성립하면 convex 문제의 해가 원래 pose graph 문제의 전역 최적해입니다. 인용된 연구는 실제 문제 대부분에서 strong duality가 성립한다는 것을 경험적으로 보였습니다.

Duality에서 **verification** (검증)도 나옵니다. 어떤 solver가 낸 추정값이든, sparse한 선형 방정식 하나를 풀어서 그것이 global optimum인지 판정할 수 있습니다. Survey는 이것이 안전이 중요한 응용에서 실패 감지의 토대가 된다고 봅니다.

이론의 미해결 문제는 다음과 같습니다. 보장은 노이즈가 isotropic하거나 구조가 있는 pose graph에 대해서만 있고 일반적인 factor graph에는 없습니다. 센서와 그래프 구조만 보고 strong duality가 성립할지 미리 말할 방법이 없습니다. 그리고 outlier가 있으면 이 보장들은 하나도 성립하지 않습니다. 각주에 유용한 사실이 하나 더 있습니다. 문제가 완전히 observable하지 않으면 solver가 푸는 선형 시스템이 rank-deficient해집니다. 그래서 observability 부족이 factor graph 최적화에서는 뚜렷하게 드러납니다.

### 6단계: Front-end로 가는 feedback

**입력**은 현재의 trajectory와 지도 추정이고, **출력**은 front-end를 돕는 예측입니다.

Figure 2 아래쪽의 파란 화살표입니다. Back-end는 "보통 front-end로 정보를 되돌려 보내 loop closure detection과 validation을 돕습니다". Metric 추정이 있으면 front-end는 로봇이 대략 어디 있는지 알고, 그래서 지금 어떤 과거 장소가 보일 수 있는지 압니다. 추정상 멀리 떨어진 장소와 영상이 맞았다면 그 대응을 버릴 수 있습니다. "로봇에 SLAM이 필요한가?"의 두 번째 답이 실제로 구현되는 자리입니다. 지도가 앞으로의 측정값을 예측하고 검증합니다.

Survey는 실패를 다룰 때 이 화살표로 다시 돌아옵니다. Fail-safe SLAM으로 가는 길 하나는 "front-end와 back-end의 더 긴밀한 통합"이지만, 어떻게 할지는 "아직 열린 질문"입니다.

### 7단계: 지도

**입력**은 최적화된 추정이고, **출력**은 다른 모듈이 쓰는 환경 모델입니다.

**Metric 지도 (V장).** 2D에서는 선택지가 landmark 지도와 occupancy grid 두 가지로 정리되어 있고 IEEE 표준까지 있습니다. 3D에서는 훨씬 덜 정리되어 있습니다. Survey는 선택지를 네 부류로 나눕니다.

| 부류 | 예 | 장점과 약점 |
|---|---|---|
| Sparse landmark | 3D 점, 선, 선분 | 간결하고 localization에 좋습니다. Landmark를 서로 구별할 수 있다고 가정합니다. 빈 공간이나 표면에 대해서는 알려 주는 것이 적습니다. |
| Raw dense | Point cloud, polygon soup, surfel(작은 원판) | 시각화와 장애물 회피에 좋습니다. 저장량이 크고 표면의 topology를 모릅니다. |
| Boundary와 spatial partitioning | 평면, mesh, signed distance function, TSDF / voxel, octree, occupancy grid, 2.5D elevation map | 표면과 부피를 명시적으로 표현하므로 motion planning, footstep planning, 접촉 추론에 맞습니다. |
| Object 기반 | 알려진 물체, solid 형상 | 간결하고 부피와 질량을 담을 수 있습니다. 2016년 기준으로 SLAM에서는 거의 쓰이지 않았습니다. |

![Figure 4. 양쪽 끝을 보여 주는 두 지도입니다. 왼쪽: ORB-SLAM이 만든 방의 sparse한 feature 기반 지도입니다. 검은 점이 map point이고, 가운데의 파란색과 초록색 구조는 카메라 keyframe과 그 사이의 연결입니다. 오른쪽: DTAM이 만든 책상의 dense한 표면 모델이고, 모든 픽셀에 depth가 있습니다. (논문 그림)](fig5.jpg)

Figure 4는 sparse한 지도와 dense한 지도를 나란히 놓았습니다. 왼쪽 지도는 카메라를 localization하기에는 충분하지만 이 지도로 path를 계획할 수는 없습니다. 오른쪽은 모든 표면을 보여 주지만 비용이 훨씬 큽니다.

**Feature 기반인가 direct인가?** Survey는 영상을 쓰는 방식을 다음과 같이 비교합니다.

| 방법 | 쓰는 정보 | 강한 점 | 약한 점 |
|---|---|---|---|
| Feature 기반 | 대응시킨 sparse한 keypoint | 성숙했고 relocalization과 loop closing이 자연스럽게 됩니다 | Texture와 detection, matching threshold에 의존합니다 |
| Dense direct | 모든 픽셀의 밝기 | Texture 부족, 초점 흐림, motion blur | 실시간으로 돌리려면 GPU가 필요합니다 |
| Semi-dense | Gradient가 큰 픽셀(edge)만 | Dense보다 계산이 가볍습니다 | |
| Semi-direct | Sparse feature와 direct 정렬을 함께 | 가장 효율적이라고 평가되고, structure와 motion을 함께 추정할 수 있습니다 | |

**Metric 지도에서 남은 문제.** Point cloud와 TSDF는 메모리를 낭비하고(빈 방 하나에도 파라미터가 많이 필요합니다) 고수준의 이해를 주지 않습니다. Point cloud만 봐서는 로봇이 방에 있는지 복도에 있는지 알 수 없습니다. Survey는 CAD와 그래픽스에서 쓰지만 SLAM에서는 쓰인 적 없는 표현을 소개합니다. Parameterized primitive(원기둥은 반지름과 높이), sweep(2D 도형을 경로를 따라 이동), constructive solid geometry(도형을 boolean 연산으로 결합)입니다. 표현을 어떻게 고를지도 묻습니다. 인용된 한 가지 답은 네 가지 성질을 듭니다. Domain(무엇을 표현할 수 있는가), 간결성, 만들기 쉬운 정도, 응용에서의 효용입니다. 또 다른 답은 최적 표현을 과제에 대한 minimal sufficient statistic으로 정의합니다. 과제에 가장 맞는 표현을 고르는 일반적이면서 다룰 수 있는 방법은 아직 없고, 스스로 표현을 바꾸는 로봇도 마찬가지입니다.

**Semantic 지도 (VI장).** Semantic mapping은 기하학적 대상에 개념(방, 차, 주행 가능)을 붙입니다. Topological mapping과는 다릅니다. Topological mapping은 어떤 종류의 장소인지 몰라도 "같은 장소"라는 것만 알아보면 됩니다. 접근은 세 가지입니다.

| 접근 | 아이디어 |
|---|---|
| SLAM이 semantics를 돕는다 | 고전적인 SLAM으로 metric 지도를 만든 뒤 분할하거나 분류합니다. |
| Semantics가 SLAM을 돕는다 | 알려진 물체를 인식하고, 그 형상에 대한 사전 지식으로 지도를 개선합니다. |
| Joint inference | 기하 구조와 label을 함께 추정합니다. 초기의 한 방법은 영상 쌍 하나에 20분이 걸렸고, stereo를 쓰는 online 시스템 하나가 유망하다고 평가됩니다. |

![Figure 5. 사람이 이해하는 방식대로 label을 붙인 공사 현장입니다. 파란 글씨는 종류(건물, crane, 차량, 사람, 지면), 빨간 글씨는 변화를 예측하게 해 주는 속성(permanent, under construction, temporal, moving, not moving, drivable)입니다. 사람은 crane은 움직이고, 서 있는 트럭은 당분간 그대로이며, 건물은 공사가 끝난 뒤에도 남는다고 예상합니다. (논문 그림)](fig6.jpg)

Figure 5가 survey가 semantics에 바라는 것을 보여 줍니다. Label은 종류에 그치지 않고 서로 다른 시간 규모의 변화를 예측합니다. 오래 쓰는 지도가 무엇을 남길지 정하려면 바로 이런 지식이 필요합니다.

미해결 문제는 다음과 같습니다. Semantic SLAM에는 "아직 통일된 정식화가 없습니다". Semantic 정보를 불확실성과 함께 factor graph에 어떻게 넣을지, affordance(어떤 대상에 대해 agent가 할 수 있는 행동)를 어떻게 표현할지, 새로운 class를 어떻게 발견할지가 열려 있습니다. Semantics로 추론하는 방법도 마찬가지입니다. 차를 감지하면 로봇은 그 아래에 평평한 지면이 있다고 추론해야 하고, 차가 움직이면 지도는 voxel을 하나씩 고치는 대신 차를 물체 하나로 갱신해야 합니다.

### 파이프라인 바깥: active SLAM과 학습

Survey의 두 주제는 Figure 2의 상자에 들어가지 않습니다.

**Active SLAM (VIII장).** 지금까지의 로봇은 주어진 데이터로 추정만 했습니다. Active SLAM은 지도와 pose의 불확실성을 줄이도록 움직임까지 고릅니다. 새 장소를 가는 exploration과, 아는 곳을 다시 가서 불확실성을 줄이는 exploitation 사이에서 균형을 잡아야 합니다. 널리 쓰이는 틀은 세 단계입니다.

```flow
1. Vantage point 선택 | 현재 지도에서 후보 장소를 몇 개 고릅니다. 예를 들면 아는 공간과 모르는 공간의 경계(frontier)입니다.
2. Utility 계산 | 후보마다 지도와 pose의 불확실성이 얼마나 줄어들지 예측하고 가장 좋은 것을 고릅니다.
3. 실행 또는 종료 | Motion planner로 그곳까지 이동한 뒤 계속할지 정합니다.
```

단계마다 어려운 부분이 있습니다. 가능한 모든 action을 평가할 수는 없으므로 후보 몇 개만 봅니다. 정확한 utility를 구하려면 pose와 지도의 미래 posterior가 필요한데 이것도 계산할 수 없어서 근사를 씁니다. Information gain이나, 예측한 covariance 행렬을 비교하는 Theory of Optimal Experimental Design의 최적성 기준(A-opt, D-opt, E-opt)이 그 예입니다. 실제로 걸리는 함정이 하나 있습니다. 지도의 불확실성은 pose의 불확실성보다 몇 자릿수 큰 경우가 많아서, 둘을 가중합하려면 손으로 튜닝해야 합니다. 언제 멈출지에 대한 좋은 규칙도 없습니다. 논문은 종료 규칙이 꼭 필요하다고 강조합니다. 정보가 늘수록 얻는 것이 줄어들 뿐 아니라, 서로 모순되는 정보(틀린 loop closure 여러 개)는 회복할 수 없는 상태로 이어질 수 있기 때문입니다. 미해결 문제는 앞으로 생길 loop closure의 발생과 효과를 빠르게 예측하는 방법, 종료 규칙, 성능 보장입니다.

**Deep learning (IX-B절).** 2016년에도 network는 두 영상 사이의 pose를 회귀하고, 카메라를 localization하고, 영상 한 장에서 depth를 추정할 수 있었습니다. 저자들의 판단은 이렇습니다. 그렇다고 "전통적인 SLAM이 죽었다는 뜻은 아니며", 이 방법들이 신기한 시연에 그칠지 전부 대체할지는 "말하기 이릅니다". 학습이 중요해질 곳도 나열합니다. 인식 도구(픽셀 단위 semantic labeling 정확도가 80% 안팎)로 쓰이되 임베디드 하드웨어에서 돌려야 하는 과제가 있고, 열린 세계에서의 online, life-long 학습이 있으며, 장면에 대한 사전 지식의 원천이 됩니다. 핵심 미해결 문제는 잘 이해된 기하학과 network 출력을 어떻게 합칠 것인가이고, 그러려면 "deep network에서 나온 추정의 불확실성을 규정"해야 합니다. 마지막으로 언젠가는 end-to-end deep SLAM 시스템이 나올 수도 있다는 추측을 남깁니다.

## 예시로 따라가기

Survey에는 따라갈 실험이 없으므로, 작은 SLAM 문제 하나를 논문의 파이프라인에 넣어 따라가 봅니다. **이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다.** 계산이 눈에 보이도록 동서 방향 위치만 다룹니다.

**상황.** 차가 주차 구획 한 블록을 직사각형으로 한 바퀴 돌고 출발점으로 돌아옵니다. Pose는 다섯 개만 둡니다. 출발점 x1, 모퉁이의 x2, x3, x4, 그리고 한 바퀴를 마치고 x1 옆에 선 x5입니다.

| 단계 | Figure 2의 블록 | 일어나는 일 |
|---|---|---|
| 1 | Front-end, short-term | Wheel odometry와 scan matching으로 x1→x2부터 x4→x5까지 상대 움직임 네 개를 얻습니다. 각각 σ = 0.3 m입니다. |
| 2 | Factor graph | Pose node 다섯 개, odometry factor 네 개(Figure 3의 "u"), x1을 원점에 고정하는 prior "p"를 만듭니다. |
| 3 | Back-end, 첫 번째 풀이 | 최선의 추정은 odometry를 이어 붙인 결과 그대로입니다. x5가 x1보다 1.2 m 동쪽에 놓이고, 그래프 안에는 이 값이 틀렸다고 말해 줄 정보가 없습니다. 모든 residual이 0입니다. |
| 4 | Front-end, long-term | x5에서 얻은 scan이 x1에서 얻은 scan과 맞습니다. 검증을 거쳐 "x5는 x1보다 0.1 m 동쪽"이라는 측정값을 얻고, σ = 0.1 m입니다. |
| 5 | Factor graph | x1과 x5 사이에 loop closure factor(Figure 3의 "c")를 추가합니다. 위 5단계의 sparsity 패턴에서 모서리 칸이 이것입니다. |
| 6 | Back-end, 두 번째 풀이 | Odometry는 1.2 m, loop는 0.1 m라고 말합니다. 차이 1.1 m를 최소제곱이 나눠 가져야 합니다. |

**1.1 m를 나누는 방법.** 최소제곱은 각 factor의 분산에 비례해 수정량을 나눕니다. 덜 믿는 factor가 더 많이 움직입니다. 분산은 odometry factor가 각각 0.3² = 0.09, loop factor가 0.1² = 0.01이고 합은 0.37입니다. 따라서 odometry factor는 각각 1.1 × 0.09 / 0.37 = 0.27 m를 떠안고, loop factor는 0.03 m만 떠안습니다.

갱신하고 나면 x5는 x1보다 0.13 m 동쪽에 놓이고, x2, x3, x4는 각각 0.27, 0.54, 0.80 m씩 되돌아갑니다. 한 바퀴 끝에서 얻은 측정값 하나가 지나온 pose를 모두 고친 것입니다. Figure 1의 왼쪽에서 오른쪽으로 바뀌는 변화가 이것입니다.

**같은 일을 cost로 보면 (식 4).** 갱신 전에는 0이 아닌 residual이 loop factor 하나뿐입니다. σ = 0.1 m에 1.1 m가 어긋나므로 cost는 (1.1 / 0.1)² = 121입니다. 갱신 후에는 odometry factor마다 σ = 0.3 m에 residual 0.27 m, loop factor는 σ = 0.1 m에 0.03 m이므로 cost는 4 × (0.27 / 0.3)² + (0.03 / 0.1)² ≈ 3.3입니다. 오차를 믿는 factor와 덜 믿는 factor에 나눠 실어 cost를 121에서 약 3으로 줄인 것입니다.

**이번에는 틀린 loop closure입니다.** 블록 반대편의 x3에서 front-end가 현재 scan을 x1의 scan과 맞는다고 판단했다고 합시다. 두 통로의 기둥과 주차선이 똑같기 때문입니다. 이 factor는 "x3는 x1에서 0.1 m 떨어져 있다"고 주장하는데, odometry는 두 pose가 30 m 떨어져 있다고 말합니다.

| 방어 수단 | 위치 | 이 경우의 결과 |
|---|---|---|
| 기하학적 검증 | Front-end | 통과할 수 있습니다. 두 장소가 실제로 똑같이 생겼기 때문입니다. |
| Odometry와 대조 | 최적화 전 | Odometry 두 구간의 불확실성은 약 0.4 m입니다(√(2 × 0.09)). 30 m 차이는 이 범위를 한참 벗어나므로 기각됩니다. |
| Robust loss 또는 residual 검사 | Back-end | Residual이 loop factor σ의 약 300배이므로 이 factor의 가중치를 낮추거나 끕니다. |

방어 수단이 하나도 없으면 기본 최소제곱은 두 통로가 겹치도록 지도를 접어 버립니다. 제곱 cost에서는 생각보다 더 심각합니다. 300σ짜리 residual은 cost에 300² = 90,000을 더하므로, optimizer는 이 값을 줄이려고 odometry factor를 전부 휘어 버립니다. Huber 계열 loss는 residual이 클 때 선형으로만 커집니다(threshold가 1σ라면 여기서는 90,000이 아니라 수백 수준입니다). Robust loss가 피해를 줄여 주는 이유입니다.

이 예시에서는 틀린 loop를 쉽게 잡습니다. 어려운 것은 survey가 경고하는 경우입니다. 오래 주행해서 drift가 커지면 틀린 loop가 odometry와 뚜렷하게 어긋나지 않습니다. 그리고 틀린 loop를 한 번 받아들이면, 그 결과로 나온 추정 때문에 다음 틀린 loop가 그럴듯해 보입니다.

## 결과

Survey이자 position paper이므로 자체 실험은 없습니다. "결과"는 저자들의 판정과, 문헌에서 인용한 숫자 몇 개입니다.

**성숙도 판정**

| 2016년에 성숙했다고 본 것 | 2016년에 아직 풀리지 않은 것 |
|---|---|
| 바퀴 encoder와 laser를 쓰는 2D 실내 지도 작성. 정확도 10 cm 미만, 낮은 실패율 | 빠른 로봇 움직임과 매우 동적인 환경 |
| 느리게 움직이는 로봇(화성 rover, 가정용 로봇)의 vision 기반 SLAM | 빠른 closed-loop 제어를 위한 고속 추정 |
| Visual-inertial odometry. Drift가 trajectory 길이의 0.5% 미만 | Fail-safe하고 스스로 튜닝하는 시스템 |
| Factor graph solver. 변수 수만 개를 몇 초 안에 풉니다 | 시간에 따라 변하는 대규모 지도와, 언제 기억하고 갱신하고 잊을지에 대한 규칙 |

**분야별 미해결 문제**

| 분야 | 지금 있는 것 | 아직 없는 것 |
|---|---|---|
| 강건성 | Front-end의 loop 검증. Residual을 보거나 odometry와 대조해 loop를 판단하는 back-end. | Fail-safe하고 실패를 스스로 아는 SLAM. 성능이 떨어진 센서의 noise model 조정. 계절이 바뀌어도 되는 metric relocalization. 파라미터 자동 튜닝. |
| 확장성 | Sparsification, continuous-time trajectory, submap, multi-robot SLAM. | 지도를 어떻게 저장하고 언제 잊을지. Multi-robot SLAM의 outlier. 정확도와 계산량을 조절하는 "손잡이". |
| Metric 지도 | Sparse landmark, point cloud, surfel, mesh, TSDF, voxel. | 간결한 고수준 표현과, 과제에 맞는 표현을 고르는 기준. |
| Semantic 지도 | "SLAM이 semantics를 돕는" 방법, "semantics가 SLAM을 돕는" 방법, 소수의 joint 방법. | 통일된 정식화가 없습니다. Semantics를 이용한 추론. |
| 이론 | Pose graph를 전역적으로 풀고 해를 검증하는 convex relaxation. | 일반적인 factor graph에서, 그리고 outlier가 있을 때 같은 일을 하는 방법. Strong duality가 성립할지 미리 아는 방법. |
| Active SLAM | Information gain, optimal experimental design, MPC, POMDP로 다음 움직임을 고르는 방법. | 앞으로 생길 loop closure의 효과 예측. 언제 멈출지 정하는 기준. 성능 보장. |
| 센서와 학습 | Depth, light-field, event camera. Pose나 depth를 회귀하는 network. | Event camera의 noise model. Network 출력의 쓸 만한 불확실성. 학습이 고전적인 SLAM을 대체할지는 "말하기 이르다"고 합니다. |

**과제별로 맞는 지도** (결론 장에서)

| 지도의 종류 | 맞는 용도 | 맞지 않는 용도 |
|---|---|---|
| Topological | 어떤 장소에 갈 수 있는지 확인 | Motion planning과 저수준 제어 |
| 국소적으로 일관된 metric | 장애물 회피와 주변 환경과의 상호작용 | 전역 정확도 |
| 전역적으로 일관된 metric | 전역 path planning | 계산하고 유지하는 비용이 큽니다 |

**Survey가 다른 연구에서 인용한 숫자**

| 항목 | 값 |
|---|---|
| Visual-inertial odometry의 drift | trajectory 길이의 0.5% 미만 |
| 2D 실내 laser 지도 작성에서 "충분하다"고 본 정확도 | 10 cm 미만 |
| 현재 라이브러리가 몇 초 안에 푸는 문제 크기 | 변수 수만 개 |
| Event camera와 일반 카메라의 dynamic range | 최대 140 dB 대 60–70 dB |
| Event camera와 일반 카메라의 소비 전력 | 20 mW 대 1.5 W |
| Event camera의 지연 / update rate / 평균 event 수 | 1 ms / 최대 1 MHz / 초당 약 100,000개 |
| 픽셀 단위 semantic labeling 정확도 | 80% 안팎 또는 그 이상 |
| 초기 joint SLAM-semantics 방법의 실행 시간 | 영상 쌍 하나에 20분 |

이 판정은 다음과 같이 읽으면 됩니다.

- **"성숙했다"는 말에는 항상 조건이 붙습니다.** 로봇이나 환경, 요구 정확도가 바뀌면 판정도 바뀝니다. 10 cm라는 숫자는 laser를 단 느린 2D 로봇에 대한 것이지 SLAM 전체에 대한 것이 아닙니다.
- **판정은 측정이 아니라 의견입니다.** 이 논문에서 benchmark를 돌려 얻은 항목은 하나도 없습니다. 숫자는 인용한 연구에서 가져왔고, 저마다 다른 조건에서 측정한 값입니다.
- **SLAM이 항상 필요한 것은 아닙니다.** 자율주행차의 HD map처럼 정확한 사전 지도가 있으면 online SLAM은 필요하지 않습니다. 공사나 도로 구조 변경처럼 세상이 바뀔 때 다시 필요해집니다. 논문은 SLAM이 아예 필요 없는 경우도 듭니다. 국소 제어에는 visual servoing, 반복 경로에는 "teach and repeat"를 쓸 수 있습니다.
- **고르는 기준.** 논문은 SLAM을 과거의 모든 관측을 요약하는 sufficient statistic을 계산하는 장치로 보라고 제안합니다. 그 요약에 무엇을 남길지는 과제가 정합니다.
- **최종 판정**은 저자들의 문장 그대로입니다. "As an academic endeavor with important real-world implications, SLAM is not solved." 현실에 중요한 의미가 있는 학문적 과제로서 SLAM은 아직 풀리지 않았다는 뜻입니다.

## 한계

- **2016년 시점의 정리입니다.** LIO-SAM과 FAST-LIO2, 학습 기반 matcher, Gaussian splatting 지도, VGGT 같은 foundation model이 나오기 전입니다. Deep learning을 다룬 절은 한 쪽 정도입니다.
- **Vision 쪽으로 기울어 있습니다.** 예시 대부분이 visual SLAM입니다. 3D LiDAR odometry, LiDAR degeneracy, 바퀴나 radar 융합은 거의 다루지 않습니다. 이 점은 저자들이 아니라 우리가 보기에 그렇다는 것입니다.
- **정량 비교가 없습니다.** Benchmark 표도, 방법끼리 직접 비교한 평가도 없습니다. 성숙도 판정은 전문가의 의견이고, 저자들 스스로 "커뮤니티 일부"의 관점이라고 밝힙니다.
- **Place recognition은 다른 survey에 맡깁니다.** 저자들은 metric SLAM과 semantic SLAM에 집중하고, visual place recognition과 topological SLAM은 Lowry et al.의 survey를 보라고 합니다. 그래서 4단계의 loop detection 쪽은 윤곽만 나옵니다.
- **소프트웨어 문제로 생기는 실패는 다루지 않습니다.** 각주에서 소프트웨어 관련 실패라는 (큰) 부류를 생략한다고 밝히고, 통합과 테스트가 SLAM의 핵심이라는 점만 짚습니다. 실제 시스템에서는 여기서 고생하는 일이 많습니다(우리의 의견입니다).
- **문제를 나열하지만 우선순위는 없습니다.** 장마다 미해결 문제로 끝나지만 무엇이 가장 중요한지, 진전을 어떻게 측정할지는 말하지 않습니다. 출발점이 된 workshop의 제목에는 "indicators of progress"가 들어 있었는데도 그렇습니다.

## 궁금할 만한 질문

**Q. "Front-end / back-end"는 "odometry / mapping"이나 "tracking / mapping"과 같은 구분인가요?**
아닙니다. Front-end와 back-end는 일의 종류로 나눈 것입니다. Front-end는 센서 데이터를 측정값으로 바꾸고 association을 정하며, back-end는 추정을 합니다. Odometry는 short-term association만 쓰는 front-end와 back-end의 조합입니다. Loop closing에도 front-end 부분(detection과 validation)과 back-end 부분(새 factor를 넣고 최적화)이 있습니다. PTAM이나 ORB-SLAM의 thread 구분은 실시간 동작을 위한 엔지니어링상의 분할이고, survey는 이를 parallel SLAM에서 언급합니다.

**Q. 왜 Kalman filter가 아니라 factor graph 위의 MAP인가요?**
선형 Gaussian 경우에는 둘의 추정이 같습니다. 일반적으로는 다르고, survey는 MAP 추정이 초기의 filtering 방식보다 정확하고 효율적이라는 것이 밝혀졌다고 적습니다. 자세한 이유는 별도의 비교 논문을 보라고 하고, survey가 직접 설명하는 장점은 구조에 관한 것입니다. 모든 측정값이 factor일 뿐이고 문제가 sparse하다는 점입니다. Filter의 linearization point가 정확하고 sliding window를 쓰면 차이가 작다는 말도 덧붙입니다. Filter 기반 visual-inertial 시스템이 여전히 경쟁력 있는 이유입니다.

**Q. Robust loss function이 있는데 왜 outlier가 아직도 미해결 문제인가요?**
Robust loss를 쓰면 cost가 더 nonconvex해지고, solver는 여전히 반복법이기 때문입니다. 나쁜 loop closure를 걸러 낼 수 있는지가 초기값에 달려 있습니다. 실패가 스스로를 키우기도 합니다. Outlier 하나를 받아들이면 추정이 틀어지고, 틀어진 추정에서는 이후의 outlier가 그럴듯해 보입니다. Survey의 결론은 당시의 어떤 방법도 fail-safe하지 않았고, 보장이 있는 전역 기법은 outlier를 아직 다루지 못했다는 것입니다.

**Q. SLAM 해를 "검증한다"는 것은 무슨 뜻인가요?**
어떤 solver가 낸 추정값에 대해 "이것이 식 4의 global optimum인가, 아니면 local minimum인가?"에 답한다는 뜻입니다. Survey가 인용한 duality 기반 기법은 sparse한 선형 방정식 하나를 풀어 답하고, strong duality가 성립하면 그 답이 맞다는 것이 보장됩니다. 이 검증이 알려 주지 않는 것도 알아야 합니다. 측정값이 옳았는지는 말해 주지 않습니다. 틀린 loop closure가 들어 있는 데이터에 전역 최적으로 맞춘 결과는 여전히 틀린 지도입니다.

**Q. 3D LiDAR SLAM은 어디에 들어가나요? Survey에는 거의 나오지 않는데요.**
같은 구조도 안에 들어갑니다. Front-end는 scan matching이고, scan 두 개를 상대 pose 측정값 하나로 바꿉니다. 논문도 laser 기반 mapping에서는 "factor가 보통 서로 다른 시점 사이의 상대 pose를 구속한다"고 적습니다. 그러면 back-end는 pose graph입니다. Survey가 다루지 않는 것은 긴 복도의 degenerate한 기하 구조처럼 실제 차에서 중요한 LiDAR 고유의 실패 양상입니다. 이 빈자리는 논문의 말이 아니라 우리의 해석입니다.

**Q. SLAM이 필요 없는 경우는 언제인가요?**
논문은 여러 경우를 듭니다. 믿을 만한 사전 지도나 위치를 아는 beacon이 있을 때, GPS가 충분히 정확할 때, 자율주행차에 HD map이 있을 때, 국소 작업을 visual servoing으로 할 때, 정해진 경로를 teach-and-repeat로 다닐 때입니다. 판단 기준은 과제입니다. 로봇이 일을 하려면 과거 관측에서 무엇을 알아야 하는지 정하고 그것만 남기면 됩니다.

**Q. 2016년 이후 미해결 문제들은 어떻게 되었나요?**
이 답은 survey가 아니라 이후 논문들을 바탕으로 한 우리의 정리입니다. Certifiable estimation이 성숙했습니다. SE-Sync(2019)는 pose graph를 전역적으로 풀고 최적임을 보증하며, 이후 연구는 보장을 outlier 쪽으로 넓혔습니다. LiDAR-inertial odometry(LIO-SAM 2020, FAST-LIO2 2022) 덕분에 3D mapping이 일상적인 일이 되었습니다. DROID-SLAM(2021)과 VGGT 계열 같은 학습 기반 시스템은 "end-to-end" 추측을 이어받았습니다. Fail-safe 동작, 자동 튜닝, 잊는 규칙은 여전히 대부분 열려 있습니다. 이 문제 목록이 지금 읽어도 낡지 않은 이유입니다.

## 실전 관점

**주차 스택에서의 위치.** 주차 SLAM 문제를 정의할 때 쓰는 체크리스트입니다. Survey가 요구하는 형식대로 적으면 다음과 같습니다.

- **로봇**: 저속으로 움직이는 nonholonomic 차량입니다. LiDAR, IMU, wheel odometry, AVM fisheye 카메라를 달았고, 탑재 컴퓨터는 planning과 함께 씁니다.
- **환경**: GNSS가 안 되는 실내입니다. 기둥과 주차선이 반복되고(perceptual aliasing), 주차된 차가 들어오고 나가며, 보행자와 움직이는 차가 있습니다.
- **성능 요구**: 주차 칸 안의 최종 pose는 몇 cm 수준으로 정확해야 하고 실시간이어야 합니다. 실패는 드문 것으로 부족하고 감지할 수 있어야 합니다.

Survey의 기준대로라면 이 조합은 풀리지 않았고, 그래서 연구 주제입니다. 결론 장의 지도 표도 그대로 적용됩니다. 통로에서의 장애물 회피에는 국소적으로 일관된 지도면 되지만, 여러 층짜리 주차장에서 경로를 잡으려면 전역적으로 일관된 지도가 필요합니다.

**실제 차에서 문제가 될 부분.**

- **Static world 가정.** 표준 정식화는 landmark가 움직이지 않는다고 봅니다. 주차장에서는 오늘 LiDAR scan을 채우던 주차 차량이 내일은 없습니다. Survey의 Figure 5가 바로 이 문제입니다. 지도에는 "주차된 차: temporal", "기둥: permanent" 같은 정보가 있어야 합니다.
- **Gaussian noise model.** AVM 왜곡은 평균이 0인 노이즈가 아니라 체계적인 오차입니다. 식 4의 전제를 깨는 셈입니다. Weighted GICP 기반 AVM SLAM(Sensors 2023)은 survey가 던진 질문 "센서 노이즈 통계를 어떻게 조정할 것인가?"에 대한 한 가지 답으로 읽을 수 있습니다. AVM 왜곡 오차가 추정을 덜 해치도록 GICP의 가중치를 정하기 때문입니다.
- **똑같은 기둥 사이의 loop closure.** 위의 예시가 주차장에서 매일 겪는 상황입니다. Front-end 검증만으로는 틀린 loop가 통과합니다.
- **수동 튜닝.** 한 주차장에서 맞춘 threshold가 다음 주차장에서는 맞지 않을 수 있습니다. Survey가 말한 "수동 튜닝의 저주"는 새 현장에 시스템을 올릴 때의 상황을 잘 설명합니다.

**일주일 안에 해 볼 실험.** 기존 LiDAR SLAM 하나를 주차장 녹화 데이터 여러 개에 돌리고, 실패할 때마다 survey의 분류로 원인을 표시합니다. 분류는 perceptual aliasing, 동적 물체, degeneracy, 센서 또는 시간 동기 문제, 튜닝입니다. 이렇게 얻은 히스토그램이 실제 데이터에서 나온 연구 과제 목록이 됩니다. 작은 실험을 하나 더 할 수 있습니다. 기록해 둔 pose graph에 똑같이 생긴 두 통로를 잇는 틀린 loop closure를 하나 넣고, 예시에서처럼 기본 최소제곱, Huber loss, odometry 일관성 검사를 비교합니다.

**논문 아이디어.** Active SLAM은 planning과 SLAM이 만나는 지점입니다. 주차 도로를 방문하는 Rural Postman 경로 계획(ITSC 2019)은 차가 주차장을 어떻게 돌지 이미 정해 줍니다. 여기에 survey가 미해결로 꼽은 두 가지, 즉 어디서 loop를 닫으면 불확실성이 줄어드는지에 대한 예측과 근거 있는 종료 기준을 더하면 주차장용 active SLAM 지도 작성 planner가 됩니다.

**2026년의 독자가 가져갈 것.** 최신 기술이 아니라 용어와 문제 목록입니다. 2016년 이후의 robust SLAM 연구(outlier에 강한 back-end, certifiable estimation, degeneracy 인식) 가운데 상당수는 이 논문 III장이나 VII장의 한 문단에 대한 답입니다. 새 논문을 읽을 때 Figure 2의 어느 상자를 바꾸는지, 어떤 미해결 문제를 풀었다고 주장하는지 물어보면 됩니다. "Deep learning이 SLAM을 대체할까?"라는 질문은 이제 DROID-SLAM과 VGGT 계열 연구가 진지하게 던지고 있습니다. 그래도 이 방법들조차 최적화 back-end는 유지합니다.

## 용어 정리

- **MAP estimation**: 모든 측정값과 prior가 주어졌을 때 확률이 가장 높은 상태를 찾는 것. 노이즈가 Gaussian이면 비선형 최소제곱 문제가 됩니다.
- **Factor graph**: 변수를 node로, 측정값을 관련 변수에 붙는 factor로 나타낸 그래프. 이 그래프의 sparsity 덕분에 SLAM solver가 빠릅니다.
- **Information matrix (Ω)**: 측정 노이즈 covariance의 역행렬. Cost에서 그 측정값의 residual에 붙는 가중치입니다.
- **Front-end / back-end**: 센서마다 다른 feature 추출과 data association / 그 결과로 얻은 측정값으로 하는, 센서와 무관한 추정.
- **Short-term / long-term data association**: 연속한 프레임 사이에서 feature를 추적하는 것 / 현재를 지도의 오래된 부분과 맞추는 것(loop closure).
- **Perceptual aliasing**: 서로 다른 장소가 같은 센서 신호를 내는 현상. 틀린 loop closure의 주된 원인입니다.
- **Pose graph optimization**: 모든 변수가 pose이고 모든 factor가 pose 두 개를 잇는 특수한 경우.
- **Strong duality**: convex relaxation이 전역 최적해를 주고 그 해가 최적임을 보증할 수 있게 하는 조건.
