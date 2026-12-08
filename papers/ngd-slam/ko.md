> **TL;DR** NGD-SLAM("No GPU Dynamic SLAM")은 사람이 돌아다니는 환경에서 노트북 CPU만으로 도는 RGB-D visual SLAM입니다. 카메라 tracking은 신경망을 기다리지 않습니다. YOLO는 별도 thread에서 돌고, tracker는 조금 오래된 직전 mask를 가져와 optical flow로 현재 frame에 옮깁니다. 여기에 걸리는 시간은 약 8 ms입니다. Keyframe이 아닌 frame은 가벼운 optical flow tracker로 처리해 frame당 평균 16.72 ms(약 60 FPS)를 내고, TUM walking sequence에서 ATE 0.007–0.034 m를 유지합니다. 같은 sequence에서 ORB-SLAM3의 오차는 0.10–0.64 m입니다.

| 한눈에 보기 | |
|---|---|
| **과제** | 사람이 화면 안을 돌아다니는 상황에서 GPU 없이 실시간으로 카메라 pose 추정하기 |
| **입력 → 출력** | 30 Hz RGB-D frame → 매 frame의 카메라 pose와 ORB-SLAM3 지도 |
| **핵심 아이디어** | Detector를 기다리지 않습니다. 직전 mask를 optical flow로 현재 frame에 옮기고, ORB feature는 keyframe에서만 추출합니다 |
| **실험 환경** | TUM "walking" sequence 4개와 BONN sequence 9개, AMD Ryzen 7 4800H 노트북 CPU |
| **대표 결과** | Frame당 16.72 ms(≈ 60 FPS), tracking 시간은 ORB-SLAM2의 0.84배. TUM에서 ATE는 가장 정확한(실시간이 아닌) 방법과 0.001–0.007 m 차이 |
| **코드** | 공개: github.com/yuhaozhang7/NGD-SLAM |

## 왜 이 논문인가

주차장을 천천히 도는 차의 카메라에는 빠져나가는 차와 엘리베이터로 걸어가는 사람이 함께 찍힙니다. 세상이 멈춰 있다고 가정하는 visual SLAM은 걸어가는 사람 위에도 landmark를 만듭니다. 그러고 나서 사람이 움직인 것을 **카메라**가 움직였다고 해석합니다.

흔한 해법은 매 영상에 신경망을 돌려 사람을 가린 뒤에 카메라를 tracking하는 것입니다. 잘 동작하지만 tracker의 속도가 신경망의 속도에 묶입니다. GPU가 있으면 견딜 만합니다. 하지만 GPU가 없거나 GPU를 이미 인지 모듈이 다 쓰고 있는 차량 컴퓨터에서는 SLAM front end가 카메라 주기를 따라가지 못합니다.

이 논문을 읽을 이유는 두 가지입니다. 첫째, 이 시스템 밖에서도 그대로 쓸 수 있는 단순한 설계 패턴을 보여 줍니다. 느린 신경망은 제 속도로 돌게 두고, 그 사이의 공백은 값싼 고전 영상 처리로 메우는 방식입니다. 둘째, 대부분의 dynamic SLAM 논문이 건너뛰는 평가 문제를 짚습니다. 실시간이 아닌 방법은 실제로는 frame을 버려야 하는데, 논문에 실린 정확도에는 그 손해가 들어 있지 않습니다.

## 먼저 알아둘 것

- **Feature 기반 visual SLAM(ORB-SLAM3).** 영상마다 눈에 띄는 모서리(keypoint)를 고르고, 각 점을 짧은 이진 코드(ORB descriptor)로 표현합니다. 영상의 descriptor를 지도에 이미 있는 3D 점(map point)의 descriptor와 맞춰 보면, 알고 있는 3D 점이 지금 영상의 어디에 보이는지 알 수 있습니다. 그 3D 점들을 영상에 투영했을 때 관측된 픽셀과 가장 잘 맞는 카메라 자세가 pose입니다. ORB-SLAM3는 매 frame마다 이 과정을 거치고, ORB feature 추출은 tracking에서 시간이 많이 드는 부분입니다.
- **Keyframe.** 모든 frame을 저장하지는 않습니다. 시야가 충분히 바뀌어 새 map point가 필요해지면 그 frame을 keyframe으로 삼습니다. Keyframe만 mapping thread로 넘어가고, mapping thread는 뒤에서 지도를 다듬습니다. 그 사이의 frame(non-keyframe)은 pose만 구하면 됩니다.
- **움직이는 물체가 문제인 이유.** Pose 계산은 모든 map point가 가만히 있다고 가정합니다. Keypoint의 30%가 왼쪽으로 걷는 사람 위에 있으면, solver는 그 움직임의 일부를 카메라가 오른쪽으로 움직인 것으로 설명합니다. 논문의 ablation(구성 요소별 비교 실험)을 보면 얼마나 심한지 알 수 있습니다. Mask를 쓴 시스템의 오차가 0.015 m인 sequence에서 ORB-SLAM3의 오차는 0.390 m입니다.
- **Detection과 segmentation.** YOLO 같은 object detector는 물체마다 bounding box(경계 상자)를 내놓습니다. Mask R-CNN 같은 segmentation network는 픽셀 단위 mask를 내놓습니다. SLAM에 필요한 것은 mask입니다. 사람 위의 keypoint는 버리고 바로 옆의 keypoint는 살려야 하기 때문입니다. 하지만 mask는 훨씬 비쌉니다. 더 가벼운 YOLO조차 논문의 CPU에서는 영상 한 장에 30–40 ms가 걸리고, 30 Hz 카메라의 frame 간격인 33.3 ms를 이미 넘습니다.
- **Lucas-Kanade(LK) optical flow.** 한 영상의 점을 다음 영상에서 따라가는 고전 기법입니다. 점의 밝기가 그대로이고 조금만 움직인다고 가정하고, 두 영상의 patch가 가장 잘 겹치는 작은 이동량을 찾습니다. Descriptor가 필요 없고 점 하나당 계산이 매우 가볍습니다. 대신 조명이 바뀌거나 움직임이 크면 점을 놓칩니다.
- **PnP와 RANSAC.** PnP(Perspective-n-Point)는 "3D 점과 그 점이 보이는 픽셀" 쌍 n개로 카메라 pose를 계산합니다. EPnP는 그 빠른 변형입니다. RANSAC은 무작위로 고른 일부 쌍으로 계산을 반복해 가장 많은 쌍이 동의하는 pose를 남깁니다. 그래서 잘못된 쌍(outlier, 이상치)이 몇 개 섞여도 결과가 망가지지 않습니다.

## 문제

Deep learning mask를 쓰면 dynamic SLAM은 정확해집니다. 문제는 신경망이 파이프라인의 어디에 놓이느냐입니다. 논문은 방법들을 **tracking time ratio**로 비교합니다. 각 방법의 frame당 tracking 시간을 같은 장비에서 잰 ORB-SLAM2의 시간으로 나눈 값이고, 각 방법의 원 논문에 실린 값을 가져왔습니다. 저자들의 노트북에서 ORB-SLAM2는 약 20 ms가 걸리므로, ratio가 1.65보다 작으면 30 FPS입니다.

| 접근 | 동작 방식 | 한계 |
|---|---|---|
| 매 frame mask 후 tracking(DynaSLAM, Mask R-CNN) | Tracker가 매 frame의 픽셀 mask를 기다립니다 | GPU를 쓰고도 ratio 15.94. 실시간과 거리가 멉니다 |
| Feature 추출과 병렬로 도는 semantic thread(DS-SLAM, CFP-SLAM) | 신경망이 ORB 추출과 나란히 돌지만, tracker는 **이 frame의** mask가 나와야 끝낼 수 있습니다 | Ratio 2.07, 1.72. Tracking과 신경망의 의존 관계가 남아 있어 이득이 제한적이라고 논문은 설명합니다 |
| Keyframe에만 신경망 적용(RDS-SLAM, TRS-SLAM, Detect-SLAM) | 대부분의 frame에서 신경망을 건너뜁니다 | 평균 시간은 크게 줄지만(TRS-SLAM 1.06) non-keyframe에 최신 mask가 없어 정확도가 떨어집니다 |
| 대형 segmentation model과 무거운 최적화(USD-SLAM, DFS-SLAM) | SAM과 SegGPT를 쓰거나, semantic 정보를 깊이 융합하고 static point를 추가로 최적화합니다 | 정확도는 가장 좋지만(DFS-SLAM) GPU를 쓰고도 ratio 2.77, 3.13 |
| 기하 조건만 사용 | 신경망 없이 epipolar 조건이나 multi-view 조건에 어긋나는 점을 걸러냅니다 | Semantic mask보다 정확도가 확실히 낮다고 인용됩니다 |

마지막 줄을 뺀 모든 방법이 GPU를 썼습니다. 이 논문의 목표는 그 반대편입니다. 실시간이면서 CPU만 쓰고, 정확도는 최고 수준에 가까워야 합니다.

이 표에는 숨은 비용도 있습니다. Ratio가 3인 방법은 30 Hz 영상을 실시간으로 처리할 수 없습니다. Pose 출력이 카메라보다 점점 늦어지거나, frame을 건너뛰어야 합니다. 논문에 실리는 정확도는 보통 시간이 얼마나 걸리든 모든 frame을 넣어서 계산한 값입니다. 로봇에 그대로 올릴 수 없는 시스템의 성능인 셈입니다.

## 핵심 아이디어

두 아이디어 모두 필요 없는 곳에 시간을 쓰지 않는다는 원칙에서 나왔습니다.

1. **Mask propagation(mask 전파).** Detector는 자기 thread에서 돌고, 손이 빌 때마다 그 시점의 가장 최신 frame을 처리합니다. Tracker는 기다리지 않습니다. 가장 최근에 완성된 mask, 즉 n frame 전의 mask를 가져와 현재 frame으로 옮깁니다. 옛 mask 위에서 점을 뽑고, LK optical flow로 따라가고, 점들이 도착한 자리 주변에 mask를 다시 만듭니다. 여기에 걸리는 시간은 수 ms입니다.
2. **Hybrid tracking.** ORB 추출과 매칭은 지도에 descriptor가 필요한 keyframe에서만 합니다. 나머지 frame은 직전 frame의 정적 keypoint를 LK optical flow로 따라간 뒤 EPnP와 RANSAC으로 pose를 구합니다.

**비유.** 운전 중인데 조수석 동승자가 도로 상황을 대신 읽어 줍니다. 다만 느립니다. 자전거가 나타나고 1초쯤 지나서야 "오른쪽에 자전거"라고 말합니다. 그렇다고 다음 안내가 나올 때까지 매번 차를 세우지는 않습니다. 한번 자전거를 알려 주면 그다음부터는 운전자가 곁눈으로 직접 따라가면 되고, 그건 쉽습니다. 동승자의 일은 **무엇이** 있는지 알아채는 것이고, 운전자의 일은 안내와 안내 사이에 그것을 계속 따라가는 것입니다. YOLO가 동승자이고 optical flow가 곁눈입니다.

| | 기존 | NGD-SLAM |
|---|---|---|
| Frame i의 mask를 만드는 시점 | 신경망이 frame i를 처리할 때 | Frame i − n의 mask를 전파해서 |
| Tracker가 신경망을 기다리는가 | 매 frame(또는 매 keyframe) 기다립니다 | 기다리지 않습니다 |
| Tracker 안에서 mask에 드는 비용 | 신경망 forward pass 한 번 | 고전 영상 처리 7.92 ms |
| Non-keyframe tracking | ORB 추출 + 매칭 | LK optical flow + EPnP/RANSAC, 3.04 ms |
| 하드웨어 | CPU + GPU | CPU |

## 작동 방식

시스템은 RGB-D 모드의 ORB-SLAM3에 thread 하나(semantic thread)를 더하고 tracking front end를 새로 짠 것입니다.

```flow
1. 별도 thread에서 detection과 segmentation | YOLO가 최신 frame에서 box를 찾고, depth로 box를 픽셀 mask로 바꿉니다. 30–40 ms가 걸리지만 tracking을 막지 않습니다.
2. 옛 mask 위에서 점 뽑기 | 15×15 픽셀 격자에서, frame i − n의 mask에 걸린 칸마다 FAST corner 하나(없으면 임의의 픽셀)를 고릅니다.
3. 점을 현재 frame으로 추적 | Lucas-Kanade optical flow로 뽑은 점을 frame i까지 따라갑니다.
4. Clustering 후 mask 다시 만들기 | DBSCAN이 추적된 점을 물체별로 묶고 동떨어진 점을 버립니다. Depth로 각 cluster를 온전한 mask로 키웁니다.
5. Optical flow로 카메라 tracking | 직전 frame의 정적 keypoint를 LK로 따라가고 EPnP + RANSAC으로 pose를 구합니다.
6. Keyframe이면 ORB로 tracking | ORB를 추출해 mask 안의 feature를 버리고, map point와 매칭한 뒤 reprojection error를 최소화합니다.
```

![Figure 1. Tracking 파이프라인입니다. 파란 상자가 tracking thread, 주황 상자가 semantic thread입니다. 실선 화살표를 왼쪽에서 오른쪽으로 따라가 보면, 첫 frame 이후의 모든 frame이 mask propagation과 optical flow tracking을 거치고, keyframe이 필요할 때만 ORB 추출과 keyframe tracking을 추가로 거칩니다. 신경망과 닿는 곳은 점선 화살표뿐입니다. Frame은 input buffer로 들어가고 mask는 output buffer에서 나옵니다. (논문 그림)](fig1.jpg)

Figure 1에서 "Mask Propagation"이 "Detection and Segmentation"을 기다리게 만드는 화살표가 없다는 점을 보세요. Output buffer에서 올라오는 점선 화살표는 "거기 있는 것을 쓴다"는 뜻일 뿐입니다.

2–4단계를 합친 것이 논문이 말하는 mask propagation 함수입니다.

```
M_i = f_prop( I_i , I_{i−n} , D_{i−n} , M_{i−n} ),   n > 0
```

`I_i`는 현재 영상이고, `I_{i−n}`, `D_{i−n}`, `M_{i−n}`은 n frame 전의 영상, depth 영상, mask입니다. 풀어 쓰면, 지금의 mask를 지금의 영상과 과거 frame에 대해 알고 있는 정보로 계산한다는 뜻입니다. n이 작을수록 점이 이동할 거리가 짧아 함수가 빨라집니다.

![Figure 2. 여섯 단계로 이루어진 mask propagation입니다. 윗줄(이전 frame)은 YOLO box, depth로 만든 mask, 그 위에서 뽑은 점입니다. 아랫줄(현재 frame, 오른쪽에서 왼쪽으로 읽습니다)은 optical flow로 추적한 점, cluster로 묶인 점, 예측된 mask입니다. 두 frame은 비슷해 보이지만 서로 다른 영상입니다. (논문 그림)](fig2.jpg)

### 1단계: 별도 thread에서 detection과 segmentation

**입력**은 RGB 영상과 depth 영상이고, **출력**은 그 영상 속 동적 물체의 픽셀 mask입니다.

Semantic thread에는 한 칸짜리 buffer가 두 개 있습니다. Tracking thread는 새 frame(영상과 depth)을 **input buffer**에 넣습니다. 신경망은 손이 비면 buffer에 들어 있는 frame을 가져가므로 항상 가장 최신 frame을 처리하고, 대기열이 쌓일 일이 없습니다. 결과(영상과 mask)는 **output buffer**에 들어가고 tracker가 여기서 꺼내 씁니다.

Thread 안에서는 두 가지 일이 일어납니다.

- **Detection.** "비교적 가벼운" YOLO 모델이 bounding box를 내놓습니다. 어떤 YOLO 버전인지, 크기가 얼마인지는 논문에 없습니다. 모델이 가벼우면 이득이 두 가지입니다. CPU 부담이 줄고, n이 작아져서 옛 frame과 현재 frame이 여전히 비슷하게 보입니다.
- **Depth를 이용한 segmentation.** Box는 mask가 아닙니다. 서 있는 사람을 둘러싼 box의 모서리에는 뒤쪽 벽이 보입니다. 논문은 depth 영상으로 box를 mask로 바꾸는데, 여기에는 가정이 하나 있습니다. Box가 물체에 딱 맞아서 물체가 box의 대부분을 차지한다는 가정입니다. Box 안에서 물체와 depth가 같은 픽셀만 남깁니다. 그다음 **connected component labeling**(서로 붙어 있는 픽셀 덩어리 찾기)으로, depth는 비슷하지만 본체에 붙어 있지 않은 영역을 제거합니다. 사람과 같은 거리에 놓인 의자가 그런 예입니다. 마지막으로 mask를 **dilation**, 즉 바깥으로 조금 넓혀서 물체 윤곽의 믿기 어려운 픽셀까지 덮습니다.

Depth 판정 기준과 dilation 크기는 논문에 없습니다. "물체와 depth가 같다"는 말은 box 안에서 가장 많이 나타나는 depth에 가깝다는 뜻이라고 저희는 읽었습니다. 정확한 내용은 공개된 코드에서 확인해야 합니다.

Segmentation network 대신 detector와 depth를 쓰는 이유는 detector가 훨씬 싸고, RGB-D 카메라는 depth를 그냥 주기 때문입니다. 그 대가로 이 방법은 depth 영상이 있어야만 동작합니다.

### 2단계: 옛 mask 위에서 점 뽑기

**입력**은 output buffer에서 꺼낸 mask `M_{i−n}`과 영상 `I_{i−n}`이고, **출력**은 mask가 덮은 물체마다 고르게 퍼진 "동적 keypoint" 집합입니다.

영상을 15×15 픽셀 칸으로 나눕니다. 칸마다 mask에 속한 픽셀을 FAST corner detector로 검사합니다. FAST는 후보 픽셀 둘레의 원형 픽셀들을 보고, 그중 길게 이어진 구간이 중심보다 확실히 밝거나 어두우면 corner로 판정합니다. 임계값은 ORB-SLAM3가 쓰는 값입니다. 칸 안에서 corner 점수가 가장 높은 픽셀을 고릅니다. 검사를 통과한 픽셀이 없으면 그 칸에서 임의의 픽셀 하나를 대신 고릅니다.

이렇게 설계한 이유는 다음과 같습니다.

- **격자**를 쓰면 점이 물체 전체에 고르게 퍼집니다. 무늬가 많은 셔츠만이 아니라 윤곽 전체가 표현됩니다.
- **Corner**는 영상 gradient가 강한 곳에 있고, LK optical flow가 점을 안정적으로 따라가려면 바로 그런 곳이 필요합니다.
- **임의 픽셀로 대체**하는 규칙 덕분에 무늬 없는 영역(단색 코트)에도 점이 생깁니다.

규모를 가늠해 보겠습니다(저희 계산입니다). TUM 영상은 640×480이므로 격자는 약 42 × 32칸입니다. 150 × 300 픽셀을 차지하는 사람은 약 10 × 20칸에 걸치므로, 그 사람에 대해 추적하는 점은 많아야 200개쯤입니다. 계산량이 아주 적습니다.

### 3단계: 점을 현재 frame으로 추적

**입력**은 `I_{i−n}`에서 뽑은 점이고, **출력**은 `I_i`에서의 그 점들의 위치입니다.

각 점을 Lucas-Kanade optical flow로 따라갑니다. 출발점은 밝기 불변 가정입니다.

```
I(x + dx, y + dy, t + dt) = I(x, y, t)
```

`I(x, y, t)`는 시각 t에 픽셀 (x, y)의 밝기 값입니다. 점이 (dx, dy)만큼 움직인 뒤에도 똑같이 보인다는 뜻입니다. 좌변을 1차까지 전개하면 다음과 같습니다.

```
I(x + dx, y + dy, t + dt) ≈ I(x, y, t) + (∂I/∂x)·dx + (∂I/∂y)·dy + (∂I/∂t)·dt
```

두 식을 합치면 더해진 세 항의 합이 0이어야 합니다. 즉 `(∂I/∂x)·dx + (∂I/∂y)·dy = −(∂I/∂t)·dt`입니다. 고정된 픽셀에서 시간에 따라 보이는 밝기 변화는 영상 gradient가 그 픽셀 위를 미끄러져 지나간 결과라는 뜻입니다.

두 줄짜리 예를 들어 보겠습니다. 이해를 돕기 위해 지어낸 숫자입니다. 영상이 오른쪽으로 한 픽셀 갈 때마다 밝기가 10씩 커지고(∂I/∂x = 10), 세로 방향으로는 변화가 없으며(∂I/∂y = 0), 두 frame 사이에 그 픽셀이 20만큼 어두워졌다고 합시다. 그러면 10·dx = 20이므로 patch는 오른쪽으로 2픽셀 움직였습니다. 이 픽셀 하나만으로는 dy를 정할 수 없다는 점도 보입니다. 픽셀 하나는 미지수 두 개에 대해 식 하나만 줍니다.

그래서 LK는 작은 window 안의 픽셀이 모두 함께 움직인다고 가정합니다. Window의 픽셀마다 식이 하나씩 나오고, window 전체의 밝기 오차 합을 최소로 만드는 least-squares 해가 (dx, dy)입니다. 이때 window 안에 두 방향 이상의 gradient가 있어야 하고, 2단계에서 corner를 우선하는 이유가 여기에 있습니다.

LK는 움직임이 작을 때만 맞습니다. 그래서 n이 크면 frame i − n에서 frame i로 한 번에 건너뛰지 않고, 중간 frame을 하나씩 거쳐 추적합니다.

### 4단계: Clustering 후 mask 다시 만들기

**입력**은 현재 frame에서 추적된 점이고, **출력**은 예측 mask `M_i`입니다.

**Clustering.** 추적된 점을 DBSCAN으로 묶습니다. DBSCAN은 가까이에 이웃이 충분히 많은 점들을 한 그룹으로 묶고, 홀로 떨어진 점은 noise로 표시하는 clustering 기법입니다. 여기서 하는 일은 두 가지입니다. 서로 다른 사람에 속한 점을 분리하고, 잘못 추적되어 나머지와 멀리 떨어진 점을 버립니다. DBSCAN의 반경과 최소 점 개수는 논문에 없습니다.

**Prediction.** 각 cluster는 동적 물체 하나가 지금 어디에 있는지 알려 줍니다. 그다음 cluster에 속한 점들의 depth를 이용해 그 물체의 "정확한 형태"의 mask를 복원합니다. 1단계의 depth segmentation과 같은 발상입니다. 논문은 이 단계를 더 자세히 설명하지 않습니다. f_prop의 식에는 과거 depth 영상 `D_{i−n}`만 들어 있는데, 현재 영상에서 mask를 키우려면 현재 영상의 depth가 필요합니다. Cluster의 점들이 depth 범위를 정하고, 현재 frame에서 cluster 주변에 있으면서 그 범위에 드는 픽셀이 mask가 된다고 저희는 읽었습니다. 이 부분은 해석으로 받아들여 주세요.

**신경망이 줄 것이 없을 때.** 출발점으로 삼을 신경망 mask가 없을 때도 있습니다. 논문이 든 예는 카메라가 회전해서 YOLO가 사람을 검출하지 못하는 경우입니다. 이때는 시스템이 직전에 스스로 예측한 mask를 전파합니다.

```
M^p_i = f_prop( I_i , I_{i−1} , D_{i−1} , M^p_{i−1} )   output buffer가 비어 있을 때
M^p_i = f_prop( I_i , I_{i−n} , D_{i−n} , M^s_{i−n} )   그 밖의 경우
```

위 첨자 p는 propagation으로 예측한 mask, s는 semantic thread의 segmentation이 만든 mask를 뜻합니다. 신경망 mask가 있으면 그것을 쓰고, 없으면 직전 예측 mask를 한 frame 앞으로 옮긴다는 뜻입니다. 이 과정은 frame마다 계속 반복할 수 있습니다. 그래서 detector가 계속 아무것도 보지 못해도, 동적 물체가 화면을 벗어날 때까지 mask가 유지됩니다.

Robustness(강건성)에 중요한 세부 사항이 하나 있습니다. 매 frame마다 가장 새 mask에서 점을 **다시** 뽑습니다(2단계). 같은 점을 여러 frame에 걸쳐 계속 따라가지 않습니다. 흘러가 버렸거나 가려진 점은 다음 차례에 자연히 빠지므로 오차가 쌓이지 않습니다.

![Figure 3. 카메라가 크게 기울어져 YOLO가 아무것도 검출하지 못하는 60 frame 구간에서 고른 네 장면입니다. 매 frame의 mask를 직전 예측 mask에서 전파하기 때문에 초록색 mask가 계속 사람을 따라갑니다. (논문 그림)](fig3.jpg)

Figure 3이 이 대체 경로가 동작하는 모습입니다. 60 frame은 30 Hz에서 2초이고, 그동안 mask의 형태가 유지됩니다.

### 5단계: Optical flow로 카메라 tracking

**입력**은 직전 frame의 keypoint 가운데 mask 밖에 있고 3D map point가 있는 점들이고, **출력**은 현재 frame의 카메라 pose `T_flow`입니다.

ORB-SLAM3는 매 frame마다 ORB feature를 새로 추출해 descriptor로 map point와 매칭합니다. NGD-SLAM은 non-keyframe에서 이 과정을 생략합니다. 직전 frame의 정적 keypoint를 같은 LK 기법으로 현재 frame까지 따라가면 "3D map point와 현재 frame의 2D 픽셀" 쌍이 생깁니다. 이 쌍들로 EPnP가 pose를 계산하고, RANSAC과 함께 반복하면서 다수와 맞지 않는 쌍을 제거합니다. 제거된 outlier는 이후 tracking에서도 빠집니다.

논문이 든 설계 이유는 두 가지입니다.

1. **Mask가 불완전할 때의 강건성.** Mask propagation은 이미 있는 mask만 옮길 수 있습니다. 신경망 결과가 두 번 나오는 **사이에** 화면으로 들어온 사람은 현재 frame에는 있지만 옛 mask에는 없으므로 아무것도 그 사람을 가려 주지 않습니다. 이때 ORB feature를 새로 추출하면 일부가 그 사람 위에 생기고 map point와 매칭될 수 있습니다(Figure 4의 빨간 상자). Optical flow tracking은 새 점을 만들지 않습니다. 직전 frame에서 정적이었던 점만 따라가므로 새로 들어온 사람은 pose 계산에 끼어들지 못합니다.
2. **속도.** Tracking에서 시간이 많이 드는 ORB 추출을 통째로 건너뜁니다. Optical flow tracking에는 3.04 ms가 걸립니다.

![Figure 4. 사람이 오른쪽에서 들어오는 연속된 네 순간입니다. 윗줄은 매 frame에서 ORB feature를 새로 추출해 map point와 매칭한 경우로, 사람 위에 매칭이 생깁니다(셋째, 넷째 영상의 빨간 상자). 아랫줄은 optical flow가 같은 정적 점을 계속 따라간 경우로, 사람 위에는 점이 하나도 없습니다. (논문 그림)](fig4.jpg)

### 6단계: Keyframe이면 ORB로 tracking

**입력**은 현재 frame, mask, 초기 pose이고, **출력**은 다듬어진 pose, 새 map point, mapping thread로 넘길 keyframe입니다.

5단계가 끝나면 시스템은 새 keyframe이 필요한지 판단합니다. 논문은 판단 기준을 따로 적지 않았습니다. ORB-SLAM3의 기준을 그대로 물려받은 것으로 보입니다. 필요 없으면 optical flow로 구한 pose가 출력이고 그 frame은 끝납니다. 필요하면 다음을 수행합니다.

1. 현재 frame에서 ORB feature를 추출하고, mask 안에 있는 feature는 모두 버립니다.
2. 초기 pose로 map point를 영상에 투영해 매칭을 찾습니다.

```
T_init = T_flow                         optical flow tracking이 성공한 경우
T_init = (T_{t−1} · T_{t−2}⁻¹) · T_{t−1}   그 밖의 경우
```

둘째 줄은 등속 가정에 따른 추정입니다. `T_{t−1} · T_{t−2}⁻¹`은 직전 두 frame 사이의 움직임이고, 이것을 한 번 더 적용합니다. 직전 두 frame 사이에 카메라가 2 cm 전진했다면 이번에도 2 cm 전진했다고 추정합니다.

3. `T_init`에서 출발해 Levenberg-Marquardt 방법으로 reprojection error(재투영 오차)를 최소화해 pose를 다듬습니다.

```
e = ½ · Σ_i ‖ u_i − (1/s_i) · K · T · P_i ‖²
```

`P_i`는 3D map point, `T`는 구하려는 카메라 pose, `K`는 카메라 내부 파라미터(초점 거리와 주점), `s_i`는 카메라 좌표계에서 본 그 점의 depth, `u_i`는 그 점이 실제로 관측된 픽셀입니다. 모든 map point를 영상에 투영했을 때 feature가 발견된 픽셀 위에 떨어지도록 카메라를 움직인다는 뜻입니다.

두 줄짜리 예를 들어 보겠습니다. 이해를 돕기 위해 지어낸 숫자입니다. Map point 하나가 카메라 앞 2.0 m, 오른쪽 0.5 m에 있습니다. 초점 거리가 525픽셀이고 주점이 320번째 열이면 이 점은 525 · 0.5 / 2.0 + 320 = 451.25번째 열에 투영됩니다. 매칭된 ORB feature가 453번째 열에 있으면 잔차는 1.75픽셀이고, optimizer는 다른 점들의 잔차와 함께 이 값이 줄어들도록 pose를 조금씩 고칩니다.

Keyframe에서 ORB를 유지하는 목적은 세 가지입니다. 첫째, ORB-SLAM3의 covisibility graph와 local map이 계속 동작합니다. 둘 다 keyframe끼리 공유하는 ORB feature로 연결되기 때문입니다. 둘째, 새 map point를 추가합니다. Optical flow만으로는 할 수 없는 일입니다. 셋째, **예비 tracker** 역할을 합니다. Motion blur나 조명 변화로 optical flow가 실패하면 등속 추정에서 출발한 ORB 매칭이 대신합니다. ORB descriptor가 그런 조건에 더 잘 버티기 때문입니다. ORB-SLAM3와 마찬가지로 keyframe은 이후 local mapping thread로 넘어가 추가로 최적화됩니다.

## 예시로 따라가기

**1부. 시계로 본 1초.** 아래 시간은 논문의 평균값(Table IV, V)이고, 그것을 엮은 일정은 저희 계산입니다.

카메라는 33.3 ms마다 frame을 하나씩 줍니다. Frame 100이 도착했고 output buffer에는 frame 98의 mask가 들어 있다고 합시다(n = 2).

| Frame 100 도착 후 시간 | Tracking thread가 하는 일 |
|---|---|
| 0 ms | Frame 100을 YOLO용 input buffer에 넣습니다. Output buffer에서 frame 98의 mask를 꺼냅니다 |
| 0 → 7.92 ms | Mask propagation: mask 98에서 점을 뽑아 frame 99를 거쳐 frame 100까지 추적하고, clustering 후 mask를 다시 만듭니다 |
| 7.92 → 10.96 ms | 정적 keypoint의 optical flow tracking, EPnP + RANSAC. Pose가 나옵니다 |
| 10.96 ms | Keyframe이 필요 없으므로 pose를 출력합니다. Frame 101까지 약 22 ms가 남습니다 |

이번에는 frame 101에서 keyframe이 필요하다고 합시다.

| Frame 101 도착 후 시간 | Tracking thread가 하는 일 |
|---|---|
| 0 → 10.96 ms | 위와 같이 mask propagation과 optical flow tracking |
| 10.96 → 30.69 ms | ORB 추출, mask 안의 feature 제거, map point 매칭, 최적화: 19.73 ms |
| 30.69 ms | Pose를 출력합니다. 여전히 33.3 ms 안입니다 |

그동안 YOLO는 자기 thread에서 영상 한 장에 30–40 ms를 씁니다. YOLO가 끝낸 결과는 tracker가 다음에 꺼내 갈 mask가 될 뿐입니다.

"신경망을 기다리는" 설계와 비교해 봅시다. Ablation에서 잰 값은 frame당 54 ms입니다. 카메라는 1초에 30 frame을 주는데 처리할 수 있는 것은 1000 / 54 ≈ 18.5 frame뿐입니다. 1초마다 11–12 frame을 버리거나, 1초 주행할 때마다 출력이 0.62초씩 더 늦어집니다.

논문이 보고한 전체 평균은 16.72 ms입니다. Non-keyframe이 약 10.96 ms, keyframe이 30.69 ms라면 이 평균은 전체 frame의 약 29%가 keyframe이라는 뜻입니다((16.72 − 10.96) / 19.73). 논문에 있는 숫자가 아니라 저희가 어림한 값이고, frame마다 드는 다른 부가 시간은 무시했습니다.

**2부. 논문이 보여 주는 두 사례.**

- **Detector가 아무것도 못 볼 때(Figure 3).** 카메라가 기울어져 YOLO가 사람을 검출하지 못하고, output buffer는 비어 있습니다. 60 frame 동안 frame i의 mask를 frame i − 1의 예측 mask로 만듭니다. 2초 내내 사람은 mask에 가려져 있습니다.
- **사람이 화면에 들어올 때(Figure 4).** 새로 들어온 사람은 옛 mask에 없으므로 mask propagation이 아직 가려 주지 못합니다. Non-keyframe에서는 문제가 되지 않습니다. Optical flow tracking은 직전 frame에서 이미 정적이었던 점만 따라가기 때문입니다. 이 구간에서 ORB feature를 새로 추출하는 tracker라면 일부가 그 사람 위에서 매칭됩니다.

## 결과

**실험 구성.** 30 Hz로 촬영한 RGB-D dataset 두 개를 씁니다. TUM에서는 움직임이 큰 "walking" sequence 네 개를 모두 씁니다. 두 사람이 책상 주위를 걸어 다니고, 한 사람은 무늬가 많은 체크 셔츠를 입고 있습니다. Sequence 이름은 카메라 움직임을 나타냅니다. 축 방향 이동(xyz), roll-pitch-yaw 회전(rpy), 반구 궤적(half), 거의 정지한 카메라(static)입니다. BONN에서는 군중, 물건을 옮기는 사람, 나란히 걷는 사람들, 걷는 사람을 따라가는 카메라가 나오는 sequence 아홉 개를 씁니다.

**Metric.** ATE(Absolute Trajectory Error)는 추정 궤적과 실제 궤적을 정렬한 뒤의 위치 차이 RMSE이고 단위는 m입니다. 전체 궤적의 일관성을 봅니다. RPE(Relative Pose Error)는 일정 구간의 drift를 재는데, 여기서는 1초(30 frame)이므로 translation은 m/s, rotation은 °/s입니다. 모두 낮을수록 좋습니다. 속도는 frame당 tracking 시간이고, 앞에서 설명한 ORB-SLAM2 대비 ratio로 나타냅니다.

모든 실험은 실시간이 아닌 방법도 포함해 모든 frame을 처리한 결과입니다. 장비는 AMD Ryzen 7 4800H CPU와 RTX 2060 GPU가 달린 노트북이고, NGD-SLAM은 GPU를 쓰지 않습니다.

**TUM, ATE RMSE (m).** "실시간" 열은 논문의 Table III을 따랐습니다.

| 방법 | ATE m (xyz / rpy / half / static) | 실시간? |
|---|---|---|
| DynaSLAM | 0.015 / 0.036 / 0.027 / 0.007 | 아니오 |
| DS-SLAM | 0.025 / 0.444 / 0.030 / 0.008 | 아니오 |
| RDS-SLAM | 0.057 / 0.160 / 0.081 / 0.008 | 아니오 |
| TRS-SLAM | 0.019 / 0.037 / 0.029 / 0.011 | 예 |
| CFP-SLAM | 0.015 / 0.041 / 0.023 / 0.007 | 거의 |
| USD-SLAM | 0.035 / 0.035 / 0.020 / – | 아니오 |
| DFS-SLAM | 0.013 / 0.027 / 0.018 / 0.006 | 아니오 |
| **NGD-SLAM** | 0.015 / 0.034 / 0.024 / 0.007 | 예, CPU만 사용 |

**TUM, RPE RMSE** (USD-SLAM과 DFS-SLAM은 RPE를 보고하지 않았습니다).

| 방법 | Translation m/s (xyz / rpy / half / static) | Rotation °/s (xyz / rpy / half / static) |
|---|---|---|
| DynaSLAM | 0.021 / 0.045 / 0.028 / 0.008 | 0.452 / 0.902 / 0.737 / 0.258 |
| DS-SLAM | 0.033 / 0.150 / 0.030 / 0.010 | 0.826 / 3.004 / 0.814 / 0.269 |
| RDS-SLAM | 0.042 / 0.132 / 0.048 / 0.022 | 0.922 / 13.169 / 1.883 / 0.494 |
| TRS-SLAM | 0.023 / 0.047 / 0.042 / 0.011 | 0.636 / 1.058 / 0.965 / 0.287 |
| CFP-SLAM | 0.019 / 0.054 / 0.027 / 0.009 | 0.620 / 1.052 / 0.785 / 0.254 |
| **NGD-SLAM** | 0.020 / 0.044 / 0.025 / 0.009 | 0.470 / 0.889 / 0.695 / 0.262 |

**BONN, ATE RMSE (m).** 여기서 NGD-SLAM 외에 (거의) 실시간인 방법은 ACEFusion뿐이고, ACEFusion은 GPU를 씁니다. "–"는 보고되지 않은 값입니다.

| Sequence | DynaSLAM / ReFusion / ACEFusion / USD-SLAM | NGD-SLAM |
|---|---|---|
| crowd | 0.016 / 0.204 / 0.016 / – | 0.024 |
| crowd2 | 0.031 / 0.155 / 0.027 / 0.028 | **0.025** |
| crowd3 | 0.038 / 0.137 / 0.023 / 0.026 | 0.033 |
| mov_no_box | 0.232 / 0.071 / 0.070 / – | **0.016** |
| mov_no_box2 | 0.039 / 0.179 / 0.029 / 0.178 | 0.036 |
| person_track | 0.061 / 0.289 / 0.070 / 0.028 | 0.046 |
| person_track2 | 0.078 / 0.463 / 0.071 / 0.041 | 0.062 |
| synchronous | 0.015 / 0.441 / 0.014 / – | 0.028 |
| synchronous2 | 0.009 / 0.022 / 0.010 / – | **0.009** |

**Tracking time ratio** (tracking 시간 ÷ ORB-SLAM2의 tracking 시간. 1.65보다 작으면 30 FPS).

| 방법 | Ratio | 실시간 | 장치 |
|---|---|---|---|
| ORB-SLAM2 (정적 환경용) | 1.00 | 예 | CPU |
| ORB-SLAM3 (정적 환경용) | 0.98 | 예 | CPU |
| DynaSLAM | 15.94 | 아니오 | CPU + GPU |
| DS-SLAM | 2.07 | 아니오 | CPU + GPU |
| RDS-SLAM | 2.00 | 아니오 | CPU + GPU |
| TRS-SLAM | 1.06 | 예 | CPU + GPU |
| CFP-SLAM | 1.72 | 거의 | CPU + GPU |
| USD-SLAM | 2.77 | 아니오 | CPU + GPU |
| DFS-SLAM | 3.13 | 아니오 | CPU + GPU |
| **NGD-SLAM** | **0.84** | 예 | CPU |

![Figure 5. 방법별 tracking time ratio입니다. 1.65에 그어진 빨간 점선이 실시간(30 FPS) 한계입니다. 확실히 그 아래에 있는 것은 TRS-SLAM과 NGD-SLAM(주황색, CPU만 쓰는 유일한 막대)뿐이고, CFP-SLAM은 바로 위에 걸쳐 있습니다. DynaSLAM 막대는 그래프 위쪽에서 잘렸고 실제 값은 15.94입니다. (논문 그림)](fig5.jpg)

**Keyframe 한 장에 드는 시간** (ms). Keyframe만 모든 구성 요소를 거치므로 최악의 경우에 해당합니다.

| Mask propagation | Optical flow tracking | ORB tracking | 합계 |
|---|---|---|---|
| 7.92 | 3.04 | 19.73 | 30.69 |

**Ablation, ATE RMSE (m)와 frame당 시간.** MP는 mask propagation, HS는 hybrid tracking strategy입니다. "개선"은 전체 시스템을 ORB-SLAM3와 비교한 값입니다.

| 구성 | ATE m (xyz / rpy / half / static) | Frame당 시간 |
|---|---|---|
| ORB-SLAM3 | 0.390 / 0.639 / 0.431 / 0.096 | 20 ms |
| + YOLO (tracker가 기다림) | 0.014 / 0.041 / 0.023 / 0.007 | 54 ms |
| + MP | 0.014 / 0.037 / 0.028 / 0.007 | 28 ms |
| + MP + HS (전체 시스템) | 0.015 / 0.034 / 0.024 / 0.007 | 17 ms |
| ORB-SLAM3 대비 개선 | 96% / 95% / 94% / 93% | 15% |

이 숫자들을 읽는 법은 다음과 같습니다.

- **정확도를 고치는 것은 mask이고, 두 기여는 속도에 관한 것입니다.** YOLO mask를 넣으면 오차가 0.10–0.64 m에서 0.007–0.041 m로 줄어듭니다. Mask propagation과 hybrid tracking은 정확도를 거의 그대로 두고(차이는 어느 방향으로든 0.007 m 이하) 시간을 54 ms에서 17 ms로 줄입니다.
- **두 기여가 각각 얼마나 빠르게 하는지 보입니다.** 신경망을 기다리지 않게 하면 54 ms가 28 ms로 줄어듭니다. Non-keyframe에서 ORB 추출을 건너뛰면 28 ms가 17 ms로 줄어들고, 이는 ORB-SLAM3 자체(20 ms)보다 빠릅니다.
- **전파한 mask에 오차가 없는 것은 아닙니다.** half sequence에서는 + MP가 YOLO를 기다리는 구성보다 나쁘고(0.028 대 0.023 m), hybrid strategy가 그 대부분을 회복합니다(0.024 m). rpy에서는 반대로 단계마다 좋아집니다(0.041 → 0.037 → 0.034 m). 논문은 이 작은 차이를 논의하지 않고 반복 실행 간 편차도 싣지 않았으므로, 큰 의미를 두기는 어렵습니다.
- **"실시간 방법 중 최고"는 근소한 차이입니다.** TUM ATE에서 NGD-SLAM은 xyz와 static에서 CFP-SLAM과 같고, rpy에서 앞서며(0.034 대 0.041 m), half에서는 뒤처집니다(0.024 대 0.023 m). 논문은 CFP-SLAM이 rpy에서 약한 이유를 회전 상황에서 epipolar 조건의 효과가 떨어지기 때문이라고 설명합니다. DFS-SLAM은 네 sequence 모두에서 0.001–0.007 m 차이로 가장 좋지만, GPU를 쓰면서 ORB-SLAM2의 3.13배 시간이 걸립니다.
- **BONN 결과는 엇갈립니다.** NGD-SLAM은 아홉 sequence 중 세 개에서 오차가 가장 낮습니다(그중 하나는 DynaSLAM과 동률). 사람이 물건을 옮기는 mov_no_box에서는 확실히 가장 좋습니다(0.016 m, 다음 방법은 0.070 m). 논문은 depth segmentation과 connected component 단계 덕분이라고 설명합니다. synchronous(0.028 m 대 0.014–0.015 m)와 crowd(0.024 대 0.016 m)에서는 확실히 뒤처집니다.
- **Ratio는 서로 다른 장비의 값입니다.** 각 ratio는 그 방법의 원 논문과 그 논문의 하드웨어에서 나왔습니다. ORB-SLAM2로 정규화해서 어느 정도 맞춰지지만 비교는 여전히 근사적이고, 논문도 "비교적 공정한" 비교라고만 표현합니다.

**실시간이 정확도에도 중요한 이유.** 저자들은 더 느린 시스템을 흉내 내려고 frame을 버려 가며 DynaSLAM을 TUM sequence 세 개에서 다시 돌렸습니다.

![Figure 6. 입력 frame rate를 30 FPS에서 15 FPS까지 낮췄을 때 DynaSLAM의 ATE입니다. 파란 선(xyz)과 초록 선(half)은 거의 변하지 않습니다. 주황 선(rpy, 빠른 카메라 회전)은 frame을 버릴수록 꾸준히 올라가고, 20 FPS와 15 FPS의 빨간 X는 tracking 실패가 포함된 실행을 뜻합니다. (논문 그림)](fig6.jpg)

Figure 6에서 xyz와 half 곡선은 거의 평평합니다. rpy에서는 오차가 30 FPS의 약 0.036 m에서 20 FPS의 약 0.044 m, 15 FPS의 약 0.052 m로 올라가고(그래프에서 읽은 값입니다), 낮춘 두 frame rate 모두에서 tracking 실패가 나타납니다. 카메라가 빠르게 회전할 때는 frame 간격이 너무 벌어져 매칭이 어려워지기 때문입니다. DynaSLAM의 실제 처리 속도는 15 FPS보다 훨씬 낮으므로(ratio 15.94), 실시간으로 돌렸을 때의 성능은 이 그래프의 어느 점보다도 나쁠 것입니다. DFS-SLAM과 USD-SLAM은 코드가 공개되지 않아 같은 실험을 하지 못했고, 저자들은 비슷하게 나빠질 가능성이 "매우 높다"고 말합니다.

## 한계

저자들이 밝힌 한계입니다.

- **RGB-D 전용.** Box를 mask로 바꾸는 단계와 mask를 다시 키우는 단계 모두 depth가 필요합니다. Monocular나 stereo 입력에는 segmentation network를 직접 쓰거나 학습 기반 depth 추정 모델을 붙이라고 제안합니다. 어느 쪽이든 이 방법이 피하려던 계산량이 다시 들어옵니다.
- **아는 class만 처리.** Detector의 class에 없는 물체는 다루지 못하고, 누군가 미는 의자처럼 "정적이지만 움직일 수 있는 물체"도 다루지 못합니다. 움직임을 확인하는 절차가 없습니다. 물체는 움직여서가 아니라 class 때문에 mask됩니다.

저희가 보기에 아쉬운 점입니다.

- **작은 규모의 실내, 사람 위주 평가.** TUM 네 개와 BONN 아홉 개 sequence가 전부이고, 모두 방 크기의 공간에서 사람이 움직이는 장면입니다. 차량도, 실외도, 넓은 공간도 없습니다.
- **노트북 CPU는 embedded 보드가 아닙니다.** 동기는 저전력 embedded 하드웨어인데 시간 측정은 모두 Ryzen 7 4800H에서 했습니다. 거기서도 keyframe은 33.3 ms 중 30.69 ms를 씁니다. 더 느린 프로세서에서는 keyframe부터 시간을 넘길 것입니다.
- **속도 비교가 간접적입니다.** Ratio는 다른 논문, 다른 장비의 값이고 대부분의 baseline을 다시 돌리지 않았습니다.
- **빠진 파라미터와 편차.** YOLO 버전, depth 임계값, dilation 크기, DBSCAN 설정이 논문에 없습니다. ORB-SLAM 계열은 실행할 때마다 결과가 달라지는데도 값이 하나씩만 실려 있습니다. 코드가 공개되어 있어 이 문제는 어느 정도 덜어집니다.
- **새로 나타난 물체에 대한 대책은 keyframe 사이에서만 동작합니다.** Optical flow tracking이 지켜 주는 것은 non-keyframe입니다. 새로 들어온 사람이 아직 mask되지 않은 상태에서 keyframe이 만들어지면 그 사람 위에서 ORB feature가 추출됩니다. 이런 일이 얼마나 자주 생기는지는 논문이 측정하지 않았습니다.
- **Frame을 버리는 실험은 baseline 하나뿐입니다.** Figure 6은 DynaSLAM만 다룹니다. 결론에서 더 빠른 카메라가 도움이 될 것이라고 말하지만, NGD-SLAM을 더 높은 frame rate에서 시험하지는 않았습니다.
- **Depth segmentation은 딱 맞는 box와 뚜렷한 depth 차이를 가정합니다.** 벽에 기댄 사람이나, 같은 거리에서 서로 닿아 있는 두 물체는 connected component 단계가 처리하기 어려울 것입니다. 논문에는 실패 사례가 없습니다.

## 궁금할 만한 질문

**Q. 그냥 GPU에서 YOLO를 돌리고 기다리면 안 되나요?**
이 논문이 겨냥하는 것은 GPU가 없거나, 무게와 전력과 발열 때문에 GPU를 쓰기 어려운 하드웨어입니다. 하지만 GPU가 있어도 이 아이디어는 쓸모가 있습니다. Tracker가 신경망을 기다리는 한 tracking 속도는 신경망 속도에 묶입니다. Mask propagation을 쓰면 tracker는 신경망과 상관없이 카메라 주기로 돌고, 신경망이 빨라지면 n이 작아질 뿐입니다.

**Q. Mask가 n frame 전 것인데, 움직이는 사람 위에 keypoint가 생기지 않나요?**
옛 mask를 그대로 쓰지 않습니다. Mask 위의 점을 현재 frame까지 추적하고 거기서 mask를 다시 만들기 때문에 mask가 사람을 따라갑니다. Ablation도 이를 뒷받침합니다. 전파한 mask를 쓸 때 ATE는 0.014 / 0.037 / 0.028 / 0.007 m이고, 매 frame YOLO를 기다릴 때는 0.014 / 0.041 / 0.023 / 0.007 m입니다. 진짜 빈틈은 옛 frame에 아예 없던 물체이고, 5단계가 그 경우를 막도록 설계되어 있습니다.

**Q. TRS-SLAM처럼 keyframe에만 신경망을 돌리는 것과 무엇이 다른가요?**
Keyframe 전용 방식은 신경망을 덜 자주 쓰고, 그 사이의 frame에는 최신 mask가 없습니다. NGD-SLAM은 가장 최근 mask를 전파해서 모든 frame에 mask를 줍니다. 논문의 표에서 TRS-SLAM은 GPU를 쓰면서 ratio 1.06, ATE 0.019 / 0.037 / 0.029 / 0.011 m이고, NGD-SLAM은 CPU만으로 0.84, 0.015 / 0.034 / 0.024 / 0.007 m입니다.

**Q. 속도 향상은 실제로 어디서 나오나요?**
두 곳에서 나오고, ablation이 둘을 구분해 보여 줍니다. Tracker를 YOLO에서 떼어 내면 기다리는 시간이 사라져 54 ms가 28 ms가 됩니다. Non-keyframe에서 ORB 추출을 optical flow로 바꾸면 나머지가 줄어 28 ms가 17 ms가 됩니다. Mask propagation 자체도 공짜는 아니어서 7.92 ms가 들고, optical flow tracking의 3.04 ms보다 큽니다. 그래도 YOLO 한 번의 30–40 ms보다는 훨씬 쌉니다.

**Q. Optical flow가 더 빠르고 mask되지 않은 사람에게도 강하다면 ORB는 왜 남겨 두나요?**
Optical flow는 이미 가지고 있는 점만 따라갈 수 있습니다. Descriptor가 있는 map point를 새로 만들거나, 전에 본 장소를 알아보거나, 놓친 뒤에 복구하는 일은 하지 못합니다. Keyframe의 ORB feature가 ORB-SLAM3의 지도, covisibility graph, local mapping을 계속 돌아가게 하고, blur나 조명 변화로 optical flow가 실패했을 때 예비 tracker가 됩니다.

**Q. 다른 방법의 ATE가 더 낮다면, 실시간이 아니라는 점이 왜 중요한가요?**
그 ATE는 frame마다 얼마나 걸리든 모든 frame을 넣어서 잰 값이기 때문입니다. 로봇 위에서는 frame을 버리거나 뒤처질 수밖에 없습니다. Figure 6은 빠른 회전 상황에서 frame을 버리면 DynaSLAM이 어떻게 되는지 보여 줍니다. 오차가 커지고 tracking이 실패합니다. 정확도 표는 frame rate와 함께 읽어야 한다는 것이 논문의 주장입니다.

**Q. 직접 돌려 보려면 무엇이 필요한가요?**
RGB-D 카메라, 멀티코어 CPU, 그리고 ORB-SLAM3 기반의 공개 코드(github.com/yuhaozhang7/NGD-SLAM)가 필요합니다. GPU는 필요 없습니다. 소프트웨어 의존성과 사용한 YOLO weight는 논문에 없으므로 저장소에서 확인해야 합니다.

## 실전 관점

**주차 스택에서의 위치.** 이 시스템 자체는 실내용 RGB-D SLAM이라 일반적인 주차 차량의 센서 구성과 다릅니다. 가져올 수 있는 것은 설계 패턴입니다. 빠른 기하 기반 tracker와 느린 인지 신경망을 함께 쓰는 스택은 모두 같은 선택 앞에 섭니다. 신경망을 기다리거나, 신경망의 직전 결과를 값싸게 앞으로 옮겨 쓰거나 둘 중 하나입니다. AVM + weighted GICP 시스템 같은 카메라 기반 주차 SLAM이라면, 움직이는 차와 보행자를 표시하는 신경망은 제 속도로 돌리고 tracker가 mask를 전파하는 구성을 생각할 수 있습니다. 가져올 수 있는 두 번째는 평가 규칙입니다. 정확도는 차량 컴퓨터가 실제로 유지할 수 있는 frame rate에서 보고해야 합니다.

**실제 차에서 문제가 될 부분.**

- **Depth.** Mask를 다루는 두 단계 모두 조밀한 depth 영상이 필요합니다. AVM이나 fisheye 카메라는 depth를 주지 않고, 논문이 제안한 대안(segmentation network나 학습 기반 depth)은 계산 비용을 되돌려 놓습니다.
- **주차된 차와 움직이는 차.** 이 방법은 class로 mask합니다. 주차장에서는 거의 모든 차가 서 있고, 주차된 차는 화면에 보이는 것의 큰 부분입니다. "car" class 전체를 가리면 쓸 만한 장면의 상당 부분이 사라집니다. "정적이지만 움직일 수 있는 물체"는 논문이 명시적으로 미해결로 남긴 문제입니다.
- **밝기 불변 가정.** LK optical flow는 점의 밝기가 유지된다고 가정합니다. 전조등, 젖은 바닥의 반사, 어두운 통로에서 밝은 입구로 나갈 때의 급격한 변화는 이 가정을 깹니다. 이럴 때를 위한 ORB 예비 경로가 있지만 그쪽은 느린 경로입니다.
- **왜곡과 규모.** 실험은 pinhole RGB-D 카메라로 찍은 방 크기 공간입니다. Fisheye 왜곡이나 20 m 떨어진 물체에 대해서는 언급이 없습니다.
- **연산 여유.** 노트북 CPU에서도 keyframe은 33.3 ms 중 30.69 ms를 씁니다. Planning, 제어와 함께 쓰는 차량 컴퓨터에는 여유가 더 적습니다.

**일주일 안에 해 볼 실험.** 작은 실험 두 가지입니다. (1) 이미 쓰고 있는 SLAM으로 Figure 6을 재현합니다. 차량 컴퓨터에서 실제 frame당 처리 시간을 재고, 녹화해 둔 주차장 sequence에서 그 속도에 맞춰 frame을 버린 뒤, 급하게 꺾는 구간에서 궤적 오차가 얼마나 커지는지 봅니다. 실시간 처리 능력이 이미 정확도를 깎고 있는지 알 수 있습니다. (2) 공개된 NGD-SLAM을 RGB-D 카메라로 주차장에서 사람이 지나갈 때 돌려 보고, 별도 장치가 없는 ORB-SLAM3와 비교하면서 depth 기반 mask가 실패하는 곳(기둥 옆의 사람, 차 옆의 사람)을 기록합니다.

**논문 아이디어.** 주차장을 위한, 움직임 판정이 들어간 mask propagation입니다. 느린 신경망으로 차를 검출하고 mask는 값싸게 전파하되, 물체마다 실제로 움직이는지를 판정합니다. 예를 들어 추적된 점의 움직임이 카메라 움직임과 얼마나 어긋나는지로 판단하고, 주차된 차는 landmark로 남겨 둡니다. "움직일 수 있는 물체의 대부분이 서 있는 dynamic SLAM"이 바로 주차장 상황이고, 이 논문이 미해결이라고 밝힌 부분입니다. 더 작은 두 번째 기여로는 실시간을 반영한 benchmark 절차가 있습니다. 모든 방법을 정해진 차량 컴퓨터에서 유지할 수 있는 frame rate로 평가하는 방식입니다.

## 용어 정리

- **Dynamic SLAM**: 장면의 일부가 움직여도 정확도를 유지하는 SLAM. 보통 움직이는 부분을 찾아 무시합니다.
- **Mask propagation**: 이전 frame의 mask로 현재 frame의 mask를 만드는 것. 여기서는 점 sampling, optical flow, clustering, depth를 씁니다.
- **Semantic thread**: YOLO와 depth segmentation을 돌리는 별도 thread. 한 칸짜리 input buffer와 output buffer가 있습니다.
- **Lucas-Kanade optical flow**: 밝기가 유지되고 움직임이 작으며 주변 픽셀이 함께 움직인다고 가정해 두 영상 사이에서 점을 따라가는 고전 기법.
- **Keyframe / non-keyframe**: 저장되어 지도 확장에 쓰이는 frame / pose만 구하면 되는 frame.
- **Hybrid tracking strategy**: Non-keyframe은 optical flow로, keyframe은 ORB feature로 tracking하는 방식.
- **Tracking time ratio**: 한 방법의 frame당 tracking 시간을 같은 장비의 ORB-SLAM2 시간으로 나눈 값. 논문의 노트북에서는 1.65보다 작으면 30 FPS입니다.
- **ATE / RPE**: absolute trajectory error(정렬 후 전체 위치 오차) / relative pose error(일정 구간, 여기서는 1초 동안의 drift).
