> **TL;DR** DINO-VO는 카메라 한 대로 찍은 연속된 두 장의 영상에서 카메라의 움직임을 추정합니다. DINOv2 patch마다 가장 뚜렷한 keypoint를 하나씩 고르고, 고정한 DINOv2 feature와 작은 CNN의 픽셀 단위 feature를 합쳐 그 점을 기술한 뒤, transformer로 matching하고 confidence로 가중한 eight-point algorithm으로 pose를 풉니다. 합성 데이터인 TartanAir만으로 학습했는데도 KITTI의 translation drift가 기존의 범용 frame-to-frame 방법 중 가장 좋았던 것보다 54% 낮고(1.70% 대 3.74%), GPU 메모리 1 GB 미만으로 72 FPS로 동작합니다. 다만 translation의 길이는 ground truth에서 가져오므로, 아직 완전한 odometry 시스템이 아니라 front end입니다.

| 한눈에 보기 | |
|---|---|
| **과제** | Monocular visual odometry. 연속된 두 frame 사이의 상대 카메라 pose를 구합니다 |
| **입력 → 출력** | RGB frame 두 장 → rotation R과 translation 방향 t (metric scale 없음) |
| **핵심 아이디어** | 14 × 14 DINOv2 patch마다 keypoint 하나를 두고, 고정한 DINOv2(강건함)와 작은 CNN(픽셀 정확도)으로 기술한 뒤 transformer로 matching하고, 미분 가능한 weighted eight-point layer로 pose를 풉니다 |
| **실험 환경** | TartanAir MH(8개 sequence), EuRoC(11개), KITTI odometry(00–10). 학습은 TartanAir만 사용 |
| **대표 결과** | KITTI t_rel 1.70% (DiffPoseNet 3.74%). RTX 4090에서 frame 쌍당 13.8 ms(72 FPS), 0.96 GB |
| **코드** | 언급이 없습니다. 논문에 코드 링크가 없습니다 |

## 왜 이 논문인가

카메라는 차에 달 수 있는 가장 싼 센서이고, GNSS가 닿지 않는 실내 주차장에서는 결국 카메라에 기대는 경우가 많습니다. Visual odometry (VO, 영상 기반 주행 거리 추정)는 영상에서 움직임을 추정하는 기술입니다. ORB-SLAM3처럼 ORB feature를 쓰는 고전적인 방식은 영상이 어둡거나 흐리거나 texture가 부족할 때, 또는 움직이는 큰 차가 화면을 채울 때 잘 깨집니다. 학습 기반 VO는 더 강건하지만, 성능이 좋은 시스템(DROID-SLAM, DPVO)은 dense feature map을 들고 다녀서 GPU 메모리가 몇 GB씩 필요합니다.

한편 DINOv2 같은 "visual foundation model"은 fine-tuning 없이도 조명, 날씨, 도메인이 바뀌어도 잘 유지되는 feature를 만들어 냅니다. 그러면 DINOv2 feature를 frame 사이에서 matching하면 되겠다는 생각이 자연스럽게 듭니다. 문제는 DINOv2가 14 × 14 픽셀 patch 하나에 feature 하나를 준다는 점입니다. Odometry에는 한 픽셀 수준으로 정확한 match가 필요합니다.

이 논문은 그 간극을 깔끔하게 메웁니다. 읽고 나면 다른 곳에도 쓸 수 있는 부품 세 가지를 얻습니다. Patch 기반 backbone에 맞춘, 학습할 파라미터가 없는 keypoint detector, 거친 foundation feature와 세밀한 CNN feature를 섞는 방법, 그리고 어떤 match를 믿을지 network가 스스로 배우게 하는 pose layer입니다.

## 먼저 알아둘 것

- **Visual odometry와 frame-to-frame, multi-frame의 차이.** VO는 영상 사이에서 카메라가 얼마나 움직였는지 추정하고, 그 움직임을 이어 붙여 trajectory (궤적)를 만듭니다. **Frame-to-frame** 방식은 한 번에 영상 두 장만 보고, 한 번 낸 답을 다시 고치지 않습니다. **Multi-frame** 방식(DSO, DROID-VO, DPVO)은 최근 frame 여러 장을 window로 유지하면서 pose를 함께 최적화합니다(bundle adjustment). 더 정확하지만 더 비쌉니다. SLAM은 여기에 loop closure (루프 폐합)까지 더한 것입니다.
- **Monocular의 scale 모호성.** 카메라 한 대로는 가까이 있는 작은 장면과 멀리 있는 큰 장면을 구별할 수 없습니다. 두 장의 영상에서 rotation과 translation의 **방향**은 구할 수 있지만 길이는 구할 수 없습니다. Scale은 다른 곳에서 가져와야 합니다. 두 번째 카메라, IMU, wheel odometry, 또는 (benchmark에서는) ground truth (참값)가 그 역할을 합니다.
- **Detector, descriptor, matcher.** Feature 기반 파이프라인은 세 부분으로 이루어집니다. **Detector**는 눈에 띄는 픽셀 수백 개(keypoint, 특징점)를 고릅니다. **Descriptor**는 keypoint마다 벡터를 하나씩 붙이는데, 같은 3D 점을 다른 영상에서 봐도 이 벡터가 비슷해야 합니다. **Matcher**는 두 영상의 keypoint를 짝짓습니다. SuperPoint는 detection과 description을 함께 하는 잘 알려진 network이고, LightGlue는 matching을 하는 transformer입니다.
- **DINOv2와 patch.** DINOv2는 label 없이 대량의 영상으로 학습한 Vision Transformer (ViT)입니다. ViT는 영상을 정사각형 patch(여기서는 14 × 14 픽셀)로 자르고 patch마다 벡터 하나를 출력합니다(가장 작은 모델인 ViT-S는 384차원). 그래서 476 × 630 영상은 34 × 45 격자의 feature가 됩니다. 이 feature는 "자동차 바퀴의 일부"처럼 의미를 담고 있고 강건하지만, 한 patch 안의 픽셀은 모두 같은 벡터를 공유합니다.
- **Essential matrix와 eight-point algorithm.** 3D 점 하나가 첫 영상에서는 x_i에, 둘째 영상에서는 x_j에 보인다면 두 위치는 x_jᵀ E x_i = 0이라는 식 하나를 만족합니다. 3 × 3 행렬 E가 **essential matrix**이고, 두 카메라 사이의 rotation과 translation 방향을 담고 있습니다. Match 하나가 E의 원소 9개에 대한 선형 방정식 하나를 주므로, match가 8개 이상이면 선형대수로 E를 풀 수 있습니다. 그다음 E를 다시 R과 t로 분해합니다.

## 문제

| 접근 | 동작 방식 | 한계 |
|---|---|---|
| 고전적인 feature VO/SLAM (ORB-SLAM3, SVO, DSO) | 사람이 설계한 feature나 픽셀 밝기를 쓰고, 그 뒤는 기하 계산 | Texture가 부족한 곳, 조명 변화, 움직이는 물체에 약합니다 |
| 학습한 detector-descriptor (SuperPoint) | Keypoint를 찾고 기술하도록 학습한 CNN | 어려운 장면(안개, 어둠, blur, 큰 동적 물체)에서 덜 강건합니다. 논문의 ablation에서 확인됩니다 |
| End-to-end dense 학습 VO (DROID-SLAM, DPVO, DPV-SLAM) | Dense optical flow를 반복 갱신하고 bundle adjustment | 메모리와 연산량이 큽니다. "Sparse patch"를 쓰는 변형도 dense feature map을 저장해야 합니다 |
| Flow 기반 frame-to-frame VO (TartanVO, DiffPoseNet) | Optical flow를 예측한 뒤 pose를 회귀하거나 풉니다 | 정확도와 일반화가 부족합니다(이 논문이 넘어서는 baseline입니다) |
| DINOv2를 그대로 matching에 사용 | 14 px patch마다 feature 하나 | 픽셀 수준 정확도를 내기에는 너무 거칩니다. 기존 연구(RoMa)는 dense refinement 단계를 하나 더 두는데, 실시간 VO에는 너무 느립니다 |

논문은 OmniGlue가 보고한 구체적인 실패도 인용합니다. SuperPoint keypoint에 DINOv2 feature를 붙이면 sparse matching이 잘 되지 않는다는 것입니다. 이유에 대한 우리의 해석은 이렇습니다. SuperPoint는 keypoint를 제멋대로 찍기 때문에 한 patch에 여러 개가 들어가 똑같은 DINOv2 벡터를 받기도 하고, 어떤 patch에는 하나도 없기도 합니다.

그래서 목표는 좁고 구체적입니다. DINOv2 feature를 **단계를 나누지 않고, sparse keypoint로 직접** 쓰면서도 실시간으로 픽셀 수준의 match를 얻는 것입니다.

![Figure 1. 아이디어를 다섯 장면으로 보여 줍니다. (a) 검출한 keypoint(초록 점). (b) DINOv2 feature. Patch마다 색이 하나라서 뭉툭하지만 장면 전체에서 일관됩니다. (c) FinerCNN feature. 픽셀 해상도의 가는 윤곽선 같은 정보입니다. (d) 두 frame 사이의 match. 논문은 confidence가 가장 높은 20개와 가장 낮은 20개를 두 가지 색으로 그렸습니다. (e) TartanAir MH000에서 추정한 trajectory(주황)와 ground truth(검은 점선). (논문 그림)](fig1.jpg)

Figure 1의 (b)와 (c) 두 장면이 논문의 주장을 그대로 보여 줍니다. DINOv2 map은 큰 블록으로 이루어져 있습니다. CNN map은 선명하지만 무엇을 보고 있는지는 모릅니다. 이 방법은 둘을 함께 씁니다.

## 핵심 아이디어

논문은 세 가지 선택 위에 서 있습니다.

1. **DINOv2 patch마다 keypoint를 정확히 하나만 둡니다.** DINOv2가 쓰는 것과 같은 14 × 14 격자로 영상을 나누고, 칸마다 image gradient가 가장 큰 픽셀 하나를 남깁니다. 이제 keypoint마다 서로 다른 DINOv2 feature를 갖게 되고, keypoint 자체는 뚜렷해서 위치를 정확히 정할 수 있는 픽셀 위에 놓입니다.
2. **Keypoint를 두 번 기술합니다.** 그 점이 속한 patch의 DINOv2 벡터(무엇인지)와 정확한 픽셀 위치에서 읽은 작은 CNN의 벡터(정확히 어디인지)를 가져와 합칩니다.
3. **어떤 match를 믿을지 학습합니다.** Transformer가 keypoint를 matching하면서 match마다 confidence를 출력합니다. 미분 가능한 eight-point solver가 이 confidence를 가중치로 쓰고, 그렇게 나온 pose에 loss를 걸어 pose를 해치는 match에는 낮은 가중치를 주도록 network를 학습합니다.

**비유.** 도시를 찍은 사진 두 장에서 같은 지점을 찾아야 한다고 해 봅시다. DINOv2는 동네를 알려 주는 친구입니다. "다리 옆 벽돌 벽에 있어"라고 말해 줍니다. 잘 속지 않지만 한 블록 정도까지만 좁혀 줍니다. FinerCNN은 돋보기입니다. "바로 이 벽돌의 모서리야"라고 알려 줍니다. 돋보기만 있으면 도시 반대편의 비슷한 벽돌 모서리와 헷갈립니다. 둘을 합치면 하나뿐인 주소가 됩니다. Grid에 맞춘 detector는 "블록마다 지점을 하나만 정한다"는 규칙입니다. 그래야 두 지점이 같은 동네 설명을 나눠 갖지 않습니다.

| | 기존 (SuperPoint + 학습한 matcher) | 이 논문 |
|---|---|---|
| Keypoint의 위치 | Detector network가 반응하는 곳 어디든 | DINOv2 patch마다 하나, gradient가 가장 큰 곳 |
| Descriptor | CNN feature 하나 | 고정한 DINOv2(384차원) + FinerCNN(64차원)을 192차원으로 합침 |
| 나쁜 match | 나중에 RANSAC 등으로 제거 | Pose solver 안에서 학습한 confidence로 가중치를 낮춤 |
| 학습 신호 | 올바른 match | 올바른 match, 그다음에는 pose의 정확도까지 |

## 작동 방식

```flow
1. Grid에 맞춘 keypoint 검출 | Gradient map을 만들고 14 × 14 칸마다 최댓값 하나를 고른 뒤 NMS, threshold를 거쳐 상위 512개를 남깁니다.
2. Keypoint 기술 | 고정한 DINOv2 patch feature(384차원) + FinerCNN 픽셀 feature(64차원) → 192차원 벡터 하나.
3. Transformer로 matching | Self-attention과 cross-attention으로 이루어진 LightGlue layer 12개가 assignment matrix와 match별 confidence를 냅니다.
4. Pose 계산 | Confidence로 가중한 eight-point algorithm이 R과 t의 방향을 돌려줍니다.
5. 두 가지 loss로 학습 | Matching loss로 4 epoch, 이어서 matching + pose loss로 10 epoch. 데이터는 TartanAir뿐입니다.
6. Odometry로 실행 | 각 frame을 최신 keyframe과 matching하고, match가 평균 24 px 넘게 움직이면 새 keyframe을 잡습니다.
```

![Figure 2. 전체 구조. 왼쪽에서 영상 쌍이 들어옵니다. 위쪽은 keypoint detector(Gaussian → Sobel → MaxPooling → NMS)이고 학습하는 파라미터가 없습니다. 파란 상자에서는 DINOv2(고정, 눈송이 표시)와 FinerCNN이 각각 feature map을 만들고, keypoint 위치에서 두 map을 읽어 이어 붙입니다. 주황 상자는 self-attention과 cross-attention을 L번 반복한 뒤 assignment matrix와 confidence MLP로 이어집니다. 초록 상자의 weighted eight-point algorithm이 상대 pose를 출력합니다. 아래쪽 점선 화살표는 두 loss의 gradient가 matcher와 descriptor까지 거슬러 흐른다는 뜻입니다. (논문 그림)](fig2.jpg)

### 1단계: Grid에 맞춘 keypoint 검출

**입력**은 영상 한 장이고 **출력**은 최대 512개의 픽셀 위치입니다.

Detector는 고전적인 영상 연산 몇 개로 이루어져 있고 학습할 것이 없습니다.

1. 영상을 Gaussian filter(kernel 크기 5, 표준편차 2.0)로 부드럽게 한 뒤 Sobel filter를 적용합니다. 이렇게 **gradient map**을 얻습니다. 밝기가 급하게 변하는 곳(edge, 모서리)에서는 값이 크고 평평한 면에서는 작습니다.
2. Gradient map을 DINOv2의 patch 크기인 r_P = 14 픽셀 칸으로 나눕니다. Kernel 14, stride 14인 max-pooling으로 칸마다 가장 강한 픽셀 하나만 남깁니다.
3. 이웃한 칸의 승자들이 공유하는 경계 바로 위에 몇 픽셀 간격으로 붙어 있는 경우가 많습니다. 반경 r_NMS = 8의 non-maximum suppression (NMS)이 가까이 붙은 두 점 중 약한 쪽을 지웁니다.
4. Gradient 크기가 0.01보다 작은 점(빈 벽, 하늘)을 버리고, 가장 강한 512개를 남깁니다.

![Figure 3. Detector의 단계별 모습. 왼쪽: 입력 영상. 가운데: gradient map 위에 14픽셀 격자(점선)와 칸마다 가장 강한 픽셀(파랑)을 표시했습니다. 오른쪽: 그 후보들의 운명입니다. 빨간 점은 NMS에서, 주황 점은 gradient threshold에서, 검은 점은 top-k 선택에서 탈락했고, 초록 점이 최종 keypoint입니다. 주황과 검은 점이 하늘과 매끈한 면에 있다는 점을 보세요. (논문 그림)](fig3.jpg)

476 × 630 픽셀인 TartanAir 영상으로 세어 보면, 476 / 14 = 34이고 630 / 14 = 45이므로 칸은 34 × 45 = 1,530개이고 후보도 최대 1,530개입니다. NMS와 threshold를 거친 뒤 가장 좋은 512개가 남으니 대략 세 칸에 하나꼴입니다.

왜 이렇게 설계했을까요? 2단계에서 keypoint는 자기 좌표를 14로 나눈 몫으로 DINOv2 feature를 찾습니다. 같은 칸에 keypoint가 둘 있으면 둘 다 똑같은 384개의 숫자를 받습니다. 칸마다 승자가 하나뿐이면 모든 descriptor의 의미 부분이 서로 달라집니다. 논문은 목적을 "keypoint를 DINOv2의 거친 feature에 정렬한다"고만 적었고, 같은 벡터를 받는다는 설명은 우리의 해석입니다. 논문이 꼽는 이점은 두 가지 더 있습니다. NMS 반경이 크면 keypoint가 영상 전체에 고르게 퍼져서 pose 추정이 안정되고, detector가 SIFT보다 6배, SuperPoint detector보다 4배 빠릅니다.

### 2단계: Keypoint 기술

**입력**은 영상과 keypoint 위치이고 **출력**은 keypoint마다 192차원 벡터 하나입니다.

![Figure 4. 두 encoder. 위(주황): DINOv2 ViT가 영상을 크기 H/14 × W/14, 채널 384개인 거친 map F_DINO로 바꿉니다. 아래(초록): FinerCNN은 원래 해상도에서 1/16까지 pyramid를 따라 내려간 뒤, 먼저 1/4 해상도에서, 다음으로 원래 해상도에서 각 단계의 feature를 합쳐 크기 H × W, 채널 64개인 F_FINE을 만듭니다. (논문 그림)](fig4.jpg)

Figure 4가 두 갈래를 보여 줍니다.

- **DINOv2 (ViT-S, 고정).** 출력 F_DINO의 크기는 H/14 × W/14 × 384입니다. 가중치는 학습 중에 바뀌지 않습니다.
- **FinerCNN (학습).** 빠른 matching network인 XFeat의 "basic layer" 블록으로 만든 가벼운 CNN입니다. H/16 × W/16까지 단계적으로 줄여 가며 feature 하나가 넓은 영역을 보게 한 뒤, 중간 map들을 H/4 × W/4에서 한 번, H × W에서 다시 한 번 합칩니다. 출력 F_FINE의 크기는 H × W × 64입니다. 픽셀마다 벡터가 하나씩 있는 셈입니다.

위치가 (x_i, y_i)인 keypoint i에 대해 다음과 같이 계산합니다.

```
f_FINE  = F_FINE( x_i, y_i )                      숫자 64개, 정확한 픽셀
f_DINO  = F_DINO( floor(x_i / 14), floor(y_i / 14) )   숫자 384개, 그 점이 속한 patch
f_i     = Linear( [ f_DINO , f_FINE ] )           숫자 448개 → 192개
```

말로 풀면, 픽셀 위치에서 세밀한 feature를 읽고, 그 주변 patch의 거친 feature를 읽고, 둘을 이어 붙인 뒤 linear layer 하나로 압축합니다. 예를 들어 207행 333열에 있는 keypoint는 patch (floor(207/14), floor(333/14)) = (14, 23)에 속합니다. 14 × 14 = 196 ≤ 207 < 210이고 23 × 14 = 322 ≤ 333 < 336이기 때문입니다.

왜 둘 다 필요할까요? 뒤의 ablation이 직접 보여 줍니다. DINOv2만 쓰면 matching 정밀도가 떨어지고, FinerCNN만 쓰면 SuperPoint와 비슷한 수준입니다. 둘을 합쳤을 때에만 성능이 올라갑니다.

### 3단계: Transformer로 matching

**입력**은 각 영상의 descriptor K = 512개와 그 위치이고, **출력**은 match (i, j)의 목록과 match별 confidence 가중치입니다.

Matcher는 layer L = 12개, attention head 3개, head당 64차원(3 × 64 = 192)인 LightGlue입니다. Layer마다 모든 descriptor를 두 번 갱신합니다. 한 번은 self-attention, 한 번은 cross-attention입니다.

```
f_i  ←  f_i + MLP( [ f_i , m_i ] )
m_i  =  Σ_j  Softmax_j( a_ij ) · v_j
```

m_i는 "메시지"입니다. 다른 keypoint들의 value 벡터 v_j를 가중 평균한 것이고, keypoint j의 가중치는 attention score a_ij에 softmax를 적용한 값입니다. Descriptor는 자기 자신과 메시지를 작은 network에 넣어 나온 값을 더하는 방식으로 갱신됩니다.

Score a_ij는 두 가지 방식으로 계산합니다.

- **Self-attention** (j가 같은 영상에 있을 때): `a_ij = q_iᵀ · R(x_j − x_i) · k_j`. q와 k는 query와 key 벡터(descriptor를 선형 변환한 것)입니다. R은 두 keypoint 사이의 **상대 위치**에만 의존하는 rotary positional encoding입니다. 덕분에 keypoint는 "내 왼쪽 40픽셀에 뭐가 있지?"를 물으며 문맥을 쌓을 수 있습니다. 예컨대 "나는 창문 모서리이고 옆에 기둥이 있다"는 식입니다.
- **Cross-attention** (j가 다른 영상에 있을 때): `a_ij = k_iᵀ · k_j`. 위치는 쓰지 않고 유사도만 봅니다. 대칭이어서 한 번 계산해 양방향에 모두 씁니다. 이 단계에서 keypoint는 상대 영상에서 자기 후보를 찾습니다.

Layer를 모두 지나면 작은 head 세 개가 descriptor를 match로 바꿉니다.

```
S_ij = Linear(f_i)ᵀ · Linear(f_j)          i(영상 t)와 j(영상 t+1)의 유사도
σ_i  = Sigmoid( Linear(f_i) )               i의 matchability, 0과 1 사이
P_ij = σ_i · σ_j · Softmax_k(S_kj)_i · Softmax_k(S_ik)_j
```

P가 **soft assignment matrix**입니다. 첫 번째 softmax는 "영상 t의 모든 점 중에서 j가 i를 얼마나 선호하는가"를, 두 번째는 "영상 t+1의 모든 점 중에서 i가 j를 얼마나 선호하는가"를 묻습니다. Matchability σ는 그 점에 짝이 있기는 한지를 나타냅니다. 가려졌거나 화면 밖으로 나간 점은 σ가 0에 가까워야 합니다. 숫자로 보면, σ_i = 0.9, σ_j = 0.8이고 두 softmax 값이 0.7과 0.9이면 P_ij = 0.9 × 0.8 × 0.7 × 0.9 ≈ 0.45입니다. j가 사라진 물체 위의 점이라면(σ_j = 0.05) P_ij는 0.05를 넘을 수 없습니다.

두 점이 모두 matchable로 예측되고 서로가 서로의 가장 좋은 짝일 때 match가 됩니다. 마지막으로, 받아들인 match마다 두 최종 descriptor로 confidence를 계산합니다.

```
w_ij = ConfMLP( [ f_i , f_j ] )
```

이 가중치는 P와는 별개입니다. P는 i와 j가 **대응하는지**를 정하고, w는 pose solver가 그 match에 **얼마나 귀를 기울일지**를 정합니다.

### 4단계: Pose 계산

**입력**은 match와 그 가중치이고 **출력**은 R과 t의 방향입니다.

Match 하나가 앞에서 본 epipolar 식 하나를 줍니다. 영상 좌표는 [0, 1]로 정규화합니다.

```
x_jᵀ · E · x_i = 0          x_i = [x_i, y_i, 1]ᵀ,  x_j = [x_j, y_j, 1]ᵀ
```

이 식을 전개하면 E의 원소 9개에 대한 선형 방정식 하나가 됩니다. Match마다 이런 행을 하나씩 쌓아 행렬 Φ를 만들고, E를 9차원 벡터 flat(E)로 쓰고, 각 행에 그 match의 confidence를 곱합니다.

```
diag(w) · Φ · flat(E) = 0
```

Match에 노이즈가 있으면 모든 행을 만족하는 E는 없습니다. 그래서 solver는 좌변을 가장 작게 만드는 flat(E)를 고릅니다. diag(w)·Φ의 singular value decomposition (SVD)에서 나오는 마지막 singular vector가 그 답입니다. 그다음 E의 rank를 2로 강제합니다. 올바른 essential matrix는 rank가 2여야 하기 때문입니다. E를 분해하면 (R, t) 후보가 여러 개 나오는데, **cheirality** 검사로 삼각측량한 점들이 두 카메라의 앞쪽에 놓이는 후보를 고릅니다.

가중치의 역할은 이렇습니다. 최소화하는 양이 제곱의 합이므로, w = 0.1인 match는 w = 1인 match에 비해 0.1² = 1/100만큼만 반영됩니다. 움직이는 차 위의 keypoint는 정적인 장면의 epipolar 식을 어깁니다. Network가 그 점에 작은 w를 주면 solver는 그 match를 거의 무시합니다. RANSAC 반복이 필요 없고, 가중과 SVD가 모두 미분 가능해서 출력 pose에 건 loss의 gradient가 w까지 전달됩니다.

이 부분의 논문 표기에는 작은 실수가 두 군데 있습니다. Φ의 행을 적은 식에서 아래첨자 두 개가 빠져 있고, 최소화하는 양이 Φ 없이 ‖diag(w) flat(E)‖²로 인쇄되어 있습니다. 뜻은 위의 식에서 분명합니다. 또 논문은 E를 essential matrix라고 부르지만, 카메라 intrinsics가 좌표에 어떻게 들어가는지는 자세히 적지 않았습니다.

### 5단계: 두 가지 loss로 학습

**Matching loss L_m.** LightGlue의 loss입니다. Ground truth match는 TartanAir가 제공하는 실제 상대 pose와 픽셀별 depth로 만듭니다. Frame t의 keypoint를 frame t+1로 투영해서 어느 keypoint 위에 떨어지는지, 또는 아무 데도 떨어지지 않는지를 봅니다.

```
L_m = − L개 layer에 대한 평균 [
          실제 match (i, j)에 대한 평균            log P_ij
        + ½ · t에서 짝이 없는 점에 대한 평균       log(1 − σ_i)
        + ½ · t+1에서 짝이 없는 점에 대한 평균     log(1 − σ_j)  ]
```

말로 풀면, 실제 짝에 대해서는 P를 크게 만들고 짝이 없는 점에 대해서는 σ를 작게 만들라는 것입니다. 이 loss는 마지막 layer뿐 아니라 모든 layer 뒤에서 예측한 assignment에 적용합니다. 그래서 layer마다 학습 신호를 직접 받습니다.

**Pose loss L_p.** 4단계에서 구한 pose (R̂, t̂)를 ground truth (R, t)와 비교합니다.

```
L_p = λ_t · ‖ t̂ / max(‖t̂‖, ε)  −  t / max(‖t‖, ε) ‖  +  λ_r · ‖ Log(R̂) − Log(R) ‖
```

두 translation을 먼저 각자의 길이로 나누므로(ε = 1e-6은 0으로 나누는 것을 막는 용도일 뿐입니다) **방향**만 비교합니다. Scale 모호성을 loss에서 이렇게 처리합니다. Log(·)는 rotation matrix를 3차원 벡터(축 × 각도)로 바꾸는 함수이고, 둘째 항은 그 두 벡터 사이의 거리입니다. 가중치는 λ_t = 400, λ_r = 180입니다. 예를 들어 예측한 방향이 2° 틀리면 두 단위 벡터의 차이는 2·sin(1°) ≈ 0.035이고 translation 항은 400 × 0.035 ≈ 14가 됩니다.

**전체 loss.**

```
L_t = (1 − λ_p) · L_m + λ_p · L_p
```

학습 순서가 중요합니다. 처음 4 epoch은 L_m만 씁니다(λ_p = 0). Matcher가 쓸 만한 match를 내야 그것으로 pose를 계산할 수 있기 때문입니다. Epoch 5부터 λ_p를 학습 step마다 1.5 × 10⁻⁴씩 올려 0.9까지 키웁니다. 0.9 / 0.00015 = 6,000 step이 걸립니다. L_t를 쓰는 학습은 10 epoch 동안 이어집니다. 끝에 가면 loss의 90%가 pose 정확도에 관한 것입니다. 논문은 바로 이 pose loss가 "pose 정확도에 해로운 match의 가중치를 낮추도록 matching layer를 이끈다"고 설명합니다.

학습 데이터는 합성 데이터인 TartanAir뿐입니다. 장비는 RTX 4090 한 장과 Intel i9-12900K이고 학습에 3일 정도 걸립니다. DINOv2는 고정되어 있고 detector에는 학습할 것이 없으므로, 학습되는 부분은 FinerCNN, linear projector, matcher, confidence MLP입니다. Batch size, learning rate, 그리고 matcher를 사전 학습된 LightGlue 가중치에서 시작하는지는 논문에 나와 있지 않습니다.

### 6단계: Odometry로 실행

- **Keyframe.** 새 frame은 직전 frame이 아니라 최신 **keyframe**과 matching합니다. Match의 평균 픽셀 이동량이 24 px를 넘으면 현재 frame이 새 keyframe이 됩니다. Parallax (시차)를 충분히 확보하려는 규칙입니다. Translation이 거의 없거나 순수 rotation이면 eight-point algorithm이 불안정해집니다. 예를 들어(지어낸 숫자입니다) frame당 평균 10 px씩 움직인다면 세 번째 frame에서 이동량이 30 px가 되므로 세 frame마다 keyframe이 바뀝니다.
- **Frame 건너뛰기.** EuRoC와 KITTI에서는 frame을 하나 걸러 하나씩만 처리합니다. TartanAir MH는 카메라 움직임이 원래 크기 때문에 모든 frame을 씁니다.
- **Scale.** Network는 t의 방향만 출력합니다. TartanVO를 따라, 예측한 translation의 크기를 ground truth로 맞춥니다. 상대 translation마다 실제 길이를 넣어 준다는 뜻으로 우리는 읽었습니다.
- **해상도.** TartanAir 476 × 630, EuRoC 476 × 742, KITTI 364 × 1008입니다. 모두 14의 배수입니다.
- **속도.** PyTorch에서 half-precision (FP16)으로 inference합니다.

모든 frame의 pose를 keyframe에 대한 상대 pose로 저장하고, 이것을 이어 붙여 전체 trajectory를 얻습니다. Bundle adjustment도, 지도도, loop closure도 없습니다.

## 예시로 따라가기

**1부. Keypoint 하나가 파이프라인을 지나는 과정.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 차가 주차장 통로를 따라 달립니다. 영상 크기는 476 × 630입니다.

| 단계 | 우리 keypoint에 일어나는 일 |
|---|---|
| 검출 | 노란 기둥 보호대와 바닥이 만나는 모서리가 그 칸에서 gradient가 가장 큽니다. 위치는 207행 333열입니다. 5 px 떨어진 이웃 칸의 후보는 더 약해서 NMS에서 지워집니다(5 < 8). |
| 기술 | DINOv2 patch (14, 23)이 대략 "기둥 밑동"이라는 뜻의 숫자 384개를 줍니다. FinerCNN은 그 픽셀에서 "바로 이 모서리"라는 뜻의 숫자 64개를 줍니다. 합치면 192개입니다. |
| Matching | 주차장에는 똑같은 기둥이 열 개 있습니다. Self-attention이 문맥을 더합니다(오른쪽에 주차된 흰 차, 위쪽에 표지판). Cross-attention이 keyframe에서 같은 문맥을 가진 모서리를 찾습니다. P = 0.45이고 서로 최선의 짝이므로 받아들입니다. |
| 가중치 | 이 match는 정적이고 뚜렷한 모서리 위에 있으므로 w ≈ 0.9입니다. 주차 칸에서 후진해 나오는 차 위의 match는 w ≈ 0.1을 받습니다. |
| 풀이 | Weighted eight-point 식에서 움직이는 차의 match는 기둥 match의 0.1² / 0.9² ≈ 1/80만큼만 반영됩니다. SVD에서 R과 t의 방향이 나옵니다. |
| Scale | t의 길이는 외부에서 가져옵니다(논문에서는 ground truth). |

**2부. 논문에 실린 실제 사례, KITTI sequence 07.** 모델이 한 번도 본 적 없는 실제 도심 주행입니다(학습은 합성 데이터로만 했습니다). 확대한 구간에서는 카메라 가까이에 있는 차가 화면의 큰 부분을 차지합니다. 논문은 이 장면에 "처음 보는 큰 동적 물체"라는 설명을 붙였습니다.

![Figure 6의 (d)와 (e). 위: KITTI 06과 07에서 세 가지 구성으로 얻은 trajectory입니다. 검은 점선이 ground truth, 주황이 DINO-VO, 파랑은 detection과 description 모두 SuperPoint를 쓴 구성(SP / SP), 초록은 SuperPoint keypoint에 DINOv2 feature만 쓴 구성(SP / D)입니다. 가운데: 빨간 사각형 구간의 frame-to-frame translation 오차(m). 아래: 그 순간의 영상. KITTI 06에서는 초록 경로가 크게 벗어납니다. 차가 화면을 가리는 KITTI 07에서는 파랑과 초록이 크게 튀는 반면 주황은 낮게 유지됩니다. (논문 그림)](fig7.jpg)

그림의 오른쪽 열을 위에서 아래로 읽어 봅시다.

| 항목 | 읽은 값 |
|---|---|
| 장면 | 카메라 바로 앞의 어두운 색 차가 화면의 큰 부분을 가립니다. |
| SP / SP (파랑) | Frame-to-frame translation 오차가 0.5–0.7 m 정도로 튀고, 한 번은 0.8 m를 넘어 그래프 밖으로 나갑니다(그래프에서 읽은 값). |
| SP / D (초록) | 0.55 m 정도로 한 번 튑니다(그래프에서 읽은 값). |
| DINO-VO (주황) | 같은 구간에서 0.15 m 정도 아래에 머뭅니다(그래프에서 읽은 값). |
| Sequence 전체 | DINO-VO는 t_rel 2.57%, r_rel 3.31°/100 m, ATE 7.39 m입니다(논문 Table III, IV). |

Motion segmentation도, 명시적인 outlier 필터도 쓰지 않았습니다. 논문은 학습한 가중치 덕분이라고 설명합니다. 마지막 행에는 덜 좋은 숫자도 있습니다. 3.31°/100 m는 DINO-VO의 rotation 결과 중 가장 나쁜 값이고, 이 sequence에서는 범용 baseline 네 개 중 세 개가 더 좋습니다.

왼쪽 열(KITTI 06)은 다른 교훈을 줍니다. DINOv2 feature만 쓰면(초록) 장면에 특별한 일이 없는데도(논문은 "처음 보는 실외 장면"이라고만 적었습니다) 경로가 ground truth에서 휘어 나가 돌아오지 못합니다. 우리의 해석은 이렇습니다. 거친 feature로 얻은 match는 몇 픽셀씩 어긋나 있고, frame-to-frame odometry에서는 그 오차가 drift로 쌓입니다.

## 결과

**실험 구성.** 학습은 TartanAir만 씁니다. 평가는 TartanAir MH(안개, 비, 동적 물체, 조명 변화가 있는 어려운 합성 sequence), EuRoC(실내를 나는 실제 드론, 어두운 장면과 격한 움직임), KITTI(실제 도로 주행)에서 합니다. Metric은 다음과 같습니다.

- **ATE** (absolute trajectory error, m): 추정한 trajectory가 실제 trajectory에서 전체적으로 얼마나 떨어져 있는지를 나타냅니다.
- **t_rel** (%)과 **r_rel** (°/100 m): KITTI의 drift 지표이고 100–800 m 구간들에 대한 평균입니다. t_rel = 1.70%는 100 m를 달릴 때 위치 오차가 1.7 m쯤 생긴다는 뜻입니다.
- **MMA @ N px** (mean matching accuracy): 예측한 match 중 N 픽셀 이내로 맞은 것의 비율입니다. **Recall** (5 px 기준)은 실제 match 중 찾아낸 것의 비율입니다.

공정한 비교 대상은 다른 frame-to-frame 방법입니다. Multi-frame 방법은 참고용으로 함께 적습니다.

**TartanAir MH, ATE (m), frame-to-frame 방법**

| Sequence | TartanVO | DiffPoseNet | DINO-VO |
|---|---|---|---|
| MH000 | 4.88 | 2.56 | **0.87** |
| MH001 | 0.26 | 0.31 | **0.19** |
| MH002 | 2.00 | 1.57 | **0.28** |
| MH003 | 0.94 | 0.72 | **0.25** |
| MH004 | 1.07 | **0.82** | 1.19 |
| MH005 | 3.19 | 1.83 | **0.92** |
| MH006 | 1.00 | 1.32 | **0.23** |
| MH007 | 2.04 | 1.24 | **0.73** |
| 평균 | 1.92 | 1.29 | **0.58** |

같은 sequence에서 multi-frame 방법의 평균 ATE는 DeepV2D 5.03, DROID-VO 0.52, DPVO 0.17입니다. SVO와 DSO는 MH004에서 실패해서 평균이 없고, 나머지 sequence에서의 오차는 각각 1.17–19.2 m, 0.35–12.58 m입니다.

**EuRoC, ATE (m), frame-to-frame 방법 (∓는 stereo)**

| Sequence | TartanVO | iSLAM-VO∓ | MAC-VO∓ | DINO-VO |
|---|---|---|---|---|
| MH01 | 0.693 | 0.320 | 0.240 | **0.150** |
| MH02 | 0.325 | 0.462 | 0.256 | **0.118** |
| MH03 | 0.550 | 0.380 | 0.260 | **0.254** |
| MH04 | 1.153 | 0.962 | **0.496** | 0.982 |
| MH05 | 1.021 | 0.500 | 0.560 | **0.454** |
| V101 | 0.447 | 0.366 | **0.197** | 0.298 |
| V102 | 0.389 | 0.414 | **0.096** | 0.260 |
| V103 | 0.622 | 0.313 | **0.198** | 0.559 |
| V201 | 0.433 | 0.478 | **0.145** | 0.334 |
| V202 | 0.749 | 0.424 | **0.270** | 0.278 |
| V203 | 1.152 | 1.176 | **0.425** | 0.763 |
| 평균 | 0.680 | 0.527 | **0.286** | 0.404 |

(논문의 표에는 "V102"와 "V202"가 두 번씩 인쇄되어 있습니다. 두 번째 것을 각각 V103, V203으로 읽었습니다.) Multi-frame 방법의 평균은 DSO 0.601, DeepV2D 1.173, DROID-VO 0.186, DPVO 0.105입니다.

**KITTI drift, 범용 frame-to-frame 방법 (sequence 06 / 07 / 09 / 10 / 평균)**

| 방법 | t_rel % | r_rel °/100 m |
|---|---|---|
| TartanVO | 4.72 / 4.32 / 6.00 / 6.89 / 5.48 | 2.95 / 3.41 / 3.11 / 2.73 / 3.05 |
| DiffPoseNet | 2.93 / 4.06 / 4.02 / 3.95 / 3.74 | 1.76 / 2.35 / 0.51 / 1.23 / 1.46 |
| iSLAM-VO∓ | 4.30 / 3.23 / 4.22 / 4.63 / 4.09 | 1.16 / 1.75 / 1.41 / 1.40 / 1.43 |
| MAC-VO∓ | 2.91 / 3.56 / 6.89 / 8.03 / 5.34 | 1.74 / 2.58 / 2.69 / 3.82 / 2.70 |
| **DINO-VO** | **1.65 / 2.57 / 1.64 / 0.96 / 1.70** | 0.82 / 3.31 / 0.93 / 0.71 / 1.44 |

**KITTI drift, 주행 환경용으로 학습하거나 설계한 방법** ("–"는 보고되지 않은 값)

| 방법 | t_rel % (06 / 07 / 09 / 10) | r_rel °/100 m (06 / 07 / 09 / 10) |
|---|---|---|
| DeepVO | 5.42 / 3.91 / – / 8.11 | 5.82 / 4.60 / – / 8.83 |
| DFVO | – / – / 2.47 / 1.96 | – / – / 0.30 / 0.31 |
| HDVO∓ | – / – / 1.97 / 1.89 | – / – / 0.71 / 0.56 |
| XVO | 3.92 / 5.96 / – / 3.31 | 1.46 / 3.96 / – / 1.52 |
| DualRefine | – / – / 3.43 / 6.80 | – / – / 1.04 / 1.13 |
| ALH-VO∓ | 3.64 / 2.53 / 2.01 / 2.01 (평균 2.55) | 1.88 / 1.46 / 1.35 / 1.32 (평균 1.50) |

**KITTI ATE (m), SLAM 시스템과 비교 (loop closure 가능)**

| Seq | ORB-SLAM3 | LDSO | DPV-SLAM++ | MambaVO++ | DINO-VO |
|---|---|---|---|---|---|
| 00 | 6.77 | 9.32 | 8.30 | **6.19** | 39.8 |
| 01 | X | 11.68 | 11.3 | **8.04** | 24.8 |
| 02 | 30.5 | 31.98 | 39.6 | **27.73** | 42.6 |
| 03 | **1.04** | 2.85 | 2.50 | 1.94 | 1.51 |
| 04 | 0.93 | 1.22 | 0.78 | 0.59 | **0.35** |
| 05 | 5.54 | 5.1 | 5.74 | **3.05** | 15.4 |
| 06 | 16.6 | 13.55 | 11.6 | 11.79 | **3.91** |
| 07 | 9.70 | 2.96 | **1.52** | 1.7 | 7.39 |
| 08 | 60.7 | 129.0 | 110.9 | 105.4 | **21.6** |
| 09 | 7.89 | 21.64 | 76.7 | 63.24 | **7.16** |
| 10 | 8.65 | 17.36 | 13.7 | 10.51 | **1.31** |
| 평균 | X | 22.42 | 25.7 | 21.84 | **15.1** |

**KITTI ATE (m), multi-frame VO와 비교 (loop closure 없음)**

| Seq | DSO | DROID-VO | DPVO | MambaVO | DINO-VO |
|---|---|---|---|---|---|
| 00 | 126.7 | 98.4 | 113.2 | 112.4 | **39.8** |
| 01 | 165.0 | 84.2 | 12.7 | **8.16** | 24.8 |
| 02 | 138.7 | 108.8 | 123.4 | 93.78 | **42.6** |
| 03 | 4.77 | 2.58 | 2.09 | 1.80 | **1.51** |
| 04 | 1.08 | 0.93 | 0.68 | 0.66 | **0.35** |
| 05 | 49.5 | 59.2 | 58.9 | 56.51 | **15.4** |
| 06 | 113.6 | 64.4 | 54.8 | 57.19 | **3.91** |
| 07 | 27.9 | 24.2 | 19.2 | 17.9 | **7.39** |
| 08 | 120.2 | 64.5 | 115.9 | 116.0 | **21.6** |
| 09 | 74.3 | 71.8 | 75.1 | 73.56 | **7.16** |
| 10 | 16.3 | 16.9 | 13.6 | 14.37 | **1.31** |
| 평균 | 76.3 | 54.2 | 53.6 | 50.21 | **15.1** |

SVO는 sequence 04만 완주했습니다(58.4 m). 이 두 표에서 다른 방법의 숫자는 저자들이 다시 돌린 것이 아니라 DPV-SLAM 논문에서 가져온 값입니다.

**Ablation (논문 Table VI).** "Det / Desc"는 detector와 descriptor를 뜻합니다. SP는 SuperPoint, D는 DINOv2, F는 FinerCNN, SAL은 1단계의 salient detector, "-A"는 grid 정렬을 적용했다는 표시입니다. 마지막 행이 DINO-VO입니다.

| Det / Desc | Recall | MMA @ 1 / 3 / 5 / 10 px | ATE (m): TartanAir / EuRoC / KITTI |
|---|---|---|---|
| SP / SP | 92.7 | 36.8 / 70.4 / 78.3 / 83.3 | 1.14 / 0.616 / 28.2 |
| SP / D | 89.1 | 36.4 / 69.1 / 76.4 / 80.7 | 1.03 / 0.630 / 56.1 |
| SP / F | 92.6 | 36.7 / 71.0 / 78.6 / 83.3 | 1.11 / 0.634 / 30.3 |
| SP / D+F | 92.2 | 38.0 / 73.0 / 80.9 / 84.6 | 0.68 / 0.420 / 20.1 |
| SP-A / D+F | 92.6 | 36.9 / 71.3 / 80.1 / 83.3 | 0.71 / 0.460 / 28.1 |
| SIFT / D+F | 83.4 | 33.8 / 67.0 / 75.1 / 77.3 | 1.14 / 0.584 / 25.9 |
| SIFT-A / D+F | 88.7 | 31.8 / 65.6 / 78.6 / 83.7 | 0.92 / 0.565 / 18.2 |
| SAL / D+F | 88.3 | 33.9 / 71.6 / 82.2 / 83.6 | 0.78 / 0.528 / 19.8 |
| **SAL-A / D+F** | 91.0 | 33.1 / 68.5 / 82.8 / 87.0 | **0.58 / 0.404 / 15.1** |

**실행 시간과 메모리** (EuRoC, 476 × 742, FP16, RTX 4090 + i9-12900K)

| Detector | FinerCNN | DINOv2 | Matching | Pose | 합계 |
|---|---|---|---|---|---|
| 0.65 ms | 1.10 ms | 4.05 ms | 3.85 ms | 4.15 ms | 13.8 ms |

![Figure 5. EuRoC에서 잰 inference 시간(가로축, ms)과 GPU 메모리(세로축, GB). DINO-VO는 왼쪽 아래 구석의 주황색 별입니다. TartanVO와 iSLAM-VO는 메모리는 비슷하지만 더 느리고, DPVO, DROID-VO, MAC-VO는 몇 GB가 필요합니다. (논문 그림)](fig5.jpg)

숫자를 읽는 법은 다음과 같습니다.

- **TartanAir.** DINO-VO는 frame-to-frame 방법 중 8개 sequence 가운데 7개에서 가장 좋고, 평균 오차가 TartanVO보다 70%, DiffPoseNet보다 55% 낮습니다. Multi-frame인 DROID-VO에도 가깝게 다가갑니다(0.58 대 0.52). 하지만 DPVO(0.17)와는 여전히 차이가 큽니다. 학습에 쓴 도메인이므로 가장 쉬운 조건이라는 점도 기억해야 합니다.
- **EuRoC가 약점입니다.** DINO-VO는 TartanVO보다 40%, iSLAM-VO보다 23% 좋고 모든 sequence를 완주합니다. 11개 중 4개 sequence에서 가장 좋은데 모두 Machine Hall입니다. Vicon room sequence 6개에서는 전부 stereo인 MAC-VO가 이기고, 평균도 MAC-VO가 뚜렷하게 좋습니다(0.286 대 0.404). 논문은 비용으로 반론합니다. MAC-VO는 stereo 카메라가 필요하고 GPU 메모리는 약 6배, 시간은 13배 듭니다. Multi-frame인 DPVO(0.105)는 4배쯤 더 정확합니다.
- **KITTI drift가 대표 결과입니다.** 평균 t_rel이 1.70%로, 범용 방법 중 그다음으로 좋은 DiffPoseNet(3.74%)보다 54% 낮습니다. 평균 r_rel은 1.44로 iSLAM-VO(1.43)와 사실상 같습니다. 논문 본문은 범용 방법 가운데 DINO-VO의 t_rel이 "4개 sequence 중 3개에서" 가장 낮다고 적었습니다. 그런데 논문의 표를 보면 네 개 모두에서 가장 낮습니다. "4개 중 3개"는 주행 전용 방법인 ALH-VO(sequence 07에서 2.53)까지 포함해야 맞는 말입니다.
- **KITTI에서 SLAM과의 비교.** DINO-VO는 11개 sequence 중 5개(04, 06, 08, 09, 10)에서 ATE가 가장 낮고 평균(15.1 m)도 가장 낮습니다. 00, 02, 05, 07에서는 SLAM 시스템이 loop closure를 해서 큰 차이로 이깁니다(sequence 00에서 6.19 대 39.8). Scale 처리 방식 때문에 이 비교가 DINO-VO에 유리하다는 점은 한계 절에서 설명합니다.
- **Ablation, descriptor.** DINOv2만 쓰면(SP / D) TartanAir에서는 SuperPoint보다 조금 낫지만(1.03 대 1.14) KITTI에서는 무너집니다(56.1 대 28.2). 저자들은 matcher가 TartanAir에서만 통하는 DINOv2 feature의 특성을 이용하도록 학습된 것으로 추측합니다. FinerCNN만 쓰면(SP / F) SuperPoint와 비슷하고 2.4배 빠릅니다. D+F만이 모든 지표를 끌어올립니다. SP / SP에 비해 ATE가 세 데이터셋에서 40%, 32%, 29% 줄어듭니다.
- **Ablation, detector.** Salient detector가 제 성능을 내는 것은 grid 정렬 덕분입니다. SAL에서 SAL-A로 바꾸면 ATE가 0.78 / 0.528 / 19.8에서 0.58 / 0.404 / 15.1로 좋아집니다. 정렬이 없으면 SAL은 TartanAir와 EuRoC에서 SuperPoint keypoint보다 나쁩니다(KITTI에서는 19.8 대 20.1로 근소하게 좋습니다). 정렬은 SIFT에도 도움이 되지만 SuperPoint에는 오히려 조금 해롭습니다.
- **Match 정확도와 pose 정확도는 다릅니다.** 최종 시스템은 1 px와 3 px 기준 MMA(33.1 / 68.5)가 SP / D+F(38.0 / 73.0)보다 **낮은데도** trajectory는 가장 좋습니다. 5 px와 10 px 기준에서는 더 높고, 논문은 keypoint가 영상에 더 고르게 퍼진다는 점을 이유로 듭니다. Pose 추정에서는 sub-pixel 수준의 match 몇 개보다 고르게 분포한 믿을 만한 match가 더 중요합니다.
- **속도.** 13.8 ms는 72 FPS입니다. Detector와 FinerCNN은 전체 시간의 5%와 8%를 씁니다. 가장 큰 항목은 pose layer(4.15 ms)이고 DINOv2 자체보다도 조금 큽니다. Figure 5에서 읽은 값은 다음과 같습니다(그래프에서 읽은 값). TartanVO 약 29 ms와 1.1 GB, iSLAM-VO 약 46 ms와 1.4 GB, DPVO 약 37 ms와 4.9 GB, DROID-VO 약 90 ms와 8.7 GB, MAC-VO 약 188 ms와 6.2 GB입니다. 논문은 이를 메모리는 최대 9배 적고 속도는 최대 13.5배 빠르다고 요약합니다.

![Figure 6의 (a)–(c). 앞의 그림과 같은 구성으로 trajectory, 확대한 translation 오차, 그 순간의 영상을 보여 줍니다. (a) 비, 안개, 조명 변화가 있는 TartanAir MH007. (b) 거의 캄캄한 EuRoC MH04. (c) Motion blur와 노출 변화가 있는 EuRoC V203. 세 경우 모두 오차 그래프에서 주황 곡선(DINO-VO)이 가장 낮습니다. 다만 (c)에서는 세 trajectory 모두 ground truth와 눈에 띄게 다릅니다. (논문 그림)](fig6.jpg)

## 한계

- **Frame-to-frame뿐입니다(저자들도 인정하는 한계).** Bundle adjustment, 지도, loop closure가 없어서 multi-frame 방법보다 drift가 큽니다. 저자들은 bundle adjustment를 붙일 계획이고, 역시 DINOv2 encoder를 쓰는 Depth Anything의 metric depth도 언급합니다.
- **Scale을 ground truth에서 가져옵니다.** 시스템은 translation 방향만 예측합니다. 모든 실험에서 길이는 ground truth에서 가져왔으므로, 실제 로봇에서는 다른 scale 정보(wheel odometry, IMU, stereo, metric depth)가 필요합니다.
- **KITTI ATE 비교는 조건이 같지 않습니다(우리의 해석).** Monocular SLAM이나 multi-frame VO는 보통 전체 trajectory에 scale 하나만 맞춰 ground truth와 정렬합니다. 그래서 몇 km를 달리는 동안 생기는 scale drift가 그대로 오차가 됩니다. DINO-VO는 매 step 실제 길이를 받으므로 구조상 scale drift가 없습니다. DSO, DROID-VO, DPVO, MambaVO(평균 50–76 m)와의 큰 차이는 상당 부분 여기서 나왔을 가능성이 큽니다. 같은 방식을 쓰는 TartanVO와의 t_rel 비교가 더 공정합니다.
- **KITTI 07의 rotation.** r_rel이 3.31°/100 m로, 이 sequence에서는 DiffPoseNet, iSLAM-VO, MAC-VO보다 나쁩니다. 논문은 이 점을 다루지 않습니다.
- **빠진 ablation.** Pose loss를 뺀 실험도, confidence MLP를 뺀 실험도 없습니다. 그래서 핵심 주장(학습한 가중치가 동적 물체를 처리한다)은 전체 평균 숫자와 그림 한 장에 기대고 있습니다. Keypoint 수, NMS 반경, 24 px keyframe 기준, DINOv2 모델 크기를 바꿔 본 실험도 없습니다.
- **데이터셋마다 사람이 정한 설정.** EuRoC와 KITTI에서는 frame을 건너뛰고 TartanAir에서는 건너뛰지 않으며, 해상도도 데이터셋마다 다릅니다.
- **시간 비교 조건이 통일되어 있지 않습니다.** DINO-VO는 FP16으로, 다른 방법은 기본 설정으로 돌렸고 모두 데스크톱용 RTX 4090에서 잰 값입니다. 임베디드 GPU에서의 숫자는 없습니다.
- **Eight-point algorithm의 기하학적 한계.** Parallax가 필요해서 keyframe 규칙을 둔 것입니다. 또 모든 점이 한 평면 위에 있으면 degenerate해진다는 것도 알려져 있습니다(일반적인 지식이고 논문에서는 다루지 않습니다).
- **Pinhole 영상뿐입니다.** Fisheye나 왜곡이 큰 카메라에서는 시험하지 않았습니다.
- **코드.** 논문에 코드나 가중치 링크가 없습니다.

## 궁금할 만한 질문

**Q. SuperPoint와 LightGlue가 이미 있는데 그냥 그걸 쓰면 안 되나요?**
논문이 자기 프레임워크 안에서 바로 그 조합을 시험했습니다. SP / SP 행은 같은 matcher와 pose layer에 SuperPoint의 detection과 description을 쓴 구성입니다. ATE가 TartanAir / EuRoC / KITTI에서 1.14 / 0.616 / 28.2 m이고 DINO-VO는 0.58 / 0.404 / 15.1 m입니다. 차이가 어디서 나는지는 Figure 6이 보여 줍니다. 안개, 어둠, blur, 움직이는 큰 차가 있는 장면입니다.

**Q. DINOv2 feature가 그렇게 강건하다면 그것만으로 matching하면 안 되나요?**
Feature 하나가 14 × 14 픽셀을 덮기 때문입니다. Ablation에서 DINOv2만 쓴 descriptor는 SuperPoint keypoint를 쓴 구성들 가운데 recall과 정확도가 가장 낮고, KITTI에서는 ATE가 두 배가 됩니다(56.1 대 28.2 m). 저자들은 matcher가 학습 데이터에만 있는 DINOv2의 패턴에 과적합한 것으로 추측합니다. 64차원 FinerCNN feature를 더하면 정밀도와 일반화가 모두 해결됩니다.

**Q. Patch마다 keypoint를 하나만 두면 세부 정보를 버리는 것 아닌가요?**
실험에 쓴 해상도에서 patch는 1,530–1,872개인데 keypoint는 512개만 남기므로, 이 상한에 걸릴 일이 없습니다. 얻는 것은 두 keypoint가 같은 DINOv2 벡터를 나눠 갖지 않는다는 점과, 점들이 영상 전체를 덮는다는 점입니다. Ablation도 이를 뒷받침합니다. 같은 salient detector라도 정렬이 없으면(SAL) 정렬이 있을 때(SAL-A)보다 뚜렷하게 나쁩니다.

**Q. Segmentation mask도 없이 움직이는 차를 어떻게 처리하나요?**
가중치 w로 처리합니다. 학습 중에 pose loss는 eight-point 해를 실제 pose에서 멀어지게 하는 match라면 이유를 가리지 않고 벌을 줍니다. 움직이는 물체든, 반사든, 위치가 조금 틀린 점이든 마찬가지입니다. Confidence MLP는 그런 match에 낮은 가중치를 주도록 배우고, DINOv2의 의미 정보가 그 점이 어떤 물체 위에 있는지 알아보는 데 도움이 될 것으로 보입니다(논문은 의미 정보가 "pose에 불리한 match의 가중치를 낮추는 데" 도움이 된다고 적었습니다). 다만 이 효과만 따로 떼어 본 ablation은 없습니다.

**Q. KITTI 평균 ATE에서 ORB-SLAM3를 이겼다는 것은 공정한 결과인가요?**
일부만 그렇습니다. ORB-SLAM3는 sequence 01에서 실패해서 평균이 없고, loop가 있는 곳(00, 02, 05, 07)에서는 SLAM 시스템이 훨씬 좋습니다. 게다가 DINO-VO는 모든 translation의 실제 길이를 받습니다. KITTI에서 monocular 방법의 주된 오차 원인인 scale drift가 아예 없어지는 셈입니다(우리의 해석). 이 표는 "상대 rotation과 translation 방향이 좋다"는 뜻으로 읽어야 하고, "SLAM을 대체한다"는 뜻으로 읽으면 안 됩니다.

**Q. 속도는 어디서 나오나요?**
Dense field가 아니라 점 512개만 다루기 때문입니다. DROID나 DPVO처럼 correlation volume을 만들거나 반복 갱신을 하지 않고, backbone은 가장 작은 DINOv2(ViT-S)이고, detector는 filter 세 개이며, inference는 FP16입니다. 전체가 13.8 ms이고 그중 새로 제안한 두 부분은 2 ms도 쓰지 않습니다.

**Q. 직접 돌려 보려면 무엇이 필요한가요?**
논문에 코드 링크가 없으므로 공개된 부품으로 다시 만들어야 합니다. DINOv2 ViT-S, LightGlue, FinerCNN용 XFeat 방식 layer, 그리고 weighted eight-point layer가 필요합니다. Detector는 코드 몇 줄입니다. 학습에는 depth와 pose가 있는 TartanAir와 RTX 4090에서 3일 정도가 필요합니다. 실행할 때는 scale 정보와 카메라 intrinsics도 있어야 합니다.

## 실전 관점

**주차 스택에서의 위치.** GNSS가 닿지 않는 주차장에서 쓸 카메라 odometry의 front end 후보입니다. 어두운 조명, 반짝이는 바닥, motion blur 때문에 ORB 계열 feature가 힘들어하는 바로 그 환경입니다. 차에서는 scale이 없다는 점이 문제가 되지 않습니다. Wheel odometry가 매 step의 길이를 주고, DINO-VO는 rotation과 translation 방향을 주면 됩니다. Correspondence를 버리는 대신 **가중치를 주는** 발상은 AVM distortion error에 대응하는 weighted GICP를 쓰는 AVM visual SLAM 연구(Sensors 2023)와 같습니다. 그 논문의 가중치는 AVM 왜곡을 겨냥한 것이고, 여기서는 pose loss로 가중치를 학습합니다.

**실제 차에서 문제가 될 부분.**

- **AVM과 fisheye.** 이 방법은 pinhole 영상으로 학습하고 평가했습니다. AVM 영상은 지면 위로 펴서 합성한 영상이고, DINOv2가 그런 영상을 많이 봤을 것 같지 않습니다. 게다가 top-down 영상은 거의 전부가 한 평면이어서 eight-point algorithm이 degenerate해지는 경우에 해당합니다.
- **반복 구조.** 기둥과 주차선은 어디서나 비슷하게 생겼습니다. 연속한 frame 사이에서는 움직임이 작아서 loop closure 때보다는 잘못된 match가 덜 생기겠지만, 논문에는 그런 장면에서의 실험이 없습니다.
- **저속 주행.** 주차 속도에서는 parallax가 아주 작습니다. 24 px keyframe 규칙이 도움이 되지만, 차가 서 있거나 아주 천천히 움직이는 동안에는 오래된 keyframe 하나에 frame이 계속 쌓입니다.
- **연산 자원.** 72 FPS는 RTX 4090에서 잰 값입니다. 차량 탑재 컴퓨터에서의 시간은 나와 있지 않습니다.
- **Gradient 기반 keypoint.** 어두운 아스팔트 위의 밝은 주차선이 512개 점의 대부분을 끌어갈 것입니다. 직선 위의 점은 선 방향으로는 위치를 정하기 어렵습니다(aperture problem).

**일주일 안에 해 볼 실험.** 학습된 가중치가 없어서 전체 시스템을 돌릴 수는 없지만, 논문의 주장 두 가지는 주차장 로그로 싸게 확인할 수 있습니다. (1) SAL-A detector(Gaussian, Sobel, 14 px max-pooling, NMS 8)를 구현해서 전방 카메라 영상과 AVM 영상에서 점이 어디에 찍히는지 ORB나 SuperPoint와 비교합니다. (2) 사전 학습된 DINOv2 ViT-S로 1초 간격의 두 frame에서 patch feature를 뽑고, nearest-neighbour patch matching이 한 기둥을 다른 기둥과 얼마나 자주 혼동하는지 잽니다. 이렇게 하면 3일짜리 학습에 투자하기 전에, descriptor의 의미 정보 절반이 반복 구조가 많은 주차장에서 쓸모가 있는지 알 수 있습니다.

**논문 아이디어.** Wheel odometry로 scale을 주는 주차용 DINO-VO입니다. 차속이 scale과 motion prior를 주고, 학습한 confidence는 작은 sliding-window factor graph에서 측정 가중치가 되며, 움직이는 차가 있는 어둡고 반복적인 주차장에서 평가합니다. 두 번째 방향은 그 weighted GICP 연구와 바로 이어집니다. AVM 영상에서 correspondence 가중치를 pose loss로 학습하고, 그 논문에서 쓴 가중 방식과 비교하는 것입니다.

## 용어 정리

- **Visual odometry (VO)**: 영상에서 카메라의 움직임을 추정하고 이를 이어 붙여 trajectory를 만드는 기술.
- **Frame-to-frame VO**: 한 번에 영상 두 장만 쓰고 여러 frame을 함께 최적화하지 않는 VO.
- **DINOv2**: Label 없이 학습한 Vision Transformer. Patch feature가 도메인이 바뀌어도 강건합니다. 여기서는 patch 14 px, feature 384차원인 작은 모델을 씁니다.
- **Keypoint / descriptor**: 눈에 띄는 픽셀과, 다른 영상에서 그 픽셀을 알아보는 데 쓰는 벡터.
- **Essential matrix**: 올바른 match마다 x_jᵀ E x_i = 0을 만족하는 3 × 3 행렬 E. Rotation과 translation 방향을 담고 있습니다.
- **Weighted eight-point algorithm**: 8개 이상의 match로 SVD를 써서 E를 구하되, match마다 식에 confidence 가중치를 곱하는 방법.
- **Cheirality**: 삼각측량한 점이 두 카메라의 앞쪽에 있어야 한다는 조건. 여러 (R, t) 후보 중 올바른 것을 고르는 데 씁니다.
- **ATE, t_rel, r_rel**: 전체 trajectory 오차(m), 이동 거리 대비 translation drift(%), 100 m당 rotation drift(°).
