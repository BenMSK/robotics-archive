> **TL;DR** PRIX는 카메라 영상 한 프레임만 보고 4초 길이의 trajectory를 계획합니다. LiDAR도 쓰지 않고, 영상을 bird's-eye view로 기하학적으로 투영하지도 않습니다. ResNet-34의 각 stage 출력을 공유 self-attention block 하나(CaRT 모듈)로 다시 보정하고, DiffusionDrive에서 가져온 2-step diffusion head로 trajectory를 냅니다. NavSim-v1에서 파라미터 37M, 57 FPS로 PDMS 87.8을 기록했고, 카메라와 LiDAR를 함께 쓰는 DiffusionDrive는 60M, 45 FPS에 88.1입니다. Ablation을 보면 planning head보다 encoder와 보조 loss가 훨씬 중요합니다.

| 한눈에 보기 | |
|---|---|
| **과제** | End-to-end driving. 카메라 영상을 넣으면 ego trajectory가 나옵니다 |
| **입력 → 출력** | 현재 시점의 multi-camera 프레임 + ego 상태(속도, 가속도, navigation command) → 4초를 2 Hz로 나눈 waypoint 8개(x, y, heading) |
| **핵심 아이디어** | 카메라에서 BEV로 가는 투영을 건너뜁니다. 공유 self-attention block으로 ResNet의 모든 stage에 장면 전체의 맥락을 섞어 넣고, 학습한 grid가 ego 좌표계에 맞춰지는 일은 supervision에만 맡깁니다 |
| **실험 환경** | NavSim-v1, NavSim-v2, nuScenes(open-loop planning) |
| **대표 결과** | NavSim-v1 PDMS 87.8, 57 FPS, 파라미터 37M. 논문의 표에서 카메라만 쓰는 방법 중 1위이고, 카메라 + LiDAR인 DiffusionDrive보다 0.3 낮습니다 |
| **코드** | "출판 시 공개 예정". Project page는 https://maxiuw.github.io/prix |

## 왜 이 논문인가

End-to-end driving 모델이 무거운 이유는 보통 둘 중 하나입니다. 카메라와 LiDAR를 융합해서 차에 LiDAR가 있어야 하거나, 카메라만 쓰더라도 영상을 bird's-eye view (BEV) feature map으로 끌어올린 뒤 그 위에 인식, 예측, 계획 head를 쌓아서 파라미터가 1억 개를 넘고 초당 몇 프레임밖에 나오지 않습니다.

PRIX는 실제로 얼마나 적은 구성으로 충분한지를 묻습니다. 답은 평범한 영상 backbone, attention 모듈 하나, 빌려 온 planning head, 그리고 제대로 고른 학습 loss입니다. 점수가 1등은 아니지만 1등에 가깝고, 크기와 속도는 차량용 컴퓨터에 올릴 만한 수준입니다.

모델 자체보다 ablation이 더 쓸모 있습니다. 학습 기반 planner라면 누구나 마주치는 질문, 즉 성능이 planner에서 나오는지 planner에 들어가는 입력에서 나오는지에 숫자로 답하기 때문입니다. 여기서 답은 분명하게 "입력"입니다. 요즘 diffusion planning head가 어떻게 동작하는지, 그리고 "BEV 없음"이라는 말이 자세히 들여다보면 실제로 무슨 뜻인지도 함께 정리할 수 있습니다.

## 먼저 알아둘 것

- **End-to-end driving.** Network 하나가 센서 데이터를 ego trajectory로 바로 바꾸고, 기록된 사람의 주행을 따라 하도록 학습합니다. 인식, 예측, 계획 모듈 사이에 따로 넘겨주는 단계가 없습니다. 다만 그런 과제를 학습용 보조 loss로 남겨 두는 경우가 많습니다.
- **Bird's-eye view (BEV)와 그 비용.** 주행용 network는 대부분 카메라 feature를 차 주변을 위에서 내려다본 grid로 바꿉니다. Planning을 그 좌표계에서 하는 것이 자연스럽기 때문입니다. 이 변환(예를 들어 "Lift, Splat, Shoot")은 pixel마다 깊이를 예측하고 카메라 calibration을 써서 feature를 grid에 뿌립니다. 논문은 이 단계가 "특히 카메라 쪽에서 계산 비용이 크다"고 말합니다.
- **ResNet의 stage와 feature pyramid.** ResNet은 영상을 네 개의 stage로 처리합니다. 앞쪽 stage는 크기가 크고 세부(경계선, 차선 페인트)가 살아 있는 map을 내고, 뒤쪽 stage는 크기가 작고 의미(여기는 교차로다)가 담긴 map을 냅니다. Feature Pyramid Network (FPN)는 그 의미를 해상도가 높은 map으로 다시 올려 보내는 top-down 경로입니다.
- **Self-attention.** Feature map을 token으로 자릅니다. Token마다 다른 모든 token과의 유사도 점수를 계산하고, 점수를 합이 1인 가중치로 바꾼 뒤, 그 token을 모든 token의 가중 평균으로 바꿉니다. 그래서 어느 위치든 영상 전체의 정보를 한 번에 쓸 수 있습니다. Convolution으로는 안 되는 일입니다.
- **Trajectory를 위한 diffusion.** Diffusion model (확산 모델)은 노이즈를 지우도록 학습합니다. 실제 trajectory에 Gaussian 노이즈를 더하고, network가 원래 것을 복원하도록 학습합니다. 실행할 때는 노이즈가 낀 것에서 시작해 단계적으로 노이즈를 지워 그럴듯한 trajectory를 만듭니다. 여기서 그대로 가져다 쓴 DiffusionDrive의 요령은 순수한 노이즈가 아니라 노이즈를 조금 섞은 **anchor**(대표 trajectory) 몇 개에서 시작하는 것이고, 그러면 두 step이면 충분합니다.
- **NavSim과 PDMS.** NavSim은 실제 로그 장면으로 planner를 평가합니다. Planner가 현재 센서 데이터로 4초짜리 trajectory를 내면, 그 trajectory를 시뮬레이션하고 규칙 기반 점수(PDMS, 0–100)로 충돌, 도로 이탈, 진행 정도, time-to-collision, 승차감을 확인합니다.

## 문제

| 접근 | 동작 방식 | 부족한 점 |
|---|---|---|
| 카메라 + LiDAR 융합 (Transfuser, GoalFlow, DiffusionDrive) | 두 센서를 BEV 표현으로 융합한 뒤 계획 | 양산차에는 없는 LiDAR가 필요하고, 카메라를 BEV로 바꾸는 비용도 여전히 듭니다 |
| 카메라만 쓰되 BEV 스택 전체를 갖춘 방법 (UniAD, VAD) | 영상을 BEV로 올리고 그 위에 인식, 예측, 계획 head | 파라미터가 100M을 넘습니다. 논문의 측정으로 UniAD는 3 FPS, VADv2는 25 FPS입니다 |
| **PRIX** | 평범한 backbone + attention, 기하학적 lifting 없음, planning head 하나 | 고정된 카메라 구성 하나에 묶입니다(한계 참고) |

논문의 중심 주장은 어디에 힘을 써야 하는가에 관한 것입니다. "시스템 성능을 좌우하는 일차 요인은 visual feature extractor"이고, 계산 비용의 대부분도 바로 그 부분에서 나온다고 합니다. 그래서 설계 목표는 planning에 쓸 만큼 풍부하면서도 값싼 encoder입니다.

![Figure 1. NavSim-v1에서의 점수와 속도. 가로축은 초당 프레임 수, 세로축은 PDMS, 원의 크기는 파라미터 수입니다. PRIX(초록, 37M)는 57 FPS, 87.8에 있고, DiffusionDrive(파랑, 60M, 45 FPS, 88.1) 바로 아래이며 Transfuser(주황, 56M, 60 FPS, 84.0)보다 훨씬 위입니다. UniAD(125M)와 VAD(100M)는 더 크고 느리고 점수도 낮습니다. (논문 그림)](fig1.jpg)

Figure 1은 논문의 주장을 그림 한 장에 담은 것입니다. 초록 원이 가장 작고, 거의 가장 빠르고, 거의 가장 높습니다.

## 핵심 아이디어

**기하학적인 BEV를 만들지 않습니다. 평범한 영상 backbone의 모든 stage가 장면 전체를 보게 하고, 물체가 어디 있는지는 학습 loss가 network에 가르치게 합니다.**

두 가지 장치가 이것을 가능하게 합니다.

1. **CaRT (Context-aware Recalibration Transformer).** ResNet의 stage가 끝날 때마다 self-attention block이 feature map 전체를 보고, 각 위치를 나머지 전부에 비추어 다시 읽은 "보정된" 사본을 만듭니다. 이 사본을 원본과 concatenate해서 다음 stage로 넘깁니다. 네 stage가 모두 같은 attention weight 한 벌을 씁니다.
2. **투영한 BEV 대신 학습한 planner grid.** 마지막 feature를 planner가 읽는 2D grid로 재배열합니다. 이 grid가 위에서 본 모양이 되도록 구조적으로 강제하는 것은 없습니다. 카메라 intrinsic도 extrinsic도 쓰지 않습니다. Grid가 ego 좌표계에 맞춰지는 이유는 오직 그 grid에서 계산하는 loss(semantic map, 물체 box, trajectory)가 ego 좌표계로 정의되어 있기 때문입니다.

**비유.** 교정자 네 명이 한 페이지를 차례로 본다고 합시다. 뒤로 갈수록 더 큰 단위로 읽습니다. 글자, 단어, 문장, 문단 순서입니다. 보통은 각자 앞사람이 넘겨준 것만 봅니다. CaRT는 여기에 편집자 한 명을 더합니다. 편집자는 교정자 한 명이 끝날 때마다 페이지 전체를 훑어보고 여백에 메모를 남깁니다("이 문단은 좌회전 이야기니까 도로 위의 저 화살표가 중요하다"). 다음 교정자는 본문과 메모를 함께 받습니다. 편집자는 매번 같은 사람이고, 이것이 weight 공유에 해당합니다.

| | 일반적인 카메라 전용 스택 (UniAD, VAD) | PRIX |
|---|---|---|
| 카메라 → planning 좌표계 | Calibration을 쓰는 기하학적 lifting | 학습으로 얻는 "fold and project", calibration 없음 |
| 전역 맥락 | 뒤늦게 BEV에서 추가 | Backbone의 stage마다 주입 |
| 사용 프레임 수 | 2–4 | 1 |
| 크기 | 파라미터 100M 이상 | 37M |
| Planning head | 자체 설계 | DiffusionDrive의 anchor 기반 diffusion (2 step) |

## 작동 방식

```flow
1. Multi-scale feature 추출 | ResNet-34의 stage f1–f4가 카메라 영상을 feature map x1–x4로 바꿉니다.
2. CaRT로 재보정 | Stage가 끝날 때마다 공유 self-attention block 하나가 장면 전체의 맥락을 더하고, 결과를 다시 concatenate해 다음 stage에 넣습니다.
3. Global feature와 local feature 만들기 | 마지막으로 보정된 map이 global feature이고, FPN 방식의 top-down 경로가 해상도가 더 높은 local feature를 만듭니다.
4. Fold and project | Global token과 ego 상태 token이 token memory를 이루고, 이를 2D로 다시 접어 local feature와 합치면 planner grid가 됩니다.
5. Anchor의 노이즈 제거 | Diffusion head가 visual feature와 ego 상태를 조건으로, 노이즈 섞인 anchor trajectory를 2 step에 다듬습니다.
6. 보조 과제와 함께 학습 | Planning loss에 detection loss와 semantic map loss를 더해 feature를 다듬습니다.
```

![Figure 2. PRIX 전체를 왼쪽에서 오른쪽으로 그린 그림입니다. 입력 영상이 CaRT가 붙은 backbone(분홍 상자)으로 들어갑니다. ResNet stage f마다 "self att + residual"이 뒤따르고, 그렇게 보정된 feature x^c가 다음 stage로 들어갑니다. 결과인 visual feature(초록)는 위쪽의 보조 과제로 가고, 오른쪽으로는 ego 상태, 노이즈 섞인 anchor(도로 영상 위의 여러 색 곡선)와 함께 conditional diffusion planner로 갑니다. 출력은 최종 trajectory 하나(초록 곡선)입니다. (논문 그림)](fig2.jpg)

### 1단계: Multi-scale feature 추출

**입력**은 현재 시점의 카메라 영상뿐입니다. 과거 프레임은 쓰지 않습니다. **출력**은 ResNet stage마다 하나씩 나오는 feature map 네 개 x₁ … x₄이고, 뒤로 갈수록 작고 추상적입니다.

Backbone은 NavSim에서 ResNet-34, nuScenes에서 ResNet-50입니다. 논문은 여기서 생기는 딜레마를 이렇게 적습니다. 앞쪽 layer는 세밀한 공간 정보를 잡지만 장면 수준의 이해가 없고, 깊은 layer는 의미가 풍부하지만 공간적으로 거칩니다. 주행에는 둘이 동시에 필요합니다. 교차로가 다가온다는 것도 알아야 하고, 차로가 정확히 어떻게 휘는지도 알아야 합니다.

NavSim에서 카메라를 몇 대 쓰는지, 해상도가 얼마인지는 논문에 나와 있지 않습니다. Figure 2에 그려진 feature map이 가로로 긴 파노라마인 것을 보면 Transfuser의 NavSim baseline처럼 전방 카메라들을 이어 붙인 것으로 보입니다(우리의 해석입니다).

### 2단계: CaRT로 재보정

![Figure 3. Feature extractor의 상세 구조입니다. 회색 상자가 ResNet stage f₁ … f₄입니다(위에서 아래로 지그재그). Stage가 끝날 때마다 출력 x는 두 갈래로 갑니다. 하나는 self-attention block(보라색)으로, 하나는 점선으로 그린 skip connection으로 갑니다. 둘을 concatenate한 x^c가 다음 stage의 입력입니다. 네 번째 stage 뒤의 attention 출력이 "global features"이고, FPN이 이것을 "local features"로 바꾸며, "fold and project"가 둘을 합쳐 planner에 줄 visual feature를 만듭니다. (논문 그림)](fig3.jpg)

Figure 3에서 stage 하나, 예를 들어 stage 1을 따라가 봅시다.

**(1) Pooling.** Stage 출력 x₁을 adaptive average pooling으로 고정된 크기로 줄입니다. 그래야 어느 stage든 attention block에 같은 수의 token을 넘깁니다. 논문은 "512 feature size"라고 적었습니다. Table I을 보면 이 값은 attention block의 폭으로 보이고(우리의 해석입니다), pooling한 map의 공간 크기는 나와 있지 않습니다.

**(2) Attention.** Multi-head self-attention block 하나가 token들을 처리합니다. 모든 stage에서 같은 projection 행렬 W_Q, W_K, W_V를 씁니다.

```
Q = x·W_Q      K = x·W_K      V = x·W_V
A = softmax( Q·Kᵀ / √d_k ) · V
```

각 token은 query Q("나는 무엇을 찾는가"), key K("나는 무엇을 담고 있는가"), value V("나는 무엇을 넘겨주는가")로 바뀝니다. `Q·Kᵀ`는 모든 token 쌍 사이의 유사도 점수표이고, `√d_k`(key의 차원)는 점수가 적당한 범위에 머물게 하며, softmax는 각 행을 합이 1인 가중치로 바꿉니다. 출력 A는 token마다 모든 value를 가중 평균한 값입니다.

작은 예시입니다. 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 앞쪽 차로 위의 token이 정지선 token과는 2.0, 주차된 차 token과는 0.7, 하늘 token과는 0.0의 점수를 얻었다고 합시다. Softmax를 거치면 가중치가 0.71, 0.19, 0.10이 됩니다. 차로 token의 새 내용은 정지선 71%, 주차된 차 19%, 하늘 10%입니다. 두 위치가 영상에서 멀리 떨어져 있어도, 차로 token은 이제 앞에 정지선이 있다는 것을 "압니다".

**(3) Concatenate.** A를 x₁의 크기로 다시 upsample하고 x₁과 concatenate합니다(skip connection). 그 결과 x₁ᶜ가 ResNet stage 2의 입력입니다.

Stage 2, 3, 4 뒤에도 같은 일을 합니다. 논문은 이것이 단순히 정보를 더하는 것 이상이라고 강조합니다. 다음 stage가 맥락이 더해진 map**에서** feature를 계산하므로, 그 뒤로는 맥락이 국소적인 증거를 해석하는 방식 자체를 바꿉니다. 이 모듈은 SE와 CBAM에서 "영감을 받았다"고 합니다. 둘 다 pooling한 통계로 feature channel의 가중치를 다시 매기는 고전적인 block인데, CaRT는 그 일을 온전한 self-attention으로 합니다.

**왜 stage 사이에 attention weight를 공유할까요?** Table I은 stage마다 attention block을 따로 두는 경우와, 폭을 바꿔 가며 block 하나를 공유하는 경우를 비교합니다.

| CaRT 구성 | 파라미터 | PDMS | FPS |
|---|---|---|---|
| Stage마다 별도 attention | 39M | 87.3 | 54.4 |
| 공유, 폭 256 | 33M | 87.0 | 57.9 |
| **공유, 폭 512** | 37M | **87.8** | 57.0 |
| 공유, 폭 768 | 39M | 87.7 | 56.0 |

폭 512의 공유 block은 별도 block보다 작고, 빠르고, 0.5점 높습니다. 저자들은 "전역 맥락으로 국소 feature를 재보정하는 것은 보편적인 원리"여서 weight 한 벌로 모든 수준에서 배울 수 있다고 해석합니다. 다만 네 행이 모두 0.8점 안에 있으므로 효과는 크지 않습니다.

**CaRT가 정말 필요할까요?** Table III은 CaRT를 뺍니다. Skip 경로는 남기되, 그 위의 feature는 attention 없이 pooling과 upsample만 거칩니다.

| 구성 | 파라미터 | PDMS | FPS |
|---|---|---|---|
| CaRT가 있는 PRIX | 37M | 87.8 | 57.0 |
| CaRT가 없는 PRIX | 20M | 76.4 | 70.9 |

이쪽이 큰 차이입니다. 파라미터 17M과 14 FPS를 들여 PDMS 11.4를 얻습니다. 장면 전체를 보는 attention이 없으면 ResNet feature만으로는 부족합니다.

### 3단계: Global feature와 local feature 만들기

네 번째 stage 뒤의 출력을 **global feature**라고 부르고 x₅ᶜ로 씁니다. 크기는 작지만 모든 위치가 이미 장면 전체의 맥락을 담고 있는 map입니다. 공간 정밀도를 되찾기 위해 network는 "Feature Pyramid Network와 비슷한" top-down 경로로 끝납니다. Upsampling과 3×3 convolution layer를 여러 번 거쳐 해상도가 더 높은 map인 **local feature** x₅ᴸ를 만듭니다.

결국 encoder에서 두 가지가 나옵니다. **장면이 무엇인지** 아는 거친 map과, **물체가 정확히 어디 있는지** 아는 더 세밀한 map입니다. 두 map의 크기는 논문에 나와 있지 않습니다.

### 4단계: Fold and project로 planner grid 만들기

![Figure 4. "Fold and project". 위쪽(노란 띠, "token memory")에서는 global feature X₅ᶜ를 token의 열로 펼치고, transformer block으로 처리한 뒤, 다시 2D map으로 접어 upsample합니다. 아래쪽에서는 local feature X₅ᴸ를 거기에 concatenate합니다(파란 사각형 안의 노란 사각형). 1×1 convolution이 이 묶음을 planner grid로 투영하고, planner grid는 차 주변의 초록색 격자로 그려져 있습니다. (논문 그림)](fig4.jpg)

Planner는 학습으로 만들어지는 두 구조를 읽고, 둘은 Figure 4처럼 만들어집니다.

- **Token memory.** Global map을 H_c × W_c개의 token으로 펼치고, ego 상태를 담은 token 하나를 덧붙입니다. Token마다 학습한 index embedding을 더해서, 그 token이 어느 카메라 view의 어느 위치에서 왔는지 network가 알게 합니다. Planning head의 transformer decoder에서는 학습한 query가 이 memory를 key와 value로 삼아 attention을 한 뒤 trajectory query와 agent query로 나뉩니다.
- **Planner grid.** 같은 memory를 2D로 다시 "접습니다". 상태 token을 버리고, visual token을 H_c × W_c로 reshape하고, local feature의 크기로 upsample하고, local feature와 concatenate한 뒤, point-wise projection(1×1 convolution)을 적용합니다. 결과가 grid G입니다.

**이 grid가 또 하나의 영상 feature가 아니라 도로의 지도가 되는 이유는 무엇일까요?** Supervision뿐입니다. 논문의 표현으로 이 grid는 "기하학적인 BEV가 아니라 supervision을 통해 ego 좌표계에 정렬된, 학습한 canonical grid"이고 "카메라 intrinsic이나 extrinsic은 쓰지 않습니다". 조건도 그만큼 분명하게 적혀 있습니다. "view 순서와 해상도가 일정한 고정 카메라 구성에 의존한다"는 것입니다. 카메라 구성이 고정이면 기하 관계가 변하지 않으므로 network가 그것을 weight에 외워 둘 수 있습니다. 영상의 이 영역은 언제나 도로의 저 부분에 해당한다는 식입니다.

### 5단계: Anchor의 노이즈를 제거해 trajectory 만들기

Planning head는 DiffusionDrive의 conditional denoising diffusion head입니다.

**Anchor.** 학습 전에 학습 세트의 모든 ground-truth trajectory를 K-means로 묶습니다. Cluster 중심 하나가 anchor 하나이고, "좌회전"이나 "차로 유지" 같은 대표 기동입니다. Anchor를 몇 개 쓰는지는 논문에 나와 있지 않습니다.

**Forward process (노이즈 추가).** 깨끗한 trajectory τ⁰(ego 좌표계의 waypoint (x_t, y_t)의 열)와 diffusion step i에 대해 다음과 같습니다.

```
q(τⁱ | τ⁰) = N( τⁱ ;  √ᾱᵢ · τ⁰ ,  (1 − ᾱᵢ) · I )        ᾱᵢ = (1 − β₁)(1 − β₂)…(1 − βᵢ)
```

말로 풀면, 노이즈가 낀 trajectory는 깨끗한 것을 √ᾱᵢ배로 줄이고 분산 1 − ᾱᵢ의 Gaussian 노이즈를 더한 것입니다. β는 step마다 더하는 작은 노이즈의 양이고, ᾱᵢ는 i step 뒤에 원래 신호가 얼마나 남았는지를 나타냅니다. i가 커지면 ᾱᵢ가 0으로 가고 trajectory는 순수한 노이즈가 됩니다.

두 줄짜리 예시입니다. 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. ᾱ = 0.9이면 waypoint 좌표 10.0 m는 0.949 × 10.0 + 0.316 × ε = 9.49 + 0.316·ε이 됩니다. ε은 표준 정규분포에서 뽑은 값입니다. ε = 1이면 9.80 m입니다. 조금 어긋났을 뿐이라 고치기 쉽습니다. ᾱ = 0.1이었다면 3.16 + 0.949·ε이 되어 원래 값이 거의 남지 않습니다.

**Reverse process (노이즈 제거).** Network ε_θ는 노이즈가 낀 trajectory, step i, visual feature, ego 상태, 노이즈 섞인 anchor를 받아 더해진 노이즈를 예측하도록 학습합니다. 학습 중에는 ground-truth trajectory에 가장 가까운 anchor를 골라 Gaussian 노이즈를 섞습니다. 실행할 때는 head가 노이즈 섞인 anchor에서 출발해 노이즈를 지웁니다. Anchor가 이미 말이 되는 기동이므로, 논문은 이 "강한 prior" 덕분에 모델이 "아주 적은 step(예: n = 2)"으로 끝낼 수 있다고 말합니다.

**왜 두 step뿐일까요?** 저자들은 2에서 50까지 시험했습니다.

![Figure 5. NavSim-v1의 PDMS(세로축)와 diffusion step 수(가로축)의 관계입니다. 파란 점은 2 step에서 약 87.8, 20 step에서 약 86.9, 50 step에서 약 84.8로 내려갑니다. 주황 점선은 추세선입니다. Step을 늘릴수록 결과가 나빠집니다. (논문 그림)](fig5.jpg)

Figure 5에서 step을 늘릴수록 점수가 **내려갑니다**(수치는 그림에서 읽은 값입니다). 논문은 이를 "over-smoothing"이 최종 예측의 품질을 떨어뜨리기 때문이라고 설명합니다. 두 step이 가장 좋으면서 가장 쌉니다.

**끝점을 명시적으로 주면 도움이 될까요?** GoalFlow는 trajectory의 마지막 점을 planner의 조건으로 줍니다. Table II는 그것을 여기서 시험합니다.

| Diffusion head의 조건 | PDMS |
|---|---|
| Anchor만 | 87.8 |
| 끝점만 | 83.5 |
| Anchor + 끝점 | 85.9 |

Anchor에 끝점을 더하면 1.9점이 떨어집니다. 저자들은 두 신호가 충돌한다고 해석합니다. Anchor는 단계별로 이끌고, 끝점은 전체를 한쪽으로 당깁니다.

### 6단계: 보조 과제와 함께 학습

전체 loss(Eq. 1)는 가중합입니다.

```
L = λ_plan · L_plan + λ_det · L_det + λ_sem · L_sem
```

- **L_plan**은 planning loss입니다. 예측한 waypoint와 사람의 waypoint 사이의 평균 L1 거리, 즉 `(1/T) · Σ_t ‖p̂_t − p_t‖₁`입니다. 예측한 waypoint가 x로 0.3 m, y로 0.1 m 어긋나면 0.4만큼 기여합니다.
- **L_det**은 object detection loss입니다. `λ_cls · L_cls + λ_reg · L_reg`이고, 교통 참여자를 분류하는 focal loss와 3D box에 대한 L1 loss를 더한 것입니다. Feature가 차량과 보행자를 알아차리게 만듭니다.
- **L_sem**은 semantic consistency loss입니다. 예측한 semantic map과 ground-truth semantic map(주행 가능 영역, 차로 경계) 사이의 pixel 단위 cross-entropy입니다. Feature가 정적인 도로 구조를 담게 만듭니다.

λ 가중치의 값은 논문에 나와 있지 않습니다.

실행할 때 버리는 출력을 위한 과제를 왜 더할까요? Trajectory만으로는 가르치는 힘이 아주 약하기 때문입니다. 장면마다 waypoint 여덟 개로는 사람이 **왜** 그렇게 운전했는지 거의 알 수 없습니다. Table VII은 NavSim-v1에서 각 loss가 얼마를 더하는지 보여 줍니다(이 표는 detection을 box loss와 class loss로 나누었습니다).

| 사용한 loss | PDMS |
|---|---|
| Planning만 | 70.4 |
| Planning + box | 82.3 |
| Planning + semantic | 85.7 |
| Planning + box + semantic | 86.9 |
| Planning + box + semantic + class (전체) | 87.8 |

Semantic map loss 하나가 15.3점이고, 전부 합치면 17.4점입니다. 4단계의 planner grid를 ego 좌표계에 붙잡아 두는 것도 이 loss입니다.

**학습 환경.** NVIDIA A100(40 GB) 8장, GPU당 batch size 64입니다. NavSim에서는 100 epoch, AdamW, 초기 learning rate 1e−5, weight decay 1e−3, β = (0.9, 0.999)이고, epoch 70에서 learning rate에 0.1을 곱하며, image encoder는 나머지의 절반 learning rate로 학습합니다. nuScenes에서는 SparseDrive의 일정을 따릅니다. Stage 1을 100 epoch 학습한 뒤 stage 2를 10 epoch fine-tuning합니다.

## 예시로 따라가기

**1부. Planning 한 주기.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 차가 교차로에 접근하고 있고 navigation command는 "좌회전"입니다.

| 단계 | 일어나는 일 | 지어낸 숫자 |
|---|---|---|
| Backbone + CaRT | 좌회전 화살표, 신호등, 가로지르는 차는 영상에서 서로 멀리 떨어져 있습니다. Attention이 stage마다 이들을 연결합니다 | — |
| Token memory | Global token들 + ego 상태 token 1개(속도 6 m/s, command "좌회전") | — |
| Anchor | "좌회전" anchor의 끝점은 ego 좌표계에서 (18.0, 9.0) m이고, 노이즈가 끝점을 (18.7, 8.2)로 옮깁니다 | 사람의 끝점은 (20.0, 7.0) |
| Denoising step 1 | Head가 노이즈 섞인 anchor를 feature가 뒷받침하는 쪽으로 당깁니다 | 끝점 (19.4, 7.6) |
| Denoising step 2 | 두 번째 보정 | 끝점 (19.9, 7.1) |
| 출력 | Waypoint 8개. 4초 동안 0.5초마다 하나씩이고 각각 x, y, heading을 가집니다 | 최종 끝점이 사람의 끝점에서 0.14 m |

이 예시의 요점은 이렇습니다. 큰 틀은 anchor가 잡습니다(이미 대략 맞는 크기의 좌회전입니다). Denoising 두 step은 카메라에 보이는 것을 근거로 1–2 m 정도만 조정합니다.

**2부. 논문에 실린 두 장면.**

![Figure 6의 (a). 왼쪽은 여러 차로가 있는 교차로의 전방 카메라 영상이고, 도로 위에 계획 경로 두 개(빨간색과 초록색 점선 곡선)가 그려져 있습니다. 둘 다 왼쪽으로 휘고 거의 겹칩니다. 오른쪽은 같은 장면을 위에서 본 것으로, ego 차량이 빨간 상자, 다른 차량이 파란색이고 교차로를 지나는 경로가 표시되어 있습니다. 논문 캡션은 "혼잡한 교차로에서의 안전한 좌회전"입니다. (논문 그림)](fig6.jpg)

Figure 6의 (a)에서 두 곡선은 모델의 계획과 사람의 trajectory입니다. 교차로에 다른 차량이 여럿 있는 좌회전 내내 둘이 거의 완전히 겹칩니다. 어느 색이 어느 쪽인지는 논문에 적혀 있지 않습니다.

![Figure 6의 (b). 왼쪽은 앞에 차들이 있는 직선 다차로 도로이고, 빨간 경로와 초록 경로가 나란히 가다가 횡방향으로 조금 다른 위치에서 끝납니다. 오른쪽은 같은 장면을 위에서 본 것입니다. 논문 캡션은 "PRIX가 다른 차와 더 큰 거리를 유지하므로 ground truth보다 안전하다"입니다. (논문 그림)](fig7.jpg)

(b)가 더 흥미로운 경우입니다. 계획과 사람의 trajectory가 다르고, 저자들은 옆 차와 간격을 더 두는 모델 쪽이 더 안전하다고 주장합니다. 모방 지표(사람의 경로와의 거리)와 안전이 같은 것이 아님을 다시 보여 주는 예이고, NavSim이 로그와의 거리가 아니라 규칙으로 점수를 매기는 이유이기도 합니다.

## 결과

**Benchmark와 지표.** NavSim-v1은 계획한 4초 trajectory를 non-reactive로 시뮬레이션하고 PDMS(Eq. 2)로 점수를 매깁니다.

```
PDMS = (NC × DAC) × ( EP, TTC, C의 가중 평균 )
```

NC(자기 과실 충돌 없음)와 DAC(주행 가능 영역 준수)는 곱해지는 항이고, EP(ego 진행), TTC(time-to-collision), C(승차감)는 평균을 냅니다. 말로 풀면, 충돌하거나 도로를 벗어나면 그 장면은 0점이고, 그렇지 않으면 진행 정도, 안전 여유, 부드러움에 점수를 줍니다. 논문은 가중치를 적지 않았는데, NavSim benchmark에서는 5, 5, 2입니다. 이 가중치로 충돌 없고 도로 위에 있으며 EP 0.8, TTC 1, C 1인 장면은 (5 × 0.8 + 5 × 1 + 2 × 1) / 12 = 0.917, 즉 91.7점입니다.

- **NavSim-v2**: 계획을 반응하는 교통 속에서 실행하고("pseudo-simulation") Extended PDM Score (EPDMS, Eq. 3)로 평가합니다. 곱해지는 항과 가중 평균이라는 구조는 같고 항이 더 많습니다.
- **nuScenes**: 사람의 trajectory와 open-loop로 비교합니다. 1, 2, 3초에서의 L2 거리(m)와 충돌률입니다.

속도는 RTX 3090 한 장, batch size 1, FP16 mixed precision으로, 입력 tensor에서 trajectory까지의 forward pass 전체를 측정했습니다. 코드를 공개한 방법만 측정했습니다.

**NavSim-v1 (Table IV).** 모두 ResNet-34 backbone입니다. C+L은 카메라와 LiDAR입니다.

| 방법 (입력, 프레임 수) | NC / DAC / TTC / Comf. / EP | PDMS | FPS |
|---|---|---|---|
| VADv2 (카메라, 4) | 97.2 / 89.1 / 91.6 / 100 / 76.0 | 80.9 | 25 |
| Hydra-MDP (C+L, 4) | 97.9 / 91.7 / 92.9 / 100 / 77.6 | 83.0 | — |
| UniAD (카메라, ≥2) | 97.8 / 91.9 / 92.9 / 100 / 78.8 | 83.4 | 3 |
| PARA-Drive (카메라, 2) | 97.9 / 92.4 / 93.0 / 99.8 / 79.3 | 84.0 | — |
| Hydra-MDP++ (카메라, 2) | 97.6 / 96.0 / 93.1 / 100 / 80.4 | 86.6 | — |
| Transfuser (C+L, 1) | 97.7 / 92.8 / 92.8 / 100 / 79.2 | 84.0 | 60 |
| GoalFlow (C+L, 1) | 98.3 / 93.8 / 94.3 / 100 / 79.8 | 85.7 | — |
| DiffusionDrive (C+L, 1) | 98.2 / 96.2 / 94.7 / 100 / 82.2 | **88.1** | 45 |
| **PRIX** (카메라, 1) | 98.1 / **96.3** / 94.1 / 100 / **82.3** | 87.8 | 57 |

**NavSim-v2 (Table V).** 모두 카메라 전용입니다. 열은 benchmark의 세부 점수로, NC, DAC, 주행 방향 준수(DDC), 신호등 준수(TL), EP, TTC, 차로 유지(LK), history comfort (HC), extended comfort (EC)입니다. 논문은 이 약어들을 풀어 쓰지 않았고, 이름은 benchmark의 것입니다.

| 방법 | NC / DAC / DDC / TL | EP / TTC / LK / HC / EC | EPDMS |
|---|---|---|---|
| Human agent | 100 / 100 / 99.8 / 100 | 87.4 / 100 / 100 / 98.1 / 90.1 | 90.3 |
| Ego-status MLP | 93.1 / 77.9 / 92.7 / 99.6 | 86.0 / 91.5 / 89.4 / 98.3 / 85.4 | 64.0 |
| Transfuser | 96.9 / 89.9 / 97.8 / 99.7 | 87.1 / 95.4 / 92.7 / 98.3 / 87.2 | 76.7 |
| HydraMDP++ | 97.2 / 97.5 / 99.4 / 99.6 | 83.1 / 96.5 / 94.4 / 98.2 / 70.9 | 81.4 |
| DriveSuprim | 97.5 / 96.5 / 99.4 / 99.6 | 88.4 / 96.6 / 95.5 / 98.3 / 77.0 | 83.1 |
| **PRIX** | 98.0 / 95.6 / 99.5 / 99.8 | 87.4 / 97.2 / 97.1 / 98.3 / 87.6 | **84.2** |

**nuScenes (Table VI).** 카메라 전용 방법들입니다.

| 방법 (backbone) | L2 m (1 s / 2 s / 3 s / 평균) | 충돌률 % (1 s / 2 s / 3 s / 평균) | FPS |
|---|---|---|---|
| ST-P3 (EffNet-b4) | 1.33 / 2.11 / 2.90 / 2.11 | 0.23 / 0.62 / 1.27 / 0.71 | 1.6 |
| UniAD (ResNet-101) | 0.45 / 0.70 / 1.04 / 0.73 | 0.62 / 0.58 / 0.63 / 0.61 | 1.8 |
| OccNet (ResNet-50) | 1.29 / 2.13 / 2.99 / 2.14 | 0.21 / 0.59 / 1.37 / 0.72 | 2.6 |
| VAD (ResNet-50) | 0.41 / 0.70 / 1.05 / 0.72 | 0.07 / 0.17 / 0.41 / 0.22 | 4.5 |
| SparseDrive (ResNet-50) | 0.29 / 0.58 / 0.96 / 0.61 | 0.01 / 0.05 / 0.18 / 0.08 | 9.0 |
| DiffusionDrive, 저자들이 다시 돌린 결과 (ResNet-50) | 0.31 / 0.62 / 1.03 / 0.65 | 0.03 / 0.06 / 0.19 / 0.09 | 8.2 |
| **PRIX** (ResNet-50) | **0.26 / 0.53 / 0.93 / 0.57** | **0.00 / 0.04 / 0.18 / 0.07** | **11.2** |

**Planning head 교체 (Table VIII)**, NavSim-v1, ResNet-34 기준입니다.

| Planning head | PDMS | 파라미터 | FPS |
|---|---|---|---|
| Diffusion (기본) | 87.8 | 37M | 57.0 |
| LSTM | 86.7 | 34M | 63.4 |
| Transformer | 85.4 | 35M | 62.8 |
| MLP | 85.1 | 33M | 65.3 |

표를 읽는 법은 다음과 같습니다.

- **NavSim-v1에서 PRIX는 1등이 아니라 2등입니다.** LiDAR도 쓰는 DiffusionDrive가 PDMS 0.3 앞섭니다. PRIX는 카메라 전용 중에서는 가장 높고, DiffusionDrive보다 12 FPS 빠르며, Transfuser보다는 3 FPS 느리지만 점수가 3.8 높습니다. 개별 지표에서 앞서는 폭은 아주 작습니다. DAC 96.3 대 96.2, EP 82.3 대 82.2입니다.
- **점수가 어디서 나오는가.** 보조 loss가 +17.4(70.4 → 87.8), CaRT가 +11.4(76.4 → 87.8), MLP 대신 diffusion head를 쓰는 것이 +2.7(85.1 → 87.8)입니다. PRIX feature 위에 MLP head만 올려도(85.1) 카메라 + LiDAR인 Transfuser(84.0)를 이미 넘습니다. 중요한 것은 encoder라는 논문의 주장을 가장 강하게 뒷받침하는 근거입니다.
- **Diffusion head는 가장 느린 head입니다.** 논문도 그렇게 적었습니다. MLP 변형은 65.3 FPS이고 diffusion은 57.0 FPS입니다.
- **NavSim-v2에서 PRIX는 총점으로는 1위(84.2, DriveSuprim은 83.1)지만 모든 열에서 1위는 아닙니다.** DAC(95.6)가 HydraMDP++(97.5)와 DriveSuprim(96.5)보다 낮습니다. 이 둘과 가장 크게 벌어지는 항목은 extended comfort입니다(87.6 대 70.9와 77.0). Transfuser는 이 열에서 비슷하지만(87.2) 총점은 한참 뒤집니다. 비교한 학습 기반 baseline은 셋뿐이고, 논문도 이 benchmark가 최근에 나왔다고 밝힙니다.
- **nuScenes에서는 속도가 훨씬 낮습니다.** ResNet-50으로 11.2 FPS이고 NavSim에서는 57 FPS였습니다. 논문이 RTX 3090 측정 조건을 명시한 것은 Table IV뿐입니다. 그래도 그 표 안에서는 PRIX가 가장 빠릅니다.
- **nuScenes의 DiffusionDrive 행은 저자들이 직접 다시 돌린 결과입니다.** 각주에는 자신들과 다른 연구자들이 발표된 숫자를 재현하지 못했다고 적혀 있고, GitHub issue 두 개를 인용하며, PRIX가 발표된 숫자보다도 낫다고 덧붙입니다.
- **nuScenes의 open-loop L2는 주행 품질을 잘 말해 주지 못합니다.** 사람의 trajectory 하나에 얼마나 가까운지를 재는 값인데, Figure 6의 (b)가 바로 사람과 다르면서도 더 나을 수 있는 계획을 논문 스스로 보여 준 예입니다.

![Figure 6의 (c)–(e). 같은 곡선 구간 장면을 맑은 날씨(왼쪽), 비(가운데), 눈(오른쪽)으로 보여 주고, 각각에 빨간 경로와 초록 경로가 그려져 있습니다. 맑은 날씨와 비에서는 두 경로가 가깝고, 눈에서는 조금 더 벌어집니다. (논문 그림)](fig8.jpg)

논문은 PRIX가 "악천후에서도" 상위 성능을 낸다고 하면서 이 그림을 가리킵니다. 다만 세 그림은 같은 차들이 있는 완전히 같은 장면이어서, 비와 눈은 합성한 영상 효과로 보입니다(우리의 관찰이고 논문에는 설명이 없습니다). 날씨별 수치는 없습니다.

## 한계

저자들이 밝힌 것은 다음과 같습니다.

- **카메라만 쓰면 센싱이 취약합니다.** 모델이 악천후, 가림, 센서 고장이나 decalibration에 약하다고 합니다.
- **센서 구성이 바뀌면 그대로 쓸 수 없습니다.** 구성마다 다시 학습해야 합니다. 4단계에서 바로 나오는 결과입니다. 카메라의 기하 관계가 weight 안에 들어 있기 때문입니다.
- 해결 방향으로는 backbone의 self-supervised 사전 학습과, control 기반 또는 규칙 기반 안전 계층의 추가를 제안합니다.

우리가 보기에는 다음이 더 있습니다.

- **"BEV 없음"이어도 BEV 형태의 label은 필요합니다.** 모델이 없앤 것은 기하학적 투영이지 위에서 본 지도 형태의 supervision이 아닙니다. Semantic map loss와 box loss가 없으면 점수가 70.4입니다. 그래서 학습하려면 실제로 쓰는 바로 그 카메라 구성에 대해, 장면마다 HD map과 3D box가 있어야 합니다.
- **Planning head의 대부분은 새로운 것이 아닙니다.** Anchor 기반 2-step diffusion은 DiffusionDrive의 것입니다. 기여는 encoder에 있습니다. "Step을 늘리면 나빠진다"는 곡선을 보면 diffusion 부분은 anchor를 다듬는 것 이상의 일을 거의 하지 않는 것으로 보입니다(우리의 해석입니다).
- **프레임을 하나만 씁니다.** 영상 한 장으로는 다른 차량의 속도를 관측할 수 없습니다. 모델이 받는 것은 ego 차량 자신의 속도와 가속도뿐입니다. 논문은 단일 프레임 입력을 장점으로 내세우고, 프레임을 하나 더 쓰면 무엇이 나아지는지는 시험하지 않습니다.
- **Closed-loop 주행이 없습니다.** NavSim-v1은 non-reactive 4초 시뮬레이션이고, nuScenes는 open-loop이며, 실차 시험은 없습니다. 57 FPS는 임베디드 컴퓨터가 아니라 데스크톱 RTX 3090에서 FP16으로 잰 값입니다.
- **방법 설명에 빈 곳이 있습니다.** 카메라 수, 입력 해상도, feature map 크기, anchor 수, loss 가중치, 그리고 노이즈를 지운 anchor들 중 최종 trajectory를 어떻게 고르는지가 모두 빠져 있습니다. CaRT는 feature를 concatenate하므로 channel 수가 바뀌고, channel 수가 서로 다른 stage들이 attention block 하나를 공유합니다. 이것을 어떻게 맞추는지도 설명이 없습니다.
- **작은 불일치가 있습니다.** III-C절은 network가 노이즈 ε을 예측하도록 학습한다고 하고, III-E절은 planning loss가 예측한 waypoint와 ground-truth waypoint 사이의 L1 거리라고 합니다. 논문은 둘을 연결해 설명하지 않습니다. IV-B절은 정성적 예시가 Figure 1에 있다고 하지만 실제로는 Figure 6에 있습니다.
- **날씨에 대한 주장은 정성적입니다.** 위에서 적은 대로입니다.

## 궁금할 만한 질문

**Q. 카메라 calibration도 깊이 정보도 없는데 network가 어떻게 미터 단위의 waypoint를 출력하나요?**
카메라 구성이 변하지 않기 때문입니다. 영상의 특정 영역은 항상 차를 기준으로 같은 방향을 보고, 학습한 index embedding이 각 token이 어느 view의 어느 위치에서 왔는지 network에 알려 줍니다. 영상 위치에서 도로 위치로 가는 대응은 supervision에서 배웁니다. Semantic map, box, trajectory가 모두 ego 좌표계로 주어지기 때문입니다. 말하자면 외운 기하 관계이고, 저자들이 센서 구성이 바뀌면 다시 학습해야 한다고 말하는 이유입니다.

**Q. 그러면 정말로 "BEV-free"인가요?**
**기하학적인** BEV는 없습니다. 깊이 예측도, lifting도 없고 intrinsic이나 extrinsic도 쓰지 않습니다. 하지만 ego 중심 지도처럼 동작하도록 supervision을 받는 2D "planner grid"는 만듭니다. "투영 없이 학습한 BEV"가 공정한 요약이고, 아낀 것은 투영 단계의 비용이지 지도 형태의 label이 필요하다는 사실이 아니라고 봅니다(우리의 해석입니다).

**Q. CaRT는 SE, CBAM, Transfuser의 transformer와 무엇이 다른가요?**
논문이 영감을 받았다고 밝힌 SE와 CBAM은 feature map을 pooling한 통계로 channel(그리고 거친 공간 위치)의 가중치를 다시 매깁니다. CaRT는 token 전체에 온전한 self-attention을 돌리므로 어느 위치든 다른 어느 위치의 정보를 가져올 수 있고, block 하나를 네 stage가 공유합니다. Transfuser도 backbone stage 사이에 transformer를 두지만, 거기서는 카메라 branch와 LiDAR branch가 정보를 주고받습니다. CaRT는 같은 배치를 카메라 branch 하나 안에서 씁니다(논문이 아니라 우리가 한 비교입니다).

**Q. Diffusion step을 늘리면 왜 결과가 나빠지나요?**
논문은 over-smoothing 때문이라고 합니다. 우리의 해석은 이렇습니다. 출발점이 이미 좋은 anchor라서 지울 노이즈가 거의 없고, step을 하나 더할 때마다 평균적인 trajectory 쪽으로 쏠릴 기회가 한 번 더 생깁니다. Diffusion을 일부러 짧게 끊은 DiffusionDrive의 설계와 맞아떨어집니다. 이 head가 온전한 생성 모델보다는 "anchor를 고르고 보정량을 회귀하는" 쪽에 가깝게 동작한다는 뜻이기도 합니다.

**Q. MLP head로도 85.1이 나오는데 왜 diffusion head를 유지하나요?**
마지막 2.7점을 위해서입니다. 그 대가는 8 FPS와 파라미터 4M입니다. 논문은 선택을 사용자에게 맡깁니다. 더 빠른 속도가 필요한 응용에서는 diffusion head를 훨씬 빠른 대안으로 바꿀 수 있다고 적었습니다. LSTM head(86.7, 63.4 FPS)가 중간 선택지입니다.

**Q. 차에서도 57 FPS가 나올까요?**
그렇다고 할 수 없습니다. 이 값은 RTX 3090 한 장, batch size 1, FP16, ResNet-34, NavSim 입력 기준입니다. nuScenes에서 ResNet-50을 쓰면 논문이 보고한 속도는 11.2 FPS입니다. 임베디드 하드웨어에서 잰 값은 없습니다.

**Q. 학습하려면 무엇이 필요한가요?**
논문은 A100 8장에 GPU당 batch size 64로 100 epoch 학습했습니다. 데이터에는 고정된 카메라 구성에 대해 사람의 trajectory, 교통 참여자의 3D box, 주행 가능 영역과 차로의 semantic map이 있어야 합니다. 코드는 "출판 시" 공개한다고 되어 있고, planning head는 DiffusionDrive 코드에 공개되어 있습니다.

## 실전 관점

**주차 스택에서의 위치.** PRIX는 sampling 기반 주차 planner와 설계 공간의 반대쪽 끝에 있습니다. Pixel이 들어가면 trajectory가 나오고, 명시적인 지도도 탐색도 없습니다. 그래도 가져올 교훈이 둘 있습니다. 첫째, anchor 기반 diffusion head는 learned sampling과 가까운 친척입니다. Anchor는 "좋은 trajectory가 보통 어디에 있는가"를 학습한 집합이고 network가 그 주변을 다듬습니다. IROS 2023의 committed trajectory planner와 LA3T\*가 학습한 sampling 분포를 두고 고전적인 planner로 다듬는 것과 같은 구도입니다. 차이는 누가 다듬느냐입니다. 여기서는 충돌 검사가 없는 network가 다듬고, 그쪽에서는 보장을 그대로 유지하는 sampling-based planner가 다듬습니다. 둘째, ablation에 따르면 학습 기반 planner의 수준은 feature 뒤에 있는 기하학적 supervision이 결정합니다(보조 과제에서 PDMS +17.4, head 선택에서 +2.7). 명시적인 기하 정보를 루프 안에 두어야 한다는 근거이고, 탐색 기반 주차 스택은 구조상 이미 그렇게 되어 있습니다.

**실제 차에서 문제가 될 부분.**

- **카메라 구성.** 기하 관계가 weight에 박혀 있습니다. AVM fisheye 카메라는 기하 구조가 전혀 다르고 왜곡이 심합니다. 그 구성에서 기록한 label로 다시 학습해야 합니다. 저자들이 약점으로 꼽은 decalibration이 생기면 성능이 조용히 나빠집니다. 모델 안에는 그것을 감지할 수단이 없습니다.
- **주차.** 출력은 4초 동안 0.5초 간격의 waypoint 8개입니다. 좁은 칸에서 여러 번 꺾는 기동을 표현하기에는 너무 성기고, 기어 변경도 continuous curvature도 없으며, NavSim에는 배울 주차 데이터가 없습니다.
- **Label.** 학습하려면 장면마다 3D box와 주행 가능 영역의 semantic map이 필요합니다. 실내 주차장이라면 직접 만들어야 합니다.
- **안전.** 출력에 대한 실행 가능성 보장도 충돌 보장도 없습니다. 저자들 스스로 control 기반 또는 규칙 기반 계층을 제안합니다.
- **학습에 드는 연산 자원.** A100 8장으로 100 epoch은 연구실에서 가볍게 해 볼 규모가 아닙니다.

**일주일 안에 해 볼 실험.** 카메라 network 없이 anchor 아이디어만 sampling 기반 주차 planner에서 시험합니다. 시뮬레이션한 주차 장면에서 TargetTree-RRT\*의 해 경로를 수천 개 모으고, K-means로 묶어 anchor 사전을 만든 뒤 두 가지를 측정합니다. 가장 가까운 anchor가 최종 해에 얼마나 가까운지, 그리고 가까운 anchor들을 초기 sample로 tree에 넣었을 때 planning 시간이 얼마나 줄어드는지입니다. 작은 사전으로도 대부분의 해를 덮을 수 있다면 "anchor + 보정" 방식의 sampler를 만들어 볼 가치가 있습니다.

**논문 아이디어.** Sampling-based 주차 planner 안에 넣는, 영상을 조건으로 하는 anchor 기반 sampler입니다. AVM 영상에 가벼운 CaRT 방식 encoder를 붙여 소수의 anchor 경로에 점수를 매기고 denoising 두 step으로 다듬습니다. 그다음 planner가 이를 검증하고, continuous-curvature 연결로 고치며, network의 confidence가 낮으면 uniform sampling으로 돌아갑니다. LA3T\*의 adaptive biasing ratio와 같은 발상입니다. SLAM 쪽에는 더 작은 주제가 하나 있습니다. 이런 calibration-free planner가 extrinsic drift와 AVM 왜곡에 얼마나 빨리 무너지는지 측정하는 것입니다. weighted GICP 기반 AVM SLAM(Sensors 2023)이 localization에서 다루었던 바로 그 종류의 오차입니다.

## 용어 정리

- **End-to-end driving**: 센서 데이터를 ego trajectory로 바로 대응시키도록 학습한 network 하나로 주행하는 방식.
- **BEV (bird's-eye view)**: 차 주변을 위에서 내려다본 feature grid. 보통 깊이와 calibration으로 카메라 feature를 투영해서 만듭니다.
- **CaRT (Context-aware Recalibration Transformer)**: PRIX의 모듈. ResNet stage마다 공유 self-attention을 적용하고 결과를 backbone에 다시 concatenate합니다.
- **Token memory / planner grid**: 펼친 global feature에 ego 상태 token을 더한 것 / 그 memory를 다시 접어 local feature와 합친 2D grid.
- **Anchor**: 학습 trajectory를 K-means로 묶어 얻은 대표 trajectory. Diffusion head의 출발점입니다.
- **Truncated (anchor 기반) diffusion**: 순수한 노이즈가 아니라 노이즈 섞인 anchor에서 시작하는 denoising. 그래서 step이 아주 적게 듭니다.
- **PDMS / EPDMS**: NavSim의 규칙 기반 주행 점수(v1 / v2). 충돌과 주행 가능 영역 항을 곱하고, 여기에 진행, time-to-collision, 승차감 항의 가중 평균을 곱합니다.
- **Auxiliary task (보조 과제)**: 실행 시에는 출력을 쓰지 않지만 feature를 다듬어 주는 추가 학습 loss. 여기서는 detection과 semantic map입니다.
