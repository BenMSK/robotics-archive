> **TL;DR** SAL은 visual SLAM을 시험하는 test bench입니다. 깨끗한 데이터셋에 안개, 비, 야간, 렌즈 오염, 렌즈 균열, motion blur, 영상 압축, frame drop을 입히고, 그 세기를 실제 단위(안개는 가시거리 m, 비는 mm/h)로 지정합니다. 그런 다음 SLAM 시스템 일곱 개 중 원하는 것을 돌리고, bisection (이분 탐색)으로 시스템이 실패하기 시작하는 세기를 찾습니다. 예를 들어 KITTI의 야간 안개에서 ORB-SLAM3는 가시거리가 24 m에서 21 m로 줄어드는 사이에 trajectory 오차가 0.30 m에서 28 m로 뛰는데, SAL은 이 경계를 8번의 실행으로 찾았습니다. 단순 sweep이었다면 37번이 필요했습니다.

| 한눈에 보기 | |
|---|---|
| **과제** | Visual SLAM 시스템이 어떤 악조건에서, 어느 세기부터 동작을 멈추는지 찾기 |
| **입력 → 출력** | 깨끗한 데이터셋 sequence + YAML 실험 파일 → 열화된 sequence 사본, SLAM 시스템별 trajectory 오차, 통과가 실패로 바뀌는 세기 구간 |
| **핵심 아이디어** | 악조건 하나하나를 물리량으로 세기를 정하는 plug-in module로 만들고, 그 물리량에 대해 bisection을 돌려 실패 경계를 찾습니다 |
| **실험 환경** | KITTI 07(200 frame), TUM fr1/xyz, EuRoC V1_01(500 frame), SLAM 시스템 7개, 3번 실행 평균 |
| **대표 결과** | ORB-SLAM3, KITTI, 야간 + 안개: 가시거리 24 m에서 오차 0.304 m, 21 m에서 28.255 m. 37번 대신 8번의 시도로 찾았습니다 |
| **코드** | 공개: github.com/sfu-rsl/SLAMAdversarialLab |

## 왜 이 논문인가

SLAM 논문은 대부분 깨끗한 benchmark에서 얼마나 정확한지를 묻습니다. 제품을 만드는 팀이 궁금한 것은 다릅니다. 어떤 조건에서 동작을 멈추는가입니다. 자동 주차라면 그 답이 사양서의 한 줄이 됩니다. 주차장은 어둡고, 헤드라이트 눈부심이 있고, 낮게 달린 카메라에는 오물이 묻고, 영상은 컴퓨터로 가는 도중에 압축되거나 누락될 수 있습니다.

모든 조합과 모든 세기마다 데이터셋을 새로 녹화할 수는 없습니다. SAL은 깨끗한 데이터에서 출발해 조건을 하나씩 조절하며 만들어 내고, 시스템마다 어디서 무너지는지를 알려 줍니다.

새로운 SLAM 기법을 제안하는 논문은 아닙니다. 도구에 관한 논문이고, robustness 시험을 어떻게 설계하는지, 그리고 요즘 시스템이 얼마나 갑작스럽게 실패하는지를 보여 주는 숫자 때문에 읽어 볼 만합니다. 이 글을 다 읽고 나면 SAL용 실험 파일을 직접 쓸 수 있고, 각 perturbation이 픽셀에 무슨 일을 하는지 설명할 수 있고, 경계 탐색이 알려 주는 것과 알려 주지 못하는 것을 구분할 수 있습니다.

## 먼저 알아둘 것

- **Visual SLAM이 영상에서 필요로 하는 것.** Visual SLAM은 연속한 frame에서 같은 점이나 픽셀을 찾아내고, 그것이 움직인 정도로 카메라의 움직임을 계산합니다. 그러려면 한 점이 두 frame에서 비슷하게 보여야 하고, 보이는 점이 충분히 많아야 합니다. 안개는 contrast를 없애고, 비와 오물은 영상 일부를 가리고, blur는 모서리를 뭉개고, frame이 빠지면 frame 사이의 움직임이 너무 커집니다.
- **ATE RMSE.** Absolute trajectory error입니다. 추정한 trajectory를 ground truth에 정렬한 뒤 둘 사이 거리의 root-mean-square를 구합니다. 실행 한 번에 숫자 하나가 나오고 단위는 m입니다. 시스템이 tracking을 잃어 쓸 만한 trajectory를 내지 못하면 논문은 그 실행을 실패(×)로 표시합니다.
- **Depth map.** 픽셀마다 장면까지의 거리를 담은 영상입니다. 안개, 비, motion blur는 모두 거리에 따라 달라지므로, 현실적인 효과를 내려면 frame마다 depth가 있어야 합니다.
- **Bisection.** 통과가 실패로 바뀌는 지점을 찾으려면 구간의 가운데를 시험하고, 바뀌는 지점이 들어 있는 쪽 절반만 남깁니다. 시험할 때마다 구간이 절반이 되므로 시험 횟수는 범위의 로그에 비례합니다.
- **Corruption level과 물리 단위.** 많은 robustness benchmark는 세기를 "5단계 중 3단계"처럼 표시합니다. 이런 값은 일기 예보와 대조할 수 없습니다. "가시거리 50 m"나 "시간당 50 mm의 비"는 대조할 수 있습니다.
- **Feature track.** 고전적인 front end는 모서리(ORB)나 학습된 keypoint(SuperPoint)를 검출하고 frame 사이에서 매칭합니다. 한 점을 여러 frame에 걸쳐 따라간 것이 track입니다. Track이 짧다는 것은 시스템이 점을 계속 놓친다는 뜻입니다.

## 문제

Robustness를 시험하는 흔한 방법은 두 가지이고, 기존 framework도 몇 가지 있습니다. 모두 빈틈이 있습니다.

| 접근 | 동작 방식 | 한계 |
|---|---|---|
| 악조건 데이터셋 녹화 (Oxford RobotCar, 4Seasons, SubT-MRS) | 실제 비, 야간, 눈, 지하 환경에서 녹화합니다 | 그날의 조건을 한 가지 세기로만 얻고, 다른 효과가 섞여 있는 경우가 많습니다. 세기를 바꿔 가며 볼 수도, 원인 하나만 떼어 볼 수도 없습니다 |
| 일회용 perturbation 코드 | 데이터셋 하나와 SLAM 시스템 하나에 맞춘 스크립트 | 그 데이터셋의 파일 구조와 그 시스템의 출력 형식에 묶여 있어서, 다시 쓰려면 새로 짜야 합니다 |
| 실행 framework (SLAMBench, VSLAM-LAB) | SLAM을 실행하고 채점하는 표준 방식을 제공합니다 | 통제된 악조건 시험을 목표로 만든 것이 아닙니다 |
| SLAMFuse | 데이터셋에 perturbation을 주고 실패를 진단합니다 | 밝기, contrast, blur 같은 기본적인 영상 조작만 다루고, 새 효과를 넣으려면 핵심 코드를 고쳐야 합니다 |
| Robust-Ego3D | 3D 장면을 렌더링해 perturbation이 들어간 benchmark를 만듭니다 | 렌더링한 Replica 장면의 실내 RGB-D에 한정됩니다 |

게다가 이 중 어느 것도 시스템이 **어디서** 무너지는지는 알려 주지 않습니다. "옅은 안개에서는 괜찮고 짙은 안개에서는 길을 잃는다"는 결과만으로는 그 사이 구간에 대해 아무것도 알 수 없습니다.

저자들은 이를 세 가지 요구 사항으로 정리합니다.

1. **운용 관점에서 해석할 수 있을 것.** 세기를 "corruption severity 3/5"나 "noise scale 50%"가 아니라 실제 단위로 표현합니다.
2. **Module 단위로 확장할 수 있을 것.** 데이터셋, perturbation, SLAM 시스템을 서로 독립적으로 끼워 넣을 수 있어서, 하나를 추가해도 나머지를 고치지 않습니다.
3. **실패 경계를 찾아 줄 것.** 사용자가 실패 기준(예: ATE 1.5 m 초과)을 정하면, 그 기준을 처음 어기는 세기를 도구가 찾아냅니다.

## 핵심 아이디어

악조건 하나하나를 **perturbation module**로 다룹니다. 깨끗한 sequence를 열화된 사본으로 바꾸는 함수이고, 물리 단위의 parameter로 조절합니다. 데이터셋, perturbation, SLAM 시스템을 세 가지 표준 인터페이스 뒤에 두어서, 어떤 조합이든 연결용 코드를 따로 짜지 않고 실행할 수 있게 합니다. 그리고 세기 parameter에 대해 bisection으로 탐색합니다.

![Figure 2의 왼쪽 세 열. KITTI의 한 장면에 여섯 가지 설정을 적용한 모습입니다. 위: 원본, 짙은 안개, 극심한 비. 아래: 극심한 motion blur, 심하게 금 간 렌즈, 심한 오염에 비를 더한 것. 안개와 비는 depth를 쓰기 때문에 거리에 따라 농도가 달라집니다. (논문 그림)](fig1.jpg)

Figure 2는 module이 만들어 내는 결과입니다. 안개 그림에서는 가까운 도로가 아직 보이고 먼 곳은 전부 하얗습니다. Depth로 효과를 계산하기 때문입니다. Motion blur 그림에서는 영상 가운데가 비교적 선명하고 가장자리로 갈수록 바깥쪽으로 번집니다.

**비유.** 자동차 회사는 엔진이 영하 20 °C에서 시동이 걸리는지 알아보려고 추운 겨울을 기다리지 않습니다. 차를 환경 챔버에 넣고, 시동이 더 이상 걸리지 않을 때까지 온도를 조절합니다. SAL은 visual SLAM을 위한 환경 챔버입니다. Bisection 탐색은 시동이 걸리는 마지막 온도를 가장 적은 시도로 찾아내는 기술자에 해당합니다.

| | 흔한 방식 | SAL |
|---|---|---|
| 세기 | "5단계 중 3단계" 또는 녹화된 그대로 | 가시거리 m, mm/h, km/h, Mbps, frame의 % |
| 조합 | 우연히 함께 일어난 것 | 원하는 module을 순서대로 연결 |
| 새 데이터셋이나 SLAM | 스크립트를 다시 작성 | Adapter 하나 또는 wrapper 하나를 작성 |
| 얻는 결과 | 고정된 몇 단계에서의 오차 | 시스템이 통과에서 실패로 바뀌는 구간 |

## 작동 방식

```flow
1. 실험 기술 | YAML 파일에 데이터셋, sequence, perturbation과 그 parameter를 적습니다.
2. 데이터 불러오기 | Dataset adapter가 영상의 위치, frame 순서, depth의 위치를 SAL에 알려 줍니다.
3. Depth 준비 | 데이터셋의 depth를 쓰고, 없으면 stereo depth, 그것도 없으면 monocular depth를 씁니다. Sequence 단위로 캐시합니다.
4. Perturbation 사본 생성 | 각 module이 모든 frame을 변환합니다. Composite module은 여러 효과를 순서대로 적용합니다.
5. SLAM 실행과 평가 | Wrapper가 깨끗한 데이터와 perturbation 데이터에서 시스템을 실행하고, evo로 ATE와 RPE를 계산합니다.
6. Feature tracking 진단 | PySLAM이 같은 데이터에서 ORB나 SuperPoint feature를 추적하고 track 길이를 보고합니다.
7. 경계 탐색 | Parameter 하나에 대해, 통과/실패 구간이 허용 폭보다 좁아질 때까지 bisection을 수행합니다.
```

![Figure 1. 네 개의 pipeline. 실험 설정과 dataset adapter가 perturbation pipeline(파랑)으로 들어갑니다. 그 출력은 SLAM과 trajectory pipeline(초록), 그리고 odometry와 feature tracking pipeline(주황)으로 갑니다. Robustness boundary pipeline(보라)은 앞의 둘을 반복해서 호출합니다. (논문 그림)](fig2.jpg)

Figure 1이 이 절의 지도입니다. 사용자는 색이 다른 네 pipeline을 따로따로 실행합니다. 아래의 1–4단계가 파란 상자, 5단계가 초록 상자, 6단계가 주황 상자, 7단계가 보라 상자에 해당합니다.

### 1단계: 실험 기술

실험 하나는 YAML 파일 하나입니다. 논문의 예시(Listing 2)를 조금 줄이면 다음과 같습니다.

```
experiment:
  name: kitti_fog_rain_soiling
dataset:
  type: kitti
  sequence: "07"
  max_frames: 200
  load_stereo: true          # perturb left and right images
perturbations:
  - name: fog_example        # outputs one foggy sequence
    type: fog
    parameters:
      visibility_m: 100.0
  - name: soiling_rain       # outputs one sequence with both effects
    type: composite
    parameters:
      modules:
        - type: lens_soiling
          parameters: { num_particles: 80 }
        - type: rain
          parameters: { intensity: 100 }
```

`perturbations` 아래의 항목 하나가 열화된 sequence 사본 하나를 만듭니다. `composite` 항목은 여러 module을 나열하고, 나열한 순서대로 각 frame에 적용합니다. 이 파일에는 SLAM 시스템에 관한 내용이 없습니다. Perturbation 데이터는 한 번만 생성하고, 그 뒤에 SLAM 시스템과 feature extractor를 몇 개든 똑같은 입력에서 돌립니다.

### 2단계: Adapter로 데이터 불러오기

**Dataset adapter**는 framework의 나머지 부분에 세 가지를 알려 줍니다. Sequence의 영상이 어디 있는지, frame이 시간순으로 어떻게 정렬되는지, 데이터셋에 depth map이 있다면 어디 있는지입니다.

- KITTI adapter는 stereo 쌍으로 `image_2/`와 `image_3/` 폴더를 가리키고, 파일 이름의 번호순으로 frame을 정렬합니다.
- TUM adapter는 `rgb/`를 가리키고, timestamp순으로 frame을 정렬하며, 데이터셋에 들어 있는 RGB-D depth map을 그대로 제공합니다.

Frame 순서가 중요한 이유는 여러 효과가 시간에 따라 일관되어야 하기 때문입니다. 오물 반점은 모든 frame에서 같은 자리에 있어야 하고, frame drop은 정확히 해당 frame을 지워야 합니다. Adapter가 이런 세부 사항을 감추므로 perturbation module은 자기가 어떤 데이터셋을 다루는지 알 필요가 없습니다. 새 데이터셋을 지원하려면 adapter 하나만 작성하면 됩니다.

### 3단계: Depth 준비

안개, 비, motion blur에는 픽셀마다 거리가 필요합니다. SAL은 쓸 수 있는 것 중 가장 좋은 출처에서 depth를 가져오고, 우선순위는 다음과 같습니다.

| 상황 | Depth의 출처 |
|---|---|
| 데이터셋에 depth가 있음 (TUM 같은 RGB-D) | 그대로 사용합니다 |
| Depth는 없지만 calibration된 stereo 쌍이 있음 | FoundationStereo로 disparity를 계산하고 calibration으로 metric depth로 변환합니다 |
| 카메라가 하나뿐임 | Depth Anything V2로 영상 한 장에서 depth를 추정합니다 |

Depth는 sequence마다 한 번만 계산해 캐시하고 모든 module이 다시 씁니다. 캐시가 없다면 안개 단계 하나, 비 단계 하나를 만들 때마다 sequence 전체에 depth network를 다시 돌려야 합니다.

### 4단계: Perturbation 사본 생성

모든 **perturbation module**은 메서드 세 개를 구현합니다. `setup()`은 데이터셋 경로와 전체 frame 수를 받아 자원을 준비합니다. Sequence 전체의 depth map을 미리 만드는 일이 한 예입니다. `apply()`는 frame 하나의 영상, depth map, frame 번호, 카메라 stream(왼쪽 또는 오른쪽)을 받아 perturbation을 입힌 영상을 돌려줍니다. `cleanup()`은 module이 할당한 자원을 해제합니다.

저자들은 기본 제공 module 여덟 개를 모두 기존 기법으로 구현했습니다. 새 효과를 발명하는 것이 아니라 인터페이스를 보여 주는 것이 목적이라고 밝힙니다. Module은 세 묶음으로 나뉩니다.

**날씨와 조명**

**안개**는 Koschmieder scattering model을 씁니다. 수식 두 개로 정의됩니다.

```
β = 3.912 / V
I_fog(x) = J(x) · t(x) + A · (1 − t(x)),     t(x) = exp(−β · d(x))
```

V는 기상학적 가시거리(m)이고, 사용자가 정하는 유일한 parameter입니다. β는 소광 계수(1/m)로, 안개 1 m를 지날 때마다 빛이 얼마나 빨리 사라지는지를 나타냅니다. 픽셀 x에 대해 J(x)는 깨끗한 색, d(x)는 depth(m), A는 "atmospheric light"(안개 자체의 색), t(x)는 **transmission**, 곧 원래 빛 가운데 카메라까지 도달하는 비율입니다. 두 번째 수식은 두 색을 섞는 식입니다. 픽셀은 자기 색을 t만큼 유지하고 나머지는 안개 색으로 채웁니다.

V = 50 m로 숫자를 넣어 보면 β = 3.912 / 50 = 0.078 /m입니다.

- d = 10 m에 있는 물체: t = exp(−0.78) = 0.46. 자기 색을 46% 유지합니다.
- d = 50 m에 있는 물체: t = exp(−3.91) = 0.02. 2%만 남으므로 안개에 묻힙니다.

상수 3.912는 ln(50)이고, 그래서 d = V에서 t가 정확히 2%가 됩니다. 여기서 "가시거리 V m"가 뜻하는 바가 이것입니다(논문은 이 설명 없이 상수만 적었습니다). Module은 procedural noise로 β를 영상 위치마다 다르게 주어 얼룩덜룩한 안개를 만들 수도 있습니다. A의 값은 논문에 없습니다.

**비**는 강우량(mm/h)으로 세기를 정합니다. 물리 기반 particle renderer가 두 층을 만듭니다. 먼 빗방울은 픽셀 하나보다 작으므로 안개처럼 뿌연 감쇠로 그립니다. 가까운 빗방울은 빗줄기로 그립니다. Particle simulator가 카메라 calibration을 써서 빗줄기 위치를 정하고, 빗줄기 하나하나는 Garg와 Nayar의 rain-streak database에 있는 template으로 그리며, 밝기는 입력 영상에서 추정한 environment map으로 조절하고, depth of field에 맞춰 흐리게 합니다.

**Day-to-night**는 한 번의 step으로 영상을 변환하는 network인 CycleGAN-Turbo를 frame마다 따로 적용합니다. 세기 parameter는 없습니다. Frame을 독립적으로 변환하기 때문에 frame 사이에 깜빡임이 조금 생길 수 있지만 공간 배치는 대체로 유지된다고 저자들은 적었습니다.

**카메라**

**렌즈 오염**은 렌즈에 묻은 진흙, 먼지, 물방울에 해당하는 어두운 반점을 지정한 개수만큼 그립니다. 반점마다 반지름(픽셀), 불투명도, 색이 있고, 중심이 어둡고 가장자리가 부드러운 Gaussian 형태입니다. 반점이 겹치는 곳에서는 불투명도가 높은 쪽을 택해서, 비현실적으로 새까만 덩어리가 생기지 않게 합니다. 실제 오물처럼 무늬는 모든 frame에서 같습니다.

**렌즈 균열**은 무작위로 뽑은 점들로 만든 그래프 위에서 파괴를 시뮬레이션합니다. 충격 지점과 충격력(N)이 초기 응력을 정하고, 응력은 일정 반경 안의 점으로 퍼집니다. 응력이 파괴 임계값(N)을 넘는 edge가 균열이 되고, 응력을 받은 점들을 minimum spanning tree로 이어 2차 균열선을 추가합니다. 따라서 충격력이 클수록, 임계값이 낮을수록 균열이 많아집니다. 균열 무늬는 sequence마다 한 번만 만들고, 초점이 맞지 않는 균열 가장자리를 흉내 내려고 균열 주변만 흐리게 합니다.

**Motion blur**는 카메라가 똑바로 전진하는 상황을 모델링합니다. 핵심 수식은 셔터가 열려 있는 동안 카메라가 이동하는 거리입니다.

```
ΔZ = (s / 3.6) · (e / 1000)        [m]
```

s는 속도(km/h)이고 3.6으로 나누면 m/s가 됩니다. e는 노출 시간(ms)입니다. Module은 각 픽셀을 depth로 3D에 back-project하고, 카메라를 ΔZ만큼 앞으로 옮긴 뒤 다시 투영해서, 원래 위치와 새 위치를 잇는 선을 따라 픽셀을 흐리게 합니다. 그래서 blur는 focus of expansion(영상 중심 근처에 있고, 모든 것이 거기서 퍼져 나오는 것처럼 보이는 점)에서 멀수록, 그리고 가까운 물체일수록 커집니다.

Moderate 단계인 50 km/h, 50 ms로 계산해 보면 ΔZ = 13.9 m/s × 0.05 s = 0.69 m입니다. Pinhole 카메라에서 depth가 Z이고 중심에서 r 픽셀 떨어진 점은 r · Z / (Z − ΔZ) 픽셀 위치로 옮겨 갑니다(논문이 설명한 모델로 우리가 계산한 것입니다).

- 중심에서 200 px, Z = 10 m인 점은 215 px로 옮겨 갑니다. 15 px 길이로 번집니다.
- 같은 픽셀 위치라도 Z = 40 m이면 203.5 px로 옮겨 갑니다. 3.5 px만 번집니다.

Module은 순수한 전진 운동, 정적인 장면, global shutter 카메라를 가정합니다. 회전과 움직이는 물체는 모델링하지 않습니다.

**영상 전송**

**Bandwidth 압축**은 FFmpeg로 sequence를 고정 bitrate의 H.264 영상으로 다시 인코딩합니다. 숫자 세 개로 정의합니다. 목표 bitrate, 최대 bitrate, 그리고 목표 주변에서 단기 변동을 얼마나 허용할지를 정하는 VBV buffer 크기입니다. 장면이 예산보다 많은 bit를 요구하면 encoder가 더 강하게 압축하고, 그 결과 블록과 시간 방향의 번짐이 생깁니다(Figure 2의 (e)).

**Frame drop**은 정해 둔 확률로 무작위로, 또는 N번째 frame마다 frame을 제거합니다. 데이터셋 metadata에서 해당 행도 함께 지웁니다(EuRoC라면 카메라 `data.csv`의 timestamp 행). 그래서 SLAM 시스템은 실제로 시간이 비어 있는 입력을 받습니다.

![Figure 2의 오른쪽 두 열. 위: day-to-night 변환, 극심한 bandwidth 압축(블록 모양으로 뭉개진 부분을 보세요). 아래: 야간에 중간 세기의 안개를 더한 것, 심한 비에 motion blur를 더한 것. (논문 그림)](fig3.jpg)

**Composite가 중요한 이유.** 실제 조건은 함께 옵니다. 비와 오물, 밤과 안개가 그렇습니다. Composite module은 구성 요소를 같은 frame에 순서대로 적용합니다. 위 그림의 아랫줄이 그 두 가지 예입니다. 사용자는 같은 sequence에서 효과 하나만 줄 때와 조합할 때를 비교할 수 있습니다.

**논문에서 쓴 세기 단계** (Table I). L, M, H, S는 light, moderate, heavy, severe입니다.

| 단일 perturbation (parameter) | L / M / H / S | 데이터셋 |
|---|---|---|
| 비 (mm/h) | 3 / 10 / 50 / 200 | KITTI |
| 오염 (입자 수) | 15 / 40 / 80 / 150 | KITTI, TUM |
| 렌즈 균열 (충격력 N / 임계값 N) | 300/400, 400/350, 500/300, 600/250 | TUM |
| Bandwidth (목표 = 최대 Mbps, buffer는 그 두 배) | 5 / 3 / 1 / 0.3 | EuRoC |
| Frame drop (무작위, %) | 10 / 20 / 30 / 50 | EuRoC |

| Composite perturbation | L / M / H / S | 데이터셋 |
|---|---|---|
| 비 + 오염 | 비와 오염을 위와 같은 단계로 함께 적용 | KITTI |
| 야간 + 안개 (가시거리 m) | 200 / 50 / 20 / 10 | KITTI |
| 비 + motion blur (속도 km/h, 노출 ms. 비는 위와 같음) | 30에 33, 50에 50, 80에 66, 120에 100 | KITTI |
| 오염 + 균열 | 오염과 균열을 위와 같은 단계로 함께 적용 | TUM |

Blur 수식에 넣으면 네 단계의 blur는 노출 한 번 동안 0.28 m, 0.69 m, 1.47 m, 3.33 m 전진하는 것에 해당합니다(우리 계산).

### 5단계: SLAM 실행과 평가

**SLAM wrapper**는 시스템 하나에 대해 네 가지 일을 합니다. 데이터를 시스템이 요구하는 폴더 구조로 배치하고, 그 데이터셋과 sequence에 맞는 설정 파일을 고르고, 시스템을 실행하고, 추정된 trajectory를 TUM 텍스트 형식으로 변환합니다. 논문은 ORB-SLAM3를 예로 듭니다. Wrapper는 KITTI sequence "04"를 설정 파일 `KITTI04-12.yaml`에 대응시키고, symlink로 영상 폴더를 ORB-SLAM3가 기대하는 이름으로 보이게 한 뒤(`image_2`가 `image_0`이 됩니다) 실행합니다. ORB-SLAM3는 원래 TUM 형식으로 출력합니다. S3PO-GS는 pose를 JSON으로 출력하므로 wrapper가 변환합니다. 시스템마다 자체 실행 환경에서 돌기 때문에, 서로 충돌하는 일곱 가지 의존성이 섞이지 않습니다.

연결된 시스템은 일곱 개입니다. 고전적인 feature 기반 시스템인 ORB-SLAM3, 그리고 학습 기반 또는 neural 시스템인 S3PO-GS, GigaSLAM, MASt3R-SLAM, DROID-SLAM, VGGT-SLAM, Photo-SLAM입니다.

이 pipeline은 각 시스템을 깨끗한 sequence와 모든 perturbation 사본에서 실행한 뒤 evo 패키지로 ATE와 RPE를 계산합니다. RPE(relative pose error)는 짧은 구간의 움직임이 얼마나 틀렸는지를 재는 값으로, drift를 나타냅니다. 실행을 N번 반복해 집계할 수도 있습니다. 논문의 표는 ATE RMSE만 보고합니다. 표준 정의는 다음과 같습니다(논문은 evo에 맡기고 수식을 적지 않았습니다).

```
ATE RMSE = sqrt( (1/N) · Σ_i ‖ p_est,i − p_gt,i ‖² )      두 trajectory를 정렬한 뒤
```

p_est,i와 p_gt,i는 frame i에서 추정한 카메라 위치와 실제 위치이고, N은 frame 수입니다. 제곱을 하기 때문에 큰 오차 몇 개가 값을 좌우합니다. 150 frame 동안 정확하고 50 frame 동안 60 m 벗어난 trajectory의 ATE RMSE는 30 m입니다. 절대 scale이 없는 monocular trajectory를 어떻게 정렬했는지는 논문에 없습니다.

### 6단계: Feature tracking 진단

PySLAM을 바탕으로 만든 별도 pipeline이 같은 clean sequence와 perturbation sequence에서 feature tracking만 수행합니다. Extractor는 ORB나 SuperPoint 중에서 고릅니다. 설정마다 **평균 track 길이**(feature 하나가 계속 매칭되는 frame 수의 평균), frame당 검출 수와 매칭 수의 통계, 그리고 survival curve(t frame 이상 유지된 track의 비율)를 보고합니다. 실패의 속을 들여다보는 수단입니다. ATE는 시스템이 무너졌다는 사실만 알려 주고, track 통계는 그 이유를 짐작하게 해 줍니다.

### 7단계: 경계 탐색

사용자는 같은 YAML 파일에 블록 하나를 추가합니다(논문의 Listing 4).

```
robustness_boundary:
  target_perturbation: fog_example
  parameter: visibility_m
  lower_bound: 10        # meters
  upper_bound: 200       # meters
  tolerance: 5           # stop when the interval is at most 5 m wide
  max_iters: 10
  ate_rmse_fail: 1.5     # meters
```

시도 한 번의 규칙은 간단합니다. 시험할 값으로 perturbation sequence를 생성하고, SLAM을 돌리고, ATE RMSE가 `ate_rmse_fail`을 넘으면 **실패**, 아니면 **통과**로 표시합니다. 다른 parameter는 모두 고정합니다. 탐색은 다음 순서로 진행합니다.

1. 범위의 양 끝을 평가합니다.
2. 현재의 실패 값과 통과 값의 중간값을 시험합니다.
3. 양 끝 가운데 중간값과 판정이 같은 쪽을 중간값으로 바꿉니다.
4. 두 값의 간격이 `tolerance` 이하가 되거나 `max_iters`에 도달하면 멈춥니다.

논문은 설명용 예시를 하나 듭니다(측정값이 아니라 논문이 지어낸 예시 숫자입니다). 범위 10–20 m, 허용 폭 2 m, ATE 1.5 m 초과면 실패입니다.

| 시도 | 가시거리 | ATE | 판정 | 시도 후의 실패 / 통과 쌍 |
|---|---|---|---|---|
| 1 | 10 m | 2.3 m | 실패 | |
| 2 | 20 m | 0.8 m | 통과 | 10 / 20 |
| 3 | 15 m | 1.1 m | 통과 | 10 / 15 |
| 4 | 12 m | 1.4 m | 통과 | 10 / 12 |

4번째 시도 뒤에 두 값의 간격이 2 m이므로 탐색을 멈추고 경계 구간을 [10 m, 12 m]로 보고합니다. 10과 15의 중간값은 12.5인데 예시는 12를 시험한다는 점을 눈여겨보세요. 값을 정수로 맞춥니다.

시도는 몇 번이나 필요할까요? 양 끝에 두 번, 그 뒤로는 절반으로 줄일 때마다 한 번입니다. 범위 R을 `tolerance` 폭까지 줄이려면 log2(R / tolerance)를 올림한 횟수만큼 절반으로 줄여야 합니다. 10–200 m를 5 m까지 줄이면 2 + 6 = 8번입니다. 한 칸씩 훑는 sweep은 R에 비례해서 늘어납니다. (이 식은 우리가 계산한 것이고, 논문은 "범위에 선형인 횟수가 로그로 줄어든다"고만 적었습니다.)

**새 module을 탐색 대상으로 만들기.** Module은 탐색이 바꿔도 되는 parameter를 `SEARCHABLE_PARAMS`에 적어 둡니다. 항목마다 `canonicalize` 함수를 둘 수 있는데, 탐색이 다루는 숫자를 module이 원하는 형식으로 바꿔 줍니다. 논문의 예시는 bandwidth module입니다. 탐색은 정수 5를 쓰고 module은 문자열 "5M"을 받습니다.

```
SEARCHABLE_PARAMS = {
    "target_bitrate": BoundaryParamSpec(
        domain="integer",
        canonicalize=lambda v: f"{int(v)}M")
}
```

이렇게 선언해 두면 module 안에 탐색 코드를 넣지 않아도 boundary pipeline이 그 parameter를 탐색할 수 있습니다.

## 예시로 따라가기

**1부. Frame 하나가 안개 module을 지나가는 과정.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 캠퍼스 도로이고 가시거리를 50 m로 설정했습니다. 흰 차선의 밝기는 220, 그 옆 아스팔트는 80이라서 차이가 140입니다. Feature detector는 이런 밝기 차이로 점을 찾습니다. 안개 수식에 따르면 같은 depth에 있는 이웃한 두 픽셀의 밝기 차이는 안개 색 A가 무엇이든 정확히 t배로 줄어듭니다. 두 픽셀을 빼면 A 항이 사라지기 때문입니다.

| 위치 | Depth d | t = exp(−0.078·d) | 남는 밝기 차이 |
|---|---|---|---|
| 바로 앞의 차선 | 5 m | 0.68 | 95 |
| 조금 더 앞의 차선 | 10 m | 0.46 | 64 |
| 주차된 차 | 25 m | 0.14 | 20 |
| 길 끝의 건물 | 50 m | 0.02 | 3 |

가시거리 50 m에서는 가까운 차선이 여전히 뚜렷한 모서리를 주고, 주차된 차는 경계선에 있고, 건물은 전혀 도움이 되지 않습니다. 시스템은 대략 10–20 m 안의 feature로 버텨야 합니다.

**2부. 논문의 실제 탐색: ORB-SLAM3, KITTI, 야간 + 안개.** 설정은 가시거리 범위 10–200 m, 허용 폭 5 m, 최대 10 iteration이고, ATE RMSE가 1.5 m를 넘으면 실패입니다. 논문은 탐색에 8번의 시도가 들었고 21 m(실패)와 24 m(통과) 쌍에서 끝났다고 보고합니다. 여덟 번의 값이 무엇이었는지는 적지 않았습니다. 논문의 설명용 예시처럼 중간값을 정수로 잡는 bisection을 돌리면 정확히 여덟 번이 나오고 보고된 쌍에서 끝납니다. 그래서 아래 순서는 우리가 재구성한 것입니다.

| 시도 | 시험한 가시거리 | 판정 | 시도 후의 실패 / 통과 쌍 |
|---|---|---|---|
| 1 | 10 m | 실패 (Table II에서 10 m는 tracking 실패) | |
| 2 | 200 m | 통과 (Table II에서 0.193 m) | 10 / 200 |
| 3 | 105 m | 통과 (추정) | 10 / 105 |
| 4 | 57 m | 통과 (추정) | 10 / 57 |
| 5 | 33 m | 통과 (추정) | 10 / 33 |
| 6 | 21 m | 실패, 28.255 m (논문 보고) | 21 / 33 |
| 7 | 27 m | 통과 (추정) | 21 / 27 |
| 8 | 24 m | 통과, 0.304 m (논문 보고) | 21 / 24 |

이제 두 값의 간격이 3 m로 허용 폭 5 m 안에 들어오므로 탐색이 멈춥니다. Table II의 고정 단계와 합쳐서 가시거리 순으로 늘어놓으면 다음과 같습니다.

| 가시거리 | ATE RMSE | 판정 | 출처 |
|---|---|---|---|
| 깨끗한 주간 | 0.133 m | 통과 | Table II |
| 200 m (light) | 0.193 m | 통과 | Table II |
| 50 m (moderate) | 0.208 m | 통과 | Table II |
| 24 m | 0.304 m | 통과 | 경계 탐색 |
| 21 m | 28.255 m | 실패 | 경계 탐색 |
| 20 m (heavy) | 30.26 m | 실패 | Table II |
| 10 m (severe) | Tracking 실패 | 실패 | Table II |

고정된 네 단계만으로는 시스템이 50 m와 20 m 사이 어딘가에서 무너진다는 것밖에 알 수 없습니다. 탐색은 이 구간을 21–24 m로 좁힙니다.

이 표가 시스템에 대해 말해 주는 것을 봅시다. 맑은 주간부터 야간 안개 가시거리 24 m까지는 오차가 0.13 m에서 0.30 m로 두 배 남짓 커질 뿐입니다. 가시거리가 거기서 3 m 더 줄면 오차는 93배가 됩니다. 서서히 나빠지면서 미리 경고해 주는 구간이 없습니다. 안개 수식으로 보면 10 m 앞 물체에서 살아남는 빛은 V = 24 m일 때 20%, V = 21 m일 때 16%입니다(우리 계산). 영상의 작은 변화가 시스템을 tracking 상태에서 실패 상태로 넘깁니다.

**3부. 두 번째 탐색: Photo-SLAM, EuRoC, frame drop.** 범위는 10–50%, 허용 폭은 3%p입니다. 같은 방식으로 재구성하면 10%(통과), 50%(실패), 30%(통과), 40%(통과), 45%(통과, 0.219 m로 논문 보고), 47%(tracking 실패, 논문 보고)입니다. 논문이 밝힌 대로 여섯 번입니다.

## 결과

**실험 구성.** 짧은 sequence 세 개를 씁니다. KITTI 07(200 frame, 실외), TUM fr1/xyz(전체 frame, 실내), EuRoC V1_01(500 frame, 실내)입니다. SLAM 시스템 일곱 개를 monocular, stereo, RGB-D 중 하나로 돌립니다. 모든 숫자는 3번 실행한 평균이고, Intel Core i7-12700K, NVIDIA RTX 3090, RAM 64 GB를 갖춘 워크스테이션에서 얻었습니다. Metric은 ATE RMSE(m)입니다. Δ%는 clean에서 severe까지의 변화율이고, severe에서 실패한 경우에는 heavy까지의 변화율입니다. ×는 tracking 실패입니다.

**KITTI 07 (실외).** ORB-SLAM3는 stereo, S3PO-GS와 GigaSLAM은 monocular로 돌립니다. Clean ATE는 ORB-SLAM3 0.1326, S3PO-GS 1.0965, GigaSLAM 0.2749입니다.

| 시스템, perturbation | L / M / H / S에서의 ATE | Δ% |
|---|---|---|
| ORB-SLAM3, 비 | 0.1376 / 0.1514 / 0.1687 / 0.1738 | +31 |
| ORB-SLAM3, 오염 | 0.1432 / 0.1419 / 0.1422 / 0.1339 | +1 |
| ORB-SLAM3, 비 + 오염 | 0.1562 / 0.1526 / 0.1473 / 0.1923 | +45 |
| ORB-SLAM3, 야간 + 안개 | 0.1933 / 0.2081 / 30.26 / × | +22k |
| ORB-SLAM3, 비 + blur | 0.1586 / 0.1763 / 0.2326 / 0.3623 | +173 |
| S3PO-GS, 비 | 0.9923 / 1.1151 / 1.1805 / 1.3516 | +23 |
| S3PO-GS, 오염 | 0.9978 / 0.9329 / 1.3266 / 1.4623 | +33 |
| S3PO-GS, 비 + 오염 | 1.0204 / 1.0883 / 1.5027 / 3.7615 | +243 |
| S3PO-GS, 야간 + 안개 | 8.9032 / 9.1806 / 11.638 / 8.5446 | +679 |
| S3PO-GS, 비 + blur | 1.0442 / 1.2916 / 1.6603 / 3.5059 | +220 |
| GigaSLAM, 비 | 0.2361 / 0.2589 / 0.3268 / 0.7949 | +189 |
| GigaSLAM, 오염 | 0.2572 / 0.2799 / 0.2674 / 0.2803 | +2 |
| GigaSLAM, 비 + 오염 | 0.3085 / 0.2713 / 0.3285 / 1.0529 | +283 |
| GigaSLAM, 야간 + 안개 | 1.0334 / 1.4437 / 3.1060 / 3.1501 | +1046 |
| GigaSLAM, 비 + blur | 0.3486 / 0.3204 / 0.4258 / 8.1855 | +2878 |

![Figure 3의 왼쪽 세 열. 위에서 내려다본 KITTI 추정 trajectory로, 열은 비, 오염, 비 + 오염입니다. 행은 위에서부터 ORB-SLAM3, S3PO-GS, GigaSLAM입니다. 색은 초록이 clean baseline, 파랑이 light, 노랑이 moderate, 주황이 heavy, 빨강이 severe입니다. 거의 모든 그림에서 L자 모양의 선 하나만 보이는데, 다섯 곡선이 전부 겹쳐 있기 때문입니다. 예외는 비 + 오염에서의 S3PO-GS(가운데 줄 오른쪽)로, 곡선이 서로 갈라집니다. (논문 그림)](fig6.jpg)

Figure 3은 이 행들의 바탕이 되는 trajectory입니다. 경로는 대략 85 m × 50 m 크기의 L자입니다(축에서 읽은 값). 단일 perturbation 그림에서는 곡선이 겹칩니다. 0.13 m짜리 오차가 30% 변해도 이 scale에서는 보이지 않습니다. 다음 그림은 차이가 눈에 보이는 composite 두 가지입니다.

![Figure 3의 오른쪽 두 열. 위에서 내려다본 KITTI 추정 trajectory로, 왼쪽이 야간 + 안개, 오른쪽이 비 + blur입니다. 행은 위에서부터 ORB-SLAM3, S3PO-GS, GigaSLAM입니다. 색은 초록이 clean baseline, 파랑이 light, 노랑이 moderate, 주황이 heavy, 빨강이 severe입니다. 곡선이 겹쳐 있으면 시스템이 영향을 받지 않은 것입니다. 왼쪽 위: ORB-SLAM3는 moderate에서는 경로를 따라가지만 heavy에서 무너집니다. 오른쪽 아래: GigaSLAM은 severe에서 경로를 벗어납니다. (논문 그림)](fig4.jpg)

**TUM fr1/xyz (실내, 렌즈 손상).** ORB-SLAM3는 RGB-D, MASt3R-SLAM과 DROID-SLAM은 monocular로 돌립니다. Clean ATE는 ORB-SLAM3 0.0103, MASt3R-SLAM 0.0165, DROID-SLAM 0.1143입니다.

| 시스템, perturbation | L / M / H / S에서의 ATE | Δ% |
|---|---|---|
| ORB-SLAM3, 오염 | 0.0104 / 0.0105 / 0.0116 / 0.0602 | +484 |
| ORB-SLAM3, 균열 | 0.0103 / 0.0811 / 0.1394 / 0.1714 | +1564 |
| ORB-SLAM3, 오염 + 균열 | 0.0104 / 0.1759 / 0.1701 / 0.1772 | +1620 |
| MASt3R-SLAM, 오염 | 0.0179 / 0.0175 / 0.0312 / 0.0224 | +36 |
| MASt3R-SLAM, 균열 | 0.0194 / 0.0460 / 0.0799 / 0.0877 | +432 |
| MASt3R-SLAM, 오염 + 균열 | 0.0240 / 0.0450 / 0.0850 / 0.1045 | +533 |
| DROID-SLAM, 오염 | 0.1208 / 0.1285 / 0.0963 / 0.1211 | +6 |
| DROID-SLAM, 균열 | 0.1193 / 0.1021 / 0.0989 / 0.1087 | −5 |
| DROID-SLAM, 오염 + 균열 | 0.1127 / 0.0914 / 0.1209 / 0.0969 | −15 |

![Figure 4의 왼쪽 절반. 오염, 균열, 오염 + 균열에서의 TUM fr1/xyz trajectory이고, 행은 ORB-SLAM3, MASt3R-SLAM, DROID-SLAM입니다. 색은 위 그림과 같습니다. 이 sequence에서 카메라는 1 m가 안 되는 범위를 왔다 갔다 하므로(축에서 읽은 값) KITTI 그림보다 훨씬 확대된 그림입니다. 윗줄: ORB-SLAM3는 낮은 단계에서 깔끔하게 교차하는 선을 그립니다. 가운뎃줄: MASt3R-SLAM은 높은 단계에서 길게 직선으로 튀는 구간이 보입니다. 아랫줄: DROID-SLAM은 clean baseline을 포함해 모든 단계에서 들쭉날쭉합니다. (논문 그림)](fig7.jpg)

**EuRoC V1_01 (실내, 영상 전송).** ORB-SLAM3와 Photo-SLAM은 stereo, VGGT-SLAM은 monocular로 돌립니다. Clean ATE는 ORB-SLAM3 0.0723, VGGT-SLAM 0.1762, Photo-SLAM 0.0725입니다.

| 시스템, perturbation | L / M / H / S에서의 ATE | Δ% |
|---|---|---|
| ORB-SLAM3, bandwidth | 0.0752 / 0.0745 / 0.0777 / 0.0775 | +7 |
| ORB-SLAM3, frame drop | 0.0772 / 0.1208 / 0.0740 / 0.0985 | +36 |
| VGGT-SLAM, bandwidth | 0.1619 / 0.1660 / 0.1630 / 0.2087 | +18 |
| VGGT-SLAM, frame drop | 0.1830 / 0.1780 / 0.1738 / 0.1944 | +10 |
| Photo-SLAM, bandwidth | 0.0724 / 0.0724 / 0.0723 / 0.0722 | 0 |
| Photo-SLAM, frame drop | 0.0793 / 0.0824 / 0.1607 / × | +122 |

![Figure 4의 오른쪽 절반. Bandwidth 압축(왼쪽 열)과 frame drop(오른쪽 열)에서의 EuRoC trajectory이고, 행은 ORB-SLAM3, VGGT-SLAM, Photo-SLAM입니다. 색은 위 그림과 같습니다. Bandwidth에서는 어느 곡선도 거의 움직이지 않습니다. 오른쪽 아래: Photo-SLAM은 heavy frame drop에서 경로를 벗어나고, tracking에 실패해서 severe 곡선은 없습니다. (논문 그림)](fig5.jpg)

**Feature tracking** (Table III. 평균 track 길이, 단위는 frame. ×는 feature 매칭 실패)

| 데이터셋, feature, perturbation | Clean | L / M / H / S | Δ% |
|---|---|---|---|
| KITTI, ORB, 비 | 8.24 | 8.30 / 8.44 / 8.07 / × | −2 |
| KITTI, SuperPoint, 비 | 7.85 | 7.71 / 7.56 / 7.24 / 5.19 | −34 |
| TUM, ORB, 오염 | 106.23 | 112.74 / 120.42 / 121.93 / 120.73 | +14 |
| TUM, SuperPoint, 오염 | 53.35 | 65.82 / 110.82 / 86.53 / 58.78 | +10 |
| EuRoC, ORB, bandwidth | 20.74 | 17.58 / 15.73 / 18.91 / × | −9 |
| EuRoC, SuperPoint, bandwidth | 16.95 | 16.79 / 15.89 / 15.80 / 16.34 | −4 |

**경계 탐색** (Table IV. 실패 기준은 ATE RMSE 1.5 m 초과)

| 경우 | 탐색 범위 | 마지막 통과 → 첫 실패 | 시도 횟수 (sweep) |
|---|---|---|---|
| ORB-SLAM3, KITTI, 야간 + 안개 | 10–200 m | 24 m (0.304 m) → 21 m (28.255 m) | 8 (37) |
| Photo-SLAM, EuRoC, frame drop | 10–50% | 45% (0.219 m) → 47% (tracking 실패) | 6 (14) |

이 숫자는 이렇게 읽으면 됩니다.

- **조합은 각각을 따로 줄 때보다 더 해롭습니다.** 야간 + 안개는 실외용 시스템 모두에서 큰 오차를 냅니다. Severe 단계에서 비 + 오염은 세 시스템 모두에서 비만 줄 때보다도, 오염만 줄 때보다도 나쁩니다.
- **모든 조건에서 가장 좋은 시스템은 없습니다.** ORB-SLAM3는 실외에서 가장 안정적이지만 야간 + 안개에서는 무너집니다. DROID-SLAM은 오염이나 균열에 거의 반응하지 않지만 clean 오차가 ORB-SLAM3의 약 10배입니다. 변화율만 보면 이런 점이 가려지므로 반드시 clean ATE와 함께 읽어야 합니다. 절대값으로 보면 severe 단계의 균열에서는 MASt3R-SLAM(0.088 m)과 DROID-SLAM(0.109 m)이 ORB-SLAM3(0.171 m)보다 오히려 낫습니다.
- **첫 단계에서 바로 무너지는 시스템도 있습니다.** 야간 + 안개에서 S3PO-GS는 light 단계(가시거리 200 m)에서 이미 8.9 m로 clean 오차의 8배이고, 그 뒤로도 비슷한 수준에 머뭅니다. 안개가 짙어져서가 아니라 야간 변환이 대부분의 피해를 준다는 것이 우리 해석입니다. 논문에는 야간만 적용한 행이 없어서 확인할 수는 없습니다.
- **오물보다 균열이 더 문제입니다.** TUM에서 ORB-SLAM3와 MASt3R-SLAM은 오염 + 균열일 때의 오차가 균열만 있을 때와 비슷합니다. ORB-SLAM3의 오차는 균열의 light 단계와 moderate 단계 사이에서 뜁니다(0.010 m → 0.081 m).
- **이 실험에서 압축은 거의 해가 없고, frame drop은 그렇지 않습니다.** 0.3 Mbps까지 낮춰도 ORB-SLAM3와 Photo-SLAM은 거의 변하지 않습니다. VGGT-SLAM은 frame drop(+10%)보다 압축(+18%)에서 더 많이 변합니다.
- **Feature 수준에서도 실패는 갑작스럽습니다.** KITTI에서 ORB의 평균 track 길이는 clean일 때 8.24 frame, 심한 비(50 mm/h)에서 8.07 frame이고, 200 mm/h에서는 매칭이 완전히 실패합니다. SuperPoint는 ORB가 실패하는 severe 단계의 비(7.85 → 5.19 frame)와 severe 단계의 압축을 견디지만, clean 데이터에서는 ORB의 track이 더 깁니다.
- **Track 길이는 오해를 부를 수 있습니다.** TUM에서 ORB track은 오염이 있을 때 오히려 길어지는데(106 → 121 frame), 매칭된 feature의 평균 개수는 207개에서 115개로 줄어듭니다. 저자들은 오물이 마침 약한 feature가 있는 영역을 가렸기 때문일 것으로 추측합니다.
- **탐색은 실행 횟수를 줄여 줍니다.** 37번 대신 8번, 14번 대신 6번이고, 논문은 실행 시간이 각각 4.6배, 2.3배 줄었다고 보고합니다.

## 한계

- **Sequence가 짧습니다.** 200–500 frame이고 데이터셋마다 sequence가 하나입니다. Loop closure나 장기 drift가 영향을 주기에는 너무 짧습니다.
- **현실성을 검증하지 않았습니다.** 가시거리나 강우량을 알고 녹화한 실제 안개, 실제 비와 비교한 적이 없습니다. 따라서 "24 m"는 모델 안에서의 값입니다. Day-to-night는 학습된 모델로 frame마다 변환하므로 깜빡임이 조금 있습니다. Motion blur는 순수한 전진 운동, 정적인 장면, global shutter를 가정합니다.
- **Depth도 추정값입니다.** Monocular 데이터에서는 안개와 비를 만드는 데 쓰는 depth 자체가 network의 추정값입니다. 논문은 그 오차가 결과에 미치는 영향을 분석하지 않았습니다. 이 부분은 우리가 짚은 점입니다.
- **Bisection은 전환 지점이 하나라고 가정합니다.** 논문의 표에도 단조롭지 않은 경우가 있습니다. Frame drop에서 ORB-SLAM3는 heavy(0.074 m)보다 moderate(0.121 m)에서 더 나쁘고, 야간 + 안개에서 S3PO-GS는 severe(8.5 m)보다 heavy(11.6 m)에서 더 나쁩니다. Bisection이 찾는 것은 전환 지점 중 하나이고, 그것이 첫 번째라는 보장은 없습니다.
- **3번 평균에 고정 임계값을 적용합니다.** 실행 간 편차를 보고하지 않았는데, 경계 근처에서는 그 편차가 통과와 실패를 가를 수 있습니다.
- **실패 신호가 ATE뿐입니다.** Ground truth가 필요하고, 실행 전체를 숫자 하나로 요약합니다.
- **Feature 진단과 SLAM 결과가 항상 일치하지는 않습니다.** Table III에서 ORB 매칭은 200 mm/h의 비와 0.3 Mbps에서 실패하는데, Table II의 ORB-SLAM3는 두 조건을 모두 끝까지 돌았습니다(+31%, +7%). 논문은 이 점을 언급하지 않습니다. 이 부분은 우리가 짚은 점입니다.
- **경계 탐색 사례가 두 건뿐입니다.** 둘 다 이미 실패한다고 알려진 경우입니다.
- **카메라만 다룹니다.** Fisheye나 surround-view 모델, LiDAR, IMU는 없습니다. 그리고 여기서 "adversarial"은 악조건을 뜻할 뿐, 시스템을 공격하도록 최적화한 입력을 뜻하지 않습니다.

## 궁금할 만한 질문

**Q. 세기를 촘촘하게 sweep하면 되지 않나요?**
시도 한 번마다 perturbation sequence 사본을 생성하고 SLAM 시스템 전체를 돌려야 하므로, 시도 횟수가 곧 비용입니다. 논문은 야간 + 안개에서 순차 sweep이 37번, bisection이 8번이고, frame drop에서는 14번 대 6번이라고 셉니다. Sweep 횟수를 어떻게 셌는지는 설명하지 않았습니다. 두 숫자 모두, 통과하는 쪽 끝에서 출발해 허용 폭만큼씩 옮겨 가다가 처음 실패하는 곳에서 멈추는 sweep과 맞아떨어집니다(200, 195, …, 20 m가 37개이고 10, 13, …, 49%가 14개입니다). 이것은 우리 해석입니다.

**Q. 시스템이 실패했다가 더 센 조건에서 회복하고 다시 실패하면 어떻게 되나요?**
그러면 bisection이 틀린 구간을 보고할 수 있습니다. Bisection은 실패 값 하나와 통과 값 하나만 들고 있고, 실패 값보다 센 쪽은 전부 실패한다고 가정합니다. 한계에서 적었듯이 Table II를 보면 오차가 세기에 대해 항상 단조롭지는 않습니다. 신중하게 쓰려면 탐색이 끝난 뒤 보고된 구간 주변을 짧게 sweep해 보는 편이 좋습니다. 논문은 이 경우를 다루지 않습니다.

**Q. SAL의 "가시거리 24 m"가 실제 안개의 24 m와 같다는 것을 어떻게 아나요?**
알 수 없습니다. 안개와 비 모델은 물리 기반이고 parameter는 기상학적 정의에 맞춰져 있지만, 논문은 합성 안개에서의 SLAM 동작을 가시거리를 측정한 실제 안개와 비교하지 않았습니다. 이 숫자는 인증된 운용 한계로 쓰기보다, 시스템끼리 비교하거나 한 시스템이 어떤 조건에 가장 민감한지 찾는 데 쓰는 편이 맞습니다.

**Q. 여기서 "adversarial"은 neural network에 대한 adversarial attack과 같은 뜻인가요?**
아닙니다. 특정 시스템을 겨냥해 최적화하는 것은 없습니다. Perturbation은 날씨, 오물, 전송 문제 같은 자연스러운 조건이고, 시스템이 실패할 때까지 그 세기를 올릴 뿐입니다. 세기에 대한 탐색도 1차원 bisection이지, 최악의 영상을 찾는 탐색이 아닙니다.

**Q. 극심한 비에서 ORB feature 매칭이 실패하는데 ORB-SLAM3는 왜 그 조건에서 동작하나요?**
논문은 이 점을 다루지 않습니다. Table III은 PySLAM 기반의 별도 feature tracking pipeline에서 나온 값이고, Table II는 stereo로 돌린 ORB-SLAM3 전체 시스템에서 나온 값입니다. ORB-SLAM3는 자체 추출 설정, local map, stereo 매칭을 갖고 있습니다. 진단 pipeline이 더 단순하고 더 엄격한 tracker라는 것이 우리 해석입니다. 따라서 진단 pipeline의 실패는 영상 품질에 대한 단서이지, 특정 SLAM 시스템의 결과를 예측해 주는 값은 아닙니다.

**Q. DROID-SLAM은 왜 더럽고 금 간 렌즈에서 오히려 좋아지나요(−15%)?**
실제로 좋아진 것은 아닐 가능성이 큽니다. DROID-SLAM의 오차는 모든 단계에서 0.09 m와 0.13 m 사이를 뚜렷한 경향 없이 오가고, clean 값 0.114 m는 그 범위의 한가운데에 있습니다. 논문도 오차가 내내 baseline 근처에 머문다고 표현합니다. −15%는 실행마다 달라지는 편차로 보는 것이 우리 해석입니다. 게다가 이 sequence에서 DROID-SLAM의 오차는 원래 ORB-SLAM3의 10배입니다.

**Q. 내 데이터에서 내 시스템을 시험하려면 무엇을 작성해야 하나요?**
많아야 작은 조각 세 개입니다. Dataset adapter(영상 위치, frame 순서, depth 위치), SLAM wrapper(데이터 배치, 설정 선택, 실행, trajectory를 TUM 형식으로 변환), 그리고 기본 제공되지 않는 효과가 필요하다면 `setup()`, `apply()`, `cleanup()`과 `SEARCHABLE_PARAMS` 항목을 갖춘 perturbation module입니다. 실패 기준이 ATE 임계값이므로 ground truth pose도 있어야 합니다.

## 실전 관점

**주차 스택에서의 위치.** 차량 위가 아니라 배포 이전 단계입니다. Online 기법은 지금 이 순간의 추정값을 얼마나 믿을 수 있는지를 알려 줍니다. SAL은 동작 가능한 범위를 미리 알려 줍니다. 주차라면 경계 탐색으로 "이 AVM SLAM은 오염 입자 N개까지, frame drop X%까지 최종 주차 칸 오차를 10 cm 이내로 유지한다" 같은 문장을 만들어 낼 수 있습니다. 차량 팀이 요구 사양에 적어 넣을 수 있는 숫자입니다. 논문도 같은 용도를 언급합니다. 경계를 알면 감속이나 통제된 정지 같은 fallback이 언제 필요한지 알 수 있다는 것입니다.

**실제 차에서 문제가 될 부분.**

- **카메라 모델.** Module들은 전방을 보는 pinhole 카메라에 맞춰 만들어졌습니다. AVM은 지면 가까이에 달린 fisheye 카메라의 영상을 bird's-eye view로 합성합니다. 현실적인 결과를 얻으려면 perturbation을 합성 전의 fisheye 원본 영상에 적용해야 하고, 오염이 fisheye 렌즈에서 보이는 모습도 다릅니다.
- **주차장 특유의 효과가 없습니다.** 천장 조명과 헤드라이트의 눈부심, 젖은 바닥의 반사, 조명 깜빡임은 module에 없습니다.
- **실패 기준.** Trajectory 전체의 ATE는 주차에 맞는 기준이 아닙니다. 중요한 것은 주차 칸에서의 pose 오차입니다.
- **Depth.** 안개와 비에는 depth가 필요한데 bird's-eye 영상에는 depth가 없습니다. 다만 실내에서는 덜 문제가 됩니다. 오염, 조명, 전송 관련 효과는 depth를 쓰지 않기 때문입니다.
- **Blur의 운동 모델.** Blur module은 똑바로 전진하는 주행을 가정합니다. 주차는 대부분 저속 선회와 후진이고, 이때의 blur는 회전에서 나옵니다.

**일주일 안에 해 볼 실험.** 주차장 로그 하나에 맞는 dataset adapter를 만들고, ORB-SLAM3와 weighted GICP를 쓰는 AVM SLAM에 대한 wrapper를 만듭니다. 오염, day-to-night, frame drop을 네 단계로 돌립니다. 그다음 "주차 칸에서의 pose 오차 0.2 m 초과" 같은 주차용 기준으로 경계 탐색을 수행합니다. 두 시스템의 경계를 비교하는 것만으로도 내부적으로 쓸모 있는 결과가 됩니다.

**논문 아이디어.** AVM 전용 perturbation 모음(fisheye 오염, bird's-eye 투영을 왜곡하는 calibration 오차, 젖은 바닥의 반사, 헤드라이트 눈부심)을 만들고, automated valet parking을 위해 주차 칸 오차를 기준으로 경계를 탐색합니다. 다른 방향도 있습니다. SAL로 세기를 바꿔 가면서, online 불확실성 추정값이 실패 경계에 닿기 **전에** 올라가는지 확인하는 것입니다. 이 논문이 보여 준 것처럼 실패가 갑작스럽다면, 경계에 닿기 전에 경고해 주는 추정값이야말로 주차 진행 여부를 판단하는 데 필요한 것입니다.

## 용어 정리

- **Perturbation module**: 깨끗한 영상을 열화된 영상으로 바꾸는 plug-in. 세기는 실제 단위의 parameter로 정합니다.
- **Koschmieder model**: 안개를 장면과 안개 밝기가 거리에 따라 섞이는 것으로 보는 모델. 가시거리 V가 소광 계수 β = 3.912 / V를 정합니다.
- **Transmission t**: 물체의 빛 가운데 안개를 뚫고 살아남는 비율, exp(−β · depth).
- **Composite perturbation**: 비 + 오염처럼 여러 perturbation을 순서대로 적용한 것.
- **Dataset adapter / SLAM wrapper**: 데이터셋의 파일 구조와 SLAM 시스템의 입출력 형식을 감춰 주는 인터페이스.
- **Robustness boundary**: 정해 둔 metric 임계값을 기준으로 SLAM 실행이 통과에서 실패로 바뀌는 세기 구간.
- **ATE RMSE**: ground truth 대비 absolute trajectory error의 root-mean-square.
- **평균 track 길이**: feature 하나가 계속 매칭되는 frame 수의 평균.
