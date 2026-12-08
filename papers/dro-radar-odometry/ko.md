> **TL;DR** DRO는 회전식 radar 데이터에서 점을 하나도 뽑지 않고 차량의 움직임을 추정합니다. Radar intensity 영상 전체를 천천히 갱신되는 local map 위에 겹쳐 보고, 가장 잘 겹치는 움직임을 고릅니다. Radar가 up-chirp와 down-chirp를 번갈아 쏘는 방식이면 둘 사이의 Doppler shift에서 속도를 바로 읽을 수 있어서, 특징이 없는 터널에서도 동작합니다. Yaw gyroscope를 함께 쓰면 Boreas leaderboard에서 translation error 0.26%를 기록합니다(radar 방법 중 2위는 0.51%). Lidar baseline이 3.35%를 내는 터널에서는 0.34%입니다.

| 한눈에 보기 | |
|---|---|
| **과제** | 회전식 FMCW radar와 yaw gyroscope로 하는 2D(SE(2)) odometry |
| **입력 → 출력** | Scan마다 극좌표 radar intensity 영상 한 장(4 Hz) + gyro 각속도 → 그 scan 동안의 연속적인 pose와 차체 기준 속도 |
| **핵심 아이디어** | Feature 추출을 건너뜁니다. Motion distortion과 Doppler distortion을 보정한 scan과 local map 사이의 cross-correlation을 최대화하고, up-chirp 영상과 down-chirp 영상 사이의 correlation을 하나 더 두어 속도를 관측 가능하게 만듭니다 |
| **실험 환경** | 자체 차량 데이터(16개 sequence, 약 121 km, triangular chirp radar), Boreas, MulRan, off-road 로봇 sequence 16개 |
| **대표 결과** | Boreas leaderboard 0.26% / 0.05°/100 m (CFEAR++는 0.51% / 0.14). 터널 0.34% (radar baseline 중 최고는 0.70%) |
| **코드** | 공개: https://github.com/utiasASRL/dro (Python + PyTorch, GPU) |

## 왜 이 논문인가

긴 도로 터널을 달리는 차를 떠올려 봅시다. 양쪽 벽은 매끈하고 서로 평행합니다. 차가 터널 입구에서 100 m 들어왔든 300 m 들어왔든 lidar나 radar에 보이는 모습은 똑같습니다. 그래서 지금 scan을 이전 scan에 맞춰 보아도 앞으로 얼마나 갔는지 알 수 없습니다. 교과서에 나오는 **degenerate** (퇴화) 상황이고, 똑같은 기둥이 늘어선 긴 주차장 통로에서 차가 겪는 문제와 같습니다.

Radar에는 다른 센서에 없는 능력이 하나 있습니다. Doppler 효과로 속도를 직접 잴 수 있다는 점입니다. 이 논문은 그 능력을 중심에 둔 odometry (주행 거리 추정) 방법을 만듭니다. 동시에 "점을 검출하고, 점끼리 짝짓는" 일반적인 front end를 버리고 radar 영상의 모든 픽셀을 그대로 씁니다.

![Figure 1. 실험한 두 극단입니다. 왼쪽: 도로 터널 안의 저자 차량과, 그 아래 약 1500 m 구간의 추정 경로(파랑)와 ground truth(빨강 점선). 오른쪽: 숲속의 Clearpath Warthog 로봇과 폭 65 m 정도의 루프. 두 경우 모두 두 선이 거의 겹칩니다. (논문 그림)](fig1.jpg)

Figure 1은 평가 범위를 보여 줍니다. 쓸 만한 기하 구조가 거의 없는 터널과, 인공 구조물이 전혀 없는 숲입니다. Planning에서 robust SLAM으로 넘어오는 독자에게 이 논문이 좋은 이유는 세 가지입니다. Direct 방식, 즉 feature를 쓰지 않는 방법의 깔끔한 예시이고, 기하학적 degeneracy에서 벗어나는 원리적인 방법을 보여 주며, scan마다 추정하는 미지수가 두 개뿐이라 전체를 끝까지 이해하기 쉽습니다.

## 먼저 알아둘 것

다섯 가지만 알면 됩니다.

- **회전식 FMCW radar.** 센서가 좁은 전파 빔을 등대처럼 수직축 둘레로 돌립니다. FMCW (frequency-modulated continuous-wave, 주파수 변조 연속파)는 펄스를 쏘지 않고, 주파수가 직선으로 변하는 신호(**chirp**)를 계속 내보내면서 돌아온 신호와 지금 내보내는 신호를 비교한다는 뜻입니다. 두 신호의 주파수 차이가 거리를 알려 줍니다. 빔 방향(**azimuth**)마다 수백 m까지의 모든 **range bin**에 대해 반사 세기를 돌려줍니다. 한 바퀴가 scan 하나이고, 행이 azimuth, 열이 range인 영상이 됩니다. 이 논문의 radar는 4 Hz(250 ms마다 scan 하나)로 돌고 빔 간격이 0.9°여서, scan 하나에 intensity 값이 약 200만 개 들어 있습니다.
- **Doppler 효과.** Radar와 반사체가 서로 가까워지면 돌아오는 신호의 주파수가 조금 높아지고, 멀어지면 조금 낮아집니다. FMCW radar는 주파수에서 거리를 읽기 때문에 이 주파수 변화가 거리 오차로 나타납니다. 오차는 **radial velocity**, 즉 상대 속도 중 빔 방향 성분에 비례합니다.
- **Direct 방식과 feature 기반 registration (정합).** Registration은 두 scan을 겹치게 하는 움직임을 찾는 일입니다. Feature 기반(indirect) 방법은 먼저 점(강한 반사)을 고르고, scan 사이에서 점끼리 짝을 지은 뒤, 짝지은 점 사이의 거리를 최소화합니다. Direct 방법은 점을 뽑지 않습니다. 한 영상을 다른 영상 위에서 움직이면서 원래 intensity가 얼마나 잘 겹치는지 점수를 매깁니다. 여기서 쓰는 점수가 **cross-correlation** (상호 상관)입니다. 두 영상을 픽셀끼리 곱해서 모두 더한 값이고, 밝은 곳끼리 겹치면 커집니다.
- **Motion distortion.** Scan 하나를 찍는 데 250 ms가 걸립니다. 20 m/s로 달리면 그사이 차가 5 m 움직이므로, scan의 첫 빔과 마지막 빔은 5 m 떨어진 곳에서 찍힙니다. Scan을 한순간의 사진처럼 다루면 영상이 번집니다. 해결책은 **continuous-time trajectory**입니다. Scan마다 pose 하나를 두지 않고 빔의 시각마다 pose를 둡니다.
- **Gaussian process (GP) regression.** 원리가 분명한 보간법입니다. 신호의 noisy한 샘플이 주어지면 새 위치의 값을 샘플들의 가중 평균으로 예측합니다. 가중치는 가까운 값들이 서로 얼마나 관련되는지를 나타내는 **kernel**에서 나옵니다. 이 논문에서는 영상의 빈 행을 채우는 데만 씁니다.

Figure 2는 앞의 두 가지를 한 그림에 담고 있습니다.

![Figure 2. 위: sawtooth 패턴(모든 chirp가 기울기 s로 올라감)과 triangular 패턴(기울기 s의 up-chirp 뒤에 기울기 −s의 down-chirp)의 시간에 따른 주파수. 아래: 움직이는 radar(파란 화살표가 속도)가 직선 벽(빨간 점선)을 본 모습. Sawtooth에서는 모든 빔이 같은 방향으로 밀려 벽이 매끈하게 어긋납니다. Triangular에서는 빔이 하나 걸러 반대 방향으로 밀려 벽이 지그재그가 됩니다. (논문 그림)](fig2.jpg)

## 문제

지난 10년간 radar odometry는 대부분 feature 기반이었습니다. 논문은 계열마다 무엇이 문제인지 정리합니다.

| 접근 | 작동 방식 | 문제가 되는 지점 |
|---|---|---|
| 점 기반 (CFEAR, CFAR나 K-strongest 검출기 + ICP) | Azimuth마다 가장 강한 반사를 점으로 남기고 이전 scan들과 짝지음 | Data association 비용이 크고, 파라미터를 세심하게 맞춰야 하며, 측정한 데이터 대부분을 버립니다 |
| 기존 direct 방식 (dense correlation, Fourier-Mellin, Fast-MbyM) | 영상 전체를 correlation으로 비교하되, 회전을 여러 개 샘플링해 탐색하거나 회전과 이동을 따로 추정 | 탐색 공간을 이산화하고, motion distortion과 Doppler distortion을 무시합니다. 학습한 전처리 network가 필요한 방법은 새 환경에서 성능이 유지된다는 보장이 없습니다 |
| Doppler 전용 속도 추정 (DG) | 이웃한 up/down chirp에서 azimuth마다 radial velocity를 뽑고 RANSAC으로 outlier를 걸러 gyro와 함께 적분 | 이웃 빔이 같은 물체를 본다고 가정합니다(논문이 암시하는 내용). 기하 구조를 쓰지 않아 구조물이 많은 곳에서는 덜 정확합니다(Suburbs에서 0.60% 대 0.18%) |
| Lidar ICP + gyro (CT-LG) | Continuous-time point cloud registration | 시가지에서는 매우 정확하지만 터널과 고가도로에서 무너집니다(논문 실험에서 3.35%, 16.98%) |

논문이 겨냥하는 실패 환경은 두 가지입니다.

- **Tunnel.** 기하 구조는 있지만 degenerate합니다. 벽은 좌우 위치와 heading을 구속하지만 터널 방향의 움직임에 대해서는 아무 정보도 주지 않습니다.
- **Skyway** (고가 고속도로). 수 km 동안 radar에 보이는 정적인 물체는 드문드문 서 있는 가로등과, 낮은 측면 난간에서 오는 약한 반사뿐입니다. 보이는 것 대부분이 움직이는 다른 차량입니다.

논문은 두 환경 모두에서 Doppler 정보가 있어야만 쓸 만한 odometry가 나온다고 말합니다.

## 핵심 아이디어

방법을 이루는 결정은 세 가지입니다.

1. **모든 픽셀을 쓰고 feature는 쓰지 않습니다.** 현재 scan을 후보 움직임으로 변환해 local map 위에 올립니다. 후보가 좋을수록 밝은 픽셀이 밝은 픽셀 위에 더 많이 놓입니다. 검출 threshold도, 점 matching도 없습니다.
2. **센서의 물리를 변환 안에 넣습니다.** 변환은 각 빔을 그 빔이 찍힌 시각의 pose로 옮기고(motion distortion 보정), 후보 속도가 만들어 낼 Doppler 오차만큼 range를 옮깁니다. 속도가 틀리면 겹침이 흐려지고 점수가 내려갑니다.
3. **Radar가 자기 자신과 비교해 속도를 재게 합니다.** Triangular chirp 패턴에서는 up-chirp 빔과 down-chirp 빔이 radial velocity에 비례하는 만큼 서로 반대 방향으로 밀립니다. Up-chirp 빔만으로 영상 하나, down-chirp 빔만으로 영상 하나를 만들고, 두 영상을 일치시키는 속도를 찾습니다. 여기에 필요한 것은 반사체이지 독특한 모양이 아닙니다. 그래서 밋밋한 터널 벽만 있어도 됩니다.

눈에 덜 띄는 네 번째 결정도 있습니다. **Heading은 아예 추정하지 않습니다.** Gyroscope를 적분해서 얻습니다. 그러면 scan마다 남는 미지수는 2D 속도 하나뿐입니다.

**비유.** 같은 지도를 인쇄한 투명 필름 두 장을 라이트 테이블에 올려놓았다고 합시다. Feature 기반 방법은 필름마다 모서리에 표시를 하고 표시 사이의 거리를 잽니다. Direct 방법은 선이 가장 또렷해질 때까지 한 장을 다른 장 위에서 밀어 봅니다. 이제 이 필름을 찍은 프린터가 홀수 줄과 짝수 줄을 서로 어긋나게 인쇄하고, 어긋나는 정도가 프린터가 움직인 속도에 비례한다고 해 봅시다. 그 어긋남만 재면 지도 내용을 전혀 보지 않고도 속도를 알 수 있습니다. 이것이 Doppler 부분입니다.

| | 기존 | 이 논문 |
|---|---|---|
| 쓰는 데이터 | 검출한 점 수백~수천 개 | 모든 intensity 값(0인 값은 건너뜀) |
| Matching | 명시적인 point-to-point 또는 point-to-distribution association | 없음. Correlation 점수 하나 |
| 탐색 | 회전과 이동을 이산화(기존 direct 방식) | 연속적인 state 위에서 gradient ascent |
| Doppler | 무시하거나, 빔 쌍마다 속도 하나 | 변환 안에서 보정하고, 별도의 objective로도 사용 |
| Heading | Radar로 추정 | Gyro를 적분 |

## 작동 방식

```flow
1. 움직임을 숫자 두 개로 표현 | Heading은 gyro를 적분해서 얻습니다. 미지수는 250 ms scan 동안 일정하다고 본 차체 기준 속도 (vx, vy)뿐입니다.
2. Chirp별로 scan 분리 | Up-chirp 행과 down-chirp 행을 두 영상으로 나누고, 각 영상의 빈 행을 GP regression으로 채웁니다. (Triangular radar에서만.)
3. Doppler로 속도 채점 | O_d: 후보 속도가 예측하는 Doppler offset만큼 up 영상을 옮긴 뒤 down 영상과 correlation을 구합니다.
4. Map에 맞춰 움직임 채점 | O_ψ: 후보로 scan의 motion distortion과 Doppler distortion을 되돌린 뒤 local map과 correlation을 구합니다.
5. 가장 좋은 속도 찾기 | O_ψ + O_d에 대한 정규화된 gradient ascent로, 평균 13.5회 반복합니다. 결과가 튀면 robust weight를 붙여 다시 풉니다.
6. Map과 bias 갱신 | 보정한 scan을 local map에 섞습니다(새 scan 10%, 기존 90%). Gyro bias와 횡방향 속도 bias도 갱신합니다.
```

![Figure 3. 파이프라인. 빨간 상자가 입력인 극좌표 radar 영상과 yaw gyroscope입니다. Gyro가 회전(SO(2))을 줍니다. Radar 영상은 큰 상자 안의 두 objective로 들어갑니다. 하나는 GP infill을 거친 Doppler 속도 제약 O_d이고, 다른 하나는 local map과 비교하는 direct intensity registration O_ψ입니다. 추정한 trajectory로 scan의 왜곡을 풀고, 그 scan을 가중치 γ로 local map에 섞습니다. (논문 그림)](fig3.jpg)

추정기 전체는 한 줄입니다.

```
S* = argmax over S of  ( O_ψ + O_d )
```

S는 현재 scan의 state 변수 집합입니다. O_ψ는 registration 점수이고 O_d는 Doppler 점수입니다. 둘 다 cross-correlation이어서 클수록 좋고, 따라서 최대화 문제입니다. Figure 3을 보면서 아래 단계를 따라가면 됩니다.

### 1단계: 움직임을 숫자 두 개로 표현

Scan 하나에는 빔이 N개 있습니다. n번째 빔은 azimuth α_n과 timestamp t_n을 갖고, M개의 range r̂_m에서 잰 intensity ψ_nm을 담고 있습니다. 방법이 돌아가려면 빔 시각마다 radar의 회전 R(t), 위치 p(t), 속도 v(t)가 필요합니다. 이것들을 아주 적은 수의 숫자에서 만들어 냅니다.

**회전.** Scan 동안의 heading은 각도 θ(t) 하나이고, scan 시작 시점의 heading에 더해집니다. 선택지는 두 가지입니다.

- **Gyro가 없을 때.** Scan 동안 각속도 ω가 일정하다고 가정합니다. θ(t) = ω · (t − t₁)이고 ω가 미지수가 됩니다.
- **Gyro가 있을 때.** Gyro 샘플 사이를 선형으로 보간하면서 적분합니다. 모든 빔 시각의 θ(t)가 이미 정해지므로 회전 쪽 state는 비어 있습니다. Ablation의 한 행을 빼면 논문은 항상 이 방식을 씁니다.

논문에 인쇄된 piece-wise linear 모델은 다음과 같습니다.

```
θ(t) = θ(t_i) + (ω_{i+1} + ω_i)(t − t_i) / (2 (t_{i+1} − t_i)) + ω_i (t − t_i)        gyro 샘플 i와 i+1 사이의 t
```

ω_i는 i번째 gyro 샘플에서 bias b를 뺀 값입니다. 인쇄된 그대로라면 가운데 항의 단위가 각도가 아닙니다. 선형 보간한 각속도를 적분하면 ω_i (t − t_i) + (ω_{i+1} − ω_i)(t − t_i)² / (2 (t_{i+1} − t_i))가 나와야 합니다. 인쇄된 식에 오타가 있고 의도는 이 식이라는 것이 우리의 해석입니다. 즉 각도는 두 gyro 샘플을 잇는 직선 아래의 넓이입니다.

**이동.** Body-centric velocity v_b = (vx, vy), 즉 radar 자신의 좌표계로 표현한 속도가 scan 동안 일정하다고 가정합니다. 위치는 적분으로 구합니다.

```
p(t) = p(t₁) + ( ∫ from t₁ to t of R(s) ds ) · v_b
```

말로 풀면 이렇습니다. 차는 "자기 기준의 앞쪽과 옆쪽으로" 같은 속도를 유지하고, 차가 돌면 그 속도의 world 방향도 함께 돕니다. 우리가 만든 숫자로 예를 들어 보겠습니다. v_b = (10, 0) m/s이고 각속도가 0.2 rad/s로 일정하다면, 0.25 s 뒤에는 heading이 0.05 rad(2.9°) 바뀌고 차는 앞으로 2.50 m, 옆으로 0.06 m 움직입니다. 적분 없이 계산하면 2.50 m와 0 m가 나오고, scan의 마지막 빔들이 6 cm 어긋난 자리에 놓입니다.

결국 gyro가 있으면 state 전체가 S = {vx, vy}입니다. Scan마다 숫자 두 개입니다. 파이프라인의 나머지는 모두 후보 (vx, vy)에 점수를 매기기 위해 있습니다.

**Gyro bias는 왜 state에 넣지 않을까요?** 논문의 설명은 이렇습니다. 실험에서 만난 bias는 약 5e−5에서 4e−3 범위이고, 이는 250 ms scan 하나 동안 최대 0.057°의 drift에 해당합니다. Radar의 각도 해상도는 0.9°입니다. Scan 사이만 비교하는 방법으로는 이렇게 작은 효과를 볼 수 없습니다. 그래서 bias는 optimizer 바깥에서 처리합니다(6단계).

### 2단계: Chirp별로 scan을 나누고 빈 곳 채우기

이 단계는 triangular 패턴 radar에만 해당합니다. 먼저 Doppler 거리 오차가 어디서 오는지 봅시다.

FMCW radar는 주파수 차이 Δf를 거리로 바꿉니다.

```
r̃ = c · Δf / (2s)
```

c는 빛의 속도이고 s는 chirp의 기울기(주파수가 변하는 빠르기)입니다. 2로 나누는 것은 전파가 갔다가 돌아오기 때문입니다. 상대 운동이 있으면 Δf에 Doppler 항 Δf_d = 2u / λ가 더해집니다. u는 radial velocity, λ는 파장입니다. 그러면 측정 거리는 다음과 같이 됩니다.

```
r̃ = r + r_d(u)
```

참값 거리에 u에 따라 달라지는 오차가 더해진 값입니다. Sawtooth 패턴에서는 두 항을 분리할 수 없습니다. Triangular 패턴에서는 기울기가 up-chirp에서 +s, down-chirp에서 −s이므로, Doppler 오차의 부호는 뒤집히고 참값 거리는 그대로입니다. 같은 반사체를 잰 두 측정값을 빼면 참값 거리가 사라집니다.

```
r̃↑ − r̃↓ = 2uc / (sλ) = β · u
```

β는 radar의 상수입니다. Up-chirp 거리와 down-chirp 거리의 차이는 radial velocity에 그대로 비례합니다. 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. β가 0.05 m/(m/s)라면, u = 20 m/s로 다가가는 벽은 up-chirp 빔에서 down-chirp 빔보다 1.0 m 멀리 보이고, 각각 참값에서 0.5 m씩 반대 방향으로 밀립니다. (논문에는 β 값이 없습니다. 경로 유형마다 따로 둔 sequence 하나로 맞췄다고만 나옵니다.)

문제는 "같은 반사체"라는 조건입니다. Radar는 빔마다 chirp 방향을 바꾸는데, 이웃한 빔은 0.9° 다른 방향을 보고 찍힌 시각도 다릅니다. 벽을 비스듬히 보면 Doppler가 없어도 빔마다 거리가 달라집니다. 이웃 빔을 그대로 빼면 이 기하학적 변화가 Doppler shift와 섞입니다.

논문의 답은 **GP infill**입니다. Figure 4는 벽 두 개가 있는 간단한 장면으로 이를 보여 줍니다. 읽기 쉽도록 여기서는 그림을 두 장으로 나누었습니다.

![Figure 4, 왼쪽 절반. 왼쪽: triangular 패턴 radar가 벽 두 개(빨간 점선)를 본 raw 데이터를 극좌표로 그린 것입니다. 행이 azimuth, 열이 range입니다. 한 행 걸러 반대 방향으로 밀리기 때문에 어두운 점들이 지그재그를 그립니다. 오른쪽: up 영상 I↑는 up-chirp 행만으로 만들고, 사이의 행은 GP regression으로 보간합니다. 지그재그가 사라지고 벽이 매끈한 선이 되며, 실제 벽에서 조금 어긋나 있습니다. (논문 그림)](fig4.jpg)

![Figure 4, 오른쪽 절반. 왼쪽: 같은 방법으로 down-chirp 행에서 만든 down 영상 I↓이고, 벽이 반대쪽으로 어긋나 있습니다. 오른쪽: 차이 I↑ − I↓(파랑이 양수, 빨강이 음수). 벽마다 파란 띠와 빨간 띠가 나란히 나타납니다. 두 띠 사이의 간격이 Doppler shift β·u이고, radial velocity가 azimuth에 따라 달라지므로 벽을 따라가며 간격도 변합니다. (논문 그림)](fig5.jpg)

Scan을 chirp 방향에 따라 두 영상으로 나눕니다. 두 영상 모두 한 행 걸러 한 행이 비어 있습니다. GP regression은 **같은** chirp 방향의 이웃 행들로 빈 행을 채웁니다. 그러고 나면 up 영상 I↑의 n번째 행과 down 영상 I↓의 n번째 행은 같은 azimuth를 나타냅니다. 하나는 측정값이고 하나는 보간값입니다. 연속한 두 raw 빔이 같은 곳을 본다는 가정이 필요 없습니다.

GP의 예측 식은 다음과 같습니다.

```
ĥ(x*) = k(x*, X) · ( K(X, X) + σ² I )⁻¹ · y
```

y는 알고 있는 intensity, X는 그 위치, x*는 채울 위치, k와 K는 위치들 사이의 kernel 값, σ²는 가정한 noise입니다. 말로 풀면, 채워 넣는 값은 알고 있는 값들의 가중합이고 가중치는 샘플이 x*에서 상대적으로 어디에 있는지에만 달려 있습니다. 바로 이 점 덕분에 빨라집니다. 200만 개 점에 GP를 그대로 적용하는 것은 불가능합니다. 역행렬 계산 비용이 점 개수의 세제곱으로 늘기 때문입니다. 하지만 데이터가 규칙적인 격자 위에 있으므로, 각 픽셀 주변의 U × V 창만 쓰면 가중치 `k · (K + σ²I)⁻¹`이 모든 픽셀에서 똑같습니다. 한 번만 계산해 두면 infill은 GPU에서 도는 평범한 영상 convolution이 됩니다. Kernel 종류와 U, V 값은 논문에 없습니다.

그다음 multipath 반사와 speckle을 줄이기 위해 두 영상의 각 행을 정리합니다.

1. 행의 표준편차를 구하고, 그 두 배보다 작은 bin은 모두 0으로 만듭니다.
2. 최댓값이 1이 되도록 행을 정규화합니다.
3. Threshold 때문에 생긴 경계를 부드럽게 하려고 행 방향으로 Gaussian blur를 적용합니다.
4. 대비를 키우기 위해 모든 값을 세제곱합니다.

### 3단계: Doppler objective로 속도 채점

후보 속도가 n번째 빔에 대해 예측하는 Doppler 거리 이동은 다음과 같습니다.

```
Δr_n = β · [cos α_n, sin α_n] · v_body(t_n)
```

내적은 차체 기준 속도 중 n번째 빔 방향 성분을 골라냅니다. 그 빔이 맞힌 정지 물체에 대한 radial velocity가 바로 이 값입니다. 앞에서 쓴 가상의 β = 0.05로 예를 들면, 차가 20 m/s로 직진할 때 진행 방향에서 30° 벗어난 빔의 radial velocity는 20 · cos 30° = 17.3 m/s이고 이동량은 0.87 m입니다. 정확히 옆(90°)을 보는 빔은 radial velocity도 이동량도 0입니다.

Doppler objective는 다음과 같습니다.

```
O_d = Σ over n, m of   ψ↓_nm · Γ_L( I↑, α_n, r̂_m + Δr_n )
```

ψ↓_nm은 azimuth n, range bin m에서의 down 영상 값입니다. Γ_L은 up 영상의 같은 행에서, 옮긴 range 위치의 값을 bin 사이 선형 보간으로 읽습니다. 말로 풀면, up 영상의 모든 행을 후보 속도가 예측하는 만큼 range 축 방향으로 밀고, down 영상과 곱해서 더합니다. 후보 속도가 맞으면 두 영상이 일치하고 합이 최대가 됩니다.

이 항이 vx와 vy를 둘 다 결정할 수 있는 이유는 이렇습니다. 빔 하나는 두 성분이 섞인 값 cos α · vx + sin α · vy 하나만 잽니다. Azimuth가 다르면 섞이는 비율이 달라지므로, 서로 다른 방향 몇 곳에 반사체가 있으면 두 성분이 모두 정해집니다. 터널 벽은 차의 앞, 옆, 뒤에서 모두 보이니 충분합니다. Map도 이전 scan도 쓰지 않습니다. Registration이 실패하는 곳에서 이 항이 동작하는 이유입니다.

![Figure 5. 실제 데이터입니다. 윗줄은 차량이 정지한 경우, 아랫줄은 움직이는 경우(파란 화살표)입니다. 왼쪽: Cartesian으로 그린 raw scan. 가운데: 필터링한 up 영상 I↑. 오른쪽: I↑ − I↓. 정지 상태에서는 차이가 희미한 noise뿐입니다. 움직일 때는 구조물마다 파랑/빨강 이중 윤곽이 뚜렷하게 생깁니다. Up 영상과 down 영상이 더는 겹치지 않는다는 뜻입니다. (논문 그림)](fig6.jpg)

Figure 5는 이 신호가 실제로 존재한다는 증거입니다. O_d는 오른쪽 아래 패널의 이중 윤곽을 하나로 겹치게 만들려고 합니다.

### 4단계: Local map에 맞춰 움직임 채점

**Local map** M이 있다고 합시다. Cartesian 좌표 (x, y)의 영상이고, 현재 scan이 시작되는 시각 t₁의 radar 좌표계로 표현되어 있습니다. 어떻게 만드는지는 6단계에서 설명합니다.

들어온 scan의 각 셀 (n, m)을 그 좌표계에 놓습니다.

```
[x̃, ỹ] = R(t_n → t₁) · ( r̂_m ± Δr_n / 2 ) · [cos α_n, sin α_n]  +  p(t_n → t₁)
```

안쪽부터 읽으면 됩니다. `r̂_m ± Δr_n / 2`는 Doppler 오차를 걷어 낸 range입니다. β·u의 절반을 빼거나 더하고, 부호는 그 빔의 chirp 방향이 정합니다. 여기에 [cos α_n, sin α_n]을 곱하면 극좌표가 그 빔의 시각 t_n의 radar 좌표계에서 Cartesian으로 바뀝니다. R과 p는 그 점을 t₁ 시점의 radar 위치로 되돌려 놓습니다. 이것이 motion distortion 보정입니다. Sawtooth radar에서는 모든 빔에 같은 부호를 쓰면 같은 식이 성립합니다. 그래서 이 보정에는 triangular 패턴이 필요 없습니다.

Registration objective는 map과의 correlation입니다.

```
O_ψ = Σ over n, m of   ψ_nm · Γ_B( M, x̃_nm, ỹ_nm )
```

Γ_B는 정수가 아닌 위치의 map 값을 bilinear interpolation으로 읽습니다. 말로 풀면, scan의 픽셀마다 후보 움직임이 "이 픽셀은 여기에 있어야 한다"고 말하는 위치의 map 값을 찾아 두 intensity를 곱하고, 모두 더합니다. 밝은 scan 픽셀이 밝은 map 픽셀 위에 놓이면 점수가 올라갑니다.

두 가지를 기억해 두면 좋습니다. 첫째, 후보 속도는 두 경로로 들어갑니다. p(빔을 어디에 놓을지)와 Δr(range를 어떻게 보정할지)입니다. 둘째, 모든 항이 intensity의 곱이어서 intensity가 0인 픽셀은 기여가 없고 계산에서 빠집니다. 계산량 대부분이 여기서 줄어듭니다.

### 5단계: 가장 좋은 속도 찾기

O_ψ + O_d의 합을 정규화된 step의 gradient ascent로 최대화합니다.

```
S ← S + c · ∇(O_d + O_ψ) / ‖∇(O_d + O_ψ)‖
```

Gradient는 방향만 쓰고 step 길이는 c가 정합니다. c = 0.1에서 시작하고, step을 밟았는데 objective가 커지지 않으면 그때마다 절반으로 줄입니다. Jacobian은 PyTorch의 자동 미분을 쓰지 않고 손으로 유도했습니다. Gyro와 Doppler를 모두 쓸 때 평균 13.5회 반복으로 수렴합니다. 초깃값과 종료 조건은 논문에 없습니다. 이전 scan의 속도에서 시작하는 것이 자연스럽다고 봅니다(우리의 해석).

이산화하는 것이 없습니다. 회전 후보를 격자로 시험하던 기존 direct 방식과 달리 속도는 연속 변수입니다.

**Robust 재실행.** Correlation은 움직이는 차 몇 대쯤에는 원래 둔감합니다. 그 픽셀들은 일관되게 겹치지 않기 때문입니다. 하지만 차량 실험의 42k frame 가운데 2 frame에서는 그것만으로 부족했습니다.

![Figure 6. Skyway의 어려운 사례. 왼쪽 위: 폭이 약 400 m인 raw scan이고 정적인 구조물이 거의 없습니다. 오른쪽 위: I↑ − I↓ 위에 차량을 표시했습니다. 자홍색은 반대 차선, 녹색은 같은 차선의 차량입니다. 아래: 카메라 영상과 지상에서 본 고가도로. 줄지어 마주 오는 차량들은 수가 많고 서로 일관된 outlier 집합입니다. (논문 그림)](fig7.jpg)

Figure 6에서 마주 오는 차량들은 모두 비슷하게 틀린 radial velocity를 갖고 있어서, 합치면 가로등보다 correlation에 미치는 영향이 큽니다. 속도 추정이 갑자기 튑니다. 방법은 연속한 scan 사이의 가속도에 threshold를 걸어 이런 상황을 잡아내고(값은 논문에 없습니다), 각 항에 weight를 붙여 최적화를 다시 돌립니다.

```
ρ_nm = ( |ψ_nm − Γ(…)| − 1 )⁶
```

Intensity는 [0, 1]로 정규화되어 있으므로 절댓값 안의 차이는 0과 1 사이입니다. 곱해지는 두 intensity가 같으면 ρ = 1입니다. 0.1 차이가 나면 ρ = 0.9⁶ ≈ 0.53, 0.5 차이가 나면 ρ = 0.5⁶ ≈ 0.016입니다. 밝기가 서로 맞지 않는 쌍은 거의 지워집니다.

### 6단계: Local map과 bias 갱신

**Local map.** 수렴한 뒤에는 최종 추정값으로 scan을 보정합니다. 이번에는 **다음** scan의 첫 빔 시점 좌표계로 옮기고, Cartesian 영상 Ĩ로 다시 샘플링합니다. 그런 다음 map에 섞습니다.

```
M ← (1 − γ) · M + γ · Ĩ          γ = 0.1
```

픽셀마다 적용하는 low-pass filter입니다. 직접 계산해 보면, 모든 scan에 보이는 벽은 10 scan 뒤에 원래 intensity의 65%(1 − 0.9¹⁰), 22 scan 뒤에 90%에 도달합니다. 어떤 픽셀에 한 번만 보인 차는 10%로 들어왔다가 scan마다 10%씩 옅어집니다. 정적인 구조물은 쌓이고 움직이는 물체는 씻겨 나갑니다. 논문이 이전 scan 하나가 아닌 map을 쓰는 이유로 든 것이 바로 이 점입니다. 맨 첫 scan은 map을 그대로 초기화합니다. 논문의 민감도 그래프(Figure 8)는 γ = 0.05, 0.1, 0.2, 0.5, 1.0을 시험합니다. 네 경로 모두 translation error가 대략 0.2%에서 0.5% 사이에 머물고, γ = 0.1–0.2 근처에서 가장 낮습니다(그래프에서 읽은 값). γ = 1.0은 "map이 곧 직전 scan"이라는 뜻입니다.

**Gyro bias.** 규칙은 단순합니다. 차량이 서 있으면 실제 각속도는 0이므로, gyro가 읽는 값은 전부 bias입니다. 추정 속도가 5 cm/s 미만일 때 모은 raw 샘플 처음 Q개를 평균해 bias를 초기화하고, 그 뒤로도 속도가 5 cm/s 미만이 될 때마다 low-pass filter로 갱신합니다. Q 값은 논문에 없습니다.

**횡방향 속도 bias.** 저자들은 선행 연구와 마찬가지로 Doppler만으로 구한 속도에 bias가 있고, 주로 옆 방향이라는 것을 관찰했습니다. 저자들의 설명은 이렇습니다. 모델은 영상의 한 행이 하나의 azimuth, 한 순간에 찍혔다고 가정하지만 실제 안테나는 연속적으로 돕니다. 논문은 차가 옆으로 미끄러지지 않는다는 성질을 써서 이 bias를 online으로 보정합니다. Doppler만으로 구한 속도를 뒤차축으로 옮기면 그곳에서 차의 옆 방향 속도는 0이어야 합니다. 남아 있는 옆 방향 성분을 low-pass filter에 넣고, filter 출력으로 Doppler shift 계산에 쓰는 radial velocity를 보정합니다. Filter를 거치기 때문에 잠깐 실제로 미끄러지는 경우까지 억누르지는 않습니다.

![Figure 10. 경로별로 추정한 횡방향 속도 bias이고, 색깔 선 하나가 그 경로를 한 번 달린 결과입니다. Bias는 0.1 m/s 근처에 있고, 오르내림이 반복 주행마다 같은 위치에서 되풀이됩니다. Skyway에서 가장 뚜렷해서 약 −0.08에서 0.2 m/s 사이를 오갑니다(그래프에서 읽은 값). 즉 bias는 우연이 아니라 장소에 따라 달라집니다. (논문 그림)](fig10.jpg)

Figure 10은 bias가 환경에 따라 달라진다는 주장을 뒷받침합니다. 저자들은 radar와 차축 사이의 calibration을 확인했고, 물리적 원인은 더 연구해야 한다고 말합니다.

## 예시로 따라가기

**1부. 터널 안의 빔 하나.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 차가 곧은 터널을 20 m/s로, 회전 없이 달립니다. β = 0.05 m/(m/s)라고 가정합니다.

| 빔 방향 | 맞히는 대상 | Radial velocity | Up/down 거리 차이 |
|---|---|---|---|
| 0° (정면) | 없음. 터널이 뚫려 있음 | – | – |
| 30° | 벽, 비스듬히 | 17.3 m/s | 0.87 m |
| 60° | 벽 | 10.0 m/s | 0.50 m |
| 90° (옆) | 벽, 수직으로 | 0 m/s | 0 m |
| 150° (뒤쪽) | 벽, 멀어지는 중 | −17.3 m/s | −0.87 m |

Registration(O_ψ)은 이 장면에서 scan을 벽을 따라 앞으로 1 m 밀어도 거의 달라지는 것이 없다는 사실을 확인할 뿐입니다. 벽은 어디나 똑같기 때문입니다. 진행 방향으로는 점수가 평평합니다. Doppler 점수는 평평하지 않습니다. 0.87 m, 0.50 m, −0.87 m의 차이를 한꺼번에 없애 주는 전진 속도는 20 m/s뿐입니다. 후보가 18 m/s라면 30° 행들은 여전히 0.09 m 어긋나 있고 correlation이 낮아집니다.

**2부. 실제 터널 결과.** Tunnel 경로는 1.9 km이고 네 번 주행했습니다. 평균 속도는 8.9 m/s, 최고 28.2 m/s입니다.

![Figure 7(c). Tunnel 주행 하나를 위에서 본 모습. 빨간 점선이 ground truth입니다. 파랑(DRO-GD)은 끝까지 그 위에 겹쳐 있습니다. 주황(DRO-G, registration만 사용)은 긴 직선 구간까지는 따라가다가 거리가 모자란 채로 빠져나와 끝부분에서 벗어납니다. 회색(CT-R, 점 기반 radar ICP)은 거리를 절반쯤 잃습니다. 녹색(CT-RDG)은 가깝지만 끝이 어긋납니다. (논문 그림)](fig8.jpg)

| 방법 | 쓰는 정보 | Tunnel 오차 (translation % / rotation °/100 m) |
|---|---|---|
| CT-R | Radar 점, ICP | 35.90 / 0.96 |
| CT-LG | Lidar ICP + gyro | 3.35 / 0.11 |
| DRO-G | O_ψ + gyro | 7.12 / 0.02 |
| DRO-D | O_d + gyro | 0.54 / 0.02 |
| DRO-GD | O_ψ + O_d + gyro | 0.34 / 0.02 |

Figure 7(c)에서 회색 선과 주황 선은 길이가 모자랍니다. 터널 방향을 구속해 주는 것이 없으니 registration이 이동 거리를 실제보다 짧게 추정합니다. O_d를 더하면 이 문제가 사라집니다. 직접 계산해 보면 800 m 구간에서 0.34%는 약 2.7 m, 7.12%는 약 57 m의 오차입니다. 논문은 DRO-G가 모든 주행에서 실패하는 것은 아니라고 덧붙입니다. Tunnel 주행 4번 중 3번은 2.5% 미만이고, 나머지 한 번이 평균을 끌어올립니다.

## 결과

**실험 구성.** 주요 실험은 저자들의 차량으로 합니다. Triangular 패턴의 Navtech RAS6 radar, Silicon Sensing DMU41 IMU, Velodyne Alpha Prime lidar를 달았고, ground truth는 Applanix RTK-GNSS/INS입니다. 경로는 네 가지이고 각각 네 번 주행했습니다. Suburbs(7.9 km, 평균 8.1 m/s, 최고 18.6), Highway(9.3 km, 11.1 / 27.0), Tunnel(1.9 km, 8.9 / 28.2), Skyway(11.1 km, 18.2 / 31.7)입니다.

**Metric.** KITTI relative error를 씁니다. 100 m에서 800 m 길이의 구간마다 추정 구간의 끝점이 실제 끝점에서 얼마나 떨어져 있는지를 구간 길이에 대한 백분율(translation)과 100 m당 도(rotation)로 나타냅니다. 낮을수록 좋습니다. Orientation ground truth가 없는 off-road에서는 50–200 m 구간의 relative position error (RPE)를 쓰고, 이것도 백분율입니다.

**Baseline.** CT-R은 radar 점에 대한 continuous-time ICP입니다. DG는 azimuth별 Doppler 속도 + gyro입니다. CT-RDG는 CT-R에 DG의 속도와 gyro를 더한 것입니다. CT-LG는 lidar continuous-time ICP + gyro입니다. DRO-D, DRO-G, DRO-GD는 각각 O_d만, O_ψ만, 둘 다 씁니다. 셋 모두 gyro를 씁니다.

**자체 차량 데이터, radar baseline** (translation % / rotation °/100 m)

| 경로 | CT-R | DG | CT-RDG |
|---|---|---|---|
| Suburbs | 1.22 / 0.37 | 0.60 / 0.04 | 0.32 / 0.04 |
| Highway | 1.92 / 0.47 | 0.74 / 0.04 | 0.49 / 0.04 |
| Tunnel | 35.90 / 0.96 | 1.35 / 0.04 | 0.70 / 0.04 |
| Skyway | 35.24 / 1.77 | 1.17 / 0.02 | 0.86 / 0.02 |

**자체 차량 데이터, DRO 변형**

| 경로 | DRO-D | DRO-G | DRO-GD |
|---|---|---|---|
| Suburbs | 0.72 / 0.02 | 0.18 / 0.02 | 0.19 / 0.02 |
| Highway | 0.84 / 0.02 | 0.16 / 0.02 | 0.24 / 0.02 |
| Tunnel | 0.54 / 0.02 | 7.12 / 0.02 | 0.34 / 0.02 |
| Skyway | 0.71 / 0.01 | 45.76 / 0.01 | 0.40 / 0.01 |

**자체 차량 데이터, lidar baseline**

| 경로 | CT-LG |
|---|---|
| Suburbs | 0.15 / 0.07 |
| Highway | 0.19 / 0.06 |
| Tunnel | 3.35 / 0.11 |
| Skyway | 16.98 / 0.24 |

![Figure 7(d). Skyway 주행 하나이고 끝에서 끝까지 약 5 km입니다. 파랑(DRO-GD)은 빨간 ground truth를 따라갑니다. 주황(DRO-G)은 정적인 구조물이 사라지자 실제 길이의 일부로 쪼그라듭니다. 회색(CT-R)은 엉뚱한 곳으로 갑니다. 녹색(CT-RDG)은 가깝게 따라가지만 먼 쪽 끝에서 heading이 drift합니다. (논문 그림)](fig9.jpg)

**DRO-GD ablation** (Skyway는 저자들이 제외)

| 변형 | Suburbs | Highway | Tunnel |
|---|---|---|---|
| DRO-GD (전체) | 0.19 / 0.02 | 0.24 / 0.02 | 0.34 / 0.02 |
| Gyro bias 추정 제거 | 0.27 / 0.03 | 0.31 / 0.04 | 0.42 / 0.04 |
| 횡방향 속도 bias 제거 | 0.22 / 0.02 | 0.29 / 0.02 | 0.31 / 0.02 |
| Local map 제거 (직전 scan만 사용) | 0.35 / 0.02 | 0.43 / 0.02 | 0.40 / 0.02 |
| Gyroscope 제거 | 1.00 / 0.24 | 1.56 / 0.38 | 2.92 / 0.99 |

다섯 행의 평균 속도 RMSE는 차례로 0.119, 0.119, 0.120, 0.107, 0.132 m/s입니다. Gyroscope를 제거한 행에는 따로 calibration한 각속도 보정(Suburbs와 Highway는 0.034°/s, Tunnel은 0.057°/s)이 이미 들어가 있습니다. 이 보정마저 없으면 translation error는 1.37%, 1.61%, 3.67%입니다.

**Boreas leaderboard** (sawtooth radar이므로 DRO-G. 1년에 걸친 다양한 날씨의 sequence 13개)

| 방법 | Translation % | Rotation °/100 m |
|---|---|---|
| DRO-G | 0.26 | 0.05 |
| CFEAR++ | 0.51 | 0.14 |
| CFEAR | 0.61 | 0.21 |
| STEAM-RIO++ | 0.62 | 0.18 |

Sequence별로 보면 DRO-G의 translation은 0.10%에서 0.53%, rotation은 0.01에서 0.19 °/100 m 범위입니다(부록 표).

**MulRan** (sawtooth radar, 저가 IMU. translation % / rotation °/100 m)

| Sequence | CFEAR-3 | CFEAR-3-50 | DRO-G |
|---|---|---|---|
| KAIST | 1.65 / 0.70 | 1.53 / 0.68 | 1.44 / 0.42 |
| DCC | 1.75 / 0.49 | 1.58 / 0.50 | 1.54 / 0.41 |
| Riverside | 1.46 / 0.51 | 1.39 / 0.50 | 1.38 / 0.31 |
| 평균 | 1.62 / 0.57 | 1.50 / 0.56 | 1.45 / 0.38 |

**Off-road 로봇** (Warthog, 최고 약 1.2 m/s, Navtech RAS3. RPE %)

| 환경 | CT-RG | DRO-G |
|---|---|---|
| Parking (4 × 368 m) | 1.03 | 1.04 |
| Industrial (4 × 390 m) | 0.77 | 0.62 |
| Grass (4 × 175 m) | 1.05 | 0.67 |
| Woods (4 × 421 m) | 1.30 | 0.71 |

Gyro bias 추정이 없으면 둘 다 훨씬 나빠집니다. 네 환경 순서로 CT-RG는 3.45 / 3.63 / 5.63 / 4.70, DRO-G는 3.44 / 3.57 / 5.29 / 3.42입니다.

**계산 시간** (노트북: Intel i7-13850HX, Nvidia RTX 5000 Mobile)

| 구성 | Scan당 시간 |
|---|---|
| DRO-GD, GPU, 자체 차량 데이터 | 89 ms |
| DRO-D, GPU | 34 ms |
| DRO-GD, CPU | 738 ms |
| DRO-D, CPU | 59 ms |
| DRO-G, GPU, Boreas / MulRan / off-road | 79 / 95 / 134 ms |

이 숫자들을 읽는 법은 다음과 같습니다.

- **Degenerate한 환경을 살리는 것은 Doppler 항입니다.** DRO-G는 Suburbs와 Highway에서 가장 좋은 방법이지만 Tunnel(7.12%)과 Skyway(45.76%)에서는 무너집니다. O_d를 더하면 0.34%와 0.40%로 내려갑니다.
- **두 항은 서로를 보완합니다.** DRO-D만 쓰면 어디서나 고르지만(0.54–0.84%), 기하 구조가 좋은 곳에서는 DRO-G보다 4~5배 나쁩니다(0.72% 대 0.18%, 0.84% 대 0.16%). 합치면 모든 곳에서 좋습니다.
- **쉬운 곳에서는 합치는 것이 공짜가 아닙니다.** Highway에서 DRO-GD(0.24%)는 DRO-G(0.16%)보다 나쁘고, Suburbs에서는 0.19% 대 0.18%입니다. 본문은 DRO-GD가 "다른 모든 radar 방법을 크게 앞선다"고 쓰지만, 표를 보면 쉬운 두 경로에서는 자기 자신의 registration 전용 변형이 조금 더 좋습니다. 마찬가지로 초록의 "0.18%"는 Suburbs의 DRO-G 값과 일치하고, 그곳의 DRO-GD는 0.19%입니다.
- **가장 좋은 radar baseline인 CT-RDG와 비교하면,** DRO-GD의 translation error는 모든 경로에서 대략 절반입니다(0.19 대 0.32, 0.24 대 0.49, 0.34 대 0.70, 0.40 대 0.86).
- **시가지에서는 lidar가 여전히 근소하게 앞서고**(Suburbs에서 0.15% 대 0.19%), Tunnel과 Skyway에서는 크게 집니다.
- **가장 큰 단일 요소는 gyro입니다.** Gyro를 빼면 오차가 5배 이상이 됩니다. 그리고 gyro만으로 구한 heading이, IMU를 함께 쓰는 점 기반 방법들이 추정한 heading보다 좋습니다. Boreas에서 0.05 대 0.14, 0.18 °/100 m입니다. 저자들은 그 방법들에서 radar 제약이 오히려 heading을 나쁘게 만든다고 결론짓습니다.
- **KITTI 숫자가 비슷해도 trajectory는 다를 수 있습니다.** 표에서는 CT-RDG와 DRO-GD가 가까워 보이지만, 경로 전체로 보면 CT-RDG의 작은 heading drift가 눈에 보이는 위치 오차로 커집니다(Figure 7(c), 7(d)). 이 metric은 800 m까지의 구간만 봅니다.
- **Local map은 기하 구조가 좋은 곳에서 가장 중요합니다.** Local map이 없으면 Suburbs가 0.19%에서 0.35%로 나빠집니다.
- **MulRan에서는 모든 방법의 숫자가 Boreas보다 몇 배 나쁩니다**(DRO-G는 1.45% 대 0.26%). 저자들은 dataset을 원인으로 봅니다. Ground truth가 pose graph로 만들어졌고, IMU timestamp 간격이 공칭 주기 10 ms를 기준으로 ±35% 흔들리며, 다른 센서와 일정한 시간 offset이 있습니다. 저자들은 IMU timestamp를 50 ms 당기고 radar heading을 0.172° 돌려서 썼습니다. Heading 보정이 없으면 1.46% / 0.38이고, gyro bias 추정이 없으면 6.00% / 1.57입니다. 저자들도 저가 gyro로 충분하다는 점 말고는 강한 결론을 내리지 말라고 합니다.
- **실시간 동작에는 GPU가 필요합니다.** Radar 주기는 250 ms입니다. DRO-GD는 GPU에서 89 ms, CPU에서 738 ms가 걸립니다.

## 한계

저자들이 밝힌 것은 다음과 같습니다.

- **Gyro에 전적으로 의존합니다.** Heading은 순수한 적분입니다. Gyro가 포화되거나, 오래 끊기거나, 잘못된 값을 내면 추정에 "catastrophic"한 영향을 줍니다.
- **Bias 추정에는 정차가 필요합니다.** Gyro bias는 차량이 거의 멈춰 있을 때만 갱신됩니다. 원리적인 추정기는 향후 과제로 남겼습니다.
- **회전식 FMCW radar만 다룹니다.** Intensity 데이터를 내주는 phased-array radar나 3D radar에도 적용할 수 있다고 보지만, 시판 차량용 radar 대부분은 이 데이터를 내주지 않고 3D 데이터는 계산량을 늘릴 것이라고 적었습니다.
- **Odometry만 합니다.** Loop closure (루프 폐합)는 없고 향후 과제입니다.
- **횡방향 속도 bias는 원인을 모른 채** 보정만 하고 있습니다.

우리가 보기에 더 있는 한계는 다음과 같습니다.

- **Objective가 확률적이지 않습니다.** Gyro bias를 state에 넣지 않는 이유를 설명하면서 논문이 직접 한 말입니다. Correlation 점수에서는 covariance가 나오지 않으므로, 추가 작업 없이는 출력을 factor graph 안에서 제대로 가중하거나 다른 센서와 융합할 수 없습니다.
- **평면 위의 자동차형 운동을 가정합니다.** 추정은 SE(2)이고, 횡방향 bias 보정은 뒤차축에서 옆으로 미끄러지지 않는다는 성질에 기대고 있습니다. Off-road 실험은 Doppler 항을 쓰지 않았으므로, skid-steer 로봇에서 이 보정이 통하는지는 확인된 적이 없습니다.
- **42k frame 중 2 frame에 특별 처리가 필요했고,** 그 처리는 손으로 정한 가속도 threshold에 달려 있는데 값이 공개되지 않았습니다.
- **논문에 빠진 파라미터가 많습니다.** β, GP kernel과 창 크기, Q, map 해상도와 크기, solver의 종료 조건이 없습니다. 코드를 봐야 합니다.
- **Baseline은 저자들이 다시 구현해** 자체 dataset에서 튜닝했습니다(경로 유형마다 추가 sequence 하나). Boreas leaderboard 결과에는 이 단서가 붙지 않습니다.
- **작은 불일치가 있습니다.** 인쇄된 gyro 식(1단계)이 그렇고, Figure 7의 범례는 CT-R과 CT-RDG의 인용 번호를 Table I과 반대로 달았습니다. 본문에 DRO-GD를 "DRO-DG"로 쓴 곳이 한 번 있습니다. Off-road 본문은 루프를 "서너 번" 돌았다고 하는데 표에는 모두 4 ×로 되어 있습니다.

## 궁금할 만한 질문

**Q. 터널은 왜 registration은 망가뜨리고 Doppler 항은 망가뜨리지 못할까요?**
Registration은 모양을 비교합니다. 매끈한 벽은 어느 위치에서 보아도 모양이 같으므로, 앞으로 얼마를 밀든 점수가 같습니다. Doppler 항은 같은 scan 안에서 얻은 두 영상을 비교하고, 둘 사이의 차이는 속도가 만든 range offset입니다. 벽이 독특하게 생길 필요는 없습니다. 서로 다른 azimuth 몇 곳에서 전파를 반사해 주기만 하면 됩니다.

**Q. 이웃한 up 빔과 down 빔을 그냥 빼면 안 되나요? GP가 왜 필요할까요?**
이웃한 빔은 보는 방향도, 찍힌 시각도 다르기 때문입니다. 비스듬한 벽은 빔마다 거리가 달라지는데, 그 변화가 속도로 잘못 읽힙니다. GP는 azimuth마다 up-chirp 값과 down-chirp 값을 둘 다 만들어 줍니다. 하나는 측정값이고 하나는 같은 chirp의 이웃에서 보간한 값입니다. 논문은 이것을 두 번째 기여로 꼽습니다. "연속한 radar 빔이 같은 물체에 대응한다고 가정하지 않고" Doppler에서 속도를 얻는다는 것입니다.

**Q. Heading을 gyro만으로 구하면 drift가 생길 텐데, 왜 더 좋을까요?**
회전식 radar는 각도를 재기에 좋은 센서가 아닙니다. 빔 간격이 0.9°, 빔 폭이 1.8°이고 scan은 250 ms에 하나입니다. 쓸 만한 gyro는 bias만 제거하면 metric이 재는 거리 범위에서 그보다 훨씬 덜 drift합니다. 숫자도 이를 뒷받침합니다. Boreas에서 0.05 °/100 m이고, radar로 heading을 추정하는 방법들은 0.14–0.21입니다. 다만 여전히 보정 없이 적분만 하는 방식이고, bias를 갱신하려면 차량이 가끔 멈춰 줘야 합니다.

**Q. 특별한 radar가 필요한가요?**
Registration 부분에는 필요 없습니다. DRO-G는 Boreas와 MulRan의 sawtooth radar에서 돌아가고, 그것만으로도 점 기반 방법들을 앞섭니다. Doppler 항을 쓰려면 triangular modulation 패턴이 필요합니다. 논문에 따르면 radar 모델에 따라 firmware에서 패턴을 바꿀 수 있는 것도 있고 없는 것도 있습니다.

**Q. CFEAR와는 무엇이 다른가요?**
CFEAR는 scan마다 필터링한 표면 점 집합을 남기고, point-to-distribution cost로 여러 keyframe에 맞춥니다. DRO는 모든 intensity를 그대로 쓰고, association 단계가 없으며, motion distortion과 Doppler distortion을 cost 안에서 보정하고, heading은 gyro에서 가져옵니다. Boreas에서의 차이는 0.26% 대 0.61%(CFEAR), 0.51%(IMU도 쓰는 CFEAR++)입니다.

**Q. 불확실성도 출력하나요?**
아니요. 두 objective 모두 단순한 correlation 점수이고, 논문도 "확률적이지 않다"고 표현합니다. Correlation peak가 얼마나 뾰족한지를 covariance로 바꿀 수 있을 것이라는 게 우리의 해석이지만, 논문은 그렇게 하지 않습니다.

**Q. 직접 돌려 보려면 무엇이 필요한가요?**
공개된 코드, 빔별 timestamp와 chirp 방향이 붙은 raw 극좌표 intensity 데이터를 내주는 회전식 radar, 그와 동기화된 yaw gyro, 그리고 GPU가 필요합니다. 사용하는 radar의 β도 있어야 하는데 저자들은 따로 떼어 둔 sequence로 맞췄습니다. 차량에서 Doppler 항을 쓰려면 radar와 뒤차축 사이의 extrinsic도 필요합니다.

## 실전 관점

**주차 스택에서의 위치.** 이 논문은 odometry front end이고, planner보다 아래 층에 있습니다. 주차 스택에 가치 있는 것은 센서 자체보다 두 가지 아이디어입니다. 첫째, heading을 gyro에서 가져오고 scan과 local map을 direct하게 correlation으로 맞추면 추정 문제가 2D 속도 탐색으로 줄어듭니다. 둘째, 기하 구조에 기대지 않는 속도 측정은 degeneracy에 대한 가장 깔끔한 처방입니다. 똑같은 기둥과 주차선이 이어지는 긴 주차장 통로가 주차에서의 터널입니다. 논문의 off-road "Parking" sequence(주차장, 로봇 속도 최고 약 1.2 m/s)가 주차 환경에 가장 가까운 실험입니다. 여기서 DRO-G는 1.04%로, 점 기반 baseline의 1.03%와 같은 수준입니다.

**실제 차에서 문제가 될 부분.**

- **센서.** 이 방법에는 raw intensity를 내주는 회전식 FMCW radar가 필요합니다. 대부분의 주차 차량에는 새로 달아야 하는 센서이고, 논문도 시판 차량용 radar 대부분은 intensity 데이터를 내주지 않는다고 적었습니다.
- **저속.** Doppler shift는 β에 radial velocity를 곱한 값입니다. 주차 속도인 1–2 m/s에서는 20 m/s일 때보다 10~20배 작아서 range bin 하나보다 작아질 수 있습니다. 논문은 도로 주행 속도보다 낮은 속도에서 Doppler 항을 돌려 본 적이 없으므로, 주차장에서 O_d가 도움이 될지는 알 수 없습니다.
- **평면이 아닌 운동.** 모델은 SE(2)입니다. 주차장 층 사이의 경사로는 모델 밖에 있습니다.
- **계산량.** 노트북 RTX GPU에서 scan당 89 ms, CPU에서 738 ms입니다. 강한 GPU가 없는 차량 탑재 컴퓨터에서는 공개된 구현 그대로 DRO-GD를 실시간으로 돌릴 수 없습니다.
- **Covariance가 없습니다.** 출력을 믿을 만한 weight와 함께 factor graph에 넣을 방법이 없습니다.
- **실내 multipath.** 금속 차량이 가득한 콘크리트 주차장은 도로보다 multipath가 심한 환경입니다. 논문에는 실내 실험이 없습니다.

**일주일 안에 해 볼 실험.** 공개 코드를 대전과 세종에서 수집된 MulRan에 돌려 sequence 하나에 대해 DRO-G 행을 재현합니다. 그다음 registration 절반만 주차 차량이 이미 기록하는 데이터로 옮깁니다. AVM bird's-eye 영상을 "scan"으로 삼고, γ = 0.1의 low-pass filter로 local map을 유지하고, yaw는 gyro에서 가져오고, correlation에 대한 gradient ascent로 (vx, vy)만 찾습니다. 결과를 실내 주차장의 wheel odometry와 비교합니다. "Direct + local map + gyro heading" 조합이 AVM distortion error에 대응한 weighted GICP를 쓰는 AVM SLAM(Sensors 2023)의 점 기반 registration을 대신할 만한지 확인하는 실험입니다.

**논문 아이디어.** 빈자리가 두 군데 있습니다. (1) 확률적 버전입니다. Correlation peak의 곡률에서 covariance를 유도해 loop closure가 있는 pose graph에 넣고, degenerate한 통로에서도 그 covariance가 실제 오차와 맞는지 보입니다. 저자들은 SLAM을 향후 과제로 꼽았고, 확률적이지 않은 objective가 바로 그 걸림돌입니다. (2) 주차 속도에서의 Doppler입니다. 차량이 얼마나 느려지면 up/down shift를 쓸 수 없게 되는지, 여러 scan에 걸쳐 길게 적분하면 되살릴 수 있는지를 규명합니다. "Radar Doppler로 실내 주차장에서 degeneracy 없는 odometry"는 이 논문이 다루지 않은 주제입니다.

## 용어 정리

- **FMCW radar**: 주파수가 연속적으로 변하는 신호를 내보내고, 보낸 신호와 돌아온 신호의 주파수 차이에서 거리를 읽는 radar.
- **Chirp (up / down)**: 주파수 ramp 하나. Up-chirp에서는 올라가고 down-chirp에서는 내려갑니다. Triangular 패턴은 둘을 번갈아 쓰고 sawtooth 패턴은 한 종류만 씁니다.
- **Radial velocity**: 상대 속도 중 radar 빔 방향 성분. Doppler 효과로 알 수 있는 것은 이 성분뿐입니다.
- **Direct method**: 점이나 feature를 추출하지 않고 data association도 없이 원래 intensity로 점수를 매기는 registration.
- **Cross-correlation**: 두 영상을 픽셀끼리 곱해 모두 더한 값. 밝은 영역이 겹칠수록 큽니다.
- **Local map**: 여기서는 과거의 보정된 scan들을 이동 평균한 Cartesian intensity 영상(가장 새 scan의 가중치 γ = 0.1).
- **Body-centric velocity**: 센서 자신의 좌표계(앞, 옆)로 표현한 속도. Scan 하나 동안 일정하다고 가정합니다.
- **KITTI relative error**: 100–800 m trajectory 구간의 끝점 오차. 길이에 대한 %(translation)와 °/100 m(rotation)로 나타냅니다.
