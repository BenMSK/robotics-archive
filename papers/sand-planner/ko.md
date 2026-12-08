> **TL;DR** SanD-Planner는 지도 없이 동작하는 local planner입니다. Depth 영상 네 장과 목표 지점을 입력으로 받고, diffusion model이 waypoint 목록 대신 B-spline control point 여덟 개를 생성합니다. 그다음 사람이 직접 설계한 거리장 기반 critic이 생성된 곡선들 가운데 가장 안전한 것을 고릅니다. 전문가 주행 500개만으로 학습했는데, 이는 baseline인 NavDP가 쓴 양의 0.25%입니다. 그럼에도 장애물이 빽빽한 benchmark에서 성공률 90.1%, 사실적인 실내 장면에서 72.0%를 기록했고(NavDP는 89.8%와 65.7%), fine-tuning 없이 실제 사족 로봇에서도 동작합니다.

| 한눈에 보기 | |
|---|---|
| **과제** | 지도 없는 local navigation. Depth만 보고 장애물 사이를 지나 몇 m 앞의 목표 지점까지 갑니다 |
| **입력 → 출력** | Depth 4장 + 상대 목표 (x, y, z) + 이전 heading → clamped cubic B-spline의 control point 8개(약 6 m 길이의 path) |
| **핵심 아이디어** | Diffusion이 B-spline control point를 생성하게 합니다. 이 표현은 구조적으로 매끄럽고 먼 곳의 오차가 가까운 구간으로 번지지 않습니다. 후보 K개 중 하나는 수식으로 계산하는 ESDF critic이 고릅니다 |
| **실험 환경** | InternNav benchmark (ClutteredEnv 2,020 episode, InternScenes 4,040 episode), Unitree Go2에서 zero-shot |
| **대표 결과** | 시연 500개로 성공률 90.1% / 72.0%. 200k개를 쓴 NavDP는 89.8% / 65.7% |
| **코드** | 아직 공개되지 않았습니다. Framework, 데이터셋, 학습된 모델을 "채택되면" 공개하겠다고만 적혀 있고 링크는 없습니다 |

## 왜 이 논문인가

학습 기반 planner는 대개 데이터의 양으로 성능을 올립니다. 이 논문의 주된 baseline인 NavDP는 trajectory 200,000개를 A100 GPU 32대로 하루 동안 학습했습니다. 대학 연구실이 차량과 센서 구성이 바뀔 때마다 이만한 데이터를 만들고 학습하기는 어렵습니다.

이 논문은 반대 방향의 질문을 던집니다. **출력 표현**을 잘 고르면 시연 수백 개로 어디까지 갈 수 있을까요? 논문의 답은 두 가지이고, 둘 다 차량용을 포함한 다른 학습 기반 planner에도 그대로 적용됩니다. 첫째, network가 점을 직접 예측하지 않고 매끄러운 곡선의 parameter를 예측하게 합니다. 둘째, 안전한지 아닌지는 network에게 맡기지 않고 명시적인 기하 계산으로 확인합니다.

## 먼저 알아둘 것

- **Local planning과 receding horizon.** 로봇에게는 지도가 없습니다. 지금 보이는 것과 몇 m 앞의 목표만으로 짧은 path를 계획하고, 그 앞부분만 주행한 뒤 새 위치에서 다시 계획합니다. 계획의 먼 부분에 오차가 있어도 다음 계획에서 고쳐지기만 하면 문제가 되지 않습니다. 반대로 가까운 부분의 오차는 곧바로 주행에 반영됩니다.
- **Imitation learning (모방 학습, IL).** 전문가 planner를 따라 하면서 관측을 path로 바꾸는 법을 network가 배웁니다. 학습은 간단하지만 성능은 보통 시연의 수와 다양성에 좌우되고, 충돌이 무엇인지에 대한 개념은 network 안에 따로 없습니다.
- **Diffusion policy.** Diffusion model은 노이즈를 걷어 내도록 학습한 모델입니다. 실행할 때는 완전한 무작위 값에서 출발해 관측을 조건으로 노이즈를 한 단계씩 걷어 내고, 마지막에 path를 남깁니다. 여러 번 sampling하면 그럴듯한 path가 여러 개 나옵니다. 기둥 왼쪽으로 도는 path와 오른쪽으로 도는 path가 함께 나오는 식입니다. 이렇게 하나의 입력에 올바른 답이 여럿인 성질을 **multi-modality**라고 합니다.
- **B-spline.** 몇 개의 **control point**로 모양을 정하는 매끄러운 곡선입니다. 곡선은 control point 쪽으로 끌려가지만 중간 control point를 지나지는 않습니다. "Cubic"은 3차 다항식 조각으로 이루어졌다는 뜻이고, "clamped"는 곡선이 첫 control point에서 정확히 시작해 마지막 control point에서 정확히 끝난다는 뜻입니다. **Interpolating** cubic spline은 이와 다르게 주어진 모든 점을 반드시 지납니다.
- **ESDF.** Euclidean signed distance field는 칸마다 가장 가까운 장애물 표면까지의 거리를 저장한 3D 격자입니다. 자유 공간에서는 양수, 장애물 안에서는 음수입니다. Path가 지나는 칸의 값을 읽기만 하면 장애물과 얼마나 떨어져 있는지 바로 알 수 있습니다.

## 문제

| 기존 학습 기반 planner의 설계 | 동작 방식 | 한계 |
|---|---|---|
| 출력이 waypoint 목록 | 0.2 m 간격의 점 8개 | 1.4 m 앞까지만 보기 때문에 근시안적으로 움직입니다. 더 멀리 보려면 출력 차원을 늘려야 하고, 매끄러움도 데이터에서 배워야 합니다 |
| 출력이 interpolating cubic spline | 듬성듬성한 점 8개를 지나는 약 6 m 길이의 곡선 | 곡선 전체가 서로 묶여 있습니다. Depth 노이즈나 가림이 심한 먼 점의 오차가 곧 주행할 앞부분까지 곡선 전체를 휘게 합니다 |
| 학습한 critic으로 후보를 평가 | 두 번째 network가 안전성을 채점 | 학습이 많이 필요하고, 저자들의 주장으로는 distribution shift에서 자주 실패합니다 |
| 데이터를 더 많이 | 시연 수십만 개 | 대부분의 연구 그룹이 감당하기 어려운 계산량과 데이터 수집 비용 |

공통점이 하나 있습니다. 공짜로 줄 수 있는 것까지 network에게 배우라고 요구한다는 점입니다. 매끄러움, 먼 곳의 노이즈에 대한 강인함, 충돌 검사는 데이터에서 배울 필요가 없습니다.

논문 전체가 "먼 곳"에 관한 이 관찰 위에 서 있습니다. Depth 카메라는 바로 앞 1 m는 잘 보지만 5 m 앞은 잘 보지 못합니다. 노이즈가 크고 일부는 장애물 뒤에 가려져 있습니다. 그래서 예측한 path의 먼 끝은 어차피 추측입니다. 문제는 그 추측이 로봇이 곧 주행할 구간까지 흔들어도 되느냐입니다.

## 핵심 아이디어

**B-spline control point 공간에서 생성하고, 안전은 명시적인 기하 critic에게 맡깁니다.**

Clamped cubic B-spline을 쓰면 학습하는 쪽이 세 가지 성질을 구조적으로 얻습니다.

1. **간결합니다.** Control point 여덟 개로 약 6 m 길이의 path를 나타냅니다. 출력 크기를 키우지 않고 horizon을 늘릴 수 있습니다.
2. **매끄럽습니다.** Cubic B-spline은 C² 연속입니다. 위치, 속도, 가속도가 모두 연속이라는 뜻입니다. 데이터가 적거나 노이즈가 있어도 network는 꺾인 path를 출력할 수 없습니다.
3. **오차가 국소적이고 상한이 있습니다.** 곡선의 각 조각은 이웃한 control point 네 개에만 의존합니다(**local support**). 먼 control point를 잘못 예측해도 로봇이 곧 주행할 조각은 움직이지 않습니다. 또 곡선은 항상 control point들의 convex hull 안에 놓입니다. 따라서 모든 control point의 오차가 δ 이하이면 곡선 위의 어떤 점도 δ 넘게 틀리지 않습니다.

**비유.** 잔디밭에 정원용 호스를 놓고, 한 줄로 박은 말뚝에 고무줄로 묶었다고 합시다. 먼 쪽 말뚝을 옮기면 호스의 먼 쪽만 움직이고, 호스는 말뚝이 둘러싼 범위 밖으로 나가지 않습니다. 이것이 B-spline입니다. Interpolating spline은 못 여러 개에 꿰어 놓은 빳빳한 철사와 같습니다. 못 하나만 건드려도 철사 전체가 출렁입니다.

![Figure 3. 간단한 예시 path로 본, 표현 방식이 중요한 이유. (a) 0.2 m 간격의 waypoint 여덟 개(주황)는 회색 A\* path의 시작 부분만 덮습니다. (c) Interpolating cubic spline과 (d) B-spline을 각각 점 여덟 개로 같은 path에 맞춘 뒤, 마지막 네 점을 1 m 범위 안에서 무작위로 옮겼습니다(가는 선). 빨간 곡선들은 크게 출렁이며 튀어 나가고 파란 곡선들은 모양을 유지합니다. 작은 삽입 그림은 출발점 근처의 첫 구간을 확대한 것입니다. (논문 그림)](fig2.jpg)

Figure 3 아래쪽의 삽입 그림 두 개를 보십시오. 로봇이 다시 계획하기 전에 실제로 주행할 구간입니다. (c)에서는 먼 점만 옮겼는데도 가는 빨간 곡선들이 이 구간에서 벌어집니다. (d)에서는 가는 파란 곡선들이 서로 겹쳐 있습니다.

| | 일반적인 학습 기반 local planner | SanD-Planner |
|---|---|---|
| Network 출력 | Waypoint 또는 interpolating spline | B-spline control point 8개 |
| 매끄러움 | 학습해야 함 | 구조적으로 보장 |
| 먼 곳의 오차 | 가까운 path까지 번짐 | 먼 부분에만 머묾 |
| 안전 검사 | 학습한 value 또는 critic network | 수식으로 계산하는 ESDF cost |
| 시연 수 | 최대 trajectory 200k개 | Episode 500개 |

## 작동 방식

```flow
1. Path 표현 | 로봇 좌표계의 control point 여덟 개로 정하는 clamped cubic B-spline이고, 길이는 약 6 m입니다.
2. 학습 데이터 만들기 | 전문가 episode 500개를 sub-trajectory로 자르고 조각마다 control point 여덟 개로 맞춥니다. Depth는 실제 카메라처럼 보이도록 훼손합니다.
3. 관측 encoding | Depth 네 장, 상대 목표, 이전 heading을 token으로 만들고 2-layer Transformer로 합칩니다.
4. Control point 생성 | Diffusion model이 합쳐진 context를 조건으로 control point 여덟 개짜리 집합 K개를 denoising합니다.
5. Critic으로 채점 | 현재 depth 영상으로 만든 ESDF로 모든 곡선의 여유 거리, 길이, 목표까지의 거리를 평가합니다.
6. 실행과 되먹임 | Cost가 가장 낮은 곡선을 추종하고, 그 곡선의 초기 heading이 다음 "velocity token"이 됩니다.
```

![Figure 2. 실행 시점의 파이프라인. 왼쪽: depth 네 장이 perception encoder를 거쳐 depth token이 되고, 목표와 이전 초기 속도는 각각 token 하나가 됩니다. 가운데: 2-layer Transformer가 이들을 context C_t로 합치고, C_t가 diffusion module의 조건이 됩니다. 오른쪽: diffusion module이 control point Q0–Q7을 출력하고 critic이 후보들(흰색) 가운데 1순위 trajectory(초록)를 고릅니다. 아래쪽을 따라 돌아가는 화살표가 그 heading을 velocity encoder로 되돌려 보냅니다. (논문 그림)](fig1.jpg)

Figure 2는 3–6단계를 보여 줍니다. 1단계와 2단계는 나머지가 잘 동작하게 만드는 설계와 학습 쪽 선택이므로 여기서부터 시작합니다.

### 1단계: Path 표현

Planning step t에서 planner가 내놓는 출력은 control point N = 8개, 즉 Q_0 … Q_7입니다. 각각 로봇 좌표계의 3D 점입니다. 이 점들이 논문의 Eq. (1)을 통해 path를 정합니다.

```
τ(u) = Σ_i  B_i,p(u) · Q_i        i = 0 … N−1,   u ∈ [u_p, u_N]
```

- `τ(u)`는 곡선 parameter가 u일 때 path 위의 점입니다. u가 시작에서 끝까지 움직이면 τ(u)가 곡선을 그립니다.
- `Q_i`는 control point입니다.
- `B_i,p(u)`는 차수 p = 3인 **basis function**입니다. 종 모양의 고정된 가중치 함수이고 학습되는 부분이 전혀 없습니다. 모양은 knot vector (u_0 … u_{N+p})라는 숫자 목록이 정하는데, 논문은 균일하고 양 끝이 clamped된 knot vector를 씁니다.

말로 풀면, 곡선 위의 모든 점은 **control point들의 가중 평균**입니다. 가중치는 음수가 되지 않고, 합은 항상 1이며, 어떤 u에서도 0이 아닌 가중치는 많아야 네 개입니다.

두 줄짜리 계산 예입니다(표준 B-spline 값이고 논문에 나온 숫자는 아닙니다). 가운데 조각 두 개가 만나는 지점에서 이웃한 control point 세 개의 가중치는 1/6, 2/3, 1/6입니다. 세 점의 y가 0.0, 0.3, 0.9 m라면 곡선의 y는 0·(1/6) + 0.3·(2/3) + 0.9·(1/6) = 0.35 m입니다. 곡선은 가운데 점 근처를 지나가지만 그 점 자체를 지나지는 않습니다.

Planner에게 중요한 결과는 세 가지입니다.

**Clamping.** 곡선은 정확히 Q_0에서 시작해 정확히 Q_7에서 끝납니다. 모든 것이 로봇 좌표계에 있고 path는 로봇에서 출발하므로 Q_0은 항상 원점입니다.

**Local support.** 곡선의 조각 하나는 control point p + 1 = 4개에만 의존합니다. Control point가 여덟 개이면 조각은 8 − 3 = 5개입니다(정의에서 나오는 개수이고 논문에 적혀 있지는 않습니다). 첫 조각은 Q_0–Q_3을, 둘째 조각은 Q_1–Q_4를 쓰고, 마지막 조각은 Q_4–Q_7을 씁니다. 따라서 Figure 3(d)의 실험처럼 Q_4 … Q_7을 옮기면 첫 조각은 수학적으로 전혀 변하지 않습니다.

**Convex hull과 오차 상한.** 곡선 위의 점은 음이 아닌 가중치의 합이 1인 평균이므로 control point들의 convex hull 안에 놓입니다. 논문은 이를 Eq. (2)로 정리합니다. Network가 올바른 control point 대신 Q′_i = Q_i + ΔQ_i를 예측했다고 합시다. 그러면 다음이 성립합니다.

```
u 전체에서 ‖τ′(u) − τ(u)‖의 최댓값  ≤  i 전체에서 ‖ΔQ_i‖의 최댓값
```

말로 풀면, 곡선 어디에서든 가장 큰 편차는 가장 큰 control point 오차를 넘지 않습니다. 이유는 한 줄입니다. 곡선의 오차는 오차 ΔQ_i들에 같은 가중 평균을 적용한 값이고, 평균은 가장 큰 항을 넘을 수 없습니다.

이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 이웃한 control point 세 개가 옆으로 +0.30, −0.20, +0.10 m씩 틀렸습니다. 가중치가 1/6, 2/3, 1/6이면 곡선의 오차는 0.05 − 0.133 + 0.017 = −0.07 m입니다. 상한은 "많아야 0.30 m"라고 말하지만, 부호가 반대인 오차는 서로 상쇄되므로 실제 오차는 대개 훨씬 작습니다.

Interpolating spline에는 두 성질이 모두 없습니다. 점 여덟 개를 전부 지나려면 서로 묶인 연립방정식 하나를 풀어야 하므로 모든 점이 모든 조각에 영향을 줍니다. 점 사이에서 곡선이 튀어 나갈 수도 있는데, 논문은 이를 Runge's phenomenon과 연결합니다. 점에서의 작은 오차가 점 사이에서 훨씬 큰 출렁임을 만든다는 현상입니다.

![Figure 3, panel (b). 마지막 네 점을 흔들었을 때 path를 따라간 거리에 대한 곡선의 평균 변위(무작위 perturbation 10회, 가는 선은 개별 실행). 빨강은 interpolating cubic spline, 청록은 B-spline입니다. 빨간 곡선은 첫 1 m 안에서 이미 흔들리고, 청록 곡선은 1.5 m를 넘을 때까지 0에 머뭅니다. (논문 그림)](fig7.jpg)

Figure 3(b)가 이것을 수치로 보여 줍니다. 그래프에서 읽은 값으로, cubic spline의 평균은 첫 1.8 m 안에서 약 0.5 cm와 1.3 cm의 혹이 생기고 2.6 m에서 약 8 cm까지 올라갑니다. B-spline의 평균은 첫 1.5 m 동안 0 근처에서 평평하고(이 부분은 논문이 직접 밝힙니다) 2.6 m에서 약 5 cm가 됩니다. 평평한 구간이 바로 local support가 약속한 대로 움직이지 않는 첫 조각입니다.

### 2단계: 학습 데이터 만들기

**전문가 데이터.** 시뮬레이션 환경 10개에서 navigation episode 500개를 기록합니다. 사실적인 Matterport3D 장면 2개와, 터널과 실내 구조로 이루어진 Gazebo world 8개입니다. Planner가 3D path를 배우도록 계단과 높이가 낮은 장애물을 일부러 넣었습니다. 전문가는 PCT-planner입니다. 충돌 없는 3D trajectory를 만드는 고전적인 planner이고, 주행하는 동안 로봇의 depth 영상을 함께 기록합니다.

**Resampling.** Episode 하나에서 학습 쌍을 여러 개 만듭니다. 전문가 path 위에서 임의의 출발 pose와 같은 path의 더 뒤쪽 waypoint를 고르고, 그 사이 구간을 control point 여덟 개짜리 clamped cubic B-spline으로 맞춥니다. 이 control point들이 label입니다. 이렇게 해서 쌍이 몇 개 나오는지, 어떤 방법으로 맞추는지는 논문에 없습니다(least squares로 맞추는 것이 보통이고, 이것은 우리의 해석입니다).

왜 다시 자를까요? 긴 episode 하나에는 "여기서 저기로 가라"는 문제가 많이 들어 있습니다. 이들을 모두 쓰면 시뮬레이션을 새로 돌리지 않고도 network에게 500개보다 훨씬 많은 label을 줄 수 있습니다.

**시뮬레이션 depth를 실제처럼 만들기.** 시뮬레이션의 depth 영상은 완벽하지만 실제 영상은 그렇지 않습니다. 논문은 학습 영상을 두 가지 방식으로 훼손합니다.

- **센서 노이즈.** Intel RealSense D435를 본떠 만들었습니다. 시선 방향 노이즈는 거리의 제곱에 비례해 커집니다. 여기에 무작위 픽셀 누락(확률 0.1), stereo 카메라 한쪽에서만 보여 생기는 왼쪽 가장자리의 가림 띠, 공간적으로 상관된 speckle 노이즈가 더해집니다.
- **지연.** 확률 0.1로 네 장짜리 buffer 전체를 최신 프레임으로 고정하거나, 개별 프레임을 바로 앞 프레임으로 바꿉니다. 계산 지연, 프레임 유실, cold start를 흉내 낸 것입니다.

![Figure 4. Depth 영상 비교. (a) 실제 RealSense 영상에는 들쭉날쭉한 구멍과 노이즈 덩어리가 있습니다. (b) 깨끗한 시뮬레이션 depth는 윤곽이 완벽하게 선명합니다. (c) 같은 시뮬레이션 프레임에 domain randomization을 적용하면 speckle, 가장자리의 구멍, 노이즈 낀 배경이 생깁니다. (c)로 학습했기 때문에 fine-tuning 없이 (a)에서 동작합니다. (논문 그림)](fig8.jpg)

Figure 4를 보면 이 과정이 왜 필요한지 알 수 있습니다. 깨끗한 영상 (b)는 실제 영상 (a)와 전혀 닮지 않았고, 훼손한 영상 (c)에는 같은 종류의 구멍과 speckle이 있습니다.

**계산 자원.** 학습은 데스크톱의 RTX 4080 한 대로 약 5시간 걸립니다.

### 3단계: 관측 encoding

Planning step마다 network는 세 가지를 받습니다.

- **Depth 네 장** D_{t−3} … D_t. 한 장씩 가벼운 ResNet-18을 통과합니다. 장애물 모서리나 계단 턱 같은 세밀한 형상을 살리려고 마지막 layer가 아니라 중간 layer의 feature를 씁니다. Feature map(H × W 칸, D 채널)을 펼쳐 token H × W개로 만듭니다. Token마다 2D 위치 embedding(영상의 어느 위치인지)과 학습되는 시간 embedding(네 장 중 몇 번째인지)을 더합니다.
- **목표** g_t = (x, y, z). 로봇 좌표계로 표현하고, 작은 MLP를 거쳐 token 하나가 됩니다.
- **이전 heading** v_prev. 역시 MLP를 거쳐 "velocity token" 하나가 됩니다. 맨 첫 step에는 이전 계획이 없으므로 학습된 "null" token을 대신 씁니다.

모든 token을 이어 붙여 2-layer Transformer encoder에 넣습니다. 그 출력이 context C_t입니다. H, W와 token 차원 D의 값은 논문에 없습니다.

왜 한 장이 아니라 네 장일까요? 논문이 든 이유는 짧은 과거 기록이 있어야 장면이 어떻게 변하는지 잡을 수 있다는 것입니다.

### 4단계: Control point 생성

**무엇을 생성하는가.** 전문가 control point 여덟 개를 벡터 하나 x_0으로 쌓습니다(8 × 3 = 24개의 숫자). Diffusion model은 context C_t가 주어졌을 때 x_0의 분포를 배웁니다.

**Forward process, Eq. (3).** 깨끗한 벡터에 Gaussian 노이즈 ε을 섞어 학습 샘플을 만듭니다.

```
x_s = α_s · x_0 + σ_s · ε        단, α_s² + σ_s² = 1,   s = 1 … S
```

s는 노이즈 수준입니다. s가 작으면 α가 1에 가까워서 x_s는 거의 깨끗한 control point입니다. s = S에서는 거의 순수한 노이즈입니다.

**Network가 예측하는 것.** 논문은 "v-prediction" 형태를 씁니다. 정답은 다음과 같습니다.

```
v_s = α_s · ε − σ_s · x_0
```

Loss인 Eq. (4)는 이 정답과 network 출력 v̂(x_s, C_t, s) 사이의 제곱 오차이고, 데이터, 노이즈, 노이즈 수준에 대해 평균합니다.

말로 풀면, v는 "더해진 노이즈"와 "깨끗한 정답"을 정해진 비율로 섞은 값입니다. v와 x_s를 알면 깨끗한 control point를 아는 것과 같습니다. x_0 = α_s · x_s − σ_s · v이기 때문입니다(표준 항등식이고 논문에 적혀 있지는 않습니다). ε 대신 v를 예측하는 것은 흔히 쓰는 선택으로, 어떤 노이즈 수준에서도 정답의 크기가 적당하게 유지됩니다.

이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 좌표 하나만 봅시다. x_0 = 1.0 m, ε = −0.5, α = 0.8, σ = 0.6이면 x_s = 0.8 − 0.3 = 0.5이고 v = −0.4 − 0.6 = −1.0입니다. 거꾸로 계산하면 0.8 · 0.5 − 0.6 · (−1.0) = 1.0 m입니다. v를 정확히 맞히는 network는 사실상 깨끗한 control point를 찾아낸 것입니다.

**Denoiser**는 control point 여덟 개의 열을 따라 동작하는 1D U-Net입니다. 노이즈 수준 s를 모든 block에 넣어 주고, cross-attention layer가 context C_t를 읽습니다.

**Sampling.** 실행할 때는 Gaussian 노이즈에서 출발해 역방향 step을 밟아 서로 다른 control point 집합 K개를 병렬로 만듭니다. 논문은 적은 step으로도 되는 빠른 결정론적 solver인 DPM-Solver++를 쓰고, 동작 주파수를 약 8 Hz로 보고합니다. Figure 2에는 "5 denoising steps"라고 그려져 있습니다. 실제 로봇에서는 schedule이 10 step이고 K = 16입니다(자세한 내용은 결과 절에 있습니다). 시뮬레이션에서의 K는 나와 있지 않습니다.

Control point 집합은 Eq. (1)로 곡선이 됩니다. 이 과정은 결정론적이고 계산 비용이 거의 없습니다.

### 5단계: Critic으로 채점

Diffusion sample은 전문가 path처럼 생겼지만 충돌이 없다는 보장은 어디에도 없습니다. 그래서 planner는 여러 개를 생성한 뒤 하나를 고릅니다. Eq. (5)입니다.

```
τ* = 후보 K개 가운데 cost J(τ)가 가장 작은 τ
```

J를 계산하려면 후보 곡선마다 길이 방향으로 같은 간격의 점 M개 x_0 … x_{M−1}을 뽑습니다. 그리고 로봇을 중심으로 한 ESDF 격자 E(·)를 **현재** depth 영상 D_t로 만듭니다. Cost는 세 가지입니다.

**안전, Eq. (6).**

```
J_esdf = ( Σ_j γ^j · max(0, d_safe − E(x_j)) ) / ( Σ_j γ^j )        j = 0 … M−1
```

- `E(x_j)`는 점 j에서 가장 가까운 장애물까지의 거리입니다.
- `d_safe`는 확보하려는 여유 거리입니다. `max(0, d_safe − E)`는 여유가 충분하면 0이고, 장애물에 가까워질수록 선형으로 커집니다.
- `γ`는 0과 1 사이의 discount입니다. 점 j의 가중치가 γ^j이므로 앞쪽 점일수록 크게 반영됩니다.

말로 풀면, "각 점이 여유 거리를 얼마나 침범했는가"를 discount를 걸어 평균한 값입니다. Discount를 두는 이유는 receding horizon입니다. 다음 계획 전에 실제로 주행하는 것은 가까운 구간뿐이므로, 5 m 앞의 침범은 0.5 m 앞의 침범보다 덜 중요합니다.

이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 점 M = 4개, γ = 0.8, d_safe = 0.4 m라고 합시다. 가중치는 1, 0.8, 0.64, 0.512이고 합은 2.952입니다. **첫** 점의 여유가 0.15 m이고 나머지가 안전하면 J_esdf = 0.25 / 2.952 = 0.085입니다. 같은 침범이 **마지막** 점에서 일어나면 J_esdf = 0.25 · 0.512 / 2.952 = 0.043입니다. 가까운 곳의 침범이 약 두 배로 계산됩니다.

**길이와 목표, Eq. (7).**

```
J_len  = Σ_j ‖x_{j+1} − x_j‖          (path 길이)
J_goal = ‖x_{M−1} − g_t‖              (곡선 끝점에서 목표까지의 거리)
```

J_len은 돌아가는 path에 벌점을 줍니다. J_goal은 목표 근처에서 끝나는 곡선을 선호합니다. 둘은 함께 있어야 합니다. 길이만 보면 도중에 멈추는 곡선이 유리해지기 때문입니다.

**합계, Eq. (8).**

```
J = λ1 · J_safe + λ2 · J_len + λ3 · J_goal
```

여기서 J_safe는 Eq. (6)의 J_esdf입니다. 논문이 두 이름을 섞어 씁니다. 가중치 λ는 모두 양수입니다. λ1–λ3, γ, d_safe, M의 값은 논문에 없습니다.

Critic에는 학습되는 parameter가 하나도 없습니다. 바로 지금의 센서 데이터로 계산하므로 벗어날 학습 분포 자체가 없습니다. 저자들이 NavDP의 학습된 critic 대신 이 방식을 택한 근거가 이것입니다.

### 6단계: 실행과 되먹임

선택된 곡선은 tracking controller(실제 로봇에서는 MPC)로 넘어갑니다. 로봇이 앞부분을 주행하고 나면 같은 과정을 다시 시작합니다.

다음 주기로 넘어가는 것이 하나 더 있습니다. **Velocity token**입니다. 기둥 앞에서는 왼쪽으로 지나가도, 오른쪽으로 지나가도 되고, diffusion model은 두 경우를 모두 sampling합니다. Critic이 이번 주기에는 왼쪽을, 다음 주기에는 오른쪽을 고르면 로봇은 좌우로 흔들리다가 결국 기둥에 부딪힙니다. 그래서 매 주기마다 직전에 고른 계획의 heading을 조건으로 넣습니다.

Clamped cubic B-spline에서 곡선의 초기 방향은 Q_1 − Q_0에 비례합니다. Q_0이 원점이므로 다음과 같습니다.

```
v_prev(t) = Q*_1(t−1) / ‖Q*_1(t−1)‖
```

Q*_1(t−1)은 직전 step에서 선택한 계획의 둘째 control point입니다. 말로 풀면 "지난번에는 이 방향으로 출발했다"를 알려 주는 단위 벡터입니다.

학습할 때는 이전 계획이 없으므로 이 token을 전문가 자신의 control point에서 계산합니다(논문은 이를 privileged information이라고 부릅니다). 본문은 그 control point의 index를 2로 적었는데 위 식에서는 1입니다. 우리는 둘 다 "둘째 control point"를 가리킨다고 읽었습니다.

## 예시로 따라가기

**1부. Critic이 고르는 과정.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 복도에서 로봇의 2 m 앞에 기둥이 있고 목표는 5 m 앞에 있습니다. 여유 거리는 d_safe = 0.4 m, discount는 γ = 0.9이고, 곡선마다 점 M = 5개에서 검사하며, 가중치는 λ1 = 20, λ2 = 0.2, λ3 = 1입니다. Diffusion model이 후보 세 개를 만들었습니다.

| 후보 | 점 5개에서의 여유 거리 (m) | 길이, 끝점에서 목표까지 |
|---|---|---|
| A: 왼쪽으로 바짝 붙어 지나감 | 0.8, 0.15, 0.3, 0.6, 0.9 | 5.1 m, 0.2 m |
| B: 왼쪽으로 넓게 돎 | 모두 0.4 이상 | 5.6 m, 0.3 m |
| C: 오른쪽으로 넓게 돌지만 도중에 끝남 | 모두 0.4 이상 | 4.4 m, 1.5 m |

Discount 가중치는 1, 0.9, 0.81, 0.729, 0.656이고 합은 4.095입니다. 후보 A는 점 1에서 여유 거리를 0.25 m, 점 2에서 0.1 m 침범하므로 J_esdf = (0.9 · 0.25 + 0.81 · 0.1) / 4.095 = 0.075입니다.

| 후보 | λ1 · J_safe | λ2 · J_len | λ3 · J_goal | 합계 J |
|---|---|---|---|---|
| A | 1.49 | 1.02 | 0.20 | 2.71 |
| B | 0 | 1.12 | 0.30 | **1.42** |
| C | 0 | 0.88 | 1.50 | 2.38 |

A는 목표까지 가장 곧게 가지만 로봇 가까이에서 여유 거리를 침범합니다. C는 안전하고 짧지만 목표에서 멀리 떨어진 곳에서 끝납니다. 그래서 B가 선택됩니다. 다음 주기에는 velocity token이 "왼쪽으로 출발했다"고 알려 주므로 새 후보들이 왼쪽에 모이고 선택이 흔들리지 않습니다.

이번에는 복도 끝이 가려져서 B의 가장 먼 control point 두 개가 각각 0.3 m씩 틀렸다고 합시다. Convex hull 상한에 따라 곡선 위의 어떤 점도 0.3 m 넘게 움직이지 않습니다. 그리고 local support 덕분에 Q_0–Q_3에만 의존하는 첫 조각은 전혀 움직이지 않습니다. 로봇은 그 첫 조각을 주행하고 다시 계획하며, 그때쯤이면 더 멀리까지 보입니다.

**2부. 논문에 실린 기둥 사례.** Figure 8은 초록 원기둥 앞에서의 연속된 planning step 여섯 번을 보여 줍니다.

![Figure 8. 윗줄은 velocity token이 없는 경우입니다. Sampling된 후보(파랑)가 양쪽으로 퍼지고, 선택된 heading(영상 아래 화살표)이 step마다 바뀌다가 t = 6에서 충돌합니다. 아랫줄은 token이 있는 경우입니다. 후보가 한쪽에 모여 있고 heading이 일정하며 로봇이 무사히 지나갑니다. 오른쪽은 3D 복원 결과이고 청록 선이 로봇의 경로입니다. (논문 그림)](fig3.jpg)

| | Token 없음 | Token 있음 |
|---|---|---|
| Step마다의 후보 | 양쪽을 다 덮는 넓은 부채꼴 | 한쪽에 모인 좁은 다발 |
| t = 1…6의 heading (화살표에서 읽음) | 왼쪽과 직진 사이를 오감 | 거의 일정 |
| 3D 그림에서 로봇의 경로 | 원기둥 쪽으로 다가감 | 매끄러운 S자 하나로 돌아감 |
| 결과 | t = 6에서 충돌 | 안전하게 우회 |

두 줄에서 critic은 똑같습니다. 달라진 것은 critic에게 주어지는 후보입니다. Token이 없으면 주기마다 양쪽으로 갈린 분포에서 독립적으로 뽑게 되고, 주기 하나만 보고 판단하는 critic에게는 한쪽을 계속 고를 이유가 없습니다.

## 결과

**실험 구성.** Benchmark는 InternNav의 point-goal navigation이고 두 묶음으로 이루어집니다. ClutteredEnv는 기하 도형 장애물이 널린 환경으로 2,020 episode, InternScenes는 사실적인 실내 공간으로 4,040 episode입니다. Baseline은 iPlanner(depth), ViPlanner(depth와 semantics), NavDP(waypoint를 출력하고 학습된 critic을 쓰는 diffusion policy)이고, 이들의 수치는 NavDP 논문에서 가져왔습니다. **SR**은 성공률입니다. **SPL** (success weighted by path length)은 짧은 path에 점수를 더 줍니다. 성공한 episode마다 (최단 path 길이 / 실제 주행 길이)를 곱하므로, 최단 길이의 두 배인 path로 성공하면 절반만 인정합니다.

![Figure 5. 두 benchmark 묶음. 왼쪽은 ClutteredEnv로, 구, 원기둥, 상자가 빽빽하게 놓인 평지입니다. 오른쪽은 InternScenes로, 가구가 있는 아파트를 위에서 본 모습입니다. 로봇은 문을 통과하고 가구를 피해 가야 합니다. (논문 그림)](fig9.jpg)

| 방법 | ClutteredEnv SR / SPL | InternScenes SR / SPL |
|---|---|---|
| iPlanner | 84.8 / 83.6 | 48.8 / 46.7 |
| ViPlanner | 72.4 / 72.3 | 54.3 / 52.5 |
| NavDP | 89.8 / **87.7** | 65.7 / 60.7 |
| **SanD-Planner** | **90.1** / 84.0 | **72.0 / 63.7** |

| 방법 | 학습 데이터 | 학습에 쓴 자원 |
|---|---|---|
| iPlanner | Depth 영상 30k장 | RTX 3090 Ti 1대, 약 20시간 |
| ViPlanner | Start–goal 쌍 80k개 | RTX 3090 1대, 약 6시간 |
| NavDP | Trajectory 200k개 | A100 32대, 24시간 |
| **SanD-Planner** | Trajectory 0.5k개 | RTX 4080 1대, 약 5시간 |

논문은 iPlanner와 ViPlanner의 학습 방식이 다르다는 점을 짚습니다. 이 둘은 전문가 trajectory가 아니라 sampling한 영상에서 미분 가능한 cost map을 통해 배웁니다. 그래서 직접 비교할 대상은 NavDP입니다.

**표현 방식이 정말 중요한가?** 파이프라인은 같고 출력은 모두 점 여덟 개이며, 묶음마다 장면 두 개의 평균입니다.

| 출력 표현 | ClutteredEnv SR / SPL | InternScenes SR / SPL |
|---|---|---|
| Waypoint (0.2 m 간격, 1.4 m 앞까지) | 75.5 / 65.8 | 75.5 / 67.8 |
| Interpolating cubic spline (약 6 m) | 75.0 / 70.6 | 72.0 / 65.8 |
| **B-spline** (약 6 m) | **93.0 / 83.8** | **83.5 / 72.1** |

![Figure 6. 같은 start와 goal에 대해 sampling한 후보 10개를 카메라 시점과 위에서 본 시점(검은 패널)으로 나타낸 그림. 오른쪽 위는 start와 goal이 표시된 장면입니다. Waypoint(왼쪽 위)는 짧고 뒤엉켜 있습니다. Cubic spline(왼쪽 아래)은 멀리까지 뻗지만 로봇 근처에서부터 넓게 퍼집니다. B-spline(오른쪽 아래)은 좁고 매끄러운 다발을 이룹니다. (논문 그림)](fig4.jpg)

Figure 6은 Figure 3과 같은 비교를 실제 network 출력으로 한 것입니다. 위에서 본 그림에서 cubic spline 후보들은 path 중간쯤에서 이미 방 폭만큼 벌어져 있고, B-spline 후보들은 하나의 띠 안에 머뭅니다.

**Velocity token이 중요한가?** ClutteredEnv 장면 두 개의 결과입니다.

| 장면 | SR, token 없음 → 있음 | SPL, token 없음 → 있음 |
|---|---|---|
| Scene 1 | 79.0 → 87.0 | 0.73 → 0.78 |
| Scene 2 | 93.0 → 99.0 | 0.86 → 0.89 |
| 평균 | 86.0 → 93.0 | 0.80 → 0.84 |

(논문의 이 표에서는 SPL이 소수로 적혀 있고, 다른 곳에서는 퍼센트입니다.)

**데이터는 얼마나 필요한가?** ClutteredEnv에서 500 episode의 일부만으로 학습한 결과입니다.

| Episode 수 | SR | SPL |
|---|---|---|
| 50 (10%) | 55.5% | 49.6% |
| 150 (30%) | 58% (막대 위 숫자) | 51.7% |
| 250 (50%) | 65.0% | 56.9% |
| 400 (80%) | 76% (막대 위 숫자) | 71.2% |
| 500 (100%) | 86% (막대 위 숫자) | 78.9% |

![Figure 7. 학습 episode 수에 따른 성공률(진한 파랑)과 SPL(옅은 파랑). 둘 다 꾸준히 오르고, 500개에서도 아직 평평해지지 않았습니다. (논문 그림)](fig5.jpg)

이 숫자들은 이렇게 읽습니다.

- **NavDP와의 비교는 압승이 아니라 동급입니다.** SR은 ClutteredEnv에서 0.3%p, InternScenes에서 6.3%p 높습니다. SPL은 InternScenes에서 3.0%p 높지만 ClutteredEnv에서는 3.7%p 낮습니다. 성립하는 주장은 "trajectory를 400분의 1만 쓰고 같은 수준에 도달했다"입니다.
- **ClutteredEnv에서 SPL이 낮은 이유.** 저자들은 두 가지를 듭니다. B-spline이 더 안전하지만 보수적으로 돌아가는 쪽으로 기운다는 것, 그리고 Figure 7에서 SPL이 아직 오르는 중이므로 이 차이는 데이터가 적어서 생긴다는 것입니다.
- **B-spline은 SR을 8–17.5%p 올립니다.** 나머지 두 표현 중 더 나은 쪽과 비교한 값이고, network와 데이터는 같습니다. 이 논문에서 가장 깔끔한 결과입니다.
- **Horizon만 길다고 되는 것은 아닙니다.** Cubic spline도 약 6 m 앞까지 보지만 SR은 waypoint보다 나을 것이 없습니다(ClutteredEnv에서 75.0 대 75.5, InternScenes에서 72.0 대 75.5). SPL만 ClutteredEnv에서 앞섭니다(70.6 대 65.8). 이곳은 episode 길이가 20 m를 넘어서 근시안적인 waypoint가 돌아가기 때문입니다. 나머지에 대해 저자들은 곡선 전체가 묶여 있다는 점을 원인으로 듭니다. 가려진 먼 영역의 오차가 가까운 구간까지 거슬러 올라온다는 것입니다.
- **적은 데이터로는 "부딪히지 않는 법"을, 더 많은 데이터로는 "돌아가지 않는 법"을 배웁니다.** 데이터가 늘어나는 동안 SPL은 49.6%에서 78.9%로 오릅니다. 논문은 250 episode로 최고 SR의 76%를 회복한다고 적었는데, 이를 역산하면 최고 SR은 약 85.5%이고 막대 위의 86과 맞습니다.
- **Velocity token은 7%p를 더합니다.** Token이 없을 때의 실패는 기둥처럼 대칭인 장애물 주변에 몰려 있습니다. "Token 있음"의 평균(93.0, 0.84)이 표현 방식 표의 B-spline 행(93.0, 83.8)과 같으므로, 두 ablation은 같은 장면 두 개를 썼을 가능성이 큽니다(우리의 해석).
- **Semantics가 오히려 해가 될 수 있습니다.** ViPlanner는 InternScenes에서 iPlanner보다 5.5%p 높지만, 기본 도형에 semantic class가 없는 ClutteredEnv에서는 12.4%p 낮습니다. SanD-Planner는 depth만으로 두 묶음 모두에서 ViPlanner를 앞섭니다.

**실제 로봇.** RealSense D435(IR-pass filter 장착)를 단 Unitree Go2에서 zero-shot으로 동작합니다. 유선으로 연결한 RTX 4090 노트북에서 약 10 Hz로 실행합니다. 주기마다 후보를 K = 16개 뽑습니다. 시간을 아끼려고 warm-start를 씁니다. 이전 해를 출발점으로 삼고 denoising의 뒷부분만, 즉 10 step 중 6번째 step부터 실행합니다. 그러면 다섯 step이 남는데, Figure 2의 "5 denoising steps"와 맞습니다(우리의 해석). 선택한 path는 로봇에 탑재된 MPC controller가 추종합니다.

![Figure 1. 실제 환경 주행. 위: Go2가 스펀지 블록과 고깔 사이를 빠져나가고, 블록으로 만든 낮은 다리 밑을 통과합니다. 아래: 여유 공간이 좁은 사무실, 계단, 좁은 실외 통로입니다. (논문 그림)](fig6.jpg)

![Figure 9. 처음 보는 환경 네 곳. 어두운 좁은 실외 통로, 계단, 앞을 막고 선 사람, 실험실입니다. 작은 삽입 그림은 planner가 보는 depth 영상, sampling된 후보(회색), 선택된 후보(초록)를 보여 줍니다. 청록 화살표는 로봇이 그다음에 가는 방향입니다. (논문 그림)](fig10.jpg)

실제 환경 그림 가운데 Figure 9가 가장 많은 것을 알려 줍니다. 삽입 그림에 실제 depth 입력이 나오는데, Figure 4(a)만큼 거칠고 그 위에 후보 다발이 그려져 있습니다. 실험은 좁은 미로, 물건이 많은 사무실, 조명이 변하는 실외, 보행자, 계단을 포함합니다. 어느 실험에도 성공률, 시행 횟수, 실패 사례는 보고되지 않았습니다.

## 한계

- **Depth만 씁니다.** 작거나 가늘거나 빛을 반사하는 물체는 센서가 잘 잡지 못합니다. 저자들도 이 점을 밝혔습니다.
- **Critic은 현재 프레임만 봅니다.** ESDF를 현재 depth 영상으로 만들기 때문에, 시야에서 벗어난 장애물은 안전 검사에서 없는 것이 됩니다.
- **순위를 매길 뿐 보장하지는 않습니다.** Critic은 후보 K개 중 가장 나은 것을 고릅니다. 모든 후보가 여유 거리를 침범하더라도 그중 덜 나쁜 것이 선택되고, 논문에는 이때의 대비책이 없습니다. 이 부분은 우리가 관찰한 것입니다.
- **Critic 자체는 ablation이 없습니다.** 학습된 critic을 쓴 경우, critic이 없는 경우, K나 가중치를 바꾼 경우의 실험이 없습니다. 수식 기반 critic이 학습된 critic보다 강인하다는 주장은 논리로만 제시되었고 측정되지는 않았습니다.
- **Benchmark는 정적입니다.** 초록은 동적 환경을 언급하지만, 보행자는 실제 환경 시연에만 등장하고 그 시연에는 성공률이 없습니다.
- **Baseline 수치는 다른 논문에서 옮겨 온 값입니다.** SanD-Planner는 자체 환경 10개에서 학습했으므로 방법마다 학습 분포가 다릅니다.
- **전체 모델의 ClutteredEnv 점수가 세 가지입니다.** Table I은 2,020 episode 전체에서 SR 90.1% / SPL 84.0%를, 장면 두 개짜리 ablation은 93.0% / 83.8%를 보고하고, 데이터 규모 실험은 500 episode를 모두 썼을 때 약 86% / 78.9%로 끝납니다. 데이터 규모 실험이 어떤 장면을 썼는지는 논문에 없습니다.
- **Ablation 규모가 작습니다.** 표현 방식과 token ablation은 묶음마다 장면 두 개만 쓰고, 장면당 episode 수는 나와 있지 않습니다.
- **빠진 설정값이 많습니다.** Critic 가중치, γ, d_safe, M, 시뮬레이션에서의 K와 diffusion step 수, network 크기가 주어지지 않았습니다. 코드가 공개되기 전에 재구현하려면 이 값들을 직접 조정해야 합니다.
- **Velocity token은 학습과 실행 조건이 다릅니다.** 학습할 때는 전문가의 control point에서 나오고, 실행할 때는 planner가 직전에 스스로 고른 계획에서 나옵니다.

## 궁금할 만한 질문

**Q. Waypoint 여덟 개의 간격을 넓혀서 6 m 앞까지 보게 하면 되지 않나요?**
그러면 점 사이가 약 0.85 m가 되고, 그 사이를 무언가로 이어야 합니다. Interpolating spline으로 이으면 ablation의 "cubic spline" 변형이 되는데, ClutteredEnv에서 SR이 75.0%로 B-spline의 93.0%에 못 미쳤습니다. 직선으로 이으면 path가 꺾이고 매끄러움을 다시 데이터에 맡기게 됩니다. 논문의 요점은 점을 어떻게 잇느냐가 중요하다는 것입니다.

**Q. 두 spline 모두 매끄럽고 6 m를 봅니다. 17.5%p 차이는 실제로 어디서 나오나요?**
먼 곳의 오차가 어떻게 처리되느냐에서 나옵니다. Interpolating spline에서는 모든 점이 모든 조각에 영향을 주고 점 사이에서 곡선이 튀어 나갈 수 있어서, 가려진 영역에 대한 잘못된 추측이 로봇이 곧 주행할 구간을 흔듭니다. B-spline에서는 그 추측이 마지막 조각들에만 머물고 Eq. (2)의 상한을 넘지 않습니다. Figure 3(b)와 Figure 6이 이 효과를 보여 주고 ablation 표가 숫자로 확인합니다. 다만 local support의 효과와 convex hull 상한의 효과를 따로 분리한 실험은 없습니다.

**Q. Convex hull 성질이 있으면 path가 충돌하지 않나요?**
아닙니다. Eq. (2)는 control point가 틀렸을 때 곡선이 얼마나 움직이는지의 상한일 뿐이고 장애물에 대해서는 아무 말도 하지 않습니다. 안전은 오직 critic에서 나오며, critic은 후보의 순위를 매길 뿐 안전을 증명하지 않습니다. (고전적인 B-spline planner는 control point 네 개씩의 hull을 자유 공간 안에 두는 방식으로 convex hull을 충돌 검사에 쓰기도 합니다. 이 논문은 그렇게 하지 않습니다.)

**Q. "500개 대 200,000개"는 공정한 비교인가요?**
부분적으로만 그렇습니다. Episode 500개를 여러 sub-trajectory로 자르기 때문에 학습 쌍의 수는 500보다 훨씬 많고, 논문은 그 수와 전체 주행 거리를 밝히지 않았습니다. Baseline들은 다른 데이터로 학습했고 점수는 NavDP 논문에서 옮겨 온 값입니다. 확실한 것은 같은 benchmark에서 비슷한 점수가 나왔고, 한쪽은 일반 소비자용 GPU 한 대로 약 5시간, 다른 쪽은 A100 32대로 하루가 걸렸다는 점입니다.

**Q. Velocity token과 warm start는 둘 다 이전 계획을 씁니다. 같은 것인가요?**
아닙니다. Velocity token은 network의 입력입니다. 직전에 선택한 곡선의 heading을 나타내는 단위 벡터 하나입니다. Warm start는 실제 로봇에서 쓰는 sampling 기법으로, 순수한 노이즈가 아니라 이전 해에서 denoising을 시작합니다. 둘 다 새 후보를 이전 계획 쪽으로 끌어당깁니다. Ablation은 token에 대해서만(시뮬레이션에서) 했고, 시뮬레이션에서도 warm start를 쓰는지는 논문에 없습니다.

**Q. 직접 돌려 보려면 무엇이 필요한가요?**
Depth 카메라, 매 step 로봇 좌표계로 표현한 목표(목표를 갱신하려면 odometry가 필요한데 논문은 이 부분을 설명하지 않습니다), tracking controller, 그리고 GPU가 필요합니다. 논문은 시뮬레이션 설정에서 약 8 Hz, RTX 4090 노트북에서 warm start를 써서 약 10 Hz를 보고합니다. 학습에는 시뮬레이션의 전문가 planner와 RTX 4080 한 대로 약 5시간이 필요합니다. 코드, 데이터, 모델은 공개를 약속했지만 아직 나오지 않았고, critic의 parameter는 직접 조정해야 합니다.

## 실전 관점

**주차 스택에서의 위치.** 구조는 generate-and-select입니다. 학습한 모델이 후보를 제안하고, 사람이 설계한 기하 cost가 결정합니다. Network가 sampling 분포를 만들고 sampling-based planner가 검사를 맡는 committed trajectory distribution planner(IROS 2023) 같은 learned sampling framework와 가까운 구조입니다. 여기서 새로운 것은 표현에 관한 교훈입니다. 다른 것은 그대로 두고 출력만 waypoint에서 B-spline control point로 바꿨더니 성공률이 8–17.5%p 올랐습니다. ESDF critic은 차량에서 오히려 더 쉽습니다. LiDAR나 AVM으로 만든 occupancy grid에서 거리장을 바로 얻을 수 있어서 전방 depth 영상 한 장으로 거리장을 만들 필요가 없고, 카메라 시야에서 벗어난 장애물도 grid에 남습니다.

**실제 차에서 문제가 될 부분.**

- **곡률.** Cubic B-spline은 매끄럽지만 곡률에는 아무 제한이 없습니다. 차는 곡률이 1/R_min 이하여야 하고, TargetTree-RRT\*처럼 continuous-curvature 주차를 하려면 곡률 변화율에도 한계가 있어야 합니다. 사족 로봇은 제자리에서 돌 수 있지만 차는 그럴 수 없습니다.
- **기어 전환.** 전진과 후진을 오가는 주차 기동에는 cusp가 있습니다. Clamped B-spline 하나로는 cusp를 표현할 수 없으므로, 전진 또는 후진 구간마다 spline을 따로 두고 기어 flag를 붙여야 합니다.
- **최종 정확도.** 여기서 성공은 목표 지점에 도달하는 것입니다. 주차는 칸 안의 pose를 cm 단위로 맞춰야 하는데, sampling한 곡선의 마지막 control point가 저절로 그 자리에 놓이지는 않습니다.
- **엄격한 안전 보장이 없습니다.** Critic은 위험을 낮출 뿐 아무것도 증명하지 않습니다. 뒤에 fallback planner를 두어야 합니다.
- **계산 자원.** 보고된 8–10 Hz는 RTX 4080/4090급 GPU에서 나온 값입니다. Embedded 컴퓨터에서 잰 시간은 논문에 없습니다.

**일주일 안에 해 볼 실험.** 시뮬레이션에서 기존 주차 planner로 주차 episode 500개를 만듭니다. 전진 또는 후진 구간마다 B-spline control point 여덟 개로 맞추고, bird's-eye occupancy 영상과 주차 칸 pose를 조건으로 하는 작은 diffusion model을 학습합니다. 그런 다음 논문의 표현 방식 ablation을 주차 환경에서 반복합니다. Waypoint와 B-spline control point를 비교하고, critic은 occupancy grid 위의 ESDF cost에 곡률 벌점을 더한 것을 씁니다. 차이가 8–17%p에 가깝게 나온다면 그것만으로도 알아 둘 가치가 있습니다.

**논문 아이디어.** Nonholonomic 버전을 만드는 것입니다. 구간별 B-spline control point 위에서 diffusion을 하고 기어 token을 추가하며, critic은 control polygon으로 곡률의 한계를 잡습니다(convex hull 성질을 쓰면 보수적인 한계를 얻을 수 있습니다). 또 하나는 learned sampling 연구와 이어지는 방향입니다. Diffusion sample을 최종 path로 쓰지 않고 RRT\*의 sampling 분포로 쓰면, 학습만으로 만든 planner에는 없는 보장을 되찾을 수 있습니다. Velocity token 아이디어는 그대로 가져올 만합니다. 생성 모델에 직전 선택을 조건으로 주어, 연속된 계획이 기둥 앞에서 좌우로 뒤바뀌지 않게 하는 방법입니다.

## 용어 정리

- **Clamped cubic B-spline**: control point로 정의하는 C² 연속 곡선으로, 첫 control point에서 정확히 시작해 마지막 control point에서 정확히 끝납니다.
- **Local support**: B-spline의 각 조각이 이웃한 control point 몇 개(cubic이면 네 개)에만 의존하는 성질. 국소적인 오차가 국소에 머뭅니다.
- **Convex hull property**: 곡선이 control point들의 convex hull 안에 놓이는 성질. Control point의 오차가 곡선 오차의 상한이 됩니다.
- **Interpolating cubic spline**: 주어진 모든 점을 지나는 곡선. 점 하나가 바뀌면 곡선 전체가 영향을 받습니다.
- **Diffusion policy**: 관측을 조건으로 노이즈를 반복해서 걷어 내어 action이나 path를 만드는 생성 모델.
- **v-prediction**: diffusion model을 학습하는 방식의 하나로, network가 더해진 노이즈와 깨끗한 샘플을 정해진 비율로 섞은 값을 예측합니다.
- **ESDF**: 칸마다 가장 가까운 장애물 표면까지의 부호 있는 거리를 저장한 격자.
- **SPL**: success weighted by path length. Path가 최단 경로보다 길수록 성공을 깎아서 계산한 지표.
- **Velocity token**: 직전에 선택한 계획의 heading. 연속된 계획이 일관되도록 생성 모델에 조건으로 넣습니다.
