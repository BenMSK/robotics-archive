> **TL;DR** ConsistencyPlanner는 decoder에 **consistency model**을 쓴 학습 기반 주행 planner입니다. Consistency model은 diffusion 계열의 생성 모델인데, network를 한 번만 호출해 noise에서 trajectory를 바로 만듭니다. Waymax 시뮬레이터에서 같은 구조의 10 step diffusion 버전과 같은 수준의 안전 성능(충돌률 2.77% 대 2.76%)을 122 ms가 아닌 15 ms에 냅니다. 비교표에서 충돌률이 가장 낮지만, 그 대신 경로 진행률은 낮습니다.

| 한눈에 보기 | |
|---|---|
| **과제** | 도심 주행의 closed-loop planning. 0.1 s tick마다 ego 차량의 미래 waypoint를 만듭니다 |
| **입력 → 출력** | 직사각형 token 최대 188개(도로, 경로, 차량, ego) + 경로 점 20개 + Gaussian noise sample 하나 → 미래 waypoint, network 호출 한 번 |
| **핵심 아이디어** | PlanT 방식의 scene encoder는 그대로 두고 decoder를 consistency model로 학습해, diffusion이 10번 호출할 것을 1번으로 줄입니다 |
| **실험 환경** | Waymo Open Motion Dataset v1.1.0 기반 Waymax 시뮬레이터(검증 시나리오 44,096개, 다른 agent는 IDM). 시뮬레이션뿐입니다 |
| **대표 결과** | 10 step diffusion 버전과 같은 안전 성능(CR 2.77% 대 2.76%)을 15 ms 대 122 ms에 달성. 표에서 CR이 가장 낮지만 PR 93.72는 PlanT와 LatentDriver보다 낮습니다 |
| **코드** | 논문에 언급이 없습니다 |

## 왜 이 논문인가

Diffusion planner의 장점은 여러 주행 선택지를 한꺼번에 표현할 수 있다는 것입니다. 양보할지 먼저 갈지, 왼쪽으로 피할지 오른쪽으로 피할지 같은 선택입니다. 문제는 속도입니다. Trajectory 하나를 만들려면 network를 여러 번 통과해야 하고, 빠른 solver를 써도 열 번쯤 됩니다. 인식까지 함께 돌리는 차량 탑재 컴퓨터에서 plan 하나에 열 번은 실제로 부담이 되는 비용입니다.

이 논문의 질문은 좁고 실용적입니다. Diffusion 계열 모델은 그대로 두고 반복만 없앨 수 있을까? 답은 표의 한 줄에 있습니다. 같은 안전 성능에서 122 ms가 15 ms로 줄어듭니다. 학습한 분포에서 뽑은 sample을 sampling-based planner에 넣는 팀 입장에서는, sample 하나의 비용이 8분의 1이 되면 한 planning 주기에 넣을 수 있는 sample 수가 달라집니다. 요즘의 "장면을 token으로 만들고 action을 decoding하는" planner가 어떻게 구성되는지 짧게 익히기에도 좋은 논문입니다.

짧은 논문이고 빈 곳이 있으며, 이 글에서 그 부분을 표시해 두었습니다. 완성된 multi-modal planner를 기대하기보다 구조와 깔끔한 ablation 하나를 보려고 읽는 논문입니다.

## 먼저 알아둘 것

- **Closed-loop 평가.** Planner의 출력을 시뮬레이터에서 실제로 실행하고, 세상이 한 step 진행된 뒤 planner를 다시 호출합니다. 오차가 누적되고 다른 차도 반응합니다. 예측한 trajectory를 기록된 trajectory와 비교만 하는 open-loop 평가보다 어렵고 더 정직한 평가입니다.
- **Behavior cloning (행동 복제, BC)과 mode 평균화.** BC는 장면을 입력으로, 전문가의 trajectory를 정답으로 두는 지도학습입니다. 운전자 절반이 장애물을 왼쪽으로, 절반이 오른쪽으로 피한다면 trajectory를 하나만 출력하는 network는 그 평균을 배우고, 평균은 장애물 정면을 향합니다.
- **Diffusion model.** Noise를 제거하도록 학습한 생성 모델입니다. Sample을 만들 때는 순수한 Gaussian noise에서 시작해 한 step씩 noise를 걷어 내며, step마다 network를 호출합니다. DPM-Solver 같은 solver를 쓰면 수백 step이 10 step 정도로 줄어듭니다. 시작 noise가 무작위이므로 뽑을 때마다 다른 mode에 도달할 수 있습니다.
- **Noise 수준 t.** 이 계열 모델에서 noise가 섞인 sample은 단순히 `a_t = a + t·z`입니다. 깨끗한 action a에 Gaussian noise z를 t배 해서 더한 것입니다. t가 작으면(0.002) action이 거의 그대로이고, t가 크면(80) 완전히 묻힙니다. 학습에 쓰는 t 값의 목록을 **noise schedule**이라고 합니다.
- **Consistency model.** 같은 계열의 생성 모델이지만 학습 목표가 다릅니다. **어느** noise 수준에서 시작하든 깨끗한 sample을 바로 출력하도록 학습합니다. 그래서 sampling은 순수한 noise에 network를 한 번 적용하는 것으로 끝납니다.
- **Token과 attention.** 장면을 작은 벡터(token)의 목록으로 바꿉니다. 차선 조각 하나, 차량 한 대가 각각 token 하나입니다. Attention layer에서는 모든 token이 다른 모든 token을 참조할 수 있습니다. **Cross-attention**은 한 목록(여기서는 action)이 다른 목록(장면)에 질의하는 연산입니다.

## 문제

| 접근 | 작동 방식 | 한계 |
|---|---|---|
| 규칙 기반 planner (Apollo) | 사람이 직접 짠 로직 | 해석하기는 쉽지만 규칙이 다루지 않는 상황에 약합니다 |
| 출력이 하나인 BC (PlanT) | Network가 trajectory 하나를 회귀 | 여러 주행 mode의 평균을 내고, 사람의 다양한 선택을 담는다는 보장이 없습니다 |
| 생성형 planner (LatentDriver, Diffusion Planner) | Trajectory의 분포를 모델링 | Multi-modality는 잘 다루지만 sampling이 느립니다 |

논문이 겨냥하는 것은 세 번째 줄입니다. Diffusion Planner는 nuPlan benchmark에서 성능이 좋지만 plan 하나마다 denoising을 여러 번 거쳐야 합니다. LatentDriver는 autoregressive world model에서 가설을 뽑는데 이 역시 무겁습니다. 논문도 이 충돌을 직접 언급합니다. 이런 모델은 다양한 trajectory를 더 잘 만들지만 지연 시간이 실제 주행 스택에 맞지 않는다는 것입니다.

숫자로 보면 이렇습니다(우리의 해석). 이 논문이 쓰는 시뮬레이터 Waymax는 10 Hz로 진행하므로 planner에 주어진 시간은 tick당 100 ms입니다. 논문의 diffusion 버전은 122 ms가 걸려 이 시간을 넘깁니다. 1 step 버전은 15 ms입니다.

## 핵심 아이디어

다른 방법들이 이미 쓰는 encoder는 그대로 두고, decoder를 **consistency model**로 학습합니다.

Diffusion model은 noise를 조금씩 제거하도록 배웁니다. 그래서 sampling은 순수한 noise에서 깨끗한 trajectory까지 긴 계단을 한 칸씩 내려가는 과정입니다. Consistency model은 계단의 어느 지점에서든 맨 아래로 바로 가는 함수를 배웁니다. 같은 trajectory에 noise를 얼마나 섞었든 모두 같은 깨끗한 trajectory로 가야 한다는 조건이 이름에 들어 있는 "consistency"입니다. 실행할 때는 noise를 한 번 뽑고 network를 한 번 호출합니다.

**비유.** Diffusion model은 계단만 있는 건물입니다. 10층에서 1층으로 가려면 한 층씩 걸어 내려가야 합니다. Consistency model은 어느 층에서 타든 1층까지 한 번에 가는 엘리베이터입니다. 도착하는 곳은 같습니다. 엘리베이터는 만들기가 더 어렵고 그것이 곧 학습의 어려움이지만, 한 번 타는 비용은 훨씬 적습니다.

두 번째 기여는 그보다 작은 decoder 설계입니다. 모든 입력을 이어 붙여 MLP에 넣는 단순한 구조 대신, Transformer block이 attention으로 장면, 경로, noise가 섞인 action을 합칩니다.

| | Diffusion decoder | Consistency decoder (이 논문) |
|---|---|---|
| Plan 하나당 network 호출 | 10번 (DPM-Solver) | 1번 |
| 추론 시간 | 122 ms | 15 ms |
| 충돌률 | 2.76% | 2.77% |
| 도로 이탈률 | 2.07% | 2.09% |

## 작동 방식

```flow
1. 장면을 token으로 | 도로, 경로, 주변 차량, ego 차량을 ego 좌표계의 직사각형으로 바꿉니다.
2. 장면 encoding | BERT 방식 encoder가 token들을 scene embedding 하나로 만듭니다.
3. 조건 만들기 | 경로 점들을 MLP-Mixer에 통과시킨 뒤 noise 수준 embedding과 더합니다.
4. Decoder block 실행 | Transformer block 세 개가 self-attention, AdaLN, 장면에 대한 cross-attention으로 noise 섞인 action token을 갱신합니다.
5. 출력 만들기 | 최종 action은 noise 섞인 입력과 network 예측의 가중합입니다.
6. Noise를 더한 전문가 action으로 학습 | 전문가 action에 40단계 schedule의 noise를 더하고, L1 loss로 원래 action을 맞히게 합니다.
7. 주행 | 0.1 s tick마다 noise를 한 번 뽑고, network를 한 번 호출하고, 실행하고, 반복합니다.
```

![Figure 1. 모델 전체 구조. 왼쪽(주황색 상자): 시야 안의 장면을 token으로 만들고 encoding합니다. 가운데: consistency decoder는 fusion condition(경로 + timestep), scene feature, noise가 섞인 action token 세 가지를 입력으로 받아 최종 action을 출력합니다. 오른쪽(회색 상자): Transformer block 하나의 내부이고 아래에서 위로 읽습니다. 세 부분은 아래 단계에서 하나씩 확대해 봅니다. (논문 그림)](fig1.jpg)

### 1단계: 장면을 token으로

**입력**은 현재 tick의 시뮬레이터 상태이고, **출력**은 숫자 여섯 개짜리 token의 짧은 목록입니다. **이유**는 원래 장면에 촘촘한 차선 polyline과 관계없는 물체가 많기 때문입니다. Transformer encoder가 다루기 좋은 것은 짧고 형식이 균일한 목록입니다.

모든 요소를 ego 차량 좌표계로, 크기가 w_f × h_f인 정해진 시야(field of view, FOV) 안에서 표현합니다(값은 EasyChauffeur를 따른다고만 하고 논문에 다시 적지 않습니다). 요소 하나는 숫자 여섯 개가 됩니다.

| 요소 | 개수 | 숫자 여섯 개 |
|---|---|---|
| 도로 조각 | 40 | x, y, w, h, ψ, id (폭은 0.5 m로 고정) |
| 경로 조각 | 20 | x, y, w, h, ψ, id (폭은 ego 차폭) |
| 주변 차량 | 최대 127 | x, y, w, h, ψ, 속도 |
| Ego 차량 | 1 | 주변 차량과 같음 |

x, y는 방향이 있는 직사각형의 중심, w와 h는 크기, ψ는 heading입니다. 도로와 경로의 polyline은 먼저 Ramer–Douglas–Peucker 알고리즘으로 단순화합니다. 촘촘한 점들의 연결을 몇 개의 직선 조각으로 바꾸는 알고리즘이고, 어떤 점을 뺐을 때 선이 허용 오차보다 많이 움직이는 경우에만 그 점을 남깁니다. 그다음 조각 하나하나를 직사각형으로 저장합니다. Token이 어떤 종류의 요소인지는 type 표시로 encoder에 알려 줍니다. 이렇게 해서 장면 전체가 최대 40 + 20 + 127 + 1 = 188개의 token이 됩니다.

![Figure 1의 왼쪽 부분을 확대한 것. 위: 원래 장면이고 ego 차량(파랑) 주위에 FOV 상자가 있습니다. 가운데: token으로 만든 뒤의 모습으로, 도로 경계는 회색 선분, 경로는 이어진 주황색 직사각형, 주변 차량은 초록색 상자입니다. 아래: token들이 scene encoder로 들어갑니다. (논문 그림)](fig4.jpg)

위 그림의 가운데 칸을 보면 교차로에서 남은 것이 얼마 없습니다. 회색 도로 경계 조각 몇 개, 파란 ego 차량에서 뻗어 나가는 주황색 경로, 초록색 차량 몇 대가 전부입니다. Planner가 보는 것은 이것뿐입니다.

### 2단계: 장면 encoding

**입력**은 token 목록과 class token이고, **출력**은 scene embedding 하나입니다.

BERT 기반 Transformer encoder가 token들을 class token과 함께 처리해 압축된 scene embedding을 돌려줍니다. PlanT와 EasyChauffeur-PPO도 같은 encoder를 씁니다(논문이 둘 다 그렇다고 밝힙니다). 그래서 이 둘과의 결과 차이는 인식 쪽이 아니라 decoder와 학습 방법에서 나옵니다.

### 3단계: 조건 만들기

**입력**은 경로 점 20개와 현재 noise 수준 t이고, **출력**은 벡터 하나, 곧 **fusion condition**입니다. **이유**는 decoder가 차가 어디로 가야 하는지와 입력에 noise가 얼마나 섞였는지를 알아야 하기 때문입니다.

![Figure 1의 가운데 부분을 확대한 것. 아래에서부터 읽습니다. "Route pos"와 "Timestep"을 각각 encoding해 더하면(⊕) Fusion Cond가 됩니다. "Noise Action"은 encoding되어 Action Token이 됩니다. 이 둘이 encoder에서 온 Scene Feature와 함께 N번 쌓인 Transformer block에 들어갑니다. 맨 위에서는 Motion Planning Module(Norm → Scale & Shift → FNN, Fusion Cond가 조절)이 Final Action을 만듭니다. (논문 그림)](fig5.jpg)

경로는 1단계의 경로 직사각형 20개와 별도로 한 번 더 입력됩니다. 이번에는 기록된 trajectory를 downsampling한 점 20개 (x, y, ψ)입니다. 여러 층의 MLP-Mixer가 이 20 × D 크기의 숫자 표를 처리합니다.

```
S ← S + MLP(Sᵀ)ᵀ       점 20개 방향으로 섞기
S ← S + MLP(S)         점마다 feature 방향으로 섞기
```

첫 줄의 전치는 행과 열을 맞바꾸는 것입니다. 그래서 같은 종류의 작은 network를 한 번은 점들에 걸쳐, 한 번은 feature들에 걸쳐 적용하게 됩니다. 줄마다 결과를 입력에 더합니다(residual connection). 말로 풀면, attention 없이 싸게 각 경로 점이 다른 점들의 정보를 받는 구조입니다. 논문은 이 모듈의 encoding 차원을 32와 64로 적습니다.

Noise 수준 t는 sinusoidal frequency embedding(차원 256, 최대 주기 10000)으로 벡터가 됩니다. 두 벡터를 더합니다.

```
cond = t_emb + S_route
```

경로에 이렇게 큰 역할을 주는 설계는 Diffusion Planner를 따른 것입니다.

### 4단계: Decoder block 실행

**입력**은 action token(noise 섞인 waypoint를 encoding한 것), scene embedding, fusion condition이고, **출력**은 갱신된 action token입니다.

Decoder는 block N = 3개, attention head 4개, latent 폭 256입니다.

![Figure 1의 오른쪽 부분을 확대한 것. Transformer block 하나이고 아래에서 위로 읽습니다. Action Token이 Norm, Scale & Shift, Self Attention, Shift를 거쳐 Add & Norm으로 가고, 이어서 Scale & Shift, FNN, Shift, Add & Norm을 지나, 마지막으로 Cross Attention에 들어갑니다. 여기서 action token이 query Q이고 Scene Feature(왼쪽 빨간 선)가 key와 value K, V입니다. Fusion Cond(오른쪽)는 모든 Scale & Shift와 Shift 상자로 들어갑니다. (논문 그림)](fig6.jpg)

위 그림에는 세 가지 장치가 들어 있습니다.

- Action token끼리의 **self-attention**. Waypoint들이 서로 어긋나지 않게 합니다.
- **AdaLN-Zero**(분홍색 "Scale & Shift" 상자). Fusion condition이 normalization layer마다 scale과 shift를 예측합니다. 경로와 noise 수준은 이 값을 통해 block에 영향을 줍니다. "Zero"는 처음에 block이 입력을 그대로 내보내도록 이 layer들을 초기화한다는 뜻이고, 논문이 기반으로 삼은 Diffusion Transformer에서 온 기법입니다.
- Action token을 query로, scene embedding을 key와 value로 쓰는 **cross-attention**.

```
a_emb = CrossAttn(query = a_emb, key = value = scene_emb)
```

쉽게 말해 waypoint 하나하나가 장면에 "내 주변에 무엇이 있는가?"를 묻고, 그 답으로 자기 값을 갱신합니다.

마지막 block 뒤에서는 "motion planning module"(가운데 그림의 맨 위)이 action을 만듭니다.

```
β, γ    = MLP(cond)
a_final = FFN( β · LayerNorm(a_emb) + γ )
```

β는 scale, γ는 shift이고 둘 다 fusion condition에서 계산합니다. 숫자로 한 줄만 보면(지어낸 숫자), normalize된 feature 0.8에 β = 1.5, γ = −0.2를 적용하면 1.5 × 0.8 − 0.2 = 1.0이 됩니다. 같은 feature라도 경로와 noise 수준에 따라 다르게 읽히는 것입니다.

### 5단계: 출력 만들기

Network F를 그대로 쓰지 않습니다. Planner의 출력은 다음과 같습니다.

```
f(a_t, t, s) = c_skip(t) · a_t + c_out(t) · F(a_t, t | s)
```

- `a_t`는 입력으로 들어간 noise 섞인 action, `t`는 그 noise 수준, `s`는 state(경로 feature와 scene embedding)입니다.
- `F`는 3–4단계의 Transformer decoder입니다.
- `c_skip`과 `c_out`은 t에만 의존하는 두 가중치입니다.

말로 풀면, 출력은 "입력을 그대로 둔다"와 "network의 예측을 쓴다"를 섞은 값입니다. 입력이 거의 깨끗하면 답의 대부분이 입력 자체이고, 입력이 순수한 noise이면 답은 network에서 나와야 합니다.

논문은 두 가중치가 "미분 가능한 함수"라고만 적습니다. 감을 잡기 위해, consistency model 원 논문(Song et al., 2023)의 표준 선택(데이터 scale 0.5)을 이 논문의 noise 수준에 넣어 보면 아래와 같습니다. ConsistencyPlanner가 이 가중치를 썼는지는 확인되지 않습니다.

| Noise 수준 t | c_skip (입력의 가중치) | c_out (network의 가중치) |
|---|---|---|
| 0.002 | 1.00 | 0.00 |
| 0.13 | 0.94 | 0.12 |
| 2.24 | 0.05 | 0.49 |
| 80 | 0.00004 | 0.50 |

이 구조의 핵심은 첫 줄입니다. 가장 작은 noise 수준에서는 함수가 입력을 그대로 돌려줍니다. 그래서 "깨끗한 sample은 자기 자신으로 간다"는 조건이 설계로 성립하고, 따로 배울 필요가 없습니다.

### 6단계: Noise를 더한 전문가 action으로 학습

**입력**은 데이터셋의 (state s, 전문가 action a) 쌍이고, **출력**은 network 가중치입니다.

논문이 쓰는 loss(Eq. 7)는 다음과 같습니다.

```
L(θ) = E [ ‖ f(a + t·z, t | s) − a ‖₁ ],      z ~ N(0, I),  t는 schedule에서
```

말로 풀면, 전문가 action에 크기 t의 Gaussian noise를 더해 planner에 넣고, 출력과 깨끗한 전문가 action 사이의 절댓값 차이(L1)에 벌점을 줍니다.

Noise 크기는 Karras schedule에서 나옵니다.

```
t_m = ( ε^(1/ρ) + (m − 1)/(T − 1) · ( t_max^(1/ρ) − ε^(1/ρ) ) )^ρ,     m = 1 … T
```

단계 수 T = 40, 가장 작은 수준 ε = 0.002, 가장 큰 수준 t_max = 80, ρ = 7입니다. 이 식은 t^(1/ρ)이라는 변수에서 단계를 같은 간격으로 놓은 뒤 다시 ρ제곱합니다. ρ = 7이면 대부분의 단계가 작은 noise에 놓이고 아주 큰 noise는 몇 단계뿐입니다(실제 값은 아래 예시의 표에 있습니다).

NVIDIA V100 GPU 8장으로 20 epoch 학습하고, optimizer는 Adam, 초기 learning rate는 2×10⁻⁴, schedule은 OneCycle입니다.

**꼼꼼히 읽는 분을 위해.** 교과서적인 consistency loss는 논문이 Eq. 2로 인용하는 식이고, 위 loss와 다릅니다.

```
L_CT = E [ d( F(x_t, t), F(x_t′, t′) ) ]
```

같은 sample의 두 noise 수준 t와 t′에서 나온 모델 출력끼리 비교하고, 깨끗한 sample을 직접 보지 않습니다. Planner에 실제로 적힌 loss(Eq. 7)는 출력을 깨끗한 전문가 action과 비교합니다. 모든 noise 수준에서 하는 denoising 회귀입니다. 이렇게 해도 어느 noise 수준에서든 깨끗한 action으로 가는 함수가 학습되지만, multi-modality에 미치는 결과는 같지 않습니다. 이 점은 한계 절에서 다시 다룹니다.

### 7단계: 주행

Tick마다 장면을 token으로 만들어 encoding하고, 가장 큰 noise 수준에서 Gaussian sample을 하나 뽑고(표준편차 80인 a_T), decoder를 한 번 호출하고, 나온 waypoint를 실행합니다. 시뮬레이터가 0.1 s 진행하고, 8초짜리 시나리오가 끝날 때까지 이 과정을 반복합니다. Sample을 하나 더 뽑지 않고, 출력을 검사하는 장치도 없습니다.

## 예시로 따라가기

**1부. Noise 수준은 어떻게 생겼고, 1 step으로 무엇을 아끼는가.** 아래 schedule 값은 논문의 식과 설정으로 우리가 직접 계산한 것입니다. 시간은 논문의 Table III에서 가져왔습니다.

| 단계 m (전체 40) | Noise 크기 t | 모델이 보는 것 |
|---|---|---|
| 1 | 0.002 | 거의 그대로인 전문가 trajectory |
| 10 | 0.13 | 살짝 흔들린 trajectory |
| 20 | 2.24 | 이미 noise가 신호보다 큽니다 |
| 30 | 16.8 | 대부분 noise |
| 40 | 80 | 순수한 noise |

대부분의 단계는 noise가 작습니다. 4분의 3이 17보다 작고, schedule은 끝에서야 급하게 커집니다. 학습할 때 모델은 이 모든 단계에서 같은 전문가 trajectory를 돌려줘야 합니다. 실행할 때는 40번째 단계만 씁니다.

학습 sample 하나를 단계별로 따라가 봅니다. 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 전문가 action의 좌표 하나가 2.0이라고 합시다(모델이 쓰는 normalize된 단위).

| 단계 | 일어나는 일 | 값 |
|---|---|---|
| 수준 고르기 | m = 10 | t = 0.13 |
| Noise 더하기 | z = −1.5이므로 a_t = 2.0 + 0.13 × (−1.5) | 1.80 |
| Planner 실행 | f(a_t, t, s)의 출력 | 1.93 |
| Loss | ‖1.93 − 2.0‖ | 0.07 |

m = 40이라면 같은 좌표가 2.0 + 80 × (−1.5) = −118이 됩니다. 입력에는 action에 대한 정보가 남아 있지 않고, 모든 것이 장면과 경로에서 나와야 합니다.

| | Diffusion (DPM-Solver) | Consistency |
|---|---|---|
| Network 호출 | 10번 | 1번 |
| Plan 하나의 시간 | 122 ms | 15 ms |
| 100 ms tick 안에 끝나는가 | 아니요 | 예, 85 ms가 남습니다 |
| 100 ms 안에 만들 수 있는 plan 수 | 0 | 6 |

마지막 줄은 논문의 실험이 아니라 우리가 계산한 값입니다(100 ms / 15 ms ≈ 6). 아래 실전 관점에서 이 숫자가 중요해집니다.

**2부. 논문에 실린 시나리오.** Figure 2의 맨 윗줄은 교차로에서 우회전하는데, 마주 오던 차가 좌회전해서 같은 도로로 들어오는 상황입니다.

![Figure 2의 위쪽 두 줄. 열은 왼쪽부터 PlanT, EasyChauffeur-PPO, LatentDriver, ConsistencyPlanner입니다. Ego의 경로는 청록색(현재)에서 자홍색(8 s 뒤)으로, 다른 차는 노란색에서 초록색으로 표시합니다. 별은 목표 지점, 빨간 ×는 충돌 지점입니다. 윗줄은 우회전, 아랫줄은 좌회전입니다. 가장 오른쪽 열에만 빨간 ×가 없습니다. (논문 그림)](fig2.jpg)

오른쪽 두 열, 즉 가장 강한 baseline과 제안 모델을 확대하면 다음과 같습니다.

![Figure 2의 위쪽 두 줄에서 (c) LatentDriver(왼쪽)와 (d) ConsistencyPlanner(오른쪽) 열을 확대한 것. 위: 우회전. 왼쪽에서는 파란 차에서 시작하는 ego 경로(청록색에서 자홍색)가 좌회전하는 차와 만나는 빨간 ×에서 끝나고, 오른쪽에서는 주황색 별까지 휘어 올라갑니다. 아래: 좌회전이고 차이는 같습니다. (논문 그림)](fig7.jpg)

| 방법 | 우회전에서 일어나는 일 |
|---|---|
| PlanT | 회전을 시작한 뒤 좌회전 차량에 늦게 반응해 충돌합니다(빨간 ×) |
| EasyChauffeur-PPO | 같은 지점에서 충돌합니다 |
| LatentDriver | 같은 지점에서 충돌합니다 |
| ConsistencyPlanner | 접촉 없이 회전을 마치고 목표 지점에 도착합니다 |

논문의 설명은 이렇습니다. Baseline 셋은 반응이 늦었고, ConsistencyPlanner는 "결단력 있는 기동 계획으로 상호작용을 풀어냈다"는 것입니다. 좌회전 줄에서도 교차로를 직진하는 차를 상대로 같은 양상이 나타납니다. 다만 이것은 저자들이 고른 사례입니다. 통계는 다음 절에 있습니다.

## 결과

**실험 구성.** Waymo Open Motion Dataset v1.1.0으로 만든 Waymax closed-loop 시뮬레이션입니다. 학습 시나리오는 487,002개, 검증 시나리오는 44,096개이고, 시나리오 하나는 10 Hz로 8 s(80 frame)이며 장면당 agent는 최대 128개입니다. 다른 agent는 규칙 기반 차량 추종 모델인 Intelligent Driver Model (IDM)이 운전합니다. 모든 시나리오는 중간에 끊지 않고 8 s를 끝까지 실행합니다.

- **OR** (off-road rate): ego 차량이 주행 가능 영역을 벗어난 시나리오의 비율. 낮을수록 좋습니다.
- **CR** (collision rate): 충돌이 일어난 시나리오의 비율. 낮을수록 좋습니다.
- **PR** (progress ratio): 기록된 경로 대비 진행한 거리. 높을수록 좋습니다. 기록된 trajectory만 경로로 쓰는 방법에서는 100%가 상한입니다. 100을 넘는 값은 "drivable futures"까지 쓰는 방법에서 나온 것이어서 직접 비교할 수 없습니다(논문은 이 값들을 회색으로 표시합니다).

논문 표의 두 열을 알면 왜 모든 행을 그대로 비교할 수 없는지 이해됩니다. **Route**는 planner가 어디로 가야 하는지에 대해 무엇을 받는지입니다. LT는 기록된 trajectory이고, DF는 drivable futures를 추가로 받는다는 뜻입니다. **Action space**는 planner가 무엇을 출력하는지입니다. Bicycle model의 제어 입력(연속 또는 이산)이거나 waypoint 목록입니다.

**주요 비교, waypoint를 출력하는 방법 (Table I)**

| 방법 (route) | OR % | CR % | PR |
|---|---|---|---|
| Wayformer (LT+DF) | 7.89 | 10.68 | 123.58 |
| Waymax-BC (LT+DF) | 4.14 ± 2.04 | 5.83 ± 1.09 | 79.58 ± 24.98 |
| PlanT, 재현 (LT) | 2.29 ± 0.11 | 3.08 ± 0.02 | 95.38 ± 1.03 |
| LatentDriver (LT) | 2.33 ± 0.13 | 3.17 ± 0.04 | 99.57 ± 0.1 |
| **ConsistencyPlanner (LT)** | **2.09** | **2.77** | 93.72 |

**주요 비교, bicycle model 방법 (Table I)**

| 방법 (route, action) | OR % | CR % | PR |
|---|---|---|---|
| Wayformer-BC (LT+DF, 이산) | 1.11 | 4.59 | 129.84 |
| DQN (LT+DF, 이산) | 3.74 | 6.50 | 177.91 |
| Waymax-BC (LT+DF, 연속) | 13.59 ± 12.71 | 11.20 ± 5.34 | 137.11 ± 33.78 |
| EasyChauffeur-PPO (LT, 연속) | 3.95 | 4.72 | 98.26 |

PlanT 행은 저자들이 공식 공개 checkpoint로 재현한 값입니다. ±가 붙은 값은 random seed 세 개의 평균과 표준편차입니다.

**Ablation (Table II, III)**

| 변형 | OR % | CR % | PR | 시간 |
|---|---|---|---|---|
| MLP decoder | 2.39 | 2.82 | 94.99 | 값 없음 |
| Transformer decoder (제안 모델) | 2.09 | 2.77 | 93.72 | 15 ms |
| Diffusion decoder, DPM-Solver, 10 step | 2.07 | 2.76 | 93.63 | 122 ms |

Table III은 마지막 행을 "DiffusionPlanner"라고 표기합니다. 본문은 "DPM-Solver로 가속한 개선된 diffusion model"이라고 설명합니다. 우리는 같은 구조를 diffusion model로 학습한 것으로 읽었고, 점수가 거의 같다는 점이 이 해석을 뒷받침합니다. 논문이 명시하지는 않습니다.

이 숫자들은 이렇게 읽으면 됩니다.

- **가장 확실한 결과는 속도입니다.** 1 step 모델은 OR과 CR에서 10 step diffusion과 0.02%p 이내로 같고, PR은 0.09 높으며, 시간은 약 8분의 1입니다. 논문 본문은 "약 10%"라고 쓰지만 표의 값으로는 15/122 ≈ 12%입니다.
- **안전 성능은 여전히 diffusion이 근소하게 낫습니다**(CR 2.76% 대 2.77%). 저자들도 인정하는 부분이고, 반복해서 다듬는 과정 덕분이라고 설명합니다.
- **Baseline 대비 안전 성능 향상은 크지 않습니다.** 같은 encoder에 MLP head를 쓰는 PlanT와 비교하면 CR이 3.08%에서 2.77%로, OR이 2.29%에서 2.09%로 내려갑니다. 시나리오 1,000개당 충돌이 3건쯤, 검증 시나리오 44,096개 전체로는 약 137건 줄어드는 정도입니다(우리의 계산입니다).
- **그 향상의 대부분은 MLP decoder에서도 이미 나옵니다.** Consistency decoder의 MLP 버전은 CR이 2.82%이고 PlanT는 3.08%입니다. Attention decoder가 CR에 더하는 것은 2.82% → 2.77%뿐이고, 효과가 더 분명한 쪽은 도로 이탈(2.39% → 2.09%)입니다. MLP 버전의 OR(2.39%)은 PlanT(2.29%)보다 조금 나쁘다는 점도 눈여겨볼 만합니다.
- **약점은 진행률입니다.** 93.72는 PlanT(95.38), EasyChauffeur-PPO(98.26), LatentDriver(99.57)보다 낮습니다. 저자들은 교차로에서 보수적으로 움직이기 때문이라고 설명합니다. 덜 움직이는 차는 충돌도 덜 하므로, 낮은 CR의 일부는 진행률을 내주고 얻은 것일 수 있습니다(우리의 해석입니다).
- **전체에서 OR이 가장 낮은 것은 Wayformer-BC입니다**(1.11%). 이 방법은 이산 action과 추가 경로 정보를 씁니다. 경로 입력이 같은 방법 중에서는 ConsistencyPlanner가 가장 낮습니다.
- **논문이 보여 주는 도로 이탈 사례는 모두 U턴입니다**(아래 Figure 2의 아래쪽 줄).

![Figure 2의 아래쪽 세 줄. U턴 시나리오 세 개이고 열 순서는 같습니다. (a) PlanT, (b) EasyChauffeur-PPO, (c) LatentDriver, (d) ConsistencyPlanner. 빨간 원과 "Off Road" 표시는 앞의 세 방법이 목표 지점 근처에서 주행 가능 영역을 벗어난 곳입니다. 가장 오른쪽 열은 도로 안에 머뭅니다. (논문 그림)](fig3.jpg)

![Figure 2의 아래쪽 세 줄에서 (c) LatentDriver(왼쪽)와 (d) ConsistencyPlanner(오른쪽) 열을 확대한 것. 줄마다 파란 차에서 시작하는 ego 경로를 따라가 보세요. 왼쪽에서는 주황색 별 근처의 경로 끝에 원과 "Off Road" 표시가 있고, 오른쪽에서는 경로가 도로 경계 안에서 별에 닿으며 끝납니다. (논문 그림)](fig8.jpg)

논문은 baseline이 "도로 곡률이 급해서 목표 지점 근처에서 일시적으로 도로를 벗어난다"고 설명합니다. 세 사례 모두 좁은 U턴이고, 경로의 마지막 몇 미터에서 차가 연석선 안에 머무는지가 갈립니다.

## 한계

- **"다양한 trajectory 집합"은 실제로 쓰이지 않습니다.** 초록은 multimodal sampling을 강조하지만 planner는 sample 하나를 뽑아 그대로 실행합니다. 후보 집합도, 점수를 매기는 장치도, collision check도 없고, sample이 얼마나 다양한지 측정한 실험도 없습니다.
- **논문에 적힌 학습 loss는 전문가 action으로 회귀하는 형태입니다.** 우리의 해석은 이렇습니다. 순수한 noise에서 전문가 action을 돌려주도록 학습한 모델은, 가장 큰 noise 수준에서는 장면에서 action으로 가는 일반 회귀 문제를 푸는 셈입니다. 거기서 L1 기준으로 가장 좋은 답은 그 장면에 대한 전문가 action들의 중앙값이지, 그중 하나를 무작위로 뽑은 것이 아닙니다. 그러면 1 step 출력이 "가운데" trajectory 쪽으로 쏠릴 수 있고, 보수적인 행동과도 맞아떨어집니다. 논문은 이 점을 실험하지 않았습니다.
- **경로가 기록된 trajectory에서 나옵니다.** 전문가가 어디로 갔는지를 planner에 알려 주는 셈입니다. 주요 baseline도 같은 설정이므로 비교는 공정하지만, 실제 차에는 이 정보가 없습니다.
- **한 번만 실행했고 차이가 작습니다.** Baseline은 seed 세 개의 평균 ± 표준편차를 보고합니다. ConsistencyPlanner는 숫자 하나만 보고하고, CR의 우위는 0.3%p입니다.
- **안전과 진행률을 분리해서 보지 않았습니다.** 진행률을 같게 맞췄을 때도 CR이 더 낮은지 확인한 실험이 없습니다.
- **시뮬레이션뿐이고** 상대는 IDM agent입니다. 15 ms를 어떤 하드웨어에서 측정했는지 밝히지 않았고, FOV 크기, waypoint의 개수와 길이, c_skip과 c_out, diffusion 버전을 어떻게 학습했는지도 나오지 않습니다.
- **진행률이 낮습니다.** Sampling할 때 진행 쪽으로 guidance를 주겠다는 해결책은 향후 과제로 남겼습니다.
- **본문 서술이 엉성합니다.** 한 곳에서는 OR을 "overlap rate"라고 부르고, Transformer가 OR과 CR을 "더 높게" 달성했다는 문장이 있으며, 개요에서는 1 step 모델을 "iterative denoising"이라고 설명합니다. OR 2.09%가 Wayformer-BC의 1.11%보다 "아주 조금 높을 뿐"이라고도 씁니다. 본문보다 표를 믿는 편이 좋습니다.

## 궁금할 만한 질문

**Q. Consistency model은 diffusion model을 1 step으로 sampling한 것과 같은가요?**
아닙니다. Diffusion model은 noise를 조금씩 제거하도록 학습했기 때문에 1 step으로 sampling하면 결과가 흐릿합니다. Consistency model은 **어느** noise 수준에서든 출력이 이미 깨끗한 sample이 되도록 학습하고, 그래서 한 번의 호출로 쓸 수 있습니다. 이 논문에서는 두 버전이 같은 구조를 쓰고, ablation은 consistency 호출 1번과 DPM-Solver 호출 10번을 비교합니다.

**Q. Sample 하나만 실행한다면 multi-modality는 어디에 있나요?**
있다면 시작 noise의 무작위성에 있어야 합니다. Noise를 다르게 뽑으면 다른 기동이 나올 수 있다는 것입니다. 논문은 이를 보여 주지 않습니다. Tick마다 sample 하나를 뽑을 뿐이고, diversity 지표도, 한 장면에서 sample 여러 개를 그린 그림도 없습니다. 학습된 모델이 정말 multi-modal한지는 열린 질문이고, Eq. 7의 loss를 보면 의심할 이유가 있습니다(한계 절 참고).

**Q. Eq. 7이 Eq. 2와 다르다는 점이 왜 중요한가요?**
Eq. 2는 같은 sample의 두 noise 버전이 같은 출력을 내라고만 요구합니다. 그러면 시작 noise가 다를 때 서로 다른 깨끗한 sample로 갈 수 있고, 여러 mode가 살아남습니다. Eq. 7은 모든 noise 버전이 **자기** 전문가 action을 돌려주라고 요구합니다. 순수한 noise에서는 입력만 보고 그것이 어느 전문가 action이었는지 알 수 없으므로, 모델이 할 수 있는 최선은 그 장면에 대한 가운데 답입니다. 이것은 논문에 인쇄된 식을 우리가 분석한 것이고, 실제 구현은 본문과 다를 수 있습니다.

**Q. PlanT보다 안전한 것은 어디서 나온 효과인가요?**
PlanT는 같은 encoder에 MLP head를 붙이고 일반 회귀로 학습합니다. Table II를 보면 consistency 방식으로 학습한 MLP decoder가 이미 CR 2.82%이고(PlanT 3.08%), Transformer decoder가 더하는 것은 0.05%p입니다. 그래서 attention block보다 학습 방식과 경로 조건이 더 큰 역할을 하는 것으로 보입니다(우리의 해석입니다). 다만 PlanT는 공개된 checkpoint로 평가했으므로 학습 설정의 차이도 이 격차에 섞여 있습니다.

**Q. 15 ms 대 122 ms 비교는 공정한가요?**
논문에서 가장 공정한 숫자입니다. 두 행이 같은 과제를 풀고 점수도 거의 같기 때문입니다. 10번 호출에 122 ms이면 호출 한 번에 약 12 ms이고, 호출 한 번에 encoder를 더한 15 ms와도 맞습니다(우리의 계산입니다). 빠진 정보는 하드웨어, batch 크기, 그리고 두 시간 모두에 scene encoder가 포함되어 있는지입니다.

**Q. 진행률은 왜 낮은가요?**
저자들은 모델이 특히 교차로에서 보수적이어서 진행보다 충돌 회피를 택한다고 설명합니다. 해결책으로는 진행 쪽으로 미는 classifier-free guidance를 향후 과제로 제안합니다. 우리가 덧붙이는 해석은 위에서 말한 "가운데 답" 효과입니다. 데이터에 "간다"와 "기다린다"가 둘 다 있으면 가운데 trajectory는 느린 trajectory입니다.

**Q. 직접 돌려 보려면 무엇이 필요한가요?**
Waymax 시뮬레이터, Waymo Open Motion Dataset v1.1.0, EasyChauffeur/PlanT 방식의 tokenizer와 BERT encoder, 그리고 V100 GPU 8장으로 20 epoch을 돌릴 학습 자원입니다. 논문에는 코드 공개에 대한 언급이 없고, 몇몇 설정(FOV, waypoint 개수, c_skip과 c_out)은 EasyChauffeur와 consistency model 원 논문에서 가져와야 합니다.

## 실전 관점

**주차 스택에서의 위치.** Learned committed trajectory planner(IROS 2023)는 committed trajectory의 분포를 학습하고 sampling-based planner가 그 분포에서 sample을 뽑았습니다. 이 구조의 병목은 한 planning 주기 안에서 sample을 뽑는 비용입니다. ConsistencyPlanner는 sample 하나를 그대로 실행하므로 그런 의미의 planning은 하지 않습니다. 하지만 ablation의 숫자는 learned sampling에 바로 필요한 값입니다. Diffusion 수준의 생성 모델을 network 호출 한 번으로 쓸 수 있다는 것입니다. 두 접근을 나란히 놓으면 다음과 같습니다.

| | "Trajectory를 생성한다" (이 논문) | "어디를 sampling할지 배운다" (learned sampling planner) |
|---|---|---|
| 출력 | Trajectory 하나를 바로 실행 | RRT\* 계열 탐색에 넣을 sample |
| Collision check | 없음 | Planner가 수행 |
| Kinematics | Network가 배운 만큼 | Planner가 보장 |
| 생성 모델에 필요한 것 | 정확도 | 싸고 다양한 sample 여러 개 |

Consistency model은 오른쪽 열에 잘 맞는 후보입니다. 조건이 하나 있습니다. Sampler에게는 다양성이 핵심이므로, 진짜 consistency 목적 함수(Eq. 2 방식이나 diffusion teacher에서의 distillation)로 학습하고 diversity를 직접 측정해야 합니다.

**실제 차에서 문제가 될 부분.**

- **전진하는 도로 주행뿐입니다.** Waymax에는 후진 기어도, 주차 칸도, 20 cm 여유 공간도 없습니다.
- **검사하지 않은 sample 하나를 씁니다.** 좁은 주차장에서는 나쁜 sample 하나가 곧 긁힌 범퍼입니다. 충돌률 2.77%는 넓은 도로의 8초짜리 시나리오 기준입니다.
- **경로 입력.** 실행 시점에는 기록된 미래 같은 것이 없습니다. 주차에서 그에 해당하는 것은 목표 주차 칸의 pose인데, 주차 칸 검출이나 SLAM에서 나오므로 노이즈가 있습니다.
- **직사각형 token.** 기둥, 연석, 불규칙한 빈 공간은 "도로 직사각형 40개와 차량 127대"라는 형식에 잘 담기지 않습니다.

**일주일 안에 해 볼 실험.** 주차 장면에서 sampling-based 주차 planner로 데이터셋(출발 pose, 주차 칸 pose, occupancy → 계획된 경로)을 만듭니다. 이 데이터로 작은 생성 모델 두 개를 학습합니다. 하나는 DPM-Solver 10 step으로 sampling하는 diffusion model이고, 다른 하나는 1 step consistency model입니다. 각각을 RRT\* 기반 planner의 biased sampler로 쓰고, 좁은 장면에서 첫 해를 찾는 시간, 최종 경로 비용, 성공률을 측정합니다. 생성 모델마다 장면당 sample 20개를 그려서, 1 step 모델도 전진 진입과 후진 진입을 모두 내놓는지도 확인합니다. 알고 싶은 것은 planning 시간까지 계산했을 때 더 싸지만 조금 덜 정확한 sampler가 이기는지입니다.

**논문 아이디어.** "좁은 공간의 실시간 sampling-based planning을 위한 1 step 생성형 sampling"입니다. Planner는 기존의 보장을 유지하고, consistency model은 replanning 주기에 맞는 속도로 multimodal sample(전진 진입, 후진 진입, 여러 번 꺾는 기동)을 공급합니다. Learned sampling 주차 planner를 잇는 주제이고, 이런 sample을 얼마나 믿을지 정하는 장치는 LA3T\*(T-ASE 2025)에 이미 있습니다.

## 용어 정리

- **Consistency model**: 같은 sample에 noise를 얼마나 섞었든 같은 깨끗한 sample로 가도록 학습해, 한 step으로 생성할 수 있는 생성 모델.
- **Noise 수준 / schedule**: action에 더하는 Gaussian noise의 크기 t와, 학습에 쓰는 그 크기의 목록(여기서는 0.002부터 80까지 40단계).
- **DPM-Solver**: diffusion sampling을 network 호출 10번 정도로 줄여 주는 빠른 solver.
- **Waymax**: Waymo Open Motion Dataset으로 만든 closed-loop 주행 시뮬레이터.
- **IDM (Intelligent Driver Model)**: 다른 agent를 운전하는 규칙 기반 차량 추종 모델.
- **AdaLN-Zero**: 조건으로부터 normalization layer마다 scale과 shift를 예측해 Transformer에 조건을 주는 방법. 0으로 초기화합니다.
- **Karras schedule**: 작은 noise 쪽은 촘촘하고 큰 noise 쪽은 성긴 noise 수준 목록.
- **OR / CR / PR**: off-road rate, collision rate, progress ratio. Waymax의 세 가지 지표입니다.
