> **TL;DR** CAMPD는 로봇 팔의 trajectory 전체를 생성하는 diffusion model입니다. 카메라 영상이 아니라 장애물 목록(구의 중심과 반지름, 상자의 pose와 크기)을 조건으로 받습니다. Attention layer 덕분에 장애물이 몇 개든 받을 수 있어서, 모델 하나로 처음 보는 장면에서도 동작합니다. Trajectory 100개를 0.066 s에 만듭니다. MπNet benchmark에서는 sample 64개로 과제의 96–98%를 15–60 ms 안에 풀고, GPU planner인 cuRobo보다 빠릅니다.

| 한눈에 보기 | |
|---|---|
| **과제** | 모델이 본 적 없는 장면에서 7-DoF 팔의 충돌 없는 joint space motion planning |
| **입력 → 출력** | 시작과 목표 joint configuration + 장애물 기본 도형 목록(개수 제한 없음) → 매끄러운 joint trajectory 한 batch. 그중 가장 좋은 feasible trajectory를 씁니다 |
| **핵심 아이디어** | 장애물 하나를 token 하나로 만들고 trajectory U-Net이 cross-attention으로 읽습니다. 학습 때 장애물 목록을 가끔 가려 두어, 실행 때 classifier-free guidance를 쓸 수 있게 합니다 |
| **실험 환경** | 시뮬레이션의 Franka Panda. 무작위 구 장면(처음 보는 장면 1,000개와 600개)과 MπNet test set. NVIDIA RTX 4090 |
| **대표 결과** | Trajectory 100개를 0.066 s에 만들고 success 97.5%(고전 planner는 16.49 s에 86.6%). MπNet batch 64에서 98.3%, cuRobo는 93.8% |
| **코드** | 공개: https://meco-group.github.io/campd |

## 왜 이 논문인가

Learned committed trajectory planner(IROS 2023)는 "좋은 trajectory가 어디에 있는지"를 학습하고, sampling-based planner가 그 영역에서 sampling하도록 했습니다. CAMPD (Context-Aware Motion Planning Diffusion)는 한 걸음 더 나아갑니다. Trajectory 전체의 분포를 학습해서 완성된 trajectory를 바로 뽑습니다.

주차나 AVP 스택 입장에서 읽을 만한 이유는 두 가지입니다. 첫째, 입력이 **물체 목록**입니다. 인식 단계를 거치면 주차 스택이 이미 갖고 있는 정보입니다. 주차된 차는 상자, 기둥은 원, 주차 칸은 pose로 표현할 수 있고, 영상 encoder가 필요 없습니다. 둘째, 논문이 한계를 숨기지 않습니다. 열린 장면에서도 sample의 17–32%는 쓸 수 없습니다. Learned sampling 설계가 planner를 루프 안에 남겨 두는 이유가 바로 이것입니다.

방법 자체도 머릿속에 다 담을 수 있을 만큼 작습니다. Noise를 예측하는 loss 하나, 작은 encoder 두 개, attention block 하나, 항이 세 개인 guidance 식이 전부입니다. 이 글에서 하나씩 살펴봅니다.

## 먼저 알아둘 것

- **Sampling으로 하는 planning.** 탐색하는 대신, 이미 풀어 놓은 planning 문제를 많이 모아 생성 모델을 학습합니다. 실행할 때는 모델에서 trajectory를 한 batch 뽑아 그중 좋은 것을 고릅니다. 논문은 이를 "planning as inference"라고 부릅니다.
- **Diffusion model (DDPM).** 학습할 때는 실제 trajectory에 noise를 더하고, network가 그 noise를 맞히도록 합니다. 생성할 때는 순수한 Gaussian noise에서 시작해 예측한 noise를 반복해서 빼 나갑니다(reverse process). 기본 DDPM sampler는 학습 때와 같은 수의 step을 씁니다. DPM-Solver++ 같은 solver는 몇 step만으로 비슷한 결과를 냅니다.
- **Diffusion step t.** 1(거의 깨끗함)부터 T(순수한 noise)까지 세는 번호입니다. Step마다 noise의 양이 schedule로 정해져 있습니다. Network에 t를 알려 주므로, network는 입력에 noise가 얼마나 섞였는지 압니다.
- **1D U-Net.** Trajectory를 시간 축 방향으로 읽는 convolution network입니다. Encoder가 trajectory를 짧고 거친 요약으로 줄이고 decoder가 다시 펼치며, 같은 단계끼리는 skip connection으로 이어져 있습니다.
- **집합에 대한 attention.** Attention layer는 token 목록의 길이나 순서에 상관없이 입력을 받습니다. "장애물이 몇 개 있을지 모르는 장면"에 꼭 필요한 성질입니다.
- **Classifier-free guidance.** Network 하나를 조건이 있을 때와 없을 때 모두 학습합니다. 실행할 때 두 예측을 다 구한 뒤, 결과를 "조건 있을 때 − 조건 없을 때" 방향으로 더 밀어 줍니다. 얼마나 세게 밀지는 가중치 w가 정합니다.

## 문제

| 접근 | 환경을 다루는 방식 | 한계 |
|---|---|---|
| Sampling-based (RRT-Connect) | 탐색 중에 collision check | 경로가 매끄럽지 않고 차원이 커지면 느려집니다 |
| Optimization-based (Fatrop, cuRobo) | Solver의 제약 조건 | Local minimum에 빠지고 초기값에 민감합니다 |
| Diffuser | Network 가중치에 내장 | 환경마다 모델을 따로 학습해야 합니다 |
| MPD, EDMP | 추론할 때 cost function의 gradient | Network는 장애물을 보지 못합니다. Cost를 조정해야 하고 계산이 늘어납니다 |
| SceneDiffuser, DiffusionSeeder | Point cloud나 depth 영상을 입력 | 특정 센서에 묶이고 encoder가 무겁습니다 |
| Decision Diffuser | 조건 벡터 | Context 요소의 개수가 고정입니다 |

표에서 목표가 바로 나옵니다. 새로운 장면에 일반화되고, 장애물이 몇 개든 받으며, 특정 센서에 의존하지 않는 모델 하나입니다. 저자들의 주장은 이렇습니다. 물체의 정확한 크기와 위치처럼 장면을 간단히 기술한 정보가 이미 있다면, 센서 원본 데이터를 넣는 것은 복잡도만 높입니다. 추상적인 기술을 쓰면 그 정보를 어디서 얻을지도 자유롭습니다. 카메라든, LiDAR든, CAD 모델이든, 시뮬레이터든 상관없습니다.

## 핵심 아이디어

Text-to-image 모델이 prompt의 단어 하나하나를 token으로 다루듯이, 장애물 하나하나를 **token**으로 다룹니다. Trajectory network는 **cross-attention**으로 이 token들을 읽습니다. 학습할 때 가끔 장애물 목록을 가려 두면, 실행할 때 **classifier-free guidance**로 sample을 "장애물을 모르는" trajectory에서 멀어지고 "장애물을 아는" trajectory에 가까워지도록 밀 수 있습니다.

**비유.** 풀이가 끝난 퍼즐 10만 개를 공부한 스케치 화가를 떠올려 봅시다. 방 안의 가구를 "여기 상자 하나, 저기 구 하나" 하고 불러 주면, 화가는 그럴듯한 팔 동작 여러 개를 종이 여러 장에 빠르게 그립니다. 사진은 보여 주지 않습니다. 그림 중 일부는 모서리를 스칠 수 있으므로, 직접 검사해서 가장 좋은 것을 골라야 합니다.

| | MPD (기존) | CAMPD |
|---|---|---|
| Network가 장애물에 대해 아는 것 | 없음 | 장애물마다 token 하나 |
| 충돌 회피를 만드는 것 | 손으로 조정한 cost gradient를 step마다 계산 | 학습된 모델과 guidance |
| Trajectory 100개 생성 시간 | 3.165 s | 0.066 s |
| 새로운 장면 | 동작하지만 느립니다 | 동작합니다 |

## 작동 방식

```flow
1. 장면 기술 | 장애물 목록을 만듭니다. 구는 [x, y, z, r], 상자는 위치, 크기, quaternion입니다.
2. 장애물과 시간 encoding | 장애물 종류마다 있는 작은 MLP가 장애물 하나를 64차원 token 하나로 바꿉니다. Diffusion step도 64차원 벡터가 됩니다.
3. Noise 예측 | 1D U-Net이 noise 섞인 trajectory를 읽고, 가운데의 attention block이 장애물 token을 참조합니다.
4. Context dropout으로 학습 | 전문가 trajectory에 noise를 더하고, 33%의 확률로 장애물 목록을 가린 뒤, MSE loss로 noise를 회귀합니다.
5. Guidance를 주며 denoising | Noise에서 시작해 DDPM 25 step 또는 DPM-Solver++ 3 step. Step마다 token이 있을 때와 없을 때의 예측을 섞고, 시작과 목표를 다시 써넣습니다.
6. Smoothing | Gaussian filter(σ = 2, window 7)로 jerk를 줄입니다.
7. 검사와 선택 | Batch를 collision check하고 가장 좋은 feasible trajectory를 고릅니다.
```

![Figure 1. 방법 전체. 위(학습): 데이터셋의 trajectory에 noise를 더하고, context를 encoding한 뒤(무작위로 빼기도 합니다) attention이 들어간 U-Net이 noise를 예측합니다. 아래(추론): 주황색 상자가 reverse diffusion의 한 step이고, 여기서 U-Net을 두 번 실행해 두 예측을 섞습니다. 위아래 두 부분은 4단계와 5단계에서 확대해 봅니다. (논문 그림)](fig1.jpg)

먼저 정의 두 가지입니다.

**Trajectory.** Joint configuration H개를 이어 놓은 것이고 τ = (q₀, …, q_{H−1})로 씁니다. Configuration 하나는 숫자 d_q개입니다(이 팔은 7개). 모델은 d_q × H 배열 전체를 한꺼번에 다룹니다.

**Context.** Context C는 장애물을 기술한 벡터 c_{k,l}의 집합입니다. c_{k,l}은 종류 k의 l번째 instance입니다. 종류마다 instance는 몇 개든 있을 수 있습니다. 시작 q₀와 목표 q_{H−1}은 context에 **포함되지 않고** 따로 처리합니다(5단계).

### 1단계: 장면 기술

**입력**은 장면을 아는 무엇이든 되고, **출력**은 장애물마다 하나씩인 짧은 벡터의 목록입니다.

| 종류 | 벡터 | 길이 |
|---|---|---|
| Sphere (구 실험) | x, y, z, 반지름 | 4 |
| Cuboid (MπNet) | x, y, z, 폭, 높이, 깊이, quaternion | 10 |
| Cylinder (MπNet) | x, y, z, 반지름, 높이, quaternion | 9 |

구 실험에서는 장면 하나에 구가 1–10개 있습니다. MπNet에서는 장애물이 선반, 테이블 같은 가구를 이루는 cuboid와 cylinder이고, 목록은 과제 설명에 함께 들어 있습니다. (MπNet의 두 번째 종류를 논문 본문은 "sphere"라고 쓰면서 반지름, 높이, quaternion이 든 벡터를 제시합니다. 다른 곳에서는 cylinder라고 하고, 그 벡터가 나타내는 것도 cylinder입니다.)

이 형식을 쓰는 이유는 센서와 무관하고 아주 작기 때문입니다. 구 열 개가 숫자 40개입니다.

### 2단계: 장애물과 시간 encoding

**입력**은 장애물 벡터들과 diffusion step t이고, **출력**은 장애물마다 64차원 벡터 하나, 그리고 t에 대한 벡터 하나입니다.

```
z_c{k,l} = MLP_k( c_{k,l} )          장애물 종류마다 MLP 하나
z_t      = MLP_t( PE(t) )            t를 sinusoidal encoding한 뒤 MLP
```

장애물 종류마다 hidden layer가 하나인 MLP가 따로 있습니다. 구 벡터와 cuboid 벡터는 길이도 의미도 다르기 때문입니다. 같은 종류의 instance는 모두 같은 MLP를 거칩니다. 구가 세 개면 token이 세 개, 열 개면 token이 열 개입니다. PE는 Transformer의 sinusoidal positional encoding입니다. 정수 t를 sine과 cosine으로 이루어진 벡터로 바꾸고, MLP가 이를 latent 크기 d_z = 64로 옮깁니다.

![Figure 2. Context encoder. Context 종류(점선 상자)마다 FC → Mish → FC로 된 작은 network가 따로 있고, 그 종류의 instance 하나하나를 벡터 하나로 바꿉니다. 출력을 모은 것이 "encoded context"입니다. (논문 그림)](fig5.jpg)

Figure 2에서 점선 상자 하나를 "모든 구" 또는 "모든 cuboid"로 읽으면 됩니다. 왼쪽에 겹쳐 있는 종이들이 instance이고, 하나하나가 오른쪽에서 encoded context의 종이 한 장으로 나옵니다.

### 3단계: Noise 예측

**입력**은 noise 섞인 trajectory τ_t, 장애물 token, z_t이고, **출력**은 더해진 noise의 추정값입니다. 모양은 trajectory와 같습니다.

Convolution encoder와 decoder는 Diffuser의 구조를 따르고 z_t를 조건으로 받습니다. U-Net의 깊이는 4입니다. Encoder와 decoder 사이, trajectory가 거친 feature map으로 압축된 자리에 이 논문이 새로 넣은 부분이 있습니다.

![Figure 3. U-Net의 encoder와 decoder 사이에 있는 attention block. 왼쪽 열: feature map이 group norm(GN)과 1D convolution을 지나 self-attention으로 들어갑니다. 여기서는 query, value, key(q, v, k)가 모두 feature에서 나옵니다. 오른쪽 열: 두 번째 attention은 query를 feature에서 받지만 value와 key는 encoding된 context z_C와 time embedding z_t(오른쪽 위)에서 받습니다. 그 뒤에 feed-forward 부분(GeGLU, FC)과 1D convolution이 이어집니다. ⊕ 기호는 residual 덧셈입니다. (논문 그림)](fig3.jpg)

Figure 3을 왼쪽 위에서 오른쪽 아래로 따라가 봅니다.

- Trajectory feature map에 대한 **self-attention**. Trajectory의 멀리 떨어진 부분끼리 서로 맞출 수 있게 합니다(초반에 팔꿈치가 크게 돌면 나중에 손목이 그만큼 보정해야 합니다).
- **Cross-attention**. Trajectory feature가 query이고, 장애물 token**과** time embedding이 key와 value입니다. 쉽게 말해 trajectory의 각 부분이 "나에게 중요한 장애물은 어느 것인가?"를 묻고, 장애물 token을 가중합한 값을 받습니다.
- **Feed-forward** layer. 전체에 residual connection이 걸려 있습니다. Residual 경로가 있으므로, context에서 쓸 만한 것을 찾지 못한 block은 feature를 그대로 통과시킬 수 있습니다.

Attention head는 4개입니다. Attention은 길이가 얼마든 목록을 받을 수 있으므로, 장애물이 하나인 장면과 열 개인 장면에 같은 가중치를 그대로 씁니다. Context가 비어 있을 때(4단계의 unconditional 모드)는 참조할 대상이 time embedding뿐입니다(Algorithm 2에 대한 우리의 해석입니다).

### 4단계: Context dropout으로 학습

![Figure 1의 위쪽 절반을 확대한 것. 왼쪽부터 봅니다. 데이터셋에서 trajectory τ₀를 꺼내 상자 안의 식으로 noise를 더하되, 시작 q₀와 목표 q_{H−1}은 그대로 복사해 넣습니다(회색 막대 τ_t의 흰 양 끝). Context는 "if d = 0", 즉 dropout 동전이 "유지"로 나왔을 때만 Context Encoder로 들어갑니다. U-Net(점선 상자)이 ε_θ를 출력하고, MSE loss가 이를 실제 noise ε과 비교합니다. 노란 상자는 무작위로 뽑는 값들, 즉 step t, noise ε, dropout 여부 d입니다. (논문 그림)](fig6.jpg)

Loss는 noise를 예측하는 표준 DDPM loss입니다.

```
L(θ) = E [ ‖ ε − ε_θ(τ_t, C, t) ‖² ]
```

ε은 실제로 더한 noise, ε_θ는 network의 추정값이고, 기댓값은 trajectory, context, step, noise에 대해 구합니다. 말로 풀면, 입력의 어느 부분이 noise인지 잘 맞히는 network를 만드는 것입니다.

학습 한 번의 과정은 다음과 같습니다(논문의 Algorithm 1).

1. 데이터셋에서 (trajectory, context) 쌍을 한 batch 뽑습니다.
2. 쌍마다 확률 p_d = 0.33의 동전을 던집니다. 앞면이면 context를 빈 집합으로 바꿉니다.
3. Step t를 1부터 T_train = 25까지에서 균등하게 뽑고, noise 배열 ε을 뽑습니다.
4. Trajectory에 noise를 더합니다. `τ_t = √ᾱ_t · τ₀ + √(1 − ᾱ_t) · ε`.
5. τ_t의 첫 항목과 마지막 항목을 깨끗한 시작과 목표로 덮어쓰고, 그 자리의 목표 noise를 0으로 둡니다.
6. MSE loss를 계산하고 gradient step을 한 번 진행합니다.

4번의 ᾱ_t는 noise schedule로 정해지는 0과 1 사이의 수입니다. t = 1에서는 1에 가깝고(noise가 거의 없음) t = T에서는 0에 가깝습니다(거의 noise뿐). 지어낸 숫자로 예를 들면, 관절 각도 1.0 rad, ᾱ_t = 0.5, ε = −0.4일 때 τ_t = 0.707 × 1.0 + 0.707 × (−0.4) = 0.42입니다. Network는 0.42를 보고 −0.4라고 답해야 합니다. 논문은 schedule 값을 밝히지 않습니다.

각 장치가 필요한 이유는 다음과 같습니다.

- **Context dropout(2번)** 덕분에 network 하나가 장애물을 아는 모델과 모르는 모델을 모두 배웁니다. 실행할 때의 guidance에는 둘 다 필요합니다.
- **깨끗한 끝점**(5번)이 시작과 목표를 조건으로 주는 방법입니다. 모델은 언제나 첫 항목과 마지막 항목이 정확한 sequence를 보고, 그 둘을 잇는 trajectory를 채우는 법을 배웁니다.

설정은 batch size 128, learning rate 1×10⁻⁴입니다. 따로 언급하지 않는 한 모든 실험에 같은 구조와 hyperparameter를 씁니다.

**학습 데이터.** 모델은 고전적인 planner를 따라 배웁니다.

| 실험 | Trajectory 수 | 장면 수 | 만든 방법 |
|---|---|---|---|
| 무작위 구 | 113,469 | 2,400 | RRT-Connect 뒤에 optimizer인 Fatrop |
| MπNet | 1,000,000 | 200,000 | cuRobo |

RRT-Connect는 feasible하지만 들쭉날쭉한 경로를 찾고, optimal control solver인 Fatrop이 그것을 매끄럽고 locally optimal한 경로로 바꿉니다. MπNet의 학습 장면은 test set과 같은 분포에서 뽑습니다.

### 5단계: Guidance를 주며 denoising

![Figure 1의 아래쪽 절반을 확대한 것. 왼쪽: 시작 sample τ_T는 순수한 Gaussian noise입니다(회색 무늬). 주황색 상자(reverse diffusion의 한 step) 안: 위쪽 U-Net은 encoding된 context를 받고 아래쪽은 받지 않습니다. 두 noise 예측에 (1 + w)와 (−w)를 곱해 더한 뒤(⊕) "Compute τ_{t−1}"로 넘기는데, 이 부분은 sampler에 따라 달라집니다. 막대 τ_t와 τ_{t−1}의 흰 양 끝은 step마다 써넣는 시작과 목표입니다. 오른쪽: 마지막 step 뒤에 Gaussian filter를 거쳐 최종 trajectory가 나옵니다. (논문 그림)](fig7.jpg)

추론 과정은 다음과 같습니다(논문의 Algorithm 2).

1. Batch 전체에 대해 표준 Gaussian에서 τ_T를 뽑습니다.
2. 첫 항목과 마지막 항목에 시작과 목표를 써넣습니다.
3. 장애물을 한 번 encoding합니다.
4. t = T_inf부터 1까지, noise를 두 번 예측하고, guidance로 두 예측을 합치고, denoising을 한 step 진행하고, 시작과 목표를 다시 써넣습니다.
5. Gaussian filter를 적용합니다.

**Guidance.** Step마다 noise를 두 번 예측해서 합칩니다.

```
ε′ = (1 + w) · ε_θ(τ_t, C, t) − w · ε_θ(τ_t, {}, t)
```

`ε′ = ε(C) + w · (ε(C) − ε({}))`로 다시 쓰면 이해하기 쉽습니다. 말로 풀면, 장애물을 아는 예측에 장애물을 모르는 예측과의 차이를 w배 해서 더하는 것입니다. w = 0이면 조건부 모델 그대로입니다. 논문은 w = 1, 1.5, 2, 5를 시험합니다.

논문은 장애물을 모르는 모델이 무엇을 내놓는지도 알려 줍니다. 대략 joint space의 직선입니다. 학습 trajectory가 joint space에 고르게 퍼져 있으면 직선이 평균 제곱 오차를 최소로 만들기 때문입니다. 따라서 guidance는 sample을 직선에서 떼어 내 장애물을 돌아가게 만듭니다.

**Denoising step.** DDPM sampler에서, noise가 한 단계 줄어든 다음 trajectory의 평균은 다음과 같습니다.

```
μ_θ = (1/√α_t) · ( τ_t − (β_t / √(1 − ᾱ_t)) · ε′ )
```

β_t는 step t에서 더하는 noise의 양, α_t = 1 − β_t, ᾱ_t는 t까지의 α를 모두 곱한 값입니다. 말로 풀면, 예측한 noise에 계수를 곱해 빼고 나서 scale을 다시 맞추는 것입니다. DDPM은 step마다(마지막 step 제외) 새 noise를 조금 더합니다. 한 batch의 sample들이 서로 다른 경로로 갈리는 이유 가운데 하나입니다.

**Sampler.** DDPM에서는 T_inf = T_train = 25 step입니다. 같은 과정을 푸는 고차 solver인 DPM-Solver++에서는 T_inf = 3입니다. 논문은 DDIM도 선택지로 언급하지만 숫자는 보고하지 않습니다.

**시작과 목표.** Step마다 두 끝점을 sequence에 써넣는 기법을 inpainting이라고 합니다. 모델은 끝점이 깨끗한 상태로 학습했으므로, 끝점을 주어진 값으로 받아들이고 그 사이를 잇습니다.

### 6단계: Smoothing

완성된 trajectory를 표준편차 σ = 2, window 크기 7인 Gaussian filter에 통과시켜 jerk(가속도의 변화율)를 줄입니다. 이런 filter는 waypoint 하나하나를 자기 자신과 양쪽 이웃 세 개씩의 가중 평균으로 바꿉니다. 이 설정에서 표준적인 정규화 Gaussian kernel의 가중치는 자기 자신이 약 0.22, 거리 1, 2, 3인 이웃이 각각 0.19, 0.13, 0.07입니다(우리가 계산한 값이고, 논문에는 σ와 window만 나옵니다).

### 7단계: 검사와 선택

모델에는 보장이 없으므로 sample마다 충돌과 joint limit을 검사합니다. 구 실험에서 논문은 batch 중 smoothness 기준으로 "가장 좋은" trajectory를 보고합니다. 검사를 통과하지 못한 sample은 그냥 버립니다. Batch에 sample이 100개나 64개 있으면 통과하는 것이 대개 하나는 있습니다.

MπNet에서는 이 모든 과정 앞에 단계가 하나 더 있습니다. 과제는 목표를 **end-effector pose**로 주는데 CAMPD에는 목표 **joint configuration**이 필요합니다. 그래서 cuRobo의 inverse kinematics (IK) solver가 pose를 feasible한 관절 목표 한 batch로 바꿉니다. 아래 plan time의 "7+", "8+"가 이 시간입니다.

## 예시로 따라가기

**1부. Guidance 가중치가 하는 일.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 어느 denoising step에서 waypoint 하나의 좌표 하나만 보겠습니다.

| | 예측한 noise |
|---|---|
| 장애물 없이, ε(τ, ∅) | 0.20 |
| 장애물 포함, ε(τ, C) | 0.50 |
| Guidance 적용, w = 1 | 2 × 0.50 − 1 × 0.20 = 0.80 |
| Guidance 적용, w = 2 | 3 × 0.50 − 2 × 0.20 = 1.10 |
| Guidance 적용, w = 5 | 6 × 0.50 − 5 × 0.20 = 2.00 |

장애물 때문에 예측이 0.30만큼 움직였습니다. w = 1이면 그 변화가 두 배가 되고, w = 5이면 여섯 배가 됩니다. w가 적당하면 모델이 장애물을 더 진지하게 고려합니다. w가 크면 network가 출력하도록 학습한 범위를 한참 벗어난 값까지 외삽하게 되고, 논문의 w = 5 결과가 나빠지는 이유가 이것입니다.

**2부. 논문에 실린 장면 하나.** Figure 4는 구가 놓인 처음 보는 장면입니다.

![Figure 4. 처음 보는 장면 하나에 대해 CAMPD가 생성한 서로 다른 해 세 개. 파란 구가 장애물, 흰 팔이 시작, 보라색 팔이 목표이고, 노란 선은 end-effector가 지나간 경로입니다. 왼쪽과 가운데: 서로 다른 길로 가는 sample 두 개. 오른쪽: 100개 batch 중 가장 좋은 trajectory. (논문 그림)](fig2.jpg)

세 그림의 노란 선을 비교해 보세요. 가운데 그림에서는 end-effector가 큰 구 위로 높이 돌아가고, 왼쪽 그림에서는 낮게 지나가며, 오른쪽 그림은 batch에서 가장 좋은 것으로 고른 trajectory입니다. 시작도, 목표도, 장애물도 같고 뽑은 noise만 다릅니다.

| 단계 | 일어나는 일 | 논문의 숫자 |
|---|---|---|
| 입력 | 시작과 목표의 관절 각도, 그리고 구 1–10개의 목록 | 구 하나에 숫자 4개 |
| Encoding | 구 하나가 token 하나가 됩니다 | Token 하나에 숫자 64개 |
| Sampling | Trajectory 100개를 DDPM으로 동시에 denoising | 25 step, 모두 합쳐 0.066 s |
| Feasibility 검사 | Sample마다 충돌과 joint limit을 검사 | 평균 79.4%가 통과 (w = 1) |
| Mode | 통과한 sample들이 구의 서로 다른 쪽으로 지나갑니다 | Figure 4의 노란 선 |
| 선택 | 가장 좋은 feasible sample을 실행 | 장면의 97.5%에서 하나 이상 존재 |

0.066 s를 25 step으로 나누면 100개 batch 기준으로 denoising step 하나에 약 2.6 ms입니다. U-Net을 두 번 실행하는 시간이 모두 포함된 값입니다(우리의 계산입니다).

같은 장면을 학습 데이터를 만든 고전적인 파이프라인(RRT-Connect 뒤에 Fatrop)에 주면 trajectory 100개에 16.49 s가 걸립니다. CPU 병렬화가 이상적이라고 가정한 값입니다.

## 결과

모든 실험은 시뮬레이션의 7-DoF Franka Emika Panda로 했고 GPU는 NVIDIA RTX 4090입니다.

구 실험(Table I)의 지표는 다음과 같습니다.

- **T**: trajectory 100개짜리 batch 하나를 생성하는 시간.
- **S** (success): batch 안에 feasible trajectory가 하나라도 있는지.
- **FTR** (feasible trajectories rate): 충돌이 없고 joint limit 안에 있는 sample의 비율.
- **BSD** (best smoothness difference): CAMPD의 가장 좋은 trajectory와 baseline의 가장 좋은 trajectory 사이의 상대적인 smoothness 차이. 양수면 CAMPD가 덜 매끄럽고, 음수면 더 매끄럽습니다.
- **Var**: sample들이 얼마나 퍼져 있는지(trajectory를 따라 joint configuration의 분산을 더한 값). 높을수록 다양합니다.

모든 값은 test 장면에 대한 평균 ± 표준편차입니다.

**실험 1: 무작위 구** (처음 보는 장면 1,000개, DDPM sampler). Baseline은 학습 데이터를 만든 hybrid planner입니다.

| 방법 | T (s) | S % | FTR % |
|---|---|---|---|
| RRT-Connect + Fatrop | 16.49 ± 14.70 | 86.6 ± 34.1 | 해당 없음 |
| CAMPD, w = 1 | 0.066 | 97.5 ± 15.6 | 79.4 ± 31.0 |
| CAMPD, w = 1.5 | 0.066 | 97.4 ± 15.9 | 82.3 ± 30.4 |
| CAMPD, w = 2 | 0.066 | 97.0 ± 17.1 | 82.8 ± 30.7 |
| CAMPD, w = 5 | 0.066 | 97.0 ± 17.1 | 67.9 ± 31.5 |

| 방법 | BSD % | Var |
|---|---|---|
| RRT-Connect + Fatrop | 해당 없음 | 0.5 ± 1.4 |
| CAMPD, w = 1 | 2.2 ± 7.0 | 1.7 ± 3.3 |
| CAMPD, w = 1.5 | 3.9 ± 10.7 | 1.9 ± 3.7 |
| CAMPD, w = 2 | 5.0 ± 12.4 | 2.2 ± 4.5 |
| CAMPD, w = 5 | 9.7 ± 45.2 | 3.7 ± 8.3 |

**실험 2: 일부가 고정된 구 장면에서 MPD와 비교** (처음 보는 장면 600개). 장면의 일부가 고정되어 있습니다. MPD는 학습 때 그 부분을 봤고, CAMPD의 데이터셋에는 그 부분이 없었습니다.

| 방법 | T (s) | S % | FTR % |
|---|---|---|---|
| MPD | 3.165 ± 0.8 | 80.7 ± 39.5 | 59.6 ± 43.4 |
| CAMPD, w = 1.5 | 0.066 | 90.7 ± 29.1 | 73.3 ± 37.5 |

| 방법 | BSD % | Var |
|---|---|---|
| MPD | 해당 없음 | 4.8 ± 6.8 |
| CAMPD, w = 1.5 | −36.0 ± 14.5 | 1.7 ± 3.1 |

**실험 3: MπNet test set** (Table II). Cuboid와 cylinder로 만든 가구 같은 장면입니다. Baseline은 GPU trajectory optimizer인 cuRobo와, depth 영상을 받는 diffusion model로 cuRobo의 초기값을 만들어 주는 DiffusionSeeder입니다. CAMPD의 plan time은 IK 시간 + diffusion 시간으로 적습니다.

![Figure 5. CAMPD가 푼 MπNet test 문제 세 개. 팔이 파란 선반 모양 가구 안쪽과 주변으로 움직이고, 노란 선이 end-effector 경로입니다. (논문 그림)](fig4.jpg)

| Batch 12 | Plan time | Success | Jerk (rad/s³) |
|---|---|---|---|
| cuRobo | 26 ms | 92.0% | 36.5 |
| DiffusionSeeder, 25 iteration | 15 ms | 85.1% | 108.8 |
| DiffusionSeeder, 50 iteration | 17 ms | 85.8% | 103.6 |
| CAMPD, DDPM, w = 1 | 7+20 ms | 90.7% | 26.1 |
| CAMPD, DPM-Solver++, w = 1 | 8+5 ms | 86.9% | 25.9 |
| CAMPD, DPM-Solver++, w = 2 | 8+5 ms | 87.6% | 29.1 |
| CAMPD, DPM-Solver++, w = 5 | 8+5 ms | 78.9% | 41.6 |

| Batch 64 | Plan time | Success | Jerk (rad/s³) |
|---|---|---|---|
| cuRobo | 111 ms | 93.8% | 62.2 |
| CAMPD, DDPM, w = 1 | 8+52 ms | **98.3%** | 37.1 |
| CAMPD, DPM-Solver++, w = 1 | 8+7 ms | 96.2% | 37.2 |
| CAMPD, DPM-Solver++, w = 2 | 8+7 ms | 97.2% | 42.0 |
| CAMPD, DPM-Solver++, w = 5 | 8+7 ms | 93.3% | 75.6 |

**Motion time과 목표 정확도 (Table II)**

| 방법 (batch) | Motion time (s) | Translation error (mm) | Quaternion error (°) |
|---|---|---|---|
| cuRobo (12) | 1.12 | 0.60 | 0.13 |
| DiffusionSeeder, 25 / 50 iteration (12) | 1.26 / 1.26 | 0.98 / 0.95 | 0.93 / 1.44 |
| CAMPD, DDPM (12) | 1.38 | 0.004 | 0.005 |
| CAMPD, DPM-Solver++, w = 1 / 2 / 5 (12) | 1.36 / 1.37 / 1.47 | 0.003 | 0.004 |
| cuRobo (64) | 1.01 | 0.87 | 0.16 |
| CAMPD, DDPM (64) | 1.13 | 0.003 | 0.004 |
| CAMPD, DPM-Solver++, w = 1 / 2 / 5 (64) | 1.14 / 1.14 / 1.22 | 0.003 | 0.004 |

이 숫자들은 이렇게 읽으면 됩니다.

- **CAMPD가 자기 학습 데이터를 만든 planner를 이깁니다**(97.5% 대 86.6%). 저자들은 모델이 많은 장면에서 한꺼번에 배우기 때문에, RRT-Connect를 한 번 돌려서는 놓치는 해의 mode까지 찾을 수 있다고 설명합니다. Hybrid planner가 느린 이유도 RRT-Connect 자체가 자주 실패하기 때문이라고 합니다.
- **품질은 조금 손해를 봅니다.** 가장 좋은 trajectory의 smoothness가 hybrid planner보다 2.2–9.7% 나쁘고, w가 클수록 더 나빠집니다.
- **Guidance에는 적정 범위가 있습니다.** w를 1에서 2로 올리면 feasible 비율이 오릅니다(79.4% → 82.8%). w = 5에서는 67.9%로 떨어지고, MπNet에서는 jerk가 두 배가 되면서(batch 64에서 37.2 → 75.6) success도 내려갑니다.
- **Guidance는 smoothness를 내주고 다양성을 얻습니다.** w가 1에서 5로 가면 BSD는 2.2%에서 9.7%로, Var는 1.7에서 3.7로 올라갑니다. Guidance가 강할수록 trajectory가 직선에서 더 멀리 휘고, 그래서 더 다양해지는 동시에 더 거칠어집니다.
- **± 값이 큽니다.** FTR 79.4 ± 31.0은 feasible 비율이 장면마다 크게 다르다는 뜻입니다. 100%에 가까운 장면이 많고, 유효한 sample이 몇 개뿐인 장면도 있습니다.
- **MPD와 비교하면** CAMPD가 48배 빠르고 success가 높으며, 가장 좋은 trajectory는 36% 더 매끄럽습니다. MPD는 장면의 고정된 부분을 학습 때 이미 봤는데도 이런 결과가 나왔습니다. Sample의 다양성은 MPD가 더 높습니다(variance 4.8 대 1.7). 논문은 MPD의 여러 optimization cost가 서로 균형을 이루기 때문이라고 설명합니다.
- **Sample이 많을수록 유리합니다.** MπNet에서 sample을 12개에서 64개로 늘리면 success가 90.7%에서 98.3%로 올라 cuRobo의 93.8%를 넘습니다. 그래도 시간은 60 ms로, cuRobo의 111 ms보다 짧습니다. Batch 12에서는 cuRobo의 success가 여전히 더 높습니다(92.0% 대 90.7%).
- **DDPM과 DPM-Solver++.** DDPM 25 step에 20–52 ms가 걸리는 것을 solver 3 step은 5–7 ms에 끝냅니다. Success는 batch 12에서 3.8%p(90.7% → 86.9%), batch 64에서 2.1%p(98.3% → 96.2%) 내려가고, jerk는 그대로입니다.
- **목표 정확도는 CAMPD가 거의 오차 없는 수준이고**(0.003–0.004 mm) cuRobo는 1 mm 미만입니다. 우리의 해석으로는 inpainting 때문입니다. CAMPD의 마지막 waypoint가 곧 IK의 해이므로, 남는 오차는 IK solver의 오차뿐입니다.
- **실행 시간이 가장 짧은 동작은 cuRobo가 만듭니다.** Batch 64에서 1.01 s 대 1.13 s입니다.
- **DiffusionSeeder 행은 같은 조건의 비교가 아닙니다.** 숫자를 해당 논문에서 그대로 가져왔고, DiffusionSeeder는 depth 영상을 보는 반면 CAMPD는 정확한 장애물 pose를 받습니다. 저자들은 distance field 계산 시간을 빼 주었고, 이것이 가능한 가장 공정한 비교라고 말합니다.

## 한계

- **충돌이 없다는 보장이 없습니다.** 구 실험에서 sample의 17–32%는 feasible하지 않습니다. 장면 간 표준편차도 약 31%p여서, 어떤 장면에서는 유효한 sample이 아주 적습니다. "Success"는 batch에서 sample 하나가 외부 검사를 통과했다는 뜻일 뿐이고, 구 장면의 2.5–3%에서는 하나도 통과하지 못했습니다.
- **정확한 기본 도형을 가정합니다.** 실제 센서는 구와 상자가 아니라 point cloud를 줍니다. 저자들도 센서 데이터에서 기본 도형을 맞춰 내는 일을 남은 과제로 꼽습니다.
- **데이터가 많이 필요합니다.** MπNet에는 trajectory 100만 개를 썼고, 그것도 test set과 같은 분포에서 뽑았습니다. 그 분포를 벗어나면 얼마나 일반화되는지는 실험하지 않았습니다. 저자들은 학습 장면을 어떻게 sampling하느냐가 성능에 큰 영향을 준다고도 덧붙입니다.
- **시뮬레이션뿐이고 데스크톱 GPU를 씁니다.** 고성능 GPU에 의존한다는 점은 저자들도 직접 언급합니다.
- **명시적인 dynamics가 없습니다.** 논문은 출력이 "후처리 없이" dynamically feasible하다고 하지만, 그 성질은 학습 데이터와 Gaussian smoothing filter에서 나오는 것이지 모델 안의 제약에서 나오는 것이 아닙니다. 논문이 보고하는 feasibility 검사는 충돌과 joint limit까지입니다.
- **구조에 대한 ablation이 없습니다.** 고정 크기 context 벡터를 쓴 경우, dropout 없이 학습한 경우, Gaussian filter를 뺀 경우와의 비교가 없습니다.
- **장애물 사이가 넉넉합니다.** 구 장면은 "로봇이 지나갈 수 있을 만큼 구 사이에 빈 공간이 충분하도록" 만들었습니다. 좁은 통로는 시험하지 않았습니다.
- **서술에 작은 빈틈이 있습니다.** Trajectory 길이 H와 noise schedule이 나오지 않고, MπNet의 두 번째 기본 도형을 한 문장에서는 sphere, 다른 문장에서는 cylinder라고 부릅니다. Hybrid planner의 batch 시간도 본문에서는 16.49 ± 14.73 s, 표에서는 ± 14.70입니다.

## 궁금할 만한 질문

**Q. 다른 방법처럼 point cloud나 영상을 넣으면 안 되나요?**
저자들의 주장은, 물체의 정확한 크기와 위치를 이미 알고 있다면 센서 원본 입력은 encoder 하나와 특정 센서에 대한 의존만 더한다는 것입니다. 기본 도형 목록은 아주 작고 어떤 경로로든 얻을 수 있습니다. 대신 누군가 그 기본 도형을 만들어 주어야 합니다. 논문은 실제 장면에서 이 일을 남은 과제로 적습니다.

**Q. Network 하나가 어떻게 장애물 1개와 10개를 모두 처리하나요?**
장애물은 하나씩 같은 작은 MLP로 encoding되어 token 하나가 됩니다. 그다음 cross-attention이 trajectory feature마다 token이 몇 개든 그 전체에 대한 가중합을 계산합니다. Network 안에는 장애물 개수에 따라 크기가 달라지는 부분이 없습니다. 가중합은 목록의 순서와도 관계가 없습니다(우리의 해석이고, 논문은 순서에 대해 따로 말하지 않습니다).

**Q. 모델이 어떻게 자기 학습 데이터를 만든 planner보다 잘할 수 있나요?**
비교 기준은 장면마다 "100개 batch 안에 feasible trajectory가 있는가"입니다. Hybrid planner는 test 장면의 13.4%에서 실패하고, 논문은 RRT-Connect의 낮은 성공률을 약점으로 지목합니다. Diffusion model은 2,400개 장면의 해를 봤고, 저자들의 표현으로는 "feasible trajectory의 전역 분포"를 배웁니다. 그래서 새 장면에서 planner가 찾지 못했을 종류의 해도 만들어 낼 수 있습니다. 모델이 따라 배운 것은 planner가 **성공한** 경우뿐이라는 점도 기억할 만합니다.

**Q. Guidance 가중치가 크면 왜 나빠지나요?**
Guidance는 두 network 출력의 차이에 가중치를 곱합니다. w = 5이면 결과가 조건부 변화의 여섯 배가 되는데, network가 학습 중에 낸 적이 없고 sampler도 상정하지 않은 값입니다. Trajectory가 직선에서 멀리 밀려나면서 smoothness가 나빠지고(BSD 9.7%, jerk 75.6) 결국 feasibility도 떨어집니다(FTR 67.9%).

**Q. DDPM과 DPM-Solver++ 중 무엇을 써야 하나요?**
쓸 수 있는 시간에 따라 다릅니다. MπNet에서 sample 64개일 때 DPM-Solver++는 7 ms에 96.2–97.2%, DDPM은 52 ms에 98.3%입니다. 구 장면에서는 DPM-Solver++를 시험하지 않았습니다.

**Q. 이것만으로 완전한 planner인가요?**
아닙니다. Completeness나 충돌에 대한 보장이 없고, sample을 걸러 낼 외부 collision checker가 필요하며, 목표가 end-effector pose로 주어지면 IK solver도 필요합니다. 아주 빠른 후보 생성기입니다. 논문의 success rate는 생성기에 검사까지 더한 결과입니다.

**Q. 직접 돌려 보려면 무엇이 필요한가요?**
구현은 공개되어 있습니다. 그 밖에 학습 데이터를 만들 고전적인 planner(구 모델에 trajectory 113,469개, MπNet에 100만 개), GPU(논문의 시간은 RTX 4090 기준), collision checker가 필요합니다. 학습에 걸리는 시간은 논문에 나오지 않습니다.

## 실전 관점

**주차 스택에서의 위치.** Sampling-based 주차 planner 앞에 두는 sampler입니다. Learned sampling planner에서 network가 맡는 역할과 같습니다. Network가 제안하고 sampling-based planner가 검증하고 고칩니다. 끌리는 점은 두 가지입니다.

- **Multi-modality.** 한 batch 안에 "왼쪽에서 후진으로 진입"과 "전진으로 들어갔다가 후진"이 서로 다른 mode로 함께 들어 있을 수 있습니다. 출력이 하나인 예측 모델은 이것을 놓칩니다. LA3T\*(T-ASE 2025)는 이미 network의 confidence를 보고 학습된 sample을 얼마나 믿을지 정하는데, CAMPD batch의 feasible 비율은 그 confidence 신호로 쓰기에 알맞습니다.
- **입력 형식.** 주차된 차는 방향이 있는 상자 [x, y, θ, 길이, 폭], 기둥은 원, 주차 칸은 pose로 두고 모두 주차 칸 좌표계로 표현합니다. 주차된 차의 수가 달라져도 cross-attention이 처리합니다. Bird's-eye-view 영상보다 가볍고, 영상에 왜곡이 있는 AVM 카메라에 모델이 묶이지 않습니다.

**실제 차에서 문제가 될 부분.**

- **좁은 주차 칸.** 장애물 사이에 빈 공간을 두고 만든 열린 구 장면에서도 sample의 5분의 1에서 3분의 1이 이미 feasible하지 않습니다. 여유가 30 cm인 곳에서는 유효한 비율이 훨씬 낮을 것입니다. 이 모델만 단독으로 쓰면 좁은 주차의 신뢰성은 오히려 떨어집니다.
- **Kinematics.** 차의 경로로 학습한 diffusion model은 (x, y, θ) sequence를 출력하는데, 이 값은 차의 kinematics를 대략적으로만 만족합니다. Gaussian filter는 옆으로 미끄러지는 오차를 없애지 못하고, 기어가 바뀌는 cusp를 뭉개 버립니다.
- **기본 도형 맞추기.** 차에서는 장애물 정보가 AVM과 LiDAR에서 나옵니다. 이것을 깔끔한 상자와 원으로 바꾸는 일은 논문이 남겨 둔 인식 문제입니다.
- **계산 자원.** 논문의 시간은 차량 탑재 컴퓨터가 아니라 RTX 4090에서 잰 값입니다.

**일주일 안에 해 볼 실험.** 주차된 차 상자를 무작위로 배치한 좁은 주차 문제를 수천 개 만들어 TargetTree-RRT\*로 풀고, 상자 token을 쓰는 작은 CAMPD 방식 1D U-Net을 학습합니다(구현이 공개되어 있습니다). 그다음 그 sample을 planner의 learned sampling 분포로 쓰고, 첫 해를 찾을 때까지의 시간을 uniform sampling, 그리고 기존 learned sampling network와 비교합니다. 논문의 ± 31을 보면 장면마다 차이가 클 것이므로 장면별 feasible 비율도 함께 보고합니다.

**논문 아이디어.** 방향은 두 가지입니다. (1) 차를 위한 kinematics 일관 diffusion. Pose를 생성하는 대신 제어 입력(곡률과 기어)을 생성하고 적분해서, 모든 sample이 구조상 주행 가능하도록 만듭니다. (2) Guidance 가중치 w를 인식 confidence에 연동해 실행 중에 조절합니다. 주차 칸 검출이 불확실하면 w를 낮추고 planner가 더 넓게 탐색하게 합니다.

## 용어 정리

- **Diffusion model (DDPM)**: noise를 점점 더하는 과정을 거꾸로 되돌려, noise를 데이터로 바꾸는 법을 배우는 생성 모델.
- **Context**: 모델에 조건으로 주는 장애물 기술의 집합. 장애물 하나가 벡터 하나입니다.
- **Cross-attention**: 한 feature 집합이 다른 token 집합에 질의하는 layer. 여기서는 trajectory가 장애물에 질의합니다.
- **Classifier-free guidance**: 조건이 있는 예측과 없는 예측을 가중치 w로 섞어 조건의 영향을 키우는 기법.
- **Multi-modal**: 평균 하나가 아니라 서로 다른 해 여러 개(장애물의 왼쪽 또는 오른쪽으로 지나가기)를 내는 성질.
- **DPM-Solver++**: denoising step 몇 번(여기서는 3번)이면 되는 빠른 sampler.
- **Inpainting**: denoising step마다 일부 항목(여기서는 시작과 목표)을 고정해 출력이 그 값을 정확히 만족하게 하는 기법.
- **FTR (feasible trajectories rate)**: 생성한 sample 중 충돌이 없고 joint limit 안에 있는 것의 비율.
