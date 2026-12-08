> **TL;DR** RRT\*former는 RRT\*의 무작위 sampler를 작은 Transformer로 바꿉니다. 이 Transformer는 CNN을 거친 지도와 지금까지 뽑은 node들을 읽고 다음 sample 점을 출력합니다. Sample의 절반은 여전히 uniform입니다. 무작위 2D 지도 500개에서 첫 path를 찾을 때까지 tree node가 RRT\*의 286.0개 대신 79.7개면 되고, 그 첫 path도 12% 짧습니다. 다만 두 가지를 기억해야 합니다. 실제 걸리는 시간은 기본 RRT\*가 여전히 더 빠르고(0.15 s 대 0.40 s), 18 s 동안 최적화한 뒤에는 RRT\*의 path가 더 짧습니다.

| 한눈에 보기 | |
|---|---|
| **과제** | 장애물이 있는 2D와 3D 지도에서 점 로봇의 충돌 없는 최단 경로 찾기 |
| **입력 → 출력** | Occupancy / cost map + 지금까지 뽑은 node → RRT\*의 다음 sample 점 |
| **핵심 아이디어** | Sampling을 다음 token 예측으로 봅니다. Transformer encoder가 sample 이력을 sequence로, CNN 지도 feature를 positional encoding으로 받아 다음 sample을 회귀하고, 비율 α로 uniform sampling과 섞습니다 |
| **실험 환경** | 무작위 2D 지도 약 500개(100 × 100, 원형 장애물)와 3D 지도 500개(50 × 50 × 50, 구), 움직이는 장애물이 있는 Gazebo TurtleBot3 실행 한 번 |
| **대표 결과** | 2D에서 첫 path까지 node 79.70개, RRT\* 286.04개, NIRRT\* 164.56개. 첫 path 비용 139.45 대 159.00(RRT\*) |
| **코드** | 공개: github.com/fengmingyang666/RRTformer |

## 왜 이 논문인가

이번 묶음에서 learned sampling 주차 planner와 가장 가까운 논문입니다. 질문은 committed trajectory distribution planner(IROS 2023)나 LA3T\*(T-ASE 2025)와 같습니다. Sampling-based planner는 sample 대부분을 낭비하니, 어디서 sampling할지 network가 알려 주게 하고, 안전성과 완전성을 위해 planner는 바깥에 그대로 둡니다.

다른 점은 **network가 무엇을 보느냐**입니다. 대부분의 learned sampler는 지도를 한 번 보고 "유망한 영역"을 칠합니다. 이 논문의 network는 지금까지 만든 tree도 보고, 매 iteration마다 다시 호출됩니다. Planning 도중에 이웃 차가 통로로 들어오면, 다음 호출은 이미 그 차를 봅니다.

논문이 짧고 실험이 단순해서(원 사이를 움직이는 점 로봇) 쉽게 읽힙니다. 그런데 표에는 본문이 그냥 넘어가는 결과가 두 개 있고, 이 연구를 발전시키려는 사람이라면 둘 다 알아야 합니다.

## 먼저 알아둘 것

- **RRT\*.** 시작점에서 tree가 자랍니다. 매 iteration마다 점 하나를 sampling하고, 가장 가까운 tree node를 찾고, 그 node에서 sample 쪽으로 정해진 step size만큼 나아가며, 그 짧은 선분이 충돌하지 않으면 새 node를 추가합니다. 이어서 RRT\*는 **rewire**를 합니다. 근처 node들이 새 node를 거치면 더 짧은 path를 얻는지 확인하고 다시 연결합니다. Sample이 충분하면 path는 최단 경로로 수렴합니다.
- **Uniform sampling과 그것이 낭비인 이유.** 기본 RRT\*는 지도 전체에서 고르게 sample을 뽑습니다. 대부분은 좋은 path가 지나갈 수 없는 곳에 떨어집니다. "Learned sampling" 연구는 모두 sample을 쓸모 있는 곳으로 옮기려는 시도입니다.
- **Transformer encoder와 attention.** Transformer는 항목(token)들의 sequence를 받습니다. 각 layer에서 모든 token이 다른 모든 token을 보고 가중 평균을 내는데, 가중치는 token끼리 얼마나 잘 맞는지에서 **attention** 식으로 계산합니다. 단어의 의미가 멀리 떨어진 단어에 따라 달라지는 문장을 다루려고 만든 구조입니다.
- **Positional encoding.** Attention 자체에는 순서나 위치 개념이 없습니다. Positional encoding은 각 token이 어디 있는지 알려 주려고 더하는 벡터입니다. 언어 모델에서는 단어의 순번이고, 여기서는 공간과 지도 정보를 담습니다.
- **NRRT\*와 NIRRT\*.** 두 learned baseline입니다. Neural RRT\*는 planning을 시작하기 전에 지도 이미지에 CNN을 돌려 최적 path가 있을 법한 영역을 예측합니다. Neural Informed RRT\*는 free space의 point cloud에 PointNet을 쓰고, 예측한 영역을 Informed RRT\*의 informed set 타원과 결합합니다.

## 문제

| 접근 | Sampling을 이끄는 방식 | 부족한 점 (논문의 설명) |
|---|---|---|
| Uniform (RRT\*) | 이끌지 않음 | 복잡한 지도에서 쓸모없는 sample이 많습니다 |
| 손으로 만든 heuristic (Informed RRT\*, potential field) | 타원, 또는 목표 쪽 인력과 장애물의 척력 | 사람이 설계해야 하고, 새롭거나 복잡한 환경에 맞추기 어렵습니다 |
| 영역 예측기 (CNN을 쓰는 NRRT\*, PointNet을 쓰는 NIRRT\*, Motion Planning Transformers) | 지도에서 sampling 영역을 예측 | 영역이 sampling 시작 전에 정해지고, sampling이 진행되는 동안 갱신되지 않습니다 |
| MPNet | MLP가 encoding한 환경과 이전 점들을 받아 다음 점을 예측 | MLP는 긴 sequence를 잘 다루지 못해서 긴 path가 어렵습니다 |
| NEXT | 탐색 방향을 reinforcement learning (강화학습)으로 학습 | 작업 공간 전체를 격자로 encoding한 입력이 필요하고, 환경을 직접 읽지 않고 학습으로 인식해야 합니다 |
| Transformer를 쓰는 sampling dictionary (Johnson et al.) | Sample마다 분포 영역을 예측 | 분포만 조정하고, 정확한 sample 점은 주지 않습니다 |

논문의 형식적인 문제는 일반적인 최단 경로 planning입니다. Path P = {x_0, …, x_n}의 모든 node와 연속한 node 사이의 모든 직선 선분이 free space에 있어야 하고, x_0은 시작점, x_n은 목표점입니다. 비용은 유클리드 길이의 합입니다.

```
Cost_P = Σ_{i=1..n}  sqrt( Σ_{j=1..d} ( x_i(j) − x_{i−1}(j) )² )
```

말로 풀면, 선분들의 직선 길이를 모두 더한 것이고 d는 2 또는 3입니다. Path (0,0) → (3,4) → (6,8)의 비용은 5 + 5 = 10입니다.

방법을 위한 정의가 두 개 더 있습니다. 장애물 집합은 매 step 바뀔 수 있고 `ΔX_obs = f(Env(t), t, x_t)`로 씁니다. 여기서 f는 시각 t에 로봇 위치에서 센서가 알려 주는 정보를 뜻하고, 정적인 지도에서는 변화가 0입니다. 그리고 설계할 대상은 현재 지도와 지금까지의 tree를 모두 쓰는 sampler입니다.

```
x_next = Sampler( f, X_tree(t) )
```

말로 풀면, 다음 sample은 최신 장애물 정보와 시각 t 이전에 뽑은 모든 node의 함수입니다.

## 핵심 아이디어

언어 모델은 지금까지의 단어로 다음 단어를 예측합니다. RRT\*former는 지도를 문맥으로 삼아 **지금까지의 sample로 다음 sample을** 예측합니다. Tree에 이미 있는 node들이 "문장"이고, 지도의 CNN feature가 각 node 주변 세상이 어떻게 생겼는지 모델에 알려 주며, 출력은 공간의 점 하나입니다. 그다음 RRT\*는 sample을 받았을 때 늘 하던 일을 합니다. 가장 가까운 node 찾기, steer, 충돌 검사, rewire입니다.

**비유.** 휴대폰 키보드의 자동 완성을 떠올려 봅시다. 지금까지 입력한 내용과 문맥을 보고 다음 단어를 제안하는데, 대개는 원하던 단어입니다. 하지만 제안만 계속 누르면 같은 말을 맴돌 수 있어서, 가끔은 직접 단어를 입력합니다. RRT\*former에서 제안은 Transformer의 sample이고, 직접 입력하는 단어는 uniform 무작위 sample이며, α는 직접 입력하는 빈도입니다.

| | 영역 예측기 (NRRT\*, NIRRT\*) | RRT\*former |
|---|---|---|
| Network 입력 | 지도(이미지 또는 point cloud), 시작점, 목표점 | 지도 **그리고** 지금까지 뽑은 node |
| Network 출력 | Sampling할 영역 | 점 하나, 즉 다음 sample |
| 호출 시점 | Sampling 시작 전(논문의 설명대로라면) | Uniform이 아닌 sampling step마다 |
| 지도 변화에 대한 반응 | 영역을 다시 계산할 때만 | 내장됨. 호출할 때마다 현재 지도를 씀 |

## 작동 방식

```flow
1. 학습 데이터 만들기 | 무작위 지도 8,000개를 각각 A\*로 풉니다. Path의 모든 앞부분이 예시 하나가 됩니다. 처음 n개 node → n+1번째 node.
2. 지도 feature 추출 | 3×3 convolution 세 개가 cost map을 같은 크기의 64채널 feature map으로 바꿉니다.
3. 이력 encoding | 지난 sample node들을 padding하고 64차원으로 embedding한 뒤, 지도 feature를 positional encoding으로 결합합니다.
4. 다음 sample 예측 | Transformer encoder layer 6개가 2D 또는 3D 점 하나를 출력합니다.
5. Uniform sampling과 섞기 | 확률 α = 0.5로 network를 무시하고 uniform하게 뽑습니다.
6. RRT\* 실행 | 가장 가까운 node, step size 4로 steer, 충돌 검사, rewire. Sample이 목표에 충분히 가까우면 멈춥니다.
```

![Figure 1. Sampler 구조. 위: feature extractor. 2D 지도나 3D voxel 지도에 convolution 세 개(16, 32, 64채널)를 적용해 같은 크기의 feature map을 만듭니다. 아래, 오른쪽에서 왼쪽으로: 이전 sample(파란 점, 시작점은 초록)을 positional encoding을 통해 지도 feature와 결합하고, N개의 Transformer encoder layer를 거쳐 새 sample(빨간 점)이 나옵니다. 왼쪽 아래: condition validator가 새 sample이 목표에 가까운지 확인하고, 아니면 sample을 이력에 붙인 뒤 loop를 반복합니다. (논문 그림)](fig1.jpg)

### 1단계: 학습 데이터 만들기

저자들은 무작위 환경 8,000개를 만들고, 각각 A\*로 최적 path를 계산합니다. 각 path에서 다음 형태의 학습 예시를 잘라 냅니다.

```
( first n nodes of the A* path,  node n+1 of the A* path,  map at step n )
```

말로 풀면, 최적 path의 앞부분과 지도가 주어졌을 때 그 path의 다음 점이 정답입니다. Node가 20개인 path에서는 이런 예시가 최대 19개 나옵니다.

Loss는 예측한 다음 node와 실제 다음 node 사이의 mean squared error입니다.

```
L_MSE = (1/N) · Σ_i ( x_new_i − x̂_new_i )²
```

N은 batch 크기입니다. 모델이 (52, 40)을 예측했는데 A\* path가 (50, 44)로 이어진다면, 이 예시는 평균을 내기 전에 2² + 4² = 20을 보탭니다. CNN과 Transformer는 end-to-end로 함께 학습하므로, CNN은 Transformer에 필요한 feature를 뽑도록 배웁니다.

설정은 Adam, learning rate 0.0001(고정), batch 크기 2D 256과 3D 128, RTX 3090 한 장입니다. Epoch 수와 학습 시간은 나와 있지 않습니다.

학습 때 모델이 무엇을 보는지 짚어 두겠습니다. 최적 path의 깨끗하고 순서 있는 앞부분입니다. 실행 때는 자라는 **tree**의 node들을 보는데, 여기에는 좋은 path와 전혀 상관없는 uniform sample의 가지도 섞여 있습니다. 논문은 이 차이를 다루지 않습니다.

### 2단계: 지도 feature 추출

환경은 2D 또는 3D cost map입니다. 3 × 3 kernel과 padding 1을 쓰는 convolution layer 세 개(2D CNN 또는 3D CNN)를 거치므로 공간 크기는 바뀌지 않습니다. Figure 1에는 Conv3-16, Conv3-32, Conv3-64와 그 사이의 ReLU가 표시되어 있어서, 채널 수가 1 → 16 → 32 → 64로 늘어납니다. 크기 (1, height, width)인 2D 지도의 출력은 (d_model, height, width)이고 d_model = 64입니다. 이제 지도의 모든 cell이 주변(3 × 3 layer 세 개면 7 × 7 창)을 64개 숫자로 기술합니다. 빈 공간인지, 장애물 가장자리인지, 틈인지 같은 정보입니다.

### 3단계: 이력 encoding

**Token.** 지난 sampling node `X_tree`가 입력 sequence입니다. 개수가 시간에 따라 늘기 때문에 정해진 최대 길이까지 padding합니다(그 값은 나와 있지 않습니다). 좌표 2개 또는 3개로 된 각 node를 linear layer 하나로 64차원 벡터로 바꿉니다.

**Positional encoding.** 지도가 들어오는 곳이 여기입니다. 논문은 CNN feature를 positional encoding의 입력으로 쓰고 "주파수가 다른 sine과 cosine 함수로 encoding한다"고 쓰며, 2D에 대해 다음 식을 줍니다.

```
PE(x, y, 2i)   = sin( x / 10000^(2i / d_model) )
PE(x, y, 2i+1) = cos( y / 10000^(2i / d_model) )
```

(x, y)는 위치이고 i는 64차원을 두 개씩 묶은 번호입니다. 말로 풀면, 짝수 차원에는 x 좌표의 sine파, 홀수 차원에는 y 좌표의 cosine파가 들어가고, i가 커질수록 파장이 길어집니다. 그래서 가까운 위치는 비슷한 code를, 먼 위치는 다른 code를 받습니다. (30, 70)에 있는 node라면 i = 0에서 sin(30) ≈ −0.99와 cos(70) ≈ 0.63이고, i = 16에서는 나누는 값이 10000^0.5 = 100이므로 sin(0.3) ≈ 0.30과 cos(0.7) ≈ 0.76입니다.

적힌 식은 좌표에만 의존하고, CNN feature 값이 여기에 어떻게 합쳐지는지 논문은 보여 주지 않습니다. 본문과 Figure 1에 대한 우리의 해석은, 각 node token이 자기 위치와 그 위치에서 CNN이 찾은 것을 모두 반영한 code를 받고, 그 합을 encoder가 본다는 것입니다. 공개된 코드를 보면 확인할 수 있을 것입니다.

### 4단계: 다음 sample 예측

Transformer의 encoder 절반만 씁니다. Layer 6개, d_model = 64, attention head 6개입니다. 모델 parameter는 2D에서 0.52M, 3D에서 0.56M으로 작습니다. (우리가 덧붙이자면, 표준 multi-head attention layer는 d_model이 head 수로 나누어떨어져야 하는데 64는 6으로 나누어떨어지지 않습니다. 그러니 코드는 적힌 숫자와 어딘가 다를 것입니다.)

핵심 연산은 attention입니다.

```
Attention(Q, K, V) = softmax( Q · Kᵀ / sqrt(d_k) ) · V
```

Q(query), K(key), V(value)는 token 벡터에 서로 다른 linear 변환 세 개를 적용한 것이고, d_k는 key의 차원입니다. 말로 풀면, 모든 node가 질문(query)을 던지고, 모든 node가 꼬리표(key)를 내밀며, 내적이 둘이 얼마나 맞는지 점수를 매기고, softmax가 점수를 합이 1인 가중치로 바꾸고, 각 node의 출력은 다른 node들의 value를 그 가중치로 평균한 것입니다. Token 두 개짜리 예시를 보면, 한 node에서 다른 두 node로의 점수가 2와 0이면 가중치는 약 0.88과 0.12이고, 출력은 첫째 node value의 88%와 둘째의 12%입니다.

이렇게 해서 node 하나가 sequence가 아무리 길어도 앞선 **모든** node의 위치와 그 주변 지도 모양을 고려할 수 있습니다. Attention과 fully connected layer를 거치면 출력은 크기 2(또는 3)인 벡터 하나, 즉 새 sample입니다. Token 출력의 sequence가 어떻게 이 점 하나로 줄어드는지, 목표 위치를 모델에 어떻게 알려 주는지는 논문에 나와 있지 않습니다.

출력은 분포가 아니라 점입니다. 지도와 tree가 같으면 모델은 같은 sample을 제안합니다.

### 5단계: Uniform sampling과 섞기

섞는 sampler(논문의 Algorithm 3)는 세 줄입니다.

```
draw r uniformly in [0, 1]
if r ≤ α:  x_rand = uniform sample over the space
else:      x_rand = Transformer( X_tree, Conv(Env) )
```

α는 uniform sample을 뽑을 확률입니다. α = 1이면 기본 uniform sampling, α = 0이면 network만 쓰는 것이고, 실험에서는 α = 0.5를 씁니다. 논문은 uniform sample을 남겨 두는 이유를 두 가지 듭니다. Probabilistic completeness (확률적 완전성)를 지키고(주장만 하고 증명은 없음), 모델이 놓치는 영역도 계속 탐색하게 하기 위해서입니다.

![Figure 2. 같은 2D 지도(위)와 3D 지도(아래)에서 α 값 세 가지에 따른 tree. 왼쪽 α = 1(uniform만): 파란 node가 사방에 있습니다. 가운데 α = 0.5: node가 훨씬 적고, 우리가 범례를 읽기로는 파랑(uniform)과 주황(network)이 섞여 있습니다. 오른쪽 α = 0(network만): node가 초록 path 위에 거의 정확히 놓입니다. 시작점은 초록, 목표는 보라, 장애물은 빨강입니다. (논문 그림)](fig2.jpg)

### 6단계: RRT\* 실행

나머지는 논문의 Algorithm 1, 즉 표준 RRT\*입니다.

1. 센서가 알려 준 내용으로 장애물 집합을 갱신합니다. `X_obs ← X_obs ∪ ΔX_obs`.
2. 섞는 sampler에서 `x_rand`를 얻습니다.
3. 가장 가까운 tree node를 찾고, 거기서 `x_rand` 쪽으로 최대 step size ε만큼 steer해서 `x_next`를 얻습니다.
4. 선분이 충돌하지 않으면 `x_next`를 추가하고 근처 node를 rewire합니다.
5. 목표가 tree에 들어갈 때까지 반복하고, path를 읽어 냅니다.

그러니 network의 출력은 **뻗어 나갈 방향**일 뿐입니다. 나쁜 제안의 비용은 충돌 검사 한 번이고, 잘못된 node가 tree에 들어갈 수는 없습니다.

**Condition validator.** Sequence 모델에는 생성을 언제 멈출지 정하는 규칙이 필요합니다. 언어 모델은 stop token이나 길이 제한을 씁니다. 여기서는 기하학적 규칙을 씁니다. 새 sample이 목표에서 threshold 거리 안에 들어오면 sampling을 멈추고 path를 출력합니다. Threshold 값은 나와 있지 않습니다.

**실험 설정.** 100 × 100 지도에서 step size 4(3D도 같음)입니다. 논문은 "rewire radius"를 0으로 적는데, 글자 그대로라면 rewiring이 꺼집니다. 그런데 보고된 path 비용은 18 s 최적화 동안 실제로 줄어드므로, 코드에서는 이 값이 다른 뜻일 것입니다. 논문은 설명하지 않습니다.

## 예시로 따라가기

**1부. 100 × 100 지도에서의 iteration 두 번.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. Step size 4와 α = 0.5는 논문과 같습니다.

| Iteration | 일어나는 일 |
|---|---|
| 현재 상태 | Tree에는 시작점 (5, 5)와 node 두 개 (8.2, 7.4), (11.5, 9.7)이 있습니다. 목표는 (90, 90)입니다. |
| 1: 뽑기 | r = 0.73 > 0.5이므로 Transformer를 씁니다. 지도가 CNN을 거치고, node 세 개가 token 세 개가 되며, 모델이 x_rand = (15.0, 12.0)을 출력합니다. |
| 1: steer | 가장 가까운 node는 4.19 떨어진 (11.5, 9.7)입니다. Sample 쪽으로 4만큼 나아가면 x_next = (14.84, 11.90)입니다. |
| 1: 검사 | 선분이 비어 있습니다. Node를 추가하고, 이제 이력에는 node가 네 개입니다. |
| 2: 뽑기 | r = 0.21 ≤ 0.5이므로 uniform sample (62, 80)을 뽑습니다. |
| 2: steer | 가장 가까운 node는 (14.84, 11.90)입니다. (62, 80) 쪽으로 4만큼 나아가면 주 가지 옆쪽에 새 node가 생깁니다. |
| 이후 | 다음 Transformer 호출은 옆쪽 node를 포함해 node 다섯 개를 봅니다. 원형 장애물이 직선 방향을 막고 있다면, 모델이 그 장애물을 돌아가는 점을 제안할 수 있게 해 주는 것은 최근 node 주변의 지도 feature입니다. |

**2부. 논문에서 본 α의 효과.** Figure 2와 Table I이 실제 실행에서 같은 이야기를 보여 줍니다. 숫자는 무작위 2D 지도 500개의 평균입니다.

| α | 평균 node 수 | 성공률 (%) |
|---|---|---|
| 0 (network만) | 47.02 | 84.14 |
| 0.5 (섞음) | 79.70 | 100.00 |
| 1 (uniform만) | 275.14 | 100.00 |

Network만 쓰면 tree가 47 node로 아주 작지만, planning 문제 여섯 개 중 하나를 풀지 못합니다. Uniform만 쓰면 모두 풀지만 node가 거의 여섯 배입니다. 반반 섞으면 node 79.70개로 모두 풀고, uniform보다 node가 71% 적습니다.

논문은 α = 0에서의 실패를 "줄어든 무작위성"으로 설명합니다. 현재 지도와 이전 node에 집중하다 보면 모델이 일부 영역을 놓칠 수 있다는 것입니다. 우리의 해석은 한 걸음 더 나아갑니다. 모델이 결정론적이어서, 제안한 확장이 충돌하면 tree가 바뀌지 않고, 다음 호출은 같은 입력을 받아 같은 막힌 제안을 돌려줍니다. 다른 곳에 node를 더해 줄 uniform sample이 없으면 탐색이 앞으로 나아가지 못합니다. 실행이 몇 iteration 뒤에 실패로 처리되는지는 논문에 나와 있지 않습니다.

## 결과

**실험 구성.** 무작위 2D 장면 약 500개(100 × 100, 원형 장애물 16–20개, 반지름 0–12)와 무작위 3D 장면 약 500개(50 × 50 × 50, 구형 장애물 6–10개)입니다. Baseline은 RRT\*, NRRT\*, NIRRT\*이고, 두 learned baseline에는 NIRRT\* 논문이 제공한 PointNet 모델을 씁니다. Metric은 모두 장면 평균이며, 첫 path를 찾는 데 걸린 **Time**, 그때 tree의 **Nodes**, 필요한 **Iterations**, **Initial cost**(첫 path의 길이), **Final cost**(18 s 추가 최적화 뒤의 길이)입니다.

**첫 path를 찾는 데 드는 노력 (2D / 3D)**

| 방법 | Time (s) | Nodes | Iterations |
|---|---|---|---|
| RRT\* | **0.15 / 0.04** | 286.04 / 86.45 | 335.19 / 98.09 |
| NRRT\* | 0.80 / 0.72 | 202.45 / 35.99 | 314.91 / 54.19 |
| NIRRT\* | 1.37 / 1.44 | 164.56 / 35.49 | 211.96 / 53.12 |
| RRT\*former | 0.40 / 0.29 | **79.70 / 16.65** | **159.22 / 36.81** |

**Path 길이 (2D / 3D)**

| 방법 | Initial cost | 18 s 뒤 final cost |
|---|---|---|
| RRT\* | 159.00 / 105.26 | **128.67 / 77.71** |
| NRRT\* | 151.53 / 98.49 | 132.47 / 79.16 |
| NIRRT\* | 147.13 / 97.67 | 132.10 / 80.26 |
| RRT\*former | **139.45 / 94.82** | 129.36 / 78.27 |

![Figure 3 (a)와 (b), 2D. 왼쪽: 점 하나가 지도 하나이고, x는 NRRT\*의 첫 path 길이, y는 RRT\*former의 첫 path 길이입니다. 대부분의 점이 대각선 아래에 있으므로 대개 RRT\*former의 첫 path가 더 짧습니다. 오른쪽: 첫 path를 찾은 뒤 시간에 따른 평균 path 비용. 주황(RRT\*former)은 가장 낮게 시작해 일찍 평평해지고, 검정(RRT\*)은 가장 높게 시작해 빠르게 떨어지며 끝 무렵 주황과 만납니다. 회색(NRRT\*)과 파랑(NIRRT\*)은 위에 머뭅니다. (논문 그림)](fig3.jpg)

![Figure 3 (c)와 (d), 2D. 시험 지도마다 값 하나. 왼쪽: 첫 path를 찾았을 때의 node 수. 주황(RRT\*former)이 검정(RRT\*), 회색(NRRT\*), 파랑(NIRRT\*) 아래에 낮은 띠를 이룹니다. 오른쪽: 첫 path까지 걸린 시간. 여기서는 검정(RRT\*)이 가장 낮은 띠이고, 주황은 그 위에 있으며 몇 초짜리 spike가 있고, 파랑이 가장 높습니다. (논문 그림)](fig4.jpg)

숫자를 읽는 법은 다음과 같습니다.

- **진짜 이득은 sample 효율입니다.** 첫 path를 얻는 데 RRT\*former는 2D에서 RRT\*보다 node가 72% 적고(79.70 대 286.04) 3D에서 81% 적습니다(16.65 대 86.45). 가장 좋은 learned baseline인 NIRRT\*와 비교하면 node가 약 절반입니다(52%, 53% 적음).
- **실제 시간은 learned baseline보다 빠르고 RRT\*보다 느립니다.** 2D에서 0.40 s로 0.80 s, 1.37 s보다 빠릅니다. 하지만 기본 RRT\*는 2D에서 0.15 s, 3D에서 0.04 s입니다. 논문 본문은 이 방법이 RRT\*에 비해서도 "시간을 크게 줄인다"고 쓰는데, 논문 자신의 표와 Figure 3 (d), (h)는 반대를 말합니다. 시간을 iteration 수로 나누면(우리 계산) 2D에서 iteration당 RRT\*former 약 2.5 ms, RRT\* 0.45 ms이고, 3D에서 7.9 ms 대 0.41 ms입니다. 적어도 충돌 검사가 거의 공짜인 점 로봇에서는, network 호출 비용이 아낀 sample의 비용보다 큽니다.
- **첫 path는 더 짧습니다.** 2D에서 RRT\*의 159.00 대비 139.45(12% 짧음), 3D에서 105.26 대비 94.82(10% 짧음)입니다. 모델이 A\* path로 학습했으므로 sample이 짧은 경로 근처에 놓입니다.
- **18 s 뒤에는 기본 RRT\*가 가장 좋습니다.** Final cost는 2D에서 128.67 대 129.36, 3D에서 77.71 대 78.27입니다. 논문도 final cost가 RRT\*보다 "약간 높다"고 인정합니다. NRRT\*와 NIRRT\*는 확실히 더 나쁘게 끝납니다(2D에서 약 132). 그러니 초록의 "최적성 개선"은 첫 path에 대해서는 맞지만 수렴한 path에 대해서는 아닙니다.
- **표에는 편차가 없습니다.** Figure 3 (c)와 (d)를 보면 지도마다 값이 많이 다르고, 몇몇 지도에서 RRT\*former의 시간이 4 s를 넘는 spike가 있습니다(그래프를 읽은 값).

![Figure 3 (e)와 (f), 3D. 3D 지도에 대한 (a), (b)와 같은 그래프. 왼쪽: 첫 path 길이, x축이 NRRT\*, y축이 RRT\*former. 오른쪽: 시간에 따른 비용. 주황(RRT\*former)이 가장 낮게 시작하지만, 검정(RRT\*)이 약 2.5 s 안에 learned baseline 아래로 내려와 주황과 합류합니다(그래프를 읽은 값). (논문 그림)](fig5.jpg)

![Figure 3 (g)와 (h), 3D. 왼쪽: 지도별 첫 path까지의 node 수. 주황이 가장 낮은 띠입니다. 오른쪽: 지도별 첫 path까지의 시간. 검정(RRT\*)이 가장 낮고, 주황이 조금 위에 있으며, 두 learned baseline은 1.0–1.5 s 근처에 있습니다. (논문 그림)](fig6.jpg)

그래프를 읽다 보면 불일치가 하나 더 있습니다. Figure 3 (h)에서 회색 NRRT\* 곡선이 파란 NIRRT\* 곡선 **위에** 있어서 대략 1.2–1.5 s 대 1.0 s인데, 표는 3D에서 NRRT\* 0.72 s, NIRRT\* 1.44 s입니다. 둘 중 하나는 표시가 잘못되었거나 표 값이 틀렸는데, 어느 쪽인지는 알 수 없습니다.

**Gazebo 시연.** 원형 장애물이 있는 무작위 2D 지도로 학습한 모델을 재학습 없이 TurtleBot3 Burger에 씁니다. 5 m × 5 m 방에 1 m × 1 m 정적 장애물 네 개와 0.4 m × 0.4 m 움직이는 장애물 하나가 있습니다. 방을 100 × 100 cost map(cell당 5 cm)으로 바꾸고, pixel 공간에서 path를 만든 뒤 m 단위로 되돌려 ROS로 로봇에 보냅니다. 로봇은 (−1 m, 0 m)에서 (−5 m, 3 m)로 갑니다.

![Figure 4. 1 s, 6 s, 9 s 시점의 Gazebo 실행. 윗줄: SLAM 지도와 빨간색 계획 path, 보라색 로봇 감지 영역. 아랫줄: 시뮬레이션 속 방. 갈색 정적 상자 네 개와 흰색 움직이는 장애물이 있습니다. 흰 장애물이 움직이는 동안 빨간 path가 장면마다 달라집니다. (논문 그림)](fig7.jpg)

로봇은 충돌 없이 목표에 도착합니다. 이 실험에는 숫자가 없습니다. 재계획 시간도, 다른 planner와의 비교도 없습니다.

## 한계

저자들은 향후 과제만 언급합니다. 더 높은 차원의 공간과 로봇 기구학입니다. 우리가 보기에는 다음과 같습니다.

- **직선으로 steer하는 점 로봇.** Heading도, 곡률 제한도, 로봇 형상도 없습니다. 장애물은 작은 지도 위의 원과 구입니다. Sampling 유도가 가장 중요해지는 좁은 통로나 미로 시험은 없습니다.
- **시간으로는 RRT\*보다 느립니다.** 위에서 본 대로입니다. 이득은 node와 iteration 수에 있고, iteration 하나가 비쌀 때만 시간 이득으로 바뀝니다.
- **수렴은 더 낫지 않습니다.** 2D와 3D 모두에서 final cost는 RRT\*가 가장 낮습니다.
- **핵심 아이디어에 대한 ablation이 없습니다.** 주장은 **sample 이력**이 도움이 된다는 것입니다. 그런데 이력을 뺀 실행(지도만)이나 지도를 뺀 실행(이력만)이 없어서, 표만으로는 어느 부분이 이득을 내는지 알 수 없습니다.
- **학습 입력과 실행 입력이 다릅니다.** 순서 있는 A\* path 앞부분으로 학습하고, uniform sample이 섞인 순서 없는 tree node에 씁니다.
- **결정론적 출력.** 점 하나로 회귀하면 confidence도 다양성도 없습니다. α = 0에서의 성공률 84.14%가 겉으로 드러난 증상입니다.
- **완전성과 최적성은 주장만 있고 증명이 없습니다.** α를 섞는 논리는 표준적이지만 증명이 없고, "rewire radius 0" 설정도 설명되지 않습니다.
- **Baseline의 공정성.** Learned baseline은 다른 논문이 "제공한" PointNet 모델을 쓰는데, 이 지도로 다시 학습했는지 밝히지 않습니다.
- **동적 환경에 대한 주장이 정성적 실행 하나에 기댑니다.** 제목과 초록은 "동적 환경"을 말하지만, 근거는 Gazebo 장면 세 장입니다.
- **빠진 세부 사항.** 최대 sequence 길이, 목표 threshold, 목표를 모델에 주는 방식, 시간 측정에 쓴 하드웨어, 학습 시간, 그리고 프로젝트 웹사이트 URL(그것이 들어가야 할 문장이 빈칸으로 끝납니다)이 없습니다.
- **학회.** PDF에는 학회 이름이 없습니다. "IROS"는 arXiv comment "Accepted to IROS"에서 온 것입니다.

## 궁금할 만한 질문

**Q. Node가 4분의 1밖에 필요 없는데, 왜 RRT\*보다 느린가요?**
학습된 sample 하나는 비싸고, 여기서 RRT\*의 iteration 하나는 싸기 때문입니다. Uniform sample은 거의 비용이 없고, 원 몇 개에 대한 충돌 검사는 거리 계산 몇 번입니다. RRT\*former의 iteration 절반은 지도 전체에 CNN을 돌리고 node sequence에 6-layer Transformer를 돌립니다. 표로 계산해 보면(우리 계산) 2D에서 평균 iteration 비용이 약 2.5 ms로 RRT\*의 0.45 ms보다 큽니다. 충돌 검사나 steering 함수가 비싸다면 계산이 달라지겠지만, 논문은 그런 경우를 시험하지 않습니다.

**Q. Network만 쓰면 왜 지도의 16%에서 실패하나요?**
논문의 답은 무작위성이 없으면 모델이 해에 필요한 영역을 놓칠 수 있다는 것입니다. 우리의 해석은 메커니즘을 하나 더합니다. 출력이 결정론적인 점 하나라서, 충돌하는 제안은 입력이 바뀐 것이 없으니 다시 제안됩니다. Uniform sample이 다른 곳에 node를 더하면 입력이 바뀌고, 모델이 빠져나옵니다. 그래서 α = 0.5가 성공률 100%를 되찾아 줍니다.

**Q. NRRT\*, NIRRT\*와는 어떻게 다른가요?**
그 network들은 "지도의 어느 부분이 유망한가?"에 답하고, RRT\*가 그 영역 안에서 sampling합니다. 입력은 지도와 시작점, 목표점입니다. RRT\*former는 "지도와 지금까지 뽑은 모든 node가 주어졌을 때, 다음 점은 무엇인가?"에 답합니다. Sampling step마다 호출되고, 영역이 아니라 점을 출력합니다. 실험에서는 NIRRT\*의 대략 절반인 node 수와 더 짧은 첫 path로 드러납니다.

**Q. 이전 sample을 보는 것이 정말 도움이 되나요?**
논문은 그래야 한다고 주장하고 전체 숫자도 좋지만, 그 효과를 따로 떼어 보지는 않습니다. 지도와 가장 최근 node만 보는 모델도 똑같이 잘할 수 있는데, 그런 ablation이 없습니다. 공개된 코드로 가장 먼저 확인해 볼 부분입니다.

**Q. 이 planner는 여전히 완전하고 점근적으로 최적인가요?**
논문은 uniform 비율 α가 "probabilistic completeness를 보장하기 위해" 있다고 말하지만 증명은 없습니다. 우리의 비공식적인 해석으로는, α > 0이면 모든 영역이 여전히 일정한 비율로 uniform sample을 받으므로 일반적인 RRT\* 논증은 깨지지 않고 상수배만큼 느려질 뿐입니다. Figure 3의 비용 대 시간 곡선도 수렴이 계속된다는 것과 맞습니다.

**Q. 움직이는 장애물은 어떻게 다루나요?**
특별한 장치는 없습니다. 장애물 집합은 매 iteration 센서로 갱신되고, 학습된 sampling step마다 현재 지도에 CNN을 돌리므로, 새 sample은 모두 최신 지도를 조건으로 합니다. 논문은 이것을 Gazebo에서 한 번 보여 주고 시간은 보고하지 않으므로, 얼마나 빨리 반응하는지는 알 수 없습니다.

**Q. 직접 돌려 보려면 무엇이 필요한가요?**
코드는 GitHub에 있습니다. 모델이 작고(parameter 약 0.5M), 무작위 지도 8,000개의 A\* path로 RTX 3090 한 장에서 학습했는데, 이런 데이터는 만들기 쉽습니다. 자기 지도에 쓰려면 그 지도 크기로 그 데이터셋을 다시 만들고, 논문이 빠뜨린 값들을 정해야 합니다.

## 실전 관점

**주차 스택에서의 위치.** 앞의 learned sampling 주차 planner들의 sampler와 같은 자리에 들어갑니다. Network가 sample을 제안하고, sampling-based planner가 그것을 검증하며, uniform sample 일부가 보장을 지킵니다. 구체적으로 비교할 점이 두 가지 있습니다. 첫째, 이 논문의 α는 모든 지도와 모든 순간에 고정된 0.5입니다. LA3T\*는 그 비율이 network의 confidence를 따르게 하고, 여기의 Table I은 고정값이 왜 타협인지 작고 깔끔하게 보여 줍니다. α = 0은 통할 때는 가장 효율적인 설정(node 47개)이지만 지도의 16%에서 실패합니다. 둘째, 이 논문의 network는 좋은 trajectory가 어디 있을지 한 번 예측하는 대신, 지금까지 만든 tree를 조건으로 매 step 다시 호출됩니다. 시험해 볼 가치가 있는 새로운 아이디어는 이것입니다.

**실제 차에서 문제가 될 부분.**

- **State space.** Sample은 직선으로 이어지는 (x, y) 점입니다. 주차 planner는 pose와 continuous-curvature 연결을 씁니다. Heading이 없는 sample은 주차 기동에 쓸모가 제한적이고, A\* 최단 경로를 정답으로 쓰면 모델이 장애물 모서리에 바짝 붙는 법을 배우는데, 차는 그렇게 움직일 수 없습니다.
- **Sample당 비용.** 학습된 sample마다 지도 전체에 CNN을 돌리는 것은 100 × 100에서는 감당할 만합니다. 쓸 만한 해상도의 주차장 지도는 훨씬 큽니다. 반면 continuous-curvature steering과 차량 footprint 충돌 검사가 들어간 iteration은 점 로봇 step보다 훨씬 비싸므로, node를 아끼는 가치가 이 논문에서보다 큽니다. 어느 효과가 이길지는 재 봐야 합니다.
- **좁은 공간에서의 결정론적 제안.** 좁은 통로에서는 확장 대부분이 충돌합니다. 충돌 뒤에도 같은 제안을 반복하는 모델은 uniform 절반에 전적으로 기대게 됩니다.
- **목표 점 하나.** 멈춤 규칙은 "목표 근처의 sample"입니다. Target tree를 쓰면 도달할 대상은 점이 아니라 미리 만든 path의 집합입니다.

**일주일 안에 해 볼 실험.** 공개된 코드를 그대로 실제 주차장의 2D occupancy 지도에 쓰되, (x, y) 정답은 A\* 대신 기존 주차 planner의 path에서 가져옵니다. 그리고 논문에 없는 실험 두 가지를 돌립니다. (1) 이력을 가장 최근 node로 줄인 ablation으로 tree 이력이 중요한지 봅니다. (2) 섞는 규칙 세 가지, 즉 고정 α = 0.5, α = 0, 연속 충돌 뒤에 비율을 올리는 규칙을 비교해, 단순한 적응 규칙이 더 적은 node로 84% → 100% 차이를 얼마나 메우는지 봅니다. Node 수와 함께 시간도 보고합니다.

**논문 아이디어.** 이력을 조건으로 하되 점이 아니라 **분포**를 출력하는 sampler는 adaptive biasing ratio에 필요한 confidence 신호를 주고, 반복 제안 실패도 없앨 수 있습니다. 여기에 pose sample과 target tree를 결합하면(sequence에 target tree node를 넣어, 두 구조가 만날 수 있는 곳을 모델이 배우게 함. 양방향 learned sampler가 활용하는 bidirectional 구조입니다), LA3T\*에서 자연스럽게 이어지는 다음 단계이고 이 논문은 가지 않은 길입니다. 평가는 이 논문에 결과가 전혀 없는 좁고 nonholonomic한 장면에서 해야 합니다.

## 용어 정리

- **RRT\***: 무작위 sample 쪽으로 tree를 키우고 rewire해서 path가 최적해로 수렴하게 하는 sampling-based planner.
- **Rewiring**: 새로 추가한 node를 거치면 시작점에서의 path가 짧아지는 근처 node들을 다시 연결하는 것.
- **Transformer encoder**: self-attention과 feed-forward layer를 쌓아, sequence의 모든 항목이 다른 모든 항목의 정보를 쓰게 하는 구조.
- **Attention**: query가 각 key와 얼마나 맞는지로 가중치를 정해 token들을 가중 평균하는 연산.
- **Positional encoding**: token이 어디 있는지 모델에 알려 주려고 더하는 벡터. 여기서는 공간 정보와 지도 feature 정보를 담습니다.
- **Randomization ratio α**: sample을 Transformer 대신 uniform하게 뽑을 확률(논문에서는 0.5).
- **Condition validator**: 멈춤 규칙. 새 sample이 목표에서 threshold 거리 안에 들어오면 sampling을 끝냅니다.
- **Initial cost / final cost**: 처음 찾은 path의 길이와 18 s 추가 최적화 뒤의 길이.
