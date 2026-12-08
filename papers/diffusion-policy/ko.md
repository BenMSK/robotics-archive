> **TL;DR** Diffusion Policy는 로봇이 앞으로 할 몇 step의 action을 이미지처럼 "생성"합니다. 무작위 노이즈에서 출발해 카메라 이미지를 조건으로 한 step씩 denoising하면 매끄러운 action 열이 나옵니다. 이렇게 하면 policy 하나가 같은 과제를 푸는 여러 방법을 함께 담을 수 있고 학습도 안정적입니다. 15개 과제에서 기존 imitation learning 방법 중 가장 좋은 것보다 평균 46.9% 향상되었고, 실제 로봇으로 T자 블록을 미는 과제에서는 95% 성공했습니다. 같은 과제에서 baseline은 가장 잘해도 20%입니다.

> **고전인 이유:** "Diffusion model로 action chunk를 만들고, 앞부분만 실행한 뒤, 다시 계획한다"는 방식을 로봇 학습의 기본으로 만든 논문입니다. π0를 비롯한 여러 VLA와 diffusion 기반 주행 planner가 이 방식 위에 서 있습니다.

| 한눈에 보기 | |
|---|---|
| **과제** | 카메라 이미지를 입력으로 받는 로봇 manipulation의 imitation learning (visuomotor policy) |
| **입력 → 출력** | 최근 관측 2 step(이미지 + 로봇 pose) → 앞으로의 action 16개(end-effector position 목표). 그중 8개쯤 실행하고 다시 계획합니다 |
| **핵심 아이디어** | Action 열을 regression으로 맞히지 않고 조건부 denoising diffusion으로 생성하며, receding horizon으로 반복 실행합니다 |
| **실험 환경** | 4개 benchmark의 시뮬레이션 과제 15개, UR5와 Franka 팔로 한 실제 과제 7개(Push-T, 머그컵 뒤집기, 소스 붓기와 펴 바르기, 양팔 과제 3개) |
| **대표 결과** | 시뮬레이션에서 평균 46.9% 상대 향상. 실제 Push-T 성공률 95% (LSTM-GMM 20%, IBC 0%) |
| **코드** | diffusion-policy.cs.columbia.edu에 코드, 데이터, 학습 설정이 공개되어 있습니다 |

## 왜 이 논문인가

2023년 이전에 로봇의 imitation learning (모방 학습)은 대부분 regression (회귀)이었습니다. 관측을 넣으면 action 하나가 나오고, 시연자의 action과의 제곱 오차를 줄이는 방식입니다. 이 방식은 같은 상황에 대한 시연 두 개가 서로 다르기만 해도 무너집니다. 이 논문을 기점으로 로봇 학습 분야는 action을 regression으로 맞히는 대신 생성하기 시작했습니다.

Manipulation과 주차를 함께 다루는 팀에는 두 가지 면에서 의미가 있습니다. 휴머노이드 manipulation (조작)에는 이 방법을 그대로 쓸 수 있습니다. 그리고 "trajectory 전체의 분포를 학습한 뒤 거기서 sampling한다"는 생각은 committed trajectory 분포를 학습하는 planner(IROS 2023)가 주차 문제에서 던진 질문과 같습니다.

이 글은 arXiv의 확장 저널 버전(v5, 2024년 3월)을 기준으로 합니다. RSS 2023 논문에 제어 이론과의 연결을 다룬 절, 추가 ablation, 양팔 과제 세 개가 더해진 버전입니다.

## 먼저 알아둘 것

- **Behavior cloning (행동 복제, BC).** 시연 데이터를 지도학습으로 배워 policy를 만드는 방법입니다. 로봇이 관측한 것이 입력이고 사람이 한 행동이 정답입니다. 입력이 카메라 이미지인 policy를 **visuomotor** policy라고 부릅니다.
- **Multimodal한 시연.** 같은 상황에서도 올바른 action이 여러 가지인 경우가 많습니다. 장애물을 왼쪽으로 돌아갈 수도 있고 오른쪽으로 돌아갈 수도 있습니다. 여기서 "multimodal"은 센서가 여러 종류라는 뜻이 아니라 action 분포에 봉우리가 여러 개라는 뜻입니다. 봉우리 하나하나를 **mode**라고 부릅니다.
- **Diffusion model (DDPM)의 학습.** 실제 데이터 sample(여기서는 시연에 나온 짧은 action 열)을 하나 가져옵니다. 노이즈 수준 k를 무작위로 고르고, 그 수준의 Gaussian 노이즈를 섞은 뒤, 섞은 노이즈를 network가 맞히게 합니다. k가 작으면 살짝 망가진 sample이고 k가 크면 거의 순수한 노이즈입니다. 학습 절차는 이것이 전부입니다.
- **Diffusion model의 추론.** 순수한 Gaussian 노이즈에서 시작합니다. Network가 현재 sample에 섞인 노이즈를 예측하면, 그 일부를 빼고 새 노이즈를 조금 더합니다. 이 과정을 K번 반복하면 sample이 학습 데이터처럼 보이게 됩니다. 시작 노이즈가 다르면 다른 sample이 나옵니다.
- **Score와 energy.** Action의 확률을 지형이라고 생각해 봅시다. **Energy** E(a)는 높이입니다(energy가 낮을수록 그럴듯한 action). **Score**는 내리막 방향, 즉 log 확률의 gradient입니다. Diffusion model은 높이가 아니라 방향을 배웁니다.
- **Receding horizon control.** 앞으로 할 action 열을 계획하고, 앞의 몇 개만 실행한 뒤, 새 관측을 바탕으로 다시 계획하는 방식입니다. Model predictive control (MPC)이 이렇게 동작합니다.
- **Position control과 velocity control.** Policy의 출력은 gripper가 가야 할 위치일 수도 있고 움직일 속도일 수도 있습니다. 이 논문 이전의 BC 연구는 대부분 velocity를 썼습니다.

## 문제

로봇의 action을 예측하는 일은 일반적인 지도학습과 세 가지 점에서 다릅니다.

- **Multimodality.** T자 블록을 밀 때는 왼쪽으로 돌아가도 되고 오른쪽으로 돌아가도 됩니다. Regression 모델은 둘의 평균을 내서 블록을 향해 곧장 들어갑니다.
- **시간적 상관관계.** 연속한 action은 같은 계획에서 나와야 합니다. 매 step마다 "왼쪽"과 "오른쪽"을 새로 고르면 로봇이 둘 사이에서 떨듯이 오갑니다.
- **정밀도.** 접촉이 있는 과제는 정확해야 합니다. Action 공간을 듬성듬성한 구간으로 나누는 방법으로는 부족합니다.

![Figure 1. Policy를 표현하는 세 가지 방법. (a) Explicit: network가 관측 o를 action으로 바로 바꿉니다. 출력은 값 하나, Gaussian 혼합, 범주 중 하나입니다. (b) Implicit: network가 (o, a) 쌍마다 energy를 매기고, energy가 최소인 action을 고릅니다. (c) Diffusion Policy: network가 gradient field(파란 화살표)를 출력하고, action이 그 방향을 따라 K번 이동합니다. (논문 그림)](fig3.jpg)

Figure 1은 기존 방법을 두 계열로 나눕니다. 어느 방법이든 세 문제 중 하나를 해결하는 대신 다른 곳에서 대가를 치렀습니다.

| 접근 | 동작 방식 | 실패하는 지점 |
|---|---|---|
| 단순 regression (explicit) | 관측 하나에 action 하나, 제곱 오차 | 여러 mode의 평균을 냅니다 |
| Action 이산화 (explicit) | Action 구간에 대한 classification | Action 차원이 늘면 필요한 구간 수가 지수적으로 늘어납니다 |
| LSTM-GMM, 다른 이름은 BC-RNN (explicit) | Gaussian 혼합 분포를 출력 | Mode 개수를 미리 정해야 하고 한 mode로 치우치기 쉽습니다 |
| BET (explicit) | k-means로 action을 군집화한 뒤 군집과 offset을 예측 | 매 step을 따로 sampling하므로 한 mode를 끝까지 유지하지 못합니다 |
| IBC (implicit) | Energy E(o, a)를 학습하고 energy가 최소인 action을 선택 | 정규화 상수를 추정하려면 "negative" sample이 필요하고, 이 때문에 학습이 불안정합니다 |

Implicit 계열이 Diffusion Policy와 가장 가깝습니다. Energy 함수는 이론상 mode를 몇 개든 표현할 수 있으므로 IBC도 "비슷한 장점을 가져야" 합니다. 논문의 주장은 IBC가 실제로는 안정적으로 학습되지 않고, diffusion은 그 불안정한 부분 없이 같은 표현력을 얻는다는 것입니다. 이유는 아래 "학습이 안정적인 이유"에서 설명합니다.

## 핵심 아이디어

Action을 바로 예측하지 않습니다. **노이즈가 섞인 action 열에서 노이즈를 조금 줄이는 방법**을 예측하고, 이 과정을 반복합니다.

실행할 때 policy는 미래 action 열과 같은 모양의 Gaussian 노이즈에서 출발합니다. 최근 카메라 이미지를 조건으로 denoising을 K번 하면 action 하나가 아니라 짧은 trajectory 전체가 나옵니다.

**비유.** 울퉁불퉁한 지형을 떠올려 봅시다. 골짜기 하나하나가 시연에 나온 action 열입니다. 공을 아무 데나 떨어뜨리고 살짝 흔들어 주면서 아래로 굴러가게 두면, 공은 골짜기 중 하나에 멈춥니다. 어느 골짜기로 갈지(블록의 왼쪽인지 오른쪽인지)는 공을 떨어뜨린 위치가 정합니다. 공이 제대로 된 골짜기에 도착하게 하는 것은 학습한 경사입니다. 그리고 action 열 전체가 이 지형 위의 점 하나이므로, 첫 action은 "왼쪽"인데 둘째 action은 "오른쪽"인 일은 생기지 않습니다.

Network가 배우는 것은 높이가 아니라 경사, 즉 **score**입니다. IBC를 불안정하게 만든 정규화 상수가 여기에 나타나지 않는 이유가 이것입니다. 정규화 상수는 action에 대해 상수이므로 gradient가 0입니다.

| | 기존 BC policy | Diffusion Policy |
|---|---|---|
| 출력 | Step마다 action 하나 | 미래 action Tp개로 이루어진 열 |
| 올바른 행동이 여럿일 때 | 평균을 내거나 정해진 개수의 mode만 표현 | 개수 제한이 없고, 시작 노이즈가 하나를 고름 |
| 시간에 따른 일관성 | 매 step을 따로 sampling | 열 전체를 함께 sampling |
| 학습 신호 | Regression, k-means, negative sampling | 예측한 노이즈의 평균 제곱 오차 |
| 잘 맞는 action 공간 | Velocity | Position |

논문은 이 방식을 실제 로봇에서 쓸 수 있게 만든 기술적 기여로 세 가지를 꼽습니다. Closed-loop action 열(receding horizon), visual conditioning(이미지는 생성 대상이 아니라 입력), 그리고 denoising network의 transformer 버전입니다.

## 작동 방식

```flow
1. 시연 수집 | 사람이 로봇을 teleoperation합니다. 이미지, 로봇 pose, 명령한 action을 10 Hz로 기록합니다.
2. 노이즈 예측 network 학습 | 시연의 action 열에 노이즈를 섞고, network가 관측을 보고 그 노이즈를 맞히도록 학습합니다.
3. 관측 encoding | 실행할 때는 카메라마다 최근 To = 2 프레임을 ResNet-18에 넣습니다. 제어 주기마다 한 번만 실행합니다.
4. 노이즈에서 시작 | 미래 action Tp = 16개와 같은 모양의 Gaussian 노이즈 배열을 뽑습니다.
5. Denoising K번 | Network가 관측 특징을 조건으로 노이즈를 예측합니다. 그 일부를 빼고 반복합니다.
6. 일부만 실행하고 다시 계획 | 앞의 Ta = 8개 action을 position 목표로 로봇에 보낸 뒤, 다시 관측하고 3번으로 돌아갑니다.
```

![Figure 2 (a 부분). 왼쪽 위: 입력은 최근 카메라 이미지 몇 장과 로봇 pose, 즉 O_t입니다. 왼쪽 아래: 출력인 action 열이 흩어진 노이즈(A^K)에서 깔끔한 밀기 동작(A^0)으로 바뀝니다. 오른쪽: 시간 축에서 policy는 O_t를 읽고 prediction horizon Tp만큼 action을 예측한 뒤, 앞 구간(그림에서는 a_t … a_t+3)만 실행하고 O_t+4에서 다시 예측합니다. (논문 그림)](fig1.jpg)

아래 모든 단계에 **세 가지 horizon**이 나오므로 먼저 정리합니다(Figure 2a의 오른쪽 절반).

| 기호 | 이름 | 의미 | 보통 쓰는 값 |
|---|---|---|---|
| To | Observation horizon | Policy가 과거 몇 step을 보는가 | 2 |
| Tp | Prediction horizon | 미래 action을 몇 개 생성하는가 | 16 |
| Ta | Action (execution) horizon | 그중 몇 개를 실행하고 다시 계획하는가 | 8 |

실제 로봇에서는 한 step이 0.1 s(10 Hz)입니다. 그래서 policy는 과거 0.2 s를 보고, 1.6 s 앞까지 계획하고, 0.8 s만큼 실행합니다(논문 설정에서 우리가 계산한 값입니다).

### 1단계: 시연 수집

**입력**은 사람 조작자와 로봇이고, **출력**은 10 Hz로 기록한 (이미지, 로봇 pose, 명령한 action) 로그입니다.

UR5 실험대에서는 조작자가 3Dconnexion SpaceMouse로 10 Hz 조작을 합니다. Policy에는 RealSense D415 카메라 두 대의 영상을 320×240, 초당 10 프레임으로 줄여서 씁니다. 양팔 과제에서는 VR controller나 haptic 장치를 썼습니다. SpaceMouse 두 개를 동시에 다루기가 조작자에게 너무 어려웠기 때문입니다.

데이터셋은 요즘 기준으로 작습니다. 실제 Push-T가 시연 136개이고, 시뮬레이션 benchmark인 Robomimic은 과제마다 숙련자 시연이 200개입니다.

각 시연은 사실상 학습용 창으로 잘립니다. 가장 최근 관측 To개와 그 뒤에 이어진 action Tp개가 한 쌍이고, 이 한 쌍이 학습 예제 하나입니다.

부록에 나오는 전처리 두 가지가 실제로 중요합니다.

- **정규화.** Action 차원마다 최솟값과 최댓값이 [−1, 1]이 되도록 맞춥니다. 흔히 쓰는 평균 0, 분산 1 정규화는 피합니다. Sampler가 매 반복마다 예측값을 [−1, 1]로 잘라 내기 때문에, 그렇게 하면 action 공간의 일부에 도달할 수 없게 됩니다.
- **회전.** Position control에서는 action의 회전 부분에 6D rotation representation(회전 행렬의 두 열)을 씁니다. 값이 불연속으로 튀는 지점이 없는 표현입니다.

### 2단계: 노이즈 예측 network 학습

**입력**은 학습용 창 하나(관측 O, 깨끗한 action 열 A⁰)이고, **출력**은 망가진 action 열에 섞인 노이즈를 추정하는 network ε_θ입니다.

**Loss.** Denoising 반복 번호 k를 무작위로 고르고, "k에 맞는 분산을 가진" 노이즈 배열 ε^k를 뽑아 깨끗한 action에 더한 뒤, network가 그 노이즈를 되찾도록 학습합니다.

```
L = MSE( ε^k ,  ε_θ(O, A⁰ + ε^k, k) )
```

- A⁰은 시연의 action 열(Tp step)입니다.
- ε^k는 섞은 노이즈이고, k가 클수록 큽니다.
- ε_θ는 network입니다. 관측 O, 망가진 action 열, 노이즈 수준 k를 입력으로 받습니다.

말로 하면 "망가진 계획과 카메라가 본 장면을 줄 테니 무엇이 섞였는지 맞혀 보라"입니다. Loss는 이것이 전부입니다. (논문은 노이즈를 단순히 더한 것으로 적습니다. 표준 DDPM에서는 노이즈 수준이 높을수록 깨끗한 sample도 조금 줄여서 섞는데, 논문은 그 부분을 schedule에 포함된 것으로 보고 생략했습니다.)

숫자 하나로 봅시다. 미래의 어느 step에서 pusher의 x 목표값입니다. 시연의 값은 0.30입니다. 중간 정도의 노이즈 수준에서 뽑힌 노이즈가 +0.25라면 network는 0.55를 봅니다. 같은 action 열의 다른 망가진 숫자 31개와 카메라 특징도 함께 봅니다. 이 칸의 정답 출력은 0.25입니다. 이미지에서 블록이 오른쪽에 있다면, "왼쪽으로 돌아간다"는 계획에서 x 목표 0.55는 말이 되지 않습니다. Network는 그렇게 판단하는 법을 배웁니다.

**관측을 생성하지 않고 조건으로 주는 이유.** 앞서 나온 diffusion planner인 Diffuser는 state와 action의 결합 분포를 모델링했습니다. Diffusion Policy는 p(A | O)를 모델링합니다. 관측은 입력이고 action만 생성합니다. 논문은 이점을 두 가지 듭니다. Image encoder가 denoising step마다 도는 것이 아니라 제어 주기마다 한 번만 돌아서 실시간 제어가 가능해집니다. 그리고 vision encoder를 policy와 함께 end-to-end로 학습할 수 있습니다.

**Noise schedule.** 노이즈 수준은 iDDPM(Nichol and Dhariwal, 2021)의 square cosine schedule을 따릅니다. 저자들이 실험해 보니 이것이 가장 좋았다고 합니다. 학습에는 노이즈 수준 100개를 씁니다.

**ε_θ로 쓸 network는 두 가지입니다.**

![Figure 2 (b와 c 부분). 왼쪽, CNN 기반: 노이즈 섞인 action 열 A_t가 아래에서 들어가 1D convolution을 차례로 지납니다. 층마다 관측 특징 O_t(회색 막대, 반복 번호 k 포함)를 linear layer에 넣어 채널별로 숫자 두 개 a와 b를 만들고, 그 층의 특징 x를 a·x + b로 바꿉니다. 이것이 FiLM conditioning입니다. 맨 위 출력이 예측한 노이즈이며 그림에는 ∇E(A_t)로 적혀 있습니다. 파란 화살표의 반복을 K번 돕니다. 오른쪽, transformer 기반: action token이 cross-attention으로 관측 embedding을 참조합니다. 격자는 causal mask를 나타냅니다(각 action은 자신과 그 앞의 action만 봅니다). (논문 그림)](fig7.jpg)

- **CNN (기본).** Diffuser에서 가져온 1D temporal U-Net입니다. 세 군데를 바꿨습니다. 관측을 조건으로 받고, action만 예측하며, goal inpainting을 뺐습니다(논문은 inpainting이 receding prediction horizon과 맞지 않는다고 설명합니다). 조건을 넣는 방법이 Figure 2b 왼쪽의 **FiLM**입니다. Convolution layer마다 linear layer가 관측 특징을 채널별 scale a와 shift b로 바꾸고, 특징은 a·x + b가 됩니다. 예를 들어 activation이 2.0인 채널에 (a, b) = (0.5, −1)이 걸리면 0.0이 됩니다. 카메라에 보이는 장면이 어떤 특징을 통과시킬지 정하는 셈입니다. CNN은 대부분의 과제에서 별다른 조정 없이 잘 동작합니다. 약점은 velocity 명령처럼 빠르고 급격하게 변하는 action을 뭉갠다는 것입니다. 저자들은 temporal convolution이 저주파 신호를 선호하는 성질 때문이라고 봅니다.
- **Transformer ("time-series diffusion transformer").** minGPT 구조를 바탕으로 합니다. 노이즈 섞인 action이 입력 token이고, k의 sinusoidal embedding을 첫 token으로 앞에 붙이며, 관측 embedding은 decoder block마다 cross-attention으로 들어갑니다. 빠르게 변하는 action을 더 잘 다루고 state 기반 실험의 최고 성적 대부분을 냈지만, hyperparameter에 더 민감합니다.

저자들의 권고는 CNN부터 써 보라는 것입니다. 과제가 복잡하거나 action이 빠르게 변할 때만 transformer로 넘어갑니다.

**설정 (부록 A).**

| 항목 | CNN 버전 | Transformer 버전 |
|---|---|---|
| Horizon To / Ta / Tp | 2 / 8 / 16 (실제 Push-T는 Ta = 6) | Robomimic 2 / 8 / 10, Push-T 2 / 8 / 16 |
| Denoising network 크기 | 시뮬레이션 256 M, 실제 로봇 67 M parameter | 9 M (Kitchen과 실제 Push-T는 80 M), 8 layer |
| Vision encoder 크기 | 과제당 22 M (Transport 45 M) | 22 M (Transport 45 M) |
| Learning rate / weight decay | 1e-4 / 1e-6 | 1e-4 / 1e-3 (Push-T는 0.1) |
| Batch size | 256 (state 입력), 64 (이미지 입력) | 같음 |
| 학습 길이 | 4,500 epoch (state), 3,000 epoch (이미지). 실제 Push-T는 12시간 | 같음 |
| Denoising 반복 수 | 학습 100. 추론은 시뮬레이션 100, 실제 로봇 16 | 같음 |

Block Push만 예외입니다(To = 3, Ta = 1). 이 과제의 시연은 Markovian한 scripted oracle이 만들었고, 저자들은 최적 horizon이 사람이 teleoperation한 과제들과 "매우 달랐다"고 적었습니다. Learning rate는 linear warm-up(CNN 500 step, transformer 1,000 step) 뒤에 cosine schedule을 따릅니다. CNN은 키울수록 성능이 항상 좋아져서 크기를 정한 것은 연산 자원뿐이었다고도 합니다. 학습에 쓴 하드웨어는 논문에 없습니다.

### 3단계: 관측 encoding

**입력**은 카메라마다 최근 To = 2 프레임과 로봇 pose이고, **출력**은 제어 주기마다 한 번 계산하는 특징 벡터 O_t 하나입니다.

Encoder는 사전 학습 없이 처음부터 학습하는 표준 ResNet-18이고 카메라 시점마다 하나씩 둡니다. 프레임을 각각 따로 encoding한 뒤 결과를 이어 붙입니다. 두 군데를 바꿨습니다.

- Global average pooling 대신 **spatial softmax pooling**을 씁니다. Average pooling은 "이 특징이 어딘가에 있는가"에 답합니다. Spatial softmax는 "이미지의 어디에 있는가"에 답하고, 밀거나 잡는 policy에 필요한 것은 이쪽입니다.
- BatchNorm 대신 **GroupNorm**을 씁니다. Diffusion 학습에서는 가중치의 exponential moving average (EMA)를 유지하는데, BatchNorm의 running statistics는 EMA와 잘 맞지 않습니다.

학습할 때는 이미지를 무작위로 잘라 쓰고(시뮬레이션에서는 84×84 → 76×76, 실제 로봇에서는 320×240 → 288×216), 추론할 때는 가운데를 잘라 씁니다.

과거 프레임은 몇 장이 좋을까요? 부록의 ablation(논문 Figure 14)에 따르면 state 기반 policy는 observation horizon에 민감하지 않습니다. 반면 이미지 기반 policy, 특히 CNN은 observation horizon이 길어질수록 성능이 떨어집니다. To = 2가 "적당한 절충"입니다. 한 장으로는 움직임 정보를 알 수 없고, 여러 장은 오히려 해가 됩니다.

### 4단계: 노이즈에서 시작

**입력**은 난수 seed뿐이고, **출력**은 독립인 Gaussian 난수 Tp × (action 차원)개로 이루어진 배열 A^K입니다.

Push-T에서는 action이 2D 위치이므로 배열은 16 × 2입니다. 팔을 쓰는 과제는 열이 더 많습니다. 논문의 과제 표에는 팔 하나일 때 action 차원 7, 양팔을 쓰는 Transport에서 14로 적혀 있습니다.

이 무작위 시작점이 논문이 꼽는 multimodality의 두 원천 중 하나입니다. 시작 sample이 "어느 수렴 영역으로 갈지"를 정합니다. 공을 어느 골짜기 근처에 떨어뜨리느냐에 해당합니다. 다른 하나는 5단계의 반복 중에 더해지는 노이즈입니다.

### 5단계: Denoising K번

**입력**은 A^K와 관측 특징 O_t이고, **출력**은 깨끗한 action Tp개의 열 A⁰입니다.

k = K, K−1, …, 1에 대해 다음과 같이 갱신합니다.

```
A^(k−1) = α · ( A^k  −  γ · ε_θ(O_t, A^k, k)  +  N(0, σ² I) )
```

- A^k는 아직 노이즈가 남은 현재의 action 열입니다.
- ε_θ(O_t, A^k, k)는 그 안의 노이즈에 대한 network의 추정값입니다.
- γ는 step 크기입니다. 추정한 노이즈를 얼마나 뺄지 정합니다.
- N(0, σ² I)는 새로 더하는 약간의 Gaussian 노이즈입니다.
- α는 1보다 조금 작은 scale이고, 논문은 이것이 안정성을 높인다고 합니다.
- α, γ, σ는 k에 따라 바뀝니다. 이 셋을 묶어 **noise schedule**이라고 부릅니다.

말로 하면, 추정한 노이즈의 일부를 빼고, 조금 흔들고, 조금 줄이고, 이를 반복합니다. 한 칸으로 계산해 봅시다(이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다). A^k = 0.80, network의 추정이 ε = 0.50, γ = 0.2, 새 노이즈가 마침 +0.03, α = 0.99입니다.

- A^(k−1) = 0.99 × (0.80 − 0.2 × 0.50 + 0.03) = 0.99 × 0.73 = 0.72.

논문은 이 식이 노이즈가 섞인 gradient descent 한 step, x′ = x − γ ∇E(x)와 같은 꼴이라고 짚습니다. Network가 energy 지형의 gradient ∇E 역할을 하고 γ가 learning rate입니다. Figure 1c가 policy를 화살표 field로 그린 이유이고, α, γ, σ를 k의 함수로 정하는 일을 "learning rate scheduling으로 해석할 수 있다"는 말도 여기서 나옵니다.

**충분히 빠르게 만들기.** Plan 하나에 network를 100번 돌리는 것은 로봇에는 너무 느립니다. 실제 로봇에서는 DDIM (Denoising Diffusion Implicit Models)으로 바꿉니다. DDIM은 "학습과 추론의 denoising 반복 수를 분리해 주는" sampler여서, 100 수준으로 학습한 모델을 훨씬 적은 반복으로 sampling할 수 있습니다. 본문은 추론 10번 반복으로 Nvidia 3080에서 0.1 s가 걸린다고 하고, 부록의 hyperparameter 표에는 실제 과제 모두 16번으로 적혀 있습니다.

### 6단계: 일부만 실행하고 다시 계획

**입력**은 예측한 action Tp = 16개이고, **출력**은 Ta step 동안의 로봇 움직임과 새 주기입니다.

로봇에는 앞의 Ta개만 보냅니다. UR5에서는 10 Hz의 end-effector position 목표이고, low-level controller가 이를 125 Hz로 선형 보간하며 안전을 위해 속도를 0.43 m/s로 제한합니다. 그다음 카메라를 다시 읽고 새 노이즈로 3단계부터 다시 시작합니다.

**16개를 다 실행하거나 1개만 실행하면 안 될까요?** 일관성과 반응성 사이의 trade-off입니다.

![Figure 5. 왼쪽: action horizon Ta에 따른 성공률 변화이며, 가장 좋은 설정을 0으로 둔 상대값입니다. 파랑이 Push-T, 회색이 Square입니다. 두 과제 모두 8에서 가장 좋습니다. 더 짧으면 움직임이 떨리고 더 길면 반응이 늦습니다. 오른쪽: latency, 즉 마지막 카메라 프레임부터 첫 action을 실행할 수 있을 때까지의 step 수에 따른 변화입니다. 4 step 정도까지는 성능이 유지됩니다. (논문 그림)](fig4.jpg)

- **너무 짧을 때 (Ta = 1).** 매 step 새 노이즈에서 새 plan을 뽑으므로, 연달아 나온 두 plan이 서로 다른 mode를 고를 수 있습니다. Figure 5의 왼쪽을 보면 Ta = 1에서 약 0.1(Push-T)에서 0.27(Square)만큼 떨어집니다(그래프에서 읽은 값입니다).
- **너무 길 때 (Ta = 64, 128).** 로봇이 낡은 plan을 따라가느라 반응하지 못합니다. Square는 약 0.4–0.5 떨어집니다(그래프에서 읽은 값입니다).
- **Idle action.** 시연에는 멈춰 있는 구간이 있습니다. 조작자가 머뭇거리거나, 국자에 소스가 찰 때까지 기다리는 것처럼 과제 자체가 대기를 요구하는 경우입니다. 한 step만 예측하는 policy는 "멈춰 있으면 계속 멈춰 있어라"를 배워서 영영 멈춰 버릴 수 있습니다. Action 열은 멈춘 구간과 그 뒤의 동작을 함께 담습니다.

**Latency.** Plan이 미래까지 이어져 있으므로, 추론이 늦었다면 앞의 action 몇 개를 건너뛰면 됩니다. Figure 5의 오른쪽을 보면 시뮬레이션으로 지연을 넣은 실험에서 4 step까지는 성능이 떨어지지 않습니다.

**왜 position 목표일까요?** 이 논문에서 실용적으로 가장 뜻밖인 결과입니다.

![Figure 4. Action 공간을 velocity에서 position으로 바꿨을 때의 성공률 변화. 왼쪽 묶음이 Square, 오른쪽 묶음이 Kitchen p4입니다. 진한 회색과 연한 회색(LSTM-GMM, BET)은 약 0.2–0.3 내려갑니다. 진한 파랑과 연한 파랑(Diffusion Policy의 CNN과 transformer)은 올라갑니다. Kitchen p4에서 CNN은 거의 1.0 올라가는데, 성능이 두 배쯤 된다는 뜻입니다. (논문 그림. 값은 그래프에서 읽었습니다.)](fig8.jpg)

Figure 4에서 회색 막대(baseline)는 아래를, 파란 막대(Diffusion Policy)는 위를 향합니다. 저자들은 추측이라고 전제하고 이유를 두 가지 듭니다. Position action은 velocity action보다 multimodality가 강해서 여러 mode를 표현하지 못하는 방법에는 불리하지만 이 방법에는 문제가 되지 않습니다. 그리고 position 오차는 velocity 오차와 달리 action 열을 따라가며 누적되지 않아서 action 열 예측에 잘 맞습니다. Velocity control이 latency에도 더 민감하다는 결과도 있습니다.

### 학습이 안정적인 이유

IBC와 비교하는 논리이고 짧습니다. Implicit policy는 energy로 action 분포를 정의합니다.

```
p(a | o) = exp( −E(o, a) ) / Z(o)
```

Z(o)는 정규화 상수입니다. 가능한 모든 action에 대해 exp(−E)를 더한 값이라 계산할 수 없습니다. IBC는 "negative" action 몇 개로 이 값을 추정하는 InfoNCE loss를 씁니다.

```
L = − log [ exp(−E(o, a)) / ( exp(−E(o, a)) + Σ_j exp(−E(o, ã_j)) ) ]
```

말로 하면, 시연의 action a가 sampling한 negative ã_j들보다 energy가 낮아지게 하라는 것입니다. 이 추정이 얼마나 정확한지는 어떤 negative가 뽑혔느냐에 달려 있고, 논문은 이 부정확함이 불안정성의 알려진 원인이라고 인용합니다.

이제 log 확률을 action에 대해 미분해 봅시다.

```
∇_a log p(a | o) = −∇_a E(o, a) − ∇_a log Z(o) = −∇_a E(o, a)  ≈  −ε_θ(a, o)
```

Z(o)는 a와 무관하므로 gradient가 0이고 식에서 사라집니다. 노이즈 예측 network는 이 gradient를 직접 근사합니다. 학습에도 추론에도 Z가 필요 없습니다.

![Figure 6. 왼쪽: 실제 Push-T에서 학습 데이터의 action을 예측한 오차. Diffusion Policy(파랑)는 매끄럽게 줄어들고 IBC(회색)는 위아래로 크게 흔들립니다. 오른쪽: 학습하는 동안 시뮬레이션에서 잰 성공률. IBC는 오르내림이 커서 어느 checkpoint를 고르느냐에 따라 결과가 크게 달라집니다. (논문 그림)](fig5.jpg)

Figure 6이 실제로 어떤 차이가 나는지 보여 줍니다. IBC는 좋은 checkpoint를 찾으려면 여러 checkpoint를 로봇에서 일일이 평가해야 합니다. Diffusion Policy는 마지막 checkpoint를 쓰면 되고, 실제 로봇 실험도 그렇게 했습니다.

### 제어 이론으로 해 본 검증

선형 시스템 s_{t+1} = A s_t + B a_t + w_t에서 선형 feedback 법칙 a_t = −K s_t(예를 들어 LQR)로 만든 시연을 학습한다고 합시다. Prediction horizon이 한 step일 때 loss를 최소화하는 denoiser는 다음과 같습니다.

```
ε_θ(s, a, k) = (1 / σ_k) · [ a + K s ]
```

말로 하면, 예측한 노이즈는 action이 feedback 법칙에서 얼마나 벗어났는지를 노이즈 수준으로 나눈 값입니다. 정확히 a = −K s에서 0이 되고, DDIM sampling은 그 점으로 수렴합니다. 가장 단순한 경우에 Diffusion Policy는 보여 준 controller를 그대로 되찾는다는 뜻입니다.

Horizon이 더 길면 최적 예측은 a_{t+t′} = −K (A − BK)^{t′} s_t입니다. Scalar 예시로 봅시다(이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다). A = 1, B = 1, K = 0.5, s_t = 4입니다. Closed-loop 계수는 A − BK = 0.5이고 예측할 action은 −2, −1, −0.5, …입니다. 이 값을 출력하려면 network가 계수 0.5를 알아야 합니다. 논문의 결론은 이렇습니다. State에 의존하는 행동을 따라 하려면 학습하는 쪽이 "(과제와 관련된) dynamics model을 암묵적으로 배워야" 합니다.

## 예시로 따라가기

**1부. 실제 Push-T 로봇의 제어 주기 한 번.** 아래 숫자는 논문이 이 과제에 쓴 설정이고, 초 단위 시간은 그 설정에서 우리가 계산한 값입니다. UR5 팔이 작고 둥근 tip으로 T자 블록을 밀어 목표 윤곽 안에 넣은 뒤, tip을 end zone으로 옮겨야 합니다.

| 단계 | 일어나는 일 |
|---|---|
| 관측 | 카메라 2대(320×240)의 최근 2 프레임과 tip의 위치를 읽습니다. |
| Encoding | 이미지마다 ResNet-18을 한 번씩 통과시킵니다. 이 특징은 이번 주기 동안 그대로 씁니다. |
| 노이즈 | 16 × 2 크기의 Gaussian 노이즈 배열을 뽑습니다. 미래 16 step이고, step마다 tip의 (x, y) 목표가 하나씩 있습니다. |
| Denoising | DDIM을 16번 반복합니다. 매번 노이즈를 예측하고 그 일부를 걷어 냅니다. |
| 출력 | 10 Hz 기준 tip 위치 16개이며, 1.6 s 분량의 움직임입니다. |
| 실행 | 앞의 6개(0.6 s, 이 과제는 Ta = 6)를 125 Hz로 보간해서 실행합니다. |
| 반복 | 새 프레임을 받아 새 노이즈로 새 계획을 만듭니다. |

![Figure 3. 시뮬레이션 Push-T에서 같은 시작 상태로 여러 번 rollout한 결과. 파란 점이 tip, 회색 T가 블록, 초록색이 목표입니다. Diffusion Policy는 어떤 rollout에서는 왼쪽으로, 어떤 rollout에서는 오른쪽으로 가지만, rollout 하나 안에서는 처음 고른 쪽을 유지합니다. LSTM-GMM과 IBC는 주로 한쪽만 고릅니다. BET는 도중에 방향을 바꿔서 선이 뒤엉킵니다. (논문 그림)](fig2.jpg)

이제 같은 시작 상태에서 이 주기를 여러 번 돌려 봅니다(Figure 3). Tip은 블록 반대편으로 가야 하고, 시연에는 양쪽으로 돌아가는 경우가 모두 들어 있습니다. Diffusion Policy는 시작 노이즈가 매번 다르므로 어떤 rollout에서는 이쪽, 어떤 rollout에서는 저쪽으로 갑니다. 그러나 rollout 하나 안에서는 방향을 바꾸지 않습니다. Action 16개를 한꺼번에 생성하기 때문입니다. 네 그림을 비교해 봅시다. 깔끔한 다발 두 개(Diffusion Policy), 다발 하나(mode 하나를 잃은 LSTM-GMM과 IBC), 뒤엉킨 선(두 mode를 다 갖고 있지만 매 step 새로 고르는 BET)입니다. 각 그림은 가장 좋은 checkpoint로 40 step을 rollout한 결과입니다.

**2부. 누군가 블록을 옮기면.** 실제 로봇 실험에서 저자들은 세 가지 방법으로 로봇을 방해했습니다.

![Figure 8. 실제 로봇에 가한 세 가지 방해(위: 방해한 순간, 아래: policy의 대응). 왼쪽: 카메라 앞에서 3초 동안 손을 흔듭니다. 가운데: 미는 도중에 블록을 옮깁니다. 오른쪽: 로봇이 자리를 뜨기 시작한 뒤에 블록을 옮깁니다. (논문 그림)](fig6.jpg)

| 방해 | Policy의 대응 |
|---|---|
| 손을 흔들어 정면 카메라를 3 s 동안 가림 | 조금 떨렸지만 경로를 벗어나지 않고 밀기를 마쳤습니다. |
| 미세 조정 중에 블록을 옮김 | 곧바로 다시 계획해서 반대 방향에서 밀었습니다. |
| Tip이 end zone으로 가는 중에 블록을 옮김 | 되돌아와 블록을 목표에 다시 맞춘 뒤 end zone으로 갔습니다. 논문은 이 행동이 시연에 없었다고 밝힙니다. |

Receding horizon이 실제로 하는 일이 이것입니다. 계획은 약 0.6 s마다 새것으로 바뀌므로 로봇이 낡은 계획을 오래 따라가지 않습니다.

## 결과

**시뮬레이션 실험 구성.** 4개 benchmark의 15개 과제이고, state 입력과 이미지 입력을 모두 실험합니다. Baseline은 LSTM-GMM, IBC, BET입니다. 지표는 성공률이고, Push-T만 목표 영역을 덮은 비율을 씁니다. 방법마다 가장 잘 맞는 action 공간을 씁니다. Diffusion Policy는 position, baseline은 velocity입니다.

| Benchmark | 과제 | 비고 |
|---|---|---|
| Robomimic | Lift, Can, Square, Transport, ToolHang | 과제마다 숙련자(ph) 시연 200개. 앞의 네 과제에는 숙련도가 섞인 여러 사람(mh)의 시연 300개도 있습니다. Transport는 양팔(action 14차원)이고, Square와 ToolHang은 높은 정밀도가 필요합니다. |
| Push-T | T자 블록을 목표까지 밀기 | 시연 200개, action 2차원, 접촉이 많은 과제 |
| Multimodal Block Push | 블록 두 개를 사각형 두 곳에 순서 상관없이 밀어 넣기 | Script로 만든 episode 1,000개. 긴 horizon의 multimodality를 시험합니다. |
| Franka Kitchen | 최대 7개 물체와 상호작용 | 사람 시연. 시연마다 하위 과제 4개를 임의의 순서로 수행합니다. |

아래 표의 모든 칸은 "가장 좋은 checkpoint / 마지막 checkpoint 10개의 평균"이고, 학습 seed 3개와 시작 조건 50개에 대한 평균입니다. 다만 각주에 따르면 평가 코드의 버그 때문에 Robomimic 과제에서는 시작 조건을 22개만 썼고, 이는 모든 방법에 똑같이 적용되었습니다. "C"는 CNN 버전, "T"는 transformer 버전입니다.

**State 입력, baseline (논문 Table 1)**

| 과제 | LSTM-GMM | IBC | BET |
|---|---|---|---|
| Lift ph | 1.00 / 0.96 | 0.79 / 0.41 | 1.00 / 0.96 |
| Lift mh | 1.00 / 0.93 | 0.15 / 0.02 | 1.00 / 0.99 |
| Can ph | 1.00 / 0.91 | 0.00 / 0.00 | 1.00 / 0.89 |
| Can mh | 1.00 / 0.81 | 0.01 / 0.01 | 1.00 / 0.90 |
| Square ph | 0.95 / 0.73 | 0.00 / 0.00 | 0.76 / 0.52 |
| Square mh | 0.86 / 0.59 | 0.00 / 0.00 | 0.68 / 0.43 |
| Transport ph | 0.76 / 0.47 | 0.00 / 0.00 | 0.38 / 0.14 |
| Transport mh | 0.62 / 0.20 | 0.00 / 0.00 | 0.21 / 0.06 |
| ToolHang ph | 0.67 / 0.31 | 0.00 / 0.00 | 0.58 / 0.20 |
| Push-T | 0.67 / 0.61 | 0.90 / 0.84 | 0.79 / 0.70 |

**State 입력, Diffusion Policy**

| 과제 | Diffusion Policy C | Diffusion Policy T |
|---|---|---|
| Lift ph | 1.00 / 0.98 | 1.00 / 1.00 |
| Lift mh | 1.00 / 0.97 | 1.00 / 1.00 |
| Can ph | 1.00 / 0.96 | 1.00 / 1.00 |
| Can mh | 1.00 / 0.96 | 1.00 / 0.94 |
| Square ph | 1.00 / 0.93 | 1.00 / 0.89 |
| Square mh | 0.97 / 0.82 | 0.95 / 0.81 |
| Transport ph | 0.94 / 0.82 | 1.00 / 0.84 |
| Transport mh | 0.68 / 0.46 | 0.62 / 0.35 |
| ToolHang ph | 0.50 / 0.30 | 1.00 / 0.87 |
| Push-T | 0.95 / 0.91 | 0.95 / 0.79 |

**이미지 입력 (논문 Table 2. BET는 실험하지 않았습니다)**

| 과제 | LSTM-GMM | IBC | Diffusion Policy C | Diffusion Policy T |
|---|---|---|---|---|
| Lift ph | 1.00 / 0.96 | 0.94 / 0.73 | 1.00 / 1.00 | 1.00 / 1.00 |
| Lift mh | 1.00 / 0.95 | 0.39 / 0.05 | 1.00 / 1.00 | 1.00 / 0.99 |
| Can ph | 1.00 / 0.88 | 0.08 / 0.01 | 1.00 / 0.97 | 1.00 / 0.98 |
| Can mh | 0.98 / 0.90 | 0.00 / 0.00 | 1.00 / 0.96 | 1.00 / 0.98 |
| Square ph | 0.82 / 0.59 | 0.03 / 0.00 | 0.98 / 0.92 | 1.00 / 0.90 |
| Square mh | 0.64 / 0.38 | 0.00 / 0.00 | 0.98 / 0.84 | 0.94 / 0.80 |
| Transport ph | 0.88 / 0.62 | 0.00 / 0.00 | 1.00 / 0.93 | 0.98 / 0.81 |
| Transport mh | 0.44 / 0.24 | 0.00 / 0.00 | 0.89 / 0.69 | 0.73 / 0.50 |
| ToolHang ph | 0.68 / 0.49 | 0.00 / 0.00 | 0.95 / 0.73 | 0.76 / 0.47 |
| Push-T | 0.69 / 0.54 | 0.75 / 0.64 | 0.91 / 0.84 | 0.78 / 0.66 |

**여러 단계로 이루어진 과제, state 입력 (논문 Table 4).** Block Push의 pN은 블록 N개를 목표에 밀어 넣은 비율입니다. Kitchen의 pN은 물체 N개 이상과 상호작용한 비율입니다.

| 방법 | Block Push p1 / p2 | Kitchen p1 / p2 / p3 / p4 |
|---|---|---|
| LSTM-GMM | 0.03 / 0.01 | 1.00 / 0.90 / 0.74 / 0.34 |
| IBC | 0.01 / 0.00 | 0.99 / 0.87 / 0.61 / 0.24 |
| BET | 0.96 / 0.71 | 0.99 / 0.93 / 0.71 / 0.44 |
| Diffusion Policy C | 0.36 / 0.11 | 1.00 / 1.00 / 1.00 / 0.99 |
| Diffusion Policy T | 0.99 / 0.94 | 1.00 / 0.99 / 0.99 / 0.96 |

**Vision encoder ablation (Square ph, CNN policy, 논문 Table 5).**

| Encoder (사전 학습) | 처음부터 학습 | 사전 학습 후 고정 | 사전 학습 후 fine-tuning |
|---|---|---|---|
| ResNet-18 (ImageNet-21k) | 0.94 | 0.58 | 0.92 |
| ResNet-34 (ImageNet-21k) | 0.92 | 0.40 | 0.94 |
| ViT-B/16 (CLIP) | 0.22 | 0.70 | 0.98 |

**실제 Push-T (UR5, 시연 136개, 방법마다 20회).** 최종 상태에서 목표와 겹치는 정도(IoU)가 사람 시연의 최솟값 이상이면 성공입니다. Tip이 end zone 안에 0.5 s 넘게 머물거나 60 s가 지나면 episode가 끝납니다. 방법마다 12시간 학습하고 마지막 checkpoint를 씁니다(IBC만 학습 오차가 가장 낮은 checkpoint를 씁니다).

| 방법 | IoU | 성공률 | 소요 시간 |
|---|---|---|---|
| 사람 시연 | 0.84 | 100% | 20.3 s |
| IBC, position | 0.14 | 0% | 56.3 s |
| IBC, velocity | 0.19 | 0% | 41.6 s |
| LSTM-GMM, position | 0.24 | 20% | 47.3 s |
| LSTM-GMM, velocity | 0.25 | 10% | 51.7 s |
| Diffusion Policy, transformer, end-to-end | 0.53 | 65% | 57.5 s |
| Diffusion Policy, 사전 학습된 ImageNet encoder | 0.24 | 15% | 55.8 s |
| Diffusion Policy, 사전 학습된 R3M encoder | 0.66 | 80% | 31.7 s |
| **Diffusion Policy, CNN, end-to-end** | **0.80** | **95%** | **22.9 s** |

![Figure 7. 같은 시작 상태에서 출발한 실제 Push-T. 한 행이 방법 하나이고, 시간은 왼쪽에서 오른쪽으로 흐르며, 색 선이 tip의 경로입니다. 마지막 열은 모든 시도의 최종 이미지를 평균한 것입니다. 빨간 T가 선명할수록 최종 상태가 일정하다는 뜻입니다. 1행(Diffusion Policy, end-to-end): T가 선명합니다(A). 2행(R3M을 쓴 Diffusion Policy): 처음에 멈칫하다가(B) 회복합니다. 3행(LSTM-GMM): end zone에 끝내 가지 못합니다(C). 4행(IBC): 블록을 너무 일찍 떠납니다(D). (논문 그림)](fig9.jpg)

Figure 7은 마지막 열부터 보면 됩니다. Diffusion Policy의 평균 이미지는 목표 위에 놓인 선명한 T 하나입니다. LSTM-GMM과 IBC의 평균 이미지는 T와 로봇 팔이 여럿 겹쳐 흐릿합니다. 시도마다 다른 곳에서 끝났다는 뜻입니다.

**그 밖의 실제 로봇 과제.** 머그컵 뒤집기와 LSTM-GMM의 소스 실험은 20회입니다. Diffusion Policy의 소스 실험 횟수는 적혀 있지 않습니다(79%는 5%의 배수가 아닙니다).

| 과제 | 사람 | LSTM-GMM | Diffusion Policy |
|---|---|---|---|
| 머그컵 뒤집기, 성공률 | 100% | 0% | 90% |
| 소스 붓기, IoU / 성공률 | 0.79 / 100% | 0.06 / 0% | 0.74 / 79% |
| 소스 펴 바르기, coverage / 성공률 | 0.79 / 100% | 0.27 / 0% | 0.77 / 100% |

| 양팔 과제 | 시연 수 | Diffusion Policy 성공률 | 주된 실패 원인 |
|---|---|---|---|
| 거품기 돌리기 | 210 | 55% | 거품기의 처음 위치가 학습 범위 밖이거나, 손잡이를 놓치거나 떨어뜨림 |
| 매트 펼치기 | 162 | 75% | 처음 잡기에 실패한 뒤 같은 동작을 되풀이함 |
| 셔츠 개기 | 284 | 75% | 잡기 실패, 마지막에 셔츠 매만지기를 멈추지 못함 |

양팔 과제에는 baseline이 없습니다. 저자들은 같은 hyperparameter로 "별도 조정 없이 동작했다"고 적었습니다.

**데이터 효율 (부록).**

![Figure 15. 학습 시연 수(40–200)에 따른 성능이며, 가장 좋은 점을 0으로 둔 상대값입니다. 왼쪽이 Push-T, 오른쪽이 Square이고, 파랑이 Diffusion Policy, 회색이 LSTM-GMM입니다. 모든 데이터 크기에서 파랑이 회색보다 위에 있습니다. 시연 40개의 Push-T에서 Diffusion Policy는 약 0.17, LSTM-GMM은 약 0.53 떨어집니다. (논문 그림. 값은 그래프에서 읽었습니다.)](fig10.jpg)

숫자를 읽는 법은 다음과 같습니다.

- **"46.9%"의 의미.** 저자들은 Table 1, 2, 4의 열마다 가장 좋은 Diffusion Policy 변형과 가장 좋은 baseline을 골라 상대 향상 (ours − baseline) / baseline을 계산하고 평균했습니다. 성공률이 46.9%p 올랐다는 뜻이 아닙니다. 두 checkpoint 숫자 중 어느 쪽을 썼는지는 부록에 적혀 있지 않습니다. 표에 인쇄된 값으로 우리가 계산해 보면, 마지막 10개 평균을 26개 열 전체에 대해 쓰면 46.7%가 나와 논문의 46.858%와 가깝고, 가장 좋은 checkpoint 값을 쓰면 약 22%입니다. 부록에는 "mh 결과는 제외"라고도 적혀 있지만, mh 열을 빼면 39.7%가 나오므로 보고된 숫자에는 mh 열이 포함된 것으로 보입니다.
- **각 칸의 둘째 숫자를 보십시오.** 가장 좋은 checkpoint는 어느 방법이든 1.00인 경우가 많습니다. 마지막 checkpoint 10개의 평균은 운 좋은 checkpoint를 찾아다니지 않았을 때 얻는 성능이고, 여기서 차이가 분명합니다. Transport ph(이미지)가 0.93 대 0.62, ToolHang ph(이미지)가 0.73 대 0.49입니다.
- **쉬운 과제에서는 차이가 나지 않습니다.** Lift와 Can에서는 IBC를 뺀 모든 방법이 1.00 근처입니다. 차이는 길거나, 정밀하거나, 여러 사람의 시연을 쓰는 과제에서 벌어집니다. Square, Transport, ToolHang, Kitchen p4가 그렇습니다.
- **IBC는 가장 단순한 과제를 벗어나면 무너집니다.** 경쟁력이 있는 곳은 IBC가 원래 겨냥했던 Push-T(state 입력에서 0.90 / 0.84)뿐이고, Robomimic에서는 0 근처입니다.
- **두 변형은 서로 대신할 수 없습니다.** State 입력에서 CNN은 ToolHang 0.50, Block Push 0.36 / 0.11로 가장 좋은 baseline(0.67, 0.96 / 0.71)보다 낮은데, transformer는 1.00과 0.99 / 0.94입니다. 실제 Push-T에서는 반대로 CNN이 95%, transformer가 65%입니다. "CNN부터 써 보라"는 권고일 뿐 보장이 아닙니다.
- **논문 안에 맞지 않는 숫자가 있습니다.** 본문은 Kitchen p4에서 213% 향상되었다고 쓰지만, Table 4의 값은 0.99와 BET의 0.44이고 이는 125% 향상입니다. Block Push p2의 32%(0.94 대 0.71)는 표와 맞습니다.
- **사전 학습된 vision encoder.** 사전 학습된 encoder를 고정해서 쓰면 성능이 낮습니다(Table 5에서 0.40–0.70. 실제 Push-T에서는 ImageNet 15%, R3M 80%이고 end-to-end는 95%). 사전 학습된 encoder를 10배 작은 learning rate로 fine-tuning하면 처음부터 학습한 것과 비슷하거나 더 좋고, CLIP ViT-B/16은 50 epoch 만에 0.98에 도달했습니다. ViT를 처음부터 학습하면 실패합니다(0.22). 저자들은 데이터가 적기 때문으로 봅니다.
- **가만히 있는 구간이 baseline을 무너뜨립니다.** 실제 Push-T에서 LSTM-GMM은 20회 중 8회 블록 근처에서 멈춰 버렸고, IBC는 20회 중 6회 블록을 너무 일찍 떠났습니다. 소스 붓기에서 LSTM-GMM은 20회 중 15회 소스를 뜬 뒤 국자를 들어 올리지 못했습니다. 저자들은 학습 데이터에서 idle action을 일부러 빼지 않았습니다.

## 한계

- **여전히 behavior cloning입니다.** 저자들도 인정합니다. 성능이 시연의 수준을 넘지 못하고, 실패했거나 최적이 아닌 데이터는 활용하지 못합니다.
- **Forward pass 한 번보다 느립니다.** 계획 하나에 약 0.1 s가 걸립니다. Action chunk가 이 지연을 어느 정도 가려 주지만, 저자들은 제어 주기가 빠른 과제에는 부족할 수 있다고 적었습니다.
- **보장이 없습니다.** Sampling한 action 열이 실행 가능하다거나 충돌하지 않는다는 보장은 어디에도 없습니다. Franka 실험대에서는 별도의 mid-level controller가 충돌 회피와 관절 한계를 강제하고, 저자들은 이 controller가 "학습한 policy를 안전하게 쓰는 데 특히 유용했다"고 적었습니다.
- **비교 조건이 제안 방법에 유리합니다.** 방법마다 가장 잘 맞는 action 공간을 썼고(Diffusion Policy는 position, baseline은 velocity), BET와 IBC의 숫자 일부는 해당 논문에서 가져왔습니다. 46.9%는 과제마다 Diffusion Policy의 두 변형 중 더 좋은 쪽을 골라 계산한 값입니다.
- **실제 로봇 평가의 규모가 작습니다.** 과제당 20회이므로 한 번이 5%p입니다. 양팔 과제에는 baseline이 없고, 머그컵 뒤집기의 baseline은 "같은 데이터의 일부"로 학습했습니다.
- **카메라가 고정된 탁상 manipulation입니다.** 새로운 장면이나 새로운 물체에 대한 실험이 없고, 과제마다 시연이 따로 필요합니다(Push-T 136개, 셔츠 개기는 284개).
- **숫자가 서로 맞지 않는 곳이 있습니다.** 소스 과제의 시연 수가 표에는 90개, 부록에는 50개입니다. Franka Kitchen의 시연 수는 과제 표에 656개, 본문에 566개입니다. DDIM 반복 수는 본문에 10번, 부록 표에 16번입니다.
- **빠진 분석이 있습니다.** Denoising 반복 수에 따른 성공률 변화를 보여 주지 않습니다. 학습 하드웨어와 시간은 실제 Push-T(12시간)에 대해서만 적혀 있습니다.

## 궁금할 만한 질문

**Q. Denoising step마다 새 노이즈를 더하는데, 왜 rollout 하나 안에서 plan이 "왼쪽"과 "오른쪽"을 오가지 않나요?**
Action 16개가 sample 하나이기 때문입니다. 노이즈는 action 열 전체를 "action 열의 지형" 위에서 움직입니다. 절반은 "왼쪽"이고 절반은 "오른쪽"인 열은 두 골짜기 사이의 능선에 있고, 학습한 gradient가 그런 열을 한쪽으로 밀어냅니다. Mode가 바뀔 수 있는 때는 plan과 plan 사이, 즉 다시 계획하는 시점입니다. Plan마다 8 step을 실행하는 편이 1 step만 실행하는 것보다 나은 이유가 여기에 있습니다(Figure 5). 바뀔 기회가 적고, 새 관측에는 로봇이 이미 어느 쪽에 와 있는지가 담겨 있습니다.

**Q. LSTM-GMM의 mixture component를 늘리면 되지 않나요?**
논문의 지적은 mode 개수를 학습 전에 정해야 한다는 것, 그리고 component가 충분해도 이런 모델은 "hyperparameter에 민감하고 mode collapse를 보인다"는 것입니다. Figure 3에서 LSTM-GMM이 한쪽으로 치우친 것이 그 예입니다. Component 개수와 무관한 문제도 있습니다. Mixture를 step마다 sampling하므로 연달아 나온 action이 서로 다른 mode에서 나올 수 있습니다.

**Q. Diffuser와는 무엇이 다른가요?**
논문이 직접 차이를 나열합니다. Diffuser는 state와 action을 함께 모델링하고, 목표를 inpainting으로 고정하며 reward로 guidance를 줍니다. Diffusion Policy는 action만 생성하고, 관측을 FiLM으로 조건에 넣고, inpainting을 빼고, receding horizon으로 다시 계획합니다. 요약하면 Diffuser는 state 공간의 offline planner이고 Diffusion Policy는 영상을 입력으로 받는 closed-loop imitation policy입니다. 1D temporal CNN은 Diffuser에서 물려받았습니다.

**Q. Plan 하나에 0.1 s면 로봇에 충분히 빠른가요?**
이 논문의 과제에서는 충분하고, 이유는 세 가지입니다. Policy는 10 Hz로 돌고 low-level controller가 125 Hz(UR5)나 약 1 kHz(Franka)로 보간합니다. Plan 하나가 16 step을 담고 그중 8 step을 실행하므로 추론은 0.8 s에 한 번만 하면 됩니다. 그리고 latency 실험에서 4 step까지는 지연이 있어도 성능이 떨어지지 않았습니다. 수백 Hz의 feedback이 필요한 과제에는 부족할 수 있다고 저자들도 말합니다.

**Q. CNN과 transformer 중 무엇을 써야 하나요?**
CNN부터 씁니다. 조정할 것이 적고 가장 좋은 hyperparameter가 과제마다 같습니다. Action이 빠르게 변하거나(velocity control), 과제가 길고 여러 단계여서 CNN의 성능이 낮으면 transformer로 바꾸되, attention dropout과 weight decay를 과제마다 조정할 각오를 해야 합니다. 결과 표가 이 조언의 양쪽을 다 뒷받침합니다. State 기반 ToolHang과 Block Push는 transformer가 살렸고, 실제 Push-T는 CNN이 이겼습니다.

**Q. 다들 velocity를 썼는데 왜 여기서는 position control이 더 좋은가요?**
저자들의 추측이고 논문도 그렇게 밝힙니다. "이 점에 가 있어라" 같은 position 목표에는 서로 다른 올바른 값이 여러 개 있어서(블록의 왼쪽, 블록의 오른쪽) multimodality가 강합니다. 0 근처의 velocity는 모호함이 그보다 덜합니다. Mode를 표현하지 못하는 방법이 velocity를 선호한 이유입니다. Diffusion Policy는 mode를 표현할 수 있으므로 position의 장점을 그대로 얻습니다. 오차가 action 열을 따라 쌓이지 않고, 조금 늦게 도착한 position 목표도 여전히 맞는 목표입니다.

**Q. 내 로봇에서 해 보려면 무엇이 필요한가요?**
논문 기준으로는 다음과 같습니다. 10 Hz로 기록하는 teleoperation 장치, 320×240 고정 카메라 한두 대, 과제당 시연 100–300개 정도(논문의 Push-T와 양팔 과제는 136–284개), 보간을 맡는 low-level controller가 있는 position 제어 end-effector, 그리고 데스크톱 GPU 한 장입니다(Nvidia 3080에서 추론 0.1 s). CNN 버전을 To = 2, Tp = 16, Ta = 8로 쓰고, action은 min-max로 정규화하고, end-to-end로 학습합니다. 코드와 데이터는 프로젝트 사이트에 있습니다.

## 실전 관점

**주차 스택에서의 위치.** 두 군데에 쓸 수 있습니다. 먼저 휴머노이드 manipulation입니다. 이 reading list에서 연구실 규모로 가장 해 볼 만한 아이디어입니다. 과제당 teleoperation 시연 수백 개와 일반 소비자용 GPU 한 장이면 됩니다. Foundation model을 쓰기 전에 position action을 쓰는 CNN 버전을 첫 baseline으로 삼는 것이 맞습니다. 다음은 주차입니다. 주차 기동도 Push-T와 같은 의미에서 multimodal합니다. 전진으로 들어갈 수도 후진으로 들어갈 수도 있고, 왼쪽으로 크게 돌 수도 오른쪽으로 돌 수도 있으며, 기어를 한 번 바꿀 수도 세 번 바꿀 수도 있습니다. Regression은 이들을 평균 내서 어떤 차도 따라갈 수 없는 path를 만듭니다. 그 IROS 2023 planner는 committed trajectory의 분포를 학습해 sampler가 어디를 봐야 하는지 알려 주었습니다. 조건부 diffusion model은 그 network를 표현력이 더 높은 모델로 바꾸는 방법입니다.

**실제 차에서 문제가 될 부분.**

- **Feasibility.** Sample은 nonholonomic 제약과 continuous-curvature 제약을 고려하지 않습니다. Sampling-based 주차 planner를 대체하는 것이 아니라 그 planner의 seed로 써야 합니다.
- **평균을 내는 문제는 사라지지만 틀린 mode는 남습니다.** Sample이 빈 공간에 맞지 않는 기동을 아주 매끄럽게 끝까지 밀고 갈 수 있습니다. 충돌 검사로 걸러 내는 과정은 여전히 필요합니다.
- **지연 시간.** 데스크톱 GPU에서 0.1 s는 10 Hz로 움직이는 팔에는 충분합니다. 차량 탑재 컴퓨터에서는 인식 모듈과 같은 GPU를 나눠 써야 합니다.
- **데이터.** 이 policy는 테이블 하나와 고정된 카메라 배치만 보았습니다. 주차장용 policy라면 지도나 occupancy grid를 조건으로 받아야 하고 다양한 주차장 구조로 학습해야 합니다.

**일주일 안에 해 볼 실험.** 시뮬레이션 주차장 하나에서 sampling-based planner로 주차 trajectory 수천 개를 만듭니다. 시작 pose, 주차 칸 pose, occupancy grid를 조건으로 받는 1D-CNN diffusion model을 학습합니다. Query마다 sample을 16–32개 뽑아 RRT\*의 biased sample로 씁니다. 첫 해를 찾기까지의 시간을 uniform sampling, 그리고 committed trajectory를 학습한 sampler network와 비교합니다.

**논문 아이디어.** Feasibility 보장을 그대로 유지하는 sampling-based planner 안에 diffusion으로 만든 sample을 넣고, 학습 기반 방법이 흔히 실패하는 좁은 공간에서 검증하는 연구입니다. 동기는 이 논문의 multimodality 논리에서 가져오고, 이 논문에 없는 보장은 planner가 채웁니다.

**2026년의 독자가 가져갈 것.** "관측을 넣으면 action chunk가 나오고, denoising으로 생성하며, receding horizon으로 실행한다"는 구조가 이제 policy head의 표준입니다. π0는 diffusion을 flow matching으로 바꾸고 앞에 VLM을 붙였고, 주행용 diffusion planner도 같은 루프를 씁니다. 후속 논문들은 이 논문이 근거를 댄 기본 설정을 더는 설명하지 않습니다. Action 열을 예측할 것, 관측을 조건으로 줄 것, position을 쓸 것, 예측한 구간의 절반쯤에서 다시 계획할 것이 그 설정입니다.

## 용어 정리

- **Diffusion model (DDPM)**: 순수한 노이즈에서 출발해 노이즈를 한 step씩 걷어 내도록 학습하는 생성 모델.
- **Score**: log 확률의 gradient. 노이즈 예측 network가 이 값을 (부호를 빼면) 근사합니다.
- **Action chunk**: 한 번에 예측하는 미래 action의 열.
- **Observation / prediction / action horizon (To / Tp / Ta)**: policy가 과거를 몇 step 보는지, 몇 step을 예측하는지, 다시 계획하기 전에 몇 step을 실행하는지를 나타내는 값.
- **Multimodal distribution**: 같은 입력에 대해 서로 다른 정답이 여러 개 있는 분포.
- **Noise schedule**: denoising 반복에 따라 step 크기, scale, 더하는 노이즈가 어떻게 바뀌는지를 정한 것. 여기서는 square cosine schedule입니다.
- **DDIM**: 학습 때보다 적은 denoising step으로 추론할 수 있게 해 주는 sampler.
- **FiLM**: 관측에서 계산한 채널별 scale과 shift로 network에 조건을 넣는 방법.
- **Implicit policy (IBC)**: 학습한 energy 함수의 최솟값으로 action을 정하는 policy.
- **Idle action**: 시연에서 조작자가 멈춰 있는 구간. 한 step만 예측하는 policy는 이 구간에서 멈춰 버리기 쉽습니다.
