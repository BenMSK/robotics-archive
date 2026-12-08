> **TL;DR** π0는 이미지와 글을 이미 이해하는 3B 규모의 vision-language model (VLM)에 300M 규모의 "action expert"를 붙인 모델입니다. Action expert는 flow matching으로 노이즈를 50 step 분량의 연속적인 로봇 action chunk로 바꿉니다. 7가지 로봇 구성에서 모은 약 10,000시간의 데이터로 pre-training한 뒤, 잘 고른 과제 데이터로 fine-tuning합니다. 이렇게 만든 모델은 구겨진 빨래 더미에서 옷을 꺼내 개고, 식탁을 치우고, 상자를 조립합니다. 논문에서 가장 어려운 과제 7개 모두에서 최고 점수의 50%를 넘겼는데, 저자들은 다른 방법으로는 이 과제들을 풀지 못했다고 합니다.

> **고전인 이유:** 이후의 vision-language-action (VLA) 모델 대부분이 따르는 틀을 이 논문이 정했습니다. VLM backbone, diffusion 계열 head가 만드는 연속적인 action chunk, 그리고 LLM처럼 넓게 pre-training한 뒤 좁게 post-training하는 방식입니다. 나중에 코드와 가중치가 openpi로 공개되면서 "로봇 foundation model을 fine-tuning한다"가 대학 연구실에서도 현실적인 선택지가 되었습니다.

| 한눈에 보기 | |
|---|---|
| **과제** | 카메라 이미지와 언어 명령으로 여러 종류의 로봇이 범용 manipulation (조작)을 수행 |
| **입력 → 출력** | 카메라 이미지 2–3장 + 언어 명령 + 관절 state → 연속 action 50개로 된 chunk (각 action은 최대 18개 숫자) |
| **핵심 아이디어** | 3B pre-trained VLM과 attention을 공유하는 300M flow-matching "action expert". 여러 로봇의 10,000시간 데이터로 pre-training한 뒤 잘 고른 데이터로 fine-tuning |
| **실험 환경** | 모두 실제 로봇. Out-of-box 과제 5개, 언어 과제 3개, 새 fine-tuning 과제 5개, 긴 다단계 과제 7개, 각 10회 |
| **대표 결과** | Out-of-box shirt folding ≈1.0 (OpenVLA와 Octo는 ≈0). 가장 어려운 과제 7개 모두에서 최고 점수의 0.5 이상 (그래프에서 읽은 값) |
| **코드** | 논문에는 프로젝트 페이지 링크만 있습니다. 코드와 가중치는 나중에 openpi(github.com/Physical-Intelligence/openpi)로 공개되었습니다. 10,000시간 데이터셋은 공개되지 않았습니다 |

## 왜 이 논문인가

요즘 로봇 연구실이라면 어디서나 "그냥 VLA를 쓰면 되지 않나?"라는 질문을 듣습니다. π0는 그 질문에 답하기 전에 읽어야 할 논문입니다. Diffusion Policy의 action chunk를 가져오고, diffusion을 flow matching으로 바꾸고, 이 둘을 인터넷 데이터로 pre-training된 모델 위에 올렸습니다.

**Flow matching**을 로봇 학습 도구로 익히기에도 가장 깔끔한 논문입니다. 논문은 가장 단순한 형태의 flow matching을 씁니다. 노이즈에서 데이터까지 직선으로 잇고, 실행할 때 Euler step을 10번 밟습니다. 같은 head가 팔의 움직임 대신 주차 trajectory를 출력할 수도 있습니다. 그래서 이 글은 대부분의 분량을 이 메커니즘에 씁니다. 글만 읽고도 직접 구현할 수 있도록 하는 것이 목표입니다.

휴머노이드도 함께 다루는 연구실이라면 바로 쓸 곳은 휴머노이드 manipulation입니다. 이 논문은 pre-training으로 무엇을 얻고 어디서는 아무것도 얻지 못하는지도 다른 논문보다 분명하게 보여 줍니다.

## 먼저 알아둘 것

- **Vision-language model (VLM)과 token.** 웹의 이미지와 글로 학습한 큰 transformer입니다. 이미지는 patch로 잘라 각각 벡터로 embedding하고, prompt의 단어도 같은 방식으로 embedding합니다. 그래서 모델 입장에서는 입력 전체가 긴 **token** 열 하나입니다. 각 layer에서 token은 **attention**으로 다른 token의 정보를 모아 새 값을 만듭니다. 자기 query를 다른 모든 token의 key와 비교하고, 그 결과에 따라 value를 가중 평균합니다. **KV cache**는 바뀌지 않는 token의 key와 value를 저장해 두어 다시 계산하지 않게 하는 장치입니다.
- **Vision-language-action model (VLA).** VLM을 더 학습시켜 로봇 action을 출력하게 만든 모델입니다. 이전의 VLA(RT-2, OpenVLA)는 action의 각 차원을 여러 구간으로 나누고, 그 구간 번호를 글자 token처럼 하나씩 차례로 출력합니다. 빠르고 정밀한 움직임에는 느리고 거칩니다.
- **Action chunk.** Policy (정책)가 action 하나가 아니라 앞으로 할 action 여러 개를 짧은 열로 한꺼번에 예측하는 방식입니다. π0는 호출 한 번에 H = 50개, 즉 50 Hz에서 1초 분량을 예측합니다. 움직임이 매끄러워지고, network가 초당 몇 번밖에 돌지 못해도 로봇은 50 Hz로 움직일 수 있습니다.
- **Action을 만드는 생성 모델: diffusion과 flow matching.** 사람의 시연은 **multimodal**(답이 여러 개)입니다. 같은 장면에서 어떤 작업자는 수건을 왼쪽에서 잡고 다른 작업자는 오른쪽에서 잡습니다. 단순한 제곱 오차로 학습한 network는 둘의 **평균**을 예측하고, 그 평균은 허공을 잡는 동작일 수 있습니다. 생성 모델은 평균 대신 좋은 답 하나를 **뽑습니다**. Diffusion과 flow matching은 둘 다 무작위 노이즈에서 출발해 여러 step에 걸쳐 sample로 다듬습니다. Flow matching에서는 network가 **velocity**를 출력하도록 학습합니다. 노이즈가 일부 섞인 sample이 데이터에 도달하려면 어느 방향으로 움직여야 하는지를 나타내는 값입니다.
- **Pre-training, post-training, cross-embodiment.** 큰 언어 모델은 먼저 방대하고 정제되지 않은 데이터로 학습한 다음, 원하는 행동을 가르치는 작고 잘 고른 데이터로 fine-tuning합니다. π0는 이 두 단계 구성을 그대로 가져옵니다. 또 pre-training 데이터는 팔 하나짜리, 양팔, 이동형 base가 달린 로봇처럼 서로 다른 여러 로봇에서 모아 모델 하나에 섞어 넣습니다.

## 문제

논문은 범용 로봇 policy를 가로막는 장애물로 세 가지를 듭니다. 데이터가 부족하고, 일반화가 잘 되지 않고, 작은 변화에도 쉽게 실패합니다. 기존 모델은 저마다 이 중 일부만 다뤘습니다.

| 접근 | 동작 방식 | 실패하는 지점 |
|---|---|---|
| 과제별 imitation (ACT, Diffusion Policy) | 과제 하나의 시연 수십–수백 개로 작은 network를 처음부터 학습 | 매끄럽고 정교하지만 자기가 본 시연 바깥은 전혀 모릅니다 |
| Autoregressive VLA (OpenVLA, 7B) | Pre-training된 VLM이 이산화한 action을 token으로 출력. 호출 한 번에 한 step | 의미에 대한 지식은 물려받지만 action chunk가 없고 높은 주파수로 제어하지 못합니다 |
| 작은 범용 policy (Octo, 93M) | 작은 transformer에 diffusion head를 달고 여러 로봇의 데이터로 학습 | Chunk는 지원하지만 모델의 표현력이 제한적이고 인터넷 지식이 없습니다 |

논문이 겨냥한 빈자리는 이렇습니다. 인터넷 규모의 지식과 빠르고 매끄럽고 정교한 제어를 함께 갖춘 모델이 없었고, pre-training의 효과가 분명히 드러날 만큼 큰 데이터로 이를 해 본 사람도 없었습니다. 저자들은 학습 방식이 구조만큼 중요하다고도 주장합니다. 깨끗한 데이터로만 학습하면 실수를 본 적이 없어서 실수에서 회복하지 못합니다. 폭넓고 지저분한 데이터로만 학습하면 끝내 효율적으로 움직이지 못합니다.

## 핵심 아이디어

재료는 세 가지이고, 논문은 셋이 모두 필요하다고 주장합니다.

1. **VLM에서 출발합니다.** PaliGemma(400M 파라미터의 SigLIP image encoder와 2.6B 파라미터의 Gemma 언어 모델, 합쳐서 약 3B)가 웹에서 배운 물체와 언어에 대한 지식을 가져옵니다.
2. **Flow matching으로 학습한 action expert를 더합니다.** 로봇 state와 action token은 별도의 더 작은 transformer 가중치(300M)를 거치고, 이 가중치는 VLM의 token에 attention할 수 있습니다. 출력은 H = 50개의 연속적인 action으로 이루어진 chunk입니다.
3. **넓게 pre-training하고 좁게 post-training합니다.** 다양하지만 완벽하지 않은 데이터에서는 폭넓은 기술과 실수했을 때 회복하는 법을 배웁니다. 작고 품질 좋은 데이터에서는 과제 하나를 능숙하게 해내는 법을 배웁니다.

![Figure 1. 전체 학습 방식. 왼쪽: π cross-embodiment 로봇 데이터셋(로봇 구성 7가지, 식탁 치우기, 장보기 봉투 담기, 건조기 비우기 같은 과제). 가운데 위: 인터넷 규모의 pre-training(VLM을 통해)과 Open X-Embodiment 데이터도 모델에 들어갑니다. 가운데: pre-training된 VLM에 action expert를 붙인 π0 모델. 가운데 아래: 고품질 post-training 데이터. 오른쪽: 모델을 쓰는 세 가지 방식입니다. Pre-training에 있던 과제는 zero-shot으로, 어려운 과제(건조기 비우기, 셔츠 개기)는 특화 post-training으로, 처음 보는 과제(서랍에 물건 넣기, 키친타월 교체)는 적은 데이터의 post-training으로 해결합니다. (논문 그림)](fig6.jpg)

**비유.** 요리책을 전부 읽고 요리 영상도 전부 봤지만 칼을 한 번도 잡아 본 적 없는 사람을 떠올려 봅시다. 이 사람이 VLM입니다. Action expert는 그 머리에 달아 준 숙련된 손입니다. Pre-training은 여러 주방을 돌며 몇 년 동안 이런저런 일을 해 본 경험이고, 냄비를 태운 일과 그때 어떻게 수습했는지도 여기에 들어 있습니다. Post-training은 식당 한 곳에서 받는 2주짜리 교육이고, 그 집 메뉴를 깔끔하게 만드는 방법만 보여 줍니다. 교육만 받은 요리사는 처음 무언가를 쏟는 순간 당황합니다. 잡일 경험만 있는 요리사는 느리고 서툽니다. 논문은 둘 다 필요하다고 말합니다.

| | 이전 VLA | Diffusion Policy | π0 |
|---|---|---|---|
| 인터넷 지식 | 있음 | 없음 | 있음 |
| Action 출력 | 이산 token, 한 step | 연속적인 chunk | 50개짜리 연속 chunk |
| 제어 주파수 | 낮음 | 높음 | 최대 50 Hz |
| 학습 데이터 | 여러 로봇 | 과제 하나 | 여러 로봇으로 학습한 뒤 과제 하나 |

## 작동 방식

```flow
1. 데이터 mixture 구성 | 로봇 구성 7가지와 과제 68개에서 직접 모은 903M timestep에 공개 데이터셋을 더하고, 과제-로봇 조합마다 n^0.43으로 가중치를 줍니다.
2. 관측을 token으로 | 이미지 2–3장은 SigLIP을 거치고, 언어 명령과 18개 숫자로 된 관절 state와 함께 하나의 열이 됩니다.
3. Transformer 하나, expert 둘 | 이미지와 텍스트 token은 3B PaliGemma 가중치를, state와 action token은 300M action expert를 쓰며 둘은 attention에서만 만납니다.
4. Flow matching으로 학습 | 실제 50 step chunk에 무작위 τ만큼 노이즈를 섞고 velocity A − ε을 regression합니다. Pre-training은 700k step입니다.
5. Post-training | 필요하면 과제 하나의 잘 고른 데이터 1시간에서 100시간 이상으로 fine-tuning합니다. High-level VLM이 하위 명령을 줄 수 있습니다.
6. Sampling과 실행 | Prefix를 cache하고 노이즈에서 Euler step 10번(RTX 4090에서 73 ms), action 16–25개를 open-loop로 실행한 뒤 반복합니다.
```

![Figure 3 (모델 부분). 왼쪽 파란색: 카메라 이미지 최대 세 장이 각각 ViT를 거치고, 텍스트 명령("fold shirt")과 함께 pre-training된 VLM(SigLIP 400M + Gemma 2.6B)에 들어갑니다. 오른쪽 초록색: action expert(300M)가 로봇 state q_t와 노이즈 섞인 action chunk를 받아 VLM token에 attention하고, 여러 번 다듬은 끝에(점선 고리) action chunk a_t … a_t+H를 출력합니다. (논문 그림)](fig1.jpg)

### 1단계: 데이터 mixture 구성

**입력.** 학습 예제 하나는 timestep 하나입니다. 관측 o_t와 action chunk A_t의 쌍이고, A_t에는 실제로 실행된 다음 50개의 action이 들어 있습니다. 저자들은 데이터 양을 timestep 단위로 셉니다.

| 출처 | 규모 |
|---|---|
| 저자들이 직접 모은 dexterous 데이터 | 903M timestep (단일 팔 106M, 양팔 797M), 과제 68개, 로봇 구성 7가지 |
| 공개 데이터셋 (OXE "Magic Soup" 부분집합, Bridge v2, DROID) | 학습 mixture의 9.1%. 제어 주기 2–10 Hz, 카메라 1–2대 |
| Post-training 데이터 | 가장 단순한 과제는 5시간, 가장 어려운 과제는 100시간 이상 |

여기서 "과제"는 범위가 넓습니다. "Bussing" 하나에 온갖 식기, 컵, 수저, 쓰레기가 다 들어가므로, 과제 68개 안에는 숫자보다 훨씬 많은 행동이 담겨 있습니다. 언어 label은 두 종류입니다. 과제 이름과 **segment annotation**입니다. 후자는 약 2초 길이의 구간에 붙인 "pick up the napkin" 같은 세밀한 설명입니다.

**가중치 조정.** 과제와 로봇의 조합 중에는 다른 것보다 훨씬 큰 것이 있습니다(빨래 개기 데이터가 특히 많습니다). 그래서 조합마다 n^0.43으로 가중치를 줍니다. n은 그 조합의 sample 수입니다.

```
조합 k의 비중  ∝  n_k ^ 0.43
```

큰 데이터셋도 여전히 더 많이 학습되지만, 크기에 비례하는 것보다는 훨씬 덜 학습된다는 뜻입니다. 간단한 계산을 해 보면(저희 계산), sample이 100배 많은 조합은 100배가 아니라 100^0.43 ≈ 7.2배의 비중을 받습니다. 10배 많으면 10^0.43 ≈ 2.7배입니다. 이 조정이 없으면 모델은 대부분의 시간을 빨래에 쓰게 됩니다.

![Figure 4. Pre-training mixture. 왼쪽 원그래프: timestep 수로 본 출처별 상대 크기(Bimanual ARX 하나가 51%). 오른쪽 원그래프: 가중치 조정 후 mixture에서 각 출처가 차지하는 비중(Bimanual ARX는 34.2%로 줄고, Mobile Trossen이나 Bimanual UR5e 같은 작은 출처는 커집니다). (논문 그림)](fig7.jpg)

Figure 4를 보면 오른쪽 원그래프가 왼쪽보다 고르게 퍼져 있습니다. 맞춰 보지 못한 부분이 하나 있습니다. 오른쪽 원그래프에서 9.1이라고 적힌 조각은 Mobile Trossen(노란색)이고, OXE Magic Soup 조각(보라색)은 4로 읽힙니다. 그런데 본문은 공개 데이터가 mixture의 9.1%라고 씁니다. 본문은 Bridge v2와 DROID도 함께 세는데, 원그래프에는 이 둘이 따로 나와 있지 않습니다.

![Figure 5. 데이터셋에 들어 있는 7가지 로봇 구성. 위: 양팔 UR5e, 양팔 Trossen, 양팔 ARX. 아래: 단일 UR5e, Franka, 그리고 이동형 manipulator 두 종류(nonholonomic base의 Mobile Trossen, holonomic base의 Mobile Fibocom). 모델 하나를 이 로봇 전부의 데이터로 학습합니다. (논문 그림)](fig5.jpg)

**로봇 구성**(Figure 5)과 각 로봇의 configuration, action 벡터 크기는 다음과 같습니다.

| 로봇 | 카메라 | Configuration / action 차원 |
|---|---|---|
| UR5e (팔 하나, parallel gripper) | 2 | 7 / 7 |
| 양팔 UR5e | 3 | 14 / 14 |
| Franka | 2 | 8 / 8 |
| 양팔 Trossen (ALOHA 방식, 6-DoF ViperX 2개) | 3 | 14 / 14 |
| 양팔 ARX / AgileX (6-DoF 팔 2개) | 3 | 14 / 14 |
| Mobile Trossen / ARX (Mobile ALOHA, nonholonomic base) | 3 | 14 / 16 |
| Mobile Fibocom (ARX 팔 2개, holonomic base) | 3 | 14 / 17 |

### 2단계: 관측을 token으로 바꾸기

**입력.** 관측은 o_t = [I¹_t, …, Iⁿ_t, ℓ_t, q_t]입니다. RGB 이미지 I 두세 장, 언어 token 열 ℓ, 관절 각도 q로 이루어집니다.

**처리 과정.**

- 이미지는 각각 SigLIP vision encoder를 거쳐 이미지 token 묶음이 되고, 단어 token과 같은 embedding 공간으로 투영됩니다.
- 언어 명령은 텍스트로 tokenize합니다.
- State q_t는 linear projection을 거쳐 token **하나**가 됩니다.
- 노이즈 섞인 action chunk(4단계)는 미래 timestep마다 하나씩, token 50개가 됩니다.

**모든 로봇을 한 가지 모양으로.** State q와 각 action a는 항상 숫자 18개입니다. 가장 큰 로봇의 크기에 맞춘 것으로, 6-DoF 팔 2개, gripper 2개, 이동형 base, 상하로 움직이는 torso를 담을 수 있습니다. 7차원인 UR5e는 앞의 7칸만 채우고 나머지는 0으로 채웁니다. 카메라가 세 대보다 적은 로봇은 빈 이미지 자리를 mask합니다. 덕분에 로봇마다 따로 head를 두지 않고도 network 하나로 7가지 구성을 모두 학습합니다. 저희 해석으로는, 다른 정보가 없으므로 모델은 지금 어떤 로봇을 움직이는지 이미지와 state에서 알아내야 합니다.

### 3단계: Transformer 하나, expert 둘

π0는 **가중치를 두 벌** 가진 transformer 하나입니다. 논문은 이를 expert가 둘인 mixture of experts에 비유합니다. Token마다 둘 중 한쪽으로 보냅니다.

| Token | Expert | 크기와 출처 |
|---|---|---|
| 이미지, 언어 | VLM backbone | Gemma 2B 설정(width 2048, depth 18, MLP 16,384, head 18개, key-value head 1개, head 크기 256), PaliGemma로 초기화 |
| State, 노이즈 섞인 action | Action expert | Width 1024, MLP 4096, 약 300M 파라미터, 처음부터 학습 |

두 expert는 **self-attention에서만 정보를 주고받습니다**. 각 layer에서 token은 자기 expert의 가중치로 query, key, value를 계산하고, attention은 열 전체에 대해 계산하며, 그 뒤 각 token은 자기 expert의 feed-forward block을 거칩니다. Attention 공간만 맞으면 되므로 width와 MLP 크기는 달라도 됩니다. 저희가 설정을 읽은 바로는, 두 expert가 18개 layer와 18 × 256 attention 구조를 공유하고 action expert는 폭만 좁습니다. 폭을 줄인 것은 의도된 선택입니다. Action token은 추론 한 번에 network를 10번 지나가므로(6단계) 가벼워야 합니다.

왜 굳이 가중치를 따로 둘까요? 이 아이디어는 Transfusion에서 왔습니다. Transfusion은 transformer 하나를 연속 token에는 flow-matching loss로, 이산 token에는 cross-entropy loss로 학습합니다. 저자들은 로봇 token에 별도 가중치를 주었더니 "성능이 좋아졌다"고 보고합니다. 저희 해석으로는, VLM 가중치는 이미지와 단어에 맞춰져 있어서 관절 각도와 노이즈 섞인 action까지 처리하게 하면 웹에서 배운 것이 흐트러집니다.

**누가 누구에게 attention할 수 있는가.** 입력 열은 block 세 개로 나뉘고 block-causal mask를 씁니다. Block 안에서는 서로 모두 볼 수 있고, 앞 block은 볼 수 있지만 뒤 block은 볼 수 없습니다.

| Block | 내용 | Attention할 수 있는 범위 |
|---|---|---|
| 1 | 이미지, 언어 | Block 1만 |
| 2 | State q_t | Block 1–2 |
| 3 | 노이즈 섞인 action token 50개 | Block 1–3 |

논문은 벽마다 이유를 듭니다.

- Block 1은 로봇 token을 볼 수 없으므로, VLM 부분은 자기 pre-training 때와 똑같은 종류의 입력만 받습니다. PaliGemma에서 벗어나는 distribution shift를 최소로 줄이려는 것입니다.
- State는 10번의 다듬기 step 동안 바뀌지 않으므로 따로 block을 만듭니다. Action을 볼 수 없으므로 key와 value를 추론마다 한 번만 계산해 cache할 수 있습니다.
- Action token은 서로를 포함해 모든 것을 봅니다("full bidirectional attention"). 그래서 chunk 안의 action 50개가 함께 만들어지고 서로 어긋나지 않습니다.

### 4단계: Flow matching으로 학습

이 논문의 핵심이고, 제대로 익혀 둘 만한 부분입니다. 일곱 조각으로 나눠 살펴봅니다.

**4a. 원하는 것.** 모델은 p(A_t | o_t)를 표현해야 합니다. 관측이 주어졌을 때 좋은 action chunk의 **분포**이지, 답 하나가 아닙니다. A_t = [a_t, a_t+1, …, a_t+49]는 50 × 18 배열입니다.

**4b. 노이즈에서 데이터로 가는 직선.** A와 같은 모양의 Gaussian 노이즈 ε을 뽑습니다(숫자 900개를 각각 N(0, 1)에서 독립적으로). 0과 1 사이의 flow 시간 τ를 고릅니다. 그리고 **노이즈 섞인 action**을 이렇게 정의합니다.

```
A^τ = τ · A + (1 − τ) · ε
```

- A: 데이터셋의 실제 action chunk입니다.
- ε: 순수한 노이즈입니다.
- τ: flow matching 시간입니다. τ = 0이면 순수한 노이즈, τ = 1이면 깨끗한 action입니다. (방향에 주의해야 합니다. 많은 diffusion 논문에서는 t = 0이 깨끗한 쪽인데, 여기서는 반대입니다.)

즉 A^τ는 노이즈 sample과 실제 action을 잇는 직선 위의 점이고, action 쪽으로 τ만큼 와 있습니다. 숫자 하나로 보면, A = 0.8이고 ε = −0.4일 때 τ = 0.25에서 노이즈 섞인 action은 0.25 × 0.8 + 0.75 × (−0.4) = −0.1이고, τ = 0.75에서는 0.6 − 0.1 = 0.5입니다.

논문은 이 경로를 q(A^τ | A) = N(τA, (1 − τ)I)로 씁니다. 글자 그대로 읽으면 분산이 (1 − τ)입니다. 그런데 논문이 실제로 설명하는 sampling 규칙 A^τ = τA + (1 − τ)ε은 표준편차가 (1 − τ), 즉 분산이 (1 − τ)²입니다. 구현할 때는 sampling 규칙을 따르면 됩니다.

**4c. 목표값: 그 직선을 따라가는 velocity.** A^τ를 τ로 미분합니다.

```
u = d A^τ / dτ = A − ε
```

즉 점을 직선을 따라 옮기는 velocity는 A − ε으로 일정합니다. 직관에 도움이 되는 다른 표현도 있습니다.

```
u = (A − A^τ) / (1 − τ)
```

"남은 거리를 남은 시간으로 나눈 값"입니다. 위 예의 τ = 0.25에서 계산하면 (0.8 − (−0.1)) / 0.75 = 1.2이고, A − ε = 0.8 − (−0.4) = 1.2와 같습니다. 두 표현이 일치합니다.

**4d. Loss.** Network v_θ(action expert의 출력을 linear layer로 decode한 값)는 노이즈 섞인 chunk와 관측을 보고 그 velocity를 예측해야 합니다.

```
L(θ) = E [ ‖ v_θ(A^τ, o) − (A − ε) ‖² ]
```

- 기댓값은 mixture에서 뽑은 학습 쌍 (o, A), 새로 뽑은 노이즈 ε, 무작위 τ에 대해 취합니다.
- Norm은 chunk의 숫자 50 × 18개 전체에 대해 계산합니다.
- θ: 학습하는 모든 가중치입니다.

말로 하면 "이 노이즈 섞인 점에서 진짜 action은 어느 방향에, 얼마나 빠르게 있는가?"를 배우는 것입니다. 위 예에서 목표가 1.2인데 network가 1.0을 출력하면, 그 원소는 loss에 (1.0 − 1.2)² = 0.04를 더합니다.

여기서 언어와 이미지 token에는 별도의 loss가 없습니다. 논문이 설명하는 것은 action token에 대한 이 flow-matching loss 하나뿐입니다.

**4e. 왜 평균이 아니라 분포를 배우는가.** Network는 A나 ε을 보지 못하고 둘을 섞은 A^τ만 봅니다. 같은 노이즈 섞인 점을 지나는 (A, ε) 쌍은 아주 많습니다. 그 점에서 제곱 오차를 가장 작게 하는 답은 그 점을 만들 수 있었던 모든 쌍에 대한 A − ε의 **평균**입니다. 이렇게 평균한 field를 marginal velocity field라고 부르고, 저자들이 인용한 flow matching 논문들은 이 field를 따라가면 노이즈 분포 전체가 데이터 분포로 옮겨진다는 것을 증명했습니다. 그 결과 두 가지가 생기고, 아래 예시가 이를 구체적으로 보여 줍니다.

- τ가 0 근처일 때는 노이즈 섞인 점이 A에 대해 거의 아무것도 알려 주지 않으므로, field는 평균 action E[A | o]를 가리킵니다.
- τ가 커지면 점이 이미 한쪽에 치우쳐 있으므로, field는 가장 가까운 mode를 가리킵니다. 그래서 노이즈를 다르게 뽑으면 평균이 아니라 서로 다른 올바른 action에 도착합니다.

**4f. Network에 τ 알려 주기.** Velocity는 τ에 따라 달라지므로 network가 τ를 알아야 합니다. 노이즈 섞인 action a^τ(chunk의 한 행, 숫자 18개)마다 입력 token은 다음과 같습니다.

```
token = W3 · swish( W2 · concat( W1 · a^τ , φ(τ) ) )
```

- W1 (w × d)은 action의 숫자 d = 18개를 expert 폭 w = 1024로 올립니다.
- φ(τ)는 τ의 sinusoidal encoding이고 숫자 w개짜리 벡터입니다. Transformer가 위치를 표현할 때 쓰는 방법과 같습니다.
- W2 (w × 2w)는 두 절반을 섞고, swish는 부드러운 activation, W3 (w × w)은 마지막 projection입니다.

즉 action token 하나하나가 "노이즈 섞인 action이 무엇인지"와 "노이즈가 얼마나 섞였는지"를 함께 담습니다.

**4g. 어떤 τ로 학습할까.** 원래 flow matching 논문들은 τ를 [0, 1]에서 균일하게 뽑습니다. 이미지 모델(Esser et al.)은 가운데를 더 자주 뽑습니다. π0는 노이즈가 많은 쪽을 더 자주 뽑습니다.

```
p(τ) = Beta( (s − τ) / s ; 1.5, 1 ),   s = 0.999
```

![Figure 14. 학습 시간 τ를 뽑는 확률 밀도. τ = 0(순수한 노이즈)에서 가장 높고 점점 낮아지다가, cutoff s = 0.999 위에서는 0입니다. (논문 그림)](fig8.jpg)

말로 하면, Beta(1.5, 1) 밀도는 √x 모양이므로 p(τ)는 τ = 0에서 τ = s까지 √(1 − τ/s)처럼 줄어듭니다(Figure 14). 저희 계산으로 밀도는 τ = 0에서 약 1.5, τ = 0.5에서 1.06, τ = 0.9에서 0.47, τ = 0.99에서 0.14입니다. 학습 sample의 약 65%가 τ < 0.5이고(균일하게 뽑으면 50%), τ의 평균은 약 0.4입니다.

논문이 드는 이유는 두 가지입니다.

- **Action에서는 노이즈가 많은 쪽이 어렵습니다.** 노이즈가 많을 때 모델은 사실상 평균 action E[A | o]를 예측해야 합니다. 캡션이 주어진 이미지라면 그 평균은 쉽습니다(흐릿한 평균 이미지). 풍부한 관측이 주어진 action은 그렇지 않습니다. 캡션이 이미지를 제약하는 것보다 관측이 action을 훨씬 강하게 제약하기 때문입니다.
- **맨 위 구간은 쓰이지 않습니다.** 실행할 때 network는 τ = 0, δ, 2δ, …, 1 − δ에서만 호출되고 1 − δ보다 큰 값에서는 호출되지 않습니다. 그래서 step δ가 1 − s보다 크기만 하면 s 위의 시간은 필요 없습니다. s = 0.999이면 step을 1/1000까지, 즉 적분 step을 최대 1,000번까지 쓸 수 있습니다.

**논문이 밝힌 학습 설정.** 전체 pre-training 모델은 700k step, 비교용 "parity" 버전은 160k step을 학습했습니다. Batch 크기, optimizer, learning rate, 사용한 연산량은 논문에 없습니다.

### 5단계: Post-training과 선택적인 high-level policy

Pre-training된 모델(**base model**)은 언어 명령을 따르고 여러 과제를 "기초적인 수준으로" 해냅니다. 특정 과제를 위해서는 "일관되고 매끄러운 전략"을 보여 주는 잘 고른 데이터로 fine-tuning합니다. 새 과제 실험에서는 1, 5, 10시간, 가장 어려운 과제에서는 5시간에서 100시간 이상을 씁니다. Loss는 같은 flow-matching loss입니다.

저자들이 두 단계로 나누는 이유는 이렇습니다. 다양하지만 품질이 낮은 pre-training 데이터에는 실수와 회복이 들어 있고, 깨끗한 post-training 데이터에는 이런 장면이 드뭅니다. Post-training 데이터는 과제를 잘 해내는 법을 가르칩니다. 7절은 결과를 직접 이렇게 씁니다. 고품질 데이터만으로 학습하면 "실수에서 안정적으로 회복하지 못하는 쉽게 무너지는 모델"이 되고, pre-training 모델만 쓰면 "매끄러운 전략을 늘 보여 주지는 못합니다".

전략이 필요한 긴 과제(식탁 전체 치우기)에서는 별도의 **high-level VLM policy**가 "bus the table"을 "pick up the napkin", "throw the napkin into the trash" 같은 짧은 명령으로 나눠 π0에 보냅니다. SayCan과 같은 방식입니다. π0의 pre-training label에 2초 길이의 segment annotation이 들어 있으므로 π0는 이런 명령을 알아듣습니다.

### 6단계: Sampling과 실행

실행할 때는 순수한 노이즈 A⁰ ~ N(0, I)에서 출발해 학습한 velocity를 τ = 0부터 τ = 1까지 **forward Euler 규칙**으로 적분합니다.

```
A^(τ+δ) = A^τ + δ · v_θ(A^τ, o)
```

- δ = 0.1이므로 10 step입니다.
- Step 하나는 action token 50개가 action expert를 한 번 지나가는 것입니다.

말로 하면, network가 가리키는 방향으로 조금 움직이고, 새 위치에서 다시 묻고, 이를 반복합니다. Field가 완전히 직선이라면(가능한 action이 하나뿐이라면) 크기 1짜리 step 한 번으로 바로 답에 도착합니다. ε + 1 × (A − ε) = A이기 때문입니다. 가능한 action이 여럿이면 경로가 휘므로(아래 예시) step이 몇 번 필요합니다. 논문은 10번을 쓰고 다른 step 수는 보고하지 않습니다.

**Cache 덕분에 10 step이 싸집니다.** 이미지, 텍스트, state는 step 사이에 바뀌지 않으므로 key와 value를 한 번만 계산합니다. 다시 계산하는 것은 action token 50개뿐입니다. 카메라 3대, NVIDIA RTX 4090에서 논문이 잰 시간은 다음과 같습니다.

| 부분 | 시간 |
|---|---|
| Image encoder | 14 ms |
| 관측 forward pass (이미지, 텍스트, state. 이후 cache) | 32 ms |
| Action forward pass 10번 (flow) | 27 ms |
| 외부 컴퓨터에서 추론할 때의 network 지연 | 13 ms |
| 로봇에 탑재한 경우의 합계 | 73 ms |
| 외부 컴퓨터에서 추론하는 경우의 합계 (Wi-Fi로 연결한 이동형 로봇) | 86 ms |

즉 flow step 10번이 27 ms로, 관측을 한 번 지나가는 것보다도 쌉니다.

**Chunk 실행.** Chunk는 action 50개입니다. 50 Hz 로봇은 앞의 25개(0.5 s)를 open-loop로 실행하고 모델을 다시 호출합니다. 20 Hz 로봇(UR5e, Franka)은 16개(0.8 s)를 실행합니다. 저자들은 초기에 temporal ensembling(연속한 chunk의 겹치는 부분을 평균)을 시도했다가 성능이 떨어져서 아무것도 합치지 않기로 했습니다.

**VLM이 없는 baseline, π0-small.** Ablation을 위해 저자들은 VLM으로 초기화하지 않은 470M 모델을 따로 만들었습니다. 언어는 DistilBERT로, 이미지는 더 작은 pre-trained ViT(R26-S-32 ResNet-ViT hybrid, 카메라끼리 가중치를 공유하지 않음)로 encoding합니다. 관측을 처리하는 transformer는 인터넷 데이터로 pre-training하지 않았습니다. Action expert는 DiT 구조로, 관측 encoder의 출력에 cross-attention하고 τ는 AdaLN-Zero layer로 받습니다. Flow step은 역시 10번입니다. 크기, 초기화, 구조가 한꺼번에 π0와 다르다는 점은 결과를 읽을 때 중요합니다.

## 예시로 따라가기

**1부. 숫자 하나로 학습하고 sampling하기.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. Action 차원 하나, 즉 관절 목표값 하나만 봅니다. 시연의 값은 A = 0.8 rad이고, 뽑힌 노이즈는 ε = −0.4입니다.

| 단계 | 값 |
|---|---|
| 학습: τ = 0.25를 뽑음 | A^τ = 0.25 × 0.8 + 0.75 × (−0.4) = −0.1 |
| 학습 목표 (velocity) | A − ε = 0.8 − (−0.4) = 1.2 |
| Network가 1.0을 예측 | Loss 기여 (1.0 − 1.2)² = 0.04 |
| 추론: 시작 | A⁰ = −0.4 (순수한 노이즈) |
| 추론: 1 step 후 | −0.4 + 0.1 × 1.2 = −0.28 |
| 추론: 5 step 후 | 0.2 |
| 추론: 10 step 후 | 0.8 |

시연된 action이 하나뿐이면 모든 step이 같은 방향을 가리키고, 열 step 뒤에 정확히 그 action에 도착합니다.

**2부. 올바른 action이 둘일 때: flow matching이 평균을 내지 않는 이유.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 시연의 절반은 A = +1(장애물을 왼쪽으로 지나감), 절반은 A = −1(오른쪽으로 지나감)입니다. 평균인 0은 장애물로 곧장 들어가는 동작입니다. A에 대해 단순한 제곱 오차로 학습한 network는 바로 이 값을 출력합니다.

이 toy 문제에서는 가장 좋은 velocity field를 정확히 쓸 수 있습니다. v(x, τ) = (E[A | x, τ] − x) / (1 − τ)이고, E[A | x, τ]는 노이즈 섞인 점 x를 만들었을 가능성으로 두 mode를 가중 평균한 값입니다. 노이즈 x = 0.5에서 출발해 Euler step을 따라가 봅니다.

| τ | x | E[A given x] | velocity |
|---|---|---|---|
| 0.0 | 0.500 | 0.000 | −0.500 |
| 0.2 | 0.406 | 0.126 | −0.350 |
| 0.4 | 0.350 | 0.370 | +0.034 |
| 0.5 | 0.353 | 0.609 | +0.511 |
| 0.6 | 0.405 | 0.908 | +1.259 |
| 0.8 | 0.687 | 1.000 | +1.566 |
| 1.0 | 1.000 | | |

표를 위에서 아래로 읽어 봅니다.

- **초반**(τ ≤ 0.3)에는 점이 거의 아무것도 알려 주지 않으므로 field가 점을 평균인 0 쪽으로 당깁니다. 논문의 τ sampling이 강조하는 "E[A | o]를 배우는" 구간이 바로 여기입니다.
- **중반**(τ ≈ 0.4–0.6)에는 점이 아직 양수 쪽에 있으므로 +1이 더 그럴듯한 mode가 되고 velocity의 방향이 바뀝니다.
- **후반**(τ ≥ 0.7)에는 sample이 +1로 곧장 가서 도착합니다.

−0.5에서 출발하면 거울처럼 대칭으로 움직여 −1에 도착합니다. 0.05에서 출발해도 +1에 도착하는데, τ = 0.7 무렵에야 방향을 정합니다. 모든 sample이 올바른 action 하나에 도착하고, 0에 도착하는 sample은 없습니다. 실제 모델은 숫자 900개로 같은 일을 하고, 이때 "mode"는 수건의 왼쪽 모서리를 잡는 동작과 오른쪽 모서리를 잡는 동작처럼 움직임 전체입니다.

**3부. 빨래 개기 (Figure 13).** 논문이 대표로 내세우는 과제입니다. 옷 다섯 벌(M, L, XL 셔츠 3벌, 반바지 2벌)이 구겨진 채 통에 들어 있고, 옷마다 두 번씩 모두 10회 시도합니다. 옷 한 벌마다 통에서 꺼내기, 펴기, 개기, 쌓기로 최대 4점을 받습니다. 빨래 데이터만으로 학습한 π0는 평균 약 0.22점입니다. Fine-tuning하지 않은 pre-training 모델은 약 0.30점입니다. Pre-training 후 fine-tuning하면 약 0.82점입니다(그래프에서 읽은 값). 잘 고른 데이터만 쓰면 쉽게 무너지는 policy가 되고, 폭넓은 데이터만 쓰면 서툰 policy가 됩니다.

## 결과

**실험 구성.** 모든 실험은 실제 로봇으로 했습니다. 각 숫자는 10 episode의 평균이고, episode는 채점 기준표에 따라 부분 점수를 받습니다(bussing이라면 올바르게 분류한 물체의 비율). 논문은 결과를 값이 적혀 있지 않은 막대 그래프와 선 그래프로만 제시하므로, 아래 숫자는 모두 그림에서 읽은 근삿값입니다.

**1. Out-of-box (pre-training만 하고 과제마다 언어 prompt 하나로 실행).** Shirt folding은 성공/실패로, bussing easy는 물체 7개, bussing hard는 12개, grocery bagging은 7개, toast는 4점 만점으로 채점합니다. Baseline은 같은 mixture로 다시 학습했습니다. OpenVLA(7B, autoregressive)는 160k step, Octo(93M, diffusion)는 320k step입니다. "π0 parity"는 π0를 700k step 대신 160k step에서 멈춘 것입니다.

![Figure 7. 다섯 과제에 대한 out-of-box 결과. 진한 막대: π0. 테두리만 있는 막대: 160k step만 학습한 π0("parity"). 옅은 파랑: π0-small. Baseline(보라: OpenVLA, 옅은 보라: UR5e 데이터만으로 학습한 OpenVLA, 초록: Octo)은 Bussing Easy를 빼면 거의 보이지 않습니다. (논문 그림)](fig3.jpg)

| 과제 (로봇) | π0 | π0 parity | π0-small |
|---|---|---|---|
| Shirt folding (Bi-ARX) | ≈1.0 | ≈0.9 | ≈0.5 |
| Bussing, easy (UR5e) | ≈0.97 | ≈0.81 | ≈0.44 |
| Bussing, hard (UR5e) | ≈0.87 | ≈0.5 | ≈0.33 |
| Grocery bagging (UR5e) | ≈0.79 | ≈0.34 | ≈0.27 |
| Toast out of toaster (Bi-Trossen) | ≈0.75 | ≈0.4 | ≈0 |

OpenVLA, UR5e 전용 OpenVLA, Octo는 모든 과제에서 약 0점입니다. 예외는 Bussing Easy로, UR5e 전용 OpenVLA가 약 0.34, Octo가 약 0.04를 받습니다.

**2. 언어 명령 따르기 (Figure 9).** π0와 π0-small을 언어 명령을 따르도록 fine-tuning한 뒤 bussing(물체 12개, episode당 명령 약 30개), table setting(물체 7개, 명령 약 20개), grocery bagging(물체 7개, 명령 약 14개)으로 평가합니다. "Flat"은 전체 과제("bag the groceries")만 받고, "human"은 사람 전문가에게서, "HL"은 high-level VLM에게서 단계별 명령을 받습니다.

![Figure 9. 언어 평가. 왼쪽: 주어진 명령을 얼마나 자주 따르는지(옅은 색: π0-small, 진한 색: π0). 오른쪽: 과제 진행도. 옅은 막대는 π0-small(flat, human), 진한 막대는 π0(flat, 사선 빗금의 human, 가로줄의 HL)입니다. 범례 상자가 막대 두 개의 윗부분을 가립니다. (논문 그림)](fig9.jpg)

| 과제 | 명령 수행률, π0-small | 명령 수행률, π0 |
|---|---|---|
| Bussing | ≈0.70 | ≈0.94 |
| Grocery bagging | ≈0.31 | ≈0.70 |
| Table setting | ≈0.31 | ≈0.90 |

| 과제 | π0 flat | π0 human | π0 HL |
|---|---|---|---|
| Bussing | ≈0.92 | ≈0.97 | ≈0.95 |
| Grocery bagging | ≈0.75 | ≈0.87 (윗부분 가려짐) | ≈0.72 |
| Table setting | ≈0.38 | ≈0.72 | ≈0.84 |

π0-small은 flat, human 순으로 bussing ≈0.64 / 0.71, grocery bagging ≈0.34 / 0.15, table setting ≈0.17 / 0.11입니다.

**3. Fine-tuning 데이터 1, 5, 10시간으로 배우는 새 과제 (Figure 11).** 과제는 다섯 개입니다. 그릇 쌓기와 수건 개기는 pre-training과 비슷한 "쉬움" 과제이고, 전자레인지에 용기 넣기는 처음 보는 물체(전자레인지)가 들어가며, 키친타월 교체와 Franka로 서랍에 물건 넣기는 "어려움" 과제입니다. Baseline은 OXE로 학습한 OpenVLA와 Octo의 공개 checkpoint를 과제마다 fine-tuning한 것, 그리고 과제 데이터만으로 처음부터 학습한 ACT와 Diffusion Policy입니다.

![Figure 11, 왼쪽 위 패널. 새 과제 다섯 개의 평균 진행도를 fine-tuning 데이터 시간에 따라 그린 것. 파란 실선: pre-training 모델에서 fine-tuning한 π0. 파란 점선: 같은 구조를 과제 데이터만으로 처음부터 학습. 빨강: Diffusion Policy. (논문 그림)](fig4.jpg)

| 과제 | π0 (1 / 5 / 10시간) | 처음부터 학습한 π0 | Diffusion Policy |
|---|---|---|---|
| 그릇 쌓기 | 0.90 / 1.0 / 1.0 | 0.73 / 0.87 / 0.93 | 0.13 / 0.57 / 0.60 |
| 수건 개기 | 0.15 / 1.0 / 0.95 | 0 / 0.8 / 0.6 | 0 / 0.1 / 0.3 |
| 전자레인지에 용기 넣기 | 0.88 / 0.58 / 0.75 | 0.67 / 0.75 / 0.78 | 0.65 / 0.63 / 0.67 |
| 키친타월 교체 | 0.82 / 0.80 / 0.70 | 0.37 / 0.57 / 0.57 | 0.22 / 0.32 / 0.30 |
| 서랍에 물건 넣기 | 0.10 / 0.94 / 0.94 | 0.13 / 0.94 / 0.92 | 0 / 0 / 0.06 |
| 다섯 과제 평균 | 0.57 / 0.86 / 0.87 | 0.38 / 0.79 / 0.76 | 0.20 / 0.32 / 0.38 |

(모두 Figure 11에서 읽은 근삿값입니다. 과제별 값을 평균하면 그래프의 평균과 0.01 안에서 일치하는 것을 확인했습니다.)

![Figure 11, 아래 가운데와 아래 오른쪽 패널. 모든 baseline을 돌린 두 과제. 파란 실선 / 점선: fine-tuning한 π0 / 처음부터 학습한 π0. 빨강: Diffusion Policy. 노랑: ACT. 5시간 위치의 보라색 별과 초록색 마름모: 공개 checkpoint에서 fine-tuning한 OpenVLA와 Octo. (논문 그림)](fig10.jpg)

이 두 과제(Figure 11 아래 패널)에서 ACT는 그릇 쌓기 약 0.30 / 0.47 / 0.90, 용기 넣기 0.53 / 0.62 / 0.73입니다. OpenVLA와 Octo는 5시간에서만 돌렸고, 그릇 쌓기에서 약 0.13과 0.08, 용기 넣기에서 약 0.07과 0입니다.

**4. 여러 단계로 이루어진 복잡한 과제 (Figure 13).** 5–20분이 걸리는 과제 7개입니다. 저자들은 "다른 방법으로는 풀 수 없었다"고 하므로 π0의 ablation끼리만 비교합니다. 빨래는 옷 한 벌당 4점, table bussing은 12점, 상자 조립 5점, 달걀 담기 7점(달걀 6개와 뚜껑), 포장 용기 담기 5점, 건조기 비우기 5점 만점입니다.

![Figure 13. 복잡한 과제에서 10회 시도의 평균 과제 진행도. 색이 채워진 막대: pre-training 후 fine-tuning. 빗금 막대: 같은 모델을 과제 데이터만으로 학습("scratch"). 테두리만 있는 막대: fine-tuning하지 않은 pre-training 모델("out-of-box"). 윗줄: pre-training에 포함된 것으로 표시된 과제. 아랫줄: 포함되지 않은 과제이고, out-of-box 점수가 약 0입니다. (논문 그림)](fig2.jpg)

| 과제 | Fine-tuned | Scratch | Out-of-box |
|---|---|---|---|
| Laundry folding (Bi-ARX) | ≈0.82 | ≈0.22 | ≈0.30 |
| Table bussing (UR5e) | ≈0.88 | ≈0.71 | ≈0.48 |
| Mobile laundry (Fibocom) | ≈0.93 | ≈0.33 | ≈0.55 |
| Dryer unloading (Fibocom) | ≈0.72 | ≈0.38 | ≈0.16 |
| Box building (Bi-Trossen) | ≈0.64 | ≈0.32 | ≈0 |
| To-go box (Bi-AgileX) | ≈0.70 | ≈0.46 | ≈0 |
| Packing eggs (Bi-Trossen) | ≈0.84 | ≈0.88 | ≈0 |

숫자를 읽는 법은 다음과 같습니다.

- **모델 크기만으로는 설명되지 않습니다.** Out-of-box에서 π0-small(470M, VLM 없음)이 7B짜리 OpenVLA를 이깁니다. 논문의 설명은 OpenVLA의 autoregressive 이산화 구조가 action chunk를 지원하지 않는데 이 데이터에는 chunk가 필요하다는 것입니다. Octo는 chunk를 지원하지만 표현력이 제한적입니다.
- **Parity 실험은 의미가 있습니다.** Baseline들은 전체 π0보다 적은 step만 학습했습니다. 160k step에서 멈춘 π0도 baseline을 이기지만, 어려운 과제에서는 전체 모델보다 확실히 낮습니다(grocery bagging 0.34 대 0.79).
- **VLM의 효과는 언어 명령 수행에서 드러납니다.** π0는 π0-small보다 명령을 훨씬 자주 따르고(table setting 0.90 대 0.31), 이것이 과제 진행도로 이어집니다. π0-small은 단계별 명령을 받으면 bussing에서 조금 오르고(0.64 → 0.71) 나머지 두 과제에서는 오히려 떨어집니다(0.34 → 0.15, 0.17 → 0.11).
- **"HL이 사람보다 덜 돕는다"는 평균적으로만 맞습니다.** 캡션은 high-level policy가 사람보다 "덜" 도움이 된다고 씁니다. 저희가 막대를 읽은 바로는 grocery bagging에서는 맞지만, table setting에서는 HL 막대(≈0.84)가 human 막대(≈0.72)보다 높습니다.
- **Pre-training은 데이터가 적을 때 가장 큰 도움이 됩니다.** 1시간에서는 처음부터 학습한 모델과의 평균 차이가 약 0.19입니다. 5시간과 10시간에서는 0.07과 0.11입니다. 논문은 pre-training한 모델이 "때로는 2배까지" 낫다고 씁니다(1시간 키친타월 교체: 0.82 대 0.37).
- **기존 방법 중 가장 강한 baseline은 처음부터 학습한 모델들이었습니다.** ACT와 Diffusion Policy가 공개 checkpoint를 fine-tuning한 OpenVLA와 Octo보다 잘했습니다. 논문은 이를 기존 모델이 이런 영역에서 pre-training의 덕을 보기 어렵다는 뜻으로 읽습니다.
- **Pre-training이 모든 과제에 도움이 되지는 않고, 데이터가 늘수록 늘 좋아지지도 않습니다.** 서랍에 물건 넣기에서는 π0의 두 곡선이 겹칩니다. 용기 넣기에서 π0는 1시간 0.88에서 5시간 0.58로 떨어져 baseline과 비슷해집니다(본문도 이를 언급합니다). Packing eggs에서는 scratch 막대가 fine-tuned 막대보다 조금 높습니다. 그런데 본문은 전체 방법이 "모든 과제에서" 가장 좋다고 씁니다.
- **맞지 않는 부분이 하나 있습니다.** 본문은 table bussing을 pre-training에 없는 과제로 소개합니다. Figure 13은 이 과제를 "pre-training에 포함된 과제" 쪽에 두고, out-of-box 막대도 0이 아닙니다(≈0.48). Bussing이 out-of-box 과제 중 하나라는 점을 생각하면 그림 쪽이 맞아 보입니다.

## 한계

- **연구실 규모에서는 재현할 수 없습니다.** 10,000시간 데이터셋은 공개되지 않았고, pre-training은 3.3B 모델을 700k step 학습한 것입니다. Batch 크기, optimizer, 연산량도 나와 있지 않습니다.
- **평가 규모가 작고 채점 기준을 직접 만들었습니다.** 과제당 10회이고, 부분 점수 기준은 저자들이 설계했으며, 숫자나 신뢰 구간이 따로 적혀 있지 않습니다. 시도 한 번이 점수를 0.1씩 움직입니다.
- **가장 어려운 과제에는 외부 baseline이 없습니다.** 저자들은 다른 방법으로는 풀 수 없었다고 하고, 자신들의 ablation과만 비교합니다.
- **변수가 섞인 ablation.** π0-small은 크기, VLM 초기화 여부, 구조가 모두 π0와 다릅니다. 저자들도 공정한 비교가 어렵다고 인정합니다. 그래서 VLM이 정확히 얼마나 기여하는지는 분명하지 않습니다.
- **Flow matching에 대한 ablation이 없습니다.** Euler step 수, τ 분포, 같은 모델 안에서 flow matching과 diffusion의 비교, chunk 길이 H에 대한 실험이 없습니다. 설계 선택은 논리로 설명할 뿐 측정하지 않았습니다.
- **저자들이 직접 남긴 질문.** 어떤 데이터가 도움이 되는지, 가중치를 어떻게 줘야 하는지, 과제 하나에 데이터가 얼마나 필요한지, 왜 모든 과제가 안정적으로 되지는 않는지, 로봇 사이에 실제로 positive transfer가 얼마나 있는지가 열려 있습니다.
- **적용 범위.** 팔과 바퀴 달린 이동형 manipulator만 다룹니다. 저자들은 자율주행, navigation, 보행 로봇을 명시적으로 향후 과제로 남깁니다.
- **반응 속도.** Chunk는 0.5–0.8 s 동안 open-loop로 실행됩니다. 그 사이에 사람이 작업 공간에 들어오는 상황을 처리하는 장치는 이 방법 안에 없습니다.

## 궁금할 만한 질문

**Q. 그냥 제곱 오차로 action을 직접 출력하게 학습하면 안 되나요?**
시연이 multimodal이기 때문입니다. 제곱 오차로 학습하면 그 관측에 대한 모든 시연 action의 평균이 최선의 예측이 되고, "왼쪽 잡기"와 "오른쪽 잡기"의 평균은 "아무것도 잡지 않기"일 수 있습니다. Flow matching도 제곱 오차를 쓰지만, 노이즈 섞인 sample의 velocity에 대해 씁니다. 그리고 sample이 어느 mode로 갈지는 노이즈가 정합니다(예시 2부). 논문은 flow matching 덕분에 "높은 정밀도와 multimodal 표현 능력"을 얻는다고 씁니다.

**Q. Diffusion Policy의 diffusion과 flow matching은 무엇이 다른가요?**
둘 다 노이즈에서 출발해 network를 여러 번 호출하며 다듬습니다. 흔히 쓰는 diffusion은 정해진 schedule을 따라 휜 경로 위에서 노이즈를 예측합니다. 이 논문의 flow matching은 노이즈와 데이터를 잇는 직선 위의 velocity를 예측하고, 추론은 단순한 Euler 적분입니다. 논문은 flow matching을 "diffusion의 한 변형"이라고 부르고, 직선 경로가 잘 통한 이미지·영상 연구를 인용합니다. π0 안에서 둘을 직접 비교하지는 않았으므로, 속도나 품질의 이점은 주장일 뿐 실험으로 보이지는 않았습니다.

**Q. OpenVLA처럼 action token을 출력하면 왜 안 되나요?**
OpenVLA는 action을 이산 token으로 바꿔 하나씩 차례로 만들고, 호출 한 번에 timestep 하나를 내므로 action chunk가 없습니다. 같은 mixture로 다시 학습한 OpenVLA는 out-of-box 다섯 과제 모두에서 약 0점이었고, 논문은 바로 이 점을 원인으로 듭니다. 저희 계산으로는, 50 × 18 chunk를 token으로 쓰면 순차 decoding이 900번 필요합니다. π0는 작은 expert를 10번 돌려 action 50개를 한꺼번에 만듭니다.

**Q. 적분 step이 왜 10번뿐인가요? 한 번이면 안 되나요?**
Flow 경로가 직선이므로, 가능한 action이 하나뿐이라면 Euler step 한 번으로도 정확합니다. 가능한 action이 여럿이면 경로가 휘기 때문에 step 한 번은 평균 근처에 떨어지고, 이것이 바로 피하고 싶은 결과입니다. 여기서 10 step은 27 ms가 걸립니다. τ의 cutoff s = 0.999는 step을 최대 1,000번까지 허용하지만, 논문은 step 수에 대한 실험을 보고하지 않습니다.

**Q. VLM pre-training이 정말 중요한가요, 아니면 모델이 커서인가요?**
논문은 둘을 완전히 나누지 못합니다. π0-small은 더 작고 구조도 다르며, 저자들은 VLM 초기화가 있어야 큰 모델을 overfitting 없이 학습할 수 있다고 말합니다. 가장 분명한 증거는 언어 명령 수행입니다. π0는 π0-small보다 명령을 훨씬 자주 따르고(table setting 0.90 대 0.31), π0-small은 전체적으로 단계별 명령의 덕을 보지 못합니다.

**Q. Chunk를 0.5초 동안 open-loop로 실행하는데 위험하지 않나요?**
빨래 개기나 식탁 치우기에서는 겹치는 chunk를 평균하는 것보다 나았다고 저자들은 말합니다(temporal ensembling은 성능을 떨어뜨렸습니다). 다만 로봇은 다음 호출 때에야 변화에 반응하고, 그 지연은 50 Hz에서 최대 0.5초, 20 Hz에서 0.8초입니다. 논문에는 안전 계층도, 갑작스러운 방해에 대한 실험도 없습니다. 저희 해석으로는 사람 가까이에서 움직이는 차량이나 휴머노이드라면 더 빠른 저수준 안전 controller가 아래에 있어야 합니다.

**Q. 직접 fine-tuning하려면 무엇이 필요한가요?**
공개된 base 모델(openpi), 카메라 2–3대로 모은 과제 teleoperation 시연 몇 시간, 그리고 GPU입니다. 논문의 추론은 RTX 4090 한 장에서 73 ms입니다. Fine-tuning 결과를 보면 pre-training 데이터와 비슷한 과제는 1–10시간이면 충분하지만, Franka 서랍 과제처럼 새로운 동작은 5시간이 되어서야 제대로 되기 시작했습니다. 논문은 fine-tuning 연산량을 밝히지 않습니다.

## 실전 관점

**주차 스택에서의 위치.** 휴머노이드에서는 상체 manipulation policy로 쓸 수 있습니다. 직접 모은 teleoperation 데이터 1–10시간으로 fine-tuning하는 것은 충분히 해 볼 만합니다. 논문은 쉬운 과제를 1–5시간으로 학습한 결과를 보여 주고, 추론은 4090급 GPU 한 장에서 73 ms에 끝납니다. 자동차에는 바로 쓸 수 없습니다. 논문이 주행을 범위에서 제외했기 때문입니다. 가져올 수 있는 것은 action head와 학습 방식입니다. 가벼운 step 10번 정도로 trajectory chunk를 출력하는 작은 flow-matching head는 learned-sampling 주차 planner(IROS 2023의 committed trajectory planner나 LA3T\* 등)에서 sampler를 대신하기에 자연스럽습니다. Multimodality 논리는 주차 상황 그대로입니다. 기둥을 왼쪽으로 돌든 오른쪽으로 돌든 둘 다 괜찮지만, 기둥을 뚫고 가는 평균은 안 됩니다. 학습 방식도 가져올 수 있습니다. 여러 시뮬레이션 주차장에서 planner로 만든 데이터로 pre-training하고, 실제 주차장의 로그로 post-training하는 것입니다.

**실제 차에서 문제가 될 부분.**

- **연산량.** 3B VLM과 action expert를 4090에서 돌리는 것과, 인식과 SLAM까지 함께 돌려야 하는 차량 탑재 주차 컴퓨터 사이에는 큰 차이가 있습니다. VLM 없이 trajectory head만 쓰면 작아지지만, 그러면 "인터넷 지식"은 사라집니다.
- **Open-loop chunk.** 셔츠를 갤 때는 0.5초 동안 주변을 보지 않아도 괜찮습니다. 보행자가 있는 좁은 통로에서는 그렇지 않으므로, 더 빠른 주기로 도는 안전 계층을 아래에 두어야 합니다.
- **보장이 없습니다.** 이 계열의 모든 policy가 그렇듯 출력이 충돌하지 않는다거나 기구학적으로 실행 가능하다는 보장이 없습니다. Nonholonomic 차량이라면 sampling 기반 planner가 RRT\* edge를 검사하듯 sample을 검사하거나 실행 가능한 쪽으로 투영해야 합니다.
- **휴머노이드에서는 새로운 embodiment라는 점.** π0의 action 벡터는 18차원까지이고, 학습에 쓰인 로봇 중에 균형을 잡아야 하는 로봇은 없습니다. VLA는 상체나 end-effector의 목표를 내는 데 쓰고, 그 아래에는 model-based whole-body controller를 그대로 두는 구성이 맞습니다. 고전적인 휴머노이드 제어 역량이 여전히 일하는 부분이 바로 여기입니다.

**일주일 안에 해 볼 실험.** 작은 실험 두 가지입니다. (1) 공개된 π0 base 모델을 휴머노이드 상체의 pick-and-place 과제 하나에 대한 teleoperation 데이터 약 1시간으로 fine-tuning하고, 같은 데이터로 Diffusion Policy를 처음부터 학습합니다. 논문이 던진 fine-tuning 질문을 π0가 본 적 없는 embodiment에서 다시 묻는 실험입니다. (2) 차량 쪽에서는 아주 작은 flow-matching head(4단계의 loss, Euler step 10번)를 학습해 occupancy grid를 조건으로 50점짜리 주차 trajectory를 출력하게 합니다. 데이터는 TargetTree-RRT\* path로 만듭니다. Planner의 path가 왼쪽과 오른쪽으로 갈리는 장면에서 이 head의 sample과 제곱 오차 regressor의 출력을 비교합니다.

**논문 아이디어.** VLA의 action이 whole-body controller의 입력이 되는 구조를 만들고, 새로운 휴머노이드에 필요한 fine-tuning 데이터가 얼마나 적은지로 평가합니다. 자동차 쪽으로는 여러 시뮬레이션 주차장에서 planner가 만든 기동으로 pre-training하고 실제 로그로 post-training한 flow-matching trajectory head를 sampling-based planner 안의 learned sampler로 쓰는 연구가 가능합니다. 이때 실행 가능성과 충돌 보장은 planner가 맡습니다. 이 논문이 남긴 질문, 즉 적분 step이 몇 번 필요하고 언제 더 필요한지도 이 설정에서는 싸게 연구할 수 있습니다.

**2026년의 독자가 가져갈 것.** VLA의 기본 틀입니다. Pre-training된 VLM, 연속적인 action head(flow matching이나 diffusion), action chunk, 그리고 pre-training과 post-training의 구분입니다. Flow-matching head 자체는 작고 범용적인 도구입니다. Loss 한 줄과 Euler loop 하나면 됩니다. 데이터에 관한 증거도 그만큼 중요합니다. 잘 고른 데이터만으로는 쉽게 무너졌고, 폭넓은 데이터만으로는 서툴렀으며, 과제 자체의 데이터가 충분한 곳에서는 pre-training의 도움이 가장 작았습니다. 가중치가 공개되어 있으므로, 연구실이 현실적으로 할 수 있는 일은 base 모델을 fine-tuning하고 그것이 어디서부터 통하지 않는지 밝히는 것입니다.

## 용어 정리

- **VLA (vision-language-action model)**: 로봇 action을 출력하도록 확장한 vision-language model.
- **Flow matching**: 노이즈 섞인 sample을 데이터 쪽으로 옮기는 velocity(여기서는 직선 위의 A − ε)를 network가 예측하도록 학습하고, 실행할 때 노이즈에서 출발해 그 velocity를 적분하는 방법.
- **Flow 시간 τ**: sample이 노이즈(τ = 0)에서 데이터(τ = 1)까지 가는 경로에서 얼마나 와 있는지를 나타내는 값.
- **Euler 적분**: x ← x + δ·v를 반복하는 것. π0는 δ = 0.1로 10번 반복합니다.
- **Action expert**: π0에서 로봇 state와 action token을 처리하는 별도의 더 작은 transformer 가중치.
- **Action chunk**: 한 번의 호출로 예측하는 미래 action의 열(여기서는 50개).
- **Cross-embodiment 학습**: 서로 다른 여러 로봇의 데이터로 모델 하나를 학습하는 것. 여기서는 state와 action을 숫자 18개로 0-padding합니다.
- **Temporal ensembling**: 연속한 action chunk의 겹치는 부분을 평균하는 방법. 저자들은 이 방법이 성능을 떨어뜨렸다고 보고합니다.
