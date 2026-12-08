> **TL;DR** ParkDiffusion++는 먼저 ego 차량이 4초 뒤에 있을 만한 위치 여섯 곳을 확률과 함께 제안합니다. 그다음 그중 하나를 고르면, 주변의 모든 차와 보행자가 그 선택에 어떻게 반응할지를 agent별로 따로가 아니라 서로 모순 없는 하나의 장면으로 예측합니다. "만약에"를 학습할 수 있게 해 주는 장치는 두 가지이고 둘 다 학습할 때만 씁니다. 예측 장면을 다듬으면서 충돌에서 멀어지게 밀어 주는 고정된 diffusion denoiser, 그리고 아무도 기록하지 않은 ego의 선택에 대해 목표를 만들어 주는 천천히 갱신되는 teacher입니다. Dragon Lake Parking 데이터셋에서 MotionLM, DTPP 같은 ego-conditioned 예측 모델보다 지표 10개 중 9개에서 앞서고, 6개 중 최선 장면에 충돌이 들어 있는 비율을 절반으로 줄입니다(0.03 대 0.06).

| 한눈에 보기 | |
|---|---|
| **과제** | 주차장에서의 "what-if" 예측. Ego가 갈 만한 곳을 제안하고, 선택지마다 다른 agent가 어떻게 반응할지 예측합니다 |
| **입력 → 출력** | 모든 agent의 4초 궤적 + vector map(주차 칸, 경계, 장애물) → 확률이 붙은 ego endpoint token 6개, 그리고 고른 token마다 모든 agent의 4초 미래를 담은 순위 매긴 joint 장면 6개 |
| **핵심 아이디어** | 이산적인 ego intention token + token을 조건으로 받는 joint 예측 모델. 기록되지 않은 ego의 선택은 EMA teacher의 출력을 고정된 safety-guided diffusion denoiser로 다듬은 목표에서 distillation으로 배웁니다 |
| **실험 환경** | Dragon Lake Parking (DLP)과 inD 교차로. 둘 다 드론으로 촬영했고 validation split으로 평가합니다 |
| **대표 결과** | DLP에서 minFDE 0.56 m(SceneTransformer는 0.79 m), overlap rate 0.03(DTPP는 0.06) |
| **코드** | 공개하지 않았고 논문에 코드 링크도 없습니다 |

## 왜 이 논문인가

붐비는 주차장에서 planner는 끊임없이 "만약에?"를 묻습니다. 지금 이 칸으로 들어가면 뒤차는 기다릴까, 비집고 지나갈까? 내가 후진하면 보행자는 멈출까? 그런데 대부분의 trajectory prediction (궤적 예측) 모델은 다른 질문에 답합니다. "모두가 어떻게 움직일까?"라는 질문이고, ego는 여러 agent 중 하나로만 다룹니다. 주차장에서는 이 질문이 맞지 않습니다. 다른 agent의 행동이 **내가** 어떻게 하느냐에 크게 좌우되기 때문입니다. 차선의 의미가 약하고 차와 사람이 섞여 다니며, 논문이 꼽는 대표적인 상호작용도 앞차 따라가기, 마주 오는 차에 양보하기, 보행자 피하기입니다.

이 논문은 what-if 질문에 직접 답하는 예측 모델을 만듭니다. Planner에게 ego가 고를 수 있는 짧은 메뉴(확률이 붙은 끝점 6개)를 주고, 메뉴 항목마다 다른 agent들이 그 선택에 반응하는 장면 전체를 예측해 줍니다. 또 예측된 agent끼리, 또는 agent와 주차된 차나 벽이 부딪히는 것을 별도의 오류로 따집니다. Planner는 아닙니다. 하지만 sampling 기반 주차 planner가 후보 기동마다 한 번씩 물어보고 싶어 할 만한 모델입니다.

같은 그룹(University of Freiburg와 CARIAD)이 낸 두 편 중 두 번째 논문입니다. 첫 번째인 ParkDiffusion(IROS 2025, 이 archive에 따로 항목이 있습니다)은 agent마다 미래 6개를 따로 예측했습니다. ParkDiffusion++는 그 장면 encoder와 같은 계열의 diffusion denoiser를 다시 쓰면서, 질문을 "각 agent가 무엇을 할까?"에서 "ego가 저기로 가면 모두가 함께 어떻게 움직일까?"로 바꿉니다. 이 글을 읽고 나면 전체 구조를 설명할 수 있어야 합니다. Intention 메뉴를 어떻게 학습하는지, token 하나가 모든 agent의 예측을 어떻게 바꾸는지, denoiser가 어떻게 학습 때만 안전 검사기 역할을 하는지, 그리고 관측된 적 없는 반응을 어떻게 학습하는지입니다.

## 먼저 알아둘 것

다섯 가지를 알면 나머지가 쉬워집니다.

- **Marginal prediction (개별 예측)과 joint prediction (결합 예측).** Marginal 예측 모델은 agent를 하나씩 따로 예측하고, 보통 agent마다 미래를 여러 개 냅니다. Agent A의 가장 그럴듯한 미래와 agent B의 것을 나란히 놓으면 두 차가 서로를 뚫고 지나가는 일이 생깁니다. 둘을 맞춰 주는 장치가 없기 때문입니다. Joint 예측 모델은 모든 agent의 미래를 한꺼번에 담은 장면 전체를 출력하므로 미래들이 서로 맞아떨어집니다. 어려운 점은 경우의 수입니다. Agent 10명에게 미래가 6개씩 있으면 가능한 장면은 6¹⁰ ≈ 6천만 개입니다.
- **Ego-conditioned prediction.** Ego가 무엇을 할지(목표 지점이나 path)를 예측 모델에 알려 주고, 다른 agent가 어떻게 반응하는지 예측하게 하는 방식입니다. Ego의 선택을 바꿔 가며 여러 번 물으면 "what-if"에 대한 답을 얻습니다. 이런 기존 모델(WIMP, SceneTransformer, MotionLM, DTPP)은 ego의 선택을 planner 같은 외부에서 받아야 합니다.
- **Counterfactual (반사실).** 실제로는 일어나지 않은 일입니다. 데이터셋에는 장면마다 ego의 행동이 하나만 기록됩니다. Ego가 다르게 행동했을 때의 반응은 관측된 적이 없으므로 정답(ground truth)이 없습니다. 기록만으로 학습한 모델은 실제로 일어난 선택에 대한 반응만 배우고, 나머지 선택에 대해서는 아무 제약도 받지 않습니다.
- **정리 도구로 쓰는 diffusion denoiser.** Diffusion model은 실제 데이터에 더해진 노이즈를 예측하도록 학습합니다. 예측한 노이즈를 빼면 샘플이 실제 데이터에 가까워집니다. 결국 network는 trajectory가 더 그럴듯해지는 방향(데이터 log-likelihood의 gradient, "score"라고 부릅니다)을 배운 셈입니다. 이 논문에서는 무언가를 처음부터 생성하지 않습니다. 노이즈 빼기를 몇 번 해서 이미 있는 장면을 "정리"하고, 그 사이사이에 손으로 설계한 비용(충돌, 여유 거리)에 대한 gradient step을 넣어 결과의 방향을 잡습니다. 이 두 번째 부분을 guidance라고 합니다.
- **Teacher, student, EMA, stop-gradient.** Knowledge distillation (지식 증류)에서는 student network가 라벨 대신 teacher의 출력을 보고 배웁니다. EMA (exponential moving average, 지수 이동 평균) teacher는 student 자신의 가중치를 천천히 평균한 복사본이라서 부드럽게 변하고, 어느 한 시점의 student보다 안정적입니다. "Stop-gradient"(sg로 표기)는 목표값을 고정된 숫자로 다룬다는 뜻입니다. Loss는 student를 그 목표 쪽으로 당기지만, 목표를 만든 쪽으로는 gradient가 흘러가지 않습니다.

## 문제

논문은 서로 연결된 두 과제를 제시합니다.

1. **Ego intention 예측.** 장면을 보고 ego가 다음에 갈 만한 곳 몇 군데를 확률과 함께 제안합니다.
2. **Ego-conditioned joint prediction.** 그 intention 각각에 대해 **모든** agent의 미래를 **함께** 예측하고, 그 장면이 정확하고 모순 없고 안전해야 합니다.

![Figure 1. 주차장 장면 두 개. Ego(노란 상자)에게는 가능한 intention이 여러 개 있습니다(위는 Int1–Int5, 아래는 Int1–Int4, 노란 화살표). Intention마다 다른 agent(빨간 상자)의 반응이 달라질 수 있습니다. 위에서는 비켜 주거나 멈추고, 아래에서는 양보하거나 가속합니다. 모델은 intention별로 이 반응을 예측해야 합니다. (논문 그림)](fig1.jpg)

Figure 1을 보면 예측 하나로는 부족한 이유가 드러납니다. 위 장면에서 빨간 상자 안의 작은 agent 둘은 Int2와 Int3로 가는 길 근처에 있으므로, 이들이 비켜 줄지 멈출지는 ego가 어느 쪽으로 가느냐에 달려 있습니다. 아래 장면의 오른쪽 차는 Int3와 Int4로 가는 길 사이에 있어서, 양보할지 가속할지 역시 ego에 달려 있습니다(그림에 대한 우리의 해석입니다). Ego의 선택을 무시하는 예측 모델은 이 경우들을 평균 낼 수밖에 없고, 그러면 모든 경우를 조금씩 틀립니다.

| 기존 접근 | 작동 방식 | 문제가 생기는 지점 |
|---|---|---|
| 주차용 marginal 예측 모델 (ParkPredict+, ParkDiffusion) | Agent를 하나씩 따로 예측합니다 | 예측된 agent끼리 겹칠 수 있습니다. Ego에 대한 반응이 없고 안전 제약도 없습니다 |
| Joint 예측 모델 (M2I, JFP, BiFF, OptTrajDiff) | 장면 전체가 모순 없는 미래를 냅니다 | Ego의 의도가 모델 안에 숨어 있어서 "내가 X를 하면?"이라고 물을 수 없습니다 |
| Ego-conditioned 예측 모델 (PiP, WIMP, SceneTransformer, ScePT, MotionLM, DTPP) | 주어진 ego의 목표나 path에 대한 반응을 예측합니다 | Ego 입력을 planner의 가지 같은 외부에서 받아야 합니다. 선택지를 스스로 제안하지는 않습니다 |

이 모든 것의 밑바닥에는 한 가지 어려운 사실이 있습니다. **가지 않은 길에는 라벨이 없습니다.** Ego가 오른쪽이 아니라 왼쪽으로 돌았다면 다른 agent가 어떻게 했을지는 아무도 모릅니다. 논문이 꼽는 두 번째 어려움은 여기서 이어집니다. Intention을 고르고 그것을 조건으로 decoding하는 단계를 넣더라도, 결과 장면은 기록된 미래에 대해 정확해야 하고, agent끼리 모순이 없어야 하며, 충돌도 없어야 합니다.

## 핵심 아이디어

문제를 **몇 개의 이산적인 ego intention**과 **그중 하나를 조건으로 받는 joint 예측 모델**로 나눕니다. 그리고 비어 있는 counterfactual 라벨은 **teacher**의 추측으로 채우되, 고정된 diffusion denoiser가 그 추측을 다듬으면서 충돌에서 멀어지게 밀어 줍니다. Denoiser와 teacher는 학습할 때만 씁니다. 실행 시점에는 encoder, tokenizer, decoder 하나만 남습니다.

**비유.** 체스 기사는 후보 수를 몇 개 꼽고(intention token) 수마다 상대의 응수를 떠올려 봅니다(조건부 예측). 기록된 어떤 대국에도 나온 적이 없는 수에 대해서는 조금 더 노련하고 침착한 자기 자신에게서 배웁니다. 그 내용은 실제 대국이 어떤 모습인지 알고 규칙에 어긋나는 배치를 걸러 내는 심판(safety-guided denoiser)이 검사해 줍니다. 실전에서는 심판이 없지만, 기사는 이미 규칙을 몸에 익힌 상태입니다.

| | 기존 주차 예측 모델 | ParkDiffusion++ |
|---|---|---|
| 출력 | Agent마다 따로 낸 미래 여러 개 | Ego intention마다 순위가 매겨진 장면 전체 6개 |
| Ego의 역할 | 여러 agent 중 하나 | 조건. "ego가 저기로 간다면" |
| Ego의 선택지 | 만들지 않음 | 확률이 붙은 endpoint token 6개 |
| 기록에 없는 ego의 선택 | 무시 | Teacher가 만든 pseudo-target으로 학습 |
| 예측 안의 충돌 | 불이익도 없고 측정도 안 함 | 학습에서 불이익을 주고, 장애물 접촉까지 포함한 overlap rate로 측정 |

## 작동 방식

전체 파이프라인을 한눈에 보면 다음과 같습니다. 1–4단계와 7단계는 실행 시점에 돌고, 5–6단계는 학습할 때만 있습니다.

```flow
1. 장면 encoding | Agent마다 과거 10 step(4초)과, soft 경계와 hard 장애물로 나눈 지도를 읽어 context 벡터 하나로 합칩니다.
2. Ego intention 제안 | 학습된 mode 6개가 각각 4초 뒤의 끝점과 점수를 내고, softmax로 확률을 만듭니다.
3. Token 하나로 조건화 | FiLM이 token을 모든 agent에 주입하고, exposure gate가 ego의 예정 직선 근처에 있는 agent에 가중치를 줍니다.
4. Joint 장면 조립 | Agent마다 marginal 미래 6개, beam search로 joint 장면 6개, 학습된 selector가 순위를 매깁니다.
5. Safety-guided denoiser로 다듬기 | 학습 전용. Project-then-guide 5 step으로 장면을 현실적이고 충돌 없는 움직임 쪽으로 당깁니다.
6. 실제 token과 counterfactual token으로 학습 | 기록된 intention에는 supervised loss, 0.5의 확률로 다른 token에 대해 EMA teacher로부터 distillation.
7. 실행 | Encoder, tokenizer, student decoder만 씁니다. What-if token마다 순위 매긴 장면 한 묶음이 나옵니다.
```

![Figure 2. 방법 전체. 왼쪽 위: 입력(agent 기록, 지도와 장애물). 가운데 위: Stage 1인 ego intention tokenizer가 endpoint token 묶음을 출력합니다(빨강은 기록된 미래에 해당하는 token, 초록은 나머지). 오른쪽 위: Stage 2인 조건부 joint 예측 모델이며, supervised branch와 counterfactual knowledge distillation (CKD)의 teacher branch, student branch가 있습니다. 아래 줄: 추론에는 encoder, tokenizer, student decoder만 씁니다. (논문 그림)](fig2.jpg)

Figure 2는 넓고 빽빽해서, 아래 2, 6, 7단계에서 부분별로 크게 잘라 보여 드립니다.

**문제를 기호로 쓰면.** 장면은 ego 기준 좌표계로 표현합니다. Agent는 N명이고 i = 0이 ego입니다. 각 agent의 과거는 t = 1…T_p에 대한 x_i,t이고, x_i,t ∈ ℝ^D에는 위치, heading, 속도, 가속도가 들어 있습니다. 장면 context C_scene에는 agent마다 종류 c_i(차량 또는 보행자)와 크기 s_i, 그리고 주차 칸과 고정 장애물을 담은 vector map이 더해집니다. 모델은 두 가지를 배웁니다. 하나는 K_intent개의 이산 ego intention Z = {z_1, …, z_K}에 대한 확률 분포이고, 다른 하나는 다음 식입니다.

```
p_θ( Y | X, C_scene, z_k )                                  (식 1)
```

말로 풀면, 과거 X와 context, 그리고 고른 ego intention z_k 하나가 주어졌을 때 joint 미래 Y(모든 agent i = 0…N−1의 모든 미래 step t = 1…T_f)의 확률입니다. θ는 network 가중치입니다. Y에 ego 자신도 들어 있다는 점에 주의해야 합니다. 그래서 모델은 intention마다 그곳으로 가는 ego 자신의 4초 path도 함께 예측합니다. 논문 전체에서 쓰는 설정은 T_p = T_f = 10 step, 간격 0.4초입니다. 즉 4초 과거로 4초 앞을 보고, K_intent = 6입니다.

### 1단계: 장면 encoding

Encoder는 ParkDiffusion에서 물려받았고 조금 바뀌었습니다.

- **Agent 기록.** Agent마다 10 step 기록에 시간 방향 1-D convolution을 적용하고("속도를 줄이는 중" 같은 국소 패턴을 잡습니다), 이어서 GRU(순서열을 요약하는 recurrent network)를 통과시킵니다. 그다음 Transformer encoder가 **agent들 사이에서** 돌기 때문에, 각 agent의 feature f_i ∈ ℝ^d는 이미 이웃 agent에 대한 정보를 담습니다.
- **Agent 종류.** 학습된 affine 변환(종류에 따라 정해지는 scale과 shift)이 f_i를 종류를 반영한 feature f̃_i로 바꿉니다. ParkDiffusion의 agent type embedding과 같은 장치입니다. Network는 하나지만 보행자와 차를 다르게 처리합니다.
- **두 갈래로 읽는 지도.** Vector map을 **soft 제약** M_soft(주행 가능 경계와 주차 칸 선. 차가 실제로 넘어 다닙니다)와 **hard 제약** M_hard(물리적인 장애물 선분. 아무도 넘을 수 없습니다)로 나눕니다. Ego feature f̃_0가 각 갈래에 cross-attention으로 질의합니다. 지도 요소마다 ego와의 관련도를 점수로 매기고 가중 평균을 내는 것입니다. 전역 지도 요약 m은 embedding된 지도 feature들의 원소별 최댓값입니다.
- **융합.** Ego feature, 사회적 요약 f_social(다른 agent feature들의 원소별 최댓값), m을 합쳐 장면 context 벡터 c 하나를 만듭니다.

두 요약 모두 max-pooling을 쓰는 이유는 agent와 polyline의 순서나 개수에 상관없이 같은 크기의 벡터가 나오기 때문입니다. Agent가 4명인 주차장이든 25명인 주차장이든 마찬가지입니다. 논문에는 layer 크기(d를 포함한 어떤 차원도)가 나와 있지 않습니다.

### 2단계: Ego intention 제안 (Stage 1)

![Figure 2의 Stage 1 부분 확대. 왼쪽: 입력인 agent 기록(ego는 자홍색)과 주차 칸, 장애물이 있는 지도. 가운데: agent encoder와 scene encoder가 intention tokenizer에 정보를 넘깁니다. Tokenizer 그림에서 자홍색 ego 앞의 별 여섯 개가 endpoint token입니다. 빨간 별은 기록된 미래(빨간 점선)에 해당하는 token이고 초록 별은 나머지입니다. 오른쪽: Stage 2로 넘기는 token 묶음. (논문 그림)](fig6.jpg)

Tokenizer는 context c를 ego 끝점의 짧은 메뉴로 바꿉니다. 메뉴 칸마다 하나씩, 학습되는 **mode embedding** e_k ∈ ℝ^(d_e)를 K_intent = 6개 두고, 각각에 대해 다음을 계산합니다.

```
h_k = f_mode( [c ; e_k] )
ĝ_k = linear head(h_k)            2차원 점: 4초 뒤 ego의 위치
s_k = linear head(h_k)            점수(logit)
p_k = exp(s_k) / Σ_j exp(s_j)     token 6개에 대한 softmax
```

[c ; e_k]는 이어 붙이기이고 f_mode는 작은 network입니다. 말로 풀면, 같은 장면을 학습된 "렌즈" e_k 여섯 개로 여섯 번 읽고, 렌즈마다 끝점 하나를 제안하면서 그 가능성을 말해 주는 구조입니다. e_k를 데이터에서 배우기 때문에, 논문 표현으로는 "자주 나오는 기동의 간결한 기저"를 스스로 찾아냅니다. 통로를 따라 계속 가기, 왼쪽이나 오른쪽 칸 쪽으로 붙기, 속도를 줄여 멈추기 같은 것들입니다. 위 그림의 tokenizer 부분을 보면 별 여섯 개가 기록된 끝점 주변으로 퍼져 있습니다.

숫자 예시입니다(지어낸 숫자이고 논문 값이 아닙니다). 점수가 s = (2.0, 1.0, 0.5, 0, −0.5, −1.0)이면 확률은 약 0.54, 0.20, 0.12, 0.07, 0.04, 0.03입니다. Planner는 상위 두세 개만 남기고 나머지를 버릴 수도 있고, 여섯 개를 모두 돌아볼 수도 있습니다.

**Stage 1 학습**은 세 부분으로 된 winner-takes-all loss를 쓰고, 가중치는 λ_xy, λ_cls, λ_div입니다.

- **끝점 회귀.** 실제 4초 뒤 끝점에 가장 가까운 token만 SmoothL1 loss로 정답 쪽으로 당깁니다. SmoothL1은 오차가 작을 때는 제곱, 클 때는 선형으로 늘어납니다(흔히 쓰는 형태로는 1 m 미만에서 0.5·x², 그 이상에서 |x| − 0.5). 그래서 크게 틀린 샘플 하나가 batch 전체를 좌우하지 못합니다. 오차 0.5 m는 0.125, 오차 3 m는 4.5가 아니라 2.5입니다.
- **Mode 분류.** Cross-entropy loss로 점수 s_k가 그 승자 token을 가리키도록 학습합니다.
- **Diversity 정규화.** Token 여섯 개가 서로 떨어져 있게 합니다.

왜 winner-takes-all일까요? 비슷한 장면에서 운전자의 절반은 5 m 앞 오른쪽 칸으로 들어가고 나머지 절반은 10 m 직진한다고 해 봅시다. 모든 token을 모든 결과 쪽으로 당기면 여섯 개가 모두 평균으로 모입니다. 두 결과 사이의 한 점이고, 어느 쪽과도 맞지 않으며 주차된 차 안에 놓일 수도 있습니다. 승자만 당기면 한 token은 "칸으로 들어가기"를, 다른 token은 "계속 가기"를 맡게 됩니다. 논문은 λ 가중치도, diversity 항의 형태도 밝히지 않습니다. Stage 1은 20 epoch 학습하고, 이후 tokenizer는 고정합니다.

전체 path가 아니라 끝점을 쓰는 이유는 무엇일까요? 논문의 논리는 점 몇 개가 "뒷단 planning 모듈을 위한 다루기 쉽고 해석 가능한 interface"라는 것입니다. Planner가 유한한 목록을 하나씩 돌아볼 수 있습니다. 대가는 4초 뒤의 점 하나가 ego가 **어떻게** 거기 가는지는 알려 주지 않는다는 점입니다. 그 부분은 decoder에 맡깁니다.

### 3단계: Token 하나로 조건화

여기서부터는 token ĝ_k 하나를 고정하고, 그 what-if 하나에 대해 모든 것을 계산합니다.

**Embedding과 FiLM.** Token을 MLP에 통과시켜 embedding τ_k ∈ ℝ^(d_τ)를 만듭니다. Agent i의 context는 h_i = [f̃_i ; f_social ; m] ∈ ℝ^(d_h)입니다. Agent 자신, 주변 무리, 지도를 이어 붙인 것입니다. 그다음 FiLM (feature-wise linear modulation)으로 τ_k가 h_i의 채널마다 크기를 바꾸고 값을 이동시킵니다. 표준 형태로 쓰면 다음과 같습니다.

```
u_i,k = a(τ_k) ⊙ h_i + b(τ_k)
```

a와 b는 작은 학습 함수이고 ⊙는 원소별 곱입니다. (논문은 FiLM이라는 이름만 쓰고 식은 싣지 않았습니다.) 말로 풀면, token을 입력 하나로 덧붙이는 것이 아니라 각 agent의 feature 하나하나가 얼마나 크게 말할지를 바꿉니다. "이 agent는 앞쪽 통로에 있다"를 담은 채널은 token이 ego를 그 통로로 보낼 때 커지고, 옆 칸으로 보낼 때 작아질 수 있습니다.

**Exposure gate.** 모든 agent가 ego의 계획에 영향을 받지는 않습니다. ℓ_k를 ego의 마지막 위치에서 token ĝ_k까지의 직선 선분, p_i를 agent i의 마지막 관측 위치라고 합시다. Agent i의 exposure는 다음과 같습니다.

```
e_i = σ( α · [R_path − d_line(p_i, ℓ_k)]₊  +  β · [R_end − ‖p_i − ĝ_k‖]₊ )      (식 2)
```

- d_line은 agent에서 선분 ℓ_k까지의 최단 거리이고, ‖p_i − ĝ_k‖는 token 자체까지의 거리입니다.
- [x]₊ = max(0, x)는 ReLU입니다. 각 항은 agent가 반경보다 가까이 있을 때만 양수가 됩니다.
- R_path와 R_end는 ego의 예정 직선을 둘러싼 "통로"의 반경과 끝점을 둘러싼 "원판"의 반경이고, α와 β는 그 안에서 exposure가 얼마나 빨리 커지는지를 정합니다. 네 값 모두 학습합니다.
- σ는 sigmoid이고 합을 (0, 1) 범위로 보냅니다.

말로 풀면, token으로 가는 통로 안이나 token 근처에 있는 agent는 이 ego intention에 노출되어 있고, 안쪽 깊이 있을수록 더 많이 노출됩니다. 작은 gating network가 e_i로 agent의 feature u_i,k를 조절합니다. 예/아니오로 고르는 hard gate가 아니라 soft gate라서, 통로 바로 바깥의 agent도 어느 정도 영향을 줍니다. 논문이 gate를 넣은 이유는 이것이 없으면 예측이 "관련 없는 agent에 과민해지기" 때문입니다. Ego token을 바꿨을 뿐인데 주차장 반대편 차의 예측까지 바뀌면 정확도가 떨어집니다.

간단한 숫자 예시입니다(지어낸 parameter이고 논문 값이 아닙니다. α = β = 1, R_path = 2 m, R_end = 3 m). 통로 중심선에서 0.5 m, token에서 10 m 떨어진 보행자는 e = σ(1.5 + 0) ≈ 0.82입니다. 직선에서 6 m, token에서 8 m 떨어진 차는 e = σ(0) = 0.5입니다.

두 번째 숫자는 논문에 실린 식 2의 특이한 점을 보여 줍니다. 두 ReLU 항은 절대 음수가 되지 않으므로, α와 β가 양수라면 exposure는 σ(0) = 0.5 밑으로 내려가지 않습니다. "노출되지 않음"이 0이 아니라 0.5로 표현되고, gating network가 0.5를 "이 agent는 건드리지 마라"로 해석하도록 배워야 합니다. 논문은 e_i ∈ [0, 1]이라고만 쓰고 이 점은 언급하지 않습니다. 학습된 α와 β가 원리상 음수가 될 수도 있지만 본문에 그런 암시는 없습니다. Gating network의 형태도 나와 있지 않습니다.

### 4단계: Joint 장면 조립

이제 decoder는 agent마다 intention으로 조건화되고 exposure로 조절된 feature를 갖습니다. Joint 장면은 세 단계로 만듭니다.

1. **Marginal.** Agent마다 미래 후보 M = 6개(각 10 step)와, 후보마다 간결한 per-mode feature를 만듭니다.
2. **Beam search.** 모든 조합을 다 따지는 것은 불가능합니다. 장면이 M^N개이고, agent가 10명이면 6¹⁰ = 60,466,176개입니다. 대신 beam search가 agent마다 상위 R개 후보만 가지고 agent를 하나씩 더해 가며 장면을 만들고, 단계마다 가장 좋은 부분 장면 몇 개만 남깁니다. 결과는 다양한 joint 장면 후보 K_scene = 6개입니다. Beam 폭 6, agent당 후보 R개라면 계산량은 6^N이 아니라 6 · R · N에 비례합니다. R = 3(우리가 정한 예시 값), agent 10명이면 6천만 개 대신 부분 장면 180개만 평가합니다. 논문은 R도, 부분 장면의 순위를 매기는 점수도 밝히지 않습니다.
3. **Scene selector.** 학습된 network가 전역 context와, 장면에 들어간 미래들의 per-mode feature를 **더한 값**으로 후보 6개 각각에 점수를 매기고, softmax로 확률을 만듭니다. 점수가 가장 높은 장면이 모델의 단일 답이며, 결과 부분의 "f-" 지표가 이 장면을 씁니다.

장면을 바로 decoding하지 않고 marginal에서 조립하는 이유는 무엇일까요? Marginal decoder는 잘 알려져 있고 계산이 싸며, 저자들이 ParkDiffusion에서 이미 갖고 있던 구조입니다. Beam search와 selector가 함께 "agent마다 미래 6개"를 "장면 6개"로 바꿔 줍니다. Ablation을 보면 논문 전체에서 가장 큰 단일 개선이 여기서 나옵니다. 무작위 조합을 joint selector로 바꾸면 minFDE가 1.06 m에서 0.75 m로, overlap rate가 0.21에서 0.12로 줄어듭니다(결과 부분의 Table III).

### 5단계: Safety-guided denoiser로 다듬기 (학습 전용)

4단계의 장면이 현실적이고 충돌이 없다는 보장은 없습니다. 학습할 때는 별도의 network가 장면을 검사하고 고칩니다.

**사전 학습한 denoiser.** ε_ψ(가중치 ψ)는 실제 trajectory로 일반적인 diffusion 방식대로 학습합니다. 깨끗한 미래 Y_0에 노이즈 수준 σ로 Gaussian 노이즈 ξ를 더하고, network가 ξ를 맞히게 합니다. 더해진 노이즈를 맞힐 수 있는 network는 ∇_Y log p(Y), 즉 trajectory가 더 그럴듯해지는 방향을 암묵적으로 배운 것입니다. 구조는 ParkDiffusion처럼 Leapfrog Diffusion Model (LED)을 따릅니다. 미리 학습한 뒤 Stage 2에서는 **고정**합니다. 출력은 고정된 목표로만 쓰이고 ψ로는 gradient가 흐르지 않습니다. 장면을 다듬을 때는 decoder와 같은 intention token을 받으므로, 아래의 ego 관련 비용 항이 직선 ℓ_k와 token ĝ_k를 알 수 있습니다.

**Project-then-guide.** 순수한 노이즈에서 시작하는 확률적 diffusion 과정을 끝까지 돌리는 대신, 이미 있는 장면에 짧은 결정론적 보정을 적용합니다. Step s 하나는 다음과 같습니다.

```
Y(s+½) = Y(s)   − ε_ψ( Y(s), σ_s ; C_scene, ĝ_k )        (project)
Y(s+1) = Y(s+½) − η_s · ∇_Y C( Y(s+½) )                    (guide)       (식 3)
```

- Y(s)는 현재 장면 추정값, σ_s는 step s에서 가정하는 노이즈 수준, η_s는 step 크기입니다.
- **Project**: denoiser가 본 노이즈를 뺍니다. 장면을 학습된 "데이터 manifold" 위로 투영하는 단계입니다. 덜컹거리거나 어색한 부분이 데이터에 있을 법한 움직임 쪽으로 다듬어집니다.
- **Guide**: 아래에서 설명할 손으로 설계한 비용 C(Y)를 줄이는 방향으로 gradient step을 한 번 갑니다. 겹침 같은 규칙 위반에서 장면을 밀어냅니다.

이 보정을 t_steps = 5번 반복합니다. 논문은 σ_s와 η_s의 값을 밝히지 않습니다. 실린 식대로라면 project 단계는 노이즈 수준에 따른 scaling 없이 예측 노이즈를 통째로 빼는데, 이는 표준 diffusion sampler의 step보다 단순한 형태입니다.

**비용 C(Y)는** 다섯 항의 합입니다.

| 항 | 식(실린 경우) | 불이익을 주는 대상 |
|---|---|---|
| Agent 간 겹침 C_ov | t와 i ≠ j에 대한 ( r_i + r_j − ‖y_i,t − y_j,t‖ )₊² 의 합 (식 4) | 두 agent가 안전 반경의 합보다 가까운 경우 |
| 장애물 여유 거리 C_obs | i와 t에 대한 ( m_obs − d_min(i,t) )₊² 의 합 (식 5) | Agent의 직사각형 차체가 장애물 선분에 여유 거리 m_obs보다 가까운 경우 |
| Ego path tube C_tube | 실리지 않음 | Ego trajectory y_0,t가 직선 ℓ_k 주변 반경 R_tube의 tube를 벗어나는 경우 |
| Ego 끝점 C_end | 실리지 않음 | Ego가 token ĝ_k 근처에서 끝나지 않는 경우 |
| Smoothness C_sm | 실리지 않음 | 속도와 가속도의 크기가 큰 경우 |

식이 실린 두 항은 모두 제곱 hinge입니다. 공간이 충분하면 0이고, 위반 정도에 따라 제곱으로 커집니다. 식 4의 숫자 예시입니다(지어낸 숫자). 안전 반경이 각각 1 m인 차 두 대가 어느 시점에 1.5 m 떨어져 있습니다. 겹침은 2 − 1.5 = 0.5 m이고 비용은 0.5² = 0.25입니다(쌍을 한 번만 셉니다). 각 차의 위치에 대한 gradient의 크기는 2 · 0.5 = 1.0이고 상대 차 쪽을 향하므로, η = 0.2로 guide step을 한 번 가면 두 차가 각각 0.2 m씩 멀어집니다. 간격은 1.9 m가 되고 비용은 0.01로 떨어집니다. 겹침 항과 여유 거리 항은 장면을 안전하게 만들고, tube 항과 끝점 항은 ego가 token이 말하는 대로 실제로 움직이게 만들며, smoothness 항은 움직임을 물리적으로 그럴듯하게 유지합니다. 논문은 r_i, m_obs, R_tube, 다섯 항의 가중치를 밝히지 않습니다.

**다듬은 장면을 쓰는 곳.** 두 군데이고 둘 다 6단계에 있습니다. 기록된 intention에 대한 decoder 예측의 consistency 목표, 그리고 counterfactual intention에 대한 teacher의 목표입니다. Denoiser는 실행 시점에는 전혀 돌지 않습니다.

### 6단계: 실제 token과 counterfactual token으로 학습 (Stage 2)

![Figure 2의 Stage 2 부분 확대. 세 branch가 decoder 하나를 함께 씁니다. Supervised learning(위): ground-truth token으로 Decoder_θ가 raw 장면 Y_raw를 만들고, 고정된 denoiser가 이를 Ỹ_GT로 다듬으며, L_GT가 이들을 기록된 미래 Y_GT와 연결합니다. Teacher branch(가운데): EMA 복사본 Decoder_θ̄와 같은 denoiser가 목표 Y_ref^teach를 만듭니다. Student branch(아래): Decoder_θ가 같은 counterfactual token에 대해 Y_raw^stu를 만들고, L_KD가 이를 teacher의 목표 쪽으로 당깁니다. 오른쪽: Stage 2 목적 함수 L_S2 = L_GT + L_KD. (논문 그림)](fig5.jpg)

Stage 2에서는 tokenizer와 denoiser를 고정하고 decoder θ(3단계와 4단계)만 20 epoch 학습합니다. 매 batch마다 supervised branch를 돌리고, p_cf = 0.5의 확률로 counterfactual branch도 함께 돌립니다.

**Supervised branch.** Ego가 실제로 한 행동을 나타내는 ground-truth token ĝ_k\*를 씁니다. (논문은 GT token이라고 부를 뿐, 그것이 실제 끝점 자체인지 Stage 1 token 중 가장 가까운 것인지는 밝히지 않습니다.) Decoder가 Y_raw = Decoder_θ(X, C_scene, ĝ_k\*)를 예측하고, denoiser가 그 복사본을 다듬어 Ỹ_GT = Denoiser_ψ(Y_raw, C_scene, ĝ_k\*)를 만듭니다. Loss는 다음과 같습니다.

```
L_GT = λ_raw · L_SUP( Y_raw, Y_gt )  +  λ_cons · ‖ Y_raw − sg[Ỹ_GT] ‖²  +  λ_safe · CoL_δ( Y_raw )      (식 11)
```

- L_SUP는 기록된 미래 Y_gt에 대한 supervised loss이고, agent별 marginal 예측과 선택된 joint 장면 양쪽에 적용합니다. 정확한 형태는 실려 있지 않습니다.
- Consistency 항은 raw 예측을 sg[·]로 고정한, 자기 자신을 다듬은 결과 쪽으로 당깁니다. 논문 표현으로는 "고정된 refiner와 협력하도록" 만드는 항입니다. 학습이 진행되면 decoder는 refiner가 고칠 필요가 없는 장면을 내도록 배웁니다.
- CoL_δ는 여유 거리 δ를 둔 미분 가능한 충돌 겹침 페널티이고, raw 예측에 직접 적용합니다.

**Counterfactual knowledge distillation**(CKD)으로 기록된 적 없는 반응을 가르칩니다.

```flow
1. 기록에 없는 선택 고르기 | Batch마다 0.5의 확률로, ground-truth가 아닌 Stage 1 token 하나를 Stage 1 순위에 따라 고릅니다.
2. Teacher가 예측 | Decoder의 EMA 복사본이 그 token에 대한 joint 장면을 예측합니다.
3. Denoiser가 정리 | Project-then-guide 5 step으로 장면을 그럴듯하게 만들고 충돌에서 멀어지게 밉니다.
4. Student가 따라가기 | Decoder가 같은 token의 장면을 보정 없이 예측하고, 정리된 목표 쪽으로 당겨지며 충돌 페널티도 받습니다.
```

Teacher의 가중치 θ̄는 매 step 뒤에 student의 가중치 θ를 지수 이동 평균으로 따라갑니다.

```
θ̄ ← τ · θ̄ + (1 − τ) · θ,        τ ∈ [0.99, 0.999]          (식 6)
```

말로 풀면, teacher는 student의 최근 약 1/(1 − τ) step에 걸친 이동 평균입니다. τ = 0.99면 약 100 step, τ = 0.999면 약 1,000 step입니다. Student의 가중치 하나가 0에서 1로 뛰어 그대로 머문다면, τ = 0.99인 teacher는 한 step 뒤 0.01, 100 step 뒤 약 0.63(1 − 0.99¹⁰⁰)을 보입니다. 그래서 teacher는 student의 들쭉날쭉한 갱신을 일일이 쫓아가지 않습니다. 논문은 이 범위에서 어떤 값을 썼는지 밝히지 않습니다.

Counterfactual token ĝ_k̃(k̃ ≠ k\*)에 대해서는 다음을 계산합니다.

```
Y_raw^teach = Decoder_θ̄( X, C_scene, ĝ_k̃ )                 (식 7)
Y_ref^teach = Denoiser_ψ( Y_raw^teach, C_scene, ĝ_k̃ )       (식 8)
Y_raw^stu   = Decoder_θ( X, C_scene, ĝ_k̃ )                  (식 9)

L_KD = λ_kd · ‖ Y_raw^stu − sg[ Y_ref^teach ] ‖²  +  λ_safe · CoL_δ( Y_raw^stu )      (식 10)
```

말로 풀면, 안정적인 teacher가 ego가 다른 token으로 갈 때 모두가 어떻게 반응할지 추측하고, denoiser가 그 추측을 현실적이고 충돌 없는 장면으로 바꾸고, 실행 시점에 유일한 decoder가 될 student가 도움 없이 한 번에 그 정리된 장면을 내도록 배웁니다. Gradient를 받는 것은 θ뿐입니다. θ̄는 식 6으로만 움직이고 ψ는 바뀌지 않습니다.

각 장치가 있는 이유는 다음과 같습니다.

- **Teacher는 왜 필요할까요?** Counterfactual 장면에는 라벨이 없습니다. 누군가는 후보를 내놓아야 하고, 이 장면을 아는 것은 모델 자신의 예측뿐입니다.
- **Student 자신이 아니라 EMA를 쓰는 이유는?** 갱신할 때마다 움직이는 목표를 쓰면 학습이 자기 노이즈를 쫓아가게 됩니다. 평균 낸 복사본이 더 안정적입니다.
- **Teacher에 denoiser를 거는 이유는?** 그렇지 않으면 student가 충돌을 포함한 teacher의 실수를 그대로 베낍니다. Denoiser는 바깥의 지식 두 가지를 들여옵니다. 실제 움직임이 어떤지(학습 데이터에서 온 지식)와 안전 규칙(비용에서 온 지식)입니다. Ablation도 이것이 핵심임을 보여 줍니다. EMA teacher만으로는 거의 아무것도 바뀌지 않습니다.
- **Student에는 왜 denoiser를 걸지 않을까요?** 실행 시점에는 denoiser가 없기 때문입니다. Student가 혼자서 깨끗한 장면을 내야 합니다.

Stage 2 목적 함수는 다음과 같습니다.

```
L_S2 = L_GT + 1{CF} · L_KD,        CF ~ Bernoulli(p_cf)          (식 12)
```

1{CF}는 확률 p_cf = 0.5짜리 동전 던지기가 이번 batch에 counterfactual branch를 돌리라고 하면 1, 아니면 0입니다. 그래서 batch의 절반은 실제 supervision만 보고, 나머지 절반은 실제와 counterfactual을 함께 봅니다. λ 가중치들(λ_raw, λ_cons, λ_safe, λ_kd)과 여유 거리 δ는 하나도 나와 있지 않습니다.

**학습 설정.** 모든 위치는 전처리 단계에서 맞춘 ego 기준 좌표계입니다. AdamW, learning rate 1e−4에 cosine schedule, stage마다 20 epoch, NVIDIA A100 GPU 2장입니다. 모든 benchmark 실험에 같은 설정을 쓰고, ablation에서는 설정을 한 번에 하나씩 바꿉니다.

### 7단계: 실행

![Figure 2의 추론 줄. 입력이 encoder와 intention tokenizer를 거치고, intention token 하나가 student decoder에 들어가 최종 joint trajectory가 나옵니다. Teacher도 denoiser도 없습니다. (논문 그림)](fig7.jpg)

실행 시점의 모델은 encoder → tokenizer(확률이 붙은 token 6개) → token 하나 고르기 → decoder → 그 token에 대한 순위 매긴 joint 장면 6개입니다. What-if 전체를 보려면 관심 있는 token들을 하나씩 돌면 됩니다. Encoder 출력은 다시 쓸 수 있고 조건화와 decoding만 반복합니다. 논문은 실행 시간, 모델 크기, token 6개를 도는 데 드는 비용을 보고하지 않습니다.

## 예시로 따라가기

**1부. 같은 장면, 두 가지 질문.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. Ego는 통로의 (0, 0)에서 +x 방향을 보고 있습니다. Token A (8, −3)는 "8 m 앞 오른쪽 칸으로 붙기", token B (15, 0)는 "통로를 따라 15 m 계속 가기"입니다. 식 2의 exposure gate를 α = β = 1, R_path = 2 m, R_end = 3 m로 적용합니다.

| Agent (마지막 위치, m) | Token A일 때 | Token B일 때 |
|---|---|---|
| 목표 칸 뒤에서 기다리는 차 (9, −5) | 직선과 token까지 2.24 m → σ(0 + 0.76) = 0.68 | 직선까지 5.0 m, token까지 7.8 m → σ(0) = 0.50 |
| 통로에서 마주 오는 차 (13, 1) | 직선과 token까지 6.4 m → σ(0) = 0.50 | 직선까지 1.0 m, token까지 2.24 m → σ(1.0 + 0.76) = 0.85 |
| Ego 바로 옆의 보행자 (4, −1) | 직선까지 0.47 m, token까지 4.5 m → σ(1.53) = 0.82 | 직선까지 1.0 m, token까지 11 m → σ(1.0) = 0.73 |
| 세 줄 건너에 주차된 차 (5, 12) | 둘 다 멀음 → 0.50 | 둘 다 멀음 → 0.50 |

표를 한 줄씩 읽어 봅시다. 기다리는 차는 ego가 바로 앞에 멈추게 될 A에서 중요하고, B에서는 바닥값에 머뭅니다. 마주 오는 차는 정반대입니다. 보행자는 두 통로가 모두 ego에서 시작하므로 양쪽 모두에서 중요합니다. 멀리 있는 차는 어느 쪽이든 바닥값 0.5에 머뭅니다. 과거 기록과 지도가 같아도 decoder는 이제 서로 다르게 가중된 두 가지 장면 그림을 받고, 서로 다른 두 장면을 출력합니다. Planner는 "A를 고르면 기다리는 차는 그대로 서 있고 아무도 방해받지 않는다"와 "B를 고르면 마주 오는 차가 속도를 줄이거나 비켜야 한다"를 비교해 고를 수 있습니다.

이 예시에서 학습이 더해 주는 것도 봅시다. B에서 beam search가 마주 오는 차의 가장 그럴듯한 marginal(3 m/s로 직진)과 (15, 0)으로 가는 ego 자신의 예측 path를 짝지어서, 어느 step에서 두 차가 1.2 m 간격으로 스쳐 지나간다고 합시다. 이 샘플에서 B가 counterfactual token이라면 teacher의 장면이 denoiser를 거칩니다. 안전 반경이 각각 1 m이면 식 4가 그 step에서 (2 − 1.2)² = 0.64를 잡아내고 guide step이 두 차를 떼어 놓습니다. Student는 고쳐진 장면 쪽으로 학습되므로, 다음에는 token B일 때 마주 오는 차가 옆으로 비키거나 속도를 줄인다고 예측합니다.

**2부. 논문에 실린 실제 사례 (Figure 3, DLP).**

![Figure 3 윗줄의 1, 2번 그림 (DLP 주차장). 검은 상자가 ego이고 다른 agent는 회색입니다. 파랑은 과거, 빨강은 기록된 미래, 초록은 예측입니다. 왼쪽: Stage 1에서 가장 가능성이 높은 intention(빨간 별)으로 조건화하면 ego 자신의 path를 포함해 초록 경로가 빨간 경로 위에 놓입니다. 오른쪽: 다른 intention(조금 왼쪽의 초록 별)으로 조건화하면, 논문 설명으로는 ego의 왼쪽 앞에 있는 agent(ego 위쪽의 회색 상자)가 양보하도록 경로를 조정합니다. (논문 그림)](fig3.jpg)

| 단계 | 일어나는 일 |
|---|---|
| 1 | Stage 1이 끝점 후보 6개를 제안합니다. 가장 가능성이 높은 후보(왼쪽 그림의 빨간 별)는 ego가 실제로 간 곳에 놓입니다. |
| 2 | 이 후보로 조건화하면 ego 자신을 포함한 모든 agent의 예측 미래(초록)가 기록된 미래(빨강)를 잘 따라갑니다. |
| 3 | 같은 장면을 다른 끝점(오른쪽 그림의 초록 별)으로 조건화합니다. 이 what-if에 해당하는 기록은 없습니다. |
| 4 | Ego의 왼쪽 앞에 있던 차의 미래가 달라집니다. 논문 설명으로는 "잠재적인 충돌을 막기 위해" 양보하도록 경로를 조정합니다. Ego의 새 직선에서 멀리 떨어진 왼쪽 아래 agent들은 그대로인 것처럼 보이는데(그림에 대한 우리의 해석), exposure gate가 바로 이런 역할을 합니다. |
| 5 | 저자들은 부작용도 하나 짚습니다. 그 차가 필요 이상으로 왼쪽으로 비켜서 보행자에게 더 가까워집니다. 저자들은 충돌 페널티가 모든 agent를 똑같이 다루고 취약한 agent에 우선순위를 주지 않기 때문이라고 봅니다. |

![Figure 3 윗줄의 3, 4번 그림 (DLP). 같은 장면의 what-if 두 개가 더 있습니다. 왼쪽 그림은 ego의 오른쪽 앞 끝점, 오른쪽 그림은 정면 끝점입니다. 색은 앞과 같습니다. 논문은 이 두 그림에 대해 따로 설명하지 않습니다. (논문 그림)](fig8.jpg)

Figure 3의 3, 4번 그림에서는 이 해상도로 볼 때 다른 agent에 뚜렷한 변화가 보이지 않습니다. 우리의 해석으로는 이 두 짧은 통로 근처에 agent가 없어서 exposure가 낮게 유지되고, 예측도 1번 그림과 같게 남습니다. 원하는 동작(길을 막는 agent만 반응하기)이긴 하지만, 논문은 이를 측정하는 수치를 제시하지 않습니다.

## 결과

**실험 구성.** 드론으로 촬영한 데이터셋 두 개를 쓰고, split은 ParkDiffusion과 같습니다. DLP (Dragon Lake Parking)는 빽빽하고 구조가 느슨한 주차장이고 학습 51,750개, 검증 5,750개 샘플입니다. inD는 차와 보행자의 상호작용이 많은 도심 교차로이고, 저자들은 Bendplatz와 Frankenburg 장면을 써서 학습 34,014개, 검증 4,859개 샘플을 만듭니다. 모든 수치는 validation split에서 나온 것입니다.

**Baseline.** Intention 예측과 조건부 joint 예측을 함께 학습하는 기존 방법이 없어서, 논문은 ego 입력을 외부에서 받는 ego-conditioned 예측 모델 WIMP, SceneTransformer, ScePT, MotionLM, DTPP와 비교합니다. 모두 ParkDiffusion에서 가져온 같은 vectorized map frontend를 쓰고 핵심 구조는 그대로 둡니다. ParkDiffusion†는 이전 모델에서 agent마다 marginal 하나를 균일하게 무작위로 골라 장면을 만든 것입니다. Baseline이 어떤 ego 입력을 받는지, 그리고 ParkDiffusion++가 보고된 수치에서 어떤 token으로 조건화했는지는 나와 있지 않습니다.

**지표.** 샘플마다 joint 장면 K_scene = 6개를 냅니다.

- **min-(oracle)** 지표는 6개 중 가장 좋은 장면, **f-(final)** 지표는 selector가 1순위로 매긴 장면을 씁니다.
- **ADE / FDE**: 장면에 있는 agent들의 평균 / 마지막 시점 위치 오차이고 단위는 m입니다.
- **MR (miss rate)**: 장면 6개 중 어느 것도 **모든** 유효 agent가 마지막 시점에 2.0 m 안에 들어오지 못하면 그 샘플은 miss입니다. 장면 단위라서 agent 단위 miss rate보다 훨씬 엄격합니다.
- **OR (overlap rate)**: 평가한 장면 중 차–차, 차–보행자, 차–장애물 접촉이 하나라도 있는 장면의 비율입니다. 장애물 접촉까지 세는 것은 차가 장애물에 닿는 실패가 흔한 주차장을 위해 논문이 직접 추가한 부분입니다.
- **mAP**: 샘플의 후보 6개에 대한 precision–recall 곡선 아래 면적입니다. 모든 유효 agent가 2.0 m 안에서 끝나면 그 후보를 정답으로 칩니다. mAP가 높다는 것은 selector가 자신 있게 고른 장면이 실제로 맞는 장면이라는 뜻입니다.

ADE, FDE, MR, OR은 낮을수록, mAP는 높을수록 좋습니다. 굵은 글씨는 열마다 가장 좋은 값입니다.

**DLP, 6개 장면 중 최선 (Table I의 oracle 부분)**

| 모델 | minADE / minFDE (m) | minMR / minOR | mAP |
|---|---|---|---|
| ParkDiffusion† | 0.52 / 1.06 | 0.48 / 0.21 | 0.68 |
| WIMP | 0.62 / 1.20 | 0.46 / 0.18 | 0.70 |
| SceneTransformer | 0.36 / 0.79 | 0.28 / 0.07 | 0.92 |
| ScePT | 0.38 / 0.86 | 0.30 / 0.08 | 0.90 |
| MotionLM | 0.32 / 0.80 | 0.29 / 0.08 | 0.95 |
| DTPP | 0.32 / 0.82 | 0.27 / 0.06 | 0.94 |
| **ParkDiffusion++** | **0.29 / 0.56** | **0.23 / 0.03** | **0.97** |

**DLP, 1순위 장면 (Table I의 final 부분)**

| 모델 | f-ADE / f-FDE (m) | f-MR / f-OR | f-mAP |
|---|---|---|---|
| ParkDiffusion† | 0.90 / 1.78 | 0.63 / 0.28 | 0.57 |
| WIMP | 0.84 / 1.60 | 0.55 / 0.24 | 0.62 |
| SceneTransformer | 0.55 / 1.08 | 0.41 / 0.12 | 0.84 |
| ScePT | 0.61 / 1.28 | 0.37 / 0.11 | 0.88 |
| MotionLM | **0.34** / 0.88 | 0.35 / 0.10 | 0.94 |
| DTPP | 0.50 / 1.21 | 0.33 / 0.09 | 0.92 |
| **ParkDiffusion++** | 0.36 / **0.66** | **0.29 / 0.05** | **0.95** |

**inD, 6개 장면 중 최선 (Table II의 oracle 부분)**

| 모델 | minADE / minFDE (m) | minMR / minOR | mAP |
|---|---|---|---|
| ParkDiffusion† | 0.86 / 1.60 | 0.58 / 0.31 | 0.66 |
| WIMP | 0.78 / 1.48 | 0.52 / 0.28 | 0.72 |
| SceneTransformer | 0.58 / 1.10 | 0.43 / 0.19 | 0.84 |
| ScePT | **0.40** / 0.88 | 0.36 / 0.15 | 0.91 |
| MotionLM | 0.48 / 1.05 | 0.39 / 0.15 | 0.89 |
| DTPP | 0.49 / 0.96 | 0.38 / 0.13 | 0.87 |
| **ParkDiffusion++** | 0.42 / **0.78** | **0.32 / 0.07** | **0.93** |

**inD, 1순위 장면 (Table II의 final 부분)**

| 모델 | f-ADE / f-FDE (m) | f-MR / f-OR | f-mAP |
|---|---|---|---|
| ParkDiffusion† | 1.12 / 2.05 | 0.68 / 0.38 | 0.54 |
| WIMP | 0.99 / 1.82 | 0.61 / 0.33 | 0.60 |
| SceneTransformer | 0.86 / 1.65 | 0.51 / 0.22 | 0.69 |
| ScePT | 0.67 / 1.35 | 0.47 / 0.18 | 0.74 |
| MotionLM | 0.63 / 1.31 | 0.43 / 0.18 | 0.81 |
| DTPP | **0.61** / 1.22 | 0.45 / 0.16 | 0.76 |
| **ParkDiffusion++** | 0.66 / **1.18** | **0.38 / 0.09** | **0.83** |

**구성 요소별 효과 (Table III, DLP, oracle 지표).** 각 줄은 위 줄을 모두 포함합니다.

| 변형 | minADE / minFDE (m) | MR / OR | mAP |
|---|---|---|---|
| Marginal 무작위 조합 (ParkDiffusion†) | 0.52 / 1.06 | 0.48 / 0.21 | 0.68 |
| + joint selector (JS) | 0.37 / 0.75 | 0.38 / 0.12 | 0.85 |
| + safety-guided denoiser (SGD) | 0.32 / 0.60 | 0.26 / 0.05 | 0.92 |
| + CKD (전체 모델) | 0.29 / 0.56 | 0.23 / 0.03 | 0.97 |

**Intention tokenizer (Table IV, DLP).** "용량"은 Stage 1이 CKD 모듈에 넘기는 token 수이고, "token 출처"는 token이 6개일 때 counterfactual token을 어떻게 뽑는지입니다.

| 설정 | minADE / minFDE (m) | MR / OR | mAP |
|---|---|---|---|
| 용량 1 (GT token만) | 0.31 / 0.60 | 0.27 / 0.04 | 0.96 |
| 용량 6 (기본값) | 0.29 / 0.56 | 0.23 / 0.03 | 0.97 |
| 용량 12 | 0.30 / 0.58 | 0.23 / 0.03 | 0.97 |
| 용량 18 | 0.34 / 0.62 | 0.25 / 0.04 | 0.94 |
| 출처: Stage 1 순위 (기본값) | 0.29 / 0.56 | 0.23 / 0.03 | 0.97 |
| 출처: Stage 1 무작위 | 0.33 / 0.63 | 0.34 / 0.07 | 0.92 |
| 출처: GT + 노이즈 | 0.31 / 0.60 | 0.27 / 0.04 | 0.96 |

**Counterfactual distillation (Table V, DLP).**

| 설정 | minADE / minFDE (m) | MR / OR | mAP |
|---|---|---|---|
| p_cf = 0.00 | 0.32 / 0.60 | 0.26 / 0.05 | 0.92 |
| p_cf = 0.25 | 0.31 / 0.59 | 0.28 / 0.04 | 0.96 |
| p_cf = 0.50 (기본값) | 0.29 / 0.56 | 0.23 / 0.03 | 0.97 |
| p_cf = 0.75 | 0.35 / 0.64 | 0.27 / 0.04 | 0.94 |
| Teacher: 없음 (CKD 없음) | 0.32 / 0.60 | 0.26 / 0.05 | 0.92 |
| Teacher: EMA만 | 0.32 / 0.59 | 0.26 / 0.05 | 0.93 |
| Teacher: EMA + guidance 없는 denoiser | 0.30 / 0.58 | 0.25 / 0.05 | 0.93 |
| Teacher: EMA + safety-guided denoiser | 0.29 / 0.56 | 0.23 / 0.03 | 0.97 |

표를 읽는 법은 다음과 같습니다.

- **가장 크게 좋아지는 것은 끝점입니다.** DLP에서 minFDE는 0.56 m로 2위(SceneTransformer)의 0.79 m보다 29% 낮고, f-FDE는 0.66 m로 MotionLM의 0.88 m보다 25% 낮습니다. 우리의 해석으로는 ego가 어디서 끝나는지를 조건으로 주면 다른 agent의 경로 끝도 자리를 잡기 쉬워집니다.
- **불가능한 장면이 줄어듭니다.** DLP에서 overlap rate는 6개 중 최선 기준 0.03(baseline은 0.06–0.21), 1순위 기준 0.05(baseline은 0.09–0.28)입니다. inD에서는 가장 좋은 baseline(DTPP)의 0.13, 0.16에 비해 0.07, 0.09로 대략 절반입니다.
- **1순위 장면이 최선 장면과 거의 같습니다.** DLP에서 ParkDiffusion++의 minFDE는 0.56 m, f-FDE는 0.66 m입니다. DTPP는 같은 쌍이 0.82 m와 1.21 m입니다. ParkDiffusion++의 selector는 최선에 가까운 장면을 고른다는 뜻이고, planner는 보통 1순위 장면만 쓰기 때문에 이 점이 중요합니다. f-mAP가 0.95로 높은 것도 같은 이야기입니다.
- **평균 오차가 항상 가장 좋지는 않습니다.** DLP의 f-ADE는 MotionLM이 조금 더 낮습니다(0.34 m 대 0.36 m). inD에서는 minADE는 ScePT(0.40 m 대 0.42 m), f-ADE는 DTPP(0.61 m 대 0.66 m)가 가장 좋습니다. 저자들은 CKD와 safety-guided denoiser가 모델을 안전 쪽으로 가르치는 반면 실제 운전자는 때로 더 공격적이기 때문이라고 설명합니다. 두 데이터셋의 나머지 지표는 모두 ParkDiffusion++가 가장 좋으므로, 논문 본문과 표가 서로 일치합니다.
- **가장 큰 한 걸음은 joint selector, 안전성의 대부분은 denoiser, 마지막 조금은 CKD입니다.** 세 부분을 차례로 더하면 minFDE는 1.06 → 0.75 → 0.60 → 0.56 m, OR은 0.21 → 0.12 → 0.05 → 0.03으로 바뀝니다.
- **CKD는 과하게 쓰기 쉽습니다.** p_cf = 0.75면 minFDE가 0.64 m로, CKD를 아예 쓰지 않을 때(0.60 m)보다 나쁩니다. Counterfactual token을 Stage 1 순위가 아니라 무작위로 뽑으면 0.63 m에 miss rate 0.34로, 역시 CKD가 없을 때(0.26)보다 나쁩니다. Token 18개는 0.62 m입니다. 순위대로 뽑은 token 6개와 확률 0.5가 가장 좋은 조합입니다. 우리의 해석으로는, 그럴듯하지 않은 counterfactual이 나쁜 teacher 목표를 만들고 student가 그것을 배웁니다.
- **Teacher에는 안전 항이 꼭 필요합니다.** EMA teacher만으로는 거의 변화가 없습니다(minFDE 0.59 m 대 0.60 m, OR은 둘 다 0.05). Guidance 없는 denoiser를 더하면 0.58 m이고 OR은 여전히 0.05입니다. Safety-guided denoiser를 온전히 써야 0.56 m, OR 0.03에 도달합니다.
- **Ablation 표의 이상한 점 두 가지.** "용량 1 (GT token)" 줄과 "GT + 노이즈" 줄은 다섯 값이 모두 같고, 논문은 이에 대해 설명하지 않습니다. 또 p_cf = 0.25는 p_cf = 0보다 miss rate가 나쁜데(0.28 대 0.26) mAP는 훨씬 좋습니다(0.96 대 0.92). 반복 실험이 없으므로 이 표의 0.01–0.02 차이를 지나치게 해석하면 안 됩니다.
- **ParkDiffusion 자체의 수치와는 비교할 수 없습니다.** ParkDiffusion은 DLP에서 minADE 0.16 m를 보고했지만, 이는 agent 단위(agent마다 6개 중 최선)입니다. 여기서는 모든 agent가 함께 맞아야 장면이 맞은 것으로 치기 때문에, 같은 모델이 ParkDiffusion†로는 0.52 m가 나옵니다.
- **충돌이 완전히 사라지지는 않습니다.** 1순위 장면에 접촉이 들어 있는 비율이 DLP에서 5%, inD에서 9%입니다.

**inD의 정성적 결과.** Figure 3의 아랫줄은 교차로에서 같은 what-if 실험을 보여 줍니다.

![Figure 3 아랫줄의 1, 2번 그림 (inD 교차로). 왼쪽: ego(검은 상자) 바로 앞의 가장 가능성이 높은 intention(빨간 별)으로 조건화하면 예측이 기록을 따라갑니다. 오른쪽: 왼쪽 앞의 intention(초록 별)으로 조건화하면 ego 자신의 예측 path(초록)가 그쪽으로 휘어 기록된 path(빨강)에서 벗어납니다. (논문 그림)](fig4.jpg)

![Figure 3 아랫줄의 3, 4번 그림 (inD). 왼쪽(3번): 더 멀리 있는 끝점, 즉 ego가 가속하는 경우입니다. 논문은 이에 반응해 보행자가 양보하는 것으로 예측된다고 설명합니다. 오른쪽(4번): ego 바로 앞의 가까운 끝점, 즉 ego가 속도를 줄이는 경우입니다. (논문 그림)](fig9.jpg)

논문은 inD에서도 보수적인 경향을 보고합니다. Ego 뒤의 보행자는 기록보다 느리게 움직인다고 예측되고, 왼쪽 위의 보행자 두 명은 서로 부딪히지 않도록 경로를 조정합니다. 표의 ADE 양상과도 맞습니다. 모델은 조심하는 쪽으로 틀립니다.

## 한계

저자들이 밝힌 한계는 두 가지입니다. Guidance 비용을 **손으로 설계**했다는 점, 그리고 **offline counterfactual 학습과 closed-loop 제어 사이에 간극**이 있다는 점입니다. 앞에서 본 **보수적인 편향**도 직접 보고하는데, 충돌 페널티에 취약한 agent라는 개념이 없어서 보행자 쪽으로 비키는 차의 사례가 여기에 포함됩니다.

우리가 보기에 더 있는 한계는 다음과 같습니다.

- **What-if의 품질을 한 번도 측정하지 않습니다.** 모든 수치는 기록된 미래 하나에 대해 장면을 채점합니다. 논문의 핵심인 다른 intention에 대한 반응은 정답이 없으므로 그림으로만 보여 줍니다. Ego가 아닌 agent에 대해 token을 완전히 무시하는 모델이 있어도 이 지표로는 불이익을 받지 않습니다.
- **Open loop 평가뿐입니다.** 이 예측이 planner를 더 안전하거나 빠르게 만드는지는 시험하지 않았습니다.
- **Horizon이 짧습니다.** 4초 기록으로 4초 앞을 예측합니다. 방향 전환이 들어가는 주차 기동은 그보다 오래 걸리고, 여기서 "intention"은 주차 칸이 아니라 4초 뒤의 한 점입니다.
- **Ego의 경로를 직선으로 대신합니다.** Exposure gate와 tube 비용 모두 그렇습니다. 후진 주차나 3점 회전은 직선이 아닙니다.
- **드론 데이터입니다.** 위에서 찍었기 때문에 모든 agent가 보이고 깨끗하게 추적되며 지도도 정확합니다.
- **평가 세부 사항.** Validation split만 쓰고 설정마다 한 번만 실행했으며 실행 시간도 모델 크기도 없습니다. 평가에 어떤 token을 썼는지, baseline이 어떤 ego 입력을 받았는지도 나와 있지 않습니다.
- **빠진 설정이 많습니다.** Layer 크기, 모든 λ 가중치, beam 폭 R과 그 점수, 반경 r_i, 여유 거리 m_obs와 δ, R_tube, step 크기 η_s와 노이즈 수준 σ_s, 정확한 EMA 비율이 나와 있지 않습니다. 코드 링크도 없어서 논문만으로는 정확히 재현할 수 없습니다.
- **Exposure의 바닥값.** 실린 식 2대로라면 α와 β가 양수일 때 0.5보다 작은 값이 나올 수 없어서, gate의 "꺼짐" 상태가 0이 아닙니다(3단계 참조).

## 궁금할 만한 질문

**Q. 이 archive에 따로 항목이 있는 ParkDiffusion과는 어떤 관계인가요?**
ParkDiffusion(IROS 2025)은 같은 저자들의 이전 모델입니다. Leapfrog diffusion model의 denoiser를 생성기의 마지막 단계로 쓰고, soft 다음 hard 순서로 읽는 지도 encoder, agent 종류에 따른 조절, point-mass motion model을 더해 agent마다 미래 6개를 따로 예측합니다. ParkDiffusion++는 encoder의 아이디어(convolution + GRU 기록 encoder, 종류를 반영한 feature, soft와 hard 지도 갈래)와 LED 방식의 denoiser를 유지하되, denoiser를 생성기에서 학습 전용 검사기로 바꾸고 intention token, 조건화, joint selector, CKD를 더합니다. ParkDiffusion의 motion model 출력층이 남아 있는지는 나와 있지 않습니다. 두 논문의 DLP 수치는 서로 다른 것(agent 단위와 장면 단위)을 재므로, 그쪽의 0.16 m와 여기의 0.29 m는 성능 퇴보가 아닙니다.

**Q. 실행 시점에 denoiser가 없는데 어떻게 예측을 더 안전하게 만드나요?**
Decoder가 배우는 내용을 바꿉니다. 두 branch 모두에서 decoder는 denoiser로 다듬고 충돌 페널티를 준 장면 쪽으로 당겨지고(식 11의 consistency 항과 식 10의 distillation 목표), 두 loss 모두 raw 출력에 충돌 페널티를 직접 겁니다. 학습이 끝나면 decoder가 이 보정을 흡수한 상태가 됩니다. Ablation도 이를 뒷받침합니다. Denoiser를 더하면 overlap rate가 0.12에서 0.05로 줄어듭니다. 다만 보장은 없습니다. DLP에서 1순위 장면의 5%에는 여전히 접촉이 있습니다.

**Q. Teacher라고 해 봐야 결국 모델이 자기 숙제를 채점하는 것 아닌가요?**
일부는 그렇고, ablation은 그 부분만으로는 쓸모가 없다는 것을 보여 줍니다. Denoiser 없이 EMA teacher만 쓰면 minFDE가 0.59 m로 CKD가 없을 때(0.60 m)와 거의 같고 overlap rate도 0.05 그대로입니다. 가치는 고정된 denoiser에서 나옵니다. Denoiser는 decoder가 갖지 못한 지식, 즉 실제 trajectory에서 배운 prior와 손으로 쓴 안전 규칙을 들여옵니다. 나쁜 counterfactual은 오히려 해롭습니다. Stage 1 token을 순위가 아니라 무작위로 뽑으면 miss rate가 CKD가 없을 때보다 나쁩니다(0.34 대 0.26).

**Q. FDE는 어디서나 가장 좋은데 ADE는 왜 그렇지 않나요?**
FDE는 끝점을 채점하고, 끝점은 바로 조건화가 고정해 주는 부분입니다. Ego의 끝점이 정해지면 다른 agent의 끝 위치도 자리 잡기 쉬워집니다. ADE는 4초 전체를 평균하므로 도중의 속도 변화까지 맞혀야 점수가 좋습니다. 저자들은 ADE가 약한 이유(DLP f-ADE에서 MotionLM 0.34 m 대 0.36 m, inD에서 DTPP 0.61 m 대 0.66 m)를 안전 학습으로 설명합니다. 모델은 조심스러운 움직임을 선호하지만 실제 운전자는 때로 더 공격적입니다. 기록보다 느리게 예측된 보행자가 그 예입니다.

**Q. DTPP처럼 ego의 전체 trajectory로 조건화하지 않고 끝점 token을 쓰는 이유는 무엇인가요?**
Planner가 전체 trajectory를 넘겨줄 수는 있지만, 그러려면 어떤 것을 시험할지 이미 알고 있어야 합니다. Token을 쓰면 예측 모델이 선택지를 스스로 제안할 수 있고, 점 하나는 간결하고 해석하기 쉬운 조건입니다. 대가는 지금부터 끝점까지의 경로를 exposure gate와 tube 비용에서 대략 직선으로 가정한다는 점, 그리고 메뉴 크기가 고정된다는 점입니다. Ablation은 이 horizon에서 6개가 적당하다고 말합니다. 12개는 조금 나쁘고 18개는 확실히 나쁜데(minFDE 0.62 m), 저자들은 counterfactual이 너무 많아 예측 모델이 혼란스러워진 것으로 봅니다.

**Q. Planner 안에서 쓰려면 무엇이 필요한가요?**
0.4초 간격으로 4초 동안 추적한 agent의 위치, heading, 속도, 가속도와 종류, 크기가 필요하고, 주행 가능 경계와 장애물 선분을 따로 담은 vector map이 필요합니다. 모두 ego 좌표계여야 합니다. 그다음 encoder, tokenizer, beam search와 selector가 붙은 marginal decoder, LED 방식 denoiser, 2단계 학습을 구현해야 하는데, 코드가 없고 한계 부분에 적은 설정들도 빠져 있습니다. 실행 시점에는 planner가 관심 있는 token마다 decoder를 한 번씩 부르고, 1순위 장면 또는 확률이 붙은 장면 6개 전체를 그 token 쪽으로 가는 가지들의 움직이는 장애물로 씁니다. 실행 시간이 보고되지 않아서 replanning 주기 안에 들어갈지는 알 수 없습니다.

## 실전 관점

**주차 스택에서의 위치.** Committed trajectory distribution planner(IROS 2023)에서는 network가 좋은 ego trajectory가 있을 만한 곳을 예측하고 sampling-based planner가 거기서 sampling했습니다. 이어서 LA3T\*(T-ASE 2025)는 학습된 sample의 비율이 network의 confidence를 따르게 했습니다. ParkDiffusion++는 동적인 주차장에 필요한 나머지 절반을 줍니다. Ego의 선택지마다 다른 agent가 어떻게 반응하는지입니다. Softmax 확률이 붙은 token 6개는 sample을 치우치게 할 학습된 목표 분포이고, 그 확률이 얼마나 한쪽으로 쏠려 있는지가 바로 LA3T\*의 adaptive biasing ratio가 이미 쓰는 종류의 confidence 신호입니다. 조건부 joint 예측은 가지별 장애물 모델입니다. Tree의 가지가 token B 쪽으로 향하면, 그 가지의 edge는 B로 조건화해 예측한 장면에 대해 충돌 검사를 합니다. 통로에서 다른 차가 기다리거나 다가올 때 좁은 공간용 planner에 필요한 것이 바로 이것입니다.

**실제 차에서 문제가 될 부분.**

- **Horizon과 목표가 맞지 않습니다.** TargetTree-RRT\*는 주차 칸의 pose까지 기동 전체를 계획하고 기어 변경이 들어가는 경우도 많으며, target tree는 그 칸으로 들어가는 continuous-curvature path로 만들어집니다. 4초 뒤의 끝점은 주차 칸이 아니라 중간 waypoint이고, 후진 주차 기동은 "4초 앞"과 전혀 다른 곳에서 끝날 수 있습니다.
- **직선 기하.** Exposure gate와 tube 비용 모두 ego에서 token까지의 직선 선분을 씁니다. 3점 회전이나 후진 주차에서는 중요한 agent가 그 직선 위에 있지 않은 경우가 많습니다.
- **완벽한 tracking.** DLP와 inD는 위에서 찍은 데이터입니다. 실제 차는 기둥과 주차된 차 사이에서, 일부는 왜곡된 AVM fisheye 영상으로 주차장을 안쪽에서 봅니다. 기록이 짧고 노이즈가 많으며 자주 끊길 것이고, 하필 agent가 주차된 승합차 뒤에서 튀어나오는 순간이 그렇습니다.
- **실행 시점에는 보장이 없습니다.** Denoiser는 학습에만 쓰입니다. Planner는 여전히 자체 충돌 검사가 필요하고, 1순위 장면의 5%에 접촉이 있다는 것은 예측 장면을 그 자체로 안전하다고 볼 수 없다는 뜻입니다.
- **실행 시간을 모릅니다.** Token 6개마다 joint decoding을 하는 비용이 차량 컴퓨터의 replanning 주기 안에 들어갈지 알 수 없습니다.

**일주일 안에 해 볼 실험.** 코드 없이 모델을 재현하는 것은 일주일로는 어렵습니다. 그러니 그럴 가치가 있는지를 정하는 질문부터 확인합니다. 실제 주차 데이터에서 ego 조건이 정말 중요한가 하는 질문입니다. DLP에서 ego의 4초 뒤 끝점을 여섯 그룹으로 clustering해 token 대신 씁니다. 장면은 비슷한데(ego 기록과 주변 배치가 비슷함) ego가 서로 다른 그룹으로 간 쌍을 찾아, 다른 agent들의 실제 기록된 미래가 얼마나 다른지를 식 2와 손으로 정한 반경으로 계산한 exposure별로 나눠 측정합니다. 차이가 작다면 planner에는 간단한 marginal 예측 모델로 충분합니다. 차이가 크고 exposure가 높은 agent에 몰려 있다면 전체 모델을 만들 근거가 됩니다. 반나절짜리 부수 작업으로, 식이 실린 두 비용 항(식 4와 5)을 검사기로 구현해 지금 쓰는 예측 모델의 출력에 돌려 봅니다. 장애물 접촉까지 세는 overlap rate는 어떤 주차 실험에서도 어차피 보고해야 할 지표입니다.

**논문 아이디어.** 두 방향이 있습니다. 첫째, loop를 닫는 것입니다. Sampling-based 주차 planner 안에서 intention token과 그 확률을 sampling bias로, 조건부 joint 예측을 가지별 장애물 모델로 쓰고, DLP 재생 환경에서 closed loop로 평가합니다(이 archive의 CoPark가 그런 재생 프로토콜을 만들었습니다). 저자들도 planning과의 결합을 향후 과제로 꼽았고, closed-loop 제어와의 간극을 한계로 밝혔습니다. 둘째, 기하를 nonholonomic하게 만드는 것입니다. Exposure gate와 tube 비용의 직선 선분 ℓ_k를 planner 자신의 continuous-curvature 후보 path(전진 또는 후진)로 바꾸고, 끝점 token을 주차 칸 단위의 목표로 바꿉니다. 그러면 "저쪽으로 8 m 가면?"이 "14번 칸에 후진으로 넣으면?"이 되고, 이것이 TargetTree-RRT\*가 실제로 답을 원하는 질문입니다.

## 용어 정리

- **Ego intention token**: 4초 뒤 ego 차량의 위치로 학습된 후보 끝점 6개 중 하나. 각각 확률이 붙습니다.
- **Joint prediction**: 모든 agent의 미래를 장면 단위로 함께 예측해 서로 모순이 없게 하는 것.
- **Counterfactual**: ego가 실제로 택하지 않은 선택을 했다면 일어났을 일. 기록된 정답이 없습니다.
- **Exposure gate**: ego의 예정 직선과 끝점까지의 거리로 계산하는, 어떤 agent가 주어진 ego intention에 얼마나 영향을 받는지를 나타내는 학습된 soft 가중치.
- **Project-then-guide**: denoiser가 예측한 노이즈를 빼고, 이어서 손으로 설계한 안전 비용에 대해 gradient step을 한 번 가는 보정 단계.
- **Safety-guided denoiser (SGD)**: 겹침, 장애물 여유 거리, ego의 tube와 끝점, smoothness에 대한 비용으로 보정 방향을 잡는 고정된 diffusion denoiser. 학습에만 씁니다.
- **CKD (counterfactual knowledge distillation)**: 기록된 결과가 없는 ego의 선택에 대해 EMA teacher와 denoiser가 만든 장면으로 decoder를 학습하는 방법.
- **Overlap rate (OR)**: 예측 장면 중 두 agent, 또는 agent와 장애물이 닿는 장면의 비율.
