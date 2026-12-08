> **TL;DR** CAFE-AD는 nuPlan용 imitation learning planner 가운데 성능이 좋은 PLUTO에 작은 모듈 두 개를 더합니다. 첫째 모듈은 ego token이 가장 적게 attention하는 scene token(agent, 지도 조각, 장애물)을 버려서, network가 ego에게 중요한 것에 집중하게 합니다. 둘째 모듈은 학습 때만 쓰는 augmentation으로, feature 중 "scenario 유형"을 나타내는 부분을 서로 다른 유형의 샘플끼리 섞어서 network가 가장 흔한 유형(정지 상태)에 over-fitting하지 않게 합니다. 10만 frame으로 학습했을 때 nuPlan Test14-Hard의 reactive closed-loop 점수가 규칙 기반 post-processing을 쓰면 75.35에서 78.16으로, 쓰지 않으면 58.74에서 65.25로 오릅니다.

| 한눈에 보기 | |
|---|---|
| **과제** | Imitation learning 기반 trajectory planner가 causal confusion과 흔한 scenario 유형에 대한 over-fitting에 덜 빠지게 하기 |
| **입력 → 출력** | 벡터화한 장면(ego 상태, agent, map polyline, 정적 장애물, 과거 2 s) → 앞으로 8 s의 ego trajectory 후보와 점수, 그리고 agent 예측 |
| **핵심 아이디어** | Encoder에서 attention이 낮은 token을 pruning합니다. Feature를 scenario-relevant channel과 scenario-generic channel로 나누고, relevant channel을 다른 scenario 유형의 것과 interpolation합니다 |
| **실험 환경** | nuPlan Test14-Hard의 closed-loop reactive, non-reactive 시뮬레이션. 실차 데모는 수치 없이 영상만 있습니다 |
| **대표 결과** | Post-processing 포함: R-score 78.16 대 75.35(PLUTO), NR-score 76.04 대 73.87. 순수 학습: 65.25 대 58.74, 68.84 대 63.24 |
| **코드** | github.com/AlniyatRui/CAFE-AD에 "공개 예정"이라고 적혀 있습니다 |

## 왜 이 논문인가

Imitation learning (모방 학습)으로 학습한 planner는 데이터셋을 그대로 재생해 보면 아주 잘하는 것처럼 보입니다. 그런데 운전석에 앉히면 두 가지 일이 자주 생깁니다. 빨간불에서 제대로 멈춘 뒤 다시는 출발하지 않습니다. 본 데이터의 절반 가까이가 서 있는 차였기 때문입니다. 또는 뒤에서 더 빠르게 오는 차 앞으로 차로를 바꿉니다. 학습하는 동안 attention이 그저 가장 가까이 있던 차로 쏠렸기 때문입니다.

이 둘은 로그로 학습할 때 생기는 잘 알려진 병으로, **causal confusion**과 **long-tail distribution**이라고 부릅니다. nuPlan에만 있는 문제가 아닙니다. 기록한 주행이나 planner의 출력으로 학습하는 network라면 모두 겪습니다. 주차 데이터도 몇 가지 쉬운 배치가 대부분을 차지하고, 주차용 network도 어느 장애물이 정말 중요한지 처음부터 알고 있지는 않습니다.

이 논문을 읽을 만한 이유는 두 처방이 모두 가볍고, 입력 데이터가 아니라 network 안의 feature에 작용하며, 다른 planner에도 적용된다는 점입니다. Benchmark 표를 비판적으로 읽는 연습으로도 좋습니다. 성능 향상은 실제로 있지만, 규칙 기반 post-processing을 켜고 나면 초록이 주는 인상보다 작습니다.

## 먼저 알아둘 것

- **Imitation learning planner, 그리고 open-loop와 closed-loop.** Network는 기록된 frame마다 사람 전문가가 실제로 주행한 trajectory를 재현하도록 학습합니다. 이것이 **open-loop** 학습입니다. Network의 출력이 다음에 보게 될 입력을 바꾸지 않습니다. Test 때는 **closed-loop**로 돕니다. 출력한 trajectory를 실제로 따라가므로 차가 조금 다른 위치에 놓이고, 다음 입력은 자신의 이전 결정에 따라 달라집니다. 학습 때는 보이지 않던 오차가 이때 쌓일 수 있습니다.
- **Causal confusion (인과 혼동).** Network가 데이터 안에서 전문가의 행동을 잘 맞히는 패턴을 찾아내지만, 그 패턴이 행동의 실제 이유는 아닌 경우입니다. 예를 들어 "가장 가까운 차가 반대 차로에 있을 때마다 전문가는 계속 갔다"는 패턴이 있으면 network는 가장 가까운 차를 보는 법을 배웁니다. Open-loop 학습으로는 상관관계와 인과관계를 구별할 수 없습니다. 둘 다 기록된 trajectory를 똑같이 잘 재현하기 때문입니다.
- **Long-tail distribution (긴 꼬리 분포).** 몇 가지 scenario 유형이 데이터의 대부분을 차지하고 많은 유형은 드물게만 나옵니다. 평균 오차를 줄이려는 network는 흔한 유형만 잘해도 좋은 점수를 받습니다.
- **Token과 self-attention.** 장면은 **token**의 목록으로 주어집니다. Ego에 벡터 하나, agent마다 하나, map polyline마다 하나, 정적 장애물마다 하나입니다. Self-attention layer에서는 모든 token이 다른 모든 token에 대한 가중치를 계산하고(softmax이므로 합이 1), 그 가중치로 다른 token의 내용을 더합니다. Ego token의 가중치를 보면 ego의 표현이 다른 token 각각에서 얼마나 가져오는지 알 수 있습니다.
- **Mixup.** 학습 샘플 두 개를 섞어 하나로 만드는 data augmentation입니다. **Feature-space** mixup은 원래 입력이 아니라 hidden feature에서 섞습니다. 이 논문은 feature 벡터의 일부만, 그리고 일부 샘플에 대해서만 섞습니다.

## 문제

논문은 nuPlan의 imitation learning에서 두 가지 문제를 짚고, 기존 처방은 이를 일부만 해결한다고 주장합니다.

![Figure 1, panel (a). Causal confusion. Ego(빨강, "EV")가 왼쪽으로 차로를 바꾸려 합니다. 노란 중앙선 건너편의 초록 차는 가장 가까운 차량이지만 이 기동과 아무 관계가 없습니다. 목표 차로 뒤쪽의 노란 차는 가속하고 있습니다. 초록 차에 "지나치게 집중"하고 노란 차를 놓친 network는 빨간 별 표시 지점으로 들어가 충돌합니다. (논문 그림)](fig1.jpg)

Figure 1(a)에서는 가장 가까운 차량과 정말 중요한 차량이 서로 다릅니다. "가장 가까운 차를 보라"고 배운 planner는 open-loop 검사를 모두 통과하고도 여기서 충돌합니다.

![Figure 1, panel (b). Long tail. Scenario 유형별 학습 frame 수를 큰 순서로 정렬한 그림입니다. 빨간 점선 왼쪽이 dominant 유형, 오른쪽이 long-tail 유형입니다. 그림에서 읽은 값으로 `stationary`가 약 33k frame이고 그다음 유형들이 12.9k, 10.3k, 8.7k이며, tail 유형은 각각 약 1.4k 이하입니다. (논문 그림)](fig2.jpg)

Figure 1(b)는 저자들이 쓴 10만 frame 학습 split에서 둘째 문제를 보여 줍니다. `stationary` 한 유형이 약 33k frame입니다(그림에서 읽은 값). 논문은 nuPlan scenario의 약 45%가 `stationary`, `stationary_in_traffic` 같은 정적인 장면이라고 적었습니다. `near_pedestrian_on_crosswalk` 같은 유형은 약 0.5k frame입니다(역시 그림에서 읽은 값).

| 기존 처방 | 작동 방식 | 부족한 점 |
|---|---|---|
| 입력 dropout (PlanTF, PLUTO) | 학습 중 입력 feature에 dropout layer를 넣어 network가 특정 feature에 기대지 못하게 함 | 중요도와 상관없이 무작위로 버립니다(우리의 해석) |
| 손으로 만든 규칙 (PLUTO) | 규칙으로 미래 ground truth에서 non-reactive agent를 제거 | 미리 정한 규칙은 동적이고 복잡한 장면에 잘 적응하지 못합니다(논문의 주장) |
| 입력 단계 augmentation | 데이터에 perturbation을 주거나 그럴듯한 대체 trajectory를 합성 | 입력 공간에서 작용하고, 어느 scenario 유형이 부족한지는 다루지 않습니다(우리의 해석) |
| Auxiliary loss | 학습 중 충돌과 지정 경로 이탈에 페널티 | Loss 항이 하나 늘 뿐, network가 무엇에 attention하는지는 바꾸지 않습니다(우리의 해석) |

논문이 직접 밝힌 입장은 짧습니다. 위 방법은 모두 입력이나 loss에 작용하는데, 이 논문은 **encoding된 feature**에 작용하겠다는 것입니다.

## 핵심 아이디어

문제 하나에 모듈 하나씩, 모두 두 개입니다. 둘을 합친 것이 CAFE-AD(Cross-Scenario Adaptive Feature Enhancement)입니다.

1. **Adaptive Pruning Transformer Encoder(APT-Encoder), causal confusion 대응.** Encoder 안에서 ego token이 다른 token 각각에 attention을 얼마나 주는지 보고, 순위가 가장 낮은 token을 버립니다. Network 스스로 ego와 무관하다고 본 것을 없애므로 뒤쪽 layer가 그것에 기대어 지름길을 만들 수 없습니다.
2. **Cross-Scenario Feature Interpolation(CSFI), long tail 대응.** 작은 scenario classifier로 "이 장면이 어떤 유형인가"를 담은 feature channel을 찾습니다. Dominant 유형의 샘플에 대해서는 그 channel을 다른 유형 샘플의 같은 channel과 섞습니다. Feature의 나머지는 그대로 둡니다.

**비유.** 한 학생이 기출문제집으로 운전면허 필기시험을 준비합니다. 나쁜 버릇이 두 가지 생깁니다. 첫째, 문제의 모든 글자를 장식적인 세부 사항까지 다 읽다 보니 그 세부 사항과 정답을 연결 짓기 시작합니다. 과외 선생님의 처방은 형광펜입니다. 정답이 달린 줄만 표시하고 나머지는 가립니다. 이것이 pruning입니다. 둘째, 문제집의 45%가 한 단원이고 그 단원의 정답은 늘 "정지하고 기다린다"여서, 학생은 단원 제목만 보고 "정지"라고 답하는 법을 배웁니다. 선생님의 처방은 이 큰 단원의 문제에 다른 단원의 제목을 붙여 놓는 것입니다. 이제 제목은 단서가 되지 못하고 학생은 문제를 읽어야 합니다. 이것이 interpolation입니다.

| | 기존(PLUTO, PlanTF) | CAFE-AD |
|---|---|---|
| 어떤 정보를 버리나 | 입력 feature에 무작위 dropout, 고정된 규칙 | Ego attention이 가장 낮은 token을 모델이 직접 고름 |
| Augmentation이 작용하는 곳 | 입력 공간(perturbation을 준 state, 합성 trajectory) | Encoding된 feature 공간 |
| Scenario 유형의 취급 | 모든 frame을 똑같이 취급 | Dominant 유형을 다른 유형의 feature로 보강 |
| 추가로 쓰는 supervision | Trajectory 외에는 없음 | Scenario 유형 label(classifier용) |

## 작동 방식

```flow
1. 장면을 token으로 만들기 | Ego, agent, map polyline, 정적 장애물을 같은 크기의 token으로 만들고 positional embedding과 semantic embedding을 더합니다.
2. Ego attention으로 token 순위 매기기 | Self-attention에서 ego token이 다른 token 각각에 주는 가중치를 읽고 head에 대해 평균합니다.
3. Token과 attention pruning | Encoder layer 두 개마다 agent, map, 장애물 token 중 상위 일부(비율 0.9)만 남기고 나머지는 버립니다.
4. Feature channel 나누기 | Scenario classifier와 그 gradient로 scenario-relevant channel과 generic channel을 가려냅니다.
5. Scenario 간 interpolation | Dominant scenario 유형에 대해 relevant channel을 다른 scenario 유형의 것과 섞습니다.
6. Decoding과 학습 | Transformer decoder가 점수가 붙은 ego trajectory와 agent 예측을 출력하고, loss는 원본 feature와 augmentation한 feature에 대한 평균입니다.
7. 주행 | Test 때는 interpolation이 없고, 선택적으로 규칙 기반 post-processing이 최종 trajectory를 고릅니다.
```

CAFE-AD는 PLUTO 위에 만들었고 PLUTO의 입력 encoding, decoder, loss를 그대로 씁니다. 바뀌는 것은 encoder와, decoder에 들어가는 feature뿐입니다.

![Figure 2, 왼쪽 절반. 입력에서 pruning된 token까지. 왼쪽 열의 입력 네 종류(ego car state, map polyline, dynamic agent, static obstacle)가 vectorized embedding을 거쳐 token 열이 됩니다(색이 입력 종류와 대응). 가운데가 Adaptive Pruning Transformer Encoder입니다. 아래 블록은 일반적인 layer(self-attention 다음 FFN)이고, 위 블록은 self-attention과 FFN 사이에 "Token & Attention Pruning"이 들어갑니다. 이 한 쌍을 M번 반복합니다. 오른쪽은 길이가 줄어든 pruned token 열입니다. (논문 그림)](fig3.jpg)

### 1단계: 장면을 token으로 만들기

장면의 요소는 네 종류입니다. Ego vehicle(EV), 주변의 dynamic agent(A), HD map(M), 정적 장애물(O)입니다. 각 요소를 공통 차원 `D`의 벡터로 encoding합니다. 논문의 식 1이 encoder 입력을 만듭니다.

```
X0 = concat(X_EV, X_A, X_M, X_O) + X_PE + X_LE
```

`X_EV`, `X_A`, `X_M`, `X_O`는 네 종류의 token이고 하나의 목록으로 이어 붙입니다. `X_PE`는 token마다 더하는 Fourier positional embedding입니다. 요소를 하나씩 따로 encoding하면서 잃어버린 전역 위치 정보를 되돌려 줍니다. `X_LE`는 교통 관련 semantic 정보를 나타내는 learnable embedding입니다. Ego token이 목록의 맨 앞에 오는데, 이 점이 다음 단계에서 쓰입니다.

Figure 2 왼쪽 절반에서는 입력 그림 네 개에서 "Tokens" 열까지가 이 단계입니다. 모델은 nuPlan challenge 2023 설정을 따라 과거 2 s를 보고 앞으로 8 s를 계획합니다.

### 2단계: Ego attention으로 token 순위 매기기

Self-attention layer는 선형 변환 세 개로 각 token을 query `q`, key `k`, value `v`로 바꿉니다. Layer의 출력(식 3)은 다음과 같습니다.

```
A = Softmax( Q Kᵀ / √D ) V
```

`Q`와 `K`는 token `L`개 전체의 query와 key를 쌓은 행렬입니다. Softmax의 `i`번째 행은 합이 1인 가중치 `L`개이고, token `i`가 각 token에서 얼마나 가져오는지를 뜻합니다. 여기에 `V`를 곱하면 value의 가중합이 됩니다.

이 방법은 그 softmax에서 ego의 행 하나만 읽습니다(식 4).

```
a_EV = Softmax( q_EV Kᵀ / √D )
```

말로 풀면 ego의 attention 중 각 token으로 가는 몫입니다. 논문은 이를 "다른 token이 ego vehicle의 planning에 기여하는 정도를 나타내는 값"으로 씁니다. 그 뒤 두 가지 정리를 합니다. 첫 원소(ego가 자기 자신에게 주는 attention)를 빼서 `ã_EV`를 만들고, attention head `H`개에 대해 평균합니다.

```
ā_EV = (1/H) · Σ (head h에 대해)  ã_EV(h)
```

Head가 하나이고 다른 token이 네 개인 작은 예를 봅시다. Ego query와 각 key의 내적을 스케일한 값이 2.0(자기 자신), 1.0, 3.0, 0.0, −1.0이라고 합시다. 지수를 취하면 7.39, 2.72, 20.09, 1.00, 0.37이고 합은 31.56입니다. Softmax는 0.234, 0.086, 0.636, 0.032, 0.012입니다. 첫 값을 빼면 `ã_EV` = (0.086, 0.636, 0.032, 0.012)입니다. 순위는 token 2, token 1, token 3, token 4입니다.

행렬 전체가 아니라 ego의 행만 보는 이유는 무엇일까요? Planner의 출력은 ego의 trajectory이므로 "중요하다"를 ego의 관점에서 정의하는 것입니다. 다른 agent에게는 매우 중요하지만 ego에게는 그렇지 않은 agent는 planning 입장에서 노이즈입니다.

### 3단계: Token과 attention pruning

**Token pruning.** `ā_EV`를 기준으로 agent, map, 장애물 그룹 각각에서 가장 중요한 token을 미리 정한 개수만큼 고릅니다. 개수는 비율 `π_p`로 정합니다. Ego token은 항상 남깁니다(식 5).

```
F = concat( F_EV, select(F_A), select(F_M), select(F_O) )
```

`F_EV`, `F_A`, `F_M`, `F_O`는 네 그룹의 self-attention 출력이고, `select`는 그룹에서 순위가 높은 token만 남깁니다. 그룹별로 고르므로 agent는 agent끼리, 지도 조각은 지도 조각끼리 경쟁합니다. Map polyline이 많은 장면이라고 해서 agent가 모두 밀려나지는 않습니다.

**Attention pruning.** 논문은 한 문장만 덧붙입니다. "각 token은 선택된 token하고만 attention을 계산한다"는 것입니다. 우리는 이렇게 해석합니다. Pruning layer 안에서 버려진 token은 모든 token의 attention 대상에서도 빠지므로, 뒤쪽 layer에서만이 아니라 그 즉시 남은 token에 영향을 주지 못합니다.

**설정.** `π_p` = 0.9이고 pruning은 encoder layer 두 개마다 한 번 적용합니다. 논문은 0.9를 "prune ratio"라고 부르지만, 이 비율"에 따라" token을 선택한다고도 쓰고, classifier가 보는 token은 pruning이 "중요하지 않은 feature 몇 개를 버렸을 뿐"이라고도 씁니다. 그래서 우리는 pruning 한 번에 상위 90%를 남기고 10%를 버린다고 해석합니다. Agent token이 20개라면 한 번에 18개가 남고 두 번째에 16개가 남습니다(지어낸 개수입니다). Encoder layer 수 `M`은 논문에 나와 있지 않습니다.

Token에 순위를 매기기 때문에 남은 token은 중요도 순으로 **재정렬**됩니다. 논문은 그 결과 하나를 언급합니다. Agent 예측 loss의 ground truth도 같은 순서로 재정렬해야 한다는 것입니다.

가중치만 낮추지 않고 왜 아예 버릴까요? Attention 가중치가 작은 token도 feature에 조금씩 새어 들어가고, 뒤쪽 layer가 그것을 다시 집어 올릴 수 있습니다. 버리면 그 길이 막힙니다. 그런데 왜 이렇게 조금씩(한 번에 10%) 버릴까요? 논문은 설명하지 않습니다. 우리의 해석은 이렇습니다. 잘못 버린 token은 되돌릴 수 없으므로, 조금만 버리고 layer 두 개를 더 거친 뒤 순위를 다시 매기는 편이 안전합니다.

### 4단계: Feature channel 나누기

Pruning을 거친 feature `F`는 둘째 모듈로 갑니다. Pruning은 한 장면 안에서는 도움이 되지만 scenario 유형 사이의 불균형에는 아무 효과가 없습니다.

![Figure 2, 오른쪽 절반. Pruning된 token에서 출력까지. 점선 상자(Cross-Scenario Feature Interpolation) 안에서 "Feature Decomposition"이 feature를 scenario-relevant 부분(왼쪽 묶음)과 scenario-generic 부분(오른쪽 묶음)으로 나눕니다. "Feature Interpolation"은 scenario-relevant 부분을 다른 scenario의 feature(위쪽 작은 그림들)와 섞습니다. 이렇게 만든 enhanced feature가 trajectory decoder로 들어가고, decoder는 점수가 붙은 ego trajectory(실선 상자)와 agent 예측(점선 상자)을 출력합니다. (논문 그림)](fig4.jpg)

**Scenario classifier**가 `F`를 받아 scenario 유형을 예측합니다(nuPlan은 모든 scenario에 `stationary`, `on_pickup_dropoff` 같은 유형 label을 붙여 둡니다). 학습 loss는 실제 유형에 대한 cross-entropy `L_CE`입니다. 이 모듈이 묻는 것은 feature channel `D`개 중 classifier가 어느 channel에 의존하는가입니다. 답은 gradient × feature로 구합니다(식 6).

```
C_i = Mean( F_i · ∇_{F_i} L_CE ,  dim = 0 )
```

`F_i`는 feature의 `i`번째 channel이고 `∇_{F_i} L_CE`는 classifier loss를 그 channel로 미분한 gradient입니다. 둘의 곱은 그 channel이 classifier의 출력을 얼마나 움직이는지를 추정합니다. Gradient가 크면 출력이 그 channel에 민감하다는 뜻이고, 값이 크면 그 channel이 활성화되어 있다는 뜻입니다. 0번 차원에 대해 평균하면 channel마다 숫자 하나가 남습니다(우리의 해석으로는 batch 안의 샘플에 대한 평균이고, 그래서 모든 샘플이 같은 분할을 씁니다).

그다음 이 숫자들의 quantile에 threshold를 두고(식 7), channel 축을 따라 feature를 둘로 나눕니다(식 8).

```
τ = Quantile( [C_0, C_1, …, C_D],  π_o )

F = I(C_i > τ) ⊙ F  +  I(C_i ≤ τ) ⊙ F
       F_r (scenario-relevant)   F_g (scenario-generic)
```

`I(·)`는 조건이 참인 곳에서 1, 아닌 곳에서 0이고 `⊙`는 원소별 곱입니다. 그래서 각 항은 일부 channel만 남기고 나머지를 0으로 만듭니다. `π_o`는 몇 개의 channel을 relevant로 볼지 정합니다. `π_o` = 0.9이면 `C_i`가 큰 상위 10%, `π_o` = 0.5이면 상위 절반입니다.

`D` = 5인 예를 봅시다. `C` = (0.40, 0.01, −0.20, 0.25, 0.03)이고 `π_o` = 0.6이라고 합시다. 정렬하면 −0.20, 0.01, 0.03, 0.25, 0.40이고, 0.6 quantile은 0.03과 0.25 사이입니다(선형 보간으로 약 0.12). Channel 1과 4가 그보다 큽니다. Feature가 `F` = (2.0, 1.0, −1.0, 0.5, 3.0)이면 `F_r` = (2.0, 0, 0, 0.5, 0), `F_g` = (0, 1.0, −1.0, 0, 3.0)이 됩니다.

### 5단계: Scenario 간 interpolation

Scenario-relevant 부분을 **다른** scenario 유형 샘플의 scenario-relevant 부분 `F′_r`와 섞습니다(식 9).

```
F_interpolation = F_g + (1 − π_r) · F_r + π_r · F′_r ,      π_r ~ U(0, 1)
```

`π_r`는 매번 0과 1 사이에서 새로 뽑는 난수입니다. 0이면 아무것도 바뀌지 않고, 1이면 scenario-relevant channel이 다른 샘플의 것으로 완전히 바뀝니다. Generic channel `F_g`는 건드리지 않습니다.

앞의 예를 이어 가 봅시다. 다른 샘플의 channel 1과 4의 값이 0.0과 2.5여서 `F′_r` = (0.0, 0, 0, 2.5, 0)입니다. `π_r` = 0.4이면 결과는 (0.6 × 2.0 + 0.4 × 0.0, 1.0, −1.0, 0.6 × 0.5 + 0.4 × 2.5, 3.0) = (1.2, 1.0, −1.0, 1.3, 3.0)입니다. Channel 두 개가 다른 scenario 쪽으로 움직였고 세 개는 그대로입니다.

여기서 중요한 설계 선택이 세 가지 있습니다.

- **Dominant scenario에만 augmentation을 적용합니다.** Dominant 유형은 frame 수가 유형별 평균보다 많은 유형입니다(Figure 1(b)의 빨간 선 왼쪽). Tail 샘플은 그대로 둡니다. 수가 적은 데다, 목적이 network가 큰 유형을 외워 버리지 못하게 하는 것이기 때문입니다.
- **강도가 주기적으로 변합니다.** `π_o`는 0.9에서 시작해 학습 100 step마다 0.1씩 내려가 0.5까지 간 뒤 다시 0.9로 돌아가 반복합니다. 한 주기가 500 step입니다. `π_o`가 낮을수록 더 많은 channel을 섞으므로, augmentation이 "channel의 10%"에서 "channel의 50%"까지 강해졌다가 초기화됩니다. 논문이 든 이유는 모델이 "점점 강해지는 augmentation에 단계적으로 적응"할 수 있다는 것입니다.
- **정답은 바뀌지 않습니다(우리의 해석).** 논문은 전문가 trajectory를 섞는다고 말하지 않습니다. 따라서 network는 바뀐 feature를 보고도 원래 샘플의 trajectory를 출력해야 합니다. "이 장면은 `stationary`다"라고 알려 주던 channel이 더는 정지라는 정답과 함께 나오지 않으므로, decoder는 기하 구조와 agent 정보를 담은 generic channel에 의존해야 합니다. 논문의 표현은 더 느슨합니다. 이 모듈이 "다양성을 더해" 모델이 "scenario 사이에서 균형 있게 fitting하도록" 한다고 적었습니다.

### 6단계: Decoding과 학습

Transformer decoder가 enhanced feature를 받아 ego의 미래 trajectory와 dynamic agent에 대한 예측을 만듭니다(Figure 2의 오른쪽). Loss는 PLUTO의 것을 그대로 씁니다(식 10).

```
L(E, φ(E)) = L_cll + L_aux + L_ego + L_agents
```

`E`는 encoding된 feature, `φ`는 decoder입니다. `L_ego`는 ego trajectory의 imitation loss, `L_agents`는 주변 agent의 예측 loss, `L_aux`는 PLUTO의 auxiliary loss, `L_cll`은 PLUTO의 contrastive learning loss입니다.

학습은 두 단계로 진행합니다.

- **Warm-up.** Planner를 원본 feature `E`와 위의 loss로 학습하고, scenario classifier `θ`를 `E`와 `L_CE`로 학습합니다. 아직 interpolation은 하지 않습니다. Classifier가 먼저 scenario 유형을 구별할 줄 알아야 그 gradient에 의미가 생기기 때문입니다.
- **Warm-up 이후.** Batch마다 두 번 씁니다. 한 번은 그대로, 한 번은 augmentation해서 씁니다(식 11).

```
L_aug = ½ · ( L(E, φ(E)) + L(E′, φ(E′)) )
```

`E′`는 `E`를 augmentation한 것입니다. 신호의 절반은 여전히 손대지 않은 실제 feature에서 오므로 network가 흔들리지 않습니다. Classifier는 pruning만 하고 interpolation은 하지 않은 token으로 계속 학습합니다.

논문에 나온 설정은 다음과 같습니다. 모든 scenario 유형에서 뽑은 학습 frame 10만 개, NVIDIA A30 GPU 4개, batch size 128, 25 epoch, weight decay 1e-4인 AdamW를 씁니다. Learning rate는 처음 3 epoch 동안 1e-3까지 선형으로 올린 뒤 cosine schedule로 줄입니다. 두 단계 학습의 warm-up이 얼마나 긴지, 이 3 epoch과 같은 것인지는 논문에 나와 있지 않습니다.

### 7단계: 주행

Test 때는 interpolation을 하지 않습니다. Scenario label과 짝이 될 샘플이 필요한 데다 본래 augmentation이기 때문입니다. Pruning이 test 때도 켜져 있는지는 논문이 명시하지 않습니다. 우리는 켜져 있다고 해석합니다. Pruning은 encoder의 일부이고, 사례 분석(Figure 3)이 test 때의 행동을 APT-Encoder 덕분이라고 설명하기 때문입니다.

표에서는 "w/o post."(network가 고른 trajectory를 그대로 주행)와 전체 버전을 구분합니다. PLUTO 논문에 나오는 배경 지식이고 이 논문에서 다시 설명하지는 않는데, PLUTO의 post-processing은 상위 후보 trajectory를 규칙 기반 시뮬레이터로 굴려 보고 점수를 다시 매겨 최종 trajectory를 고릅니다. 전체 버전이 "hybrid"로 분류되는 이유입니다.

## 예시로 따라가기

**1부. Attention으로 설명되는 충돌(Figure 3).** 주변에 차량 세 대가 있는 Test14-Hard scenario입니다. 논문은 두 planner를 frame별로 비교하고, 세 차량에 대한 "normalized attention weight"를 그래프로 보여 줍니다. 1은 그 시점에 가중치가 가장 큰 차량이라는 뜻입니다(정규화 방식에 대한 우리의 해석입니다).

![Figure 3, 왼쪽 부분. 같은 scenario를 CAFE-AD(윗줄)와 PLUTO(아랫줄)로 주행했을 때의 frame 20, 45, 50입니다. 흰 상자가 ego이고 `vehicle_01`, `vehicle_02`, `vehicle_03`이 이름표가 붙은 주변 차량입니다. 아랫줄의 PLUTO ego는 frame 45에서 `vehicle_01`과 닿고(빨간 "collision" 표시) frame 50에서도 닿아 있습니다. 윗줄에서는 간격이 유지됩니다. (논문 그림)](fig5.jpg)

![Figure 3, 오른쪽 부분. Frame 20–52 동안 각 차량에 대한 normalized attention weight입니다. 굵은 선이 CAFE-AD, 가는 선이 PLUTO입니다. CAFE-AD의 `vehicle_01`(분홍)은 내내 1입니다. PLUTO의 `vehicle_01`(주황)은 frame 30쯤까지 1이다가 충돌 시점인 frame 45(빨간 점선)에는 약 0.65로 떨어지고, 그동안 PLUTO의 `vehicle_02`(검정)는 1까지 올라가 그대로 머뭅니다. (논문 그림)](fig6.jpg)

아래 값은 Figure 3의 그래프에서 읽은 것이어서 대략적인 값입니다.

| Frame | PLUTO: 01 / 02 / 03 | CAFE-AD: 01 / 02 / 03 | 일어나는 일 |
|---|---|---|---|
| 20 | 1.0 / 0.86 / 0.13 | 1.0 / 0.24 / 0.13 | CAFE-AD가 감속을 시작합니다(논문에 적힌 내용) |
| 30 | 1.0 / 1.0 / 0.09 | 1.0 / 0.60 / 0.08 | PLUTO에서 `vehicle_02`가 `vehicle_01`을 따라잡습니다 |
| 45 | 0.65 / 1.0 / 0.04 | 1.0 / 0.60 / 0.02 | PLUTO가 `vehicle_01`과 충돌합니다 |
| 50 | 0.68 / 1.0 / 0.03 | 1.0 / 0.54 / 0.02 | 여전히 닿아 있습니다 |

논문의 해석은 이렇습니다. CAFE-AD는 앞에 있는 `vehicle_01`을 가장 중요한 agent로 "일관되게 식별"하지만, PLUTO는 `vehicle_01`과 `vehicle_02` 사이에서 "초점이 오락가락"해서 `vehicle_01`에 제때 반응하지 못합니다. 그래프에서 추가로 알 수 있는 것은 두 planner 모두 시간이 갈수록 `vehicle_02`에 attention을 더 준다는 점입니다. 차이는 PLUTO에서는 frame 30부터, 즉 충돌보다 15 frame쯤 앞서 `vehicle_02`가 ego와 곧 부딪칠 차량을 앞지른다는 것입니다.

**2부. 멈춰 서 있지 않기(Figure 4).** 전문가가 앞으로 주행하는 scenario 두 개입니다.

![Figure 4, Case 1. 같은 scenario의 frame 120입니다. 왼쪽: CAFE-AD에서는 ego(흰 상자)가 교차로까지 와 있습니다. 오른쪽: PLUTO의 ego는 지도의 다른 위치, 다른 차량들(초록)이 줄지어 있는 차로에 있습니다. 논문에 따르면 전문가가 주행을 이어 간 곳에서 PLUTO는 정지해 있었습니다. 각 그림은 자기 ego를 중심에 둔 것으로 보이며, 두 그림이 서로 다른 도로 구간을 보여 주는 것도 그 때문일 것입니다(우리의 해석). (논문 그림)](fig7.jpg)

![Figure 4, Case 2. 또 다른 scenario의 frame 120입니다. 왼쪽: CAFE-AD의 ego는 교차로로 이어지는 직선 도로 위에 있습니다. 오른쪽: PLUTO의 ego는 휘어진 연결로 위에 있습니다. 논문에 따르면 더 나아가지 못한 상태입니다. (논문 그림)](fig8.jpg)

논문의 설명은 PLUTO가 정적인 scenario(데이터의 약 45%)에 over-fitting해서 전문가가 움직이는 일부 장면에서도 "정지 상태로 남아" 있고, CAFE-AD는 "적극적인 주행을 이어 간다"는 것입니다. 결과 표에서 가장 크게 변한 숫자인 Progress 점수 뒤에 이 행동이 있습니다.

## 결과

**실험 구성.** 모든 방법을 같은 10만 frame split으로 학습했고, 설정은 각 방법의 공개 코드를 따랐습니다(DTPP는 데이터 처리가 실패해서 조금 다른 split을 썼습니다). 평가는 nuPlan **Test14-Hard**에서 합니다. PlanTF 저자들이 만든 benchmark로, nuPlan challenge 2023의 scenario 유형 14개마다 100개 scenario를 규칙 기반 planner인 PDM-Closed로 돌린 뒤 유형별로 점수가 가장 낮은 20개를 고른 것입니다. Open-loop 지표는 실제 주행 성능과 차이가 크다고 알려져 있어 closed-loop 시뮬레이션만 보고합니다.

Closed-loop에는 두 방식이 있습니다(정의는 배경 지식이고 논문은 이름만 언급합니다). **Non-reactive**(NR)에서는 ego가 무엇을 하든 다른 agent가 기록된 움직임을 그대로 재생합니다. **Reactive**(R)에서는 다른 agent가 규칙(IDM)에 따라 움직이며 ego에 반응합니다. 둘 다 0에서 100 사이의 점수가 나옵니다. 세부 점수는 Collisions(ego 책임의 충돌이 없는가), TTC(time to collision이 기준보다 큰가), Drivable(주행 가능 영역 안에 있는가), Comfort(가속도 수준), Progress(전문가 대비 경로 진행 정도), Speed(제한 속도 준수)입니다. 모두 높을수록 좋습니다.

세부 점수가 어느 방식의 것인지는 논문에 나와 있지 않습니다. 우리는 reactive 쪽이라고 해석합니다. Log-Replay의 Collisions 점수가 77.02인데, 다른 agent가 같은 로그를 재생하는 방식이라면 나올 수 없는 값이기 때문입니다.

**Table I, 1부: 전체 점수**

| 분류 / 방법 | R-score | NR-score |
|---|---|---|
| Expert: Log-Replay | 68.80 | 85.96 |
| Rule: IDM | 62.26 | 56.16 |
| Rule: PDM-Closed | 75.19 | 65.08 |
| Learning: UrbanDriver | 36.39 | 35.71 |
| Learning: DTPP | 42.67 | 41.60 |
| Learning: PlanTF | 58.76 | 60.53 |
| Learning: PLUTO (w/o post.) | 58.74 | 63.24 |
| Learning: **CAFE-AD (w/o post.)** | **65.25** | **68.84** |
| Hybrid: GameFormer | 69.09 | 66.74 |
| Hybrid: PLUTO | 75.35 | 73.87 |
| Hybrid: **CAFE-AD** | **78.16** | **76.04** |

**Table I, 2부: 안전 관련 세부 점수**

| 방법 | Collisions | TTC | Drivable |
|---|---|---|---|
| Log-Replay | 77.02 | 69.85 | 95.96 |
| IDM | 84.38 | 72.43 | 84.19 |
| PDM-Closed | 95.22 | 84.19 | 95.59 |
| UrbanDriver | 63.05 | 56.62 | 72.43 |
| DTPP | 88.6 | 84.93 | 94.12 |
| PlanTF | 89.52 | 83.82 | 91.91 |
| PLUTO (w/o post.) | 87.68 | 81.62 | 94.12 |
| **CAFE-AD (w/o post.)** | 88.6 | 82.35 | 94.85 |
| GameFormer | 92.10 | 82.72 | 91.91 |
| PLUTO | 95.59 | 87.87 | 97.06 |
| **CAFE-AD** | 95.96 | 88.97 | 97.43 |

**Table I, 3부: comfort, progress, speed**

| 방법 | Comfort | Progress | Speed |
|---|---|---|---|
| Log-Replay | 99.26 | 98.48 | 94.12 |
| IDM | 87.87 | 69.6 | 96.52 |
| PDM-Closed | 83.46 | 75.48 | 99.54 |
| UrbanDriver | 99.63 | 79.99 | 79.19 |
| DTPP | 94.12 | 38.26 | 99.28 |
| PlanTF | 83.82 | 65.38 | 97.79 |
| PLUTO (w/o post.) | 86.03 | 64.87 | 97.71 |
| **CAFE-AD (w/o post.)** | 88.6 | 71.64 | 97.43 |
| GameFormer | 91.91 | 68.73 | 98.00 |
| PLUTO | 78.68 | 75.07 | 97.8 |
| **CAFE-AD** | 83.82 | 77.51 | 97.93 |

**Table II: post-processing 없는 PLUTO에서의 모듈 ablation**

| 모듈 | R-score / NR-score | Collisions / Comfort / Progress |
|---|---|---|
| 둘 다 없음 (= PLUTO w/o post.) | 58.74 / 63.24 | 87.68 / 86.03 / 64.87 |
| APT-Encoder만 | 64.24 / 65.2 | 91.36 / 84.56 / 64.01 |
| CSFI만 | 64.95 / 66.73 | 88.79 / 86.03 / 67.0 |
| 둘 다 (= CAFE-AD w/o post.) | 65.25 / 68.84 | 88.6 / 88.6 / 71.64 |

**Table III: 같은 두 모듈을 다른 baseline인 PlanTF에 적용**

| 방법 | R-score / NR-score | Collisions / Comfort / Progress |
|---|---|---|
| PlanTF | 58.76 / 60.53 | 89.52 / 83.82 / 65.38 |
| PlanTF + CAFE-AD | 61.29 / 62.4 | 87.87 / 86.03 / 70.29 |

표를 읽는 법은 다음과 같습니다.

- **대표 결과는 post-processing을 쓴 PLUTO 대비 +2.81(R), +2.17(NR)입니다.** Post-processing이 없으면 +6.51, +5.60입니다. 논문이 네 차이를 모두 적었고 표와 일치합니다.
- **Post-processing이 격차의 절반 이상을 메웁니다.** Post-processing은 PLUTO의 R-score를 16.61, CAFE-AD의 R-score를 12.91 올립니다(우리가 뺀 값). 규칙 기반 단계가 두 모듈이 고치는 것과 같은 실수를 상당수 고쳐 주므로, 이 단계를 켜면 더 좋은 feature가 주는 이득이 줄어듭니다.
- **이득은 Progress에서 나옵니다.** Post-processing이 없을 때 Progress가 64.87에서 71.64로 오르고, 세부 점수 중 변화가 가장 큽니다. 논문은 정지 scenario에 대한 over-fitting이 줄어든 덕분이라고 설명하며, Figure 4와도 맞습니다.
- **각 모듈은 설계한 목적대로 작동합니다.** APT-Encoder만 쓰면 Collisions가 87.68에서 91.36으로 오르고 Progress는 그대로입니다(64.01). CSFI만 쓰면 Progress가 67.0으로 오르고 Collisions는 거의 움직이지 않습니다(88.79).
- **둘의 효과가 단순히 더해지지는 않습니다.** 둘 다 쓰면 Collisions는 88.6으로 APT만 쓸 때(91.36)보다 낮고, Progress는 71.64로 크게 오릅니다. R-score에서는 모듈 하나만으로도 전체 향상 6.51 중 5.5–6.2를 얻습니다. NR-score에서는 덧셈에 더 가깝습니다(각각 +1.96, +3.49이고 함께 쓰면 +5.60).
- **"거의 모든 지표"에는 예외가 있습니다.** Post-processing이 없을 때 Speed는 PLUTO보다 조금 낮습니다(97.43 대 97.71). PlanTF에서는 Progress가 4.91 오르는 동안 Collisions 점수가 **나빠집니다**(89.52 → 87.87). 더 "적극적인" planner는 더 많이 달리고, 그만큼 충돌할 기회도 많이 만납니다.
- **순수 학습 버전은 reactive 방식에서 여전히 규칙 기반 planner에 못 미칩니다.** Post-processing 없는 CAFE-AD는 65.25이고 PDM-Closed는 75.19입니다. Non-reactive 방식에서는 앞섭니다(68.84 대 65.08).
- **원 논문들의 표와 직접 비교하면 안 됩니다.** 여기서는 학습 기반 방법을 모두 10만 frame으로 다시 학습했습니다. PLUTO와 PlanTF는 더 큰 학습 데이터(우리 기억으로는 약 100만 frame)로 발표되었고, 그 논문들에 실린 Test14-Hard 점수는 더 높습니다.
- **시뮬레이션 오류.** PLUTO와 CAFE-AD 모두 benchmark의 약 2%에서 오류가 났습니다. 일부 frame에서 post-processing이 실패했기 때문이고, 저자들은 그 frame에서 순수 학습 출력을 대신 썼습니다.

**실차 검증.** 실제 차량으로 모은 전문가 데이터로 모델을 학습해 자율주행 플랫폼에 올렸고, 모델은 전통적인 최적화 기반 planner에 reference trajectory를 제공합니다. 논문에는 수치가 없고 영상만 있습니다.

## 한계

논문은 한계를 적지 않았습니다. 아래는 우리가 본 한계입니다.

- **Scenario 유형별 결과가 없습니다.** Long tail 대응은 논문의 두 축 중 하나인데 scenario 유형별 점수표가 없습니다. Tail scenario가 좋아졌다는 근거는 전체 점수, Progress 점수, 그리고 Figure 4의 두 사례뿐입니다.
- **단순한 long-tail baseline과 비교하지 않았습니다.** Scenario 유형별 class-balanced sampling이나 loss re-weighting이 가장 먼저 해 볼 만한 방법입니다. 둘 다 실험하지 않았으므로, CSFI의 이득 중 얼마만큼을 re-sampling만으로도 얻을 수 있는지 알 수 없습니다.
- **한 번의 실행이고 분산이 없습니다.** Benchmark의 scenario는 많아야 280개입니다(14 × 20. 표의 숫자 단위는 흔히 쓰이는 272개와 맞고, 이 경우 scenario 하나가 약 0.37점입니다). 2.2–2.8점의 향상은 scenario 몇 개에 해당하고, seed나 신뢰 구간은 보고되지 않았습니다.
- **데이터가 적은 조건만 다룹니다.** 모든 실험이 10만 frame 학습입니다. 데이터가 10배로 늘어 tail이 덜 부족해져도 이득이 유지되는지는 보여 주지 않습니다.
- **Causal confusion의 근거가 사례 하나입니다.** Figure 3은 scenario 하나입니다. Attention 그래프는 그럴듯하지만, attention 가중치가 모델의 결정이 무엇에 의존하는지를 증명하지는 않습니다.
- **Pruning이 모델 자신의 attention을 믿습니다.** Ego의 attention이 혼동되어 있으면 순위도 혼동되어 있고, 버린 token은 돌아오지 않습니다. 논문은 잘못 버린 token을 분석하지 않았고 `π_p`를 바꿔 보지도 않았습니다.
- **빠진 세부 사항이 많습니다.** Encoder layer 수, classifier 구조, scenario class 수, warm-up 길이, 짝이 될 샘플을 고르는 방법, test 때 pruning을 쓰는지 여부, inference 시간이 나와 있지 않습니다. 식 6은 `C_i`의 부호가 있는 값에 threshold를 적용하는데, 절댓값을 취하는지는 적혀 있지 않습니다.
- **Ablation이 post-processing 없는 경우에만 있습니다.** 이득이 가장 큰 조건입니다. `π_o` 주기에 대한 ablation도 없습니다.
- **실차 주장에는 측정값이 없습니다.**

## 궁금할 만한 질문

**Q. CAFE-AD 중 test 때도 돌아가는 부분이 있나요, 아니면 전부 학습용 기법인가요?**
Interpolation은 학습 전용입니다. Augmentation이고 scenario label과 두 번째 샘플이 필요하기 때문입니다. Pruning에 대해서는 논문이 분명히 밝히지 않습니다. 초록은 "학습 중" 노이즈 정보를 줄인다고 쓰지만, 사례 분석은 test 때의 행동을 APT-Encoder 덕분이라고 하므로, 우리는 encoder가 test 때도 pruning한다고 해석합니다. 그렇다면 뒤쪽 layer가 처리할 token이 줄어 inference도 조금 가벼워집니다. 다만 논문에 시간 측정은 없습니다.

**Q. Ego까지의 거리가 아니라 왜 attention으로 순위를 매기나요?**
거리는 Figure 1(a)가 경고하는 바로 그 단서입니다. 가장 가까운 차가 늘 중요한 차는 아닙니다. Attention은 planning loss로 end-to-end 학습되므로, 목표 차로의 먼 차량을 중앙선 건너편의 가까운 차량보다 높게 평가할 수 있습니다. 대신 순위의 품질이 network가 그 시점에 장면을 이해하는 수준을 넘지 못합니다.

**Q. 혼동된 것이 network의 attention인데, 무엇을 버릴지를 왜 그 attention에 맡기나요?**
논문은 이 질문을 직접 다루지 않습니다. 우리의 해석은 이렇습니다. Pruning은 약하고(한 번에 10%) network는 pruning이 들어간 상태로 학습됩니다. 어떤 token을 버려서 전문가의 trajectory를 재현하기 어려워지면 loss가 attention을 그 token 쪽으로 밀어 줍니다. Pruning은 "조금만 본다"를 "완전히 잃는다"로 바꾸므로, 학습 중 attention의 실수가 비싸지고 그만큼 attention이 날카로워집니다. Figure 3의 사례 하나는 이 설명과 맞지만 증명은 아닙니다.

**Q. CSFI는 일반적인 mixup과 무엇이 다른가요?**
세 가지가 다릅니다. 입력이 아니라 hidden feature를 섞습니다. Scenario classifier가 scenario-relevant라고 표시한 channel만 섞고 generic channel은 그대로 둡니다. 그리고 dominant scenario 유형의 샘플에만 적용합니다. 일반적인 mixup은 두 label도 함께 섞는데, 이 논문은 정답 trajectory를 섞는다는 말이 없습니다. 서로 무관한 두 장면의 trajectory를 섞는 것은 애초에 의미가 없기도 합니다.

**Q. 모든 scenario 유형이 같은 빈도가 되도록 데이터를 re-sampling하면 되지 않나요?**
논문은 시도하지 않았습니다. Re-sampling은 몇 개 안 되는 tail frame을 여러 번 반복해서 보여 주므로 그것을 외울 위험이 있고, dominant 유형에서는 서로 다른 frame을 덜 보게 됩니다. CSFI는 반대 방향입니다. 데이터를 모두 쓰면서 dominant 샘플을 그 유형으로 알아보기 어렵게 만듭니다. 여기서 어느 쪽이 더 나은지는 비교 실험이 없어서 알 수 없습니다.

**Q. 성능 향상은 실제로 어디서 오나요?**
대부분 더 많이 주행하는 데서 옵니다. Post-processing이 없을 때 Progress가 6.77점 오르고, 이만큼 움직이는 세부 점수는 Progress뿐입니다. Collisions와 TTC는 1점 안팎 움직입니다. Ablation을 보면 Progress 향상은 CSFI, 그리고 두 모듈의 조합과 연결됩니다.

**Q. 재현하려면 무엇이 필요한가요?**
PLUTO 코드, scenario 유형 label과 시뮬레이터가 포함된 nuPlan 데이터셋, 그리고 10만 frame을 25 epoch 학습할 중급 GPU 4개 정도입니다. 두 모듈은 작습니다. Ego attention 행에 대한 top-k 선택, channel 점수를 구하기 위해 backward를 한 번 하는 작은 classifier head, 그리고 mask를 씌운 섞기입니다. 저자들은 GitHub 링크에 코드와 PLUTO 수정 사항을 공개하겠다고 했습니다.

## 실전 관점

**주차 스택에서의 위치.** 주차 스택에서 nuPlan 방식의 imitation planner를 돌리는 경우는 드뭅니다. 하지만 sampling-based planner에 어디를 sampling할지 알려 주는 network는 학습할 수 있습니다. LA3T\*(T-ASE 2025)의 learned sampler가 그런 예입니다. 이런 network라면 두 가지 병이 모두 생길 수 있습니다. 주차 데이터셋은 몇 가지 배치(뻥 뚫린 통로, 직각 주차 칸)가 대부분을 차지하기 쉽고 어려운 배치(막다른 통로, 기둥 사이의 칸, 여러 번 꺾는 기동)는 드뭅니다. 그런데 learned sampling이 효과를 내야 하는 곳이 바로 이 어려운 배치입니다. 또 모든 장애물을 입력으로 받는 network는 기동을 막는 장애물이 아니라 가장 가까운 장애물에 반응하도록 학습될 수 있습니다. LA3T\*에서는 예측이 틀려도 안전보다는 주로 planning 시간에서 손해를 봅니다. Planner가 충돌 검사를 계속하고, network의 confidence가 낮으면 adaptive biasing ratio가 learned sample의 비중을 낮추기 때문입니다. 그래서 이런 환경은 feature 기법을 위험 부담 없이 시험해 보기 좋습니다.

**실제 차에서 문제가 될 부분.**

- **Scenario label.** CSFI는 샘플마다 유형 label이 필요합니다. nuPlan에는 들어 있지만 주차 데이터셋에서는 직접 정의해야 합니다(주차 칸 종류, 통로 폭 등급, 전진 또는 후진 진입, 해에 들어 있는 방향 전환 횟수).
- **Token 입력.** Pruning은 물체마다 token이 하나씩 있는 벡터화된 장면을 가정합니다. Occupancy grid나 AVM 영상을 읽는 network에는 순위를 매길 물체 token이 없습니다. Patch token에 같은 방식으로 순위를 매길 수는 있지만 그것은 별개의 실험입니다.
- **정적 구조물의 pruning.** 주차장에서 후진 기동 중에 중요한 장애물은 차 뒤나 옆에 있는 경우가 많고, 마지막 몇 미터 전까지는 중요해 보이지 않습니다. Pruning된 기둥은 network에 보이지 않습니다. Sampling-based planner에 있는 명시적인 충돌 검사가 뒤에서 안전장치 역할을 합니다.
- **"Progress"의 의미.** 여기서 얻은 이득은 대부분 "멈춰 서 있지 말라"입니다. 주차장에서는 기다리는 것이 옳은 경우가 많습니다. 도로 데이터의 정지 편향에 맞춘 처방이 주차장에서는 반대 방향으로 작용할 수 있습니다.

**일주일 안에 해 볼 실험.** 주차용 learned sampler 하나의 학습 데이터를 가져와 문제마다 scenario 유형 label을 붙이고 히스토그램을 그립니다. 주차 버전의 Figure 1(b)입니다. 그다음 network의 latent feature에 CSFI를 넣습니다(classifier head, gradient × feature 분할, dominant 유형에 대한 섞기. 100줄이 채 안 됩니다). 학습에 쓰지 않은 문제에서 **유형별로** 세 버전을 비교합니다. Baseline, class-balanced re-sampling, CSFI입니다. 드문 유형의 planning 시간과 성공률을 따로 보고합니다. 이 논문에 없는 유형별 표가 바로 이것입니다.

**논문 아이디어.** "좁은 공간 planning을 위한 long-tail 대응 learned sampling"입니다. LA3T\*의 adaptive biasing ratio는 learned sampler를 얼마나 믿는지를 문제마다 알려 주는 척도입니다. 드문 배치에서 confidence가 체계적으로 낮게 나온다면, feature 공간 augmentation으로 그 부분의 confidence를 올리고 이를 유형별 결과와 단순 re-sampling 대비 비교로 보여 주는 연구가 깔끔한 기여가 될 수 있습니다. 이 논문의 평가가 비워 둔 자리이기도 합니다.

## 용어 정리

- **Causal confusion**: network가 데이터에서 전문가의 행동과 상관은 있지만 그 원인은 아닌 단서에 의존하는 현상.
- **Long-tail distribution**: 몇 가지 scenario 유형이 데이터의 대부분을 차지하고 많은 유형은 드문 분포.
- **Token**: 장면의 요소 하나(ego, agent 하나, map polyline 하나, 정적 장애물 하나)를 나타내는 벡터.
- **APT-Encoder (Adaptive Pruning Transformer Encoder)**: ego token이 가장 적게 attention하는 token을 layer 두 개마다 제거하는 encoder.
- **Scenario-relevant / scenario-generic feature**: scenario classifier가 의존하는 feature channel과, scenario 유형에 상관없이 공유되는 나머지 channel.
- **CSFI (Cross-Scenario Feature Interpolation)**: dominant 유형 샘플의 scenario-relevant channel을 다른 유형 샘플의 것과 섞는 기법.
- **R-score / NR-score**: 주변 agent가 규칙에 따라 반응하는(reactive) 경우와 로그를 재생하는(non-reactive) 경우의 nuPlan closed-loop 점수.
- **Test14-Hard**: 규칙 기반 planner인 PDM-Closed가 가장 못한 scenario를 유형별로 20개씩 모은 nuPlan benchmark.
- **Post-processing ("hybrid")**: network의 후보 trajectory를 주행 전에 시뮬레이션하고 점수를 다시 매기는 규칙 기반 단계.
