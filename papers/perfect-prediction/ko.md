> **TL;DR** 저자들은 prediction과 planning을 긴밀하게 결합한 planner들에게 다른 도로 이용자의 **실제** 미래 움직임을 그대로 넣어 줍니다. 그래도 planning은 좋아지지 않고, 어려운 장면에서는 오히려 나빠집니다. 이어서 진짜 병목은 후보 trajectory, 즉 "proposal" 집합이라는 것을 보입니다. Diffusion을 포함한 학습 기반 planner가 내놓는 후보는 단순한 차선 추종 규칙으로 만든 후보보다 못합니다. 이 규칙 기반 후보에 경로 위 다른 차선으로 가는 spline 기반 proposal을 더하면 interPlan 점수가 41.88에서 63.66으로 오릅니다.

| 한눈에 보기 | |
|---|---|
| **과제** | Prediction과 planning을 결합한 주행 planner의 성능을 실제로 제한하는 것이 무엇인지 찾고, 그 부분을 고칩니다 |
| **입력 → 출력** | 제안하는 SPDM planner 기준으로 ego 상태, 경로 차선, 다른 agent → 규칙 기반 proposal 15–60개 중에서 고른 trajectory 하나 |
| **핵심 아이디어** | 통제된 교체 실험 두 가지(prediction, 그다음 proposal 생성기)로 proposal이 병목임을 보이고, 경로 위 다른 차선의 proposal을 추가해 대부분 해결합니다 |
| **실험 환경** | nuPlan closed-loop 시뮬레이션. Val14(평범한 시나리오 1,118개)와 interPlan(long-tail 시나리오 80개) |
| **대표 결과** | 완벽한 prediction은 Val14에서 1점 정도를 더할 뿐이고 interPlan 점수는 모두 낮춥니다. SPDM은 interPlan을 41.88에서 63.66으로 올립니다 |
| **코드** | 언급이 없습니다. 논문에 링크가 없습니다 |

## 왜 이 논문인가

Ego 차량이 교차로에서 회전하는데 보행자가 길을 건너고 있다고 해 봅시다. 보행자가 어디로 걸어갈지 planner가 정확히 안다면 부딪힐 일은 없을 것 같습니다. 그런데 Figure 1의 최신 planner는 바로 그 정보를 받고도 보행자 쪽으로 계획을 세웁니다. 자신의 부정확한 예측을 쓸 때는 우연히 무사히 지나갑니다.

![Figure 1. nuPlan Val14의 교차로 장면이고 reactive 시뮬레이션입니다. 왼쪽과 오른쪽은 같은 주행의 두 시점입니다. 빨간색은 DTPP planner의 plan, 파란색은 보행자(작은 사각형)의 예측된 움직임입니다. (a) 보행자의 실제 미래를 받았는데도 DTPP는 충돌하는 plan을 냅니다. (b) 부정확한 자체 prediction을 쓰면 보행자를 피합니다. (논문 그림)](fig1.jpg)

Figure 1에서는 파란 띠를 비교해 보면 됩니다. 윗줄의 파란 띠는 짧고 곧습니다. 보행자가 실제로 가는 길이고, 빨간 plan이 그 위를 그대로 지나갑니다. 아랫줄의 파란 띠는 더 길고 흔들립니다(논문은 이 prediction을 노이즈가 많고 부정확하다고 표현합니다). 그런데도 빨간 plan은 보행자에 닿지 않습니다. Planner가 파란 띠를 우리가 기대하는 방식으로 "읽고" 있지 않다는 뜻입니다.

최근 연구 상당수는 prediction (예측)이 좋아지면 planning도 좋아진다고 가정하고, "integrated prediction and planning" (IPP) 시스템을 점점 더 긴밀하게 만듭니다. 이 논문은 거의 아무도 하지 않던 실험을 합니다. Planner에게 미래를 통째로 알려 주고 어떤 일이 생기는지 보는 것입니다.

주차 planner에 중요한 이유는 "어디를 sampling할지 학습한다"는 생각의 전제를 시험하기 때문입니다. 병목이 후보의 품질과 다양성이라면 투자할 곳은 proposal 분포입니다. Committed trajectory distribution planner(IROS 2023) 같은 learned-sampling 주차 planner가 바로 그 판단 위에 서 있었고, 이 논문은 대규모 주행 benchmark에서 그 판단을 뒷받침하는 독립적인 근거를 내놓습니다. 다만 흘려들으면 안 되는 단서가 하나 붙어 있습니다.

## 먼저 알아둘 것

- **Prediction과 planning.** Prediction은 **다른** agent가 어디로 갈지 예측하고, planning은 **ego**가 어디로 갈지 정합니다. 고전적인 스택은 둘을 차례로 실행합니다. IPP 방법은 둘이 서로 영향을 주게 만듭니다. Ego의 의도에 따라 예측이 달라지고, 예측에 따라 ego의 plan이 달라집니다.
- **만들고 나서 채점하기.** 많은 planner가 먼저 ego의 후보 trajectory, 즉 **proposal**을 몇 개 만들고, **scorer**가 각 후보를 충돌, 진행, 승차감 등으로 채점한 뒤 가장 좋은 것을 실행합니다. Scorer는 생성기가 내놓은 것 중에서만 고를 수 있습니다.
- **nuPlan closed-loop 시뮬레이션.** 실제 주행 로그를 재생한 환경에서 planner가 직접 운전합니다. Planner의 출력이 차를 움직이므로 자기 오차가 자기에게 되돌아옵니다. **Non-reactive (NR)** 모드에서는 ego가 무엇을 하든 다른 차들이 로그대로 움직입니다. **Reactive (R)** 모드에서는 다른 차들이 IDM을 따르며 ego에 반응합니다. **Open-loop**(OL)은 이와 다릅니다. Planner의 출력을 사람의 주행과 비교만 하고 실행하지는 않습니다.
- **nuPlan 점수.** 시나리오마다 0–100점 하나를 매기고 시나리오 전체에 대해 평균합니다. 충돌, time-to-collision, 진행, 제한 속도 준수, 승차감, 주행 가능 영역 유지, 주행 방향 준수의 세부 점수를 합친 것입니다. 일부는 곱하는 항으로 작동합니다(Figure 4의 범례가 "multiplier metrics"라고 부르는 것들입니다). 그중 하나에서 실패하면 그 시나리오의 점수 전체가 무너집니다. interPlan은 여기에 목표 쪽으로의 차선 변경 세부 점수를 더합니다.
- **IDM과 PDM-Closed.** IDM (Intelligent Driver Model)은 목표 속도를 향해 가속하되 앞차와 안전거리를 유지하는 단순한 추종 규칙입니다. PDM-Closed는 IDM을 바탕으로 한 규칙 기반 planner입니다. 차선을 따라가는 IDM proposal 15개를 만들고, 다른 agent는 등속으로 움직인다고 가정한 뒤, nuPlan 지표와 거의 같은 점수로 하나를 고릅니다.
- **Val14와 interPlan.** Val14는 대체로 평범한 장면 1,118개이고 상당수는 차선만 따라가도 풀립니다. interPlan은 사람이 직접 수정해 만든 long-tail 장면 80개입니다. 주차된 차를 비켜 가기, 무단횡단 보행자, 혼잡한 도로에서의 차선 변경 같은 상황이 들어 있습니다.

## 문제

IPP 논문들은 한 가지 가설을 공유합니다. 모든 agent의 미래를 함께 추론하는 planner가 상호작용을 더 잘 다루고, 따라서 prediction이 정확할수록 plan도 좋아진다는 것입니다. 하지만 planner가 prediction을 실제로 얼마나 활용하는지는 아무도 확인하지 않았습니다.

| IPP planner | Prediction과 planning을 결합하는 방식 |
|---|---|
| DTPP | 규칙 기반 proposal로 ego trajectory의 tree를 키웁니다. Transformer가 **ego의 가지마다 조건을 걸어** 다른 agent를 예측하고, inverse RL로 학습한 비용 함수가 가지의 순위를 매깁니다. 확장은 두 단계입니다. |
| GameFormer | Level-k 게임으로 봅니다. Transformer decoder들이 ego를 포함한 모든 agent의 미래를 세 단계의 상호작용 level에 걸쳐 다듬습니다. |
| DIPP | Network가 다른 agent의 미래와 ego의 초기 plan을 예측하고, 미분 가능한 optimizer가 제한 속도, 승차감, 교통 규칙, 안전 비용에 맞춰 plan을 다듬습니다. |
| GameFormer + DIPP | GameFormer의 3-level prediction을 DIPP optimizer에 넣습니다. |

저자들은 불만을 하나 더 제기합니다. 흔히 쓰는 benchmark(Test14, Val14)는 정적이거나 단순한 장면에 치우쳐 있어서, IPP 방법들이 상호작용이 거의 중요하지 않은 곳에서 주로 평가받는다는 것입니다.

논문의 질문은 두 가지입니다.

1. 이 planner들은 prediction을 실제로 활용하는가? 활용한다면 완벽한 prediction은 도움이 되어야 합니다.
2. Prediction이 한계가 아니라면 무엇이 한계인가? 저자들은 **proposal 생성기**를 의심합니다.

## 핵심 아이디어

통제된 교체 실험 두 가지를 하고, 그 결과를 바탕으로 한 가지를 고칩니다.

- **Planner는 그대로 두고 prediction만 바꿉니다.** 학습된 prediction, 완벽한 prediction, prediction 없음을 비교합니다.
- **Scorer는 그대로 두고 proposal 생성기만 바꿉니다.** 학습 기반 planner마다 proposal 15개를 뽑아 같은 PDM 점수 함수에 넣고, PDM이 규칙으로 만든 proposal 15개와 비교합니다.
- **Proposal을 고칩니다.** Scorer는 유지하고, 다른 차선으로 가는 값싼 규칙 기반 proposal을 추가합니다(SPDM).

**비유.** 이기는 수를 아예 떠올리지 못하는 체스 기사에게 상대의 다음 수를 알려 줘도 소용이 없습니다. 먼저 더 좋은 후보 수가 판 위에 올라와 있어야 합니다. 미래를 아는 것은 나쁜 후보를 **걸러 내는** 데만 도움이 되고, 좋은 후보를 새로 만들어 주지는 못합니다.

| | 통념 | 이 논문의 결론 |
|---|---|---|
| 병목 | Prediction 정확도 | Proposal 집합 |
| Prediction의 역할 | 긴밀한 결합을 통해 plan을 만들어 감 | 주로 후보에 대한 충돌 검사 |
| 가장 좋은 proposal 생성기 | 학습한 multi-modal 모델 | 필요한 기동을 빠짐없이 담은 규칙 집합 |

## 작동 방식

분석 논문이어서, 여기서 말하는 "파이프라인"은 작은 방법 하나로 마무리되는 일련의 실험입니다.

```flow
1. Planner 선정 | DTPP, GameFormer, DIPP, GameFormer + DIPP. 규칙 기반 PDM-Closed를 baseline으로 둡니다.
2. Prediction 교체 | 가장 가까운 agent 10개에 대해 학습된 것, 완벽한 것, 없음으로 바꾸고 Val14와 interPlan에서 채점합니다.
3. Proposal 생성기 교체 | 학습 기반 planner마다 proposal 15개를 뽑고, 모두 같은 PDM scorer로 순위를 매깁니다.
4. Proposal 개수 실험 | PDM 자체 proposal을 1개부터 15개까지 바꿔 가며 점수가 어디서 멈추는지 봅니다.
5. SPDM proposal 추가 | 경로 위 모든 차선에 3차 속도 곡선을 쓴 trajectory를 만들고 같은 방식으로 추종시켜 채점합니다.
```

### 1단계: Planner 선정

2단계의 교체 실험을 이해하려면 각 planner가 prediction을 **어디에서** 쓰는지 알아야 합니다. 세 방법 모두 출발은 같습니다. Transformer encoder가 agent들의 과거 움직임과 지도를 scene context C로 바꿉니다. 그 뒤가 다릅니다.

**DTPP (Differentiable Tree Policy Planning).** Ego trajectory의 tree를 단계별로 키웁니다. 단계 k마다 다음을 수행합니다.

```
E(k) = 지금까지의 ego 가지들. 각각을 규칙 기반 proposal로 확장
Y(k) = Dec(C, E(k))          다른 agent의 미래 예측. ego 가지마다 한 벌씩
s    = c(E(k), Y(k))         학습한 비용 함수가 가지마다 점수를 매기고, 좋은 가지를 다시 확장
```

말로 풀면 "내가 이렇게 하면"이라는 가정마다 network가 다른 agent들의 반응을 예측하고, inverse reinforcement learning (역강화학습)으로 학습한 비용 함수가 어느 가지를 남길지 정합니다. 단계는 두 번입니다. Prediction Y가 학습한 비용 함수에 곧바로 들어가므로 넷 중 결합이 가장 긴밀합니다.

**GameFormer.** Decoder를 여러 층 쌓아 "level-k" 게임을 합니다.

```
Y(0) = Dec0(C)                  level 0: scene context만으로 ego를 포함한 모두의 미래를 예측
Y(k) = Deck(C, Y(k−1))          level k: 다른 agent의 level k−1 미래를 보고 각 agent를 다시 예측
```

말로 풀면 먼저 모두가 어떻게 움직일지 추측하고, 그 추측에 모두가 반응하게 하는 과정을 세 번 반복합니다. 각 agent는 자기 trajectory는 가린 채 다른 agent들의 trajectory에 attention을 겁니다. 마지막에 나온 ego의 trajectory가 plan입니다.

**DIPP (Differentiable Integrated Prediction and Planning).** Network가 다른 agent의 미래와 ego의 첫 plan을 예측하고, 그다음 optimizer가 plan을 개선합니다.

```
u* = argmin_u  ½ · Σᵢ ‖ ωᵢ · cᵢ(u, Y) ‖²
```

u는 제어 입력의 순서이고, cᵢ는 비용 항(제한 속도, 승차감, 교통 규칙, 그리고 충돌 회피와 다른 차량과의 거리로 재는 안전), ωᵢ는 그 가중치, Y는 다른 agent의 예측된 움직임입니다. 말로 풀면 prediction을 고정해 둔 채, 가중 비용이 가장 작아질 때까지 제어 입력을 조금씩 고칩니다. 이 논문에서는 prediction과 초기 plan을 상호작용 level이 0인 GameFormer에서 가져옵니다(원래 DIPP와 다른 점입니다). "GameFormer + DIPP"는 같은 optimizer 앞에 3-level GameFormer 전체를 둔 것입니다.

**PDM-Closed**는 baseline입니다. Prediction을 고전적인 순차 방식으로 씁니다. 먼저 예측하고(등속 가정), 그 예측을 놓고 계획합니다.

### 2단계: Prediction 교체

**입력.** 학습이 끝난 planner이고, 아무것도 바꾸지 않습니다.

**하는 일.** Prediction은 ego에서 가장 가까운 agent Nₐ = 10개의 미래 x, y 위치를 담은 tensor Y입니다. 여기에 세 가지 버전을 넣습니다.

| 조건 | Planner가 받는 것 |
|---|---|
| 학습 / 규칙 기반 | 각 방법이 원래 쓰는 prediction (Y = Ŷ) |
| 완벽 | NR과 open-loop에서는 로그에 기록된 미래. Reactive에서는 ego의 plan에 IDM agent가 실제로 반응한 결과. 보행자는 IDM으로 시뮬레이션하지 않으므로 로그의 미래를 씁니다. |
| 없음 | 모든 미래를 0으로 채움 (Y = 0) |

교체는 각 모델이 prediction을 사용하는 지점에서 합니다. DTPP는 tree의 모든 단계에서, GameFormer는 모든 decoder에서, DIPP는 refinement 직전에 바꿉니다.

**출력.** 같은 planner가 세 가지 정보 조건에서 받은 nuPlan 점수입니다.

**이유.** 질문 하나만 떼어 내 볼 수 있습니다. Planner가 정말로 다른 agent의 미래를 놓고 추론한다면 "완벽"이 "학습"보다 좋아야 하고, "학습"이 "없음"보다 좋아야 합니다. 순서가 이와 다르면 planner가 그 정보를 의도대로 쓰고 있지 않다는 뜻입니다. Reactive 모드의 "완벽"은 한 번 더 짚어 둘 만합니다. 다른 agent의 미래가 ego의 행동에 따라 달라지므로, 실제 미래란 "주어진 plan에 대해 agent들이 실제로 보이는 반응"입니다. PDM-Closed는 reactive 모드에서 이렇게 시험할 수 없습니다. Plan을 세우기 **전에** 예측이 필요하기 때문이고, 표에서 해당 칸이 비어 있는 이유입니다.

### 3단계: Proposal 생성기 교체

**입력.** 학습 기반 planner 일곱 개이고, ego trajectory 생성기로만 씁니다.

**하는 일.** 각각에게 ego proposal Nₚ = 15개를 내게 하고, 모두에게 같은 PDM scorer가 하나를 고릅니다. 모델마다 서로 다른 trajectory 15개를 얻으려면 손을 조금 봐야 합니다.

| 생성기 | Proposal 15개를 얻는 방법 |
|---|---|
| GameFormer, GC-PGP | 출력 mode를 15개로 늘려 다시 학습 |
| GameFormer + DIPP | 표에 15개로 나와 있지만 어떻게 만드는지는 논문에 설명이 없습니다 |
| Diffusion Planner | 다양성을 높이려고 temperature 1.5로 sampling |
| AR GameFormer | Trajectory를 token으로 다루는 autoregressive 버전의 GameFormer이고 nucleus sampling을 씁니다 |
| Diffusion-ES\* | 원래 방법. 초기 집합으로 PDM의 proposal을 씁니다 |
| Diffusion-ES | 공정한 비교를 위해 PDM proposal을 뺀 버전 |

이 모델들은 모두 motion forecasting 목적 함수로 imitation learning (모방 학습)을 한 것입니다.

**출력.** Scorer를 고정한 상태에서 생성기마다 얻은 점수입니다.

**이유.** 이제 점수의 차이는 후보의 차이일 뿐입니다. Figure 2는 어려운 장면 하나에서 그 후보들이 어떻게 생겼는지 보여 줍니다.

![Figure 2. Ego(오른쪽 아래 빨간 상자)가 목표 차선(왼쪽의 초록 점선)까지 차선을 여러 번 바꿔야 하는 장면에서 뽑은 ego proposal 15개(빨간색, 끝점은 점). (a)–(d) GameFormer, Diffusion Planner, GC-PGP, autoregressive GameFormer는 모두 현재 차선에 머물고 속도만 다릅니다. (e) SPDM만 왼쪽 차선으로 한 칸 옮기는 후보를 함께 내놓습니다. (논문 그림)](fig2.jpg)

Figure 2에서는 점이 아니라 서로 다른 빨간 선의 개수를 세어 보아야 합니다. (a)부터 (d)까지는 선이 하나입니다. Proposal 15개가 얼마나 멀리 가는지만 다릅니다. 모방하도록 학습한 모델의 전형적인 실패입니다. Sampling이나 mode 추가로 얻는 "다양성"이 속도의 다양성으로 나타납니다. 데이터 대부분이 차선을 유지하는 주행이기 때문입니다. (패널 (d)와 (e)를 확대한 그림은 "예시로 따라가기"에 있습니다.)

### 4단계: Proposal 개수 실험

새로운 종류의 proposal을 추가하기 전에, 저자들은 **같은 종류를 더 늘리는 것**이 도움이 되는지 확인합니다. PDM의 proposal 15개를 단계적으로 줄여 봅니다.

![Figure 5, 패널 (a). PDM의 proposal 개수에 따른 점수. 위쪽 곡선들은 Val14의 reactive(초록)와 non-reactive(주황)이고, 세로축이 중간에 끊겨 있다는 점에 유의하세요. 아래쪽 곡선은 interPlan입니다. 셋 모두 6개 부근에서 더 오르지 않습니다. (논문 그림)](fig3.jpg)

Figure 5a에서 읽은 값입니다(근삿값). interPlan 점수는 proposal 1–2개일 때 약 28, 3개일 때 39, 6개부터는 42입니다. Val14는 1개일 때 약 82.5, 3개일 때 88, 6개부터는 92입니다. 결론은 두 가지입니다. 첫째, 속도 변형 몇 개는 큰 차이를 만듭니다(proposal이 하나뿐이면 약 10–14점 낮습니다). 둘째, 6개를 넘으면 곡선이 평평합니다. 차선 추종 변형을 더 늘려도 얻는 것이 없습니다. 모두 같은 기동이기 때문입니다.

### 5단계: SPDM proposal 추가

SPDM (Spline-fitting PDM)은 PDM의 scorer를 그대로 두고 proposal 집합을 넓힙니다. Proposal을 두 단계로 만들고 채점은 한 번에 합니다.

**첫째 단계: PDM의 proposal.** 현재 차선 중심선을 따라 IDM으로 주행합니다. 목표 속도는 제한 속도의 20, 40, 60, 80, 100%이고 횡방향 offset은 −1, 0, +1 m이므로 5 × 3 = 15개입니다.

**둘째 단계: 경로 위 모든 차선의 proposal.** 현재 차선뿐 아니라 목표까지의 경로에 속한 모든 차선("route lane")을 꺼내고, 차선마다 같은 다섯 가지 목표 속도로 proposal을 만듭니다. 각 proposal의 시간에 따른 속도는 3차 다항식입니다.

```
v(t) = c0 + c1·t + c2·t² + c3·t³
v(0) = v0          v(T) = v_target
v̇(0) = a0          v̇(T) = 0
```

v0와 a0는 ego의 현재 속도와 가속도, T는 planning horizon, v_target은 다섯 목표 속도 중 하나입니다. 말로 풀면 차의 지금 상태에서 출발해서, 목표 속도에 도달할 때는 가속도가 0이 되도록 부드럽게 이어 주는 곡선입니다. 조건 네 개가 계수 네 개를 결정하고, 풀어 보면(우리가 직접 푼 식입니다) 다음과 같습니다.

```
c0 = v0        c1 = a0
c2 = (3·(v_target − v0) − 2·a0·T) / T²
c3 = (a0·T − 2·(v_target − v0)) / T³
```

Proposal 하나를 만드는 데 곱셈 몇 번이면 됩니다. 논문은 이 식이 "속도와 가속도 모두에서 부드러운 전환을 보장"하고 trajectory가 "한 차선에 묶이지 않는다"고 말합니다. T의 값과, 옆 차선으로 넘어가는 횡방향 경로의 형태는 나와 있지 않습니다.

**추종과 채점.** 두 단계의 proposal을 합칩니다. 그다음 각각을 kinematic bicycle model 위에서 LQR controller로 추종시킵니다. 따라서 채점 대상은 원래의 proposal이 아니라 차가 실제로 따라갈 수 있는 trajectory입니다. PDM 점수는 다른 agent에 대한 예측을 써서 time-to-collision, 충돌, 진행, 승차감, 주행 가능 영역, 주행 방향을 확인합니다. 점수가 가장 높은 proposal이 plan이 됩니다.

SPDM이 **하지 않는** 일도 눈여겨볼 만합니다. Proposal을 prediction에 맞춰 조정하지 않습니다. Prediction은 scorer 안에서 충돌 검사에만 쓰입니다. 반면 PDM의 IDM proposal은 예측된 앞차에 따라 달라집니다. 저자들은 이것으로 실행 시간을 설명합니다. Proposal이 적을 때는 SPDM이 PDM-Closed보다 조금 더 걸리고(이웃 차선을 처리해야 합니다), 많을 때는 비슷해집니다(추가 proposal을 prediction과 무관하게 만들기 때문입니다).

## 예시로 따라가기

**1부. SPDM 속도 곡선 하나.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. Ego가 가속도 0, 속도 5 m/s로 달리고 있고 제한 속도는 10 m/s이며 horizon은 T = 8 s로 잡습니다. 목표 속도 100%에 대해 위 식을 쓰면 c0 = 5, c1 = 0, c2 = 15/64 ≈ 0.234, c3 = −10/512 ≈ −0.0195가 나옵니다.

| 시각 | 속도 | 가속도 |
|---|---|---|
| 0 s | 5.0 m/s | 0 |
| 2 s | 5.8 m/s | 0.70 m/s² |
| 4 s | 7.5 m/s | 0.94 m/s² (최대) |
| 6 s | 9.2 m/s | 0.70 m/s² |
| 8 s | 10.0 m/s | 0 |

가속도가 올라갔다가 가운데에서 최대가 되고 다시 0으로 돌아옵니다. 속도는 S자 곡선이 됩니다. 같은 계산을 20, 40, 60, 80% 목표 속도와 경로 위 각 차선에 대해 반복합니다. 경로에 차선이 세 개 있다면 PDM의 15개에 새 proposal 15개가 더해집니다. 어떤 것은 옆 차선으로 천천히, 어떤 것은 빠르게 넘어가고, 옆 차와 부딪힐 후보는 scorer가 버립니다.

**2부. Figure 2의 장면.** Ego는 가장 오른쪽 차선에 있고 목표 차선은 왼쪽으로 여러 차선 떨어져 있으며 주변은 차로 가득합니다.

![Figure 2의 패널 (d)와 (e)를 확대한 그림. 왼쪽: autoregressive GameFormer의 proposal 15개가 모두 ego(빨간 상자) 앞으로 뻗은 직선 하나 위에 있습니다. 오른쪽: SPDM에는 같은 직선에 더해, 출발하자마자 왼쪽 차선으로 한 칸 옮기는 둘째 선이 있습니다. 파란 상자는 다른 차량이고, 맨 왼쪽의 초록 점선이 목표 차선입니다. (논문 그림)](fig6.jpg)

| 생성기 | Proposal 15개의 모습 | 결과 |
|---|---|---|
| GameFormer | 앞으로 뻗은 짧은 선 하나 | 고를 것이 없습니다 |
| Diffusion Planner, GC-PGP | 속도만 다른 직진 | Scorer는 "틀린 차선에서 얼마나 빨리 갈지"만 고를 수 있습니다 |
| AR GameFormer | 길게 뻗은 직진 | 위와 같습니다 |
| SPDM | 직진, 그리고 왼쪽 차선으로의 이동 | 간격이 안전해지는 순간 차선 변경을 시작할 수 있습니다 |

확대한 그림의 오른쪽 패널에서 ego에서 나오는 둘째 빨간 선을 따라가 봅시다. 곧바로 왼쪽으로 꺾인 뒤 옆 차선을 따라 곧게 올라갑니다. 차이는 이 선 하나가 전부입니다. Prediction이 아무리 정확해도 앞의 네 생성기가 차선을 바꾸게 만들 수는 없습니다. 그 기동이 후보 집합에 아예 없기 때문입니다. SPDM도 여기서는 한 차선만 가까워질 뿐 목표 차선까지 한 번에 가지는 않습니다. 다음 차선 변경은 이후의 planning 주기에서 나와야 합니다.

**3부. 세 조건에서의 planner 하나.** 아래 결과에서 interPlan의 DTPP를 봅시다. 자체 prediction으로는 37.27점입니다. Prediction을 없애면 21.72로 떨어지므로 prediction에 의존하는 것은 분명합니다. 실제 미래를 주면 25.12점입니다. "prediction 없음"보다 조금 높을 뿐이고 자체 예측을 쓸 때보다 12점 낮습니다. 정보는 좋아졌는데 주행은 나빠졌습니다.

## 결과

**실험 구성.** 지표는 nuPlan closed-loop 점수(0–100, 높을수록 좋음)입니다. Val14는 non-reactive와 reactive 두 가지(NR / R)를, interPlan은 reactive만 보고합니다. 논문의 Table I에는 Val14의 open-loop 열도 있습니다.

**실험 1: prediction 교체 (Val14 NR / R).**

| Planner | 학습 | 완벽 | 없음 |
|---|---|---|---|
| PDM-Closed (등속 가정) | 92.84 / 92.28 | 93.80 / 해당 없음 | 41.07 / 40.33 |
| DTPP | 64.54 / 68.23 | 53.65 / 64.04 | 51.09 / 54.81 |
| GameFormer | 34.99 / 34.98 | 33.92 / 34.82 | 30.24 / 26.71 |
| GameFormer + DIPP | 79.83 / 80.95 | 81.04 / 81.15 | 58.14 / 51.14 |
| DIPP | 73.35 / 77.65 | 74.19 / 79.02 | 49.58 / 56.86 |

**같은 실험, interPlan (R).**

| Planner | 학습 | 완벽 | 없음 |
|---|---|---|---|
| PDM-Closed | 41.88 | 해당 없음 | 30.63 |
| DTPP | 37.27 | 25.12 | 21.72 |
| GameFormer | 4.10 | 3.28 | 3.28 |
| GameFormer + DIPP | 21.26 | 19.00 | 13.19 |
| DIPP | 21.25 | 12.90 | 13.07 |

**같은 실험, Val14 open-loop.**

| Planner | 학습 | 완벽 | 없음 |
|---|---|---|---|
| PDM-Closed | 42.52 | 46.96 | 15.74 |
| DTPP | 67.05 | 32.52 | 56.49 |
| GameFormer | 76.33 | 76.31 | 76.26 |
| GameFormer + DIPP | 80.38 | 81.01 | 80.73 |
| DIPP | 37.21 | 37.67 | 37.25 |

![Figure 3. Reactive 시뮬레이션에서의 세부 점수. 세로축은 학습된 prediction을 썼을 때, 가로축은 완벽한 prediction을 썼을 때입니다. 초록은 Val14, 보라는 interPlan입니다. 대각선 위쪽에 있는 점은 자체 prediction을 쓸 때 더 좋았던 항목입니다. 대부분의 점은 대각선에 붙어 있습니다. (논문 그림)](fig4.jpg)

Figure 3은 각 점수를 세부 점수로 나눈 것입니다. 점이 점선 대각선 위에 있으면 "학습된 prediction과 완벽한 prediction 사이에 차이가 없다"는 뜻입니다. GameFormer와 GameFormer + DIPP는 거의 모든 점이 대각선 위에 있습니다. 눈여겨볼 패널은 DTPP이고, 아래에 확대해 두었습니다.

![Figure 3의 DTPP 패널을 확대한 그림. 두 축 모두 0.45에서 1.05까지입니다. 보라색(interPlan)을 보면 마름모(no collision)와 세모(time to collision)는 대각선 아래에 있습니다. 완벽한 prediction을 쓰면 DTPP가 더 안전해진다는 뜻입니다. 더하기(진행), 네모(승차감), 원(주행 가능 영역)은 대각선 위쪽에 있어서 이 항목들은 나빠집니다. (논문 그림)](fig7.jpg)

확대한 DTPP 패널에서 읽은 값입니다(근삿값, interPlan). 완벽한 prediction을 쓰면 no-collision 세부 점수가 약 0.53에서 0.69로, time-to-collision이 약 0.48에서 0.69로 오릅니다. 하지만 진행은 약 1.0에서 0.84로, 승차감은 0.84에서 0.76으로, 주행 가능 영역은 0.94에서 0.88로 떨어집니다.

숫자를 읽는 법은 다음과 같습니다.

- **Prediction을 없애면 모든 방법이 나빠집니다.** PDM-Closed가 가장 크게 떨어집니다(92.84 → 41.07). Prediction에 정보가 담겨 있는 것은 분명합니다.
- **완벽한 prediction은 Val14에서 많아야 1점 정도를 더하고**(NR 기준 GameFormer + DIPP +1.2, DIPP +0.8, R 기준 DIPP +1.4), **interPlan에서는 모든 방법의 점수를 낮춥니다.** DIPP는 21.25에서 12.90으로 떨어져 prediction이 아예 없을 때(13.07)와 비슷해집니다.
- **DTPP는 뚜렷하게 나빠집니다.** Val14 NR에서 −10.9, Val14 R에서 −4.2, interPlan에서 −12.2입니다. Open-loop 점수는 절반으로 줄고(67.05 → 32.52) "prediction 없음"(56.49)보다도 낮습니다. interPlan에서 완벽한 prediction으로 충돌 관련 세부 점수가 좋아지는 planner는 DTPP뿐이지만, 진행과 승차감에서 더 많이 잃습니다. 우리의 해석은 이렇습니다. DTPP의 학습된 비용 함수가 자체 prediction에 맞춰져 있어서, 실제 미래를 넣으면 지나치게 조심스러워지는 것으로 보입니다. 논문 본문은 Val14에서의 하락을 "marginal"이라고 표현하는데, 이 말은 non-reactive 열보다 reactive 열에 더 잘 맞습니다.
- **Open-loop 열은 누가 prediction을 무시하는지 보여 줍니다.** GameFormer의 open-loop 점수는 무엇을 넣어 주든 76.3이고 DIPP는 37.2–37.7입니다. 이들의 open-loop 출력은 prediction에 거의 좌우되지 않습니다(표를 보고 우리가 해석한 것입니다). GameFormer는 open-loop과 closed-loop이 서로 다른 것을 잰다는 점도 다시 일깨워 줍니다. Open-loop에서는 76점, closed-loop에서는 35점입니다.
- **시뮬레이션 탓은 아닐까요?** 저자들은 non-reactive 설정을 근거로 답합니다. 이 설정은 로그에 기록된 실제 미래를 쓰므로 학습 분포 안의 데이터인데, 여기서도 개선이 없습니다.

**실험 2: 학습 기반 planner를 proposal 생성기로 쓰기 (각 15개, PDM scorer).**

| Proposal 생성기 | Val14 NR / R | interPlan R |
|---|---|---|
| PDM-Closed (규칙 기반) | **92.84 / 92.28** | 41.88 |
| Diffusion-ES\* (PDM proposal에서 출발) | 75.98 / 79.92 | **57.41** |
| Diffusion-ES | 72.77 / 75.80 | 35.18 |
| Diffusion Planner | 91.26 / 91.13 | 25.76 |
| GameFormer + DIPP | 82.98 / 83.39 | 19.09 |
| GC-PGP | 58.40 / 63.82 | 14.55 |
| GameFormer | 42.95 / 40.30 | 3.95 |
| AR GameFormer | 43.46 / 44.22 | 1.02 |

![Figure 4. interPlan의 세부 점수 비교. 세로축은 PDM-Closed, 가로축은 각 학습 기반 proposal 생성기이고 생성기마다 그림이 하나씩 있습니다. 대각선 위쪽의 점은 PDM이 더 좋은 항목입니다. 초록색 점은 "multiplier" 지표, 보라색 점은 "weighted" 지표입니다. (논문 그림)](fig5.jpg)

![Figure 4의 왼쪽 위 두 패널을 확대한 그림. 왼쪽은 Diffusion Planner입니다. 점 세 개(time to collision, 승차감, no collisions)가 x = 0.5, y = 0.9 부근으로 대각선보다 한참 위에 있고, 가는 마름모(진행)와 역삼각형(lane changes to goal)은 대각선 아래에 있습니다. 오른쪽은 PDM proposal을 뺀 Diffusion-ES이고, 승차감(육각형, x ≈ 0.43)만 크게 벗어나 있습니다. (논문 그림)](fig8.jpg)

숫자를 읽는 법은 다음과 같습니다.

- **Diffusion Planner는 Val14에서 PDM과 거의 같지만(91.26 대 92.84) interPlan에서는 무너집니다(25.76).** 어디서 무너지는지는 확대한 Figure 4에서 보입니다(그래프에서 읽은 값입니다). No-collision, time-to-collision, 승차감 세부 점수가 약 0.5로, PDM의 약 0.9에 한참 못 미칩니다. 반면 진행(약 0.93 대 0.81)과 차선 변경(약 0.77 대 0.69) 세부 점수는 PDM보다 **높습니다**. 즉 interPlan 전체로 보면 움직이기는 하는데, 충돌 상황으로 들어가 버립니다. No-collision은 multiplier 지표이므로 이것만으로 점수가 가라앉습니다.
- **Scorer를 붙이면 약한 planner가 나아지기는 하지만 좋아지지는 않습니다.** GameFormer는 mode 15개로 다시 학습하고 PDM이 그중에서 고르게 하면 Val14 NR에서 34.99(자체 plan, 실험 1)에서 42.95로 오르고, GameFormer + DIPP는 79.83에서 82.98로 오릅니다. 둘 다 92.84에는 한참 못 미칩니다.
- **interPlan에서 PDM을 이기는 학습 기반 방법은 PDM의 proposal에서 출발하는 방법 하나뿐입니다.** PDM proposal을 빼면 Diffusion-ES는 57.41에서 35.18로 떨어집니다.
- **논문의 표현은 "전부"가 아니라 "대부분"입니다.** PDM의 proposal이 "대부분의 학습 기반 방법보다 훨씬 낫다"고 말합니다. Val14에서 Diffusion Planner와의 차이는 1.6점 이내입니다.

**실험 3: proposal의 개수와 종류.**

| 생성기 | Proposal 수 | Val14 NR / R | interPlan R |
|---|---|---|---|
| PDM-Closed | 15 | 92.84 / 92.28 | 41.88 |
| PDM-Closed | 60 | 91.21 / 91.26 | 42.96 |
| SPDM | 15 | 92.84 / 92.28 | 42.00 |
| SPDM | 20 | 92.73 / 92.21 | 49.72 |
| SPDM | 25 | 92.45 / 92.04 | 52.77 |
| SPDM | 30 | 92.11 / 91.91 | 59.07 |
| SPDM | 45 | 91.75 / 91.85 | 62.37 |
| SPDM | 60 | 91.49 / 91.60 | **63.66** |

![Figure 5, 패널 (b). Proposal 개수에 따른 실행 시간이고 시나리오 10개의 평균입니다. Diffusion-ES(주황)는 가파르게 늘고, SPDM(파랑)과 PDM-Closed(초록)는 서로 가깝다가 약 500개에서 거의 만납니다. (논문 그림)](fig9.jpg)

숫자를 읽는 법은 다음과 같습니다.

- **같은 종류를 더 늘려도 소용이 없습니다.** PDM은 proposal 6개 정도에서 포화되고(Figure 5a), 60개로 늘려도 42.96입니다. PDM proposal 3개만으로도 학습 기반 planner 대부분보다 점수가 높습니다.
- **종류가 다른 proposal은 효과가 있고, 그 효과는 단계적으로 나타납니다.** 처음 추가한 5개만으로 거의 8점이 오릅니다(42.00 → 49.72). Proposal 60개를 쓴 SPDM은 63.66으로, PDM-Closed보다 52% 높고(논문은 50%로 반올림해 말합니다) Diffusion-ES\*(57.41)도 넘습니다. 이 무렵에는 곡선이 완만해집니다. 45개에서 60개로 늘릴 때는 1.3점 오릅니다.
- **Val14 점수는 proposal을 늘릴수록 1점 정도 내려갑니다**(NR 92.84 → 91.49). Proposal 60개를 쓴 PDM에서도 같은 일이 생깁니다(91.21). 논문은 이 현상을 보고만 하고 설명하지 않습니다.
- **비용은 상대적으로 여전히 낮습니다.** Figure 5b에서 읽으면 proposal 약 60개일 때 PDM-Closed가 약 0.7 s, SPDM이 1.3 s, Diffusion-ES가 2.4 s이고, 약 500개일 때는 각각 약 3.2 s, 3.5 s, 12.3 s입니다. 이 "실행 시간"이 무엇을 잰 것인지(planning 한 번인지 그 이상인지), 어떤 하드웨어인지는 논문에 나와 있지 않습니다. 따라서 믿고 쓸 수 있는 것은 비율뿐입니다.

## 한계

- **어려운 평가 세트가 작습니다.** interPlan은 시나리오가 80개여서 몇 장면만 달라져도 점수가 몇 점씩 움직입니다. 분산도 보고하지 않습니다.
- **Reactive 모드의 "완벽"은 IDM 기준입니다.** 여기서 말하는 실제 미래는 단순한 IDM agent의 반응이고, 사람의 행동이 아니라 시뮬레이터가 만들어 낸 결과입니다.
- **학습된 부분을 다시 학습하지 않았습니다.** DTPP의 비용 함수와 DIPP의 optimizer는 자체 prediction에 맞춰 조정된 것이라, 실제 미래는 이들에게 낯선 입력입니다. 이 논문이 보인 것은 현재의 planner가 더 좋은 prediction을 **활용하지 못한다**는 사실이고, 활용하는 planner를 **만들 수 없다**는 것까지 보인 것은 아닙니다. 저자들은 이 결과를 특정 방법의 설계 탓으로 돌리는 것을 의도적으로 피합니다.
- **Scorer가 평가 지표와 거의 같습니다.** PDM 점수는 nuPlan 점수를 본떠 만든 것이므로, "많이 만들고 PDM으로 고르기"는 평가 지표를 어느 정도 직접 최적화하는 셈입니다. SPDM의 향상도 차선 변경에 점수를 주는 benchmark에서 얻은 것입니다.
- **SPDM에는 차선이 필요합니다.** 경로 차선이 들어 있는 HD map과 전진 주행을 전제로 합니다. Horizon, 차선 변경의 횡방향 형태, 20개나 45개 같은 proposal 수를 차선들에 어떻게 나누는지는 나와 있지 않습니다.
- **쉬운 장면에서는 조금 손해를 봅니다.** Proposal을 늘리면 Val14 점수가 약간 내려갑니다(NR 92.84 → 91.49).
- **표현이 느슨한 곳이 있습니다.** "50%"는 실제로 52%이고, "marginal"이라는 말 뒤에는 DTPP의 Val14 NR 10.9점 하락이 가려져 있습니다.
- **학습 기반 생성기를 원래 설계와 다르게 썼습니다.** 원래 그렇게 만들어지지 않은 모델에서 출력 15개를 억지로 뽑았고(mode를 늘려 재학습, temperature 상향), 15개보다 많은 경우는 시험하지 않았습니다.
- **시뮬레이션뿐이고**, 논문에 코드 링크가 없습니다.

## 궁금할 만한 질문

**Q. 그러면 planning에 prediction은 쓸모없다는 뜻인가요?**
아닙니다. 모든 prediction을 0으로 만들면 어느 planner든 크게 나빠집니다. PDM-Closed는 Val14에서 92.84에서 41.07로 떨어집니다. 이 논문이 보인 것은 그보다 좁은 이야기입니다. 지금의 planner에서는 현재의 학습된 prediction(심지어 등속 가정)을 완벽한 prediction으로 바꿔도 얻는 것이 거의 없습니다. **더 좋은** prediction의 추가 가치는 작고, prediction이 **있다는 것** 자체의 가치는 큽니다.

**Q. 완벽한 prediction이 어떻게 planner를 더 나쁘게 만들 수 있나요?**
논문은 메커니즘을 제시하지 않고, 개별 설계를 탓하는 것은 피한다고 밝힙니다. 우리의 해석은 이렇습니다. Prediction 뒤에 오는 학습된 부분(DTPP의 비용 함수, DIPP의 optimizer 가중치)은 모델 자신의 prediction, 즉 특유의 모양과 오차를 가진 입력을 보면서 맞춰졌습니다. 실제 미래는 그와 다르게 생겼기 때문에 이 부분들이 조정된 범위 밖의 입력을 받게 됩니다. DTPP의 세부 점수가 이 해석과 맞습니다. 더 안전해지는 대신 앞으로 나아가려는 경향이 크게 줄어듭니다.

**Q. Reactive 시뮬레이션에서는 다른 차가 ego에 반응하는데, 그러면 "완벽한 prediction"은 무엇인가요?**
Ego의 plan에 IDM agent가 실제로 보이는 반응입니다. 그 plan이 주어졌을 때 agent들이 어떻게 움직일지를 시뮬레이터에 물어보는 것입니다. 후보 plan을 조건으로 예측하는 planner에는 이 방식이 통합니다. PDM-Closed는 먼저 예측하고 나중에 계획하므로 이런 prediction을 넣어 줄 수 없고, 그래서 reactive의 "완벽" 칸이 해당 없음입니다.

**Q. 학습 기반 planner는 왜 proposal 생성기로서 이렇게 약한가요?**
Forecasting 방식의 loss로 모방 학습을 했기 때문에, 운전자가 평소에 하는 행동, 즉 차선 유지에 확률이 몰립니다. Mode를 15개로 늘리거나 temperature를 높여 sampling해도 출력은 여러 기동으로 퍼지지 않고 같은 행동 안에서(속도만 다르게) 퍼집니다. Figure 2가 보여 주는 그대로입니다. 논문은 forecasting 목적 함수와 planning이 어긋난다는 기존 연구도 언급합니다. 다양성만 문제인 것도 아닙니다. Diffusion Planner가 interPlan에서 실패하는 주된 원인은 충돌입니다.

**Q. SPDM은 benchmark에 맞춰 튜닝한 것 아닌가요?**
어느 정도는 그렇고, 그렇게 말하는 것이 공정합니다. interPlan의 점수는 목표 쪽으로의 차선 변경을 보상하는데 SPDM이 추가하는 것이 바로 차선 변경 proposal이고, PDM scorer는 nuPlan 지표를 본뜬 것입니다. 다만 실험 2의 모든 생성기는 같은 scorer를 쓰므로 **생성기끼리의 비교**는 공정합니다. 다른 문제에도 통하는 교훈은 구조에 관한 것입니다. 후보의 개수보다 기동을 빠짐없이 담는 것이 더 중요합니다.

**Q. 학습한 모델에서 sample을 훨씬 많이 뽑으면 되지 않나요?**
PDM에 대해서는 Figure 5a가 답합니다. 같은 기동의 sample은 6개쯤에서 포화됩니다. PDM proposal을 뺀 Diffusion-ES는 interPlan에서 35.18로 PDM의 41.88보다 낮고, proposal 수가 늘면 실행 시간이 가파르게 늘어납니다(Figure 5b). 논문은 학습 기반 생성기를 15개 넘게 시험하지 않았으므로, sample 수만으로 어디까지 갈 수 있는지는 알 수 없습니다.

**Q. SPDM을 직접 해 보려면 무엇이 필요한가요?**
nuPlan 시뮬레이터, PDM-Closed 구현(proposal, LQR + bicycle rollout, scorer), 그리고 경로 차선을 나열하고 차선마다 3차 속도 곡선을 만드는 루틴이 필요합니다. 빠져 있는 것은 horizon T와 옆 차선으로 들어가는 횡방향 경로입니다. 이 둘은 직접 정해야 합니다. 코드 링크는 없습니다.

## 실전 관점

**주차 스택에서의 위치.** Learned-sampling 주차 planner의 "어디를 sampling할지 학습한다"는 틀을 이만큼 직접 뒷받침하는 결과는 드뭅니다. 만들고 나서 채점하는 planner에서는 proposal 집합이 병목이고, prediction이 아무리 좋아도 빠진 기동을 대신해 주지 못합니다. 다만 솔직하게 짚어야 할 점이 두 가지 있습니다. 첫째, 가장 좋았던 생성기는 학습한 것이 아니라 **규칙 기반**입니다. Diffusion을 포함한 학습 기반 생성기는 대체로 흔한 차선 내 주행을 재현하는 데 그칩니다. 둘째, 학습 기반 가운데 가장 좋았던 Diffusion-ES\*는 구조화된 proposal에서 출발했기 때문에 잘 된 것입니다. TargetTree-RRT\*는 이미 이런 구조를 갖고 있습니다. Target tree는 주차 칸 근처에 사람이 설계해 둔 고품질 continuous-curvature proposal의 집합이고, 탐색은 거기에 연결하기만 하면 됩니다. 정리하면 이렇습니다. 기하 구조를 아는 곳에는 구조화된 proposal을 쓰고, 모르는 곳에는 학습한 bias를 쓰며, prediction은 주로 충돌 검사에 씁니다.

**실제 차에서 문제가 될 부분.**

- **차선이 없습니다.** SPDM은 경로 차선과 전진 주행에 기대고 있습니다. 주차장 통로는 차선 구조가 약하고, 주차 기동에는 후진과 cusp가 포함됩니다.
- **학습한 sampler도 같은 위험을 안고 있습니다.** Sampling network를 전형적인 주차 주행으로 학습하면 전형적인 기동에만 몰리고 드문 기동을 놓칩니다. Figure 2의 학습 기반 생성기들과 같은 실패입니다. 균등 sample이나 구조화된 sample을 일정 비율로 반드시 섞어야 합니다. LA3T\*는 network의 확신이 낮을 때 학습된 sample의 비율을 이미 낮추고 있고(adaptive biasing ratio), 이 논문은 그 장치를 유지해야 할 이유가 됩니다.
- **채점 비용.** 논문의 scorer는 proposal마다 LQR과 bicycle model로 시뮬레이션합니다. 여러 번 꺾어 들어가는 기동과 더 긴 horizon에서 후보 수백 개를 채점하면 차량 탑재 컴퓨터의 시간 예산을 넘을 수 있습니다.

**일주일 안에 해 볼 실험.** 주차 시뮬레이터에서 간단한 실험 두 가지를 해 볼 수 있습니다. (1) Prediction 교체 실험입니다. 통로에서 움직이는 차의 실제 미래, 등속 가정, 정보 없음을 각각 planner에 주고 성공률과 주차 소요 시간을 잽니다. (2) Figure 5a의 주차 버전입니다. 균등 sample, 학습한 sample, target tree sample에 대해 sample 수에 따른 성공률을 그려서 각각 어디서 포화되는지 봅니다.

**논문 아이디어.** 작은 "주차용 interPlan"을 만듭니다. 후진으로 나오는 차, 차 사이에서 나오는 보행자, 막힌 통로 같은 long-tail 상호작용 주차 장면을 모으고, proposal 중심 planner와 prediction 중심 planner를 비교합니다. Sampling 기반 주차 planner와 학습한 sampler가 자연스러운 baseline이 되고, 이 논문의 두 가지 교체 실험은 그대로 가져다 쓸 수 있는 실험 설계입니다.

## 용어 정리

- **IPP (integrated prediction and planning)**: 다른 agent에 대한 prediction과 ego의 plan을 차례로 실행하지 않고 서로 영향을 주고받게 만든 planner.
- **Proposal**: scorer가 고를 수 있는 ego의 후보 trajectory.
- **Reactive / non-reactive 시뮬레이션**: 다른 agent가 IDM으로 ego에 반응하는 설정 / ego와 무관하게 로그를 그대로 재생하는 설정.
- **Open-loop**: planner의 출력을 사람의 trajectory와 비교만 하고 실행하지 않는 평가.
- **PDM-Closed**: 차선을 따라가는 IDM proposal을 만들고 평가 지표와 비슷한 점수로 하나를 고르는 nuPlan의 규칙 기반 planner.
- **SPDM**: 경로 위 모든 차선에 3차 속도 곡선을 쓴 proposal을 추가한, 이 논문의 PDM 확장판.
- **IDM (Intelligent Driver Model)**: 앞차와의 간격과 속도 차이로 가속도를 정하는 추종 규칙.
- **interPlan**: long-tail이고 상호작용이 많은 상황 80개로 이루어진 nuPlan 기반 benchmark.
