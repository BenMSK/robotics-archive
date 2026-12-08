> **TL;DR** nuPlan의 "reactive" closed-loop benchmark는 다른 차를 IDM으로 움직입니다. IDM은 바로 앞차만 보는 규칙입니다. 저자들은 IDM을 학습 기반 교통 모델인 SMART로 바꾸고 planner 14개를 다시 평가했습니다. 그 결과 거의 모든 점수가 떨어지고(Val14에서 imitation learning 기반 planner는 평균 5.17점 하락) 순위가 바뀌며, RL로 학습한 planner인 CaRL이 1위가 됩니다. 교통이 빽빽한 edge case에서는 학습 기반 planner의 점수가 갑자기 무너지는 반면 규칙 기반 planner의 점수는 완만하게 내려갑니다.

| 한눈에 보기 | |
|---|---|
| **과제** | nuPlan closed-loop 시뮬레이션의 배경 교통을 더 현실적으로 바꿔 주행 planner를 다시 평가하기 |
| **입력 → 출력** | 공개된 checkpoint를 그대로 쓴 planner 14개, nuPlan scenario, 학습 기반 교통 모델 → 기존 IDM 기반 점수(CLS-R) 옆에 놓는 새 점수(CLS-SR) |
| **핵심 아이디어** | 다른 차를 누가 운전하는지만 바꿉니다. IDM 규칙을 학습 기반 SMART 모델로 교체하고 점수 차이를 보고합니다 |
| **실험 환경** | nuPlan Val14(scenario 1,090개), Test14-hard(280개), interPlan lane change(30개) |
| **대표 결과** | Val14에서 planner 13개 중 12개의 점수가 떨어지고 오른 것은 없습니다. CaRL이 90점으로 1위가 되고 Test14-hard에서는 8점 앞섭니다 |
| **코드** | nuPlan용 SMART agent를 github.com/shgd95/InteractiveClosedLoop에 공개했습니다 |

## 왜 이 논문인가

Benchmark의 신뢰도는 그 안에서 움직이는 다른 도로 사용자가 얼마나 현실적인지에 달려 있습니다.

주차 planner를 시뮬레이션에서 시험할 때 통로에 있는 "다른 차"는 대개 스크립트입니다. 정해진 경로를 따라가고, 앞에 무언가 있으면 멈추고, 스스로는 아무것도 하지 않습니다. 이런 차를 상대로 점수가 좋은 planner는 얌전한 로봇을 상대할 수 있다는 것을 보였을 뿐입니다. 주차 칸에서 갑자기 후진해 나오는 운전자에게도 대처할 수 있는지는 보이지 못했습니다.

이 논문은 가장 큰 공개 planning benchmark에서 그 효과를 측정합니다. 수동적인 배경 교통이 planner의 점수를 얼마나 부풀리는지, 그리고 어느 방법이 가장 좋아 보이는지까지 바꾸는지를 묻습니다. 실제 차에 planner를 올리기 전에 시뮬레이션으로 평가하는 팀이라면 어디에나 쓸모 있는 답입니다.

## 먼저 알아둘 것

- **nuPlan closed-loop 시뮬레이션.** nuPlan은 실제로 기록된 장면에서 scenario를 시작한 뒤, planner가 ego 차량을 10 Hz로 15초 동안 운전하게 합니다. Object-level 시뮬레이터이므로 planner는 카메라 영상 없이 지도와 다른 agent의 box를 직접 받습니다. 점수(0–100)는 진행 거리, time-to-collision, 승차감을 합쳐 계산하고, ego 과실로 충돌하거나 주행 가능 영역을 벗어나면 0이 곱해집니다.
- **Traffic agent model.** 시뮬레이터에서 **다른** 차들이 어떻게 움직일지를 정하는 부분입니다. 로그를 그대로 재생하면 다른 차들은 ego를 무시합니다("non-reactive"). 현재 장면을 보고 움직임을 계산하면 ego에 반응합니다("reactive").
- **Intelligent Driver Model (IDM).** 차간 거리 유지 규칙입니다. 자기 속도와 같은 차선 앞차와의 간격으로 가속도를 정합니다. 차선을 따라가는 속도만 조절하고, 차선 변경이나 옆 차선의 차는 전혀 고려하지 않습니다.
- **Imitation learning (모방 학습, IL) planner와 reinforcement learning (강화학습, RL) planner.** IL planner는 사람의 시연 데이터에 맞춰 학습합니다. 학습 중에는 자기 행동의 결과를 보지 못하기 때문에, 작은 오차가 쌓여 본 적 없는 state로 들어갈 수 있습니다(covariate shift). RL planner는 시뮬레이터에서 직접 운전하며 reward를 받아 학습하므로 자기 행동의 결과를 봅니다.
- **Next-token prediction.** 언어 모델은 앞의 단어 조각들로 다음 단어 조각을 예측합니다. 움직임을 짧은 조각("token")으로 나누고 그 조각들로 고정된 vocabulary를 만들면, 같은 방법을 교통에 적용해 각 agent의 다음 움직임 조각을 예측할 수 있습니다.

## 문제

![Figure 2. Planner를 평가하는 두 가지 방법. 위: open-loop. Planner가 실제 관측을 보고 trajectory를 계획하면, 이를 주행 로그와 비교합니다. 아래: closed-loop. 계획이 실행되고(Ego Update), traffic agent model이 나머지 차들을 움직이며(Agents Update), 그 결과가 다음 관측이 됩니다. 주행 지표는 이렇게 전개된 전체 과정을 평가합니다. (논문 그림)](fig1.jpg)

Planner에 점수를 매기는 방법은 흔히 세 가지이고, 각각 믿어서는 안 될 무언가를 믿고 있습니다. Figure 2는 첫째 방법과 나머지 두 방법을 나란히 보여 줍니다.

| 평가 방식 | 다른 차들의 움직임 | 문제점 |
|---|---|---|
| Open-loop | 시뮬레이션하지 않습니다. 계획을 사람의 로그와 비교합니다. | 실제 주행 품질과 상관관계가 없습니다. |
| Closed-loop, non-reactive | Ego가 무엇을 하든 로그를 재생합니다. | Ego가 속도를 줄이면 뒤차가 그대로 들이받습니다. |
| Closed-loop, IDM-reactive (nuPlan 기본값) | 자기 차선을 따라가며 앞차와 간격을 유지합니다. | 다른 차들이 수동적이고 주변을 절반밖에 보지 못합니다. |

이 논문이 다루는 것은 셋째 줄입니다. IDM agent에는 구체적인 사각지대가 세 가지 있습니다.

- 옆 차선의 차량을 인식하지 못하므로 ego가 차선 변경을 시도해도 무시합니다.
- 그래도 ego가 끼어들면 뒤늦게 알아채고 지나치게 세게 제동합니다.
- 스스로 차선을 바꾸거나 다른 기동을 하는 일이 없습니다.

**IDM이 이렇게 행동하는 이유.** 논문은 IDM을 인용만 하고 수식은 싣지 않았습니다. 표준 형태(배경 지식, Treiber 등의 식)를 보면 세 가지 사각지대가 한꺼번에 설명됩니다.

```
a  = a_max · [ 1 − (v / v0)⁴ − (s* / s)² ]
s* = s0 + v·T + v·Δv / (2·√(a_max · b))
```

`a`는 agent가 내는 가속도입니다. `v`는 자기 속도, `v0`는 달리고 싶은 속도입니다. `s`는 같은 차선 앞차와의 간격이고, `Δv`는 그 간격이 줄어드는 속도입니다. `s*`는 agent가 유지하고 싶은 간격입니다. 정지 상태의 최소 거리 `s0`에, time headway `T`에 해당하는 거리와, 편안한 감속도 `b`가 들어간 제동 항을 더한 값입니다. 말로 풀면, 원하는 속도까지 가속하되 실제 간격이 원하는 간격보다 좁아질수록 감속한다는 뜻입니다.

이 식에 들어가는 입력을 보십시오. 자기 속도와, 같은 차선 앞의 차량 한 대뿐입니다. 옆에 나란히 있는 차는 어디에도 나오지 않습니다. 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. v = 10 m/s, v0 = 15 m/s, s0 = 2 m, T = 1.5 s, a_max = 1 m/s², b = 2 m/s²이고 앞차와 속도가 같다고 합시다.

- 원하는 간격: s* = 2 + 10 · 1.5 = 17 m.
- 앞차가 34 m 앞에 있을 때: a = 1 − 0.20 − (17/34)² = +0.55 m/s². Ego가 옆 차선에서 50 cm 떨어져 방향지시등을 켜고 있어도 agent는 천천히 가속합니다.
- 그 뒤 ego가 8.5 m 앞으로 끼어들면: a = 1 − 0.20 − (17/8.5)² = −3.2 m/s². 시뮬레이션 한 step 사이에 급제동으로 바뀝니다.

"무시하다가 과하게 반응한다"는 것이 바로 이 모습입니다. 그 영향은 두 방향으로 나타납니다. Planner가 이 수동성을 이용해 실제보다 좋아 보일 수 있습니다. 그리고 빈틈을 두고 다른 차와 조율하는 것 같은 진짜 상호작용 능력은 아예 시험되지 않습니다.

![Figure 1. 같은 출발, 다른 세계. 위: IDM agent를 쓰면 빨간 ego 차량이 자기 차선으로 들어오는데도 파란 차들은 아무 일 없다는 듯 그대로 달립니다. 아래: SMART agent는 반응해서 옆 차선으로 옮겨 갑니다. 가운데의 체크 목록은 각 배경 교통으로 무엇을 시험할 수 있는지를 보여 줍니다. (논문 그림)](fig2.jpg)

## 핵심 아이디어

nuPlan과 그 scenario, 지표는 그대로 둡니다. Traffic agent model만 학습 기반 모델로 바꿔 전부 다시 실행하고, 점수 차이를 보고합니다.

학습 기반 모델로는 **SMART**를 골랐습니다. Waymo 2024 Sim Agents Challenge에서 성적이 좋았고 추론이 빠르기 때문입니다. SMART를 써서 얻은 점수를 **CLS-SR** (SMART-reactive closed-loop score)이라고 부릅니다. nuPlan에 원래 있던 CLS-NR(non-reactive), CLS-R(IDM-reactive)과 나란히 놓고 볼 수 있고, 계산에 쓰는 지표는 완전히 같습니다.

**비유.** 다른 차가 모두 레일 위로만 달리는 연습 코스에서 차선 변경을 연습한다고 해 봅시다. 그 차들은 절대 끼어들지 않으므로 나는 안전한 운전자로 보입니다. 하지만 자리를 내주는 일도 없어서, 끼어들기를 시도할 때마다 실제 도로에서보다 못해 보입니다. 이 코스에 사람이 운전하는 차를 넣으면 두 가지가 동시에 바뀝니다. 쉬운 주행에서 받던 점수는 떨어지고, 끼어들기 점수는 오히려 오를 수 있습니다.

| | IDM agent | SMART agent |
|---|---|---|
| 행동의 출처 | 사람이 쓴 수식 | 실제 교통 로그로 학습 |
| Agent가 보는 대상 | 같은 차선의 앞차 | 주변의 모든 차량과 지도 |
| 스스로 하는 기동 | 없음 | 차선 변경, 회전, U턴, 길가 정차 |
| 8초 동안 실제 로그와의 오차 (nuPlan Val14) | 9.60 m | 0.75 m |

## 작동 방식

```flow
1. 데이터 변환 | nuPlan의 agent와 지도를 SMART가 받는 token 형식으로 전처리합니다.
2. SMART 학습 | Parameter 7M개짜리 모델이 nuPlan scenario 15만 개로 next-token prediction을 학습합니다.
3. nuPlan에 연결 | 0.5초마다 SMART가 agent별 다음 motion token을 고르고, nuPlan이 그 움직임을 실행합니다.
4. Planner 재평가 | Planner 14개를 Val14, Test14-hard, interPlan에서 IDM agent와 SMART agent로 각각 실행합니다.
5. 비교 | CLS-SR에서 CLS-R을 뺀 값을 planner별, 지표별, scenario 유형별로 봅니다.
```

이 논문에는 새로운 수식이 없습니다. 기존 모델을 연결하고 측정한 논문이므로, 각 부분을 어떻게 이었는지가 핵심입니다.

### 1단계: 데이터 변환

SMART는 원래 Waymo Open Motion Dataset용으로 발표된 모델입니다. 저자들은 nuPlan의 agent와 지도를 같은 입력 형식으로 바꾸는 전처리를 만들었고, 그래서 모델 자체는 손대지 않아도 됩니다.

SMART는 연속 좌표를 직접 다루지 않고, 벡터로 표현된 장면을 이산 token으로 바꿉니다.

- **Road token 1024개**가 지도의 조각을 나타냅니다.
- **Motion token 1024개**가 agent 움직임의 조각을 나타냅니다. Token 하나는 agent가 0.5초 동안 하는 움직임이므로 주기는 2 Hz입니다.

로그의 trajectory는 0.5초마다 차량이 실제로 한 움직임에 가장 가까운 vocabulary 항목을 대응시켜 token 열로 바꿉니다. 학습에 쓰는 미래 8초는 token 16개이고 과거 1초는 2개입니다(우리가 계산한 값).

**Token화할 때 넣는 noise.** Closed-loop에서 쓰려면 한 가지 장치가 중요합니다. 대응시키는 과정에서 가장 잘 맞는 token을 가장 가까운 token 6개 가운데 무작위로 고른 것으로 바꾸고(얼마나 자주 바꾸는지는 논문에 없습니다), 그렇게 조금 틀어진 state에서 대응을 이어 갑니다. 그러면 학습 데이터에 작은 실수와, 그 뒤 실제 운전자의 경로로 돌아가는 움직임이 함께 들어갑니다. 이 장치가 없으면 모델은 완벽한 history만 보게 되고, 시뮬레이션에서는 자기가 만든 작은 오차가 계속 쌓입니다(compounding error).

### 2단계: SMART 학습

SMART는 언어 모델과 같은 종류인 decoder-only Transformer입니다. Road token과 지금까지의 모든 agent motion token을 받아, agent마다 다음 token 후보 1024개 각각의 확률을 출력합니다.

학습은 teacher forcing으로 합니다. 모델에는 항상 (noise가 들어간) 실제 history를 넣고 다음 token을 맞히게 합니다. Loss는 cross-entropy입니다.

```
loss = − log p(정답인 다음 token)
```

실제 운전자가 만든 token에 모델이 높은 확률을 줄수록 loss가 작아진다는 뜻입니다. 정답 token에 확률 0.9를 주면 loss는 0.105, 0.5를 주면 0.69, 0.01을 주면 4.6입니다.

논문에 나온 설정은 다음과 같습니다.

| 항목 | 값 |
|---|---|
| 모델 | 작은 SMART. 학습되는 parameter 7M개, architecture 변경 없음 |
| 입력과 정답 | 과거 1초, ground-truth 미래 8초 |
| 학습 데이터 | nuPlan train 150k split. 모든 scenario 유형에서 뽑은 150,000개 |
| 학습 일정 | 8 epoch, mini-batch 크기 4 |
| 연산 자원 | NVIDIA H200 GPU(논문 표기 그대로) 한 대로 나흘 |
| Checkpoint 선택 | 별도 validation set에서의 token accuracy 기준 |

저자들은 이 checkpoint를 정하기 전에 nuPlan 데이터와 Waymo 데이터의 양을 바꿔 가며 학습해 봤다고 합니다. 그 비교 결과는 논문에 없습니다.

### 3단계: nuPlan에 연결

nuPlan은 10 Hz로 진행되고 SMART는 2 Hz로 판단하므로, 둘을 receding-horizon 방식으로 다음과 같이 맞물립니다.

1. 0.5초마다 최근 1초의 history를 포함해 현재 장면을 다시 encoding합니다.
2. Decoding을 한 step만 실행해 각 agent의 다음 token을 얻습니다.
3. 확률이 가장 높은 token을 고릅니다. 그래서 같은 조건으로 실행하면 결과가 항상 같습니다.
4. SMART의 upsampling 절차로 token을 10 Hz trajectory로 바꾸고, nuPlan의 tracker가 다음 0.5초 동안 이를 실행합니다.

8초 전체를 한꺼번에 생성하지 않고 한 step씩 decoding하는 이유로 논문은 두 가지를 듭니다. Step마다 드는 연산량이 일정하게 유지됩니다. 그리고 agent가 항상 0.5초 전까지 ego가 실제로 한 행동을 보고 결정합니다. Reactive한 배경 교통이 필요한 이유가 바로 이것입니다.

Sampling하지 않고 확률이 가장 높은 token을 고르는 이유는, 두 planner를 완전히 같은 행동 모델을 상대로 비교하고 실행을 재현할 수 있게 하기 위해서입니다. 그 대가로 scenario마다 미래가 하나뿐입니다.

이렇게 만든 모듈은 그대로 끼워 쓸 수 있는 배경 교통으로 배포됩니다. 시뮬레이터 설정에서 IDM을 고르듯이 SMART를 고르면 됩니다.

### 4단계: Planner 재평가

**점수.** Scenario 하나에 대한 nuPlan closed-loop 점수는 두 층으로 이루어집니다. 논문은 이를 말로 설명합니다.

```
scenario 점수 = (hard multiplier) × (soft metric의 가중 평균)
benchmark 점수 = scenario 점수의 평균을 0–100으로 환산한 값
```

Soft metric은 경로를 따라 나아간 정도(progress), 허용 범위 안의 time-to-collision, 승차감(예: jerk)입니다. Hard multiplier는 ego 과실 충돌이나 주행 가능 영역 이탈이 있으면 0이 됩니다. 가중치는 논문에 나오지 않습니다. 작은 예를 들어 보겠습니다. 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. Progress 0.8, time-to-collision 1.0, 승차감 1.0이고 가중치가 같다면 점수는 0.93, 즉 93점입니다. 같은 실행에서 ego 과실 충돌이 한 번 있으면 0점입니다. Scenario가 10개인 benchmark라면 이 충돌 하나로 평균이 9.3점 내려갑니다.

같은 식으로 점수 세 가지가 나오고, 다른 차를 누가 움직이느냐만 다릅니다.

| 점수 | 배경 교통 |
|---|---|
| CLS-NR | Log replay. 다른 차들이 ego를 무시합니다 |
| CLS-R | IDM agent (nuPlan의 reactive 기본값) |
| CLS-SR | SMART agent (이 논문에서 새로 제안) |

**Benchmark.** 모두 nuPlan에서 나온 것이고, nuPlan에는 약 1,300시간의 전문가 주행이 들어 있습니다.

| Benchmark | 규모 | 시험 내용 |
|---|---|---|
| Val14 | 1,090개 scenario. 14가지 유형마다 최대 100개 | 일상적인 주행 |
| Test14-hard | 280개 scenario | 유형마다 후보 100개 가운데 PDM-Closed의 점수가 가장 낮았던 20개 |
| interPlan lane change | 30개 scenario. 교통 밀도 낮음, 중간, 높음에 각 10개 | 사람이 직접 만든 edge case. 실제 장면에 agent를 추가하고 지도와 경로는 그대로 둡니다 |

**Planner.** 모두 14개이고, 재학습에 따른 편차가 비교에 섞이지 않도록 원저자가 권장한 checkpoint와 기본 설정을 그대로 썼습니다.

| Planner | 계열 | 논문의 설명 |
|---|---|---|
| Log replay | 사람 | 기록된 전문가 trajectory |
| IDM | 규칙 | 앞차를 따라가는 보수적인 baseline |
| PDM-Closed | 규칙 | Centerline을 따라가며 closed-loop 지표를 최적화 |
| PDM-Hybrid | Hybrid | 학습한 ego 예측에 규칙 기반 보정을 더함 |
| GameFormer | Hybrid | Game theory로 상호작용을 모델링하는 Transformer에 규칙 기반 보정을 더함 |
| DTPP | Hybrid | 예측과 planning cost를 함께 학습하고 trajectory tree를 탐색 |
| PLUTO | Hybrid | 벡터 encoding과 contrastive 학습을 쓰는 imitation learning |
| Urban Driver | IL | 시연 데이터로 학습한 초기의 policy-gradient planner |
| GC-PGP | IL | Goal conditioning을 더한 behavior cloning |
| PlanCNN | IL | Raster로 그린 bird's-eye-view에서 후보 trajectory에 점수를 매기는 planner |
| PlanTF | IL | 벡터 feature를 쓰는 초기의 Transformer planner |
| PDM-Open | IL | Centerline과 ego state만 보는 최소한의 학습 planner |
| Diffusion Planner | IL | Diffusion model로 ego trajectory를 sampling |
| CaRL | RL | nuPlan 시뮬레이터의 closed-loop rollout에서 단순한 reward로 학습. 이런 모델로는 유일합니다 |

계열 구분은 논문의 Table I을 따랐습니다. 카메라나 LiDAR 입력이 필요한 end-to-end planner는 제외했습니다. nuPlan이 센서를 rendering하지 않기 때문입니다.

### 5단계: 비교

관심 있는 양은 같은 planner, 같은 scenario에서의 점수 변화입니다.

```
Δ = CLS-SR − CLS-R
```

Δ가 음수이면 그 planner가 IDM의 수동성 덕을 보고 있었다는 뜻입니다. 양수이면 IDM이 오히려 발목을 잡고 있었다는 뜻입니다. 논문은 Δ를 세 가지로 나눠 봅니다. Planner별(Table I), 세부 지표별, scenario 유형별(Figure 4)입니다.

이와 별도로, SMART가 더 현실적인 배경이라는 전제 자체도 확인합니다. 여기에는 두 가지 척도를 씁니다.

```
ADE = 모든 agent와 time step에 대한 ‖시뮬레이션 위치 − 로그의 위치‖의 평균
```

8초 동안의 ADE (average displacement error)는 시뮬레이션한 agent가 실제 차량이 간 곳에서 얼마나 떨어져 있는지를 말해 줍니다. Waymo Sim Agents Challenge의 **Realism Meta-Metric**(RMM)은 모방을 요구하지 않습니다. 통계적으로 실제 교통과 비슷한 교통에 높은 점수를 주며, kinematics, interaction, map compliance 세 부분을 합친 값입니다.

## 예시로 따라가기

**1부. Scenario 하나를 시간 순서로 보기.** 논문의 설정값이고, 30이라는 횟수는 우리가 계산한 것입니다.

| 시각 | 일어나는 일 |
|---|---|
| 0 s | 실제 로그에서 장면이 시작됩니다. Ego와 agent는 현실에서 있던 위치에 있습니다. |
| 0–0.5 s | Planner가 ego를 10 Hz로 운전합니다. Agent들은 SMART의 첫 token에서 나온 trajectory를 따라갑니다. |
| 0.5 s | SMART가 ego의 실제 움직임이 반영된 장면을 다시 읽고 agent마다 다음 token을 고릅니다. |
| … | 같은 주기가 30번 반복됩니다. |
| 15 s | Scenario가 끝나고, nuPlan이 진행 거리, time-to-collision, 승차감, 그리고 충돌과 도로 이탈에 대한 곱셈 벌점으로 점수를 계산합니다. |

**2부. IDM으로는 볼 수 없던 능력이 SMART에서 드러나는 사례 (논문의 Scenario II).** Ego는 CaRL이 운전하고, 교차로에서 회전해야 합니다.

![Figure 3의 Scenario II. 왼쪽에서 오른쪽으로 시간 순서대로 찍은 장면 네 개입니다. 빨간색이 ego, 파란색이 다른 agent, 점선이 경로입니다. 위쪽 줄(IDM agent): ego가 회전해서 빈 도로로 들어섭니다. 아래쪽 줄(SMART agent): agent 하나가 우회전한 뒤 길가에 멈추고, ego는 회전을 마친 뒤 그 차를 피해 돌아갑니다. (논문 그림)](fig4.jpg)

| | IDM agent일 때 | SMART agent일 때 |
|---|---|---|
| 다른 agent | 자기 차선에 머뭅니다 | 한 대가 우회전한 뒤 길가에 멈춥니다 |
| Ego가 해야 할 일 | 회전하고 계속 주행 | 회전한 뒤 멈춘 차를 피해 돌아가기 |
| 시험되는 것 | 경로 추종 | 경로 추종과 상호작용 |

IDM에서는 이런 상황 자체가 생기지 않으므로 이 능력은 드러나지 않습니다.

**3부. 무너지는 사례(Scenario I)와 그때의 점수.** Ego는 경로를 따라가기 위해 빽빽한 교통 속에서 차선을 여러 번 바꿔야 합니다.

![Figure 3의 Scenario I. 구성은 위 그림과 같습니다. Ego(빨강, 가운데 오른쪽)는 점선 경로를 따라가려면 차가 빽빽한 차선 여러 개를 건너야 합니다. 위쪽 줄(IDM): 줄 서 있는 agent들이 수동적으로 움직입니다. 아래쪽 줄(SMART): 회전 차선의 agent들이 교차로 안으로 진입합니다. SMART 실행에서는 ego가 교차로 안에서 갑자기 차선을 바꾸는 바람에 다른 차가 대응하지 못하고 충돌합니다. (논문 그림)](fig3.jpg)

interPlan lane-change benchmark에서 CaRL이 받은 점수에도 같은 내용이 나타납니다.

| 교통 밀도 | IDM일 때 점수 | SMART일 때 점수 |
|---|---|---|
| 낮음 | 63 | 69 (+6) |
| 중간 | 38 | 49 (+11) |
| 높음 | 66 | 29 (−37) |

빈틈이 있을 때는 더 현실적인 agent가 CaRL에 도움이 됩니다. 빈틈이 없으면 논문의 표현대로 과제가 "거의 불가능"해지고, ego 과실 충돌이 한 번만 나도 그 scenario는 0점이 됩니다. 밀도 단계마다 scenario가 10개이므로 scenario 하나가 평균의 10점에 해당합니다.

**4부. Planner 하나를 모든 표에서 따라가기: IDM planner.** 이 planner의 Val14 점수는 IDM agent일 때 77, SMART agent일 때도 77입니다. "아무것도 안 바뀌었다"로 보입니다. Figure 4의 세부 분석을 보면 그렇지 않습니다.

| 보는 방식 | IDM planner에서 바뀐 것 (CLS-SR − CLS-R) |
|---|---|
| 좋아진 세부 지표 | Time to collision +4.72, collisions +3.89, drivable area +2.24, comfort +1.91 |
| 나빠진 세부 지표 | Progress −3.42, speed limit −0.19 |
| 좋아진 scenario 유형 | Traversing pickup/dropoff +12.07, lane change +9.19, starting left turn +7.71, intersection traversal +7.20 |
| 나빠진 scenario 유형 | Near multiple vehicles −15.69, stopping with lead −11.92, high lateral acceleration −10.38, behind long vehicle −10.15 |

반대 방향의 두 효과가 서로 상쇄된 것입니다. Planner와 agent가 모두 IDM이면 어느 쪽도 옆 차선을 보지 못하고, 새 차량이 차선에 "갑자기 나타나서" 충돌과 급제동이 생깁니다. SMART agent에서는 이 문제가 없어지므로 상호작용이 많은 유형의 점수가 오릅니다. 반면 차가 많거나 가다 서기를 반복하는 상황(near multiple vehicles, stopping with lead, behind long vehicle)에서는 그만큼을 잃습니다. 이유는 논문에 나오지 않습니다. 넉넉하고 일정한 간격을 두는 IDM agent보다 SMART agent를 따라가기가 더 어렵기 때문이라고 우리는 봅니다. 합계가 0이라는 숫자는 이 두 가지를 모두 가립니다.

## 결과

**SMART는 정말 더 현실적인가?** 첫째 줄은 nuPlan Val14에서 시뮬레이션한 agent를 실제 로그와 비교한 값입니다. 나머지는 Waymo challenge의 Realism Meta-Metric과 그 세 구성 요소이고, 저자들이 공개된 WOSAC 2024 결과에서 모은 값입니다.

| 지표 | IDM | SMART (7M) |
|---|---|---|
| 8초 ADE (m) ↓ | 9.60 | 0.75 |
| Realism Meta-Metric ↑ | 0.62 | 0.76 |
| Kinematic ↑ | 0.48 | 0.48 |
| Interactive ↑ | 0.72 | 0.80 |
| Map compliance ↑ | 0.56 | 0.86 |

**주요 결과 (논문 Table I): IDM agent일 때 점수 → SMART agent일 때 점수.** 이 closed-loop reactive 실행은 모두 저자들이 같은 설정으로 직접 돌린 것입니다.

| Planner (유형) | Val14 | Test14-hard |
|---|---|---|
| Log replay (사람) | 80 → 76 (−4) | 69 → 64 (−5) |
| IDM (규칙) | 77 → 77 (0) | 62 → 55 (−7) |
| PDM-Closed (규칙) | 93 → 89 (−4) | 76 → 74 (−2) |
| PDM-Hybrid (hybrid) | 93 → 89 (−4) | 76 → 72 (−4) |
| GameFormer (hybrid) | 82 → 78 (−4) | 70 → 62 (−8) |
| DTPP (hybrid) | 64 → 62 (−2) | 47 → 47 (0) |
| PLUTO (hybrid) | 87 → 84 (−3) | 76 → 69 (−7) |
| Urban Driver (IL) | 51 → 43 (−8) | 41 → 38 (−3) |
| GC-PGP (IL) | 56 → 50 (−6) | 43 → 41 (−2) |
| PlanCNN (IL) | 70 → 65 (−5) | 58 → 51 (−7) |
| PlanTF (IL) | 77 → 72 (−5) | 59 → 58 (−1) |
| PDM-Open (IL) | 55 → 53 (−2) | 37 → 38 (+1) |
| Diffusion Planner (IL) | 83 → 78 (−5) | 68 → 63 (−5) |
| **CaRL** (RL) | 93 → **90** (−3) | 85 → **82** (−3) |

**Table I의 참고용 열 (Val14, 저자들이 이전 논문에서 가져온 값).** OLS는 open-loop 점수이고 CLS-NR은 배경 교통이 log replay일 때의 closed-loop 점수입니다.

| Planner | OLS | CLS-NR |
|---|---|---|
| Log replay | 100 | 94 |
| IDM | 38 | 76 |
| PDM-Closed | 42 | 93 |
| PDM-Hybrid | 84 | 93 |
| GameFormer | 82 | 81 |
| DTPP | 61 | 64 |
| PLUTO | — | 93 |
| Urban Driver | 82 | 53 |
| GC-PGP | 83 | 59 |
| PlanCNN | 64 | 73 |
| PlanTF | 89 | 85 |
| PDM-Open | 86 | 50 |
| Diffusion Planner | — | 90 |
| CaRL | — | 94 |

**Planner 계열별 평균 변화 (CLS-SR − CLS-R)**

| 계열 | Val14 | Test14-hard |
|---|---|---|
| 규칙 기반 (2개) | −2.0 | −4.5 |
| Hybrid (4개) | −3.25 | −4.75 |
| Imitation learning 기반 (6개) | −5.17 | −2.83 |

**Val14의 변화가 어느 세부 지표에서 오는가 (Figure 4 왼쪽).**

![Figure 4의 왼쪽 절반. Val14에서 IDM agent를 SMART agent로 바꿨을 때 세부 지표별 점수 변화(CLS-SR에서 CLS-R을 뺀 값). 행은 planner, 열은 지표입니다. 빨간색은 SMART에서 나빠졌다는 뜻이고 파란색은 좋아졌다는 뜻입니다. Progress 열은 거의 모든 planner에서 빨갛고, Drivable Area 열은 흰색에 가깝습니다. (논문 그림)](fig5.jpg)

같은 숫자를 표로 옮기면 다음과 같습니다.

| Planner | Drivable area | Comfort | Progress |
|---|---|---|---|
| IDM | 2.24 | 1.91 | −3.42 |
| PDM-Closed | 0.12 | −0.16 | −2.77 |
| PDM-Hybrid | 0.00 | 0.20 | −3.13 |
| GameFormer | 0.79 | −2.09 | −3.87 |
| DTPP | 0.81 | 0.68 | −1.94 |
| PLUTO | −0.24 | 1.71 | −3.73 |
| Urban Driver | 2.20 | −1.21 | −1.46 |
| GC-PGP | −2.38 | −3.67 | 2.75 |
| PlanCNN | 1.00 | −0.13 | −2.34 |
| PlanTF | −0.27 | −4.26 | 0.15 |
| PDM-Open | 0.49 | 0.00 | −0.11 |
| Diffusion Planner | −0.02 | −4.77 | −3.03 |
| CaRL | 0.00 | −0.26 | −2.64 |

| Planner | Collisions | Speed limit | Time to collision |
|---|---|---|---|
| IDM | 3.89 | −0.19 | 4.72 |
| PDM-Closed | −0.26 | −0.18 | −1.01 |
| PDM-Hybrid | 0.22 | 0.05 | 0.66 |
| GameFormer | 2.82 | −0.34 | 3.48 |
| DTPP | 1.19 | 0.42 | 1.99 |
| PLUTO | −2.30 | 1.33 | −3.66 |
| Urban Driver | −1.86 | −1.91 | −3.12 |
| GC-PGP | −4.36 | −2.36 | −5.95 |
| PlanCNN | −2.39 | −1.23 | −2.56 |
| PlanTF | −3.89 | 9.40 | −4.77 |
| PDM-Open | −1.74 | 0.15 | −0.94 |
| Diffusion Planner | −0.55 | −1.20 | −0.83 |
| CaRL | 0.93 | −0.39 | −3.42 |

**Scenario 유형별로는 어디서 오는가 (Figure 4 오른쪽).**

![Figure 4의 오른쪽 절반. 같은 변화를 Val14의 14가지 scenario 유형(열)으로 나눈 것입니다. 13개 행은 왼쪽 절반과 같은 planner가 같은 순서로 놓인 것이고, 맨 위가 IDM planner, 맨 아래가 CaRL입니다. "Behind Long Vehicle", "Follow Lane w. Lead", "Stationary in Traffic"처럼 빨간 열은 앞차를 따라가는 상황입니다. 색이 옅거나 파란 "Lane Change", "Starting Right Turn", "Traversing Pickup Dropoff" 열은 상호작용이 많은 상황입니다. (논문 그림)](fig6.jpg)

이 그림에는 칸이 182개 있습니다. 아래 표는 열마다 한 줄로 요약한 것입니다. 평균과 개수는 그림에 적힌 값으로 우리가 계산했습니다.

| Scenario 유형 | Planner 13개의 평균 변화 | 점수가 오른 planner 수 |
|---|---|---|
| Behind long vehicle | −13.8 | 0 |
| Stationary in traffic | −11.5 | 1 |
| Follow lane with lead | −11.3 | 1 |
| Stopping with lead | −10.2 | 0 |
| Low magnitude speed | −9.5 | 1 |
| Near multiple vehicles | −7.7 | 1 |
| Wait for pedestrian crossing | −5.3 | 2 |
| High lateral acceleration | −3.0 | 4 |
| High magnitude speed | −2.6 | 3 |
| Starting left turn | −1.3 | 4 |
| Intersection traversal | +0.2 | 6 |
| Traversing pickup/dropoff | +0.8 | 8 |
| Lane change | +1.5 | 10 |
| Starting right turn | +1.6 | 8 |

**interPlan lane change (Table II): IDM → SMART**

| Planner | 낮은 밀도 | 중간 밀도 | 높은 밀도 |
|---|---|---|---|
| IDM | 63 → 59 (−4) | 62 → 58 (−4) | 63 → 53 (−10) |
| PDM-Closed | 61 → 62 (+1) | 62 → 54 (−8) | 62 → 46 (−16) |
| PDM-Hybrid | 62 → 62 (0) | 62 → 55 (−7) | 61 → 46 (−15) |
| GameFormer | 16 → 30 (+14) | 47 → 47 (0) | 28 → 37 (+9) |
| DTPP | 65 → 58 (−7) | 66 → 56 (−10) | 73 → 24 (−49) |
| PLUTO | 67 → 66 (−1) | 42 → 43 (+1) | 48 → 37 (−11) |
| Urban Driver | 0 → 0 (0) | 29 → 15 (−14) | 0 → 0 (0) |
| GC-PGP | 27 → 35 (+8) | 17 → 10 (−7) | 61 → 0 (−61) |
| PlanCNN | 46 → 56 (+10) | 68 → 12 (−56) | 61 → 0 (−61) |
| PlanTF | 50 → 34 (−16) | 41 → 37 (−4) | 74 → 42 (−32) |
| PDM-Open | 23 → 33 (+10) | 21 → 14 (−7) | 26 → 0 (−26) |
| Diffusion Planner | 40 → 21 (−19) | 21 → 40 (+19) | 16 → 27 (+11) |
| CaRL | 63 → 69 (+6) | 38 → 49 (+11) | 66 → 29 (−37) |

이 수치는 다음과 같이 읽으면 됩니다.

- **IDM은 점수를 부풀립니다.** Val14에서는 IDM planner 자신을 뺀 모든 planner의 점수가 떨어집니다. 세부 지표 표를 보면 어디서 떨어지는지 알 수 있습니다. Progress는 13개 중 11개 planner에서 내려가고, time-to-collision, 승차감, ego 과실 충돌은 학습 기반 planner 대부분에서 내려갑니다. 반면 다른 운전자의 영향을 덜 받는 주행 가능 영역 준수와 제한 속도 준수는 거의 그대로이고, 예외는 하나(PlanTF의 speed limit +9.40)입니다. IDM agent는 간격을 넓게 두고 일찍 양보하는데, planner들은 그 덕에 점수를 얻고 있었습니다.
- **잃는 곳은 앞차 따라가기이고, 얻는 곳은 상호작용입니다.** 누군가의 뒤를 따라가거나 줄을 서는 상황에서 점수가 가장 많이 떨어지고, 차선 변경, 회전, 교차로 통과, pickup/dropoff 구역에서는 가장 덜 떨어지거나 오릅니다. 논문의 설명은 이렇습니다. IDM은 주로 같은 차선의 앞차에만 반응하고 SMART는 주변의 모든 차량을 보기 때문에, 차선을 넘나드는 상호작용이 현실적으로 바뀝니다.
- **IDM은 상호작용 능력도 가립니다.** 극단적인 경우가 IDM agent 사이에서 달리는 IDM planner입니다(예시 4부). 논문은 SMART agent로 바꾸면 이 planner의 점수가 "최대 12%" 오른다고 적었고, Figure 4에서 이에 해당하는 칸은 traversing pickup/dropoff의 +12.07입니다.
- **Open-loop 점수는 알려 주는 것이 거의 없습니다.** PDM-Closed는 open-loop 점수가 42인데 closed-loop 점수는 89입니다. Urban Driver는 82와 43입니다.
- **쉬운 scenario와 어려운 scenario에서 손해를 보는 계열이 다릅니다.** Val14에서는 imitation learning 기반 planner의 하락 폭이 가장 큽니다. Test14-hard에서는 순서가 뒤집혀 규칙 기반 planner와 hybrid planner의 하락 폭이 더 큽니다. 저자들의 해석은 이렇습니다. 규칙은 평범한 주행을 안정시키지만, 빈틈을 두고 조율하는 일이나 비보호 회전은 규칙으로 표현하기 어렵습니다. PDM-Open은 두 집합 모두에서 거의 변하지 않습니다(−2, +1). 저자들은 입력이 최소한이어서 사실상 centerline을 따라가는 planner이기 때문이라고 봅니다.
- **절대 점수로는 imitation learning이 여전히 뒤집니다.** Diffusion Planner(78, 63)조차 SMART 환경에서 PDM-Closed(89, 74)보다 낮습니다.
- **Closed-loop으로 학습한 방법이 가장 좋습니다.** CaRL은 IDM 환경에서 PDM-Closed와 동점이었습니다(둘 다 93). SMART 환경에서는 Val14에서 1위이고(90 대 89), Test14-hard에서는 8점 앞섭니다(82 대 74).
- **한계를 넘으면 학습 기반 planner는 한꺼번에 무너집니다.** 높은 밀도에서 규칙 기반 planner는 10–16점을 잃는데, 대개 차선 변경을 아예 포기하는 식으로 대응합니다. DTPP는 49점, PlanTF는 32점, CaRL은 37점을 잃고, PlanCNN과 GC-PGP는 61점에서 0점이 됩니다. CaRL은 IDM agent를 상대로 학습한 모델입니다. 저자들은 이 결과를 학습할 때의 배경 교통도 중요하다는 신호로 해석합니다.
- **본문이 언급하지 않는 예외가 있습니다.** DTPP는 hybrid인데도 하락 폭이 가장 큰 축에 듭니다(−49). GameFormer(+9)와 Diffusion Planner(+11)는 높은 밀도에서 오히려 오르는데, 둘 다 IDM일 때의 점수가 28과 16으로 낮았습니다. 표의 caption은 본문보다 조심스럽게 "학습된 요소가 있는 방법 대부분"이라고 적었습니다.

## 한계

- **Object-level 평가뿐입니다.** Perception이 완벽하다고 가정하고, 카메라 기반 end-to-end 모델은 제외했습니다.
- **Agent가 결정적으로 움직입니다.** SMART는 항상 확률이 가장 높은 token을 고르므로 scenario마다 미래가 하나뿐입니다. 실제 교통에서는 여러 미래가 가능합니다. 확률적으로 고르는 모드도 구현되어 있지만 평가하지는 않았습니다.
- **여전히 nuPlan의 범위 안입니다.** SMART는 대부분의 planner와 같은 nuPlan 데이터로 학습했고, kinematic 항목의 현실성은 IDM보다 나아지지 않았습니다.
- **현실성의 근거가 간접적입니다.** 실제로 공개된 nuPlan checkpoint에 대한 현실성 수치는 ADE 하나뿐입니다. RMM 값은 다른 데이터에서 나온 Waymo challenge의 공개 결과입니다. 그리고 SMART에서 planner 점수가 낮아졌다는 사실만으로 SMART가 더 현실적인 상대라는 것이 증명되지는 않습니다(우리가 보기에 그렇습니다).
- **Test14-hard는 PDM-Closed가 실패한 scenario로 만든 split입니다.** PDM-Closed의 점수가 가장 낮았던 scenario를 모은 것이므로, 여기서 CaRL이 8점 앞선다는 결과는 2위에 불리한 조건에서 잰 값입니다(우리의 해석). Val14에서는 차이가 1점입니다.
- **Edge case 집합이 아주 작습니다.** interPlan은 밀도 단계마다 scenario가 10개이고, 충돌 한 번이면 그 scenario는 0점입니다. 0점으로 떨어지거나 19점이 오르는 변화가 몇 번의 실행만으로 생길 수 있습니다. IDM 쪽 수치에도 이상한 점이 있습니다. 여러 planner가 중간 밀도보다 높은 밀도에서 점수가 더 높습니다.
- **분산 정보가 없습니다.** 모든 수치는 checkpoint 하나로 결정적 실행을 한 번 한 결과입니다. Confidence interval이 없고, IDM과 비교한 SMART의 시뮬레이션 비용도 보고하지 않았습니다.
- **사람의 점수가 76점입니다.** Log replay는 SMART agent에 반응하지 못합니다. 따라서 절대 점수를 "사람의 운전에 얼마나 가까운가"로 해석할 수 없습니다.
- **재학습은 하지 않았습니다.** CaRL을 SMART agent를 상대로 학습하는 일은 향후 과제로 남겼습니다. 실제 차량에서 시험한 planner도 없습니다.

## 궁금할 만한 질문

**Q. 점수가 떨어졌습니다. SMART가 더 현실적인 것이지 그저 더 제멋대로인 것은 아니라는 근거가 있나요?**
논문이 제시하는 근거는 Table III입니다. 8초 동안 SMART agent는 실제 로그에서 평균 0.75 m, IDM agent는 9.60 m 떨어집니다. Waymo의 현실성 지표에서 SMART는 interaction(0.80 대 0.72)과 map compliance(0.86 대 0.56)가 더 높고 kinematic은 같습니다. 이것으로 SMART의 교통이 실제 교통과 더 비슷하다는 점은 확인됩니다. 다만 planner가 잃은 점수 하나하나가 정당하다는 것까지 보여 주지는 않으며, 저자들도 SMART가 "완벽하지는 않다"고 적었습니다.

**Q. 사람의 주행 로그는 log replay에서 94점인데 reactive 설정에서는 왜 76–80점밖에 안 되나요?**
사람의 로그는 고정된 trajectory입니다. Non-reactive 설정에서는 모두가 같은 기록을 재생하므로 서로 부딪칠 일이 없습니다. 다른 agent를 시뮬레이션하기 시작하면 그들은 현실에서 했던 움직임에서 벗어나고, 재생되는 ego는 사람이 반응했던 장면과 달라진 장면 속을 달리게 됩니다. 점수 하락은 이 불일치를 잰 것이지 운전을 못했다는 뜻이 아닙니다. 이는 우리의 해석이고, 논문은 숫자만 제시합니다.

**Q. IDM planner의 Val14 점수는 변하지 않습니다(77 → 77). 배경 교통의 영향을 받지 않는 것인가요?**
아닙니다. SMART agent는 옆에서 다가오는 IDM planner를 보기 때문에 충돌과 time-to-collision이 좋아지고, progress와 앞차를 따라가는 scenario는 나빠집니다. Val14에서는 두 효과가 우연히 상쇄됐습니다. Test14-hard에서는 7점을 잃습니다.

**Q. Closed-loop 학습이 그렇게 좋다면 CaRL은 왜 높은 밀도에서 무너지나요?**
CaRL은 closed-loop으로 학습했지만 상대가 IDM agent였습니다. SMART agent가 빽빽하게 들어찬 교통은 그 학습 분포에서 멀리 떨어져 있고, 논문은 이 조건에서 과제 자체가 거의 불가능하다고 설명합니다. 저자들의 결론은 학습할 때의 배경 교통이 중요하며 SMART agent로 학습하면 도움이 될 수 있다는 것입니다. 실제로 해 보지는 않았습니다.

**Q. SMART는 왜 sampling하지 않고 확률이 가장 높은 token을 고르나요?**
재현성 때문입니다. 모든 planner가 완전히 같은 행동 모델을 만나고, 같은 실행은 두 번 해도 결과가 같습니다. 그 대신 드물게 나오는 행동, 즉 planner를 가장 힘들게 하는 행동은 뽑히지 않습니다. 공개된 코드는 비결정적 동작을 지원하고, 저자들은 이를 향후 과제로 꼽았습니다.

**Q. Agent가 0.5초보다 빠르게 반응할 수 있나요?**
이 구성에서는 안 됩니다. SMART의 token 길이가 0.5초이므로 agent는 다음 0.5초 동안의 움직임을 한 번에 정하고, planner는 10 Hz로 움직입니다. 논문은 0.5초마다 다시 encoding하는 것을 "긴밀한 feedback"이라고 표현합니다. 도로 주행에는 충분하지만 아주 가까이 붙어서 하는 기동에는 거칠다고 우리는 봅니다.

**Q. 직접 돌려 보려면 무엇이 필요한가요?**
nuPlan devkit과 데이터, SMART checkpoint가 들어 있는 공개 repository, 그리고 planner별 공개 checkpoint가 필요합니다. SMART는 시뮬레이터 설정에서 IDM처럼 선택합니다. SMART를 직접 학습하는 데 저자들은 GPU 한 대로 나흘을 썼습니다. 추론 시간은 논문에 없고, real-time 추론이 가능해서 SMART를 골랐다는 말만 있습니다.

## 실전 관점

**주차 스택에서의 위치.** 이 논문은 planning이 아니라 평가에 관한 논문이고, 주차에도 그대로 적용됩니다. 주차 실험과 좁은 공간 실험에도 움직이는 장애물이 있습니다. 통로를 따라 내려오는 차, 후진해서 나오는 차가 그렇습니다. 시뮬레이션에서는 이들이 스크립트입니다. 가져올 습관은 **점수 변화를 함께 보고하는 것**입니다. 모든 planner를 적어도 두 가지 배경 모델, 즉 스크립트 방식 하나와 더 능동적인 방식 하나를 상대로 실행하고, 점수뿐 아니라 점수가 얼마나 변했는지도 보고합니다. 점수가 거의 변하지 않는 planner는 배경 교통의 허점에 기대고 있지 않다고 볼 수 있습니다. 예시 4부에서 얻는 주의점도 하나 있습니다. 전체 변화가 0이어도 반대 방향의 큰 변화 둘이 숨어 있을 수 있으므로 세부 분석까지 봐야 합니다.

**실제 차에서 문제가 될 부분.**

- **SMART는 주차장을 모릅니다.** nuPlan의 도로 주행 데이터로 학습했기 때문입니다. 주차 칸에서 후진해 나오는 차, 주차된 차 사이를 걷는 보행자, 자리가 나기를 기다리며 멈춰 선 운전자는 그 데이터에 없습니다. 가장 가까운 것이 nuPlan의 "traversing pickup/dropoff" 유형입니다.
- **Token vocabulary.** 도로 교통에서 배운 0.5초 단위 motion token으로는 기어를 바꿔 가며 여러 번 꺾는 느린 기동을 표현하지 못할 수 있습니다.
- **완벽한 perception.** Agent와 planner 모두 정확한 box를 받습니다. 주차장에서 어려운 경우는 AVM 왜곡이나 기둥에 가려지는 상황에서 생기는데, 이런 요소는 전혀 모델링되어 있지 않습니다.
- **실패 양상은 그대로 적용됩니다.** 높은 밀도에서 규칙 기반 planner는 몇 점을 잃었고 학습 기반 planner는 0점까지 떨어졌습니다. 좁은 통로에서는 "안전한 기동이 없으니 기다린다"가 정답이고, TargetTree-RRT\*(T-ASE 2022) 같은 탐색 기반 planner에서는 이 행동이 자연스럽게 나옵니다. Tree가 충돌 없는 path를 찾지 못하면 path를 지어내지 않기 때문입니다. 실제 차와 safety driver를 두고 실험하는 팀에는 benchmark 점수 몇 점보다 무리 없이 실패하는 성질이 더 중요합니다.

**일주일 안에 해 볼 실험.** 주차 시뮬레이터에서 좁은 공간용 sampling 기반 planner와 학습 기반 baseline 하나를, 상대 차를 세 가지로 바꿔 가며 평가합니다. (a) 스크립트 재생, (b) IDM처럼 앞차만 따라가는 방식, (c) 옆에서 오는 ego에도 반응하는 방식입니다. (c)는 예를 들어 ego의 footprint가 자기 경로에 들어오면 양보하게 하거나, 가끔은 양보하지 않게 만듭니다. 각 경우의 성공률, 충돌 횟수, 주차 소요 시간, 그리고 (b)에서 (c)로 바꿨을 때의 변화를 보고합니다. 두 planner의 순위가 뒤바뀐다면 그것만으로도 의미 있는 결과입니다.

**논문 아이디어.** 주차장용 학습 기반 reactive agent 모델입니다. 실제 차량의 주행 로그나 위에서 촬영한 영상으로 학습하고, 이 논문이 nuPlan에서 한 것처럼 그대로 끼워 쓸 수 있는 배경 교통으로 공개합니다. 우리가 아는 한 이런 모델은 아직 없습니다. 이런 모델이 있으면 모든 주차 benchmark에서 허점을 이용해 점수를 올리기가 어려워지고, SEG-Parking 같은 학습 기반 주차 policy도 스크립트 차량보다 까다로운 상대를 만나게 됩니다.

## 용어 정리

- **Traffic agent model (sim agent)**: 시뮬레이터에서 다른 도로 사용자의 움직임을 정하는 부분.
- **IDM (Intelligent Driver Model)**: 같은 차선의 앞차와 안전한 간격을 유지하도록 가속도를 정하는 규칙.
- **SMART**: 작은 decoder-only Transformer로 각 agent의 다음 motion token을 예측하는 학습 기반 교통 모델.
- **CLS-NR / CLS-R / CLS-SR**: 배경 교통이 각각 log replay, IDM-reactive, SMART-reactive일 때의 nuPlan closed-loop 점수.
- **Covariate shift**: 전문가의 state로만 학습한 planner가 본 적 없는 state로 벗어나면서 오차가 누적되는 현상.
- **Val14 / Test14-hard / interPlan**: nuPlan의 표준 scenario 집합 / 가장 어려운 경우만 모은 집합 / 사람이 직접 변형해 만든 edge case 집합.
- **ADE (average displacement error)**: 일정 시간 구간에서 시뮬레이션 위치와 로그 위치 사이 거리의 평균.
- **Realism Meta-Metric (RMM)**: Waymo Sim Agents의 점수. Kinematic, interaction, map compliance 측면의 현실성을 합친 값입니다.
