> **TL;DR** 저자들은 nuPlan benchmark에서 사람 운전자가 어디로 갈지 맞히는 일(open-loop)과 실제로 운전을 잘하는 일(closed-loop)이 서로 반대 방향으로 움직인다는 것을 보입니다. 20년 전에 나온 차간 거리 유지 규칙인 IDM이 closed-loop에서는 실험에 쓴 모든 학습 기반 planner를 이기고, IDM을 조금 확장한 PDM-Closed는 100점 만점에 92–93점을 받습니다. Open-loop 점수는 차선 centerline만 보는 작은 network가 가장 높습니다. 둘을 합친 PDM-Hybrid는 2023 nuPlan challenge에서 우승했습니다.
>
> **고전인 이유:** 주행 planning 분야가 당연하게 여기던 전제를 다시 점검하게 만든 논문입니다. Open-loop imitation 점수로는 주행 실력을 알 수 없고, 결과 표에는 규칙 기반 baseline이 반드시 들어가야 한다는 점을 보였습니다. PDM-Closed는 nuPlan의 표준 baseline이 되었고, 이후에 나온 NAVSIM benchmark는 대표 지표의 이름을 PDM Score로 지었습니다.

| 한눈에 보기 | |
|---|---|
| **과제** | nuPlan에서의 차량 motion planning. 실제 주행에서 가져온 15초 scenario를 시뮬레이션에서 운전하고, ego 차량의 앞으로 8초를 예측합니다 |
| **입력 → 출력** | HD map의 lane graph와 경로, 다른 agent의 ground-truth 위치와 속도, ego history → 8초 길이의 waypoint trajectory. LQR controller가 이 trajectory를 추종합니다 |
| **핵심 아이디어** | 예측과 주행은 다른 과제입니다. 주행은 규칙으로 합니다. IDM proposal 15개를 실제 controller로 시뮬레이션해 점수를 매깁니다. 작은 MLP는 controller가 실행하지 않는 뒷부분만 보정합니다 |
| **실험 환경** | Val14(nuPlan scenario 1,118개, 14개 유형)와 2023 nuPlan challenge leaderboard |
| **대표 결과** | Closed-loop 점수 92–93. 가장 좋은 학습 기반 planner는 72–73, 기본 IDM은 76–77. Challenge에서는 25개 팀 중 1위 |
| **코드** | 공개. github.com/autonomousvision/tuplan_garage |

## 왜 이 논문인가

Imitation으로 planner를 학습했다고 해 봅시다. Test set에서 예측한 trajectory가 사람이 실제로 간 경로와 거의 겹치고, 지금까지 발표된 어떤 방법보다 오차가 작습니다. 그런데 시뮬레이션에서 직접 운전을 시켰더니 3초 뒤에 도로 밖으로 나갑니다. 이 planner는 좋은 planner일까요, 나쁜 planner일까요?

이 논문이 측정하는 것이 바로 이 차이입니다. 실제 차에서 돌아가는 planner도 점점 학습을 함께 씁니다(예: IROS 2023의 learned-sampling 주차 planner, Sci. Rep. 2022의 look-ahead imitation learning 연구). 이 분야에는 "규칙 기반 planner는 일반화가 안 되니 planner를 데이터로 학습하자"는 주장이 널리 퍼져 있습니다. 이 논문은 실제 주행 데이터로 만든 첫 대규모 planning benchmark에서 그 주장을 검증했고, 대부분 사실이 아니라는 결과를 얻었습니다. 학습 기반 구성 요소가 도움이 된다고 주장하려면 먼저 이 논문의 기준을 넘어야 합니다.

## 먼저 알아둘 것

- **nuPlan.** 실제 주행 기록 1,300시간으로 만든 시뮬레이터입니다. 테스트 하나는 실제 로그에서 시작하는 15초짜리 scenario입니다. Planner는 HD map과 ground-truth perception을 받습니다. 즉 localization 오차도, 지도 오류도, 놓친 검출도 없습니다.
- **Open-loop과 closed-loop.** Open-loop에서는 로그를 그대로 재생하고 planner는 **예측만** 합니다. Planner의 출력이 차를 움직이지 않습니다. Closed-loop에서는 planner의 출력이 실제로 실행되므로, 다음 입력이 planner가 앞서 내린 결정에 따라 달라집니다.
- **Ego-forecasting.** Ego 차량 자신의 미래 trajectory를 예측하는 과제이고, 보통 사람의 주행 로그로 지도학습합니다. 학습 기반 planner는 대부분 이렇게 학습합니다. 잘 알려진 약점은 오차 누적입니다. 작은 실수 하나가 차를 학습 데이터에 없던 state로 보내고, 거기서 더 큰 실수가 나옵니다.
- **Intelligent Driver Model (IDM).** 20년도 더 된 차간 거리 유지 규칙입니다. 차선 centerline을 따라가면서, 자기 속도와 앞차와의 간격을 보고 얼마나 가속하거나 감속할지만 정합니다. Centerline 밖으로 조향하는 일은 없습니다. 수식은 아래 3단계에서 풀어 봅니다.
- **LQR과 kinematic bicycle model.** nuPlan은 차를 계획한 trajectory 위로 순간 이동시키지 않습니다. LQR controller(표준적인 feedback controller)가 trajectory를 조향과 가속 명령으로 바꾸고, bicycle model(앞바퀴 하나와 뒷바퀴 하나로 단순화한 차량 모델)이 차를 움직입니다. 그래서 차가 실제로 지나는 경로는 plan과 조금 다릅니다.
- **Model predictive control (MPC) 한 줄 요약.** 후보 plan을 몇 개 만들고, 모델로 각 후보의 결과를 예측하고, 결과에 점수를 매기고, 가장 좋은 후보의 앞부분을 실행한 뒤, 다음 step에서 같은 일을 반복합니다. PDM-Closed는 이 순환을 그대로 가져옵니다.

## 문제

nuPlan은 planner를 0점에서 100점 사이의 점수 세 가지로 평가합니다.

| 점수 | 누가 운전하는가 | 무엇을 평가하는가 |
|---|---|---|
| OLS (open-loop score) | 아무도 운전하지 않습니다. 로그를 재생합니다. | 8초 길이의 예측과 사람이 간 trajectory 사이의 위치 오차와 heading 오차(평균과 최종 시점) |
| CLS-NR (closed-loop, non-reactive) | Planner가 운전합니다. 다른 agent는 로그대로 움직입니다. | Time-to-collision, expert 경로를 따른 진행 거리, 제한 속도 준수, 승차감 |
| CLS-R (closed-loop, reactive) | Planner가 운전합니다. 다른 차량은 IDM이 운전합니다. | CLS-NR과 같습니다 |

각 점수는 세부 점수의 가중 평균에 벌점을 곱한 값입니다. 이 곱셈 때문에 benchmark가 가혹해집니다.

- **Closed-loop**의 벌점 대상은 자기 과실 충돌, 주행 가능 영역 이탈, 역주행, 진행 없음입니다. 벌점이 걸리면 그 scenario의 점수는 대부분 0점이 됩니다.
- **Open-loop**에서는 예측 오차가 기준값을 넘으면 그 scenario가 0점이 됩니다.

실제로 어떻게 작용하는지 그려 보겠습니다(이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 정확한 가중치는 논문의 supplementary에 있는데, 이 글이 바탕으로 한 PDF에는 포함되어 있지 않습니다). 어떤 planner가 한 scenario에서 진행 거리, time-to-collision, 제한 속도, 승차감의 세부 점수를 0.9 안팎으로 받아 약 90점이 되었다고 합시다. 그런데 마지막 1초에 주차된 차를 스치면 충돌 벌점이 그 90점을 0점으로 만듭니다. Scenario 100개 가운데 다섯 번에 한 번꼴로 이런 실수를 하면 평균은 90점이 아니라 72점입니다.

논문은 뒤에서 중요해지는 말을 하나 덧붙입니다. Closed-loop 점수는 일관된 장기 계획보다 단기 행동에 주로 좌우된다는 것입니다.

이런 benchmark에 대해 이 분야가 믿어 온 것이 세 가지 있었고, 논문은 이를 하나씩 검증합니다.

| 통념 | 논문이 확인한 사실 |
|---|---|
| 사람이 간 trajectory를 잘 예측할수록 운전도 잘한다. | nuPlan에서는 둘 사이에 **음의** 상관관계가 있습니다. |
| 규칙 기반 planner는 복잡한 현실 환경으로 일반화되지 않는다. | IDM만으로도 closed-loop에서 실험에 쓴 모든 학습 기반 planner를 이깁니다. |
| 예측에는 정교한 장면 표현(lane graph, 벡터 지도, agent token)이 필요하다. | Centerline과 ego state만 있으면 open-loop 최고 점수를 얻습니다. |

![Figure 1. nuPlan scenario 하나를 세 시점(열)에서 본 그림. 회색은 주행 가능 영역, 검은 점선은 사람이 간 trajectory, 빨간 상자는 ego 차량, 초록 선은 그 시점의 plan입니다. 위쪽 줄: IDM은 사람과 다른 차선을 따라가므로 예측은 "틀렸지만" 차는 도로 위에 있습니다. 아래쪽 줄: PDM-Open은 t = 0에서 사람이 간 차선을 맞히지만 이후 점점 벗어나 t = 3 s에는 도로 밖에 있습니다. (논문 그림)](fig1.jpg)

Figure 1은 이 충돌을 그림 한 장으로 보여 줍니다. IDM의 plan은 사람이 간 경로에서 멀기 때문에 open-loop 점수는 낮고 closed-loop 점수는 높습니다. 학습 기반 예측 모델은 정반대입니다. 아래 "예시로 따라가기"에서 두 줄을 각각 확대해서 봅니다.

## 핵심 아이디어

예측과 주행을 같은 과제로 다루지 않습니다. 각 과제를 그 과제에 통하는 가장 단순한 도구로 풀고, 서로 해를 끼칠 수 없는 부분에서만 둘을 합칩니다.

- **주행 (closed-loop).** 규칙 기반 planner에 model predictive control의 발상을 조금 더합니다. 후보 trajectory를 몇 개 만들고, 차가 실제로 어떻게 움직일지 시뮬레이션하고, 점수를 매겨 가장 좋은 것을 고릅니다. 이것이 **PDM-Closed**입니다.
- **예측 (open-loop).** 경로의 centerline과 ego state만 보는 작은 MLP를 씁니다. 이것이 **PDM-Open**입니다.
- **둘의 결합.** 학습 모델은 trajectory의 뒷부분만 보정하게 합니다. 뒷부분은 controller가 실행하지 않는 구간입니다. 이것이 **PDM-Hybrid**입니다.

**비유.** 운전면허 시험관은 응시자가 안전하게 운전했는지를 봅니다. 반면 "경로 맞히기 게임"은 내가 예상한 경로가 택시 기사가 실제로 간 경로와 얼마나 가까운지로 점수를 매깁니다. 택시 기사는 왼쪽 차선으로 갔는데 내가 오른쪽 차선으로 안전하게 달렸다면, 면허 시험에는 합격하지만 게임에서는 집니다. 반대로 택시 경로를 기막히게 잘 맞히는 사람이라고 해서 차를 도로 위에 유지할 줄 안다고 볼 수는 없습니다.

| | 일반적인 학습 기반 planner | PDM |
|---|---|---|
| 학습 목표 | 사람이 간 8초 trajectory를 모방 | 주행 쪽은 학습하지 않음. 규칙과 scoring 함수를 사용 |
| 장면 입력 | Raster, polygon 또는 lane graph | Centerline 하나와 등속 예측 |
| Plan을 정하는 방법 | Network의 출력 하나를 그대로 사용 | 시뮬레이션한 proposal 15개 중 최고점 |
| 학습의 역할 | Planner 전체 | 처음 2초 이후 구간의 보정 |

## 작동 방식

실제로 운전하는 부분인 PDM-Closed는 planning 주기마다 여섯 단계를 실행합니다.

```flow
1. Centerline 선택 | Lane graph를 탐색해 경로를 따라가는 차선들을 찾습니다.
2. Agent 예측 | 모든 차량과 보행자가 10 Hz로 8초 동안 등속으로 움직인다고 가정합니다.
3. Proposal 생성 | IDM을 목표 속도 5가지 × 횡방향 offset 3가지로 실행해 4초 길이의 trajectory 15개를 만듭니다.
4. 시뮬레이션 | 각 proposal을 nuPlan과 같은 LQR controller와 bicycle model로 추종시켜 봅니다.
5. Scoring | nuPlan의 closed-loop 지표와 비슷한 함수로 시뮬레이션한 proposal에 점수를 매깁니다.
6. 선택 | 최고점 proposal을 8초로 연장합니다. 2초 안에 충돌이 예상되면 대신 급제동합니다.
```

![Figure 2 위쪽 절반. 왼쪽에서 오른쪽으로 본 PDM-Closed. Lane graph에서 centerline(주황색 node)을 고르고, 다른 agent(파랑)를 등속으로 예측하고, ego 차량(빨강)의 IDM proposal을 만들고, N개의 proposal을 각각 시뮬레이션해 점수를 매긴 뒤(별 모양은 예상되는 충돌), trajectory 하나(초록)를 선택합니다. (논문 그림)](fig2.jpg)

Figure 2 위쪽 절반은 planner 전체를 띠 하나로 그린 것입니다. 아래 두 그림은 그 왼쪽과 오른쪽을 확대한 것입니다.

![Figure 2 위쪽 절반의 왼쪽 상자 세 개. 왼쪽: lane graph이고 경로를 따라가는 차선이 주황색입니다. 이 차선들의 centerline을 이어 곡선 하나를 만듭니다. 가운데: 다른 agent(파랑)에는 직선 등속 예측(화살표)을 붙입니다. 빨간 상자가 ego 차량입니다. 오른쪽: ego 차량의 proposal이 centerline을 따라 나란한 곡선 여러 개로 펼쳐집니다. (논문 그림)](fig6.jpg)

### 1단계: Centerline 선택

**입력**은 nuPlan 지도와 경로이고, **출력**은 따라갈 곡선 하나입니다.

nuPlan의 지도는 centerline 조각(차선 한 구간의 가운데 선)을 node로 하는 graph입니다. Graph search로 경로를 따라가는 차선의 순서를 고르며, 이 부분은 IDM baseline과 똑같습니다. 위 그림의 왼쪽 상자에서 주황색 node가 고른 차선입니다. 이 차선들의 centerline을 끝과 끝으로 이은 곡선이 나머지 모든 단계의 바탕입니다.

**필요한 이유.** "어디로 운전할까?"라는 질문을 1차원 질문으로 바꿉니다. 이미 정해진 곡선을 따라 얼마나 빨리 갈지만 정하면 됩니다. 이것은 강한 prior이고, 뒤의 결과를 보면 이 prior 하나가 benchmark의 많은 부분을 해결합니다. 동시에 이 planner의 가장 큰 제약이기도 합니다. 탐색이 어떤 차선을 고르든 차는 그 차선에 머뭅니다.

### 2단계: 다른 agent 예측

**입력**은 시뮬레이터가 알려 주는 각 agent(차량과 보행자)의 방향과 속력입니다. **출력**은 agent마다 10 Hz로 8초(80 step) 길이의 직선 미래입니다.

학습된 예측 모델은 쓰지 않습니다. 8 m/s로 달리는 차는 1초 뒤에 진행 방향으로 8 m, 8초 뒤에 64 m 앞에 있다고 가정합니다.

**필요한 이유.** Proposal은 다른 agent가 지금 있는 곳이 아니라 앞으로 있을 곳과 대조해야 합니다. Ablation을 보면 이 단순한 예측이 closed-loop 점수 6점의 가치가 있고 시간은 거의 들지 않습니다(예측이 있으면 91 ms, 없으면 90 ms).

### 3단계: IDM으로 proposal 생성

**입력**은 centerline과 agent 예측입니다. **출력**은 10 Hz로 4초(40 step) 길이의 후보 trajectory N = 15개입니다.

각 proposal은 IDM 규칙으로 만듭니다. 차의 속도 v와, centerline을 따라 잰 앞차까지의 거리 s가 주어지면 IDM은 다음 식을 반복해서 적용합니다.

```
dv/dt = a · ( 1 − (v / v₀)^δ − (s* / s)² )
```

| 기호 | 의미 |
|---|---|
| a | 가속도 한계(논문의 기본값은 1.0 m/s²) |
| v₀ | 목표 속도 |
| s* | 안전 여유. 간격이 이만큼이면 더 가속하지 않습니다 |
| δ | 목표 속도에 가까워질 때 가속이 줄어드는 모양을 정하는 지수 |

말로 풀면, 목표 속도에 거의 도달했거나(둘째 항) 앞차가 s\* 정도밖에 떨어져 있지 않은 경우(셋째 항)가 아니면 a로 가속합니다. 네 parameter는 모두 사람이 정합니다.

숫자로 보겠습니다. 아래 값은 설명을 위해 우리가 고른 것이고, 논문이 실제로 쓴 IDM 설정은 supplementary에 있습니다. a = 1.0 m/s², δ = 4, v₀ = 13.9 m/s(50 km/h), 현재 속도 v = 10 m/s, s\* = 20 m라고 합시다. 그러면 (v / v₀)^δ = 0.27입니다.

| 앞차와의 간격 s | (s* / s)² | dv/dt | 차의 행동 |
|---|---|---|---|
| 앞차 없음 | 0 | 1 − 0.27 = +0.73 m/s² | 가속합니다 |
| 40 m | 0.25 | +0.48 m/s² | 더 완만하게 가속합니다 |
| 20 m | 1.00 | −0.27 m/s² | 속도를 조금 줄입니다 |
| 10 m | 4.00 | −3.27 m/s² | 강하게 제동합니다 |

IDM이 안전한 이유는 간격 항이 제곱이기 때문입니다. 간격이 절반이 되면 제동 항은 네 배가 됩니다.

**IDM 하나에서 열다섯 개로.** 저자들은 IDM을 튜닝하다가 모든 상황에 맞는 목표 속도 v₀는 없다는 것을 알게 되었습니다. 높게 잡으면 공격적으로 운전하고, 낮게 잡으면 충분히 나아가지 못합니다. 그래서 IDM을 목표 속도를 바꿔 가며 다섯 번 실행합니다. 목표 속도는 제한 속도의 20%, 40%, 60%, 80%, 100%입니다. 속도마다 centerline에서 횡방향으로 −1 m, 0, +1 m 옮긴 세 가지를 만듭니다.

| | Offset −1 m | Offset 0 | Offset +1 m |
|---|---|---|---|
| v₀ = 제한 속도의 20% | proposal | proposal | proposal |
| v₀ = 40% | proposal | proposal | proposal |
| v₀ = 60% | proposal | proposal | proposal |
| v₀ = 80% | proposal | proposal | proposal |
| v₀ = 100% | proposal | proposal | proposal |

제한 속도가 50 km/h라면 목표 속도 다섯 가지는 10, 20, 30, 40, 50 km/h입니다. 위 그림의 오른쪽 상자에 횡방향으로 옮긴 proposal들이 나란한 곡선으로 그려져 있습니다.

**필요한 이유.** 설정 하나로 돌리는 규칙 하나는 깨지기 쉽습니다. 같은 규칙을 싸게 열다섯 가지로 바꿔 돌리면 "간다", "천천히 간다", "거의 멈춘다", "옆으로 조금 비킨다"를 모두 덮을 수 있습니다. 그중 무엇을 고를지는 결과를 알 수 있는 scoring 단계로 미룹니다. Proposal을 4초 길이로 제한한 것은 다음 두 단계의 비용을 줄이기 위해서입니다.

![Figure 2 위쪽 절반의 오른쪽 부분. 점선 상자는 proposal N개 각각에 대해 반복됩니다. "Simulation"은 controller와 차량 모델로 ego 차량(빨강)을 proposal을 따라 앞으로 굴려 보는 단계이고(흐린 상자가 미래 pose), "Scoring"은 그 결과를 검사하는 단계입니다. 여기서는 예측된 agent(파랑)와의 충돌(별 모양)이 예상됩니다. 오른쪽: 선택된 trajectory(초록 waypoint). (논문 그림)](fig7.jpg)

### 4단계: Proposal 시뮬레이션

**입력**은 proposal 15개이고, **출력**은 시뮬레이션 rollout 15개, 즉 차가 실제로 지나갈 것으로 예상되는 경로입니다.

nuPlan에서 trajectory는 LQR controller에서 action을 받아 오고 kinematic bicycle model로 차를 움직이는 과정을 반복해서 실행됩니다. PDM은 각 proposal을 같은 2단계 파이프라인을 더 빠르게 다시 구현한 것에, 같은 parameter로 통과시킵니다.

**필요한 이유.** 대부분의 planner가 건너뛰는 단계입니다. Proposal은 이상적인 곡선입니다. 차는 그 곡선을 정확히 따라가지 않습니다. Controller는 늦게 반응하고, 코너를 안쪽으로 돌고, 옆으로 밀립니다. 이상적인 곡선에 점수를 매기면, 충돌이 없어 보이는 proposal을 골랐는데도 실제로는 부딪힐 수 있습니다. Rollout에 점수를 매긴다는 것은 논문의 표현대로 "closed-loop에서 예상되는 움직임"을 평가한다는 뜻입니다.

### 5단계: Scoring

**입력**은 rollout 15개와 agent 예측이고, **출력**은 proposal마다 숫자 하나입니다.

Rollout마다 교통 규칙 준수, 진행 거리, 승차감이 좋을수록 점수가 높아집니다. 논문은 이 scoring 함수가 "nuPlan의 평가 지표와 매우 비슷하다"고 밝히고, 정확한 형태는 supplementary에 실었습니다. 지표에 대한 설명으로 미루어 어떤 종류의 함수인지는 말할 수 있습니다. 곱셈 벌점(예측과의 충돌, 주행 가능 영역 이탈, 역주행)에 진행 거리, time-to-collision, 승차감 같은 항의 가중 평균을 곱한 형태입니다.

Proposal이 횡방향과 종방향으로 다양하기 때문에 점수로 고를 선택지가 생깁니다. Planner는 예측된 agent와의 충돌을 피할 수 있고, controller가 직전 plan을 정확히 따라가지 못해 생긴 drift도 바로잡을 수 있습니다.

### 6단계: 선택

**입력**은 점수 15개이고, **출력**은 8초 길이의 trajectory 하나입니다.

점수가 가장 높은 proposal을 해당 IDM policy로 4초에서 8초 전체까지 연장합니다. 안전장치가 하나 있습니다. 가장 좋은 proposal조차 2초 안에 충돌할 것으로 예상되면 출력을 급제동으로 덮어씁니다.

한 주기 전체에 91 ms가 걸립니다. 기본 IDM은 27 ms입니다.

### 7단계: 예측 모델 PDM-Open

별개의 모델이고, 한 가지 질문에 답하려고 만들었습니다. 사람의 trajectory를 잘 예측하는 데 필요한 최소한은 무엇일까요?

```flow
7. PDM-Open | MLP가 centerline과 ego history를 받아 8초 동안의 waypoint를 출력합니다. 다른 agent에 대한 정보는 전혀 받지 않습니다.
8. PDM-Hybrid | 같은 구조의 MLP가 PDM-Closed의 waypoint에 offset을 더하되, 처음 2초 이후에만 더합니다.
```

| | PDM-Open |
|---|---|
| 입력 1 | 1단계의 centerline c. 1 m 간격으로 120 m까지 sampling합니다 |
| 입력 2 | Ego history h. 지난 2초 동안의 위치, 속도, 가속도를 5 Hz로 담습니다 |
| Network | 각 입력을 512차원 벡터로 linear projection하고, 둘을 이어 붙인 뒤, 512차원 hidden layer가 2개인 MLP에 넣습니다 |
| 출력 | 0.5초 간격으로 8초 동안의 waypoint. w_Open = φ_Open(c, h) |
| 학습 | 사람이 간 trajectory에 대한 L1 loss, 약 17만 7천 개의 scenario |
| 실행 시간 | 7 ms |

왜 120 m일까요? 논문의 근거는 속도가 15 m/s까지 올라가고 horizon이 8초라는 것이고, 15 × 8 = 120입니다.

다른 차량, 보행자, 신호등, 지도의 나머지 부분은 입력으로 전혀 받지 않습니다. 설계부터 기존의 학습 기반 planner보다 훨씬 단순한데도 open-loop 점수는 가장 높습니다.

### 8단계: 결합 모델 PDM-Hybrid

**입력**은 PDM-Closed의 trajectory, centerline, ego history이고, **출력**은 최종 8초 trajectory입니다.

![Figure 2 아래쪽 절반. PDM-Hybrid. PDM-Closed의 trajectory(초록), centerline(주황), ego history(빨강)가 각각 linear layer를 거쳐 MLP φ_Offset에 들어갑니다. MLP가 출력한 offset(보라색 화살표)은 뒤쪽 waypoint만 옮기고, 그 결과가 오른쪽의 최종 출력입니다. (논문 그림)](fig3.jpg)

두 번째 MLP인 PDM-Offset은 구조가 PDM-Open과 같고, PDM-Closed의 waypoint를 받기 위한 linear projection이 하나 더 있습니다. 이 MLP가 waypoint마다 보정량을 예측합니다.

```
w_Hybrid(t) = w_Closed(t) + 1[t > C] · φ_Offset(w_Closed, c, h)(t)
```

1[t > C]는 t가 **correction horizon** C보다 뒤이면 1, 아니면 0입니다. 기본값은 C = 2 s입니다. 말로 풀면, 처음 2초의 규칙 기반 waypoint는 그대로 두고 그 뒤에만 학습된 offset을 더합니다. Figure 2 아래쪽 절반의 맨 오른쪽 "Output" 그림을 보면 앞쪽 waypoint는 여전히 초록(규칙 기반)이고 뒤쪽 waypoint는 보라(offset으로 옮겨진 것)입니다.

두 줄짜리 예시입니다(이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다). t = 1.5 s의 waypoint가 (14.0, 0.0)이면 MLP가 무엇을 출력하든 (14.0, 0.0)으로 남습니다. t = 6 s의 waypoint가 (60.0, 0.0)이고 MLP가 offset (−4.0, +3.2)를 출력하면 최종 waypoint는 (56.0, 3.2)가 되어, 사람이 갔을 법한 차선에 더 가까워집니다.

**통하는 이유.** nuPlan의 LQR controller는 action을 정할 때 trajectory의 처음 2초만 씁니다. 그래서 차는 PDM-Closed와 완전히 똑같이 달리지만, OLS가 평가하는 8초 예측은 사람의 주행에 더 가까워집니다. 전체 실행 시간은 96 ms입니다.

저자들은 hybrid를 모듈형으로 설명합니다. PDM-Open 자리에 다른 예측 모델을 넣어도 됩니다. Challenge에 제출한 버전은 그 자리에 GC-PGP를 썼습니다.

## 예시로 따라가기

**1부. PDM-Closed의 planning 한 주기.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 제한 속도는 50 km/h이고, 30 m 앞에 주차된 승합차가 ego 차선의 오른쪽을 침범하고 있습니다. Proposal 15개 가운데 네 개만 보겠습니다.

| Proposal (목표 속도, offset) | 시뮬레이션 결과 | 점수 |
|---|---|---|
| 100%, 0 m | 2.6초에 승합차의 예측 box와 충돌 | 0 (충돌 벌점) |
| 100%, 오른쪽 1 m | 승합차와 더 일찍 충돌 | 0 |
| 20%, 0 m | 4초 안에 충돌은 없지만 거의 나아가지 못함 | 0.45 |
| 100%, 왼쪽 1 m | 승합차를 여유 있게 지나고 진행 거리도 최대 | 0.90 |

Planner는 마지막 proposal을 출력합니다. 여기서 일을 해낸 것이 무엇인지 봐야 합니다. 정교한 모델이 아니라, 선택지 몇 개를 시도해 보고 각각을 실제 controller를 거쳐 예측과 대조해 본 절차입니다. 15개가 모두 2초 안에 충돌한다면 급제동이 그 자리를 대신합니다.

**2부. 논문의 scenario (Figure 1)를 줄별로 보기.** 점선이 사람이 운전한 경로입니다. 커브를 돌아 한 차선을 따라 계속 갑니다. IDM의 centerline 탐색은 사람과 다른 차선을 골랐습니다.

![Figure 1 위쪽 줄. t = 0, 0.5, 3 s에서의 IDM. 세 장면 모두 초록색 plan이 사람이 간 점선보다 그림에서 아래쪽, 즉 다른 차선을 따라갑니다. 빨간 차는 초록 선을 따라가고 3 s에도 회색 주행 가능 영역 위에 있습니다. (논문 그림)](fig4.jpg)

![Figure 1 아래쪽 줄. 같은 세 시점(왼쪽부터 t = 0, 0.5, 3 s)에서의 PDM-Open. t = 0에서는 초록색 예측이 사람이 간 점선과 거의 겹칩니다. 0.5 s에서는 조금 옮겨진 차에서 예측이 시작되고 휘는 모양도 달라집니다. 3 s에서는 빨간 차가 옆으로 틀어진 채 흰색 교통섬에 걸쳐 있고, 회색 주행 가능 영역을 벗어났습니다. (논문 그림)](fig5.jpg)

| 시각 | IDM (위쪽 줄) | PDM-Open (아래쪽 줄) |
|---|---|---|
| 0 s | 사람과 다른 차선을 따라 계획합니다. 점선과 많이 떨어져 있습니다. | 사람이 간 차선을 따라 계획합니다. 점선과 거의 겹칩니다. |
| 0.5 s | 여전히 자기 차선 위에 있습니다. | 차가 직전 예측에서 조금 벗어났고, 새 예측은 그 벗어난 위치에서 이어집니다. |
| 3 s | 도로 위에서 계속 주행합니다. | 주행 가능 영역 밖에 있습니다. |
| 결과 | OLS는 낮고 CLS는 높음 | OLS는 높고 CLS는 낮음 |

두 점수에서 문제가 되는 원인이 서로 다릅니다. IDM이 OLS를 잃는 이유는 똑같이 타당한 다른 차선을 골랐기 때문입니다. 올바른 주행을 "틀리게" 예측한 셈입니다. PDM-Open이 CLS를 잃는 이유는 자신의 예측이 다시 자신의 입력으로 돌아오기 때문입니다. 0.5초 뒤 차는 학습 데이터와 조금 다른 state에 있고, 다음 예측은 조금 더 나빠지며, 이 오차가 쌓여 결국 차가 도로를 벗어납니다.

**3부. 학습이 plan의 어디까지 손대도 되는가?** 아래는 correction horizon C를 바꿔 가며 측정한 PDM-Hybrid의 점수이고, 논문에 실린 값입니다.

| C | CLS-R | OLS |
|---|---|---|
| 0 s (모든 waypoint를 보정) | 58 | 87 |
| 2 s (기본값) | 92 | 84 |
| 2.5 s | 92 | 84 |
| 3 s | 92 | 72 |

학습된 offset이 처음 2초를 건드리면 주행 점수가 92에서 58로 무너집니다. 보정을 너무 늦게 시작하면 예측 점수가 나빠집니다. C = 2 s는 controller가 더 이상 보지 않는 지점과 정확히 일치합니다.

## 결과

저자들은 **Val14**라는 benchmark를 정의합니다. 공식 leaderboard가 쓰는 scenario 유형 14가지마다 validation scenario를 최대 100개씩 뽑은 것이고, 모두 1,118개입니다(100개가 안 되는 유형도 있습니다). 학습에는 70가지 유형 전체에서 유형마다 최대 4천 개씩, 모두 약 17만 7천 개의 scenario를 씁니다. 저자들의 제출 모델은 Val14와 비공개 leaderboard에서 거의 같은 점수를 받았으므로, Val14는 leaderboard를 대신하기에 충분합니다.

Baseline은 모두 ego-forecasting으로 학습한 모델입니다.

| Baseline | 장면 입력 | Planning 방식 |
|---|---|---|
| Urban Driver | Polygon | PointNet layer로 polygon을 encoding하고, multi-head attention block을 거친 뒤 linear layer가 trajectory를 출력합니다. 여기서는 open-loop 설정으로 학습했습니다. |
| GC-PGP | Lane graph | 경로 제약을 따르는 lane graph 순회에서 나온 trajectory proposal을 clustering하고, 가장 가능성이 높은 cluster의 중심을 돌려줍니다 |
| PlanCNN | Raster 영상 | CNN이 raster 격자에서 waypoint를 예측합니다. Ego state는 입력으로 받지 않습니다 |

**Val14 주요 비교 (논문 Table 2)**

| Planner (입력) | CLS-R / CLS-NR | OLS | 시간 (ms) |
|---|---|---|---|
| Urban Driver (polygon) | 50 / 53 | 82 | 64 |
| GC-PGP (lane graph) | 55 / 59 | 83 | 100 |
| PlanCNN (raster) | 72 / 73 | 64 | 43 |
| IDM (centerline) | 77 / 76 | 38 | 27 |
| PDM-Open (centerline) | 54 / 50 | **86** | 7 |
| PDM-Closed (centerline) | **92 / 93** | 42 | 91 |
| PDM-Hybrid (centerline) | **92 / 93** | 84 | 96 |
| PDM-Hybrid 초기 버전 (lane graph, GC-PGP) | 92 / 93 | 84 | 172 |
| Log replay (사람) | 80 / 94 | 100 | – |

**한 방법 안에서 나타나는 trade-off (Table 1)**

| 변형 | CLS-R / CLS-NR | OLS |
|---|---|---|
| IDM, 최대 가속도 1.0 m/s² | 77 / 76 | 38 |
| IDM, 최대 가속도 0.1 m/s² | 54 / 66 | 48 |
| PDM-Open, 현재 ego state만 | 51 / 50 | 69 |
| PDM-Open + history | 38 / 34 | 72 |
| PDM-Open + centerline | 54 / 53 | 85 |
| PDM-Open + centerline + history | 54 / 50 | 86 |

**PDM-Closed의 각 요소가 얼마나 기여하는가 (Table 4b)**

| 변형 | CLS-R | 시간 (ms) |
|---|---|---|
| PDM-Closed 전체 | 92 | 91 |
| 횡방향 offset 없음 (proposal 5개) | 89 | 55 |
| 속도 다양성 없음 (proposal 3개) | 88 | 64 |
| Agent 예측 없음 | 86 | 90 |

**PDM-Open에 필요한 것 (Table 4c)**

| 변형 | OLS |
|---|---|
| 기본 설정 (centerline 120 m, 1 m 간격, 512차원 MLP) | 86 |
| 더 짧은 centerline (30 m) | 84 |
| 더 성긴 centerline (10 m 간격) | 86 |
| 더 작은 MLP (hidden layer 256차원) | 84 |

**2023 nuPlan challenge (Table 3)**

| 참가 모델 | CLS-R / CLS-NR / OLS | 종합 |
|---|---|---|
| PDM-Hybrid (초기 버전) | 93 / 93 / 83 | **90** |
| hoplan | 89 / 88 / 85 | 87 |
| pegasus_multi_path | 82 / 85 / 88 | 85 |
| Urban Driver | 68 / 70 / 86 | 75 |
| IDM | 72 / 75 / 29 | 59 |

이 수치는 다음과 같이 읽으면 됩니다.

- **주요 비교 표를 어느 열로 정렬하느냐에 따라 순위가 뒤집힙니다.** OLS가 가장 높은 세 값(86, 84, 83)을 낸 planner의 CLS-R은 54, 92(특수한 경우인 hybrid), 55입니다. 순수하게 운전을 가장 잘하는 IDM과 PDM-Closed는 OLS가 가장 낮습니다(38과 42).
- **IDM만으로도 closed-loop에서 가장 좋은 학습 기반 planner를 이깁니다**(CLS-R 77 대 PlanCNN의 72). PlanCNN은 학습 기반 planner 가운데 OLS가 **가장 낮은** 모델이기도 합니다. 저자들은 PlanCNN이 ego state를 입력으로 받지 않아서 OLS를 내주고 CLS를 얻었을 것으로 추측합니다. 또 이 분야가 graph 입력과 벡터 입력을 점점 선호하는 것과 달리, raster 입력이 closed-loop 주행에서 뚜렷하게 불리하지 않다는 점도 짚습니다.
- **Trade-off는 한 방법 안에서도 나타납니다.** IDM을 더 완만하게(a = 0.1) 만들면 OLS는 10점 오르고 CLS-R은 23점 떨어집니다. PDM-Open에 ego history를 주면 OLS는 1–3점 오르지만 closed-loop 점수는 한 번도 오르지 않습니다(centerline이 없는 경우 CLS-R이 51에서 38로 떨어집니다).
- **예측 성능을 만드는 것은 centerline입니다.** Centerline을 넣으면 PDM-Open의 OLS가 69에서 85로 오릅니다. 나머지 요소가 더하는 것은 1점입니다. 10 m마다 점 하나인 성긴 centerline으로도 충분하고(86), centerline을 짧게(30 m) 하거나 MLP를 줄이면 2점이 떨어집니다.
- **PDM-Closed는 IDM보다 15–17점 높습니다**(92–93 대 76–77). Agent 예측을 빼면 CLS-R이 6점 떨어지고(92 → 86), 속도의 다양성을 빼면 4점, 횡방향 offset을 빼면 3점 떨어집니다. 어느 한 요소가 개선을 다 설명하지는 않습니다. 예측의 기여가 가장 크고 시간은 거의 들지 않습니다.
- **시간이 드는 것은 proposal입니다.** Proposal이 5개 또는 3개이면 planner는 91 ms가 아니라 55 ms 또는 64 ms가 걸립니다. (표에 적은 proposal 개수는 속도 5가지 × offset 3가지에서 우리가 계산한 값입니다.)
- **Reactive closed-loop에서는 사람의 로그를 재생한 것보다도 높습니다**(92 대 80). 논문의 설명은 원인의 일부만 다룹니다. nuPlan의 controller가 주어진 trajectory에서 가끔 벗어나는데, PDM은 controller를 거친 **뒤의** 움직임으로 proposal에 점수를 매긴다는 것입니다. 나머지에 대한 우리의 해석은 이렇습니다. Reactive 설정에서는 다른 차량이 IDM agent여서 로그와 다르게 움직이고, 그대로 재생한 사람의 trajectory가 이 차량들과 부딪힐 수 있습니다. 로그가 일관되게 유지되는 non-reactive 설정에서는 log replay가 94점입니다.
- **PDM-Hybrid가 바꾸는 것은 주행이 아니라 OLS입니다.** OLS는 42에서 84로 오르고 CLS는 그대로입니다. 저자들도 이 점을 숨기지 않습니다.
- **Challenge에 제출한 모델**은 예측 모듈로 GC-PGP를 쓴 초기 버전이었습니다(96 ms가 아니라 172 ms). 25개 팀 가운데 1위였습니다. 종합 점수는 세 점수의 평균이고 (93 + 93 + 83) / 3 ≈ 90입니다. OLS는 조금 뒤졌지만 closed-loop 주행으로 이겼습니다. 저자들은 상위 팀이 모두 학습 기반 예측에 규칙 기반 후처리를 결합했다고 덧붙입니다.
- **Leaderboard의 baseline을 Val14와 비교하면 안 됩니다.** IDM은 leaderboard에서 72 / 75 / 29이고 Val14에서 77 / 76 / 38입니다. Leaderboard의 IDM과 Urban Driver는 nuPlan 팀이 돌린 것이어서 학습 데이터와 hyperparameter가 다를 가능성이 큽니다.

## 한계

- **차선 변경을 하지 않습니다.** nuPlan에서는 두 차선 사이에 걸쳐 있다가 충돌해 큰 벌점을 받는 일이 잦아서, PDM은 차선 변경을 아예 시도하지 않습니다.
- **특권 정보를 입력으로 받습니다.** HD map과 ground-truth perception을 씁니다. Localization 오차, 지도 오류, 놓친 검출이 없습니다. 저자들도 규칙 기반 방법을 실제 차량에 올리는 일은 여전히 큰 과제라고 말합니다.
- **시뮬레이터가 하나뿐이고, 알려진 결함이 있습니다.** Non-reactive agent는 ego 차량을 무시하므로 지나치게 공격적입니다. Reactive agent는 IDM으로 움직이고 centerline만 따라가므로 지나치게 수동적입니다. Planner가 사람의 로그보다 빨리 달리면 물체가 눈앞에 갑자기 나타납니다.
- **Scoring 함수가 benchmark에 맞춰져 있습니다.** PDM-Closed는 자신을 평가하는 지표와 비슷한 함수로 proposal에 점수를 매기고, benchmark가 쓰는 controller로 시뮬레이션합니다. 엔지니어링으로는 훌륭하지만, 92점의 일부는 시험 문제를 미리 안 덕분이라고 봅니다(우리의 해석).
- **학습 기반 baseline이 약한 방식이 정해져 있습니다.** 모두 imitation으로 학습한 ego-forecasting 모델을 "그대로" 쓴 것입니다. 논문이 보인 것은 이 방식이 nuPlan에서 운전을 잘 못한다는 사실입니다. 어떤 학습 기반 planner도 운전을 잘할 수 없다는 것을 보인 것은 아니고, 저자들도 개선의 여지가 있다고 말합니다.
- **PDM-Hybrid가 개선하는 것은 운전 실력이 아니라 숫자입니다.** 저자들이 말하려는 바가 바로 그것이지만, challenge에서 우승한 hybrid 모델이 benchmark 설계가 만들어 낸 결과물이라는 뜻이기도 합니다.
- **일반화는 검증하지 않았습니다.** Held-out split 말고는 시험한 것이 없습니다. 처음 보는 도시, 새로운 scenario 유형, 실제 차량에서의 실험은 없습니다.
- **핵심 세부 사항이 본문 밖에 있습니다.** IDM의 hyperparameter와 scoring 함수는 supplementary에 있습니다. 본문에는 둘 다 없고, 실행 시간을 잰 하드웨어도 없습니다. 코드는 공개되어 있습니다.

## 궁금할 만한 질문

**Q. 예측을 잘할수록 운전을 못한다니, 거꾸로 된 것 아닌가요?**
두 가지 효과가 겹칩니다. 첫째, 예측은 사람이 마침 선택한 한 가지 행동을 기준으로 채점합니다. 그래서 다르지만 타당한 차선을 고른 planner(Figure 1의 IDM)는 "틀린" 것이 됩니다. IDM이 사람을 더 닮게 하려고, 예를 들어 사람처럼 완만하게 가속하게 하면(a = 0.1) 진행 거리가 줄어 CLS-R이 23점 떨어집니다. 둘째, 기록된 trajectory를 맞히는 것만 배운 모델은 자신의 실수를 본 적이 없습니다. Closed-loop에서는 작은 오차가 입력으로 되돌아와 커집니다(Figure 1의 PDM-Open).

**Q. 이 논문은 planning에 학습이 쓸모없다고 말하나요?**
아닙니다. Planner를 학습하는 가장 흔한 방식인 imitation 기반 ego-forecasting이 nuPlan에서 그대로 쓰면 운전을 잘 못하고, open-loop 점수가 이 사실을 가린다고 말합니다. 저자들은 앞으로 hybrid 방식이 늘어날 것으로 보고, imitation 기반 방법을 개선할 것을 주문합니다. 우승한 자신들의 모델에도 학습된 부분이 들어 있습니다. 다만 그 부분은 예측만 개선합니다.

**Q. Centerline만으로 어떻게 사람의 8초 주행을 예측할 수 있나요?**
8초 구간에서 오차의 가장 큰 부분은 차가 어느 경로를 따라가느냐이고, 경로의 centerline이 그 답을 줍니다. 논문은 PDM-Open이 다른 방법보다 긴 horizon의 차선 추종을 정확히 한다고 말합니다. 논문이 인용한 nuScenes 연구에서는 장면 정보 없이 ego의 dynamic state만 받는 MLP가 이미 경쟁력 있는 성능을 냈습니다. 이 논문은 여기에 한 가지를 더합니다. nuPlan의 긴 horizon에서는 장면 정보를 모두 빼면 성능이 떨어지고(OLS 69–72), centerline을 넣으면 해결된다는 것입니다(85–86).

**Q. PDM-Closed가 어떻게 사람의 로그보다 높은 점수를 받나요?**
Reactive 설정에서만 그렇습니다(92 대 80). Non-reactive 설정에서는 로그가 94점, PDM이 93점입니다. 논문이 밝힌 이유는 LQR controller가 주어진 trajectory에서 가끔 벗어나는데 PDM은 시뮬레이션한 rollout에 점수를 매겨 이를 미리 반영한다는 것입니다. 여기에 우리의 해석을 더하면, 재생되는 로그는 IDM이 운전하는 주변 차량이 원래 기록과 다르게 움직여도 반응할 수 없습니다.

**Q. Correction horizon은 왜 하필 2초인가요?**
nuPlan의 LQR controller가 trajectory의 처음 2초만 읽기 때문입니다. 그 뒤의 waypoint는 차의 움직임에 영향을 주지 않으므로 학습 모델이 마음대로 바꿔도 됩니다. Ablation이 이를 확인해 줍니다. 0초부터 보정하면 CLS-R이 34점 떨어지고, 3초까지 기다리면 OLS가 12점 떨어집니다.

**Q. PDM-Closed는 nuPlan에 과적합된 것 아닌가요?**
우리의 해석으로는 일부 그렇습니다. nuPlan의 controller로 시뮬레이션하고, nuPlan의 지표를 본뜬 함수로 점수를 매기며, 지표가 벌점을 주기 때문에 차선 변경을 피합니다. 다만 발상 자체(규칙 기반 proposal 여러 개, 실제 controller를 거친 forward simulation, scoring)는 일반적입니다. 92점이라는 숫자를 다른 환경에서 그대로 기대할 수는 없습니다.

**Q. 직접 돌려 보려면 무엇이 필요한가요?**
코드는 논문 첫 페이지에 적힌 tuplan_garage 저장소에 있고, nuPlan devkit과 데이터셋 위에서 동작합니다. PDM-Closed에는 학습된 부분이 없으므로 아무것도 학습할 필요가 없습니다. PDM-Open과 PDM-Offset은 17만 7천 개 scenario split으로 학습하는 작은 MLP입니다.

## 실전 관점

**주차 스택에서의 위치.** PDM-Closed의 실체는 작고 구조화된 sample 집합을 쓰는 sampling-based planner입니다. 규칙 하나에서 trajectory 15개를 만들고, forward simulation을 한 뒤 점수를 매깁니다. sampling 기반 주차 planner가 원래 동작하는 방식과 가깝습니다. 학습 기반 sampler가 얻을 교훈은 무엇을 보고해야 하는가입니다. Network가 시연 trajectory를 얼마나 잘 재현하는지가 아니라 closed-loop 성공률과 planning 시간을 보고해야 합니다. "시뮬레이션한 뒤 점수 매기기"는 좁은 공간용 주차 planner에도 의미가 있습니다. 계산상으로는 충돌이 없는 path라도 tracking controller의 오차를 넣으면 충돌할 수 있기 때문입니다.

**실제 차에서 문제가 될 부분.**

- **Centerline이 없습니다.** 주차장과 사유지 도로는 semi-structured 환경이어서, PDM의 뼈대인 차선 centerline이 없는 경우가 많습니다. 가장 가까운 대응물은 Rural Postman 경로 계획(ITSC 2019)에서 쓴 주차장 도로 graph입니다.
- **후진이 없습니다.** IDM에는 기어 변경도, 여러 번 꺾어 들어가는 기동도 없습니다. PDM-Closed는 주차 planner가 아닙니다.
- **완벽한 perception을 가정합니다.** nuPlan에서는 AVM 연구와 SLAM 연구가 다루는 localization 문제가 아예 드러나지 않습니다. 등속 예측은 주차된 차 사이에서 걸어 나오는 보행자에게도 잘 맞지 않습니다.
- **Controller 모델.** 시뮬레이션 단계에서 이득을 보려면 저속에서 해당 차의 tracking controller와 차량이 어떻게 움직이는지를 정확히 모델링해야 합니다.

**일주일 안에 해 볼 실험.** CARLA에서 주차장 통로 주행용으로 PDM-Closed 방식의 baseline을 만듭니다. 주차장 도로 경로를 따라가면서 속도 5가지와 횡방향 offset 3가지로 IDM proposal을 만들고, 차의 tracking controller로 시뮬레이션한 뒤 점수를 매깁니다. 이 baseline을 sampling-based planner, imitation learning policy와 closed-loop에서 성공률, 충돌, 승차감으로 비교합니다. 규칙 기반 proposal 15개가 통로에서 sampling-based planner와 비슷한 성능을 낸다면, 정말 어려운 부분은 주차 기동 자체라는 결론을 얻습니다.

**논문 아이디어.** PDM이 손으로 만든 proposal을 학습된 trajectory 분포에서 뽑은 sample로 바꾸고, "시뮬레이션한 뒤 점수 매기기" 단계는 그대로 둡니다. 그리고 centerline proposal을 만들 수 없는 좁고 비정형적인 공간에서 시험합니다. 학습된 분포의 open-loop 정확도로 closed-loop 주차 성공을 예측할 수 있는지는 아직 답이 없는 질문이고, 측정하기도 쉽습니다. 예측할 수 없다는 결과가 나와도 그 자체로 논문이 됩니다.

**2026년의 독자가 가져갈 것.** 습관 세 가지입니다. 학습 기반 planner는 반드시 closed-loop에서 평가하고, displacement error만으로 판단하지 않습니다. 논문은 이 대목에서 UniAD를 인용합니다. 이 목록의 또 다른 고전이고 open-loop 수치만 보고한 논문입니다. 강한 규칙 기반 baseline을 항상 포함하고, 제안 방법만큼 공들여 튜닝합니다. 후보 trajectory는 실제 controller와 차량 모델에 통과시킨 **뒤에** 점수를 매깁니다.

## 용어 정리

- **Open-loop 평가 / closed-loop 평가**: 재생되는 로그와 예측을 비교하는 평가 / planner가 시뮬레이션에서 실제로 운전하는 평가.
- **OLS, CLS-NR, CLS-R**: nuPlan의 open-loop 점수, 그리고 주변 차량이 non-reactive일 때와 reactive(IDM)일 때의 closed-loop 점수. 모두 0–100점입니다.
- **Ego-forecasting**: ego 차량 자신의 미래 trajectory를 예측하는 과제. 보통 사람 운전자를 모방해 학습합니다.
- **IDM (Intelligent Driver Model)**: 속도와 앞차와의 간격으로 가속도를 정하는 고전적인 차간 거리 유지 규칙.
- **Centerline**: 경로를 따라가는 차선들의 가운데 선. 모든 PDM 모델의 바탕이 되는 곡선 하나입니다.
- **Proposal**: 후보 trajectory 하나. PDM-Closed는 15개를 만들어 가장 좋은 것을 남깁니다.
- **Correction horizon C**: PDM-Hybrid가 규칙 기반 waypoint를 수정할 수 있게 되는 시점(2 s).
- **PDM-Closed / PDM-Open / PDM-Hybrid**: 규칙 기반 planner / centerline만 보는 예측용 MLP / 둘을 결합한 모델.
