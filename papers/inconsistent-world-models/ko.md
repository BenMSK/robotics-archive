> **TL;DR** Off-road 로봇의 cost map은 깜빡입니다. 어떤 cell이 한 planning 주기에는 장애물이었다가 다음 주기에는 빈 공간이 됩니다. 그래서 최신 지도만 믿는 planner는 장애물 왼쪽으로 갔다가 오른쪽으로 갔다가를 반복합니다. 이 논문은 최근 지도 두세 장을 "hypothesis"로 보관하고, 그중 한 장에서라도 비어 있는 cell은 lattice 탐색이 지나갈 수 있게 합니다. 대신 각 경로에는, 사라진 장애물이 진짜여서 우회해야 할 때의 비용까지 평균해서 매깁니다. 기록된 planning 문제 221개를 지도 세 장으로 풀었을 때 최종 방법(GEGRH)은 세 지도의 장애물을 전부 피하는 방식보다 path duration이 18.7% 짧고, 계획 시간도 0.41초에서 0.29초로 줄었습니다.

| 한눈에 보기 | |
|---|---|
| **과제** | 연속한 cost map들이 장애물 위치를 서로 다르게 말할 때 주행 가능한 path를 계획하기 |
| **입력 → 출력** | 최근 cost map 2–3장, 출발 state, 목표 → 최신 지도에서 충돌이 없고 kinodynamic 제약을 만족하는 trajectory 하나 |
| **핵심 아이디어** | 어느 한 지도에서라도 비어 있으면 edge를 확장합니다. 그 뒤 후보 경로의 비용을 지도별로 구해 평균하고, 충돌하는 지도에서는 sub-search로 우회로를 찾아 그 비용을 씁니다 |
| **실험 환경** | Clearpath Warthog UGV의 비정형 off-road 현장 시험에서 기록한 planning 문제 221개를 지도 2장, 3장으로 다시 풀었습니다 |
| **대표 결과** | 지도 3장 기준 path duration 36.47초(전부 피하는 baseline은 44.87초, −18.72%), 계획 시간 0.29초(baseline 0.41초, −29.27%). 최신 지도만 쓰는 planner는 0.12초에 33.55초짜리 path를 냅니다 |
| **코드** | 언급 없음 |

## 왜 이 논문인가

차가 실내 주차장을 천천히 지나갑니다. 어떤 perception 프레임에서는 기둥 그림자가 장애물로 분류되고, 다음 프레임에서는 빈 공간이 되고, 그다음에는 다시 장애물이 됩니다. Planner는 매 주기 최신 지도로 다시 계획하므로 path가 "장애물" 왼쪽으로 갔다가, 가운데로 갔다가, 오른쪽으로 갑니다. 핸들이 떨리고, tracking controller는 안정되지 못하고, 탑승자는 차를 믿지 못하게 됩니다.

흔히 쓰는 처방은 양극단 중 하나입니다. 최신 지도만 믿으면 지도가 깜빡일 때마다 계획이 뒤집힙니다. 한 번이라도 본 장애물을 모두 남겨 두면 빈 공간이 유령 장애물로 가득 차서, 로봇이 먼 길로 크게 돌아가거나 아예 path를 찾지 못합니다.

이 논문은 그 중간 지점을 deterministic graph search 안에서 찾습니다. 조정할 확률도 없고 학습할 모델도 없습니다. 짧고 솔직한 엔지니어링 논문입니다. 세 번의 시도를 차례로 보여 주면서 앞의 두 가지가 왜 느렸는지 분명히 말하고, 최종 방법이 baseline에 지는 사례도 싣습니다. 깜빡이는 occupancy를 보면서 계속 다시 계획하는 스택이라면 어디에나 적용할 수 있는 아이디어이고, 주차 planner도 그렇습니다.

## 먼저 알아둘 것

- **Cost map과 lethal cell.** Perception 시스템은 센서 데이터를 로봇 주변의 2D 격자로 바꿉니다. 각 cell에는 cost가 있고, **lethal**로 표시된 cell은 로봇이 닿으면 안 되는 장애물입니다. Planner는 이 격자를 통해서만 세상을 봅니다.
- **State lattice와 motion primitive.** Lattice planner는 격자 cell 위에서 탐색하지 않습니다. 차량이 실제로 실행할 수 있는 짧은 동작(**motion primitive**)을 미리 계산해 두고, 그 동작으로 이어진 차량 state 위에서 탐색합니다. KEASL (Kinodynamic Efficiently Adaptive State Lattice)은 같은 연구실에서 만든 그런 planner입니다. "Kinodynamic"은 속도 제약까지 지킨다는 뜻이고, edge cost는 이동 시간입니다.
- **A\*의 용어 네 가지.** 각 node에는 g-cost(여기서는 출발점에서 그 node까지 가는 시간), heuristic h(목표까지 남은 시간의 추정값), 그리고 f = g + h가 있습니다. OPEN list에는 확장을 기다리는 node가 들어 있고, 탐색은 항상 f가 가장 낮은 node를 확장합니다. CLOSED list에는 이미 확장한 node가 들어 있습니다. 각 node는 부모를 가리키는 **backpointer**를 가지고 있어서 목표에서 거꾸로 따라가면 path가 나옵니다.
- **ARA\* (Anytime Repairing A\*).** Heuristic에 1보다 큰 inflation factor를 곱한 A\*입니다. 그러면 탐색이 탐욕적으로 변해서, 최적이 아닐 수 있는 path로 목표에 빨리 도달합니다. 시간이 남으면 factor를 낮추고("deflate") 탐색을 계속해 path를 개선합니다. 이 논문에서는 factor가 2.0에서 시작하고 시간 제한은 1초입니다.
- **위상적으로 다른 path.** 장애물을 왼쪽으로 지나는 path와 오른쪽으로 지나는 path는 서로 다른 부류입니다. 장애물을 건너지 않고는 한쪽을 다른 쪽으로 연속적으로 변형할 수 없습니다. 이런 두 path의 cost가 거의 같으면 지도가 아주 조금만 바뀌어도 planner가 한 부류에서 다른 부류로 건너뜁니다. 이 논문이 다루는 진동이 바로 그 건너뜀입니다.
- **Lazy search.** 비용이 큰 검사를 후보 해가 나올 때까지 미루고, 그 후보만 검사하는 방식입니다. 논문의 변형 중 두 가지가 이전 지도를 이렇게 lazy하게 다룹니다.

## 문제

Planner에 들어오는 지도에는 노이즈가 있습니다. 논문은 원인으로 센서 노이즈, 가림, state estimation 오차, 불완전한 관측을 듭니다. 논문의 현장 지도(아래 Figure 2)를 보면 센서가 가장 믿을 만해야 할 로봇 가까이에서도 cell이 lethal과 free 사이를 오갑니다. State estimation 오차만으로도 장애물이 지도마다 조금씩 밀리거나 회전한 것처럼 보입니다.

Deterministic planner는 같은 입력에 같은 출력을 냅니다. 뒤집어 말하면 입력이 흔들리면 출력도 흔들립니다.

![Figure 2. 현장 시험에서 연속한 planning 주기 세 개. 각 그림은 최신 cost map을 진한 색으로(t = 0은 파랑, t = 1은 빨강, t = 2는 초록), 이전 지도들을 흐리게 깔아서 보여 줍니다. 노란 타원이 장애물 무리입니다. 최신 지도만으로 계획한 자홍색 path는 주기마다 장애물 무리의 다른 쪽으로 지나갑니다. Multi-hypothesis planner의 파란 path는 같은 쪽을 유지합니다. t = 0에서는 지도가 한 장뿐이어서 두 path가 같습니다. (논문 그림)](fig2.jpg)

| 접근 | 동작 방식 | 실패하는 지점 |
|---|---|---|
| Single hypothesis (SH): 최신 지도로만 계획 | 기본 KEASL + ARA\* | 지도가 깜빡이면 위상적으로 다른 path 사이를 오갑니다(Figure 2의 자홍색 path) |
| POMDP, belief-space planning | 세계 state에 대한 확률 분포를 유지하고 policy를 계산합니다 | 현장의 장거리 kinodynamic planning에는 계산이 너무 무겁고, 불확실성 모델이 필요하며, 지도가 바뀔 때마다 policy를 갱신해야 합니다 |
| Perception에서 해결: hysteresis, 또는 지도를 채워 주는 학습 모델 | Cost가 높은 cell을 일정 시간 유지하거나, 관측되지 않은 구조를 예측합니다 | 증상을 앞 단계에서 없애지만, 모델이 과신하면 위험 영역 분류가 오히려 일관되지 않을 수 있습니다 |
| 지도 sample 여러 개에서 따로 계획하고 총 cost가 가장 낮은 path를 선택 | Sample마다 path 하나를 만들고 그중에서 고릅니다 | 탐색 중에 여러 지도를 함께 고려하지 않으므로, 논문에 따르면 한 세계에 대해서만 상대적 최적성이 보장됩니다 |
| Valid in Every Hypothesis (VEH): 보관한 모든 지도의 모든 장애물을 피함 | Edge마다 모든 지도에 대해 충돌 검사를 합니다 | 지나치게 보수적입니다. 지도 세 장이면 빈 공간이 너무 좁아져 path가 길어지고 탐색이 시간 제한에 자주 걸립니다 |

VEH가 논문의 baseline이므로 어떻게 동작하는지 봐 둘 만합니다. Figure 3은 지도 세 장을 쓴 문제 하나입니다.

![Figure 3. 지도 세 장을 보관한 planning 문제 하나(초록 = 최신, 이전 두 장은 뒤에 흐리게 표시). 빨간 path가 SH입니다. 초록 지도만 쓰고 거의 직선으로 갑니다. 파란 path가 VEH입니다. 세 지도의 장애물을 모두 피해야 해서 위쪽으로 크게 돌아갑니다. (논문 그림)](fig3.jpg)

이 논문이 노리는 빈틈은 이것입니다. 이전 지도를 기억하되, 지도끼리 어긋나는 곳을 벽이 아니라 **값이 매겨진 위험**으로 다루는 planner입니다.

## 핵심 아이디어

보관한 지도 한 장 한 장을 **world hypothesis**라고 부릅니다. 최신 지도가 **primary** hypothesis이고, 그 앞의 한두 장이 **secondary**, **tertiary**입니다. 여기서 규칙 두 개가 나옵니다.

1. **최종 path는 primary hypothesis에서 충돌이 없어야 합니다.** 로봇이 지나가도 되는 곳에 대한 최종 결정권은 여전히 최신 지도에 있습니다.
2. **이전 hypothesis는 통과 가능 여부가 아니라 cost를 바꿉니다.** 어떤 경로가 최신 지도에서는 비어 있지만 이전 지도에서는 막혀 있다면 planner는 이렇게 묻습니다. "이전 지도가 맞았다면, 두 지도가 어긋나기 시작하는 지점에서 우회하는 데 얼마나 걸리는가?" 그리고 그 경로에 각 hypothesis에서의 cost를 **평균**한 값을 매깁니다.

예전에 장애물이었던 영역의 한가운데를 지나는 경로는 우회가 비싸므로 평균이 높습니다. 그 영역의 가장자리를 스치는 경로는 우회가 싸므로 평균이 낮습니다. 모든 지도가 동의하는 영역을 지나는 경로에는 추가 비용이 없습니다. 그래서 planner는 논란이 없거나 빠져나오기 쉬운 경로 쪽으로 기웁니다. 이런 경로는 다음 지도가 또 깜빡여도 덜 바뀝니다.

**비유.** 내비게이션 앱이 평소 다니던 지름길에 "도로 폐쇄" 표시를 켰다 껐다 한다고 합시다.

| 운전자 | 규칙 | 결과 |
|---|---|---|
| SH | 앱이 지금 보여 주는 것을 그대로 믿습니다 | 지름길 쪽으로 틀었다가, 돌아섰다가, 다시 틉니다 |
| VEH | 한 번이라도 폐쇄로 표시된 길은 절대 쓰지 않습니다 | 시내를 빙 도는 길고 안전한 이동 |
| 이 논문 | (열려 있을 때 걸리는 시간 + 닫혀 있어서 되돌아갈 때 걸리는 시간) / 2가 확실한 길보다 짧을 때만 지름길을 택하고, 빠져나갈 샛길이 있는 지름길을 선호합니다 | 대개 대안이 싼 경로를 꾸준히 유지합니다 |

| | 기존 (VEH) | 이 논문 (GEGRH) |
|---|---|---|
| Edge를 확장할 수 있는 조건 | 모든 지도에서 비어 있을 것 | 지도 중 하나에서라도 비어 있을 것 |
| 이전 지도의 장애물이 하는 역할 | 넘을 수 없는 벽 | Cost. 그 장애물 때문에 생길 우회의 값 |
| 최종 path의 충돌 없음이 보장되는 지도 | 모든 지도 | 최신 지도 |
| 추가 작업 | 충돌 검사가 늘어남 | 어긋나는 지도마다 sub-search(**Rerouter**) 한 번, 그리고 graph revision |

## 작동 방식

논문은 이 아이디어를 PEH, GEH, GEGRH 세 번에 걸쳐 발전시킵니다. 아래 pipeline은 최종판인 GEGRH입니다. 앞의 두 가지는 차이가 나는 단계 안에서 설명합니다. 그 둘이 실패한 이유가 최종 설계를 설명해 주기 때문입니다.

```flow
1. 최근 cost map 쌓기 | 최신 지도가 primary hypothesis이고, 그 앞의 한두 장이 secondary, tertiary입니다.
2. 낙관적으로 lattice 탐색 | KEASL + ARA\*가 hypothesis 중 하나에서라도 비어 있는 edge를 확장하고, 모든 node는 hypothesis마다 history를 하나씩 가집니다.
3. 후보를 모든 세계에서 검사 | Edge가 목표에 닿으면 후보 path를 각 hypothesis에 대해 검사하고 첫 divergence point를 찾습니다.
4. Reroute하고 cost 평균 | Path가 충돌하는 세계마다 sub-search가 divergence point에서 목표까지 계획하고, goal-edge cost는 평균값이 됩니다.
5. Graph 수정 | 후보를 edge 하나로 접고, divergence node에서 자라난 부분을 지우고, 후보를 OPEN에 다시 넣습니다.
6. Primary 세계에서 마무리 | 후보가 OPEN에서 가장 싼 node가 되면 primary hypothesis의 history에서 path를 읽어 냅니다.
```

### 1단계: 최근 cost map 쌓기

Planner는 planning 주기마다 최신 cost map을 받고 이전 한두 장을 보관합니다. 실험은 정확히 두 가지 설정만 다룹니다. 연속한 지도 두 장과 세 장입니다. 지도가 한 장이면 모든 변형이 기본 SH planning과 같아집니다.

각 지도는 "환경의 실제 상태에 대한, 계속 바뀌어 가는 가설"로 취급합니다. Hypothesis끼리 어긋나는 영역은 perception이 판단을 바꾼 곳입니다. 어떤 path를 따라가다가, 그 뒤로는 hypothesis들이 이 path에 대해 더 이상 같은 답을 내지 않게 되는 첫 node를 **divergence point**라고 부릅니다.

다루는 것은 lethal이냐 free냐의 불일치뿐입니다. 지면 높이나 semantic처럼 이진값이 아닌 차이는 향후 과제로 남겨 두었습니다.

### 2단계: 낙관적으로 lattice 탐색

바탕이 되는 탐색은 KEASL 그대로입니다. Motion primitive가 후보 확장을 만들고, 각 확장은 충돌 검사를 거친 뒤 속도 제약을 받고, 유효한 것만 graph에 들어가며, ARA\*가 f-cost 순서로 작업을 진행합니다.

바뀌는 것은 두 가지입니다.

**확장 규칙.** 비교를 위해 baseline인 VEH부터 보면, 새 node는 다음 검사를 통과해야만 들어갑니다(논문의 Algorithm 1).

```
n′이 모든 hypothesis에서 유효하면:    UpdateCost(n, n′);  OPEN.insert(n′)
```

새로운 세 변형은 반대 검사를 씁니다.

```
n′이 어느 한 hypothesis에서라도 유효하면:   UpdateCost(n, n′);  OPEN.insert(n′)
```

말로 풀면, VEH는 보관한 모든 지도의 장애물을 합친 것(합집합) 위에서 탐색하고, 새 변형들은 그 교집합 위에서 탐색합니다. 비어 있을 가능성이 있는 곳은 초반에 배제하지 않습니다.

**Node history.** KEASL에서 각 node는 부모를 가리키는 backpointer와, 출발점까지 거슬러 올라가는 확장 목록을 저장합니다. 여기서는 backpointer는 그대로 두고 history를 **hypothesis마다 하나씩** 저장합니다. 그러면 한 지도에서는 lethal이고 다른 지도에서는 free인 cell을 path가 지나갈 수 있고, 각 세계가 어디서부터 이 path와 어긋났는지가 세계별로 기록됩니다. 나중에 divergence point를 찾고 논란이 있는 영역을 돌아 path를 다시 이을 수 있는 것은 이 기록 덕분입니다.

### 3단계: 후보를 모든 세계에서 검사

세 번의 시도가 갈리는 지점이 여기입니다. 이전 지도를 **언제** 들여다보느냐가 다릅니다.

**첫 번째 시도, PEH (Per-Edge Hypothesis): edge마다.** 확장 n → n′이 어떤 hypothesis에서 유효하지 않으면, **Rerouter**라는 sub-search가 즉시 그 hypothesis 안에서 n에서 n′으로 가는 길을 계획합니다. Rerouter는 주어진 두 state 사이에서 돌리는 보통의 planner이고, 그 결과는 edge로 저장됩니다. n′의 cost는 hypothesis별 확장 cost의 평균이 됩니다. Figure 4가 간단한 경우입니다.

![Figure 4. PEH, 경우 1. 체크무늬는 secondary hypothesis에만 있는 장애물이고 edge 하나 안에 들어갑니다. 실선은 primary hypothesis에서 유효한 n(0,0)에서 n(1,0)으로의 직선 edge입니다. 파선으로 그린 호는 secondary hypothesis에서 Rerouter가 장애물을 돌아 만든 edge입니다. n(1,0)의 cost는 두 값의 평균입니다. (논문 그림)](fig4.jpg)

더 어려운 경우는 장애물이 여러 node에 걸쳐 있을 때입니다(Figure 5). Secondary hypothesis에서는 n(1,3)에서 n(2,3)이나 n(3,3)으로 가는 edge를 만들 수 없습니다. 그 node들이 장애물 안에 있기 때문입니다. 탐색이 장애물 건너편의 n(4,3)까지 확장한 뒤에야 Rerouter가 hypothesis별 history를 거슬러 올라가 secondary 세계가 마지막으로 동의한 node인 n(1,3)을 찾고, n(1,3)과 n(4,3)을 장애물을 돌아서 연결할 수 있습니다.

![Figure 5. PEH, 경우 2. 체크무늬 장애물(secondary hypothesis에만 있음)이 node n(2,3), n(3,3), n(2,2), n(3,2)와 맨 윗줄을 덮고 있습니다. 실선은 n(0,3)에서 n(5,3)으로 곧장 가는 primary hypothesis trajectory입니다. 파선은 secondary hypothesis trajectory이고, n(1,3)에서 벗어나 맨 아랫줄을 따라갔다가 n(4,3)에서 다시 합류합니다. (논문 그림)](fig5.jpg)

PEH는 가장 철저한 버전입니다. Sub-search가 최적이고 시간이 무제한이라면 PEH의 해는 VEH의 해보다 cost가 크지 않다고 논문은 적습니다. 하지만 논란이 있는 edge마다 sub-search를 돌리는 것은 너무 느리고, 논문은 이 때문에 PEH를 현장 실험에 쓸 수 없었다고 말합니다.

**두 번째 시도, GEH (Goal-Edge Hypothesis): 목표에 도달했을 때만.** Lazy한 버전입니다. 탐색은 "어느 hypothesis에서든 비어 있는가"만 따지며 진행합니다. Edge가 마침내 목표로 확장되면 완전한 후보 path가 하나 생깁니다. 이때 비로소 그 path를 각 hypothesis에 대해 검사합니다. GEGRH도 이 시점을 그대로 씁니다.

따라서 3단계가 끝나면 planner는 후보 path 하나와, 후보가 충돌하는 hypothesis마다의 divergence point를 가지고 있습니다. Divergence point는 그 hypothesis와 후보가 갈라지기 직전의 마지막 node입니다.

### 4단계: Reroute하고 cost 평균

후보가 유효하지 않은 hypothesis마다 Rerouter가 그 hypothesis 안에서 divergence point에서 목표까지 계획합니다. 그런 다음 목표로 들어간 edge의 cost를 교체합니다.

```
goal-edge cost  ←  hypothesis별 ( 그 hypothesis에서 목표에 도달하는 cost ) 의 평균
```

말로 풀면, 후보의 cost는 더 이상 "최신 지도가 맞을 때 걸리는 시간"이 아닙니다. "최신 지도가 맞을 때 걸리는 시간"과 "이전 지도가 맞아서 divergence point에서 우회해야 할 때 걸리는 시간"의 평균입니다. 논문은 "평균"이라는 말 외에 수식을 주지 않고, 모든 hypothesis에 같은 가중치를 둡니다.

우리가 지어낸 숫자로 두 줄짜리 예를 들어 보겠습니다. Divergence point에서 목표까지 곧장 가면 primary 지도에서 20초가 걸립니다. Secondary 지도에서는 Rerouter가 36초짜리 길을 찾습니다. 평균한 cost는 (20 + 36) / 2 = 28초입니다. 후보는 이전보다 8초 나빠 보이게 되고, 이보다 적은 penalty로 목표에 도달하는 다른 경로가 있다면 그 경로가 이깁니다.

Figure 6은 Figure 5의 격자에서 이 효과를 보여 줍니다.

![Figure 6. 같은 격자에서의 GEH. 실선은 논란이 있는 블록을 곧장 통과하는 primary hypothesis path입니다. 파선은 divergence node n(1,3)에서 맨 아랫줄을 따라 목표 n(5,3)으로 가는 secondary hypothesis reroute입니다. 점선은 최종 trajectory인 n(0,3) → n(1,2) → n(2,2) → n(3,2) → n(4,2) → n(5,3)이고, 블록의 가운데가 아니라 아래쪽 가장자리를 따라갑니다. (논문 그림)](fig6.jpg)

점선 path가 왜 이길까요? 우리의 해석은 이렇습니다. 이 path는 논란이 있는 블록의 가장자리를 따라가므로 곧바로 맨 아랫줄로 내려갈 수 있고, 그래서 자기 몫의 reroute가 짧습니다. 따라서 평균 cost가, reroute가 긴 직선 path보다 낮습니다. 논문은 결과를 이렇게 표현합니다. 최종 trajectory는 "불확실한 영역의 중심을 통과하는 것과 완전히 피하는 것 사이에서 균형을 잡고", 이런 path는 "primary가 아닌 hypothesis의 장애물을 완전히 피하지 않을 수 있습니다".

Reroute는 **primary** hypothesis에서도 필요할 수 있습니다. 어떤 edge가 이전 지도에서만 비어 있어서 확장되었을 수 있기 때문입니다. 최종 path는 최신 지도에서 유효해야 하므로, 이때는 새로 생긴 장애물을 도는 reroute로 primary history를 완성합니다. 이것이 잘못 풀렸을 때의 모습은 결과의 두 번째 사례에서 볼 수 있습니다.

### 5단계: Graph 수정

GEH와 GEGRH의 차이가 이 단계입니다.

**GEH에서 생기는 문제.** Goal-edge cost를 갱신한 뒤 GEH는 목표 node를 OPEN에 다시 넣고 그대로 계속합니다. 그런데 reroute penalty를 지고 있는 것은 마지막 edge 하나뿐입니다. 목표 근처의 다른 node들은 여전히 낙관적인 cost를 가지고 있습니다. 그래서 탐색은 목표로 들어가는 조금씩 다른 길을 계속 찾아내고, 그때마다 reroute하고, 다시 넣기를 반복합니다. ARA\*의 inflated heuristic 때문에 목표 근처의 node가 더 우선되기도 합니다. Figure 7이 현장 데이터에서의 결과입니다.

![Figure 7. 현장 문제에서의 GEH. 왼쪽은 primary hypothesis, 오른쪽은 secondary hypothesis입니다. 검은 표시가 node 확장입니다. 지도가 어긋나는 곳과는 먼 목표(위쪽)에 빽빽하게 몰려 있습니다. 초록은 GEH의 최종 해, 빨강은 primary hypothesis의 해, 자홍(오른쪽 그림)은 secondary hypothesis의 reroute입니다. (논문 그림)](fig7.jpg)

논문은 GEH가 divergence point가 목표 근처에 있거나 목표가 로봇 가까이에 있을 때만 잘 동작할 가능성이 높다고 결론짓습니다.

**수정 단계.** GEGRH는 탐색의 노력을 불일치가 있는 곳으로 되돌립니다. Reroute와 cost 갱신을 마친 뒤 node history를 거슬러 올라가 모든 hypothesis를 통틀어 **첫 번째** divergence point에 해당하는 node를 찾고 Algorithm 4를 적용합니다.

```
n_e = 목표로 확장된 node          n_d = divergence node
n_e.backPointer = n_d.backPointer
n_d.RemoveNodeDescendents(OPEN, CLOSED)
OPEN ← n_e
n_d.MarkInvalid()
```

한 줄씩 우리 말로 풀면 다음과 같습니다.

- `n_e.backPointer = n_d.backPointer`: 후보의 목표 node를 divergence node의 부모에 직접 붙입니다. 거기서 목표까지의 구간 전체가 평균 cost를 가진 긴 edge 하나가 됩니다.
- `RemoveNodeDescendents`: Divergence node를 거쳐 도달한 모든 node를 OPEN과 CLOSED에서 지웁니다. 이 node들은 모두 이전 지도를 무시한 낙관적인 cost를 가지고 있었습니다.
- `OPEN ← n_e`: 후보가 list로 돌아가 나머지 모든 node와 경쟁합니다.
- `MarkInvalid`: Divergence node 자체는 다시 확장하지 않습니다.

논문은 이 효과를 이렇게 요약합니다. Graph가 "이전 후보 해를 독립된 edge로 유지"하고 "hypothesis들의 divergence point에 확장을 집중"합니다. 그 이유에 대한 우리의 해석은 이렇습니다. 낙관적인 subtree가 사라졌으므로 OPEN에 남은 가장 싼 node는 divergence point 주변의 node들이고, 그래서 다음 대안은 그곳에서 탐색됩니다. Figure 8이 차이를 보여 줍니다.

![Figure 8. 현장 문제에서의 GEGRH이고 배치는 Figure 7과 같습니다. 검은 확장이 이제 목표가 아니라, 두 hypothesis가 어긋나는 지도 가운데 부근에 퍼져 있습니다. 초록은 GEGRH의 최종 해, 빨강은 primary hypothesis의 해, 자홍(오른쪽 그림)은 secondary hypothesis의 reroute입니다. (논문 그림)](fig8.jpg)

### 6단계: Primary 세계에서 마무리

2–5단계의 루프가 계속됩니다(논문의 Algorithm 5).

```
OPEN이 비어 있지 않은 동안:
    n ← OPEN.pop();  CLOSED ← n
    n이 목표이면:
        path가 유효하지 않은 hypothesis마다:
            divergence point에서 목표까지 reroute;  goal-edge cost 갱신
        graph revision 수행;  continue
    Expand(n)의 각 n′에 대해:
        n′이 어느 한 hypothesis에서라도 유효하면:  UpdateCost(n, n′);  OPEN.insert(n′)
```

종료 규칙은 A\*와 같습니다. 다시 넣은 후보의 f-cost가 OPEN에서 가장 낮으면 더 싼 것이 남아 있지 않으므로 탐색이 끝납니다. ARA\*에서는 그 뒤 heuristic을 deflate하고, 1초 제한 안에서 시간이 남는 동안 탐색을 이어 갑니다.

실행할 trajectory는 **primary** hypothesis의 node history에서 읽어 냅니다. 핵심 아이디어의 규칙 1이 이렇게 지켜집니다. 이전 지도들은 어떤 경로를 고를지에 영향을 주었을 뿐이고 path 자체에는 나타나지 않습니다.

## 예시로 따라가기

**Part 1. 논란이 있는 틈을 지나는 세 경로.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 로봇이 나무가 늘어선 곳을 건너가야 합니다. 최신 지도에는 두 나무 사이에 틈이 있습니다. 이전 지도에는 그 틈 한가운데에 나무가 하나 더 있었습니다.

| 경로 | 최신 지도가 맞을 때 걸리는 시간 | 이전 지도가 맞을 때 걸리는 시간 | 평균 |
|---|---|---|---|
| A: 틈 한가운데를 곧장 통과 | 30초 | 50초 (들어갔다가 막힌 것을 알고 divergence point에서 멀리 돌아감) | 40초 |
| B: 틈의 가장자리를 따라감 | 33초 | 39초 (살짝 옆으로 비켜 감) | 36초 |
| C: 나무 무리 전체를 돌아감 | 42초 | 42초 | 42초 |

| Planner | 선택 | 이유 |
|---|---|---|
| SH | A | 첫 번째 열만 봅니다 |
| VEH | C | A와 B는 어느 지도에선가 lethal이었던 cell에 닿으므로 금지됩니다 |
| GEGRH | B | 평균이 가장 낮습니다 |

이제 다음 지도에 세 번째 나무가 다시 나타난다고 합시다. SH는 A에서 전혀 다른 경로로 건너뜁니다. GEGRH는 이미 B 위에 있고, B의 대안은 6초짜리 옆걸음입니다. Figure 2에서 파란 path가 더 안정적인 이유가 이 원리입니다.

**Part 2. 논문의 실제 문제 두 개.** 둘 다 hypothesis 두 개를 씁니다. Primary 지도는 파란색, secondary 지도는 빨간색으로 그려져 있습니다.

![Figure 11. 첫 번째 사례. 청록색은 GEGRH, 자홍색은 VEH입니다. 초록 타원은 primary 지도(파랑)에서는 열려 있지만 secondary 지도(빨강)에서는 장애물로 막힌 choke point입니다. GEGRH는 그곳을 통과해 목표로 거의 곧장 갑니다. VEH는 통과할 수 없어서 지도 아래쪽 절반을 구불구불 돌아갑니다. (논문 그림)](fig11.jpg)

| 단계 | 첫 번째 사례(Figure 11)에서 일어나는 일 |
|---|---|
| 탐색 | 낙관적 탐색이 primary 지도에서 비어 있는 choke point를 지나는 짧은 path를 찾습니다. |
| 검사 | Secondary 지도에서는 choke point에 장애물이 있어서 후보가 그 지도에서는 유효하지 않습니다. |
| Reroute와 평균 | Rerouter가 secondary 지도에서 우회로를 찾고, 후보에 평균 cost가 매겨집니다. |
| 결정 | 그 penalty를 더해도 choke point를 지나는 경로가 대안들보다 쌉니다. 논문의 표현으로는 path duration이 줄어들 수 있으므로 reroute해야 할 위험이 "시도해 볼 만합니다". |
| VEH | Choke point로는 아예 확장할 수 없어서, 어느 지도와도 충돌하지 않는 훨씬 긴 경로를 찾습니다. |

![Figure 12. 두 번째 사례. 청록색은 GEGRH, 자홍색은 VEH입니다. 여기서는 VEH가 이깁니다. VEH는 오른쪽의 열린 공간으로 크게 돌아 목표에 곧장 도달합니다. GEGRH는 장애물이 많은 왼쪽을 뚫고 가고, 초록 타원 안에서 작게 왔다 갔다 하는 구간이 생깁니다. (논문 그림)](fig12.jpg)

| 단계 | 두 번째 사례(Figure 12)에서 일어나는 일 |
|---|---|
| 탐색 | GEGRH의 낙관적 탐색이 장애물이 많은 영역으로 들어갑니다. 그곳의 일부 cell은 두 지도 중 하나에서만 비어 있습니다. |
| Reroute | 장애물 하나가 secondary 지도와 primary 지도 사이에서 위치가 밀려 있습니다. Secondary 지도를 통해 찾은 path가 primary에서는 막혀 있어서, Rerouter가 primary hypothesis에서 "급하게 되돌아가 장애물을 도는 path를 찾아야" 했습니다. 초록 타원 안의 구불구불한 구간이 이것입니다. |
| 시간 제한 | Reroute가 1초 예산을 다 씁니다. GEGRH는 inflated heuristic으로 찾은 첫 번째 suboptimal 해만 완성하고 그것을 반환합니다. |
| VEH | 장애물이 많은 영역에 들어갈 수 없어서 열린 공간으로 밀려났는데, 마침 그쪽이 목표로 가는 직행 경로였습니다. 시간이 남아서 heuristic을 deflate하고 해를 개선했습니다. |

## 결과

**실험 구성.** Clearpath Robotics Warthog UGV가 비정형 off-road 환경을 주행하는 동안 perception 시스템이 online으로 cost map을 만들었습니다. 이 지도들과 기록된 출발 state, 목표 state로 planning 문제 221개를 구성했습니다. 각 문제를 SH, VEH, GEGRH로 풀었고, 연속한 지도 두 장을 쓴 경우와 세 장을 쓴 경우를 각각 실험했습니다. 모든 실행은 초기 inflation factor 2.0, 시간 제한 1초의 ARA\*를 씁니다. PEH와 GEH는 표에 없습니다. 논문은 PEH가 현장에서 쓰기에 너무 느렸고 GEH는 GEGRH로 대체되었다고 설명합니다.

**Metric.** **Planning time**은 탐색이 돈 시간입니다. **Path duration**은 반환된 trajectory를 주행하는 데 걸리는 시간이고, 탐색이 최소화하는 cost이기도 합니다. 값은 평균과 95% 신뢰구간입니다.

**Hypothesis 두 개**

| | SH | VEH | GEGRH |
|---|---|---|---|
| Planning time (초) | 0.12 ± 0.01 | 0.26 ± 0.03 | 0.22 ± 0.02 |
| Path duration (초) | 33.55 ± 1.70 | 38.56 ± 2.06 | 36.00 ± 1.87 |

**Hypothesis 세 개**

| | SH | VEH | GEGRH |
|---|---|---|---|
| Planning time (초) | 0.12 ± 0.01 | 0.41 ± 0.04 | 0.29 ± 0.03 |
| Path duration (초) | 33.55 ± 1.70 | 44.87 ± 2.91 | 36.47 ± 1.98 |

**VEH 대비 GEGRH** (논문에 적힌 값)

| | Hypothesis 두 개 | Hypothesis 세 개 |
|---|---|---|
| Planning time | −15.4% (0.04초) | −29.27% (0.12초) |
| Path duration | −6.64% (2.6초) | −18.72% (8.4초) |

![Figure 10. 문제 221개에 대한 box plot. 왼쪽은 path duration, 오른쪽은 planning time입니다. 진한 상자가 GEGRH, 연한 상자가 VEH이고, 빨간 선은 중앙값, 상자는 25–75 백분위 범위입니다. 지도가 한 장이면 둘이 같습니다(기본 SH). 지도 두 장에서 차이가 생기고 세 장에서 더 벌어지며, 세 장일 때 VEH의 planning time 수염은 1초 제한까지 닿습니다. (논문 그림)](fig10.jpg)

이 숫자들을 읽는 법은 다음과 같습니다.

- **의미 있는 비교는 GEGRH 대 VEH입니다.** 둘은 같은 지도들을 보기 때문입니다. GEGRH가 두 metric 모두에서 낫고, 지도가 두 장에서 세 장으로 늘면 차이가 더 커집니다.
- **VEH는 지도가 늘면 빠르게 나빠집니다.** Hypothesis가 두 개에서 세 개로 늘 때 평균 path duration이 38.56초에서 44.87초로, planning time이 0.26초에서 0.41초로 늘어납니다. GEGRH는 36.00초에서 36.47초로 거의 변하지 않습니다. 논문의 설명은 VEH가 "모든 환경 지도를 합친 것 위에서 계획해야" 하고, 세계가 하나 늘 때마다 그 graph를 지나가기가 어려워진다는 것입니다.
- **Sub-search를 하는데도 GEGRH가 더 빠른 이유.** 논문은 논란이 있는 영역으로도 탐색을 허용해서 목표에 더 빨리 도달하기 때문일 "가능성이 높다"고 말합니다. Figure 10을 보면 VEH의 planning time은 1초까지 뻗어 있습니다. 많은 VEH 실행이 예산을 전부 썼다는 뜻입니다.
- **SH와 비교하면 GEGRH는 대가를 치릅니다.** Path가 지도 두 장에서 2.45초, 세 장에서 2.92초 더 깁니다(약 7%와 9%, 우리가 계산한 값). 논문은 path가 길어진 것을 "더 보수적인 trajectory 생성"으로 해석합니다. Planning time은 0.12초에서 0.22초, 0.29초로 늘어납니다. Abstract는 이를 "작은 증가"라고 부르지만 비율로 보면 대략 두 배입니다(우리가 계산한 값).
- **지도 두 장에서는 차이가 작습니다.** GEGRH와 VEH의 95% 신뢰구간이 두 metric 모두에서 겹칩니다(path duration 36.00 ± 1.87 대 38.56 ± 2.06). 지도 세 장에서는 겹치지 않습니다. 같은 221개 문제에 대한 paired 비교가 있었다면 더 분명했을 텐데 논문에는 없습니다.
- **중앙값도 평균과 같은 방향입니다.** Figure 10에서 읽으면 지도 세 장일 때 path duration 중앙값은 GEGRH가 약 40초, VEH가 약 45초이고, planning time 중앙값은 약 0.25초 대 약 0.32초입니다.
- **GEGRH가 항상 나은 것은 아닙니다.** 두 번째 사례는 VEH가 더 짧은 path를 내는 문제입니다.

## 한계

- **동기가 된 문제를 측정하지 않았습니다.** 논문의 동기는 진동하는 계획인데, 연속한 계획이 얼마나 자주 방향을 바꾸는지, 얼마나 달라지는지를 세는 metric이 없습니다. 근거는 정성적인 Figure 2뿐입니다. 저자들도 이 방법이 "그 현상을 완전히 없애지는 못한다"고 적습니다.
- **Offline 재실행뿐입니다.** 221개 문제는 기록된 지도 위에서 다시 계획한 것입니다. 로봇이 GEGRH의 계획을 실제로 주행한 적이 없으므로 closed-loop 결과가 없고, "더 보수적인" path가 실제로 더 안전했는지에 대한 데이터도 없습니다.
- **안전은 최신 지도에 대해서만 보장됩니다.** 최종 path는 이전 지도가 lethal로 표시한 cell을 지날 수 있습니다. 이전 지도가 맞았다면, 로봇이 그곳에 도착하기 전에 perception이 스스로 바로잡아 주기를 기대해야 합니다.
- **가중치가 같습니다.** 한 주기 전 지도든 세 주기 전 지도든, 신뢰도가 높든 낮든 모든 hypothesis가 똑같이 반영됩니다. 저자들은 hypothesis의 확실성에 따른 가중치와 다른 cost 함수를 향후 과제로 꼽습니다.
- **이진 불일치만 다루고**, 지도는 두세 장뿐입니다. 더 많을 때 어떻게 되는지는 열려 있습니다.
- **시간 제한에 걸립니다.** 장애물이 많은 곳에서는 sub-search가 비쌉니다. 두 번째 사례에서 GEGRH는 1초를 다 써서 구불구불한 suboptimal path를 반환합니다.
- **PEH와 GEH의 수치가 없습니다.** 이 둘이 1초 안에 계획하지 못한다는 주장에는 데이터가 붙어 있지 않습니다.
- **빠진 세부 사항.** 지도 크기와 해상도, lattice와 primitive 구성, 계획 거리, 사용한 컴퓨터, 평균 cost를 정확히 어떻게 계산하는지가 논문에 없습니다. 4단계와 5단계를 다시 구현하려면 일부는 추측해야 합니다.
- **이전 지도가 틀린 데에 정당한 이유가 있을 수 있습니다.** 무언가가 실제로 그 자리를 떠났다면 이전 지도는 그저 낡은 것인데, 이 방법은 그래도 비용을 매깁니다(우리의 관찰이고, 논문의 환경은 정적입니다).

## 궁금할 만한 질문

**Q. Perception에서 지도를 시간에 따라 평활화하면 되지 않나요?**
논문은 perception 단계의 접근으로 hysteresis를 언급합니다. Cost가 가장 높은 cell을 일정 시간이 지난 뒤에만 지도에서 지우는 방식입니다. 그러면 지도는 안정되지만 기억된 장애물이 모두 다시 벽이 되고, 이는 VEH 쪽 극단입니다. 논문이 밝히는 구분은 "불확실한 영역을 위험 요소로 모델링하는 것"과 "잘못된 가정의 잠재적 위험을 반영하는 cost를 매기는 것"의 차이입니다. 실용적인 차이에 대한 우리의 해석은 이렇습니다. 여기서는 논란이 있는 cell의 값이 기하 구조에 따라 달라집니다. 쉽게 돌아갈 수 있는 곳의 cell은 싸고 choke point 안의 cell은 비쌉니다. Cell 단위 필터로는 이를 표현할 수 없습니다.

**Q. POMDP나 belief-space planner와는 무엇이 다른가요?**
확률 모델도, belief 갱신도, policy도 없습니다. 불확실성은 구체적인 지도 두세 장으로 표현되고, 출력은 deterministic graph search가 내는 보통의 path 하나입니다. 논문은 POMDP 방법이 현장의 장거리 kinodynamic planning에는 너무 비싸고 세계의 불확실성에 대한 예측이 필요하다고 주장합니다. 더 단순한 접근의 대가는 같은 가중치로 평균하는 거친 계산입니다.

**Q. 진동이 실제로 멈추나요?**
Figure 2의 예에서는 줄어들고, 원리도 그럴듯합니다. 우회가 싼 경로가 선호되고 그런 경로는 cell이 뒤집혀도 덜 바뀝니다. 하지만 논문은 진동에 대한 통계를 보고하지 않고, 그 현상이 완전히 없어지지는 않는다고 말합니다.

**Q. 가장 안전한 VEH를 항상 쓰면 안 되나요?**
비용이 빠르게 커지기 때문입니다. 지도 세 장에서 VEH의 path는 GEGRH보다 시간으로 23% 깁니다(44.87초 대 36.47초, 우리가 계산한 값). 탐색도 많은 실행에서 시간 제한에 걸립니다. 장애물이 빽빽한 곳에서는 노이즈 섞인 지도 여러 장의 합집합이 실제로 열려 있는 틈을 막아 버릴 수 있습니다. Figure 11의 choke point가 그런 경우입니다.

**Q. 이전 지도가 맞았고 장애물이 진짜라면 어떻게 되나요?**
로봇은 최신 지도에서 비어 있는 path를 따라 출발합니다. Perception이 그 장애물을 다시 보여 주면 planner가 다시 계획하고, 이때 필요한 우회는 Rerouter가 이미 값을 매겨 둔 우회와 대략 같습니다. 이 방법이 그런 상황을 막아 주지는 않습니다. 우회가 싼 경로를 선호할 뿐입니다.

**Q. 구현하려면 무엇이 필요한가요?**
Backpointer가 있는 A\* 계열 planner, 지도별로 따로 저장할 수 있는 node history, 임의의 두 state 사이에서 같은 planner를 호출하는 기능(Rerouter), 공통 좌표계에 놓인 최근 cost map 두세 장, 그리고 다섯 줄짜리 Algorithm 4의 수정 단계가 필요합니다. 학습하는 것은 없고, 논문은 ARA\*의 파라미터 외에 조정할 파라미터를 언급하지 않습니다.

## 실전 관점

**주차 스택에서의 위치.** Perception과 path planner 사이의 접점에 놓이는 방법이고, 계속 다시 계획하는 스택이라면 어디서든 생길 수 있는 문제를 다룹니다. Replanning 주기 사이에 occupancy가 깜빡이는 문제입니다. 주차장에서는 영상 가장자리의 AVM 왜곡, 기둥이나 wheel stopper 같은 얇은 구조물, 지도 전체를 몇 cm씩 밀어 버리는 localization 흔들림이 원인이 될 수 있습니다. 논문도 장애물이 "조금 밀리거나 회전한 것처럼" 보이는 원인으로 state estimation 오차를 직접 꼽습니다. Planning 품질이 SLAM 품질과 바로 이어진다는 뜻입니다. 주차 planner는 대부분 lattice 기반이 아니라 sampling 기반이지만 두 규칙은 그대로 가져올 수 있습니다. 최종 path는 최신 지도에 대해 충돌 검사를 하고, 이전 지도는 edge를 없애는 대신 cost를 더하게 하는 것입니다.

**실제 차에서 문제가 될 부분.**

- **좁은 주차장에서의 Rerouter.** 두 state 사이의 sub-search는 탁 트인 숲에서는 쌉니다. 주차 통로의 nonholonomic 차량에서는 sub-search 자체가 여러 번 꺾는 기동을 필요로 할 수 있고, planning 주기마다 이를 여러 번 돌리면 실시간 예산에 맞지 않습니다. 두 번째 사례는 off-road에서도 이미 예산이 바닥나는 것을 보여 줍니다.
- **동적 물체.** 빠져나간 차는 perception의 깜빡임이 아닙니다. 이전 지도와 평균하면 planner가 비어 있는 주차 칸을 두 주기 더 피하게 됩니다. Hypothesis는 정적 구조물로 한정해야 합니다.
- **cm 단위의 밀림.** 지도 전체가 5 cm 밀리면 거의 모든 장애물 경계가 "불일치"가 됩니다. 여유가 30 cm인 통로에서는 대부분의 edge가 divergent로 표시될 수 있습니다.
- **이전 지도에 대한 보장이 없습니다.** 한 번 검출되었다가 놓친 보행자를 "우회 비용으로 반영"하는 것은 받아들일 수 없습니다. 일부 종류의 장애물은 VEH처럼 hard constraint로 남겨 두어야 합니다.

**일주일 안에 해 볼 실험.** 주차장 주행에서 기록한 occupancy grid를 sampling-based 주차 planner에 세 가지 방식으로 다시 넣어 봅니다. 최신 지도만 쓰는 방식, 최근 세 장의 합집합을 쓰는 방식(VEH는 지도를 겹치는 것 외에 새 코드가 필요 없습니다), 그리고 cost 아이디어의 간단한 버전입니다. 마지막 방식에서는 이전 지도에서 점유였지만 지금은 비어 있는 cell에 soft penalty를 줍니다. 그리고 이 논문이 측정하지 않은 것을 측정합니다. 연속한 계획이 homotopy class를 얼마나 자주 바꾸는지, 연속한 path 사이의 거리가 얼마인지입니다. 그러면 실제 데이터에서 진동 문제의 크기를 숫자로 얻습니다.

**논문 아이디어.** 빈틈이 두 개 있습니다. 하나는 빠져 있는 metric입니다. 진동의 정의를 분명히 한, 재실행 지도 기반의 plan consistency benchmark입니다. 다른 하나는 저자들이 향후 과제로 꼽은 가중치입니다. LA3T\*(T-ASE 2025) 같은 learned-sampling 주차 planner는 이미 network의 confidence에 따라 sampling 비율을 조절하고, 같은 원리가 여기에도 맞습니다. 각 hypothesis에 perception confidence나 지도가 만들어진 시점의 localization covariance로 가중치를 주어, localization이 나쁠 때 만든 지도는 덜 반영하게 합니다. "SLAM 불확실성 아래에서의 주차를 위한 confidence 가중 multi-hypothesis planning"은 planning과 SLAM을 잇는 주제가 됩니다.

## 용어 정리

- **World hypothesis**: 보관한 cost map 한 장. 최신 지도가 primary hypothesis이고 그 이전 지도가 secondary, tertiary입니다.
- **Divergence point**: Path를 따라가다가, 그 뒤로는 path가 비어 있는지에 대해 hypothesis들의 답이 갈리는 첫 node.
- **SH (Single Hypothesis)**: 최신 지도만 쓰는 보통의 planning.
- **VEH (Valid in Every Hypothesis)**: 보관한 모든 지도에서 충돌이 없을 때만 edge를 허용하는 방식. 보수적인 baseline입니다.
- **Rerouter**: 한 hypothesis 안에서 주어진 두 state 사이를 계획하고 그 결과를 edge로 돌려주는 sub-search.
- **PEH / GEH**: 앞의 두 시도. 논란이 있는 edge마다 reroute하는 방식과 목표에 도달했을 때만 reroute하는 방식입니다.
- **GEGRH (Goal-Edge Graph Revision Hypothesis)**: GEH에 graph revision을 더한 것. 후보를 edge 하나로 접고 탐색을 divergence point로 다시 집중시킵니다.
- **KEASL**: Kinodynamic Efficiently Adaptive State Lattice. 모든 방법의 바탕이 되는 lattice search space입니다.
