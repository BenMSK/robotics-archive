> **TL;DR** CorDriver는 카메라만 쓰는 end-to-end 주행 network가 **corridor**까지 예측하게 만듭니다. Corridor는 앞으로 여섯 시점 각각에 대해 장애물이 없는 사각형을 하나씩 둔 것입니다. 그다음 작은 quadratic program이 bicycle model로 network의 trajectory를 따라가되, 차 전체가 이 사각형 안에 머물게 합니다. nuScenes (open-loop)에서 agent 충돌률은 0.33% (VAD)에서 0.11%로, 연석 충돌률은 1.59% (UniAD)에서 0.85%로 줄었고 L2 오차는 거의 같습니다.

| 한눈에 보기 | |
|---|---|
| **과제** | 카메라만 쓰는 end-to-end 주행 network의 plan이 다른 도로 이용자와 연석에 대해 명시적으로 안전하도록 만들기 |
| **입력 → 출력** | 주변 카메라 영상 6장, ego 상태, 주행 명령 → 3초 trajectory(waypoint 6개)와, 그 trajectory를 가둔 사각형 6개 |
| **핵심 아이디어** | Network가 차가 있어도 되는 곳(사각형으로 된 corridor)을 예측하고, bicycle model을 쓰는 미분 가능한 QP가 그 안에서 network의 trajectory를 따라갑니다 |
| **실험 환경** | nuScenes (open-loop), CARLA v2의 Bench2Drive (closed-loop) |
| **대표 결과** | nuScenes agent 충돌 0.33% → 0.11% (VAD 대비 −66.7%), 연석 충돌 1.59% → 0.85% (UniAD 대비 −46.5%), L2는 0.37 → 0.38 m |
| **코드** | Project page는 zhiwei-pg.github.io/Drive-in-Corridors입니다. 코드 공개 여부는 논문에 적혀 있지 않습니다 |

## 왜 이 논문인가

Safe corridor는 motion planning (경로 계획)에서 오래 써 온 도구입니다. 빈 공간을 볼록한 상자들로 나누고, trajectory optimizer에게 그 안에 머물라고 요구합니다. 상자가 비어 있으면 trajectory도 충돌하지 않습니다.

End-to-end (종단 간) 주행 network는 전혀 다르게 동작합니다. 카메라 영상을 작은 MLP로 곧바로 trajectory로 바꾸고, 부딪히지 않는 법은 학습 데이터에서 배웠으리라 기대합니다. 이런 모델이 연석을 스쳤을 때, 모델이 차가 있어도 된다고 생각한 영역이 어디였는지는 출력 어디에서도 알 수 없습니다.

이 논문은 고전적인 표현을 학습 모델 안에 넣습니다. Network가 차가 있어도 되는 곳을 말하고, optimizer가 차를 그 안에 묶어 둡니다. "학습이 제안하고 고전적인 optimizer가 결정한다"는 이 역할 분담은 학습을 더한 planning 연구에서 흔히 쓰는 방식이기도 합니다. 그래서 같은 생각이 카메라만 쓰는 스택에서 어디까지 통하는지 확인해 볼 수 있는 논문입니다.

이 글을 다 읽으면 네 가지를 설명할 수 있어야 합니다. 사람이 손대지 않고 corridor label을 만드는 방법, 새로 추가된 loss 다섯 개가 각각 하는 일, 사각형 하나가 차의 네 꼭짓점에 대한 선형 제약으로 바뀌는 과정, 그리고 closed-loop 근거가 대표 수치보다 훨씬 약한 이유입니다.

## 먼저 알아둘 것

- **End-to-end 주행 (UniAD, VAD).** Network 하나가 주변 카메라 영상을 받아 bird's-eye-view (BEV) feature map, 즉 차 주변을 위에서 내려다본 격자 형태의 feature를 만들고, 검출, 움직임 예측, 지도, ego plan을 한꺼번에 출력합니다. Planning head는 미래 waypoint를 회귀하는 MLP이고, 사람 운전자의 trajectory를 따라 하도록 학습합니다.
- **Query.** VAD에서는 network가 다루는 대상 하나하나가 query라는 학습된 벡터입니다. Agent마다 하나, 지도 요소마다 하나, 그리고 ego 차량에 하나가 있습니다. **Ego query**는 attention으로 agent와 지도에서 필요한 정보를 모으고, planning head는 이 벡터에서 trajectory를 뽑아냅니다. CorDriver는 같은 벡터에서 corridor도 뽑아냅니다.
- **Safe corridor.** 장애물이 없는 볼록 영역을 이어 놓은 것입니다. 볼록 영역은 선형 부등식 몇 개(A·p ≤ b)로 쓸 수 있으므로, "이 안에 있어라"가 optimizer가 쉽게 다루는 제약이 됩니다. 축에 나란한 사각형이라면 부등식 네 개면 됩니다. x ≤ 오른쪽, −x ≤ −왼쪽, y ≤ 위, −y ≤ −아래입니다.
- **Quadratic program (QP).** 비용이 2차식이고 제약이 선형인 최적화 문제입니다. 전역 최적해가 하나이고 빠른 solver가 있습니다. 선형화한 차량 모델로 기준 경로를 따라가는 문제가 대표적인 예이며, 선형 MPC의 핵심이기도 합니다.
- **Kinematic bicycle model.** 차를 앞바퀴 하나와 뒷바퀴 하나로 단순화한 모델입니다. 상태는 위치, heading, 속도이고 입력은 가속도와 조향각입니다. 옆으로 미끄러지듯 움직이는 것처럼 차가 할 수 없는 움직임을 걸러 냅니다.
- **Differentiable optimization (미분 가능한 최적화).** QP의 해는 문제의 파라미터(비용 가중치, 제약 값)에 따라 달라집니다. 최적성 조건인 KKT 조건을 미분하면 해가 파라미터에 대해 어떻게 변하는지, 즉 gradient를 얻을 수 있습니다. 그러면 QP를 network 안의 layer처럼 쓸 수 있습니다.
- **Open-loop와 closed-loop.** Open-loop 평가에서는 planner가 기록된 장면을 보고 낸 plan을 사람이 실제로 한 주행과 비교합니다. 그 plan대로 주행하지는 않습니다. Closed-loop에서는 planner가 시뮬레이션 속 차를 직접 몰기 때문에, 자기 실수가 다음에 보는 장면을 바꿉니다. Open-loop 수치가 좋다고 closed-loop 주행이 좋다는 보장은 없습니다.

## 문제

End-to-end planner는 안전을 간접적으로만 다룹니다. 논문은 기존 시도를 세 부류로 정리합니다.

| 접근 | 작동 방식 | 실패하는 지점 |
|---|---|---|
| Sampling 후 채점 (occupancy 기반 planner, VADv2) | 후보 trajectory 여러 개에 안전 비용을 매깁니다 | 좋은 후보가 많이 필요하고 채점 함수가 정밀해야 합니다. 후보를 늘리면 계산량이 늘어납니다. |
| 사후 최적화 (UniAD) | 회귀한 trajectory를 예측된 occupancy 칸에서 밀어냅니다 | 나중에 고치는 방식이고, 허용 영역이 어디인지는 밝히지 않습니다. |
| Constraint loss (VAD) | 학습 중에 예측된 agent나 지도 경계에 가까운 trajectory에 페널티를 줍니다 | 강제력이 없고 학습할 때만 작용합니다. 실행할 때는 아무것도 강제하지 않습니다. |

세 방법 모두에 빠진 것이 두 가지 있습니다. 첫째, "2초 뒤에 차가 있어도 되는 곳은 어디인가?"에 대해 사람이 들여다볼 수 있는 명시적인 답이 없습니다. 둘째, MLP head가 차량 kinematics와 제어 한계를 고려하지 않으므로 출력이 실제로 주행 가능한지 보장할 수 없습니다.

숫자로 보면 빈틈이 분명합니다. 이 논문이 쓰는 엄격한 충돌 검사로는 VAD의 plan이 평균 2.47%, 3초 시점에서는 5.06%의 경우에 연석에 닿습니다. 사람 trajectory와의 L2 오차가 0.37 m에 불과한데도 그렇습니다.

## 핵심 아이디어

**Corridor**를 network의 중간 출력으로 추가하고, network에 포함된 trajectory optimizer에서 이를 **hard constraint** (반드시 지켜야 하는 제약)로 겁니다.

**비유.** 범퍼를 올린 볼링 레인을 떠올리면 됩니다. 공을 겨냥하는 것은 여전히 볼링 치는 사람(planning head)이고, 잘 던진 공은 범퍼에 닿지 않습니다. 잘못 던진 공은 범퍼(corridor)에 막혀 도랑에 빠지지 않습니다. 이 논문에서 달라지는 점은 범퍼의 위치를 network가 0.5초마다 따로 정한다는 것입니다.

| | VAD 방식 planner | CorDriver |
|---|---|---|
| Network 출력 | Trajectory | Reference trajectory와 corridor |
| 안전 | 학습 중의 loss 항 | 실행 시점의 선형 제약 |
| 차량 모델 | 없음 | 제어 한계가 있는 선형화 bicycle model |
| 최종 trajectory | MLP 출력 그대로 | QP의 해 |
| 무언가를 피한 이유를 볼 수 있는가 | 없음 | 있음. 사각형을 그려 보면 됩니다 |

## 작동 방식

```flow
1. Corridor label 만들기 | 학습 frame마다 미래 6개 시점 각각에서 ego 차량 주변의 가장 큰 빈 사각형을 찾습니다.
2. 예측 | VAD backbone이 인식 결과와 reference trajectory를 출력하고, 새 head가 사각형 6개를 출력합니다.
3. Corridor 다듬기 | Safety loss가 사각형을 연석과 agent에서 밀어내고, area loss가 사각형을 크게 유지합니다.
4. Refinement (CorDriver+) | 필요하면 인식된 agent와 연석에 맞춰 사각형을 한 번 더 줄입니다.
5. QP 풀기 | Bicycle model로 reference를 따라가되, 시점마다 차의 네 꼭짓점이 그 시점의 사각형 안에 있어야 합니다.
6. QP를 거쳐 학습 | Imitation loss를 QP의 출력에 겁니다.
```

![Figure 1. 왼쪽: backbone이 카메라 영상 6장을 인식 결과, reference trajectory, corridor로 바꾸고, 세 종류의 loss로 학습합니다. 오른쪽: optimizer는 kinematic model, corridor 제약, trajectory 추종을 결합합니다. 도로 그림에서 겹쳐 쌓인 사각형이 corridor이고 차 아이콘들이 최적화된 trajectory입니다. 양쪽 절반은 아래에서 확대해서 다시 봅니다. (논문 그림)](fig1.jpg)

모든 단계가 **corridor 형식**을 쓰므로 이것부터 봅니다. 0.5초 간격의 미래 N = 6개 시점(3초 구간)마다 사각형을 하나씩 둡니다.

```
C = { c_t = [cx, cy, θ, l, w]_t ,  t = 1 … N }
```

cx와 cy는 중심, θ는 heading, l은 길이, w는 폭이고 모두 BEV 평면의 값입니다. 말로 하면 corridor는 0.5초마다 하나씩 있는 방향 있는 상자 여섯 개의 목록이고, 상자 t는 시각 t에 차가 차지해도 되는 영역입니다. 상자마다 시각이 정해져 있으므로 corridor는 시공간 표현입니다. 2초 시점의 상자는 다른 차가 2초에 있을 자리만 피하면 됩니다. 저자들이 사각형을 고른 이유는 도로와 agent box가 이미 사각형에 가깝고, 사각형이 4D occupancy grid보다 훨씬 가벼우며, "뒤따르는 볼록 최적화에 더 잘 맞기" 때문입니다.

### 1단계: Corridor label 만들기

**입력**은 agent box, 지도, 사람의 미래 trajectory가 annotation으로 붙은 nuScenes frame이고, **출력**은 정답 사각형 6개입니다. nuScenes에는 corridor label이 없어서 저자들이 직접 계산합니다.

![Figure 2. Corridor label을 만드는 과정. (a) Agent box와 지도를 불러옵니다. (b) 장애물 윤곽을 따라 점을 찍습니다. 가운데 X 표시가 ego 차량입니다. (c) 점선으로 표시한 최대 영역 안에서, ego를 포함하는 빈 사각형 후보 중 가장 큰 것을 고릅니다. (d) 0–3초의 사각형을 쌓으면 corridor 하나가 됩니다. (논문 그림)](fig2.jpg)

Figure 2가 절차 전체입니다. 세 가지 결정이 이 절차를 규정합니다.

- **장애물로 보는 것.** Agent의 bounding box(차량과 보행자), 연석, 그리고 현재 시각 기준 T_ego = [−5초, +5초] 동안 ego 차량이 지나가지 않은 차선입니다. 마지막 규칙이 영리한 부분입니다. 차선은 물리적인 장애물이 아니지만, 차선을 빼면 가장 큰 빈 사각형이 도로 전체로 퍼져 버립니다. 쓰지 않은 차선을 "유연한 의미상의 장애물"로 두면 label이 사람이 실제로 이용한 차선 안에 머뭅니다. 사람이 실제로 차선을 바꿨다면 두 차선 모두 주행한 trajectory와 겹치므로 차선 변경도 허용됩니다.
- **점 sampling.** 장애물 윤곽을 따라 δ_obs = 0.5 m마다 점을 찍습니다. 장애물은 점 집합 O = { [p_x, p_y]_i }가 됩니다.
- **Maximum Empty Rectangle (MER).** 미래 시점 t마다 그 시각의 장애물 점을 그 시각의 ego pose 기준 좌표계로 옮깁니다. 30 m × 15 m 최대 영역(l_max × w_max) 밖의 점은 무시합니다. 사각형의 heading은 ego heading으로 고정하므로 모르는 값은 중심과 크기뿐입니다. 이제 문제는 고전적인 MER 문제가 됩니다. 원점(ego 위치)을 포함하고 장애물 점은 하나도 포함하지 않는, 축에 나란한 가장 큰 사각형을 찾는 것입니다. Solver는 장애물 점들의 조합을 시도합니다. 점 하나가 후보 사각형의 변 하나를 정합니다. 조건을 만족하는 후보마다 넓이를 계산해 가장 큰 것을 남깁니다.

![Figure 2의 (b)와 (c)를 확대한 것. (b): 짙은 점들은 agent box(주황 테두리)와 지도 선을 따라 찍은 점이고, 분홍 X가 ego 차량입니다. (c): 파란 점선 틀이 30 m × 15 m 최대 영역, 옅은 주황 테두리들이 후보 사각형, 굵은 자홍색 사각형이 그중 가장 큰 것으로 이 시점의 label이 됩니다. (논문 그림)](fig8.jpg)

위 그림의 (c)에서 후보가 얼마나 많은지, 그리고 후보 모두가 ego 점을 포함한다는 것을 확인해 보세요. Label은 차선에 가장 잘 맞는 사각형이 아니라 가장 큰 사각형입니다. 작은 예를 들어 봅니다. 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 가장 가까운 연석 점이 왼쪽 1.9 m, 오른쪽 1.6 m에 있고, 주차된 차의 꼭짓점이 앞쪽 14 m에 있으며, 뒤쪽으로는 영역 안에 아무것도 없다고 합시다. 그러면 사각형은 폭이 3.5 m이고, 영역의 뒤쪽 끝에서 앞쪽 14 m까지 이어집니다.

왜 이렇게 label을 만들까요? 사람 손이 필요 없고, planner가 지켜야 할 세 가지인 다른 도로 이용자, 도로 가장자리, 운전자가 고른 차선을 정확히 담기 때문입니다.

### 2단계: 예측

**입력**은 카메라 영상 6장, ego 상태, 주행 명령이고, **출력**은 인식 결과, reference trajectory ξ̂, 예측 corridor Ĉ입니다.

![Figure 1의 왼쪽 절반. 카메라 영상 6장이 backbone으로 들어갑니다. Backbone 안에는 BEV feature map, scene query, ego query가 있습니다. 여기서 인식 결과, corridor, reference trajectory 세 가지가 나옵니다. 파란 "Optimization" 블록은 뒤의 둘을 받습니다. 오른쪽에는 loss 세 묶음이 있습니다. Safety loss는 corridor를 인식된 장애물과 비교하고, imitation loss는 최적화된 trajectory를 사람의 trajectory와 비교하며, corridor loss는 예측 사각형(실선)을 label(점선)과 비교합니다. (논문 그림)](fig6.jpg)

모델은 VAD에 head 하나를 더한 구조입니다. VAD는 영상을 BEV feature map으로 바꾸고 transformer attention으로 검출, 움직임 예측, 벡터 지도를 만듭니다. Planning head는 (agent와 지도를 attention으로 참조한 뒤의) ego query Q_ego, ego 상태, 주행 명령을 받아 MLP로 trajectory를 출력합니다. 논문은 이 출력을 이제 **reference trajectory**라고 부릅니다.

새 corridor head는 planning head 옆에서 같은 Q_ego로부터 사각형 6개를 출력합니다. 근거는 이렇습니다. 고전적인 corridor는 "ego의 의도를 나타내는 초기 path 주변에" 만들어지는데, 그 의도가 담긴 곳이 ego query입니다. Heading은 검출 head가 흔히 하듯 cos과 sin으로 예측합니다. BEV 범위는 60 m × 30 m, 해상도는 0.15 m입니다.

기본 지도학습은 1단계의 label에 대한 L1 loss입니다.

```
L_cor = L1( Ĉ , C* )
```

Ĉ는 예측 corridor, C*는 MER label입니다. 모든 사각형의 숫자 다섯 개가 각각 label과 같아져야 한다는 뜻입니다.

### 3단계: Corridor 다듬기

**입력**은 예측 사각형과 network 자신의 인식 출력이고, **출력**은 추가 loss 항 세 개입니다. 왜 필요할까요? L1 loss는 사각형이 연석 쪽으로 30 cm 넓은 경우와 30 cm 좁은 경우를 똑같이 취급합니다. 안전의 관점에서는 두 오차가 같지 않습니다.

**거리 함수.** 모든 것이 점 p와 사각형 c에 대한 함수 D(p, c) 하나 위에 세워집니다.

```
D(p, c) = p에서 c의 가장 가까운 변까지의 거리     p가 c 안에 있을 때
D(p, c) = 0                                      p가 c 밖에 있을 때
```

말로 하면 "이 장애물 점이 내 사각형 안으로 얼마나 깊이 들어와 있는가?"입니다. 밖에 있으면 0입니다.

**Map safety loss와 agent safety loss.**

```
L_map   = Σ_t  max_i D(p_i, c_t)      p_i는 예측된 연석 점 집합 M의 점
L_agent = Σ_t  max_i D(p_i, c_t)      p_i는 예측된 agent box 꼭짓점 집합 A의 점
```

시점 t마다 모든 연석 점(또는 agent box 꼭짓점)을 보고, 그 시점의 사각형 안으로 가장 깊이 들어온 점을 고릅니다. 그 깊이가 그 시점의 페널티이고, 여섯 시점의 합이 loss입니다. 눈여겨볼 점이 두 가지 있습니다. 장애물은 ground truth가 아니라 network **자신의** 검출, 예측, 지도 head에서 옵니다. 그래서 corridor는 모델이 인식한 것과 어긋나지 않도록 학습됩니다. 그리고 시점마다 가장 나쁜 점 하나만 gradient를 만듭니다.

숫자로 보면 이렇습니다. 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 사각형이 x는 0에서 10 m까지, y는 −1.7에서 1.7 m까지 차지한다고 합시다.

- 연석 점 (4.0, 1.4)는 안에 있습니다. 네 변까지의 거리는 0.3, 3.1, 4.0, 6.0 m이므로 D = 0.3입니다. Gradient는 이 점이 밖으로 나갈 때까지 가장 가까운 변을 옮깁니다.
- 연석 점 (4.0, 2.0)은 밖에 있으므로 D = 0이고 무시됩니다.

**차선 구분선에는 페널티를 주지 않습니다.** 그래서 사각형이 옆 차선까지 뻗을 수 있습니다. 논문 표현으로는 "옆 차선 공간을 활용하는 사람의 경향을 흉내 낸" 것이고, 주차된 차를 피해 갈 때가 그런 경우입니다.

**Area loss.** 두 safety loss에는 뻔한 최솟값이 있습니다. 사각형을 점 하나로 줄여 버리는 것입니다. Area loss가 이를 막습니다.

```
L_area = Σ_t  exp( −α · w_t · l_t )        α = 0.01
```

w_t · l_t는 사각형 t의 넓이입니다. 큰 사각형은 비용이 거의 없고, 작은 사각형은 시점당 최대 1의 비용을 냅니다. α = 0.01일 때 3.5 m × 20 m 사각형(70 m²)의 비용은 e^(−0.7) ≈ 0.50, 3.5 m × 10 m(35 m²)는 0.70, 2 m × 4 m(8 m²)는 0.92입니다. (사각형 크기는 우리가 든 예이고, α는 논문의 값입니다.)

새로 추가한 loss의 가중치는 모두 1.0입니다.

![Figure 3. 두 장면(행)에서 예측한 corridor. 왼쪽 열은 corridor loss만으로 학습한 결과이고, 오른쪽 열은 safety loss와 area loss를 더한 결과입니다. 짙은 파란 선이 연석입니다. 오른쪽에서 사각형이 연석과 덜 겹칩니다. (논문 그림)](fig3.jpg)

Figure 3의 두 열을 행별로 비교해 봅시다. 보조 loss를 더한 오른쪽에서는 사각형이 더 넓습니다. Area loss의 효과입니다. 논문에 따르면 짙은 파란 연석과 겹치는 부분도 줄었습니다. 변화가 가장 잘 보이는 것은 윗줄입니다. 왼쪽에서는 사각형이 trajectory에 바짝 붙어 있고, 오른쪽에서는 차선을 채웁니다. 아랫줄은 좌측통행 도로에서의 회전입니다. 남은 문제에 대해서는 논문 캡션이 솔직하게 적고 있습니다. "인식 출력이 완벽하지 않아서 예측 corridor와 실제 지도가 조금 겹칠 수 있다"는 것입니다.

### 4단계: Refinement (CorDriver+)

**입력**은 예측 사각형과 인식된 장애물이고, **출력**은 같은 사각형이거나 더 작은 사각형입니다. 이 단계는 선택 사항이고 학습이 들어가지 않습니다. CorDriver와 CorDriver+의 차이가 바로 이 단계입니다.

테스트할 때 예측된 agent box와 연석을 장애물 점으로 두고 시점마다 MER을 한 번 더 풉니다. 결과가 예측에서 멀어지지 않도록 두 가지 제한을 둡니다. 다듬은 사각형은 예측한 중심 [ĉx, ĉy]를 원점으로 유지하고, 경계는 예측한 크기 [l̂, ŵ]를 넘지 못합니다. 따라서 사각형은 줄어들기만 합니다. 논문은 이 과정이 "corridor를 인식된 장애물에 맞게 사실상 줄인다"고 설명합니다.

3단계에서 이미 인식된 장애물을 피하도록 학습했는데 왜 또 필요할까요? Loss는 학습 데이터 전체에 걸친 평균적인 압력이지, 지금 이 frame에 대한 보장이 아니기 때문입니다. Refinement는 이 frame에 남아 있는 겹침을 없앱니다.

### 5단계: QP 풀기

**입력**은 reference trajectory ξ̂, corridor, 현재 상태이고, **출력**은 최종 trajectory ξ̃입니다.

![Figure 1의 오른쪽 절반. Optimizer의 세 가지 재료입니다. 위: 조향각 δ가 표시된 kinematic bicycle model. 가운데: corridor 제약으로, 화살표가 차를 사각형 안에 붙잡아 두는 모습입니다. 아래: trajectory 추종으로, 실선(최적화 결과)이 점선(reference)을 따라갑니다. 오른쪽: 도로를 위에서 본 그림으로, 겹쳐 쌓인 색 사각형이 시간에 따른 corridor이고 차 아이콘들이 최적화된 상태입니다. (논문 그림)](fig7.jpg)

상태는 x = [p_x, p_y, θ, v](위치, heading, 속도)이고 제어 입력은 u = [a, δ](가속도, 조향각)입니다. 문제는 다음과 같습니다.

```
u_0 … u_(N−1)에 대해 최소화:   Σ_t  (x_(t+1) − ξ̂_(t+1))ᵀ Q (x_(t+1) − ξ̂_(t+1))  +  u_tᵀ R u_t
제약:   x_(t+1) = A · x_t + B · u_t             dynamics
        x_t ∈ C_t        (t = 1 … N)            corridor
        u_min ≤ u_t ≤ u_max                      제어 한계
        x_0 = x_init                             현재 상태에서 출발
```

한 줄씩 보면 다음과 같습니다.

- **비용.** 첫 항은 상태와 reference trajectory 사이 거리의 제곱에 Q를 곱한 것이고, 둘째 항은 제어 입력의 크기에 R을 곱한 것입니다. Q와 R은 양의 대각 행렬입니다. 가속과 조향을 크게 쓰지 않으면서 network가 원한 trajectory에 가까이 있으라는 뜻입니다.
- **Dynamics.** Bicycle model을 선형화해서 선형 제약으로 남게 한 것입니다. 이 제약이 없으면 QP는 사각형 안의 아무 점 여섯 개나 내놓을 수 있고, 그중에는 차가 이어서 갈 수 없는 점들도 있습니다.
- **제어 한계.** 가속도와 조향각에 한계가 있습니다. 값은 나와 있지 않습니다.
- **Corridor.** 안전을 책임지는 hard constraint입니다. 아래에서 설명합니다.

제어 벡터가 6개이고 각각 숫자 2개이므로, 이 QP의 자유 변수는 12개뿐입니다.

**선형화한 bicycle model.** 논문에 인쇄된 행렬은 다음과 같습니다.

```
A = [ 1  0  −v·sinθ·Δt   cosθ·Δt      ]        B = [ 0    0                  ]
    [ 0  1   v·cosθ·Δt   sinθ·Δt      ]            [ 0    0                  ]
    [ 0  0   1           (tanθ / L)·Δt ]            [ 0    v / (L·cos²θ) · Δt ]
    [ 0  0   0           1            ]            [ Δt   0                  ]
```

Δt는 시간 간격, L은 wheelbase입니다. 1행과 2행은 위치가 heading 방향으로 속도 v만큼 움직인다는 뜻이고, 3행은 heading이 속도와 조향에 따라 변한다는 뜻이며, 4행은 속도가 가속도에 따라 변한다는 뜻입니다. 한 가지 짚어 둡니다(우리의 해석입니다). Bicycle model에서 heading 변화율은 v·tan(δ)/L이므로, 3행의 `tanθ`와 `cos²θ`에는 원래 heading θ가 아니라 조향각 δ가 들어가야 합니다. 논문의 오타로 보입니다.

행렬이 제대로 동작하는지 간단히 확인해 봅시다. 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. θ = 0, v = 6 m/s에서 선형화하고 Δt = 0.5초라고 합시다. 1행은 p_x(다음) = p_x + 0.5 · v이므로 차가 앞으로 3 m 갑니다. 2행은 p_y(다음) = p_y + 3 · θ이므로 heading이 0.1 rad이면 옆으로 0.3 m 움직입니다.

**Corridor 제약.** 먼저 사각형을 반평면 네 개의 교집합("H-representation")으로 다시 씁니다.

```
A_c · p ≤ b_c
```

p는 2D 점, A_c는 네 변의 바깥쪽 법선을 행으로 갖는 4 × 2 행렬, b_c는 네 개의 offset입니다. 말로 하면, p가 네 변 모두의 안쪽에 있을 때에만 사각형 안에 있다는 것입니다. A_c와 b_c는 그 시점의 [cx, cy, θ, l, w]에서 계산합니다.

차의 중심만 제약하면 차의 절반이 밖으로 삐져나올 수 있습니다. 그래서 ego box의 네 꼭짓점에 제약을 겁니다.

```
A_c · ( R̄_θ · [ ±l_ego , ±w_ego ]ᵀ + P_xy ) ≤ b_c
```

l_ego와 w_ego는 차의 절반 길이와 절반 폭이고, ± 부호의 조합이 네 꼭짓점을 만듭니다. P_xy는 차의 위치, R̄_θ는 현재 ego heading 근처에서 **선형화한** 회전 행렬입니다. 말로 하면, 차 좌표계의 꼭짓점 각각을 heading만큼 돌리고 위치만큼 옮긴 뒤, 그 결과가 사각형 안에 있어야 한다는 것입니다. 회전을 선형화해야 하는 이유는 실제 회전에 최적화 변수의 cos θ와 sin θ가 들어 있어서 그대로는 선형 제약이 아니기 때문입니다.

우리가 세어 보면 시점마다 꼭짓점 4개 × 변 4개 = 부등식 16개이고, 구간 전체로는 96개입니다.

**제어 입력에서 trajectory로.** QP는 최적 제어 입력열을 돌려줍니다. 이 입력을 초기 상태에서부터 차례로 적용하면 최종 trajectory ξ̃가 나옵니다.

**QP의 해가 없을 때.** 추론 중에는 soft 버전을 풉니다. Slack 변수로 corridor 부등식을 풀어 주고 나머지는 그대로 둔 것입니다. 논문은 이 대비책을 둔 상태에서 "테스트 중 실패가 관측되지 않았다"고 합니다. 이 대비책이 얼마나 자주 쓰였는지는 밝히지 않습니다.

### 6단계: QP를 거쳐 학습

**입력**은 QP의 출력 ξ̃와 사람의 trajectory ξ*이고, **출력**은 QP에 들어가는 값들에 대한 gradient입니다.

```
L_imi = L1( ξ̃ , ξ* )
```

Network의 원래 출력이 아니라 실제로 실행되는 trajectory가 사람의 trajectory와 비슷해야 한다는 뜻입니다. 이 loss의 gradient는 QP를 거꾸로 통과해야 합니다. 이를 KKT 조건의 implicit differentiation으로 처리합니다(OptNet 방식). KKT 조건이 최적해와 문제의 파라미터를 이어 주고, 이를 선형화한 연립방정식을 풀면 gradient가 나옵니다. Gradient를 받을 수 있는 대상은 세 가지입니다. 가중치 Q와 R, reference trajectory, corridor입니다.

전체 loss는 L_cor, L_map, L_agent, L_area, L_imi와 VAD 자체의 loss를 더한 것입니다. VAD가 원래 쓰던 planning constraint loss는 뺍니다. Corridor가 그 역할을 대신하기 때문입니다.

**2단계 학습 일정.**

| | Stage 1 | Stage 2 |
|---|---|---|
| 학습 대상 | 검출, 예측, 지도, planning, corridor (QP 제외) | QP를 거친 imitation loss를 추가하고 인식 head는 고정 |
| Epoch | 48 | 12 |
| A100 GPU 4장, GPU당 batch 2일 때 걸린 시간 | 약 4일 | 하루 미만 |
| 학습 sample에서 QP가 실패하면 | — | Reference trajectory로 L_imi를 계산 |

왜 두 단계일까요? QP는 trajectory와 corridor가 "어느 정도 정확해진" 뒤에야 의미가 있습니다. 학습 초기의 엉터리 corridor로는 대부분의 QP가 해를 갖지 못합니다.

최종 모델에서는 Q와 R만 gradient를 받습니다. 이유는 결과 절의 ablation에서 설명합니다.

## 예시로 따라가기

**1부. Corridor 제약이 한 시점에서 하는 일.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 횡방향 위치 y는 차선 중심에서 왼쪽으로 잰 값입니다.

| 항목 | 값 |
|---|---|
| t = 2초의 사각형 | 중심 y = 0.2 m, 폭 3.4 m이므로 y 범위는 −1.5 m부터 1.9 m까지 |
| Ego 차량 | 폭 1.8 m, 절반 폭 0.9 m |
| t = 2초의 reference trajectory | 중심이 y = 1.3 m이므로 왼쪽 꼭짓점은 y = 2.2 m |
| 위반량 | 2.2 − 1.9 = 0.3 m만큼 사각형 밖(실제 장면이라면 연석 위) |
| QP 결과 | 중심이 y ≤ 1.0 m로 옮겨지고, 왼쪽 꼭짓점은 1.9 m 이하 |

5단계의 표기로 보면 `A_c · p ≤ b_c`에서 걸리는 행은 왼쪽 변인 `y ≤ 1.9`입니다. 왼쪽 꼭짓점 두 개가 이 행을 어기고, 오른쪽 꼭짓점 두 개(y = 0.4 m)는 모든 행을 만족합니다.

QP는 그 한 점만 잘라 내지 않습니다. 앞뒤 시점이 bicycle model로 묶여 있으므로, 보정은 조향을 조금 다르게 하는 형태로 3초 전체에 나뉘어 들어갑니다. Reference가 y = 0.5 m에 있었다면 제약이 걸리지 않고, QP는 reference를 거의 그대로 돌려줍니다.

**2부. 논문에 실린 실제 장면 두 개.** 두 장면 모두 reference trajectory는 충돌하고 최적화된 trajectory는 충돌하지 않습니다. Figure 4의 각 패널은 구성이 같습니다. 위쪽은 corridor와 trajectory를 투영해 그린 카메라 영상입니다. 왼쪽 아래 "PREDICTION" 지도는 network의 인식 결과에 **reference** trajectory를 그린 것이고, 색은 t = 0의 보라에서 3초의 노랑으로 바뀝니다. 오른쪽 아래 "GROUND TRUTH" 지도는 실제 지도와 agent에 **최적화된** trajectory를 그린 것이고, 색은 초록에서 파랑으로 바뀝니다. 옅은 색으로 겹쳐 쌓인 사각형이 corridor입니다.

![Figure 4(c). 오른쪽으로 굽은 길. 왼쪽 지도("PREDICTION")의 확대 부분에서 reference trajectory가 굽은 길 바깥쪽의 연석(짙은 파란 선)에 올라타는 것이 보입니다. 오른쪽 지도("GROUND TRUTH")에서는 QP가 최적화한 trajectory가 사각형 안쪽과 도로 위에 머뭅니다. (논문 그림)](fig4.jpg)

| 단계 | 장면 (c): 굽은 길 | 장면 (d): 차가 늘어선 도로 |
|---|---|---|
| Reference trajectory | 곡선에서 바깥으로 밀려 구간 끝 무렵 연석에 닿습니다 | 오른쪽의 차량 box 쪽으로 쏠립니다 |
| Corridor | 사각형들이 굽은 길을 따라가며 연석에서 끝납니다 | 사각형들이 차량 사이의 빈 차선 안에 머뭅니다 |
| 최적화된 trajectory | 더 일찍 꺾어 도로 위에 머뭅니다 | Box와 거리를 두고 지나갑니다 |

![Figure 4(d). 차량(빨간 box)이 늘어선 도로. 왼쪽 확대 부분에서는 reference trajectory가 차량 box에 닿습니다. 오른쪽 확대 부분에서는 사각형의 제약을 받은 최적화 trajectory가 그 옆을 지나갑니다. (논문 그림)](fig5.jpg)

이 그림들에서 방법을 이해하는 데 중요한 점이 두 가지 있습니다. 첫째, reference와 corridor는 같은 ego query에서 나오는데도 여기서는 서로 어긋납니다. Trajectory는 바깥으로 밀리는데 사각형은 연석에서 멈춥니다. 둘의 지도학습 신호가 다르기 때문이라는 것이 우리의 해석입니다. Trajectory는 모방으로, corridor는 기하(MER label과 safety loss)로 학습합니다. 둘째, 실패는 3초 구간의 끝 쪽에서 일어납니다. 아래의 시점별 수치와 맞아떨어집니다.

## 결과

**Open-loop: nuScenes.** Planner가 기록된 장면을 보고 3초 plan을 내면, 그 plan을 기록과 비교합니다. 저자들은 더 엄격한 BEV-Planner의 평가 방식을 씁니다. Ego box(heading 포함), agent, 연석을 0.1 m 격자의 BEV 이미지에 그리고, 어느 한 시점이라도 픽셀이 겹치면 그 plan을 충돌로 셉니다. **L2**는 사람이 운전한 trajectory와의 거리, **ACR**은 agent 충돌률, **CCR**은 연석 충돌률이고 모두 낮을수록 좋습니다. 공정한 비교를 위해 UniAD, VAD-Base, AD-MLP는 ego 상태를 planning 입력으로 넣은 버전을 씁니다.

**1, 2, 3초의 평균**

| 방법 | L2 (m) | ACR (%) | CCR (%) |
|---|---|---|---|
| ST-P3 | 2.65 | 4.23 | 8.37 |
| UniAD | 0.46 | 0.37 | 1.59 |
| VAD-Base | 0.37 | 0.33 | 2.47 |
| AD-MLP | 0.35 | 0.37 | 2.93 |
| BEV-Planner | 0.35 | 0.34 | 3.16 |
| CorDriver | 0.37 | 0.13 | 0.92 |
| **CorDriver+** | 0.38 | **0.11** | **0.85** |

**같은 표를 시점별로 (1초 / 2초 / 3초)**

| 방법 | L2 (m) | ACR (%) | CCR (%) |
|---|---|---|---|
| ST-P3 | 1.59 / 2.64 / 3.73 | 0.69 / 3.62 / 8.39 | 2.53 / 8.17 / 14.4 |
| UniAD | 0.20 / 0.42 / 0.75 | 0.02 / 0.25 / 0.84 | 0.20 / 1.33 / 3.24 |
| VAD-Base | 0.17 / 0.34 / 0.60 | 0.04 / 0.27 / 0.67 | 0.21 / 2.13 / 5.06 |
| AD-MLP | 0.15 / 0.32 / 0.59 | 0.00 / 0.27 / 0.85 | 0.27 / 2.52 / 6.60 |
| BEV-Planner | 0.16 / 0.32 / 0.57 | 0.00 / 0.29 / 0.73 | 0.35 / 2.62 / 6.51 |
| CorDriver | 0.18 / 0.34 / 0.59 | 0.02 / 0.06 / 0.31 | 0.16 / 0.61 / 2.01 |
| **CorDriver+** | 0.18 / 0.35 / 0.60 | 0.00 / 0.04 / 0.29 | 0.14 / 0.57 / 1.86 |

**Closed-loop: Bench2Drive (CARLA v2).** 여기서는 planner가 실제로 운전합니다. DS는 driving score, SR은 success rate이고 둘 다 높을수록 좋습니다. 두 split은 서로 다른 protocol 버전으로 실행했습니다(bench2drive220은 v0.0.1, dev10은 "v0.03"). ST-P3, BEV-Planner, CorDriver+의 closed-loop 결과는 없습니다.

| 방법 | bench2drive220: DS / SR (%) | dev10: DS / SR (%) |
|---|---|---|
| UniAD | 37.72 / 9.54 | 47.01 / 20.00 |
| VAD-Base | 39.42 / 10.00 | 50.92 / 30.00 |
| AD-MLP | 9.14 / 0.00 | 18.54 / 0.00 |
| CorDriver | 37.53 / 12.72 | 67.85 / 37.50 |

**구성 요소별 ablation** (사전 학습한 인식 모델에서 출발해 12 epoch만 학습한 실험이라 위 표와 숫자가 다릅니다). 괄호 안은 M0 대비 변화율입니다.

| 모델 | L2 평균 (m) | ACR 평균 (%) | CCR 평균 (%) |
|---|---|---|---|
| M0: planning만 | 0.41 | 0.39 | 1.37 |
| M1: + corridor loss | 0.41 (0.0%) | 0.36 (−7.7%) | 1.32 (−3.6%) |
| M2: + safety loss와 area loss | 0.36 (−12.2%) | 0.27 (−30.8%) | 1.28 (−6.6%) |
| M3: + QP | 0.39 (−4.9%) | 0.22 (−43.6%) | 1.10 (−19.7%) |

| 모델 | L2 1 / 2 / 3초 | ACR 1 / 2 / 3초 | CCR 1 / 2 / 3초 |
|---|---|---|---|
| M0 | 0.17 / 0.37 / 0.70 | 0.0 / 0.18 / 1.00 | 0.17 / 1.06 / 2.87 |
| M1 | 0.17 / 0.37 / 0.69 | 0.04 / 0.25 / 0.78 | 0.10 / 1.00 / 2.87 |
| M2 | 0.16 / 0.33 / 0.59 | 0.0 / 0.14 / 0.66 | 0.12 / 0.88 / 2.85 |
| M3 | 0.18 / 0.36 / 0.62 | 0.0 / 0.12 / 0.55 | 0.14 / 0.78 / 2.38 |

**QP를 거쳐 온 imitation loss의 gradient를 어디까지 전달할 것인가?** 여덟 가지 조합 전체이고 1–3초 평균입니다. 설정 1이 최종 CorDriver입니다.

| ID: gradient가 전달되는 곳 | L2 (m) | ACR (%) | CCR (%) |
|---|---|---|---|
| 0: 없음 | 0.372 | 0.163 | 0.951 |
| **1: 가중치 Q, R** | 0.373 | 0.130 | **0.925** |
| 2: corridor | 0.372 | 0.150 | 1.022 |
| 3: reference trajectory | 0.379 | 0.156 | 1.192 |
| 4: 가중치 + corridor | 0.375 | 0.163 | 1.003 |
| 5: 가중치 + trajectory | 0.376 | 0.150 | 1.107 |
| 6: corridor + trajectory | 0.376 | **0.117** | 1.237 |
| 7: 셋 모두 | **0.369** | 0.137 | 1.029 |

**아무 문제가 없을 때의 모습.** Figure 4에는 평범한 상호작용 장면도 두 개 있습니다.

![Figure 4(a), "Cut-in the bicycle". 위: 카메라 영상입니다. 삼륜 스쿠터가 왼쪽에서 들어오고, 도로 위의 색 사다리꼴이 영상에 투영한 corridor입니다. 왼쪽 아래: network의 인식 결과와 reference trajectory. 오른쪽 아래: ground truth와 최적화된 trajectory. 겹쳐 쌓인 사각형들은 스쿠터 옆의 차선 안에 머뭅니다. (논문 그림)](fig9.jpg)

![Figure 4(b), "Yield to the vehicle". 짙은 색 SUV가 ego 차량 앞을 가로지릅니다. 카메라 영상에서 corridor의 먼 쪽 변은 SUV 바로 앞에서 끝납니다. 지도에서 ego trajectory(초록 box에 있는 짧은 선)는 길이가 몇 m뿐입니다. 차가 기다린다는 뜻입니다. (논문 그림)](fig10.jpg)

Figure 4(b)에서는 사각형보다 trajectory의 길이를 보세요. 아주 짧습니다. 거의 멈추겠다는 plan입니다. Corridor가 그 이유도 보여 줍니다. 먼 쪽 변이 가로지르는 차량에 걸려 있기 때문입니다. 논문이 말하는 해석 가능성이 이것입니다. Plan과, 그 plan을 정당화하는 영역이 둘 다 눈에 보입니다.

이 숫자들은 다음과 같이 읽으면 됩니다.

- **66.7%와 46.5%의 출처.** 둘 다 CorDriver+를 해당 지표에서 가장 좋은 baseline과 비교한 값입니다. ACR은 VAD의 0.33에서 0.11로, CCR은 UniAD의 1.59에서 0.85로 줄었습니다. Refinement가 없는 CorDriver로는 60.6%와 42.1%입니다. VAD와 비교하면 연석 충돌률은 2.47에서 0.85로 줄어듭니다.
- **충돌이 절반 넘게 줄어드는 동안 L2는 거의 변하지 않습니다.** L2는 사람과 얼마나 비슷한지를 재는 값이지 안전을 재는 값이 아닙니다. AD-MLP는 L2가 가장 낮지만(0.35) closed-loop driving score는 9.14입니다.
- **충돌은 대부분 구간 뒤쪽에서 일어납니다.** VAD의 연석 충돌률은 1초에서 0.21%, 3초에서 5.06%입니다. CorDriver+는 각각 0.14%와 1.86%입니다. MLP head가 가장 약한 곳에서 corridor가 가장 큰 도움이 됩니다.
- **Plan 개수로는 얼마일까요?** 마지막 표에서 0이 아닌 가장 작은 값이 0.0195%이고 다른 값은 모두 그 배수입니다. Plan 약 5,100개 중 1개에 해당하는 값입니다. 따라서 CorDriver의 3초 agent 충돌률 0.31%는 plan 약 16개, 연석 충돌률 2.01%는 약 103개입니다(우리의 추정이며, 논문은 개수를 밝히지 않습니다).
- **Refinement가 더하는 이득은 작습니다.** CorDriver에서 CorDriver+로 가면 ACR 0.13 → 0.11, CCR 0.92 → 0.85, L2 0.37 → 0.38입니다. 이득의 대부분은 학습한 corridor와 QP에서 이미 나옵니다.
- **구성 요소마다 좋아지는 지표가 다릅니다.** Safety loss와 area loss는 agent 충돌을 가장 크게 줄이고(0.36 → 0.27) L2까지 낮춥니다(0.41 → 0.36). 저자들은 이를 "planning할 때 주행 영역을 인식하는 것의 잠재적 이점"으로 해석합니다. QP는 연석 충돌을 가장 크게 줄이는 대신(1.28 → 1.10) L2가 조금 나빠집니다(0.36 → 0.39). 저자들은 이 정도 손해는 감수할 만하다고 봅니다.
- **Closed-loop 결과는 엇갈립니다.** 큰 split에서 success rate는 올랐지만(12.72% vs 10.00%) driving score는 VAD보다 낮습니다(37.53 vs 39.42). 큰 향상은 작은 dev10 split에서만 나타납니다.
- **QP를 거쳐 학습해서 얻는 이득은 작습니다.** 설정 0과 설정 1의 차이가 end-to-end 학습의 효과 전부입니다. ACR 0.163 → 0.130, CCR 0.951 → 0.925입니다. 위의 추정대로라면 3초 시점에서 agent와 충돌하는 plan이 4개 줄어든 것입니다. Gradient로 corridor나 reference까지 바꾸게 하면 어떤 조합에서든 연석 충돌률이 나빠집니다. 저자들은 이 gradient가 장면마다 크게 출렁이기 때문이라고 설명합니다. Corridor가 넓으면 해에 거의 영향을 주지 않고 좁으면 해를 크게 바꾸는 반면, Q와 R은 모든 sample에 고르게 작용합니다.
- **실행 시간.** Backbone이 159.6 ms로 "원래 VAD 모델과 거의 같고", QP가 44.7 ms를 더합니다. 28% 늘어 A100에서 frame당 약 200 ms입니다.

## 한계

- **대표 수치는 open-loop 결과입니다.** Closed-loop에서는 success rate가 몇 %p 오르는 정도이고, 주 split의 driving score는 오히려 낮습니다.
- **실시간이 아닙니다.** 저자들도 200 ms가 "일반적인 실시간 기준인 frame당 30 ms를 크게 넘는다"고 인정하는데, 그것도 데이터센터용 GPU에서 잰 값입니다.
- **Corridor의 품질은 인식 성능을 넘지 못합니다.** Corridor도 같은 network에서 나옵니다. Figure 3의 캡션도 인식이 부정확한 곳에서는 예측 corridor가 실제 지도와 조금 겹친다고 밝힙니다. Hard constraint는 인식한 장애물만 막아 줍니다.
- **시점마다 heading 방향의 사각형 하나뿐입니다.** 차선과 완만한 곡선에는 맞지만 L자 모양의 빈 공간은 표현하지 못합니다. 꼭짓점 제약에 쓰는 회전도 선형화한 것입니다.
- **충돌률이 0이 아닙니다.** Corridor를 hard constraint로 걸었는데도 plan의 0.85%는 연석에 닿습니다. 예측된 사각형 자체가 장애물과 겹쳤거나 soft 버전이 쓰였기 때문이라는 것이 우리의 해석입니다.
- **QP에 해가 있다는 보장이 없습니다.** 대비책인 soft 버전은 안전을 책임지는 바로 그 제약을 풀어 줍니다. 이 버전이 얼마나 자주 쓰였는지는 논문에 없습니다.
- **구간이 짧고 전진만 다룹니다.** 3초 동안 여섯 시점이고, 기어와 후진 개념이 없습니다.
- **End-to-end 학습 부분의 결과가 가장 약합니다.** 저자들도 hard constraint에서 나오는 gradient가 불안정하다고 밝히고, penalty 함수로 바꾸는 방안을 향후 과제로 듭니다.
- **빠진 세부 사항이 있습니다.** Q, R, 제어 한계, wheelbase의 값, bicycle model을 선형화하는 기준점, QP solver, 평가 집합의 크기가 나와 있지 않습니다. Dynamics 행렬에는 오타로 보이는 부분이 있습니다(δ가 있어야 할 자리에 θ, 우리의 해석입니다).
- **차이가 작고 반복 실험이 없습니다.** Gradient ablation의 결론 몇 개는 plan 몇 개의 차이에 기대고 있고(위의 추정 참고), 설정마다 학습을 한 번씩만 했습니다.

## 궁금할 만한 질문

**Q. Corridor가 hard constraint인데 왜 아직도 충돌이 있나요?**
제약이 말하는 것은 "예측된 사각형 안에 있어라"뿐입니다. 그 사각형이 비어 있다는 말은 아닙니다. 사각형은 같은 카메라 network가 예측하고, 인식이 완벽하지 않은 곳에서는 실제 지도와 겹칠 수 있다고 논문도 적고 있습니다. 게다가 QP의 해가 없으면 slack 변수로 corridor를 풀어 줍니다. 남은 0.11%와 0.85%를 원인별로 나눈 분석은 논문에 없고, 여기 적은 두 가지 설명은 우리의 해석입니다.

**Q. Corridor와 reference trajectory가 같은 ego query에서 나오는데, 하나가 틀리면 다른 하나도 똑같이 틀리지 않나요?**
꼭 그렇지는 않습니다. Figure 4의 (c)와 (d)가 둘이 어긋나는 경우를 보여 줍니다. Trajectory는 사람의 경로를 모방하도록 학습합니다. Corridor는 기하를 기준으로 학습합니다. MER label에, 모델 자신이 인식한 연석과 agent에 대한 loss가 더해집니다. 그래서 둘은 틀리는 방식이 다릅니다. Ablation도 이를 뒷받침합니다. 같은 network 위에 QP를 더하면(M2 → M3) reference만으로는 남아 있던 충돌이 줄어듭니다. 다만 인식이 장애물을 아예 놓치면 둘 다 함께 실패할 수 있습니다.

**Q. 왜 일반적인 다각형이나 occupancy grid가 아니라 사각형인가요?**
논문이 드는 이유는 세 가지입니다. 도로와 agent box가 이미 상자 모양에 가깝고, 시점당 숫자 다섯 개는 4D occupancy보다 훨씬 가벼우며, 사각형은 선형 부등식 네 개여서 optimizer가 QP로 남습니다. 대신 표현력을 잃습니다. Heading에 맞춘 사각형 하나로는 T자 교차로나 급회전 때 차가 쓸고 지나가는 영역을 나타낼 수 없습니다.

**Q. UniAD의 사후 최적화와는 무엇이 다른가요?**
UniAD는 network가 일을 끝낸 뒤에 회귀한 trajectory를 예측된 occupancy 칸에서 밀어냅니다. 차량 모델이 없고, 안전 영역을 명시하지도 않습니다. CorDriver는 network가 안전 영역 자체를 출력하고, optimizer에 kinematics와 제어 한계가 들어 있으며, optimizer가 학습 과정 안에 있어서 imitation loss가 그 출력을 봅니다. 실제로는 세 번째 차이의 영향이 가장 작습니다. QP를 거쳐 학습해도 숫자가 조금만 바뀌기 때문입니다.

**Q. QP를 거쳐 backpropagation하는 것이 왜 이렇게 도움이 안 되나요?**
논문의 답은 corridor와 reference에 대한 gradient가 불안정하다는 것입니다. Corridor가 넓으면 제약이 걸리지 않아 gradient가 사실상 0이고, 좁으면 작은 변화가 해 전체를 움직입니다. Network는 sample마다 이 두 상황을 뒤섞어 보게 됩니다. 반면 Q와 R은 모든 sample에서 같은 방식으로 비용의 비중을 조절합니다. 저자들은 hard constraint를 penalty 함수로 바꾸는 것을 향후 과제로 제안합니다.

**Q. Open-loop 수치와 closed-loop 수치 중 무엇을 믿어야 하나요?**
둘 다 믿되, 서로 다른 질문에 대한 답으로 봐야 합니다. Open-loop 수치는 실제 카메라 데이터에서 계획한 3초 경로가 agent나 연석과 훨씬 덜 겹친다는 것을 말해 줍니다. 차가 더 잘 달린다는 뜻은 아닙니다. 그 plan대로 주행한 적이 없기 때문입니다. Closed-loop 수치는 시뮬레이션에서 실제 주행을 시험한 것이고, 결과는 소박합니다. Success rate는 올랐고, 큰 split의 driving score는 비슷하거나 낮으며, CorDriver+의 결과는 없습니다.

**Q. 재현하려면 무엇이 필요한가요?**
기반 모델인 VAD, MER label을 계산할 지도와 box annotation이 있는 nuScenes, 미분 가능한 QP layer(논문은 OptNet과 differentiable convex optimization layers를 인용합니다), 그리고 A100 GPU 네 장으로 닷새 정도가 필요합니다. Corridor 쪽 hyperparameter는 모두 나와 있습니다(N = 6, Δt = 0.5초, 30 m × 15 m 영역, 0.5 m 간격 sampling, α = 0.01, 가중치는 모두 1.0). QP의 비용 가중치와 제어 한계는 나와 있지 않습니다.

## 실전 관점

**주차 스택에서의 위치.** 주차에 쓸모 있는 부분은 카메라 network가 아니라 "학습 모듈이 볼록한 빈 영역을 출력하고 optimizer가 그 영역을 지킨다"는 인터페이스입니다. Committed trajectory 분포를 학습하는 framework(IROS 2023)에서는 network가 sampling-based planner에게 어디를 sampling할지 알려 주었습니다. Corridor head를 같은 encoder에 붙이면 차가 어디에 있어도 되는지까지 알려 줄 수 있습니다. QP 자체는 bicycle model을 쓰는 6-step 선형 MPC이고, non-uniform horizon MPC(IEEE Access 2021)와 같은 계열입니다. 그런 controller에 시점별 사각형 제약을 더하는 것은 큰 수정이 아닐 것입니다.

LiDAR 지도가 있는 주차장이라면 corridor를 학습할 필요가 아예 없습니다. Figure 2의 MER label 생성 단계가 이미 occupancy map 위에서 동작하는 기하학적 빈 공간 추출기이기 때문입니다. 학습이 의미 있는 경우는 빈 공간을 영상에서 추론해야 할 때뿐입니다. Metric 지도 없이 AVM 카메라로 주차선만 보는 차가 그런 예입니다.

**실제 차에서 문제가 될 부분.**

- **주차는 차선 주행과 다릅니다.** 직각 주차 칸으로 돌아 들어가는 차는 heading이 빠르게 바뀌고 후진도 합니다. 현재 heading에 맞춘 사각형 하나로는 그 footprint를 담을 수 없고, target-tree planner의 path는 사각형을 벗어날 것입니다.
- **정밀도.** 평가 지표가 0.1 m 격자를 씁니다. 주차는 기둥까지 남은 마지막 10–20 cm에서 성패가 갈립니다.
- **선형화.** Bicycle model과 꼭짓점 회전을 현재 상태 근처에서 선형화합니다. 조향각이 크고 진행 방향이 바뀌는 기동에서는 이 근사가 나빠집니다.
- **계산량.** A100에서 frame당 200 ms는 차량 탑재 컴퓨터에 올릴 수 있는 수준이 아닙니다.

**일주일 안에 해 볼 실험.** Narrow-space 주차 planner의 로그에 MER을 돌려 봅니다. 계획된 path의 시점마다 occupancy map에서 heading 방향의 가장 큰 빈 사각형을 구하고, 차의 footprint가 그 안에 들어가는지 확인합니다. Footprint가 들어가는 시점의 비율을 전진 구간과 후진 구간으로 나눠 보면, 시점당 사각형 하나가 주차에서 쓸 만한 제약인지 알 수 있습니다. 후진 구간에서 이 비율이 낮게 나오면 아래 아이디어를 뒷받침하는 직접적인 근거가 됩니다.

**논문 아이디어.** "주차를 위한 SE(2) corridor"입니다. 시점마다 방향이 다른 box 여러 개, 또는 target tree 가지를 따라 놓은 box들의 합집합을 corridor로 삼고, 이를 tracker의 QP 제약과 planner의 sampling 영역 양쪽에 씁니다. 이 논문의 평가 방식에서도 가져올 만한 것이 있습니다. 충돌을 숫자 하나로 뭉뚱그리지 않고 장애물 종류별(차량, 기둥, 연석, 주차선)로 나눠 보고하는 것입니다.

## 용어 정리

- **Safe corridor**: trajectory가 벗어나면 안 되는, 장애물 없는 볼록 영역의 연결. 여기서는 미래 시점마다 사각형 하나.
- **Maximum Empty Rectangle (MER)**: 주어진 점을 포함하면서 장애물 점은 하나도 포함하지 않는 가장 큰 사각형. Corridor label 생성과 refinement에 쓴다.
- **Reference trajectory**: network의 planning head가 회귀한 trajectory. QP가 이것을 따라간다.
- **Ego query**: VAD에서 ego 차량을 나타내는 학습된 feature 벡터. Trajectory와 corridor를 모두 여기서 뽑아낸다.
- **H-representation**: 볼록 영역을 변마다 하나씩의 선형 부등식 A·p ≤ b로 쓰는 표현.
- **Differentiable QP**: network의 layer로 쓰는 quadratic program. Gradient는 KKT 조건에서 얻는다.
- **ACR / CCR**: agent 충돌률 / 연석 충돌률. 구간 안에서 ego box가 agent나 연석에 닿은 plan의 비율.
- **Open-loop / closed-loop**: plan을 기록된 로그와 비교하는 평가 / planner가 simulator에서 직접 운전하는 평가.
- **CorDriver+**: 테스트할 때 예측된 사각형을 인식된 장애물에 맞춰 줄이는 단계를 더한 CorDriver.
