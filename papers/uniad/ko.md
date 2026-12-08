> **TL;DR** UniAD는 주행 스택 전체(tracking, online mapping, motion forecasting, occupancy prediction, planning)를 카메라만 쓰는 network 하나에 담고, 모든 부분을 최종 plan이 좋아지는 방향으로 학습합니다. 모듈끼리는 box나 목록 대신 학습된 query 벡터를 주고받습니다. nuScenes에서 이전의 카메라 기반 end-to-end planner인 ST-P3와 비교하면 plan의 평균 L2 오차가 2.11 m에서 1.03 m로, 충돌률이 0.71%에서 0.31%로 줄었습니다.
>
> **고전인 이유:** CVPR 2023 Best Paper를 받았고, "모듈 구조는 유지하되 end-to-end로 학습하는" 주행 모델의 기준 구조가 되었습니다. 이후에 나온 end-to-end planner는 대부분 UniAD와 성능을 비교합니다. UniAD의 open-loop 수치는 나중에 이런 planner를 어떻게 평가해야 하는지를 둘러싼 논쟁의 중심이 되기도 했습니다.

| 한눈에 보기 | |
|---|---|
| **과제** | 카메라만으로 하는 주행. Agent 검출과 추적, 지도 생성, motion과 occupancy 예측, planning을 network 하나로 처리합니다 |
| **입력 → 출력** | 주변 카메라 영상의 짧은 시퀀스 + 주행 명령(좌회전 / 우회전 / 직진) → 3 s 구간의 ego waypoint 6개. Track, 지도, 예측, occupancy도 함께 나오므로 중간 결과를 확인할 수 있습니다 |
| **핵심 아이디어** | 스택을 planning에서 거꾸로 설계하고 모듈을 query 벡터로 연결해, planning loss가 앞단 모듈까지 학습시키게 합니다 |
| **실험 환경** | nuScenes validation set, open-loop 평가(모델이 실제로 운전하지는 않습니다) |
| **대표 결과** | 평균 L2 1.03 m, 충돌률 0.31%. ST-P3는 2.11 m, 0.71% |
| **코드** | 공개. github.com/OpenDriveLab/UniAD |

## 왜 이 논문인가

차 한 대가 교차로에 들어서는 장면을 떠올려 봅시다. 옆에서 다른 차가 빠르게 다가오는데 detector가 한 프레임 동안 그 차를 놓칩니다. 고전적인 스택에서는 이야기가 여기서 끝납니다. Planner가 받는 것은 box 목록인데 그 차는 목록에 없고, planner는 전달받지 못한 대상에 반응할 방법이 없습니다.

Sampling 기반 주차 planner도 그런 사슬의 맨 끝에 있습니다. TargetTree-RRT\*(T-ASE 2022) 같은 target-tree planner는 지도, 장애물, 목표가 이미 주어졌다고 보고 시작합니다. UniAD는 질문을 반대쪽에서 던집니다. 결국 차를 움직이는 것이 planner라면, planner에 정말 필요한 인식 과제와 예측 과제는 무엇이고 그 결과는 어떤 형태로 전달되어야 할까요?

이 글에서 얻을 것은 두 가지입니다. 하나는 지금도 대부분의 end-to-end 주행 모델이 따르는 기본 구조이고, 다른 하나는 planning 평가 방식에 관한 교훈입니다.

## 먼저 알아둘 것

- **Bird's-eye-view (BEV) feature.** 차 주변의 카메라 6대는 각자 원근이 있는 영상으로 세상의 일부만 봅니다. BEV encoder(여기서는 BEVFormer)는 이 영상들을 합쳐 차를 중심으로 위에서 내려다본 격자 하나를 만듭니다. 격자의 각 칸에는 그 지점의 바닥에 무엇이 있는지를 나타내는 feature 벡터가 들어 있습니다. 뒤에 나오는 모든 모듈이 이 격자를 읽습니다.
- **Query와 attention.** DETR 같은 transformer 기반 detector에서 **query**는 학습된 벡터입니다. Attention을 통해 feature 집합에 "질문"을 던지고, 돌아온 답으로 자신을 갱신합니다. **Self-attention**은 query끼리 정보를 주고받는 연산입니다. **Cross-attention**은 query가 BEV 격자 같은 다른 대상을 읽는 연산입니다. **Deformable attention**은 격자 전체가 아니라 기준 위치 주변의 점 몇 개만 읽는 가벼운 cross-attention입니다. Layer를 몇 번 거치면 query 하나가 물체 하나를 나타내게 됩니다. UniAD는 같은 방법을 agent, 지도 요소, ego 차량에 모두 적용합니다.
- **예측과 label 짝짓기.** Query 기반 detector의 출력은 순서가 없는 집합입니다. 그래서 loss를 계산하기 전에 어느 예측이 어느 label 물체에 해당하는지부터 정해야 합니다. Hungarian algorithm (bipartite matching)은 전체 비용이 가장 낮은 일대일 짝을 찾습니다. UniAD는 tracker에서 이 짝짓기를 한 번 하고 뒷단에서 그대로 다시 씁니다.
- **Multimodal motion forecasting (다중 모드 움직임 예측).** 앞차가 꺾을지 직진할지는 아무도 모릅니다. 그래서 예측 모델은 미래 trajectory 후보(mode)를 여러 개 내놓고 후보마다 점수를 붙입니다. **minADE**는 그중 가장 잘 맞은 후보와 실제 움직임 사이의 평균 거리이고, **minFDE**는 마지막 지점에서만 잰 거리입니다.
- **Occupancy prediction (점유 예측).** Agent마다 trajectory 하나를 내는 대신, 미래 시점마다 위에서 본 격자를 하나씩 예측합니다. 각 칸은 "여기에 무언가가 있을 것이다"를 나타냅니다.
- **Open-loop 평가.** 모델은 기록된 주행을 보면서 plan을 출력합니다. 이 plan을 사람 운전자가 실제로 간 경로와 비교한 값이 **L2 오차**(m)이고, 기록에 남은 다른 agent의 위치와 겹치는지 확인한 값이 **충돌률**입니다. 모델이 실제로 운전하는 것은 아니므로, 모델이 실수해도 다음에 보는 입력은 달라지지 않습니다.

아래에서 계속 쓰이는 약속이 하나 있습니다. 이 모델의 시간 간격은 0.5 s입니다. Motion 예측은 12 step(6 s), plan은 6 step(3 s), occupancy 예측은 5 step(현재 + 2 s)입니다.

## 문제

![Figure 1. 주행 스택을 구성하는 여러 방식. 왼쪽: (a) 과제마다 따로 둔 모델, (b) backbone 하나를 공유하고 과제마다 head를 둔 구조. 오른쪽: end-to-end 설계 세 가지. (c.1)은 센서에서 planner로 바로 가고, (c.2)는 중간 모듈을 일부만 두며, (c.3) UniAD는 tracking과 mapping의 결과를 motion으로, motion의 결과를 occupancy로 보내고 이 모두를 planner에 전달합니다. (논문 그림)](fig1.jpg)

UniAD 이전에 널리 쓰인 설계는 Figure 1에 그려진 네 가지였고, 저마다 약점이 있었습니다.

| 설계 | 방식 | 약점 |
|---|---|---|
| (a) 독립 모델 | 과제마다 network를 따로 두고 각자의 지표로 학습합니다. 산업용 스택이 대부분 이렇습니다. | 인터페이스를 지날 때마다 정보가 사라지고 오차가 쌓입니다. 모델마다 학습 목표가 달라 feature도 서로 어긋납니다. |
| (b) Multi-task learning | Backbone 하나를 공유하고 과제마다 head를 둡니다. | 과제끼리 서로 성능을 깎을 수 있고("negative transfer"), head끼리 협력하지 않습니다. |
| (c.1) 직접 end-to-end | 센서 입력에서 trajectory를 바로 출력하고, 중간 과제는 학습하지 않습니다. | 실패했을 때 들여다볼 중간 결과가 없고, 안전을 확보할 수단도 없습니다. |
| (c.2) 일부만 갖춘 파이프라인 | End-to-end이지만 중간 과제를 일부만 둡니다. | 방법마다 과제가 하나 이상 빠져 있습니다. |

논문의 Table 1은 (c.2)에 속하는 기존 방법이 각각 어떤 과제를 다루는지 정리합니다. 표로 옮겨 보면 패턴이 바로 보입니다.

| 방법 | 포함한 과제 | 빠진 과제 |
|---|---|---|
| PnPNet, ViP3D | Detection, tracking, motion | Map, occupancy, planning |
| P3 | Occupancy, planning | Detection, tracking, map, motion |
| MP3 | Map, occupancy, planning | Detection, tracking, motion |
| ST-P3 | Map, occupancy, planning | Detection, tracking, motion |
| LAV | Detection, map, motion, planning | Tracking, occupancy |
| **UniAD** | 여섯 가지 모두 | 없음 |

PnPNet과 ViP3D는 애초에 planning을 위해 제안된 방법이 아닙니다. 인식과 예측을 함께 학습한다는 점이 같아서 논문이 목록에 넣었습니다.

그래서 논문은 설계 문제를 묻습니다. Planner에 필요한 앞단 과제는 무엇이고, 이 과제들이 서로 도움이 되려면 어떻게 연결해야 할까요?

## 핵심 아이디어

스택을 **planning에서 거꾸로** 설계합니다. Plan에 도움이 되는 과제를 모두 넣고, 모듈 사이는 사람이 형식을 정한 출력이 아니라 **query**로 연결합니다.

Bounding box는 "(x, y)에 차가 있고 heading은 θ"라는 사실만 전합니다. Query는 256차원 벡터이고, 그 내용에 더해 network가 그 차에 대해 쓸모 있다고 판단한 정보를 모두 담습니다. Detector가 heading을 조금 틀리더라도 motion 모듈은 그 추정의 근거까지 넘겨받으므로 오차를 만회할 수 있습니다. 또 모든 인터페이스가 미분 가능한 벡터이기 때문에 planning loss가 motion, tracking, mapping 모듈까지 거슬러 올라가 이 모듈들이 무엇을 배울지에 영향을 줍니다.

Ego 차량에도 query가 하나 배정되고, 이 query는 다른 agent들과 함께 motion forecasting을 거칩니다. 여기서 나온 ego의 예측은 다른 agent가 어떻게 움직일지를 "보면서" 만든 대략적인 plan인 셈입니다.

**비유.** 병원을 생각해 봅시다. 예전 방식에서는 전문의가 집도의에게 "왼쪽 다리 골절"이라는 한 줄짜리 팩스를 보내고, 수술이 잘됐는지가 아니라 자기 진단이 맞았는지로 평가받습니다. UniAD 방식에서는 환자 차트 전체가 진료과를 차례로 돌고, 전문의마다 소견을 덧붙이며, 모두가 수술 결과로 평가받습니다. X-ray에 보이는 애매한 그림자는 한 줄짜리 팩스에는 절대 실리지 않지만, 차트에는 남아 있어서 집도의가 볼 수 있습니다.

| | 고전적인 모듈형 스택 | UniAD |
|---|---|---|
| 모듈 사이의 인터페이스 | Box, track 목록, polyline | Query 벡터 |
| 모듈의 학습 목표 | 자기 지표 | 자기 loss와 planning을 포함한 뒷단의 모든 loss |
| 검출을 놓쳤을 때 | Planner는 알 수 없습니다 | Planner가 BEV feature를 직접 읽습니다 |
| Ego 차량 | 예측 모듈 바깥에 있습니다 | 예측 모듈 안의 agent 가운데 하나입니다 |

## 작동 방식

```flow
1. BEV encoder | 카메라 영상 6장을 위에서 본 200 × 200 feature 격자 B 하나로 바꿉니다(BEVFormer).
2. TrackFormer | Detection query와 track query가 B를 읽고 agent query가 됩니다. Ego 차량을 나타내는 query가 하나 더 있습니다.
3. MapFormer | Map query 300개가 차선, 구분선, 횡단보도, 주행 가능 영역을 분할합니다.
4. MotionFormer | Agent query마다 다른 agent, 지도, 자신의 목표 지점을 attention으로 살피고 미래 후보 6개를 출력합니다.
5. OccFormer | BEV feature를 시간 방향으로 전개하면서 각 agent가 어느 칸을 차지할지 예측합니다.
6. Planner | Ego query와 주행 명령이 B를 읽고 waypoint 6개(3 s)를 출력합니다. 추론할 때는 optimizer가 이 waypoint를 점유된 칸에서 밀어냅니다.
```

![Figure 2. 왼쪽에서 오른쪽으로 본 UniAD 파이프라인. 카메라 영상이 BEV feature B(회색 원)가 되고, 모든 모듈이 B를 읽습니다. TrackFormer(파랑)와 MapFormer(보라)가 agent query와 map query를 만들고, MotionFormer(초록)가 모든 agent의 미래를 예측하며, OccFormer(노랑)가 미래 occupancy를 예측하고, Planner(빨강)가 ego trajectory를 출력합니다. (논문 그림)](fig2.jpg)

Figure 2는 왼쪽에서 오른쪽으로 읽으면 되고, 화살표가 두 종류라는 점을 눈여겨보면 좋습니다. 회색 BEV feature B는 **모든** 모듈로 갑니다. 색이 있는 query 묶음은 **다음** 모듈로만 갑니다. 구조는 이것이 전부입니다. 장면 전체를 담은 공유 feature 하나가 있고, 그 위에서 query 벡터가 모듈을 지날 때마다 정보를 더해 갑니다. Query와 feature는 모두 256차원입니다.

### 1단계: BEV encoder

**입력**은 여러 카메라로 찍은 짧은 영상 시퀀스이고, **출력**은 BEV feature B입니다. B는 채널이 256개인 200 × 200 격자입니다.

영상은 image backbone(기본 모델은 ResNet-101)과 BEVFormer encoder를 거칩니다. BEVFormer는 영상 feature를 위에서 본 격자로 옮기고, 이전 프레임의 BEV feature도 함께 섞습니다. 한 칸이 0.512 m이므로 격자는 x, y 방향으로 차 주변 ±51.2 m를 덮습니다.

크기 감각을 잡아 보면, 4.5 m × 1.9 m 크기의 차는 대략 9 × 4칸을 차지하고 보행자는 한 칸을 차지합니다.

**필요한 이유.** Tracking, mapping, 예측, occupancy, planning은 모두 지면 위에서 추론합니다. 위에서 본 feature를 공유하면 좌표계가 하나로 통일됩니다. 어떤 query가 "20 m 앞을 보라"고 하면 모든 모듈이 같은 위치를 가리킵니다. 저자들은 UniAD가 BEVFormer에 묶여 있지 않고 다른 BEV encoder로 바꿔도 된다고 강조합니다.

### 2단계: TrackFormer, 검출과 추적을 한 번에

**입력**은 B와 query 묶음입니다. **출력**은 유효한 agent마다 하나씩 나오는 256차원 feature(Q_A, agent 수는 N_a)와 위치 P_A, 그리고 ego-vehicle query 하나입니다.

Query는 두 종류이고 transformer decoder layer 6개가 처리합니다.

- **Detection query**(초기 900개)는 처음 나타난 agent를 찾습니다.
- **Track query**는 이전 프레임에서 찾은 agent의 query를 그대로 가져와 갱신한 것입니다. B를 읽는 것 외에, 이전 프레임들에서 저장해 둔 query와 self-attention을 해서 시간 방향의 정보를 모읍니다.

따라서 agent의 ID는 "한 프레임 뒤의 같은 query"로 정해집니다. 프레임 사이에 box를 짝짓는 별도의 수작업 단계가 없고, 미분이 끊기는 부분도 없습니다.

**학습할 때.** 학습 clip의 첫 프레임에서는 모든 query가 detection query이고 Hungarian algorithm으로 label 물체와 짝지어집니다. 다음 프레임에서는 짝이 맺어졌던 query가 track query가 되어 자기 물체를 그대로 이어받습니다. Detection query는 새로 나타난 나머지 물체하고만 짝을 짓습니다. 짝지어진 예측은 label box와의 3D IoU가 0.5를 넘을 때만 다음 프레임으로 넘깁니다. 품질이 나쁜 짝이 뒤 프레임을 오염시키지 않게 하려는 장치입니다.

**추론할 때.** Label이 없으므로 classification score로 판단합니다. Detection query는 score가 0.4를 넘으면 track이 되고, track query는 score가 0.35를 넘는 동안 유지됩니다. 잠깐 가려진 경우를 버티기 위해, track은 score가 연속으로 2 s 동안 0.35 아래에 머물렀을 때만 삭제합니다.

**Ego query.** Ego 차량을 나타내는 query가 하나 더 있습니다. 이 query는 짝짓기에서 제외되고 ego의 위치만 회귀합니다. 뒤에서 중요해집니다. 다른 agent와 함께 MotionFormer를 지나 planner까지 갑니다.

**필요한 이유.** 뒤의 모듈에는 agent마다 안정적인 손잡이가 필요하고, 잠깐 가려진 agent도 예외가 아닙니다. 논문은 tracking을 파이프라인 안에 두면 과거 이력이 가려진 agent를 처리하는 데 도움이 되어, 뒷단에서 치명적인 판단을 피할 수 있다고 설명합니다.

### 3단계: MapFormer, 도로를 query로

**입력**은 B입니다. **출력**은 도로 class 네 가지의 분할 결과와 map query Q_M 300개입니다.

MapFormer는 query 기반 분할 모델인 Panoptic SegFormer를 바탕으로 만들었습니다. 차선, 구분선, 횡단보도는 "thing"으로 다룹니다. 개별 instance로 나누고, query 300개를 써서 bipartite matching으로 label과 짝짓습니다. 주행 가능 영역은 "stuff"로 다루며 query 하나를 고정 배정합니다. Location decoder layer 6개와 mask decoder layer 4개를 쌓습니다. 모든 layer를 지도학습하지만, 다음 단계로 넘기는 Q_M은 location decoder를 지난 thing query 300개뿐입니다.

**필요한 이유.** HD map이 없으면 모델이 차선을 스스로 찾아야 합니다. 그리고 차선의 위치를 아는 예측 모델은 차가 어디로 갈지 훨씬 잘 맞힙니다. 그려진 지도 대신 차선 **query**를 넘기면, MotionFormer가 agent가 따라갈 법한 개별 차선에 attention을 할 수 있습니다.

### 4단계: MotionFormer, 누가 어디로 가는가

**입력**은 agent query Q_A, map query Q_M, 그리고 B입니다. **출력**은 agent마다 T = 12 step(6 s) 길이의 trajectory 후보 K = 6개와 각 후보의 점수입니다.

장면 전체가 공유하는 좌표계에서 모든 agent를 한 번의 forward pass로 예측합니다. 많은 예측 모델은 장면 전체를 agent마다 그 agent의 좌표계로 돌려 놓고 agent 수만큼 반복 실행하는데, 비용이 큽니다. 공유 좌표계의 대가는 "직진"의 방향이 agent마다 다르다는 것입니다. 아래에서 설명할 회전된 anchor가 이 문제를 해결하는 장치라고 우리는 해석합니다.

![Figure 4. MotionFormer layer 하나를 아래에서 위로 읽습니다. 맨 아래 줄: query position을 만들 때 encoding해서 더하는 위치 네 가지(scene-level anchor의 끝점, agent-level anchor의 끝점, 현재 위치, 이전 layer의 goal point)와 이전 layer의 context입니다. 가운데: 세 가지 interaction block이고, 각각 agent query, map query, BEV feature B를 읽습니다. 위: 세 출력을 이어 붙인 뒤 trajectory, 점수, 다음 context로 변환합니다. (논문 그림)](fig7.jpg)

Figure 4는 3개를 쌓은 layer 가운데 하나를 보여 줍니다. Agent마다 mode 하나에 하나씩 **motion query**가 6개 있습니다. Motion query는 두 부분으로 이루어집니다. 이전 layer가 알아낸 내용인 **context** Q_ctx와, 이 mode가 어디로 가야 하는지를 나타내는 **position** Q_pos입니다.

**세 가지 interaction (Eq. 1, 2).**

```
Q_a = MHCA( MHSA(Q), Q_A )            agent–agent
Q_m = MHCA( MHSA(Q), Q_M )            agent–map
Q_g = DeformAttn( Q, x̂_T^(l−1), B )   agent–goal point
```

MHSA는 multi-head self-attention, MHCA는 multi-head cross-attention입니다. 말로 풀면 첫 줄은 "다른 agent들은 무엇을 하고 있는가?", 둘째 줄은 "내가 따라갈 수 있는 차선은 어느 것인가?"를 묻습니다. 셋째 줄의 x̂_T^(l−1)은 이전 layer l − 1이 예측한 trajectory의 끝점(goal point)입니다. Query는 이 끝점 주변에서 고른 4개 점의 BEV feature를 읽습니다.

![Figure 5. Agent–goal interaction. 왼쪽 아래의 차에는 trajectory 후보가 두 개 있습니다(파란 곡선). 후보마다 query는 예측한 goal(빨간 별) 주변의 점 몇 개(파란 삼각형)에서만 BEV feature를 읽습니다. 그래서 후보마다 자기 목적지에 무엇이 있는지 알게 됩니다. 이 그림에서는 한쪽에 오토바이가, 다른 쪽에 트럭이 있습니다. (논문 그림)](fig8.jpg)

Figure 5를 보면 셋째 interaction이 왜 쓸모 있는지 알 수 있습니다. 끝점이 트럭 위에 놓인 후보는 다음 layer에서 알아채고 고칠 수 있습니다. 끝점을 layer마다 다시 예측하므로 trajectory는 대략적인 형태에서 정밀한 형태로 다듬어집니다.

세 결과는 병렬로 계산하고, 이어 붙여 MLP에 통과시키면 새 context Q_ctx가 됩니다.

**Query position (Eq. 3).**

```
Q_pos = MLP(PE(I^s)) + MLP(PE(I^a)) + MLP(PE(x̂_0)) + MLP(PE(x̂_T^(l−1)))
```

PE는 sinusoidal position encoding입니다. 네 항은 위치에 관한 힌트 네 가지이고 모두 더합니다.

| 기호 | 의미 | 도움이 되는 이유 |
|---|---|---|
| I^a | Agent-level anchor. Agent 자신의 좌표계에서 본 전형적인 끝점 6개 중 하나이고, 학습 데이터의 trajectory 끝점을 k-means로 묶어 얻습니다 | Mode 6개에 서로 다른 의도를 줍니다(예: "멀리 직진", "좌회전", "정지") |
| I^s | Scene-level anchor. 같은 끝점을 장면 좌표계로 회전, 이동한 것입니다. I^s = R_i · I^a + T_i | 그 의도가 공유 격자의 어디에 놓이는지 알려 줍니다 |
| x̂_0 | Agent의 현재 위치 | Query를 이 agent에 맞춥니다 |
| x̂_T^(l−1) | 이전 layer가 예측한 goal point | Layer를 지날수록 정확해지는 움직이는 anchor입니다 |

Scene-level anchor를 숫자로 보겠습니다(이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다). 어떤 agent가 장면 좌표계의 (10, 5)에 있고 +y 방향을 봅니다. 즉 90° 회전한 상태입니다. Agent-level anchor 하나가 "20 m 직진", 즉 자기 좌표계에서 (20, 0)이라고 합시다. 90° 회전하면 (0, 20)이 되고 위치를 더하면 (10, 25)가 됩니다. 같은 자리에서 +x 방향을 보는 agent라면 같은 anchor가 (30, 5)에 놓입니다. 이 정보가 없으면 network가 스스로 알아내야 합니다.

**출력.** 마지막 layer에서 MLP가 mode마다 Gaussian mixture를 출력합니다. Waypoint 하나에 숫자 5개가 나오고 그중 앞의 두 개(x, y)가 trajectory입니다. Mode마다 점수도 하나씩 나옵니다. Network는 step별 속도를 예측하고 이를 시간 방향으로 누적해 trajectory를 얻는데, 이렇게 하면 trajectory가 매끄러워집니다. Waypoint는 agent의 현재 위치를 기준으로 한 offset입니다.

**학습 정답의 non-linear optimization (Eq. 4, 5).** 일반적인 예측 benchmark는 모델에 각 agent의 정확한 현재 box를 줍니다. 여기서는 예측이 **검출된** 위치와 heading에서 출발하고, 이 값에는 오차가 조금 있습니다. 틀린 출발점에서 실제 미래 waypoint를 그대로 맞히게 하면, 곡률과 가속도가 비현실적으로 꺾인 trajectory를 배우게 됩니다. 그래서 학습할 때만 정답을 매끄럽게 다듬은 것으로 바꿉니다.

```
x̃* = argmin_x  c(x, x̃)
c(x, x̃) = λ_xy · ‖x − x̃‖₂ + λ_goal · ‖x_T − x̃_T‖₂ + Σ_φ φ(x)
```

x̃는 label로 주어진 미래 trajectory이고 x는 검출된 pose에서 출발하는 후보입니다. 첫째 항은 x가 전 구간에서 label 가까이 있게 하고, 둘째 항은 끝점이 label의 끝점 가까이 있게 합니다. 마지막 합은 운동학적 비용 다섯 가지입니다. Jerk, 곡률, 곡률 변화율, 가속도, 횡가속도입니다. 말로 풀면 "detector가 차를 놓은 자리에서 출발하면서도 차가 실제로 간 곳에 도착하는, 가장 주행하기 쉬운 trajectory를 찾으라"는 뜻입니다. λ_xy와 λ_goal의 값은 논문에 나와 있지 않습니다.

그림으로 떠올려 보면 이렇습니다(이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다). Detector가 차를 실제 위치보다 0.5 m 왼쪽에 놓았다고 합시다. 원래 label을 그대로 쓰면 첫 0.5 s 안에 옆으로 0.5 m를 뛰라고 요구하게 됩니다. 다듬은 정답은 처음 몇 step에 걸쳐 실제 경로로 천천히 합류합니다.

**여기서의 ego query.** Ego-vehicle query도 같은 layer를 지납니다. 논문은 그 출력이 사실상 "대략적인 planning 추정"이라고 말합니다. Ablation에서는 ego query가 있을 때 다른 agent의 예측도 좋아집니다.

### 5단계: OccFormer, 격자 위의 agent

**입력**은 B와, 2단계와 4단계에서 나온 agent별 feature입니다. **출력**은 T_o = 5개 시점(현재와 미래 4 step, 2 Hz로 2 s) 각각에 대한 agent별 occupancy map Ô_A^t이고 크기는 N_a × 200 × 200입니다.

이전의 occupancy 예측 모델은 BEV feature 전체를 recurrent network에 넣어 미래로 전개한 뒤, 사람이 설계한 clustering으로 "점유된" 칸을 agent별로 나눠야 했습니다. OccFormer는 시점마다 agent 정보를 격자에 넣어 주고, agent별 occupancy는 행렬곱 한 번으로 읽어 냅니다.

![Figure 6. OccFormer block 하나(점선 상자, 시점마다 한 번씩 반복). 왼쪽: track query Q_A, agent 위치 P_A, motion query Q_X를 시점별 MLP에 넣어 agent feature를 만듭니다. 상자 안: 장면 feature를 줄이고, self-attention을 하고, mask를 씌운 채 agent에 cross-attention을 한 뒤, 다시 키워 입력에 더합니다. 아래: decoder와 행렬곱(⊗)으로 agent별 occupancy Ô_A를 얻습니다. (논문 그림)](fig9.jpg)

Figure 6을 왼쪽 가장자리부터 따라가 봅시다.

**Agent feature (Eq. 6).**

```
G^t = MLP_t( [Q_A, P_A, Q_X] )      t = 1 … T_o
```

대괄호는 이어 붙이기입니다. Q_A는 track query(그 agent가 누구인가), P_A는 현재 위치, Q_X는 MotionFormer의 motion query를 mode 6개에 대해 max-pool한 것(어디로 가려 하는가)입니다. MLP_t는 시점마다 다른 MLP입니다. 그래서 같은 agent라도 "지금"과 "2 s 뒤"의 feature가 다릅니다.

**장면 feature.** B를 1/4 해상도로 줄인 것이 첫 block의 입력 F⁰입니다. Block 안에서는 attention 비용을 감당하기 위해 다시 1/8(25 × 25칸, 격자 token 625개)로 줄입니다.

**Pixel–agent interaction (Eq. 7).**

```
D_ds^t = MHCA( MHSA(F_ds^t), G^t, attn_mask = O_m^t )
```

격자 token은 먼저 다른 token과 self-attention을 해서 멀리 떨어진 칸 사이의 관계를 잡고, 그다음 agent feature에 cross-attention을 합니다. Mask O_m^t는 각 칸이 시점 t에 자신을 차지한 agent만 보게 제한합니다. 이 mask 자체가 대략적인 occupancy 예측입니다. "Mask feature" M^t = MLP(G^t)를 줄인 장면 feature와 곱해서 만듭니다. 결과 D_ds^t는 다시 키워서 block 입력에 더하고, 이렇게 얻은 F^t가 다음 block으로 갑니다.

Mask는 왜 필요할까요? Mask가 없으면 모든 칸이 모든 agent를 볼 수 있고, 40 m 떨어진 agent도 예외가 아닙니다. Ablation에 따르면 이렇게 제한 없이 attention을 하면 attention을 아예 쓰지 않을 때보다 조금 나쁩니다. Mask를 씌워야 interaction이 효과를 냅니다.

**Agent별 occupancy (Eq. 8).**

```
Ô_A^t = U^t · F_dec^t
```

F_dec^t는 convolutional decoder로 장면 feature를 200 × 200 원래 해상도로 되돌린 것입니다(칸마다 256채널). U^t = MLP(M^t)는 agent마다 하나씩 있는 256차원 "occupancy feature"입니다. 이 곱은 모든 agent와 모든 칸 사이의 내적이므로, 결과는 agent마다 200 × 200 map 하나씩입니다.

2차원 feature로 예를 들어 보겠습니다(이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다). 어떤 칸의 feature가 (1, 0)입니다. Agent 1의 occupancy feature는 (4, 0), agent 2는 (−3, 1)입니다. 내적은 4와 −3입니다. Agent 1의 점수는 높고 agent 2의 점수는 낮으므로 이 칸은 agent 1에 배정됩니다. Agent의 ID가 feature 자체에 담겨 있어서 clustering이 필요 없습니다.

Planning과 평가에는 agent별 map을 칸마다 argmax로 합친 장면 단위 map Ô^t를 씁니다.

**필요한 이유.** Trajectory는 sparse하고 검출된 agent에만 붙어 있습니다. 격자는 dense하고 "이 칸이 비어 있는가?"에 바로 답할 수 있습니다. 논문은 두 표현이 서로 보완한다고 주장합니다. Motion 예측은 긴 horizon과 agent ID를 주고, occupancy는 충돌 검사에 바로 쓸 수 있는 map을 줍니다. Dense 예측은 비용이 커서 horizon이 2 s이고, motion 예측은 6 s입니다. (크기에 관해 덧붙이면, 논문의 기호 정리 표에는 F^t가 200 × 200으로 적혀 있지만 본문과 Figure 6은 1/4 해상도라고 설명합니다.)

### 6단계: Planner

**입력**은 ego query, 주행 명령, B, 그리고 추론 시점에는 예측된 occupancy Ô입니다. **출력**은 앞으로 3 s 동안의 waypoint T_p = 6개입니다.

HD map도 경로도 없으므로 어디로 갈지는 planner에 알려 주어야 합니다. 그래서 좌회전, 우회전, 직진 가운데 하나를 명령으로 받습니다. 명령마다 학습된 embedding이 있습니다.

![Figure 7. 아래에서 위로 읽는 planner 구조. Tracking 모듈과 motion 모듈에서 나온 ego query를 명령("turn left")의 embedding과 합칩니다. 그 결과가 BEV feature B에 attention을 하고, MLP가 plan τ̂를 출력합니다. 맨 위의 collision optimizer는 예측된 occupancy Ô(빨간 칸)를 이용해 최종 plan τ*를 만듭니다. (논문 그림)](fig4.jpg)

Figure 7을 아래에서부터 따라갑니다.

1. TrackFormer에서 나온 ego query, MotionFormer에서 나온 ego query(아직 mode별로 하나씩 있습니다), 명령 embedding을 MLP layer에 넣고 mode 차원으로 max-pool합니다. 그 결과가 **plan query** 하나입니다.
2. Plan query는 transformer decoder layer 3개를 거치며 B에 cross-attention을 합니다. 가공되지 않은 장면 정보가 plan으로 바로 들어오는 통로입니다.
3. MLP가 plan τ̂, 즉 (x, y) waypoint 6개를 회귀합니다.

![Figure 8. 같은 교차로의 연속한 두 프레임에서 본 명령의 효과. 왼쪽: "KEEP FORWARD"이고 plan(빨간 ego 차량에서 뻗은 노란 선)이 직진합니다. 오른쪽: "TURN LEFT"이고 plan이 왼쪽으로 휩니다. 밝은 점은 BEV 격자에 대한 planner의 attention입니다. 좌회전 명령에서는 교차로의 왼쪽 갈래와 그쪽 agent들이 밝아집니다. (논문 그림)](fig10.jpg)

Figure 8은 명령이 실제로 plan의 방향을 바꾸고, planner의 attention이 목표 차선을 따라간다는 것을 보여 줍니다.

**Planning loss (Eq. 15, 16), 학습할 때만.**

```
L_col(τ̂, δ) = Σ_{i,t} IoU( box(τ̂_t, w + δ, l + δ),  b_{i,t} )
L_plan = λ_imi · ‖τ̂ − τ̃‖₂ + λ_col · Σ_{(ω,δ)} ω · L_col(τ̂, δ)
```

τ̃는 사람 운전자의 trajectory입니다. box(τ̂_t, w + δ, l + δ)는 계획된 waypoint t에 놓은 ego box이고, 폭 w와 길이 l을 δ만큼 키운 것입니다. b_{i,t}는 step t에서 agent i의 box입니다. IoU는 두 box가 겹치는 정도입니다. 설정값은 λ_imi = 1, λ_col = 2.5이고, (ω, δ) 쌍은 (1.0, 0.0), (0.4, 0.5), (0.1, 1.0) 세 가지입니다.

말로 풀면, 사람을 모방하되 다른 agent와 겹치면 벌점을 받습니다. 겹침은 세 번 검사합니다. 실제 ego 크기로는 가중치 1.0, 0.5 m 키운 box로는 0.4, 1.0 m 키운 box로는 0.1을 줍니다. 그래서 다른 차를 스치듯 지나가는 plan도 벌점을 조금 받습니다.

두 줄짜리 예시입니다(이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다). 어떤 plan이 주차된 차 가까이를 지나가고, 세 가지 box 크기에서 겹침이 0, 0.05, 0.12라고 합시다. Loss의 충돌 부분은 2.5 × (1.0 × 0 + 0.4 × 0.05 + 0.1 × 0.12) = 0.08입니다. 차를 들이받는 plan은 겹침이 0.2, 0.3, 0.4라면 2.5 × (0.2 + 0.12 + 0.04) = 0.9를 받습니다.

**Collision optimizer (Eq. 9–11), 추론할 때만.** Network가 τ̂를 낸 뒤 Newton's method로 다음 값이 최소가 되는 trajectory τ*를 찾습니다.

```
f(τ) = λ_coord · ‖τ − τ̂‖₂ + λ_obs · Σ_t D(τ_t, Ô^t)
D(τ_t, Ô^t) = Σ_{(x,y) ∈ S}  1/(σ√(2π)) · exp( −‖τ_t − (x,y)‖² / (2σ²) )
```

Ô^t는 step t의 이진 occupancy map입니다. S는 waypoint τ_t에서 거리 d 안에 있는 점유된 칸의 집합입니다. 설정값은 d = 5, σ = 1.0, λ_coord = 1.0, λ_obs = 5.0입니다.

말로 풀면 이렇습니다. Network가 낸 plan에서 멀어지지 않되, waypoint 근처의 점유된 칸마다 종 모양(Gaussian)의 벌점이 더해집니다. 벌점은 waypoint가 그 칸 위에 있을 때 가장 크고 멀어질수록 줄어듭니다.

얼마나 빨리 줄어들까요? σ = 1이고 거리의 단위를 m로 보면(논문은 d와 σ의 단위를 밝히지 않았고, 이것은 우리의 가정입니다) 점유된 칸 하나의 비용 λ_obs × D는 0.5 m에서 1.76, 1.5 m에서 0.65, 2.5 m에서 0.09이고 3.5 m를 넘으면 거의 0입니다. 아래 "예시로 따라가기"에서 이 값으로 전체 trade-off를 계산해 봅니다.

**마지막 단계가 있는 이유.** Network의 plan은 주로 모방하도록 학습됩니다. Optimizer는 occupancy 예측을 명시적으로 쓰는 고전적인 안전망입니다. 충돌률을 가장 많이 낮추는 단일 요소이기도 합니다(ablation 참고).

### 학습 방법

두 단계로 나누어 학습합니다. 저자들은 한꺼번에 학습하는 것보다 이 방식이 더 안정적이었다고 합니다.

| | Stage 1 | Stage 2 |
|---|---|---|
| 학습 대상 | Tracking과 mapping | 다섯 모듈 전체, end-to-end |
| Loss | L_track + L_map | L_track + L_map + L_motion + L_occ + L_plan |
| Epoch | 6 | 20 (ablation 모델은 8) |
| 고정 | Image backbone | Image backbone과 BEV encoder |

Stage 1은 사전 학습된 BEVFormer 가중치(image backbone, FPN, BEV encoder, detection decoder)에서 출발합니다. Backbone을 고정하고 stage 2에서 BEV encoder까지 고정하는 이유는 메모리를 아끼기 위해서입니다.

각 loss 항 안의 가중치는 다음과 같습니다.

| Loss | 구성 |
|---|---|
| L_track | 2 × focal (class) + 0.25 × L1 (box) |
| L_map | 2 × focal + 0.25 × L1 + 2 × GIoU + 2 × Dice |
| L_motion | 0.5 × mode classification + 0.5 × Gaussian mixture의 negative log-likelihood |
| L_occ | 5 × binary cross-entropy + 1 × Dice. Attention mask에도 같은 loss를 겁니다 |
| L_plan | 1 × imitation + 2.5 × collision (위 설명) |

그 밖의 설정은 다음과 같습니다. 학습 clip 하나는 5 프레임(ablation은 3)이고 batch size는 1입니다. Learning rate는 2 × 10⁻⁴이고 backbone에는 0.1을 곱합니다. Optimizer는 weight decay 0.01의 AdamW이고, NVIDIA A100 GPU 16대를 썼습니다.

**Shared matching.** TrackFormer에서 정한 query와 label agent의 짝을 motion loss와 occupancy loss에서도 그대로 씁니다. 한 agent가 과거 track부터 미래 예측까지 같은 label을 유지합니다.

## 예시로 따라가기

**1부. 한 프레임이 network를 지나는 과정.** 크기는 논문의 설정값이고, 장면은 논문의 Figure 3입니다.

![Figure 3. nuScenes의 한 프레임에 대한 모든 출력. 왼쪽: 카메라 6대의 영상에 추적 중인 box, 예측 trajectory, plan(CAM_FRONT의 주황색 선)을 그렸습니다. 오른쪽: 같은 장면을 위에서 본 모습이고, 지도(연두색), agent별 예측(색이 있는 선), 예측된 occupancy(빨강, 라벨 참고), 명령 "KEEP FORWARD"가 보입니다. Ego 차량은 앞의 검은 차에 양보합니다. (논문 그림)](fig3.jpg)

| 단계 | 이 시점에 만들어진 것 |
|---|---|
| 입력 | 카메라 영상 6장과 명령 "keep forward" |
| BEV encoder | 200 × 200 × 256 격자. 앞의 검은 차는 아직 물체가 아니라 수십 칸에 걸친 feature 덩어리일 뿐입니다. |
| TrackFormer | 추적 중인 agent(색이 있는 box)마다 256차원 query 하나씩, 그리고 ego query. 이전 프레임부터 추적한 agent는 query가 유지되므로 색도 그대로입니다. |
| MapFormer | Map query 300개, 그리고 연두색으로 그려진 차선과 주행 가능 영역의 mask |
| MotionFormer | Agent마다 12 step(6 s)짜리 미래 후보 6개와 점수. 위에서 본 그림에는 상위 3개, 카메라 영상에는 상위 1개만 그려져 있습니다. |
| OccFormer | Occupancy 격자 5장(현재부터 2 s까지). Agent별로 차지할 칸이 표시됩니다. |
| Planner | 3 s 동안의 waypoint 6개. 이 장면에서 ego 차량은 검은 차에 양보합니다. |
| Collision optimizer | Waypoint 6개를 occupancy 격자와 대조하고, 점유된 칸에 가까우면 조금 옮깁니다 |

Figure 3에서 CAM_FRONT의 검은 차를 본 다음 위에서 본 그림에서 같은 차를 찾아보세요. Box, 예측 선, 빨간 occupancy 칸이 모두 같은 agent를 세 가지 형태로 나타냅니다.

**2부. Collision optimizer가 하는 일.** 논문의 가중치(λ_coord = 1, λ_obs = 5, σ = 1)로 계산한 장난감 장면입니다. 장면과 단순화는 논문이 아니라 우리가 정한 것입니다. Waypoint는 하나이고, 점유된 칸 네 개가 waypoint에서 거의 같은 거리에 있으며, 거리 단위는 m입니다. Network가 낸 waypoint는 그 칸들에서 0.5 m 떨어져 있습니다.

| 후보 | τ̂에서 벗어난 비용 | 장애물 벌점 | 합계 |
|---|---|---|---|
| τ̂를 그대로 둠(칸에서 0.5 m) | 0 | 4 × 1.76 = 7.04 | 7.04 |
| 1 m 옮김(1.5 m) | 1.0 | 4 × 0.65 = 2.59 | 3.59 |
| 2 m 옮김(2.5 m) | 2.0 | 4 × 0.09 = 0.35 | **2.35** |
| 3 m 옮김(3.5 m) | 3.0 | 0.02 | 3.02 |

2 m 옮긴 후보가 선택됩니다. 벌점이 사라질 만큼만 움직이고 그 이상은 움직이지 않습니다. 실제 ablation에서도 같은 trade-off가 나타납니다. Optimizer를 켜면 1 s 시점의 L2 오차는 오히려 **나빠집니다**(0.44 → 0.54 m). Plan이 사람이 간 경로에서 멀어지기 때문입니다. 반면 1 s 시점의 충돌률은 0.30%에서 0.13%로 내려갑니다.

**3부. 실제 사례: tracker가 차 두 대를 놓쳤을 때.** 논문이 query 설계의 근거로 직접 제시한 장면입니다.

![Figure 12. 연속한 두 프레임(위쪽 줄, 아래쪽 줄). 열은 왼쪽부터 카메라 영상, 위에서 본 출력, BEV 격자에 대한 planner의 attention(밝을수록 attention이 높음)입니다. 빨간 원: 교차로로 빠르게 다가오는 차이고, tracker가 첫 프레임에서는 놓쳤다가 둘째 프레임에서 찾았습니다. 파란 원: 멈춰 있는 차이고 두 프레임 모두 놓쳤습니다. 오른쪽 attention 지도에서는 두 위치가 모두 밝습니다. (논문 그림)](fig5.jpg)

| 프레임 | Tracker | Planner의 attention |
|---|---|---|
| 1 | 빠르게 오는 차(빨강)와 기다리는 차(파랑)를 모두 놓칩니다 | 두 위치 모두 밝습니다 |
| 2 | 빠르게 오는 차는 찾았지만 기다리는 차는 여전히 놓칩니다 | 두 위치 모두 밝습니다 |

Box 기반 스택이었다면 프레임 1에서 planner는 두 차 가운데 어느 쪽도 알 수 없었을 것입니다. 여기서는 plan query가 BEV feature를 직접 읽으므로(6단계의 2번), agent query가 만들어지지 않았더라도 그 근거가 planner에 전달됩니다. 다만 이 장면은 저자들이 고른 사례 하나이고, "attention이 높다"가 곧 "plan이 안전하다"는 뜻은 아닙니다.

## 결과

모든 수치는 nuScenes validation set에서 모든 과제를 수행하는 network 하나로 측정했습니다. Planning은 ST-P3와 같은 지표로 open-loop 평가를 합니다. 지표는 1, 2, 3 s 시점에서 사람이 간 trajectory와의 L2 거리, 그리고 기록된 agent와의 충돌률입니다.

**Planning: L2 오차 (논문 Table 7)**

| 방법 | L2, m (1 s / 2 s / 3 s) | 평균 |
|---|---|---|
| NMP (LiDAR) | – / – / 2.31 | – |
| SA-NMP (LiDAR) | – / – / 2.05 | – |
| FF (LiDAR) | 0.55 / 1.20 / 2.54 | 1.43 |
| EO (LiDAR) | 0.67 / 1.36 / 2.78 | 1.60 |
| ST-P3 (카메라) | 1.33 / 2.11 / 2.90 | 2.11 |
| **UniAD** (카메라) | **0.48 / 0.96 / 1.65** | **1.03** |

**Planning: 충돌률 (Table 7)**

| 방법 | 충돌률 % (1 s / 2 s / 3 s) | 평균 |
|---|---|---|
| NMP (LiDAR) | – / – / 1.92 | – |
| SA-NMP (LiDAR) | – / – / 1.59 | – |
| FF (LiDAR) | 0.06 / 0.17 / 1.07 | 0.43 |
| EO (LiDAR) | 0.04 / 0.09 / 0.88 | 0.33 |
| ST-P3 (카메라) | 0.23 / 0.62 / 1.27 | 0.71 |
| **UniAD** (카메라) | 0.05 / 0.17 / **0.71** | **0.31** |

**Plan에 어떤 모듈이 중요한가 (Table 2, ablation 모델은 8 epoch 학습)**

| Network에 포함된 모듈 | 평균 L2 (m) | 평균 충돌률 % |
|---|---|---|
| Planner만 (설계 c.1) | 1.131 | 0.773 |
| Track + map + motion + planner | 1.014 | 0.717 |
| 다섯 과제 모두 (UniAD) | 1.004 | 0.430 |
| 다섯 과제를 별도 head로 (단순 multi-task) | 1.154 | 0.941 |

**앞단 모듈이 뒷단 모듈을 돕는가 (Table 2)**

| Network | minADE (m) | minFDE (m) | Miss rate |
|---|---|---|---|
| Motion만 | 0.815 | 1.224 | 0.182 |
| Track + motion | 0.751 | 1.109 | 0.162 |
| Track + map + motion | 0.736 | 1.066 | 0.158 |
| Track + map + motion + occupancy | 0.710 | 1.005 | 0.146 |

| Network | IoU near / far (%) | VPQ near / far (%) |
|---|---|---|
| Occupancy만 | 60.5 / 37.0 | 52.4 / 29.8 |
| Track + occupancy | 62.1 / 38.4 | 52.2 / 32.1 |
| Track + map + motion + occupancy | 62.3 / 39.4 | 53.1 / 32.2 |

**Planner ablation (Table 10): 요소를 하나씩 추가**

| Planner 구성 | L2, m (1 s / 2 s / 3 s) | 충돌률 % (1 s / 2 s / 3 s) |
|---|---|---|
| 세 요소 모두 없음 | 0.44 / 0.99 / 1.71 | 0.56 / 0.88 / 1.64 |
| + BEV에 attention | 0.44 / 1.04 / 1.81 | 0.35 / 0.71 / 1.58 |
| + collision loss | 0.44 / 1.02 / 1.76 | 0.30 / 0.51 / 1.39 |
| + occupancy optimizer | 0.54 / 1.09 / 1.81 | 0.13 / 0.42 / 1.05 |

**MotionFormer ablation (Table 8): 요소를 하나씩 추가**

| 구성 | minADE (m) | minFDE (m) | Miss rate |
|---|---|---|---|
| 기본 | 0.844 | 1.336 | 0.177 |
| + 회전한 scene-level anchor | 0.768 | 1.159 | 0.164 |
| + agent–goal interaction | 0.755 | 1.130 | 0.168 |
| + ego query | 0.747 | 1.096 | 0.156 |
| + non-linear optimization | 0.710 | 1.004 | 0.146 |

**OccFormer ablation (Table 9)**

| 구성 | IoU near / far (%) | VPQ near / far (%) |
|---|---|---|
| Agent에 attention 없음 | 61.2 / 39.7 | 51.5 / 31.8 |
| + cross-attention, mask 없음 | 61.3 / 39.4 | 51.0 / 31.8 |
| + attention mask | 62.3 / 39.7 | 52.4 / 32.5 |
| + mask feature로 occupancy feature 생성 | 62.6 / 39.5 | 53.2 / 32.8 |

**과제별 전문 모델과의 비교 (Table 3–6)**

| 과제 | UniAD | 비교 대상 |
|---|---|---|
| Tracking, AMOTA ↑ | 0.359 (ID switch 906) | MUTR3D 0.294 (3822), ViP3D 0.217, QD3DT 0.242, Immortal Tracker 0.378 (936) |
| Mapping, 차선 IoU ↑ | 31.3% | BEVFormer 23.9%, LSS 18.3%, VPN 18.0% |
| Mapping, 주행 가능 영역 IoU ↑ | 69.1% | BEVFormer 77.5%, VPN 76.0%, LSS 73.9% |
| Mapping, 구분선 / 횡단보도 IoU ↑ | 25.7% / 13.8% | BEVerse 30.6% / 17.2% |
| Motion, minADE ↓ | 0.71 m | PnPNet 1.15, ViP3D 2.05, 등속 가정 2.13 |
| Motion, minFDE ↓ | 1.02 m | PnPNet 1.95, ViP3D 2.84, 등속 가정 4.01 |
| Occupancy, IoU near / far ↑ | 63.4 / 40.2 | FIERY 59.4 / 36.7, BEVerse 61.4 / 40.9 |
| Occupancy, VPQ near / far ↑ | 54.7 / 33.5 | FIERY 50.2 / 29.9, BEVerse 54.3 / 36.1 |

**크기와 속도 (Table 12, 13, NVIDIA A100 한 대)**

| 모델 | Parameter | FLOPs | FPS |
|---|---|---|---|
| Detection만 (BEVFormer와 거의 같음) | 65.9 M | 1324 G | 4.2 |
| + tracking | 68.2 M | 1326 G | 2.7 |
| + mapping | 95.8 M | 1520 G | 2.2 |
| + motion | 108.6 M | 1535 G | 2.1 |
| + occupancy | 122.5 M | 1701 G | 2.0 |
| + planning (UniAD 전체) | 125.0 M | 1709 G | 1.8 |

| Backbone | Tracking AMOTA | minADE (m) | 평균 L2 (m) / 충돌률 % |
|---|---|---|---|
| UniAD-S, ResNet-50 | 0.241 | 0.788 | 1.04 / 0.32 |
| UniAD-B, ResNet-101 (기본 모델) | 0.359 | 0.708 | 1.03 / 0.31 |
| UniAD-L, VoVNet-99 | 0.409 | 0.723 | 1.03 / 0.29 |

이 수치는 다음과 같이 읽으면 됩니다.

- **대표 결과.** ST-P3와 비교하면 평균 L2가 51.2%, 평균 충돌률이 56.3% 낮습니다. LiDAR 기반 planner와 비교해도 두 평균이 모두 더 낮습니다. 다만 표 caption은 "모든 시점에서" 충돌률이 가장 낮다고 쓰는데 사실과 다릅니다. 1 s(0.04 대 0.05)와 2 s(0.09 대 0.17)에서는 EO가 더 낮습니다.
- **충돌을 줄이는 것은 occupancy입니다.** Planner만 있는 모델에 tracking, mapping, motion을 더하면 L2는 1.13 m에서 1.01 m로 줄지만 충돌률은 거의 그대로입니다(0.77% → 0.72%). Occupancy를 더해야 0.43%로 내려갑니다.
- **Head가 있느냐보다 어떻게 연결하느냐가 중요합니다.** 단순 multi-task 모델은 같은 다섯 과제를 수행하는데도 두 지표 모두 planner만 있는 모델보다 **나쁩니다**.
- **인식이 예측을 돕습니다.** Tracking과 mapping을 함께 넣으면 motion forecasting의 minADE가 9.7%(0.815 → 0.736 m), minFDE가 12.9% 낮아집니다. 여기에 occupancy를 더하면 예측이 한 번 더 좋아지고(0.710 m), occupancy도 agent 모듈이 있을 때 좋아집니다(far IoU 37.0 → 39.4).
- **L2와 안전은 서로 다른 방향으로 움직입니다.** Planner ablation에서 3 s 충돌률은 1.64%에서 1.05%까지 단계마다 내려가는데, 3 s L2는 오히려 높아집니다(1.71 → 1.81 m). 더 안전한 plan이 모방 거리로는 "더 나쁘게" 보일 수 있다는 뜻입니다. 가까운 시점의 충돌을 한 번에 가장 많이 줄이는 요소는 occupancy optimizer입니다(1 s에서 0.30% → 0.13%).
- **MotionFormer 안에서는** 회전한 scene-level anchor의 효과가 가장 크고 non-linear optimization이 그다음입니다(minADE 0.747 → 0.710, 본문이 말하는 −5.0%). 어긋나는 부분이 하나 있습니다. 본문은 scene-level anchor의 효과를 minADE −15.8%, minFDE −11.2%라고 쓰지만, 표의 행을 그대로 계산하면 −9.0%(0.844 → 0.768)와 −13.2%(1.336 → 1.159)입니다. −15.8%는 네 요소를 모두 더했을 때의 전체 개선폭에 가깝습니다.
- **OccFormer 안에서는** mask 없는 attention이 아무 효과가 없습니다(near IoU 61.2 → 61.3, VPQ는 오히려 하락). Mask를 넣으면 near IoU가 1.0, near VPQ가 1.4 오릅니다. 개선은 planning에 중요한 near 범위에서 나타나고, far 범위의 수치는 거의 변하지 않습니다.
- **다른 과제의 성능은 좋지만 최고는 아닙니다.** Tracking과 예측에서는 이전의 카메라 기반 end-to-end 방법을 분명히 앞섭니다. 하지만 tracking-by-detection baseline(Immortal Tracker, 0.378)이 더 높고, 주행 가능 영역 IoU는 BEVFormer보다 8.4%p 낮으며, 구분선, 횡단보도, far 범위 occupancy에서는 BEVerse가 앞섭니다. 저자들은 이 모델의 목적이 인식 점수를 높이는 데 있지 않고 planning을 돕는 데 있다고 답합니다.
- **Backbone을 키우면 인식은 좋아지지만 planning은 거의 그대로입니다.** ResNet-50에서 VoVNet-99로 바꾸면 tracking AMOTA는 0.241에서 0.409로 오르는데, 평균 L2는 1.04 → 1.03 m에 머물고 충돌률은 0.32%에서 0.29%로 조금 움직입니다. 우리의 해석으로는 open-loop planning 지표가 인식 품질에 그리 민감하지 않다는 뜻이고, 이 benchmark에 대한 이후의 비판과도 맞아떨어집니다.
- **비용.** 전체 모델의 parameter는 detector만 있을 때의 약 두 배이고 1.8 FPS로 동작합니다. 연산량의 대부분은 과제 모듈이 아니라 image encoder와 BEV encoder에서 나옵니다.
- **표가 셋이고 숫자도 세 벌입니다.** 전체 모델의 점수가 Table 2에서는 1.004 m / 0.430%, Table 7에서는 1.03 m / 0.31%이고, Table 10 마지막 행을 평균하면 약 1.15 m / 0.53%입니다(우리가 계산한 값). 부록에 따르면 ablation 모델은 20 epoch이 아니라 8 epoch만, 더 짧은 clip으로 학습했습니다. Table 2와 Table 10이 왜 다른지는 설명이 없습니다. 행끼리의 비교는 같은 표 안에서만 하는 것이 안전합니다.
- **어긋나는 부분이 하나 더 있습니다.** Occupancy의 "far" 범위가 Table 6의 caption에는 50 × 50 m로, 부록의 지표 설명에는 100 × 100 m로 적혀 있습니다. "Near"는 양쪽 모두 30 × 30 m입니다.

## 한계

- **Open-loop 평가뿐입니다.** 모델은 한 번도 실제로 운전하지 않습니다. 사람 주행 기록과의 L2는 기록을 그대로 따라 할수록 좋아지는 지표이고, 충돌 검사에 쓰는 agent는 ego에 반응하지 못합니다. 이 논문 이후의 연구는 nuScenes에서 ego 차량의 속도와 과거 이력에 주로 의존하는 모델도 비슷한 open-loop 점수를 얻는다고 지적했습니다. 이 목록에 있는 PDM 논문도 nuPlan에서 비슷한 지적을 합니다. Open-loop 순위와 closed-loop 순위가 서로 어긋날 수 있다는 것입니다.
- **무겁습니다.** Parameter가 125.0 M개이고 NVIDIA A100에서 1.8 FPS로 동작하며, 학습에는 A100 16대를 썼습니다. 저자들도 경량 배포를 향후 과제로 꼽습니다.
- **안전 장치가 network 뒤에 따로 붙어 있습니다.** 충돌을 가장 많이 줄이는 단계는 예측된 occupancy를 이용하는 추론 시점의 optimizer입니다. Occupancy가 틀리면 보정도 틀리고, 충돌이 없다는 보장은 없습니다. 벌점은 τ̂ 근처에 머무는 비용과 맞바꿀 수 있는 soft cost입니다.
- **Planning loss가 센서 encoder까지는 닿지 않습니다.** Stage 2에서 image backbone과 BEV encoder는 고정됩니다. 여기서 "end-to-end"는 고정된 BEV feature 위에서 과제 모듈 다섯 개를 함께 학습한다는 뜻입니다.
- **Horizon이 짧고 명령이 단순합니다.** Plan은 3 s 길이이고 명령은 세 가지뿐입니다. 경로, 목표 pose, 후진 기어는 다루지 않습니다.
- **Label이 많이 필요합니다.** 모든 모듈을 지도학습하므로 프레임마다 box, track ID, 지도 label, 미래 trajectory가 있어야 합니다.
- **논문에 없는 hyperparameter가 있습니다.** Trajectory를 다듬는 optimizer의 가중치(λ_xy, λ_goal, 운동학적 비용 다섯 가지)와 collision optimizer의 거리 기준 d의 단위가 논문에 나와 있지 않습니다. 코드가 공개되어 있으므로 거기서 확인할 수 있습니다.
- **저자들이 보여 준 실패 사례.** 대형 트레일러가 도로를 막은 장면에서는 tracker가 트레일러의 크기와 주변 차량의 heading을 틀립니다. 어둡고 좁은 길에서는 planner가 마주 오는 차를 지나치게 경계합니다.

![Figure 14. 야간의 실패 사례. 왼쪽: 카메라 영상이고, plan이 주황색 점으로 그려져 있으며 전조등을 켠 차가 마주 옵니다. 가운데: 위에서 본 모습이고 ego의 plan(주황)과 마주 오는 차의 예측(파랑에서 초록)이 보입니다. 오른쪽: planner의 attention. 논문은 이 장면에서 planner가 "지나치게 조심스럽다"고 평가하고, collision loss의 가중치를 줄이는 방법을 제안합니다. (논문 그림)](fig6.jpg)

## 궁금할 만한 질문

**Q. 모듈끼리 query를 주고받는다면 box, 지도, trajectory는 출력하지 않나요?**
출력합니다. 모듈마다 decoding head와 지도학습 loss가 따로 있어서 box, track ID, 차선 mask, 예측 trajectory, occupancy 격자가 모두 나오고 Figure 3처럼 확인할 수 있습니다. 다만 다음 모듈이 받아 쓰는 것은 이 출력이 아닙니다. 다음 모듈은 box를 decoding하기 전의 feature 벡터를 읽습니다.

**Q. 중간 과제를 빼고 센서 → trajectory를 바로 학습하면 안 되나요?**
그것이 설계 (c.1)이고 논문이 직접 시험했습니다. Planner만 있는 모델은 1.131 m, 충돌률 0.773%이고 전체 모델은 1.004 m, 0.430%입니다. 논문은 이 설계에 해석 가능성도, 안전을 확보할 수단도 없다는 점도 지적합니다. 한 가지 눈여겨볼 점은 충돌률 개선이 거의 전부 occupancy를 추가한 데서 나온다는 것입니다. Occupancy는 바로 추론 시점의 optimizer가 필요로 하는 출력입니다.

**Q. Motion forecasting과 occupancy prediction은 왜 둘 다 필요한가요? 같은 일처럼 들립니다.**
미래를 두 가지 형태로 표현합니다. Motion 예측은 sparse하고 agent별이며 horizon이 길고(6 s) multimodal이지만, 검출된 agent에 대해서만 존재합니다. Occupancy는 dense하고 horizon이 짧으며(2 s) 충돌 검사에 바로 쓸 수 있지만, 그것만으로는 누가 누구인지 알 수 없습니다. Ablation에서 두 과제는 서로가 있을 때 각각 좋아지고, plan은 둘 다 있을 때 가장 좋습니다.

**Q. 낮은 충돌률은 실제로 어디에서 나오나요?**
세 곳입니다. 가까운 시점에서 효과가 작은 것부터 나열하면, plan query가 BEV feature에 attention을 하는 것, 학습할 때의 collision loss, 추론할 때의 occupancy optimizer입니다(Table 10). 마지막 요소는 학습이 아니라 고전적인 최적화입니다. 충돌은 줄이고 L2는 높입니다.

**Q. L2가 낮으면 운전을 더 잘하는 건가요?**
아닙니다. L2는 plan에 아무도 반응하지 않는 기록 위에서, plan이 사람의 trajectory를 얼마나 가깝게 따라 했는지를 잽니다. 논문의 ablation에서도 더 안전한 planner의 L2가 더 높습니다. Closed-loop 주행은 이 논문에서 전혀 시험하지 않습니다.

**Q. Network 전체가 정말 planning loss로 학습되나요?**
일부만 그렇습니다. Stage 2에서 planning loss는 query를 통해 planner, MotionFormer, TrackFormer, MapFormer에 전달됩니다. 메모리를 아끼려고 고정한 image backbone과 BEV encoder에는 전달되지 않습니다. OccFormer는 planning loss의 gradient를 받지 않고, 추론 시점의 optimizer를 통해서만 plan에 영향을 줍니다(Figure 2의 구조와 planner의 입력을 보고 내린 우리의 해석입니다).

**Q. 직접 돌려 보려면 무엇이 필요한가요?**
코드와 모델이 공개되어 있습니다. 논문대로 학습하려면 label이 모두 갖춰진 nuScenes(box, track ID, 지도)와 A100 GPU 16대가 필요합니다. 기본 모델의 추론은 A100 한 대에서 1.8 FPS입니다. 센서 구성이 다르다면 비슷한 수준으로 label이 붙은 데이터셋이 있어야 하는데, 이것이 실제로 가장 큰 장벽입니다.

## 실전 관점

**주차 스택에서의 위치.** UniAD는 주차 팀이 직접 돌릴 planner가 아닙니다. Planner 앞단의 인터페이스를 어떻게 바라볼지 알려 주는 논문입니다. 전형적인 주차 스택은 설계 (a)에 해당합니다. AVM 기반 SLAM이 pose를 주고, 주차 칸 검출이 목표를 주고, 장애물 지도가 빈 공간을 주면, sampling 기반 주차 planner는 이 세 가지를 정확한 값으로 믿고 사용합니다. UniAD의 planner 구조도 낯설지 않습니다. Network가 trajectory를 제안하고 고전적인 optimizer가 이를 고칩니다. committed trajectory 분포를 학습하는 planner(IROS 2023)처럼 "학습이 제안하고 최적화나 sampling이 결정하는" 역할 분담입니다.

**실제 차에서 문제가 될 부분.**

- **데이터.** 주차장에 대해서는 nuScenes 규모의 label이 없고, 대부분의 팀에는 GPU 16대를 쓸 여력도 없습니다.
- **과제 정의.** 명령 세 가지와 3 s horizon으로는 "15번 칸에 후진 주차"를 표현할 수 없습니다. 주차에는 목표 pose, 기어 변경, cm 단위의 최종 정확도가 필요합니다.
- **센서.** 이 모델은 nuScenes의 주변 카메라와 0.512 m 격자를 씁니다. AVM의 fisheye 영상은 왜곡이 심하고, 이 왜곡이 바로 weighted GICP 기반 AVM SLAM이 다뤄야 하는 오차입니다. 한 칸이 50 cm인 격자는 주차 칸을 다루기에 너무 거칩니다.
- **연산량과 안전.** 데이터센터용 GPU에서 1.8 FPS라면 차량 탑재 컴퓨터의 실시간 조건과는 거리가 멉니다. 예측된 occupancy에 거는 Gaussian 벌점은 "가급적 피하라"는 수준의 유도일 뿐입니다. 좁은 통로에서는 다른 비용과 맞바꿀 수 없는 충돌 검사가 필요합니다.

**일주일 안에 해 볼 실험.** 아무것도 학습하지 않고 기존 인식 모듈을 "planning 중심"으로 점검해 봅니다. 시뮬레이션의 주차 파이프라인에 SLAM에서 생길 법한 pose drift와 주차 칸 검출 노이즈를 여러 수준으로 넣고, 최종 주차 오차와 성공률, planner의 재계획 횟수를 기록합니다. 결과물은 민감도 표이고, UniAD의 Table 2를 고전적인 스택에 옮겨 놓은 것이라고 볼 수 있습니다. 이 표는 planner가 앞단의 어떤 오차에 실제로 영향을 받는지 알려 줍니다.

**논문 아이디어.** "주차를 위한 planning 중심 SLAM"입니다. SLAM back-end의 가중치나 설정을 trajectory 오차만이 아니라 주차 성공에 미치는 영향을 기준으로 정합니다. 통로 방향의 pose 오차보다 주차 칸을 가로지르는 방향의 오차가 훨씬 중요할 수 있습니다. planning과 robust SLAM을 잇는 주제입니다.

**2026년의 독자가 가져갈 것.** 두 가지입니다. 첫째는 기본 구조입니다. 센서 → BEV → agent token과 map token → ego도 agent로 넣은 joint prediction → plan query로 이어지고, 마지막에 고전적인 방법으로 다듬습니다. 이후의 end-to-end 모델은 대부분 이 틀을 유지하면서 부품을 바꿉니다. 둘째는 주의할 점입니다. Open-loop L2가 좋다고 운전을 잘하는 것은 아닙니다. 직접 만든 것을 포함해 학습 기반 planner는 모두 closed-loop에서 시험해야 합니다. 그래야 planner 자신의 오차가 다음 입력을 바꾸는 상황까지 평가할 수 있습니다.

## 용어 정리

- **BEV (bird's-eye-view) feature**: 주변 카메라 영상으로 만든, 위에서 내려다본 feature 벡터 격자.
- **Query**: agent 하나, 지도 요소 하나 또는 ego 차량을 나타내는 학습된 벡터. 모듈을 지날 때마다 attention으로 갱신됩니다.
- **Detection query / track query**: 새 agent를 찾는 query / 이미 찾은 agent의 query를 다음 프레임으로 가져온 것.
- **Anchor**: 학습 데이터를 clustering해서 얻은 전형적인 trajectory 끝점. 예측 mode마다 출발점이 되는 의도를 줍니다.
- **Occupancy prediction**: 앞으로 몇 초 동안 격자의 어느 칸이 점유될지 예측하는 과제.
- **Plan query**: ego query에 주행 명령을 더한 것. Planner가 이것을 waypoint로 변환합니다.
- **Open-loop 평가 / closed-loop 평가**: plan을 기록된 주행과 비교하는 평가 / 모델이 실제로 운전해서 자신의 오차가 이후 입력에 반영되는 평가.
- **minADE / AMOTA**: 예측 k개 가운데 가장 잘 맞은 것의 평균 위치 오차 / multi-object tracking의 정확도를 나타내는 표준 지표.
