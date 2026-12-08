> **TL;DR** G2DP는 diffusion planner에 시간에 따라 변하는 cost map을 더합니다. 별도의 network가 앞으로 3 s 동안 다른 도로 이용자가 어디에 있을지를 occupancy grid 여러 장으로 예측하고, 여기에 경로를 따라 앞으로 나아가는 쪽을 유리하게 만드는 지도를 섞습니다. Denoising 10 step 가운데 마지막 두 step에서 이 비용의 gradient가 trajectory를 점유될 가능성이 높은 셀 밖으로 밀어냅니다. Planner 자체는 다시 학습하지 않습니다. nuPlan Test14-hard의 reactive 점수가 69.22(guidance 없는 Diffusion Planner)에서 77.61로 오르고, 적대적인 장면을 모은 interPlan에서는 충돌 회피 점수가 84.78에서 94.93으로 오릅니다.

| 한눈에 보기 | |
|---|---|
| **과제** | 복잡한 도심 교통에서 자동차의 closed-loop motion planning (경로 계획), nuPlan 시뮬레이터 |
| **입력 → 출력** | 벡터 형태의 장면(주변 차량, 정적 물체, 차선, 경로) + 2 s 분량의 bird's-eye-view raster 기록 → 3 s 길이의 ego trajectory 하나(10 Hz, pose 31개) |
| **핵심 아이디어** | 미래 occupancy grid 30장을 예측해 경로 지도와 섞고, 마지막 두 denoising step에서 diffusion sample을 그 비용의 내리막 방향으로 밉니다 |
| **실험 환경** | nuPlan Val14, Test14-random, Test14-hard(non-reactive와 reactive), zero-shot으로 interPlan(335개 장면)과 DeepScenario(411개 장면) |
| **대표 결과** | 규칙 기반 refinement 없이 Test14-hard reactive 77.61. Flow Planner는 70.42, Diffusion Planner는 69.22 |
| **코드** | 공개: github.com/HangYuu/G2DP |

## 왜 이 논문인가

Diffusion planner는 사람의 주행을 학습한 분포에서 sample을 뽑습니다. "여기서 사람이라면 어떻게 운전할까"는 압니다. 하지만 "이 셀은 2초 뒤에 점유된다"는 모릅니다. 사람의 주행 기록에도 실수가 섞여 있어서, 기록을 충실히 따라 하는 planner는 가끔 아찔한 장면까지 따라 합니다. 그래서 diffusion planner 대부분은 명시적인 장치와 함께 씁니다. 규칙 기반 후처리기를 붙이거나 장애물마다 guidance 항을 두는 식입니다.

G2DP는 세 번째 길을 택하는데, costmap을 만들어 본 사람에게는 익숙한 방식입니다. 예측한 미래를 촘촘한 grid로 만들고, 그 grid를 미분 가능하게 다루고, sample이 생성되는 도중에 grid가 sample을 휘게 합니다. **학습된 prior**와 **명시적인 비용**을 결합하는 깔끔한 사례이고, 논문은 이 결합을 꼼꼼하게 검증합니다. Guidance 종류, 비용 가중치, pooling 규칙, 언제 얼마나 세게 밀지를 각각 ablation으로 확인합니다.

주차 관점에서는 두 가지 이유로 흥미롭습니다. 첫째, committed trajectory 분포를 학습하는 framework(IROS 2023)도 "학습된 분포 + 명시적인 비용"이라는 같은 조합을 쓰지만 역할이 반대여서 비교해 보면 배울 점이 많습니다. 둘째, 주차장은 원래 grid로 다루기 좋은 문제입니다. 정적인 구조는 지도에서, 움직이는 차와 보행자는 tracking에서 얻습니다. 이런 grid를 gradient로 바꾸는 방법은 그대로 가져다 쓸 수 있습니다.

## 먼저 알아둘 것

- **추론 시점의 diffusion planner.** Trajectory 모양(여기서는 pose 31개)의 순수한 noise에서 출발합니다. 학습된 network가 noise 섞인 trajectory와 장면을 보고 조금 더 깨끗하게 만드는 방향을 추정합니다. 이를 정해진 횟수(여기서는 10 step)만큼 반복합니다. 앞쪽 step은 "왼쪽으로 지나간다" 같은 큰 모양을 정하고, 뒤쪽 step은 세부를 다듬습니다. 사람의 주행 기록으로 학습했으므로 sample이 사람의 운전과 닮습니다.
- **Score와 guidance.** "학습된 분포에서 이 sample이 더 그럴듯해지는 방향"을 **score**라고 부르고 ∇ log p(x)로 씁니다. Guidance는 sampling할 때 방향을 하나 더 더합니다. 비용 함수의 내리막 gradient인 −λ∇E(x)입니다. Network는 다시 학습하지 않고 sampling step만 바뀝니다. 이 기법을 classifier guidance 또는 energy guidance라고 부릅니다.
- **DPM-Solver.** Diffusion sampling은 noise에서 데이터로 가는 상미분방정식(ODE)을 푸는 일로 볼 수 있습니다. DPM-Solver는 바로 이 방정식을 위해 설계한 solver이고, 수백 step 대신 10 step 정도로 깨끗한 sample을 얻을 수 있습니다.
- **Occupancy grid (점유 격자).** 차 주변을 위에서 내려다본 bird's-eye-view (BEV) 영상이고, 셀마다 그 자리가 점유되어 있을 확률이 들어 있습니다. 미래 시점마다 한 장씩 쌓으면 무엇이 어디에 있을지뿐 아니라 **언제** 있을지도 알 수 있습니다. 예측 trajectory 목록과 달리 불확실성이 남습니다. 길을 건널지도 모르는 보행자는 선 하나가 아니라 흐릿한 덩어리로 나타납니다.
- **미분 가능한 grid 조회.** Trajectory의 점은 연속 좌표인데 grid는 셀로 나뉘어 있습니다. Bilinear interpolation으로 셀 중심 사이의 값을 읽으면, 점이 움직일 때 읽은 값이 매끄럽게 변합니다. 이 덕분에 "차 아래의 비용"을 trajectory에 대해 미분할 수 있습니다.
- **nuPlan 점수.** nuPlan은 실제 주행 시나리오를 closed-loop로 재현합니다. Planner의 출력을 controller가 따라가고, 차가 움직이면 planner를 다시 부릅니다. 종합 점수는 0–100입니다. 자기 책임의 충돌, 주행 가능 영역 이탈, 역주행, 진행 없음 같은 치명적인 실패는 점수에 곱해져 크게 깎고, 전문가 경로를 따른 진행, time-to-collision, 제한 속도, 승차감 같은 항목은 평균으로 들어갑니다. **NR** (non-reactive)은 다른 agent가 기록대로만 움직이는 모드이고, **R** (reactive)은 다른 agent가 ego 차량에 반응하는 모드입니다. "Refinement"(+ref.)는 학습된 trajectory를 사후에 평가하고 고치는 규칙 기반 모듈입니다.

## 문제

Diffusion planner가 closed-loop에서 안전하려면 어떤 형태로든 guidance가 필요합니다. 그런데 기존 방법에는 저마다 약점이 있습니다.

| 접근 | 작동 방식 | 한계 |
|---|---|---|
| Guidance 없음 | 학습된 prior를 그대로 믿음 | 사람의 시연이 완벽하지 않아서 sample이 다른 차 쪽으로 파고들 수 있습니다 |
| Sparse geometric guidance (Diffusion Planner, CoBL-Diffusion, SafeFlow) | 주변 차량마다(예측 경로까지의 거리), 차선 경계마다 energy 항을 하나씩 두거나 control barrier function을 씀 | 목록에 있는 물체만 보고, 물체마다 미래를 하나로 정해 둡니다. 반응이 늦고 급합니다 |
| Post-hoc refinement (PDM 계열 scorer, optimizer) | 규칙 기반 scorer나 optimizer가 sample을 사후에 수정 | 손으로 조정한 규칙이 다시 들어오고, 결과가 사람다운 분포에서 벗어날 수 있습니다 |
| Occupancy grid + tree search (HYPE, TPP) | Grid로 이산적인 refinement를 수행 | 미분할 수 없어서 denoising을 guidance할 수 없습니다 |
| Depth 기반 cost map (NaviDiffusor) | Depth 영상에서 만든 정적인 국소 cost map 한 장 | 시간 축이 없어서 움직이는 agent를 다루지 못합니다 |

논문은 기존 guidance 연구(Diffusion Planner를 예로 듭니다)가 효과를 주로 골라 낸 정성적 장면으로만 보였고, 대규모 benchmark에서 closed-loop로 체계적인 ablation을 하지 않았다는 점도 지적합니다.

필요한 것은 세 가지를 갖춘 guidance 신호입니다. **Dense**해야 하고(물체 목록이 아니라 모든 셀을 다룸), **확률적**이어야 하며(미래의 불확실성을 유지함), **시간이 정렬**되어 있어야 합니다("언제 점유되는가"를 물음).

![Figure 1. Diffusion planner를 조종하는 세 가지 방법. (a) Guidance 없음: sample(왼쪽)이 학습된 prior에만 의존하고, 결과(오른쪽)는 안전과 진행 모두에서 실패합니다. (b) Sparse guidance: 주황색 화살표가 개별 장애물에서 밀어내서 경로가 꺾입니다. (c) G2DP: dense cost field(빨간색은 두 차 주변의 높은 비용)가 모든 지점에서 gradient를 주어 sample을 안전하고 경로에 맞는 영역으로 이끕니다. (논문 그림)](fig1.jpg)

Figure 1은 주차된 차 두 대가 있는 단순한 장면에서 차이를 보여 줍니다. (a)에서는 sample 일부가 앞차로 들어갑니다. (b)에서는 화살표가 장애물 바로 옆에만 있어서 trajectory가 늦게 고쳐지고 꺾입니다. (c)에서는 차로 전체에 작은 gradient가 깔려 있어서 trajectory가 일찍, 부드럽게 휩니다.

## 핵심 아이디어

Planner의 분포에 비용으로 가중치를 다시 매깁니다.

`p*(x) ∝ p(x) · exp(−λ · E(x))`

p(x)는 diffusion model이 학습한 분포, E(x)는 **spatio-temporal cost volume**에서 읽은 trajectory x의 비용, λ는 비용을 얼마나 반영할지 정하는 값입니다. 말로 풀면, 사람이 운전할 법한 trajectory는 유지하되 비용이 큰 trajectory는 지수적으로 덜 나오게 만드는 것입니다. 이 식에 log를 취하고 gradient를 구하면 실제로 쓰는 update가 나옵니다. 원래의 denoising 방향에 −λ∇E를 더한 것입니다.

새로운 부분은 cost volume입니다. 미래 0.1 s마다 한 장씩, 모두 30장의 grid를 쌓은 것이고, 각 grid는 "이 시각에 여기 있으면 얼마나 나쁜가"를 담습니다. 대부분은 다른 도로 이용자가 그 자리에 있을 예측 확률이고, 경로를 따라 앞쪽에 있는 셀을 조금 선호하는 항이 더해집니다. 미래 시각마다 차의 footprint를 grid 위에 놓고, footprint가 비용이 높은 영역을 얼마나 덮는지를 시간에 대해 더한 값이 trajectory의 비용입니다.

**비유.** Trajectory를 지형 위에 놓인 구슬 줄이라고 생각해 봅시다. 구슬마다 자기 시각에 해당하는 지형이 따로 있습니다. 언덕은 그 시각에 점유될 가능성이 높은 셀이고, 앞쪽 경로를 따라서는 완만한 골짜기가 나 있습니다. Guidance는 줄이 굳기 직전에 구슬들이 내리막으로 조금 굴러가게 해 줍니다.

| | Sparse guidance | Grid guidance (이 논문) |
|---|---|---|
| 보는 대상 | 주변 차량 목록 | 차 주변의 모든 셀 |
| 다른 차의 미래 | 차마다 trajectory 하나 | 셀과 시각마다 확률 |
| 경로 진행 | 별도의 항이거나 없음 | 같은 grid에 함께 섞음 |
| Test14-hard의 comfort | 10.13점 하락 | 1.46점 하락 |

## 작동 방식

```flow
1. 장면 encoding | 주변 차량(2 s 기록), 정적 물체, 차선, 경로를 context token으로 만듭니다.
2. DiT로 생성 | Diffusion Transformer와 10 step DPM-Solver가 noise를 3 s ego trajectory로 바꿉니다.
3. Occupancy 예측 | 고정된 U-Net이 2 s 분량의 BEV raster 기록으로 미래 occupancy grid 30장을 예측합니다.
4. 경로와 합치기 | Grid마다 route-progress map을 섞습니다. Occupancy 95%, 경로 5%입니다.
5. Footprint 비용 계산 | 미래 시각마다 차의 직사각형 아래 비용을 읽고 가장 높은 셀 15개를 평균합니다. 이를 시간에 대해 더한 값이 E입니다.
6. 내리막으로 밀기 | Denoising step 8–9에서만 solver update에 −λ∇E를 더합니다. λ = 0.5입니다.
7. 추종 | 최종 trajectory를 nuPlan 시뮬레이터의 LQR controller가 따라갑니다.
```

![Figure 2. 전체 구조. 왼쪽: 장면과 입력. 가운데 위: ego trajectory를 denoising하는 DiT decoder. 가운데 아래: 미래 grid 묶음을 예측하는 occupancy network(U-Net). 오른쪽: grid 기반 조종 블록이고, 여기서 나온 gradient −λ∇E가 다음 sampling step으로 돌아갑니다(점선). 맨 오른쪽: 최종 trajectory. 두 부분을 아래에서 확대해 보여 줍니다. (논문 그림)](fig2.jpg)

Figure 2에는 추론할 때만 만나는 두 갈래가 나란히 있습니다. 위쪽은 평범한 diffusion planner이고, 아래쪽은 평범한 occupancy 예측기입니다. 오른쪽 블록이 이 논문의 기여입니다. Denoising 중인 trajectory의 좌표에서 occupancy 갈래의 출력을 읽고, 그것을 보정량으로 바꿉니다.

### 1단계: 장면 encoding

Planner는 장면을 영상이 아니라 벡터로 봅니다. Diffusion Planner를 따라, 주변 차량의 과거 state, 정적 물체(콘, 방호벽 등), 차선 구간을 각각 전용 encoder에 넣고 합쳐서 **scene context token** 묶음 S를 만듭니다. Token 하나가 agent 하나나 지도 형상 한 조각을 요약합니다.

기록을 얼마나 넣는지가 중요합니다. 기본 G2DP는 주변 차량의 2 s 기록과 ego의 현재 state만 planner에 넣습니다(ego의 과거 기록은 넣지 않습니다). 변형인 **G2DP†**는 기록을 모두 빼고 ego와 주변 차량의 현재 state만 씁니다. 논문은 둘 다 보고하는데, reactive 시뮬레이션에서는 G2DP†가 더 좋습니다(7단계와 결과 참고).

Navigation 경로는 따로 encoding해서 2단계에서 전역 조건으로 씁니다.

### 2단계: DiT로 생성

![Figure 2 왼쪽 절반 확대. 위: trajectory를 denoising하는 DiT decoder. Noise가 섞인 trajectory x_t와 navigation 경로가 tokenizer로 들어가고, N개의 block마다 adaLN(diffusion step t를 조건으로 받음), trajectory token 사이의 self-attention, MLP, encoding된 장면에 대한 cross-attention, MLP를 차례로 거칩니다. 출력 x_{t−1}은 한 단계 더 깨끗해진 trajectory입니다. 아래: occupancy network. Rasterizer 다음에 U-Net이 있고, occupancy grid 묶음을 출력합니다(빨간 덩어리가 점유될 가능성이 높은 셀). (논문 그림)](fig9.jpg)

**무엇을 생성하는가.** 앞으로 T_fut = 30 step(10 Hz로 3 s)의 ego trajectory와 현재 state입니다. State 하나는 (x_τ, y_τ, cos θ_τ, sin θ_τ)입니다. 위치와 heading이고, heading을 cos과 sin으로 써서 ±180°에서 값이 튀지 않게 합니다. 쌓으면 trajectory는 31 × 4 배열 x가 됩니다. 여기서 τ는 trajectory의 시간 index이고, 아래의 t는 denoising step입니다. 논문은 두 index를 구분하고, 이 글도 그렇게 하겠습니다.

**Forward process (학습).** 논문은 variance-preserving diffusion process를 씁니다. 표준 형태는 다음과 같습니다.

`x_t = α_t · x_0 + σ_t · ε`,  α_t² + σ_t² = 1, ε ~ N(0, I)

말로 풀면, step t의 noise 섞인 trajectory는 깨끗한 trajectory x_0와 Gaussian noise ε를 섞은 것이고, t가 커질수록 "전부 trajectory"에서 "전부 noise"로 옮겨 갑니다. 학습할 때는 t를 무작위로 뽑아 이렇게 x_t를 만들고, DiT가 denoising 목표를 맞히도록 MSE loss로 학습합니다. 그 목표가 noise ε인지 깨끗한 trajectory x_0인지는 논문에 나오지 않습니다.

**Network.** 확대한 Figure 2의 위쪽이 Diffusion Transformer (DiT)입니다. Noise 섞인 trajectory를 latent embedding으로 투영하고, ego 차량임을 표시하는 agent-type token을 붙입니다. Diffusion step t를 embedding해 encoding된 navigation 경로와 합칩니다. 그다음 DiT block마다 다음을 수행합니다.

- **adaLN** (adaptive layer normalization): normalization의 scale과 shift를 step과 경로를 담은 벡터에서 계산합니다. 그래서 같은 weight가 noise가 많은 step과 거의 깨끗한 step에서 다르게 동작합니다.
- Trajectory token끼리의 **self-attention**: 미래 pose 하나하나가 다른 pose를 보면서 trajectory를 매끄럽게 유지합니다.
- Trajectory token에서 scene token S로의 **cross-attention**: pose마다 주변의 agent와 차선을 봅니다.
- 그 사이사이의 MLP.

**Sampling.** 추론할 때는 현재 ego state 뒤에 미래 state 30개 분량의 Gaussian noise를 이어 붙이고, 10 step DPM-Solver로 reverse process를 풉니다. Step마다 **constraint corrector**가 첫 state를 실제 현재 ego state로 덮어써서 trajectory가 항상 차의 현재 위치에서 시작하게 합니다. 주변 차량의 trajectory는 조건으로만 쓰고 생성하지 않습니다. 출력은 trajectory 하나, x̂_0입니다.

DiT는 Diffusion Planner를 따라 nuPlan 1M 학습 split으로 학습합니다. 6단계를 빼면 이 갈래는 사실상 ego 차량만 다루는 Diffusion Planner입니다.

### 3단계: Occupancy 예측

확대한 Figure 2의 아래쪽이 두 번째 갈래인 가벼운 U-Net입니다.

**입력.** 모든 것을 ego 중심의 BEV 좌표계에서 400 × 400 셀, 셀당 0.25 m로 raster화합니다. 그래서 grid가 100 m × 100 m를 덮습니다. 두 tensor가 들어갑니다.

- 동적 기록 P, 크기 C_dyn × T_hist × H × W: 최근 T_hist = 2 s 동안 모든 agent의 footprint.
- 정적 지도 M, 크기 C_stat × H × W: 차선 형상, 차선 방향, 주행 가능 영역, 차선 표시.

**출력.** 크기 T_occ × H × W인 O입니다. T_occ = 30장이고 10 Hz이므로 0.1 s부터 3.0 s까지 미래 0.1 s마다 한 장입니다. 셀 값 O_τ(u, v)는 [0, 1] 범위이고, 미래 시각 τ에 셀 (u, v)가 점유될 확률입니다.

**학습.** U-Net은 raster로 만든 미래 occupancy 정답에 대해 **focal loss**로 오프라인 학습한 뒤 고정합니다. Focal loss는 network가 이미 잘 맞히는 셀의 비중을 줄인 cross-entropy입니다. 여기서 중요한 이유는 거의 모든 셀이 비어 있기 때문입니다. 일반 cross-entropy라면 모든 셀을 "비어 있음"으로 예측해도 점수가 잘 나올 수 있습니다. U-Net과 DiT는 따로 학습하고 추론할 때만 연결합니다.

왜 planner의 scene token을 재활용하지 않고 network를 따로 둘까요? 논문의 논리는 역할 분담입니다. Diffusion model은 trajectory 생성에 집중하고, grid 예측기는 시간에 걸쳐 모은 공간적 위험 추정에 집중합니다. 실용적인 장점도 있습니다(우리의 해석). 한쪽을 건드리지 않고 다른 쪽만 다시 학습하거나 바꿀 수 있습니다.

### 4단계: 경로와 합치기

Occupancy만으로는 가지 말아야 할 곳만 알 수 있고 가야 할 곳은 알 수 없습니다. 비용을 피하기만 하는 planner는 가만히 서 있는 것이 가장 안전하다고 배울 수도 있습니다. 그래서 경로도 grid로 만듭니다.

경로 polyline을 같은 ego 중심 grid에 raster화하고, **distance transform**으로 셀마다 경로 중심선까지의 거리를 구합니다. 이를 바탕으로 경로에 가깝고 경로 방향으로 앞쪽에 있는 셀에 낮은 비용을 주는 route desirability map R(u, v)를 만듭니다. 정확한 식은 논문에 없습니다.

미래 시각 τ마다 두 grid를 섞습니다(Eq. 1).

`ψ_τ(u, v) = γ · O_τ(u, v) + (1 − γ) · R(u, v)`

- ψ_τ는 미래 시각 τ의 합친 cost grid입니다.
- O_τ는 그 시각의 예측 occupancy입니다.
- R은 route map이고 모든 τ에서 같습니다.
- γ ∈ [0, 1]은 occupancy 가중치이고, 모든 benchmark에서 **γ = 0.95**로 고정합니다.

말로 풀면, 대부분은 "이 셀이 시각 τ에 점유될 것인가"이고 거기에 경로 쪽으로 약하게 끄는 힘을 더한 것입니다. 이 grid 30장이 cost volume C = {ψ_1, …, ψ_30}을 이룹니다. γ = 0.95가 실제로 무엇을 하는지는 아래 예시에서 작은 숫자로 보이고, γ를 바꿔 본 결과는 Figure 6에 있습니다.

### 5단계: Footprint 비용 계산

![Figure 2 오른쪽 절반 확대. 아래: 미분 가능한 grid sampling. Ego 차량(파랑)과 noise 섞인 trajectory(흰 점)가 cost field 위에 있고, 노란 화살표는 gradient field로 빨간 고비용 영역 두 곳에서 멀어지는 방향을 가리킵니다. 가운데: sampling한 비용으로 trajectory 비용을 계산합니다. 위: 그 결과로 나온 guidance gradient(주황 화살표)를 planning horizon의 두 단면에서 보여 줍니다. −λ_t∇E 항은 DiT로 되돌아갑니다(왼쪽 위 점선). 오른쪽: 최종 trajectory x̂_0(파란 실선)와 guidance 없는 trajectory(초록 점선)의 비교이고, 초록 점선은 앞차 쪽으로 향합니다. (논문 그림)](fig10.jpg)

이제 cost volume을 trajectory 전체에 대한 숫자 하나 E(x)로 바꿔야 하고, 그 숫자는 미분 가능해야 합니다. 확대한 Figure 2 오른쪽 절반의 아래쪽이 이 단계입니다.

**시각마다.** 미래 시각 τ마다 다음을 수행합니다.

1. Pose (x_τ, y_τ, θ_τ)에 차의 방향 있는 직사각형 K_θτ를 놓습니다.
2. 직사각형 안의 셀에서 ψ_τ를 bilinear로 sampling해 값의 집합 V_τ를 얻습니다. 셀당 0.25 m이면 footprint는 약 190셀입니다(190 × 0.0625 m² ≈ 11.9 m²이므로 대략 5 m × 2.4 m 차량입니다. 우리가 계산한 값입니다).
3. 가장 큰 K개 값만 평균합니다(Eq. 2).

`c(τ) = (1/K) · Σ_{v ∈ Ω_K} v`

Ω_K는 V_τ에서 가장 큰 K개 값의 집합이고 **K = 15**입니다. Footprint의 상위 약 8%입니다.

**왜 top-K일까요?** 떠올리기 쉬운 대안이 두 가지 있는데 둘 다 실패합니다. 차의 중심점 하나만 보면 차 길이가 5 m라는 사실을 무시하게 됩니다. 190셀 전체를 평균하면 차 아래 대부분의 빈 공간이 한쪽 모서리의 실제 겹침을 희석합니다. 최댓값을 쓰면 예측에 낀 noise 픽셀 하나에도 반응합니다. 상위 15개 평균은 그 중간입니다. 십여 셀에 걸친 실제 겹침은 값을 지배하지만 잘못된 픽셀 하나는 그러지 못합니다. 아래 예시에서 숫자로 확인하고, Table VI에서 실험으로 확인합니다.

**Horizon 전체.** 시각별 비용을 더해 trajectory의 energy를 만듭니다(Eq. 3).

`E(x) = Σ_{τ=1}^{T} c(τ)`,  T = T_occ = T_fut = 30

Horizon 전체를 더하기 때문에 guidance가 미리 반응합니다. 2.5 s 뒤의 pose가 2.5 s 뒤에 점유될 것으로 예측된 셀에 들어가면 그 비용이 지금 더해지므로, 충돌이 다가왔을 때가 아니라 그 전에 보정이 시작됩니다.

**Gradient는 어디서 오는가.** 위의 연산은 거의 모든 곳에서 미분 가능합니다. Bilinear interpolation은 pose가 움직일 때 비용의 기울기를 줍니다. 예를 들어 0.25 m 떨어진 이웃 셀 두 개의 값이 0.2와 0.8이면, 그 방향으로 보간한 비용은 미터당 0.6 / 0.25 = 2.4씩 오릅니다(우리가 만든 숫자입니다). 직사각형의 꼭짓점은 cos θ_τ와 sin θ_τ에 따라 정해지므로 차를 돌리면 덮는 셀도 바뀌고, heading에도 gradient가 갑니다. Top-K는 max-pooling처럼 동작합니다. 선택된 15개 셀만 gradient를 돌려보내므로, footprint가 가장 나쁜 셀과 겹친 곳에서 미는 힘이 나옵니다.

### 6단계: 내리막으로 밀기

Cost volume으로 classifier guidance를 하는 단계입니다. 현재의 noise 섞인 trajectory x_t가 주어지면, 학습된 분포를 prior로 두고 energy로 가중치를 다시 매깁니다(Eq. 4).

`p*_t(x_t | S, C) ∝ p_t(x_t | S) · exp(−λ_t · E(x_t; C))`

- p_t(x_t | S)는 scene token S가 주어졌을 때 DiT가 step t에서 학습한 분포입니다.
- E(x_t; C)는 5단계의 energy이고, noise 섞인 trajectory 자체를 cost volume C에 대고 계산합니다.
- λ_t는 step t의 guidance scale입니다.
- p*_t는 목표 분포입니다. 사람다우면서 비용도 낮은 분포입니다.

Eq. 4를 숫자로 느껴 봅시다(이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다). Prior에서 똑같이 그럴듯한 후보 trajectory 두 개의 energy가 2와 6이라고 합시다. λ = 0.5이면 확률 비가 exp(−1) / exp(−3) = e² ≈ 7.4가 되어 비용이 낮은 쪽이 유리해집니다. λ = 1.5이면 e⁶ ≈ 403이 되어 prior가 알던 내용을 비용이 덮어 버립니다. Figure 7의 λ 실험을 이해하는 직관이 이것입니다.

Eq. 4에 log를 취하고 gradient를 구하면 guidance가 들어간 score가 나옵니다(Eq. 5).

`∇_{x_t} log p*_t = ∇_{x_t} log p_t − λ_t · ∇_{x_t} E(x_t; C)`

말로 풀면, solver가 따라가는 방향은 모델의 원래 방향인 "더 사람답게"에 "더 싸게"를 더한 것입니다. 논문은 −λ_t∇E 항을 energy 기반 보정으로 DPM-Solver에 넣는다고만 쓰고, solver 수준의 식은 적지 않습니다. Classifier guidance의 일반적인 구현에서는 network의 noise 추정값 ε̂과 score 사이에 ∇ log p_t ≈ −ε̂ / σ_t 관계가 있으므로, score에 −λ_t∇E를 더하는 것은 solver step 전에 ε̂을 σ_t·λ_t·∇E만큼 옮기는 것과 같습니다(표준 방식에 대한 우리의 설명이고 논문의 내용은 아닙니다).

**언제 미는가.** 뒤쪽 step에서만 밉니다. DPM-Solver 10 step 가운데 **step 8과 9**이고 **λ_t = 0.5**입니다. 논문이 드는 이유는 앞쪽 step이 장애물의 어느 쪽으로 지나갈지 같은 trajectory의 큰 위상을 정하기 때문에, 그때 gradient를 넣으면 모델의 행동 의도를 흐트러뜨린다는 것입니다. 두 번째 이유도 있습니다(우리의 해석). E는 noise 섞인 x_t 위에서 계산합니다. 초반의 x_t는 대부분 noise라서 footprint가 사실상 무작위 셀에 떨어지고, gradient에 담긴 정보가 거의 없습니다. Step 8쯤이면 trajectory가 거의 깨끗해서 grid 조회가 의미를 갖습니다. Window와 scale은 Figure 7에서 실험으로 확인합니다.

뒤쪽 step에서만 미는 것은 계산량에도 유리합니다. Footprint sampling과 그 역전파는 10 step 중 2 step에서만 필요하고, U-Net은 step 수와 상관없이 planning 주기마다 한 번만 돌면 됩니다. 논문은 추가 비용이 minimal하다고 하지만 시간 측정 결과는 보고하지 않습니다.

### 7단계: 추종

Guidance를 거친 sample x̂_0이 planner의 출력이고, 3 s 길이의 trajectory 하나입니다. 모든 실험에서 nuPlan 시뮬레이터 안의 LQR controller가 이를 따라가며, non-reactive와 reactive 모드를 모두 돌립니다. "+ref."라고 표시한 결과가 아니면 규칙 기반 후처리는 없습니다.

Hybrid planner와 비교하기 위해 저자들은 기존 연구에서 쓰던 nuPlan용 refinement 모듈도 붙여 봅니다. 그러면 질문을 하나 더 할 수 있습니다. Grid guidance 위에 규칙 기반 수정기가 아직 얼마나 더 보태 주는가입니다.

## 예시로 따라가기

**1부. 왜 top-K pooling인가, 그리고 γ = 0.95는 무엇을 하는가.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. Footprint가 190셀을 덮는다고 합시다. 두 상황을 비교합니다. (A)는 차가 예측된 차량과 실제로 12셀 겹치고 그 셀의 비용이 0.9인 경우이고, (B)는 빈 도로인데 noise 픽셀 하나만 0.9인 경우입니다. 나머지 셀의 비용은 모두 0.05입니다.

| Pooling | (A) 실제로 겹침 | (B) Noise 픽셀 하나 | 둘을 구별하는가 |
|---|---|---|---|
| 190셀 평균 | 0.10 | 0.05 | 거의 못 합니다 |
| 최댓값 | 0.90 | 0.90 | 못 합니다 |
| 상위 15개 평균 | 0.73 | 0.11 | 구별합니다 |

마지막 줄의 계산은 이렇습니다. (A)의 상위 15개는 겹친 셀 12개와 보통 셀 3개이므로 (12 × 0.9 + 3 × 0.05) / 15 = 0.73입니다. (B)는 noise 픽셀 하나와 보통 셀 14개이므로 (0.9 + 14 × 0.05) / 15 ≈ 0.11입니다.

γ = 0.95도 같은 식의 계산으로 이해할 수 있습니다. 점유된 셀(O = 0.9)의 비용은 경로와 상관없이 0.86에서 0.90입니다. 빈 셀 두 개(O = 0.02)를 비교하면, 경로 위의 셀(R = 0.1)은 0.024이고 경로에서 먼 셀(R = 0.8)은 0.059입니다. 경로 항은 빈 셀들 사이에서 우열을 가릴 때만 작용하고, 그것이 의도한 역할입니다. 만약 γ가 0.2라면, 경로 위에 있지만 점유된 셀의 비용은 0.2 × 0.9 + 0.8 × 0.1 = 0.26이고 비어 있지만 경로에서 먼 셀은 0.2 × 0.02 + 0.8 × 0.8 = 0.64가 됩니다. Planner가 경로를 벗어나느니 경로 위의 차로 돌진하는 쪽을 고르게 됩니다. 실제 시스템에서 이 실패가 나타나는 모습은 Figure 6에 있습니다.

**2부. 논문에 실린 denoising step 하나.** Figure 5는 마지막 denoising step인 step 9의 guidance를 cost volume의 네 단면에서 보여 줍니다.

![Figure 5. Denoising step t = 9에서의 guidance. 각 칸은 미래 시각 하나의 cost grid ψ_τ입니다. τ = 7, 14, 21, 28이고 0.7 s에서 2.8 s 뒤에 해당합니다. 빨간 덩어리는 그 시각에 점유될 가능성이 높은 셀입니다. 줄지어 있는 흰 점이 denoising 중인 trajectory이고, 주황색 화살표는 그 칸의 시각에 해당하는 trajectory 점에서의 guidance gradient입니다. (논문 그림)](fig3.jpg)

| 칸 | 어느 trajectory 점인가 | Gradient가 하는 일 |
|---|---|---|
| τ = 7 (0.7 s 뒤) | 차에 가까운 앞쪽 점 | 경로 위쪽의 큰 빨간 영역에서 멀어지는 방향을 가리킵니다 |
| τ = 14, 21 | 중간의 점들 | 같은 방향이고, 그 시각에 빨간 영역이 있는 위치를 기준으로 계산합니다 |
| τ = 28 (2.8 s 뒤) | 가장 먼 끝 | 여전히 같은 쪽으로 밉니다. 이때는 빨간 영역이 이동하고 더 커져 있습니다 |

핵심은 시간 정렬입니다. 2.8 s 뒤의 점은 다른 차의 현재 위치와 비교하지 않고, 2.8 s 뒤에 있을 것으로 예측된 위치와만 비교합니다. τ가 커질수록 빨간 영역이 넓어지는 것도 볼 수 있습니다(그림에서 읽은 내용). 먼 미래일수록 occupancy가 넓게 퍼지므로, trajectory의 먼 끝은 더 넓고 완만한 언덕에 밀립니다. 이 그림의 color bar는 대략 34에서 52까지여서, 그려진 비용은 논문이 설명하지 않은 다른 단위로 바뀐 값입니다.

**3부. 같은 backbone, grid가 있을 때와 없을 때.** 이 guidance가 closed-loop에서 어떤 차이를 만드는지는 Figure 4에서 볼 수 있습니다. 같은 backbone을 같은 초기 조건에서 grid가 있을 때와 없을 때 두 번 실행한 것입니다.

![Figure 4. Closed-loop 비교 다섯 개. 상자는 ego의 최종 pose이고 곡선은 실제로 주행한 경로입니다. 파란 실선은 guidance가 있을 때, 초록 점선은 없을 때입니다. 여러 칸에서 guidance가 없으면 다른 차량(검정)과 겹치거나 바로 붙어서 끝나고, guidance가 있으면 그 차를 돌아가거나 그 앞에서 멈춥니다. (논문 그림)](fig4.jpg)

두 칸을 짧은 이야기로 읽어 보겠습니다(그림에 대한 우리의 해석). 첫 번째 칸에서는 두 실행 모두 아래쪽 검은 차 옆에서 출발합니다. Guidance가 없는 실행(초록)은 차로를 따라 곧게 올라가다 멈춥니다. Guidance가 있는 실행(파랑)은 바깥으로 휘었다가 돌아와서, 초록이 멈춘 곳보다 더 앞에서 끝납니다. 두 번째 칸에서는 guidance가 없는 실행이 앞의 검은 차와 겹친 채 끝나고, guidance가 있는 실행은 그 차 바로 뒤에서 끝납니다. 논문의 요약은 이렇습니다. Guidance를 준 실행은 kinematics 면에서 매끄럽고, 충돌 위험 지역을 피하면서도 지나치게 소극적이지 않습니다. 계속 진행하고 차로 안에 머뭅니다.

## 결과

**실험 구성.** 모든 실험은 nuPlan 시뮬레이터에서 LQR tracking controller로 진행하고, non-reactive (NR)와 reactive (R) 모드를 모두 봅니다. nuPlan split은 Val14(약 1,100개 시나리오), Test14-random, Test14-hard(어려운 시나리오를 골라 모은 것)이고, 14가지 시나리오 유형을 다룹니다. 그다음 nuPlan으로 학습한 같은 모델을 재학습이나 재조정 없이 zero-shot으로 interPlan(사람이 설계한 상호작용이 많고 적대적인 시나리오 335개)과 DeepScenario(드론으로 촬영한 도심 데이터셋을 nuPlan 형식으로 바꾼 것으로, 초기 충돌과 도로 밖 출발을 걸러 낸 뒤 411개 시나리오)에서 평가합니다.

**Baseline.** 규칙 기반으로는 IDM(차량 추종 모델)과 nuPlan challenge 우승작인 PDM-Closed가 있습니다. 학습 기반으로는 PlanTF, PLUTO, GameFormer, Flow Planner, Diffusion Planner가 있습니다. Diffusion Planner는 G2DP와 생성 파이프라인이 같아서 "grid guidance가 없을 때"를 가장 깔끔하게 보여 주는 기준입니다. 별표(*)는 그 방법의 자체 refinement를 뺐다는 뜻입니다.

**nuPlan, refinement 없는 학습 기반 planner (Table I 아래쪽).** 각 칸은 NR / R입니다.

| Planner | Val14 | Test14-hard | Test14-random |
|---|---|---|---|
| PDM-Open | 53.53 / 54.24 | 33.51 / 35.83 | 52.81 / 57.23 |
| GameFormer* | 13.32 / 8.69 | 7.08 / 6.69 | 11.36 / 9.31 |
| PlanTF | 84.27 / 76.95 | 69.70 / 61.61 | 85.62 / 79.58 |
| PLUTO* | 88.89 / 78.11 | 70.03 / 59.74 | 89.90 / 78.62 |
| Diffusion Planner | 89.87 / 82.80 | 75.99 / 69.22 | 89.19 / 82.93 |
| Flow Planner | 90.43 / 83.31 | 76.47 / 70.42 | 89.88 / 82.93 |
| **G2DP** | **92.26** / 83.91 | **80.05** / 73.91 | **91.58** / 85.26 |
| **G2DP†** | 91.08 / **86.67** | 78.77 / **77.61** | 88.54 / **88.42** |

**nuPlan, 규칙 기반과 hybrid planner (Table I 위쪽).** 각 칸은 NR / R입니다.

| Planner | Val14 | Test14-hard | Test14-random |
|---|---|---|---|
| Expert log-replay | 93.53 / 80.32 | 85.96 / 68.80 | 94.03 / 75.86 |
| IDM | 75.60 / 77.33 | 56.15 / 62.26 | 70.39 / 74.42 |
| PDM-Closed | 92.84 / 92.12 | 65.08 / 75.19 | 90.05 / 91.63 |
| PDM-Hybrid | 92.77 / 92.11 | 65.99 / 76.07 | 90.10 / 91.28 |
| GameFormer | 79.94 / 79.78 | 68.70 / 67.05 | 83.88 / 82.05 |
| PLUTO | 92.88 / 92.06 | 80.08 / 76.88 | 92.23 / 90.29 |
| Diffusion Planner +ref. | 94.26 / 92.90 | 78.87 / **82.00** | **94.80** / 91.75 |
| Flow Planner +ref. | **94.31** / 92.38 | 78.64 / 80.25 | 94.79 / 92.40 |
| G2DP† +ref. | 94.04 / **92.92** | **80.76** / 81.74 | 94.67 / **92.63** |

**Refinement가 보태는 양 (Test14-hard, R)**

| Planner | 없을 때 | 있을 때 | 상승 폭 |
|---|---|---|---|
| Diffusion Planner | 69.22 | 82.00 | +12.78 |
| Flow Planner | 70.42 | 80.25 | +9.83 |
| G2DP† | 77.61 | 81.74 | +4.13 |

nuPlan 숫자는 이렇게 읽으면 됩니다.

- **대표 수치인 +7.2**는 Test14-hard R에서 G2DP†와 Flow Planner를 비교한 값입니다(77.61 대 70.42). Guidance가 없는 기반 모델인 Diffusion Planner와 비교하면 +8.4입니다.
- **첫 번째 표의 굵은 글씨는 refinement 없는 학습 기반 planner 중 최고라는 뜻입니다.** Val14 R(92.12 대 86.67)과 Test14-random R(91.63 대 88.42)에서는 규칙 기반인 PDM-Closed가 여전히 앞섭니다. 다만 어려운 split의 NR에서는 PDM-Closed(65.08)가 G2DP(80.05)보다 크게 뒤처집니다.
- **Reactive 모드에서는 과거 기록이 해가 됩니다.** 기록을 뺀 G2DP†는 Test14-hard R에서 G2DP보다 3.7점 높지만 NR에서는 낮습니다. 논문은 기록을 빼서 시간적 상관관계가 사라졌기 때문이라고 설명합니다. 우리는 익숙한 shortcut 문제로 봅니다. 과거를 보는 모델은 장면에 반응하는 대신 과거를 연장하는 법을 배우기 쉽습니다.
- **Refinement를 붙이면 모두 비슷해집니다.** Test14-hard R에서 80–82로 모입니다. 다만 G2DP†는 refinement로 4점밖에 오르지 않고 Diffusion Planner는 13점 가까이 오릅니다. 규칙이 하던 일의 상당 부분을 guidance가 이미 하고 있다는 뜻입니다. 논문은 이를 post-hoc refinement에 대한 의존도가 크게 줄었다고 표현합니다.
- **전문가보다 높은 점수.** Test14-hard R에서 log-replay는 68.80인데, 재생되는 사람의 주행이 반응하는 agent에 맞춰 바뀌지 않기 때문입니다. 여러 planner가 이 값을 넘지만, 이는 metric의 특성이지 사람보다 운전을 잘한다는 증거가 아닙니다.

**interPlan, zero-shot (Table II).** 부분 집합 이름은 논문의 표기를 따랐습니다.

| Planner | 전체 | Nudge around / High traffic / Jaywalk |
|---|---|---|
| PlanTF | 47.70 | 49.40 / 58.85 / 33.94 |
| PLUTO (w/o refine.) | 58.47 | 71.56 / 67.25 / 25.48 |
| Diffusion Planner | 52.90 | 60.48 / 49.71 / 26.20 |
| Flow Planner | 61.82 | **72.96** / 67.21 / 43.57 |
| G2DP | 61.74 | 66.71 / 67.30 / **51.12** |
| G2DP† | **62.55** | 72.47 / **68.25** / 45.27 |

**interPlan metric별 결과 (Table III).** 괄호 안은 Diffusion Planner 대비 변화입니다.

| Metric | Diffusion Planner | G2DP | G2DP† |
|---|---|---|---|
| Score | 52.90 | 61.74 (+8.84) | 62.55 (+9.65) |
| Drivable area | 89.85 | 91.94 (+2.09) | 93.73 (+3.88) |
| Driving direction | 99.10 | 97.91 (−1.19) | 99.25 (+0.15) |
| Comfort | 53.43 | 53.10 (−0.33) | 58.21 (+4.78) |
| Progress | 94.63 | 93.73 (−0.90) | 94.43 (−0.20) |
| Along expert route | 55.17 | 55.96 (+0.79) | 55.21 (+0.04) |
| Collision avoidance | 84.78 | 92.84 (+8.06) | 94.93 (+10.15) |
| Speed limit | 98.52 | 98.35 (−0.17) | 98.21 (−0.31) |
| TTC | 83.58 | 93.13 (+9.55) | 94.33 (+10.75) |

**DeepScenario, zero-shot, NR (Table IV).** 변환한 데이터에는 규칙 정보가 부족해서 논문은 안전과 진행 관련 metric에 집중합니다. 폭 때문에 표를 둘로 나눴습니다.

| Metric | PDM-Closed | Diffusion Planner | G2DP |
|---|---|---|---|
| Drivable area | 69.39 | 49.24 | 68.48 |
| Driving direction | **92.21** | 87.55 | 89.54 |
| Progress | 68.90 | 64.42 | **74.88** |
| Along expert route | 46.00 | 47.52 | **54.36** |
| Collision avoidance | 80.04 | 70.34 | **81.33** |
| TTC | 64.74 | 60.05 | **66.72** |

| Metric | Expert log | PlanTF | PLUTO* |
|---|---|---|---|
| Drivable area | 100.00 | 62.34 | **70.31** |
| Driving direction | 96.71 | 86.63 | 88.60 |
| Progress | 100.00 | 48.81 | 43.97 |
| Along expert route | 99.44 | 31.51 | 37.70 |
| Collision avoidance | 100.00 | 73.85 | 73.51 |
| TTC | 79.56 | 57.06 | 58.64 |

Zero-shot 숫자는 이렇게 읽으면 됩니다.

- **Guidance 없는 기반 모델과 비교하면 안전성 향상이 크고 분명합니다.** interPlan에서 충돌 회피가 84.78 → 94.93, time-to-collision이 83.58 → 94.33으로 오릅니다(G2DP†). DeepScenario에서는 충돌 회피가 70.34 → 81.33, progress가 64.42 → 74.88로 오릅니다(G2DP). 본문의 "+11.0"과 "+10.5"가 이 값입니다.
- **소극적으로 운전해서 얻은 안전이 아닙니다.** interPlan에서 progress는 거의 그대로이고(−0.20에서 −0.90), DeepScenario에서는 오히려 10.5점 오릅니다.
- **가장 강한 학습 기반 baseline과 비교하면 interPlan에서는 차이가 작습니다.** 전체 점수에서 G2DP†와 Flow Planner의 차이는 0.73점(62.55 대 61.82)이고, 기본 G2DP(61.74)는 Flow Planner보다 약간 낮습니다. 논문은 G2DP†가 상호작용이 많은 부분 집합을 "압도한다"고 쓰지만, Table II에서 G2DP†가 이기는 것은 High traffic뿐입니다. Nudge around는 Flow Planner가 앞서고(72.96 대 72.47), Jaywalk의 최고 점수는 G2DP†가 아니라 G2DP의 것입니다.
- **DeepScenario의 drivable area.** G2DP는 Diffusion Planner보다 주행 가능 영역을 훨씬 잘 지킵니다(68.48 대 49.24). 본문이 강조하지 않는 차이입니다. 다만 PLUTO*가 조금 더 높습니다(70.31). 모든 planner가 전문가의 100에 한참 못 미치는데, 드론으로 기록한 도심 교통이 nuPlan과 얼마나 다른지를 보여 줍니다.

**정성적 비교 (Figure 3).** 논문은 non-reactive rollout 두 개를 네 planner로 보여 줍니다. G2DP는 파랑, PlanTF는 주황, PLUTO*는 분홍, Diffusion Planner는 빨강입니다.

![Figure 3 왼쪽 절반. 두 시나리오의 앞부분. 위 줄은 Scenario 1(DeepScenario, 보행자(남색 사각형)와 자전거(청록색)가 많은 거리)의 t = 1 s, 5 s입니다. 아래 줄은 Scenario 2(nuPlan, 앞에 멈춘 차량(회색)이 있는 굽은 도로)의 t = 1 s, 3 s입니다. 3 s에 이미 파란 G2DP 상자는 옆 차로로 옮겨 갔고, 나머지는 뒤에 남아 있습니다. (논문 그림)](fig7.jpg)

![Figure 3 오른쪽 절반. 뒷부분. 위 줄은 Scenario 1의 t = 10 s, 15 s이고, 파란 G2DP와 빨간 Diffusion Planner가 앞서거니 뒤서거니 맨 앞에 있으며 분홍 PLUTO*는 회색 주변 차량 옆에 있습니다. 아래 줄은 Scenario 2의 t = 6 s, 9 s이고, 파랑은 멈춘 회색 차량을 지나 커브를 돌아 나가는 반면 빨강, 분홍, 주황 상자는 그 뒤에 줄지어 서 있습니다. (논문 그림)](fig8.jpg)

Scenario 2는 프레임만 봐도 순서가 분명합니다(그림에 대한 우리의 해석). 3 s에 G2DP가 차로를 바꾸고, 6 s에 멈춘 차 옆을 지나고, 9 s에 커브를 돌아 나갑니다. 세 baseline은 9 s에도 멈춘 차 뒤에 막혀 있습니다. 논문 caption도 G2DP만 제때 차로를 바꿔 멈춘 차량을 안전하게 추월한다고 씁니다. Scenario 1에 대해서는 보행자가 많은 곳에서 충돌 없이 효율적으로 진행하는 것이 G2DP뿐이라고 씁니다. 프레임에서는 G2DP와 Diffusion Planner가 가장 많이 진행한 것이 보이지만, 이 크기에서는 충돌 여부가 잘 보이지 않으므로 caption의 설명을 그대로 받아들일 수밖에 없습니다.

**Ablation 1: guidance 종류 (Table V, Test14-hard NR, 같은 backbone).** "Sparse"는 Diffusion Planner처럼 물체 단위 거리로 만든 guidance이고, 여기서는 로그에 기록된 주변 차량의 실제 미래(oracle)까지 줍니다.

| Metric | 없음 | Sparse (oracle) | Grid (G2DP) |
|---|---|---|---|
| Score | 76.70 | 74.74 (−1.96) | **80.05 (+3.35)** |
| Drivable area | 93.75 | 93.48 (−0.27) | 94.85 (+1.10) |
| Driving direction | 98.34 | 97.79 (−0.55) | 98.90 (+0.56) |
| Comfort | 93.38 | 83.25 (−10.13) | 91.92 (−1.46) |
| Progress | 97.52 | 97.79 (+0.27) | 98.90 (+1.38) |
| Along expert route | 87.90 | 87.84 (−0.06) | 90.18 (+2.28) |
| Collision avoidance | 89.24 | 89.88 (+0.64) | 92.83 (+3.59) |
| Speed limit | 96.07 | 96.12 (+0.05) | 96.00 (−0.07) |
| TTC | 80.88 | 81.14 (+0.26) | 85.82 (+4.94) |

**Ablation 2: footprint pooling (Table VI).** NR 점수입니다.

| Pooling | Val14 | Test14-hard |
|---|---|---|
| Average | 86.33 | 77.07 |
| Max | 90.58 | 76.84 |
| Top-5 | 90.71 | 77.73 |
| Top-10 | 91.25 | 79.88 |
| **Top-15** | **92.26** | **80.05** |
| Top-20 | 91.68 | 78.71 |

**Ablation 3: guidance scale과 window (Figure 7, Test14-hard R).** λ = 0.2 / 0.5 / 0.8 / 1.0 / 1.5일 때의 점수입니다.

| Window (step) | λ = 0.2 / 0.5 / 0.8 / 1.0 / 1.5일 때 점수 |
|---|---|
| 9 | 76.23 / 77.19 / 76.03 / 76.91 / 74.90 |
| 8–9 | 76.99 / **77.61** / 76.58 / 76.92 / 75.65 |
| 7–9 | 75.70 / 77.10 / 75.34 / 77.13 / 74.61 |
| 6–9 | 75.62 / 76.48 / 76.96 / 76.21 / 73.87 |

![Figure 7. Guidance scale λ(가로)와 guidance window(세로)의 모든 조합에 대한 Test14-hard reactive 점수. 검은 테두리가 선택한 설정인 step 8–9, λ = 0.5입니다(77.61). 가장 오른쪽 열(λ = 1.5)이 가장 약하고, 가장 낮은 칸(73.87)은 강한 guidance와 이른 guidance가 겹친 경우입니다. (논문 그림)](fig5.jpg)

**Ablation 4: occupancy 가중치 γ (Figure 6, Test14-hard의 G2DP†).**

![Figure 6. Occupancy 가중치 γ에 따른 G2DP†의 Test14-hard 점수. 노란색이 non-reactive, 파란색이 reactive입니다. 가로선은 guidance 없는 Diffusion Planner의 점수입니다. 빨간 점선이 γ = 0.95입니다. γ = 0.2에서는 두 곡선 모두 가로선 아래로 내려갑니다. (논문 그림)](fig6.jpg)

Ablation은 이렇게 읽으면 됩니다.

- **Sparse guidance는 없는 것보다 나쁩니다.** 모든 주변 차량의 실제 미래를 알려 줘도 그렇습니다. 충돌 회피는 거의 변하지 않고(+0.64) comfort는 10점 떨어집니다. 논문은 뒤늦게 급하게 피하는 기동 때문이라고 해석합니다. Grid guidance는 comfort를 1.46만 잃으면서 충돌 회피를 3.59, TTC를 4.94 올립니다.
- **"없음" 행은 Diffusion Planner가 아닙니다.** Test14-hard NR에서 76.70인데, Table I의 Diffusion Planner는 75.99입니다. 저자들이 직접 학습한 backbone에서 guidance만 뺀 것이어서 약간 차이가 납니다.
- **Pooling은 보기보다 중요합니다.** 평균을 쓰면 Val14에서 6점을 잃습니다(86.33 대 92.26). Test14-hard에서는 최댓값이 평균보다 나을 것이 없습니다(76.84). Top-15가 두 split 모두에서 가장 좋고 Top-20에서 벌써 떨어지므로, K의 최적 범위는 좁습니다.
- **Scale과 window.** 가장 좋은 칸은 step 8–9, λ = 0.5입니다. 강한 guidance(λ = 1.5)는 어느 window에서나 가장 나쁘고, 이른 guidance(step 6–9)와 겹치면 73.87까지 떨어집니다. 약한 guidance(λ = 0.2)는 향상 폭이 작습니다. 표 전체의 폭이 4점이 안 되고 여러 칸이 최고 값과 0.5점 안팎밖에 차이 나지 않으므로(77.13, 77.19, 77.10), 최적점이 뚜렷하다고 보기는 어렵습니다.
- **Occupancy 가중치.** 성능은 γ = 0.95에서 가장 높습니다. 경로 항을 없앤 γ = 1.0에서는 차가 지나치게 제동해서 non-reactive 모드에서 뒤차에 받히는 일이 늘어납니다. γ = 0.2에서는 guidance를 준 planner가 guidance 없는 planner보다 나쁩니다. NR 약 66, R 약 62로, guidance 없는 75.99와 69.22보다 낮습니다(그래프에서 읽은 값). 가중치를 잘못 잡은 비용은 실제로 해가 됩니다.

## 한계

- **Occupancy가 ego의 행동을 조건으로 받지 않습니다**(우리의 해석). U-Net은 ego 차량이 무엇을 할지 모르는 채로 다른 차가 어디에 있을지 예측합니다. 우리에게 양보하려는 차도 장애물로만 보이고, 우리에게 반응할 차도 우리가 없는 것처럼 예측됩니다.
- **국소적인 수정만 합니다.** 뒤쪽 두 step은 trajectory를 조금 고칠 뿐이고 장애물의 반대편으로 바꿔 주지는 못합니다. Planner의 출력도 sample 하나뿐이어서 초반에 잘못 고른 방향은 그대로 남습니다.
- **엄격한 보장이 없습니다.** Gradient는 비용을 낮출 뿐입니다. 여유 거리를 강제하지 않고, 밀어낸 뒤의 trajectory가 kinematics를 만족하는지 확인하는 장치도 없습니다.
- **Test split에서 조정했습니다.** γ(Figure 6), K(Table VI), λ와 window(Figure 7)를 모두 Test14-hard(와 Val14)에서 값을 바꿔 가며 골랐고, 대표 수치도 같은 곳에서 나옵니다. 그래서 zero-shot benchmark가 더 깨끗한 증거입니다. 저자들도 guidance 일정 조정을 한계로 꼽습니다.
- **Footprint가 단순합니다.** 직사각형이고, 저자들도 언급한 한계입니다. Horizon도 3 s로 짧습니다.
- **명시되지 않은 부분이 있습니다.** Route map R의 정확한 식, U-Net의 채널 수, DiT의 예측 목표, solver 수준의 guidance update 식이 나오지 않습니다. G2DP†가 U-Net의 2 s raster 기록까지 빼는지, planner 입력에서만 빼는지도 적혀 있지 않습니다.
- **실행 시간 수치가 없습니다.** 논문은 추가 비용이 "minimal"하다고 하지만 U-Net이나 gradient step에 걸리는 시간을 보고하지 않습니다. 실차 실험도 없습니다.
- **Occupancy network에 대한 의존성을 분석하지 않았습니다.** 예측이 틀리거나 늦었을 때 어떻게 되는지 보여 주는 실험이 없습니다.

## 궁금할 만한 질문

**Q. 왜 10 step 중 마지막 두 step에서만 밀까요? 더 일찍 밀면 충돌을 더 많이 피할 수 있지 않을까요?**
논문은 앞쪽 step이 큰 모양(장애물의 왼쪽이냐 오른쪽이냐)을 정하기 때문에 그때 gradient를 넣으면 모델의 의도와 싸우게 된다고 설명합니다. Figure 7이 이를 뒷받침합니다. Window를 step 6–9로 넓힌 행은 한 번도 최고가 아니고, 강한 guidance와 겹치면 가장 낮은 점수(73.87)가 나옵니다. 구조적인 이유도 있습니다. Energy는 noise 섞인 trajectory x_t 위에서 계산하는데, 초반의 x_t는 대부분 noise여서 footprint 조회가 거의 의미가 없습니다. 대가는 guidance가 잘못된 sample의 위상을 바꾸지 못한다는 점입니다.

**Q. Diffusion Planner에 원래 있던 guidance와 무엇이 다른가요?**
Diffusion Planner의 guidance는 개별 물체와 차선 polyline까지의 거리로 만듭니다. 물체마다 항이 하나이고, 물체마다 미래가 하나입니다. G2DP는 이를 시간 index가 붙은 dense하고 확률적인 grid 하나로 바꿉니다. Table V가 같은 backbone에서 둘을 비교합니다. Oracle 미래를 준 sparse guidance는 점수를 1.96, comfort를 10.13 낮추고, grid guidance는 점수를 3.35 올리면서 comfort는 1.46만 잃습니다.

**Q. Sample을 여러 개 뽑아서 비용이 가장 낮은 것을 고르면 되지 않나요?**
자연스러운 baseline이지만 논문은 시험하지 않았습니다. 우리의 해석은 이렇습니다. Best-of-N은 denoising을 N번 끝까지 돌려야 하고, N개 중 하나가 이미 좋을 때만 도움이 됩니다. Gradient guidance는 sample 하나를 직접 고칩니다. 반면 best-of-N은 trajectory를 학습된 분포 밖으로 밀어내는 일이 없습니다. Sampling-based planner 안의 learned sampler에는 exp(−λE)로 가중치를 다시 매기는 쪽이 더 잘 맞습니다(실전 관점 참고).

**Q. Occupancy 예측이 틀리면 어떻게 되나요?**
논문에는 이에 대한 실험이 없습니다. Guidance는 grid를 읽기만 하므로, 놓친 보행자에 대해서는 미는 힘이 전혀 없고, 있지도 않은 덩어리는 차를 빈 공간에서 밀어냅니다. Top-K pooling은 고립된 noise 픽셀은 막아 주지만(Table VI) 자신 있게 틀린 예측은 막지 못합니다. U-Net이 새로운 도시와 새로운 센서 구성을 보는 DeepScenario zero-shot 결과가, 성능이 급격히 무너지지는 않는다는 간접 증거에 가장 가깝습니다.

**Q. 기록을 모두 뺀 G2DP†가 reactive 시뮬레이션에서 더 좋은 이유는 무엇인가요?**
논문은 기록을 빼서 시간적 상관관계가 사라졌기 때문이라고 하고, Test14-hard R에서 +3.7입니다. 우리의 해석은 이렇습니다. 주변 차량의 최근 2 s를 보는 planner는 장면에 반응하는 대신 로그를 연장하는 법을 배울 수 있습니다. Agent가 로그대로 움직이는 NR에서는 통하지만, agent가 반응하는 R에서는 깨집니다. 숫자도 이와 맞습니다. G2DP†는 세 split 모두 R에서 더 좋고, 세 split 모두 NR에서 더 나쁩니다.

**Q. 직접 돌려 보려면 무엇이 필요한가요?**
코드는 GitHub에 공개되어 있습니다. nuPlan 데이터셋과 시뮬레이터, 학습된 ego 전용 diffusion planner(1M split에서 Diffusion Planner 방식으로 학습), 셀당 0.25 m의 raster 미래 occupancy로 focal loss 학습한 occupancy U-Net이 필요합니다. Guidance 자체는 짧은 함수입니다. Pose마다 직사각형을 돌려 놓고, bilinear로 sampling하고, 상위 15개를 고르고, 시간에 대해 더한 뒤 역전파하면 됩니다. 논문에 추론 시간이 없으므로 직접 재야 합니다.

## 실전 관점

**주차 스택에서의 위치.** `p*(x) ∝ p(x)·exp(−λE(x))`는 "학습된 prior + 명시적인 비용"을 가장 정직하게 요약한 한 줄이고, 그 committed trajectory 분포 framework나 LA3T\*(T-ASE 2025) 같은 learned sampling planner에도 그대로 들어맞습니다. 차이는 누가 주도하느냐입니다.

| | G2DP | Learned sampling framework |
|---|---|---|
| 학습된 모델 | Trajectory를 생성 | 어디를 sampling할지 알려 줌 |
| 명시적인 부분 | 마지막에 살짝 미는 비용 | 모든 edge를 검사하는 planner |
| 안전 | Soft | Hard. Collision check를 거치고 kinematics를 만족 |
| 학습된 부분이 부정확하면 | 충돌 위험 | Planning 시간이 길어짐 |

두 방식은 서로 보완할 수 있습니다. 주차장은 원래 grid로 다루기 좋은 문제입니다. SLAM 지도에서 만든 정적 층, LiDAR tracking에서 만든 동적 층, 경로 항 대신 주차 칸으로 끌어당기는 항을 두면 그대로 ψ_τ가 됩니다. Top-K footprint 비용도 값싸고 미분 가능한 충돌 점수여서 sampling-based planner의 cost function에 가져다 쓸 수 있습니다. 예를 들어 RRT\*가 sampling하기 전에 학습된 sampling 분포를 미리 기울이는 데 쓸 수 있습니다.

**실제 차에서 문제가 될 부분.**

- **여유 거리.** 0.25 m 셀의 grid 위에서 λ = 0.5로 살짝 미는 것만으로는 기둥까지 20 cm를 보장할 수 없습니다. 좁은 공간 주차에서는 셀 크기만으로도 실제로 중요한 여유 거리에 가깝습니다.
- **Kinematics.** Gradient는 trajectory의 점들을 제각각 움직입니다. 벽 근처에서, 그리고 nonholonomic 제약이 있을 때는 밀어낸 trajectory를 차가 따라가지 못할 수 있습니다. 후진과 cusp는 아예 다루지 않는데, 주차에는 둘 다 필요합니다.
- **도메인.** Occupancy network는 도로 교통으로 학습했습니다. 주차장에서 주차된 차 사이로 걸어 나오는 보행자나 주차 칸에서 후진해 나오는 차는 분포가 다릅니다.
- **Localization.** Grid가 ego 중심이므로 SLAM pose에 오차가 있으면 grid 안의 모든 장애물이 함께 어긋납니다. 논문은 입력이 완벽하다고 가정합니다. 기둥이 반복되는 GNSS 음영 주차장에서는 이 가정이 가장 먼저 깨집니다.

**일주일 안에 해 볼 실험.** 주차 장면 하나에 대해 정적 cost grid(장애물의 distance transform + 주차 칸으로 끄는 항)를 만들고, 이를 learned sampler와 함께 쓰는 두 가지 방법을 비교합니다. (a) G2DP처럼 생성기의 마지막 step에만 gradient guidance를 주는 방법과 (b) gradient 없이 sample에 exp(−λE)로 importance 가중치를 다시 매기는 방법입니다. 둘 다 sampling-based planner에 넣고, 첫 feasible 해를 찾을 때까지의 시간과 learned sample 중 collision check를 통과하는 비율을 측정합니다. Figure 6에서 보듯 가중치를 잘못 잡으면 해가 되므로 주차 칸 항의 γ도 바꿔 가며 봅니다.

**논문 아이디어.** "좁은 공간 주차를 위한 occupancy-guided learned sampling"입니다. SLAM과 AVM으로 만든 cost volume이 생성형 sampler를 guidance하고, 그 sampler를 엄격한 보장을 유지하는 planner 안에서 씁니다. Localization 불확실성(SLAM의 pose covariance)만큼 cost grid를 부풀리면 planning과 robust SLAM이 하나로 이어지고, guidance를 거친 sample을 얼마나 믿을지는 LA3T\*와 같은 adaptive biasing ratio가 정하게 할 수 있습니다.

## 용어 정리

- **Energy (classifier) guidance**: 다시 학습하지 않고, denoising step에서 비용의 gradient를 더해 diffusion sampler를 조종하는 기법.
- **Occupancy grid**: 셀마다 점유 확률이 들어 있는 bird's-eye-view raster. 여기서는 미래 시각마다 한 장씩 있습니다.
- **Cost volume**: cost grid를 시간 순으로 쌓은 것. 시각 τ의 trajectory 점은 τ의 grid와 비교합니다.
- **Top-K pooling**: 차량 footprint 아래의 셀 비용 중 가장 높은 K개만 평균하는 방법.
- **DPM-Solver**: 10 step 정도로 깨끗한 sample을 만드는 diffusion sampling용 ODE solver.
- **NR / R**: non-reactive(다른 agent가 기록대로 움직임)와 reactive(다른 agent가 ego 차량에 반응함) 시뮬레이션.
- **Post-hoc refinement**: 학습된 trajectory를 생성한 뒤에 고치는 규칙 기반 모듈.
- **interPlan / DeepScenario**: 학습 분포 밖의 test set. 각각 사람이 설계한 적대적 nuPlan 장면과 드론으로 촬영한 도심 교통입니다.
