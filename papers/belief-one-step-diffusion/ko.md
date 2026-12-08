> **TL;DR** 무인 보트 한 척에 센서가 여섯 개 달려 있지만, 이 센서가 한꺼번에 모두 필요한 순간은 드뭅니다. B-COD는 diffusion planner입니다. 로봇 자신의 pose 불확실성을 그린 이미지와 지금 어떤 센서가 켜져 있는지를 입력으로 받고, 약 10 ms짜리 forward pass 한 번으로 다음 waypoint 여덟 개와 함께 앞으로 localization 오차가 얼마나 커질지 예측한 숫자 하나를 돌려줍니다. 작은 constrained SAC policy가 이 숫자를 보고 센서를 켜고 끕니다. 실제 호수에서 목표의 97.9%에 도달하면서, 센서를 항상 켜 두는 시스템 대비 42.3%의 센서 에너지만 씁니다.

| 한눈에 보기 | |
|---|---|
| **과제** | 지도가 있는 영역에서 목표까지 가되, localization 오차를 예산 안에 두는 데 필요한 센서만 켜기 |
| **입력 → 출력** | 64×64 belief 이미지(5채널) + 지도 crop(3채널) + 목표 mask + 센서 on/off mask → body frame waypoint 8개, waypoint별 분산, 위험도 scalar 하나. 이어서 새 on/off mask |
| **핵심 아이디어** | Diffusion planner에 pose belief와 센서 mask를 조건으로 주고, 분산을 출력하는 head를 붙이고, 한 step으로 distillation한 뒤, 최악 구간의 분산으로 센서 스케줄링 policy를 움직입니다 |
| **실험 환경** | 학습 때 보지 않은 호수에서 실제 무인 수상정(SeaRobotics Surveyor)으로 50 lap, baseline 10개와 비교. 추가 ablation은 Unity 시뮬레이터 |
| **대표 결과** | Always-on 대비 센서 에너지 42.3%로 목표 도달률 97.9%, 충돌 0.9%. Planner 지연 약 10 ms이고, 지도 반경이 25 m에서 100 m로 커져도 일정합니다 |
| **코드** | 코드 https://github.com/bcod-diffusion/bcod, 데이터셋(지금은 일부만) https://github.com/bcod-diffusion/dataset, 프로젝트 페이지 https://bcod-diffusion.github.io |

## 왜 이 논문인가

Planning 논문은 보통 로봇이 자기 위치를 안다고 가정합니다. Localization 논문은 보통 로봇이 planner가 시키는 대로 어디든 간다고 가정합니다. 실제 시스템에서는 둘이 묶여 있습니다. 특징 없는 벽을 따라가는 path는 pose 추정을 drift시키고, drift하는 pose 추정으로는 빠듯한 path를 안전하게 갈 수 없습니다.

이 논문은 그 연결을 network 하나 안에 넣습니다. Planner는 지금 pose가 얼마나 불확실한지, 어떤 센서가 돌아가고 있는지를 전달받고, 두 질문에 한꺼번에 답합니다. 다음에 어디로 갈 것인가, 그리고 가는 동안 localization이 얼마나 나빠질 것인가입니다. 두 번째 답은 어떤 센서에 전력을 줄지 정하는 데 쓰입니다.

에너지를 아끼는 문제 설정은 배터리로 움직이는 작은 보트에 특화된 것입니다. 하지만 일반적인 교훈은 그렇지 않습니다. 추정기의 불확실성을 입력으로 받고, 바깥 loop가 행동할 수 있는 위험도 숫자를 내놓는 planner는 장소마다 localization 품질이 달라지는 곳이라면 어디서든 쓸모가 있습니다. GNSS가 없는 주차장이 바로 그런 곳입니다.

## 먼저 알아둘 것

- **Belief와 particle filter.** 로봇은 자신의 pose(x, y, heading ψ)를 정확히 알지 못합니다. 대신 **belief** (pose에 대한 확률 분포)를 유지합니다. Particle filter (입자 필터)는 이 belief를 가중치가 붙은 추측들의 구름으로 저장합니다(여기서는 particle 500개). 구름이 작게 뭉쳐 있으면 localization이 좋은 것이고, 넓거나 바나나 모양이거나 둘로 갈라져 있으면 문제가 있는 것입니다.
- **Diffusion planner와 one-step distillation.** Diffusion planner는 노이즈에서 출발해 network를 여러 번(여기서는 100번) 통과시키며 노이즈를 걷어 내 trajectory를 만듭니다. 임베디드 제어 loop에서 돌리기에는 너무 느립니다. **Distillation** (증류)은 더 작은 두 번째 "student" network를 학습시켜, 노이즈에서 teacher의 최종 답으로 한 번에 건너뛰게 하는 방법입니다.
- **분산 head (aleatoric uncertainty).** Network는 예측값 말고도, 정답이 그 예측 주변에 얼마나 흩어져 있는지를 함께 출력할 수 있습니다. 이 출력은 Gaussian negative log-likelihood로 학습하는데, 이 loss는 지나친 자신감과 지나친 소심함을 모두 벌합니다. "Aleatoric"은 모델이 모르는 것이 아니라 센서 노이즈처럼 데이터 자체에 들어 있는 노이즈를 뜻합니다.
- **CVaR (conditional value at risk).** 최악의 경우들의 평균입니다. 어떤 숫자 집합의 CVaR-95는 가장 큰 5%의 평균입니다. 좋은 값 여럿보다 나쁜 값 하나가 더 중요할 때 씁니다.
- **Constrained MDP와 Lagrange multiplier.** 일반적인 RL은 reward를 최대화합니다. Constrained MDP는 여기에 "…하면서 다른 어떤 양의 평균이 한계 아래에 머물러야 한다"는 조건을 더합니다. 표준적인 방법은 제약을 가중치 λ와 함께 reward에 더하고, 한계를 넘으면 λ를 올리고 지키면 내리는 것입니다.

## 문제

논문은 문제를 정확하게 정의합니다. 로봇은 거친 정적 지도가 주어진 2D 작업 공간에서 움직입니다. 센서는 N개이고, 매 step 이진 벡터 a_t가 어떤 센서에 전원이 들어가 있는지 나타냅니다. 센서마다 에너지 비용 c_n이 있습니다. 과제는 다음과 같습니다.

```
minimise   Σ_t  cᵀ a_t
subject to Pr[ σ(b_t) > η ] ≤ ε,   장애물에 부딪히지 않음,   목표 집합에서 끝남
```

b_t는 pose belief이고, σ(b_t) = √(pose 공분산의 trace)는 "belief가 얼마나 퍼져 있는가"를 나타내는 숫자 하나입니다. η는 위험 예산, ε는 예산을 넘어도 되는 빈도입니다. 말로 풀면, 센서 에너지를 최대한 적게 쓰되 localization 불확실성이 거의 언제나 η 아래에 머물고 로봇이 목표에 도착해야 한다는 뜻입니다.

기존 방법은 저마다 이 문제의 절반만 풉니다.

| 접근 | 작동 방식 | 문제가 되는 지점 |
|---|---|---|
| 고전적인 belief-space planning | 후보 path를 따라 선형화한 pose 공분산을 전파합니다 | 모든 센서가 켜져 있다고 가정하고, node마다 공분산 rollout이 필요해 비쌉니다 |
| 최적화 문제로 본 센서 스케줄링 | 측정 하나하나를 비용이 있는 action으로 보고 decision tree를 탐색합니다 | Belief가 연속적이고 고차원이라 tree가 지수적으로 커집니다. 실용적인 버전은 장기적인 가치를 무시하는 greedy heuristic으로 돌아갑니다 |
| 센서 bit를 action에 넣은 RL | Policy가 센서를 언제 켜고 끌지 배웁니다 | Episode가 수백만 개 필요하고 reward 튜닝이 까다로우며, 여전히 safety shield가 필요하고, path 생성은 별도 planner에 맡깁니다 |
| Diffusion planner | 시연 데이터에서 multi-modal trajectory를 배웁니다 | Pose를 항상 정확히 알고 모든 센서가 항상 켜져 있다는 가정 아래 학습됩니다 |

빈자리는 논문 제목에 담긴 질문입니다. 장소마다 어떤 최소한의 센서 조합을 켜 두어야 불확실성이 "딱 필요한 만큼만" 낮게 유지될까요?

## 핵심 아이디어

Diffusion planner는 path 하나가 아니라 trajectory의 **분포**를 모델링합니다. 저자들의 직관은, localization이 나쁘면 이 분포가 넓어지고 좋으면 좁아져야 한다는 것입니다. 그렇다면 planner 안에 이미 "센서가 얼마나 있어야 충분한가"에 대한 신호가 들어 있는 셈입니다. 이 직관을 세 단계로 시스템으로 만듭니다(Figure 1).

1. **Planner에게 belief를 보여 줍니다.** Particle 구름을 5채널 이미지, 즉 **belief raster**로 그리고, 지도, 목표, 센서 on/off mask와 함께 denoiser에 넣습니다.
2. **Planner가 자기 불확실성을 말하게 합니다.** 각 waypoint를 평균 변위와 분산으로 이루어진 Gaussian으로 예측합니다. 전체를 한 step으로 distillation해서 두 값이 한 번에 나오게 합니다. 분산 여덟 개는 꼬리 통계량 하나, u_CVaR로 줄입니다.
3. **작은 policy가 그 숫자를 보고 행동합니다.** Constrained SAC가 u_CVaR를 예산 아래로 유지하면서 전력을 최소화하도록 센서를 켜고 끕니다.

![Figure 1. 전체 구조. 왼쪽: 탑재된 추정기가 센서 여섯 개의 측정값(빨간 테두리 아이콘은 꺼진 센서)을 5채널 belief raster로 바꿉니다. 가운데: raster, 목표가 표시된 semantic map, 센서 mask가 100-step teacher diffusion model의 조건으로 들어갑니다. 여기서 distillation한 one-step student가 약 10 ms 만에 trajectory와 waypoint별 퍼짐을 출력합니다. 오른쪽: 그 퍼짐의 CVaR-95가 Soft Actor-Critic policy로 가서 센서를 고르고, MPC가 trajectory를 추종합니다. (논문 그림)](fig1.jpg)

**비유.** 해 질 녘에 헤드랜턴, GPS가 되는 휴대폰, 종이 지도를 들고 산을 걷는데 배터리가 모두 얼마 남지 않았다고 해 봅시다. 넓은 초원에서는 휴대폰을 끕니다. 등산로에서 20 m쯤 벗어나도 아무 일이 없기 때문입니다. 한쪽이 낭떠러지인 능선에서는 전부 켭니다. 이 판단은 지금 켜 둔 장비로 얼마나 길을 잃을 수 있는지, **그리고** 주변 지형이 어떻게 생겼는지에 달려 있습니다. B-COD의 위험도 숫자는 "앞으로 1분 동안 얼마나 길을 잃을까"라는 등산객의 감각이고, SAC policy는 스위치를 누르는 손입니다.

| | 기존 | 이 논문 |
|---|---|---|
| Planner 입력 | 정확하다고 가정한 pose | Belief 이미지 + 켜져 있는 센서 |
| 불확실성 예측 | 후보 path마다 해석적인 공분산 rollout | Planner 자신의 분산 head에서 나온 scalar 하나, 같은 forward pass |
| 센서 선택 | Heuristic, 또는 조종까지 배워야 하는 RL | Planner의 scalar를 받아 스위치만 담당하는 작은 RL policy |
| 지연 시간 | 지도 크기에 따라 증가(최대 수 초) | 약 10 ms, 지도 크기와 무관 |

## 작동 방식

```flow
1. Belief를 raster로 | 가중치가 붙은 particle 500개를 belief 평균을 중심으로 한 64×64, 5채널 이미지로 만듭니다.
2. 학습 snippet 생성 | A\* + MPC oracle이 시뮬레이션 항구 장면 90개를 주행하고, 각 주행을 강제한 센서 조합과 노이즈로 16번 재생해 snippet 8.3M개를 얻습니다.
3. Diffusion teacher 학습 | 조건부 UNet이 waypoint 8개짜리 trajectory의 노이즈를 걷어 내고 waypoint별 log-variance를 예측하도록 배웁니다.
4. One-step student distillation | 폭이 절반인 UNet이 노이즈 샘플 하나를 teacher의 trajectory와 분산으로 바로 옮깁니다.
5. 위험도 scalar로 압축 | Waypoint 표준편차의 CVaR-95가 u_CVaR입니다.
6. 센서 스케줄러 학습 | Constrained SAC가 시뮬레이션에서만 학습하며, u_CVaR를 2 m 아래로 두면서 전력을 최소화하는 on/off bit를 배웁니다.
7. 보트에서 실행 | 매초 raster, student, 위험도 scalar, SAC, 새 센서 mask 순으로 돌고 MPC가 waypoint를 추종합니다.
```

### 1단계: Belief를 raster로

Neural network에는 모양이 고정된 입력이 필요한데, particle 구름은 부풀거나 휘거나 갈라질 수 있습니다. 해법은 구름을 이미지로 그리는 것입니다(Figure 2와 6).

![Figure 2. 실험에서 나온 belief raster. 보여 주기 위해 다섯 채널을 그림 한 장으로 합쳤습니다. 왼쪽 지도의 사각형이 보트 주변 window이고, 확대한 그림이 64×64×5 raster입니다. 밝기는 확률 질량(청록색 중심이 가장 가능성 높은 pose), 회색 테두리는 커지고 있는 3σ 불확실성, 검정은 belief가 0인 곳입니다. (논문 그림)](fig2.jpg)

![Figure 6. Raster를 만드는 과정을 순서도로 나타낸 그림. 위: particle 집합에서 가중 평균과 2×2 위치 공분산을 계산하고, 평균 주변에 정사각형 window를 잡습니다. 왼쪽 아래: cell마다 저장하는 통계량 다섯 개. 가운데 오른쪽: 64 cell보다 큰 window는 average-pool로 64×64까지 줄입니다. (논문 그림)](fig3.jpg)

부록 A.1의 절차는 다음과 같습니다.

1. P = 500개의 가중치 붙은 particle을 받습니다. 각 particle에는 위치, yaw, 그리고 EKF가 제공하면 2×2 위치 공분산이 있습니다.
2. 가중 평균 위치와 표본 공분산을 계산하고, 주축 방향 표준편차 σx와 σy를 구합니다.
3. 평균을 중심으로 한 변이 `l = clip(⌈3 · max(σx, σy)⌉, 32, 96)`인 정사각형 window를 잡습니다. 말로 풀면, 폭은 표준편차의 세 배이되 32보다 작거나 96보다 크지 않게 합니다. 논문은 모든 호수 실험에서 이 window에 확률 질량의 99.7% 이상이 들어갔다고 말합니다.
4. Particle을 격자에 나눠 담습니다. Window가 64 cell보다 크면 average-pool로 줄입니다. 그래서 network는 항상 64×64를 보고, 불확실성이 얼마나 퍼졌는지와 상관없이 실행 시간이 일정합니다.

각 cell (u, v)에는 [0, 1]로 맞춘 숫자 다섯 개가 들어갑니다.

| 채널 | 식 | Planner에게 알려 주는 것 |
|---|---|---|
| 질량 | m = cell 안 particle 가중치의 합 | 로봇이 여기 있을 확률 |
| Yaw sine의 평균 | s = Σ w·sin ψ / Σ w, 그다음 0.5·s + 0.5 | Heading (다음 채널과 함께) |
| Yaw cosine의 평균 | c = Σ w·cos ψ / Σ w, 그다음 0.5·c + 0.5 | ±π에서 값이 튀지 않는 heading |
| Log-determinant | λ = log det Σxy(cell), [−6, 0]으로 자른 뒤 (λ + 6)/6 | 그 자리에서 위치가 얼마나 퍼져 있는지 |
| Circular variance | v = 1 − √(s² + c²) | Heading이 얼마나 애매한지 |

이 가운데 두 개는 작은 예시로 보면 이해가 쉽습니다(우리가 만든 숫자).

- **Circular variance.** Cell 안의 particle이 모두 90°를 향하면 s = 1, c = 0이고 v = 1 − 1 = 0입니다. Heading이 확실합니다. 절반은 0°, 절반은 180°를 향하면 s = 0, c = 0이고 v = 1입니다. Heading을 전혀 알 수 없습니다.
- **Log-determinant.** 위치 공분산이 diag(0.25, 0.25) m²인 cell은 det = 0.0625, log det = −2.77이고, (−2.77 + 6)/6 = 0.54로 저장됩니다. 공분산이 diag(0.04, 0.01) m²인 아주 좁은 cell은 log det = −7.8인데, −6으로 잘려서 0으로 저장됩니다.

빈 cell에는 (0, 0.5, 0.5, 0, 0)을 넣어 배경이 중립이 되게 합니다. 전체 과정은 particle 수에 선형이고, Jetson Orin NX의 core 하나에서 0.93 ms가 걸립니다.

왜 이 다섯 개일까요? 부록의 ablation(결과 절 참고)에서 하나씩 빼면 안전성이 떨어지고, 통계량을 더 넣어도 나아지는 것이 없습니다.

### 2단계: 학습 snippet 생성

Diffusion planner는 시연 데이터로 배웁니다. 여기서는 시연 데이터가 센서가 부족할 때 무슨 일이 생기는지도 보여 줘야 합니다.

- 자체 제작한 Unity 시뮬레이터로 절차적으로 변형한 항구 장면 90개를 만듭니다(논문은 크기를 "≈200 m²"로 적습니다). 각 장면은 0.25 m 해상도로 semantic layer 세 개, 즉 장애물 점유, 주변 조도, 센서 가시성으로 raster화합니다.
- Oracle인 A\* + MPC가 무작위 출발점에서 반경 6 m짜리 목표 원까지 주행합니다. Oracle은 ground-truth pose를 봅니다.
- Oracle의 trajectory 하나하나를 **강제로 정한 센서 조합과 노이즈 아래에서 16번 재생**합니다. 이렇게 해서 정상 동작과 실패 동작을 모두 담은 짧은 snippet 830만 개가 나옵니다.

각 snippet은 belief raster, 지도 조각, 목표 mask, 센서 mask를 H = 8개의 body frame 증분 (Δx, Δy, Δψ)으로 된 ground-truth trajectory와 짝지은 것입니다. 전역 좌표 대신 로봇 자신의 좌표계 기준 증분을 쓰기 때문에 기동이 평행 이동에 불변이 됩니다. Planner는 매초 다시 호출되므로 짧은 구간들이 이어져 전역 path가 됩니다.

나머지 단계가 성립하는 것은 이 재생 덕분입니다. 우리의 해석으로는, 센서를 강제로 끄면 재생한 움직임이 oracle의 의도 주변으로 더 많이 흩어지고, 3단계의 분산 head가 raster와 mask를 보고 예측하도록 배우는 것이 바로 이 흩어짐입니다. 논문은 재생 방법을 이 이상 자세히 설명하지 않습니다.

### 3단계: Diffusion teacher 학습

**Network.** 조건부 UNet입니다(Figure 7).

![Figure 7. Teacher network. 왼쪽: 세 입력. 목표가 표시된 semantic map, belief raster, 센서 mask를 하나의 64×64 tensor로 합칩니다(분홍색 더하기). 가운데: residual block과 self-attention이 있는 UNet이 8×8까지 내려갔다가 다시 올라오고, skip connection(파란 점선)이 이어 줍니다. 오른쪽: global average pooling 뒤에 linear head 두 개가 평균 trajectory(H×3개 숫자)와 log-variance를 출력합니다. (논문 그림)](fig4.jpg)

- **공간 입력.** Belief(5채널) + 지도(3) + 목표(1)를 쌓아 64×64×9 tensor를 만들고, 3×3 convolution으로 128채널로 투영합니다.
- **센서 mask.** 이진 mask를 학습되는 32차원 embedding으로 바꾸고, 이미지 전체에 broadcast한 뒤 1×1 convolution으로 합칩니다. 그 뒤로는 모든 layer가 어떤 센서가 켜져 있는지 압니다.
- **Diffusion step.** Step 번호 t를 embedding해서 FiLM으로 모든 residual block에 넣습니다. `F ← F ⊙ (1 + γ_t) + β_t`, 즉 채널별 scale과 shift입니다.
- **본체.** 4단계 encoder(128 → 256 → 512채널, 8×8까지), 1,024채널에서 8-head self-attention을 하는 bottleneck, 대칭인 decoder로 이루어집니다.
- **Head.** Global average pooling 뒤에 linear layer 두 개가 있습니다. 평균 head는 H×3개(waypoint마다 Δx, Δy, Δψ)를, log-variance head는 H개를 출력하며, 후자를 σ̂_1 … σ̂_H라고 부릅니다. H는 모든 실험에서 8입니다.

**Forward process.** 노이즈는 cosine schedule로 더합니다.

```
τ̃_t = √ᾱ_t · τ + √(1 − ᾱ_t) · ε,     ε ~ N(0, I),     ᾱ_t = cos²(π t / 2T),   T = 1000
```

말로 풀면, 노이즈 섞인 trajectory는 깨끗한 trajectory와 Gaussian 노이즈를 섞은 것이고, 섞는 비율을 ᾱ_t가 정합니다. t = 100이면 ᾱ = 0.976이어서, 진폭 기준으로 아직 98.8%가 신호입니다. t = 500이면 ᾱ = 0.5로 반반입니다. 논문이 cosine schedule을 고른 이유는 초기 step에서 신호 대 잡음비를 높게 유지하기 때문입니다.

**Loss (Eq. 2).**

```
L_teach = ‖ ε_θ(τ̃_t, B, M, g, a, t) − ε ‖²
        + β · Σ_{k=1..H} [ ‖τ_k − μ̂_k‖² / exp(σ̂_k) + σ̂_k ]          β = 0.05
```

- 첫 줄은 일반적인 diffusion loss입니다. 노이즈 섞인 trajectory와 모든 조건(belief B, 지도 M, 목표 g, 센서 mask a)을 보고 더해진 노이즈를 맞힙니다.
- 둘째 줄은 waypoint k마다의 Gaussian negative log-likelihood입니다. τ_k는 시연한 waypoint, μ̂_k는 예측한 평균, exp(σ̂_k)는 예측한 분산입니다(σ̂_k는 **log**-variance입니다).

분산을 정직하게 만드는 것은 둘째 줄입니다. 예측이 waypoint 하나를 0.2 m 빗나가서 제곱 오차가 0.04라고 합시다.

| Network가 주장하는 분산 | 오차²/분산 + log 분산의 값 |
|---|---|
| 0.0025 (표준편차 5 cm, 과신) | 16 − 5.99 = 10.0 |
| 0.04 (표준편차 20 cm, 정확) | 1 − 3.22 = −2.22 |
| 1.0 (표준편차 1 m, 과소 신뢰) | 0.04 + 0 = 0.04 |

주장하는 분산이 실제 제곱 오차와 같을 때 loss가 가장 작습니다. Snippet 830만 개에 걸쳐 평균하면, head는 상황마다 시연 데이터가 얼마나 흩어지는지를 배웁니다. "GPS가 안 되는 구역에서 LiDAR가 꺼진 상황"도 여기에 포함됩니다.

**학습.** AdamW, learning rate 2×10⁻⁴, 1,000 step warm-up 뒤 300,000 iteration에 걸친 cosine decay, batch 256, A100 GPU 8장으로 45시간입니다. 최종 teacher는 가중치의 exponential moving average(decay 0.9999)입니다.

### 4단계: One-step student distillation

Denoising pass 100번은 임베디드 제어 loop에서 돌릴 수 없습니다. 단순히 step 수를 줄이면 샘플 품질이 떨어진다고 논문은 말합니다. 그래서 consistency distillation으로 reverse chain 전체를 network 하나에 압축합니다.

학습 step마다 노이즈 샘플 ξ를 뽑고, 고정된 teacher를 ξ에서 돌려 기준 trajectory τ_ref와 기준 log-variance σ̂_ref를 얻은 뒤, student g_ψ가 ξ에서 바로 둘 다 만들어 내도록 학습합니다(Eq. 3).

```
L_stu = ‖ g_ψ^μ(ξ) − τ_ref ‖²  +  λ · KL( N(g_ψ^μ, Σ_ψ) ‖ N(τ_ref, Σ_ref) ),      Σ = diag(exp(σ̂))
```

- 첫째 항은 student의 trajectory를 teacher의 것과 같게 만듭니다.
- 둘째 항은 두 대각 Gaussian, 즉 student의 Gaussian(평균과 분산)과 teacher의 Gaussian 사이의 KL divergence입니다. 평균과 분산이 **모두** 같을 때만 0이 됩니다. Teacher의 보정된 분산이 압축 뒤에도 살아남는 것은 이 항 덕분입니다.
- λ는 처음 50,000 iteration 동안 0에서 0.5까지 선형으로 올린 뒤 고정합니다. Student는 path를 먼저 배우고 퍼짐은 그다음에 배웁니다. 논문은 이렇게 해야 single-step 모델에서 흔한 초기 분산 붕괴를 막을 수 있다고 말합니다.

부록에는 셋째 항으로 예측 노이즈에 대한 MSE가 더 있습니다.

Student는 더 작은 UNet입니다. 채널 폭이 절반(64 → 128 → 256 → 128 → 64)이고, downsampling은 두 단계이며, attention은 32×32와 16×16에서만 씁니다. Batch 1,024, A100 GPU 4장으로 200,000 iteration을 13시간 동안 학습합니다. ONNX를 거쳐 TensorRT(FP16)로 변환해 Jetson Orin NX에서 돌립니다.

ξ를 다르게 뽑으면 추가 비용 없이 다른, 똑같이 그럴듯한 plan이 나옵니다. 그래서 one-step 모델도 diffusion의 장점인 multi-modality를 유지합니다.

### 5단계: 위험도 scalar로 압축

Student는 log-variance 여덟 개를 돌려줍니다. 여덟 개를 모두 스케줄러에 주면 state가 커지고, 평균을 내면 오차가 튀는 waypoint 하나가 가려집니다. 논문은 꼬리 통계량을 씁니다.

```
u_CVaR = ( 1 / (0.05 · H) ) · Σ_{k in the top 5%}  √exp(σ̂_k)
```

√exp(σ̂_k)는 waypoint k에서 예측한 표준편차이고 단위는 m입니다. u_CVaR는 그중 가장 큰 5%의 평균, 즉 "다음 구간에서 가장 나쁜 부분은 얼마나 나쁜가"입니다. 논문은 학습 분포 위에서 각 waypoint의 단측 95번째 백분위 localization 오차가 u_CVaR를 넘지 않으며, waypoint 사이의 상관은 이 숫자를 더 보수적으로 만들 뿐이라고 말합니다.

맞지 않는 부분이 하나 있는데, 논문은 이를 다루지 않습니다. H = 8이면 "상위 5%"는 waypoint 0.4개입니다. 우리의 해석으로는 실제로 이 통계량은 여덟 개 표준편차 중 최댓값(또는 그에 아주 가까운 값)입니다. 그런데 부록은 CVaR-90, CVaR-95, CVaR-99의 결과를 서로 다르게 보고하므로, 구현에서는 여덟 개보다 더 촘촘한 무언가에 대해 꼬리를 계산하는 것이 틀림없습니다. 그게 무엇인지는 논문에 없습니다.

핵심 성질은 비용입니다. 이 숫자는 student에 이미 있는 분산 head에서 나옵니다. 추가 샘플도, 공분산 rollout도 필요 없습니다.

### 6단계: 센서 스케줄러 학습

스케줄러는 constrained MDP로 정의합니다(Eq. 4).

- **State**: belief raster B_t, 위험도 scalar u_t, belief 평균에서 목표까지의 거리 d_t, 직전 센서 mask a_{t−1}입니다. 3층 CNN이 raster를 64개 feature로 바꾸고, u_t, d_t, mask 5 bit를 붙이면 71차원 벡터가 됩니다. u_t는 η_max로, d_t는 world 반경(100 m)으로 나눕니다.
- **Action**: 켜고 끌 수 있는 센서마다 on/off bit 하나입니다. Actor는 MLP(71 → 128 → 128 → N)이고 센서마다 logit을 하나씩 출력합니다. 학습 중에는 bit마다 Bernoulli에서 샘플링하고, 실행 시에는 0.5에서 자릅니다. IMU는 항상 켜지도록 고정합니다.
- **비용**: 순간 전력 소비 cᵀa_t이고, c는 센서의 공장 사양 전류값에서 가져옵니다.
- **제약**: u_t > η_max이면 g_t = 1, 아니면 0이고, g_t의 장기 평균이 ε 아래여야 합니다.

Solver는 twin critic을 쓰는 constrained Soft Actor-Critic입니다. 다음 Lagrangian을 최적화합니다.

```
L = E[ r_t + λ · g_t + α · ( −log π(a_t | s_t) ) ],        r_t = −cᵀ a_t
λ ← max( 0, λ + β_λ · ( E[g_t] − ε ) ),                   β_λ = 0.05
```

말로 풀면, 전력 사용과 예산 위반을 λ를 통해 맞바꾸고, 여기에 SAC의 일반적인 entropy 보너스를 가중치 α로 더합니다. 둘째 줄은 λ를 자동으로 조정하는 규칙입니다. ε = 0.02일 때, 지금 policy가 step의 5%에서 예산을 넘는다면 λ가 0.05 × (0.05 − 0.02) = 0.0015만큼 올라가 위반이 더 비싸집니다. 0.5%에서만 넘는다면 λ가 0.05 × 0.015 = 0.00075만큼 내려가고, policy는 에너지를 더 아낄 수 있게 됩니다. (논문 수식의 부호는 일관되지 않습니다. r_t = −cᵀa_t로 정의해 놓고 그것을 "min"합니다. 전력을 최소화하겠다는 의도는 분명합니다.)

사용자가 정하는 숫자는 η_max = 2 m와 ε = 0.02뿐입니다.

학습은 시뮬레이션에서만 합니다. Environment step 200만 번, 8-core 데스크톱에서 약 20 CPU-hour이고, replay buffer는 transition 100만 개, batch 256, γ = 0.99입니다. Domain randomisation으로 바람 저항(±30%), 주변 조도(0–60 kLux), 센서 dropout 간격(지수 분포, 평균 45 s), 센서 노이즈(호수에서 측정한 분산의 두 배까지)를 바꿉니다. 논문은 이 randomisation이 야간 실험으로 zero-shot transfer하는 데 꼭 필요했다고 말합니다.

### 7단계: 보트에서 실행

매초 belief를 raster로 만들고, student를 한 번 돌리고, u_CVaR를 계산하고, SAC actor를 돌리고, 새 센서 mask를 적용합니다. Horizon 2 s인 linear MPC가 waypoint 8개짜리 구간을 추종하고, 평균 cross-track 오차는 6 cm 이하입니다. Mode flag가 지금 켜진 센서에 맞는 추정기 구성을 알려 줍니다. Neural network는 학습한 그대로 돌아가고, 센서 노이즈 공분산만 공장 보정 데이터로 다시 맞춥니다.

## 예시로 따라가기

**1부. 분산 여덟 개에서 결정까지.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. Student가 두 상황에서 다음 waypoint 여덟 개의 표준편차를 다음과 같이 예측했다고 합시다(단위 m).

| Waypoint | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 |
|---|---|---|---|---|---|---|---|---|
| 넓은 수면, IMU만 | 0.3 | 0.4 | 0.5 | 0.7 | 0.9 | 1.1 | 1.3 | 1.5 |
| 좁은 통로 진입, IMU만 | 0.3 | 0.3 | 0.4 | 0.4 | 0.5 | 0.6 | 0.9 | 2.4 |

- 행 평균은 0.84 m와 0.73 m입니다. 평균만 보면 통로 쪽이 **더 안전해** 보입니다.
- 최댓값(H = 8일 때 CVaR-95가 사실상 이 값이 된다는 우리의 해석)은 1.5 m와 2.4 m입니다. 예산 2 m에 대면 넓은 수면은 통과하고 통로는 통과하지 못합니다.

첫째 경우 스케줄러는 IMU만으로 계속 갈 수 있습니다. 둘째 경우에는 g_t = 1이 됩니다. 학습된 policy라면 이 지점에 오기 전에 이미 카메라나 LiDAR를 켰을 것입니다. 긴 dead-reckoning 구간 뒤에 오는 통로는 이렇게 끝난다는 것을 배웠기 때문입니다. 이것이 꼬리 통계량을 쓰는 이유이고, 논문의 ablation과도 맞습니다. 평균을 입력으로 쓰면(σ-Mean) 위험 예산 위반이 0.5% 대신 9.1%로 늘어납니다.

**2부. 호수에서 LiDAR를 강제로 끈 경우.** 논문에 나온 사례입니다(Key Finding #4와 Figure 5).

![Figure 5. 낮 시간 lap 도중 LiDAR를 손으로 끈 경우(첫 번째 빨간 점선)의 위험도 proxy(파란 곡선, y축, 단위 m)를 시간(초)에 따라 그린 그림. 곡선 아래 아이콘은 스케줄러가 켠 센서입니다. 두 번째 빨간 점선은 보트가 장애물을 벗어난 순간이고, 그 뒤 스케줄러는 다시 IMU만 씁니다. (논문 그림)](fig9.jpg)

| 시점 | 일어난 일 | 위험도 proxy |
|---|---|---|
| 이전 | 낮 시간 lap. 평소 1 m 미만의 localization이 필요한 좁은 분수 통로로 향하는 중 | 0.6 m |
| 통로 30 s 전, LiDAR를 손으로 끔 | Belief에서 거리 데이터가 사라짐 | 1.8 m로 급등 |
| 다음 주기 | 스케줄러가 카메라 두 대와 EXO2 sonde를 켜고 에너지 비용을 감수함 | 0.8 m로 하락 |
| 장애물을 벗어남 | Proxy가 저절로 내려가고, 추가 센서를 끔 | 다시 낮음, IMU만 |

"LiDAR가 죽으면 카메라를 써라"라는 규칙은 아무도 쓰지 않았습니다. 센서 mask가 planner의 입력이므로 LiDAR가 빠지면 예측 분산이 커지고, policy는 다른 어떤 센서가 그 숫자를 낮추는지 배웠습니다. (그림의 곡선은 본문에 나온 1.8 m보다 조금 높은, 우리가 읽기로 약 2.0 m에서 정점을 찍습니다.)

## 결과

**실험 구성.** 플랫폼은 차동 추력 방식의 SeaRobotics Surveyor 무인 수상정입니다(Figure 8). 호수는 학습 때 보지 않은 곳이고 바람, 파도, 분수, 떠 있는 부표가 있습니다. 위험 예산은 2 m입니다. 주 결과 표는 50 lap 기준입니다.

![Figure 8. 왼쪽: 보트와 센서(GPS, LiDAR, 주간 카메라, 야간 카메라, EXO2 수질 sonde, IMU). 오른쪽: 시험한 호수. 분수와 떠 있는 부표가 장애물이자 외란 역할을 합니다. (논문 그림)](fig5.jpg)

센서 여섯 개의 전력은 차이가 아주 큽니다. 그래서 스케줄링이 의미가 있습니다.

| 센서 | 주기 | 최대 전력 |
|---|---|---|
| 회전식 LiDAR, 32채널 | 10 Hz | 16.0 W |
| NIR 보강 흑백 카메라(야간) | 20 Hz | 5.0 W |
| Global-shutter RGB 카메라(주간) | 20 Hz | 3.0 W |
| EXO2 전도도/수온 sonde | 2 Hz | 1.2 W |
| RTK 지원 GNSS 수신기 | 5 Hz | 0.2 W |
| 6축 MEMS IMU(항상 켬) | 200 Hz | 0.1 W |

LiDAR 하나가 25.5 W 중 16.0 W로 전체의 약 63%입니다(우리가 더한 값). 결과의 "에너지"는 센서만 세고, 연산과 추진은 포함하지 않습니다.

**Metric.** **Goal-reach**는 목표에 도달한 시도의 비율, **Collision**은 무언가에 부딪힌 시도의 비율입니다. **CVaR violations**는 위험도 proxy가 예산 2 m를 넘은 step의 비율이고 목표는 2% 이하입니다. **Mean #sensors**는 켜고 끌 수 있는 센서 중 켜진 개수의 평균, **Energy vs AON**은 Always-ON 대비 센서 에너지 비율입니다.

**Baseline**은 세 묶음이고, 모두 같은 하위 controller를 씁니다.

- **다른 스케줄러, B-COD planner는 고정.** **Always-ON**. **Greedy-OFF**: 손으로 튜닝한 규칙입니다(10 lux 미만이면 주간 카메라를 끄고 이상이면 야간 카메라를 끔, 직전 sweep에 15 m 안의 반사가 있을 때만 LiDAR를 켬, GPS와 IMU는 항상 켬). **InfoGain-Greedy**: 매초 해석적 모델로 belief entropy를 가장 많이 줄일 것으로 예상되는 센서 하나를 켭니다. **Random-1 / Random-2**: 매 step 무작위 센서 한 개 또는 두 개를 켭니다.
- **같은 SAC, 다른 위험도 입력.** **σ-Mean**: CVaR 대신 waypoint 표준편차의 평균을 씁니다. **Sample-Spread**: 분산 head 없이, trajectory 20개를 샘플링해 그 퍼짐으로 위험도를 계산합니다.
- **다른 planner.** **No-Belief Raster**: belief 통계량이 없는 diffusion model입니다. **Pure-RL**: constrained SAC 하나가 motion primitive와 센서 bit를 함께 배우며, 5,000만 step 학습합니다. **DESPOT-Lite**: particle 5,000개로 하는 online POMDP tree search입니다.

**논문 Table 1, 과제 성능 (50 lap)**

| 방법 | Goal-reach % ↑ | Collision % ↓ | CVaR violations % ↓ |
|---|---|---|---|
| Always-ON | 100.0 | 0.5 | 0.1 |
| Greedy-OFF | 47.3 | 22.3 | 15.8 |
| InfoGain-Greedy | 89.9 | 6.1 | 4.3 |
| Random-1 | 18.5 | 34.5 | 28.6 |
| Random-2 | 29.1 | 30.1 | 22.8 |
| σ-Mean | 79.6 | 12.4 | 9.1 |
| Sample-Spread | 94.3 | 4.7 | 5.2 |
| No-Belief Raster | 67.8 | 17.4 | 13.2 |
| Pure-RL | 54.8 | 22.1 | 18.3 |
| DESPOT-Lite | 87.9 | 4.2 | 1.9 |
| **B-COD** | **97.9** | **0.9** | **0.5** |

**논문 Table 1, 비용**

| 방법 | 켜진 센서 평균 / Always-ON 대비 에너지 % | 실행 시간 ms / 최대 RAM MB |
|---|---|---|
| Always-ON | 5.0 / 100.0 | 14.9 / 305 |
| Greedy-OFF | 3.19 / 61.2 | 14.7 / 282 |
| InfoGain-Greedy | 2.65 / 49.8 | 26.8 / 403 |
| Random-1 | 1.0 / 24.2 | 13.6 / 277 |
| Random-2 | 2.0 / 38.9 | 13.7 / 281 |
| σ-Mean | 2.99 / 60.1 | 14.4 / 287 |
| Sample-Spread | 2.56 / 91.2 | 84.1 / 674 |
| No-Belief Raster | 4.05 / 68.2 | 14.1 / 279 |
| Pure-RL | 3.48 / 67.5 | 12.1 / 299 |
| DESPOT-Lite | 5.0 / 100 | 565.3 / 731 |
| **B-COD** | **2.08 / 42.3** | **14.3 / 284** |

**논문 Table 2: 작업 공간 반경에 따른 지연 시간 (5회 평균)**

| 반경 r | InfoGain-Greedy | DESPOT-Lite | B-COD |
|---|---|---|---|
| 25 m | 7.5 ms | 565 ms | 9.8 ms |
| 40 m | 10.9 ms | 1,446 ms | 9.7 ms |
| 55 m | 14.6 ms | 2,737 ms | 9.6 ms |
| 70 m | 18.2 ms | 4,430 ms | 10.7 ms |
| 85 m | 18.7 ms | 6,536 ms | 10.4 ms |
| 100 m | 23.3 ms | 9,040 ms | 10.9 ms |

**위험도 숫자는 보정되어 있을까요?** Figure 4가 예측 오차와 실제 오차를 비교합니다.

![Figure 4. Reliability diagram. x축: B-COD가 예측한 1-σ 오차(m). y축: 실제로 측정한 평면 오차. 점은 낮 주행(파란 ×)과 밤 주행(분홍 ○)을 각각 20개 구간으로 묶은 것이고, 대각 점선이 완벽한 보정입니다. 점들이 대각선을 따라갑니다. Call-out A는 IMU만 켠 낮 시간의 한 순간, call-out B는 분수 근처에서 카메라, LiDAR, GPS를 켠 밤 시간의 한 순간입니다. (논문 그림)](fig8.jpg)

논문은 평균 보정 오차가 6%라고 보고합니다. 두 순간을 설명합니다. Call-out B(밤, 분수와 부표가 있는 장애물 통로)에서 스케줄러는 LiDAR, 야간 카메라, IMU를 켜고, 예측한 bound는 0.45 m로 줄어 실제 drift 0.46 m와 거의 같습니다. Call-out A(낮, 어떤 위험물과도 수십 m 떨어짐, IMU만 켬)에서는 bound가 1.85 m로 넓어지고 실제 오차는 2.0 m입니다.

Figure 3은 같은 행동을 lap 하나에 걸쳐 보여 줍니다.

![Figure 3, 위. 호숫가에서 본 lap. 흰 점선이 경로, 빨간 원이 장애물(분수와 부표)입니다. 청록색 윤곽은 EXO2 신호가 좋은 구역(왼쪽)과 GPS가 안 되는 구역(오른쪽)입니다. 보트를 t = 30, 68, 92, 107 s 시점에 표시했습니다. (논문 그림)](fig6.jpg)

![Figure 3, 아래. Lap 동안 예측한 localization 오차(파랑, 단위 m)와 몇몇 시점에 켜져 있던 센서 아이콘. 25 s 부근 넓은 수면에서는 IMU만 돌고 오차가 1 m 가까이까지 커지도록 둡니다. 62 s 부근 GPS가 안 되는 구역에서는 예측이 치솟고 스케줄러가 센서를 바꿉니다. 67–75 s 부근 장애물 근처에서는 카메라가 켜지고 오차가 약 0.5 m로 떨어집니다. 90 s 부근에서는 EXO2 sonde를 씁니다. 105 s 이후 분수 근처에서 카메라가 가려지자 LiDAR를 더합니다. 주석은 저자들의 해석입니다. (논문 그림)](fig7.jpg)

**어떤 raster 채널이 중요한가 (부록, 500 lap, 64×64 raster)**

| 변형 | Goal-reach % | Collisions % / CVaR violations % | 센서 에너지 % |
|---|---|---|---|
| 전체 raster (5채널) | 97.9 | 0.9 / 0.5 | 42 |
| Log-determinant 제거 | 95.2 | 3.5 / 3.0 | 46 |
| Circular variance 제거 | 94.8 | 4.7 / 3.8 | 47 |
| Yaw sine/cosine 제거 | 91.6 | 7.3 / 5.4 | 52 |
| 전체 공분산 추가 (8채널) | 97.8 | 0.8 / 0.6 | 42 |
| Heading skew 추가 (6채널) | 97.8 | 0.9 / 0.5 | 43 |
| Particle 수 추가 (6채널) | 98.0 | 0.9 / 0.6 | 43 |

**어느 꼬리 수준을 쓸 것인가 (부록, Unity 시뮬레이터, 모든 가중치 고정)**

| | CVaR-90 | CVaR-95 | CVaR-99 |
|---|---|---|---|
| Goal-reach | 96.81% | 98.14% | 97.69% |
| 위험 위반 | 1.61% | 0.57% | 0.43% |
| Always-ON 대비 센서 에너지 | 41.07% | 44.01% | 48.11% |

숫자를 읽는 법은 다음과 같습니다.

- **대표적인 맞교환.** B-COD는 Always-ON보다 goal-reach가 2.1%p 낮고(97.9 대 100.0) 충돌이 0.4%p 많지만(0.9 대 0.5), 센서 에너지의 57.7%를 아낍니다. 켜고 끌 수 있는 센서 5개 중 평균 2.08개를 켭니다.
- **센서를 적게 켜는 것이 아니라 맞는 센서를 켜는 것이 핵심입니다.** Random-2는 센서 수가 거의 같고(2.0) 에너지는 더 적게 쓰지만(38.9%), 목표 도달률은 29.1%입니다.
- **단순한 규칙은 통하지 않습니다.** Greedy-OFF는 에너지를 덜 아끼면서(61.2%) 목표의 절반도 도달하지 못합니다. 원리에 기반한 한 step heuristic인 InfoGain-Greedy는 89.9%까지 가지만 위험 예산을 4.3% 위반하는데, B-COD보다 약 여덟 배 많습니다.
- **꼬리 통계량이 중요합니다.** CVaR 대신 평균을 SAC에 주면 goal-reach가 18%p 떨어지고, policy가 센서를 약 세 개 켜 둡니다(에너지 60.1%). 그런데도 예산을 9.1% 위반합니다.
- **분산 head가 샘플링을 대신합니다.** Sample-Spread는 trajectory 20개를 실제로 샘플링해서 위험도를 계산합니다. 성공률은 비슷하지만(94.3%) 14.3 ms 대신 84.1 ms가 걸리고, 에너지는 91.2%를 씁니다.
- **RL만으로는 안 됩니다.** Pure-RL은 5,000만 step을 학습하고도 목표 도달률 54.8%, 충돌률 22.1%입니다. 논문은 결합된 action space 때문에 탐색이 희박해진다고 설명합니다.
- **Tree search는 잘 계획하지만 너무 느립니다.** DESPOT-Lite는 결정 하나에 565 ms를 써서 87.9%에 도달하고, 반경 100 m에서는 9 s까지 늘어납니다. B-COD는 belief crop을 항상 같은 크기로 다시 샘플링하기 때문에 9.6–10.9 ms를 유지합니다.
- **Table 1의 실행 시간은 loop 전체입니다.** B-COD의 14.3 ms는 raster 생성 + student + SAC입니다. 부록은 이를 diffusion과 raster 생성 약 10.4 ms, SAC 약 4.1 ms로 나눕니다.

## 한계

저자들은 네 가지를 듭니다.

- **센서가 바뀌면 다시 학습해야 합니다.** 센서 mask는 크기와 의미가 고정된 학습 embedding입니다. 센서를 추가하거나 LiDAR를 radar로 바꾸려면 새 시연 데이터를 모으고 모델 전체를 fine-tuning해야 합니다.
- **미리 넣어 둔 정적인 semantic map.** 장애물 점유와 GNSS 가시성이 미리 주어집니다. 환경이 바뀌면 planner는 낡은 빈 공간으로 경로를 잡을 수 있습니다.
- **이진 센서.** 센서는 완전히 켜지거나 완전히 꺼집니다. Scan 주기를 낮추거나, 해상도를 줄이거나, duty cycling하는 방식은 모델링하지 않습니다.
- **보정은 학습 분포 안에서만 성립합니다.** 데이터에 없던 조건에서는 u_CVaR가 실제 오차를 과소평가할 수 있습니다.

우리가 추가로 짚을 부분은 다음과 같습니다.

- **호수 하나, 50 lap.** Lap 하나가 2%p입니다. 97.9%와 Always-ON의 100.0% 차이는 lap 하나이고, Sample-Spread와의 차이도 대부분 그렇습니다.
- **위험도 통계량의 정의가 불충분합니다.** 5단계에서 다룬 것처럼, waypoint 8개에 대한 상위 5% 평균은 잘 정의되지 않고, CVaR-90/95/99가 실제로 어떻게 다른지 논문이 설명하지 않습니다.
- **Proxy는 실제 위험이 아니라 예측한 위험을 잽니다.** "CVaR violations"는 network 자신의 예측이 2 m를 넘은 빈도를 셉니다. 실제 localization 오차는 reliability diagram으로만 확인합니다. Call-out A에서 실제 오차(2.0 m)는 예측한 bound(1.85 m)보다 크고, 정확히 예산 경계에 있습니다.
- **분산이 왜 localization 오차와 같은지 유도하지 않습니다.** 분산 head는 시연 waypoint의 흩어짐으로 학습합니다. 이 흩어짐이 localization 오차와 일치한다는 것은 16번의 재생을 어떻게 만들었는지에 달려 있는데, 논문은 이를 한 문장으로만 설명합니다.
- **에너지에 연산과 추진이 빠져 있습니다.** 논문은 IMU의 0.1 W가 "추진 모듈에 비하면 무시할 만하다"고 씁니다. 다른 센서도 아마 마찬가지일 것이고, 임무 전체에서 아낀 에너지는 보고하지 않습니다.
- **EXO2 sonde.** 수질 측정 probe입니다. 논문은 이것을 "EXO2가 풍부한 구역"에서 도움이 되는 센서로 다루지만, 전도도나 수온 측정값이 어떻게 pose 불확실성을 줄이는지는 설명하지 않습니다.
- **논문 안에서 서로 맞지 않는 숫자.**
  - 지연 시간: 본문은 student 약 10 ms, loop 15 ms라고 하고 Table 1은 14.3 ms입니다. 부록 A.2.2는 forward pass 5.7 ms, loop 9.9 ms라고 하면서 Table 1과 맞는다고 씁니다. 맞지 않습니다.
  - No-Belief ablation: 본문은 충돌이 "세 배"가 된다고 하지만 Table 1은 0.9% → 17.4%입니다.
  - 표본 수: 본문은 Table 1이 50 lap 기준이라고 하는데, 부록 ablation은 같은 B-COD 행을 반복하면서 500 lap이라고 합니다.
  - 센서 mask 크기: A.2.1에서는 8-bit, A.3에서는 N = 5, 데이터셋 설명에서는 "5-bit"입니다. 보트의 센서는 여섯 개이고 그중 다섯 개를 켜고 끌 수 있습니다.
  - InfoGain-Greedy는 센서 하나만 빼고 모두 끈다고 설명하는데, 평균 센서 수가 2.65입니다.
  - Figure 4의 call-out A는 우리가 읽기로 두 축 모두 약 1.45 m를 가리키는데, 본문은 1.85 m와 2.0 m를 인용합니다.
  - 부록의 raster 설명은 window 크기를 cell 단위와 m 단위로 섞어 씁니다(16 m window를 언급하지만 window는 최소 32로 잘립니다).
  - Student가 teacher보다 본문에서는 "두 자릿수 배", 부록에서는 "한 자릿수 배" 빠르다고 합니다.

## 궁금할 만한 질문

**Q. Trajectory 생성기는 어디로 갈지를 예측하는데, 그 분산이 왜 localization 오차를 말해 주나요?**
데이터를 만든 방식 때문입니다. Oracle 주행 하나하나를 서로 다른 센서를 강제로 끄고 노이즈를 넣어 16번 재생했고, network는 belief raster와 센서 mask를 입력으로 봅니다. 센서가 부족하면 시연 waypoint가 더 흩어지고, Gaussian likelihood 항이 분산 head에게 그 흩어짐을 보고하도록 강제합니다. 그다음 논문은 결과를 실험으로 확인합니다(Figure 4, 평균 오차 6%). 이론적인 유도는 없으므로, 이 연결은 보장된 것이 아니라 이 데이터에서 학습되고 검증된 것으로 보아야 합니다.

**Q. 초록에는 "denoising trajectory의 퍼짐"이라고 되어 있는데, 위험도를 여러 샘플에서 계산하나요?**
아닙니다. 그것은 Sample-Spread baseline으로, 샘플 20개와 84.1 ms가 필요합니다. B-COD는 trajectory를 만드는 바로 그 한 번의 pass에서 분산 head로 퍼짐을 읽습니다. 이 "퍼짐"은 측정한 것이 아니라 예측한 것입니다.

**Q. Teacher를 더 적은 step으로 돌리지 않고 왜 한 step으로 distillation하나요?**
논문의 주장은 step을 heuristic하게 줄이면 샘플 품질이 떨어지지만, KL 항을 넣은 distillation은 path와 보정된 분산을 모두 지킨다는 것입니다. 목표도 빠듯합니다. Jetson Orin NX에서 10 ms 미만입니다. 다만 논문은 teacher를 5 step이나 10 step으로 돌린 결과를 보여 주지 않으므로, 품질 손실이 얼마나 되는지는 정량화되지 않았습니다.

**Q. Reinforcement learning (강화학습)이 움직임과 센서를 모두 고르게 하면 안 되나요?**
Pure-RL baseline이 정확히 그렇게 합니다. 같은 71차원 state, heading 16개짜리 motion lattice, 센서 bit를 씁니다. 5,000만 step(32 vCPU에서 약 6일)을 학습하고도 목표 도달률은 54.8%입니다. B-COD의 스케줄러는 압축된 위험 신호를 보고 on/off bit N개만 배우면 되므로 200만 step, 약 20 CPU-hour에 학습됩니다.

**Q. 센서가 고장 나거나 신호가 안 잡히는 구역에 들어가면 어떻게 되나요?**
Mask와 belief가 입력이므로, belief가 나빠지는 즉시 예측 분산이 커집니다. LiDAR를 강제로 끈 실험에서 proxy는 0.6 m에서 1.8 m로 올랐고, 스케줄러는 다음 주기에 카메라 두 대와 sonde를 켜서 대응했습니다. 학습 때 센서 dropout을 무작위로 넣었기 때문에(평균 간격 45 s) 이런 사건은 학습 분포 안에 있었습니다. 한 번도 시뮬레이션하지 않은 종류의 고장이 저자들이 경고하는 경우입니다.

**Q. 위반 목표 2%는 보트가 2%의 시간 동안 길을 잃는다는 뜻인가요?**
아닙니다. **예측한** 위험이 평균적으로 step의 2% 이하에서만 2 m를 넘어도 된다는 뜻입니다. B-COD는 0.5%였습니다. 실제 오차가 2 m를 넘었는지는 별개의 질문이고, 논문은 보정 그래프로만 답합니다.

**Q. 내 로봇에서 재현하려면 무엇이 필요한가요?**
Particle filter(또는 5채널 raster로 그릴 수 있는 추정기), 장애물, 조도, 센서 가시성 layer가 있는 사전 지도, 강제로 정한 센서 조합으로 주행을 재생할 수 있는 시뮬레이터, 그리고 센서별 전력값입니다. 학습에는 A100 8장으로 45시간(teacher), 4장으로 13시간(student)이 들었습니다. 추론은 Jetson Orin NX에서 돌아갑니다.

## 실전 관점

**주차 스택에서의 위치.** 주차에 쓸모 있는 부분은 에너지 절약이 아니라 인터페이스입니다. Planner가 localizer의 불확실성을 이미지로 받고, 짧은 path와 함께 그 불확실성이 어떻게 변할지에 대한 예측을 돌려줍니다. GNSS가 없는 주차장에서 차의 pose는 SLAM에서 나오고, 그 품질은 경로를 따라 달라집니다. 특징이 뚜렷한 구조물 근처에서는 좋고, 똑같은 기둥과 주차선이 늘어선 곳에서는 나쁩니다. SLAM의 공분산으로(또는 place recognition이 애매할 때 여러 pose 가설로) 만든 belief raster를 learned sampler의 입력 채널 하나로 더할 수 있습니다. Learned sampling 주차 planner인 LA3T\*(T-ASE 2025)와도 실제로 닮은 데가 있습니다. LA3T\*에서는 network의 confidence가 learned sample의 비율을 정하고, 여기서는 network가 예측한 분산이 센서를 얼마나 쓸지 정합니다. 둘 다 학습된 자기 평가로 고전적인 구성 요소를 조절합니다.

**실제 차에서 문제가 될 부분.**

- **목적 함수.** 자동차의 센서는 구동계에 비해 전력을 거의 쓰지 않고, 안전 관행상 항상 켜 둡니다. 차에서 의미 있는 "스위치"는 연산입니다. 어떤 perception 모듈이나 relocalization 모듈을 돌릴지, 언제 속도를 줄일지입니다. 그러려면 다른 비용 벡터가 필요하고, 아마 이진이 아닌 action도 필요합니다.
- **사전 지도.** B-COD에는 센서 가시성 layer까지 있는 측량된 지도가 필요합니다. 주차장마다 그 layer를 만들어야 합니다.
- **Aliasing.** 반복되는 기둥은 서로 멀리 떨어진 mode가 있는 multi-modal belief를 만듭니다. Raster는 두 곳에 질량을 표시할 수 있지만, 96 cell과 표준편차 세 배로 잘리고, 보정에 대한 주장은 학습 분포 안에서만 성립합니다.
- **운동 모델.** 최고 1 m/s인 보트의 초당 body frame 증분 8개는 기어 변경과 곡률 제한이 있는 주차 기동과 다릅니다.
- **안전 수준.** Lap의 0.9%가 충돌로 끝납니다. 주변이 물이라면 받아들일 만하지만, 주차된 차 사이에서는 그렇지 않습니다.

**일주일 안에 해 볼 실험.** Diffusion은 빼고 이 논문의 핵심 주장을 실제 로그로 시험해 봅니다. 기록해 둔 주차장 주행에서 매초 SLAM 공분산으로 5채널 raster를 만들고, 지도 crop과 어떤 추정기 입력(AVM, LiDAR, wheel odometry)이 켜져 있었는지 나타내는 flag를 더합니다. 작은 CNN을 Gaussian negative log-likelihood로 학습해, 기준 trajectory 대비 1초 뒤의 localization 오차를 예측하게 합니다. Figure 4 같은 reliability diagram을 그립니다. 예측이 보정되어 있다면 planner에 바로 넣을 수 있는 입력이 됩니다.

**논문 아이디어.** 주차를 위한 belief-conditioned sampling입니다. 예측한 위험도를 LA3T\*의 두 곳에 넣습니다. Localization이 좋게 유지될 것으로 예측되는 영역 쪽으로 sample을 편향시키고, 충돌 여유를 고정 상수 대신 예측 오차만큼 늘립니다. 시험할 주장은, 실제와 비슷한 SLAM drift 아래에서 긁힘과 중단되는 기동이 줄어든다는 것이고, localizer로는 weighted-GICP AVM SLAM을 씁니다. Planning과 SLAM을 잇는 주제이며, 이 논문은 reliability diagram이 뒷받침하면 리뷰어가 학습된 분산을 그 다리로 받아들인다는 것을 보여 줍니다.

## 용어 정리

- **Belief**: 지금까지의 모든 측정과 센서 선택이 주어졌을 때 로봇 pose에 대한 확률 분포.
- **Belief raster**: belief 평균 주변을 그린 64×64×5 이미지. 질량, heading의 sine과 cosine, 위치 공분산의 log-determinant, circular variance로 이루어집니다.
- **Sensor mask**: 어떤 센서에 전원이 들어가 있는지 나타내는 이진 벡터 a_t.
- **Aleatoric variance**: 데이터 자체의 흩어짐. 여기서는 log-variance head가 waypoint마다 예측합니다.
- **Consistency distillation**: one-step student가 multi-step diffusion teacher의 출력을 재현하도록 학습하는 방법.
- **CVaR-95**: 최악 5% 값들의 평균. 여기서는 예측한 waypoint 표준편차에 적용해 u_CVaR를 얻습니다.
- **Constrained MDP**: 어떤 비용을 최소화하면서 다른 양의 평균을 한계 아래로 유지하는 의사결정 문제.
- **Just-enough sensing**: 과제에 충분할 만큼 localization 불확실성을 낮게 유지하는 가장 작은 센서 조합만 켜는 것.
