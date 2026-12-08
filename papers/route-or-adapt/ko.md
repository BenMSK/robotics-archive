> **TL;DR** 공유 adapter 하나와 지역별 "expert" adapter 네 개를 가진 diffusion planner를 한 번도 본 적 없는 지도 세 곳에 가져갑니다. 장면마다 더 나은 expert를 고르는 방법은 거의 효과가 없습니다. 정답을 아는 oracle이 골라도 평균 lateral offset은 0.9 m밖에 줄지 않고, 실제로 쓸 수 있는 routing 방식 여덟 가지 중 "항상 같은 expert를 쓰는" 기본 설정을 이기는 것은 하나도 없습니다. 반면 새 지역의 장면 20개로 fine-tuning하면서 기존 장면을 함께 replay하면 fleet 평균 offset이 12.4 m에서 6.9 m로 줄어듭니다. 다만 이 수치는 open-loop 결과이고, nuPlan에서 한 비슷한 fine-tuning 실험에서는 closed-loop 주행이 오히려 나빠졌습니다.

| 한눈에 보기 | |
|---|---|
| **과제** | 네 곳에서 학습한 주행 planner를 처음 가는 지역에 가져갈 때, 기존 expert 중에서 고를지 가중치를 갱신할지 정하기 |
| **입력 → 출력** | Autoware 장면(ego state, lanelet 지도, 경로, 주변 차량, 신호등) → 10 Hz, 8 s 길이의 trajectory. Expert adapter마다 하나씩 후보 네 개 |
| **핵심 아이디어** | Expert 선택의 oracle headroom부터 잽니다. 약 1 m에 그치므로, 지도만 있으면 되는 장면 20개와 예전 장면 replay로 adapter를 adaptation하는 쪽에 힘을 씁니다 |
| **실험 환경** | 일본 아이치현의 학습에 쓰지 않은 지도 세 곳(open-loop), nuPlan leave-one-city-out(open-loop과 closed-loop), 기본 planner의 실차 주행 두 번 |
| **대표 결과** | Oracle 선택으로 줄어드는 offset은 0.9 m. Joint replay는 fleet 평균 lateral offset을 12.4 m에서 6.9 m로 낮추고 forgetting은 약 1 m. Open-loop 결과뿐입니다 |
| **코드** | github.com/tlab-wide/RouteOrAdapt에 가중치, 장면 분할, 평가 pipeline, 장면별 결과를 공개합니다. 지도는 비공개입니다 |

## 왜 이 논문인가

학습한 planner를 새 장소로 옮기는 팀이라면 누구나 이 문제를 만납니다. Planner는 캠퍼스 A와 교외 B에서 학습했는데 내일은 공원 C에서 달려야 합니다. 장소마다 모델을 하나씩 모아 두고 알맞은 모델을 골라 주는 장치를 만들어야 할까요, 아니면 새 장소에서 데이터를 조금 모아 모델을 갱신해야 할까요?

이 논문에는 흔치 않은 점이 두 가지 있습니다. 일본의 실제 장소들에서 학습한 Autoware 기반 스택으로 실험했고, 대부분 부정적인 결과를 꼼꼼한 통계와 함께 보고합니다. 무언가를 만들기 전에 "이걸 만들 가치가 있는가?"를 어떻게 따져 볼지, 그리고 멀쩡해 보이는 지표가 어떻게 사람을 속이는지 배우기에 좋은 사례입니다.

## 먼저 알아둘 것

- **Diffusion planner와 reward fine-tuning.** Diffusion planner는 무작위 노이즈에서 출발해 노이즈를 한 단계씩 걷어 내며 trajectory를 만들어 냅니다. 먼저 주행 데이터를 재현하도록 학습합니다. 이 논문에서는 그 뒤에 사람이 설계한 reward (보상)를 최대화하도록 fine-tuning합니다. Sampler를 결정적이고 미분 가능하게 만들어, 최종 trajectory의 reward에서 나온 gradient가 모든 denoising step을 거슬러 가중치까지 흐르게 합니다. 논문은 이를 reward back-propagation이라고 부릅니다.
- **LoRA adapter.** 고정한 network 위에 얹는 작은 low-rank 가중치 보정입니다. 가중치 행렬이 W₀인 layer가 W₀ + B·A가 되고, A와 B는 행 또는 열이 r개뿐인 얇은 행렬입니다(r이 rank입니다). 학습 비용이 적고, 기본 모델을 건드리지 않은 채 켜고 끄거나 다른 adapter로 바꿔 끼울 수 있습니다.
- **ODD, routing, adaptation.** ODD (operational design domain, 운행 설계 영역)는 주행 시스템이 설계되고 검증된 지역과 조건을 말합니다. 이 논문에서 ODD는 캠퍼스 하나, 교외 지역 하나 같은 장소를 뜻합니다. Routing(expert 선택)은 가중치를 모두 그대로 두고, 실행 시점에 **어느** expert의 출력을 쓸지만 정합니다. Adaptation은 가중치를 바꿉니다. Routing은 학습이 필요 없지만 이미 있는 expert 중 가장 좋은 것보다 나아질 수는 없습니다.
- **Forgetting과 replay.** Network를 새 데이터만으로 fine-tuning하면 예전 데이터에서의 성능이 떨어집니다. Replay는 이를 막으려고 fine-tuning batch에 예전 학습 장면을 섞어 넣는 방법입니다.
- **Open-loop과 closed-loop.** Open-loop 평가는 계획한 trajectory 하나를 채점합니다. Closed-loop 평가는 planner가 시뮬레이터 안에서 직접 주행하게 하므로, planner의 오차가 그다음에 보게 될 장면을 바꿉니다. 한쪽에서 좋아진 planner가 다른 쪽에서는 나빠질 수 있습니다.

## 문제

Planner에는 **공유** LoRA adapter 하나와 **ODD별 expert** adapter 네 개가 있습니다. Expert는 학습한 장소마다 하나씩이고, 장소는 ODD-Hongo(도쿄대 혼고 캠퍼스), ODD-Kashiwa(교외), ODD-Shalun(통제된 시험장), ODD-Nagoya(나고야대 캠퍼스)입니다. 장소별로 나눈 구조 덕분에 한 지역만 따로 갱신하거나 되돌릴 수 있습니다.

이 planner를 학습에 쓰지 않은 지도 세 곳에 배치합니다. 모두 아이치현에 있고 ODD-Nagoya에서 11–17 km 떨어져 있습니다.

![Figure 14. 학습에 쓰지 않은 지도 세 곳. Knowledge Hub(연구 캠퍼스의 순환로)와 Ishiodai(교외 주택가)에는 모든 학습 장소와 마찬가지로 서로 반대 방향인 차선이 쌍으로 있습니다. Morikoro(개방형 공원)는 구불구불한 단일 경로가 얽혀 있고 마주 보는 차선 쌍이 없으며, planner가 가장 크게 실패하는 곳입니다. 지도마다 축척이 다르다는 점에 유의하세요. (논문 그림)](fig3.jpg)

| 새 장소에서의 선택지 | 필요한 것 | 따져 볼 질문 |
|---|---|---|
| Routing: 장면마다 expert 네 개 중 하나를 고름 | 학습 없이 selector만 | 기존 expert 중에 이곳에서 충분히 좋은 것이 있는가? |
| Mixing: expert들의 가중치를 평균함 | 학습 없음 | 네 장소를 섞으면 다섯 번째 장소와 비슷해지는가? |
| Adaptation: adapter를 fine-tuning함 | 약간의 데이터 또는 augmentation, 몇 분의 학습 | 예전 장소를 잊어버리지 않는가? |

**지표.** Plan 하나는 10 Hz로 8 s 길이, 즉 점 (x_t, y_t) 80개이고, 출발 lanelet에 정렬한 ego 좌표계에서 표현합니다. 뒤에 나오는 모든 수치는 다음 두 식으로 정의됩니다.

```
o(τ) = t에 대한 최댓값 |y_t|                              plan 하나의 lateral offset
ō    = (1/3) · Σ (지도) · (그 지도의 장면들에 대한 o의 평균)       fleet 평균
```

Lateral offset은 plan 위에서 옆 방향 좌표의 절댓값이 가장 큰 값입니다. Fleet 평균은 지도마다 장면 수가 달라도 세 지도를 같은 비중으로 평균합니다. 간단한 예를 들면(우리가 든 예입니다), 세 지도의 평균이 4.5, 4.8, 31.9 m일 때 fleet 평균은 (4.5 + 4.8 + 31.9) / 3 = 13.7 m입니다. 논문에 나오는 static default의 값이 바로 이것입니다. 나쁜 지도 하나가 전체를 좌우합니다.

이 지표가 무엇을 재는지 기억해 두어야 합니다. **출발 시점의** 차선 축을 기준으로 옆으로 얼마나 벗어났는지를 재는 것이고, 경로 중심선이나 사람이 운전한 trajectory까지의 거리가 아닙니다.

## 핵심 아이디어

**Selector를 만들기 전에 개선 여지부터 잽니다.** Oracle에게 물어봅니다. 장면마다 offset이 가장 작은 expert의 trajectory를 항상 골랐다면 기본 설정보다 얼마나 좋아졌을까요?

```
H_oracle = 장면들에 대한 평균 [ o(static default) − expert들 중 최소 o(expert) ]
```

풀어 말하면 장면별로 완벽하게 고르는 selector가 평균적으로 줄여 주는 offset입니다. 이 값이 작다면 후보 네 개 안에서만 고르는 어떤 router도 큰 도움이 되지 않으므로, 모델 자체를 바꾸는 데 노력을 들여야 합니다. 논문은 이 상한이 적용되는 범위를 분명히 해 둡니다. Trajectory 네 개 중에서 고르는 방법에 대한 상한이고, 가중치를 섞거나 fine-tuning하는 방법에는 적용되지 않습니다.

**비유.** 네 도시의 지도를 갖고 있는데 다섯 번째 도시에 도착했습니다. 정답을 아는 사람이 길마다 네 지도 중 가장 나은 것을 골라 줘도 여전히 길을 잃는다면, 지도를 더 똑똑하게 고르는 방법을 연구해 봐야 헛수고입니다. 새 도시의 지도를 조금이라도 직접 그려야 합니다.

| | Routing | Adaptation (joint replay) |
|---|---|---|
| 바뀌는 것 | 어느 후보를 쓸지 | Adapter 가중치 |
| 새 지역 데이터 | 없음 | 장면 20개(지도와 경로만, 주행 기록 없음) |
| 이 논문에서의 최선 | −0.9 m (oracle) | 12.4 m → 6.9 m |
| 위험 | 잘못 고르는 selector는 없는 것보다 나쁩니다 | 예전 장면을 replay하지 않으면 예전 장소를 잊습니다 |

## 작동 방식

```flow
1. 후보 네 개 생성 | 기본 diffusion planner에 공유 adapter를 켜고 expert 네 개를 차례로 붙여 실행합니다.
2. Routing 시도 | Selector 여덟 가지가 후보 네 개 중에서 고릅니다. 각각을 static default, 장면별 oracle과 비교합니다.
3. Mixing 시도 | 배치 위치까지의 지리적 거리에 따라 expert 가중치를 평균합니다.
4. Target 데이터 없이 보정 | 회전, 변형, 경계 제거를 적용한 학습 장면으로 공유 adapter만 fine-tuning합니다.
5. Target 장면 20개로 adaptation | 새 지역 장면 20개와 replay할 학습 장면 200개로 adapter 전체를 fine-tuning합니다.
6. 함정 점검 | Trajectory 진단, nuPlan closed-loop, 실차 주행 두 번으로 확인합니다.
```

![Figure 1. Autoware의 Generator–Selector 구조로 본 실험 설정. 왼쪽: 장면 관측. 가운데: generator, 즉 공유 module과 ODD별 expert 네 개를 가진 기본 diffusion planner가 후보 trajectory K = 4개를 냅니다. 오른쪽: selector가 routing 방식 여덟 가지 또는 static default(진한 파랑)로 하나를 고르고, Safety Gate가 강제 제한을 검사합니다. 아래: 고르는 대신 generator의 가중치를 바꾸는 세 가지 방법입니다. (논문 그림)](fig1.jpg)

Figure 1은 논문 전체의 지도입니다. 1–2단계는 윗줄(생성한 뒤 선택)에 해당합니다. 3–5단계는 아래쪽의 번호 붙은 상자 세 개입니다. 고르는 방법이 아니라 generator를 바꾸는 방법입니다.

### 1단계: 후보 네 개 생성

**기본 planner**는 파라미터가 1,450만 개인 Diffusion-Planner 모델이고, encoder(740만)와 DiT decoder(710만)로 이루어집니다. 전부 고정합니다.

**Adapter**는 decoder의 MLP linear layer(16개)에만 붙이는 LoRA입니다. Attention과 normalization layer는 건드리지 않습니다.

| Module | Rank | 학습되는 파라미터 수 |
|---|---|---|
| 공유 adapter | 4 | 78,368 |
| Expert adapter 네 개 | 각각 8 | 모두 합쳐 626,944 |
| Adapter 전체 | | 705,312, 모델의 약 4.6% |

LoRA가 왜 작은지 숫자로 봅시다. 512 × 512 layer(우리가 예로 든 크기입니다)에는 가중치가 262,144개 있습니다. Rank 4의 보정 B·A에는 4 × 512 + 512 × 4 = 4,096개만 있으면 됩니다.

**Sampling.** Trajectory는 2차 denoising step 10번짜리 DPM-Solver++로 만듭니다. 이 sampler는 결정적이고 처음부터 끝까지 미분 가능합니다. 5단계가 이 성질에 기대고 있습니다.

**후보 네 개.** 장면마다 공유 adapter를 켠 채 expert를 하나씩 바꿔 가며 붙여 trajectory K = 4개를 얻습니다.

**Static default.** 지리적으로 가장 가까운 학습 장소의 expert를 항상 쓰는 설정입니다. 세 지도 모두에서 가장 가까운 곳이 ODD-Nagoya이고, 공교롭게도 ODD-Nagoya는 세 지도에서 단일 expert로서도 가장 좋습니다. 모든 비교의 기준이 이 설정입니다.

**Safety Gate**는 selector 뒤에서 lateral offset, 제동 거리, 전진 거리의 강제 제한을 어기는 trajectory를 걸러 냅니다. 논문의 수치는 모두 이 gate를 거치기 전에 잰 값입니다.

### 2단계: Routing 시도

**먼저 oracle.** Pool A의 장면 24개에서 장면 평균 offset은 static default가 16.04 m, oracle이 15.15 m입니다. 개선 여지는 0.9 m입니다(p = 0.012). 더 큰 104개 장면 pool에서는 1.34 m(bootstrap 구간 0.7–2.2 m), Pool B에서는 1.1 ± 0.5 m입니다. Selector를 하나도 만들기 전에 상한이 이미 정해진 셈입니다. 16 m 중 약 1 m입니다.

**그다음 routing 방식 여덟 가지.** 어떤 신호를 쓰는지에 따라 묶으면 다음과 같습니다.

| 신호 | 방식 | 고르는 방법 |
|---|---|---|
| 장면 특징 | Scene-conditioned MLP | 차선 수, 곡률, 차선 길이, 차선이 퍼진 정도, 주변 차량 속도, 경로 차선 수, ego state를 입력으로 받는 hidden layer 2개짜리 network |
| 기하 | Lane-following | 가장 가까운 경로 차선 중심선에 가장 가까운 후보 |
| 일치도 | Self-consistency (기본형과 정규화형) | Sample 5개가 서로 가장 잘 일치하는(평균 쌍별 거리가 가장 작은) expert |
| 보정된 불확실성 | Conformal corridor | 학습 장면으로 보정한 split-conformal 점수. 확신이 없으면 판단을 보류하고 weight mixing으로 넘어갑니다 |
| Loss | Denoising-loss | Diffusion denoising loss가 가장 낮은 expert |
| Reward | Reward-supervised gate, reward-as-scorer | 실제 offset으로 학습한 gate, 또는 planner의 학습용 reward 자체 |

**방식마다 실패하는 이유** (부록 M, K).

| 방식 | 처음 보는 지도에서 생기는 문제 |
|---|---|
| Scene-conditioned MLP | 학습 장소 네 곳을 구분하는 검증 정확도는 100%인데, Ishiodai 장면 10개 중 9개와 Morikoro 장면 10개 중 5개를 ODD-Hongo로 보냅니다 |
| Self-consistency | 작고 소극적인 trajectory일수록 일치도가 높게 나와서 사실상 공유 module만 쓰는 결과가 됩니다 |
| Denoising-loss | 실제 offset과의 순위 상관이 0.172(Kendall τ)이고, 저자들이 미리 정해 둔 기준 0.2에 못 미칩니다 |
| Conformal corridor | 임계값 T = 5 m에서는 모든 장면에서 판단을 보류하고, T = 15 m에서는 3단계의 weight mixing과 같아집니다 |
| Reward-supervised gate | Seed 50개에서 가중치의 0.967을 ODD-Nagoya에 줍니다. Static default를 다시 배운 것입니다 |
| Reward-as-scorer | 장면 24개 중 20개에서 ODD-Shalun을 고릅니다. Oracle과 일치하는 비율이 0.125로, 무작위로 고를 때(0.25)의 절반입니다 |

**가장 좋은 expert를 예측할 수는 있을까요?** 저자들은 사람이 설계한 장면 특징 8개 또는 planner의 256차원 encoder embedding으로 oracle의 선택을 맞히는 간단한 분류기(logistic regression, k-NN, SVM)를 학습했습니다. 결과는 가장 흔한 답을 항상 찍는 것과 정확히 같은 정확도입니다. 장면 24개에서 0.667, 104개에서 0.625입니다. 특징을 늘리면 더 나빠집니다. 특징 38개를 쓰면 학습 장소는 완벽하게 구분하지만, 처음 보는 지도에서의 routing 정확도는 0.375에서 0.250으로 떨어집니다. 무작위와 같은 수준입니다.

Conformal 방식에는 문제가 하나 더 있습니다. Conformal prediction은 보정 데이터와 테스트 데이터가 exchangeable하다고(같은 방식으로 뽑혔다고) 가정합니다. Residual에 대한 permutation 검정은 이 가정을 기각합니다(p = 0.0035). 새 지역의 평균 residual이 보정용 평균 residual과 18.15 m 차이 납니다.

### 3단계: Mixing 시도

3, 4, 5단계는 가중치를 바꾸는 세 가지 방법이고, Figure 2에 A, B, C로 나란히 그려져 있습니다.

![Figure 2. 가중치를 바꾸는 세 가지 방법. (A) Geographic mixing: 지구 위에서 배치 위치까지의 거리에 따라 각 expert의 가중치에 비중을 줍니다. (B) Shared-adapter repair: 학습 장면을 회전하거나 휘거나 차선 경계 하나를 지운 뒤 공유 module만 fine-tuning합니다. (C) Joint replay: 학습 장면 200개와 target 지역 장면 20개를 섞은 batch로 공유 module과 expert를 함께 fine-tuning합니다. (논문 그림)](fig4.jpg)

Expert 하나를 고르는 것이 소용없다면 섞는 것은 어떨까요(A). 병합된 expert 가중치 W_d 네 개를 차의 위치에 따라 정해지는 계수로 평균합니다.

```
W(ℓ) = Σ_d α_d(ℓ) · W_d,        α_d(ℓ) = exp(−dist(ℓ, μ_d) / τ)  /  Σ_j exp(−dist(ℓ, μ_j) / τ)
```

ℓ은 배치 위치의 GPS 좌표, μ_d는 학습 장소 d의 중심, dist는 대권 거리, τ는 km 단위의 temperature입니다. 음의 거리에 softmax를 적용한 것이어서 가까운 장소일수록 계수가 큽니다. τ가 작으면 가장 가까운 장소에 가중치가 전부 몰리고, τ가 아주 크면 고르게 섞입니다. 논문은 이를 vMF mixture라고 부르고 τ = 1, 10, 50, 200 km를 시험합니다.

숫자로 따라가 봅시다. 거리는 논문의 가중치가 대략 재현되도록 우리가 고른 어림값이고 논문에 나온 값이 아닙니다. Nagoya 15 km, Hongo 245 km, Kashiwa 265 km, Shalun 2,000 km, τ = 200 km입니다.

| 장소 | exp(−dist / τ) | α |
|---|---|---|
| ODD-Nagoya | exp(−0.075) = 0.928 | 0.62 |
| ODD-Hongo | exp(−1.225) = 0.294 | 0.20 |
| ODD-Kashiwa | exp(−1.325) = 0.266 | 0.18 |
| ODD-Shalun | exp(−10) ≈ 0.00005 | 0.00 |

논문에 나온 Morikoro의 τ = 200 km 가중치는 Hongo, Kashiwa, Shalun, Nagoya 순으로 (0.20, 0.18, 0.00, 0.62)입니다. τ가 1, 10, 50 km일 때는 ODD-Nagoya에 가중치가 전부 몰리므로 static default와 같습니다.

**결과.** τ = 200 km의 mixture는 Knowledge Hub(4.51 m → 4.02 m)와 Ishiodai(4.82 → 4.63)에서 조금 낫고 Morikoro(31.9 → 38.9)에서는 나쁩니다. Fleet 평균은 15.86 m이고 static default는 13.74 m입니다.

부록은 가중치 평균의 다른 변형들도 모두 확인합니다. 아래 표는 static default가 17.86 m로 나오는 다른 평가 slice의 값입니다.

| 가중치 평균 방식 | Fleet 평균 (m) | 비고 |
|---|---|---|
| 가장 좋은 단일 expert (ODD-Nagoya) | 17.86 | 기준 |
| Greedy soup | 17.86 | 추가 후보를 모두 거부해서 ODD-Nagoya 하나만 남습니다 |
| 네 개의 uniform 평균 | 21.81 | |
| TIES-Merging (20% / 50% 유지) | 22.51 / 22.37 | Expert들의 가중치 변화가 거의 직교합니다(평균 cosine 0.065). 그래서 해결할 부호 충돌 자체가 거의 없습니다 |
| Target 장면 20개로 학습한 계수 | 22.82 | ODD-Shalun에 0.70을 줍니다 |

Expert 네 개의 convex hull 안에서는 가장 좋은 단일 expert를 이기는 점을 찾지 못했습니다.

### 4단계: Target 데이터 없이 보정

다음 방법은 가중치를 바꾸지만 새 지역의 데이터는 여전히 쓰지 않습니다. 공유 adapter만 500 step(약 4분) 동안 학습 때와 같은 reward로 fine-tuning합니다. 데이터는 학습 장면 200개(장소당 50개)에 세 가지 변형을 적용한 것입니다(Figure 2의 B).

- **회전.** Lanelet마다 최대 ±45° 범위의 무작위 각도로 돌립니다.
- **휘기.** 중심선을 3차 Bezier 곡선으로 최대 ±3 m 휩니다.
- **경계 제거.** 확률 0.5로 두 차선 경계 중 하나를 지웁니다.

왜 이 세 가지일까요? 학습 장소의 차선은 곧고, 쌍을 이루며, 양쪽 경계가 다 있습니다. 공원에는 구불구불한 단일 경로가 있습니다. 이 변형들은 학습 장소에 없던 차선 방향, 곡률, 경계 배치를 공유 module에 보여 줍니다.

| 설정 | Knowledge Hub / Ishiodai / Morikoro (m) |
|---|---|
| Static default (원래 공유 module + ODD-Nagoya) | 4.51 / 4.82 / 31.88 |
| 공유 module만, 원래 것 | 14.3 / 7.7 / 46.3 |
| 공유 module만, 보정한 것 | 6.0 / 6.1 / 21.4 |
| 보정한 공유 module + ODD-Kashiwa | 7.9 / 7.8 / 11.1 |
| 보정한 공유 module + ODD-Shalun | 6.0 / 5.8 / 18.3 |
| 보정한 공유 module + ODD-Nagoya | 11.0 / 9.5 / 12.2 |
| 보정한 공유 module + ODD-Hongo | 24.5 / 17.6 / 50.3 |

보정한 공유 module만 써도 Morikoro의 offset이 원래 공유 module의 절반 아래로 줄어듭니다(46.3 → 21.4 m). 여기에 ODD-Kashiwa expert를 붙이면 Morikoro에서 11.1 m가 되고, static default는 31.9 m입니다. 대가도 있습니다. "평범한" 두 지도에서는 이 조합이 static default보다 약 3 m 나쁩니다. Figure 3(b)의 fleet 평균 8.91 m는 이 행의 값과 맞습니다(우리가 계산해 본 결과입니다).

Seed 세 개로 한 ablation에서는 변형을 하나씩 뺍니다. 회전을 빼면 Morikoro가 33.1 ± 7.2 m로 되돌아가고, 휘기를 빼면 26.3 ± 4.7 m, 경계 제거를 빼면 28.1 ± 14.0 m입니다. 회전의 영향이 가장 큽니다. 저자들은 경계 제거는 빼도 손해가 없다고 했던 이전의 단일 seed 결과를 철회합니다.

### 5단계: Target 장면 20개로 adaptation

**Joint replay**(Figure 2의 C)는 새 장면과 예전 장면을 섞어 adapter 전체(공유 module과 expert 네 개)를 fine-tuning합니다. 목적 함수는 다음과 같습니다.

```
θ에 대해 최대화:   Σ (D_src ∪ D_tgt의 장면 x)   R_c(x)( τ_θ(x) ; x )
```

θ는 adapter 가중치입니다. D_tgt는 Ishiodai의 장면 20개, D_src는 학습 장면 200개(장소당 50개)이고 비율은 10:1로 고정합니다. τ_θ(x)는 planner가 미분 가능한 sampler를 거쳐 장면 x에 대해 만들어 낸 trajectory이고, R_c(x)는 그 장면의 ODD에 해당하는 가중치를 쓴 reward입니다. 말로 풀면, planner가 스스로 생성한 trajectory의 reward가 새 장면과 예전 장면에서 동시에 높아지도록 adapter를 민다는 뜻입니다.

**Reward**는 trajectory, 지도, 경로에만 의존하는 항 10개의 가중합입니다. 기본 가중치는 다음과 같습니다.

| 항 | 가중치 | 항 | 가중치 |
|---|---|---|---|
| Progress (200 m에서 clamp) | 2.0 | Stop bias | 1.0 |
| Route deviation | 2.0 | Lateral acceleration | 1.0 |
| Curvature | 3.0 | Collision | 4.0 |
| Comfort | 0.5 | RSS obstacle | 1.5 |
| Heading error | 1.0 | RSS route | 0.5 |

이 reward는 장면의 지도와 경로만 있으면 계산할 수 있으므로 새 지역에서 **주행 기록을 모을 필요가 없습니다.** "장면 20개"가 싼 이유가 여기에 있습니다. 기록된 주행이 아니라 지도 위의 출발 lanelet이기 때문입니다.

**어느 adapter가 켜지는가.** 학습 장면은 공유 adapter와 그 장소의 expert를 함께 씁니다. Target 장면은 공유 adapter만 쓰고 reward 가중치는 ODD-Nagoya의 것을 씁니다. 그래서 새 지역의 신호는 공유 module을 통해 들어갑니다.

**학습 설정.** AdamW, learning rate 5 × 10⁻⁵, 장면 4개에 걸친 gradient accumulation, gradient clipping 1.0, 500 step이고, 소비자용 GPU 한 장에서 약 5분이 걸립니다. 처음 보는 지도에 맞춰 튜닝한 hyperparameter는 없습니다. (부록의 한 표는 이 학습의 학습 파라미터 수를 862,048개로, 다른 표는 adapter 전체를 705,312개로 적고 있습니다. 차이에 대한 설명은 없습니다.)

**왜 replay를 할까요?** 결과 절의 baseline 비교가 답해 줍니다. Target 장면 20개만으로 fine-tuning해도 target offset은 똑같이 잘 내려가지만, 예전 장소 네 곳의 offset이 합쳐서 17–38 m 늘어납니다. Replay하는 장면 200개가 모든 batch에서 예전 동작을 붙들어 줍니다.

### 6단계: 함정 점검

낮은 offset은 잘못된 이유로도 쉽게 얻을 수 있습니다. 그래서 저자들은 점검 항목을 더합니다.

**퇴화를 잡아내는 진단 두 가지.**

- σ²_K: 같은 장면에서 뽑은 sample K개 사이의 분산입니다. 이 값이 몇 자릿수씩 떨어지면 planner가 다양성을 잃은 것입니다.
- Cross-scene L2: **서로 다른** 장면의 trajectory 사이 평균 거리이고, 각 trajectory는 자기 출발점으로 옮겨 놓고 잽니다. 장면이 다르면 trajectory도 달라야 하므로 정상적인 모델은 105–150 m가 나옵니다. 값이 작으면 planner가 무엇을 보든 같은 모양을 내놓는다는 뜻입니다.

여기에 8 s 동안의 전진 거리를 함께 봅니다. 거의 움직이지 않는 차는 lateral offset이 아주 작게 나옵니다.

**공개 benchmark.** 같은 실험을 nuPlan에서 leave-one-city-out 방식으로 다시 구성하고, open-loop과 reactive closed-loop simulator 양쪽에서 채점합니다.

**실차.** Reward로 학습한 adapter를 붙인 기본 planner로 ODD-Kashiwa 코스를 두 번 주행합니다. 차량은 PIX Moving Pixkit 3.0입니다.

![Figure 9. 시험 차량 PIX Moving Pixkit 3.0. 전기 구동 drive-by-wire 섀시이고, 3 kW in-wheel motor 네 개와 4륜 조향을 갖추고 있으며, 소프트웨어 제한 속도는 40 km/h입니다. (논문 그림)](fig8.jpg)

## 예시로 따라가기

**1부. Oracle headroom의 의미.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 장면 세 개, expert 네 개이고 값은 lateral offset(m)입니다. Static default는 expert D입니다.

| 장면 | A | B | C | D (기본) | Oracle의 선택 |
|---|---|---|---|---|---|
| 1 | 9 | 7 | 12 | 5 | D: 5 |
| 2 | 6 | 8 | 10 | 7 | A: 6 |
| 3 | 30 | 35 | 40 | 28 | D: 28 |

기본 설정의 평균은 (5 + 7 + 28) / 3 = 13.3 m이고 oracle의 평균은 (5 + 6 + 28) / 3 = 13.0 m입니다. 개선 여지는 0.3 m입니다. 문제는 장면 3인데, 이 장면은 **어떤** expert도 제대로 처리하지 못합니다. Router가 할 수 있는 일은 나쁜 답 네 개 사이를 오가는 것뿐입니다. 논문이 실제 지도에서 발견한 양상이 바로 이것입니다.

**2부. 공원 지도 Morikoro를 따라가 보기.** 아래는 논문의 수치입니다.

| 단계 | 시도한 것 | Morikoro의 lateral offset |
|---|---|---|
| 0 | Static default (ODD-Nagoya expert) | 31.9 m |
| 1 | 가장 나아 보이던 router인 conformal corridor (T = 15 m) | 38.9 m |
| 2 | Scene-conditioned MLP router | 63.3 m |
| 3 | Geographic weight mixing (τ = 200 km) | 38.9 m |
| 4 | Shared-adapter repair + ODD-Kashiwa expert, target 데이터 없음 | 11.1 m |
| 5 | Joint replay, checkpoint 하나 (부록 Table 5) | 7.78 m |

단계 1–3은 expert 네 개가 이미 아는 것을 다시 활용하는 방법인데, 하나같이 아무것도 하지 않은 것보다 나쁩니다. 특히 MLP router의 실패에서 배울 점이 있습니다. 이 router는 학습 장소 네 곳을 완벽하게 구분하지만, Morikoro 장면의 절반을 엉뚱한 expert인 ODD-Hongo로 보냅니다. 단계 4에서는 공유 module에 회전된 차선과 굽은 차선을 가르치고, 공원 장면을 하나도 쓰지 않았는데 offset이 3분의 2 가까이 줄어듭니다. 단계 5는 여기서 더 내려갑니다. 다만 joint replay가 쓴 target 장면 20개는 Morikoro가 아니라 Ishiodai의 것입니다.

1번과 3번 행의 숫자가 같은 데는 이유가 있습니다. T = 15 m에서 conformal corridor는 weight mixing으로 넘어가므로 3번 행과 **같은 방법**이 됩니다.

## 결과

**실험 구성.** Pool A는 학습에 쓰지 않은 장면 24개이고(부록을 바탕으로 세어 보면 Knowledge Hub 4개, Ishiodai와 Morikoro 각 10개입니다) routing, mixing, repair 평가에 씁니다. Pool B는 fine-tuning 평가용입니다. 학습 seed마다 그 seed의 학습에 쓰지 않은 lanelet의 장면으로 구성합니다. 두 pool의 결과는 서로 직접 비교할 수 없습니다. Knowledge Hub에는 도로 lanelet이 네 개뿐이어서 학습 장면을 하나도 내지 않습니다.

**Routing은 도움이 되지 않습니다** (Table 2. Pool A, lateral offset, m).

| 방식 | Knowledge Hub / Ishiodai / Morikoro | Fleet |
|---|---|---|
| **Static default (ODD-Nagoya)** | 4.5 / 4.8 / 31.9 | **13.74** |
| Conformal corridor (T = 15) | 4.0 / 4.6 / 38.9 | 15.86 |
| Lane-following | 6.0 / 7.8 / 41.1 | 18.29 |
| Denoising-loss | 14.0 / 8.1 / 42.9 | 21.67 |
| Self-consistency | 14.3 / 7.7 / 46.3 | 22.76 |
| Self-consistency (정규화형) | 14.3 / 7.7 / 46.3 | 22.76 |
| Scene-conditioned MLP | 4.5 / 9.0 / 63.3 | 25.61 |
| Reward-as-scorer | 13.6 / 9.2 / 56.9 | 26.57 |
| Reward-supervised gate | n/a / n/a / 32.3 | n/a |

Reward-supervised gate는 Morikoro에서만 실행했습니다.

![Figure 3. (a) 학습에 쓰지 않은 세 지도에서 각 routing 방식의 lateral offset(회색 막대). 파란 막대와 세로선이 static default입니다. 회색 막대는 거의 모두 세로선 오른쪽까지 뻗어 있고, 이는 더 나쁘다는 뜻입니다. (b) Pool A에서 가중치를 바꾸는 방법들의 fleet 평균. 공유 module만 쓰면 22.76 m, geographic mixing 15.86 m, static default 13.74 m, shared-adapter repair 8.91 m, joint replay 6.51 m(학습에 쓴 장면 7개 제외)입니다. (논문 그림)](fig2.jpg)

- **Fleet 평균을 개선한 방식은 없습니다.** 여섯 가지는 유의하게 나쁘고(paired Wilcoxon, p ≤ 0.012, Holm 보정 후에도 유의), 유의하게 좋은 것은 하나도 없습니다.
- **Oracle이 줄이는 offset은 0.9 m입니다.** 더 큰 104개 장면 pool에서는 1.3 m, Pool B에서는 1.1 m입니다. 비교하자면 joint replay는 Pool A에서 9.1 m를 줄이고, 학습에 쓰지 않은 17개 장면만 보면 12.7 m를 줄입니다(p = 0.0008).
- **어느 expert가 가장 좋을지는 예측할 수 없습니다.** 사람이 설계한 장면 특징이나 planner의 encoder embedding으로 학습한 분류기는 항상 다수 class를 찍는 것보다 낫지 않습니다(p ≥ 0.29).
- **Morikoro가 모든 것을 좌우하고, 그 값은 편차가 큽니다.** Static default의 Morikoro 값 31.9 m는 장면 10개에 대한 표준편차가 32.1 m입니다.
- **기본 설정이 통하는 이유는 "가까워서"가 아닙니다.** 추가로 본 두 지역에서는 가장 가까운 expert가 최선이 아니었습니다(아래 표). ODD-Nagoya가 그냥 강한 expert인 것입니다.

| 추가 지역 (부록 R) | 가장 가까운 expert | 가장 좋은 expert | 차이 |
|---|---|---|---|
| ODD-Kashiwa 옆 교외, 장면 30개 | Kashiwa, 12.70 m | Nagoya, 11.33 m | 1.37 m, p = 0.001 |
| ODD-Hongo에 가장 가까운 도심, 장면 10개 | Hongo, 38.62 m | Kashiwa, 8.61 m | 30.0 m, p = 0.084 |

**가중치를 바꾸면 효과가 있습니다** (Table 3. Pool B. Target 장면 20개, 500 step, LoRA rank, learning rate가 모두 같은 조건이고, seed 여덟 개의 평균 ± 표준편차입니다. EWC만 seed 세 개입니다).

| 방법 | Target offset (m) ↓ | Forgetting (m) ↓ |
|---|---|---|
| 공유 module만 | 20.0 ± 2.4 | 0 |
| Static default | 12.4 ± 3.0 | 0 |
| 가장 좋은 고정 expert를 fine-tuning | 4.69 ± 1.90 | +22.6 ± 2.9 |
| Target-only LoRA | 5.34 ± 4.46 | +37.4 ± 11.9 |
| Target-only + L2-SP | 4.04 ± 0.77 | +37.8 ± 13.2 |
| Adapter를 처음부터 학습 | 6.03 ± 2.64 | +17.3 ± 23.4 |
| EWC | 8.20 ± 0.83 | +4.7 ± 1.3 |
| Prioritised replay | 6.78 ± 1.33 | +1.7 ± 0.8 |
| **Joint replay** | 6.91 ± 2.16 | **+0.9 ± 1.4** |

Forgetting은 학습 장소 네 곳에서 늘어난 lateral offset을 모두 더한 값입니다. L2-SP는 가중치가 출발점에서 멀어지는 것에 페널티를 줍니다. EWC (elastic weight consolidation)는 예전 데이터에 중요했던 가중치가 바뀌는 것에 페널티를 줍니다. Prioritised replay는 예전 장면을 균등하지 않게 뽑아 replay합니다.

- **Offset을 낮추는 것은 target 데이터이고, 예전 장소를 지키는 것은 replay입니다.** Target 장면 20개로 학습한 방법은 모두 4–8 m 수준에 도달합니다. Replay나 EWC가 없으면 예전 장소의 offset이 합쳐서 17–38 m 늘고, replay를 쓰면 1 m 정도만 늡니다.
- **Target에서 가장 좋은 방법은 joint replay가 아닙니다.** L2-SP가 4.04 m로 더 낮습니다. 다만 L2-SP는 jerk의 95번째 백분위수가 joint replay보다 27% 높습니다. Joint replay의 장점은 두 지표 사이의 균형입니다.
- **Transfer.** Target 장면 20개는 모두 Ishiodai에서 가져왔으므로, Knowledge Hub와 Morikoro에서의 개선은 학습한 적 없는 지도로의 transfer입니다.

![Figure 6. 세로축은 target 지역 offset(낮을수록 좋음), 가로축은 학습 장소에서의 forgetting(왼쪽일수록 좋음. Route deviation이 늘어난 양의 합으로 측정)입니다. 회색 표시는 단일 expert, weight soup, TIES merging이고 약 18–34 m에 머뭅니다. 속이 빈 주황색 원은 공유 module을 물려받고 target 장면을 5–80개 쓴 joint replay이고, forgetting이 거의 없이 4–8 m입니다. 초록색은 공유 module을 처음부터 학습한 joint replay이고, 4–10 m까지 내려가지만 forgetting이 11–16 m입니다. (논문 그림)](fig6.jpg)

Figure 6은 3단계와 5단계 전체를 그림 한 장에 담습니다. 좋은 자리는 왼쪽 아래이고, 거기에 있는 것은 속이 빈 주황색 원뿐입니다. 일부 표시는 Table 3보다 어려운 평가 slice에서 나온 값이어서, 논문은 본문 수치와 직접 비교할 수 없다고 주의를 줍니다.

**Target 장면은 몇 개가 필요한가** (부록 Table 18. Seed 세 개의 fleet 평균이고, seed마다 자기 held-out slice에서 평가합니다).

| Target 장면 수 n | Fleet 평균 (m) | 학습 장소에서 route deviation 변화의 합 (m) |
|---|---|---|
| 5 | 9.79 ± 5.14 | +5.00 |
| 10 | 10.14 ± 6.62 | −0.33 |
| 20 | 6.17 ± 1.23 | +2.43 |
| 40 | 5.67 ± 1.06 | +0.54 |
| 80 (seed 하나) | 4.44 | +0.23 |

![Figure 4. Target 지역 학습 장면 수 n에 따른 joint replay의 fleet 평균 offset. 주황색은 seed 세 개의 평균 ± 표준편차, 회색 점은 개별 seed, 속이 빈 표시는 n = 80에서의 seed 하나입니다. 파란 선은 static default입니다. 장면이 5개나 10개일 때는 seed에 따라 결과가 크게 달라지고, 20개부터는 편차가 줄어듭니다. (논문 그림)](fig5.jpg)

장면이 5개나 10개일 때는 결과가 운에 달려 있습니다. n = 5에서 seed 하나는 6.76 m가 나오지만 seed 세 개의 평균은 9.79 m입니다. 20개부터는 표준편차가 약 1.2 m로 줄어듭니다. 논문이 20개 이상을 권하는 이유입니다.

**그 밖의 진단** (부록 Table 32, Pool A. 평활화하지 않은 차분으로 계산한 값이어서 행끼리의 비교만 의미가 있습니다).

| 설정 | Offset (m) | Jerk p95 | ±3 m 띠를 벗어난 비율 | 8 s 전진 거리 (m) |
|---|---|---|---|---|
| Static default | 16.04 | 970 | 100% | 163.7 |
| Joint replay | 6.95 | 719 | 100% | 186.9 |
| Joint replay, 공유 module을 처음부터 학습 (rank 4) | 4.35 | 848 | 50% | 178.1 |

Joint replay는 jerk를 26% 낮추고 더 멀리 갑니다. 하지만 rollout은 하나도 빠짐없이 출발 lanelet을 따라 그은 ±3 m 직선 띠를 벗어납니다. 옆으로 크게 벗어나는 문제는 그대로 남아 있습니다.

**저자들이 스스로 밝힌 함정.**

| 설정 (부록 Table 7) | Offset (m) | 8 s 전진 거리 (m) | Cross-scene L2 (m) |
|---|---|---|---|
| Static default | 16.04 | 166.7 | 105.0 |
| Static default + TENT | 3.40 | 174.8 | 10.2 |
| LayerNorm에 붙인 hypernetwork | 5.27 | 12.3 | 73.0 |
| Hypernetwork + TENT | 1.21 | 3.7 | 1.2 |

- **Offset이 낮아도 쓸모없는 trajectory일 수 있습니다.** TENT는 inference 중에 normalization 파라미터를 갱신하는 test-time adaptation 기법이고, 여기서는 sample 사이의 분산을 줄이도록 갱신합니다. 약 3.4 m에 도달하지만, 모든 장면에서 거의 같은 trajectory를 내놓은 결과입니다. Cross-scene 거리가 105 m에서 약 10 m로 줄어듭니다. GPS 위치로 LayerNorm offset을 예측하는 hypernetwork는 5.27 m를 얻지만 8 s 동안 12 m밖에 움직이지 않습니다. 걷는 속도입니다. 저자들은 hypernetwork를 방법으로서는 철회하고 실패 사례로 기록해 둡니다.
- **용량을 키워도 해결되지 않습니다.** Rank-128 LoRA(파라미터 250만 개)를 reward back-propagation으로 held-out 장면에 직접 overfit시켜도 세 지도 모두에서 약 24 m에 머뭅니다. Reward에는 lateral offset이 큰 최댓값들이 있습니다. Reward를 최대화하는 것과 offset을 낮추는 것은 같은 일이 아닙니다.

**nuPlan, 도시 하나를 빼고 학습** (부록 Table 20. Open-loop lateral offset, m, seed 세 개). 나머지 세 도시에서 diffusion loss로 rank-4 공유 LoRA를 500 step fine-tuning합니다. 뺀 도시의 데이터는 쓰지 않습니다.

| 뺀 도시 | 기본 planner | 나머지 세 도시로 fine-tuning |
|---|---|---|
| Boston | 2.17 | 1.63 ± 0.16 |
| Pittsburgh | 4.51 | 3.40 ± 0.37 |
| Las Vegas | 1.86 | 1.34 ± 0.18 |
| Singapore (좌측통행) | 8.64 | 5.60 ± 0.78 |

- **Open-loop은 좋아지고 closed-loop은 나빠집니다.** Open-loop offset은 모든 도시에서 좋아집니다. 그런데 nuPlan의 reactive closed-loop simulator에서는 fine-tuning한 모델이 뺀 도시 네 곳 모두에서 adaptation하지 않은 planner보다 점수가 **낮고**, 세 곳에서는 그 차이가 유의합니다. Singapore에서는 점수가 0.858에서 0.598로, drivable-area compliance가 0.97에서 0.76으로 떨어집니다.

**Reward fine-tuning의 승차감과 안전** (부록 O. ODD-Kashiwa의 검증 장면 500개로 한 별도 연구입니다).

![Figure 7. ODD-Kashiwa 검증 장면 500개 중 comfort 위반(파랑) 또는 strict-safety 위반(주황)이 생긴 장면의 비율. 기본 planner는 0.8%입니다. Reward로 학습한 adapter는 joint replay adapter를 포함해 약 80%입니다. 선호 쌍에 imitation anchor를 더해 학습한 adapter(DPO+L2+SAM)는 0%입니다. Anchor 없는 순수 DPO는 모든 항목을 위반합니다. (논문 그림)](fig7.jpg)

| 모델 | Comfort 위반 | Cut-in 충돌 (script 42개) |
|---|---|---|
| 기본 planner, LoRA 없음 | 0.8% | 17.0% |
| Reward back-prop adapter | 81.4% | 39.8% |
| Reward back-prop, joint replay adapter | 79.8% | 보고되지 않음 |
| Reward back-prop에서 layer 하나의 LoRA를 0으로 | 7.4% | 27.4% |
| DPO + L2 + SAM (선호 쌍) | 0.0% | 18.5% |

![Figure 10. 인위적으로 만든 위험 시나리오(앞으로 끼어드는 차, 빠져나가는 차, 앞에서 급제동하는 차)에서의 충돌률. Script마다 장면 200개입니다. 파랑은 기본 planner입니다. 주황은 reward로 학습한 adapter이고 모든 유형에서 가장 많이 충돌합니다. 초록은 같은 adapter에서 layer 하나의 보정을 0으로 만든 것입니다. 노랑은 선호 쌍으로 학습한 adapter이고 기본 planner와 비슷한 수준입니다. (논문 그림)](fig9.jpg)

- **Reward fine-tuning은 승차감과 안전 여유를 깎습니다.** Figure 7에서 reward로 학습한 adapter는 약 80%의 장면에서 comfort 기준(jerk 5 m/s³ 초과, lateral acceleration 2 m/s² 초과, 속도 변화율 3 m/s² 초과 중 하나)에 걸리고, 기본 planner는 0.8%입니다. Figure 10에서는 cut-in 충돌률이 두 배 넘게 늘어납니다.
- **피해의 대부분은 layer 하나에서 나옵니다.** Decoder의 첫 입력 projection(`preproj.fc1`)의 LoRA 보정만 0으로 만들어도 comfort 위반이 81.4%에서 7.4%로 줄어듭니다. 저자들이 얻은 설계 규칙은 DiT의 입력과 출력 projection을 LoRA 대상에서 빼라는 것입니다.
- **실차에서는** 한 번은 완주했고(107 m) comfort-violation rate가 47.7%였습니다. 같은 날 같은 코스에서 사람 운전자는 37.7%입니다. 다른 한 번은 0.23 m/s 이하로 72 m를 기어가다 멈췄습니다. Joint replay adapter는 실차에서 시험하지 않았습니다.

## 한계

- **새 지도에서의 결과는 open-loop뿐이고**, nuPlan에서는 closed-loop이 나빠졌습니다. 어떤 adaptation이든 주행이 실제로 좋아진다는 것은 이 논문이 보이지 못했고, 저자들도 그렇게 적고 있습니다.
- **지표가 특이합니다.** **출발 시점의** lanelet 축에서 잰 최대 lateral offset은 굽은 도로를 올바르게 따라갈 때도 커집니다. 우리의 해석으로는, 구불구불한 공원 지도에서 offset이 30 m를 넘는 이유와 "낮을수록 좋은 주행"이라고 단정할 수 없는 이유가 적어도 일부는 여기에 있습니다. TENT의 결과가 그 증거입니다.
- **Adaptation에 쓴 학습 신호가 승차감을 해친 바로 그 신호입니다.** Joint replay는 reward back-propagation이고, 부록의 comfort 표에서 joint replay adapter는 ODD-Kashiwa에서 위반율이 79.8%입니다. 본문의 개선과 부록의 경고가 같은 학습 방법에 관한 이야기입니다.
- **평가 규모가 작습니다.** Routing 실험은 장면 24개이고 지도당 lanelet이 4–10개입니다. Target 장면에는 다른 agent가 없어서 충돌이나 time-to-collision 수치가 없습니다.
- **수치가 평가 slice에 따라 달라집니다.** 부록은 같은 지도에서 뽑은 여러 평가 slice를 씁니다. Static default의 Ishiodai 값은 Pool A에서 4.8 m이고 부록 Table 11의 slice에서는 31.6 m입니다. 어느 표끼리 비교할 수 있는지는 논문이 밝혀 두지만, 읽는 사람이 계속 챙겨야 합니다.
- **nuPlan 실험은 joint replay를 시험한 것이 아닙니다.** 이 실험은 다른 도시들에서 diffusion loss로 fine-tuning하고 target 데이터를 쓰지 않습니다. Open-loop에서의 향상이 closed-loop에서 뒤집힐 수 있다는 것을 보여 줄 뿐, joint replay가 closed-loop에서 어떤지는 보여 주지 않습니다.
- **한 가지 구조만 다룹니다.** 결과는 공유 adapter와 expert를 조합한 이 설계에 대한 것입니다. 데이터를 모두 합쳐 학습한 단일 planner는 시험하지 않았습니다.
- **지도는 비공개입니다.** 가중치, 장면 분할, 장면별 결과는 공개합니다.

## 궁금할 만한 질문

**Q. Expert 네 개가 각기 다른 장소에서 학습했는데, 왜 넷 중 최선이 고정된 하나보다 거의 낫지 않나요?**
Expert들이 같은 곳에서 함께 실패하기 때문입니다. 학습 장소와 비슷한 두 지도에서는 기본 설정이 이미 4–5 m여서 더 줄일 것이 별로 없습니다. 공원 지도에서는 넷 다 크게 벗어나므로 그중에서 골라 봐야 나쁜 답 사이를 오갈 뿐입니다. 분류기 결과도 같은 이야기를 다른 쪽에서 해 줍니다. 항상 expert 하나를 찍기만 해도 장면의 3분의 2에서 oracle의 선택과 일치합니다.

**Q. 새 지역에서 주행하지 않고 "장면" 20개를 어떻게 모으나요?**
여기서 장면은 지도 위의 출발 lanelet과 경로입니다. Reward(progress, route deviation, curvature, comfort 등)는 planner가 생성한 trajectory와 지도로 계산하므로 정답 역할을 할 주행 기록이 필요 없습니다. Target 장면에는 다른 차량도 없습니다. 대신 새 지역의 lanelet2 지도가 있어야 하고, 논문은 이 지도를 만드는 비용을 따로 세지 않습니다.

**Q. 장면 20개는 모두 Ishiodai의 것인데 왜 Knowledge Hub와 Morikoro도 좋아지나요?**
논문은 이를 transfer라고 보고할 뿐 원인을 분석하지 않습니다. 우리의 해석은 이렇습니다. Target 장면은 공유 adapter만 켜고 학습하므로 가장 많이 바뀌는 것은 공유 module이고, 공유 module은 모든 지도에서 켜져 있습니다. Shared-adapter repair도 같은 점을 보여 줍니다. Target 데이터 없이 공유 module만 개선해도 Morikoro의 offset이 크게 줄었습니다.

**Q. Lateral offset이 낮다고 주행이 좋은 것이 아니라면 왜 이 지표를 쓰나요?**
지도 위에서 계획한 trajectory 하나만 있으면 계산할 수 있기 때문입니다. 주행 기록도 simulator도 필요 없고, 비공개인 held-out 지도에서 저자들이 쓸 수 있는 것은 그것뿐입니다. 저자들은 이 지표를 1차 선별 도구로 쓰고 점검 항목(전진 거리, jerk, cross-scene 거리, nuPlan closed-loop)을 더합니다. 결론도 "open-loop lateral offset"에 한정해서 내립니다.

**Q. nuPlan에서 open-loop 수치는 좋아졌는데 closed-loop 주행은 왜 나빠졌나요?**
논문은 점수가 떨어졌다는 사실(Singapore에서 0.858 → 0.598)만 보고하고 이유는 설명하지 않습니다. 우리의 해석은 이렇습니다. Closed-loop에서는 작은 편향이 replanning할 때마다 반복되면서 planner가 잘 다루지 못하는 state로 차를 밀어 넣는데, open-loop plan 하나로는 이것이 드러나지 않습니다. Drivable-area compliance가 0.97에서 0.76으로 떨어진 것도 이 설명과 맞습니다.

**Q. 더 똑똑한 router, 예를 들어 큰 vision-language model을 쓰면 결론이 달라질까요?**
이 trajectory 네 개 중에서 고르는 한 달라지지 않습니다. Oracle이 가능한 최선의 selector인데 약 1 m만 줄입니다. 더 똑똑한 시스템이 도움이 되려면 고르는 것 말고 다른 일, 이를테면 가중치를 바꾸는 일을 해야 합니다. 논문이 말하려는 바가 바로 이것입니다.

**Q. 내 planner에 joint replay를 해 보려면 무엇이 필요한가요?**
Sampler가 미분 가능한 planner, 지도와 경로만으로 계산되는 trajectory 단위 reward, decoder에 붙인 LoRA adapter, replay할 예전 장면 200개와 새 장면 약 20개가 필요합니다. 논문의 학습은 소비자용 GPU 한 장에서 5분이 걸립니다. 그리고 결과를 믿기 전에 승차감과 closed-loop 동작을 확인해야 합니다. 그 이유는 이 논문의 부록이 보여 줍니다.

## 실전 관점

**주차 스택에서의 위치.** 한 주차장에서 학습한 sampler를 다른 주차장에 가져갈 때도 같은 질문이 생깁니다. 장소마다 모델을 두고 selector를 붙일 것인가, 현지 장면 몇 개로 빠르게 갱신할 것인가? 방법론의 교훈은 그대로 가져올 수 있습니다. **Selector를 만들기 전에 선택으로 얻을 수 있는 oracle headroom부터 계산해야 합니다.** Committed trajectory distribution planner(IROS 2023) 같은 learned sampling 설계에 유리한 점도 하나 드러납니다. 이 논문에서는 diffusion 모델이 trajectory를 직접 **생성**하므로 지역이 바뀌면 곧바로 나쁜 trajectory가 나오고, 차와 그 trajectory 사이에는 뒤쪽의 Safety Gate밖에 없습니다. "어디를 sampling할지 학습하는" planner에서는 network가 어긋나도 주로 planning 시간이 늘어날 뿐입니다. Planner가 학습과 무관한 sample을 일부 유지하고 모든 edge를 충돌 검사한다는 전제에서 그렇습니다. 이 경우 distribution shift는 안전이 아니라 속도를 떨어뜨립니다.

**실제 차에서 문제가 될 부분.**

- **지표.** 차선 축 기준의 lateral offset은 주차장에서 아무 의미가 없습니다. 지표는 첫 해를 찾는 시간, 성공률, 최종 pose 오차가 되어야 합니다.
- **Reward.** 논문의 reward는 차선을 전제로 합니다(전진 거리, 경로 정렬). 주차용 reward에는 주차 칸의 기하, 기어 변경, 여유 거리가 들어가야 합니다. 그리고 reward fine-tuning이 불편하거나 퇴화한 움직임으로 낮은 수치를 얼마나 쉽게 얻어 내는지는 이 논문의 결과가 스스로 보여 줍니다.
- **Open-loop.** nuPlan 결과는 open-loop에서의 향상이 closed-loop에서 뒤집힐 수 있다는 경고입니다. 어떤 adaptation이든 planner 전체를 돌려 보기 전에는 믿어서는 안 됩니다.

**일주일 안에 해 볼 실험.** 학습 기반 sampler를 주차장 배치 두 곳에서 학습하고 세 번째 배치에서 시험합니다. (a) Query마다 두 모델 중 하나를 고를 때의 oracle headroom과, (b) 세 번째 주차장의 query 20개로 예전 query를 replay하며 fine-tuning했을 때의 향상을 측정합니다. 이때 SLAM 지도와 주차 칸 위치만 사용합니다. 평가는 closed-loop planning 시간과 성공률로 합니다. 이 논문에 빠져 있는 부분입니다.

**논문 아이디어.** "새 주차장을 위한, 지도만 쓰는 학습 기반 sampling 분포 adaptation"을 closed-loop과 실차에서 평가합니다. 이 논문이 마지막에 남긴 질문에 답하는 연구가 되고, network가 아니라 planner가 안전을 책임지는 구조에서 답한다는 점이 다릅니다.

## 용어 정리

- **ODD (operational design domain)**: 주행 시스템이 설계되고 검증된 지역과 조건.
- **LoRA adapter**: 고정한 network에 더하는 작은 low-rank 가중치 보정. 학습과 교체 비용이 적습니다.
- **Routing / expert 선택**: 실행 시점에 장면마다 어느 expert의 출력을 쓸지 고르는 것.
- **Oracle headroom**: 장면별로 완벽하게 고르는 selector가 얻는 향상. 같은 후보 안에서 고르는 모든 selector의 상한입니다.
- **Static default**: 지리적으로 가장 가까운 학습 장소의 expert를 항상 쓰는 설정.
- **Joint replay**: 새 지역 장면에 예전 장면을 섞어(여기서는 20개와 200개) fine-tuning해서 forgetting을 줄이는 방법.
- **Lateral offset**: 8 s 길이의 plan이 출발 lanelet의 축에서 옆으로 가장 멀리 벗어난 거리.
- **Reward back-propagation**: trajectory reward의 gradient를 미분 가능한 sampler를 거슬러 보내 diffusion planner를 fine-tuning하는 방법.
