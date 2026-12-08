> **TL;DR** Planner는 보통 다른 도로 이용자가 "아마 이렇게 움직일 것"이라는 예측에 맞춰 후보 trajectory의 점수를 매깁니다. 그래서 드물게 나타나는 무단횡단 보행자나 신호 위반 차량은 점수에 거의 반영되지 않습니다. 이 논문의 방법 MAD는 점수 계산을 단순 평균 그대로 두고, 평균을 낼 미래 예측의 구성을 바꿉니다. 후보 plan마다 예측 10개를 쓰는데, 2개는 diffusion predictor가 그대로 뽑은 정상 예측이고 8개는 같은 predictor를 그 plan과 충돌하는 쪽으로 유도해 뽑은 예측입니다. 저자들이 직접 만든 nuPlan 위험 시나리오 세 종류에서 closed-loop score 86.6을 얻어 가장 좋은 baseline인 CVaR(83.5)를 앞섰고, worst-case planning처럼 불필요하게 제동하는 문제도 없었습니다.

| 한눈에 보기 | |
|---|---|
| **과제** | 다른 agent가 드물지만 위험한 행동을 할 수 있는 상황에서, 안전하면서도 소극적이지 않은 ego trajectory 고르기 |
| **입력 → 출력** | Scene context(agent 이력, HD map) + 후보 ego plan 집합 → 혼합 기대 비용이 가장 낮은 plan |
| **핵심 아이디어** | Plan의 비용을 혼합 분포로 평균합니다. 20%는 정상 diffusion 예측, 80%는 test time에 그 plan과 부딪치도록 유도한 예측입니다 |
| **실험 환경** | nuPlan closed-loop 시뮬레이터. Single-agent jaywalking, multi-agent jaywalking, red-light violation(저자들이 직접 구성) |
| **대표 결과** | 전체 closed-loop score 86.6. CVaR 83.5, 정상 예측만 쓴 경우 79.5, constant velocity를 쓰는 PDM-Closed 66.2 |
| **코드** | 논문에 언급이 없습니다 |

## 왜 이 논문인가

차가 캠퍼스 도로를 달리고 있고, 보행자 한 명이 연석 옆에 서 있다고 해 봅시다. 평범한 주행 데이터 수천 시간으로 학습한 motion prediction (움직임 예측) 모델은 "거의 확실히 그 자리에 있을 것"이라고 답합니다. Planner는 그 말을 믿고 속도를 유지합니다. 그런데 보행자가 갑자기 뛰어듭니다.

Predictor가 통계를 틀린 것은 아닙니다. 연석 옆에 선 사람은 대부분 그대로 서 있습니다. 문제는 planner가 "드물다"를 "무시해도 된다"로 바꿔 버렸다는 점입니다. 흔한 해결책은 반대쪽으로 너무 멀리 갑니다. 최악의 경우에 맞춰 계획하면 차는 인도에 있는 모든 사람 앞에서 브레이크를 밟습니다.

이 논문은 바로 이 trade-off를 다루는 작고 깔끔한 아이디어이고, 읽을 만한 이유가 두 가지 있습니다. 첫째, diffusion predictor를 **test time에 유도**해서 평소라면 거의 뽑히지 않을 위험한 미래를 만들어 내는 방법을 보여 줍니다. 재학습도, 사고 시나리오 모음도 필요 없습니다. 둘째, 놓치기 쉬운 사실 하나를 분명하게 보여 줍니다. 점수 계산 규칙은 평균처럼 단순하게 두고 **어떤 미래에 대해 평균을 낼지**만 바꿔도 robust해질 수 있다는 것입니다.

## 먼저 알아둘 것

- **예측한 다음 계획합니다.** 흔한 주행 스택은 먼저 다른 agent가 앞으로 몇 초 동안 어디에 있을지 예측합니다. 그다음 후보 ego trajectory들을 그 예측에 대해 cost function(충돌, 진행 거리, 승차감 등)으로 평가하고 비용이 가장 낮은 것을 따라갑니다. 이 과정을 1초에 여러 번 되풀이하는 것이 closed-loop입니다.
- **Expected cost (기대 비용)와 risk measure (위험 척도).** Predictor가 가능한 미래를 여러 개 내놓으면 후보 plan 하나에 비용이 미래 개수만큼 생깁니다. **Expected cost**는 이 비용들의 평균입니다. **Worst case**는 가장 큰 값 하나만 봅니다. **CVaR**(conditional value-at-risk)은 그 중간으로, 비용이 큰 쪽 일부만 평균합니다. 단순 평균보다 높은 점수를 주는 방식을 통틀어 risk-sensitive하다고 합니다.
- **Diffusion model의 inference.** Diffusion model은 순수한 노이즈에서 출발해 노이즈를 조금씩 걷어 냅니다. 단계마다 **denoiser**라는 network가 노이즈 낀 샘플을 보고 깨끗한 샘플을 추측하고, 샘플은 그 추측 쪽으로 조금 이동합니다. 충분히 반복하면 학습한 분포에서 샘플 하나가 나옵니다. 다른 노이즈로 다시 돌리면 다른 샘플이 나옵니다.
- **Score function.** "노이즈 낀 샘플에서 데이터가 있는 쪽"을 가리키는 방향을 score라고 합니다. 수식으로는 log 확률의 gradient입니다. Sampling은 결국 노이즈 수준을 낮추면서 이 score를 따라가는 과정입니다.
- **Guidance.** Sampling이 여러 단계로 이루어지므로 단계마다 원하는 방향으로 조금씩 더 밀어 줄 수 있습니다. 예를 들어 작아졌으면 하는 loss의 gradient를 더합니다. 그러면 모델이 보기에 여전히 그럴듯하면서 우리가 원하는 조건도 만족하는 샘플이 나옵니다. 재학습은 하지 않습니다. 이 논문의 adversarial (적대적) 예측이 정확히 이렇게 만들어집니다.

## 문제

논문은 robust planner를 모두 하나의 식(논문의 식 1)으로 씁니다.

```
y_ego ∈ S 중에서   R_p[C] 를 최소화하는 것을 고른다
제약:   g_i(y_ego) ≤ h_i ,   i = 1 … G

여기서  C = c(y_ego, Y_a) 이고  Y_a 는 p(y_a | s_t) 에서 뽑는다
```

`y_ego`는 후보 ego plan(ego의 미래 trajectory)이고 `S`는 후보 집합입니다. `Y_a`는 다른 agent 전체의 미래이며, predictor `p`가 scene context `s_t`(agent 이력, HD map)를 보고 뽑습니다. `c`는 그 미래에서 plan이 치르는 비용이므로 비용 `C`는 확률 변수입니다. `R_p[C]`는 **risk measure**, 즉 비용의 분포를 숫자 하나로 바꾸는 규칙입니다. `g_i ≤ h_i`는 선택적으로 넣는 안전 제약입니다.

기존 방법은 모두 `R`과 제약을 어떻게 고르느냐의 차이이고, 저마다 약점이 있습니다.

| 접근 | 작동 방식 | 실패하는 지점 |
|---|---|---|
| 단순 expected cost | `R` = 정상 예측에 대한 평균 비용 | 위험한 행동은 학습 데이터에 드물어서 predictor가 확률을 너무 낮게 주고, planner도 그만큼 가볍게 봅니다 |
| Offline adversarial 학습 | 사고 시나리오를 미리 만들어 predictor나 planner를 학습 | 시나리오 집합의 수준을 넘지 못합니다. 만들어 둔 적 없는 adversarial 행동에는 일반화하지 못할 수 있습니다 |
| Risk-sensitive planning (worst case, CVaR, entropic risk) | 평균보다 큰 `R`을 써서 비용이 큰 미래에 가중치를 줌 | 비용이 낮은 정상적인 미래에 가중치를 거의 또는 전혀 주지 않을 수 있어, 차가 지나치게 보수적으로 움직입니다("freezing robot") |
| Safety-constrained planning | 평균은 그대로 두고 "충돌 확률 ≤ 0.1" 같은 hard constraint를 추가 | 제약이 항상 켜져 있고 상황에 맞춰 바뀌지 않습니다. 어떤 장면에서는 너무 엄격하고 어떤 장면에서는 너무 느슨합니다 |

이 모두의 밑에 깔린 문제가 하나 더 있습니다. Predictor의 샘플에 위험한 미래가 거의 또는 전혀 없다면 risk measure가 가중치를 줄 대상이 없습니다. 샘플 10개가 모두 "보행자는 그대로 서 있다"라면 worst case를 취해도 "보행자는 그대로 서 있다"입니다.

## 핵심 아이디어

점수 계산 규칙은 건드리지 않고 샘플을 고칩니다.

MAD(mixed adversarial diffusion predictions)는 risk-neutral한 선택인 `R = expected cost`를 쓰고 제약은 두지 않습니다. 대신 기댓값을 두 분포의 **혼합**에 대해 계산합니다. 두 분포는 모두 같은 diffusion predictor에서 나옵니다.

- **정상 미래**: 학습된 모델에서 그대로 뽑습니다.
- **Adversarial 미래**: 같은 모델에서 뽑되, guidance 항이 가장 가까운 agent를 지금 평가하는 후보 plan 쪽으로 끌어당깁니다.

혼합 가중치 `w_b`가 두 종류의 비중을 정합니다. `w_b = 0.8`이면 미래 10개 중 8개가 adversarial이고 2개가 정상입니다. 두 종류 모두 0이 아닌 고정된 몫을 항상 갖습니다. Risk measure에는 없는 성질입니다.

**비유.** 설계 검토 회의를 떠올려 봅시다. 안건마다 "이 프로젝트는 아마 이렇게 진행될 것"이라는 전망이 있고, 일부러 반대 입장을 맡은 사람이 있습니다. 이 사람의 역할은 **바로 그 안건**이 잘못되는 가장 그럴듯한 시나리오를 만드는 것입니다. 전망만 듣는 위원회는 위험한 안을 통과시킵니다. 반대 의견만 듣는 위원회는 아무것도 통과시키지 못합니다. MAD의 위원회는 둘 다 듣고 반대 의견에 발언 시간의 80%를 줍니다. 반대자가 모든 안건을 공격하므로, 살아남는 안건은 공격하기 어려우면서 전망대로 흘러가도 좋은 안건입니다.

| | 기존 | 이 논문 |
|---|---|---|
| Robust함의 출처 | 비관적인 점수 규칙 또는 hard constraint | 비관적인 **샘플**을 단순 평균으로 평가 |
| Adversarial 행동 | Predictor의 샘플이나 offline 시나리오 집합에 이미 들어 있어야 함 | Diffusion model을 유도해 그 자리에서 생성 |
| Plan별 맞춤 여부 | 아니요. 모든 plan이 같은 예측을 씀 | 예. 후보 plan마다 자기만의 공격자가 생김 |
| 정상 행동의 가중치 | 0까지 떨어질 수 있음(worst case) | `1 − w_b`로 고정 |
| 추가 학습 | Adversarial 데이터로 학습하는 경우가 많음 | 없음. Predictor는 정상 데이터로만 학습 |

## 작동 방식

```flow
1. Predictor 학습 | Diffusion 기반 motion predictor인 MotionDiffuser를 nuPlan의 평범한 주행 장면 약 16만 개로 학습합니다.
2. 후보 plan 제안 | PDM-Closed가 centerline을 고르고 여러 목표 속도와 횡방향 offset으로 IDM policy를 굴려 후보를 만듭니다.
3. 정상 미래 sampling | Guidance 없이 diffusion sampler를 돌려 모든 agent의 joint 미래 2개를 뽑습니다.
4. Adversarial 미래 sampling | 후보 plan마다 그 plan 쪽으로 guidance를 걸어 미래 8개를 뽑습니다(λ = 0.5).
5. 혼합 분포로 평가 | Plan의 PDM-Closed 비용을 미래 10개에 대해 평균합니다.
6. 주행 후 반복 | 비용이 가장 낮은 plan을 실행하고 다음 주기에 다시 계획합니다.
```

![Figure 1. 방법 전체를 한 장에 담은 그림입니다. 왼쪽의 diffusion motion predictor는 같은 scene context에서 두 가지 방식으로 sampling됩니다. Unbiased sampling은 정상 행동(초록)을, 후보 ego plan(왼쪽 아래 회색 상자)까지 입력으로 받는 biased sampling은 adversarial 행동(주황)을 만듭니다. Planner(파랑)는 후보 plan을 두 종류의 예측 모두에 대해 평가해 expected cost를 냅니다. 후보 plan이 두 번 들어간다는 점을 보세요. 한 번은 adversarial 샘플의 표적으로, 한 번은 평가 대상으로 들어갑니다. (논문 그림)](fig1.jpg)

Figure 1은 이 논문의 유일한 그림이고, 기억해야 할 구조적인 요점 하나를 보여 줍니다. 후보 plan이 cost function뿐 아니라 **predictor의 입력**으로도 들어갑니다.

### 1단계: Predictor 학습

Predictor는 multi-agent motion prediction용으로 이미 나와 있는 diffusion model인 MotionDiffuser입니다. Scene context `s_t`가 주어지면 `y_a`, 즉 `A_t`개 agent 전체의 `H` step에 걸친 미래 위치를 한꺼번에(jointly) 출력합니다.

학습에는 표준적인 denoising loss(논문의 식 3)를 씁니다.

```
loss = E [ ‖ D_θ(y_a + ε ; s_t, σ) − y_a ‖² ]
       (s_t, y_a)는 데이터에서,  σ는 노이즈 수준 분포 q(σ)에서,  ε ~ N(0, σ² I)
```

말로 풀면 이렇습니다. 데이터셋에서 실제 미래를 하나 가져와 크기 σ의 Gaussian 노이즈를 더하고, denoiser `D_θ`가 깨끗한 미래를 되돌려 주도록 학습합니다. 여러 노이즈 수준에서 이렇게 학습하면 network는 "거의 순수한 노이즈"부터 "거의 깨끗한 상태"까지 실제 미래가 어떻게 생겼는지 배웁니다.

Denoiser가 있으면 score는 바로 얻을 수 있습니다(식 4).

```
score(y_a ; σ) = ( D_θ(y_a ; s_t, σ) − y_a ) / σ²
```

Score는 노이즈 낀 샘플에서 denoiser가 추측한 깨끗한 값을 향하는 화살표이고, 노이즈 수준으로 크기를 조정한 것입니다. 숫자 하나로 보면, 노이즈 낀 값이 5.0이고 denoiser의 추측이 3.0이며 σ = 2일 때 score는 (3 − 5) / 4 = −0.5입니다. 3이 있는 아래쪽을 가리킵니다.

모델은 nuPlan training set의 약 16만 개 장면으로 학습합니다. 이 데이터는 평범한 주행이므로 모델은 논문이 말하는 "정상 행동의 unbiased 분포"를 배웁니다. 이 점이 뒤에서 중요합니다. Adversarial 샘플의 현실성이 바로 이 모델에서 나오기 때문입니다.

### 2단계: 후보 plan 제안

Planner는 nuPlan에서 state-of-the-art였던 규칙 기반 planner인 PDM-Closed입니다. 따라갈 centerline을 고른 뒤, Intelligent Driver Model(IDM, 고전적인 차간 거리 유지 규칙)을 여러 목표 속도와 centerline 기준 횡방향 offset으로 돌려 정해진 개수의 후보 plan을 만듭니다. 그리고 각 후보를 시뮬레이션해 손으로 설계한 cost function으로 점수를 매깁니다. 이 cost function은 충돌, time to collision, 진행 거리, 승차감, 제한 속도, 주행 가능 영역 이탈 여부를 봅니다.

(배경 지식이며 이 논문에 나오는 내용은 아닙니다. 원래 PDM-Closed 논문은 목표 속도 5개 × 횡방향 offset 3개로 후보 15개를 씁니다. 이 논문은 "정해진 개수"라고만 적었습니다.)

원래 PDM-Closed는 다른 agent를 모두 constant velocity로 예측합니다. Agent마다 미래가 정확히 하나뿐이고 "다른 일이 일어날 수도 있다"는 개념이 없습니다. 실험의 CV baseline이 바로 이 버전입니다. MAD는 예측 부분과, 여러 예측에 대한 비용을 합치는 방식만 바꿉니다. 후보 생성과 cost function은 그대로입니다.

### 3단계: 정상 미래 sampling

미래 하나를 뽑으려면 노이즈에서 출발해 논문의 식 2를 노이즈 수준 `K`부터 0까지 적분합니다.

```
dy_a(k) = − σ'(k) · σ(k) · score(y_a ; σ(k)) dk ,      σ(k) = k
```

`k`는 denoising 과정의 "시간"이고 `σ(k)`는 그 시점의 노이즈 수준입니다. 논문은 `σ(k) = k`로 두므로 `σ'(k) = 1`입니다. 출발점 `y_a(K)`는 표준편차 `σ_max`가 큰 Gaussian에서 뽑습니다. 이 ODE는 Heun의 2차 방법으로 풉니다. 지금의 기울기로 한 걸음 가 보고, 도착한 곳의 기울기를 확인한 뒤, 두 기울기의 평균으로 그 걸음을 다시 내딛는 방법입니다.

식 4를 식 2에 넣고 `σ(k) = k`를 쓰면 더 단순한 모습이 됩니다(우리가 정리한 식이며 근사가 아닙니다). `dy/dk = (y − D) / k`입니다. `k`가 줄어드는 방향으로 진행하므로 샘플은 denoiser의 추측 `D` **쪽으로** 움직입니다. 위의 숫자(y = 5, D = 3, k = 2)라면 기울기가 1이므로 k를 2에서 1로 내릴 때 y가 5에서 4로 갑니다. 다음 단계에서는 denoiser가 더 선명한 추측을 새로 내놓고, 이 과정이 k = 0까지 이어집니다.

MAD는 이렇게 guidance 없는 미래를 2개 뽑습니다. Agent들이 가장 그럴듯하게 할 행동을 알려 주는 샘플입니다.

### 4단계: Plan마다 adversarial 미래 sampling

이 논문의 핵심입니다. 후보 plan `y_ego` 하나에 대해 목표로 하는 분포는 다음과 같습니다.

```
p_adv(y_a | s_t, y_ego)  =  p_θ(y_a | s_t) · q(y_a | s_t, y_ego)
```

첫째 인수는 정상 predictor로, "이 미래가 현실적인가?"를 봅니다. 둘째 인수 `q`는 **biasing distribution**이며 그 미래가 이 plan에 나쁠수록 값이 큽니다. 두 조건을 모두 잘 만족해야 확률이 높습니다. 곱의 형태이기 때문에 샘플이 만화 속 악당처럼 되지 않습니다. Agent는 모델이 보기에 그 장면의 그 agent가 할 법한 행동만 할 수 있습니다.

곱의 log는 합이므로 곱의 score는 두 score의 합입니다. 그래서 3단계의 sampler를 그대로 쓰고 항 하나만 더합니다(식 5).

```
score_adv = score_normal + λ · ∇ L( D_θ(y_a ; s_t, σ), y_ego )
```

`L`은 미래가 plan에 위험할수록 작아지는 loss, `λ`는 guidance 가중치(0.5), `∇`는 노이즈 낀 샘플 `y_a`에 대한 gradient입니다. 세부 사항이 세 가지 있습니다.

- `L`은 노이즈 낀 샘플이 아니라 **denoise된** trajectory `D_θ(…)`에 대해 계산합니다. 노이즈가 클 때 원래 샘플은 의미가 없지만 denoiser의 추측은 이미 trajectory처럼 생겼으므로, 거기서 잰 거리는 의미가 있습니다.
- 따라서 gradient는 denoiser network를 거쳐 전달됩니다(식 5의 형태를 보고 우리가 해석한 것이며, MotionDiffuser의 방식과 같습니다).
- Guidance 항은 MotionDiffuser가 제안한 대로 clipping합니다. 큰 gradient 하나 때문에 샘플이 현실적인 영역 밖으로 튀어 나가지 않게 하려는 것입니다.

부호에 대해 한마디 덧붙입니다. 식 5에는 인쇄된 그대로 보면 마이너스 부호가 없는데, `L`은 작아져야 하는 거리입니다. 글자 그대로 `+λ∇L`을 더하면 agent가 plan에서 멀어집니다. 본문은 loss가 낮다는 것이 거리가 가깝다는 뜻이고 샘플이 더 가까워져야 한다고 분명히 적고 있으므로, 인쇄된 부호는 표기 관례이거나 실수이고 의도한 방향은 아니라고 우리는 해석합니다.

**어느 agent가 공격하나요?** 논문은 미래마다 agent 하나, 즉 "가장 가까운" agent를 고릅니다(식 6).

```
a_min = argmin (agent a_j 에 대해)   min (h = 1 … H 에 대해)   ‖ s_aj(t+h) − s_ego(t+h) ‖²
```

`s_aj(t+h)`는 agent `a_j`의 미래 step `h`에서의 위치이고 `s_ego(t+h)`는 후보 plan에서 같은 step의 ego 위치입니다. Agent마다 ego에 가장 가까워지는 순간을 찾고, 그 거리가 가장 작은 agent가 `a_min`입니다. **같은** time step의 위치끼리 비교하므로 공간과 시간이 모두 가까워야 하고, 충돌이 바로 그런 것입니다. 두 경로가 서로 다른 시각에 교차하는 경우는 가깝다고 보지 않습니다.

**Loss는 무엇인가요?** 그 agent와 plan 사이의 L1 거리를 horizon 전체에 걸쳐 평균한 값입니다(식 7).

```
L(y_a, y_ego) = (1/H) · Σ (h = 1 … H)   ‖ s_amin(t+h) − s_ego(t+h) ‖₁
```

H = 3인 작은 예를 봅시다. 보행자의 ego 기준 offset이 세 step에서 (4, 1), (2, 1), (1, 1) m입니다. L1 거리는 5, 3, 2이므로 L = 10 / 3 ≈ 3.3 m입니다. 장면의 다른 곳에 있는 차는 6 m 안으로 들어오지 않으므로 보행자가 `a_min`이고, 보행자의 waypoint만 당겨집니다.

이 형태에서 두 가지를 알 수 있습니다(우리의 해석입니다). 당기는 힘이 horizon의 모든 waypoint에 작용하므로, agent는 ego trajectory를 한 번 가로지르는 쪽이 아니라 **바짝 따라붙는** 쪽으로 끌려갑니다. 그리고 L1 거리의 gradient는 크기가 일정하므로 agent가 가까워져도 당기는 힘이 약해지지 않습니다. 이 힘을 억제하는 것은 clipping과 기본 모델의 현실성입니다.

MAD는 guidance를 건 미래를 **후보 plan마다** 8개 뽑습니다. 속도를 유지하는 plan에는 그 속도로 달릴 때의 차 위치를 노리는 공격자가, 제동하는 plan에는 제동 중인 차를 노리는 공격자가 생깁니다.

### 5단계: 혼합 분포로 평가

혼합 분포는 다음과 같습니다.

```
p_mix(y_a | s_t, y_ego) = (1 − w_b) · p_θ(y_a | s_t) + w_b · p_adv(y_a | s_t, y_ego)
```

Plan의 점수는 `p_mix`에 대한 expected cost입니다. 실제로는 샘플을 `(1 − w_b) : w_b` 비율로 뽑아 Monte Carlo 평균으로 계산합니다. `w_b = 0.8`이고 샘플이 10개이면 이렇게 됩니다.

```
score(y_ego) ≈ ( c(y_ego, normal_1) + c(y_ego, normal_2) + Σ (j = 1 … 8)  c(y_ego, adv_j) ) / 10
```

`c`는 바꾸지 않은 PDM-Closed 비용입니다. 간단한 계산으로 효과를 확인해 봅시다. 어떤 plan이 정상 미래 2개에서는 비용 0.0이고 adversarial 미래 8개 중 6개에서 1.0(충돌)이라면 점수는 6 / 10 = 0.6입니다. 더 느린 plan이 어디서나 0.3이고 공격자 8개 중 1개에만 당한다면 점수는 (9 × 0.3 + 1.0) / 10 = 0.37이어서 이 plan이 선택됩니다. (지어낸 숫자이고, 아래 예시에서 더 자세히 다룹니다.)

Adversarial 미래만 쓰지 않고 왜 섞을까요? Ablation이 답을 줍니다. `w_b = 1.0`이면 점수가 62.1로 떨어져 constant velocity planner보다도 낮습니다. 장면이 아마 어떻게 흘러갈지를 planner에 알려 주는 것은 정상 미래입니다.

### 6단계: 주행 후 반복

비용이 가장 낮은 plan을 실행하고, 다음 planning 주기에 새 관측으로 전체 절차를 다시 돌립니다. 시나리오별로 따로 맞춘 hyperparameter나 모델은 없습니다. 세 benchmark 모두 `w_b = 0.8`, `λ = 0.5`를 그대로 씁니다.

논문에 나와 있지 않은 것은 다음과 같습니다. Horizon `H`, denoising step 수, `σ_max`, clipping 기준값, 후보 plan 개수, 정상 미래 2개를 plan들이 함께 쓰는지 여부, planning 주기, 실행 시간입니다.

## 예시로 따라가기

**1부. 같은 보행자에 네 가지 점수 규칙을 적용해 보기.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 보행자 한 명이 연석 옆에 서 있습니다. 비용은 0(완벽)에서 1(충돌)까지입니다.

**경우 A: 보행자가 곧 뛰어듭니다.** 정상 predictor는 뛰어드는 일을 10번에 1번꼴로 봅니다. 그래서 정상 샘플 10개 중 1개에서만 보행자가 뜁니다. "속도 유지" plan은 그 샘플에서 비용 1.0, 나머지 9개에서 0.0입니다. "제동" plan은 10개 모두에서 0.3입니다(진행 거리와 승차감 손해).

| 점수 규칙 | 속도 유지 | 제동 | 선택 |
|---|---|---|---|
| Expected cost, 정상 샘플 10개 | (9 × 0 + 1.0) / 10 = 0.10 | 0.30 | 속도 유지, 틀림 |
| CVaR, r = 0.5 (비용이 큰 5개의 평균) | (1.0 + 4 × 0) / 5 = 0.20 | 0.30 | 속도 유지, 틀림 |
| Worst case | 1.0 | 0.30 | 제동, 맞음 |
| MAD, 정상 2 + adversarial 8 | (2 × 0 + 6 × 1.0 + 2 × 0) / 10 = 0.60 | (9 × 0.3 + 1.0) / 10 = 0.37 | 제동, 맞음 |

MAD에서는 공격자 8개 중 6개가 속도를 유지하는 차와 현실적으로 충돌하고, 제동하는 차와는 8개 중 1개만 충돌한다고 가정했습니다.

**경우 B: 보행자가 천천히 걷습니다.** 논문 설명대로라면 이때 옳은 선택은 계속 가는 것(오히려 조금 가속)이고, 보행자가 차로에 닿기 전에 지나가는 것입니다. 제동이 오히려 **위험한** 선택입니다. 차가 아직 굴러가는 동안 보행자가 차로에 들어오기 때문입니다. 정상 샘플 10개 중 9개에서 보행자가 천천히 걷고, 이때 "통과"는 0.05, "제동"은 0.6입니다. 1개에서는 보행자가 갑자기 뛰고, 이때 "통과"는 1.0, "제동"은 0.3입니다.

| 점수 규칙 | 통과 | 제동 | 선택 |
|---|---|---|---|
| Expected cost | (9 × 0.05 + 1.0) / 10 ≈ 0.15 | (9 × 0.6 + 0.3) / 10 = 0.57 | 통과, 맞음 |
| CVaR, r = 0.5 | (1.0 + 4 × 0.05) / 5 = 0.24 | 0.60 | 통과, 맞음 |
| Worst case | 1.0 | 0.60 | 제동, 틀림 |
| MAD | (2 × 0.05 + 5 × 1.0 + 3 × 0.05) / 10 ≈ 0.53 | (2 × 0.6 + 5 × 1.0 + 3 × 0.6) / 10 = 0.80 | 통과, 맞음 |

MAD에서는 공격자가 두 plan 모두에 같은 빈도(8개 중 5개)로 닿는다고 가정했습니다. 섞는 이유가 여기에 있습니다. **모든** plan이 공격당할 수 있는 상황에서는 점수의 adversarial 부분이 plan마다 비슷해서 서로 상쇄되고, 정상 부분이 승부를 가릅니다. Worst case는 정상 부분을 버리므로 이렇게 할 수 없습니다. 두 경우 모두 맞힌 것은 MAD뿐입니다.

**2부. 논문의 숫자로 보는 같은 이야기.** Single-agent jaywalking benchmark가 정확히 이 두 경우로 이루어져 있습니다. 보행자는 도로 옆에 정지해 있다가 뛰어서 건너거나("fast") 천천히 걸어서 건넙니다("slow"). 가속도와 위치를 바꿔 가며 평가합니다. 점수는 closed-loop score이고 높을수록 좋습니다.

| 방법 | 뛰는 보행자(fast) | 걷는 보행자(slow) | 알 수 있는 것 |
|---|---|---|---|
| Expected cost (정상 예측만) | 59.2 | 100.0 | 특별한 일이 없으면 괜찮지만 뛰는 보행자와 충돌합니다 |
| CVaR (r = 0.5) | 68.3 | 100.0 | 조금 더 조심하지만 여전히 늦을 때가 많습니다 |
| Worst case | 91.9 | 49.0 | 뛰는 보행자에게는 안전하지만 걷는 보행자 앞에서 제동해 버립니다 |
| MAD | 74.2 | 100.0 | 걷는 보행자에서 손해 없이 뛰는 보행자에서 크게 나아집니다 |

순서가 위의 지어낸 표와 일치합니다. 다만 숨기지 말아야 할 사실이 하나 있습니다. 뛰는 보행자만 놓고 보면 MAD(74.2)는 worst case(91.9)에 한참 못 미칩니다. MAD가 이기는 것은 두 경우의 평균(87.1)이지 각각이 아닙니다.

## 결과

**실험 구성.** 모든 실험은 nuPlan 시뮬레이터의 closed-loop 평가입니다. 지표는 nuPlan의 closed-loop score(CLS)이고 0에서 100까지입니다. Ego 책임의 충돌, 진행 부족, 주행 가능 영역 이탈이 있으면 그 시나리오의 점수는 0이 됩니다. 그렇지 않으면 time to collision, 진행 거리, 제한 속도 준수, 주행 방향, 승차감 점수의 가중 평균입니다. 논문은 100 − CLS를 "error"라고 부르며 함께 인용합니다.

표준 benchmark인 Val14는 쓰지 않습니다. 모든 baseline이 91%에서 92% 사이여서 포화 상태이기 때문입니다. 대신 저자들은 adversarial 행동을 중심으로 benchmark 세 개를 만들었습니다.

- **Single-agent jaywalking**: 위에서 설명한 보행자이며 fast와 slow가 있습니다.
- **Multi-agent jaywalking**: 같은 시나리오에 정상적으로 주행하는 차량 여러 대를 더했습니다.
- **Red-light violation**: 어느 시점에 차량 한 대가 빨간불을 무시하고 진입하며 ego는 감속해야 합니다. 위반 차량의 가속도와 진입 시점을 바꿔 가며 평가합니다.

**Baseline.** CV를 뺀 나머지는 모두 같은 diffusion predictor를 쓰고, 정상(guidance 없는) 샘플만 씁니다.

- **CV**: constant velocity 예측을 쓰는 원래 PDM-Closed입니다.
- **EC**: 정상 예측에 대한 expected cost입니다. `w_b = 0`인 MAD와 같습니다.
- **CVaR**: risk level r = 0.5인 risk-sensitive 점수입니다. r이 0에 가까우면 EC처럼, 1에 가까우면 worst case처럼 동작합니다.
- **WC**: 뽑은 예측들에 대한 worst-case 비용입니다.
- **Col-P 0 / Col-P 0.1**: expected cost에 hard constraint를 더한 것입니다. Monte Carlo 충돌 확률(plan이 충돌하는 예측의 비율)이 0이어야 하거나 0.1 이하여야 합니다.

**Table I: 전체 및 benchmark별 점수(CLS)**

| 방법 | 전체 | Single-agent | Multi-agent |
|---|---|---|---|
| CV | 66.2 | 68.1 | 66.3 |
| EC | 79.5 | 79.6 | 79.6 |
| CVaR | 83.5 | 84.1 | 79.2 |
| WC | 79.4 | 70.5 | 81.3 |
| Col-P 0 | 81.6 | 83.6 | 82.4 |
| Col-P 0.1 | 81.8 | 85.6 | 80.7 |
| **MAD** | **86.6** | **87.1** | **85.5** |

| 방법 | Red-light violation |
|---|---|
| CV | 64.3 |
| EC | 79.2 |
| CVaR | 87.2 |
| WC | 86.5 |
| Col-P 0 | 78.7 |
| Col-P 0.1 | 79.2 |
| **MAD** | **87.2** (CVaR과 동률) |

**Table II: jaywalking benchmark의 fast와 slow(CLS)**

| 방법 | Single-agent: fast / slow | Multi-agent: fast / slow |
|---|---|---|
| CV | 53.3 / 82.8 | 49.8 / 82.8 |
| EC | 59.2 / 100.0 | 59.2 / 100.0 |
| CVaR | 68.3 / 100.0 | 63.4 / 95.0 |
| WC | 91.9 / 49.0 | 78.2 / 84.4 |
| Col-P 0 | 74.4 / 92.8 | 72.0 / 92.8 |
| Col-P 0.1 | 71.3 / 100.0 | 61.4 / 100.0 |
| **MAD** | 74.2 / 100.0 | 76.8 / 94.2 |

**Table III: single-agent jaywalking에서의 ablation(CLS)**

| Adversarial 비중 `w_b` | CLS |
|---|---|
| 0 (= EC) | 79.6 |
| 0.2 | 80.5 |
| 0.4 | 83.4 |
| 0.6 | 87.1 |
| 0.8 (논문 설정) | 87.1 |
| 1.0 (adversarial만) | 62.1 |

| Guidance 가중치 λ | CLS |
|---|---|
| 0 (= EC) | 79.6 |
| 0.25 | 87.1 |
| 0.5 (논문 설정) | 87.1 |
| 1.0 | 87.1 |

각 실험에서 다른 쪽 parameter는 기본값(λ = 0.5, `w_b` = 0.8)으로 고정한 것으로 보이지만 논문에 명시되어 있지는 않습니다.

표를 읽는 법은 다음과 같습니다.

- **대표 결과.** 전체 점수는 86.6이고 CVaR은 83.5입니다. Error로 바꾸면 13.4 대 16.5이고, 논문은 이를 error rate 18.8% 감소라고 보고합니다. Single-agent jaywalking에서는 Col-P 0.1 대비 10.4% 감소(error 12.9 대 14.4), multi-agent에서는 Col-P 0 대비 17.6% 감소(error 14.5 대 17.6)입니다.
- **"전체"는 세 benchmark의 단순 평균입니다.** Jaywalking 점수도 fast와 slow의 평균입니다. 우리가 계산으로 확인한 것이고 논문에 명시되어 있지는 않습니다.
- **MAD는 모든 칸에서 최고가 아니라 가장 고르게 좋은 방법입니다.** 뛰는 보행자에서는 WC가 single-agent에서 크게(91.9 대 74.2), multi-agent에서 조금(78.2 대 76.8) 앞서고, single-agent에서는 Col-P 0도 MAD보다 0.2 높습니다. Multi-agent의 걷는 보행자에서는 EC와 Col-P 0.1이 100.0을 유지하는데 MAD는 94.2로 떨어집니다. MAD의 주장은 어느 한쪽에서도 무너지지 않는다는 것이고, 표가 이를 뒷받침합니다.
- **Risk sensitivity는 알맞은 눈금이 없는 다이얼입니다.** Single-agent에서 EC → CVaR → WC로 갈수록 뛰는 보행자 점수는 59.2 → 68.3 → 91.9로 오르고, 걷는 보행자 점수는 100.0 → 100.0 → 49.0으로 바뀝니다. 더 조심하면 한쪽은 좋아지고 다른 쪽은 망가집니다.
- **Hard constraint의 효과는 장면에 따라 다릅니다.** Red-light 시나리오에서 Col-P 0(78.7)과 Col-P 0.1(79.2)은 EC(79.2)보다 나아지지 않습니다. 저자들은 이 시나리오에서 제약이 너무 느슨하기 때문이라고 추정합니다. 제약을 어기는 plan은 이미 expected cost가 높아서 제약을 걸어도 달라지는 것이 없다는 설명입니다.
- **학습된 예측은 어떤 방식으로 쓰든 constant velocity보다 낫습니다.** CV는 Table I의 모든 열에서 최하위입니다.
- **가중치의 정확한 값보다 섞는다는 사실이 중요합니다. 다만 끝에 절벽이 있습니다.** CLS는 `w_b`가 커질수록 79.6에서 87.1까지 오르다가 `w_b = 1.0`에서 62.1로 무너집니다. 본문은 `w_b = 0.8`이 "가장 좋다"고 쓰지만, 논문의 표에서는 `w_b = 0.6`도 87.1로 같습니다.
- **λ는 양수이기만 하면 값이 중요하지 않습니다.** 0.25, 0.5, 1.0 모두 87.1입니다. 논문은 이유를 두 가지로 설명합니다. Diffusion prior 덕분에 얼마나 세게 밀든 adversarial 샘플이 현실적으로 유지되고, planner의 비용에 상한이 있어서 충돌보다 "더 adversarial"해져도 달라지는 것이 없습니다.

## 한계

논문은 한계를 따로 적지 않았습니다. 아래는 우리가 본 한계입니다.

- **직접 만든 시나리오 세 종류뿐입니다.** 보행자와 신호 위반 차량은 저자들이 대본대로 움직이게 만든 것입니다. Benchmark마다 시나리오가 몇 개인지 나와 있지 않고 분산이나 신뢰 구간도 없습니다.
- **평범한 주행에 대한 숫자가 없습니다.** Val14는 포화 상태("모든 baseline"이 91–92%)라며 제외했지만, MAD의 Val14 점수는 나와 있지 않습니다. MAD가 지나치게 보수적이지 않다는 증거는 걷는 보행자 실험뿐이고, 그마저 multi-agent 버전에서는 5.8점을 잃습니다.
- **실행 시간이 없습니다.** Planning 주기마다 후보 plan 하나에 guidance를 건 diffusion 샘플이 8개 필요하고, 샘플 하나는 denoiser를 거치는 gradient가 들어간 여러 단계의 ODE 풀이입니다. 계산 비용이 얼마인지, 실시간으로 돌아가는지는 다루지 않습니다.
- **Test benchmark에서 hyperparameter를 조정했습니다.** `w_b`와 λ의 ablation은 single-agent jaywalking에서 했는데 이 benchmark는 test set이기도 합니다. 나머지 두 benchmark에 같은 값을 그대로 썼다는 점은 이 문제를 어느 정도 덜어 줍니다.
- **공격자는 하나, 실패 유형도 하나입니다.** 가장 가까운 agent 하나만, 그것도 충돌 쪽으로만 당깁니다. 두 agent가 함께 만드는 위험이나 직접 충돌이 아닌 위험(도로 밖으로 밀려나는 경우, 제동 거리가 남지 않는 끼어들기)은 loss에 들어 있지 않습니다.
- **Scene context에 없는 agent는 공격할 수 없습니다.** 주차된 승합차 뒤에 가려진 보행자는 `s_t`에 없으므로 그 보행자에 대한 adversarial 미래는 만들어지지 않습니다.
- **빠진 세부 사항이 많습니다.** Horizon, denoising step 수, clipping 값, 후보 개수, CVaR 추정 방식의 세부가 나와 있지 않고 코드에 대한 언급도 없습니다.
- **Ablation에 fast/slow 구분이 없습니다.** 그래서 `w_b = 1.0`이 **어디서** 점수를 잃는지 알 수 없습니다.

## 궁금할 만한 질문

**Q. CVaR의 risk level을 충분히 안전해질 때까지 올리면 되지 않나요?**
Risk measure는 주어진 샘플의 가중치만 바꾸기 때문에 그렇게 되지 않습니다. 정상 predictor가 뛰는 보행자를 거의 뽑지 않으면 CVaR은 worst case에 가까워질 때까지 할 수 있는 일이 별로 없고, worst case는 걷는 보행자 앞에서 제동해 버립니다(49.0). MAD는 샘플 자체를 바꿉니다. 모든 plan에 위험한 미래가 항상 들어 있고, 정상 미래도 항상 가중치의 20%를 가집니다.

**Q. Diffusion을 쓰는 adversarial 시나리오 생성과는 무엇이 다른가요?**
시나리오 생성기는 planner를 시험하거나 다시 학습시키기 위해 현실적인 사고 장면을 offline으로 하나씩 만듭니다. MAD는 같은 guidance 기법을 online으로, planning loop 안에서, 후보 plan마다 맞춰서 쓰고 그 결과를 정상 예측과 섞습니다. 논문의 요점은 planning에는 adversarial 예측만으로 부족하다는 것이고, `w_b = 1.0`의 결과(62.1)가 그 근거입니다.

**Q. Adversarial 미래만 쓰면 왜 constant velocity보다도 나빠지나요?**
논문은 지나치게 보수적인 행동을 피하려면 섞어야 한다고만 말합니다. 우리의 해석은 이렇습니다. `w_b = 1.0`이면 모든 plan을 그 plan에 맞춰 만든 공격자로만 평가하므로, planner는 agent들이 아마 어떻게 움직일지를 더는 알 수 없습니다. Plan 사이의 비교는 어느 plan이 공격하기 쉬운가로 결정됩니다. 이 기준은 걷는 보행자 경우에 특히 나쁩니다. 공격하기 가장 어려워 보이는 plan(감속)이 바로 충돌을 일으키는 plan이기 때문입니다.

**Q. 미래의 80%가 adversarial인데 왜 차가 겁쟁이가 되지 않나요?**
후보마다 자기만의 공격자가 붙기 때문입니다. 어떤 plan이든 공격당할 수 있는 장면에서는 adversarial 비용이 plan마다 비슷해지고, 20%의 정상 미래가 승부를 가릅니다(예시의 경우 B 참고. 논문이 아니라 우리의 설명입니다). Diffusion prior도 공격을 그럴듯한 움직임으로 제한합니다. 주차된 차의 운전자가 연석을 넘어 달려든다고 예측하지는 않습니다. 그래도 논문에는 MAD의 평범한 주행 결과가 없어서, 붐비는 일반 도로에서 어떻게 동작하는지는 알 수 없습니다.

**Q. Guidance 가중치 λ를 튜닝해야 하나요?**
이 benchmark에서는 필요 없습니다. 0.25, 0.5, 1.0이 모두 같은 87.1을 냅니다. 현실성을 지키는 prior와 상한이 있는 비용이 효과를 평평하게 만듭니다. 비용에 상한이 없거나 predictor가 약한 경우에도 그럴 것이라고 가정하지는 않는 편이 좋습니다.

**Q. 직접 돌려 보려면 무엇이 필요한가요?**
Denoiser를 미분할 수 있는 diffusion motion predictor(논문은 MotionDiffuser를 nuPlan 장면 약 16만 개로 학습), 이산적인 후보 trajectory 집합에 점수를 매기는 planner(PDM-Closed), 그리고 nuPlan 시뮬레이터입니다. 방법 자체는 몇 줄입니다. Guidance loss(식 6과 7)와 평균뿐입니다. 논문에는 계산량 수치가 없습니다. 비용은 plan 수 × 샘플 8개 × denoising step 수에 비례한다고 보면 됩니다.

**Q. 안전을 보장하나요?**
아니요. 제약도 bound도 없습니다. Planner가 그럴듯한 공격을 고려하게 만드는 heuristic입니다. 논문은 hard constraint가 없다는 점을 오히려 장점으로 내세웁니다. Red-light 시나리오에서 제약이 도움이 되지 않았기 때문입니다.

## 실전 관점

**주차 스택에서의 위치.** 이 아이디어는 planner가 움직이는 agent에 대해 후보를 평가하는 지점에 들어가므로, 후보를 어떻게 만드는지와는 무관합니다. Sampling-based 주차 planner는 이미 후보 trajectory를 많이 만들어 장애물에 대해 평가합니다. 혼합 점수는 그중 동적 장애물 평가 부분만 바꾸면 넣을 수 있습니다. Learned-sampling 좁은 공간 planner인 LA3T\*(T-ASE 2025)와 구조가 닮은 점도 있습니다. LA3T\*에서는 adaptive biasing ratio가 planner의 샘플 중 학습된 분포에서 뽑을 몫과 fallback에서 뽑을 몫을 정합니다. 여기서는 `w_b`가 **예측한 미래** 중 adversarial 분포에서 뽑을 몫을 정합니다. 둘 다 "두 샘플 출처를 비율로 섞는" 구조입니다. LA3T\*는 그 비율을 network의 confidence에 맞춰 바꾸고, 이 논문은 0.8로 고정합니다.

**실제 차에서 문제가 될 부분.**

- **계산량.** PDM-Closed의 후보는 개수가 적고 고정되어 있습니다. Sampling-based planner는 후보가 훨씬 많아서, 후보마다 guidance를 건 diffusion 샘플 8개를 뽑는 것은 차량 탑재 컴퓨터로는 감당할 수 없습니다. 공격자를 후보 하나하나가 아니라 비슷한 후보 묶음마다 만들어야 합니다.
- **Predictor의 학습 영역.** 여기서 MotionDiffuser는 HD map이 있는 nuPlan 도로 주행으로 학습했습니다. 주차장에서는 "정상" 행동이 다릅니다. 차가 주차 칸에서 후진으로 나오고 보행자는 아무 데로나 걷습니다. 그리고 "현실적"이라는 기준은 predictor가 배운 것이 전부입니다.
- **가려짐(occlusion).** 주차장에서 위험한 보행자는 대개 기둥이나 주차된 차 사이에 있어서 아직 보이지 않는 사람입니다. MAD는 이미 추적 중인 agent만 유도할 수 있습니다.
- **인식 입력.** 이 방법은 깨끗한 agent track과 지도를 scene context로 가정합니다. GNSS가 안 되는 실내 주차장에서 얻는 동적 물체 track은 nuPlan보다 훨씬 노이즈가 많습니다.

**일주일 안에 해 볼 실험.** Diffusion model 없이 "섞는다"는 아이디어만 시험합니다. 시뮬레이션한 주차장 통로에 논문과 대응하는 두 경우를 만듭니다. 하나는 주차된 차 사이에서 보행자가 빠르게 튀어나오는 경우이고, 다른 하나는 보행자가 천천히 걸어서 일찍 제동하는 쪽이 오히려 나쁜 경우입니다. Sampling-based planner의 후보 trajectory마다 constant velocity로 "정상" 미래를 만들고, 가장 가까운 agent를 속도와 가속도 한계 안에서 후보 쪽으로 틀어 "adversarial" 미래 몇 개를 만듭니다. `w_b` ∈ {0, 0.2, …, 1.0}에 대해 혼합 평균으로 점수를 매기고 worst case와 비교합니다. 확인하려는 것은 손으로 만든 공격자로도 Table III처럼 올라가다가 절벽에서 떨어지는 모양이 나오는지입니다.

**논문 아이디어.** 빈자리가 두 군데 보입니다. (1) Adaptive `w_b`입니다. Predictor가 불확실하거나 공간이 좁을 때는 adversarial 비중을 올리고 빈 통로에서는 내립니다. LA3T\*의 adaptive biasing ratio와 같은 발상입니다. 이 논문은 0.8로 고정했고 평범한 주행에서의 동작을 시험하지 않았으므로 이 부분이 비어 있습니다. (2) 주차 상황을 위한 plan 맞춤형 adversarial 예측입니다. 가려진 영역에 가상의 agent를 두는 것까지 포함하고, 공격자를 후보 묶음 단위로 공유해 sampling-based planner도 감당할 수 있게 합니다.

## 용어 정리

- **Candidate plan (`y_ego`)**: planner가 점수를 매기는 ego의 미래 trajectory 후보 하나.
- **Risk measure**: plan의 비용 분포를 숫자 하나로 바꾸는 규칙. Expected cost, CVaR, worst case가 그 예입니다.
- **CVaR (conditional value-at-risk)**: 결과 중 비용이 큰 쪽 일부만 평균한 값.
- **Score function**: 노이즈 낀 샘플의 log 확률의 gradient. Diffusion sampler가 따라가는 방향입니다.
- **Guidance (biased sampling)**: denoising 단계마다 loss의 gradient를 score에 더해, 재학습 없이 샘플이 추가 조건을 만족하게 하는 기법.
- **Adversarial prediction**: predictor가 보기에 여전히 그럴듯하지만 주어진 후보 plan과 충돌하도록 유도한 미래.
- **Mixture weight (`w_b`)**: 평균에서 adversarial 미래가 차지하는 비중. 논문에서는 0.8입니다.
- **PDM-Closed**: IDM 후보를 굴려 보고 손으로 설계한 비용이 가장 낮은 것을 고르는 nuPlan용 규칙 기반 planner.
- **Closed-loop score (CLS)**: nuPlan의 0–100 주행 점수. Ego 책임의 충돌이 있으면 0이고, 아니면 진행 거리, 승차감, 안전 관련 점수의 가중 평균입니다.
