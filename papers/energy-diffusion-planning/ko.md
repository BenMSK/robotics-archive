> **TL;DR** 장애물 point cloud를 직접 조건으로 받는 diffusion model이 출발점에서 goal까지의 trajectory 전체를 denoising 5 step으로 만듭니다. 마지막 step들에서는 고전적인 artificial potential field가 각 waypoint를 가장 가까운 장애물 점에서 멀어지는 쪽으로 밀어 줍니다. 움직이는 추격자가 나타나도 처음부터 다시 계획하지 않습니다. 현재 plan에 noise를 조금 넣고, potential field에 추격자를 추가한 채 몇 step만 다시 denoising합니다. 처음 보는 장애물 10개가 있는 maze에서 potential field가 성공률을 92.80%에서 99.85%로 올렸고, pursuit-evasion에서는 전체 방법의 점수가 84.2%로 SAC policy의 70.0%보다 높았습니다.

| 한눈에 보기 | |
|---|---|
| **과제** | 정적 장애물 사이에서 goal까지 가는 trajectory를 계획하면서, 가까이 와야만 보이는 움직이는 추격자를 피하기 |
| **입력 → 출력** | 장애물 point cloud(장애물당 64점) + 출발점 + goal → 위치와 속도로 이루어진 waypoint 48개의 trajectory. 제어 iteration마다 다시 다듬습니다 |
| **핵심 아이디어** | 학습한 energy 기반 diffusion model이 전역 경로를 제안하고, 마지막 denoising step에서 potential field가 국소적으로 보정하며, 현재 plan에 noise를 일부만 다시 넣는 방식으로 replanning합니다 |
| **실험 환경** | 장애물 6개와 10개의 Maze2D, 조합한 3D 장면, pursuit-evasion 시뮬레이션, 1/10 크기 QCar 두 대로 한 시연 한 번 |
| **대표 결과** | Maze2D-10obs에서 성공률 99.85% (MPD 59.90%, potential field 없이는 92.80%). Pursuit-evasion 점수 84.2% (SAC 70.0%) |
| **코드** | 논문은 추가 실험과 영상이 https://github.com/wondmgezahu/RAMP 에 있다고 안내합니다. 코드를 공개한다고 명시하지는 않았습니다 |

## 왜 이 논문인가

실제 차량의 planner가 깨끗한 지도와 정지한 세계를 받는 일은 드뭅니다. 받는 것은 LiDAR나 depth 카메라가 준 거리 점들의 묶음이고, 장면 안에서는 무언가가 움직입니다. 주차된 차 사이에서 걸어 나오는 보행자나 칸에서 후진으로 나오는 다른 차입니다. Planner는 점만 보고 그럴듯한 경로를 만들어야 하고, 움직이는 대상이 다가오는 동안 1초에도 여러 번 그 경로를 고쳐야 합니다.

여기서 학습 기반 planner와 고전적인 반응형 방법은 정반대의 이유로 실패합니다. Diffusion planner는 좋은 경로가 어떤 모양인지 알지만 sampling이 느리고, 처음 보는 장애물은 대략적으로만 피합니다. Artificial potential field는 가까이 있는 것에 즉시 반응하지만 다음 장애물 너머 goal이 어디에 있는지는 모릅니다. 이 논문은 후자를 전자에 붙이되, 붙이는 위치를 아주 구체적으로 정합니다. 마지막 denoising step들 안입니다.

어떤 diffusion planner에도 가져다 쓸 수 있는 요령 두 가지를 얻을 수 있는 논문입니다. Sampling 도중에 gradient 없이 값싸게 하는 장애물 보정과, noise를 일부만 다시 넣어 이전 plan에서 출발하는 replanning입니다.

## 먼저 알아둘 것

- **Diffusion planner.** Trajectory (궤적)를 영상처럼 다룹니다. Waypoint를 늘어놓은 48 × d 배열입니다. 학습할 때는 좋은 trajectory에 Gaussian noise를 넣고 network가 그 noise를 맞히게 합니다. Test time에는 순수한 noise에서 출발해 예측한 noise를 한 step씩 빼 나가고, 마지막에 깨끗한 trajectory가 남습니다. 출발점과 goal은 step이 끝날 때마다 첫 waypoint와 마지막 waypoint를 덮어써서 지킵니다.
- **Energy 기반 parameterisation.** 보통은 network가 noise 벡터를 직접 출력합니다. 여기서는 scalar 하나, 즉 **energy** E를 출력하고, noise 예측은 E를 trajectory에 대해 미분한 gradient입니다. Energy가 낮다는 것은 "좋은 trajectory처럼 보인다"는 뜻입니다. 장점은 여러 모델이나 여러 조건의 energy를 그냥 더할 수 있다는 것입니다. 합의 gradient는 gradient의 합이기 때문입니다. 대가는 step마다 backward pass를 한 번 더 해야 한다는 것입니다.
- **Classifier-free guidance (CFG).** Network 하나를 조건(장애물)이 있을 때와, 일정 비율로 조건을 지웠을 때 모두 학습합니다. Test time에는 두 예측을 모두 계산하고, 조건 없는 예측에서 멀어지는 쪽으로 외삽합니다. 조건 때문에 생기는 변화, 여기서는 "이 장애물들 때문에 path를 휘는 것"을 더 크게 만듭니다.
- **Artificial potential field (APF).** 고전적인 반응형 방법입니다. 장애물은 가까워질수록 커지는 척력을, goal은 인력을 만들고 로봇은 합력을 따라갑니다. 빠르고 가장 가까운 장애물 외에는 지도가 필요 없지만, 이것만 쓰면 local minimum에 갇힙니다. U자 모양 장애물 앞이 대표적입니다.
- **Pursuit-evasion (추격-회피).** **Evader**는 goal에 도달해야 하고 **pursuer**는 evader를 쫓습니다. 여기서 evader가 계획 대상 로봇입니다. Evader는 항상 pursuer보다 빠르고, pursuer가 반경 r_detect 안에 들어와야만 감지합니다.

## 문제

| 접근 | 동작 방식 | 한계 (논문의 논지) |
|---|---|---|
| Sampling-based planner (RRT-Connect, BIT\*) | 충돌 없는 무작위 sample로 tree나 graph를 키웁니다 | Path가 울퉁불퉁해서 후처리가 필요하고 sampling이 비효율적입니다 |
| 최적화 기반 planner (CHOMP, GPMP) | Gradient로 trajectory를 개선합니다 | 국소 최적해에 그칩니다 |
| Diffusion planner (Diffuser, MPD) | 학습한 분포에서 trajectory 전체를 denoising합니다 | 반복 sampling이 실시간에는 느립니다. 이 논문의 실험에서 MPD는 처음 보는 장애물 배치에서 자주 충돌합니다 |
| Potential-based diffusion planning (가장 가까운 선행 연구) | Test time에 조합할 수 있는 energy function을 따로따로 학습합니다 | Point가 아니라 장애물 위치를 명시적으로 알아야 합니다 |
| Artificial potential field | 척력과 인력을 따라갑니다 | 전역 plan이 없고 local minimum이 있습니다 |
| Deep RL policy (SAC, DQN) | 시행착오로 반응형 policy를 학습합니다 | 새로운 장면에 대한 일반화가 약하고 overfitting되기 쉽습니다 |

논문이 겨냥하는 것은 셋째 줄과 다섯째 줄 사이의 빈틈입니다. Diffusion model이 가진, 여러 경로를 아는 전역 지식은 유지하고, 장애물이 점으로만 주어진 상태에서 potential field의 반사 신경을 더하는 것입니다.

## 핵심 아이디어

세 가지이고 각각은 작습니다.

1. **점을 조건으로 받습니다.** 장애물 하나는 작은 점 구름입니다. Encoder가 장면 전체를 latent 벡터로 바꾸고 diffusion model이 여기에 attention을 겁니다. Occupancy grid도, signed distance field도, 장애물 모양 목록도 없습니다.
2. **마지막 step에서 밀어 줍니다.** 마지막 denoising step들에서 network가 거의 깨끗한 trajectory를 제안한 뒤, 모든 waypoint를 가장 가까운 장애물 점에서 곧장 멀어지는 방향으로 조금 옮깁니다. 옮기는 양은 거리에 따라 지수적으로 줄어들어서, 트인 곳에 있는 waypoint는 건드리지 않습니다.
3. **다시 시작하지 않고 다듬습니다.** Pursuer가 감지 범위 안에 들어오면 현재 plan에 작은 noise를 넣고, pursuer를 척력을 내는 점 하나로 추가한 채 몇 step만 denoising합니다. 그리고 batch에서 가장 좋은 것을 골라 한 step 실행하고 반복합니다.

**비유.** 주차 센서가 달린 택시의 기사를 생각해 봅시다. 기사의 경험(diffusion model)이 경로를 정합니다. 어느 통로로 갈지, 기둥의 어느 쪽으로 지나갈지를 압니다. 주차 센서(potential field)는 경로에 대해서는 아무것도 모릅니다. 무언가 가까워지면 더 크게 울릴 뿐이고, 기사는 몇 cm 옆으로 비킵니다. 자전거가 끼어들어도 기사는 호텔에서부터의 경로를 다시 짜지 않습니다. 앞쪽 구간의 경로를 머릿속에서 조금 흔들어 보고, 자전거에 자리를 내주는 버전으로 정한 뒤 계속 갑니다.

| | 이전 | 이 논문 |
|---|---|---|
| 장애물 입력 | 알려진 형상 또는 지도 | Point cloud 그대로, 장애물당 64점 |
| Sampling 시점의 장애물 회피 | Network가 배운 만큼, 또는 gradient guidance | 학습한 energy에 더해 마지막 step에서 명시적으로 밀어내는 척력 |
| 움직이는 대상에 대한 반응 | 전체를 다시 sampling하거나 별도의 반응형 policy | 현재 plan에 noise를 조금 넣은 복사본에서 denoising 몇 step |

![Figure 1. 세 단계를 한 장에 담은 그림. 밝은 파란 덩어리가 장애물(potential이 높은 곳), 짙은 보라가 빈 공간입니다. 초록 별이 evader, 밝은 점선이 지나온 경로, 주황 점선이 계획한 path, 빨간 원이 pursuer입니다. (1) High-level plan은 pursuer 바로 옆을 지납니다. (2) 남은 path에 작은 noise를 넣습니다. (3) Potential field와 함께 denoising하면 pursuer에게서 벗어나는 path가 됩니다. (논문 그림)](fig1.jpg)

Figure 1에서 초록 별 바로 오른쪽의 주황 path를 1번과 3번 그림에서 비교해 보세요. 1번에서는 빨간 pursuer 바로 옆을 지납니다. 3번에서는 먼저 pursuer에게서 멀어진 다음 원래 경로로 돌아옵니다. 2번은 그 중간 상태로, 같은 path에 noise를 뿌린 모습입니다.

## 작동 방식

```flow
1. 장애물 encoding | PointNet 방식의 encoder와 set transformer block이 장애물 점들을 320차원 latent로 바꿉니다.
2. Energy model 학습 | Temporal U-Net이 gradient가 noise를 예측하는 energy를 학습하고, 학습 중 20% 확률로 장애물 조건을 지웁니다.
3. 전역 trajectory sampling | 순수한 noise에서 classifier-free guidance(scale 2.0)로 DDIM 5 step을 돌려 후보 batch를 만듭니다.
4. Potential field로 밀기 | 마지막 step들에서 각 waypoint를 가장 가까운 장애물 점에서 멀어지게 옮깁니다.
5. 장애물 집합 조합 | 학습 때보다 큰 장면에서는 여러 장애물 집합의 guidance 항을 더합니다.
6. Pursuer에 맞춰 다듬기 | 현재 plan에 작은 noise를 넣고 몇 step denoising합니다. Pursuer가 r_detect 안에 있으면 potential field에 pursuer를 넣습니다.
7. Smoothing, 선택, 실행 | 속도 제한을 건 smoothing을 하고, 충돌 없는 후보 중 cost가 가장 낮은 것을 골라 한 step 움직인 뒤 반복합니다.
```

![Figure 2. 파이프라인. Stage I(위): 장애물 point cloud가 point cloud encoder를 거치고, cross-attention으로 그 특징을 조건으로 받는 diffusion model이 후보 trajectory B개를 출력합니다. Stage II(아래): 가장 좋은 trajectory에 작은 noise를 넣고 다시 denoising한 뒤 APF로 밀어 주면, 가장 좋은 후보가 새 plan이 됩니다. Evader가 한 step 움직이고 pursuer가 움직인 뒤 이 과정을 반복합니다. (논문 그림)](fig2.jpg)

Figure 2는 두 줄로 되어 있습니다. 윗줄은 한 번만 실행되어 첫 번째 전체 plan을 만듭니다. 아랫줄은 evader가 움직이는 동안 매 iteration 도는 loop입니다.

### 1단계: 장애물 encoding

장애물 하나는 그 표면과 내부에서 sampling한 점 64개로 표현하고, 2D 또는 3D입니다. 따라서 장애물이 N개인 장면은 N × 64 × D 크기의 배열입니다(D = 2 또는 3).

Encoder는 먼저 PointNet 방식으로 점별 특징을 뽑습니다. 같은 작은 network를 모든 점에 적용하므로 점의 순서가 결과에 영향을 주지 않습니다. 그다음 set transformer block을 통과시켜 점과 장애물이 서로에게 attention을 걸게 합니다. 출력은 320차원 latent이고, 논문은 이를 multi-scale 장면 표현이라고 설명합니다.

이 latent는 temporal U-Net의 여러 해상도에 있는 **cross-attention** layer를 통해 trajectory network로 들어갑니다. Cross-attention에서는 trajectory 특징이 "path의 이 구간에는 장면의 어느 부분이 중요한가?"를 묻고 장애물 특징이 답합니다.

Encoder를 따로 사전 학습하지는 않습니다. 구현 설명에 따르면 diffusion model과 함께 end-to-end로 학습합니다. (논문 Figure 2의 캡션은 "pre-trained"라고 부르는데, planning 시점에는 이미 학습이 끝나 있다는 뜻입니다.)

### 2단계: Energy model 학습

학습 objective는 다음과 같습니다.

```
L = ‖ ε − ∇_τ E_θ( τ_t , t , z ) ‖²
```

`τ_t`는 시연 trajectory에 noise level `t`의 noise `ε`을 넣은 것입니다. `z`는 장애물 latent입니다. `E_θ`는 U-Net이 출력하는 scalar energy이고 `∇_τ`는 trajectory에 대한 gradient입니다. 말로 풀면, energy의 gradient가 넣었던 noise와 같아야 한다는 것입니다. 그래서 energy gradient의 반대 방향으로 가면 noise가 제거됩니다.

학습 중에는 장애물 점을 0.2의 확률로 지웁니다(conditional dropout). 나중에 classifier-free guidance를 쓸 수 있는 것이 이 덕분입니다. 같은 network가 장애물이 주어졌을 때의 trajectory 분포와, "trajectory란 대체로 어떻게 생겼는가"라는 조건 없는 prior를 함께 배웁니다.

**데이터.** MPD를 따라 고전적인 파이프라인으로 시연을 만듭니다. RRT-Connect가 path를 찾고, B-spline이 매끄럽게 하고, GPMP가 최적화합니다. 학습 데이터는 장애물 배치 2,000개이고 배치마다 start-goal 쌍 20개, 쌍마다 서로 다른 trajectory 25개입니다. 곱해 보면 trajectory 1,000,000개입니다(우리가 계산한 값). 각 trajectory는 48 timestep이고 차원은 2D에서 d = 4(위치와 속도), 3D에서 d = 6입니다.

**학습 설정.** Diffusion step 100, batch size 128, learning rate 1e-4이고 NVIDIA RTX 2080 Ti 한 장을 씁니다. U-Net은 MPD와 potential-based diffusion planning의 구조를 따르고 residual temporal block을 씁니다.

### 3단계: 전역 trajectory sampling

Sampling은 Gaussian noise τ_N에서 시작하고 step t마다 다음을 반복합니다. 먼저 gradient 두 개를 계산해 합칩니다.

```
e_cond   = ∇_τ E_θ( τ_t , t , z )       장애물 있음
e_uncond = ∇_τ E_θ( τ_t , t , 0 )       장애물을 지움
e_comb   = (1 + w) · e_cond − w · e_uncond
```

`w`는 guidance scale입니다. 논문은 w = 2.0을 쓰므로 e_comb = 3·e_cond − 2·e_uncond입니다. 좌표 하나에 대한 숫자 예시입니다. e_cond = 0.4, e_uncond = 0.1이면 장애물 때문에 예측이 0.3만큼 달라진 것이고, e_comb = 1.2 − 0.2 = 1.0입니다. 조건 없는 값 0.1에 장애물이 만든 변화의 세 배를 더한 것과 같습니다. Guidance는 장애물이 요구하는 변화를 증폭합니다.

그다음 denoising한 평균과 다음 sample은 이렇게 구합니다.

```
μ_t     = ( τ_t − (1 − α_t) / √(1 − ᾱ_t) · e_comb ) / √α_t
τ_{t−1} = μ_t + σ_t · ξ ,      ξ ~ N(0, I)
```

`α_t`와 `ᾱ_t`(α의 누적 곱)는 noise schedule에서 오고 `σ_t`는 그 step의 noise 크기입니다. Denoising diffusion model의 표준 갱신식입니다. 예측한 noise를 빼고, 크기를 조정하고, 더 작은 새 noise를 다시 넣습니다(마지막 step에서는 넣지 않습니다). 매 step이 끝나면 첫 waypoint를 출발 state로, 마지막 waypoint를 goal state로 덮어씁니다.

논문의 algorithm은 이 DDPM 형태로 적혀 있지만 구현 설명은 sampling에 DDIM 5 step을 쓴다고 합니다. Trajectory B개를 batch로 한꺼번에 sampling합니다. B의 값은 논문에 없습니다.

### 4단계: Potential field로 밀기

마지막 denoising 단계, 즉 t < N_apf일 때는 noise를 넣기 전에 denoising한 평균에 척력을 더합니다.

```
d = x − NP(x, O)                         가장 가까운 장애물 점에서 waypoint로 향하는 벡터
F(x, O) = γ · exp( −‖d‖ / d_thresh ) · d / ‖d‖
τ_{t−1} = μ_t + F( μ_t , O ) + σ_t · ξ
```

`x`는 μ_t의 waypoint 하나입니다. `NP(x, O)`는 장애물 point cloud O에서 가장 가까운 점이고 KD-tree로 찾습니다. `d / ‖d‖`는 그 점에서 멀어지는 단위 방향입니다. `γ`가 세기를, `d_thresh`가 영향 범위를 정합니다. 힘은 장애물에서 가장 크고 지수적으로 줄어듭니다.

이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 작업 공간이 −1에서 1까지이고 γ = 0.05, d_thresh = 0.1이라고 합시다.

| 가장 가까운 장애물 점까지의 거리 | 밀리는 크기 |
|---|---|
| 0.05 | 0.05 × e^(−0.5) ≈ 0.030 |
| 0.10 | 0.05 × e^(−1) ≈ 0.018 |
| 0.20 | 0.05 × e^(−2) ≈ 0.007 |
| 0.50 | 0.05 × e^(−5) ≈ 0.0003 |

그래서 (0.30, 0.10)에 있는 waypoint의 가장 가까운 장애물 점이 (0.30, 0.05)라면 waypoint는 (0.30, 0.13)으로 옮겨집니다. 모든 것에서 작업 공간의 절반만큼 떨어진 waypoint는 눈에 띄게 움직이지 않습니다.

설계에서 짚어 둘 점이 세 가지 있습니다.

- **왜 마지막 step에서만 할까요?** Denoising 초반의 trajectory는 대부분 noise이고, noise를 장애물에서 밀어내는 것은 의미가 없습니다. 논문이 밝힌 목표는 제안된 trajectory를 "전체 trajectory 분포에 최소한으로만 간섭하면서" 장애물에서 떼어 놓는 것입니다.
- **APF의 local minimum 문제가 왜 생기지 않을까요?** 인력이 없고 potential에 대한 gradient descent도 없습니다. 경로는 diffusion model이 정합니다. APF는 이미 goal에 닿는 trajectory를 step마다 한 번 살짝 미는 역할만 합니다.
- **왜 값이 쌀까요?** Waypoint마다 nearest-neighbour 검색 한 번이면 되고 network를 거치는 gradient가 필요 없습니다. Encoder가 보는 것과 같은 point를 그대로 씁니다.

γ, d_thresh, N_apf의 값은 논문에 없습니다.

### 5단계: 장애물 집합 조합

모델이 energy 기반이므로 여러 조건의 guidance 항을 더해 합칠 수 있습니다.

```
e_comb = e_uncond + Σ_i  w_i · ( e_cond^i − e_uncond )
```

`e_cond^i`는 i번째 장애물 집합에 대한 조건부 gradient이고 `w_i`는 그 guidance scale입니다. 괄호 하나하나가 "장애물 집합 i가 바꾸고 싶어 하는 것"이고 이 변화들을 더합니다. 집합이 하나이고 w_1 = 1 + w이면 3단계의 식과 정확히 같습니다(우리가 확인한 것입니다).

논문은 이 방법으로 학습 때보다 큰 장면을 다룹니다. 3D 모델은 장애물 10개짜리 장면으로만 학습했습니다. Test time에 장애물 20개짜리 장면을 10개짜리 집합 둘로 나누어 각각 encoding하고 두 guidance 항을 더합니다.

![Figure 4. 상자와 구 모양 장애물이 모두 20개 있는 3D 장면. 장애물 10개짜리 배치 두 개를 조합해 만들었습니다. 주황 선이 초록 출발점에서 보라 goal까지 계획한 trajectory입니다. (논문 그림)](fig4.jpg)

Figure 4가 이렇게 조합한 장면입니다. 논문의 부록은 장애물 25개로 같은 실험을 반복하고, L자 모양 장애물이 있는 2D 장면도 보여 줍니다.

![Figure 8. 오목한 L자 모양 장애물(파랑)이 있는 2D 장면 두 개. 주황 trajectory가 초록 출발점에서 보라 goal까지 이어지며 안쪽 모서리를 돌아갑니다. (논문 부록 그림)](fig10.jpg)

Figure 8이 중요한 이유는 오목한 장애물이 potential field가 실패하는 교과서적인 사례이기 때문입니다. 두 예시에서 결합한 planner는 L자 모양을 돌아서 갑니다. 이 장면들에 대한 수치는 논문에 없습니다.

### 6단계: Pursuer에 맞춰 다듬기

Pursuer는 반지름 r_P인 구이고 evader를 향해 곧장 움직입니다.

```
p_{t+1} = p_t + Δt · v · k_p · ( s_t − p_t ) / ‖ s_t − p_t ‖
```

`p_t`와 `s_t`는 pursuer와 evader의 위치, `v`는 pursuer의 속력, `k_p`는 추격 강도를 정하는 gain입니다. Evader는 ‖τ(t) − p(t)‖ > r_safe를 유지해야 하고, pursuer는 r_detect 안에 있을 때만 보입니다.

논문은 먼저 당연한 해법을 언급합니다. 매 시점마다 pursuer의 현재 위치와 예측 위치를 조합할 장애물 집합 하나로 추가해서 3–5단계의 전체 sampler를 돌리는 것입니다. 그리고 이 방법은 "비교적 느리다"며 채택하지 않습니다. 그 대신 제안한 loop(논문의 Algorithm 2)는 매 iteration t에서 다음을 합니다.

1. Pursuer를 움직입니다.
2. 현재 plan τ_high에 작은 Gaussian noise를 더합니다. τ_M = τ_high + σ·ξ.
3. 이를 B번 복사해 후보 batch를 만듭니다.
4. Denoising을 M step 돌립니다(3단계와 같은 guidance 갱신). 마지막 step들에서 APF를 적용합니다. 정적 장애물에는 항상 적용하고, pursuer가 evader의 현재 waypoint에서 r_detect 안에 있으면 pursuer에도 적용합니다.
5. Smoothing을 하고 가장 좋은 후보를 골라 한 step 실행합니다(7단계).

논문의 표현으로는 이 과정이 "완전한 reverse diffusion 대신 현재 trajectory에서 출발해 denoising을 몇 step만 돌리는 것"에 해당합니다. 작은 noise가 있어야 plan이 바뀔 수 있습니다. Noise가 현재 trajectory를 살짝 흐리게 만들고, denoiser가 이를 **가까이 있는** 깨끗한 trajectory로 다시 끌어당기는데, 그 trajectory는 pursuer의 반대편으로 지나갈 수도 있습니다. σ, M, B의 값은 논문에 없습니다.

### 7단계: Smoothing, 선택, 실행

**Smoothing.** 이미 실행한 state와 새로 계획한 state가 만나는 지점에서는 값이 튈 수 있습니다. Algorithm 3은 n step짜리 짧은 구간(실험에서는 2 또는 3)을 속도 제한을 건 직선 구간으로 바꿉니다.

```
v_tar  = ( pos_2 − pos_1 ) / ( n · Δt )
v_base = v_tar                         ‖v_tar‖ ≤ v_max 일 때
v_base = v_max · (v_tar의 방향)        그 외
w_k    = pos_1 + k · Δt · v_base ,     k = 1 … n
```

Waypoint `w_k`와 일정한 속도 `v_base`가 그 구간을 대신합니다. 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 두 위치가 0.3만큼 떨어져 있고 n = 3, Δt = 0.1, v_max = 0.8이라고 합시다. 그러면 v_tar = 1.0은 너무 빠르므로 v_base가 0.8로 제한되고, 새 waypoint 세 개는 직선 위의 0.08, 0.16, 0.24가 됩니다. 계획에서 튀었던 부분이 로봇이 실제로 낼 수 있는 속도에 맞게 줄어듭니다.

**선택.** 충돌하는 후보는 버립니다. 남은 것 중 cost가 가장 낮은 것을 고릅니다.

```
cost(τ) = w_l · L(τ) + w_s · S(τ)
```

`L`은 path 길이, `S`는 smoothness 척도이고 `w_l`, `w_s`는 각각의 가중치입니다(값은 없습니다).

**실행과 history.** Evader는 고른 trajectory의 다음 state로 움직입니다. 그 state를 history H에 추가합니다. 다음 iteration에서는 trajectory의 앞부분을 H로, 끝을 goal로 덮어씁니다. 3단계와 같은 hard conditioning이어서 denoiser는 앞으로의 부분만 다시 만듭니다. Evader가 goal에서 ε 안에 들어오면 loop가 끝납니다.

## 예시로 따라가기

**1부. Waypoint 하나가 다듬기 한 번을 거치는 과정.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 현재 plan의 waypoint 하나가 (0.00, 0.20)에 있습니다. Pursuer가 방금 감지 범위에 들어와 (0.00, 0.12)에 있고, 기둥에서 가장 가까운 점은 (0.30, 0.20)입니다.

| 단계 | 이 waypoint에 일어나는 일 |
|---|---|
| 작은 noise 추가 | (0.02, 0.19)로 옮겨집니다. |
| Guidance를 건 denoising | Network가 깨끗한 path 쪽으로 되돌립니다. Network는 point cloud로 기둥은 알지만 pursuer는 모릅니다. (0.01, 0.20)으로 돌아왔다고 합시다. |
| APF, 정적 장애물 | 가장 가까운 장애물 점이 0.29 떨어져 있습니다. 밀리는 크기 ≈ 0.05 × e^(−2.9) ≈ 0.003, 왼쪽 방향. 무시할 만합니다. |
| APF, pursuer | Pursuer가 0.08 아래에 있습니다. 밀리는 크기 ≈ 0.05 × e^(−0.8) ≈ 0.022, 위쪽 방향. Waypoint는 약 (0.01, 0.22)로 옮겨집니다. |
| 다음 iteration | 밀린 plan이 새 출발점이 됩니다. Pursuer가 가까이 머무는 동안 iteration마다 밀린 양이 쌓입니다. |

Pursuer는 network를 한 번도 거치지 않습니다. Potential field 안의 점 하나로만 존재하고, 그래서 이 단계가 쌉니다.

**2부. 논문의 추격 시뮬레이션.**

![Figure 5, 패널 (a): 제안 방법. 왼쪽부터 다섯 장면입니다. 회색 사각형이 장애물입니다. Evader는 초록 점(왼쪽 위)에서 출발해 연두색 safe zone 안의 보라 점에 도달해야 합니다. 빨간 원이 pursuer이고 연노랑 원이 감지 영역, 짙은 빨강 곡선이 pursuer가 지나온 경로입니다. 가는 주황 선이 evader의 현재 plan입니다. (논문 그림)](fig5.jpg)

Figure 5(a)를 왼쪽부터 읽어 봅시다(그림에서 읽은 내용입니다). 첫 장면의 plan은 직행 경로이고 pursuer의 영역을 그대로 통과합니다. Pursuer가 아직 감지되지 않았기 때문입니다. 2, 3번 장면에서는 pursuer가 evader 쪽으로 올라왔고 plan은 pursuer의 오른쪽으로 지나가도록 휘었습니다. 4, 5번 장면에서 evader는 오른쪽으로 계속 내려가고 pursuer는 그 뒤를 휘어 따라가며, evader가 safe zone에 도달합니다.

![Figure 5, 패널 (b): 같은 장면에서의 SAC policy. Evader가 출발점을 떠나 위쪽 가장자리를 따라가다가 오른쪽 위 장애물 근처에서 끝나고, 그동안 pursuer가 다가옵니다. Goal 쪽으로는 한 번도 방향을 틀지 않습니다. (논문 그림)](fig6.jpg)

Figure 5(b)는 같은 배치에서의 SAC baseline입니다. 논문은 이 배치를 처음 보는 장애물 구성이라고 설명합니다. Policy는 위쪽 벽을 따라 움직이다가 오른쪽 위 장애물 근처에서 멈춥니다. 논문은 SAC가 "처음 보는 구성에서 고전한다"고 요약합니다.

**3부. 하드웨어 실험.**

![Figure 7. 위: 실제 로봇이 실행한 trajectory. Evader(파랑)는 오른쪽 위에서 왼쪽 아래의 safe zone으로 가고, pursuer(빨강)는 그 뒤를 돌며 따라갑니다. 회색 사각형이 알려진 장애물 4개, 짙은 빨강 사각형이 처음 보는 장애물 2개입니다. 아래: 실험실 모습. 교통 콘이 장애물입니다. (논문 그림)](fig9.jpg)

Quanser QCar 두 대(IMU, RGB-D 카메라, LiDAR, motion capture marker를 갖춘 1/10 크기 차량)가 evader와 pursuer를 맡습니다. 6 m × 6 m 공간에 장애물이 6개 있고, 4개는 알려진 것이고 2개는 처음 보는 것입니다. Figure 7에서 파란 evader 경로는 처음 보는 장애물 두 개의 오른쪽을 지나 safe zone으로 휘어 들어갑니다. NVIDIA RTX 3080 Ti를 차에 연결한 상태에서 iteration 한 번에 0.15 s가 걸립니다.

## 결과

**정적 환경 실험 구성.** 장애물이 6개 또는 10개인 Maze2D입니다. 학습 때 보지 않은 장애물 배치 100개에서 평가하고 배치마다 start-goal 쌍이 20개입니다. Baseline은 넷입니다. 학습 데이터를 만든 고전적인 파이프라인인 **RRTC-GPMP**, asymptotically optimal한 sampling-based planner인 **BIT\***, Motion Planning Diffusion인 **MPD**, 그리고 APF를 뺀 이 논문의 모델인 **Diff-base**입니다. **Diff-APF**가 전체 방법입니다.

**Metric.**

- **Success rate**: sampling한 batch 안에 충돌 없는 trajectory가 하나라도 있는 planning 문제의 비율.
- **Collision intensity**: 충돌 상태인 waypoint의 비율.
- **Waypoint variance**: batch 안의 trajectory들이 서로 얼마나 다른지. 높을수록 경로가 다양합니다.
- **Path length**와 **computation time**(평균 sampling 시간).

**Maze2D, 장애물 6개**

| 방법 | Success % / collision intensity % | Waypoint variance / path length | 시간 (s) |
|---|---|---|---|
| RRTC-GPMP | 100.00 ± 0.00 / 0.00 ± 0.00 | 1.89 ± 0.27 / 1.78 ± 0.07 | 3.4 ± 0.02 |
| BIT\* | 99.55 ± 1.43 / 0.52 ± 0.13 | 0.28 ± 0.05 / 1.46 ± 0.06 | 0.32 ± 0.01 |
| MPD | 78.8 ± 9.06 / 7.94 ± 2.06 | 0.26 ± 0.08 / 1.58 ± 0.07 | 2.11 ± 0.03 |
| Diff-base | 99.80 ± 1.21 / 1.94 ± 1.17 | 1.56 ± 0.31 / 1.84 ± 0.08 | 0.29 ± 0.01 |
| Diff-APF | 100.00 ± 0.00 / 0.35 ± 0.19 | 1.75 ± 0.29 / 1.90 ± 0.09 | 0.47 ± 0.03 |

**Maze2D, 장애물 10개**

| 방법 | Success % / collision intensity % | Waypoint variance / path length | 시간 (s) |
|---|---|---|---|
| RRTC-GPMP | 100.00 ± 0.00 / 0.00 ± 0.00 | 2.40 ± 0.37 / 1.87 ± 0.08 | 3.43 ± 0.03 |
| BIT\* | 99.80 ± 1.21 / 0.79 ± 0.16 | 0.50 ± 0.09 / 1.55 ± 0.08 | 0.32 ± 0.01 |
| MPD | 59.90 ± 13.35 / 11.57 ± 2.25 | 0.31 ± 0.19 / 1.58 ± 0.09 | 2.11 ± 0.02 |
| Diff-base | 92.80 ± 5.84 / 7.00 ± 1.63 | 1.02 ± 0.30 / 1.78 ± 0.10 | 0.3 ± 0.01 |
| Diff-APF | 99.85 ± 0.85 / 2.90 ± 1.07 | 1.94 ± 0.60 / 2.10 ± 0.22 | 0.6 ± 0.05 |

![Figure 3. 학습 때와 같은 종류의 회색 장애물과, 학습에 없던 빨간 장애물이 대각선 띠 모양으로 놓인 Maze2D 장면. 왼쪽: MPD의 trajectory(검정)가 빨간 띠를 그대로 가로지릅니다. 오른쪽: 이 논문의 trajectory(주황)는 돌아서 갑니다. (논문 그림)](fig3.jpg)

Figure 3은 MPD 행을 그림으로 보여 주는 사례입니다. 두 planner가 같은 출발점(왼쪽 위)과 goal(오른쪽 아래)을 잇습니다. MPD의 path는 새로 생긴 빨간 장애물을 무시하고, 제안한 planner는 그 위쪽 끝을 돌아갑니다.

**Pursuit-evasion.** 움직이는 pursuer가 있는 처음 보는 환경 하나에서, start-goal 쌍 100개씩 5번 실행합니다. **SAC**는 Soft Actor-Critic policy입니다. **Diff-SAPF**는 APF를 정적 장애물에만 적용하고 pursuer에는 적용하지 않습니다. **Score**는 goal 도달과 충돌 회피(장애물 또는 pursuer)를 합친 값인데 계산식은 논문에 없습니다. **PL**은 path 길이입니다.

| 방법 | Score % | Path length |
|---|---|---|
| SAC | 70.0 | 3.20 |
| Diff-base | 30.6 | 1.54 |
| Diff-SAPF | 57.6 | 1.65 |
| Diff-APF | 84.2 | 1.69 |

**Sampling step 수.** Ablation에서는 DDIM step 수를 5, 10, 20, 50으로 바꿉니다.

![Figure 6, 패널 (a)와 (b). 왼쪽: success rate. 오른쪽: collision intensity. 가로축은 DDIM sampling step 수입니다. 초록 = 장애물 6개의 Diff-base, 파랑 = 장애물 6개의 Diff-APF, 노랑 = 장애물 10개의 Diff-base, 보라 = 장애물 10개의 Diff-APF. 노란 막대와 보라 막대를 비교해 보세요. (논문 그림)](fig7.jpg)

![Figure 6, 패널 (c). DDIM step 수에 따른 sampling 시간(초). 색은 같습니다. 보라 막대(Diff-APF, 장애물 10개)는 50 step에서 약 6.7 s에 이릅니다. (논문 그림)](fig8.jpg)

Figure 6에서 노란 막대(APF 없음, 장애물 10개)는 step 수와 상관없이 success 약 93%, collision intensity 6–7% 근처에 머물고, 보라 막대(APF 있음)는 약 100%와 2–3% 근처에 머뭅니다. 아래 값은 그래프에서 읽은 근삿값입니다.

| DDIM step | Collision intensity %: base / APF (장애물 10개) | Sampling 시간 s: base / APF (장애물 10개) |
|---|---|---|
| 5 | 7.0 / 2.9 | 0.3 / 0.6 |
| 10 | 6.3 / 2.3 | 0.6 / 1.2 |
| 20 | 6.1 / 2.2 | 1.2 / 2.5 |
| 50 | 6.0 / 2.25 | 2.95 / 6.7 |

**로봇에서의 시간.** 이 방법은 iteration당 0.15 s이고 MPD는 0.73 s, BIT\*는 0.3 s입니다. SAC는 action당 0.0004 s이지만 trajectory가 아니라 action 하나를 출력합니다.

표를 읽는 법은 다음과 같습니다.

- **처음 보는 배치를 해결하는 것은 APF입니다.** 장애물 10개에서 success를 92.80%에서 99.85%로 올리고 collision intensity를 7.00%에서 2.90%로 줄입니다. Denoising step을 늘려서는 같은 효과가 나지 않습니다. Base 모델의 collision intensity는 5 step에서 50 step으로 가도 약 7.0%에서 6.0%로 움직일 뿐입니다(그래프에서 읽은 값).
- **APF는 다양성도 높입니다.** 장애물 10개에서 waypoint variance가 1.02에서 1.94로 늘어납니다. 밀어 주지 않으면 다양한 후보 중 상당수가 장애물을 스치고, 살아남은 것들은 서로 비슷하기 때문으로 보입니다(우리의 해석입니다).
- **공짜는 아닙니다.** Sampling 시간이 0.29에서 0.47 s로, 0.3에서 0.6 s로 늘고 path도 길어집니다(1.84 → 1.90, 1.78 → 2.10).
- **고전적인 planner와 비교하면 결과가 엇갈립니다.** RRTC-GPMP는 완벽하지만 3.4 s가 걸립니다. BIT\*는 Diff-APF만큼 성공하고(99.55%, 99.80%), 더 빠르고(0.32 s), path가 더 짧으며(1.46, 1.55), 장애물 10개에서는 collision intensity도 더 낮습니다(0.79% 대 2.90%). 이 표들에서 Diff-APF가 BIT\*보다 나은 점은 다양성(1.75 대 0.28)과 빠른 replanning 방식입니다.
- **"Success"는 batch 기준입니다.** Batch의 trajectory 하나만 충돌이 없어도 그 문제는 푼 것으로 셉니다. Collision intensity 2.90%는 개별 trajectory가 여전히 장애물에 닿는다는 뜻입니다.
- **추격 상황에서는 pursuer 항이 필수입니다.** APF가 전혀 없으면 점수가 30.6%입니다. 정적 장애물에만 APF를 쓰면 57.6%이고 여전히 SAC의 70.0%보다 낮습니다. Pursuer를 field에 넣어야 84.2%가 됩니다. SAC의 path는 약 두 배 깁니다(3.20 대 1.69).
- **Step을 늘리면 주로 시간만 늘어납니다.** 논문은 collision intensity가 20 step 이후 안정되고 sampling 시간은 5 step에서 50 step으로 갈 때 약 9배 늘어난다고 말합니다. 그래프에서 읽으면 9배는 base 모델에서 맞고, 장애물 10개에 APF를 쓴 경우에는 11배에 가깝습니다.
- **작은 불일치들.** 결론은 84.2%를 "success rate"라고 부르지만 표는 score라고 부릅니다. 시간도 절마다 다릅니다(MPD는 표에서 2.11 s, 로봇에서 0.73 s. 이 방법은 전체 sampling에 0.47–0.6 s, 다듬기 iteration당 0.15 s). 하드웨어가 다르고 다듬기 iteration이 전체 sampling보다 짧기 때문으로 보입니다. Figure 3의 캡션은 MPD를 "MDP"라고 적었습니다.

## 한계

저자들이 향후 과제로 밝힌 것은 다음과 같습니다.

- 장애물 수가 늘어날 때 **pursuit-evasion의 확장성**.
- **APF 파라미터를 손으로 정합니다.** 이를 학습하는 방법을 연구할 계획이라고 합니다.

우리가 보기에 눈에 띄는 점은 다음과 같습니다.

- **점 로봇입니다.** Trajectory는 점의 위치와 속도입니다. Heading도, 곡률 제한도, 차량의 footprint도 없습니다. 하드웨어는 차량형 로봇인데도 그렇습니다. 동역학적 제약은 smoothing 단계의 속도 제한뿐입니다.
- **작고 성긴 환경입니다.** 정사각형 작업 공간에 상자 모양 장애물 6–10개, 그리고 콘 6개가 놓인 6 m × 6 m 실험실입니다. 좁은 통로에 해당하는 것이 없습니다.
- **충돌이 없는 것은 아닙니다.** 장애물 10개에서 waypoint의 2.90%가 여전히 충돌하고, 충돌은 waypoint에서만 검사합니다.
- **Network 뒤에서 밉니다.** Waypoint를 옆으로 옮기면 network가 만든 매끄러움과 위치-속도 사이의 일관성이 깨질 수 있습니다. 논문은 이를 측정하지 않았습니다.
- **가장 가까운 점만 봅니다.** 두 장애물 사이의 waypoint는 더 가까운 쪽에서 밀려나고, 그러다 반대쪽 장애물로 다가갈 수 있습니다. 점을 표면뿐 아니라 내부에서도 sampling하므로, 이미 장애물 안에 들어간 waypoint가 밀리는 방향이 바깥쪽이라는 보장도 분명하지 않습니다. 이것은 우리의 해석이고 논문은 다루지 않습니다.
- **상대가 단순합니다.** Pursuer는 evader를 향해 곧장 가고 항상 더 느립니다. 환경은 하나만 시험했습니다. SAC baseline을 어떻게 학습했는지는 설명이 없습니다.
- **빠진 숫자가 많습니다.** γ, d_thresh, N_apf, B, M, 다듬기에 쓰는 noise σ, r_detect, r_safe, cost 가중치, score 계산식이 논문에 없습니다. 이 중 어느 것에 대한 ablation도 없습니다. 하드웨어 결과는 한 번의 실행입니다.

## 궁금할 만한 질문

**Q. Diffusion model이 이미 장애물을 보는데 potential field가 왜 필요한가요?**
학습한 모델은 본 적 없는 배치의 장애물을 대략적으로만 피하기 때문입니다. 처음 보는 장애물 10개에서 모델만 쓰면 waypoint의 7.00%가 충돌 상태로 남습니다. Potential field는 test time에 실제 장애물 점을 쓰는 결정론적 보정이고, 이 값을 2.90%로, success rate를 92.80%에서 99.85%로 바꿉니다.

**Q. Potential field는 local minimum으로 유명한데 왜 여기서는 문제가 되지 않나요?**
고전적인 실패는 로봇이 field를 따라가며 길을 찾다가 인력과 척력이 상쇄될 때 생깁니다. 여기서는 field가 길을 찾지 않습니다. Diffusion model이 양 끝이 고정된, 출발점에서 goal까지의 완전한 trajectory를 내놓고, field는 장애물에 가까운 waypoint만 옮깁니다. 부록에는 L자 모양 장애물을 제대로 처리한 장면이 두 개 있지만 수치는 없습니다.

**Q. 왜 흔히 쓰는 noise 예측 network가 아니라 energy 기반 모델인가요?**
조합을 위해서입니다. Energy를 쓰면 여러 장애물 집합의 guidance 항을 더할 수 있어서, 장애물 10개짜리 장면으로 학습한 모델이 20개나 25개짜리 장면에서 계획할 수 있습니다. 그 대가로 step마다 energy의 gradient를 얻기 위해 network에 backward pass를 한 번 더 해야 합니다.

**Q. 전체 sampling에 0.5초쯤 걸리는데 어떻게 0.15 s 만에 replanning하나요?**
처음부터 sampling하지 않기 때문입니다. 이미 가진 plan에 작은 noise를 넣고 denoising을 몇 step만 돌리므로, 경로를 찾는 작업의 대부분을 재사용합니다. Pursuer는 potential field만으로 처리하고 그 비용은 nearest-neighbour 검색 한 번입니다. 다듬기에 몇 step을 쓰는지는 논문에 없습니다.

**Q. APF가 없을 때 점수가 왜 SAC보다 훨씬 낮은 30.6%인가요?**
Diffusion model은 정적 장애물로 학습했고 pursuer를 받는 입력이 없습니다. APF가 없으면 loop 안에서 pursuer에 반응하는 것이 아무것도 없으므로, evader는 정적인 plan을 그대로 따라가다 잡힙니다. 이것은 ablation에 대한 우리의 해석이고 논문은 숫자만 보고합니다.

**Q. BIT\*를 계속 다시 돌리는 것보다 나은가요?**
정적 장면에 대해서는 논문의 표가 그렇다고 보여 주지 않습니다. BIT\*는 비슷하게 안정적이고 더 빠르며 path가 더 짧습니다. 로봇에서의 iteration당 시간은 0.15 s 대 0.3 s입니다. Pursuit-evasion 과제에서 replanning하는 BIT\*는 평가하지 않았으므로, 이 질문에 답해 줄 비교가 빠져 있습니다.

**Q. 재현하려면 무엇이 필요한가요?**
장애물 배치 2,000개에 대해 trajectory 약 백만 개를 만드는 MPD 방식의 데이터 파이프라인(RRT-Connect, B-spline, GPMP), 학습용 RTX 2080 Ti 한 장, 그리고 논문에 없는 hyperparameter에 대한 추정값이 필요합니다. 논문은 추가 실험과 영상이 있는 GitHub 저장소를 안내합니다.

## 실전 관점

**주차 스택에서의 위치.** Learned sampling 주차 planner가 쓰는 역할 분담과 같은 구조입니다. 학습한 쪽이 전역적인 모양을 주고 고전적인 쪽이 빡빡한 국소 부분을 처리합니다. Committed trajectory 분포를 학습하는 planner(IROS 2023)와 LA3T\*(T-ASE 2025)에서는 학습한 쪽이 sampling 분포이고 고전적인 쪽이 target tree를 쓰는 RRT\*입니다. 여기서는 학습한 쪽이 trajectory 전체를 내놓고 고전적인 쪽이 potential field입니다. 그대로 가져올 수 있는 요소가 두 가지 있습니다. 하나는 point cloud 조건입니다. 지도를 만드는 단계 없이 LiDAR 점을 장애물 입력으로 바로 쓸 수 있습니다. 다른 하나는 noise를 일부만 다시 넣어 다듬는 방식입니다. 통로에서 움직이는 차와 보행자에 대응할 때 이전 plan을 버리지 않고 재사용하는 replanning 방법입니다.

**실제 차에서 문제가 될 부분.**

- **Nonholonomic 제약.** 이 planner는 점을 움직입니다. Waypoint를 옆으로 미는 것은 차가 할 수 없는 움직임입니다. Continuous-curvature target-tree planner가 존재하는 이유인 continuous curvature가 어디에도 반영되어 있지 않습니다.
- **좁은 공간.** 주차는 양쪽 여유가 수십 cm인 상황입니다. 지수적으로 줄어드는 nearest-point 척력은 너무 약해서 효과가 없거나, path를 반대편 차 쪽으로 밀어 버립니다.
- **충돌률.** 충돌하는 waypoint가 2.90%이고 success를 batch에 깨끗한 trajectory가 하나 있는 것으로 정의한 수치는, 검증된 충돌 검사기가 뒤에 없으면 차량에 올릴 수 없습니다.
- **연산량.** Iteration당 0.15 s는 1/10 크기 차량에 RTX 3080 Ti를 연결해 잰 값이고 onboard 컴퓨터에서 잰 값이 아닙니다.
- **장면의 규모.** 학습 장면에는 작은 장애물이 6–10개 있습니다. 주차장 한 층에는 차와 기둥이 수백 개 있습니다. Guidance 항을 더하는 조합은 25개까지만 보여 주었습니다.

**일주일 안에 해 볼 실험.** Noise를 일부만 다시 넣는 아이디어는 potential field와 무관하므로 따로 떼어 시험해 봅니다. 2D 주차장에서 sampling-based planner의 출력으로 학습한 trajectory diffusion model을 하나 준비합니다. 통로에 움직이는 장애물을 넣고, network 평가 횟수를 같게 맞춘 두 가지 replanning 방식을 비교합니다. Noise에서 전체를 다시 sampling하는 방식과 "작은 noise를 넣고 k step denoising"하는 방식입니다. 연속한 주기 사이에 plan이 얼마나 튀는지, 얼마나 자주 feasible한 상태를 유지하는지를 잽니다. 그다음 논문의 점 단위 밀기 대신 충돌 검사기를 batch에 대한 선택 필터로 써 봅니다. 이렇게 하면 모델이 배운 kinematics가 유지됩니다.

**논문 아이디어.** 마지막 step의 보정을 곡률을 고려하는 방식으로 바꾸는 것입니다. Waypoint를 하나씩 옮기는 대신, 거의 denoising된 trajectory를 continuous-curvature path의 집합으로 projection하거나 마지막 구간을 target tree에 넘겨서, 출력이 처음부터 주행 가능한 것이 되게 합니다. "경로는 diffusion, 주차 칸 진입은 target tree, 동적 대상은 re-noising"이라는 구체적인 hybrid가 되고, 이 논문의 점 모델을 적용할 수 없는 좁은 주차 환경에서 평가할 수 있습니다. 저자들이 남긴 과제인 APF 파라미터 학습은 그보다 작은 두 번째 방향입니다.

## 용어 정리

- **Energy-based diffusion model**: network가 scalar energy를 출력하는 diffusion model. Noise 예측은 그 energy를 sample에 대해 미분한 gradient입니다.
- **Classifier-free guidance (CFG)**: network 하나의 조건부 예측과 조건 없는 예측 사이를 외삽해 조건의 효과를 강화하는 sampling 방법.
- **Artificial potential field (APF)**: 장애물은 밀어내고 goal은 끌어당기는 반응형 planning 방법. 여기서는 지수 함수 형태의 척력만 씁니다.
- **Compositional sampling**: 여러 조건(여기서는 장애물 집합)의 guidance 항을 더해 sample이 모든 조건을 지키게 하는 것.
- **Hard conditioning**: denoising step이 끝날 때마다 정해진 waypoint(출발점, goal, 실행한 history)를 알려진 값으로 덮어쓰는 것.
- **Collision intensity**: 장애물 안에 있는 waypoint의 비율.
- **Pursuit-evasion**: pursuer가 잡으려 하는 동안 evader가 goal에 도달해야 하는 과제.
- **DDIM**: diffusion model을 학습할 때보다 훨씬 적은 step으로 깨끗한 sample에 도달하는 sampler(여기서는 100 대신 5).
