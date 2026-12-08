> **TL;DR** KISS-ICP는 가장 오래된 도구인 point-to-point ICP로 LiDAR odometry를 만들고, 그 주변에 근거가 분명한 네 가지만 더합니다. Deskewing을 겸한 motion prediction, voxel subsampling, adaptive threshold, robust kernel입니다. 파라미터 7개, IMU 없이, 설정 하나로 KITTI에서 translational error 0.50%를 기록해 파라미터가 30–107개인 시스템과 비슷한 수준이고, 자동차, 드론, 세그웨이, 손에 든 LiDAR에서 설정을 바꾸지 않고 그대로 돌아갑니다.

> **고전인 이유:** Baseline의 기준을 다시 세웠습니다. 이 논문 이후로 새 LiDAR odometry 기법은 튜닝하지 않은 단순한 오픈소스 ICP보다 낫다는 것부터 보여야 하고, 그 비교 대상으로 보통 KISS-ICP를 씁니다.

| 한눈에 보기 | |
|---|---|
| **과제** | LiDAR odometry. IMU도, loop closure도, 센서별 튜닝도 없이 scan마다 센서의 움직임을 추정합니다 |
| **입력 → 출력** | LiDAR scan의 연속(deskewing을 하려면 점마다 timestamp 필요) → scan마다 6-DoF pose, 그리고 local voxel map |
| **핵심 아이디어** | Registration을 "실제 움직임이 예측에서 얼마나 벗어났는가"로 보고, 과거에 벗어난 크기로 매칭 threshold와 kernel scale을 정합니다 |
| **실험 환경** | KITTI와 MulRan(자동차), Newer College(손에 든 장치), NCLT(세그웨이). 드론과 Livox LiDAR 결과도 지도로 제시. 어디서나 같은 파라미터 7개 |
| **대표 결과** | KITTI seq. 00–10에서 relative translational error 0.50%로 표에서 가장 낮음. MulRan은 모든 sequence에서 1위. KITTI raw scan에서 38 Hz |
| **코드** | 오픈소스: github.com/PRBonn/kiss-icp |

## 왜 이 논문인가

새 차에 LiDAR를 달았고 오늘 밤 안에 odometry (주행 거리 추정)를 돌려야 한다고 해 봅시다. 잘 알려진 기법(LOAM 계열 feature, surfel, mesh, continuous-time trajectory)에는 모두 센서 하나와 데이터셋 하나에 맞춰 튜닝한 설정 파일이 딸려 있습니다. 그 차에서는 edge 검출기가 edge를 너무 적게 찾고, 1 m로 고정된 매칭 threshold는 그 차의 속도에 맞지 않으며, motion compensation은 아직 calibration하지 않은 IMU를 요구합니다.

KISS-ICP는 그 많은 장치 가운데 정말 필요한 것이 얼마나 되는지 묻습니다. 답은 "기본만 제대로 하면 거의 필요 없다"입니다. Planning을 하다가 SLAM으로 넘어오는 사람이 처음 읽을 LiDAR 논문으로 가장 좋습니다. 모든 설계를 튜닝 결과가 아니라 차량이 움직이는 방식과 스캐너가 데이터를 기록하는 방식에서 이끌어 내기 때문입니다.

![Figure 1. 같은 파라미터로 네 가지 플랫폼에서 만든 지도입니다. 자동차(MulRan 데이터셋), 드론, 세그웨이(NCLT 데이터셋), 손에 든 Livox LiDAR입니다. 파란색이 지도, 노란색이 가장 최근 scan입니다. 노란 scan의 모양이 서로 얼마나 다른지 보세요. 자동차는 고리가 촘촘하고 세그웨이는 듬성듬성합니다. (논문 그림)](fig1.jpg)

Figure 1은 논문의 주장을 그림 한 장에 담은 것입니다. 네 패널은 아래에서 하나씩 확대해 다시 봅니다.

## 먼저 알아둘 것

- **LiDAR odometry.** 새 scan을 이전에 본 것과 맞춰서 센서가 어떻게 움직였는지 추정하는 일입니다. 바로 앞 scan 하나에만 맞추는 것보다 최근 scan을 모은 작은 지도에 맞추는(scan-to-map) 쪽이 더 안정적입니다. Loop closure (루프 폐합)가 없으므로 오차가 조금씩 쌓이는데, 이것이 drift입니다.
- **ICP.** Iterative Closest Point의 줄임말입니다. 새 scan의 각 점을 지도에서 가장 가까운 점과 짝짓고, 짝들이 서로 겹치게 하는 강체 운동을 계산해 적용합니다. 변화가 없어질 때까지 이를 반복합니다. **Point-to-point** ICP는 짝지은 두 점 사이의 거리를 줄입니다. **Point-to-plane** ICP는 점에서 주변 표면까지의 거리를 줄이며, 그러려면 점마다 법선이 필요합니다. 법선은 이웃 점들로 추정해야 하고, 그 추정에도 파라미터가 들어갑니다.
- **강체 변환, 회전, Exp/Log.** Pose T = (R, t)는 회전 R과 이동 t로 이루어집니다. 작은 회전은 3차원 벡터로도 쓸 수 있습니다. 벡터의 방향이 회전축이고 길이가 회전각입니다. `Log`는 회전 행렬을 이 벡터로 바꾸고 `Exp`는 다시 행렬로 되돌립니다. 이 표현 덕분에 "이 회전의 절반"을 구할 수 있습니다. 벡터를 반으로 줄인 뒤 `Exp`를 적용하면 됩니다.
- **Motion distortion과 deskewing.** 회전형 LiDAR는 한 번 sweep하는 데 0.05–0.1 s가 걸립니다. 그동안 차가 움직이면 첫 점과 마지막 점을 서로 다른 위치에서 측정하게 되어 scan이 휘어집니다. Deskewing은 센서가 멈춰 있었다면 각 점이 있었을 위치로 점을 옮기는 보정입니다.
- **Outlier, threshold, robust kernel.** 짝 가운데 일부는 틀립니다. 움직이는 차 위의 점이나 실제 짝이 없는 점이 그렇습니다. 흔히 쓰는 방어 수단은 두 가지입니다. 거리 threshold는 너무 멀리 떨어진 짝을 버립니다. Robust kernel (M-estimator의 하나, 여기서는 Geman-McClure)은 짝의 거리가 멀수록 그 짝의 영향력을 줄입니다.
- **Constant velocity model (등속 모델).** 가장 단순한 motion prediction입니다. 로봇이 다음 0.1 s 동안 직전 0.1 s와 똑같이 움직인다고 가정합니다. 이 예측을 틀리게 만드는 것은 가속뿐입니다.

## 문제

LiDAR odometry의 각 계열에는 다른 로봇에서 바로 쓰기 어렵게 만드는 가정이 깔려 있습니다.

| 접근 | 방식 | 한계 |
|---|---|---|
| Feature 기반 (LOAM, LeGO-LOAM, F-LOAM) | Edge 점과 plane 점을 뽑아 그것만 registration합니다 | 추출 과정을 센서 해상도와 환경 구조에 맞춰 손으로 튜닝해야 합니다 |
| 표면 모델에 대한 point-to-plane (SuMa, IMLS-SLAM, mesh) | Surfel, implicit surface, 삼각형에 맞춥니다 | 법선이 필요합니다. 법선 추정에 파라미터가 더 들어가고, scan이 듬성듬성하거나 노이즈가 크면 법선을 믿기 어렵습니다 |
| Multi-metric (MULLS) | 여러 종류의 feature와 metric을 함께 씁니다 | 결과는 좋지만 실행할 때마다 많은 파라미터를 튜닝해야 합니다 |
| Continuous time (CT-ICP) | Registration 과정에서 sweep 내부의 움직임까지 추정합니다 | 더 복잡하고, 로봇의 motion profile을 미리 알아야 합니다 |

여기에 더해 거의 모든 ICP가 **고정된** 매칭 threshold(흔히 1 m나 2 m)와 고정된 최대 반복 횟수를 씁니다. 알맞은 threshold는 초기값이 얼마나 틀릴 수 있는지, 주변에 움직이는 물체가 얼마나 많은지, 그리고 어느 정도는 센서 노이즈에 따라 달라지므로 고속도로와 캠퍼스에서 값이 다릅니다.

저자들이 설정 파일의 항목을 세어 보니 MULLS는 파라미터가 107개, SuMa는 49개, CT-ICP는 30개였습니다. 저자들이 아는 한, 센서와 motion profile, 로봇 종류가 바뀌어도 튜닝 없이 바로 돌아가는 3D LiDAR odometry는 없었습니다.

## 핵심 아이디어

Registration을 "임의의 두 point cloud를 맞추는 일"로 보지 않습니다. 움직이는 로봇에게 registration은 **실제 움직임이 예측한 움직임과 얼마나 달랐는가**를 구하는 일입니다.

차량은 순간이동하지 않습니다. 0.1 s 동안에는 직전 0.1 s와 거의 똑같이 움직이고, 예측을 틀리게 만드는 것은 가속뿐입니다. 여기서 두 가지가 따라 나옵니다.

1. 예측이 좋은 초기값을 줍니다. IMU 없이 scan을 deskewing하기에도 충분합니다.
2. 과거에 ICP가 보정한 양을 보면 예측이 보통 얼마나 틀리는지 알 수 있습니다. 이 값으로 짝을 얼마나 멀리까지 찾을지, outlier를 얼마나 강하게 억제할지를 정합니다. 손으로 튜닝하는 값은 없습니다.

**비유.** 배의 항해사는 속도와 방향으로 다음 위치를 예측하고(dead reckoning), 해안을 보고 그 위치를 보정합니다. 바다가 잔잔하면 보정량이 아주 작습니다. 그래서 항해사는 등대가 있어야 할 곳 근처만 살피고, 멀리 떨어진 불빛은 무시합니다. 폭풍에 배가 이리저리 밀린 뒤라면 보정량이 컸을 것이고, 항해사는 더 넓은 범위를 살핍니다. KISS-ICP도 같은 방식으로 탐색 반경을 정합니다.

| | 일반적인 파이프라인 | KISS-ICP |
|---|---|---|
| Registration 대상 | Feature 또는 법선이 있는 점 | 점 좌표 그대로 |
| Deskewing | IMU 또는 continuous-time 최적화 | Constant velocity model |
| 매칭 threshold | 고정값, 데이터셋마다 튜닝 | 과거 예측 오차의 3σ |
| Kernel scale | 고정값 | 같은 통계에서 얻은 σ/3 |
| 종료 조건 | 최대 반복 횟수 | "보정량이 γ보다 작다" 하나뿐 |
| 파라미터 수 | 30–107개 | 7개 |

## 작동 방식

```flow
1. 예측 | Constant velocity model이 직전 두 pose로 속도와 예측 pose를 계산합니다.
2. Deskewing | 각 점을 sweep 안의 timestamp에 맞춰 옮깁니다.
3. 두 번 subsampling | 지도 갱신용은 voxel 크기 0.5·v, registration용은 1.5·v로 줄이고, voxel마다 원래 점 하나를 남깁니다.
4. Adaptive threshold로 매칭 | Local map에서 가장 가까운 점을 찾고, 거리가 τ = 3σ보다 가까운 짝만 받아들입니다.
5. Robust point-to-point ICP | Kernel로 가중한 거리를 최소화하고, 보정량이 γ보다 작아질 때까지 반복합니다.
6. 갱신 | Scan을 voxel map에 넣고, r_max보다 먼 voxel을 지우고, 이번 보정량의 크기를 기록합니다.
```

논문에는 파이프라인 그림이 없으므로 위 flow가 이 절의 지도 역할을 합니다. 이 과정을 scan마다 한 번씩 수행합니다.

### 1단계: 예측

**입력:** 직전 두 pose T_{t−1} = (R_{t−1}, t_{t−1})과 T_{t−2}. **출력:** 예측 운동 T_pred, 선속도 v, 각속도 ω.

```
T_pred = ( R_{t−2}ᵀ R_{t−1} ,  R_{t−2}ᵀ (t_{t−1} − t_{t−2}) )

v = R_{t−2}ᵀ (t_{t−1} − t_{t−2}) / Δt
ω = Log( R_{t−2}ᵀ R_{t−1} ) / Δt
```

T_pred는 직전 두 scan 사이에 센서가 움직인 양을 센서 자신의 좌표계로 쓴 것입니다(R_{t−2}ᵀ를 곱하는 이유가 이것입니다). 예측은 "같은 운동을 한 번 더 한 것"입니다. Sweep 시간 Δt(0.05 s 또는 0.1 s)로 나누면 속도가 됩니다.

예를 들어 10 Hz LiDAR에서 직전 두 scan 사이에 차가 앞으로 1.0 m 가고 왼쪽으로 1° 돌았다고 합시다. 그러면 v는 전방 10 m/s, ω는 수직축 기준 10°/s입니다. 새 scan의 예측 pose는 거기서 다시 1.0 m 앞, 1° 왼쪽입니다.

왜 constant velocity일까요? 논문은 이유를 두 가지 듭니다. 추가 센서도 시간 동기화도 필요 없어서 어떤 플랫폼에서나 쓸 수 있습니다. 그리고 10–20 Hz에서는 sweep 한 번 동안 가속 때문에 생기는 차이가 "꽤 작고", 실험이 이를 뒷받침합니다. 논문은 wheel odometry나 IMU로 v와 ω를 구해도 되고, 그래도 나머지는 그대로라고 밝힙니다.

### 2단계: Deskewing

**입력:** 점마다 상대 timestamp s_i ∈ [0, Δt]가 붙은 raw scan, 그리고 (v, ω). **출력:** 보정된 scan P*.

```
p*_i = Exp(s_i · ω) · p_i + s_i · v
```

Sweep이 시작되고 s초 뒤에 측정한 점은, 센서가 s초 동안 돈 각도만큼 회전시키고 s초 동안 이동한 거리만큼 옮긴다는 뜻입니다. 이렇게 하면 모든 점이 한순간에 측정한 것처럼 표현됩니다.

앞의 예를 이어 가겠습니다(v = 10 m/s, ω = 10°/s, Δt = 0.1 s). Sweep 중간인 s = 0.05 s에 측정한 점은 0.5° 회전시키고 0.5 m 옮깁니다. 맨 끝에 측정한 점은 1 m를 옮깁니다. 즉 deskewing을 하지 않으면 시속 36 km로 찍은 scan은 첫 점과 마지막 점 사이가 최대 1 m 휘어 있습니다. ICP에 기대하는 정확도보다 훨씬 큰 값입니다.

IMU도, 센서 간 시간 동기화도, bias 추정도 필요 없습니다. 논문이 붙인 조건은 하나입니다. Sweep의 시작과 끝 사이의 움직임이 작아야 합니다.

### 3단계: 두 번 subsampling

**입력:** deskewing한 scan P*. **출력:** 점 수를 줄인 point cloud 두 개. 지도용 P*_merge와 registration용 P̂*입니다.

Keypoint는 뽑지 않습니다. Keypoint 추출에는 환경에 따라 달라지는 파라미터가 필요하기 때문입니다. Voxel grid로 scan의 점 수를 줄이기만 하며, 논문은 이 방법("double downsampling")을 CT-ICP에서 가져왔다고 밝힙니다.

- 먼저 voxel 크기 α·v = 0.5·v로 줄입니다. 이 point cloud P*_merge는 registration이 끝난 뒤 지도에 넣습니다.
- 이어서 P*_merge를 β·v = 1.5·v로 한 번 더 줄입니다. 더 작아진 이 point cloud P̂*로 ICP를 돌리므로 ICP가 빨라집니다.

여기서 v는 지도의 voxel 크기(6단계)이고 v = 0.01·r_max입니다. r_max = 100 m인 센서라면 1 m입니다. 따라서 지도용 point cloud에는 0.5 m 정육면체마다 점이 최대 하나, registration용에는 1.5 m 정육면체마다 최대 하나 남습니다.

중요한 세부 사항이 하나 있습니다. Voxel마다 voxel 중심이 아니라 **원래 점** 하나(처음 들어온 점)를 남깁니다. 대부분의 라이브러리는 중심을 돌려줍니다. 중심은 레이저가 실제로 측정한 점이 아니어서, 중심을 쓰면 이산화 오차가 더해집니다. 그래서 줄인 point cloud는 원래 scan의 진짜 부분집합입니다.

![Figure 1의 왼쪽 위 패널(자동차, MulRan). 파란색이 local map, 노란색이 가장 최근 scan입니다. Scan은 도로 위의 촘촘한 고리들이고, 차에 가까울수록 고리 간격이 좁습니다. Voxel subsampling은 이렇게 과하게 찍힌 가까운 고리만 솎아 내고, 듬성듬성한 먼 점은 그대로 둡니다. (논문 그림)](fig4.jpg)

자동차 패널의 노란 고리를 보십시오. 센서 근처에서는 고리가 거의 붙어 있어서, 도로 몇 제곱미터를 점 수천 개가 표현합니다. Voxel마다 점 하나만 남기면 이 중복이 사라지고 밀도가 대체로 고르게 됩니다. "고리"가 무엇인지 아는 규칙은 전혀 필요하지 않습니다.

### 4단계: Adaptive threshold로 매칭

**입력:** registration용 point cloud, local map, 과거 ICP 보정량의 기록. **출력:** 거리가 τ보다 가까운 점 짝 (s, q).

이 논문의 핵심입니다. Scan은 직전 scan이 아니라 **local map**(6단계)에 맞춥니다. Frame-to-map이 더 안정적이고 robust하기 때문입니다. 각 점은 지도의 voxel grid에서 가장 가까운 점을 찾고, 두 점 사이의 거리가 threshold τ보다 가까울 때만 짝으로 남깁니다.

τ는 어떻게 정해야 할까요? 논문의 논리는 이렇습니다. Scan은 이미 예측만큼 옮겨져 있습니다. 예측이 완벽했다면 정적인 점은 지도 위에 정확히 겹칩니다. 따라서 올바른 짝이 가질 수 있는 거리는 **예측이 얼마나 틀릴 수 있는가**로 제한됩니다. 그리고 이 값은 과거에서 잴 수 있습니다. Scan을 하나 처리한 뒤의 ICP 보정량 ΔT = (ΔR, Δt)가 바로 그 scan의 예측 오차이기 때문입니다.

보정량 ΔT만큼이면 점 하나가 최대 얼마나 움직일 수 있을까요?

![Figure 2. 최대 거리 r_max에 있는 점 p입니다. 각도 θ만큼의 회전 오차 ΔR은 점을 호를 따라 옮기고, 그 현의 길이가 δ_rot입니다. 이동 오차 Δt는 점을 δ_trans만큼 옮깁니다. 둘의 합 δ(ΔT)가, 어떤 점이든 예측 위치에서 벗어날 수 있는 최대 거리입니다. (논문 그림)](fig2.jpg)

```
δ_rot(ΔR)   = 2 · r_max · sin(θ / 2),    θ = arccos( (tr(ΔR) − 1) / 2 )
δ_trans(Δt) = ‖Δt‖
δ(ΔT)       = δ_rot + δ_trans
```

Figure 2를 따라 풀어 쓰면 이렇습니다. θ는 회전 오차의 각도입니다. 거리 r에 있는 점이 θ만큼 돌면 길이 2·r·sin(θ/2)인 현을 따라 움직입니다. 논문은 가장 나쁜 경우인 최대 거리 r_max의 점을 기준으로 삼습니다. 이동 오차는 모든 점을 ‖Δt‖만큼 옮깁니다. 삼각 부등식에 따라 어떤 점이든 실제 변위는 이 둘의 합을 넘지 않으므로, δ는 scan 전체에 대한 상한입니다.

논문은 r_max 대신 점마다 자기 거리를 쓰는 방법도 시험했습니다. 결과는 달라지지 않았고 실행 시간만 3배가 되어 r_max를 그대로 씁니다.

다음으로 과거의 δ를 숫자 하나로 요약합니다.

```
σ_t = sqrt( (1 / |M_t|) · Σ_{i ∈ M_t} δ(ΔT_i)² ),     M_t = { i < t : δ(ΔT_i) > δ_min }

τ_t = 3 · σ_t          (매칭 threshold)
κ_t = σ_t / 3          (kernel scale, 5단계에서 사용)
```

σ는 지금까지의 δ 가운데 δ_min = 0.1 m보다 컸던 값들의 RMS (제곱 평균의 제곱근)입니다. 논문은 δ가 표준편차 σ인 Gaussian을 따른다고 보고 3-sigma 범위를 threshold로 씁니다. δ_min으로 거르는 이유가 있습니다. 로봇이 오래 멈춰 있거나 일정한 속도로 오래 달리면 δ ≈ 0인 값이 길게 이어지고, 이를 그대로 넣으면 σ가 0 가까이 줄어 threshold가 쓸모없을 만큼 좁아집니다.

기록이 아직 없을 때는 τ를 τ₀ = 2 m로 시작합니다. 부드럽게 주행하면 threshold가 좁아져 움직이는 물체를 걸러 내고, 급제동이나 급회전을 하면 threshold가 저절로 넓어집니다. 아래 예시에서 숫자로 확인합니다.

### 5단계: Robust point-to-point ICP

**입력:** registration용 point cloud P̂*, 예측, 지도, τ와 κ. **출력:** 새 scan의 pose T_t.

먼저 point cloud를 예측이 말하는 위치로, global 좌표계에서 옮깁니다.

```
S = { s_i = T_{t−1} · T_pred · p  :  p ∈ P̂* }
```

그다음 ICP를 반복합니다. j번째 반복에서 각 s는 τ 안에서 가장 가까운 지도 점 q를 찾고, solver는 다음 보정량을 계산합니다.

```
ΔT_est,j = argmin_T  Σ_{(s,q)}  ρ( ‖T·s − q‖ )

ρ(e) = (e² / 2) / (κ + e²)
```

짝지은 점들을 서로 겹치게 하는 강체 운동 T를 찾되, 각 짝의 거리 e를 Geman-McClure kernel ρ에 통과시킨다는 뜻입니다. e가 작으면 ρ는 e²처럼 커집니다(일반 least squares와 같습니다). e가 크면 ρ는 상수 1/2에 가까워지며 평평해집니다. 멀리 떨어진 짝을 조금 더 가깝게 옮겨 봐야 얻는 것이 거의 없으므로, solver는 그 짝에 신경 쓰지 않게 됩니다. "크다"가 어디서부터인지는 scale κ = σ/3이 정하고, 이 값은 threshold와 같은 σ를 따라갑니다.

Kernel의 감을 잡아 보겠습니다. κ = 0.13일 때 0.05 m 떨어진 짝은 완벽한 짝 대비 96%의 weight를 갖고, 0.36 m 떨어진 짝은 약 25%, 0.9 m 떨어진 짝은 약 2%를 갖습니다(kernel 식에서 weight κ²/(κ + e²)²로 우리가 계산한 값입니다).

반복이 끝날 때마다 점을 s ← ΔT_est,j · s로 갱신하고 짝을 다시 찾습니다. 안쪽 최소화를 어떤 solver로 푸는지는 논문에 나와 있지 않으므로 오픈소스 코드를 참고해야 합니다.

**종료 조건.** 적용한 보정량이 γ = 10⁻⁴보다 작아지면 반복을 멈춥니다. 반복 횟수에는 상한을 두지 않습니다. 저자들은 상한을 두면 알고리즘이 좋은 해를 항상 찾지는 못했다고 설명합니다.

**최종 pose**는 세 부분을 곱한 것입니다.

```
T_t = ΔT_icp · T_{t−1} · T_pred ,      ΔT_icp = 모든 ΔT_est,j 의 곱
```

직전 pose에서 출발해, 센서 좌표계에서 예측 운동을 적용하고, global 좌표계에서 ICP 보정 전체를 적용한다는 뜻입니다. 보정을 global 좌표계에서 하는 이유는 속도입니다. 반복마다 점을 한 번만 변환하면 됩니다.

직접 구현할 때 놓치기 쉬운 단계가 하나 있습니다. 4단계의 threshold에는 **local** 좌표계에서 본 deviation이 필요하므로, global 보정량을 먼저 변환합니다.

```
ΔT_t = (T_{t−1} · T_pred)⁻¹ · ΔT_icp · (T_{t−1} · T_pred)
```

이 ΔT_t가 δ(ΔT)에 들어가고, 다음 scan의 σ 계산에 쓰입니다.

### 6단계: Local map 갱신

**입력:** P*_merge와 새 pose T_t. **출력:** 갱신된 지도.

지도는 hash table에 저장한 voxel grid입니다(3D 배열을 쓰면 빈 공간에 메모리를 낭비합니다). Voxel 한 변의 길이는 v = 0.01·r_max이고, voxel 하나에는 점을 최대 N_max = 20개까지 담습니다.

- P*_merge의 점을 T_t로 변환해 넣습니다.
- 이미 점이 20개 있는 voxel은 갱신하지 않습니다.
- 현재 pose에서 r_max보다 먼 voxel은 지웁니다.

그래서 아무리 오래 주행해도 메모리 사용량이 일정 수준을 넘지 않고, 지도는 항상 센서가 지금 볼 수 있는 범위 정도를 덮습니다. Voxel마다 실제 점을 20개까지 유지하는 것이 point-to-point 매칭이 통하는 이유입니다. Scan 점에서 가장 가까운 지도 점이 거친 voxel 중심이 아니라 몇 cm에서 몇십 cm 떨어진 실제 표면 점이 되기 때문입니다(뒤 문장은 우리의 해석입니다). 논문은 hash table을 VDB, octree, k-d tree로 바꿔도 된다고 덧붙입니다.

**파라미터 일곱 개 전부**입니다. 모든 실험에 같은 값을 씁니다.

| 파라미터 | 값 | 쓰이는 곳 |
|---|---|---|
| 초기 threshold τ₀ | 2 m | 4단계 |
| 최소 deviation δ_min | 0.1 m | 4단계 |
| Voxel당 최대 점 수 N_max | 20 | 6단계 |
| 지도 voxel 크기 v | 0.01·r_max | 3, 6단계 |
| Merge factor α | 0.5 | 3단계 |
| Registration factor β | 1.5 | 3단계 |
| ICP 수렴 기준 γ | 10⁻⁴ | 5단계 |

최대 거리 r_max는 센서의 특성이어서 파라미터로 세지 않습니다. 다만 논문도 환경에 따라 바꿀 수 있다고 인정합니다. 정확도가 떨어지는 먼 측정값을 쓰지 않으려는 경우가 그 예입니다.

## 예시로 따라가기

**1부. 자동차의 scan 하나를 손으로 계산해 보기.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. r_max = 100 m로 잡으면 지도 voxel은 1 m, 지도에 합칠 point cloud의 voxel은 0.5 m, registration용 voxel은 1.5 m입니다. LiDAR는 10 Hz로 돕니다.

**δ는 얼마나 클까요?** 차가 커브에 들어서면서 ICP가 예측을 yaw 0.2°, 거리 2 cm만큼 보정했습니다. 그러면 δ_rot = 2 × 100 × sin(0.1°) ≈ 0.35 m이고 δ = 0.37 m입니다. 각도 오차는 작아도 먼 점은 크게 움직입니다. 상한에서 회전 성분이 큰 비중을 차지하는 이유입니다.

**Threshold 계산.** 지금까지 0.1 m를 넘은 deviation이 0.37, 0.50, 0.25, 0.40 m였다고 합시다. RMS를 구하면 σ = 0.39 m이므로 τ = 1.17 m, κ = 0.13입니다.

**다음 scan의 점 세 개가 어떻게 처리되는지 보겠습니다.**

| 점 | 가장 가까운 지도 점까지의 거리 | 결과 |
|---|---|---|
| 건물 벽 위의 점 | 0.05 m | 매칭됨, 상대 weight 0.96 |
| 천천히 걷는 보행자 위의 점 | 0.9 m | 매칭됨, 상대 weight 0.02 |
| 옆을 지나가는 차 위의 점 | 1.5 m | τ를 넘어 매칭되지 않음 |

Weight는 kernel 식에서 계산했고, 완벽하게 맞는 짝의 weight가 1이 되도록 맞춘 값입니다. 크게 틀린 outlier는 threshold가 걸러 내고, 경계에 걸친 outlier는 kernel이 처리합니다.

**그다음 운전자가 급제동을 해서** 다음 보정에서 δ = 0.9 m가 나왔습니다. 다섯 값의 RMS는 0.53 m이므로 다음 scan에서는 τ가 1.60 m로 커집니다. 파라미터에는 아무도 손대지 않았습니다.

**직선 도로를 일정한 속도로 달리면 어떻게 될까요?** 보정에서 나오는 δ는 몇 cm 수준이고 δ_min = 0.1 m보다 작습니다. 이 값들은 기록에 넣지 않으므로 σ와 τ는 줄어들지 않고 그대로 유지됩니다.

**2부. 논문이 직접 한 실험.** 저자들은 KITTI에서 평균 가속도가 가장 큰 sequence(00)와 가장 작은 sequence(04)를 골라, 고정 threshold와 adaptive threshold를 비교했습니다. 값은 relative translational error(%)이고 낮을수록 좋습니다.

| Threshold τ | Seq. 00 | Seq. 04 | 00–10 평균 |
|---|---|---|---|
| 고정 0.3 m | 0.54 | 0.39 | 0.53 |
| 고정 0.5 m | 0.51 | 0.41 | 0.51 |
| 고정 1.0 m | 0.53 | 0.37 | 0.51 |
| 고정 2.0 m | 0.55 | 0.39 | 0.53 |
| **Adaptive** | **0.51** | **0.36** | **0.50** |

가장 좋은 고정값은 sequence 00에서 0.5 m, sequence 04에서 1.0 m이고, 각각 다른 sequence에서는 성능이 떨어집니다. Adaptive threshold는 지금 어느 sequence인지 모르는 채로 두 sequence 모두에서 가장 좋은 고정값과 같거나 더 낮은 오차를 냅니다. 차이가 얼마나 작은지도 눈여겨보십시오. 평균이 0.50 대 0.51–0.53입니다. Adaptive threshold의 가치는 정확도를 높이는 데보다, 튜닝해야 할 숫자 하나를 없애는 데 있습니다.

## 결과

**실험 구성.** 모든 실험에 설정 하나를 씁니다. 데이터셋은 KITTI(자동차), MulRan(한국에서 주행한 자동차, 다른 LiDAR), Newer College(손에 든 장치), NCLT(세그웨이)입니다. Baseline은 SuMa, F-LOAM, IMLS-SLAM, MULLS, CT-ICP입니다. Metric은 두 가지입니다.

- **Relative translational error** (KITTI metric): 이동한 거리 대비 drift를 퍼센트로 나타낸 값이고, trajectory의 여러 구간에 대해 평균합니다. 0.50%는 100 m당 약 0.5 m의 오차라는 뜻입니다. Relative rotational error는 같은 개념을 heading에 적용한 것입니다.
- **ATE** (absolute trajectory error): 추정 trajectory와 실제 trajectory 사이의 평균 거리입니다. Loop closure가 없으면 경로가 길수록 커집니다.

**KITTI benchmark** (데이터셋이 이미 deskewing한 scan이라 KISS-ICP와 CT-ICP의 deskewing을 끄고 실험). Relative translational error(%)입니다.

| 방법 | Pose graph SLAM | Seq. 00–10 | Seq. 11–21 (test) |
|---|---|---|---|
| SuMa++ | 예 | 0.70 | 1.06 |
| MULLS | 예 | 0.52 | 보고 없음 |
| CT-ICP | 예 | 0.53 | 0.59 |
| IMLS-SLAM | 아니오 | 0.55 | 0.69 |
| MULLS | 아니오 | 0.55 | 0.65 |
| F-LOAM | 아니오 | 0.84 | 1.87 |
| SuMa | 아니오 | 0.80 | 1.39 |
| **KISS-ICP** | 아니오 | **0.50** | 0.61 |

**MulRan**. Sequence마다 세 번 주행한 결과의 평균입니다. Relative error는 KITTI metric이고 translation(%), rotation 순서로 적었습니다. ATE는 translation(m), rotation(rad) 순서입니다. Sejong의 SuMa 결과는 논문 표에 없습니다.

| Sequence, 방법 | Relative error: trans. / rot. | ATE: trans. / rot. |
|---|---|---|
| KAIST, **KISS-ICP** | **2.28 / 0.68** | **17.40 / 0.06** |
| KAIST, MULLS | 2.94 / 0.86 | 37.24 / 0.11 |
| KAIST, F-LOAM | 3.43 / 0.99 | 46.17 / 0.15 |
| KAIST, SuMa | 5.59 / 1.73 | 43.61 / 0.14 |
| DCC, **KISS-ICP** | **2.34 / 0.64** | **15.16 / 0.05** |
| DCC, MULLS | 2.96 / 0.98 | 38.35 / 0.12 |
| DCC, F-LOAM | 3.83 / 1.14 | 42.70 / 0.13 |
| DCC, SuMa | 5.20 / 1.71 | 36.22 / 0.11 |
| Riverside, **KISS-ICP** | **2.89 / 0.64** | **49.02 / 0.08** |
| Riverside, MULLS | 5.42 / 2.21 | 91.16 / 0.16 |
| Riverside, F-LOAM | 5.47 / 1.18 | 138.09 / 0.22 |
| Riverside, SuMa | 13.86 / 2.13 | 227.24 / 0.38 |
| Sejong, **KISS-ICP** | **4.69 / 0.70** | **1369.54 / 0.33** |
| Sejong, MULLS | 5.93 / 0.84 | 2151.00 / 0.49 |
| Sejong, F-LOAM | 7.87 / 1.20 | 3448.97 / 0.82 |

**손에 든 장치와 세그웨이.** Relative translational error(%)입니다.

| 방법 | Newer College 01-short | Newer College 02-long | NCLT 2012-01-08 |
|---|---|---|---|
| MULLS | 0.82 | 1.23 | 보고 없음 |
| F-LOAM | 2.02 | 실패 | 보고 없음 |
| CT-ICP | **0.48** | **0.58** | **1.17** (해당 논문 값) |
| KISS-ICP | 0.51 | 0.96 | 1.27 |

![Figure 1의 오른쪽 위 패널(드론, Voxgraph 데이터셋). 노란 scan이 건물 사이의 바닥 위로 부채꼴로 퍼져 있습니다. 자동차와는 시점도 센서 방향도 다릅니다. 논문은 드론을 가속이 큰 motion profile을 가진 플랫폼으로 꼽습니다. (논문 그림)](fig5.jpg)

![Figure 1의 왼쪽 아래 패널(세그웨이, NCLT 데이터셋). 노란 scan에는 간격이 넓은 고리가 몇 개뿐입니다. 자동차보다 훨씬 듬성듬성한 센서입니다. 논문은 세그웨이도 가속이 큰 플랫폼으로 꼽습니다. 그래도 파란 지도는 선명해서 나무, 기둥, 주차된 차를 알아볼 수 있습니다. (논문 그림)](fig6.jpg)

![Figure 1의 오른쪽 아래 패널. 손에 든 Livox LiDAR입니다. 노란 scan이 고리가 아니라 꽃잎 모양입니다. 논문은 이 센서의 scan 패턴이 회전형 LiDAR와 전혀 다르다는 점을 강조합니다. 점 좌표를 그대로 voxel grid에 넣는 방식은 패턴이 달라도 영향을 받지 않습니다. (논문 그림)](fig3.jpg)

위 세 패널이 "설정 하나"라는 주장을 뒷받침하는 정성적 근거입니다. 노란 scan을 비교해 보십시오. 부채꼴(드론), 고리 몇 개(세그웨이), 꽃잎 모양(Livox)입니다. 자동차 LiDAR의 고리에 맞춰 만든 feature 추출기라면 셋 각각에 다른 규칙이 필요합니다. Voxel subsampling과 nearest-neighbour 매칭은 셋 모두를 "3D 점의 집합"으로만 다룹니다. 드론과 Livox 결과는 지도로만 제시되고, 논문에 오차 수치는 없습니다.

**Deskewing ablation** (benchmark의 scan은 이미 보정되어 있어서, 보정하지 않은 KITTI raw scan을 사용):

| 버전 | Rel. trans. error % | Rel. rot. error | 속도 |
|---|---|---|---|
| KISS-ICP, deskewing 없음 | 0.91 | 0.27 | 51 Hz |
| KISS-ICP, IMU에서 얻은 속도 | 0.51 | 0.19 | 38 Hz |
| KISS-ICP, constant velocity | **0.49** | **0.16** | 38 Hz |
| CT-ICP (continuous time) | 0.55 | 보고 없음 | 15 Hz |
| IMLS-SLAM | 0.71 | 보고 없음 | 1 Hz |
| MULLS | 1.41 | 보고 없음 | 12 Hz |

**Kernel ablation.** Robust kernel을 빼면 KITTI 평균 오차가 translation 0.67%, rotation 0.25%가 됩니다. 논문은 이 평균값만 보고합니다.

숫자를 읽는 법은 다음과 같습니다.

- **KITTI.** 공개 benchmark에서 KISS-ICP는 오픈소스 가운데 CT-ICP 다음인 2위, 전체에서는 9위였습니다. 비공개 test set에서는 CT-ICP가 조금 더 좋고(0.59 대 0.61), CT-ICP는 loop closure까지 갖춘 SLAM 시스템입니다. KISS-ICP의 값은 loop closure 없이 얻은 것입니다.
- **가장 강한 결과는 MulRan입니다.** KISS-ICP가 모든 sequence, 모든 metric에서 가장 좋습니다. Riverside에서는 relative error가 MULLS의 절반 가까이로 줄어듭니다(2.89 대 5.42). CT-ICP는 이 데이터셋을 지원하지 않아 표에 없습니다. 절대적인 수준(2–5%)은 모든 방법에서 KITTI보다 훨씬 높은데, 논문은 그 이유를 다루지 않습니다.
- **Sejong은 "odometry만 한다"는 말의 의미를 보여 줍니다.** 이 긴 주행에서는 가장 좋은 방법도 ATE가 1.4 km입니다. Loop closure가 없으면 drift가 계속 쌓입니다.
- **Newer College.** Short sequence에서는 0.51%이고 CT-ICP는 0.48%로, 사실상 같은 수준입니다. Long sequence에서는 0.96% 대 0.58%로 차이가 벌어지는데, 저자들은 CT-ICP의 loop closing 때문이라고 설명합니다. F-LOAM은 long에서 아예 실패합니다.
- **NCLT는 참고만 해야 합니다.** CT-ICP 값은 저자들이 재현하지 못해 해당 논문에서 가져온 것입니다. 저자들은 ground truth pose의 어긋남과 빠진 frame도 발견했고, NCLT를 odometry 평가에 쓰지 말 것을 권합니다.
- **Deskewing은 중요하지만 IMU는 필요 없습니다.** Deskewing을 하지 않으면 오차가 거의 두 배가 됩니다(0.91% 대 0.49%). 속도를 IMU에서 얻어도 constant velocity보다 나아지지 않습니다(0.51% 대 0.49%). 한 번에 끝내는 이 단순한 보정이 여기서는 CT-ICP의 continuous-time 방식보다도 정확하고(0.49% 대 0.55%), 속도는 두 배가 넘습니다.
- **Kernel도 중요합니다.** Kernel을 빼면 오차가 0.50%에서 0.67%로 올라갑니다. 2부의 표에서 threshold를 어떻게 고르든 생기는 차이보다 큽니다.
- **속도.** Deskewing을 켠 상태로 10 Hz 센서에서 38 Hz입니다. 논문은 모든 데이터셋에서 센서 frame rate보다 빠르게 돈다고 밝히지만, sequence별 시간과 하드웨어 정보는 프로젝트 페이지로 넘깁니다.

## 한계

- **Odometry만 합니다.** Loop closure도 global map도 없습니다. 긴 경로에서는 SLAM 시스템이 더 좋습니다(Newer College long, Sejong). 저자들은 pose graph optimization이 이 방법과 독립적이어서 쉽게 붙일 수 있다고 말합니다.
- **"더 좋다"가 아니라 "비슷하다"입니다.** KITTI test set과 Newer College에서는 CT-ICP가 앞섭니다. 이 논문의 주장은 같은 정확도를 단순한 구조로 얻는다는 것입니다.
- **기하 정보만 쓰고 degeneracy를 확인하지 않습니다.** 터널이나 긴 복도에서는 point-to-point ICP가 주변 구조로 구속되지 않는 방향으로 미끄러질 수 있습니다. 논문은 이런 환경을 실험하지 않았고, 그런 상황을 검출하지도 않습니다. (우리의 관찰입니다.)
- **Constant velocity에는 한계가 있습니다.** 저자들은 sweep 한 번 동안의 움직임이 작을 때 잘 된다고 말합니다. 격한 움직임, 빠진 frame, 낮은 scan 주파수는 예측을 망가뜨립니다. (뒤의 두 가지는 우리의 해석입니다.)
- **r_max는 숨은 조정값입니다.** 일곱 파라미터에 포함되지 않지만 voxel 크기와 회전 상한이 모두 r_max에 비례하고, 논문도 환경에 따라 바꿀 수 있다고 인정합니다.
- **Threshold가 과거를 모두 기억합니다.** σ는 주행을 시작한 뒤의 모든 deviation으로 계산합니다. 우리가 보기에는 격한 움직임이 한 번 있으면 threshold가 오랫동안 넓게 유지되고, 긴 주행의 후반부에는 반응이 느려집니다.
- **3σ와 σ/3은 유도한 값이 아닙니다.** 3-sigma 범위는 관례이고, kernel scale을 3으로 나누는 이유는 논문에 없습니다. 실험에서는 둘 다 잘 동작하지만 ablation은 없습니다.
- **Ablation이 간략합니다.** Kernel ablation은 평균값 하나뿐이고, subsampling factor와 N_max는 ablation이 없으며, 실행 시간의 자세한 내용은 논문이 아니라 프로젝트 페이지에 있습니다.

## 궁금할 만한 질문

**Q. 다들 오래전에 point-to-plane으로 넘어갔는데, 여기서는 왜 point-to-point가 통하나요?**
논문의 논리는 정확도가 아니라 robustness에 관한 것입니다. 법선은 추가 파라미터를 요구하고, scan이 듬성듬성하거나 노이즈가 크면 믿기 어렵습니다. 그래서 법선을 쓰지 않는 방법이 다른 센서에서도 잘 통한다는 것입니다. 왜 **정확도**까지 좋은지는 논문이 분석하지 않습니다. 우리가 보기에는 local map 덕분입니다. 여러 scan에 걸쳐 voxel마다 실제 점이 20개까지 쌓이면, 가장 가까운 지도 점이 scan 점과 거의 같은 표면 위에 놓입니다. 그러면 point-to-point residual이 point-to-plane residual과 비슷하게 동작합니다.

**Q. IMU 없이 한 deskewing이 어떻게 IMU를 쓴 것만큼 좋을 수 있나요?**
Sweep 한 번은 0.05–0.1 s이고, 그동안 차량의 속도는 거의 변하지 않습니다. 따라서 직전 두 pose에서 구한 속도가 sweep 동안의 실제 속도와 가깝습니다. 논문의 KITTI raw scan 실험에서 constant velocity는 0.49%, IMU 속도는 0.51%였습니다. 다만 KITTI는 자동차 데이터입니다. 가속이 더 큰 드론이나 손에 든 장치에서는 이 비교를 하지 않았습니다.

**Q. Threshold가 왜 속도가 아니라 가속에 따라 정해지나요?**
Scan을 먼저 예측만큼 옮기기 때문입니다. 일정한 속도라면 시속 10 km든 100 km든 예측이 맞고, 올바른 짝은 서로 가까이 놓입니다. 예측을 틀리게 만드는 것은 움직임의 **변화**(제동, 조향)뿐이고, ICP 보정량의 크기가 바로 그 변화를 잽니다.

**Q. 로봇이 1분 동안 멈춰 있으면 어떻게 되나요?**
보정량이 모두 0에 가깝고 δ_min = 0.1 m보다 작아서 통계에서 빠집니다. σ와 τ는 마지막 값을 유지합니다. 이 필터가 없으면 threshold가 거의 0으로 줄어들고, 그 뒤 처음으로 제대로 가속할 때 correspondence를 하나도 찾지 못하게 됩니다.

**Q. 여러 가지를 빌려 온 CT-ICP와는 무엇이 다른가요?**
KISS-ICP는 double downsampling과 voxel hash map을 CT-ICP에서 가져왔습니다. 다른 점은 motion model입니다. CT-ICP는 sweep 내부의 움직임까지 최적화 변수로 넣고("elastic"한 scan), loop closure를 갖춘 SLAM 시스템입니다. KISS-ICP는 예측 속도로 한 번 deskewing한 뒤 rigid ICP를 돌립니다. 논문의 KITTI raw 비교에서는 단순한 쪽이 조금 더 정확하고, 15 Hz 대 38 Hz로 더 빠릅니다.

**Q. 이것은 SLAM인가요? 이걸로 주차장 지도를 만들 수 있나요?**
Odometry입니다. 국소적으로 일관된 trajectory와 이동하는 local map을 주지만, loop closure도 global 최적화도 relocalization도 없습니다. 주차장 지도를 만들려면 그 위에 loop closure가 있는 pose graph를 올려야 합니다. 저자들은 어렵지 않다고 말하지만 직접 보여 주지는 않습니다.

**Q. 내 데이터에 돌리려면 무엇이 필요한가요?**
센서 좌표계의 3D scan 연속, 센서의 최대 거리, 그리고 deskewing을 하려면 점마다 timestamp가 필요합니다. IMU도, 센서 간 calibration도, feature 튜닝도 필요 없습니다. 코드는 github.com/PRBonn/kiss-icp에 있고, 논문에 따르면 논문의 설명을 그대로 따릅니다.

## 실전 관점

**주차 스택에서의 위치.** KISS-ICP는 더 복잡한 것을 시도하기 전에 실제 차에서 가장 먼저 돌려 볼 LiDAR odometry baseline입니다. Motion prediction 자리는 차량 모델이 들어가기에 알맞습니다. 논문은 constant velocity model을 wheel odometry로 바꿔도 다른 부분은 그대로라고 하는데, 차에는 wheel odometry가 있습니다. "Registration은 motion prior에서 벗어난 정도를 추정하는 일"이라는 관점은 차량 동역학에서 SLAM으로 넘어가는 가장 자연스러운 연결 고리이기도 합니다.

**실제 차에서 문제가 될 부분.**

- **주차 기동.** 정지, 후진, 제자리 조향이 이어지는 구간은 constant velocity가 가장 약한 곳입니다. 속도가 낮아서 오차를 미터로 따지면 작겠지만, 주차에서 가장 중요한 움직임이 바로 이 구간입니다.
- **Degenerate한 통로.** 똑같은 기둥과 주차된 차가 이어지는 긴 통로는 ICP가 통로 방향으로 미끄러지는 대표적인 환경입니다. KISS-ICP는 이를 알아채지 못합니다.
- **실내의 r_max.** 주차장에서는 쓸 만한 측정 거리가 짧습니다. r_max = 30 m로 두면 지도 voxel은 0.3 m, registration용 voxel은 0.45 m가 됩니다(논문의 규칙에 따라 우리가 계산한 값). r_max를 너무 크게 잡으면 voxel이 커져 기둥이나 연석을 제대로 표현하지 못합니다. δ_rot도 함께 커져 threshold가 넓어집니다.
- **자리를 떠나는 차.** 옆을 지나가는 차는 threshold와 kernel이 걸러 낼 것입니다. 하지만 주차되어 있다가 다음 방문 때 사라진 차는 지도가 바뀐 경우이고, odometry 기법이 다루는 문제가 아닙니다.
- **층 사이 경사로.** Loop closure가 없으므로 층을 오가며 생긴 높이 drift를 바로잡을 방법이 없습니다.

**일주일 안에 해 볼 실험.** 같은 주차 칸에서 출발해 같은 칸으로 돌아오는 주차장 한 바퀴를 기록합니다. 오픈소스 코드를 세 가지 예측으로 돌립니다. Constant velocity, wheel odometry, IMU입니다. 각각 도착 지점 오차를 구합니다. 시간에 따른 τ를 그려 차가 모델의 예측을 크게 벗어난 지점을 확인하고, 경로를 따라 ICP Hessian의 최소 eigenvalue를 그려 통로가 어디서 degenerate해지는지 봅니다.

**논문 아이디어.** 주차장을 위한 degeneracy-aware KISS-ICP입니다. 단순한 ICP는 그대로 두고, X-ICP처럼 scan마다 약한 방향을 검출한 뒤, 그 방향은 wheel odometry나 AVM 주차선 feature로 채웁니다. AVM SLAM용 weighted GICP(Sensors 2023)와 관련해서도 생각할 점이 있습니다. 그 방법은 더 풍부한 metric을 씁니다. 이 논문을 보면 기본 point-to-point baseline도 함께 보고해야 한다는 점을 다시 떠올리게 됩니다. Adaptive threshold도 wheel odometry와의 차이를 기준으로 같은 방식으로 정해 볼 수 있습니다.

**2026년의 독자가 가져갈 것.** 모듈을 더하기 전에 단순한 baseline부터 돌리고, 그 baseline이 왜 실패하는지 정확히 파악합니다. Registration은 처음부터 다시 찾는 탐색이 아니라 motion prediction을 보정하는 일로 다룹니다. 그리고 threshold는 가능하면 플랫폼의 물리에서 유도합니다. 유도한 threshold는 다음 로봇에서도 통하지만, 튜닝한 threshold는 그렇지 않습니다.

## 용어 정리

- **ICP (Iterative Closest Point)**: 가장 가까운 점끼리 짝짓는 단계와 최적의 강체 변환을 구하는 단계를 번갈아 반복하는 알고리즘.
- **Point-to-point / point-to-plane**: residual이 매칭된 점까지의 거리 / 그 점을 지나는 평면까지의 거리(법선 필요).
- **Deskewing**: sweep의 각 점을, 센서가 sweep 동안 움직이지 않았다면 있었을 위치로 옮기는 보정.
- **Constant velocity model**: 다음 움직임이 직전 움직임과 같다고 예측하는 모델.
- **Adaptive threshold (τ)**: 매칭 허용 거리. 과거 예측 오차를 점의 변위로 바꾼 값의 RMS에 3을 곱해 정합니다.
- **Robust kernel (Geman-McClure)**: residual이 커질수록 증가가 둔해지는 loss. Outlier가 결과에 거의 영향을 주지 못하게 합니다.
- **Voxel hash map**: hash table에 저장한 정육면체 격자. 여기서는 voxel마다 원래 점을 최대 20개까지 담습니다.
- **Relative translational error**: KITTI의 drift metric. 이동 거리 대비 퍼센트로 나타냅니다.
