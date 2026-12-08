> **TL;DR** 카메라만 쓰는 localizer가 위치 정보가 붙은 영상 데이터베이스에서 가장 비슷한 영상을 찾아 그 영상의 GPS 위치를 답으로 내놓습니다. 이 논문은 여기에 KSE-Net이라는 작은 network를 덧붙입니다. 두 영상 사이의 keypoint match를 보고(어디에 있는지, 얼마나 강한지, 어떤 물체 위에 있는지) 그 위치가 얼마나 틀릴지를 2D Gaussian mixture로 예측합니다. Ithaca365 데이터셋에서 이 예측을 Kalman 계열 filter에 넣으면 야간 localization 오차가 14.2 m에서 2.8 m로, 맑은 날에는 0.81 m에서 0.60 m로 줄어듭니다. Localizer 자체는 건드리지 않습니다.

| 한눈에 보기 | |
|---|---|
| **과제** | Image retrieval로 얻은 위치의 오차 분포를 프레임마다 예측해서, Bayesian filter가 그 측정에 가중치를 주거나 버릴 수 있게 합니다 |
| **입력 → 출력** | 매칭된 query/reference 영상 한 쌍의 keypoint match별 픽셀 위치, matching score, semantic class → Gaussian 성분 K개의 가중치, 횡방향·전진 방향 표준편차, 상관계수 |
| **핵심 아이디어** | NetVLAD + SuperPoint + SuperGlue 파이프라인은 그대로 두고, GPS 오차에 대한 negative log-likelihood로 학습한 PointNet 구조의 network를 덧붙입니다. Mixture에 맞는 gating도 함께 제안합니다 |
| **실험 환경** | 15 km 경로를 반복 주행한 Ithaca365. 맑은 날, 야간, 눈 오는 날 주행(reference 3개, 학습 3개, 시험 3개) |
| **대표 결과** | 야간 filter 오차 14.219 m(baseline) → 2.758 m, 맑은 날 0.811 → 0.602 m, 눈 오는 날 1.752 → 0.866 m (K = 3, sigma point filter, gating 없음) |
| **코드** | 언급 없음 |

## 왜 이 논문인가

고전적인 스택의 센서에는 모두 data sheet가 있습니다. GNSS 수신기는 자기 정확도를 함께 보고하고, LiDAR 제조사는 50 m에서의 거리 noise를 알려 줍니다. 이런 센서를 Kalman filter나 factor graph로 융합할 때 그 정확도가 measurement covariance R이 되고, 융합의 품질은 R이 맞는 만큼만 좋습니다.

Neural network에는 data sheet가 없습니다. Deep feature로 만든 visual localizer는 맑은 오후에도, 눈보라 치는 밤에도 똑같은 확신으로 "여기입니다"라고 말합니다. 여기에 고정된 R을 주면 filter는 틀렸을 때 너무 믿거나 맞았을 때 너무 안 믿게 됩니다.

이 논문은 "카메라 + network"를 하나의 센서로 보고 그 data sheet를 학습합니다. 이 data sheet는 숫자 하나가 아니라, 바로 이 프레임에서 network가 무엇을 봤는지에 따라 달라지는 함수입니다. 학습 기반 front end로 SLAM이나 localization 스택을 만드는 사람에게는 실용적인 질문입니다. 다시 학습시키지 않고 블랙박스에서 어떻게 정직한 covariance를 얻을까요? 논문은 깔끔한 방법 하나, covariance가 정직한지 확인하는 좋은 방법 하나, 그리고 초록이 말하는 것보다 결과가 엇갈리는 표 하나를 줍니다.

## 먼저 알아둘 것

- **Image retrieval 기반 visual localization.** 경로를 한 번(또는 여러 번) 주행하면서 영상을 GPS 위치와 함께 저장합니다. 나중에 새 **query** 영상을 데이터베이스와 비교해서 가장 비슷한 **reference** 영상의 위치를 답으로 돌려줍니다. 3D 지도도 pose 계산도 없습니다.
- **Keypoint와 keypoint match.** Keypoint는 창문 모서리처럼 눈에 띄는 픽셀 위치입니다. SuperPoint가 keypoint를 검출하고, SuperGlue가 영상 A의 어느 keypoint와 영상 B의 어느 keypoint가 같은 물리적 점인지를 0과 1 사이의 **matching score**와 함께 정합니다. 같은 장소를 찍은 두 영상은 match가 많습니다.
- **Semantic segmentation.** 모든 픽셀에 도로, 건물, 식생, 차, 하늘 같은 class를 붙이는 network입니다. 여기서는 19개 class를 가진 사전 학습된 DeepLabv3Plus-MobileNet을 그대로 씁니다.
- **Measurement covariance와 Bayesian filter.** Kalman 계열 filter는 운동 모델로 state (상태)를 예측하고 측정값으로 보정하는 일을 번갈아 합니다. 보정의 세기는 measurement covariance R이 정합니다. R이 작으면 "이 측정을 믿어라", 크면 "거의 무시해라"입니다. Sigma point filter(SPF, unscented Kalman filter라고도 함)는 측정 오차가 Gaussian 하나라고 가정합니다. Gaussian sum filter(GSF)는 Gaussian 여러 개의 mixture를 받을 수 있습니다.
- **Gaussian mixture.** Gaussian 여러 개를 가중해서 더한 분포입니다. "보통은 1 m 안이지만 가끔 30 m 틀린다"를 표현할 수 있습니다. Gaussian 하나로는 안 됩니다.
- **Gating.** 측정값을 쓰기 전에 filter가 예측한 값과 그럴듯하게 가까운지 확인합니다. 너무 멀면 outlier (이상치)로 보고 건너뜁니다.

## 문제

Visual localizer에 불확실성을 붙이는 방법은 여러 가지입니다. 논문은 다음 방법들과 비교해 자기 위치를 잡습니다.

| 접근 | 불확실성을 얻는 방식 | 부족한 점 |
|---|---|---|
| Constant covariance | 모든 프레임에 R 하나. Validation 데이터로 조정 | 좋은 프레임과 나쁜 프레임을 구별하지 못합니다 |
| Bayesian 또는 multi-modal pose regressor (Kendall과 Cipolla, Zangeneh et al.) | Network가 pose와 함께 불확실성을 출력합니다 | 논문에 따르면 둘 다 정적인 장면에 한정되고 조밀한 pose 라벨이 필요합니다 |
| Match 개수 모델 (Chen et al., baseline) | Keypoint match 개수에서 오차로 가는 통계 표를 traversal마다 만듭니다 | 데이터가 많이 필요하고 traversal마다 따로 분석해야 합니다. 한 traversal의 모든 프레임이 같은 모델을 씁니다. Match 개수는 match가 **어디에** 있는지를 알려 주지 않습니다 |

마지막 행이 같은 연구실의 직전 연구이고, 이에 대한 비판이 이 방법의 동기입니다. Keypoint match 개수는 쓸 만한 단서입니다. Match가 많으면 아마 맞는 장소일 것입니다. 하지만 틀릴 수 있습니다. 논문이 드는 예는 "앞차나 반복되는 바닥 무늬에 걸린 keypoint match"입니다. 앞에서 달리는 차에 걸린 match 50개는 내가 어디 있는지에 대해 아무것도 알려 주지 않습니다. 그 차는 나와 함께 움직이기 때문입니다. 건물 외벽에 걸린 match 50개는 알려 줍니다.

나쁜 조건에서만 드러나는 문제가 하나 더 있습니다. 야간과 눈 오는 날에는 retrieval의 오차가 Gaussian이 아닙니다. 대부분의 프레임은 괜찮고 몇몇은 크게 틀려서 오차 분포에 긴 꼬리가 생깁니다. 꼬리를 덮을 만큼 넓은 Gaussian 하나는 정상 프레임에는 지나치게 넓습니다.

## 핵심 아이디어

Localizer는 그대로 둡니다. Keypoint match의 **세부 정보**를 읽어 위치 오차의 Gaussian **mixture**를 출력하는 작은 network를 덧붙입니다.

1. **개수가 아니라 match 하나하나를 봅니다.** Network는 keypoint match마다 두 영상에서의 픽셀 위치, matching score, 그리고 두 영상에서 그 점이 놓인 semantic class를 받습니다.
2. **Mixture를 예측합니다.** 출력은 Gaussian 성분 K개이고, 각 성분에 가중치, 횡방향과 전진 방향 표준편차, 상관계수가 있습니다. K = 3이면 이 프레임에 대해 "70%는 좁게, 25%는 느슨하게, 5%는 아주 넓게"라고 말할 수 있습니다.
3. **실제 오차로 학습합니다.** 학습 신호는 query의 GPS 위치와 localizer가 돌려준 위치의 차이입니다. 불확실성 라벨은 필요 없습니다.
4. **Gating을 mixture에 맞춥니다.** 표준적인 outlier gate는 Gaussian을 가정합니다. 논문은 mixture용 gate를 유도해서, 꼬리가 두껍지만 정상인 측정값이 버려지지 않게 합니다.

**비유.** 낯선 사람에게 길을 묻는다고 합시다. 고정된 covariance는 모든 사람을 똑같이 믿는 것입니다. Match 개수 baseline은 말을 길게 하는 사람을 더 믿는 것입니다. 이 논문은 **무슨 말을 하는지**를 듣습니다. "교회를 지나 은행에서 왼쪽"처럼 고정된 지형지물을 말하는 사람은 "저 빨간 차를 따라가세요"라고 하는 사람보다 믿을 만합니다. 그리고 답은 신뢰 수준 하나가 아니라 여지를 둔 판단입니다. "아마 한 블록 안에서는 맞을 텐데, 다른 동네를 생각하고 있을 가능성도 조금 있다."

왜 그냥 큰 Gaussian이 아니라 mixture일까요? 간단한 계산으로 알 수 있습니다. 프레임의 95%는 오차가 약 1 m이고 5%는 약 30 m라고 합시다. 분산이 같은 Gaussian 하나를 구하면 σ² = 0.95 × 1 + 0.05 × 900 ≈ 46이므로 σ ≈ 6.8 m입니다. 정상 프레임에는 7배나 넓고, 30 m 오차는 여전히 4.4σ라서 "거의 일어나면 안 되는" 사건입니다. 성분 두 개짜리 mixture는 두 집단을 모두 제대로 기술합니다. (이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다.)

| | Baseline (Chen et al.) | 이 논문 |
|---|---|---|
| 오차 모델의 입력 | Keypoint match 개수 | 모든 match의 위치, score, semantic class |
| 오차 모델 | 1D 통계 표, traversal마다 하나 | 학습한 network, 모든 조건에 하나 |
| 예측 오차의 형태 | Match 개수로 찾은 covariance 하나 | 차의 횡방향/전진 방향 좌표계에서 본 2D Gaussian K개의 mixture |
| Reference 데이터베이스 | Traversal 9개(이전 연구에 대해 논문이 밝힌 수) | Traversal 3개 |

## 작동 방식

```flow
1. 가장 가까운 reference 영상 찾기 | NetVLAD가 후보를 추리고 SuperPoint + SuperGlue가 match를 셉니다. Match가 가장 많은 reference의 위치가 측정값입니다.
2. Keypoint match 하나하나 기술 | Match마다 숫자 7개. 두 영상에서의 픽셀 위치, matching score, 각 영상의 semantic class에 대한 학습된 scalar.
3. 오차 mixture 예측 | KSE-Net이 match 목록을 차 좌표계의 Gaussian 성분 K개로 바꿉니다.
4. Likelihood로 학습 | 예측한 mixture에서 실제 GPS 오차의 negative log-likelihood를 최소화합니다.
5. Bayesian filter에 입력 | Covariance를 world 좌표계로 회전시켜 sigma point filter 또는 Gaussian sum filter에 넣습니다.
6. Outlier gating | 예측에서 너무 먼 측정값을 chi-square 검정 또는 mixture용 검정으로 버립니다.
```

![Figure 1. 전체 흐름. 왼쪽 위: query 영상과 가장 가까운 reference 영상. 가운데: 이 쌍의 keypoint matching(왼쪽)과 semantic segmentation(오른쪽). 아래 상자: match 세부 정보와 semantic code를 이어 붙여 행렬 D_kpm을 만들고, KSE-Net이 K개 성분의 σ_x, σ_y, ρ, w를 출력합니다. 오른쪽 위: filter의 predict/update 루프. 초록 상자가 update에 들어가는 내용으로, reference 영상의 위치가 측정값 z이고 예측한 가중치와 covariance가 함께 들어갑니다. (논문 그림)](fig1.jpg)

Figure 1에서 파란 점선 화살표를 따라가 보세요. 위치 측정값은 예전과 똑같이 reference 영상에서 나옵니다. 아래쪽 회색 점선 상자 안이 모두 새로 추가된 부분이고 불확실성만 만듭니다.

### 1단계: 가장 가까운 reference 영상 찾기

데이터베이스 X는 GPS 위치 r(I)를 아는 영상 I들의 집합입니다. Query 영상 q에 대해 파이프라인은 다음을 돌려줍니다.

```
r̂(q) = r( f_closest(q; X) )
```

말로 하면 예측 위치는 가장 가까운 데이터베이스 영상에 저장된 위치 그대로입니다. "가장 가깝다"는 query와의 keypoint match 개수 n_kpm이 가장 많다는 뜻입니다.

Query를 데이터베이스의 모든 영상과 SuperGlue로 매칭하면 너무 느립니다. 그래서 영상을 global descriptor 벡터 하나로 바꾸는 NetVLAD가 먼저 상위 n개 후보를 고르고(n은 데이터베이스 크기보다 훨씬 작습니다), SuperPoint + SuperGlue는 그 후보에만 돌립니다. 이 파이프라인은 Chen et al.의 이전 논문에서 그대로 가져온 것입니다.

놓치기 쉬운 점이 하나 있습니다. 측정값은 reference 영상 간격보다 정확할 수 없고 heading 정보도 없습니다. 거친 위치 정보입니다.

### 2단계: Keypoint match 하나하나 기술

목표를 식으로 쓰면 다음 분포를 예측하는 것입니다.

```
p( r_gt − r̂ | q, f_closest )
```

r_gt는 query의 실제 위치, r̂는 retrieval로 얻은 위치입니다. 말로 하면, 바로 이 영상 쌍이 주어졌을 때 2D 위치 오차가 어떻게 분포하는가입니다.

영상 쌍은 행렬 D_kpm으로 요약합니다. Keypoint match마다 한 행이고 열은 일곱 개입니다.

```
i번째 행 = [ x_q, y_q, x_r, y_r, ms, se[class_q], se[class_r] ]
```

- (x_q, y_q): query 영상에서 keypoint의 픽셀 위치.
- (x_r, y_r): reference 영상에서 대응된 keypoint의 픽셀 위치.
- ms: SuperGlue의 matching score. 0과 1 사이입니다.
- se[class_q], se[class_r]: query와 reference 영상에서 그 keypoint 아래의 semantic class를 나타내는 숫자.

![Figure 1의 아래 상자 확대. 왼쪽 대괄호: match마다의 기하 정보 숫자 다섯 개. 가운데: semantic encoding table. Class(terrain, …, car)마다 학습된 scalar가 하나씩 있고, query와 reference의 keypoint에 대해 각각 찾아 씁니다. 둘을 이어 붙여 D_kpm을 만들고 KSE-Net에 넣습니다. 주황 화살표는 학습 gradient가 encoding table까지 흘러간다는 표시입니다. (논문 그림)](fig2.jpg)

Figure 2 가운데에 보이는 semantic encoding은 작지만 알아 둘 만한 설계입니다. Class를 network에 넣는 보통의 방법은 one-hot 벡터이고, 그러면 keypoint 하나에 영상마다 숫자 19개가 필요합니다. 논문은 그 대신 class마다 scalar 하나씩, 모두 19개짜리 표를 학습하고 network에는 그 scalar 하나만 줍니다. 표는 network와 함께 학습합니다. 이 scalar가 "이 class 위의 keypoint를 얼마나 믿을 수 있는가" 같은 점수처럼 쓰이게 될 것으로 보이지만(우리의 해석입니다), 논문은 학습된 값을 보여 주지 않습니다.

Network는 이 숫자 일곱 개에서 무엇을 읽을 수 있을까요? 두 영상에서의 픽셀 위치는 match가 영상 전체에 어떻게 퍼져 있는지, 두 시점 사이에 어떻게 움직였는지를 알려 줍니다. 좁은 영역 한 곳에 몰려 있거나 전부 노면 위에 있는 match는 약한 증거입니다. Score는 matcher가 얼마나 확신했는지를 알려 줍니다. Class는 match가 고정된 물체 위에 있는지, 움직이거나 계절에 따라 변하는 물체 위에 있는지를 알려 줍니다.

### 3단계: KSE-Net으로 오차 mixture 예측

KSE-Net은 Keypoint-Semantic-Error-Net의 줄임말입니다. 순서가 없는 점 집합을 다루도록 설계된 PointNet의 구조를 따릅니다.

![Figure 2. KSE-Net. 왼쪽: n × 7 입력. 한 행이 keypoint match 하나입니다. 모든 행이 64, 128, 1024 unit으로 이루어진 같은 작은 MLP를 지납니다("shared"). Average pooling이 n × 1024 결과를 1024차원 벡터 하나로 줄입니다. 그 뒤에 512, 256 unit의 MLP가 있고, head 네 개가 σ_x, σ_y, ρ, w를 각각 K개씩 출력합니다. (논문 그림)](fig3.jpg)

Figure 2를 왼쪽부터 읽어 보겠습니다.

1. **고정 크기 입력.** Match 개수는 영상 쌍마다 다르지만 network에는 고정 크기가 필요합니다. 행을 matching score가 높은 순으로 정렬한 뒤, 고정 길이 Len에 맞춰 잘라 내거나 0으로 채웁니다. Len의 값은 논문에 없습니다.
2. **Shared MLP.** 각 행을 같은 multi-layer perceptron(64, 128, 1024)이 독립적으로 처리합니다. Match마다 1024차원 feature 하나가 나옵니다.
3. **Average pooling.** 모든 match의 feature를 평균해서 1024차원 벡터 하나로 만듭니다. 평균은 행의 순서와 무관하고, 이것이 PointNet 구조의 핵심입니다.
4. **Head.** MLP(512, 256)를 한 번 더 지난 뒤, 작은 head 네 개가 K개 성분 각각의 σ_x(횡방향), σ_y(전진 방향), 상관계수 ρ, 가중치 w를 출력합니다.

이 출력이 오차 분포를 정합니다.

```
p( r_gt − r̂ ) = Σ_k  w_k · N( r_gt − r̂ | 0, R_k )

R_k = [ σ_x²          ρ·σ_x·σ_y ]
      [ ρ·σ_x·σ_y     σ_y²      ]
```

N( · | 0, R_k)는 평균이 0이고 covariance가 R_k인 2D Gaussian입니다. 말로 하면 오차는 0을 중심으로 한 타원 K개 중 하나에서 나옵니다. w_k는 각 타원이 선택될 확률이고, σ_x와 σ_y는 주행 방향에 수직인 쪽과 나란한 쪽의 반폭이며, ρ는 타원을 기울입니다. 논문은 σ_x와 σ_y를 "variance"라고 부르지만 식에 제곱으로 들어가므로 표준편차입니다.

두 가지를 봐 둘 만합니다. 첫째, 모든 성분의 중심이 오차 0입니다. 이 모델은 "이 측정값이 많이 틀릴 수 있다"고는 말해도 "아마 왼쪽으로 틀렸을 것이다"라고는 말하지 못합니다. 둘째, 타원을 차의 좌표계(횡방향, 전진 방향)로 표현합니다. 도로를 따라 생기는 오차와 도로를 가로질러 생기는 오차는 원인이 다르므로 합리적인 선택입니다.

같은 mixture를 측정값 쪽으로 옮기면 filter에 필요한 형태가 됩니다.

```
p(z) = Σ_k  w_k · N( z | r̂(q), R_k )
```

말로 하면 측정값은 retrieval로 얻은 위치이고, 그 주변에 K개 성분의 mixture가 놓입니다.

### 4단계: Likelihood로 학습

학습에는 ground truth GPS가 있는 query 영상이 필요합니다. 학습 query마다 가장 가까운 reference를 찾고, D_kpm을 만들고, 다음 loss를 계산합니다.

```
L = − log p( r_gt − r̂ | D_kpm )  +  λ_reg · ‖ φ_KSE ‖²
```

첫 항은 negative log-likelihood (NLL)입니다. 실제로 일어난 오차에서 예측 mixture의 밀도를 계산합니다. 둘째 항은 network weight φ_KSE에 대한 L2 regularization입니다. Semantic encoding table도 같은 loss로 학습합니다.

NLL이 왜 정직한 불확실성을 만드는지 봅시다. Network가 좁은 분포를 예측했는데 실제 오차가 크면, 그 오차에서의 밀도가 아주 작아서 loss가 매우 커집니다. 반대로 언제나 아주 넓은 분포를 예측하면 밀도가 어디서나 낮아서 역시 loss가 나쁩니다. 데이터가 허락하는 만큼만 좁게 잡을 때 loss가 가장 좋습니다.

논문의 설정은 다음과 같습니다. Adam, learning rate 10⁻³, batch size 16, λ_reg = 0.0005, 최대 80 epoch. 맑은 날, 눈 오는 날, 야간 query를 섞어 모델 하나를 학습합니다.

### 5단계: Bayesian filter에 입력

State는 다음과 같습니다.

```
s = [ x, y, θ, v, θ̇ ]
```

평면 위치, heading, 속도, yaw rate입니다. 예측 단계는 속도와 yaw rate가 일정하다고 가정하고 작은 process noise를 둡니다. IMU도 wheel odometry도 쓰지 않습니다. 저자들은 IMU를 쓰면 예측이 더 좋아진다고 인정하면서, "vision 기반 측정에 초점을 두려고" 일부러 단순한 모델을 썼다고 말합니다.

측정값은 z = (x, y)에 noise를 더한 것입니다. 예측한 covariance는 차 좌표계 기준이므로 현재 heading으로 world 좌표계로 회전시킵니다. R_k(t) = Rot · R_k · Rotᵀ.

Filter는 두 가지를 시험합니다.

- **SPF (sigma point filter).** Gaussian 하나가 필요합니다. Mixture의 모든 성분이 같은 평균을 가지므로, 평균과 covariance를 바꾸지 않고 하나로 합칠 수 있습니다.

```
μ = r̂(q)          R = Σ_k  w_k · R_k
```

말로 하면 합친 covariance는 성분 covariance의 가중 평균입니다. 예를 들어 가중치 (0.9, 0.1), 전진 방향 표준편차 (1 m, 8 m)이면 분산은 0.9 × 1 + 0.1 × 64 = 7.3 m²이고 σ ≈ 2.7 m입니다.

- **GSF (Gaussian sum filter).** Mixture를 그대로 유지합니다. 논문은 GSF가 "더 민감하고 mixture를 축약하는 과정에 근사가 들어간다"고 적습니다.

### 6단계: Outlier gating

**Gaussian gate.** Filter는 innovation, 즉 측정값에서 예측값을 뺀 것을 계산하고, 이를 합쳐진 불확실성 S = H·Ĉ·Hᵀ + R(예측 state covariance를 측정 공간으로 옮긴 것에 measurement covariance를 더한 값)로 정규화합니다.

```
d² = innovationᵀ · S⁻¹ · innovation          d² > χ²(ν = 2, α)이면 버림
```

모든 것이 Gaussian이고 covariance가 맞다면 d²는 자유도 2인 chi-square 분포를 따릅니다. 임계값은 d²가 확률 α로 그 아래에 머무는 값입니다. α = 0.95이면 5.99, 0.975이면 7.38, 0.99이면 9.21입니다. 1 − α는 **정상** 측정값 중 잃어도 좋다고 감수하는 비율입니다. 예를 들어 한 축으로 3 m인 innovation에 S = 1 m²이면 d² = 9입니다. α = 0.99에서는 통과하고 α = 0.975에서는 버려집니다.

**Gaussian mixture gate (GM gating).** Mixture에는 닫힌 형태의 d²가 없습니다. 논문의 해법은 innovation 방향 d = innovation / ‖innovation‖으로만 보는 것입니다.

```
p_d(x) = Σ_k  w_k · N( x | dᵀ(μ_k − μ̄), dᵀ Σ_k d )
β보다 큰 쪽의 p_d 넓이가 (1 − α) / 2가 되는 β를 찾음
```

말로 하면 2D mixture를 innovation을 지나는 직선에 투영해 1D mixture를 만들고, 한쪽 꼬리에 확률이 (1 − α)/2만 남는 거리 β를 찾습니다. 이 계산은 수치적으로 하고, 측정 분포에 대해 한 번(β_m), filter의 예측 분포에 대해 한 번(β_p) 합니다. 규칙은 다음과 같습니다.

```
‖ innovation ‖ > β_m + β_p 이면 버림
```

왜 중요한지 숫자로 보겠습니다. 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 가중치 (0.9, 0.1), 표준편차 (1 m, 8 m)인 1D mixture와 α = 0.99를 생각합니다. 하나로 합친 Gaussian은 σ ≈ 2.7 m이고 양쪽 99% 경계는 2.58 × 2.7 ≈ 7.0 m입니다. Mixture 자체의 경계는 0.1 × P(x > β | σ = 8) = 0.005를 풀어 β = 1.645 × 8 ≈ 13.2 m입니다. 그러니 10 m 떨어진 측정값은 Gaussian gate에서는 outlier이고 mixture gate에서는 넓은 성분에 속한 정상 측정값입니다. Gaussian gate를 쓰면 모델 스스로 정상이라고 보는 측정값을 스물다섯 개에 하나꼴로 버리게 됩니다.

## 예시로 따라가기

**1부. 두 프레임, 전혀 다른 가중치.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. Filter는 지금 전진 방향 위치를 약 1 m(분산 1 m²) 수준으로 알고 있습니다.

| | 맑은 날 프레임 | 야간 프레임 |
|---|---|---|
| Match의 모습 | 건물과 기둥에 고르게 퍼져 있고 score가 높습니다 | 개수가 적고, 노면과 앞차의 후미등에 많이 걸려 있습니다 |
| KSE-Net 출력, 가중치 | (0.90, 0.09, 0.01) | (0.6, 0.3, 0.1) |
| KSE-Net 출력, 전진 방향 σ | (0.8, 3, 15) m | (2, 8, 40) m |
| 합친 전진 방향 분산 | 0.576 + 0.81 + 2.25 = 3.6 m² (σ ≈ 1.9 m) | 2.4 + 19.2 + 160 = 181.6 m² (σ ≈ 13.5 m) |
| Kalman gain 1 / (1 + R) | 0.22 | 0.0055 |
| Innovation이 5 m일 때 | 추정값이 1.1 m 움직입니다 | 추정값이 3 cm 움직입니다 |

두 경우 모두 retrieval로 얻은 위치를 씁니다. 달라지는 것은 그 위치가 추정값을 당기는 세기입니다. 야간 프레임에서 filter는 거의 운동 모델만으로 나아갑니다. Constant covariance였다면 두 프레임에 같은 gain을 적용했을 것입니다.

**2부. 논문 결과의 야간 열.** 한 조건을 단계별로 따라가 봅니다. 논문의 숫자입니다.

| 단계 | 야간 오차 |
|---|---|
| Retrieval 그대로, 평균 측정 오차 | 25.596 m |
| Match 개수 baseline을 쓴 filter, gating 없음 | 14.219 m |
| KSE-Net을 Gaussian 하나(K = 1)로 쓴 filter, SPF | 14.247 m |
| KSE-Net을 3성분 mixture로 쓰고 SPF용으로 합친 filter | 2.758 m |
| 위와 같은 mixture, GSF에 1.0% gating | 2.731 m |

개선은 K = 1에서 K = 3으로 가는 단계에서 일어납니다. 예측 Gaussian 하나는 야간에 baseline보다 낫지 않습니다. 같은 network를 성분 세 개를 출력하도록 학습한 뒤 filter용으로 다시 Gaussian 하나로 합치면 다섯 배 좋아집니다. 성분이 세 개면 network가 학습 중에 긴 꼬리를 표현할 수 있고, 그래서 나쁜 프레임의 합친 covariance가 위의 예시처럼 filter가 무시할 만큼 커지는 것으로 보입니다(우리의 해석입니다).

![Figure 3의 야간 열. 각 패널은 야간 시험 프레임 전체에 대한 정규화된 제곱 오차 d²의 히스토그램이고 두 축 모두 log입니다. 빨간 점선 곡선은 이상적인 chi-square 모양입니다. 세로 점선은 이상적인 65%, 95%, 99% 지점(2.10, 5.99, 9.21)입니다. 색 띠와 각 패널 아래의 작은 숫자는 그 percentile이 실제로 어디에 있는지를 나타냅니다. 위 두 패널(constant covariance, baseline)은 꼬리가 오른쪽으로 100 너머까지 뻗습니다. 아래 두 패널(논문의 mixture를 합친 것과 marginalize한 것)은 꼬리가 이상적인 곡선 가까이로 당겨져 있습니다. (논문 그림)](fig4.jpg)

Figure 3은 같은 내용을 filter 없이 보여 줍니다. 시험 프레임마다 실제 오차를 예측한 covariance로 나눕니다. d² = (r_gt − r̂)ᵀ R⁻¹ (r_gt − r̂). 예측한 covariance가 맞다면 d²의 히스토그램은 빨간 chi-square 곡선을 따라야 하고 프레임의 99%가 9.21 아래에 있어야 합니다. 야간에 constant covariance의 99번째 percentile은 400을 넘습니다. Baseline은 114입니다. 합친 mixture는 6.42입니다.

## 결과

**실험 구성.** Ithaca365는 15 km 경로 하나를 여러 날씨에 반복 주행한 데이터셋입니다. Traversal 세 개(맑은 날, 야간, 눈 오는 날 하나씩)가 reference 데이터베이스입니다. 조건마다 하나씩 세 개가 학습 query이고, 또 다른 세 개가 시험 query입니다. Query 영상은 1 m 간격으로 뽑고(고속도로에서는 더 드물게), traversal마다 영상/GPS 쌍이 약 10,000개입니다. 영상과 GPS만 씁니다.

**비교한 불확실성 모델.** **Constant covariance**는 validation 데이터로 조정한 R 하나입니다. **Baseline**은 Chen et al.의 traversal별 match 개수 모델입니다. **GM condensed**는 이 논문의 mixture를 Gaussian 하나로 합친 것입니다. **GM marginalized**는 mixture 자체를 오차 방향으로 평가한 것입니다. **VAPOR**는 reference traversal 세 개로 학습한, 불확실성을 함께 출력하는 pose regressor입니다.

### 예측한 covariance가 실제 오차에 얼마나 맞는가

Figure 3의 패널 아래에 적힌 percentile 값입니다. 이상적인 모델이라면 2.10 / 5.99 / 9.21이 나옵니다. 숫자가 더 작으면 모델이 지나치게 조심스럽고, 더 크면 과신한다는 뜻입니다.

| 65% / 95% / 99% 지점에서 관측된 d² | 맑은 날 | 야간 | 눈 오는 날 |
|---|---|---|---|
| 이상적인 값 | 2.10 / 5.99 / 9.21 | 2.10 / 5.99 / 9.21 | 2.10 / 5.99 / 9.21 |
| Constant covariance | 0.769 / 2.27 / 5.57 | 1.34 / 11.7 / > 400 | 1.06 / 3.99 / 21.7 |
| Baseline | 0.967 / 2.72 / 5.61 | 1.07 / 5.25 / 114 | 1.18 / 3.35 / 7.63 |
| GM condensed | 1.93 / 4.70 / 10.3 | 1.15 / 2.87 / 6.42 | 1.97 / 5.61 / 10.2 |
| GM marginalized | 3.85 / 11.0 / 22.1 | 3.14 / 7.46 / 16.8 | 4.14 / 11.4 / 21.9 |

![Figure 3의 맑은 날 열. 야간 열과 같은 구성입니다. 조건이 좋을 때는 어느 모델에도 극단적인 꼬리가 없습니다. 위 두 패널은 65%와 95% 지점이 이상적인 선보다 한참 왼쪽에 있고(지나치게 조심스러움), 세 번째 패널(GM condensed)은 거의 선 위에 있습니다. (논문 그림)](fig5.jpg)

![Figure 3의 눈 오는 날 열. Constant covariance와 baseline(위 두 패널)은 100 너머까지 꼬리가 남습니다. GM condensed(세 번째 패널)는 이상적인 곡선을 가깝게 따르고 30 근처에서 끝납니다. (논문 그림)](fig6.jpg)

- **맑은 날과 눈 오는 날에는 GM condensed가 가장 잘 맞습니다.** 1.93 / 4.70 / 10.3과 1.97 / 5.61 / 10.2로, 이상적인 2.10 / 5.99 / 9.21에 가깝습니다.
- **야간에는 꼬리를 없앱니다**(99% 지점이 114나 400 초과가 아니라 6.42). 다만 조심스러운 쪽으로 치우칩니다.
- **GM marginalized는 맑은 날과 눈 오는 날에 이상적인 값의 약 두 배입니다.** 논문은 이 점을 언급하지 않습니다. 실제 과신인지, 1D percentile을 자유도 2인 chi-square 축에 대응시키면서 생긴 효과인지는 논문만으로 알 수 없습니다.

### Filter에서의 localization 오차

d_err는 filter 추정값과 ground truth 사이의 평균 거리입니다. n_r은 gate가 버린 측정값의 비율입니다. Retrieval 자체의 평균 오차는 2.734 m(맑은 날), 25.596 m(야간), 5.910 m(눈 오는 날)입니다. VAPOR의 평균 측정 오차는 2,718.710 / 2,887.717 / 2,850.384 m입니다.

**Gating 없음: d_err (m)**

| 불확실성 모델과 filter | 맑은 날 | 야간 | 눈 오는 날 |
|---|---|---|---|
| VAPOR pose regressor, GSF | 2684.698 | 2876.436 | 2812.506 |
| Baseline | 0.811 | 14.219 | 1.752 |
| K = 1, SPF | 0.672 | 14.247 | 1.493 |
| K = 1, GSF | 0.672 | 13.748 | 1.493 |
| K = 3, SPF | 0.602 | 2.758 | 0.866 |
| K = 3, GSF | 0.727 | 8.813 | 1.597 |

**Gating 1 − α = 1.0%: d_err (m), 괄호 안은 n_r (%)**

| 불확실성 모델과 filter | 맑은 날 | 야간 | 눈 오는 날 |
|---|---|---|---|
| Baseline | 0.814 (1.6) | 114.132 (25.2) | 31.632 (16.5) |
| K = 1, SPF | 0.575 (0.2) | 1120.036 (37.2) | 0.800 (0.4) |
| K = 1, SPF + GM gating | 0.573 (0.2) | 25.855 (5.0) | 0.803 (0.3) |
| K = 1, GSF | 0.612 (14.5) | 80.074 (21.1) | 0.834 (6.3) |
| K = 3, SPF | 0.603 (0.1) | 3.101 (1.2) | 1.611 (1.5) |
| K = 3, SPF + GM gating | 0.603 (0.1) | 3.414 (1.4) | 0.865 (0.2) |
| K = 3, GSF | 0.633 (17.6) | 2.731 (4.9) | 1.500 (8.2) |

**Gating 1 − α = 2.5%: d_err (m), 괄호 안은 n_r (%)**

| 불확실성 모델과 filter | 맑은 날 | 야간 | 눈 오는 날 |
|---|---|---|---|
| Baseline | 625.179 (30.4) | 126.091 (27.2) | 8149.484 (82.3) |
| K = 1, SPF | 0.578 (0.3) | 221.430 (32.0) | 916.065 (33.0) |
| K = 1, SPF + GM gating | 0.576 (0.2) | 29.807 (8.3) | 0.799 (0.4) |
| K = 1, GSF | 58.773 (35.1) | 47.548 (19.5) | 0.880 (10.1) |
| K = 3, SPF | 0.603 (0.1) | 171.615 (32.2) | 97.361 (24.4) |
| K = 3, SPF + GM gating | 0.603 (0.1) | 89.007 (24.6) | 1.713 (1.6) |
| K = 3, GSF | 36.956 (34.3) | 3.092 (7.9) | 2.639 (13.7) |

### Filter 자신의 covariance는 정직한가

"Covariance credibility"는 실제 위치가 filter의 68.3%, 95.4%, 99.7% 경계 안에 들어온 프레임의 비율입니다. 정직한 filter라면 정확히 68.3 / 95.4 / 99.7이 나옵니다.

**Gating 없음: credibility (%)**

| 불확실성 모델과 filter | 맑은 날 | 야간 | 눈 오는 날 |
|---|---|---|---|
| VAPOR, GSF | 0.2 / 1.9 / 6.3 | 0.2 / 1.1 / 3.9 | 0.2 / 1.2 / 3.9 |
| Baseline | 56.4 / 86.3 / 94.0 | 55.5 / 79.5 / 86.8 | 50.0 / 81.3 / 92.1 |
| K = 1, SPF | 22.2 / 66.8 / 85.9 | 31.5 / 72.9 / 86.9 | 21.9 / 56.7 / 77.8 |
| K = 1, GSF | 42.0 / 87.5 / 96.5 | 51.6 / 86.6 / 92.9 | 36.0 / 80.3 / 94.0 |
| K = 3, SPF | 25.8 / 66.7 / 85.8 | 58.1 / 87.2 / 94.7 | 28.8 / 63.9 / 81.8 |
| K = 3, GSF | 34.0 / 81.4 / 94.2 | 50.3 / 89.8 / 97.7 | 30.7 / 75.5 / 92.3 |

**Gating 1.0%: credibility (%)**

| 불확실성 모델과 filter | 맑은 날 | 야간 | 눈 오는 날 |
|---|---|---|---|
| Baseline | 57.2 / 87.2 / 94.8 | 48.0 / 66.9 / 72.3 | 42.3 / 69.9 / 79.6 |
| K = 1, SPF | 22.3 / 67.2 / 86.3 | 21.1 / 49.2 / 58.2 | 22.2 / 57.7 / 78.6 |
| K = 1, SPF + GM gating | 22.4 / 67.2 / 86.3 | 30.9 / 73.0 / 87.4 | 22.1 / 57.6 / 78.6 |
| K = 1, GSF | 50.8 / 90.5 / 97.5 | 46.3 / 74.8 / 81.2 | 38.4 / 82.4 / 95.3 |
| K = 3, SPF | 25.8 / 66.7 / 85.8 | 58.4 / 87.1 / 94.5 | 28.6 / 63.2 / 80.9 |
| K = 3, SPF + GM gating | 25.8 / 66.7 / 85.8 | 57.5 / 86.3 / 93.8 | 29.0 / 63.9 / 81.8 |
| K = 3, GSF | 45.6 / 86.4 / 95.7 | 51.3 / 90.4 / 97.7 | 33.6 / 77.2 / 92.9 |

**Gating 2.5%: credibility (%)**

| 불확실성 모델과 filter | 맑은 날 | 야간 | 눈 오는 날 |
|---|---|---|---|
| Baseline | 41.3 / 62.4 / 67.8 | 47.3 / 65.7 / 71.9 | 8.0 / 14.2 / 16.7 |
| K = 1, SPF | 22.3 / 67.2 / 86.3 | 22.9 / 53.1 / 63.2 | 11.9 / 35.5 / 51.1 |
| K = 1, SPF + GM gating | 22.4 / 67.2 / 86.2 | 30.2 / 71.4 / 84.9 | 22.2 / 57.7 / 78.6 |
| K = 1, GSF | 42.9 / 74.0 / 82.9 | 48.8 / 79.2 / 84.9 | 39.4 / 82.9 / 95.3 |
| K = 3, SPF | 25.8 / 66.7 / 85.8 | 35.9 / 56.9 / 62.5 | 20.3 / 47.2 / 62.1 |
| K = 3, SPF + GM gating | 25.8 / 66.7 / 85.8 | 39.6 / 62.1 / 68.0 | 28.6 / 63.0 / 80.8 |
| K = 3, GSF | 41.5 / 75.0 / 84.8 | 51.2 / 90.4 / 97.5 | 34.5 / 77.2 / 92.2 |

이 숫자들을 읽는 법은 다음과 같습니다.

- **핵심은 야간입니다.** Gating 없이 K = 3 mixture와 SPF를 쓰면 오차가 14.219 m에서 2.758 m로 줄고, credibility(58.1 / 87.2 / 94.7)도 baseline(55.5 / 79.5 / 86.8)보다 이상적인 값에 가깝습니다.
- **맑은 날과 눈 오는 날에는 오차는 줄지만 credibility는 좋아지지 않습니다.** 오차는 줄어듭니다(0.811 → 0.602 m, 1.752 → 0.866 m). 그런데 SPF에서 1-sigma 경계 안에 들어오는 프레임은 25.8%와 28.8%뿐입니다. 68.3%여야 하는 값입니다. Baseline은 56.4%와 50.0%입니다. 새 모델을 쓴 filter는 더 정확하면서 동시에 더 과신합니다. 논문의 논의는 야간만 다룹니다. 연속된 프레임이 같은 reference 영상에 매칭되는 일이 많아 오차가 서로 상관되어 있는데, Kalman filter는 오차가 독립이라고 가정해 covariance를 너무 빨리 줄이기 때문으로 보입니다(우리의 해석입니다).
- **Pose regressor는 여기서 쓸 수 없는 수준입니다.** 15 km 경로에서 VAPOR의 오차는 2.7–2.9 km 안팎입니다. 논문은 학습 traversal이 세 개뿐이어서 생기는 "장면의 희소성과 모호성"을 원인으로 듭니다.
- **Gating이 없을 때는 mixture를 합쳐 쓴 SPF가 GSF보다 낫습니다**(K = 3에서 0.602 대 0.727, 2.758 대 8.813, 0.866 대 1.597 m). 논문도 직접 말합니다. 오차를 모델링하려면 mixture가 필요하지만 그것을 쓰려고 GSF가 "꼭 필요한 것은 아니다"라고 합니다.
- **Gating은 위험합니다.** 몇몇 칸은 값이 폭발합니다. 1,120 m, 8,149 m 같은 값입니다. 그런 칸에서는 n_r도 큽니다(37.2%, 82.3%). 악순환이 생기기 때문입니다. Filter가 정상 측정값 몇 개를 버리고, 운동 모델만으로 가다가 drift하고, 그 뒤의 모든 측정값이 그럴듯해 보이지 않아 그것들도 버립니다.
- **GM gating은 이런 악순환의 대부분을 막습니다.** K = 1 야간에서 1,120.036 m를 25.855 m로, 눈 오는 날 2.5%에서 916.065 m를 0.799 m로 줄입니다. 전부 해결하지는 못합니다. K = 3 야간 2.5%는 여전히 89.007 m이고, 1.0%에서는 Gaussian gate보다 조금 나쁩니다(3.414 대 3.101 m).
- **Reference traversal이 더 적습니다.** 논문은 이전 연구가 traversal 9개를 데이터베이스로 썼고, 여기서는 3개로 "비슷한 수준의 오차"에 도달했다고 말합니다.

## 한계

- **오차 모델의 평균이 0입니다.** 모든 성분의 중심이 retrieval로 얻은 위치입니다. Retrieval이 200 m 떨어진 비슷하게 생긴 곳을 고르면 모델은 covariance를 크게 키우는 것밖에 할 수 없습니다. "실제 위치는 아마 저쪽일 것이다"라고는 말하지 못합니다.
- **경로가 하나입니다.** 학습 query와 시험 query는 같은 15 km를 다른 날 주행한 것입니다. Network가 이 경로에서 어디가 어려운지를 외웠을 수 있습니다. 새 경로나 다른 도시에서는 시험하지 않았습니다.
- **핵심 설계에 대한 ablation이 없습니다.** 제목은 "semantic and feature guided"인데, semantic 열을 뺀 실험도, one-hot encoding과 비교한 실험도 없고, K는 1과 3뿐입니다. Semantic 정보가 얼마나 기여하는지 알 수 없습니다.
- **세 조건 중 둘에서 filter의 credibility가 기준값과 거리가 멀고** baseline보다도 나쁩니다. 위에서 다룬 내용입니다.
- **Filter에 odometry가 없습니다.** IMU도 바퀴 속도도 없는 등속 모델이어서 결과가 vision 측정에 크게 좌우됩니다. Odometry가 있는 실제 차에서는 개선 폭도 gating 실패 양상도 다를 것입니다.
- **Gating 설정을 조건마다 골라야 합니다.** 모든 조건에서 가장 좋거나, 적어도 안전한 설정 하나가 없습니다.
- **위치만, 그것도 거칩니다.** Heading이 없고 오차는 가장 좋을 때 0.6 m입니다.
- **빠진 세부 사항.** Len, 후보 수 n, 실행 시간, GPS 자체의 오차를 어떻게 다뤘는지가 없습니다. "Light-weight"가 어느 정도인지 숫자가 없습니다. Contribution에는 비가 언급되지만 실험은 맑은 날, 야간, 눈 오는 날 traversal만 씁니다.

## 궁금할 만한 질문

**Q. SPF에는 어차피 mixture를 Gaussian 하나로 합쳐 넣는데, 왜 mixture를 예측하나요?**
학습할 때 차이가 생기기 때문입니다. Gaussian 하나만 출력해야 하는 network는 다수의 좋은 프레임에 맞출지, 소수의 아주 나쁜 프레임을 덮을지 골라야 합니다. 성분이 세 개면 둘 다 맞출 수 있고, 그러면 합친 covariance가 위험해 보이는 프레임에서만 커집니다. 결과가 이를 뒷받침합니다. 야간에 같은 filter로 K = 1은 14.247 m, K = 3은 2.758 m입니다.

**Q. Localizer가 자기 불확실성을 직접 출력하도록 학습하면 안 되나요?**
논문의 목표는 기반 파이프라인을 건드리지 않는 것입니다. 그래야 다른 feature 기반 localizer에도 "덧붙일" 수 있습니다. 또 불확실성을 함께 출력하는 end-to-end regressor는 정적인 장면에 한정되고 조밀한 pose 라벨이 필요하다고 주장합니다. 실제로 시험한 regressor 하나는 이 데이터에서 km 단위로 틀렸습니다.

**Q. 예측한 covariance가 쓸 만한지 어떻게 확인하나요?**
Figure 3의 검사를 쓰면 됩니다. Ground truth가 있는 데이터에서 프레임마다 d² = errorᵀ R⁻¹ error를 계산하고, 그 히스토그램을 측정값 차원 수만큼의 자유도를 가진 chi-square 분포와 비교합니다. 2D라면 프레임의 65%가 2.10 아래, 95%가 5.99 아래, 99%가 9.21 아래에 있어야 합니다. 오른쪽 꼬리가 길면 가장 중요한 프레임에서 과신한다는 뜻입니다.

**Q. Retrieval이 완전히 엉뚱한 곳을 돌려줬다는 것을 이 모델이 알아채나요?**
간접적으로만 알아챕니다. 그 프레임에 아주 넓은 분포를 예측해서 filter가 무시하게 만들 수 있고, gate가 버릴 수도 있습니다. 올바른 장소를 가리키지는 못합니다. 모든 성분의 중심이 retrieval로 얻은 위치이기 때문입니다.

**Q. Semantic class는 정확히 무엇을 더해 주나요?**
앞차처럼 움직이거나 변하는 물체 위의 match는 위치 정보가 없고, class가 있으면 network가 그런 match의 비중을 낮출 수 있다는 것이 동기입니다. 여기까지가 논문의 주장이고, 그 효과만 따로 떼어 본 ablation은 없습니다.

**Q. 재현하려면 무엇이 필요한가요?**
카메라와 좋은 GPS로 여러 번 주행한 경로, 사전 학습된 NetVLAD, SuperPoint, SuperGlue, DeepLabv3Plus-MobileNet, 그리고 4단계의 설정으로 학습한 작은 KSE-Net입니다. 논문에는 코드 공개에 대한 언급이 없고 Len 값도 없습니다.

## 실전 관점

**주차 스택에서의 위치.** 가져올 것은 image retrieval이 아니라 "센서 + network를 하나의 센서로 보고, 측정값 하나하나의 내부 정보로 covariance를 학습한다"는 패턴입니다. 주차 스택에도 그런 종류의 측정값이 여럿 있습니다. AVM 영상의 주차 칸·차선 검출, 주차장 지도에 대한 visual 또는 LiDAR relocalization, scan matching 결과가 그렇습니다. 각각 오차와 상관이 있는 내부 정보를 갖고 있습니다. Inlier 개수, 영상 안에서의 위치, residual, 그리고 무엇 위에 놓여 있는지입니다. weighted GICP를 쓴 AVM SLAM 연구(Sensors 2023)는 손으로 만든 규칙으로 예상 왜곡이 큰 점의 가중치를 낮춥니다. KSE-Net은 같은 생각을 측정값 단위로 학습한 버전입니다. Semantic 단서도 주차장에 그대로 대응됩니다. 기둥이나 주차선 위의 match는 내일도 그대로 있고, 주차된 차 위의 match는 내일이면 사라집니다.

**실제 차에서 문제가 될 부분.**

- **Ground truth.** 학습에는 학습 프레임마다 실제 오차가 필요합니다. 실외에서는 GPS가 그 역할을 합니다. 주차장에서는 LiDAR SLAM이나 측량 기준이 필요합니다.
- **정확도 수준.** Retrieval은 대략 m 단위의 위치를 주고 heading은 주지 않습니다. Global relocalization의 prior로는 쓸 수 있지만 주차에 쓸 수 있는 정밀도는 아닙니다.
- **반복 구조.** 주차장의 전형적인 실패는 다른 통로에 있는 똑같이 생긴 기둥에 매칭되는 것입니다. 이 오차는 평균이 0이고 넓게 퍼진 형태가 아니라, 다른 곳에 생기는 또 하나의 날카로운 mode입니다. 이 모델로는 표현할 수 없습니다.
- **영상 도메인.** Segmentation network는 전방 도로 영상으로 사전 학습한 것을 그대로 씁니다. Fisheye나 AVM top-view 영상에는 별도의 class와 모델이 필요합니다.
- **Gating.** 표는 gate 하나가 filter를 얼마나 쉽게 발산시키는지 보여 줍니다. 차에는 wheel odometry가 있어서 예측이 등속 모델보다 훨씬 좋고 그 점은 유리합니다. 그래도 gate 설정은 환경마다 검증해야 합니다.

**일주일 안에 해 볼 실험.** 실제 스택의 측정값 하나에 Figure 3의 진단을 해 봅니다. 믿을 만한 기준 궤적이 있는 로그를 골라, 지금 쓰는 R로 모든 측정값의 d²를 계산하고, 히스토그램을 chi-square와 겹쳐 그립니다. 이것만으로도 지금의 covariance가 정직한지, 꼬리가 두꺼운지 알 수 있습니다. 꼬리가 두껍다면 아주 작은 모델(inlier 개수, 평균 residual, 차량 위 match의 비율 → 성분 두 개짜리 mixture)을 NLL loss로 학습하고 다시 그려 봅니다.

**논문 아이디어.** 주차장 localization용 학습 기반 측정 오차 모델인데, mixture 성분의 중심이 모두 측정값에 있지 **않은** 모델입니다. 성분 하나는 측정된 pose에, 나머지는 기둥 간격 하나 또는 통로 하나만큼 떨어진 aliasing pose에 둡니다. 이것을 Gaussian sum filter나 multi-modal factor를 쓰는 factor graph에 넣으면 이 논문이 표현하지 못하는 실패를 다룰 수 있습니다. 주차 planning과 robust SLAM 사이에 정확히 놓이는 주제입니다.

## 용어 정리

- **Image retrieval 기반 localization**: query와 가장 비슷한 데이터베이스 영상에 저장된 위치를 답으로 돌려주는 방식.
- **Keypoint match**: 두 영상에서 같은 물리적 점을 보여 준다고 판단한 픽셀 한 쌍. Matching score가 함께 나옵니다.
- **Sensor error model**: 주어진 조건에서 센서의 오차 분포를 알려 주는 함수. 여기서는 학습한 모델이고 영상 한 쌍을 조건으로 받습니다.
- **Gaussian mixture**: Gaussian 여러 개의 가중합. 여기서는 꼬리가 긴 오차를 모델링하는 데 씁니다.
- **Negative log-likelihood (NLL)**: 실제로 일어난 오차에 높은 밀도를 주는 분포일수록 값이 작아지는 학습 loss.
- **Normalized error squared (d²)**: errorᵀ R⁻¹ error. Covariance R이 맞으면 chi-square 분포를 따릅니다.
- **SPF / GSF**: 측정 noise를 Gaussian으로 가정하는 sigma point (unscented Kalman) filter / mixture를 받는 Gaussian sum filter.
- **Gating**: innovation이 그럴듯한 범위를 넘는 측정값을 버리는 것.
- **Covariance credibility**: 실제 state가 filter가 말한 신뢰 경계 안에 들어오는 빈도.
