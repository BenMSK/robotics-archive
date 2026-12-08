> **TL;DR** 전방을 보는 4D radar 한 대는 세상의 80° 조각만 봅니다. 그래서 왔던 길을 반대 방향으로 되돌아갈 때 같은 장소임을 알아보기 어렵습니다. 이 논문은 radar 점을 submap으로 쌓고, 같은 방향 재방문과 반대 방향 재방문을 따로 탐색하며, 작은 logistic regression classifier가 모든 후보를 검사한 뒤에야 pose graph에 넣습니다. Loop를 넣으면 눈 덮인 캠퍼스에서 absolute trajectory error가 14.14 m에서 2.50 m로 줄고(82%), 비슷한 모습이 반복되는 광산 터널에서 생긴 잘못된 매칭은 대부분 받아들여지지 않고 "신뢰도 낮음"으로 분류됩니다.

| 한눈에 보기 | |
|---|---|
| **과제** | 시야가 좁은 4D imaging radar 한 대로 하는 3D SLAM에서, 반대 방향 재방문까지 포함해 loop closure를 찾고 검증하기 |
| **입력 → 출력** | Radar point cloud(Doppler와 intensity 포함) + IMU → 검증된 loop closure edge와 최적화된 trajectory |
| **핵심 아이디어** | Submap과, 반대 방향용으로 "double flip"할 수 있는 Cartesian descriptor를 쓰고, odometry와 sequence 정보를 반영해 후보를 찾은 뒤, 정합 품질을 보는 classifier로 의심스러운 loop를 거절합니다 |
| **실험 환경** | Mine과 Forest(Mine-and-Forest-radar-dataset), 캠퍼스 주행 2회. Sensrad Hugin A3 radar, Xsens MTi-30 IMU |
| **대표 결과** | Loop를 넣었을 때와 odometry만 썼을 때의 ATE: Mine 2.995 대 6.541 m, Campus1 2.503 대 14.14 m, Forest 0.433 대 5.440 m |
| **코드** | 언급 없음. 논문에 코드 링크가 없습니다 |

## 왜 이 논문인가

로봇이 광산 터널을 따라 내려가다가 끝에서 돌아서 다시 올라옵니다. 사람이 보기에는 당연히 같은 터널입니다. 전방을 보는 radar에게는 그렇지 않습니다. 돌아오는 길에는 센서가 장면의 반대쪽 절반을 보기 때문에 두 번의 관측이 거의 겹치지 않습니다. SLAM 시스템이 두 번의 통과를 서로 이어 주지 못하면 drift가 쌓이고, 터널이 하나인데 지도에는 두 개로 그려집니다.

두 번째 위험은 정반대의 실수입니다. 이 터널에는 똑같이 생긴 옆 터널이 일정한 간격으로 나 있습니다. Loop 검출기는 엉뚱한 옆 터널을 "알아보기" 쉽고, 잘못된 loop closure (루프 폐합) 하나가 지도 전체를 휘게 만듭니다.

이 논문은 두 문제를 모두 다룹니다. 좁은 센서로 반대 방향에서 loop를 찾는 일과, 확신이 없는 loop를 거절하는 일입니다. 뒤쪽이 바로 "introspective"의 의미입니다. 시스템이 자기 결과를 믿기 전에 그 품질을 스스로 점검한다는 뜻입니다. 주차 관점에서 이 광산은 주차장과 같습니다. 통로를 양방향으로 다니고, 기둥이 반복되며, 잘못된 loop를 받아들이면 안 됩니다.

![Figure 1. 왼쪽: 4D radar scan 하나(색이 있는 점)를 같은 순간의 lidar scan(흰색) 위에 겹친 것입니다. Radar는 차량 앞쪽의 부채꼴만 보고 점도 훨씬 듬성듬성합니다. 오른쪽: 이런 scan들로 이 방법이 만든 Campus 환경의 지도입니다. 도로가 이중으로 그려지지 않고 한 번만 나타납니다. (논문 그림)](fig1.jpg)

Figure 1은 출발점과 목표를 보여 줍니다. 왼쪽 패널이 센서가 한순간에 주는 전부이고, 오른쪽 패널은 일관된 trajectory가 있을 때 그런 scan 수천 장으로 만들 수 있는 결과입니다.

## 먼저 알아둘 것

- **4D imaging radar.** Point cloud를 내주는 solid-state radar입니다. 점마다 range, azimuth, elevation과 Doppler velocity("네 번째 차원")가 있고 intensity도 붙어 있습니다. 회전식 2D radar나 lidar와 비교하면 작고, 먼지·안개·눈 속에서도 동작합니다. 하지만 점이 적고(scan당 최대 약 10,000개) noise가 심하며 시야가 좁습니다. 여기서는 80° × 30°입니다.
- **Loop closure와 pose graph.** Odometry (주행 거리 추정)는 pose를 차례로 이어 가며 drift가 쌓입니다. Pose graph는 pose를 node로, 상대 운동을 edge로 저장합니다. 로봇이 전에 왔던 곳을 알아보면 멀리 떨어진 두 node 사이에 loop closure edge를 추가하고, 최적화가 쌓인 오차를 loop 전체에 나누어 줍니다. 올바른 loop edge는 drift를 없앱니다. 잘못된 edge는 서로 다른 두 장소를 끌어다 붙여 지도를 망칠 수 있습니다.
- **Place descriptor.** 모든 point cloud 쌍을 직접 비교하기에는 너무 느립니다. 그래서 장소마다 크기가 고정된 작은 배열, 즉 descriptor로 압축하고 descriptor끼리 값싼 거리로 비교합니다. ScanContext는 360° lidar용의 대표적인 descriptor로, 센서 둘레의 극좌표 격자입니다. CartContext는 그 Cartesian 버전으로, 직사각형 격자입니다.
- **Precision과 recall.** Precision은 시스템이 보고한 loop 가운데 맞는 것의 비율입니다. Recall은 실제로 존재한 loop 가운데 찾아낸 것의 비율입니다. 수락 threshold를 높이면 recall을 내주고 precision을 얻습니다. Precision-recall curve는 이 trade-off 전체를 보여 줍니다.
- **Logistic regression.** 가장 단순한 classifier입니다. 입력 숫자 몇 개의 가중합을 1 / (1 + e^(−x))에 넣어 0과 1 사이의 점수로 바꿉니다. 학습은 label이 붙은 예시에서 가중치를 찾는 과정입니다.

## 문제

논문은 기존 4D radar SLAM 시스템이 loop를 어떻게 찾는지, 그리고 왜 그것으로 부족한지 정리합니다.

| 접근 | 작동 방식 | 문제가 되는 지점 |
|---|---|---|
| Radar scan 하나에 ScanContext 적용 (기존 4D radar SLAM 시스템들) | 360°를 보는 센서를 위해 설계된 극좌표 descriptor | 시야가 좁으면 descriptor의 일부만 채워져서, 시점 변화가 작은 loop만 찾습니다 |
| Odometry와 기압계로 탐색 범위 제한 (4DRadarSLAM) | 사전 위치 정보로 탐색 공간을 줄임 | 시점 변화 20°까지만 다룰 수 있습니다 |
| 차량용 radar를 위한 학습 기반 place recognition | CNN이나 transformer descriptor | 논문에 따르면 공개된 방법들은 radar의 높이 차원을 지원하지 않습니다 |
| SOLiD (solid-state lidar용) | 넓은 수직 시야를 활용 | 4D radar의 수직 시야각은 훨씬 좁습니다 |
| 검증 없는 모든 retrieval | 가장 잘 맞는 장소를 그대로 수락 | 터널처럼 비슷한 모습이 반복되는 곳에서는 자신 있게 틀린 매칭이 나옵니다 |

이 모든 문제의 뒤에는 센서의 세 가지 성질이 있습니다.

- **좁은 시야.** 같은 지점을 다른 heading에서 찍은 두 scan은 겹치는 부분이 적습니다. 반대 heading이면 거의 없습니다.
- **듬성듬성하고 noisy한 점.** Scan 하나로는 장소의 모습을 제대로 담지 못합니다. 특히 측정된 높이에 noise가 큽니다.
- **Self-similar한 환경.** 광산에서는 두 실패 요인이 겹칩니다. 겹치는 부분은 적고 닮은 장소는 많습니다.

저자들은 자신들이 아는 한 4D radar로 반대 방향 loop closure를 구체적으로 다룬 첫 연구라고 밝힙니다.

## 핵심 아이디어

1. **장소를 scan이 아닌 submap으로 표현합니다.** 연속한 여러 scan의 점을 로봇 주변에 쌓습니다. Submap은 더 조밀하고, 지금은 로봇 뒤에 있는 부분도 담고 있습니다. 그래서 나중에 반대 방향으로 지나갈 때 겹칠 대상이 생깁니다.
2. **두 번 탐색합니다.** "같은 방향을 보며 다시 왔다"를 한 번, "반대 방향을 보며 다시 왔다"를 한 번 찾습니다. 두 번째 탐색에서는 descriptor를 두 축 모두 뒤집는데, 이는 180° 회전과 같습니다. 탐색마다 distance matrix를 따로 둡니다.
3. **알고 있는 다른 정보도 씁니다.** Odometry가 로봇의 대략적인 위치를 알려 주므로, 말이 안 될 만큼 먼 후보에는 penalty를 줍니다. 또 실제 재방문은 한동안 이어지므로, 진짜 매칭이라면 sequence상의 이웃들도 함께 맞아야 합니다.
4. **1등을 무조건 믿지 않습니다.** 두 submap을 정합한 뒤 정합이 얼마나 잘됐는지 나타내는 숫자들을 모으고, retrieval 거리와 함께 classifier에 넣습니다. 점수가 높은 loop만 pose graph에 들어갑니다.

**비유.** 호텔 복도를 걸어갔다가 나중에 반대 방향으로 돌아온다고 합시다. 지금 어디인지 알아보려면 (1) 한 번 흘끗 본 장면이 아닌 복도의 한 구간을 기억하고, (2) 그 기억을 머릿속에서 돌려 보고, (3) 걸어온 거리를 생각하면 있을 수 없는 층은 제외하고, (4) 이 문 하나만이 아니라 다음 문 몇 개도 맞는지 확인합니다. (5) 문이 전부 비슷하게 생겨서 여전히 확신이 없으면, 수첩에 "512호 앞"이라고 적지 않습니다. 다섯 번째가 introspective한 부분입니다.

| | 기존 4D radar SLAM | 이 논문 |
|---|---|---|
| 장소 표현 | Scan 하나(또는 몇 개) | Keyframe마다 주변의 voxel grid submap |
| Descriptor | 극좌표 ScanContext | Intensity 합을 쓰는 Cartesian CartContext |
| 시점 | 비슷한 시점만(약 20°까지) | 비슷한 시점과 반대 시점을 따로 탐색 |
| Odometry 활용 | 탐색 공간을 딱 잘라 제한하거나 쓰지 않음 | 위치와 heading에 대한 부드러운 Gaussian penalty |
| 수락 전 검사 | 있다면 registration fitness 정도 | Odometry, descriptor, 정합 지표를 함께 보는 classifier |

## 작동 방식

```flow
1. Odometry와 submap | Doppler + IMU odometry를 씁니다. 정적인 점을 로봇 주변의 1 m voxel grid에 쌓고, 3 m마다 submap을 저장합니다.
2. Submap을 descriptor로 | 30 m × 30 m를 20 × 20 격자로 나누고 셀마다 intensity 합을 넣습니다. Double flip으로 반대 시점용 descriptor도 만듭니다.
3. 이전 keyframe 전체 채점 | Joint distance = 0.5 × cosine distance + odometry penalty. 비슷한 시점용과 반대 시점용 matrix 두 개에 저장합니다.
4. Sequence로 걸러 내기 | Keyframe w개 길이의 대각선을 따라 joint distance를 평균합니다. 전체에서 가장 좋은 후보 k개를 남깁니다.
5. 후보 정합 | 후보 submap과 query submap을 point-to-distribution cost로 맞추고, 정합 품질 숫자 세 개를 기록합니다.
6. 검증하고 loop 닫기 | Feature 다섯 개에 대한 logistic regression. Threshold를 넘는 후보 중 최고점이 pose graph edge가 됩니다.
```

![Figure 2. 왼쪽에서 오른쪽으로 진행하는 파이프라인. Submap(빨간 점)을 descriptor(위)와 double flip한 descriptor(아래)로 바꿉니다. 각각을 이전의 모든 keyframe과 비교해 distance matrix 두 개를 얻습니다. 윗줄이 비슷한 시점, 아랫줄이 반대 시점입니다. Sequence filtering을 거치면 진짜 매칭(작은 파란 표시)이 도드라집니다. 선택된 후보 c1~c3을 query에 정합하고(빨강과 파랑 점군이 겹친 그림) 검증합니다. 여기서는 c1과 c2가 거절되고 c3이 loop closure가 됩니다. (논문 그림)](fig2.jpg)

Figure 2가 이 절의 지도입니다. 이 방법은 같은 그룹이 회전식 radar용으로 만든 TBV SLAM을 따릅니다. TBV SLAM은 loop closure를 꼼꼼하게 검증하는 데 초점을 둔 시스템이고, 이 논문은 그것을 더 어려운 4D radar 데이터에 맞게 고쳤습니다.

### 1단계: Odometry와 submap

**Odometry.** 논문은 같은 그룹이 radar odometry 방법들을 비교한 선행 연구의 "Doppler + IMU" 방식을 씁니다. Radar 점마다 Doppler velocity가 붙어 있습니다. 그 점이 센서 쪽으로 얼마나 빨리 다가오거나 멀어지는지를 나타냅니다. 정적인 점이라면 이 값은 센서 자신의 움직임을 그 방향에서 본 것일 뿐입니다. 따라서 서로 다른 방향의 정적인 점 세 개가 있으면 센서의 3D 속도가 정해집니다. 일부 점은 움직이는 물체에 속하거나 noise이므로 three-point RANSAC을 씁니다. 점 세 개를 골라 속도를 계산하고, 다른 점 가운데 몇 개가 그 속도에 동의하는지 세고, 이를 반복해 가장 좋은 것을 남깁니다. IMU가 orientation을 주면 속도를 world 좌표계로 회전시키고, 속도를 적분해 pose를 얻습니다. Scan matching은 쓰지 않습니다. 논문은 Mine-and-Forest dataset에서 이 방식이 scan matching 기반 odometry보다 낫다고 적었습니다.

**Submap.** RANSAC이 정적이라고 판정한 점들을 로봇과 함께 움직이는 voxel grid에 쌓습니다.

| 설정 | 값 | 이유 |
|---|---|---|
| Voxel 크기 ν | 1 m | 쌓인 점군의 해상도 |
| Voxel당 보관하는 점 | 최대 20개 | 로봇이 한곳에 오래 머물러도 밀도가 고르게 유지됩니다 |
| 반경 r_a | 50 m | 실행 시간을 위해 더 먼 점은 버립니다 |
| Keyframe 간격 s | 3 m | 3 m 이동할 때마다 새 keyframe |

Keyframe마다 그때까지 쌓인 점군을 로봇 중심으로 표현해 저장합니다. 이렇게 저장한 점군이 **submap**입니다. RANSAC inlier만 쓰기 때문에 움직이는 물체도 대부분 빠집니다.

이것이 반대 방향 재방문에서 중요한 이유는 다음과 같습니다. Scan 하나에는 앞쪽 80° 부채꼴만 들어 있습니다. Submap에는 로봇이 방금 지나온 구간도 들어 있습니다. 나중에 로봇이 반대 방향으로 돌아오면, 그때의 전방 부채꼴이 보는 곳이 바로 그 구간입니다.

### 2단계: Submap을 descriptor로

Submap을 **CartContext** descriptor I로 압축합니다. r_lo × r_la = 30 m × 30 m 직사각형 안의 점을 모두 모아 n_lo × n_la = 20 × 20개의 셀로 나눕니다. 셀 하나는 1.5 m × 1.5 m입니다. 셀마다 숫자 하나를 넣는데, 어떤 숫자를 넣을지가 문제입니다.

| 셀 값 | 이 radar에서 생기는 문제 |
|---|---|
| 최대 높이 (원래의 CartContext) | Radar의 높이 측정은 noise가 매우 큽니다 |
| 최대 intensity | 이 radar는 지면 점도 실제 장애물만큼 밝게 돌려주는 일이 잦아서, 센서 앞의 빈 공간이 차 있는 것처럼 보입니다 |
| **Intensity 합 ÷ 1000** (이 논문이 쓰는 방식, TBV SLAM에서 가져옴) | – |

합이 잘 통하는 이유는 이렇습니다. 벽이나 나무는 한 셀 안에 점을 세로로 여러 개 쌓지만 지면은 몇 개만 넣습니다. 그래서 합을 쓰면 수직 구조물이 강조되고, 수직 구조물은 안정적인 landmark입니다. 빈 셀은 −1로 두어 "아무것도 없음"과 "약한 반사가 있음"을 구분합니다. 1000으로 나누는 것은 점유 정보와 intensity 사이의 균형을 맞추는 고정 가중치입니다.

**Double flip.** 반대 방향에서 본 장소와 매칭하려면 descriptor를 두 축 모두 뒤집습니다. 작은 2 × 3 예시로 보면 다음과 같습니다.

```
I_sv = | a b c |        I_ov = | f e d |
       | d e f |               | c b a |
```

행과 열을 모두 뒤집는 것은 격자를 180° 돌리는 것과 같습니다. I_sv는 similar viewpoint (sv) 매칭을 찾을 때, I_ov는 opposing viewpoint (ov) 매칭을 찾을 때 씁니다. 추가 비용이 없고, 격자가 Cartesian이며 submap이 로봇 주변 영역을 덮고 있기 때문에 가능한 방법입니다. 직사각형을 로봇 기준으로 정확히 어디에 놓는지는 논문에 나와 있지 않습니다.

### 3단계: 이전 keyframe 전체 채점

Query keyframe q와 그 이전의 모든 후보 keyframe c에 대해 숫자 하나를 계산합니다.

```
d_joint(q, c) = 0.5 · d_cc(I_q, I_c) + d_odom(q, c)
```

d_cc는 두 descriptor를 긴 벡터로 보았을 때의 cosine distance입니다. 방향이 같으면 0이고 최대 2까지 갈 수 있어서, 0.5를 곱해 [0, 1] 범위로 맞춥니다. d_odom은 odometry가 보기에 말이 안 되는 후보에 주는 penalty이고 역시 [0, 1] 범위입니다. 논문은 odometry를 얼마나 믿는지에 따라 0.5를 조정할 수 있다고 말합니다.

Odometry penalty는 1에서 likelihood를 뺀 값입니다.

```
d_odom = 1 − p
p = exp( −t_err² / (2 σ_trans²) ) · exp( −θ_err² / (2 σ_rot²) )
```

Gaussian 종 모양 두 개를 곱한 것입니다. 하나는 위치, 하나는 heading에 대한 것입니다. q와 c가 같은 장소일 수 있다는 데 odometry가 완전히 동의하면 p는 1이고, 어긋날수록 0에 가까워집니다.

**위치 항.**

```
t_err = max( ‖t_q − t_c‖ − ε_trans , 0 ) / dist(c → q)
```

‖t_q − t_c‖는 odometry가 믿는 두 keyframe 사이의 거리입니다. ε_trans = 5 m는 여유분이어서, 5 m 이내는 오차 0으로 칩니다. dist(c → q)는 두 keyframe 사이에 주행한 경로 길이입니다. 이것으로 나누면 간격이 drift **비율**로 바뀌고, 이 비율을 σ_trans = 0.04와 비교합니다. Drift를 4%로 보는, 일부러 보수적으로 잡은 가정입니다.

효과를 보기 위해 우리가 만든 숫자를 넣어 보겠습니다.

| Odometry가 말하는 간격 | 그사이 주행한 거리 | t_err | 위치 factor |
|---|---|---|---|
| 15 m | 500 m | 10 / 500 = 0.02 | exp(−0.125) = 0.88 |
| 45 m | 500 m | 40 / 500 = 0.08 | exp(−2) = 0.14 |
| 15 m | 100 m | 10 / 100 = 0.10 | exp(−3.1) = 0.04 |

15 m의 간격은 500 m를 달린 뒤라면 그럴 수 있고(odometry가 그만큼 drift했을 수 있음), 100 m를 달린 뒤라면 그럴 수 없습니다. Drift가 커질 시간이 많았을수록 gate가 넓어집니다.

**Heading 항.** 이 논문이 TBV SLAM의 척도에 추가한 부분입니다. 기대하는 상대 회전 ΔR은 similar viewpoint 매칭이면 yaw 0°, opposing이면 yaw 180°입니다. 그 기대에서 벗어난 정도는 다음과 같습니다.

```
Δθ = arccos( 0.5 · ( tr( R_q⁻¹ · R_c · ΔR ) − 1 ) )
θ_err = max( Δθ − ε_rot , 0 )
```

Trace에 arccos를 취하는 식은 "회전 행렬의 각도"를 구하는 표준적인 방법입니다. R_q⁻¹ R_c ΔR이 단위행렬이면 0이 됩니다. ε_rot = 5°까지는 허용하고, σ_rot = 3°(경험적으로 정한 값)가 penalty가 커지는 빠르기를 조절합니다. 우리가 만든 숫자로 예를 들면, opposing 매칭을 찾는 중에 odometry가 두 heading의 차이를 172°라고 하면 Δθ = 8°, θ_err = 3°이고 heading factor는 exp(−9 / 18) = 0.61입니다. 표의 첫 행과 합치면 p = 0.88 × 0.61 = 0.54이므로 d_odom = 0.46입니다.

모든 값은 **distance matrix 두 개**에 들어갑니다. 하나는 I_sv와 ΔR = 0°로, 다른 하나는 I_ov와 ΔR = 180°로 계산합니다. (q, c) 원소가 keyframe q와 c 사이의 joint distance입니다.

### 4단계: Sequence로 걸러 내기

Distance matrix에서 값 하나가 낮은 것은 우연일 수 있습니다. 서로 다른 두 장소가 어쩌다 비슷하게 보인 경우입니다. 진짜 재방문은 원소 하나로 끝나지 않습니다. Keyframe이 일정한 간격(3 m)으로 놓여 있으므로, 전에 지나간 구간을 다시 달리면 좋은 매칭이 줄지어 나옵니다. q와 c, q−1과 c−1이 차례로 맞습니다. Matrix에서는 대각선으로 보입니다. 반대 방향으로 달리면 반대쪽 대각선이 됩니다. q−1이 c+1과 맞습니다.

Filtered distance는 해당하는 대각선을 따라 평균을 냅니다.

```
d_filtered,sv(q, c) = (1/w) · Σ for i = 0 … w−1 of  d_joint(q − i, c − i)
d_filtered,ov(q, c) = (1/w) · Σ for i = 0 … w−1 of  d_joint(q − i, c + i)
```

w는 sequence 길이입니다. Mine에서는 keyframe 15개, 나머지 sequence에서는 6개이고, 경로 길이로는 약 45 m와 18 m입니다. 논문은 겹치는 구간이 얼마나 길 것으로 예상되는지에 따라 w를 조정할 수 있다고 말합니다.

이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. w = 6인 경우입니다.

| 후보 | 대각선을 따라간 d_joint | 평균 |
|---|---|---|
| 닮기만 한 장소 | 0.20, 0.80, 0.90, 0.70, 0.85, 0.90 | 0.73 |
| 진짜 재방문 | 0.30, 0.25, 0.20, 0.30, 0.25, 0.20 | 0.25 |

원소 하나만 보면 닮기만 한 장소의 점수(0.20)가 가장 좋습니다. Filtering을 거치면 진짜 재방문이 확실히 이깁니다. 이 아이디어는 stereo camera용 방법인 SPOT에서 가져왔습니다.

그다음 두 filtered matrix를 함께 뒤져 filtered distance가 가장 낮은 후보 k개를 고릅니다. 전체 시스템은 k = 3을 씁니다. 후보는 sv matrix나 ov matrix 중 한쪽에서 나오므로, 대략적인 상대 orientation(0° 또는 180°)을 이미 갖고 있습니다.

### 5단계: 후보 정합

후보 submap을 query submap에 정합합니다. Point-to-distribution 거리의 합을 최소화하는 강체 변환을 찾는 것입니다. 한쪽 점군의 국소 영역을 작은 분포로 요약하고, 다른 쪽 점군의 점들을 대응하는 영역 쪽으로 끌어당깁니다. Point-to-point 매칭보다 듬성듬성하고 noisy한 점을 잘 견딥니다. 정합은 4단계에서 얻은 orientation 추정에서 출발하고, 반대 시점에서는 이것이 꼭 필요합니다. 180°라는 단서가 없으면 optimizer가 반대쪽에서 출발하게 됩니다.

마지막 iteration에서 숫자 세 개를 **정합 품질 지표**로 남깁니다.

- **C_f**: 최종 registration cost. 높으면 두 점군이 잘 맞지 않는다는 뜻입니다.
- **C_a**: 정합된 점 집합의 평균 크기.
- **C_o**: Correspondence 개수. 적으면 겹치는 부분이 적다는 뜻입니다.

논문은 이 세 가지의 이름만 말하고 식은 주지 않습니다.

### 6단계: 검증하고 loop 닫기

최종 결정에는 숫자 다섯 개와 상수 하나로 된 feature 벡터를 씁니다.

```
X = [ d_odom , d_cc , C_f , C_a , C_o , 1 ]ᵀ
y = 1 / ( 1 + e^(−Θ·X) )          accept if y > y_th
```

Θ는 학습한 가중치 벡터이고, 끝의 1은 offset을 학습하기 위한 것입니다. y는 0과 1 사이의 confidence입니다. 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. Θ·X = 2.0이면 y = 0.88이고, Θ·X = −1.5이면 y = 0.18입니다.

**학습.** Retrieval로 찾은 loop 후보들이 그대로 학습 예시가 됩니다. Ground truth와 비교한 registration 오차가 4 m와 2.5° 미만이면 positive, 아니면 negative로 label을 붙입니다. 이 label로 classifier를 학습합니다.

**논문의 설계 노트.** 저자들의 이전 시스템에서는 정합 검사를 별도의 classifier가 맡았고, odometry를 이용해 비지도로 학습했습니다. 이 논문에서는 정합 지표를 하나의 classifier에 직접 넣습니다. 논문이 든 이유는 이렇습니다. 그 비지도 학습에서는 positive 예시가 모두 비슷한 시점이었는데, 이 시스템은 반대 시점 사이의 정합도 판단해야 합니다.

후보 k개 가운데 threshold y_th를 넘으면서 y가 가장 높은 것을 loop edge로 pose graph에 추가합니다. 그다음 odometry edge와 수락된 loop edge로 이루어진 pose graph를 최적화합니다.

## 예시로 따라가기

**1부. 주차장 통로를 반대 방향으로 지나가기.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 차가 통로를 서쪽에서 동쪽으로 지나간 뒤 빠져나갔다가, 400 m를 더 달리고 같은 통로를 동쪽에서 서쪽으로 다시 지나갑니다. Keyframe 40–50이 첫 통과 때 만들어졌고, 지금의 query는 keyframe 180입니다.

| 단계 | 일어나는 일 |
|---|---|
| Submap | Keyframe 180의 submap에는 차가 서쪽을 향해 방금 지나온 통로 구간이 담겨 있습니다. |
| Descriptor | I_sv(180)은 I(45)와 전혀 닮지 않았습니다. 왼쪽에 있던 기둥이 이제 오른쪽에 있기 때문입니다. 뒤집은 I_ov(180)은 I(45)와 맞고 cosine distance는 0.2입니다. |
| Odometry | Odometry에 따르면 400 m를 달린 뒤 두 pose는 9 m 떨어져 있습니다. t_err = 4 / 400 = 0.01, 위치 factor는 0.97입니다. Heading 차이는 177°로 180°에서 5° 여유 안에 있으므로 heading factor는 1입니다. d_odom = 0.03. |
| Joint distance | ov matrix에서 0.5 × 0.2 + 0.03 = 0.13입니다. sv matrix에서는 heading 항만으로 d_odom이 1에 가까워집니다. |
| Sequence | 180 ↔ 45, 179 ↔ 46, 178 ↔ 47 … 모두 0.15 근처이므로 filtered ov distance가 낮게 유지됩니다. Keyframe 45가 상위 3개 안에 듭니다. |
| 정합 | Yaw 180°에서 출발해 수렴합니다. Correspondence가 많고 cost가 낮습니다. |
| 검증 | y가 높아 y_th를 넘습니다. Loop edge 180–45가 추가됩니다. |

**2부. 논문의 광산 복도.** Mine sequence에는 양쪽으로 옆 터널이 일정한 간격으로 난 긴 직선 복도가 있습니다. 옆 터널의 벽이 descriptor에서 가장 강한 feature입니다.

![Figure 5(a). 복도에서의 올바른 정합을 위에서 본 모습. Query submap(녹색)이 후보 submap(파랑) 위에 놓여 있고, 복도 위아래로 튀어나온 옆 터널 벽들이 서로 겹칩니다. (논문 그림)](fig6.jpg)

![Figure 5(b). 같은 종류의 장소에서 생긴 잘못된 정합. Query submap(빨강)이 후보(파랑)의 옆 터널에서 반대편 벽에 맞춰졌습니다. 복도 자체는 완벽하게 겹치고, 튀어나온 부분만 어긋나 있습니다. (논문 그림)](fig7.jpg)

Figure 5(a)와 5(b)에서 복도 밖으로 나온 짧은 가지들을 보면 됩니다. 복도를 반대 방향에서 다시 지나가면 radar는 옆 터널 벽의 **반대쪽** 면을 봅니다. Descriptor에서는 그 두 면이 서로 매칭되고, registration에서는 진행 방향으로 submap을 구속해 주는 것이 없습니다. 벽 하나만큼 밀려도 여전히 잘 맞아 보입니다. 논문은 이 때문에 이 복도의 loop 대부분을 놓친다고 보고합니다. 중요한 것은 그다음입니다. 이런 잘못된 후보는 대부분 classifier 점수가 낮아서 pose graph에 들어가지 않습니다.

![Figure 4. 전체 파이프라인으로 얻은 모든 loop 후보. 왼쪽이 Mine, 오른쪽이 Campus1입니다. 나중에 지나간 경로가 먼저 지나간 경로 위에 떠 있도록 trajectory를 그렸고(그림에 대한 우리의 해석), 세로선 하나가 query와 그 후보를 잇습니다. 녹색: 맞는 loop, confidence 높음. 파랑: 맞는 loop, confidence 낮음. 주황: 틀린 loop, confidence 낮음. 빨강: 틀린 loop인데 confidence가 높은, 위험한 경우. Mine에서는 긴 복도가 거의 전부 주황이고 아래쪽 loop는 녹색입니다. (논문 그림)](fig5.jpg)

Figure 4는 threshold y_th를 F1 score(precision과 recall의 조화평균)가 최대가 되도록 골랐을 때 모든 후보의 결과를 보여 줍니다. 주황과 파랑은 "안전한 실패"입니다. 기회를 놓쳤을 뿐 피해는 없습니다. 위험한 색은 빨강뿐이고, 빨강은 많지 않습니다.

## 결과

**실험 구성.** Sequence는 네 개입니다. **Mine**과 **Forest**는 공개된 Mine-and-Forest-radar-dataset에서 가져왔습니다. Forest는 큰 loop를 같은 방향으로 두 번 돈 것이고, Mine에는 반대 방향으로 지나가는 구간도 있습니다. **Campus1**과 **Campus2**는 눈 덮인 캠퍼스의 같은 경로를 새로 기록한 것으로, loop 대부분이 반대 시점입니다. Campus1은 dataset과 같은 단거리 radar 설정(최대 range 42 m)을 쓰고, Campus2는 range 해상도를 낮추는 대신 더 긴 range(78 m)를 씁니다. Ground truth는 lidar SLAM trajectory(HDL-graph-slam)입니다. 나무 아래와 지하 통로에서 RTK-GNSS에 noise가 크기 때문입니다.

**무엇을 정답으로 치는가.** 검출한 loop의 registration 오차가 4 m와 2.5° 미만이면 true positive입니다. 두 keyframe이 6 m 이내에 있으면 loop가 존재했던 것으로 봅니다.

**Baseline이 없습니다.** 저자들은 공정한 비교가 사실상 어렵다고 주장합니다. 유일한 오픈소스 4D radar SLAM은 시점 변화가 20°로 제한되고, 공개된 place recognition 방법들은 높이 차원을 쓰지 않는다는 것입니다. 그래서 평가는 자신들의 구성 요소에 대한 ablation과, odometry만 쓴 경우와의 비교로 이루어집니다.

**Ablation.** 구성은 여섯 가지이고, 번호가 올라갈 때마다 요소가 하나씩 추가됩니다.

| # | 구성 |
|---|---|
| 1 | Scan 하나로 만든 CartContext (double flip 포함) |
| 2 | Submap으로 만든 CartContext |
| 3 | + sequence filtering |
| 4 | + odometry similarity, 위치만 |
| 5 | + odometry similarity, 위치와 heading |
| 6 | + 상위 3개 후보를 뽑아 classifier 점수가 가장 높은 것을 선택 |

![Figure 3(a). Mine에서 구성 1~6의 precision-recall curve. 각 곡선은 더 찾을 loop가 없는 지점에서 끝납니다. 곡선 1~3은 recall 0.2 전에 끝나고, 4와 5는 0.4에 조금 못 미치며, 6(갈색)은 약 0.55까지 갑니다. (논문 그림)](fig3.jpg)

![Figure 3(b). Campus1에서의 같은 그래프. 여기서는 앞쪽 단계의 효과가 더 큽니다. 곡선 1(파랑)은 recall 0.03 근처, 2는 0.1 근처, 3은 0.25 근처, 4와 5는 0.45 근처, 6은 0.5 근처에서 끝납니다. 곡선 6은 점수가 가장 높은 후보가 false positive여서 precision 0에서 시작합니다. (논문 그림)](fig4.jpg)

각 구성의 최대 recall은 다음과 같습니다. Figure 3(a)와 3(b)의 그래프에서 읽은 값이라 근삿값입니다.

| # | Mine | Campus1 |
|---|---|---|
| 1 Scan 하나 | 0.13 | 0.03 |
| 2 Submap | 0.16 | 0.10 |
| 3 + sequence | 0.18 | 0.25 |
| 4 + odometry (위치) | 0.37 | 0.44 |
| 5 + odometry (heading) | 0.38 | 0.45 |
| 6 + 상위 3개 | 0.54 | 0.50 |

**Trajectory 정확도.** t_rel과 r_rel은 KITTI relative error입니다. 100 m에서 800 m 구간의 평균 drift를 거리에 대한 백분율과 100 m당 도로 나타냅니다. ATE (absolute trajectory error)는 주행 전체에서 추정 위치와 ground truth 위치 사이 거리의 root mean square입니다.

**Radar odometry만 사용**

| Sequence | t_rel % | r_rel °/100 m | ATE m |
|---|---|---|---|
| Mine | 1.04 | 0.313 | 6.541 |
| Campus1 | 3.94 | 1.281 | 14.14 |
| Campus2 | 4.93 | 1.227 | 27.27 |
| Forest | 1.24 | 0.625 | 5.440 |

**제안한 loop closure를 넣은 전체 SLAM**

| Sequence | t_rel % | r_rel °/100 m | ATE m |
|---|---|---|---|
| Mine | 0.71 | 0.264 | 2.995 |
| Campus1 | 2.70 | 1.566 | 2.503 |
| Campus2 | 3.77 | 1.494 | 10.24 |
| Forest | 0.40 | 0.266 | 0.433 |

Mine과 Campus1은 논문이 "training sequence"라고 부르는 것들입니다. 각 sequence를 그 sequence 자신으로 학습한 classifier로 평가했다는 것이 우리의 해석입니다. Campus2와 Forest에는 Campus1에서 학습한 classifier를 그대로 씁니다.

![Figure 6. 두 training sequence의 trajectory를 3D로 그린 것. 검은 점선: lidar SLAM reference. 파랑: loop closure를 넣은 SLAM. 보라: odometry만 쓴 경우. Campus1(오른쪽)에서는 보라색 odometry 경로가 뒤쪽 바퀴에서 reference 아래로 가라앉고, 파란 SLAM 경로는 reference 위에 그대로 있습니다. (논문 그림)](fig8.jpg)

![Figure 7. Campus1에서 학습한 classifier를 다른 곳에 적용했을 때의 trajectory. 왼쪽: Campus2. SLAM(파랑)이 odometry(보라)보다 reference에 가깝지만 아래쪽에서는 여전히 벌어집니다. 오른쪽: Forest. SLAM과 reference가 겹칩니다. (논문 그림)](fig9.jpg)

**실행 시간** (Mine sequence, AMD Ryzen 9 7950X CPU)

| 단계 | 시간 |
|---|---|
| Surface normal 계산 | keyframe당 28 ms |
| Descriptor 생성 | keyframe당 0.8 ms |
| Loop retrieval | keyframe당 8 ms |
| Registration | 후보당 13 ms |
| Verification | 후보당 2 ms |
| Loop closure 전체, k = 3 | 86 ms |
| Pose graph 최적화, keyframe 1369개 | 111 ms |

이 숫자들을 읽는 법은 다음과 같습니다.

- **Retrieval에 가장 쓸모 있는 단서는 odometry입니다.** 위치 prior를 넣으면 도달할 수 있는 recall이 두 sequence 모두에서 대략 두 배가 됩니다(Mine 0.18 → 0.37, Campus1 0.25 → 0.44, 그래프에서 읽은 값).
- **Submap과 sequence filtering은 캠퍼스에서 효과가 크고 광산에서는 작습니다.** 저자들의 설명은 이렇습니다. 기하적으로 균일한 광산에서는 점이 늘어도 descriptor에 새로운 구조가 거의 더해지지 않습니다.
- **Heading prior는 거의 도움이 되지 않습니다**(곡선 4와 5가 거의 겹칩니다). 논문은 같은 시점과 반대 시점 가운데 어느 쪽인지는 orientation에 대한 사전 추정 없이도 고를 수 있다고 결론짓습니다. 두 descriptor만으로 이미 구분된다는 뜻입니다.
- **상위 3개를 쓰면 recall을 얻고 위험이 늘어납니다.** Recall은 약 0.5까지 오르지만, Campus1에서는 전체에서 점수가 가장 높은 후보가 false positive입니다. 저자들도 후보를 여러 개 뽑으면 false positive가 늘 수 있다고 경고합니다.
- **Recall은 절반 근처에서 멈춥니다.** 가능한 loop의 절반가량은 끝내 찾지 못합니다. 주로 코너(heading 차이가 0°도 180°도 아닌 곳)와 광산 복도에서 놓칩니다.
- **ATE는 네 sequence 모두에서 좋아집니다.** 직접 계산해 보면 감소 폭은 54%(Mine), 82%(Campus1), 62%(Campus2), 92%(Forest)입니다. 논문 본문과 초록은 "최대 82%"라고 쓰는데 이는 Campus1의 값이고, 논문 자신의 표에서는 Forest의 상대적 개선이 더 큽니다. Campus1의 개선은 주로 수직(z) 방향 drift가 사라진 데서 오고, Figure 6에서 볼 수 있습니다.
- **Rotation drift가 항상 좋아지는 것은 아닙니다.** r_rel은 Campus1(1.281 → 1.566)과 Campus2(1.227 → 1.494)에서 나빠집니다. 논문은 translation drift와 ATE의 개선만 주장합니다.
- **다른 환경에서도 통하지만 일부만입니다.** Campus1 classifier로 Forest는 아주 잘 되지만, radar 설정을 바꿔 기록한 Campus2는 loop 일부를 놓치고 ATE가 10.24 m로 남습니다. 저자들은 classifier가 다른 환경으로 옮겨 갈 수는 있지만 point cloud 특성이 바뀌면 다시 학습해야 한다고 결론짓습니다.
- **속도는 문제가 되지 않습니다.** 3 m 이동할 때마다 loop closure 시도 한 번에 86 ms이므로 background thread에서 돌리기에 충분합니다.

## 한계

저자들이 밝힌 것은 다음과 같습니다.

- **시점이 두 가지뿐입니다.** 재방문이 약 0°나 180°로 일어난다고 가정하고 설계했습니다. Heading 차이가 그 사이인 코너에서는 loop를 자주 놓칩니다. Rotation-invariant descriptor가 향후 과제로 언급됩니다.
- **Self-similar한 복도에서는 여전히 retrieval과 registration이 실패합니다.** 그 결과로 생긴 잘못된 loop 대부분은 classifier가 걸러 내지만, loop 자체는 잃습니다.
- **Classifier가 센서 설정에 의존합니다**(Campus2 결과).
- **다른 방법과의 비교가 없습니다.**

우리가 보기에 더 있는 한계는 다음과 같습니다.

- **Training sequence에서 낸 결과입니다.** Precision-recall curve, Figure 4, 그리고 trajectory 표의 Mine과 Campus1 행은 classifier를 학습한 바로 그 sequence에서 계산했습니다(논문이 "training sequence"라고 부릅니다). 따로 떼어 둔 것은 Campus2와 Forest뿐이고, 이 둘에 대해서는 precision-recall curve가 없습니다.
- **Figure 4의 threshold는 ground truth를 보고 골랐습니다**(F1 최대). Trajectory 표를 어떤 threshold로 만들었는지는 논문에 없습니다.
- **위험한 실패는 줄었을 뿐 없어지지 않았습니다.** Figure 4에는 빨간 선이 몇 개 남아 있고, Campus1에서는 점수가 가장 높은 후보가 틀린 loop입니다.
- **정답 기준이 느슨합니다.** 4 m와 2.5°까지 맞는 loop로 칩니다. 광산에서는 괜찮을 수 있지만 정밀한 기동에는 거친 기준입니다.
- **손으로 정한 파라미터가 있습니다.** Sequence 길이가 환경마다 다르고(15 대 6), σ_rot은 경험적으로 정했으며, 4% drift 가정은 odometry가 적어도 그 정도 품질이어야 성립합니다. 이런 선택의 영향은 분석하지 않았습니다.
- **Label에 ground truth가 필요합니다.** 학습하려면 reference trajectory(여기서는 lidar SLAM)가 있어야 하므로 self-supervised 방법이 아닙니다.
- **세부 설명이 부족합니다.** C_f, C_a, C_o는 이름만 있고 정의가 없으며, descriptor 직사각형의 위치도 나와 있지 않습니다. Sequence filter를 본문에서는 k와 "합"으로 설명하는데 식은 w와 평균을 씁니다.
- **평가 규모가 작습니다.** Sequence 네 개, radar 모델 하나입니다.

## 궁금할 만한 질문

**Q. 여기서 "introspective"는 정확히 무엇을 뜻하나요?**
시스템이 이미 가진 신호로 자기 출력을 스스로 평가한다는 뜻입니다. Registration이 얼마나 잘 수렴했는지, correspondence를 몇 개 찾았는지, 매칭이 odometry의 예상에서 얼마나 벗어났는지를 봅니다. 실행 중에는 외부 reference를 참조하지 않습니다. 목적은 "잘 모르겠다"를 제대로 말하는 것입니다. 의심스러운 loop는 지도를 망가뜨리기 전에 버립니다.

**Q. Double flip만으로 충분한가요? 90°로 재방문하면 어떻게 되나요?**
Double flip은 heading이 정확히 180° 바뀐 경우를 처리하고, 뒤집지 않은 descriptor는 약 0°를 처리합니다. 그 밖의 경우는 다루지 못합니다. 논문도 이 점을 숨기지 않습니다. 코너에서 loop를 자주 놓치며, 이를 "우리 설계 결정의 단점"이라고 부릅니다. 그래도 실제로 통하는 이유는, 도로나 터널의 로봇은 대개 같은 선을 따라 한 방향이나 그 반대 방향으로 재방문하기 때문입니다.

**Q. Odometry를 고치려고 찾는 loop를 odometry로 찾는 것은 순환 논리 아닌가요?**
Gate가 빡빡하다면 그렇습니다. 하지만 gate는 부드럽고 주행 거리에 따라 넓어집니다. 허용 범위는 5 m에 경로 길이의 일정 비율을 더한 것이고, 4% drift가 표준편차 하나에 해당합니다. 1 km를 달린 뒤라면 45 m 어긋나도 표준편차 하나 안쪽입니다. Odometry는 불가능한 후보를 배제하는 데 쓰일 뿐, 매칭 위치를 정확히 짚는 데 쓰이지 않습니다.

**Q. 흔히 쓰는 최대 높이보다 intensity 합이 더 잘 통하는 이유는 무엇인가요?**
Radar의 높이는 noise가 매우 크고, 이 radar는 지면 점을 실제 장애물만큼 밝게 돌려주는 일이 잦습니다. 셀 안의 합은 점이 많이 쌓인 셀에 높은 값을 주는데, 벽이나 나무줄기 같은 수직 구조물이 바로 그런 셀을 만듭니다. 논문은 이 encoding을 TBV SLAM에서 가져왔고, 이 논문 안에서 따로 ablation하지는 않았습니다.

**Q. 왜 neural network가 아닌 logistic regression인가요?**
논문은 이 선택을 설명하지 않습니다. 우리의 해석은 이렇습니다. Feature가 다섯 개이고 label이 붙은 후보는 sequence당 많아야 수천 개이므로, 선형 모델로 충분하고, 싸며(후보당 2 ms), 과적합하기 어렵습니다. TBV SLAM도 같은 선택을 했습니다.

**Q. 개선 가운데 retrieval의 몫과 verification의 몫은 각각 얼마인가요?**
Ablation에서는 둘이 섞여 있습니다. Odometry similarity가 retrieval 거리와 classifier 양쪽에 모두 들어갑니다. Retrieval만 쓴 행도, verification을 뺀 행도 없습니다. 말할 수 있는 것은, F1이 최대인 threshold에서 틀린 후보 대부분이 Figure 4의 "confidence 낮음" 그룹에 있다는 점입니다. 광산 복도에서는 verification이 실제로 제 역할을 하고 있습니다.

**Q. 재현하려면 무엇이 필요한가요?**
점마다 Doppler와 intensity를 주는 4D imaging radar, IMU, 같은 그룹 선행 연구의 Doppler + IMU odometry, point-to-distribution registration, 그리고 학습 후보에 label을 붙일 reference trajectory가 필요합니다. 논문은 주요 파라미터를 모두 싣고 있지만(Table I) 코드 링크는 없습니다.

## 실전 관점

**주차 스택에서의 위치.** 이 논문은 SLAM back end의 loop closure 층입니다. 그리고 겨냥하는 상황은 주차에서 매일 겪는 것입니다. 통로를 방향마다 한 번씩 지나가고, 두 번의 통과 사이에 센서 데이터가 겹치는 부분은 적으며, 기둥과 선이 반복됩니다. 세 가지 요소는 radar와 무관해서 AVM 기반을 포함해 registration 기반 SLAM이라면 어디에나 올릴 수 있습니다. (1) 반대 방향 통과를 위한 double flip Cartesian descriptor, (2) 주행 거리에 따라 넓어지는 부드러운 odometry gate, (3) registration 통계를 수락/거절 결정으로 바꾸는 classifier입니다.

**실제 차에서 문제가 될 부분.**

- **센서와 odometry.** 파이프라인은 점마다 Doppler가 붙은 4D radar를 전제로 합니다. 그것이 없으면 1단계를 차에 있는 odometry로 바꿔야 하고, 4% drift 가정이 그 odometry에도 맞는지 다시 확인해야 합니다.
- **코너.** 주차장에는 통로로 들어가고 나오는 90° 회전이 많습니다. 이 방법은 0°와 180°만 찾고, 논문에서도 코너를 놓치는 것이 보입니다.
- **스케일.** 여유분이 5 m, keyframe 간격이 3 m이고, 4 m 이내의 loop를 맞는 것으로 칩니다. 주차 칸 폭에 비하면 거친 값이어서 gate를 줄여야 하는데, 그때 이 방법이 어떻게 동작할지는 알 수 없습니다.
- **Aliasing.** 광산에서는 일정한 간격의 옆 터널 때문에 retrieval과 registration이 실패했습니다. 일정한 간격의 기둥도 같은 문제입니다. 많은 loop를 잃을 것으로 예상해야 하고, 잘못된 loop를 막는 일은 classifier에 맡겨야 합니다.
- **재학습.** 같은 radar의 두 설정 사이에서도 classifier를 그대로 쓰기 어려웠습니다. 다른 센서라면 전용 label이 반드시 필요하고, 그러려면 reference trajectory가 있어야 합니다.

**일주일 안에 해 볼 실험.** Reference trajectory가 있는 주차장 주행 로그를 가져옵니다. 지금 쓰는 SLAM 시스템이 제안하는 loop 후보마다 d_odom(논문 식에 차의 odometry를 넣어 계산), descriptor 거리, registration의 최종 cost와 correspondence 개수를 기록합니다. Reference와 비교한 오차로 후보마다 label을 붙이고, logistic regression을 학습한 뒤, registration fitness에 단순히 threshold를 건 경우의 precision-recall curve와 나란히 그립니다. 주행 하나로 학습하고 다른 주행으로 test합니다. 이 논문이 precision-recall curve에 대해서는 하지 않은 일입니다. 이와 별도로 double flip descriptor를 추가해 반대 방향 통과에서 loop가 몇 개 새로 잡히는지 셉니다.

**논문 아이디어.** 빈자리가 두 군데 보입니다. 첫째, 복도에서의 실패는 degeneracy 문제입니다. Registration이 진행 방향으로 구속되지 않는데, 논문은 이를 cost와 correspondence 개수를 통해 간접적으로만 잡아냅니다. Degeneracy를 직접 나타내는 척도(예를 들어 registration Hessian의 최소 eigenvalue)를 classifier feature로 추가하고, 남아 있는 빨간 경우가 사라지는지 보이면 깔끔한 기여가 됩니다. 둘째, 다층 주차장에서 introspective loop 검증을 평가한 연구가 없습니다. 다층 주차장은 닮은 장소가 수직으로 쌓여 있고 z 방향 odometry가 가장 약한 곳입니다. 주차 칸 스케일의 threshold로, 따로 떼어 둔 데이터에서 평가하면 그것만으로도 논문이 됩니다.

## 용어 정리

- **4D imaging radar**: 좁은 시야 안에서 점마다 range, azimuth, elevation, Doppler velocity가 있는 point cloud를 내주는 solid-state radar.
- **Submap**: 여기서는 로봇에서 50 m 이내의 정적인 radar 점을 1 m voxel grid에 쌓은 것으로, 3 m마다 생기는 keyframe에서 저장합니다.
- **CartContext**: 센서 주변의 Cartesian 격자에 셀마다 값 하나를 넣은 place descriptor. 여기서는 intensity 합을 담은 20 × 20 셀입니다.
- **Double flip**: Descriptor를 두 축 모두 뒤집는 것. 180° 회전과 같고, 반대 방향에서 본 장소와 매칭할 때 씁니다.
- **Joint distance**: Descriptor 사이 cosine distance의 절반에 odometry 기반 penalty를 더한 값. 낮으면 "아마 같은 장소"라는 뜻입니다.
- **Sequence filtering**: Distance matrix의 대각선을 따라 연속한 keyframe 쌍 w개의 joint distance를 평균해, 어쩌다 닮은 장소를 눌러 주는 방법.
- **Introspective verification**: 시스템 자신의 품질 지표(registration cost, correspondence, odometry와의 일치)로 loop closure를 믿을지 결정하는 것.
- **ATE**: Absolute trajectory error. 추정 trajectory와 reference trajectory 사이 거리의 root mean square.
