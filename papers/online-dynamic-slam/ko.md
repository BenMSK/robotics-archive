> **TL;DR** DynoSAM 저자들이 Dynamic SLAM을 온라인으로 돌아가게 만든 논문입니다. 새로 제안한 "Hybrid" factor graph는 정확한 world frame 물체 motion은 유지하면서, 물체 위의 점은 고정된 물체 좌표계에 한 번만 저장합니다. 덕분에 incremental solver인 iSAM2가 적은 계산으로 갱신할 수 있습니다. 여기에 그래프를 정적 smoother 하나와 물체별 smoother로 나눈 "Parallel-Hybrid"는 시험한 24개 시퀀스를 모두 1–5 Hz로 끝까지 처리합니다. Incremental baseline보다 약 5배 빠르고, 정확도 손실은 작습니다.

| 한눈에 보기 | |
|---|---|
| **과제** | Dynamic SLAM을 프레임이 들어올 때마다 incremental하게 풀기. 카메라 pose, 정적 지도, 움직이는 모든 물체의 motion을 추정합니다 |
| **입력 → 출력** | DynoSAM front-end가 만든 정적 점과 물체별 3D 점 track(RGB-D, instance mask, optical flow에서 얻음) → 카메라 pose, 처음 본 시점부터의 물체 motion, 물체 pose와 속도, 계속 커지는 물체별 점 지도 |
| **핵심 아이디어** | Hybrid는 motion은 world frame에 두되 물체의 점은 고정된 "embedded" 물체 좌표계에 한 번만 저장해, 점이 그래프의 leaf가 되게 합니다. Parallel-Hybrid는 정적 장면용 iSAM2 하나와 물체별 iSAM2를 따로 두고 카메라 pose prior로만 연결합니다 |
| **실험 환경** | 24개 시퀀스. 정확도는 KITTI tracking(9개), Outdoor Cluster(4개), OMD S4U(1개)에서, 시간 측정에는 VIODE(6개)와 TartanAir Shibuya(4개)를 추가. Intel Core i9-9900, RAM 32 GB |
| **대표 결과** | Parallel-Hybrid는 24개 시퀀스를 모두 끝내고 갱신 한 번에 평균 75–1,332 ms가 걸립니다. Incremental baseline은 24개 중 4개만 끝냅니다. 회전 motion 오차는 14개 시퀀스 중 12개에서 batch baseline보다 나쁩니다 |
| **코드** | 오픈소스인 DynoSAM 프레임워크(GTSAM 4.2.0) 안에 구현했습니다. 새 back-end에 대한 별도 링크나 공개 계획은 논문에 없습니다 |

## 왜 이 논문인가

차가 지하 주차장을 천천히 지나가는데 앞에서 다른 차가 후진해 나옵니다. Planner가 대응하려면 그 차의 pose와 속도를 주행이 끝난 뒤가 아니라 지금 알아야 합니다. DynoSAM(이 목록에 함께 있습니다)은 바로 이 정보를 SLAM factor graph 안에서 정확하게 추정합니다. 하지만 back-end가 batch 최적화여서, DynoSAM 논문에 따르면 시퀀스 하나에 80–700 s가 걸립니다.

이 논문은 같은 연구실이 낸 "온라인으로 만들기" 후속편입니다. 어느 SLAM back-end에나 통하는 factor graph 설계의 교훈도 담겨 있습니다. 같은 물리 현상이라도 그래프를 어떻게 쓰느냐에 따라 incremental solver가 매끄럽게 돌기도 하고 메모리 부족으로 멈추기도 합니다.

저자들은 자신들이 아는 한 Dynamic SLAM에 incremental 최적화를 적용한 첫 연구라고 밝힙니다.

## 먼저 알아둘 것

- **World-centric 물체 motion (DynoSAM에서 온 개념).** 강체가 두 시점 A와 B 사이에 움직인 것을 world frame의 SE(3) 변환 ᵂH(A→B) 하나로 씁니다. 시점 A의 물체 위 아무 점에나 이 변환을 적용하면 시점 B의 같은 점이 나오고, 물체의 pose에 적용하면 B에서의 pose가 나옵니다. 물체의 "중심"을 정할 필요가 없습니다. 이전 연구는 연속한 프레임(k−1→k)에만 썼는데, 이 논문은 임의의 두 시점 사이에 씁니다.
- **Variable elimination과 fill-in.** Factor graph는 변수를 하나씩 소거하면서 풉니다. 변수 하나를 소거하면 그 변수의 이웃들이 서로 연결됩니다. 이웃이 둘인 변수는 연결 하나를 만들고, 이웃이 열인 변수는 최대 45개를 만듭니다. Sparse한 그래프에서는 이 비용이 작습니다. 연결이 촘촘한 그래프에서는 새 연결이 계속 쌓이고("fill-in") 계산량이 급격히 늘어납니다.
- **Bayes tree와 clique.** 소거 결과는 트리로 저장할 수 있습니다. 트리의 각 노드가 **clique**인데, 서로 의존해서 한꺼번에 풀어야 하는 변수 묶음입니다. Clique가 작으면 문제가 sparse하고 계산이 가볍습니다. 거대한 clique 하나는 dense한 행렬을 뜻합니다. Clique 하나를 푸는 비용은 대략 크기의 세제곱에 비례해 늘어납니다.
- **iSAM2.** Bayes tree 위에서 동작하는 incremental solver입니다. 새 측정이 들어오면 그 측정과 관련된 clique만 다시 계산하고 나머지는 그대로 둡니다. 최근에 바뀐 변수를 root 가까이에 두므로 계산이 트리 위쪽에서 끝납니다. 정적 SLAM이 실시간으로 도는 이유입니다. 다만 clique가 작을 때만 이득이 있습니다.
- **Relinearization.** 문제가 비선형이어서, iSAM2는 변수 값이 바뀌면 그 주변에서 선형 근사를 가끔 다시 계산하고, 이때 변수 순서도 다시 정할 수 있습니다. `relinearizeSkip`(이 글에서는 λrs)은 이 검사를 몇 step마다 할지 정하는 설정입니다. 1이면 매 step 검사하고(변수 순서가 더 좋아지지만 시간이 더 듭니다) 10이면 열 번에 한 번 검사합니다.

## 문제

Dynamic SLAM을 쓰는 기존 방식 두 가지는 장점이 하나씩 있습니다.

| Formulation | 물체 위의 점 | 장점 | 약점 |
|---|---|---|---|
| Object-centric (DynaSLAM II) | 점 하나에 상수 변수 하나, 물체의 body frame에 저장 | 변수가 적습니다 | 강체 운동학이 암묵적으로만 들어가고, 보고된 motion 정확도가 낮습니다 |
| World-centric (DynoSAM) | 점 하나에 프레임마다 world frame 변수를 새로 만듦 | 강체 motion이 명시적이고 정확합니다 | 변수가 아주 많고 연결이 촘촘한 그래프가 됩니다 |

World-centric 그래프를 incremental하게 풀면 세 가지 이유가 겹쳐 문제가 생깁니다.

- 움직이는 물체 위의 점은 프레임마다 새 변수가 되고, 연속한 프레임의 변수들이 motion factor로 길게 이어집니다.
- 물체의 motion 하나가 그 물체의 모든 점과 두 프레임에 걸쳐 연결됩니다.
- 모든 물체가 같은 카메라 pose에 연결됩니다.

iSAM2가 변수를 소거하면 이 연결들이 fill-in을 일으킵니다. Clique는 모든 물체의 변수를 한꺼번에 담을 때까지 커집니다.

![Figure 2. 물체 3개를 4프레임 동안 관측한 간단한 장면에서 world-centric formulation이 만드는 Bayes tree. 빨간 테두리의 clique(오른쪽에 확대)에는 세 물체의 변수가 모두 들어 있습니다. Motion H, 카메라 pose X, 여러 점 m이 한 묶음입니다. 갱신할 때마다 이 큰 묶음을 다시 풀어야 합니다. (논문 그림)](fig4.jpg)

Figure 2에서 빨간 clique 안의 label을 읽어 보십시오. 물체 번호가 서로 다른 H 변수, 카메라 pose, 여러 점이 섞여 있습니다. 어느 한 물체의 측정이 새로 들어와도 solver는 이들 모두가 든 묶음을 다시 풀어야 합니다.

실제 시퀀스에서 incremental baseline은 느려지는 정도로 끝나지 않습니다. Variable elimination이 결국 시스템 메모리를 넘어서고 프로그램이 멈춥니다. 논문은 multi-robot SLAM에도 비슷한 문제가 있다고 덧붙입니다.

## 핵심 아이디어

두 formulation에서 좋은 쪽만 가져옵니다.

- **World-centric 방식에서**: 물체 motion을 world frame의 강체 변환으로 둡니다. 강체 운동학이 정확히 지켜집니다.
- **Object-centric 방식에서**: 물체의 각 점을 물체 좌표계 안의 **상수 변수 하나**로 둡니다.

둘을 이어 주는 것이 고정된 **embedded frame** L_e입니다. 물체를 처음 본 시각 e에 만듭니다. 그 뒤 프레임 k의 상태 변수는 프레임 간 motion이 아니라 ᵂH(e→k)입니다. Embedded frame과 거기 붙은 모든 점을 시각 e에서 시각 k로 옮기는 motion입니다. 시각 k에서 점의 world 위치는 다음과 같습니다.

```
ᵂm(k) = ᵂH(e→k) · L_e · m
```

풀어 쓰면 이렇습니다. Embedded frame 안에 고정된 점 좌표 m을 물체를 처음 본 자리(L_e)를 기준으로 world에 놓고, 그 뒤로 누적된 물체의 motion만큼 옮깁니다.

![Figure 3. 세 프레임에서 관측한 물체 하나의 Hybrid 표현. Embedded frame {L_e}는 처음 본 순간(왼쪽 위)에 정해집니다. 각 점 m은 이 frame에 한 번만 저장됩니다. Motion ᵂH(e→k−1)과 ᵂH(e→k)가 frame과 모든 점을 이후 위치로 옮기고, 각 카메라 X는 자기에게 보이는 점을 측정합니다(z₃D). (논문 그림)](fig1.jpg)

Figure 3에서 두 motion 화살표는 같은 곳, 즉 처음 본 순간의 embedded frame에서 출발합니다. DynoSAM과 달라진 점이 이것입니다. DynoSAM이었다면 각 화살표가 앞 화살표가 끝난 곳에서 출발했을 것입니다.

**비유.** 시내를 달리는 관광버스를 생각해 봅시다. World-centric 방식은 신호등에 설 때마다 승객 전원의 현재 주소를 새로 적습니다. Hybrid 방식은 좌석 배치도를 한 번만 그려 두고 버스의 위치만 추적합니다. 어느 승객의 현재 주소든 필요할 때 계산할 수 있습니다. 버스 위치에 좌석 위치를 더하면 됩니다. 새 승객이 타면 배치도에 좌석 하나를 추가할 뿐, 신호등마다 주소를 새로 적지 않습니다.

| | DynoSAM (world-centric) | 이 논문 (Hybrid) |
|---|---|---|
| 점 변수 | 프레임마다 새로 생성 | 점 하나에 하나, 끝까지 유지 |
| Motion 변수 | 프레임 간 H(k−1→k) | 처음 본 시점부터의 H(e→k) |
| 물체 pose | 첫 pose에서 motion을 모두 곱함 | 곱 한 번: H(e→k) · L_e |
| 물체 지도 | 프레임마다 별도의 점 구름 | 새 부분이 보일 때마다 한 frame 안에서 커짐 |
| Smoothing prior | World frame에서 계산 | 물체의 body frame에서 계산 |
| Solver | Batch, Levenberg–Marquardt | Incremental, iSAM2 |

두 번째 아이디어인 **Parallel-Hybrid**는 남은 연결까지 끊습니다. Hybrid 그래프에서도 모든 물체가 카메라 pose를 공유합니다. 그래서 그래프를 정적 문제 하나와 물체별 작은 문제 여러 개로 나누고, 각각 별도의 iSAM2로 풉니다.

## 작동 방식

```flow
1. Front-end | DynoSAM의 front-end가 RGB-D, instance mask, optical flow로부터 정적 점과 물체별 3D 점 track을 만듭니다.
2. Embedded frame 생성 | 물체를 처음 본 순간, 처음 관측한 점들의 중심에 identity 회전으로 L_e를 둡니다.
3. Hybrid factor 구성 | 측정한 물체 점마다 motion factor 하나, 연속한 motion 세 개마다 body frame smoothing factor 하나.
4. 그래프 분할 | Motion factor를 따라 잘라서 정적 그래프 하나와 물체별 그래프로 나누고, 각각 iSAM2를 둡니다.
5. Smoother 갱신 | 정적 쪽을 먼저 갱신합니다. 거기서 나온 카메라 pose와 covariance가 모든 물체 smoother 안의 prior가 됩니다.
6. 결과 읽기 | Pose = H(e→k) · L_e. 속도는 연속한 pose에서 계산. 물체 지도는 모든 점을 시각 k로 옮긴 것.
```

논문은 세 가지 변형을 평가합니다. **Hybrid**는 1–3단계를 쓰고 그래프 전체를 batch로 풉니다. **iHybrid**는 1–3단계를 쓰고 그래프 전체를 iSAM2 하나로 풉니다. **Parallel-Hybrid**는 여기에 4–5단계를 더합니다.

표기는 따로 말하지 않으면 모두 world frame 기준입니다. `X(k)`는 프레임 k의 카메라 pose, `L(k)`는 물체의 pose, `H(A→B)`는 시각 A에서 B까지의 물체 motion, `m`은 embedded frame에 저장한 점, `z`는 카메라 좌표계에서 측정한 3D 점입니다.

### 1단계: Front-end

**입력**은 RGB-D 프레임이고, **출력**은 프레임 k마다의 정적 3D 점 측정값과, 추적 중인 물체 j마다의 track id가 붙은 3D 점 측정값입니다.

여기에는 새로운 것이 없습니다. DynoSAM의 front-end를 그대로 씁니다. Instance mask와 dense optical flow로 물체별 점 track을 만들고, depth로 픽셀을 3D 점으로 바꾸고, PnP와 RANSAC으로 카메라 pose와 물체 motion의 초기값을 구합니다. 이 논문은 back-end만 다루고, 시간 수치도 back-end만 잰 것입니다.

### 2단계: Embedded frame 생성

**입력**은 시각 e에 새 물체를 처음 측정한 값이고, **출력**은 world에 고정된 pose L_e입니다.

L_e는 물체를 처음 측정한 점들의 중심에 identity 회전으로 둡니다. 그 뒤로는 바뀌지 않으며 변수가 **아닙니다**.

임의로 정해도 괜찮은 이유는 motion이 world frame motion이기 때문입니다. 이 motion은 강체 전체를 옮기므로, 그 강체에 붙은 frame이라면 어디에 있든 올바르게 옮깁니다. 다만 모든 pose가 L_e를 기준으로 정해진다는 뜻에서 물체 trajectory 전체는 L_e에 의존합니다.

```
L(k) = H(e→k) · L_e
```

시각 k의 물체 pose는 embedded frame을 처음 본 뒤의 motion만큼 옮긴 것이라는 뜻입니다. L_e를 다르게 잡으면(예를 들어 차의 실제 중심) 모든 pose가 똑같은 강체 offset만큼 옮겨질 뿐 추정 자체는 달라지지 않습니다. 논문은 학습된 prior나 알려진 모델로 L_e를 정할 수도 있다고 말합니다.

### 3단계: Hybrid factor 구성

**입력**은 프레임 k의 새 측정값이고, **출력**은 새 factor와 필요한 경우의 새 변수입니다.

변수는 카메라 pose X(k), 정적 점, 물체별 프레임별 motion H(e→k) 하나, 그리고 추적한 물체 점마다의 점 m 하나입니다.

**(1) Hybrid motion factor.** 물체 위에서 측정한 3D 점 z마다 다음 residual을 둡니다.

```
r = z − X(k)⁻¹ · H(e→k) · L_e · m
```

곱을 오른쪽에서 왼쪽으로 읽습니다. 저장해 둔 점 m을 처음 본 자리 기준으로 world에 놓고(L_e), 물체가 지금 있는 곳으로 옮긴 다음(H), 현재 카메라에서 봅니다(X(k)⁻¹). Residual은 이 예측을 depth 카메라의 측정값과 비교합니다. 이 factor는 변수 세 개를 연결합니다. 카메라 pose X(k), 시각 k의 물체 motion, 그리고 점입니다. L_e는 고정된 상수입니다.

DynoSAM에서는 같은 측정에 factor 두 개(점 측정 factor와 motion factor)와 프레임 k용 새 점 변수가 필요했습니다.

**(2) 새 점의 초기화.** 나중 프레임 k에서 처음 보인 점은 시각 e에 있는 embedded frame의 좌표로 써야 합니다.

```
m = L_e⁻¹ · H(k→e) · X(k) · z
```

오른쪽에서 왼쪽으로 읽으면, 측정값을 world에 놓고(X(k) · z), 물체와 함께 시각 k에서 e로 되돌린 다음, embedded frame 좌표로 표현합니다. 논문은 거꾸로 가는 motion H(k→e)를 더 긴 식으로 쓰고, H(e→k)의 역행렬과 같지 않다고 말합니다. 그런데 우리가 직접 계산해 보면, 논문의 식에 L(k) = H(e→k) · L_e를 대입한 결과는 L_e · L(k)⁻¹이고 이는 H(e→k)의 역행렬입니다. 따라서 다시 구현할 때는 역행렬을 그대로 써도 됩니다.

**(3) Smoothing factor.** 한 물체의 연속한 motion은 일정한 움직임을 나타내야 합니다. 먼저 pose에서 두 프레임 사이의 body frame motion을 구합니다.

```
B(k−1→k) = L(k−1)⁻¹ · L(k),      L(k) = H(e→k) · L_e
```

B는 물체 자신에서 본 motion으로, 대략 속도에 프레임 간격을 곱한 것입니다. Factor는 연속한 두 body frame motion이 같아지도록 합니다.

```
r_smooth = log( B(k−2→k−1)⁻¹ · B(k−1→k) )
```

log는 SE(3)의 "차이"를 숫자 여섯 개로 바꾸며, 두 motion이 같으면 모두 0입니다. B 하나에 pose 둘이 필요하므로 이 factor는 motion 변수 세 개, H(e→k−2), H(e→k−1), H(e→k)를 묶습니다. 프레임 간격이 일정하면 등속 prior와 같습니다.

지어낸 숫자로 예를 들면, 차가 한 프레임에 0.5 m, 다음 프레임에 0.3 m 전진했을 때 residual은 이동 0.2 m입니다. 차가 world 원점에서 5 m 떨어져 있든 500 m 떨어져 있든 똑같이 0.2 m입니다.

Body frame을 쓰는 이유가 바로 이 마지막 성질입니다. DynoSAM은 이 residual을 world frame에서 계산했는데, 그러면 값이 "물체와 원점 사이의 거리에 비례해 커져서" 먼 물체의 오차가 과하게 반영됩니다. 저자들은 물체 종류별 motion model도 body frame에서 쓰는 것이 더 자연스럽다고 덧붙입니다.

![Figure 4. 세 프레임, 물체 두 개(점선 상자)에 대한 전체 Hybrid factor graph. 물체마다 점 하나(주황)와 motion 세 개(초록)가 있습니다. 분홍 factor가 hybrid motion factor이고, 각각 점, motion, 카메라 pose(회색)를 연결합니다. 파란 factor는 연속한 motion 세 개를 매끄럽게 만듭니다. 주황 점이 그래프 끝에 leaf로 달려 있다는 점, 두 물체가 카메라 pose를 통해서만 만난다는 점을 보십시오. (논문 그림)](fig5.jpg)

**Solver에 유리한 이유.** Figure 4에서 주황 점을 보십시오. 모두 leaf입니다. Motion과 카메라에는 닿아 있지만 다른 점이나 자기 자신의 복사본과는 연결되지 않습니다. Leaf를 소거하면 그 점이 붙어 있던 motion과 카메라만 서로 연결되고, 그 수는 적습니다. World-centric 그래프에서는 한 점의 프레임별 변수들이 motion factor를 따라 긴 사슬을 이루고, 이 사슬이 큰 clique를 만듭니다.

**아직 남아 있는 결합.** Figure 4에서 분홍 factor를 따라 회색 카메라 pose까지 내려가 보면, 두 물체가 같은 카메라 세 개에 붙어 있습니다. 정적 부분과 동적 부분을 가르는 유일한 separator가 카메라 pose이고, 이를 통해 최근에 본 모든 물체의 변수를 담은 clique가 여전히 생깁니다. 계산량도 여전히 물체 변수의 수에 비례해 늘어납니다. iHybrid는 여기까지입니다.

### 4단계: 그래프 분할

Hybrid 그래프를 motion factor를 따라 "자릅니다".

![Figure 5. Parallel-Hybrid. (a) Static factor graph (SFG). (b) 물체마다 하나씩 있는 dynamic object factor graph (DOFG). 각 DOFG에는 카메라 pose의 복사본(회색)이 들어 있고, prior factor φ₀(검은 사각형)가 이를 붙잡아 둡니다. (c) 전체 구조. 정적 smoother가 구한 pose와 covariance가 물체 smoother로 전달됩니다. (논문 그림)](fig2.jpg)

- **Static factor graph (SFG) 하나.** Figure 5의 (a)입니다. 카메라 pose, 정적 점, odometry (주행 거리 추정)로 이루어진, 보통의 visual SLAM 그래프입니다.
- **Dynamic object factor graph (DOFG) N개.** (b)입니다. 물체마다 하나이고, 그 물체의 motion, 점, smoothing factor를 담습니다.

그래프마다 iSAM2와 Bayes tree를 따로 둡니다. DOFG끼리도, DOFG와 정적 점 사이에도 공유하는 것이 없으므로 서로 독립적으로, 병렬로 풀 수 있습니다.

그래도 물체를 world에 묶어 둘 방법은 필요합니다. 물체의 측정값이 카메라에서 나오기 때문입니다. 그래서 각 DOFG는 **카메라 pose의 복사본을 변수로** 가집니다. Figure 5(b)에서 위에 검은 사각형이 붙은 회색 원이 그것입니다.

### 5단계: Smoother 갱신

새 프레임마다 다음을 수행합니다.

1. **정적 쪽 먼저.** 정적 측정으로 SFG를 갱신합니다. 여기서 최적의 카메라 pose X*(k)와 **marginal covariance** Σ*(k)가 나옵니다. Marginal covariance는 다른 모든 것을 반영한 뒤에 그 pose 하나가 얼마나 불확실한지를 나타내는 6×6 행렬입니다.
2. **그다음 모든 물체.** 각 DOFG에 그 물체의 새 hybrid motion factor와 smoothing factor를 넣고, X(k)의 복사본에는 평균 X*(k), covariance Σ*(k)인 **prior factor**를 붙입니다. "카메라는 여기에 있고 이만큼의 오차가 있을 수 있다"는 뜻입니다.
3. **복사본을 맞춰 줍니다.** 이후의 정적 갱신이 예전 카메라 pose를 움직일 수 있습니다. 트리가 따로 있으므로 이 변화가 DOFG로 저절로 전해지지 않습니다. SFG에서 어떤 카메라 pose가 크게 relinearize되면(iSAM2의 "fluid relinearization" 판정으로 감지), DOFG의 해당 prior의 평균과 covariance를 직접 갱신합니다. 저자들은 이 감지 방법을 "더 다듬을 수 있다"고 말합니다.

카메라 pose를 고정된 숫자로 넣지 않고 굳이 변수로 두는 이유는 무엇일까요? Prior가 붙은 변수는 갱신할 수 있기 때문입니다. Prior가 바뀌면 그 변화가 물체의 Bayes tree를 따라 점과 motion까지 평소의 incremental 방식으로 전달됩니다.

대가는 저자들이 직접 밝힙니다. 정보가 정적 쪽에서 동적 쪽으로만 흐릅니다. 잘 추적되는 물체가 있어도 카메라 pose 추정에 도움을 줄 수 없습니다.

### 6단계: 결과 읽기

출력을 얻으려고 무언가를 차례로 곱하거나 다시 추정할 필요가 없습니다.

| 출력 | 식 | 의미 |
|---|---|---|
| 시각 k의 물체 pose | L(k) = H(e→k) · L_e | 곱 한 번이면 되고 재귀가 없습니다 |
| Body frame motion | B(k−1→k) = L(k−1)⁻¹ · L(k) | 선속도와 각속도를 얻습니다 |
| 시각 k의 물체 지도 | 저장한 모든 m에 대해 H(e→k) · L_e · m | 그 물체에서 지금까지 본 모든 점을 물체의 현재 위치에 놓은 것 |

셋째 줄은 DynoSAM보다 실제로 나아진 부분입니다. DynoSAM에서는 프레임마다 점 구름이 따로 있었습니다. 여기서는 물체마다 지도가 하나이고, 새 면이 보일 때마다 커지며, 어느 시점으로든 옮길 수 있습니다.

**설정.** 구현은 모두 DynoSAM 프레임워크 안에서 GTSAM 4.2.0으로 했고, 실험에는 RAM 32 GB, swap 2 GB의 Intel Core i9-9900 CPU를 썼습니다. iSAM2는 `relinearizeSkip` λrs = 10과 λrs = 1로 돌렸습니다. 어느 시스템도 loop closure (루프 폐합)를 쓰지 않습니다. Factor covariance 값은 나와 있지 않습니다.

## 예시로 따라가기

**1부. 차 한 대 위의 점 하나.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 2D로 생각합니다. 프레임 e에서 차를 처음 봅니다. Embedded frame L_e를 (10, 5) m에 회전 없이 둡니다. 문손잡이는 이 frame에서 m = (1, 0.5)로 저장됩니다. 프레임 k까지 차가 통로를 따라 3 m 직진했다면 ᵂH(e→k)는 (3, 0)만큼의 순수한 이동입니다.

| 구하는 값 | 계산 | 결과 |
|---|---|---|
| 시각 k에서 문손잡이의 world 위치 | H · L_e · m = (10 + 1 + 3, 5 + 0.5) | (14, 5.5) |
| 시각 k의 차 pose | H · L_e | (13, 5), 회전 없음 |
| 프레임당 body frame motion | 연속한 pose에서 계산 | 속도와 회전 속도를 얻습니다 |

프레임 k의 카메라가 문손잡이를 측정합니다. Hybrid motion factor는 그 측정값을 카메라에서 본 (14, 5.5)와 비교합니다.

이번에는 프레임 k에서 사이드미러가 처음 보였고 world 위치 (14.2, 4.1)에서 측정되었다고 합시다. 저장하려면 motion을 되돌리고 embedded frame을 빼면 됩니다. (14.2 − 3 − 10, 4.1 − 5) = (1.2, −0.9)입니다. 이제부터 사이드미러는 차 지도에 추가된 상수 하나입니다.

이번에는 변수 개수를 세어 봅니다. 차 위의 점 100개를 50프레임 동안 추적한다고 합시다.

| | World-centric | Hybrid |
|---|---|---|
| 점 변수 | 100 × 50 = 5,000 | 100 |
| Motion 변수 | 49 | 약 50 |

측정값은 두 경우가 똑같습니다. 달라진 것은 변수를 관리하는 방식뿐인데, solver가 소거해야 하는 대상이 바로 그 변수들입니다.

**2부. KITTI 20에서 실제로 일어난 일.** 논문에 나오는 실제 시퀀스이고, 길면서 차가 많습니다. "약"이 붙은 숫자는 Figure 6과 Figure 8에서 읽은 값입니다.

| 방법 | 결과 |
|---|---|
| iBaseline, λrs = 10 | 평균 clique 크기가 변수 125개 위로 치솟고, 약 7번째 프레임에서 메모리 부족으로 멈춥니다 |
| iBaseline, λrs = 1 | 약 17번째 프레임까지 버팁니다. 멈추기 전까지 프레임당 다시 소거하는 변수 수가 5,000개 가까이로 꾸준히 늘어납니다 |
| iHybrid | 평균 clique 크기가 약 50개 아래로 유지되고, 프레임당 다시 소거하는 변수는 대략 1,000–3,500개이며 계속 늘어나는 경향이 없습니다. 그래도 전체 시퀀스에서는 약 400번째 프레임에서 실패합니다 |
| Parallel-Hybrid | 약 830프레임 전체를 끝까지 처리합니다. 갱신 한 번에 평균 1,252 ms가 걸립니다 |

![Figure 6의 왼쪽 열. KITTI 20의 처음 65프레임에 대한 Bayes tree 통계. 주황은 iBaseline, 파랑은 iHybrid입니다. 점선은 λrs = 1, 실선은 λrs = 10입니다. 빨간 X는 그 방법이 실패한 프레임입니다. 위: 평균 clique 크기. 아래: 갱신 시간(log 축). (논문 그림)](fig6.jpg)

Figure 6의 위 패널에서 주황 실선은 곧장 치솟다가 몇 프레임 만에 빨간 X로 끝납니다. 주황 점선은 더 오래 올라가다가 역시 X로 끝납니다. 파란 선 두 개는 낮고 평평하게 유지됩니다. 아래 패널을 보면 iHybrid의 갱신 시간은 1초 근처에 자리를 잡고, 이 구간에서는 계속 늘어나지 않습니다.

![Figure 6의 오른쪽 열. 위: 프레임당 다시 소거한 변수 수. 아래: 가장 큰 clique의 크기. 색과 선 모양은 왼쪽 열과 같습니다. (논문 그림)](fig9.jpg)

여기서는 위 패널이 문제를 가장 분명하게 보여 줍니다. Baseline(주황)은 다시 소거해야 하는 변수 수가 프레임마다 늘어납니다. 논문은 이를 "Bayes tree에서 다시 계산하는 부분이 점점 커진다는 표시이고, incremental inference의 목적에 어긋난다"고 설명합니다. 아래 패널은 iHybrid에서 λrs가 왜 중요한지 보여 줍니다. λrs = 10(파란 실선)에서는 가장 큰 clique가 변수 약 1,400개까지 커지고, λrs = 1(파란 점선)에서는 250개 안팎에 머뭅니다. Relinearization을 자주 하면 iSAM2가 변수 순서를 다시 정할 수 있기 때문입니다.

![Figure 8. 프레임별 iSAM2 갱신 시간(log 축). (a) KITTI 20, (b) VIODE Parking Lot (Mid). 빨간 점선은 Baseline(주황)과 Hybrid(파랑)가 실패한 지점입니다. Parallel-Hybrid(초록)는 끝까지 갑니다. 회색 띠는 각 프레임에서 추적 중인 물체 수입니다. (논문 그림)](fig3.jpg)

Figure 8은 시퀀스 전체를 보여 줍니다. (a)에서 주황 baseline은 거의 바로 실패해서 맨 왼쪽에 겨우 보입니다. 파란 iHybrid는 약 400번째 프레임까지 가다가 멈춥니다. 초록은 끝까지 갑니다. 초록 곡선을 회색 띠와 비교해 보면, 보이는 물체가 많아질 때 비용이 올라갑니다. 프레임 520–640 근처에서는 갱신 한 번에 약 10 s까지 올랐다가 다시 내려옵니다. 주차장 시퀀스인 (b)에서는 baseline이 약 120번째 프레임에서, iHybrid가 약 880번째 프레임에서 실패합니다.

## 결과

**실험 구성.** Baseline은 DynoSAM에 구현된 world-centric formulation입니다. 이름 앞의 "i"는 iSAM2로 풀었다는 뜻이고, "i"가 없으면 Levenberg–Marquardt로 full batch로 푼 것입니다. Parallel-Hybrid는 항상 incremental입니다. 정확도는 물체 정답이 있는 KITTI tracking, Outdoor Cluster, OMD S4U에서 측정합니다. 시간 측정에는 TartanAir Shibuya와 VIODE를 더해 모두 24개 시퀀스를 씁니다. 지표는 카메라에 대해 ATE와 RPE, 물체에 대해 Motion Error (ME)입니다. ME는 추정한 물체 motion의 오차를 정답 물체 좌표계에서 잰 값이어서, 시스템이 물체 좌표계를 어떻게 정의했는지와 무관합니다. 모두 RMSE이고 ME는 시퀀스 안의 물체들에 대해 평균합니다.

**시간: 프레임당 iSAM2 갱신 평균, 단위 ms (×는 실패). iHybrid와 iBaseline의 두 숫자는 λrs = 10 / λrs = 1입니다.**

| 시퀀스 | Parallel-Hybrid | iHybrid | iBaseline |
|---|---|---|---|
| KITTI 00 | 247 | 601 / 4771 | × / 2632 |
| KITTI 01 | 232 | 611 / 1683 | × / 2340 |
| KITTI 02 | 250 | 648 / 2146 | × / × |
| KITTI 03 | 333 | 665 / 2202 | × / 1502 |
| KITTI 04 | 133 | 733 / 2287 | × / 3252 |
| KITTI 05 | 332 | 550 / 2931 | × / 3130 |
| KITTI 06 | 420 | 1013 / 1527 | × / × |
| KITTI 18 | 397 | × / 8359 | × / 7166 |
| KITTI 20 | 1252 | × / × | × / × |
| OMD S4U | 494 | × / × | × / × |
| Outdoor Cluster L1 | 453 | 1268 / 2105 | × / 3100 |
| Outdoor Cluster L2 | 486 | 930 / 1823 | 1119 / 2158 |
| Outdoor Cluster S1 | 124 | 322 / 862 | 330 / 868 |
| Outdoor Cluster S2 | 78 | 244 / 589 | 361 / 518 |
| VIODE City Day (Mid) | 1332 | × / 15822 | × / × |
| VIODE City Day (High) | 881 | 2536 / 16262 | × / × |
| VIODE City Night (Mid) | 1164 | × / × | × / × |
| VIODE City Night (High) | 1046 | 2881 / 9325 | × / × |
| VIODE Parking Lot (Mid) | 791 | × / 3648 | × / × |
| VIODE Parking Lot (High) | 838 | 1947 / 4085 | × / × |
| TartanAir Shibuya IV | 426 | × / 3286 | × / × |
| TartanAir Shibuya V | 276 | 760 / 1673 | × / 1031 |
| TartanAir Shibuya VI | 149 | 360 / 663 | × / 835 |
| TartanAir Shibuya VII | 75 | 142 / 476 | 146 / 342 |

**24개 시퀀스 중 끝까지 처리한 개수 (위 표에서 우리가 센 값)**

| 방법 | λrs = 10 | λrs = 1 |
|---|---|---|
| iBaseline | 4 | 13 |
| iHybrid | 17 | 21 |
| Parallel-Hybrid | 24 | 보고 없음 |

**물체 motion의 회전 오차 (ME, °). Baseline 값과 각 방법의 변화량입니다. 양수이면 baseline보다 좋고 음수이면 나쁩니다.**

| 시퀀스 | Baseline (batch) | Hybrid (batch) / iHybrid | Parallel-Hybrid |
|---|---|---|---|
| KITTI 00 | 1.11 | −0.23 / +0.12 | −0.06 |
| KITTI 01 | 1.04 | −0.06 / +0.08 | −0.41 |
| KITTI 02 | 0.97 | +0.10 / −0.35 | −1.29 |
| KITTI 03 | 0.26 | +0.01 / −0.03 | −0.12 |
| KITTI 04 | 1.24 | +0.15 / +0.71 | −0.23 |
| KITTI 05 | 0.85 | +0.30 / −0.10 | −0.27 |
| KITTI 06 | 0.39 | +0.19 / +0.07 | −0.09 |
| KITTI 18 | 0.57 | +0.27 / +0.24 | −0.34 |
| KITTI 20 | 0.52 | −0.30 / × | −0.14 |
| Outdoor Cluster L1 | 0.82 | −0.34 / −0.46 | −0.25 |
| Outdoor Cluster L2 | 0.70 | +0.19 / −0.40 | −0.18 |
| Outdoor Cluster S1 | 0.69 | +0.16 / +0.30 | −0.06 |
| Outdoor Cluster S2 | 2.36 | +0.03 / +0.71 | +0.30 |
| OMD S4U | 0.67 | +0.08 / × | +0.07 |

**물체 motion의 이동 오차 (ME, m), 같은 형식**

| 시퀀스 | Baseline (batch) | Hybrid (batch) / iHybrid | Parallel-Hybrid |
|---|---|---|---|
| KITTI 00 | 0.15 | −0.08 / −0.08 | +0.01 |
| KITTI 01 | 0.32 | −0.05 / −0.08 | −0.06 |
| KITTI 02 | 0.51 | 0.0 / +0.06 | 0.0 |
| KITTI 03 | 0.11 | 0.0 / −0.01 | 0.0 |
| KITTI 04 | 0.12 | 0.0 / −0.18 | −0.04 |
| KITTI 05 | 0.27 | −0.16 / −0.16 | −0.09 |
| KITTI 06 | 0.09 | −0.02 / −0.11 | +0.01 |
| KITTI 18 | 0.11 | +0.03 / −0.01 | −0.04 |
| KITTI 20 | 0.11 | 0.0 / × | 0.0 |
| Outdoor Cluster L1 | 0.08 | −0.04 / −0.04 | +0.02 |
| Outdoor Cluster L2 | 0.06 | −0.04 / −0.05 | −0.01 |
| Outdoor Cluster S1 | 0.04 | 0.0 / 0.0 | −0.02 |
| Outdoor Cluster S2 | 0.15 | +0.11 / +0.09 | −0.04 |
| OMD S4U | 0.02 | 0.0 / × | 0.0 |

**카메라 trajectory 오차 (ATE, m), 같은 형식**

| 시퀀스 | Baseline (batch) | Hybrid (batch) / iHybrid | Parallel-Hybrid |
|---|---|---|---|
| KITTI 00 | 1.54 | 0.0 / −0.01 | −0.01 |
| KITTI 01 | 2.10 | 0.0 / 0.0 | 0.0 |
| KITTI 02 | 0.74 | 0.0 / 0.0 | 0.0 |
| KITTI 03 | 1.64 | −0.02 / −0.19 | −0.03 |
| KITTI 04 | 1.28 | −0.01 / −0.02 | −0.04 |
| KITTI 05 | 2.01 | 0.0 / +0.01 | +0.01 |
| KITTI 06 | 0.41 | 0.0 / −0.01 | −0.02 |
| KITTI 18 | 2.30 | 0.0 / −0.06 | −0.1 |
| KITTI 20 | 2.30 | 0.0 / × | −0.12 |
| Outdoor Cluster L1 | 0.62 | 0.0 / −0.02 | +0.16 |
| Outdoor Cluster L2 | 0.52 | 0.0 / −0.03 | −0.23 |
| Outdoor Cluster S1 | 0.09 | −0.06 / −0.05 | −0.02 |
| Outdoor Cluster S2 | 1.08 | +0.81 / +0.46 | −0.3 |
| OMD S4U | 0.10 | 0.0 / × | 0.0 |

Baseline의 카메라 RPE는 주행 시퀀스에서 0.01–0.07°, 0.01–0.08 m이고(손에 들고 찍은 OMD에서는 0.66°), 다른 방법들과의 차이는 거의 모든 곳에서 0.02 이하입니다.

숫자를 읽는 법은 다음과 같습니다.

- **속도.** 논문의 요약은 이렇습니다. Parallel-Hybrid는 iHybrid보다 2배 효율적이고 iBaseline보다 5배 빠르며, 최적화 주기는 1–5 Hz입니다. 표를 보면 Parallel-Hybrid의 평균은 75 ms에서 1,332 ms까지이므로 약 13 Hz에서 0.75 Hz까지입니다. 네 시퀀스(KITTI 20과 VIODE City 시퀀스 세 개)는 1 Hz보다 느립니다. 2배와 5배를 어떻게 평균했는지는 논문에 나와 있지 않습니다. 우리가 계산해 보면 λrs = 10의 iHybrid 대비 비율은 시퀀스에 따라 1.7–5.5배이고, iBaseline이 λrs = 10에서 끝까지 간 네 시퀀스에서는 1.9–4.6배입니다.
- **λrs = 1은 해결책이 아닙니다.** 매 step relinearize하면 iHybrid와 iBaseline이 더 많은 시퀀스를 끝내지만, 논문에 따르면 평균 시간이 200% 이상 늘어나고 두 방법 모두 전부 끝내지는 못합니다. 시퀀스별로 보면 약 1.4배(iBaseline, Outdoor Cluster S2: 361 → 518 ms)에서 7.9배(iHybrid, KITTI 00: 601 → 4,771 ms)까지 느려집니다.
- **Baseline이 버티는 곳.** λrs = 10에서 iBaseline이 끝내는 것은 Outdoor Cluster 시퀀스 세 개와 TartanAir VII뿐입니다. 논문에 따르면 Outdoor Cluster는 한 프레임에 물체가 여럿 보이는 경우가 적고, TartanAir VII는 물체마다 track이 짧습니다. Track이 짧고 물체가 적으면 사슬도 짧습니다.
- **Hybrid formulation 자체는 정확도를 떨어뜨리지 않습니다.** Batch로 풀었을 때 물체 오차는 baseline보다 좋은 시퀀스도 있고 나쁜 시퀀스도 있으며, KITTI에서 카메라 오차는 거의 같습니다.
- **Incremental로 풀면 조금 손해를 봅니다.** iHybrid는 ATE와 ME에서 batch Hybrid보다 대체로 조금 나쁩니다. 논문은 예상된 결과라고 말합니다. iSAM2가 상태 일부만 갱신하는 것 같은 근사를 쓰기 때문입니다.
- **분리하면 손해가 더 큽니다.** Parallel-Hybrid의 회전 ME는 14개 시퀀스 중 12개에서 baseline보다 나쁩니다. 대부분 0.06–0.41° 차이지만 KITTI 02에서는 1.29° 나빠서 오차가 두 배를 넘습니다. 저자들은 이를 카메라와 물체를 함께 풀어야 양쪽 모두, 물체 쪽까지 좋아진다는 근거로 해석합니다.
- **본문과 표가 다릅니다.** 본문은 ATE 차이가 최대 0.19 m, RPE 차이가 최대 0.02 m와 0.01°라고 씁니다. 그런데 Table I의 Outdoor Cluster에는 더 큰 값이 있습니다(예: Parallel-Hybrid의 ATE가 L2에서 −0.23 m, S2에서 −0.30 m, Hybrid는 S2에서 +0.81 m). ME의 최대 차이로 제시한 1.29°와 0.18 m는 표와 일치합니다. 표에는 KITTI 03의 RPE 회전이 0.1°, 0.2° "개선"되었다는 값도 있는데, baseline 오차가 0.07°뿐이므로 인쇄된 그대로는 맞을 수 없는 값입니다.
- **Baseline 숫자가 DynoSAM 논문과 다릅니다.** 같은 방법, 같은 시퀀스인데 DynoSAM 논문의 숫자와 다릅니다(KITTI 00의 카메라 ATE가 거기서는 0.82 m, 여기서는 1.54 m). 논문은 차이를 설명하지 않으므로, 방법 간 비교는 이 표 안에서만 해야 합니다.

**Parallel-Hybrid가 시간에 따라 어떻게 변하는가 (OMD S4U).** 이 시퀀스는 특별합니다. 큐브 네 개가 처음부터 끝까지 계속 보여서 연결이 가장 촘촘해지는 경우입니다.

![Figure 7의 왼쪽 열. OMD S4U에서의 Parallel-Hybrid, 큐브마다 곡선 하나. 위: 물체별 iSAM2 갱신 시간(log 축). 아래: 갱신마다 관련된 landmark 변수의 수. 큐브 1(파랑)과 3(초록)이 큐브 2, 4보다 계산이 더 많이 듭니다. (논문 그림)](fig8.jpg)

![Figure 7의 오른쪽 열. 위: 큐브별 Bayes tree의 평균 clique 크기. 아래: 큐브별 지도에 들어 있는 landmark 수이며, 꾸준히 늘어 약 2,000개에 이릅니다. (논문 그림)](fig10.jpg)

Figure 7에서 볼 것은 세 가지입니다.

- **큐브 1과 3(파랑, 초록)의 clique가 더 큽니다.** 변수 약 70–80개이고 큐브 2와 4는 약 50–55개입니다(그림에서 읽은 값). 논문의 설명은 이렇습니다. 이 두 큐브는 카메라 기준으로 덜 회전해서 같은 면이 계속 보이고, 점 track이 길어지며, 갱신마다 더 많은 landmark가 관련됩니다. 문제의 구조가 카메라의 움직임뿐 아니라 카메라에 대한 물체의 상대 운동에도 좌우된다는 뜻입니다.
- **큐브마다 지도가 계속 커집니다.** 거의 선형으로 늘어 프레임 300 무렵에 landmark가 약 2,000개가 됩니다.
- **갱신 시간도 조금씩 계속 오릅니다.** 논문은 갱신 시간이 bounded라고 표현합니다. Log 축에서 보면 물체당 수십 ms에서 프레임 300 무렵 약 300 ms까지 올라갑니다(그림에 대한 우리의 해석입니다). 트리에서 아무것도 제거하지 않으므로 어느 정도의 증가는 예상할 수 있습니다.

저자들은 이 경우를 고속도로에서 앞차를 따라가는 상황, 그리고 정적 SLAM에서 로봇이 작은 방 하나에 머무는 상황에 비유합니다. 후자에서는 모든 landmark를 마지막에 소거하는 것(Schur complement)이 최선이고, 저자들은 이 방법을 시도해 볼 계획입니다.

**실제 환경.**

![Figure 1. Intel RealSense D415로 촬영한 실내 시퀀스 두 개의 결과. 왼쪽: 추적 특징점(초록)과 사람 mask(색)를 표시한 카메라 영상. 오른쪽: 지도. 카메라 trajectory(빨강), 정적 점(검정), 그리고 사람마다 색이 다른 trajectory가 보입니다. (논문 그림)](fig7.jpg)

Figure 1의 지도에서 색 띠 하나하나가 걸어 다니는 사람 한 명의 추정 trajectory입니다. 점선 화살표는 그중 둘을 영상의 mask와 이어 줍니다. 사람은 강체가 아닌데도 그럴듯한 경로가 나옵니다. 물체당 feature를 최대 100개로 제한했을 때 iSAM2 갱신이 150 ms 미만이었고, 장면에는 동적 물체가 최대 9개 있었습니다. 정답 없이 정성적으로만 보여 줍니다.

## 한계

- **1–5 Hz는 back-end만의 수치이고**, 데스크톱 i9에서 잰 값입니다. Front-end 시간은 들어 있지 않습니다. DynoSAM 논문에서는 front-end의 motion 정제에만 물체 하나당 약 250 ms가 걸렸습니다.
- **평균에 가려진 급등 구간이 있습니다.** Figure 8(a)를 보면 KITTI 20의 한 구간에서 Parallel-Hybrid의 갱신 시간이 약 10 s까지 올라갑니다(그림에서 읽은 값).
- **정보가 한 방향으로만 흐릅니다.** 물체가 ego pose를 보정해 주지 못합니다. 그 대가는 정확도 표에 나타나 있고, 저자들은 양방향 정보 교환을 향후 과제로 꼽습니다.
- **iHybrid만으로는 부족합니다.** 물체가 많고 긴 시퀀스(λrs = 10일 때 KITTI 18과 20)에서는 여전히 실패합니다.
- **실패는 메모리 부족을 뜻합니다.** 논문은 오래된 변수를 제거하는 방법(marginalization이나 fixed lag)을 다루지 않으므로, Figure 7에서 보듯 Bayes tree가 계속 커집니다. 이 부분은 우리의 관찰입니다.
- **시간을 어떻게 셌는지 나와 있지 않습니다.** 물체 그래프는 병렬로 풀 수 있지만, 보고된 갱신 시간이 물체들의 합인지 최댓값인지 논문은 밝히지 않습니다.
- **이전 논문의 가정이 그대로입니다.** RGB-D 입력, 모델상의 강체 가정, 등속 prior를 쓰고 loop closure가 없습니다.
- **실제 환경 근거가 약합니다.** RealSense 실험은 정성적이고 feature 수를 줄인 설정입니다.
- **초록의 표현이 표보다 강합니다.** 초록은 정확도가 "state-of-the-art와 같거나 더 좋다"고 하지만, 비교 대상은 저자들 자신의 baseline뿐이고 Parallel-Hybrid는 대부분의 시퀀스에서 그보다 조금 나쁩니다.

## 궁금할 만한 질문

**Q. DynoSAM 그래프에 iSAM2를 그냥 돌리면 안 되나요?**
그것이 iBaseline이고, 이 논문이 보여 주는 실패 사례입니다. λrs = 10에서 24개 시퀀스 중 4개만 끝내고, KITTI 20에서는 약 7프레임 만에 메모리가 부족해집니다. 점마다 프레임별 변수가 긴 사슬을 이루고, 사슬이 fill-in을 일으켜서, clique가 모든 물체의 변수를 담게 됩니다.

**Q. Hybrid는 DynaSLAM II의 object-centric formulation과 무엇이 다른가요? 둘 다 점을 물체 좌표계에 한 번만 저장하는데요.**
점을 저장하는 방식은 같습니다. 다른 것은 그 점을 무엇으로 옮기느냐입니다. Object-centric 형태에서는 프레임마다의 물체 pose가 변수이고 pose 사이를 motion prior가 잇습니다. Hybrid 형태에서는 처음 본 시점부터의 world frame 강체 motion이 변수이고 물체 좌표계 L_e는 고정된 상수입니다. 저자들의 이전 연구는 object-centric 방법의 정확도가 낮은 원인을 명시적인 강체 운동학이 없다는 데서 찾습니다. Hybrid는 world frame motion으로 이를 유지합니다.

**Q. Motion H(e→k)가 가리키는 구간이 점점 길어지는데 문제가 없나요?**
논문은 이를 따로 분석하지 않습니다. Batch로 풀면 Hybrid가 프레임 간 formulation만큼 정확하므로, 긴 motion 자체가 문제는 아닙니다. 우리의 해석은 이렇습니다. H(e→k)는 사실상 "첫 pose에 대한 현재 pose"이고, 연속한 pose들은 여전히 smoothing factor와 공유하는 점으로 서로 묶여 있습니다. 긴 사슬을 따라 적분해야 하는 것이 없습니다.

**Q. 속도 향상은 어디에서 나오나요?**
서로 다른 두 가지에서 나옵니다. Hybrid 그래프는 점을 leaf로 만들어 clique를 작게 유지합니다(KITTI 20에서 평균 clique가 125개 이상이 아니라 약 50개 아래). 그다음 분할이 물체 사이의 다리 역할을 하던 카메라 pose를 없애서, 한 물체의 갱신이 다른 물체의 트리를 건드리지 않게 합니다. 논문의 결론은 전자가 "작은 clique를 얻는 데 필수"이고 후자가 "오래, 효율적으로 돌리는 데 필요"하다는 것입니다.

**Q. Parallel-Hybrid를 쓰면 무엇을 잃나요?**
Joint estimation을 잃습니다. 카메라 pose는 정적 점만으로 구하고, 각 물체는 그 pose가 주어졌다고 보고 추정합니다. 표를 보면 물체 회전 오차가 14개 시퀀스 중 12개에서 조금 나빠지고 카메라 ATE도 여러 시퀀스에서 나빠집니다. 정적 특징이 적고 움직이는 물체가 규칙적으로 움직이는 장면이라면 맞지 않는 선택입니다.

**Q. 이것은 실시간인가요?**
카메라 프레임 속도로는 아닙니다. Back-end 갱신 평균이 시퀀스에 따라 75–1,332 ms이고 front-end 시간은 따로 듭니다. 주행 중에 1초 미만에서 1초 남짓의 지연으로 추정값을 얻을 수 있고 긴 시퀀스에서도 멈추지 않는다는 뜻에서의 실시간입니다.

**Q. 돌려 보려면 무엇이 필요한가요?**
GTSAM 4.2.0을 쓰는 DynoSAM 프레임워크, RGB-D 또는 스테레오 카메라, 데스크톱급 CPU(논문은 RAM 32 GB의 i9-9900)가 필요합니다. Hybrid back-end를 따로 공개한 링크는 논문에 없습니다.

## 실전 관점

**주차 스택에서의 위치.** Planner에 실제로 연결해 볼 수 있는 Dynamic SLAM이 바로 이 버전입니다. 움직이는 물체마다 pose, 속도, 누적된 형상을 0.2–1 s마다 내놓습니다. 주차 스택에서는 planner 옆에서 조금 느리게 도는 "움직이는 물체 지도"로 생각하면 됩니다. Planner가 빠른 반응형 충돌 검사를 이미 하고 있다면 제어 주기로 돌 필요는 없습니다.

**실제 차에서 문제가 될 부분.**

- **주차된 차.** 통로 양쪽에 늘어선 주차 차량은 "같은 면이 오래 보이는" 경우에 해당해 clique를 키웁니다. 그런데 정작 움직이지는 않습니다. 일찍 정적으로 분류하지 않으면 계산만 낭비합니다.
- **꽉 찬 주차장에서의 단방향 흐름.** 움직이는 차와 기둥이 시야를 많이 가리면 정적 smoother가 쓸 점이 줄어드는데, 물체 쪽 정보는 도움을 줄 수 없습니다.
- **입력.** 카메라와 정렬된 depth가 필요합니다(스테레오, 또는 영상에 투영한 LiDAR). AVM 영상으로는 얻을 수 없습니다.
- **연산 자원.** 논문의 수치는 RAM 32 GB의 데스크톱 i9에서 나왔고 front-end는 빠져 있습니다.

**일주일 안에 해 볼 실험.** DynoSAM 안에서 Parallel-Hybrid를 VIODE Parking Lot 시퀀스 두 개에 돌려 봅니다. Figure 8처럼 갱신 지연 시간과 물체 수를 함께 기록합니다. 확인할 것은 차가 들어오고 나가는 동안 지연 시간이 일정 범위 안에 머무는지입니다. 이 결과로 "움직이는 물체 지도"가 현실적인지 판단할 수 있습니다.

**논문 아이디어.** 저자들은 smoothing prior를 body frame으로 옮기면서 물체 종류별 모델을 거기에 쓰면 된다고 말합니다. 주차 통로의 차는 옆으로 미끄러질 수 없고 곡률에도 한계가 있습니다. 이 factor 자리에 kinematic bicycle (nonholonomic) prior를 쓰고, 논문에 빠져 있는 반대 방향의 정보 흐름도 추가합니다. 붐비는 주차장에서 구속이 잘 걸린 저속 차량 track이 ego pose 추정에 정보를 돌려주게 하는 것입니다. Ego drift와 planner 충돌 검사의 품질을 함께 측정합니다. Planning을 해 온 배경이 실제로 강점이 되는 주제입니다.

## 용어 정리

- **iSAM2**: 새 측정의 영향을 받는 부분만 갱신하는 incremental smoother.
- **Bayes tree**: iSAM2가 유지하는 clique들의 트리. Clique가 작을수록 갱신이 빠릅니다.
- **Clique**: 한꺼번에 풀어야 하는 변수 묶음.
- **Embedded frame (L_e)**: 물체를 처음 볼 때 만드는 고정된 물체 좌표계. 그 물체의 모든 점과 motion이 여기에 묶입니다.
- **Hybrid formulation**: world frame 물체 motion과, embedded frame에 저장한 상수 점을 함께 쓰는 formulation.
- **Hybrid motion factor**: 측정한 물체 점마다 하나씩 두는 residual z − X(k)⁻¹ · H(e→k) · L_e · m.
- **Parallel-Hybrid**: 정적 smoother 하나와 물체별 smoother를 카메라 pose prior로 연결한 구조.
- **SFG / DOFG**: Parallel-Hybrid의 static factor graph와 dynamic object factor graph.
- **relinearizeSkip (λrs)**: iSAM2가 relinearization 검사를 몇 번의 갱신마다 할지 정하는 값.
