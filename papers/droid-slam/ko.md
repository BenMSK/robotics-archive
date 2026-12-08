> **TL;DR** DROID-SLAM은 학습된 반복 구조 하나를 중심으로 만든 visual SLAM 시스템입니다. Recurrent network가 프레임 쌍을 보고 각 픽셀이 실제로 어디에 가야 하는지, 그 값을 얼마나 믿을 수 있는지를 알려 줍니다. Network 안에 들어 있는 bundle adjustment 층이 이 정보를 카메라 pose와 픽셀별 depth로 바꿉니다. 합성 monocular 영상으로 한 번만 학습한 모델이 카메라 한 대로 EuRoC에서 평균 2.2 cm 오차를 냅니다. ORB-SLAM3가 sequence 6개에서 tracking을 놓치는 EuRoC와 TUM-RGBD에서 한 번도 실패하지 않고, 재학습 없이 stereo나 RGB-D 입력도 받습니다.

> **고전인 이유:** 학습 기반 SLAM이 표준 benchmark에서 고전적 방법을 분명하게 앞서면서 다른 데이터셋에도 일반화된 첫 사례입니다. "Network가 제안하고 기하가 푼다"는 설계는 같은 연구실의 DPVO를 시작으로 이후 deep SLAM의 기본 틀이 되었습니다.

| 한눈에 보기 | |
|---|---|
| **과제** | Visual SLAM. 영상으로부터 카메라 trajectory와 dense 3D 지도를 얻습니다 |
| **입력 → 출력** | Monocular, stereo 또는 RGB-D 영상 → 프레임마다 pose 하나, keyframe마다 inverse depth map 하나 |
| **핵심 아이디어** | Recurrent network가 픽셀마다 대응 위치의 보정값과 confidence를 예측하고, 미분 가능한 Dense Bundle Adjustment 층이 이를 pose와 depth 갱신량으로 바꿉니다. 둘을 함께 학습합니다 |
| **실험 환경** | TartanAir(합성), EuRoC, TUM-RGBD, ETH3D-SLAM(실제). 모두 TartanAir로만 학습한 모델 하나로 평가 |
| **대표 결과** | EuRoC monocular 평균 ATE 2.2 cm, 실패 없음(ORB-SLAM3는 V203에서 실패) |
| **코드** | 공개: https://github.com/princeton-vl/DROID-SLAM |

## 왜 이 논문인가

고전적인 visual SLAM은 잘 될 때는 정확하지만, 실패하는 모습도 익숙합니다. 흔들리는 회전 구간에서 feature track을 놓치고, optimizer가 발산하고, drift가 커집니다. 이 논문 이전의 deep SLAM은 가끔 더 강건하기는 했지만 정확도가 훨씬 낮았고, 학습에 쓰지 않은 데이터에서는 자주 무너졌습니다.

DROID-SLAM은 정확도, 강건성, 일반화를 한꺼번에 얻었습니다. 주차장 SLAM 입장에서는 이유가 하나 더 있습니다. 이 network가 대응 말고 내놓는 주된 출력이 **픽셀별 confidence weight**인데, weighted GICP를 쓰는 AVM SLAM에 있는 가중치 아이디어를 학습으로 얻은 형태입니다.

학습과 최적화를 어떻게 결합하는지 배우기에도 좋은 논문입니다. Network는 pose를 한 번도 출력하지 않습니다. 측정값과 가중치만 만들고, 나머지는 고전적인 least-squares solver가 합니다. 이 역할 분담이 눈에 들어오면 이후의 "deep SLAM" 논문 대부분을 쉽게 읽을 수 있습니다.

## 먼저 알아둘 것

- **Optical flow와 RAFT.** Optical flow는 두 영상 사이에서 모든 픽셀이 2D로 얼마나 움직였는지를 나타냅니다. RAFT는 이를 반복적으로 추정하는 network입니다. 모든 픽셀 쌍을 한 번 비교해 correlation volume을 만들어 두고, recurrent unit이 "지금 추정이 얼마나 잘 맞는가?"를 거듭 조회하면서 추정을 고칩니다. DROID-SLAM은 RAFT의 feature extractor, correlation volume, recurrent unit을 그대로 가져다 씁니다.
- **Bundle adjustment (BA)와 Gauss-Newton.** BA는 모든 3D 점을 모든 영상에 투영했을 때 관측된 위치에 오도록 카메라 pose와 3D 구조를 함께 조정합니다. 그래도 남는 거리가 reprojection error입니다. Gauss-Newton은 이를 최소화하는 표준 방법입니다. 현재 추정값 근처에서 오차를 선형화하고, 갱신량에 대한 선형 방정식 하나를 풀어 적용하고, 이를 반복합니다.
- **Direct 방법과 indirect 방법.** Indirect 방법(ORB-SLAM)은 keypoint를 대응시키고 reprojection error를 최소화합니다. Direct 방법(DSO)은 keypoint 없이 픽셀 밝기 차이를 최소화합니다.
- **Inverse depth.** 픽셀마다 1/depth를 저장합니다. 먼 점은 0으로 부드럽게 수렴하므로 depth를 직접 쓰는 것보다 최적화가 안정적입니다.
- **Gauge와 scale.** 움직이는 카메라 한 대로는 장면을 전체 rigid motion과 scale을 제외하고만 복원할 수 있습니다. 시스템이 이 자유도를 고정하지 않으면 방정식의 해가 하나로 정해지지 않습니다.

## 문제

| 접근 | 작동 방식 | 한계 |
|---|---|---|
| 고전적 indirect 방법 (ORB-SLAM3) | Keypoint를 검출하고 descriptor를 대응시켜 reprojection error를 최소화합니다 | 코너와 edge만 씁니다. 대응이 부족해지면 tracking을 놓칩니다. |
| 고전적 direct 방법 (DSO) | 픽셀의 photometric error를 최소화합니다 | 최적화가 더 어려워 image pyramid가 필요하고 rolling shutter에 민감합니다 |
| End-to-end deep 방법 (DeepV2D, TartanVO) | Network가 프레임 2개에서 10여 개를 보고 pose와 depth를 예측합니다 | Loop closure와 global BA가 없어 긴 trajectory에서 drift가 쌓입니다. 새 데이터셋에 약합니다. |
| Depth code를 쓰는 deep 방법 (BA-Net, DeepFactors) | 학습된 depth basis의 계수 몇 개를 최적화합니다 | Depth가 학습 데이터에 묶여 일반화가 나빠집니다 |

숫자를 보면 차이가 분명합니다. 카메라 한 대를 쓰는 EuRoC에서 deep 시스템인 DeepFactors, DeepV2D, TartanVO의 평균 오차는 0.68–2.04 m이고, 고전적인 ORB-SLAM3는 몇 cm입니다. 하지만 ORB-SLAM3는 EuRoC sequence 11개 중 1개, TUM-RGBD freiburg1 sequence 9개 중 5개에서 아예 실패합니다.

정리하면 2021년에는 정확하지만 깨지기 쉬운 쪽(고전)과 튼튼하지만 부정확한 쪽(deep) 가운데 하나를 골라야 했습니다. 논문은 깨지는 방식을 세 가지로 꼽습니다. Feature track을 놓치는 것, 최적화가 발산하는 것, drift가 쌓이는 것입니다.

## 핵심 아이디어

Network는 network가 잘하는 일, 즉 **대응을 찾고 그 대응이 얼마나 믿을 만한지 판단하는 일**에만 씁니다. 3D 일관성은 고전적인 solver에 맡기고, 그 solver를 network 안에 넣어 전체를 함께 학습합니다.

DROID는 "Differentiable Recurrent Optimization-Inspired Design"의 약자입니다. RAFT에서 출발해 두 가지를 바꿨습니다.

| | RAFT | DROID-SLAM |
|---|---|---|
| 갱신하는 대상 | Optical flow | 카메라 pose와 픽셀별 depth |
| 프레임 수 | 2개 | 제한 없음. Frame graph로 연결합니다 |
| 갱신 방법 | Network가 갱신량을 직접 출력합니다 | Network는 flow 보정값과 confidence를 출력합니다. Dense Bundle Adjustment (DBA) 층이 이를 pose와 depth의 갱신량으로 바꿉니다. |

**비유.** 측량팀이 건물 하나를 측량한다고 합시다. 조수(network)는 사진을 두 장씩 들고 다니면서 한 사진의 각 지점이 다른 사진의 어디에 나오는지 짚어 주고, "이건 확실합니다" 또는 "이건 짐작입니다"라고 덧붙입니다. 측량사(bundle adjustment)는 사진을 보지 않습니다. 조수가 확신을 갖고 짚은 지점들이 전부 맞아떨어질 때까지 카메라 위치와 거리만 조정합니다. 그러면 조수가 개선된 위치를 기준으로 다시 보고 더 정확하게 짚습니다. 이 과정을 반복합니다.

![Figure 1. 시스템 전체를 한 장으로 나타낸 그림입니다. 왼쪽에서 영상이 들어가고, 가운데의 network가 pose와 depth의 갱신량을 반복해서 내놓습니다. 오른쪽으로 dense 3D 지도와 카메라 trajectory(청록색 카메라 모양)가 나옵니다. (논문 그림)](fig4.jpg)

BA-Net과 비교하면, DBA 층은 depth basis의 계수가 아니라 픽셀마다의 depth 값을 직접 최적화합니다. 그리고 photometric error가 아니라 기하학적 오차(픽셀 거리)를 최소화합니다.

논문은 자기 방법이 direct와 indirect 어느 쪽에도 딱 들어맞지 않는다고 말합니다. Direct 방법처럼 영상 전체를 쓰고 keypoint 검출기가 필요 없습니다. Indirect 방법처럼 reprojection error를 최소화하는데, 이 목적 함수는 밝기 차이보다 매끄럽고 image pyramid도 필요 없습니다.

![Figure 3. 학습에 쓰지 않은 데이터셋에서 monocular 영상으로 복원한 결과. 논문 순서대로 Tanks & Temples, ScanNet, Sintel, ETH-3D입니다. 색이 있는 점이 dense 지도, 청록색 프레임이 추정한 카메라 pose입니다. 범위를 보세요. 카메라가 한 바퀴 도는 야외 건물, 작은 방, 합성 영화 장면, 사방에서 찍은 물체까지 있습니다. (논문 그림)](fig6.jpg)

Figure 3은 논문이 보여 주는 일반화의 그림입니다. 모델은 합성 데이터셋인 TartanAir로만 학습했고, 이 그림은 서로 다른 데이터셋 네 개입니다.

## 작동 방식

```flow
1. Feature 추출 | 새 영상을 feature network와 context network에 넣습니다. 둘 다 1/8 해상도의 map을 출력합니다.
2. Frame graph 구성 | 같은 장면을 보는 프레임끼리 edge로 연결합니다. Edge마다 모든 픽셀 쌍을 비교한 4D correlation volume을 만듭니다.
3. 투영 | 현재 pose와 depth로 프레임 i의 각 픽셀이 프레임 j의 어디에 오는지 계산합니다.
4. 보정 | ConvGRU가 그 위치의 correlation을 조회하고 flow 보정값 `r`과 confidence `w`를 출력합니다.
5. Dense bundle adjustment | 보정된 대응을 가장 잘 만족하는 pose와 depth의 변화량을 Gauss-Newton으로 구합니다.
6. 반복 | 개선된 pose와 depth로 3–5단계를 다시 수행하고, 값이 더 바뀌지 않을 때까지 계속합니다.
7. SLAM 시스템으로 실행 | Frontend는 최근 keyframe에, backend는 모든 keyframe에 이 반복을 적용하고, backend에서 loop가 닫힙니다.
```

**무엇을 추정하는가.** 시스템은 영상 t마다 두 가지를 유지합니다. 카메라 pose `G_t`(SE(3)의 원소, 즉 회전과 이동)와, 1/8 해상도에서 픽셀마다 값 하나를 갖는 inverse depth map `d_t`입니다. "지도"로 따로 저장하는 것은 없습니다. Figure 1의 dense point cloud는 depth map들을 pose에 맞춰 공간에 배치한 것일 뿐입니다.

### 1단계: Feature 추출

**입력**은 영상 한 장, **출력**은 영상 해상도의 1/8인 feature map 두 개입니다.

영상은 모양이 같은 network 두 개를 통과합니다. 7×7 convolution, residual block 6개, 마지막 3×3 convolution으로 이루어지고 downsampling 단계가 3번 있습니다. (부록 Figure 8에 block 폭이 64, 128, 128, 256, 256, 256으로 나와 있습니다.)

- **Feature network**는 위치마다 숫자 128개를 출력하고 instance normalization을 씁니다. 대응을 찾는 데만 씁니다.
- **Context network**는 위치마다 숫자 256개를 출력하고 normalization이 없습니다. 반복할 때마다 update operator에 들어가서, 지금 보고 있는 영역이 어떤 종류인지 알려 줍니다.

학습 영상이 384×512라면 1/8 해상도는 48×64 grid, 약 3,000개 위치입니다. 이제부터 "픽셀"은 이 grid의 위치 하나를 뜻합니다.

### 2단계: Frame graph 구성

**입력**은 현재 모든 프레임의 feature map이고, **출력**은 프레임 쌍으로 이루어진 graph와 쌍마다의 correlation pyramid입니다.

**Frame graph**는 프레임 하나가 node 하나입니다. Edge (i, j)는 영상 i와 j가 겹쳐서 i의 픽셀을 j에서 찾을 수 있다는 뜻입니다. Graph는 고정되어 있지 않습니다. Pose와 depth가 갱신되면 가시성을 다시 계산해 edge를 더하거나 뺍니다. 카메라가 이미 지도에 있는 곳으로 돌아오면 새 프레임과 옛 프레임 사이에 먼 거리의 edge가 추가됩니다. 이 시스템에서 loop closure (루프 폐합)는 그것이 전부입니다.

Edge마다 **correlation volume**(논문 식 1)을 만듭니다.

```
C_ij[u1, v1, u2, v2] = ⟨ g(I_i)[u1, v1],  g(I_j)[u2, v2] ⟩
```

`g(I_i)[u1, v1]`은 프레임 i의 위치 (u1, v1)에서의 feature 벡터이고, ⟨·,·⟩는 내적입니다. 말로 하면 "프레임 i의 한 위치와 프레임 j의 한 위치"로 이루어진 모든 쌍마다 유사도 점수 하나를 둡니다. 프레임당 48×64 위치라면 edge 하나에 약 3,000 × 3,000 ≈ 940만 개의 점수입니다. RAFT처럼 마지막 두 차원을 average pooling해서 4단계 pyramid로 만들어, 거친 해상도와 고운 해상도에서 대응을 모두 살필 수 있게 합니다.

**Lookup operator** `L_r`이 이 volume을 읽습니다. 프레임 i의 각 픽셀에 대해 프레임 j의 위치 하나가 주어지면, 그 위치 주변 반지름 r의 작은 grid에서 점수를 bilinear interpolation으로 꺼내고, pyramid 단계마다 이를 반복해 이어 붙입니다. Network가 영상을 "보는" 방법이 이것입니다. 픽셀 값을 다시 보지 않고, 지금 추정한 위치와 그 이웃 위치가 얼마나 잘 맞는지만 봅니다.

### 3단계: 투영

**입력**은 pose G와 inverse depth d이고, **출력**은 edge (i, j)마다 프레임 i의 모든 픽셀이 프레임 j에서 놓이는 위치 `p_ij`입니다.

```
p_ij = Π_c( G_ij ∘ Π_c⁻¹(p_i, d_i) )        여기서   G_ij = G_j ∘ G_i⁻¹        (식 3)
```

안쪽부터 읽으면 됩니다. `Π_c⁻¹(p_i, d_i)`는 픽셀 `p_i`를 inverse depth로 3D 점에 올립니다. `G_ij`는 카메라 i에서 카메라 j로 가는 상대 pose이고, 점을 카메라 j 좌표계로 옮깁니다. `Π_c`는 그 점을 영상 j에 투영합니다. 부록은 초점 거리 f_x, f_y와 주점 c_x, c_y를 쓰는 pinhole 식을 줍니다.

```
Π_c(X, Y, Z)   = ( f_x · X/Z + c_x ,  f_y · Y/Z + c_y )
Π_c⁻¹(p, d)    = ( (p_x − c_x)/f_x ,  (p_y − c_y)/f_y ,  1 ,  d )
```

둘째 줄은 동차 좌표입니다. (x, y, 1, d)는 3D 점 (x/d, y/d, 1/d)를 뜻합니다. (부록에는 Π_c의 첫 줄에 c_x 대신 c_y가 인쇄되어 있는데, 명백한 오타입니다.)

숫자 예시를 봅시다(지어낸 숫자이고 논문 값이 아닙니다). f_x = f_y = 320, c_x = 256, c_y = 192라고 합시다. 픽셀 (288, 192)의 inverse depth가 0.5, 즉 depth가 2 m입니다.

- 올리기: ((288 − 256)/320, 0, 1, 0.5) = (0.1, 0, 1, 0.5)이고, 3D 점으로는 (0.2, 0, 2.0) m입니다.
- 옮기기: 카메라 j가 카메라 i보다 0.2 m 오른쪽에 있고 회전은 없다면, 카메라 j에서 이 점은 (0.0, 0, 2.0)입니다.
- 투영: (320 × 0/2 + 256, 192) = (256, 192)입니다. 픽셀이 왼쪽으로 32 px 움직였습니다.

이번에는 depth가 4 m라고 합시다. 점은 (0.4, 0, 4.0), 카메라 j에서는 (0.2, 0, 4.0)이고 (272, 192)에 투영됩니다. 16 px만 움직였습니다. 이것이 parallax(시차)입니다. 카메라가 똑같이 움직여도 가까운 픽셀은 먼 픽셀보다 더 많이 움직입니다. 관측된 픽셀 움직임이 solver에게 depth를 알려 줄 수 있는 이유입니다. 부록이 분명히 밝히는 한계도 여기서 보입니다. `p_ij`를 depth로 미분한 값은 두 카메라 사이의 이동량에 비례합니다. 순수하게 회전만 하면 depth가 픽셀 위치에 영향을 주지 않으므로 depth를 추정할 수 없습니다.

### 4단계: 보정

**입력**은 위치 `p_ij`, correlation volume, context feature, 그리고 edge마다의 hidden state입니다. **출력**은 모든 edge의 모든 픽셀에 대한 보정값 `r_ij`와 confidence `w_ij`입니다.

여기가 학습되는 핵심인 **update operator**이고, 3×3 convolutional GRU입니다. GRU는 반복할 때마다 다음으로 넘겨주는 기억(hidden state h)을 가진 recurrent unit입니다. "Convolutional"은 그 기억 자체가 영상 모양의 map이라는 뜻입니다.

![Figure 2. Update operator를 두 번 펼친 모습. 아래쪽 선은 pose G와 depth d입니다. 흰 상자는 3단계의 투영으로, p_ij를 만듭니다. 주황 원 L_r은 그 위치에서 correlation volume C_ij를 조회합니다. 파란 상자는 hidden state h_ij를 가진 ConvGRU이고, 보정값 r_ij(p_ij에 더해져 목표 p*_ij가 됩니다)와 confidence w_ij를 출력합니다. 초록 상자는 DBA 층으로, 모든 edge("×|E|"로 겹쳐 그린 부분)의 목표와 confidence를 G와 d의 갱신량으로 바꿉니다. (논문 그림)](fig1.jpg)

Figure 2를 왼쪽 아래부터 따라가 봅시다. 반복 한 번에서 일어나는 일은 다음과 같습니다.

1. **입력.** Edge마다 세 가지를 모읍니다. `p_ij` 주변에서 조회한 correlation feature는 지금 추정 근처의 시각적 유사도를 알려 줍니다. 현재 카메라 움직임이 만드는 flow `p_ij − p_j`는 겉모습만으로 애매한 곳에서 움직임 field의 매끄러움을 이용하게 해 줍니다. 직전 bundle adjustment가 남긴 residual은 지난 반복의 결과를 되먹여 줍니다.
2. **GRU.** Correlation feature와 flow feature는 각각 convolution 두 층을 거쳐 GRU에 들어갑니다. Context feature도 더해집니다. GRU가 hidden state를 갱신합니다.
3. **Global context.** GRU는 좁은 이웃만 봅니다. 그래서 hidden state를 영상 전체에 대해 평균한 값을 추가 입력으로 다시 넣어 줍니다. 논문이 밝힌 이유는 큰 물체가 움직이면 잘못된 대응이 생겨 시스템이 망가질 수 있고, network가 이런 대응을 알아보고 버려야 한다는 것입니다. Receptive field가 작으면 넓은 영역 전체가 앞뒤가 맞지 않게 움직인다는 것을 볼 수 없습니다.
4. **출력.** Hidden state에 convolution 두 층을 거친 head 두 개가 붙습니다(아래 Figure 9). 하나는 픽셀마다 숫자 2개인 보정값 `r_ij`이고, 다른 하나는 역시 픽셀마다 숫자 2개(x에 하나, y에 하나)인 confidence `w_ij`입니다. Confidence는 sigmoid를 거쳐 0과 1 사이 값이 됩니다. 보정된 목표 위치는 다음과 같습니다.

```
p*_ij = p_ij + r_ij
```

말로 하면 "기하로는 이 픽셀이 `p_ij`에 와야 하는데, 영상을 보니 실제로는 `r_ij`만큼 더 가야 할 것 같고, 방향마다 이 정도로 확신한다"는 뜻입니다.

![Figure 9. Update operator의 세부 구조. 왼쪽: 입력 세 가지. Correlation feature는 3×3 convolution 두 개를, flow feature는 7×7과 3×3 convolution을 거치고, context feature는 그대로 들어갑니다. 가운데: 채널 128개의 3×3 ConvGRU. 오른쪽: hidden state 위의 작은 head 두 개. 하나는 보정값 r(채널 2개)을, 다른 하나는 confidence w(채널 2개, 이후 sigmoid)를 냅니다. (논문 그림)](fig10.jpg)

Network는 같은 출발 프레임 i를 공유하는 모든 edge의 hidden state를 pooling해서 두 가지를 더 예측합니다. 하나는 solver에 쓸 픽셀별 **damping factor** λ(softplus로 양수로 만듭니다)이고, 다른 하나는 inverse depth map을 원래 해상도로 upsampling하는 데 쓰는 8×8 **mask**입니다.

왜 pose 갱신량 자체가 아니라 flow 보정값을 예측할까요? 논문은 이 선택을 분명히 적습니다. "Depth나 pose의 갱신량을 직접 예측하는 대신, dense flow field 공간에서 갱신량을 예측한다." 그러면 기하는 network weight로 근사하는 대신 다음 단계가 정확하게 처리합니다.

### 5단계: Dense bundle adjustment

**입력**은 모든 edge의 목표 `p*_ij`와 confidence `w_ij`이고, **출력**은 모든 pose의 갱신량 Δξ와 모든 depth의 갱신량 Δd입니다.

DBA 층은 frame graph 전체에 대해 cost 하나를 정의합니다(식 4).

```
E(G′, d′) = Σ_(i,j)  ‖ p*_ij − Π_c( G′_ij ∘ Π_c⁻¹(p_i, d′_i) ) ‖²_Σij        여기서   Σ_ij = diag(w_ij)
```

말로 하면, 재투영한 픽셀이 보정된 목표 위치에 오도록 새 pose G′와 depth d′를 찾되, 픽셀마다 x와 y 오차를 그 confidence만큼 반영하라는 뜻입니다. w가 0에 가까운 픽셀은 무시됩니다.

이 층은 cost를 선형화하고 Gauss-Newton 한 step을 밟습니다. 선형 방정식의 모양이 특별합니다(식 5).

```
[ B   E ] [ Δξ ]   [ v ]
[ Eᵀ  C ] [ Δd ] = [ w ]

Δξ = [ B − E C⁻¹ Eᵀ ]⁻¹ ( v − E C⁻¹ w )
Δd = C⁻¹ ( w − Eᵀ Δξ )
```

B는 pose 블록, C는 depth 블록, E는 둘을 잇는 블록이고, v와 w는 우변입니다(여기의 w는 confidence가 아닙니다. 논문이 같은 글자를 다시 씁니다). 핵심은 식 4의 모든 항에 depth 변수가 하나씩만 들어 있어서 C가 **대각 행렬**이라는 점입니다. 대각 행렬의 역행렬은 각 원소로 나누기만 하면 됩니다. 두 식은 이를 이용합니다. 먼저 depth를 소거해 pose만 남은 작은 방정식(Schur complement)을 만들어 풀고, 그다음 나눗셈 한 번으로 모든 depth를 되찾습니다. 예측한 damping factor λ는 depth 블록에 더해집니다.

얼마나 아끼는지 임의의 크기로 봅시다. 48×64 해상도의 keyframe 5개라면 depth 변수가 15,360개, pose 변수가 30개입니다. 그대로 풀면 15,390차원 방정식입니다. Schur complement를 쓰면 나눗셈 15,360번과 30×30 방정식 하나로 끝납니다.

아주 작은 예를 직접 풀어 봅시다(지어낸 숫자). Pose 변수 하나와 depth 두 개이고, B = 4, E = (1, 2), C = diag(2, 4), v = 6, w = (2, 4)입니다.

- 축소한 방정식: B − E C⁻¹ Eᵀ = 4 − (1²/2 + 2²/4) = 2.5이고, v − E C⁻¹ w = 6 − (1×2/2 + 2×4/4) = 3입니다. 따라서 Δξ = 3 / 2.5 = 1.2입니다.
- 역대입: Δd = ((2 − 1×1.2)/2, (4 − 2×1.2)/4) = (0.4, 0.4)입니다.

그다음 갱신량을 적용합니다(식 2).

```
G ← Exp(Δξ) ∘ G            d ← d + Δd
```

Pose는 SE(3) manifold 위에서 갱신합니다. Δξ는 작은 6차원 벡터(회전 3개, 이동 3개)이고, `Exp`가 이를 rigid motion으로 바꿔 이전 pose에 합성합니다. Depth는 그냥 숫자이므로 더하기만 합니다.

여기의 모든 연산이 미분 가능하므로 DBA 층은 network 계산 그래프의 일부입니다. 학습할 때 최종 pose의 오차가 solver를 거쳐 `r`과 `w`를 만든 weight까지 거꾸로 흘러갑니다. 그래서 network는 좋은 optical flow를 예측하도록 학습되지 않습니다. Bundle adjustment를 거친 뒤 좋은 pose가 나오게 하는 보정값과 confidence를 예측하도록 학습됩니다.

### 6단계: 반복

**입력**은 갱신된 pose와 depth이고, **출력**은 더 나은 pose와 depth입니다.

3–5단계가 update operator를 한 번 적용하는 것입니다. 새 G와 d로 투영하면 `p_ij`가 실제 대응에 더 가까워지고, lookup이 correlation volume의 다른 부분을 읽으며, 다음 보정값은 더 작아집니다. 논문은 의도한 동작을 고정점으로의 수렴이라고 설명합니다. Pose와 depth의 열이 실제 복원 결과에 자리 잡고, 그 지점에서는 network가 더 고칠 것이 없습니다.

![Figure 5. Keyframe 두 개에 대해 network가 예측한 값. 왼쪽부터 영상, depth, optical flow, x 방향 confidence, y 방향 confidence입니다. 윗줄은 실내 복도입니다. x-confidence(넷째 칸)는 세로 구조물에서, y-confidence(다섯째 칸)는 가로 구조물에서 높고(빨강), 무늬 없는 벽은 양쪽 모두 가중치가 낮습니다. 아랫줄은 무늬가 많은 돌벽이 두 방향 모두 confidence가 높고, 하늘은 전혀 없습니다. (논문 그림)](fig2.jpg)

Figure 5는 confidence가 무엇을 배웠는지 보여 줍니다. 세로 edge가 가로 방향 움직임만 구속한다는 사실을 아무도 network에 알려 주지 않았습니다. Network가 pose loss를 통해 스스로 알아낸 것입니다.

### 7단계: SLAM 시스템으로 실행

**입력**은 영상 stream이고, **출력**은 모든 프레임의 pose와 모든 keyframe의 depth이며, 실시간으로 나옵니다.

추론할 때는 update operator를 thread 두 개가 비동기로 도는 시스템으로 감쌉니다.

| 부분 | 하는 일 |
|---|---|
| 초기화 | 프레임 12개를 모읍니다. 직전에 남긴 프레임과의 optical flow가 16 px을 넘을 때만 프레임을 남깁니다(flow는 update 한 번으로 추정). 그다음 시간 간격이 3 step 이내인 keyframe끼리 연결하고 update를 10번 반복합니다. |
| Frontend | 새 프레임마다 feature를 뽑고, 평균 optical flow 기준으로 가장 가까운 keyframe 3개와 edge를 만들고, linear motion model로 pose를 초기화한 뒤, 최근 keyframe에 update를 몇 번 반복합니다. Gauge 자유도를 없애려고 처음 두 pose는 고정합니다. 그다음 keyframe 하나를 지웁니다. Flow 거리로 보아 중복되는 것이 있으면 그것을, 없으면 가장 오래된 것을 지웁니다. |
| Backend | 모든 keyframe 이력에 대해 global bundle adjustment를 합니다. 매번 frame graph를 처음부터 다시 만들고(아래 설명), 그 graph 전체에 update operator를 적용합니다. 논문 표현으로는 "흔히 프레임과 edge가 수천 개"입니다. |

**Backend가 loop를 찾는 방법.** 모든 keyframe 쌍 사이의 flow 거리를 담은 N×N 행렬을 계산합니다. 먼저 시간상 이웃한 keyframe끼리 edge를 만듭니다. 그다음 flow가 작은 순서, 즉 가장 비슷한 시점을 보는 쌍부터 edge를 더 고릅니다. Edge (i, j)를 고를 때마다 Chebyshev 거리 2 이내의 이웃 edge (k, l), 즉 max(|i − k|, |j − l|) ≤ 2인 edge는 고르지 않습니다. 예를 들어 (10, 50)을 고르면 (11, 50), (10, 52), (12, 51)은 건너뜁니다. 그래야 거의 같은 쌍들이 모인 한 덩어리에 edge를 다 쓰지 않고 고르게 퍼뜨릴 수 있습니다. 시간상 멀리 떨어져 있지만 flow 거리가 작은 keyframe 쌍이 바로 loop closure이고, 다른 edge와 똑같이 다룹니다.

**규모를 맞추는 엔지니어링 세부 사항.**

- Edge 수천 개의 correlation volume을 모두 저장하면 GPU 메모리를 넘기 때문에, RAFT의 메모리 절약형 구현을 써서 필요한 correlation만 그때그때 계산합니다.
- 학습할 때는 자동 미분을 위해 DBA 층을 PyTorch로 구현합니다. 추론할 때는 block-sparse 구조를 활용하는 전용 CUDA kernel을 쓰고, 축소한 pose 방정식을 sparse Cholesky 분해로 풉니다.
- 전체 bundle adjustment는 keyframe에만 합니다. 그 사이 프레임의 pose는 나중에 이웃 keyframe을 기준으로 motion-only bundle adjustment로 구하고, 정확도는 keyframe만이 아니라 전체 trajectory로 평가합니다.

**재학습 없이 stereo와 RGB-D로.** 센서는 DBA cost를 통해서만 들어오므로 test 때 바꿀 수 있습니다.

| 입력 | 바뀌는 것 |
|---|---|
| Stereo | 왼쪽과 오른쪽 영상을 모두 프레임으로 넣으므로 프레임이 두 배가 됩니다. 둘 사이의 상대 pose는 DBA 층에서 고정합니다. 두 카메라 사이의 edge가 stereo 정보를 실어 나릅니다. |
| RGB-D | 센서 depth에는 노이즈와 빈 곳이 있으므로 depth는 여전히 변수로 둡니다. 측정한 inverse depth와 추정한 inverse depth의 차이를 제곱해 벌점으로 주는 항 하나를 식 4에 추가합니다. |

### 학습

Network는 합성 데이터셋인 TartanAir만, monocular 입력으로만 학습합니다.

| 설정 | 값 |
|---|---|
| 학습 예시 | 7프레임 영상 clip |
| Clip을 고르는 방법 | 미리 계산한 프레임 간 flow 거리 행렬 위에서 경로를 뽑아, 이웃 프레임 사이 평균 flow가 8–96 px이 되게 합니다. 겹치는 부분이 50% 미만인 쌍은 이웃이 될 수 없습니다. |
| 펼치는 횟수 | Update 15번 |
| 학습 일정 | 250k step, batch size 4, 해상도 384×512 |
| 계산 자원 | RTX 3090 GPU 4개로 1주일 |

Clip을 고르는 규칙이 중요합니다. 프레임이 너무 가까우면 움직임이 작아서 depth에 대해 배울 것이 없고, 너무 멀면 대응을 찾을 수 없습니다.

**Loss 두 가지를 15번의 반복마다 줍니다.**

```
L_pose = Σ_i ‖ Log( T_i⁻¹ · G_i ) ‖₂
L_flow = 예측한 (G, d)가 만드는 flow와 ground-truth (G, d)가 만드는 flow 사이의 평균 거리
```

`T_i`는 ground-truth pose, `G_i`는 예측값입니다. `T_i⁻¹ · G_i`는 둘 사이에 남은 rigid motion이고, `Log`가 이를 6차원 벡터로 바꾸며 그 길이가 오차입니다. Flow loss는 이웃 프레임 쌍에 주며, depth와 pose가 만드는 픽셀 움직임을 통해 둘을 함께 supervision합니다. 뒤쪽 반복일수록 가중치가 지수적으로 커지므로(γ = 0.9), network는 초반에도 안내를 받으면서 최종 답을 맞히는 데 가장 큰 압력을 받습니다.

**Gauge 자유도 없애기.** Monocular network는 trajectory를 similarity transform(회전, 이동, scale)을 제외하고만 복원할 수 있습니다. 이 변환을 무시하는 loss를 쓸 수도 있지만, 그래도 자유로운 방향이 남아 선형 방정식의 condition이 나빠지고 gradient가 불안정해집니다. 논문의 해법은 학습 clip마다 처음 두 pose를 ground truth 값으로 고정하는 것입니다. 첫 번째 pose가 gauge 자유도 6개를 없앱니다. 두 번째 pose는 두 카메라 사이의 실제 거리를 정해 주므로 scale을 고정합니다.

## 예시로 따라가기

**1부. 픽셀 하나, 반복 한 번.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 차가 주차장 통로를 달리고 있고, 픽셀은 keyframe i에 찍힌 기둥의 세로 모서리 위에 있습니다.

| 단계 | 일어나는 일 | 숫자 |
|---|---|---|
| 투영(3단계) | 현재 pose와 depth에 따르면 이 픽셀은 프레임 j의 다음 위치에 옵니다 | (112.0, 60.0) |
| 조회(4단계) | Correlation은 오른쪽으로 3 px 떨어진 곳에서 가장 높습니다. 모서리를 따라서는 어느 위치든 똑같이 잘 맞습니다. | |
| 보정(4단계) | ConvGRU가 보정값과 confidence를 출력합니다 | r = (+3.0, +0.4), w = (0.9, 0.05) |
| 목표 | 보정된 대응 | p\* = (115.0, 60.4) |
| DBA(5단계) | 식 4에서 이 픽셀의 항은 0.9 × 3.0² + 0.05 × 0.4² = 8.1 + 0.008입니다. x 방향으로는 강하게, y 방향으로는 거의 당기지 않습니다. 수천 개의 픽셀이 같은 방향으로 표를 던집니다. | Pose와 depth가 이동 |
| 다음 반복 | 이제 이 픽셀은 (114.7, 60.1)에 투영됩니다. 항의 값은 0.9 × 0.3² + 0.05 × 0.3² ≈ 0.09입니다. | r은 약 (+0.3, 0)으로 줄어듭니다 |

눈여겨볼 점이 두 가지 있습니다. y 방향 confidence가 낮은 것은 **aperture problem** 때문입니다. Edge에서는 edge를 가로지르는 방향의 움직임만 알 수 있고 edge를 따라가는 방향의 움직임은 알 수 없습니다. Figure 5를 보면 network가 이를 학습했음을 알 수 있습니다. Cost에서 y 방향 0.4 px의 불일치는 0.008만 보탰고, x 방향 3 px는 8.1을 보태 천 배 더 컸습니다. 또 지나가는 차 위의 픽셀이라면 w가 양쪽 방향 모두 0에 가까워져서 solver가 그 픽셀을 무시합니다.

**2부. 실제 결과로 보는 backend의 효과, EuRoC** (monocular ATE, 단위 m, Table 3).

| Sequence | ORB-SLAM3 | DROID, odometry만 | DROID, 전체 |
|---|---|---|---|
| MH04 | 0.138 | 0.399 | 0.043 |
| V102 | 0.015 | 0.165 | 0.012 |
| V203 | 실패 | 0.204 | 0.014 |
| 11개 평균 | — | 0.186 | 0.022 |

"Odometry만"은 frontend만 돌린 결과입니다. 여기에 backend를 더하면 같은 장소를 보는 keyframe을 모두 다시 연결하고 global BA를 수행하므로 평균 오차가 약 8분의 1로 줄어듭니다. 두 열에서 학습된 update operator는 같습니다. 달라지는 것은 그 operator를 frame graph의 edge 몇 개에 적용하느냐입니다.

첫째 열과 둘째 열도 비교해 보세요. 순수 odometry로서 DROID는 ORB-SLAM3가 끝까지 돈 모든 sequence에서 ORB-SLAM3보다 못합니다. 전체 시스템의 정확도는 global 최적화에서 나옵니다. ORB-SLAM3의 중기·장기 data association에서 얻는 교훈과 같습니다. 학습된 frontend가 보태는 것은 실패하지 않는다는 점입니다(V203).

## 결과

모든 결과는 합성 monocular 영상으로 학습한 **모델 하나**에서 나왔습니다. 지표는 absolute trajectory error (ATE)이고, 추정한 trajectory를 ground truth에 정렬한 뒤의 위치 오차입니다. "실패"는 해당 방법이 tracking을 놓쳤다는 뜻입니다.

**TartanAir(합성), "Hard" test sequence 8개의 monocular ATE (m)**

| Sequence | ORB-SLAM / TartanVO | DROID-SLAM |
|---|---|---|
| MH000 | 1.30 / 4.88 | 0.08 |
| MH001 | 0.04 / 0.26 | 0.05 |
| MH002 | 2.37 / 2.00 | 0.04 |
| MH003 | 2.45 / 0.94 | 0.02 |
| MH004 | 실패 / 1.07 | 0.01 |
| MH005 | 실패 / 3.19 | 1.31 |
| MH006 | 21.47 / 1.00 | 0.30 |
| MH007 | 2.73 / 2.04 | 0.07 |
| 평균 | — / 1.92 | 0.24 |

TartanAir로 다시 학습한 DeepV2D는 평균 5.03 m입니다. ECCV 2020 SLAM competition의 test set에서는 점수(5–40 m 구간에 대해 정규화한 relative pose error)가 monocular 0.129, stereo 0.047입니다. 이전 최고 기록인 SuperGlue + SuperPoint + COLMAP은 0.340과 0.119였으므로 각각 62%, 60% 낮습니다.

**EuRoC monocular, ATE (m), fine-tuning 없음**

| Sequence | ORB-SLAM3 / DSM | DROID odometry만 / 전체 |
|---|---|---|
| MH01 | 0.016 / 0.039 | 0.163 / 0.013 |
| MH02 | 0.027 / 0.036 | 0.121 / 0.014 |
| MH03 | 0.028 / 0.055 | 0.242 / 0.022 |
| MH04 | 0.138 / 0.057 | 0.399 / 0.043 |
| MH05 | 0.072 / 0.067 | 0.270 / 0.043 |
| V101 | 0.033 / 0.095 | 0.103 / 0.037 |
| V102 | 0.015 / 0.059 | 0.165 / 0.012 |
| V103 | 0.033 / 0.076 | 0.158 / 0.020 |
| V201 | 0.023 / 0.056 | 0.102 / 0.017 |
| V202 | 0.029 / 0.057 | 0.115 / 0.013 |
| V203 | 실패 / 0.784 | 0.204 / 0.014 |
| 평균 | — / 0.126 | 0.186 / 0.022 |

같은 표에 있는 다른 방법의 평균은 DeepFactors 2.040, DeepV2D 1.298(TartanAir로 다시 학습하면 1.173), TartanVO 0.680, DSO 0.601입니다.

**EuRoC stereo, ATE (m) (부록 Table 5)**

| Sequence | ORB-SLAM3 | DROID-SLAM |
|---|---|---|
| MH01 | 0.029 | 0.015 |
| MH02 | 0.019 | 0.013 |
| MH03 | 0.024 | 0.035 |
| MH04 | 0.085 | 0.048 |
| MH05 | 0.052 | 0.040 |
| V101 | 0.035 | 0.037 |
| V102 | 0.025 | 0.011 |
| V103 | 0.061 | 0.020 |
| V201 | 0.041 | 0.018 |
| V202 | 0.028 | 0.015 |
| V203 | 0.521 | 0.017 |
| 평균 | 0.084 | 0.024 |

**TUM-RGBD freiburg1, monocular ATE (m)**

| Sequence | ORB-SLAM3 / DeepFactors | DROID-SLAM |
|---|---|---|
| 360 | 실패 / 0.159 | 0.111 |
| desk | 0.017 / 0.170 | 0.018 |
| desk2 | 0.210 / 0.253 | 0.042 |
| floor | 실패 / 0.169 | 0.021 |
| plant | 0.034 / 0.305 | 0.016 |
| room | 실패 / 0.364 | 0.049 |
| rpy | 실패 / 0.043 | 0.026 |
| teddy | 실패 / 0.601 | 0.048 |
| xyz | 0.009 / 0.035 | 0.012 |
| 평균 | — / 0.233 | 0.038 |

논문은 이 데이터셋을 rolling shutter, motion blur, 심한 회전 때문에 monocular 방법에게 "악명 높게 어려운" 데이터셋이라고 부릅니다. 다른 방법의 평균은 DeepTAM 0.116(RGB-D를 씀), TartanVO 0.206(scale에 ground truth를 씀), DeepV2D 0.375입니다.

**ETH3D-SLAM, RGB-D**

| 방법 | AUC, train / test |
|---|---|
| ORB-SLAM2 | 156.10 / 104.28 |
| BAD-SLAM | 280.05 / 153.47 |
| **DROID-SLAM** | **340.42 / 207.79** |

AUC는 Figure 4 곡선 아래 넓이이므로, 오차가 작고 실패가 적을수록 높습니다.

![Figure 4(오른쪽). ETH3D-SLAM에서 각 방법이 x축 값보다 작은 오차로 추적한 sequence 수. DROID-SLAM(파랑)은 30개에 이르고 BAD SLAM(주황)은 19개에서 멈춥니다. 약 0.5 cm 아래에서는 주황 곡선이 파란 곡선보다 위에 있습니다. BAD SLAM이 동작하는 곳에서는 조금 더 정밀하다는 뜻입니다. (논문 그림)](fig3.jpg)

**Ablation**(TartanAir validation split. 논문이 그래프로만 보여 주므로 아래 값은 그래프에서 읽은 것입니다).

![Figure 6(왼쪽). ATE가 x축 값보다 작은 실행의 비율이고, 높을수록 좋습니다. 검정은 monocular, 파랑은 stereo이고, 점선은 frontend만("local"), 실선은 global 최적화까지("full")입니다. 두 색 모두 실선이 점선보다 위에 있고, 파랑이 검정보다 위에 있습니다. (논문 그림)](fig7.jpg)

![Figure 6(오른쪽). Frontend의 keyframe 수를 바꿔 가며 그린 같은 종류의 곡선. Keyframe 1개(파란 점선)가 확실히 가장 나쁩니다. 3개, 5개, 8개는 서로 비슷합니다. 논문은 5개(빨간 실선)를 씁니다. (논문 그림)](fig8.jpg)

![Figure 7(왼쪽). GRU에서 hidden state를 global pooling한 경우(검정)와 하지 않은 경우(파랑). 1 m에서 검정 곡선은 약 0.94, 파란 곡선은 약 0.78입니다. (논문 그림)](fig5.jpg)

![Figure 7(오른쪽). 전체 방법(파랑)과 RAFT + BA(검정). RAFT + BA는 optical flow로만 학습한 network에 test 때만 bundle adjustment를 붙인 것입니다. x축이 10 m까지라는 점에 주의하세요. 검정 곡선은 약 4 m까지 거의 0에 머물고 10 m에서도 약 0.1에 그칩니다. (논문 그림)](fig9.jpg)

숫자를 읽는 법은 다음과 같습니다.

- **EuRoC monocular에서 ORB-SLAM3와 비교하면,** ORB-SLAM3가 성공한 10개 sequence에서 오차가 43% 낮고(0.023 대 0.041 m, 우리의 계산), ORB-SLAM3가 실패한 1개도 처리합니다. 그중 V101 하나에서는 ORB-SLAM3가 여전히 조금 낫습니다.
- **Stereo의 "71%"는 sequence 하나에 달려 있습니다.** ORB-SLAM3의 평균 0.084 m에는 V203의 0.521 m가 들어 있습니다. 나머지 10개 sequence의 평균은 0.040 m와 0.025 m(우리의 계산)로, 37% 줄어든 것입니다. MH03과 V101에서는 ORB-SLAM3가 낫습니다.
- **"82%"와 "83%"는 실패가 한 번도 없는 방법과 비교한 값입니다.** EuRoC에서는 DSM(0.126 m), TUM-RGBD에서는 DeepFactors(0.233 m)가 그 대상입니다. 가장 강한 고전적 시스템은 어딘가에서 실패하기 때문에 이 두 수치의 비교 대상에서 빠져 있습니다.
- **가장 중요한 결과는 강건성입니다.** TartanAir, EuRoC, TUM-RGBD에서 실패가 없습니다. ETH3D에서는 32개 중 30개를 추적했고 그다음으로 좋은 방법은 19개입니다.
- **정확도는 대부분 global 최적화에서 나옵니다.** Odometry만 쓰면 0.186 m, 전체를 쓰면 0.022 m입니다. Figure 6(왼쪽)은 monocular와 stereo 모두에서 같은 결과를 보여 줍니다.
- **BA 층은 학습 때부터 들어가 있어야 합니다.** Optical flow만으로 학습하고 BA는 test 때만 적용한 경우("RAFT + BA")를 두고 논문은 "불안정하고 실패하기 쉽다"고 말합니다(Figure 7 오른쪽). 좋은 flow와 bundle adjustment에 좋은 flow는 같지 않습니다.
- **Global context가 도움이 됩니다.** 없으면 어떤 정확도 기준에서든 그 기준을 넘는 실행이 줄어듭니다(Figure 7 왼쪽).

**계산 자원.** 실시간으로 돌리려면 RTX 3090 GPU가 두 개 필요합니다. 하나는 tracking과 local BA에, 다른 하나는 global BA와 loop closure에 씁니다. EuRoC에서는 해상도를 320×512로 낮추고 프레임을 하나씩 건너뛰어 평균 20 fps가 나오고, TUM-RGBD에서는 240×320에서 역시 하나씩 건너뛰어 30 fps가 나옵니다. 보고된 정확도는 이 설정에서 얻은 것입니다. 카메라가 훨씬 빠르게 움직이는 TartanAir에서는 8 fps에 그치지만, 그래도 competition 상위 두 방법(실시간보다 40배 느림)보다 16배 빠릅니다. Frontend는 GPU 메모리 8 GB에 들어갑니다. Backend는 모든 영상의 feature map을 저장합니다. TUM-RGBD는 1080 Ti 한 장으로 되지만, 영상이 최대 5000프레임인 EuRoC, TartanAir, ETH3D는 24 GB가 필요합니다.

## 한계

- **계산량과 메모리.** 저자들 스스로 "가장 큰 한계"라고 말합니다.
- **Pinhole 카메라.** 부록에 실린 카메라 모델과 Jacobian은 pinhole 기준입니다. Fisheye는 다루지 않습니다.
- **IMU나 wheel 입력이 없습니다.** Monocular로 돌리면 metric scale을 알 수 없습니다.
- **동적인 장면은 평가하지 않았습니다.** Confidence weight와 global context를 넣은 동기가 움직이는 물체이지만, 사람이나 차가 많은 benchmark 결과는 없습니다.
- **Trajectory만 평가합니다.** Dense 지도는 그림으로만 보여 주고 수치로 측정하지 않습니다. 저자들은 표준 평가 방법이 없다고 설명합니다.
- **지도를 다시 쓰지 않습니다.** 저장해 둔 지도에 relocalization하는 기능이나 multi-session 모드에 대한 설명이 없습니다. ORB-SLAM3의 Atlas와 다른 점입니다.
- **항상 가장 정밀한 것은 아닙니다.** 오차 기준이 아주 작을 때는 BAD SLAM이 ETH3D sequence를 더 많이 추적하고(Figure 4를 우리가 읽은 결과), EuRoC의 몇몇 sequence에서는 ORB-SLAM3가 조금 더 정확합니다(monocular에서 V101, stereo에서 MH03과 V101).
- **Loop closure가 현재 추정값에 의존합니다.** Backend는 keyframe 사이의 flow 거리로 edge를 고르고, 논문에는 겉모습 기반 place recognition에 대한 설명이 없습니다. 우리의 해석으로는 drift가 너무 커지면 실제로 다시 찾아온 장소가 edge 후보로 오르지 않을 수 있습니다. 큰 loop가 있는 아주 긴 trajectory는 시험하지 않았습니다.
- **Ablation이 빈약합니다.** TartanAir validation split의 그래프뿐이고 표가 없으며, confidence weight, damping factor, 두 loss에 대한 ablation도 없습니다. Lookup 반지름, frontend 반복 횟수, loss 가중치 같은 설정 일부도 나와 있지 않습니다.

## 궁금할 만한 질문

**Q. 예전 deep VO처럼 network가 pose를 바로 출력하게 하면 안 되나요?**
Pose를 regression하는 network는 사영 기하를 데이터에서 배워야 하고, 그렇게 배운 것은 학습 때 본 카메라와 움직임에 묶입니다. 여기서는 network가 "이 픽셀이 어디로 가야 하고 얼마나 확신하는가?"라는 2D 질문에만 답하고, DBA 층이 정확한 기하를 적용합니다. 논문은 DBA 층 덕분에 정확도와 강건성이 좋아지고 재학습 없이 stereo와 RGB-D를 쓸 수 있다고 말합니다. 합성 데이터만으로 학습한 모델이 실제 카메라에서 동작하는 이유도 이 분리라는 것은 우리의 해석이고, pose를 regression하는 baseline들의 데이터셋 간 성능이 약하다는 점이 이를 뒷받침합니다.

**Q. RAFT를 돌리고 나서 bundle adjustment를 하는 것과 무엇이 다른가요?**
부품만 보면 별 차이가 없습니다. 학습 방식은 완전히 다릅니다. RAFT는 flow가 ground-truth flow와 맞도록 학습됩니다. DROID의 network는 solver를 거쳐 학습되므로, 어떤 픽셀을 어느 방향으로 믿어야 하는지를 배웁니다. 확신에 찬 틀린 픽셀이 pose loss를 키우기 때문입니다. Figure 7(오른쪽)의 ablation이 바로 이 비교이고, RAFT + BA는 오차가 몇 m 아래로 내려오는 경우가 거의 없습니다.

**Q. Confidence w는 확률인가요, 불확실성인가요?**
논문은 w를 Mahalanobis 거리의 가중치 행렬 Σ = diag(w)로 씁니다. 그러니 픽셀마다, 축마다의 분산의 역수 역할을 합니다. 하지만 sigmoid에서 나오고 pose loss와 flow loss로만 학습되며, 무엇으로도 보정(calibration)하지 않습니다. 측정된 불확실성이 아니라 solver가 잘 동작하게 하는 학습된 가중치로 보는 것이 맞습니다(우리의 해석).

**Q. Loop closure는 어디 있나요? Place recognition 모듈이 없는데요.**
Loop closure는 시간상 멀리 떨어진 두 keyframe 사이의 평범한 frame graph edge입니다. Backend가 모든 keyframe 사이의 flow 거리 행렬로 graph를 다시 만들 때 그런 쌍을 찾고, 같은 update operator와 같은 DBA 층을 적용합니다. 이것이 무엇을 뜻하는지는 위의 한계를 참고하세요.

**Q. Monocular 영상으로 학습한 모델이 왜 stereo나 RGB-D에서도 동작하나요?**
센서 구성은 학습 파라미터가 없는 DBA cost 안에만 있기 때문입니다. Stereo는 상대 pose를 고정한 프레임을 추가합니다. RGB-D는 depth에 대한 벌점 항 하나를 추가합니다. Network는 자기가 아는 유일한 일을 계속합니다. Edge 하나를 따라 두 영상을 비교하고 보정값과 confidence를 내는 일입니다.

**Q. Metric scale을 주나요?**
카메라 한 대로는 주지 못합니다. 논문은 monocular 시스템이 trajectory를 similarity transform을 제외하고만 복원한다고 말합니다. Stereo에서는 두 카메라 사이의 고정된, 알려진 변환이 scale을 정합니다. RGB-D에서는 depth 항이 정합니다. 자동차라면 stereo나 depth, 또는 추가 센서가 필요하다는 뜻입니다.

**Q. GPU 한 장이나 임베디드 컴퓨터에서 돌릴 수 있나요?**
8 GB GPU 한 장이면 frontend가 돕니다. 이것은 visual odometry이고, EuRoC 평균 오차가 0.022 m가 아니라 0.186 m입니다. 전체 시스템의 실시간 동작에는 RTX 3090 두 장을 썼고, 해상도를 낮추고 프레임을 하나씩 건너뛰었습니다. 임베디드 하드웨어에 대한 결과는 없습니다. 저자들은 메모리와 계산량을 "크게 줄일 수 있다"고 기대하지만 보여 주지는 않습니다.

## 실전 관점

**주차 스택에서의 위치.** 한 AVM visual SLAM 연구(Sensors 2023)는 AVM 왜곡 오차에 대응하려고 weighted GICP를 씁니다. DROID의 confidence map `w`도 residual마다 가중치를 준다는 점에서 역할이 같습니다. 다만 학습으로 얻고, 픽셀마다 그리고 축마다 따로 줍니다. 반복되는 주차선은 aperture problem이 그대로 드러나는 경우입니다. 긴 선은 선을 가로지르는 방향의 움직임만 구속합니다. x와 y를 따로 갖는 가중치가 이런 경우에 맞는 형태입니다.

**실제 차에서 문제가 될 부분.**

- **계산 자원.** 차량 탑재 컴퓨터는 RTX 3090 두 개가 아닙니다. Frontend만이라면 8 GB에 들어가지만, global BA가 없으면 EuRoC 기준으로 오차가 약 8배 커집니다.
- **카메라 모델.** AVM 영상은 여러 영상을 합성한 top-down view이고 pinhole 투영이 아닙니다. 투영 함수 Π를 바꾸거나, 전방 카메라의 원본 영상을 써야 합니다.
- **Scale.** 주차 기동에는 metric 정확도가 필요합니다. Monocular DROID-SLAM은 이를 주지 못하므로 stereo나 wheel odometry가 있어야 합니다.
- **어둡고 반복적인 주차장.** Benchmark 어디에도 이런 환경은 없습니다. TartanAir로부터의 일반화 능력은 뛰어나지만 주차장에서 확인된 적은 없습니다. 똑같이 생긴 통로는 backend의 flow 거리 규칙에도 위험합니다. 서로 다른 통로의 두 keyframe이 flow가 작은 쌍처럼 보일 수 있습니다.
- **곧고 느린 주행.** Depth는 이동을 통해서만 관측됩니다(3단계). 움직이는 차라면 괜찮지만, 좁은 기동에서 제자리 회전에 가깝게 돌면 parallax가 거의 없습니다.

**일주일 안에 해 볼 실험.** 공개된 weight를 주차장 전방 카메라 로그에 돌립니다. ATE와 tracking 실패 횟수를 ORB-SLAM3, 그리고 AVM + weighted GICP SLAM과 비교합니다. 주차선과 기둥에서 confidence map을 뽑아 x와 y가 실제로 다르게 나오는지 확인합니다. Frontend만 돌리는 모드가 차량 컴퓨터에서 얼마나 걸리는지도 잽니다.

**논문 아이디어.** DROID-SLAM에 센서를 추가한다는 것은 DBA 목적 함수에 residual 하나를 추가한다는 뜻이고, RGB-D 항이 그 예입니다. Wheel odometry 항을 넣으면 metric scale이 생기고, 벽에 무늬가 없는 구간에서는 prior 역할도 합니다. 여기에 AVM에 맞는 투영 모델을 더하면 residual 가중치를 학습하는 주차장용 SLAM 시스템이 되고, AVM SLAM용 weighted GICP 연구를 바로 잇는 후속 연구가 됩니다.

**2026년의 독자가 가져갈 것.** 대응과 그 confidence는 학습하고, 기하는 명시적이고 미분 가능한 형태로 유지한다는 원칙입니다. 합성 영상만으로 학습한 모델이 실제 카메라에서 동작하는 이유도, 재학습 없이 새 센서를 추가할 수 있는 이유도 이 분리에 있습니다. 이후의 시스템들은 network를 바꿨지만 이 분리를 바꾼 경우는 드뭅니다.

## 용어 정리

- **Dense bundle adjustment (DBA)**: 카메라 pose와 모든 픽셀의 depth 값을 대상으로 하는 bundle adjustment. Network 안에서 Gauss-Newton으로 풉니다.
- **Frame graph**: 장면의 같은 부분을 보는 프레임끼리 edge로 연결한 graph. Loop closure는 멀리 떨어진 프레임 사이의 edge입니다.
- **Correlation volume**: 한 영상의 모든 픽셀과 다른 영상의 모든 픽셀 사이의 유사도.
- **Update operator**: edge마다 correlation feature를 읽고 flow 보정값과 confidence를 내는 ConvGRU.
- **Flow revision과 confidence**: 픽셀이 와야 할 위치에 대한 network의 보정값과, solver에서 그 값이 갖는 가중치.
- **Schur complement**: (대각인) depth 블록을 먼저 소거해서 pose에 대한 작은 방정식만 풀면 되게 하는 방법.
- **Aperture problem**: 직선 edge에서는 edge를 가로지르는 방향의 움직임만 측정할 수 있다는 문제.
- **Gauge freedom**: 영상만으로는 정할 수 없는 전체 pose와 scale.
- **ATE**: absolute trajectory error. 추정값을 ground truth에 정렬한 뒤의 위치 오차.
