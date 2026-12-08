> **TL;DR** VGGT-SLAM 2.0은 calibration을 모르는 RGB 카메라 한 대로 dense 3D 지도를 만듭니다. 영상을 짧게 끊어 foundation model인 VGGT에 넣고, 그렇게 얻은 submap들을 factor graph로 이어 붙입니다. Graph 구조를 새로 설계해 버전 1에서 지도가 휘던 drift와 평평한 장면에서 실패하던 문제를 없앴습니다. 또 VGGT 안의 attention layer 하나가 별도 학습 없이 틀린 loop closure를 걸러 주는 검증 수단이 된다는 것을 보였습니다. TUM RGB-D에서 ATE 4.1 cm로 VGGT-SLAM보다 약 23% 낮고, Jetson Thor 위에서 online으로 동작합니다.

| 한눈에 보기 | |
|---|---|
| **과제** | Calibration을 모르는 RGB 카메라 한 대로 dense 3D 지도를 만들고 카메라 위치를 추정하기 |
| **입력 → 출력** | 4–32장씩 묶어 처리하는 RGB keyframe → keyframe마다의 pose와 calibration, 그리고 dense 컬러 point cloud. 전체 scale 하나는 정해지지 않습니다 |
| **핵심 아이디어** | 두 submap이 영상 한 장을 공유하므로 그 카메라의 pose와 calibration은 양쪽에서 같아야 하고, scale만 추정합니다. Loop 후보는 VGGT의 layer 22 attention으로 검증합니다 |
| **실험 환경** | TUM RGB-D(sequence 9개), Clio 장면, LaMAR HGE. 헛간, 아파트, KITTI 05, Jetson Thor를 단 Jackal 로봇에서는 결과만 보여 줍니다 |
| **대표 결과** | TUM 평균 ATE 4.1 cm (VGGT-SLAM은 5.3 cm). Calibration을 받지 않는 방법 중 가장 낮습니다 |
| **코드** | 논문이 출판되면 공개하겠다고 적혀 있고 링크는 없습니다. 사용한 SL(4) solver는 GTSAM 공식 release에 들어 있습니다 |

## 왜 이 논문인가

Visual SLAM에서 예전에는 사람이 설계한 파이프라인이 하던 일을 이제 큰 network 하나가 대신합니다. 이 논문은 network가 어느 부분을 대체하고, submap, factor graph, loop closure (루프 폐합)처럼 어느 부분이 여전히 고전적인 SLAM으로 남는지를 분명하게 보여 줍니다.

주차장에서 골치 아픈 문제 세 가지와도 맞닿아 있습니다. 반복되는 장면은 틀린 loop closure를 만듭니다. 이 논문의 사무실 칸막이 자리가 주차장에서는 기둥입니다. 평평한 바닥과 벽에서는 일부 기하 추정이 degenerate해집니다. 그리고 받아 둔 카메라 calibration이 틀렸을 수도 있습니다.

Figure 1이 이 시스템의 출력입니다. Calibration 파일 없이 iPhone 영상만으로 아파트 한 채를 dense 컬러 지도로 만들었고, 만든 지도에서 text로 물체를 찾을 수 있습니다.

![Figure 1. Calibration을 모르는 iPhone 영상으로 만든 아파트 지도(거실, 부엌, 침실, 욕실 2개, 옷방)를 위에서 본 모습입니다. 번호가 붙은 8개의 작은 그림은 "pan on stove", "tennis ball" 같은 text query이고, 빨간 상자가 시스템이 돌려준 3D bounding box입니다. 벽이 얼마나 곧게 나왔는지 보십시오. Calibration은 주지 않았습니다. (논문 그림)](fig6.jpg)

## 먼저 알아둘 것

- **Feed-forward reconstruction.** ORB-SLAM 계열의 고전적인 front end는 keypoint를 검출하고, 프레임 사이에서 대응시키고, 미리 측정해 둔 calibration으로 카메라 움직임을 추정하고, 3D 점을 triangulation하고, bundle adjustment로 전체를 다듬습니다. DUSt3R, MASt3R, VGGT 같은 geometric foundation model은 이 과정 전체를 큰 transformer 한 번의 forward pass로 대신합니다. VGGT는 입력 영상마다 카메라 calibration `K`, 카메라 pose `T`, dense depth map `D`, confidence map `C`를 내놓습니다.
- **Calibration 행렬과 back-projection.** `K`는 focal length, principal point, skew를 담은 3×3 행렬이고 숫자로는 5개입니다. 카메라 좌표계의 3D 점을 픽셀로 바꿉니다. Back-projection은 그 반대입니다. Depth가 d인 픽셀 (u, v)는 3D 점 `d · K⁻¹ · (u, v, 1)`이 됩니다. `K`가 틀리면 back-projection한 점이 모두 옆으로 밀리므로 point cloud 전체가 늘어납니다.
- **Submap, factor graph, loop closure.** 긴 영상을 여러 조각으로 자르고 조각마다 따로 reconstruction한 것이 submap입니다. Factor graph는 node마다 변수 하나, edge마다 측정된 관계 하나를 담고, optimizer가 모든 edge와 가장 잘 맞는 node 값을 찾습니다. Loop closure는 카메라가 전에 본 장소로 돌아왔을 때 추가하는 edge입니다. 쌓인 drift를 없애 주는 것이 바로 이 edge이고, 틀린 loop closure 하나는 지도 전체를 휘게 만듭니다.
- **Projective ambiguity와 SL(4).** Calibration을 모르면 reconstruction의 "모양"은 맞아도 늘어나거나 기울어져 있을 수 있습니다. 수학적으로는 homogeneous 좌표 (x, y, z, 1)에 작용하는 4×4 행렬, 즉 자유도가 15인 homography만큼의 불확정성이 남습니다. Rigid motion인 SE(3)와, 여기에 scale을 더한 Sim(3)는 이런 행렬 가운데 작은 일부입니다. SL(4)는 determinant가 1인 4×4 행렬의 집합이고, homography를 담아 두기에 편리한 표현입니다.
- **Attention, query, key.** Transformer는 영상을 patch로 자르고 이를 token이라고 부릅니다. Attention layer에서 token마다 query vector("내가 찾는 것")와 key vector("내가 가진 것")를 만듭니다. Token a가 token b에 주는 attention은 a의 query와 b의 key를 내적한 뒤 softmax를 통과시킨 값입니다. 그 결과는 각 token이 다른 token을 얼마나 강하게 "보는지"를 적은 표이고, 다른 영상의 token도 포함합니다.

## 문제

VGGT만으로는 SLAM을 할 수 없습니다. 24 GB짜리 RTX 4090에 들어가는 프레임이 60개 정도인데 SLAM에서는 수천 프레임을 다뤄야 합니다. 그래서 back end가 여전히 필요합니다. 영상을 submap으로 나누고, 이웃한 submap을 정렬하고, loop closure를 찾고, 최적화해야 합니다. 문제는 어떻게 정렬하느냐입니다.

| 접근 | Submap 정렬 방법 | 한계 |
|---|---|---|
| VGGT 단독 | 필요 없음. 모든 프레임을 한 번에 처리 | 최대 60프레임 정도 |
| VGGT-SLAM, Sim(3) | Rotation, translation, scale (7 DoF) | Calibration을 모르는 submap의 projective distortion을 되돌릴 수 없습니다 |
| VGGT-SLAM, SL(4) | 두 submap이 공유하는 프레임의 3D 점에 15-DoF homography 전체를 맞춥니다 | 아래 참고 |

자유도 15는 rotation 3, translation 3, scale 1, calibration 5, projective 성분 3으로 이루어집니다. 버전 1은 submap 경계마다 이 15개를 모두 추정했고, 논문은 그 때문에 생긴 약점 세 가지를 듭니다.

1. **고차원 drift.** 작은 오차가 15차원에서 쌓입니다. Loop closure가 생기기 전에 지도가 휘고 뒤틀리며(Figure 2), loop closure로도 항상 복구되는 것은 아닙니다.
2. **Planar degeneracy.** 공유 프레임에 벽이나 평평한 바닥만 보이면 15-DoF 추정의 해가 하나로 정해지지 않아 지도가 발산할 수 있습니다. KITTI에서 버전 1은 두 가지 이유로 발산합니다. Loop closure 사이의 거리가 길고, reconstruction된 점 대부분이 평평한 도로 위에 있기 때문입니다.
3. **확인 없는 loop closure.** Graph는 submap 사이의 homography 하나만 추정했기 때문에 keyframe 각각의 rotation과 translation 오차는 고쳐지지 않았습니다. Loop 후보는 별도의 retrieval network인 SALAD에서 나왔고 이를 검증할 수단이 없었습니다.

![Figure 2. 위에서 본 사무실 loop입니다. 왼쪽: loop closure 전의 VGGT-SLAM 1.0이고 15-DoF drift 때문에 심하게 뒤틀렸습니다. 가운데: loop closure 전의 VGGT-SLAM 2.0이고 이미 실제 직사각형에 가깝습니다. 오른쪽: loop closure 후의 2.0이고, 주황색 상자가 loop가 닫히는 지점입니다. 색 하나가 submap 하나입니다. (논문 그림)](fig1.jpg)

평평한 장면이 15-DoF 추정에 왜 문제가 될까요? 논문에는 없는 배경 설명을 덧붙이면 이렇습니다. 3D 공간의 homography는 세 방향으로 고르게 퍼진 대응점이 있어야 하나로 정해집니다. 모든 점이 한 평면 위에 있으면, 평면 위의 점은 똑같이 옮기면서 평면 밖에서는 서로 다르게 움직이는 행렬이 여러 개 나옵니다. 추정은 그중 하나를 사실상 임의로 고르고, 다음 submap이 그 오차를 물려받습니다.

## 핵심 아이디어

**1. 아는 것은 그대로 강제하고, 모르는 것만 추정합니다.** 이웃한 submap은 영상 한 장을 공유합니다. 두 submap이 그 프레임을 각자 추정하지만, 실제로는 같은 순간의 같은 카메라입니다. 따라서 위치, rotation, calibration이 양쪽에서 같아야 합니다. 그래서 상대 rotation과 translation은 0으로 두고, calibration은 서로 같아지도록 강제하며, 3D 점에서 추정하는 값은 scale factor 하나뿐입니다.

**2. VGGT에게 겹치는 부분이 보이는지 묻습니다.** 두 영상이 겹치면 VGGT의 22번 attention layer에서 상대 영상의 대응 위치에 "스포트라이트"처럼 뚜렷한 반응이 나타납니다. 겹치지 않으면 거의 아무것도 나타나지 않습니다. 이를 점수로 만들면 loop closure 후보를 추가 비용 없이 검증할 수 있습니다.

**비유.** 모형 제작자 두 사람이 건물의 서로 다른 부분을 축소 모형으로 만들었고, 둘 다 같은 출입문을 찍은 사진 한 장을 참고했다고 합시다. 버전 1은 모형 B의 출입문 점들이 모형 A와 맞을 때까지 B를 돌리고, 옮기고, 늘리고, 기울여 봅니다. 출입문이 평평한 벽이면 똑같이 잘 맞는 변형이 여러 개 나옵니다. 버전 2는 다르게 생각합니다. 그 사진은 카메라 한 대가 한자리에서 렌즈 하나로 찍었습니다. 그러니 두 모형에서 그 카메라는 같은 자리에 있어야 합니다. 두 제작자가 다를 수 있는 것은 모형의 크기뿐이고, 숫자 하나로 정해집니다.

| | VGGT-SLAM | VGGT-SLAM 2.0 |
|---|---|---|
| Submap 경계의 미지수 | 15개. 3D 점에 맞춰 추정 | 3D 점에서 구하는 scale 1개. Calibration은 VGGT의 출력을 씁니다. |
| Graph의 node | Submap마다 1개 | Keyframe마다 1개 |
| Loop closure | 검색된 프레임을 현재 submap에 추가 | 프레임 2개짜리 별도 submap |
| Loop 검증 | 없음. SALAD threshold 0.80 | Attention 점수 0.85 이상. SALAD는 0.95로 완화 |
| 입력 | Offline 영상 | 실시간 카메라 stream |

## 작동 방식

```flow
1. Keyframe 선택 | 직전 keyframe과의 disparity가 50 pixel에 이르면 keyframe으로 삼습니다.
2. Submap에 VGGT 실행 | Keyframe n개를 넣으면 calibration, pose, depth, confidence가 나옵니다. 첫 영상은 이전 submap의 마지막 영상입니다.
3. Node와 intra edge 추가 | Keyframe마다 node를 만듭니다. Submap 안의 edge에는 VGGT가 준 상대 pose를 넣습니다.
4. Inter edge 추가 | 공유 프레임의 두 복사본을 연결합니다. 상대 pose는 0이고, calibration 보정과 scale 하나만 들어갑니다.
5. Loop 후보 검증 | SALAD가 이전 프레임을 후보로 냅니다. 두 영상에 VGGT를 돌리고, layer 22의 match score로 정말 겹치는지 판단합니다.
6. Loop closing과 최적화 | 받아들인 쌍은 프레임 2개짜리 submap이 됩니다. GTSAM이 SL(4) 위에서 모든 node를 최적화하고, 그 결과에서 pose와 점을 복원합니다.
7. 지도에 질의 (선택) | Text query로 CLIP이 keyframe을 찾고, SAM 3가 물체를 segmentation하고, 해당 3D 점에 bounding box를 씌웁니다.
```

3단계부터 6단계까지는 Figure 3을 머릿속에 두고 읽으면 됩니다.

![Figure 3. Factor graph입니다. 파란 원이 keyframe이고 주황색 점선 상자가 submap입니다. 주황색 intra edge에는 rotation과 translation이 들어갑니다. 검은색 inter edge는 H3와 H4처럼 같은 영상의 두 복사본을 잇고, calibration("affine")과 scale만 들어갑니다. 분홍색 상자는 loop closure submap(H14, H15)이고, query 프레임 H12를 예전 프레임 H3에 연결합니다. (논문 그림)](fig2.jpg)

### 1단계: Keyframe 선택

카메라 프레임을 전부 쓰지는 않습니다. 직전 keyframe과의 disparity(영상 내용이 몇 픽셀 이동했는지)가 50 pixel에 이르면 그 프레임을 keyframe으로 삼습니다. 버전 1에서 쓰던 값 그대로이고, disparity를 어떻게 재는지는 이 논문에 설명이 없습니다. Keyframe이 n개 모이면 submap 하나가 됩니다. n이 submap 크기이고, TUM benchmark에서는 32, 시간 측정과 헛간에서는 16, Jetson에서는 4를 썼습니다.

프레임을 건너뛰는 이유는 두 가지입니다. VGGT가 기하를 복원하려면 시점 사이에 baseline이 어느 정도 있어야 하고, 프레임 하나하나가 GPU 메모리와 시간을 차지합니다.

### 2단계: Submap에 VGGT 실행

Keyframe n개를 VGGT에 한 번 통과시킵니다. 새 submap의 첫 영상은 이전 submap의 마지막 영상입니다. 그래서 이웃한 두 submap은 이 공유 영상에 대한 추정을 하나씩 따로 갖게 됩니다. 논문은 이 두 추정을 **overlapping frame**이라고 부릅니다.

**점은 각자의 카메라 좌표계에 둡니다.** VGGT는 3D 점을 submap의 첫 번째 카메라 기준으로 정의합니다. 이 논문은 다르게 합니다. `K_i⁻¹`와 `D_i`만 써서 depth map을 해당 프레임의 calibration으로 back-projection합니다. 그러면 keyframe i의 점 `X_i`는 keyframe i 자신의 카메라 좌표계에 놓입니다. 작은 변화지만 이 덕분에 나중에 scale을 나머지와 분리해서 구할 수 있습니다.

**Submap이 틀릴 수 있는 방식.** 같은 대상을 reconstruction한 두 결과 a와 b는 4×4 homography로 연결됩니다(논문의 Eq. 1).

```
X_i^a = H · X_j^b          (점은 homogeneous 좌표)
```

일반적인 homography(Eq. 2)는 네 블록으로 이루어집니다.

```
H = [ K·R   t ]
    [ vᵀ    s ]
```

- `R`(3 DoF)과 `t`(3 DoF)는 rotation과 translation입니다.
- `s`(1 DoF)는 scale입니다. Homogeneous 좌표에서는 마지막 성분으로 나머지를 나누므로, `s`를 바꾸면 전체가 줄거나 커집니다.
- `K`(5 DoF)는 affine 성분입니다. Calibration이 틀렸을 때 생기는 늘어남과 shear가 여기에 해당합니다.
- `v`(3 DoF)는 projective 성분입니다. 마지막 좌표가 점의 위치에 따라 달라지게 만들기 때문에 평행선이 더는 평행하지 않고, 상자가 끝이 잘린 피라미드 모양이 됩니다.

합치면 3 + 3 + 1 + 5 + 3 = 15입니다. 행렬의 성분은 16개인데, 16개 모두에 같은 수를 곱해도 homogeneous 점에는 아무 변화가 없으므로 하나가 빠집니다. SL(4)는 모든 행렬을 determinant가 1이 되도록 scaling해서 이 여분의 자유도를 없앱니다. 예를 들어 diag(2, 2, 2, 2)의 determinant는 16이고, 16^(1/4) = 2로 나누면 identity가 됩니다. 원래부터 identity와 같은 변환이었던 것입니다.

### 3단계: Node와 intra edge 추가

**Node.** Keyframe i마다 node `H_i`를 둡니다. 왜곡이 있을 수 있는 국소 reconstruction을 전역 지도로 옮기는 4×4 행렬입니다. 버전 1에서는 submap마다 node가 하나였습니다. Node는 SL(4) 위에 있습니다. 아래의 두 종류 edge가 모두 SL(4)의 부분집합이기 때문입니다.

**Intra edge**는 한 submap 안에서 이웃한 keyframe을 잇습니다(Figure 3의 주황색). 측정값은 VGGT가 준 상대 pose 그대로입니다(Eq. 3).

```
H_ij = T_i⁻¹ · T_j
```

`T_i`와 `T_j`는 keyframe i와 j의 VGGT pose입니다. Keyframe j의 카메라 좌표계에서 submap 좌표계로 갔다가 keyframe i의 카메라 좌표계로 들어온다는 뜻이고, 순수한 rotation과 translation입니다. Projective distortion은 한 submap 안에서 동일하므로 같은 submap의 두 keyframe 사이에는 보정할 것이 없고, calibration 항도 필요 없습니다.

이 edge를 두는 이유는 VGGT가 낸 rotation과 translation을 고칠 수 있게 하기 위해서입니다. Loop closure가 들어오면 optimizer가 그 보정량을 모든 keyframe에 나눠 줄 수 있습니다. 버전 1에서는 할 수 없던 일입니다.

### 4단계: Inter edge 추가

Inter edge(Figure 3의 검은색)는 두 overlapping frame을 잇습니다. 첫 번째 submap의 H3와 두 번째 submap의 H4가 그 예이고, 둘은 같은 사진입니다. 그래서 논문은 일반 homography에서 `R`을 identity로, `t`와 `v`를 0으로 둡니다. 남는 것은 다음과 같습니다(Eq. 4).

```
H_ij = [ K_i⁻¹·K_j   0 ]
       [ 0ᵀ          s ]
```

`K_i`와 `K_j`는 공유 영상에 대해 VGGT가 두 submap에서 각각 추정한 calibration입니다. Rotation도 translation도 없고, 한쪽 calibration 추정값을 다른 쪽으로 바꿔 주는 항과 scale만 있다는 뜻입니다.

**Calibration 블록.** `K_j`로 back-projection한 점은 `d · K_j⁻¹ · p`입니다. 여기에 `K_i⁻¹·K_j`를 곱하면 `d · K_i⁻¹ · p`, 즉 `K_i`를 썼다면 얻었을 점이 됩니다(back-projection 식에서 우리가 직접 유도한 것입니다). 작은 예를 들면, submap A는 focal length를 500 px, submap B는 520 px라고 추정했고 principal point는 같다고 합시다. 그러면 `K_A⁻¹·K_B` = diag(1.04, 1.04, 1)입니다. B의 점은 옆 방향으로 4% 넓어지고 depth는 그대로입니다. 두 `K`가 모두 틀렸을 수도 있습니다. 이 edge는 진짜 calibration을 안다고 주장하지 않고, 두 값이 같아야 한다는 것만 말합니다.

**Scale.** VGGT의 3D 점을 직접 쓰는 곳은 여기 하나뿐이고, 두 가지 사실 덕분에 계산이 쉽습니다.

- 두 프레임은 같은 영상이므로 픽셀 대응을 따로 구할 필요가 없습니다. 한쪽의 픽셀 (u, v)가 다른 쪽의 픽셀 (u, v)입니다.
- 점을 각자의 카메라 좌표계에 두었으므로(2단계) 두 point cloud는 원점과 보는 방향이 같습니다. Calibration을 맞추고 나면 대응하는 두 점은 같은 ray 위에 있고, 그 ray를 따라 얼마나 멀리 있는지만 다릅니다.

그래서 depth confidence가 충분한 모든 픽셀에서 두 거리의 비를 구하고 그 중앙값을 `s`로 삼습니다. Confidence threshold는 버전 1과 같은 25%입니다. 중앙값을 쓰므로 depth가 틀린 픽셀이 조금 있어도 영향이 없습니다. 어느 쪽 거리를 분자로 두는지는 논문에 나오지 않지만, 표기 규약의 문제일 뿐입니다.

이 방법으로 평면 문제가 사라지는 이유를 우리는 이렇게 이해합니다. 거리의 비는 물건이 가득한 책상에서든 아무것도 없는 벽에서든 똑같이 잴 수 있지만, 15-DoF 추정에는 깊이 방향으로 퍼져 있는 점들이 필요합니다.

### 5단계: Loop 후보 검증

**후보 제안.** 버전 1과 마찬가지로 place recognition network인 SALAD가 현재 submap의 프레임을 이전 submap 전체의 프레임과 비교합니다. 바로 앞 submap은 항상 겹치므로 제외합니다. SALAD threshold를 통과한 쌍이 후보가 됩니다.

**검증.** Query 프레임과 검색된 프레임, 두 장만 VGGT에 넣습니다. 저자들은 VGGT 내부의 attention 표를 들여다보다가 layer 22가 대응점 검출기처럼 동작한다는 것을 발견했습니다. Figure 4가 그 모습입니다.

![Figure 4의 (a). Key token 하나(검은 별, 무늬 없는 벽 위)에 대한 layer 21, 22, 23의 attention입니다. 윗줄은 같은 영상의 token들이, 아랫줄은 다른 영상의 token들이 이 key token을 얼마나 보는지를 나타냅니다. Layer 22(주황색 테두리)에서만 깔끔한 점이 생기고, 다른 영상에서는 같은 벽 부분이 보이는 위치에 점이 놓입니다. (논문 그림)](fig4.jpg)

![Figure 4의 (c). Clio office 장면에서 key token을 바닥에 놓고 한 같은 실험입니다. 왼쪽부터 두 영상, layer 21, layer 22(주황색 테두리), layer 23입니다. 바닥은 무늬가 거의 없는데도 layer 22는 두 번째 영상(아랫줄)에서 대응하는 바닥 위치를 다시 찾아냅니다. (논문 그림)](fig7.jpg)

이 스포트라이트는 (a)의 흰 벽처럼 texture가 적은 영역에서도 나타납니다. 논문은 입력 프레임 수가 몇 장이든 같은 현상이 보인다고 하지만, 여기서는 두 장이면 충분합니다.

**점수.** 영상 1의 key token t마다 Eq. 5로 비율 하나를 만듭니다.

```
γ_t =  영상 2의 query token q 중 최댓값  Softmax(Q2 · K1ᵀ)[q, t]
      ─────────────────────────────────────────────────────
       영상 1의 query token q 중 최댓값  Softmax(Q1 · K1ᵀ)[q, t]
```

`Q1`과 `K1`은 layer 22에서 영상 1의 모든 token이 갖는 query vector와 key vector이고 attention head에 대해 평균한 값입니다. `Q2`는 영상 2의 query vector입니다. 분자는 영상 1의 이 지점이 영상 2의 어느 곳에서든 받은 가장 강한 attention입니다. 분모는 영상 1 자신에게서 받은 가장 강한 attention이고, 보통은 그 지점이 자기 자신을 볼 때의 값입니다. 따라서 γ_t가 1에 가까우면 "영상 2도 영상 1만큼 이 지점을 뚜렷하게 찾는다"는 뜻이고, 0에 가까우면 "영상 2에서는 아무도 이곳을 보지 않는다"는 뜻입니다.

그런 다음 Eq. 6으로 상위 4분의 1만 평균합니다.

```
α_match = 모든 γ_t 가운데 상위 25%의 평균
```

상위 4분의 1만 쓰는 이유는 올바른 쌍이라도 일부만 겹치기 때문입니다. α_match ≥ 0.85이면 후보를 받아들입니다.

작은 예를 들어 보겠습니다. 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 영상 1에 token이 8개뿐이고 γ가 1.05, 0.98, 0.30, 0.25, 0.20, 0.15, 0.10, 0.05라고 합시다. 상위 25%는 앞의 두 개이므로 α_match = (1.05 + 0.98) / 2 ≈ 1.02이고 이 쌍은 통과합니다. 전체 평균을 썼다면 0.385가 되어, 영상의 4분의 1이 분명히 대응하는데도 기각했을 것입니다. 겹치지 않는 쌍에서는 8개 값이 모두 낮으므로 어떤 부분집합을 골라도 점수가 올라가지 않습니다.

이제 틀린 대응을 걸러 낼 수 있으므로 SALAD threshold를 버전 1의 0.80에서 0.95로 완화했고, 그만큼 후보가 더 많이 들어옵니다.

### 6단계: Loop closing과 최적화

**Loop closure submap.** 버전 1은 검색된 예전 프레임을 현재 submap에 넣었기 때문에 retrieval이 끝나기 전에는 VGGT를 돌릴 수 없었습니다. 여기서는 받아들인 쌍이 프레임 2개짜리 작은 submap이 되고, 그 쌍에 대한 VGGT 출력이 새 node 두 개를 만듭니다. Figure 3에서는 H14와 H15이고 둘은 intra edge로 이어집니다. 두 node는 각각 기존 node와 같은 영상이므로 4단계와 같은 inter edge를 하나씩 받습니다. H14는 query 프레임 H12에, H15는 예전 프레임 H3에 연결됩니다. 새로운 종류의 edge는 필요 없습니다.

**최적화.** 버전 1과 같이 GTSAM으로 SL(4) manifold 위에서 모든 node를 최적화하며 robust loss는 쓰지 않습니다. 따라서 틀린 edge를 포함해 모든 edge가 온전한 가중치로 반영됩니다. SL(4) solver는 이제 GTSAM 공식 release에 들어 있습니다.

**지도 복원.** 최적화가 끝나면 keyframe마다 전역 homography `H_i`가 있습니다(논문 표기는 `H_i^w`이고 w는 world입니다). Eq. 7은 이를 projection matrix로 바꿉니다.

```
P_i = K_i · H_i⁻¹        (K_i는 0으로 이루어진 열을 붙여 3×4로 만듭니다)
```

`H_i⁻¹`가 전역 좌표의 점을 keyframe i의 국소 좌표계로 옮기고, `K_i`가 그 점을 영상에 투영한다는 뜻입니다. `P_i`를 calibration과 pose로 분해하면 보정된 전역 calibration과 카메라 pose가 나옵니다. 전역 3D 점은 `H_i · X_i`로 구합니다. 점을 각 카메라의 좌표계에 정의해 두었기 때문에, 버전 1과 달리 이 식에는 VGGT pose가 들어가지 않습니다.

결과는 similarity transform을 제외하고 맞습니다. 장면의 실제 scale은 추정하지 않습니다.

### 7단계: 지도에 질의 (선택)

지도를 만드는 동안 keyframe마다 CLIP image embedding(Perception Encoder 모델)을 저장합니다. Query가 처리되는 경로는 Figure 6과 같습니다. Text query를 CLIP으로 embedding하고, cosine similarity가 가장 높은 keyframe을 디스크에서 불러옵니다. 그 영상과 text를 SAM 3에 넣으면 물체를 2D에서 segmentation합니다. Mask에 해당하는 3D 점을 모아 최소 크기의 oriented bounding box를 씌웁니다. RTX 3090에서 query 한 번에 약 0.36 s가 걸립니다.

![Figure 6. "backpack"이라는 query에 대한 open-set object detection입니다. 위: text embedding을 저장해 둔 keyframe embedding과 비교해 가장 잘 맞는 keyframe을 불러옵니다. 오른쪽과 아래: SAM 3가 그 영상에서 배낭을 segmentation합니다. 왼쪽 아래: mask에 해당하는 픽셀을 3D로 올리고 상자를 씌웁니다. (논문 그림)](fig8.jpg)

## 예시로 따라가기

**1부. Submap 경계 하나.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. Submap A는 16번 영상에서 끝나고 submap B는 같은 영상에서 시작합니다. VGGT를 두 번 돌렸더니 결과가 서로 다릅니다.

| 16번 영상에 대한 값 | Submap A | Submap B |
|---|---|---|
| VGGT가 추정한 focal length | 500 px | 520 px |
| 기둥 위 픽셀까지의 거리 | 4.0 | 2.0 |
| 바닥 위 픽셀까지의 거리 | 2.0 | 1.05 |
| 먼 벽 위 픽셀까지의 거리 | 9.0 | 4.5 |

거리는 B의 점에 diag(1.04, 1.04, 1)을 적용해 대응하는 두 점이 한 ray 위에 놓이게 한 뒤에 잰 값입니다.

| 단계 | 버전 1 | 버전 2.0 |
|---|---|---|
| Rotation, translation | 추정 | 0으로 고정. 같은 카메라이기 때문입니다 |
| Calibration | 추정 | K_A⁻¹ K_B = diag(1.04, 1.04, 1)로 같게 맞춤 |
| Scale | 나머지와 함께 추정 | 비율이 2.0, 1.9, 2.0이므로 중앙값에서 2.0배 |
| Projective 성분 | 추정 | 같은 프레임의 복사본 사이에서는 필요 없음 |

16번 영상에 주차장 바닥만 보였다면 버전 1은 평면 하나에 파라미터 15개를 맞춰야 합니다. 버전 2.0에서는 그래도 픽셀마다 깨끗한 비율이 하나씩 남습니다.

**2부. 실제 후보 세 쌍, Figure 5.**

![Figure 5. 세 영상 쌍에서 key token 하나(검은 별)에 대한 layer 22 attention입니다. 쌍마다 왼쪽 열은 두 영상이고, 오른쪽 열은 같은 영상에서 온 attention(위)과 다른 영상에서 온 attention(아래)입니다. (a) 겹치는 쌍: 두 번째 영상에 밝은 점이 생기고 점수는 1.026입니다. (b) 겹치지 않는 쌍: 반응이 없고 점수는 0.491입니다. (c) 비슷하게 생긴 서로 다른 칸막이 자리 둘이고 SALAD가 높은 confidence로 대응시킨 쌍: 반응이 없고 점수는 0.550입니다. (논문 그림)](fig3.jpg)

| 쌍 | SALAD의 판단 | α_match | 0.85 기준 결정 |
|---|---|---|---|
| (a) 같은 복도, 겹치는 시야 | 대응 | 1.026 | Loop closure 추가 |
| (b) 서로 다른 복도, 겹치지 않음 | 언급 없음 | 0.491 | 기각 |
| (c) 비슷하게 생긴 칸막이 자리 둘 | 대응, 높은 confidence | 0.550 | 기각 |

중요한 것은 (c)입니다. 겉모습을 보는 retrieval network는 모니터가 놓인 흰 책상 둘을 같은 장소라고 판단합니다. 반면 픽셀을 실제로 대응시켜 보라는 요구를 받은 VGGT는 대응시킬 것을 찾지 못합니다.

**3부. 받아들인 쌍이 graph에 들어가는 과정.** Figure 3에서 따라가 보면 이렇습니다. Query 프레임 H12가 예전 프레임 H3와 대응됩니다. 두 영상에 VGGT를 돌려 H14와 H15를 만들고 둘을 intra edge로 잇습니다. Inter edge 하나가 H14를 H12에, 다른 하나가 H15를 H3에 연결합니다. 이렇게 해서 loop는 앞에서 설명한 단순한 종류의 edge 세 개로 닫힙니다. Figure 2로 보면 가운데 그림에서 오른쪽 그림으로 넘어가는 순간입니다. 주황색 상자 근처의 작은 틈이 사라지고, 그 보정량은 loop를 이루는 모든 keyframe이 나눠 갖습니다.

## 결과

정량 실험은 모두 같은 파라미터로 수행했습니다. Pose 정확도는 absolute trajectory error (ATE)의 RMSE로 평가합니다. 추정한 trajectory를 ground truth에 정렬한 뒤 카메라 위치가 얼마나 어긋나는지를 m 단위로 잰 값입니다. TUM RGB-D sequence 9개(손에 든 카메라, 작은 실내 방)에서 측정했고, 버전 1과 같이 32프레임 submap을 썼습니다.

**Calibration을 받지 않는 방법, ATE (m), 첫째 표**

| Sequence | DROID-SLAM | MASt3R-SLAM | ViSTA-SLAM |
|---|---|---|---|
| 360 | 0.202 | 0.070 | 0.104 |
| desk | 0.032 | 0.035 | 0.030 |
| desk2 | 0.091 | 0.055 | 0.030 |
| floor | 0.064 | 0.056 | 0.070 |
| plant | 0.045 | 0.035 | 0.052 |
| room | 0.918 | 0.118 | 0.067 |
| rpy | 0.056 | 0.041 | 0.023 |
| teddy | 0.045 | 0.114 | 0.080 |
| xyz | 0.012 | 0.020 | 0.015 |
| **평균** | 0.158 | 0.060 | 0.052 |

**Calibration을 받지 않는 방법, ATE (m), 둘째 표**

| Sequence | VGGT-SLAM Sim(3) | VGGT-SLAM SL(4) | VGGT-SLAM 2.0 |
|---|---|---|---|
| 360 | 0.123 | 0.071 | **0.050** |
| desk | 0.040 | 0.025 | **0.025** |
| desk2 | 0.055 | 0.040 | **0.029** |
| floor | 0.254 | 0.141 | 0.102 |
| plant | 0.022 | 0.023 | 0.026 |
| room | 0.088 | 0.102 | **0.063** |
| rpy | 0.041 | 0.030 | 0.026 |
| teddy | 0.032 | 0.034 | 0.038 |
| xyz | 0.016 | 0.014 | 0.014 |
| **평균** | 0.074 | 0.053 | **0.041** |

굵은 글씨는 calibration을 받지 않는 여섯 방법 가운데 2.0이 가장 좋은(또는 공동 1위인) sequence입니다.

**Calibration을 받는 방법, 평균 ATE**

| 방법 | 평균 ATE |
|---|---|
| ORB-SLAM3 | 9개 중 5개 sequence에서 실패, 평균 없음 |
| DeepV2D | 0.375 m |
| DeepFactors | 0.233 m |
| DPV-SLAM | 0.076 m |
| DPV-SLAM++ | 0.054 m |
| DROID-SLAM | 0.038 m |
| GO-SLAM | 0.035 m |
| MASt3R-SLAM | 0.030 m |

**Clio 데이터셋에서 찾은 loop closure 수**

| 장면 | SALAD 0.80, 검증 없음 | SALAD 0.95, 검증 있음 |
|---|---|---|
| Cubicle | 2 | 5 |
| Apartment | 0 | 9 |
| Office | False positive가 생겨 지도가 발산 | 4, false positive 없음 |

**LaMAR HGE phone 장면에서의 retrieval, Recall@1.** 검색된 프레임이 query에서 25 m 안에 있으면 정답으로 칩니다. 검증을 쓸 때는 검색된 상위 5개 프레임에 α_match를 매기고 가장 높은 것을 돌려줍니다.

| Retrieval 방법 | 단독 | 재정렬 후 |
|---|---|---|
| SALAD | 88.45 | 90.13 |
| NetVLAD | 85.92 | 89.08 |

숫자를 읽는 법은 다음과 같습니다.

- **Calibration을 모르는 방법 중에서는 평균이 가장 좋습니다.** 논문은 VGGT-SLAM보다 약 23%, ViSTA-SLAM보다 22% 낮다고 적었습니다. 표의 반올림된 값으로 계산하면 23%와 21%가 나옵니다. Calibration이 주어진 시스템은 여전히 조금 더 정확합니다(상위 세 방법이 0.030–0.038 m).
- **모든 sequence에서 고르게 좋아진 것은 아닙니다.** 2.0이 1위이거나 공동 1위인 것은 9개 중 4개입니다. 버전 1의 SL(4)와 비교하면 floor(0.141 → 0.102), room(0.102 → 0.063), 360(0.071 → 0.050)에서 크게 좋아졌고, plant와 teddy에서는 조금 나빠졌습니다.
- **Floor는 여전히 약점입니다.** 0.102 m는 2.0의 가장 나쁜 sequence이고, MASt3R-SLAM(0.056), calibration 없는 DROID-SLAM(0.064), ViSTA-SLAM(0.070)보다 못합니다. 이 평평한 장면에서 버전 1보다 좋아진 것은 planar degeneracy 설명과 잘 들어맞지만, 이는 우리의 해석입니다. 논문은 개별 sequence를 논의하지 않습니다.
- **검증의 이득은 두 가지입니다.** 엄격한 0.80 threshold에서도 office 장면을 망가뜨리던 false positive를 없애고, retrieval threshold를 느슨하게 할 수 있게 해 주어 진짜 loop를 더 많이 찾습니다(2 → 5, 0 → 9).
- **재정렬은 약한 retriever에 더 도움이 됩니다.** NetVLAD는 +3.16점, SALAD는 +1.68점입니다.
- **정확도에 대한 ablation이 없습니다.** 새 graph만 쓰고 검증은 뺀 경우, 또는 그 반대 경우의 TUM 수치가 없어서 23%를 두 아이디어에 나눠 귀속시킬 수 없습니다.

**큰 장면은 보여 주기만 하고 측정하지 않았습니다.** 아래 세 가지 정성 결과에는 오차 수치가 없습니다.

![Figure 7. Clio cubicle 장면(RealSense D455)에서의 open-set query입니다. 위: 3D 상자 8개가 그려진 지도. 아래: 검색된 keyframe 위의 SAM 3 mask. Query는 1 rock, 2 mouse, 3 sticky notes, 4 glasses, 5 drill, 6 hat, 7 backpack, 8 plane입니다. (논문 그림)](fig10.jpg)

![Figure 8. iPhone 영상에서 16프레임 submap 34개로 reconstruction한 4,200 square foot(약 390 m², 우리가 환산한 값) 크기의 헛간입니다. 위와 가운데: 바깥에서 본 모습. 아래: 안쪽 모습이고 "large tractor" query가 돌려준 3D 상자가 그려져 있습니다. (논문 그림)](fig9.jpg)

![Figure 9. 2.2 km가 넘는 주행 구간을 reconstruction한 KITTI sequence 05입니다. 오른쪽: 위에서 본 전체 지도. 왼쪽: 교차로 하나를 확대한 모습. 버전 1은 이 데이터셋에서 발산합니다. (논문 그림)](fig5.jpg)

헛간과 KITTI는 둘 다 버전 1 논문의 가장 큰 장면(16프레임 submap 22개)보다 큽니다. 저자들은 이 시스템이 주로 실내나 작은 실외 장면을 위한 것이라고 밝히고, KITTI는 긴 sequence에서도 견디는지 보여 주려고 넣었다고 합니다.

**속도.** RTX 3090에서 16프레임 submap을 쓰면 초당 8.4프레임, open-set feature까지 계산하면 6.3프레임으로 동작합니다. 이 속도는 submap의 고유한 프레임만 세고 overlapping frame은 세지 않은 값입니다. 같은 장비에서 MASt3R-SLAM은 7.2, VGGT-SLAM은 6.9입니다.

| 단계 | Submap당 시간 |
|---|---|
| VGGT inference | 1248 ms |
| Keyframe 검출 | 176 ms |
| Loop closure 검출 | 128 ms |
| Back-end 최적화 | 8 ms |
| Semantics (선택) | 368 ms |

Semantics를 뺀 항목의 합 1560 ms 가운데 VGGT가 1248 ms를 쓰고 factor graph는 8 ms를 씁니다. 더 빨라지려면 network가 빨라져야 합니다. Jetson Thor와 RealSense D455를 단 Jackal 로봇에서는 4프레임 submap으로 시스템 전체가 초당 3.5프레임으로 onboard에서 동작합니다.

## 한계

- **VGGT가 실패하면 SLAM도 실패합니다.** 방이 네 개인 빈집에서 무늬 없는 흰 벽만 보이는 keyframe 때문에 VGGT reconstruction이 실패했고 지도가 발산했습니다. Tracking을 놓쳤을 때 복구하는 장치가 없습니다.
- **Pose만 최적화합니다.** Back end가 점은 최적화하지 않으므로 어긋난 3D 점이 artifact로 남을 수 있고, 저자들의 표현으로는 "막을 수도 있었을 failure mode"로 이어지기도 합니다.
- **Submap의 첫 프레임에 지나치게 의존합니다.** VGGT가 모든 것을 첫 프레임 기준으로 reconstruction하고, submap의 scale도 첫 프레임으로 정하기 때문입니다.
- **Robust loss가 없습니다.** 0.85 기준을 통과한 틀린 대응은 기본 최소제곱 문제에 그대로 들어갑니다. 이 기준값은 저자들의 실험에서 나온 것이고, 다른 환경에서 어떻게 동작하는지는 분석하지 않았습니다(우리가 보기에 그렇습니다).
- **Metric scale도 다른 센서도 없습니다.** RGB만 씁니다.
- **평가가 얕습니다.** 정확도는 작은 TUM 방에서만 측정했습니다. 검증 실험은 Clio 장면 3개와 LaMAR 장면 1개에 그칩니다. Graph 재설계와 검증의 효과를 분리한 ablation이 없습니다. KITTI 그림의 caption에는 submap이 42개라고 적혀 있고 본문에는 44개라고 적혀 있습니다.
- **Layer 22는 관찰이지 이론이 아닙니다.** 논문은 공개된 VGGT weight에서 이 layer가 잘 동작한다는 것을 보여 줄 뿐이고, 왜 이웃 layer가 아니라 이 layer인지는 설명하지 않습니다.
- **"Real-time"은 초당 몇 프레임 수준입니다.** 이 속도는 submap에 들어가는 프레임, 즉 keyframe을 센 값이므로(우리의 해석) 카메라 자체는 더 빠르게 돌 수 있습니다.

## 궁금할 만한 질문

**Q. Submap 사이에서 scale만 추정한다면 결국 Sim(3) 정렬과 같은 것 아닌가요?**
아닙니다. Sim(3) edge는 두 submap의 calibration이 모두 맞다고 가정합니다. 여기서는 inter edge에 `K_i⁻¹·K_j`도 들어가는데, 이것은 similarity가 아니라 affine 보정입니다. 그래서 focal length를 서로 다르게 추정한 두 submap도 일관되게 맞춰집니다. Node가 계속 SL(4) 위에 있는 이유입니다. 버전 1과 비교해 2.0이 그만둔 것은 rotation, translation, projective 성분을 3D 점에 맞춰 추정하는 일입니다.

**Q. Match score가 1.026처럼 1보다 클 수 있는 이유는 무엇인가요?**
γ_t는 확률이 아니라 두 attention 값의 비율입니다. 영상 2에서 가장 잘 대응하는 token이 영상 1 자신의 최고 token보다 key token을 조금 더 강하게 보면 비율이 1을 넘습니다. 점수는 0.85 threshold와 비교하는 용도로만 쓰면 됩니다.

**Q. 왜 하필 layer 22인가요?**
논문은 직접 들여다보고 찾았습니다. Layer 22에서는 대응 위치에 스포트라이트가 생기고 layer 21과 23에서는 생기지 않습니다(Figure 4). 이유는 설명하지 않습니다. 우리가 보기에 이 방법은 특정 VGGT weight에 묶여 있습니다. 저자들은 더 가볍거나 더 robust한 VGGT 변형을 "쉽게 끼워 넣을 수 있다"고 하지만, 다시 학습한 network라면 쓸 만한 layer를 새로 찾아야 할 것입니다.

**Q. SALAD threshold 0.95가 0.80보다 "더 완화된" 값인 이유는 무엇인가요?**
논문은 방향만 밝힙니다. 0.95가 0.80보다 후보를 더 많이 통과시킨다는 것입니다. 그렇다면 이 threshold는 작을수록 비슷하다는 뜻인 거리 계열의 값에 걸려 있어야 합니다. 이는 우리의 해석이고 논문에 정의는 없습니다.

**Q. 틀린 loop closure가 그래도 통과하면 어떻게 되나요?**
Robust loss가 없는 최소제곱 문제에 보통의 edge로 들어가므로 지도 전체를 잡아당깁니다. 검증 없이 돌린 office 장면이 그 결과를 보여 줍니다. Reconstruction이 발산합니다. 검증을 켰을 때 논문은 Clio 장면 세 개에서 false positive가 없었다고 보고하지만, 표본이 작습니다.

**Q. 공유 영상에 대한 VGGT의 두 depth map이 scale 하나로 설명되지 않을 만큼 다르면 어떻게 되나요?**
이 방법은 그런 일이 없다고 가정하고, confidence가 충분한 모든 픽셀의 중앙값을 쓰기 때문에 작은 국소적 차이는 묻힙니다. 남은 차이는 조금 어긋난 점으로 지도에 그대로 남습니다. Back end가 점을 옮기지 않기 때문입니다. 저자들이 한계로 든 "어긋난 3D 점에서 생기는 artifact"의 일부가 이것이라고 우리는 봅니다.

**Q. 직접 돌려 보려면 무엇이 필요한가요?**
공개된 VGGT weight, retrieval용 SALAD, SL(4) solver가 들어 있는 GTSAM(pip으로 설치), 그리고 GPU가 필요합니다. 16프레임 submap이면 RTX 3090, 4프레임 submap이면 Jetson Thor에서 돌아갑니다. Query까지 쓰려면 Perception Encoder CLIP 모델과 SAM 3도 있어야 합니다. 학습도 calibration도 필요 없습니다. 저자들의 코드는 논문을 쓴 시점에는 아직 공개되지 않았습니다.

## 실전 관점

**주차 스택에서의 위치.** VGGT는 calibration이 필요 없는 dense front end이고, 이 논문이 기여한 것은 그 주변을 꼼꼼하게 설계한 back end입니다. 두 가지는 따로 떼어서 쓸 수 있습니다.

- **Attention 기반 loop 검증.** 똑같은 기둥과 주차선이 늘어선 주차장은 perceptual aliasing이 가장 심한 환경이고, 이 논문의 칸막이 사무실도 마찬가지입니다. 지금 쓰는 place recognition이 무엇이든 그 위에 학습이 필요 없는 α_match를 얹어 보는 일은 비용이 적게 듭니다.
- **"같은 프레임이면 같은 pose" 구속.** 겹치는 조각 사이에 자유도가 큰 변환을 맞추지 않습니다. 같아야 하는 것은 고정하고 불확실한 것만 추정합니다. 주차장에는 버전 1을 KITTI에서 무너뜨린 평평한 바닥 문제가 그대로 있습니다.

**실제 차에서 문제가 될 부분.**

- **AVM 영상과 fisheye 영상.** VGGT는 pinhole에 가까운 calibration을 추정하며, 왜곡이 심한 fisheye 영상은 학습 분포 밖일 가능성이 큽니다. AVM 왜곡 오차는 weighted GICP를 쓴 AVM SLAM 논문(Sensors 2023)이 나온 계기일 만큼 심각한 문제였습니다. 첫 실험은 전방 pinhole 카메라로 하는 편이 안전합니다.
- **Metric scale과 처리 속도.** 주차 planner에는 m 단위 값이 필요하고 초당 몇 프레임으로는 부족합니다. Wheel odometry를 SL(4) graph에 factor로 추가해야 합니다.
- **무늬 없는 벽.** 저자들이 빈집에서 겪었다고 보고한 실패는 주차장 벽에서는 평소 상태입니다.
- **움직이는 물체.** Submap 안에서 움직이는 차나 보행자를 처리하는 부분이 없습니다.

**일주일 안에 해 볼 실험.** VGGT는 공개되어 있습니다. 녹화해 둔 주차장 sequence에서 진짜 loop 쌍 50개와 가짜 loop 쌍 50개를 직접 라벨링합니다. 가짜 쌍은 서로 다른 줄에 있는 비슷한 기둥으로 고릅니다. 쌍마다 α_match를 계산합니다. 이 값이 지금 쓰는 place recognition 점수보다 두 부류를 잘 가른다면, SLAM 코드 전체가 없어도 그것만으로 쓸모가 있습니다.

**논문 아이디어.** 주차장을 위한 robust feed-forward SLAM입니다. Attention 기반 검증에, 검증이 놓친 것을 처리할 robust back end(M-estimator 또는 graduated non-convexity)와 metric scale을 주는 wheel odometry factor를 더합니다. 그리고 두 VGGT-SLAM 논문 모두 다루지 않은, 반복적이고 평면이 많으며 GNSS가 안 되는 주차 구조물에서 평가합니다. AVM SLAM과 robust SLAM 사이에 놓이는 주제입니다.

## 용어 정리

- **Feed-forward reconstruction**: 영상에서 카메라 pose, calibration, dense depth를 한 번의 forward pass로 출력하는 network.
- **VGGT**: Visual Geometry Grounded Transformer. 여러 영상을 한꺼번에 처리하는 geometric foundation model이고, 24 GB GPU에서 60장 정도를 다룹니다.
- **Submap**: 짧은 영상 조각 하나를 reconstruction한 결과. 여기서는 keyframe 4–32개입니다.
- **Overlapping frame**: 이웃한 두 submap이 공유하는 영상 한 장에 대한 두 개의 추정.
- **Projective ambiguity**: calibration을 모르면 reconstruction이 15-DoF 4×4 homography만큼 정해지지 않는 성질.
- **SL(4)**: determinant가 1인 4×4 행렬의 집합. SE(3)와 Sim(3)를 포함합니다.
- **Intra edge / inter edge**: 한 submap 안의 keyframe 사이 edge(rotation과 translation) / 공유 영상의 두 복사본 사이 edge(calibration과 scale).
- **Retrieval verification**: place recognition이 찾은 대응이 실제로 겹치는지 loop closure를 추가하기 전에 확인하는 것.
