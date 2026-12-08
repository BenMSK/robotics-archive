> **TL;DR** 여러 층으로 된 건물에서는 2층 복도와 5층 복도가 똑같이 생겼을 수 있고, 겉모습만 보는 place recognition은 엉뚱한 층을 고릅니다. TextInPlace는 먼저 겉모습으로 후보를 뽑은 뒤 영상 속 글자(방 번호, 층 표지)를 읽어, query와 글자가 일치하는 후보를 맨 위로 올립니다. 저자들이 새로 만든 5층짜리 데이터셋에서 Recall@1 85.4%를 기록했고, 겉모습만 쓰는 baseline 중 가장 좋은 BoQ는 67.5%였습니다.

| 한눈에 보기 | |
|---|---|
| **과제** | 서로 다른 장소가 똑같이 생긴 실내에서의 visual place recognition |
| **입력 → 출력** | Query 영상 한 장 + 참조 영상 database → 순위가 매겨진 database 영상 목록(1위가 "지금 내가 있는 곳") |
| **핵심 아이디어** | Global descriptor로 top-K를 뽑고, query의 식별용 글자(숫자가 든 문자열 또는 LLM이 고른 문자열)가 각 후보에도 얼마나 들어 있는지로 순위를 다시 매깁니다 |
| **실험 환경** | Maze-with-Text(새 데이터셋, 5개 층, query 1,305장, database 8,540장)와 TextLCD sequence 3개 |
| **대표 결과** | 5개 층을 한 database에 넣었을 때 Recall@1 85.4%, BoQ는 67.5%. TextLCD seq2에서 +5.7%p, seq1과 seq4에서는 이득 없음 |
| **코드** | 데이터셋, 코드, 학습된 모델 공개: github.com/HqiTao/TextInPlace |

## 왜 이 논문인가

여러 층으로 된 주차장을 떠올려 봅시다. B2층과 B3층은 기둥도, 바닥의 선도, 조명도 같습니다. 카메라로 "여기 와 본 적 있다"를 판단하는 place recognizer는 B2를 B3와 아무렇지 않게 맞춰 버리고, 이런 잘못된 loop closure 하나가 지도의 두 층을 한 층으로 겹쳐 버릴 수 있습니다.

사람은 이런 실수를 하지 않습니다. 벽의 "B2"나 기둥의 "C-17"을 찾아봅니다. 이 논문은 그 습관을 visual place recognition (VPR, 시각 기반 장소 인식) 파이프라인에 넣었습니다. 실험 장소는 주차장이 아니라 대학 강의동이지만, 논문이 겨냥하는 실패 원인(사람이 만든 반복 구조)은 주차장이 겪는 것과 똑같습니다.

이 논문에서 얻을 것은 세 가지입니다. 어떤 retrieval 모델 뒤에든 붙일 수 있는 단순하고 재현 가능한 글자 검증 방법, "똑같이 생긴 층" 문제만 떼어 낸 작은 데이터셋, 그리고 성능 향상 가운데 글자의 몫과 fine-tuning의 몫을 나눠 보여 주는 ablation 숫자입니다.

## 먼저 알아둘 것

- **Visual place recognition은 영상 검색입니다.** Database의 참조 영상마다 벡터 하나를 만들어 두는데, 이 벡터를 **global descriptor** (전역 기술자)라고 합니다. Query 영상도 같은 방법으로 벡터로 바꾸고, 벡터가 가장 가까운 database 영상들을 돌려줍니다. 1위 영상에 붙어 있는 위치가 답입니다.
- **Recall@K.** 상위 K개 결과 가운데 query의 실제 위치에서 정해진 거리 안에 있는 영상이 하나라도 있는 query의 비율입니다. Recall@1은 "첫 번째 답이 맞았는가", Recall@5는 "처음 다섯 개 안에 맞는 답이 있었는가"를 묻습니다.
- **Perceptual aliasing (지각적 혼동).** 서로 다른 두 장소가 거의 같은 영상을 만드는 현상입니다. 영상이 같으면 아무리 좋은 descriptor도 둘을 구별할 수 없습니다. 반복적으로 설계한 건물에서는 이런 일이 당연히 생깁니다.
- **Backbone과 aggregation.** VPR network는 두 부분으로 이루어집니다. Backbone(여기서는 ResNet-50)은 영상을 local feature의 격자로 바꿉니다. Aggregation layer는 그 격자를 global descriptor 하나로 압축합니다. BoQ (Bag-of-Queries)는 attention을 쓰는 aggregation layer입니다.
- **Attention 한 줄 요약.** "Query" 벡터가 목록의 항목마다 점수를 매기고, 점수를 합이 1인 가중치로 바꾼 뒤, 항목들의 가중 평균을 출력합니다. "주로 이 부분을 보라"는 것을 학습으로 정하는 방법입니다.
- **Scene text spotting (STS, 장면 글자 인식).** 자연 영상 속의 글자를 읽는 기술입니다. 두 단계로 이루어집니다. **Detection**은 글자 상자가 어디 있는지 찾고, **recognition**은 상자 안에 어떤 문자가 있는지 읽습니다.

## 문제

논문은 실내 VPR이 약한 주된 이유가 사람이 만든 건물의 반복적이고 대칭적인 구조라고 보고, 기존 방법들이 이 문제를 어떻게 다루는지 정리합니다.

| 접근 | 작동 방식 | 실패하는 지점 |
|---|---|---|
| One-stage VPR (NetVLAD, CosPlace, MixVPR, BoQ, SALAD) | Global descriptor 하나로 nearest neighbor 검색 | 설계가 같은 두 층은 descriptor도 거의 같습니다. DINOv2 같은 더 큰 backbone을 써도 나아지지 않습니다. 영상 자체가 비슷하기 때문입니다. |
| Two-stage VPR (Patch-NetVLAD, TransVPR, R2Former, SelaVPR) | Top 100을 뽑은 뒤 local feature matching으로 순위 재조정 | 반복 구조에서는 서로 일관되지만 틀린 대응점이 많이 생겨서, 다른 층도 검증을 통과합니다. |
| 글자 기반 localization (TextPlace, TextSLAM, TextLCD) | 장면의 글자를 읽어 localization이나 loop closure (루프 폐합)에 사용 | Text spotter를 따로 가져다 붙이기 때문에 계산 병목이 됩니다. 중요한 글자는 사람이 만든 사전으로 고릅니다. 대부분 odometry 같은 시공간 제약으로 글자 지도를 만듭니다. |

Figure 1이 이 실패를 보여 줍니다. Query Q-1은 2층 복도입니다. Database에는 서로 다른 층에서 찍은, 거의 똑같은 복도 네 장이 있습니다. Q-1과 틀린 영상 DB-4 사이에서 local feature matching을 하면 대응선이 빽빽하게 나오고(b), 로봇은 "같은 장소"라고 결론짓습니다. 실제 차이는 작은 표지 하나뿐입니다. 한쪽에는 "F2", 다른 쪽에는 "F5"라고 적혀 있습니다(c).

![Figure 1. (a) Query 한 장(Q-1)과 서로 다른 층에서 찍은 비슷한 database 영상 네 장. DB-1(초록)만 같은 장소입니다. (b) Local feature matching은 Q-1과 틀린 영상 DB-4 사이에 초록색 대응선을 많이 그리고, 로봇은 "같은 장소"라고 판단합니다. (c) 층 표지는 "F2"와 "F5"이고, 사람은 이것으로 둘을 구별합니다. (논문 그림)](fig1.jpg)

논문은 기존 글자 데이터셋도 비판합니다. 가장 가까운 공개 데이터셋인 TextLCD는 세 개 층에서만 수집했고, 읽기 쉽도록 글자를 가까이에서 정면으로 찍은 영상이 많습니다. 복도를 주행하는 로봇에게 표지는 작고, 멀고, 비스듬하게 보입니다.

## 핵심 아이디어

겉모습으로 근처까지 가고, 글자로 결정합니다.

1. **먼저 겉모습.** Global descriptor로 top-K 후보를 뽑습니다. 이 단계는 가볍고, 8,540장을 그럴듯해 보이는 몇 장으로 줄여 줍니다.
2. **표지를 읽습니다.** Text spotter가 query와 후보 영상의 글자를 읽습니다.
3. **장소를 식별하는 글자만 남깁니다.** "Emergency Exit"는 모든 층에 있습니다. "506"은 문 하나에만 있습니다. Filter가 뒤쪽 종류만 남깁니다.
4. **순위를 다시 매깁니다.** Query의 식별용 글자를 함께 가진 후보가 위로 올라갑니다.

비용을 줄이기 위해 두 network(검색과 글자 인식)는 backbone의 앞부분을 함께 씁니다.

**비유.** 호텔 엘리베이터에서 내렸는데 복도가 층마다 똑같습니다. 이때 카펫 무늬를 더 자세히 들여다보지는 않습니다. 방 번호를 찾습니다. 카펫은 호텔이 맞다는 것을 알려 주고, 번호는 문이 맞다는 것을 알려 줍니다.

| | 겉모습만 쓰는 VPR | TextInPlace |
|---|---|---|
| 쓰는 근거 | 장면이 어떻게 생겼는가 | 장면이 어떻게 생겼는가, 그다음 표지에 뭐라고 적혀 있는가 |
| 두 번째 단계 | 없거나 local feature matching | Top-K에 대한 글자 일치 점수 |
| 똑같이 생긴 층 | 혼동합니다 | 층 표지나 방 번호가 읽히면 구별합니다 |
| 글자가 안 보일 때 | 평소대로 동작 | 겉모습 순위를 그대로 씁니다(우리의 해석, 6단계 참고) |
| 추가 비용 | 없음 | 글자 인식에 query당 약 161 ms |

## 작동 방식

```flow
1. Backbone 나누기 | 고정된 앞부분 M1은 공유하고, 뒷부분 M2는 검색용과 글자 인식용으로 한 번씩 씁니다.
2. Global descriptor 만들기 | 학습된 query를 쓰는 BoQ attention block이 feature map을 16,384차원 벡터 하나로 바꿉니다.
3. Top-K 검색 | Database에서 query descriptor와 Euclidean 거리가 가장 가까운 영상들을 찾습니다.
4. 장면 글자 읽기 | Detector가 글자 상자를 찾고 recognizer가 읽습니다. Query와 검색된 영상 모두에 적용합니다.
5. 식별용 글자 고르기 | 숫자가 든 문자열만 남기거나(규칙), GPT-4o-mini에게 장소를 식별하는 문자열을 묻습니다(LLM).
6. 글자 점수로 순위 재조정 | Query의 식별용 문자열 가운데 후보에도 있는 것의 비율로 후보마다 점수를 매깁니다.
7. VPR branch 학습 | 검색 branch만 학습합니다. 실외 데이터로 먼저 학습하고 실내 데이터로 fine-tuning합니다.
```

1–6단계는 실행 시점에 일어나는 일이고, 7단계는 학습입니다.

![Figure 2, 왼쪽 절반. (a) Local parameter sharing network. 영상이 공유되는 앞부분 M1을 지난 뒤 M_STS(위, 눈송이는 고정을 뜻하며 글자 인식으로 이어짐)와 M_VPR(아래, 불꽃은 학습을 뜻하며 학습된 query Q와 함께 attention 기반 aggregation으로 이어짐)로 갈라집니다. 학습 batch의 descriptor D1…Dn은 multi-similarity loss로 들어갑니다. (b) BoQ block 하나. 학습된 query Q가 self-attention을 거친 뒤, feature map F_VPR에 대한 cross-attention의 query가 되어 block 출력 O_i를 만듭니다. (논문 그림)](fig2.jpg)

### 1단계: Backbone 나누기

사전 학습된 모델 M이 영상을 C × H × W(채널, 높이, 너비) 크기의 feature map으로 바꿉니다. 논문은 M을 앞부분 M1과 뒷부분 M2로 나눕니다.

- **M1은 고정하고 공유합니다.** 영상마다 한 번만 계산하고, 두 branch가 그 출력을 함께 씁니다.
- **M2는 두 branch가 모두 씁니다.** 검색 branch에서는 M_VPR, 글자 branch에서는 M_STS라는 이름으로 들어갑니다.

Figure 2에서 글자 branch에는 눈송이(고정), 검색 branch에는 불꽃(학습)이 그려져 있고, 논문도 VPR branch만 학습한다고 말합니다. 그러니 M2의 두 사본은 구조는 같지만 학습이 끝나면 가중치가 달라지고, 실행 시점에 실제로 공유되는 부분은 M1이라고 보는 것이 맞습니다(우리의 해석입니다). 논문이 공유를 "local"이라고 부르는 이유입니다. 어느 layer에서 자르는지는 논문에 나와 있지 않습니다.

왜 이렇게 할까요? 기존의 글자 기반 방법은 VPR network 옆에서 text spotter 전체를 따로 돌리고, 논문은 이것을 병목으로 지목합니다. 앞쪽 layer를 공유하면 중복 계산의 일부가 사라집니다. 실제로 얼마나 줄어드는지는 결과 절에서 봅니다.

### 2단계: Global descriptor 만들기

검색 branch는 BoQ를 따릅니다. 기본 부품은 multi-head attention (MHA)이고, 논문은 이렇게 씁니다.

```
MHA(q, k, v) = softmax( q · kᵀ / √d ) · v
```

`q`는 query, `k`는 key, `v`는 value, `d`는 feature 차원입니다. 내적 `q · kᵀ`가 query와 각 key가 얼마나 잘 맞는지 점수를 매기고, softmax가 점수를 합이 1인 가중치로 바꾸고, 출력은 value의 가중합입니다. √d로 나누는 것은 softmax가 한쪽으로 쏠리지 않는 범위에 점수를 두기 위해서입니다.

숫자 예시를 봅시다. 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. Query 하나가 영상의 세 위치를 보고, 스케일된 점수가 2.0, 0.0, −1.0이라고 합시다.

- Softmax 가중치: e² ≈ 7.39, e⁰ = 1, e⁻¹ ≈ 0.37이고 합은 8.76이므로 가중치는 0.84, 0.11, 0.04입니다.
- 출력의 84%가 첫 번째 위치의 feature입니다. Query가 영상의 그 부분을 "골라낸" 것입니다.

BoQ는 block마다 이 연산을 두 번 씁니다. Block i는 고정된 개수의 **learned query** Q를 가지고 있습니다. 입력 영상과 무관한, 학습되는 벡터입니다. 각각을 "이런 문틀 무늬가 있는가?" 같은 상시 질문이라고 생각하면 됩니다.

```
Qⁱ = MHA(Q, Q, Q) + Q                 (query들 사이의 self-attention)
Oⁱ = MHA(Qⁱ, Fⁱ_VPR, Fⁱ_VPR)          (cross-attention: query가 feature map을 읽음)
O  = Concat(O¹, O², …)                (모든 block의 출력을 이어 붙임)
```

- **첫째 줄.** Query들이 서로를 참조하고, 그 결과를 Q에 다시 더합니다. Query들이 문맥을 공유하게 되어 모두 같은 질문을 하는 일을 막습니다.
- **둘째 줄.** 갱신된 query Qⁱ가 query 역할을, feature map Fⁱ_VPR가 key와 value 역할을 합니다. 각 query는 자기 질문에 답하는 영상 위치들의 가중 평균을 뽑아냅니다. Fⁱ_VPR는 이전 block의 feature map F^(i−1)_VPR를 transformer encoder layer에 한 번 더 통과시킨 것이어서, 뒤쪽 block일수록 더 가공된 feature를 봅니다.
- **셋째 줄.** 모든 block의 출력을 이어 붙이고 linear layer로 크기를 줄입니다. 이 벡터가 global descriptor입니다.

원래 backbone의 fully connected layer는 떼어 내고 그 자리에 이 aggregator를 붙입니다. Descriptor는 16,384차원이고(논문 Table II), ResNet-50 BoQ baseline과 같습니다. Block 수와 query 수는 논문에 나와 있지 않습니다.

### 3단계: Top-K 검색

Database 영상의 descriptor는 미리 계산해 둡니다. Query가 들어오면 Euclidean 거리 기준 K-nearest-neighbor 검색으로 top-K database 영상을 얻습니다. 5개 층 전체 database에서 query당 2.9 ms가 걸립니다.

TextInPlace가 쓰는 K 값은 논문에 나와 있지 않습니다. Two-stage baseline은 모두 top 100을 재정렬한다고만 적혀 있습니다. Ablation에서 re-ranking이 Recall@1뿐 아니라 Recall@5도 올리므로 K는 5보다 큽니다.

### 4단계: 장면 글자 읽기

글자 branch는 따로 학습된 detector M_det(DPText-DETR)와 recognizer M_rec(DiG)를 쓰고, 기존 text spotting 논문의 "bridge"와 "adapter"로 둘을 잇습니다(baseline에서는 이 조합을 DG-Bridge Spotter라고 부릅니다). 이 부분은 여기서 학습하지 않습니다.

![Figure 2, 오른쪽 절반. (c) Scene text spotting branch. 아래: detection head가 feature map F_STS에서 글자 상자를 찾습니다. 위: 같은 상자를 영상에서 잘라 내어("3", "FLOOR") recognizer의 feature extractor에 넣습니다. Bridge가 recognizer의 feature와 F_STS에서 잘라 낸 feature를 합치고, recognition head가 오른쪽의 문자열을 출력합니다. (논문 그림)](fig3.jpg)

Figure 2 (c)를 아래에서 위로 따라가 봅시다.

```
P_det  = M_det(F_STS)                         (검출)
F_crop = Crop(F_STS, P_det)                   (feature map에서 상자를 잘라 냄)
I_crop = Crop(I, P_det)                       (영상에서 같은 상자를 잘라 냄)
F_rec  = M_rec(I_crop)                        (recognizer의 feature)
F      = F_rec + Linear(MHA(Conv(F_crop)))    (bridge)
```

- **검출.** Detector가 feature map F_STS를 받아 글자 상자 P_det을 예측합니다.
- **두 번 자르기.** 상자마다 원본 영상 I에서도, detector의 feature map에서도 잘라 냅니다.
- **인식.** 영상에서 잘라 낸 조각이 recognizer 자체의 backbone을 지나 F_rec이 됩니다.
- **Bridge.** 잘라 낸 detector feature를 convolution, attention layer, linear layer에 차례로 통과시킨 뒤 F_rec에 더합니다. 쉽게 말해 recognizer는 픽셀을 읽고, bridge는 detector가 그 영역에 대해 이미 "알고 있던" 것을 건네줍니다.

Bridge는 왜 필요할까요? 단순한 두 단계 파이프라인에서는 recognizer가 잘라 낸 픽셀만 보기 때문에 상자의 오차가 그대로 넘어가고 detector가 가진 정보는 버려집니다. Bridge는 두 모듈을 분리된 채로 두면서(어느 쪽이든 교체할 수 있습니다) 이 손실을 줄입니다. Adapter는 linear layer 두 개와 activation 하나로 이루어져 있고, detector와 recognizer 사이에서 두 단계의 feature를 맞춰 줍니다.

출력은 영상마다 "3", "FLOOR" 같은 문자열 목록입니다.

### 5단계: 식별용 글자 고르기

모든 글자가 도움이 되지는 않습니다. "Fire Hydrant"와 "Emergency Exit"는 모든 층에 있어서, 이런 글자를 맞추면 오히려 혼동이 늘어납니다. 논문은 filter 두 가지를 제안합니다.

- **규칙 기반 filter(기본값, "TextInPlace").** 숫자가 들어 있는 문자열만 남깁니다. 실내에서는 문 번호 같은 숫자로 장소를 구별한다는 점에 근거합니다.
- **LLM 기반 filter("TextInPlace-L").** 인식된 문자열을 Figure 3의 prompt와 함께 GPT-4o-mini에 보내 식별력 있는 문자열을 돌려받습니다.

![Figure 3. LLM 기반 filter의 prompt. 초록 상자는 과제 설명과 풀이 예시 하나입니다. "4F 401 Hydrant FUNE Fire K 12345 12561112 1 4"에서 식별력 있는 글자는 "4F, 401, 4"입니다. 파란 상자는 새 query이고 빨간 상자는 모델의 답 "501, 5F"입니다. (논문 그림)](fig4.jpg)

Figure 3의 prompt를 보면 LLM이 무엇을 더해 주는지 알 수 있습니다. "12345"는 숫자이지만 식별력이 없다고 알려 주고(규칙 기반 filter라면 남깁니다), 층을 뜻하는 숫자는 같은 층이어야 한다고 지시합니다. 예시에는 recognizer가 잘못 읽은 "FUNE", "MANHALKUN" 같은 문자열도 있습니다. 두 filter 모두 이런 것을 버리는데, 규칙 기반 filter는 숫자가 없다는 이유로 버립니다.

### 6단계: 글자 점수로 순위 재조정

Top-K 후보마다 다음 점수를 계산합니다.

```
Score_sim(T_query, T_db) = |T_query ∩ T_db| / |T_query|
```

T_query는 query 영상의 식별용 문자열 집합이고 T_db는 database 영상 한 장의 집합입니다. 분자는 양쪽에 모두 있는 문자열의 개수, 분모는 query의 문자열 개수입니다. 점수는 0에서 1 사이이고, 점수가 높은 후보부터 다시 정렬합니다.

예시 두 가지입니다.

- Query가 {"506"}입니다. 후보 A는 {"504", "5F"}이고 겹치는 것이 없으므로 점수는 0/1 = 0입니다. 후보 B는 {"506"}이고 점수는 1/1 = 1입니다. B가 A 위로 올라갑니다.
- Query가 {"4F", "401", "4"}입니다. {"4F", "402"}를 가진 후보는 셋 중 하나가 겹쳐 점수가 1/3 ≈ 0.33입니다. {"4F", "401"}을 가진 후보는 2/3 ≈ 0.67입니다.

이 점수의 성질 세 가지를 짚어 둡니다. 첫째는 식에서 바로 나오고, 나머지 둘은 논문이 명시하지 않아 우리가 해석한 내용입니다.

- **문자열 전체가 같아야 일치로 칩니다.** "506"과 "5O6"(0을 잘못 읽은 경우)은 일치하지 않습니다. 식에는 비슷한 문자열을 허용하는 장치가 없습니다.
- **동점.** 많은 후보가 같은 점수(대개 0)를 받습니다. 점수가 같으면 겉모습 순위를 유지하는 것이 합리적입니다. 그래야 글자가 말해 줄 것이 있을 때만 겉모습을 뒤집습니다.
- **Query에 글자가 없는 경우.** 분모가 0이 됩니다. 이때는 re-ranking을 건너뛰고 겉모습 순위를 그대로 쓰는 것이 자연스럽습니다.

Database 전체를 글자로 거르지 않고 굳이 re-ranking을 하는 이유는 무엇일까요? 논문이 TextLCD와 비교하면서 내놓는 답은, 글자만 쓰면 겉모습 정보를 버리게 된다는 것입니다. "3F" 표지는 3층의 여러 위치에서 보입니다. 그래서 글자는 층이나 문을 결정하고, 나머지는 겉모습이 결정합니다.

### 7단계: VPR branch 학습

학습하는 것은 검색 branch(M_VPR와 aggregator)뿐이고, 두 단계로 진행합니다.

**1단계, 실외.** GSV-Cities로 학습합니다. 62k개 장소의 영상 524k장으로 이루어진 대규모 도심 데이터셋입니다.

**2단계, 실내 fine-tuning.** 실내 VPR 학습 데이터는 드뭅니다. 그래서 논문은 visual localization 데이터셋(Naver Labs, 영상마다 6-DOF 카메라 pose가 있음)을 CosPlace 방식으로 VPR class로 바꿉니다. 영상 f는 다음을 만족할 때 class (e_i, n_j, h_k)에 속합니다.

```
⌊x / M⌋ = e_i ,   ⌊y / M⌋ = n_j ,   ⌊heading / α⌋ = h_k
```

x와 y는 영상의 위치이고 ⌊·⌋는 내림입니다. 바닥을 한 변이 M인 정사각형으로 나누고, 각 정사각형을 바라보는 방향에 따라 α 간격으로 다시 나눕니다. 같은 정사각형 안에서 같은 방향을 보는 영상들이 하나의 "장소"가 됩니다. 논문은 M = 2, α = 3으로 두었고 둘 다 단위를 밝히지 않습니다.

간단한 예시입니다. 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. M = 2일 때 x = 7.3, y = 12.9에서 찍은 영상은 cell (⌊3.65⌋, ⌊6.45⌋) = (3, 6)에 들어갑니다. x = 7.9, y = 13.4에서 찍은 영상도 같은 cell입니다. 둘이 같은 방향을 보고 있다면 서로 positive이고, cell (4, 6)의 영상은 다른 class입니다.

**Loss**는 multi-similarity loss입니다. Descriptor가 D_i인 영상 i에 대해 P_i는 positive(같은 class)의 집합, N_i는 negative의 집합, s_ij는 D_i와 D_j의 cosine similarity입니다.

```
L_MS = (1/N) Σ_i {  (1/α) · log[ 1 + Σ_{j∈P_i} exp( −α (s_ij − λ) ) ]
                  + (1/β) · log[ 1 + Σ_{j∈N_i} exp(  β (s_ij − λ) ) ]  }
```

λ는 similarity 기준값이고, α와 β는 positive와 negative를 얼마나 세게 밀지 정합니다. (이 α는 위의 heading 간격과 다른 값입니다. 논문이 같은 글자를 다시 썼습니다.) 첫째 줄은 positive의 similarity가 λ보다 **낮을** 때 커집니다. 둘째 줄은 negative의 similarity가 λ보다 **높을** 때 커집니다. 그래서 이 loss는 같은 장소의 영상은 기준값 위로 끌어올리고 다른 장소의 영상은 기준값 아래로 밀어내며, 기준을 가장 크게 어기는 쌍에 가장 큰 힘을 씁니다. α, β, λ의 값은 논문에 나와 있지 않습니다.

숫자로 감을 잡아 봅시다. 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. λ = 0.5, α = 2, β = 50이라고 합시다.

- s = 0.9인 positive의 기여는 exp(−2 × 0.4) ≈ 0.45이고, s = 0.3인 positive의 기여는 exp(0.4) ≈ 1.49입니다. 잘 안 맞는 positive가 약 세 배 더 크게 반영됩니다.
- s = 0.3인 negative의 기여는 exp(−10) ≈ 0.00005이고, s = 0.7인 negative의 기여는 exp(10) ≈ 22,000입니다. 비슷하게 생긴 negative 하나가 나머지를 모두 압도합니다.

**설정.** AdamW를 쓰고 learning rate는 실외 학습에서 1 × 10⁻⁴, fine-tuning에서 5 × 10⁻⁵입니다. Batch 하나는 64개 장소에서 4장씩(256장)입니다. 영상을 320 × 320으로 줄여 NVIDIA RTX 3090 두 대로 10 epoch 학습하고 early stopping을 씁니다. 테스트는 GPU 한 대와 640 × 480 영상으로 합니다.

### 데이터셋: Maze-with-Text

두 번째 기여는 benchmark입니다. 대학 강의동에서 촬영했습니다.

- **촬영.** 손에 든 Insta360 One X3 파노라마 카메라로 5개 층에서 3840 × 1920 영상을 찍었습니다. 층마다 거의 같은 경로를 서로 다른 시간에 두 번 촬영해 하나는 query, 다른 하나는 database로 씁니다.
- **Pose.** OpenVSLAM으로 영상마다 keyframe과 trajectory를 얻습니다. 두 trajectory의 회전 지점을 사람이 직접 맞춰 하나의 좌표계로 정렬합니다. 잘못된 loop closure(이 논문이 다루는 바로 그 문제)를 피하려고, loop closure는 경로가 분명히 교차하는 곳에서만 수동으로 켭니다.
- **영상.** 파노라마 keyframe 하나를 640 × 480, 시야각 90°의 perspective 영상 네 장으로 자릅니다. 그다음 text detector로 장면 글자가 있는 영상만 골라 query로 씁니다.

![Figure 4. 5개 층의 trajectory를 3D로 그린 그림. 빨강은 query 주행, 파랑은 database 주행, 초록 점은 출발점입니다. 층마다 두 주행이 거의 같은 경로를 따릅니다. (논문 그림)](fig5.jpg)

| | Floor 1 | Floor 2 | Floor 3 | Floor 4 | Floor 5 | 전체 |
|---|---|---|---|---|---|---|
| Query | 280 | 253 | 258 | 245 | 269 | 1,305 |
| Database | 1,368 | 2,268 | 1,588 | 1,720 | 1,596 | 8,540 |

TextLCD와 달리 여기서는 걸어가면서 찍힌 그대로의 거리와 각도로 글자가 보이고, 대부분의 영상에 표지 주변의 복도 구조도 함께 담겨 있습니다.

## 예시로 따라가기

**1부. 논문에 실린 실제 사례.** Figure 5는 Maze-with-Text의 어려운 query 세 개를 한 열에 하나씩 보여 줍니다. 오른쪽 열을 봅시다.

![Figure 5, 왼쪽 절반(Maze-with-Text). 위 줄: query 영상 세 장과 식별용 글자("113", "3", "506"). 가운데 줄: re-ranking을 하지 않았을 때의 1위 결과로, 모두 틀렸습니다(빨간 테두리). 글자는 "114", "2", 그리고 "504", "5F"입니다. 아래 줄: 글자로 re-ranking한 1위 결과로, 모두 맞았고(초록 테두리) 글자가 query와 같습니다. (논문 그림)](fig6.jpg)

| 단계 | 일어나는 일 |
|---|---|
| Query | 노란 벽이 있는 긴 복도입니다. Spotter가 문패를 읽고, filter를 거치면 T_query = {"506"}이 됩니다. |
| 검색 | Global descriptor는 똑같이 생긴 복도를 1위로 올립니다. |
| 그 후보의 글자 | {"504", "5F"}. 표기로 보아 같은 층의 다른 문입니다(우리의 해석). |
| 점수 | 겹치는 문자열이 없습니다. 점수 = 0/1 = 0. |
| Top-K 안의 다른 후보 | 글자가 {"506"}입니다. 점수 = 1/1 = 1. |
| Re-ranking 후 | "506" 영상이 1위가 됩니다. 정답입니다. |

나머지 두 열은 다른 두 종류의 혼동을 보여 줍니다. 가운데 열의 query는 "3"이라고 표시된 계단실이고, 겉모습으로는 한 층 아래의 같은 계단실("2")이 1위입니다. 층이 다른 경우입니다. 왼쪽 열에서는 "113"을 옆방 "114"와 혼동합니다. 바로 옆 장소와 헷갈리는 경우입니다.

**2부. 같은 논리를 주차장에 적용하면.** 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 차는 B2층의 C17 기둥 옆에 있습니다. Database는 B1부터 B3까지를 담고 있습니다.

| 겉모습 순위 | 층과 기둥 | 읽은 글자 | 숫자 규칙으로 남는 글자 | 점수 |
|---|---|---|---|---|
| 1 | B3, 기둥 C17 | "B3", "C17", "EXIT" | "B3", "C17" | 1/2 |
| 2 | B2, 기둥 C18 | "B2", "C18" | "B2", "C18" | 1/2 |
| 3 | B2, 기둥 C17 | "B2", "C17", "EXIT" | "B2", "C17" | 2/2 |

Query의 글자는 {"B2", "C17"}입니다. "EXIT"는 숫자가 없어서 빠집니다. 두 문자열이 모두 일치하는 후보는 3위뿐이므로 3위가 맨 위로 올라갑니다. 문자열 하나만으로는 부족하다는 점에 주목할 만합니다. "C17"은 모든 층에 있고 "B2"는 B2층 곳곳에 있습니다. 점수는 둘 다 필요로 하고, 그 전에 겉모습 검색이 정답 영상을 top-K 안에 넣어 주어야 합니다.

## 결과

**실험 구성.** 두 데이터셋에서 Recall@1과 Recall@5를 잽니다. Maze-with-Text에서는 층마다 따로 시험하고(그 층의 query와 database만 사용), 이어서 "All"에서는 5개 층을 한 database에 넣습니다. "All"은 층별 결과의 평균이 아닙니다. 다른 층의 영상이 검색될 수 있는 어려운 조건입니다. Baseline은 one-stage 방법 10개와 two-stage 방법 4개이고 모두 저자들이 공개한 가중치를 그대로 썼습니다. 입력 크기 제한 때문에 DINOv2 backbone을 쓰는 방법은 224 × 224, MixVPR은 320 × 320으로 시험했고 나머지는 640 × 480입니다. 정답으로 인정하는 거리 기준은 논문에 나와 있지 않습니다.

**Maze-with-Text, 5개 층을 한 database에 넣은 경우** (논문 Table II)

| 방법 | Backbone, descriptor 크기 | Recall@1 / Recall@5 |
|---|---|---|
| NetVLAD | VGG-16, 32768 | 58.2 / 76.7 |
| SFRS | VGG-16, 4096 | 59.5 / 77.5 |
| CosPlace | ResNet-50, 2048 | 50.0 / 65.6 |
| EigenPlaces | ResNet-50, 2048 | 60.9 / 77.5 |
| ConvAP | ResNet-50, 4096 | 62.8 / 78.9 |
| MixVPR | ResNet-50, 4096 | 62.4 / 79.3 |
| BoQ | ResNet-50, 16384 | 67.5 / 84.1 |
| DINOv2-BoQ | DINOv2-B, 12288 | 65.7 / 80.8 |
| SALAD | DINOv2-B, 8448 | 61.6 / 75.6 |
| CricaVPR | DINOv2-B, 4096 | 57.7 / 75.9 |
| Patch-NV (2-stage) | VGG-16, 2826×4096 | 65.0 / 77.5 |
| TransVPR (2-stage) | ViT, 1200×256 | 62.9 / 78.4 |
| R2Former (2-stage) | ViT, 500×131 | 61.1 / 75.6 |
| SelaVPR (2-stage) | DINOv2-L, 61×61×128 | 56.7 / 71.9 |
| **TextInPlace** | ResNet-50, 16384 | **85.4 / 93.9** |
| **TextInPlace-L** | ResNet-50, 16384 | **86.1 / 95.5** |

**가장 어려운 두 층, 층별로 따로 시험** (Recall@1 / Recall@5)

| 방법 | Floor 3 | Floor 5 |
|---|---|---|
| NetVLAD | 64.7 / 84.5 | 63.6 / 86.6 |
| SFRS | 71.7 / 91.5 | 56.5 / 80.7 |
| CosPlace | 53.5 / 74.0 | 37.6 / 52.8 |
| EigenPlaces | 71.7 / 91.9 | 56.1 / 81.0 |
| ConvAP | 63.6 / 82.6 | 48.0 / 68.4 |
| MixVPR | 64.3 / 83.3 | 45.0 / 63.6 |
| BoQ | 77.1 / 92.3 | 66.2 / 89.2 |
| DINOv2-BoQ | 74.0 / 89.5 | 59.5 / 79.6 |
| SALAD | 67.8 / 86.8 | 47.6 / 68.8 |
| CricaVPR | 66.3 / 84.5 | 47.6 / 68.4 |
| Patch-NV | 76.4 / 90.3 | 62.8 / 83.3 |
| TransVPR | 77.1 / 91.5 | 69.1 / 90.7 |
| R2Former | 64.3 / 82.9 | 52.8 / 81.8 |
| SelaVPR | 75.6 / 90.3 | 62.1 / 78.8 |
| **TextInPlace** | **85.3 / 95.3** | **83.6 / 96.7** |
| **TextInPlace-L** | **86.0 / 96.1** | **84.0 / 98.5** |

**비교적 쉬운 세 층, 층별로 따로 시험** (Recall@1 / Recall@5)

| 방법 | Floor 1 | Floor 2 | Floor 4 |
|---|---|---|---|
| NetVLAD | 82.5 / 92.9 | 79.8 / 92.9 | 76.7 / 93.9 |
| SFRS | 86.1 / 96.4 | 89.7 / 98.4 | 84.9 / 95.1 |
| CosPlace | 85.0 / 97.1 | 82.6 / 93.3 | 81.2 / 95.9 |
| EigenPlaces | 88.6 / 96.8 | 90.1 / 98.0 | 85.3 / 97.1 |
| ConvAP | 85.7 / 98.2 | 85.0 / 94.9 | 88.6 / 94.7 |
| MixVPR | 89.3 / 97.9 | 85.8 / 98.0 | 86.9 / 98.0 |
| BoQ | 87.5 / 95.7 | 85.4 / 95.7 | 87.7 / 97.1 |
| DINOv2-BoQ | 89.3 / 96.8 | 88.5 / 98.0 | 89.0 / 98.4 |
| SALAD | 87.5 / 95.4 | 83.4 / 94.9 | 88.6 / 98.8 |
| CricaVPR | 86.1 / 97.5 | 84.2 / 94.5 | 85.3 / 96.7 |
| Patch-NV | 90.7 / 95.0 | 90.5 / 96.8 | 84.9 / 95.5 |
| TransVPR | 85.4 / 95.0 | 85.8 / 94.9 | 82.4 / 92.4 |
| R2Former | 73.3 / 93.9 | 83.8 / 96.0 | 68.6 / 88.2 |
| SelaVPR | 85.4 / 95.4 | 76.3 / 88.5 | 79.6 / 93.1 |
| **TextInPlace** | **92.9** / 96.8 | **97.2 / 100.0** | **89.0** / 94.7 |
| **TextInPlace-L** | **92.9** / 97.1 | 96.4 / 99.6 | **89.0** / 97.6 |

**TextLCD** (Table III. Sequence는 seq1, seq2, seq4입니다. 각 trajectory의 앞부분이 database이고, 겹치는 뒷부분에서 3초마다 query를 하나씩 뽑습니다. 그래서 query에 글자가 없을 수도 있습니다.)

| 방법 | seq1 실내 복도 | seq2 실내 복도 | seq4 반실내 복도 |
|---|---|---|---|
| Patch-NV | 75.7 / 87.6 | 69.6 / 83.7 | 93.0 / 93.0 |
| SALAD | 80.4 / 85.0 | 56.0 / 66.7 | 84.5 / 90.1 |
| BoQ | 84.1 / 88.8 | 71.6 / 77.3 | 93.0 / 94.0 |
| **TextInPlace** | 83.2 / 88.8 | 77.3 / 81.6 | 93.0 / 93.0 |

![Figure 5, 오른쪽 절반(TextLCD). 구성은 왼쪽 절반과 같습니다. Query는 연구실 문을 가까이에서 찍은 영상이고 차이는 문패뿐입니다("B1c - 101", "B1c - 100", "B1c - 94"). Re-ranking을 하지 않으면 다른 문이 1위가 됩니다("B1c - 97", "B1c - 102", "B1c - 92", 빨강). Re-ranking을 하면 문패가 같은 문을 찾습니다(초록). (논문 그림)](fig7.jpg)

**Ablation: 각 요소가 얼마나 기여하는가** (Table V. Recall@1 / Recall@5이고 괄호 안은 논문이 적은 첫 행 대비 향상폭입니다.)

| Re-rank | Fine-tune | Floor 5 | All |
|---|---|---|---|
| 없음 | 없음 | 59.5 / 80.7 | 67.7 / 83.8 |
| 있음 | 없음 | 78.4 (+18.9) / 90.7 (+10.0) | 81.4 (+13.7) / 91.4 (+7.6) |
| 없음 | 있음 | 72.9 (+13.4) / 93.7 (+13.0) | 72.5 (+4.8) / 89.4 (+5.6) |
| 있음 | 있음 | 83.6 (+24.1) / 96.7 (+16.0) | 85.4 (+17.7) / 93.9 (+10.1) |

**Ablation: 어떤 실내 데이터셋으로 fine-tuning할 것인가** (Table IV. Recall@1, re-ranking 없음)

| Fine-tuning 데이터 | Floor 5 | All |
|---|---|---|
| 없음(실외 학습만) | 59.5 | 67.7 |
| NYC-Indoor | 46.1 | 59.6 |
| RISEdb | 55.8 | 56.0 |
| Naver Labs | 72.9 | 72.5 |

**Query당 지연 시간, ms** (Table VI. 전체 층 database 기준)

| 방법 | Extraction | Retrieval | STS | Re-rank |
|---|---|---|---|---|
| BoQ + DG-Bridge Spotter를 따로 실행 | 7.7 | 2.9 | 165.7 | 0.1 |
| TextInPlace | 5.9 | 2.9 | 161.0 | 0.1 |
| TextInPlace-L | 5.9 | 2.9 | 161.0 | 962.8 |

표를 읽는 법은 다음과 같습니다.

- **대표 격차는 17.9%p입니다.** 모든 층을 한 database에 넣었을 때 Recall@1이 67.5(가장 좋은 baseline인 BoQ)에서 85.4로 올라갑니다. Recall@5는 84.1에서 93.9로 올라갑니다.
- **향상의 대부분은 글자 re-ranking에서 나옵니다.** Ablation에서 "All"의 Recall@1은 re-ranking만으로 13.7%p, fine-tuning만으로 4.8%p 오릅니다. Fine-tuning 없이 re-ranking만 한 모델(81.4)도 모든 baseline을 이깁니다. 실내 fine-tuning 덕분에 이긴 비교가 아니라는 뜻입니다.
- **Backbone을 키워도 aliasing은 해결되지 않습니다.** DINOv2-BoQ(65.7)가 ResNet-50 BoQ(67.5)보다 낮고, SALAD와 CricaVPR은 더 낮습니다. 다만 DINOv2 모델은 더 낮은 해상도로 시험했고, 논문은 이 영향을 backbone의 영향과 분리하지 않았습니다.
- **Local feature re-ranking도 해결하지 못합니다.** Two-stage 방법 네 개 모두 "All"에서 BoQ보다 낮습니다(56.7–65.0).
- **이득이 고르지는 않습니다.** Floor 4에서 Recall@1은 89.0으로 DINOv2-BoQ와 같고, Recall@5(94.7)는 baseline 14개 중 9개보다 낮습니다. 크게 앞서는 곳은 Floor 3과 Floor 5입니다.
- **TextLCD 결과는 엇갈립니다.** 논문은 seq2에서의 분명한 우위(Recall@1이 BoQ보다 +5.7%p)를 내세웁니다. seq1에서는 TextInPlace가 BoQ보다 0.9%p 낮고, seq4에서는 Recall@1이 같고 Recall@5는 1.0%p 낮으며, seq2의 Recall@5는 Patch-NV가 더 높습니다(83.7 대 81.6). 논문은 seq1과 seq4를 "비슷한 수준"이라고 표현합니다. 여기서는 query를 글자가 있는 영상으로 고르지 않고 시간 간격으로 뽑았습니다.
- **LLM filter는 얻는 것이 적고 비용이 큽니다.** TextInPlace-L은 "All"의 Recall@1이 0.7%p 높고(86.1 대 85.4) Floor 2에서는 조금 낮습니다. Re-ranking 단계는 원격 API를 호출하기 때문에 0.1 ms가 아니라 962.8 ms가 걸립니다.
- **Fine-tuning 데이터가 중요하고, 오히려 해가 될 수도 있습니다.** NYC-Indoor와 RISEdb는 "All"의 Recall@1을 67.7에서 59.6과 56.0으로 떨어뜨립니다. 도움이 되는 것은 Naver Labs뿐입니다. 논문은 이 결과를 보고만 하고 이유는 설명하지 않습니다.
- **Parameter sharing으로 줄어드는 시간은 6.5 ms입니다.** Extraction이 7.7에서 5.9 ms로, STS가 165.7에서 161.0 ms로 줄어듭니다. 네 열을 더하면(우리가 계산한 합) query당 약 169.9 ms 대 176.4 ms이고 절감폭은 약 4%입니다. 어느 쪽이든 전체 시간의 약 94–95%가 글자 인식입니다.

## 한계

저자들이 직접 말하는 한계는 하나입니다. 글자 인식이 느리다는 것이고, 더 가벼운 detection과 recognition 모듈로 바꾸면 된다고 제안합니다. 나머지는 우리가 읽으면서 발견한 것입니다.

- **Query를 글자가 있는 영상으로 골랐습니다.** Maze-with-Text에서는 text detector가 query 영상을 선별합니다. 따라서 85.4%는 "표지가 보일 때 얼마나 잘 되는가"에 대한 답이고, "경로 전체에서 얼마나 잘 되는가"에 대한 답이 아닙니다. 3초마다 query를 뽑은 TextLCD에서는 이득이 훨씬 작습니다.
- **건물이 하나입니다.** 강의동 한 곳의 5개 층을 손으로 들고 촬영했습니다. 그곳의 표지는 인쇄된 문 번호와 층 표시입니다. 다른 형태의 표지, 다른 언어, 어두운 조명에서 어떻게 되는지는 알 수 없습니다.
- **문자열이 정확히 같아야 합니다.** 한 글자만 잘못 읽어도 일치에 실패합니다. 이 데이터에서 text spotter가 얼마나 정확한지는 논문에 나와 있지 않습니다.
- **표지가 읽히지 않은 후보는 불일치와 똑같이 취급됩니다.** 정답 후보라도 표지가 가려지거나 흐리면 점수가 0이 됩니다. 번호가 다른 틀린 후보와 같은 점수이고, 일치한 후보가 하나라도 있으면 그 아래로 밀립니다.
- **숫자 규칙은 적용 범위가 좁습니다.** 장소에 번호가 붙어 있는 곳에서는 통합니다. 가게 이름이 표지인 쇼핑몰이라면 LLM filter가 필요하고, 그러면 query당 약 1초와 네트워크 연결이 추가됩니다.
- **Baseline은 실내 데이터로 fine-tuning하지 않았고**, 일부는 더 낮은 해상도로 돌렸습니다. 앞의 문제는 ablation이 어느 정도 해소해 주지만(위 참고) 뒤의 문제는 그대로입니다.
- **글자 기반 방법과 직접 비교한 실험이 없습니다.** TextPlace는 코드가 공개되어 있지 않습니다. TextInPlace가 TextLCD보다 "이론적으로 낫다"는 주장은 SALAD의 수치를 거친 추론이고 실험 결과가 아닙니다.
- **빠진 세부 사항.** Re-ranking의 K, Recall@K의 거리 기준, loss의 hyperparameter, backbone을 자르는 위치가 나와 있지 않습니다. 161 ms가 검색된 영상까지 포함한 시간인지 query만의 시간인지도 알 수 없습니다. 공개된 코드를 보면 확인할 수 있을 것입니다.
- **효율에 대한 주장은 근거가 약합니다.** Backbone 공유를 주요 기여로 내세우지만 줄어드는 실행 시간은 약 4%입니다.

## 궁금할 만한 질문

**Q. 더 강한 descriptor를 학습하거나 DINOv2를 쓰면 되지 않나요?**
똑같이 생긴 두 층의 영상은 실제로 거의 같고, descriptor는 영상에 있는 것만 담을 수 있습니다. 논문의 표가 이를 보여 줍니다. 전체 층 시험에서 DINOv2-BoQ는 65.7, ResNet-50 BoQ는 67.5입니다. 두 층을 가르는 정보는 글자가 차지하는 픽셀 몇 개에 있는데, 겉모습으로 학습한 global descriptor는 그 픽셀을 평균 속에 묻어 버립니다. 글자를 직접 읽는 것은 종류가 다른 근거입니다.

**Q. Local feature matching은 표준적인 검증 단계인데 왜 여기서는 실패하나요?**
Geometric verification은 "많은 local patch가 일관된 배치로 대응되는가?"를 묻습니다. 반복되는 복도에서는 다른 층에 대해서도 답이 "그렇다"입니다. 문, 조명, 기둥이 같은 배치로 놓여 있기 때문입니다(Figure 1 b). 논문은 이런 검증이 반복 구조에서 false positive를 낸다는 benchmark 연구를 인용하고, 실험 결과도 같습니다. Two-stage baseline 네 개 모두 전체 층 시험에서 one-stage인 BoQ보다 낮습니다.

**Q. Query 영상에 글자가 없거나 쓸모없는 글자만 있으면 어떻게 되나요?**
점수의 분모가 query 문자열의 개수이므로 query 집합이 비면 점수를 정의할 수 없습니다. 논문은 이 경우를 설명하지 않습니다. Re-ranking을 건너뛰고 겉모습 순위를 그대로 돌려준다고 보는 것이 자연스럽습니다(우리의 해석입니다). TextLCD 결과와도 맞습니다. 거기서는 query에 글자가 없는 경우가 많고 TextInPlace의 성능이 BoQ와 비슷합니다.

**Q. "All" 열은 다섯 층의 평균인가요?**
아닙니다. 층별 열은 그 층의 query와 database만 씁니다. "All"은 모든 층의 영상 8,540장을 한 database에 넣고 검색하므로 2층의 query가 5층 영상과 맞춰질 수 있습니다. 대부분의 baseline이 개별 층 대부분에서보다 "All"에서 낮은 점수를 받는 이유이고, 자기가 몇 층에 있는지 모르는 로봇의 상황을 반영하는 숫자입니다.

**Q. 향상 가운데 방법 자체의 몫과 실내 fine-tuning의 몫은 각각 얼마인가요?**
Ablation이 둘을 나눠 보여 줍니다. "All"의 Recall@1 67.7에서 출발해 fine-tuning만 하면 72.5, 글자 re-ranking만 하면 81.4가 됩니다. 둘을 함께 쓰면 85.4입니다. 향상의 대략 4분의 3이 글자에서 나옵니다.

**Q. 숫자 규칙 대신 LLM filter가 필요한 경우는 언제인가요?**
장소를 식별하는 글자에 숫자가 없을 때(가게 이름, 연구실 이름), 또는 장소를 식별하지 않는 글자에 숫자가 있을 때입니다(소화전 라벨의 전화번호 같은 것으로, prompt의 "12345"가 그런 예입니다). 논문의 건물에서는 번호가 붙은 문이 대부분이어서, LLM은 지연 시간을 1초 가까이 늘리면서 Recall@1을 0.7%p만 올립니다.

**Q. 직접 돌려 보려면 무엇이 필요한가요?**
코드, 데이터셋, 학습된 모델이 공개되어 있습니다. 실행 시점에는 GPU(논문의 측정값은 RTX 3090에서 query당 약 170 ms이고, 네 단계를 우리가 더한 값입니다), 위치가 알려진 영상 database, 그리고 장면 속의 글자가 필요합니다. Database 영상의 글자는 offline에서 한 번만 추출해 두면 되므로 query마다 드는 비용은 text spotter 한 번이라고 봅니다(우리의 해석이고 논문에 명시되어 있지는 않습니다).

## 실전 관점

**주차 스택에서의 위치.** 주차 localization을 가장 괴롭히는 환경, 즉 기둥과 주차선이 반복되고 GNSS가 닿지 않는 주차장에서 loop closure와 relocalization을 돕는 장치입니다. 주차장에는 장소를 식별하는 글자가 많습니다. 층 표지, 기둥 번호, 주차 칸 번호가 있습니다. Place recognition 뒤에 글자 확인을 두면 다른 층이나 옆 통로와의 loop closure가 pose graph에 들어가기 전에 걸러 낼 수 있습니다. 다만 대체품이 아니라 덧붙이는 장치입니다. 앞단에 검색 모델이 필요하고, 그 모델이 이미 찾아낸 후보들 사이에서만 판정합니다.

**실제 차에서 문제가 될 부분.**

- **AVM 영상은 복도 사진이 아닙니다.** Text spotter는 일반적인 perspective 영상으로 학습되었습니다. AVM bird's-eye 영상은 fisheye 투영과 지면 평면 가정 때문에 휘어 있고, weighted GICP를 쓴 AVM SLAM(Sensors 2023)이 다뤄야 했던 바로 그 왜곡입니다. 바닥에 칠해진 글자는 임의의 각도로 보이고 절반은 뒤집혀 보입니다. 인식 정확도가 논문보다 훨씬 낮을 것으로 예상해야 합니다.
- **어디에나 있는 글자.** "B2"는 층을 식별할 뿐 위치를 식별하지 않습니다. 주차 칸 번호는 고유하지만 차가 주차되어 있으면 가려집니다. 숫자 규칙은 층마다 반복되는 제한 속도 표지와 높이 제한 표지도 남깁니다.
- **OCR 오류와 완전 일치 조건.** Motion blur, 어두운 조명, 칠해진 바닥의 반사 때문에 한 글자씩 틀리는 일이 생기고, 점수는 이를 불일치로 셉니다.
- **연산량.** 글자 인식에 RTX 3090으로 161 ms가 걸리는데 onboard 컴퓨터의 예산과는 거리가 멉니다. 모든 frame이 아니라 loop closure 후보가 된 keyframe에서만 돌려야 할 것입니다.
- **주차된 차가 겉모습을 바꿉니다.** 장면의 절반이 다른 차로 바뀌어도 검색 단계가 정답 영상을 top-K 안에 넣어야 합니다. 논문의 층별 두 차례 촬영으로는 이 조건을 시험하지 못합니다.

**일주일 안에 해 볼 실험.** 전방 카메라를 달고 주차장 두세 개 층을 두 번 주행합니다. 공개된 모델을 그대로 돌려, 층을 넘나드는 query에 대해 숫자 네 개를 보고합니다. Descriptor만 쓴 Recall@1, 글자 re-ranking을 더한 Recall@1, 식별용 글자가 하나라도 읽힌 frame의 비율, 읽힌 문자열 중 맞게 읽힌 비율입니다. 그다음 가장 단순한 통합을 시도합니다. 글자를 거부권으로만 써서, 두 영상에 모두 층이나 기둥 글자가 있는데 문자열이 다르면 그 loop closure 후보를 버립니다. 순위 로직이 필요 없고, 가장 치명적인 오류를 직접 겨냥합니다.

**논문 아이디어.** 빈자리가 두 군데 있습니다. 첫째, 이 논문은 글자 검증을 SLAM back end 안에 넣어 보지 않았습니다. "다층 주차장 loop closure를 위한 글자 거부권"을 Recall@1이 아니라 지도의 일관성으로 평가하면 robust SLAM 논문이 됩니다. 둘째, AVM 영상의 바닥 글자를 읽어 place recognition에 쓴 연구가 없습니다. 위에서 내려다본 주차 칸 번호는 AVM 기반 SLAM에 자연스러운 landmark이고, recognizer를 AVM 왜곡과 임의 회전에 강하게 만드는 일은 구체적이고 논문이 될 만한 문제입니다. 점수 자체도 불확실성을 제대로 반영하도록 고칠 수 있습니다. "글자를 읽지 못함"과 "다른 글자를 읽음"을 구분하고, 완전 일치 대신 문자열 edit distance를 쓰는 식입니다.

## 용어 정리

- **Visual place recognition (VPR)**: query 영상과 같은 장소에서 찍힌 database 영상을 찾는 일.
- **Global descriptor**: 영상 전체를 요약한 벡터 하나. 검색할 때 벡터 사이의 거리로 비교합니다.
- **Perceptual aliasing**: 서로 다른 장소가 센서에는 같게 보이는 현상.
- **Recall@K**: 상위 K개 결과 안에 정답 영상이 하나라도 있는 query의 비율.
- **BoQ (Bag-of-Queries)**: 학습된 query 벡터가 cross-attention으로 feature map을 읽는 aggregation layer.
- **Scene text spotting (STS)**: 영상에서 글자 상자를 검출하고 그 안의 문자를 인식하는 일.
- **Discriminative text (식별용 글자)**: 한 장소를 식별하는 글자(방 번호). 어디에나 있는 글자("Exit")와 대비됩니다.
- **Re-ranking**: 검색된 top-K 후보를 더 구체적인 두 번째 검사로 다시 정렬하는 일.
- **Multi-similarity loss**: 같은 장소의 descriptor는 similarity 기준값 위로 끌어올리고 다른 장소의 descriptor는 아래로 밀어내는 metric learning loss.
