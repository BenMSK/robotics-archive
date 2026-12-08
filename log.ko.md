## 2026-11-28 · v1.2, 더 깊어진 해설과 논문 44편 추가

**논문 44편을 추가했고, 모두 해설을 썼습니다.** 38편은 2025년 논문이어서 새로 만든 **2025** 탭에 있고, RA-L 2026 논문 6편은 2026 탭에 있습니다. 이제 전체 115편이고, 해설이 있는 논문이 100편, abstract만 있는 논문이 15편입니다.

| 학회·저널 | 추가한 논문 |
|---|---|
| ICRA 2025 | 17편 |
| IROS 2025 | 9편 |
| RSS 2025 | 4편, 그리고 RSS 2025 workshop 논문 1편 |
| CoRL 2025 | 3편 |
| RA-L 2025 | 4편 |
| RA-L 2026 | 6편 |

**살펴본 범위.** arXiv comment에 ICRA 2025(571편), IROS 2025(423편), CoRL 2025(129편), RSS 2025(103편), RA-L 2025–2026(123편)이 적힌 논문입니다. arXiv에 공개된 논문만 살펴봤으므로 학회 전체 프로그램이 아니라 그중 일부입니다. 키워드로 약 180편을 추린 뒤 제목과 abstract를 읽고 44편을 골랐습니다. 주제는 이전과 같이 robust SLAM, AI 기반 motion planning, 주차입니다.

**기존 해설 56편도 모두 같은 형식(v1.2)으로 올렸습니다.** 해설만 읽고도 논문을 열지 않은 채 화이트보드 앞에서 방법을 설명할 수 있게 하는 것이 목표입니다.

| 바뀐 점 | 이전(v1.1) | 지금 |
|---|---|---|
| 섹션 | 10개 | 11개. "궁금할 만한 질문"을 추가했습니다(꼼꼼한 독자가 물을 만한 질문 4–7개와 답) |
| 요약 표 | 없음 | TL;DR 아래 "한눈에 보기" 표. 과제, 입력 → 출력, 핵심 아이디어, 실험 환경, 대표 결과, 코드 |
| 작동 방식 | 줄글 | 도식과 맞춘 "N단계" 소제목. 핵심 수식마다 식을 풀어 쓰고 기호를 설명하고 작은 숫자 예시를 붙였습니다 |
| 논문에서 가져온 그림 | 56편에 299개(해설당 3–6개) | 그 56편에 500개, 전체 100편에 838개(해설당 4–10개). 빽빽한 그림은 패널별로 나눴습니다 |
| 결과 | 주요 숫자 | 논문의 결과 표와 ablation을 빠짐없이 옮겼습니다 |
| 분량 | 영어 기준 약 3,100–3,650단어 | 약 4,700–9,100단어(표 안의 숫자도 셉니다) |

**앱에서 달라진 점.** 2025 탭이 생겼습니다. 해설 맨 위의 "목차"에서 원하는 섹션으로 바로 갈 수 있고, "예시로 따라가기"는 별도 상자로 구분됩니다.

**학회·저널 표기와 그 확실성**

- 학회에서도 발표한 RA-L 논문은 RA-L로 분류하고 연도는 게재 승인 연도를 씁니다. Visibility-Aware RRT\*와 G3T\*(grafting)는 RA-L 2025이고 둘 다 IROS 2025에서 발표했습니다. PRIX, SOCC-ICP, OSM drift 보정 논문, GRACE, ASPIRE-VINS, ScaRF-SLAM은 RA-L 2026입니다.
- "Kinodynamic Motion Planning across Inconsistent World Models"는 RSS 2025 본 학회가 아니라 **workshop**(Resilient Off-road Autonomous Robotics)에서 발표한 논문입니다. "RSS 2025 Workshop"으로 표기했습니다.
- PDF에 학회 이름이 없는 논문이 많습니다. 이런 논문은 arXiv comment에 적힌 학회를 그대로 썼고, 논문 자체로 확인하지는 못했습니다. ROMAN, DRO, Safe Beyond the Horizon(RSS 2025), SG-SLAM, CM-LIUW-Odometry(IROS 2025), GARAD-SLAM, CAFE-AD, MAD, adaptive world model 논문, uncertainty 논문 두 편(ICRA 2025)이 여기에 해당합니다.
- SLAM-Adversarial-Lab(v1.0에서 IROS 2026으로 추가)은 PDF에 "submitted to the IEEE"라고만 적혀 있습니다.
- SG-SLAM은 arXiv 목록에 저자가 여섯 명이지만 PDF에는 다섯 명입니다. PDF를 따랐습니다.

**읽을 때 주의할 점**

- 논문 본문과 논문의 표가 서로 다른 곳은 해설에 밝혀 두었습니다. 예를 들면, ROMAN의 "MASt3R보다 45% 좋다"는 표에서 ROMAN-XL이 아니라 ROMAN-L의 값입니다. DRO가 내세우는 0.18%는 gyro만 쓰는 버전의 결과입니다. MPNet의 속도 향상 문장은 Table I과 맞지 않습니다. Radar loop closure 논문은 "최대 82%"라고 쓰지만 표로 계산하면 한 sequence에서 92%입니다.
- 오타로 보이는 수식이 여러 편에 있습니다(부호, 뒤바뀐 첨자, 빠진 정규화). 해설에서는 말이 되는 형태로 설명하고 "우리의 해석"이라고 표시했습니다. Visibility-Aware RRT\* 식 15, Safe Beyond the Horizon 식 C.1, Selecting Spots 식 11, DRO 식 15, Eq-LIO 식 11, MAD 식 5, SLAMSpoof의 point별 점수가 그렇습니다.
- 논문이 사용하지만 직접 싣지 않은 식(IDM 차량 추종 모델, point-to-plane residual)은 표준 형태로 적고 배경 지식이라고 표시했습니다.
- "그래프에서 읽은 값"이라고 표시한 숫자는 그림에서 읽은 것이고, "지어낸 숫자"라고 적은 예시는 우리가 만든 것입니다.
- MAD 해설에는 그림이 하나뿐입니다. 논문에 그림이 하나밖에 없기 때문입니다.
- 한국어 해설 세 편(CM-LIUW-Odometry, Eq-LIO, visual localization의 uncertainty 논문)은 영어판과 숫자를 하나씩 대조했지만, 전체를 다시 읽는 검토는 하지 못했습니다.

**빠진 것.** arXiv에 없는 2025년 논문은 살펴보지 못했습니다. 고른 44편 가운데 빠진 논문은 없습니다.

## 2026-11-23 · v1.1, 해설 전체 다시 쓰기

**이름을 Robotics Archive로 바꿨습니다.** 저장소는 `BenMSK/robotics-archive`, 사이트 주소는 benmsk.github.io/robotics-archive입니다. 예전 주소는 더 이상 열리지 않습니다. 브라우저 저장 키 이름도 함께 바꿨기 때문에 읽음 표시와 언어 설정이 한 번 초기화됩니다.

**해설 56편을 모두 다시 썼습니다.** 논문 PDF를 다시 읽고 영어와 한국어를 새로 작성했습니다. 추가하거나 뺀 논문은 없습니다.

| 바뀐 점 | 이전 | 지금 |
|---|---|---|
| 섹션 | 8개 | 10개. "먼저 알아둘 것"(배경 지식을 쉬운 말로)과 "예시로 따라가기"(한 사례를 입력부터 출력까지)를 추가했습니다 |
| 논문에서 가져온 그림 | 145개 | 299개(해설당 3–6개). Caption의 그림 번호는 논문의 번호를 그대로 씁니다 |
| 파이프라인 도식 | 없음 | "작동 방식" 맨 위에 단계별 도식 하나 |
| 분량 | 영어 기준 약 1,300–1,900단어 | 약 3,100–3,650단어(표 포함) |
| 한국어 | 영어를 번역 | 한국어로 새로 작성. 섹션 이름을 고정하고 피해야 할 표현 목록을 두었습니다 |

**바로잡은 내용.** 이전 해설의 숫자를 모두 논문과 대조했습니다. 대부분은 맞았고, 틀린 것 가운데 일부는 다음과 같습니다.

- SEG-Parking: 결과 한 칸은 24 episode가 아니라 48 episode입니다.
- FAST-LIO2: "19개 sequence 중 18개에서 최고"는 논문 본문의 문장이지만, 논문의 표로 세면 19개 중 16개입니다. 두 숫자를 모두 적었습니다.
- MPNet: "밀리초 단위 planning"은 틀렸습니다. 보고된 시간은 1초 미만입니다.
- Learning Sampling Distributions: 약 10배 좋아진 것은 속도가 아니라 성공률과 cost입니다.
- Route or Adapt: fine-tuning으로 offset이 12.4 m에서 6.9 m로(44%) 줄어듭니다. "절반"이 아닙니다.
- ConsistencyPlanner: 학습 기반 baseline 가운데 off-road 비율이 가장 낮은 것은 아닙니다.
- BIEVR-LIO: Park sequence에서 가장 좋은 방법은 iG-LIO입니다. 이전 해설은 다른 방법인 것처럼 읽혔습니다.
- ORB-SLAM3: stereo 평균은 ORB-SLAM2의 평균과 바로 비교할 수 없습니다. ORB-SLAM2 쪽은 실패한 sequence가 빠져 있기 때문입니다.
- Selecting Spots: 주차장 500곳이 아니라, 40칸짜리 주차장 하나를 무작위로 500번 구성한 것입니다.
- 실전 관점 두 곳에 확인되지 않은 차량 관련 내용이 있었습니다("60 m 데크", LiDAR GICP가 주 tracker라는 가정). 삭제했습니다.
- 대부분의 해설에서 그림 caption 번호가 글에 나온 순서였습니다. 이제 논문의 그림 번호입니다.

논문의 본문과 표가 서로 다른 곳도 여러 해설에 새로 밝혀 두었습니다.

**한국어 교정.** 해설 56편 외에 abstract 번역과 한 줄 요약도 교정했습니다. 뜻이 틀렸던 곳으로는 KISS-ICP("파라미터 7개를 쓰고 IMU가 없다"가 "파라미터 7개 없이"로 읽힘), LIO-SAM(영어에 없는 "실시간보다 빠르게"), Drive in Corridors(모든 agent와의 충돌을 "차량 충돌"이라고 씀)가 있습니다.

**읽을 때 주의할 점**

- "약"이나 "그래프에서 읽은 값"이라고 표시한 숫자는 표가 아니라 그림에서 읽은 것입니다. π0는 논문이 막대그래프만 싣고 있어서 결과 숫자가 모두 그렇습니다.
- References 뒤에 있는 부록은 페이지 이미지로 읽거나 훑어보기만 했습니다(Route or Adapt, CoPark, UniAD, Diffuser, Diffusion Policy, DROID-SLAM). RRT\*의 증명도 훑어보기만 했습니다.
- "이해를 돕기 위해 지어낸 숫자"라고 적은 예시는 논문 값이 아니라 우리가 만든 것입니다.
- KISS-ICP와 PDM은 논문에 그림이 두 개뿐이어서 그림이 3개입니다.

## 2026-11-17 · v1.0, 첫 공개

**논문 71편 추가.** 2026년 학회 논문 해설 39편(CoRL 2, IROS 8, RSS 5, ICRA 24), arXiv 버전이 없어 abstract만 실은 ICRA 2026 논문 15편, Bible 논문 17편(SLAM 9, planning과 AI + robotics 8). 전체 목록은 이 페이지 맨 아래에 있습니다.

**살펴본 범위**

| 학회 | 출처 | 논문 수 |
|---|---|---|
| ICRA 2026 | abstract가 포함된 PaperCept 전체 프로그램 | 2,761 |
| RSS 2026 | 공식 논문 페이지, roboticsproceedings.org의 공개 PDF | 210 |
| CoRL 2026 | 공식 accepted paper 목록(제목), abstract는 arXiv | 687 |
| IROS 2026 | comment에 "IROS 2026"이라고 적힌 arXiv 논문 (공식 프로그램은 봇 차단) | 533 |

**고른 방법.** 세 가지 주제로 키워드 후보를 추린 뒤 제목과 abstract를 읽고 골랐습니다. 첫째는 robust SLAM으로, degeneracy, outlier, 동적 환경, uncertainty, 다중 센서 융합을 다룹니다. 둘째는 AI 기반 motion planning (경로 계획)으로, learned sampling, diffusion과 flow planner, RL과 IL, end-to-end driving이 여기에 들어갑니다. 셋째는 주차와 AVP입니다.

**뺀 것과 이유**

- Abstract를 읽을 수 없었던 CoRL 2026 논문 4편 (OpenReview가 자동 접근을 막고 arXiv에도 없음): MaD-PF, PLATO, TRIAD Planner, Uncertainty-Aware Neural Time Fields. 제목이 쓸 만해 보이면 OpenReview에서 직접 열어 보세요.
- arXiv에 없는 IROS 2026 논문: 공식 프로그램에 접근할 수 없었습니다.

**참고**

- iros2026.org는 내려받을 때 Windows Defender가 위험한 사이트로 표시해서 쓰지 않았습니다.
- DiffRP의 abstract는 ICRA 프로그램 자체에서 잘려 있습니다.
- 여러 해설에서 논문의 표와 본문이 서로 맞지 않는 곳, 그래프에서 읽은 숫자를 따로 밝혔습니다.
