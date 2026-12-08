> **TL;DR** pRRTC는 RRT-Connect를 GPU에 맞게 다시 설계한 planner입니다. 수백 개의 GPU block이 start tree와 goal tree를 동시에 키우고, 각 block 안에서는 새 edge 위의 모든 점을 한꺼번에 collision check합니다. MotionBenchMaker의 문제를 전부 풀고, 가장 빠른 CPU planner와 비교해 평균 planning 시간이 8-DoF Fetch에서 5배, 14-DoF Baxter에서 3.9배 짧습니다. 느린 경우는 더 크게 줄어서, Fetch에서 가장 오래 걸린 문제가 369 ms에서 57 ms로 내려갑니다. 실시간 시스템에 필요한 것이 바로 이런 안정성입니다.

| 한눈에 보기 | |
|---|---|
| **과제** | 로봇 팔이 충돌 없이 움직일 joint space path를 빠르게, 그리고 예측 가능한 시간 안에 찾기 |
| **입력 → 출력** | Start와 goal configuration + 장애물(기하 도형 또는 distance field) → 처음 찾은 충돌 없는 path |
| **핵심 아이디어** | GPU 병렬화를 두 수준에서 함께 씁니다. Block마다 RRT-Connect 루프를 하나씩 돌려 공유 tree 두 개를 키우고, block 안에서는 edge 위의 모든 점을 동시에 collision check합니다 |
| **실험 환경** | MotionBenchMaker의 Panda(7 DoF), Fetch(8 DoF), Baxter(14 DoF) 문제 2,900개(우리가 더한 값), RTX 4090 한 대, Panda 두 대로 한 하드웨어 시연 |
| **대표 결과** | Fetch에서 평균 2.32 ms(VAMP-RRTC는 11.93 ms), 최악 57 ms(VAMP-RRTC는 369 ms), 문제 100% 해결 |
| **코드** | 공개되어 있습니다: github.com/CoMMALab/pRRTC |

## 왜 이 논문인가

TargetTree-RRT\*를 비롯한 많은 주차 planner가 sampling-based 방식입니다. 실제 차에서 문제가 되는 것은 대개 평균 planning 시간이 아니라 분포의 꼬리입니다. 평소에는 금방 풀리던 좁은 주차 칸이 가끔 몇 배씩 오래 걸리는데, 제어 루프는 그 시간을 기다려 줄 수 없습니다.

pRRTC는 로봇 팔을 대상으로 쓴 논문이지만 바로 이 꼬리를 다룹니다. 앞에 내세운 결과는 속도 향상인데, 더 쓸모 있는 결과는 일관성입니다. Fetch 로봇에서 planning 시간의 표준편차가 가장 빠른 CPU planner보다 8.4배 작습니다. 어떤 구현 선택이 속도를 얼마나 올렸는지 보여 주는 ablation도 깔끔해서, sampling-based planner를 GPU로 옮기려는 사람에게 좋은 길잡이가 됩니다.

논문은 짧고 수식이 거의 없습니다. 대신 구현상의 결정이 여럿 나오는데, 하나하나가 GPU의 구조를 알아야 이해됩니다. 그래서 이 글은 논문보다 GPU 쪽 설명에 더 많은 분량을 씁니다.

## 먼저 알아둘 것

- **Configuration과 collision check (충돌 검사).** 로봇 팔의 상태는 관절 각도를 모은 벡터이고, 이를 configuration이라고 부릅니다. 어떤 configuration이 충돌하는지 알려면 먼저 각 링크가 공간의 어디에 있는지 계산해야 합니다. 이 계산이 **forward kinematics** (순기구학, FK)이고, 관절마다 4×4 행렬을 하나씩 연달아 곱하는 연산입니다. 그다음 링크가 장애물과 부딪히는지, 링크끼리 부딪히는지(self-collision) 검사합니다.
- **Edge 하나는 검사 여러 번입니다.** Planner는 두 configuration을 joint space의 직선으로 잇습니다. 이 edge가 유효한지 확인하려면 직선을 중간 configuration 여러 개로 자르고 하나씩 검사해야 합니다. 중간 점이 32개인 edge 하나에 FK 32번과 충돌 검사 32번이 듭니다. Collision checking이 motion planning (경로 계획)에서 가장 큰 병목인 이유입니다.
- **RRT-Connect.** RRT는 무작위 configuration을 sampling하고, tree에서 가장 가까운 node로부터 그쪽으로 최대 δ만큼 나아가는 일을 반복해 tree를 키웁니다. RRT-Connect는 start와 goal에서 tree를 하나씩, 모두 두 개 키웁니다. 한 번 확장에 성공하면 이어서 **connect** 동작을 합니다. 무언가에 부딪히거나 두 tree가 만날 때까지 반대편 tree를 향해 계속 나아가는 동작입니다. 처음 찾은 path를 그대로 돌려주므로 빠르지만 최적은 아닙니다.
- **GPU의 구조.** GPU 프로그램(kernel)은 여러 **block**으로 실행되고, block마다 여러 **thread**가 들어 있습니다. 같은 block의 thread들은 같은 물리 프로세서(**streaming multiprocessor**, SM)에서 돌면서 작고 빠른 메모리를 공유하므로 서로 맞추는 비용이 쌉니다. 다른 block끼리는 거의 소통하지 않습니다. Thread는 32개씩 **warp**라는 묶음으로 발을 맞춰 실행됩니다. 이렇게 많은 thread가 같은 코드를 서로 다른 데이터에 실행하는 방식을 **SIMT** (single instruction, multiple threads)라고 합니다. CPU에서 이에 대응하는 것이 **SIMD**인데, 코어 하나 안에서 값 몇 개만 동시에 처리합니다.
- **꼬리를 읽는 법.** Planner의 속도는 숫자 하나가 아니라 분포입니다. Q1, 중앙값, Q3는 문제의 25%, 50%, 75%가 풀리는 시간이고, 95번째 백분위와 최댓값("100%")은 느린 경우를 나타냅니다. **ECDF** 그림은 분포 전체를 그립니다. x축의 각 시간에 대해 그때까지 풀린 문제의 비율을 곡선으로 보여 줍니다. 곡선이 왼쪽에 있을수록 빠르고, 가파를수록 시간이 일정합니다.

## 문제

RRT-Connect는 넓게 트인 공간에서는 빠릅니다. 하지만 팔을 상자 안으로 넣는 경우처럼 통로가 좁으면 느려집니다. Sample을 많이 시도해야 하고, 시도할 때마다 edge 검사 비용을 치르기 때문입니다.

Edge 위의 collision check는 서로 독립이고, sample끼리도 독립입니다. 그래서 병렬 하드웨어를 쓰는 것이 자연스러운 해법이고, 지금까지 세 가지 수준에서 시도되었습니다. 논문은 기존의 병렬 planner를 이 기준으로 나눕니다.

| 수준 | 병렬로 실행하는 것 | 한계 |
|---|---|---|
| High | 서로 독립된 planner 여러 개. 각자 자기 tree를 가집니다 | Planner끼리 진행 상황을 공유하지 않습니다 |
| Mid | 같은 tree에 대한 sample-확장 iteration 여러 개 | 각 iteration의 edge 검사는 병렬화되지 않은 기본 연산 그대로입니다 |
| Low | 기본 연산, 주로 edge 위의 collision check | 한 번에 edge 하나만 시도합니다 |

가장 강한 baseline은 low 수준에 속합니다. **VAMP**는 CPU SIMD 명령으로 edge 위의 configuration 여러 개를 한 번에 검사하고, 쉬운 문제는 1 ms보다 훨씬 짧은 시간에 풉니다. 그러나 CPU는 코어 수가 적고 SIMD 폭도 좁아서 한계가 있습니다. GPU planner도 이미 있었지만(cuRobo의 RRT 계열 planner, GTMP), 이 benchmark에서는 훨씬 느리거나 일부 문제를 풀지 못합니다.

GPU에는 코어가 수천 개 있지만, 코드를 단순히 옮기기만 해서는 빨라지지 않습니다. Block 안의 빠른 메모리는 작고, thread를 동기화하는 데 시간이 들고, 메모리 계층 사이로 데이터를 옮기는 비용도 큽니다. 논문의 진단은 이렇습니다. 기존의 병렬 planner는 **한 수준만** 활용하고, 이런 하드웨어 제약에 맞춰 설계된 것이 없습니다.

## 핵심 아이디어

알고리즘을 GPU의 계층 구조에 그대로 대응시켜, 두 수준의 병렬화가 서로 방해하지 않고 동시에 돌아가게 합니다.

- **Block 수준 (mid).** GPU block마다 RRT-Connect 루프를 따로 돌립니다. 수백 개의 block이 공유된 tree 두 개를 비동기로 확장합니다.
- **Thread group 수준 (low).** Block 안에서는 edge 하나의 중간 configuration을 모두 동시에 검사합니다. Configuration 하나에 thread 네 개를 배정합니다.
- **Thread 수준 (low).** 그 thread 네 개가 FK의 4×4 행렬 연산을 나눠 맡습니다. Nearest neighbor 탐색도 thread들이 나눠서 합니다.

![Figure 1. 세 수준의 GPU 병렬화. (a) 색이 다른 GPU block들이 start tree나 goal tree에 각자 점선 node를 동시에 추가합니다. (b) Block 하나 안에서는 새 edge의 중간 configuration(세로로 늘어선 원)을 모두 한꺼번에 검사합니다. (c) Group 하나 안에서는 thread 네 개가 forward kinematics의 행렬 곱을 나눠 계산합니다. 각 패널은 "작동 방식"에서 크게 다시 보여 줍니다. (논문 그림)](fig1.jpg)

이 대응은 임의로 고른 것이 아닙니다. 서로 독립된 planning iteration은 조율할 것이 거의 없고, block이 바로 서로 거의 조율하지 않는 단위입니다. 반대로 edge 하나의 점들을 검사하는 일은 촘촘한 조율이 필요합니다. 모든 결과를 모아 "유효/무효" 하나로 만들어야 하고, 한 점이 충돌하면 나머지를 멈춰야 하기 때문입니다. Block 안의 thread가 바로 싸게 조율할 수 있는 단위입니다.

**비유.** 도로 건설 회사를 떠올려 봅시다. 예전 방식은 작업조 하나가 한 구간을 깔고 나서 그 위를 걸으며 1 m씩 구멍을 찾는 것입니다. pRRTC는 작업조 수백 개를 여러 방향으로 동시에 내보냅니다. 작업조마다 검사원이 충분히 있어서 새 구간의 모든 지점을 한순간에 살피고, 한 명이라도 구멍을 찾으면 그 구간은 바로 버립니다. 모든 작업조가 지도 한 장을 함께 쓰기 때문에, 다른 조가 완성한 도로에 이어서 지을 수 있습니다.

| | CPU RRT-Connect (VAMP 방식) | pRRTC |
|---|---|---|
| 동시에 시도하는 확장 | 1개 | Block마다 1개, 모두 수백 개 |
| 동시에 검사하는 edge 위의 점 | 몇 개 (SIMD 폭) | 전부 (예: 32개) |
| Configuration 하나의 FK | 코어 1개 | Thread 4개 |
| Nearest neighbor 탐색 | 한 번에 훑기 | Block의 모든 thread가 나눠서 훑기 |

저자들은 이를 **co-design**이라고 부릅니다. 메모리를 재사용하는 방식에 이르기까지, 모든 선택이 block을 더 많이 올릴 여유를 남기도록 되어 있습니다.

## 작동 방식

```flow
1. 시작 | Start를 tree A에, goal을 tree B에 넣습니다. Block N개를 띄우고 thread는 이때 한 번만 할당합니다.
2. Tree 선택과 sampling | Block의 lead thread가 더 작은 tree를 고르고 무작위 configuration을 뽑습니다.
3. Nearest neighbor | Block의 모든 thread가 tree를 나눠 훑고, reduction으로 가장 가까운 node를 고릅니다.
4. 확장과 검사 | Sample 쪽으로 최대 δ만큼 나아갑니다. 중간 configuration을 모두 동시에 collision check합니다.
5. Connect | Edge에 충돌이 없으면 node를 추가하고, 반대편 tree의 가장 가까운 node를 향해 계속 나아갑니다.
6. 반환 | Connect로 반대편 tree에 가장 먼저 닿은 block이 path를 돌려줍니다.
```

2단계부터 5단계까지가 모든 block이 반복하는 루프의 iteration 한 번입니다(논문의 Algorithm 1). 4단계는 논문이 `pEXTEND`라고 부르는 루틴입니다(Algorithm 2).

### 1단계: 시작

**입력**은 start configuration `c_start`, goal configuration `c_goal`, 확장 거리 δ, 장애물입니다. **출력**은 node가 하나씩 든 tree 두 개와 실행 중인 block N개입니다.

Tree `T_a`는 start에서, tree `T_b`는 goal에서 자랍니다. 둘 다 GPU의 전역 메모리에 있어서 모든 block이 읽고 쓸 수 있습니다. Kernel은 block N개로 한 번만 띄웁니다. 논문에서 가장 좋았던 설정은 N = 256입니다(결과의 block 수 실험 참고).

![Figure 1의 패널 (a). Block 수준 병렬화. 왼쪽: GPU를 block의 격자로 그렸고, block마다 자기 thread(작은 네모)가 있습니다. 오른쪽: 검은 node는 Start와 Goal에서 이미 자란 두 tree이고, 색이 있는 점선 node는 같은 색 block이 지금 시도하고 있는 확장입니다. 한 tree에 여러 block이 동시에 붙어 일합니다. (논문 그림)](fig7.jpg)

패널 (a)에서 색을 따라가 보면 됩니다. 장애물 옆의 노란 점선 node는 노란 Block 5가, goal 근처의 파란 node는 Block 6이 맡고 있습니다. Block이 9개면 planner 하나가 확장 한 번을 시도할 시간에 확장 9개를 시도합니다.

이 구조를 싸게 만드는 설계는 세 가지입니다.

- **비동기 block.** Block은 다른 block을 기다리지 않습니다. Nearest neighbor가 필요할 때 전역 tree를 읽고, 유효한 새 node가 생기면 전역 tree에 씁니다. 그래서 각 block은 자기 속도로 돌면서도 다른 block이 추가한 node의 덕을 봅니다.
- **Atomic 쓰기.** 두 block이 같은 순간에 node를 추가하려 할 수 있습니다(race condition). pRRTC는 atomic primitive, 즉 중간에 끊기지 않고 끝난다는 것을 하드웨어가 보장하는 연산을 써서 새 configuration을 안전하게 기록합니다. Block을 줄 세우는 lock은 쓰지 않습니다.
- **Lead thread 하나.** Tree 선택, sampling, 전역 tree 갱신처럼 본질적으로 순차적인 일이 몇 가지 있습니다. Block마다 정해 둔 lead thread `t1` 하나가 이 일을 맡고, 나머지 thread는 병렬 구간에만 참여합니다.

Block의 thread는 시작할 때 한 번만 할당합니다. Iteration 한 번의 작업량에 정해진 상한이 있기 때문에 가능한 일입니다(4단계). Iteration마다 thread를 할당하면 가장 안쪽 루프에 오버헤드가 붙습니다.

### 2단계: Tree 선택과 sampling

**입력**은 두 tree의 현재 크기이고, **출력**은 확장할 tree `T_s`, 반대편 tree `T_o`, 무작위 configuration `c_rand`입니다.

```
T_s = (T_a, T_b) 중 작은 쪽      T_o = 큰 쪽
c_rand = RANDOM_CONFIG()
```

말로 풀면, 항상 node가 더 적은 tree를 키웁니다. 이것이 RRT-Connect의 **balanced** 변형입니다. 이렇게 하지 않으면, 한쪽 끝이 더 어려운 문제(goal은 상자 깊숙이 있고 start는 트인 공간에 있는 경우)에서 쉬운 쪽 tree만 엄청나게 커지고 어려운 쪽은 자라지 못합니다. 논문도 start와 goal 주변의 난이도가 다를 때 balanced 방식이 더 효율적이라고 설명합니다.

Sampling에 대해 두 가지를 알아 두면 좋습니다.

- **Halton sequence.** Sample은 다차원 Halton sequence에서 나옵니다. 의사 난수보다 공간을 더 고르게 채우는 결정적인 수열입니다. 실험에서 pRRTC, VAMP-RRTC, OMPL-RRTC가 똑같은 수열을 쓰기 때문에, planning 시간의 차이는 sampling 운에서 나온 것이 아닙니다.
- **Dynamic-domain sampling.** pRRTC는 Yershova 등이 제안한 이 heuristic도 씁니다. 논문은 이름만 언급하고 pseudo-code에서는 생략했으며, 내용을 설명하지는 않습니다. 널리 알려진 아이디어는 이렇습니다. 방금 확장에 실패한 tree node는 장애물 바로 옆에 있다는 뜻이므로 그 node에 제한된 sampling 반경을 줍니다. 그러면 멀리서 그 node에 연결될 sample은 collision check를 쓰기 전에 걸러집니다. Ablation에서 이 heuristic의 효과는 1.3배입니다.

### 3단계: Nearest neighbor

**입력**은 `c_rand`와 tree `T_s`이고, **출력**은 `T_s`에서 `c_rand`에 가장 가까운 node `c_nn`입니다.

순차 탐색은 `c_rand`를 모든 node와 비교하므로 node가 T개인 tree에서 T번 비교합니다. pRRTC는 block의 thread n개로 일을 나눕니다. 각 thread가 tree에서 서로 겹치지 않는 자기 몫을 훑어 그 안의 승자를 찾습니다. 그다음 tree 모양의 병렬 reduction으로 승자들을 합칩니다. 둘씩 비교하고, 이긴 것끼리 다시 둘씩 비교해 하나가 남을 때까지 반복합니다. 논문이 제시한 비용은 다음과 같습니다.

```
순차:  T번 비교
병렬:  ⌈ T/n + log(n/2) ⌉번 비교
```

풀어 말하면 훑는 양은 thread 수만큼 나뉘고, 답을 합치는 데 log만큼의 작은 비용이 더 듭니다. 예를 두 개 들어 보겠습니다(log의 밑을 2로 보고 우리가 계산한 값).

- T = 1,024, n = 128이면 1,024/128 + log₂(64) = 8 + 6 = 14번입니다. 순차로는 1,024번입니다.
- T = 100, n = 128이면 ⌈0.78 + 6⌉ = 7번입니다. 순차로는 100번입니다. Tree가 작아도 병렬 방식이 손해가 아니라는 뜻이고, 논문이 "node 수가 적을 때도 순차 방식에 뒤지지 않는다"고 말하는 부분입니다.

왜 k-d tree가 아니라 단순히 훑는 방식일까요? 논문은 이 점을 다루지 않습니다. 우리 해석은 이렇습니다. 수백 개의 block이 동시에 고치는 tree 구조에는 lock이 필요하지만, 뒤에 덧붙이기만 하는 배열은 누구든 언제든 훑을 수 있습니다.

### 4단계: 확장과 검사 (pEXTEND)

**입력**은 `c_nn`, `c_rand`, δ이고, **출력**은 새 configuration `c_new`와 `valid` 값입니다.

시간이 가장 많이 드는 단계이고, 논문의 구현 기법도 대부분 여기에 모여 있습니다.

**Edge.** `c_new`는 `c_nn`에서 `c_rand`로 가는 직선 위, 최대 δ 떨어진 곳에 둡니다. 그다음 `c_nn`에서 `c_new`까지의 edge를 검사점 `Ncc`개로 자릅니다. `Ncc`가 collision checking 해상도입니다.

```
c_check(i) = edge를 따라 (i / Ncc) · δ만큼 간 점,   i = 1 … Ncc
valid = free(c_check(1)) AND free(c_check(2)) AND … AND free(c_check(Ncc))
```

말로 풀면, 검사점 `Ncc`개가 하나도 빠짐없이 충돌하지 않아야 edge가 유효합니다. i에 대한 루프는 "thread group들이 병렬로" 수행합니다. 즉 `Ncc`개의 점을 하나씩이 아니라 동시에 검사합니다.

관절이 두 개인 간단한 예를 들어 보겠습니다(이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다). `c_nn` = (0, 0), `c_rand` = (3, 4) rad, δ = 1이라고 합시다. 거리가 5이므로 `c_new` = (0.6, 0.8)입니다. `Ncc` = 4이면 검사점은 (0.15, 0.2), (0.3, 0.4), (0.45, 0.6), (0.6, 0.8)이고 넷을 한꺼번에 검사합니다.

(논문의 pseudo-code에서는 Algorithm 1과 Algorithm 2의 인자 순서가 서로 맞지 않습니다. 위 설명은 일반적인 RRT의 방식대로 읽은 것이고 논문 본문의 설명과도 일치합니다.)

![Figure 1의 패널 (b)와 (c). 왼쪽: thread group 수준 병렬화. 노란 점선 위의 원 네 개가 edge 하나의 중간 configuration이고, Block 5에서 원과 같은 색인 thread 네 개(한 줄)가 그 configuration 하나를 검사합니다. 오른쪽: thread 수준 병렬화. Thread 4–7이 한 group을 이루어, base에서 hand까지 관절 변환을 이어 곱하는 4×4 행렬 곱을 나눠 계산합니다. (논문 그림)](fig8.jpg)

**Configuration마다 thread 네 개.** 위 그림의 패널 (b)에서 block은 thread 16개로 그려져 있습니다. 네 줄이고, 한 줄이 검사점 하나를 맡습니다. 패널 (c)에서는 그중 한 줄(thread 4–7)이 forward kinematics를 계산합니다. FK는 관절마다 4×4 변환을 하나씩 곱하는 연산이고(`T_base→hand = T_jointN→hand × … × T_base→joint1`), 4×4 곱은 행이나 열 네 개를 독립적으로 계산할 수 있습니다. 그래서 thread 네 개가 딱 맞습니다. cuRobo의 GPU 설계를 따른 것입니다. 논문의 예로는 edge를 configuration 32개로 자르면 block 하나에 thread가 32 × 4 = 128개 필요합니다. 이런 block이 256개면 thread 약 32,768개가 동시에 일합니다(우리가 곱한 값입니다. Benchmark에서 쓴 `Ncc` 값은 논문에 나와 있지 않습니다).

**Thread를 한 번만 할당할 수 있는 이유.** 확장 길이가 δ를 넘지 않으므로 edge 하나의 검사점 수에 정해진 상한이 있습니다. 따라서 kernel을 시작하는 시점에 block의 thread 수를 알 수 있습니다.

**저장하지 않고 덮어쓰기.** FK를 계산하면 링크마다 하나씩 중간 행렬이 줄줄이 나옵니다. 다른 구현은 이를 전부 저장합니다. pRRTC는 가능한 한 중간 결과를 덮어씁니다. Baxter에서는 shared memory 사용량이 최대 7배 줄어듭니다. 이것이 중요한 이유는 shared memory가 SM마다 정해진 자원이기 때문입니다. Block 하나가 덜 쓸수록 SM 하나에서 동시에 돌릴 수 있는 block이 늘어납니다. 가장 낮은 수준에서 아낀 메모리가 중간 수준에서 block 수백 개를 가능하게 하는 것입니다. 제목의 "co-design"이 무엇인지 가장 잘 보여 주는 부분입니다.

**두 단계 구(sphere) 검사.** 로봇을 감싸는 구들을 미리 계산해 둡니다(foam이라는 도구를 씁니다). 실행 중에는 두 번에 걸쳐 검사합니다. 먼저 큰 구 몇 개로 이루어진 저해상도 모델로 FK와 충돌 검사를 해서 충돌 가능성이 있는 링크를 골라냅니다. 그 링크만 더 촘촘한 구 모델로 다시 검사합니다. 대부분의 링크는 대부분의 시간 동안 장애물에서 멀리 떨어져 있으므로, 정확도를 유지하면서 촘촘한 검사의 대부분을 건너뛸 수 있습니다.

**Early exit.** 한 점이라도 충돌하면 그 edge는 무효이고, 나머지 검사는 헛일이 됩니다. 멈추면 그만일 것 같지만, block의 모든 thread에 멈추라고 알리려면 block 전체를 동기화해야 하고 그 비용이 큽니다. 그래서 pRRTC는 warp 안에서만 결과를 맞춥니다. Warp는 하드웨어가 이미 발을 맞춰 실행하는 thread 32개이므로, 그 안에서 값 하나를 공유하는 비용은 거의 없습니다. 검사 하나에 thread 네 개를 쓰니 warp 하나가 검사점 8개를 맡습니다. 두 경우를 다르게 처리합니다.

| 검사 | 작업량 | Thread가 결과를 맞추는 방법 |
|---|---|---|
| 환경과의 충돌 | 균일합니다. 모든 검사의 작업량이 같습니다 | 같은 warp의 thread가 모두 아직 실행 중이라고 가정합니다 |
| Self-collision | 균일하지 않습니다. 링크마다 구의 개수가 다릅니다 | Single-cycle active mask로 아직 실행 중인 thread를 확인하고 그 thread끼리만 결과를 공유합니다 |

Ablation에서 early exit의 효과는 가장 작습니다(1.1배).

**장애물.** Benchmark에서는 장애물이 기하 도형 몇 개뿐입니다. 개수가 적어서 planning이 진행되는 동안 거의 내내 장애물 전체를 GPU의 하위 또는 중간 계층 메모리에 올려 두고, block의 모든 thread가 지연 없이 읽습니다. 실제 로봇에서는 distance field를 조회하는 방식으로 바꿉니다(결과 참고).

### 5단계: Connect

**입력**은 방금 `T_s`에 추가된 유효한 `c_new`이고, **출력**은 두 tree가 이어진 상태이거나 `T_s`에 node 몇 개가 더 붙은 상태입니다.

4단계가 실패하면 block은 2단계로 돌아갑니다. 성공하면 `c_new`를 `T_s`에 추가하고(atomic 쓰기), 반대편 tree까지 직선으로 가 보려고 시도합니다(Algorithm 1의 9–19행).

```
c_nno = 반대편 tree T_o에서 c_new에 가장 가까운 node
n_ext = distance(c_new, c_nno) / δ          길이 δ짜리 걸음의 수
n_ext번 반복:
    c_ext = c_new + c_nno 쪽으로 길이 δ만큼 한 걸음
    c_new, valid = pEXTEND(c_new → c_ext)
    valid이면 c_new를 T_s에 추가      아니면 중단
n_ext번 모두 성공하면 두 tree가 이어짐
```

말로 풀면, 새 node에서 반대편 tree의 가장 가까운 node를 향해 δ씩 걸어가면서 걸음마다 같은 병렬 edge 검사를 하고, 처음 충돌하는 곳에서 멈춥니다. 성공한 걸음마다 `T_s`에 node가 하나씩 남기 때문에, connect가 실패해도 tree는 반대편 쪽으로 자랍니다.

예를 들어 `c_nno`가 4δ 떨어져 있으면 block은 네 걸음을 시도합니다. 세 번째 걸음에서 무언가에 부딪히면 새 node 두 개가 `T_s`에 남고 block은 2단계로 돌아갑니다.

Pseudo-code에 대해 두 가지를 짚어 둡니다. 첫째, 13행은 걸음 벡터를 `(c_nno − c_new) / δ`로 적었는데 이 벡터의 길이는 δ가 아닙니다. 길이가 δ인 걸음은 `(c_nno − c_new) / n_ext`입니다. 우리는 줄여 쓴 표기로 읽었습니다. 둘째, 거리가 δ의 정수배가 아닐 때 어떻게 하는지는 논문에 나와 있지 않습니다.

RRT-Connect가 트인 공간에서 빠른 이유가 connect입니다. 운 좋은 확장 한 번 뒤에 긴 직선 주행이 이어지기 때문입니다. 반대로 좁은 통로에서는 한두 걸음 만에 멈추므로 쓸모가 없습니다. 이때 1단계의 수많은 block이 역할을 넘겨받습니다.

### 6단계: 반환

어떤 block이 connect의 걸음을 모두 마치면 start tree와 goal tree가 한 점에서 만나고, `PATH(T_a, T_b)`가 path를 돌려줍니다. 만난 node에서 한쪽 tree를 거슬러 start까지, 다른 쪽 tree를 따라 goal까지 이은 것입니다. Iteration 한도(`max_iters`)를 다 쓴 block은 "Failed"를 돌려줍니다.

Planner는 이 첫 path에서 멈춥니다. 논문에는 smoothing이나 최적화 단계가 없고, 나머지 block을 어떻게 멈추는지도 설명하지 않습니다.

**논문에 나온 설정과 나오지 않은 설정.**

| 항목 | 값 |
|---|---|
| CPU / GPU | AMD Ryzen Threadripper PRO 5965WX (24코어) / NVIDIA GeForce RTX 4090 |
| Block 수 | 256개가 가장 좋음. 8–640개를 시험 |
| Configuration당 thread | 4개 |
| Block당 thread | `Ncc` × 4 (예: 32 × 4 = 128) |
| Warp | Thread 32개 = 검사 8개 |
| Sampler | Halton sequence + dynamic-domain heuristic |
| δ, `Ncc`, `max_iters`, 구의 개수 | 나와 있지 않음 (δ와 해상도는 모든 planner에 "동일"하게 맞춤) |

## 예시로 따라가기

**1부. Block 하나의 iteration 한 번.** 아래 숫자는 이해를 돕기 위해 지어낸 숫자이고 논문 값이 아닙니다. 32 × 4 배치만 논문의 예입니다. 팔을 상자 안으로 넣어야 하는 문제이고, block 57은 256개 block 가운데 하나입니다.

| 단계 | Block 57이 하는 일 |
|---|---|
| 1 | Start tree에 node가 300개, goal tree에 420개 있습니다. Lead thread가 더 작은 start tree를 고르고 sample `c_rand`를 뽑습니다. |
| 2 | Thread 128개가 node 300개를 2–3개씩 나눠 훑고, 짧은 reduction을 거쳐 가장 가까운 node `c_nn`을 얻습니다. 식에 넣으면 ⌈300/128 + 6⌉ = 9번 비교이고, 순차로는 300번입니다. |
| 3 | `c_nn`에서 `c_rand` 쪽으로 최대 δ 떨어진 곳에 `c_new`를 둡니다. Edge를 configuration 32개로 자릅니다. |
| 4 | Thread 네 개짜리 group 32개가 32개 configuration의 FK와 구 검사를 동시에 수행합니다. |
| 5a | 19번 configuration이 상자 벽에 닿으면 같은 warp의 나머지 검사 7개가 이를 바로 알아채고 edge를 버립니다. 1단계로 돌아갑니다. |
| 5b | 32개 모두 충돌이 없으면 atomic 쓰기로 `c_new`를 start tree에 추가합니다. |
| 6 | Connect 차례입니다. Goal tree에서 가장 가까운 node가 4δ 떨어져 있으므로 그쪽으로 네 걸음을 시도하고, 걸음마다 4단계처럼 검사합니다. |
| 7 | 네 걸음 모두 충돌이 없으면 두 tree가 이어지고 path를 돌려줍니다. 하나라도 실패했다면 1단계부터 다시 시작합니다. |

그동안 나머지 255개 block도 서로 다른 sample로 같은 일을 합니다. 장애물이 많은 장면에서는 대부분 5a에서 끝납니다. 그래도 괜찮습니다. 7단계까지 가는 block은 하나만 있으면 됩니다. 그리고 5b까지 간 block은 node를 하나씩 남기고, 나머지 255개 block이 다음 iteration에서 그 node를 nearest neighbor로 쓸 수 있습니다.

**2부. 실제 숫자가 제어 루프에 뜻하는 것.** 아래는 논문이 보고한 8-DoF Fetch의 planning 시간이고, 문제 700개에 대한 값입니다(Table I).

| Fetch planning 시간 | VAMP-RRTC (CPU) | pRRTC |
|---|---|---|
| 25%가 이 시간 안에 끝남 (Q1) | 0.52 ms | 0.85 ms |
| 중앙값 | 1.90 ms | 1.15 ms |
| 75%가 이 시간 안에 끝남 (Q3) | 8.52 ms | 2.18 ms |
| 95번째 백분위 | 56.48 ms | 6.90 ms |
| 최악 | 368.69 ms | 56.67 ms |

로봇이 10 Hz로 replanning한다고 합시다. 그러면 한 번 계획하는 데 100 ms를 쓸 수 있습니다(이 예시를 위해 우리가 정한 값이고 논문 값이 아닙니다). CPU planner는 보통의 경우에는 문제가 없지만, 최악의 경우 369 ms가 걸려 허용 시간의 세 배를 넘습니다. pRRTC는 700개 가운데 가장 오래 걸린 문제도 57 ms에 끝납니다. 표의 첫 줄도 눈여겨볼 만합니다. 가장 쉬운 4분의 1에서는 여전히 CPU가 빠릅니다. GPU는 쉬운 문제를 더 빠르게 만들지 않습니다. 어려운 문제가 쉬운 문제와 비슷한 시간에 풀리게 합니다.

각 줄을 비율로 바꿔 보면(우리가 나눈 값) 경향이 분명합니다. Q1에서 0.6배, 중앙값에서 1.7배, Q3에서 3.9배, 95번째 백분위에서 8.2배, 최악에서 6.5배입니다. 꼬리 쪽으로 갈수록 GPU의 이득이 커집니다.

## 결과

**실험 구성.** Benchmark는 MotionBenchMaker입니다. 7-DoF Panda와 8-DoF Fetch는 각각 장면 7개에 문제가 100개씩 있습니다. 테이블 위 물건 집기, 책장과 상자 안으로 팔 넣기, 비좁은 "cage"가 포함됩니다. 14-DoF Baxter는 책장 장면 3개에 문제가 500개씩 있습니다. 모든 실험은 24코어 AMD Threadripper CPU와 NVIDIA RTX 4090을 단 데스크톱 한 대에서 수행했고, 모든 planner는 자기가 지원하는 병렬화를 전부 씁니다. Collision checking 해상도와 확장 거리는 모든 planner에 똑같이 맞췄고, pRRTC, VAMP-RRTC, OMPL-RRTC는 같은 Halton sequence로 sampling합니다. Planning 시간에는 환경을 준비하는 시간이 들어가지 않습니다. Cost는 configuration space에서 잰 path 길이입니다.

![Figure 2. MotionBenchMaker 장면. 흰색 팔이 Panda(7 DoF), 파란 로봇이 Fetch(8 DoF), 오른쪽 아래의 검붉은 로봇이 Baxter(14 DoF)입니다. 장면은 테이블, 책장, 상자, cage로 구성됩니다. (논문 그림)](fig3.jpg)

**Baseline.** OMPL-RRTC는 Open Motion Planning Library의 RRT-Connect이고, 불리하지 않도록 VAMP의 빠른 motion validation을 붙여서 빌드했습니다. VAMP-RRTC는 VAMP 자체의 SIMD RRT-Connect입니다. cuRobo와 GTMP(직선 보간 또는 Akima spline 보간)는 GPU planner입니다. cuRobo와 GTMP는 Fetch와 Baxter를 지원하지 않고, OMPL-RRTC는 VAMP보다 훨씬 느려서 두 로봇에서는 뺐습니다. 그래서 7 DoF를 넘으면 pRRTC와 VAMP-RRTC만 비교합니다.

**Panda (7 DoF): planning 시간 (ms)**

| Planner | 평균 | Q1 / 중앙값 / Q3 | 95% / 최악 |
|---|---|---|---|
| cuRobo (GPU) | 62.63 | 25.92 / 30.08 / 34.38 | 281.63 / 1537.75 |
| OMPL-RRTC (CPU) | 2.54 | 1.11 / 1.13 / 1.17 | 6.42 / 257.99 |
| GTMP Akima (GPU) | 0.34 | 0.29 / 0.34 / 0.52 | — / — |
| GTMP Straight (GPU) | 0.35 | 0.30 / 0.33 / 0.43 | — / — |
| VAMP-RRTC (CPU) | **0.17** | **0.03 / 0.06 / 0.13** | 0.81 / 3.08 |
| **pRRTC** (GPU) | 0.49 | 0.42 / 0.48 / 0.53 | **0.65 / 2.32** |

**Panda (7 DoF): path cost와 성공률**

| Planner | 평균 cost | Q1 / 중앙값 / Q3 / 95% | 푼 비율 |
|---|---|---|---|
| cuRobo | 7.52 | **5.45** / 6.89 / 8.96 / 14.09 | 100% |
| OMPL-RRTC | 9.87 | 6.36 / 8.98 / 11.87 / 18.48 | 100% |
| GTMP Akima | 7.71 | 6.41 / 8.35 / 10.90 / — | 79.11% |
| GTMP Straight | 10.29 | 9.22 / 10.07 / 12.12 / — | 89.41% |
| VAMP-RRTC | 8.05 | 5.80 / 7.04 / 9.46 / 14.84 | 100% |
| **pRRTC** | **6.46** | 5.50 / **6.23 / 7.17 / 9.17** | 100% |

![Figure 3의 패널 (a). Panda, 모든 planner. 위: 주어진 planning 시간(log 축) 안에 푼 문제의 비율. 아래: 주어진 path cost 이하로 푼 문제의 비율. 주황 VAMP-RRTC는 가장 먼저(10 마이크로초) 시작하지만 다 푸는 데 수 ms가 걸립니다. 청록 pRRTC는 0.5 ms 부근에서 거의 수직으로 올라가 100%에 가장 먼저 도달합니다. GTMP 곡선 두 개는 79%와 89%에서 멈춥니다. Cost 그림에서는 pRRTC가 가장 왼쪽입니다. (논문 그림)](fig9.jpg)

이 그림의 위쪽 그래프에서는 곡선의 위치뿐 아니라 모양도 봐야 합니다. VAMP의 주황 곡선은 100배 범위에 걸쳐 완만하게 올라갑니다. 문제에 따라 시간이 크게 달라진다는 뜻입니다. pRRTC의 청록 곡선은 수직선에 가깝습니다. 어떤 장면이든 Panda 문제는 거의 다 0.5 ms 안팎에 풀립니다.

**Fetch (8 DoF)와 Baxter (14 DoF): planning 시간 (ms)**

| 로봇, planner | 평균 | Q1 / 중앙값 / Q3 | 95% / 최악 |
|---|---|---|---|
| Fetch, VAMP-RRTC | 11.93 | **0.52** / 1.90 / 8.52 | 56.48 / 368.69 |
| Fetch, **pRRTC** | **2.32** | 0.85 / **1.15 / 2.18** | **6.90 / 56.67** |
| Baxter, VAMP-RRTC | 18.53 | 4.47 / 8.67 / 18.25 | 66.53 / 398.39 |
| Baxter, **pRRTC** | **4.82** | **2.44 / 3.23 / 4.59** | **12.49 / 95.46** |

**Fetch와 Baxter: path cost** (두 planner 모두 100% 해결)

| 로봇, planner | 평균 cost | Q1 / 중앙값 / Q3 / 95% |
|---|---|---|
| Fetch, VAMP-RRTC | 21.34 | 16.20 / 20.49 / 25.19 / 34.54 |
| Fetch, **pRRTC** | **15.26** | **11.28 / 13.88 / 18.00 / 25.82** |
| Baxter, VAMP-RRTC | 19.47 | 14.44 / 18.05 / 23.32 / 32.75 |
| Baxter, **pRRTC** | **13.12** | **10.00 / 12.12 / 15.22 / 21.57** |

![Figure 3의 패널 (b). 세 로봇에서 pRRTC(청록)와 VAMP-RRTC(주황)를 비교합니다. 점선이 Panda, 일점쇄선이 Fetch, 실선이 Baxter입니다. 위: planning 시간. Panda에서는 주황이 청록보다 왼쪽에 있고, Fetch에서는 두 곡선이 문제의 35–40% 부근에서 교차하며(그림에서 읽은 값), Baxter에서는 거의 전 구간에서 청록이 왼쪽입니다. 아래: path cost. 세 로봇 모두 청록이 주황보다 왼쪽입니다. (논문 그림)](fig10.jpg)

이 숫자들은 이렇게 읽습니다.

- **쉬운 7-DoF 문제에서는 평균적으로 여전히 CPU가 이깁니다.** VAMP가 pRRTC보다 약 3배 빠릅니다(0.17 ms 대 0.49 ms). GTMP도 1.4배 빠르지만 문제의 11–21%를 풀지 못합니다. pRRTC는 가장 빨리 끝난 4분의 1조차 0.42 ms가 걸립니다. 우리 해석으로는 약 0.4 ms라는 바닥이 GPU에서 작업을 시작하는 데 드는 고정 비용입니다.
- **Panda에서 최악의 경우는 pRRTC가 가장 좋습니다**(2.32 ms). 평균으로는 cuRobo보다 128배, OMPL-RRTC보다 5배 빠릅니다.
- **문제가 어려울수록 이득이 커집니다.** VAMP 대비 평균 속도 향상은 Fetch에서 5배, Baxter에서 3.9배이고, Baxter에서는 문제의 93%에서 pRRTC가 더 빠릅니다. Fetch의 cage 장면에서는 10배입니다. 위 그림의 교차점도 로봇이 어려워질수록 아래로 내려갑니다. VAMP가 이기는 구간은 Panda에서는 거의 전부, Fetch에서는 가장 쉬운 3분의 1 정도, Baxter에서는 거의 없습니다(그림에서 읽은 것).
- **평균보다 꼬리가 더 많이 줄어듭니다.** Fetch에서 95번째 백분위는 약 8배, 최악의 경우는 약 6.5배 줄었습니다(표의 값을 우리가 나눈 것). Baxter에서는 같은 비율이 약 5.3배와 4.2배입니다. 논문은 Fetch에서 planning 시간의 표준편차가 8.4배 작아졌다고 보고합니다.
- **처음 찾은 path가 더 짧습니다.** Fetch에서 평균 cost가 VAMP보다 1.4배 낮고 편차도 1.3배 작습니다. Baxter에서는 약 1.5배, Panda에서는 약 1.25배 낮습니다(우리가 나눈 값). 논문은 mid 수준 병렬화 덕분이라고 설명합니다. 여러 확장을 동시에 시도하면 공간을 더 빨리 탐색하고 더 좋은 path를 찾는다는 것입니다.
- **cuRobo의 시간은 같은 조건의 RRT-Connect 시간이 아닙니다.** 표는 cuRobo를 planner로서 비교하지만 cuRobo는 구성이 다른 파이프라인이고, GTMP와 마찬가지로 자체 기본 sampler를 씁니다. 표에서 가장 공정한 비교는 sampler, 해상도, 확장 거리를 모두 맞춘 pRRTC, VAMP-RRTC, OMPL-RRTC 사이의 비교입니다.

![Figure 4. Fetch의 장면별 planning 시간(위, log 축)과 path cost(아래). 왼쪽이 쉬운 장면, 오른쪽이 어려운 장면입니다. 초록이 pRRTC, 주황이 VAMP-RRTC입니다. 테이블 장면 두 개에서는 주황이 더 낮고, Box에서는 두 중앙값이 비슷합니다. 책장 장면부터는 초록이 더 낮고 상자 길이도 훨씬 짧은데, 편차가 작다는 뜻입니다. (논문 그림)](fig2.jpg)

Figure 4는 Fetch 결과를 장면별로 나눠 본 것입니다. 상자는 Q1에서 Q3까지이고 안쪽 선이 중앙값입니다. 초록 중앙값은 가장 쉬운 장면부터 cage까지 대략 0.7 ms에서 3 ms 사이에 머물고(그림에서 읽은 값), 초록 상자는 얇습니다. 주황 상자는 장면이 비좁아질수록 위로 올라가고 길어집니다. Cost 그래프에서는 일곱 장면 모두 초록이 더 낮습니다. pRRTC가 더 느린 쉬운 장면에서도 그렇습니다.

**Baxter ablation: 어떤 장치가 얼마나 기여하는가**

| 설계 선택 | 평균 속도 향상 |
|---|---|
| Edge 위의 점을 하나씩이 아니라 병렬로 검사 | 9.4배 |
| VAMP의 CPU 루틴 대신 GPU 전용 FK와 collision kernel | 3.3배 |
| Configuration마다 thread 1개 대신 4개 | 1.8배 |
| Dynamic-domain sampling | 1.3배 |
| 첫 충돌에서 early exit | 1.1배 |
| 전부 합쳤을 때, 단순하게 병렬화한 RRT-Connect 대비 | 41배 |

![Figure 5. 14-DoF Baxter에서의 ablation. 각 곡선은 주어진 planning 시간(log 축) 안에 푼 문제의 비율이고, 왼쪽에 있을수록 빠릅니다. 가장 왼쪽의 청록 곡선이 전체 planner입니다. 왼쪽부터 차례로 early exit 없음, dynamic domain 없음, single-thread CC, VAMP의 CC 루틴, sequential CC이고, 맨 오른쪽이 단순하게 병렬화한 RRT-Connect입니다. (논문 그림)](fig4.jpg)

Figure 5에서 곡선은 왼쪽부터 차례로 표의 선택을 하나씩 뺀 것이고, 효과가 작은 것부터 큰 것 순서입니다. 가장 왼쪽 곡선 세 개는 거의 겹칩니다. Early exit과 dynamic-domain sampling은 다듬는 수준의 개선이라는 뜻입니다. 크게 벌어지는 것은 collision checking에 관한 선택 세 가지입니다. 그림에서 읽은 중앙값은 전체 planner가 대략 3 ms, configuration당 thread 하나일 때 6 ms, VAMP 루틴일 때 13 ms, 순차 검사일 때 35 ms, 단순 병렬 baseline이 170 ms입니다.

**Block은 몇 개가 좋을까요?** Block 수를 8개에서 256개로 늘리면 planning 시간이 줄어들고, 256개는 8개보다 14배 빠릅니다. 256개를 넘으면 GPU가 포화되고 block을 관리하는 오버헤드 때문에 다시 느려집니다.

![Figure 6. Baxter에서 block 수의 영향. 노란 곡선(8 block)이 오른쪽으로 멀리 떨어져 있습니다. 256 block(파랑)이 가장 왼쪽이고 512 block(주황)이 그에 가깝습니다. 640 block(청록)은 뚜렷하게 오른쪽에 있고, 중앙값과 90% 사이에서 가장 많이 뒤처집니다. (논문 그림)](fig5.jpg)

Figure 6은 mid 수준 병렬화의 효과만 따로 보여 줍니다. 8개에서 64개로 늘리면 곡선이 크게 움직이고, 64개에서 128개, 256개로 갈수록 움직이는 폭이 줄어듭니다. 640 block 곡선이 시사하는 바가 큽니다. 128 block보다 나을 것이 없고, 어려운 절반의 문제에서 가장 크게 손해를 봅니다. GPU가 한 번에 돌릴 수 있는 것보다 block이 많으면 기다리는 시간만 늘어납니다.

**실제 로봇.** 7-DoF Franka Panda 팔 두 개로 14-DoF 시스템을 구성했습니다. 위쪽에 단 RealSense 카메라가 90 fps로 depth 영상을 보내고, nvblox가 이를 계속 통합해 **ESDF**를 만듭니다. ESDF는 가장 가까운 장애물까지의 거리를 저장한 격자이고, collision check는 기하 도형 대신 이 격자를 조회합니다. 두 팔이 좌우로 오가는 동안 그 경로에 폼 막대(pool noodle)를 밀어 넣습니다. 인식과 planning을 합친 파이프라인은 7.7 Hz로 돕니다.

![Figure 7. 영상의 여러 프레임을 겹친 사진. Panda 팔 두 개가 폼 막대(아래쪽의 회색 원통)를 피하도록 움직임을 바꿉니다. (논문 그림)](fig6.jpg)

## 한계

- **기하학적 planning만 다룹니다.** Edge는 joint space의 직선입니다. Steering function, nonholonomic 제약, dynamics는 없습니다.
- **Asymptotically optimal하지 않습니다.** 처음 찾은 path를 돌려주고 끝납니다. 최적화하는 planner로 바꾸는 일은 향후 과제로 남겨 두었습니다.
- **데스크톱 GPU 한 대뿐입니다.** 모든 시간은 RTX 4090에서 쟀고 환경 준비 시간은 뺐습니다. Embedded GPU에서 잰 값은 없고, GPU 메모리나 전력에 대한 수치도 없습니다.
- **7 DoF를 넘으면 baseline이 하나입니다.** cuRobo와 GTMP가 Fetch와 Baxter를 지원하지 않아서, 두 로봇에서는 VAMP하고만 비교합니다.
- **하드웨어 실험은 시연 수준입니다.** 파이프라인 주기(7.7 Hz) 하나만 보고하고, 성공률이나 인식과 planning 각각의 지연 시간은 없습니다.
- **일관성 수치가 두 가지입니다.** 초록은 전체 문제에서 표준편차가 5.4배 줄었다고 하고, Fetch 절은 8.4배라고 합니다. 표준편차 값 자체는 표에 없습니다.
- **핵심 파라미터가 적혀 있지 않습니다.** 확장 거리 δ, collision checking 해상도 `Ncc`, Table I에 쓴 block 수, iteration 한도, collision sphere 개수가 논문에 없습니다. 공개된 코드에는 있을 것으로 보입니다.
- **Ablation의 이득은 서로 독립이 아닙니다.** 개별 배수 다섯 개를 곱하면 약 80배인데(우리가 계산한 값) 논문이 보고한 전체 이득은 41배입니다. 각 배수를 어떻게 쟀는지 논문에 설명이 없으므로, 개별 수치는 "이것 하나만 빼면 이 정도 손해"로 읽어야 합니다.
- **Pseudo-code의 세부.** Connect 루프의 걸음 벡터, `INTERPOLATE`와 `pEXTEND`의 인자 순서가 적힌 그대로는 서로 맞지 않습니다. 한 block이 path를 찾은 뒤 나머지 block을 어떻게 멈추는지도 설명이 없습니다.

## 궁금할 만한 질문

**Q. 독립된 RRT-Connect planner 256개를 돌리고 가장 먼저 끝난 것을 쓰면 안 되나요?**
그것이 논문 분류에서 말하는 "high 수준" 병렬화이고, 약점은 planner끼리 진행 상황을 공유하지 않는다는 점입니다. pRRTC에서는 모든 block이 같은 tree 두 개를 키웁니다. 그래서 한 block이 좁은 통로 안에 어렵게 놓은 node를 다른 모든 block이 곧바로 nearest neighbor로 쓸 수 있습니다. 두 방식을 직접 비교한 실험은 논문에 없습니다. Block 수 실험(8개에서 256개로 늘리면 14배)이 공유 tree 위에서 block을 늘리는 효과를 보여 줄 뿐입니다.

**Q. 병렬화를 하면 빨라지는 것은 알겠는데, path는 왜 더 짧아지나요?**
논문의 설명은 여러 확장을 동시에 시도하면 configuration space를 더 빨리 탐색하고, 그래서 더 좋은 path를 찾는다는 것입니다. 우리가 이해한 원리는 이렇습니다. 수백 개의 block이 node를 추가하므로 두 tree가 연결되는 시점에 tree가 더 촘촘하고 고르게 퍼져 있습니다. 그러면 연결되는 가지가, 성긴 tree 하나에서 운 좋게 처음 닿은 가지보다 더 곧습니다. 이 효과는 세 로봇에서 모두 나타납니다(평균 cost가 1.25–1.5배 낮음, 우리가 나눈 값). 다만 planner는 여전히 아무 최적화도 하지 않습니다.

**Q. 두 block이 같은 tree에 동시에 쓰는데 안전한가요?**
쓰기에는 atomic primitive를 사용하므로 두 block이 동시에 node를 추가해도 tree가 깨지지 않습니다. 일어날 수 있는 일은 이렇습니다. 어떤 block이 nearest neighbor를 찾은 직후에 다른 block이 더 가까운 node를 추가하면, 그 block은 조금 덜 좋은 node에서 확장합니다. 논문은 이 점을 다루지 않습니다. 우리 해석으로는 문제가 되지 않습니다. RRT는 정확한 nearest neighbor가 아니어도 진행되고, 다음 iteration에서는 새 node가 보이기 때문입니다.

**Q. 쉬운 Panda 문제에서는 왜 pRRTC가 VAMP보다 느린가요?**
Panda에서 VAMP의 Q1은 0.03 ms인데 pRRTC의 Q1은 0.42 ms이고, pRRTC의 95번째 백분위는 0.65 ms에 불과합니다. 문제와 상관없이 시간이 거의 일정하다는 것은 GPU에서 실행하는 데 드는 고정 비용이 있다는 뜻으로 보입니다(우리의 해석입니다. 논문은 평균이 3배 느리다고만 보고합니다). CPU가 수십 마이크로초에 푸는 문제에서는 병렬화로 줄일 것이 남아 있지 않습니다.

**Q. 속도 향상은 실제로 어디에서 나오나요?**
대부분 collision checking에서 나옵니다. Ablation에서 edge 위의 점을 병렬로 검사하는 것이 9.4배, GPU 전용 FK와 collision kernel이 3.3배, configuration당 thread 네 개가 1.8배입니다. 여기에 block 수가 8개에서 256개 사이에서 14배를 더합니다. Sampling 기법과 early exit의 효과는 작습니다(1.3배와 1.1배).

**Q. 직접 돌려 보려면 무엇이 필요한가요?**
NVIDIA GPU(코드가 block, warp, SM 같은 CUDA 개념을 씁니다), 공개된 planner, 로봇을 구로 근사한 모델(저자들은 foam으로 만듭니다), 그리고 기하 도형이나 nvblox ESDF로 표현한 장애물이 필요합니다. Block 수는 GPU에 맞게 조정해야 합니다. RTX 4090에서는 256개가 가장 좋았고 더 늘리면 오히려 느려졌습니다.

## 실전 관점

**주차 스택에서의 위치.** Sampling-based 주차 planner를 대체하는 것이 아니라 그 안쪽 루프에 들어갈 기술입니다. SE(2)에서 움직이는 차는 FK가 간단해서(차 외곽을 회전하고 옮기면 끝) thread 네 개로 FK를 나누는 기법은 얻을 것이 없습니다. 차에서 비싼 부분은 edge입니다. Reeds-Shepp 곡선이나 continuous-curvature 곡선을 pose 여러 개로 나누고, pose마다 차 외곽을 지도와 비교해야 합니다. 이 작업이 바로 thread group 패턴이고, ablation에서 단일 항목으로는 가장 큰 이득(9.4배)을 낸 부분입니다. 원 서너 개로 근사한 차 외곽을 ESDF나 occupancy grid와 비교하는 검사는 GPU에 잘 맞고, 논문도 ESDF 방식을 이미 하드웨어에서 돌렸습니다. 좁은 주차 칸에서는 block 수준이 중요합니다. 확장이 대부분 거절되는 상황에서 수백 개를 동시에 시도한 것이 cage 장면의 시간 분포를 좁힌 이유이기 때문입니다. 최악의 경우에도 시간이 제한된다는 성질은 LA3T\*(T-ASE 2025) 같은 좁은 환경용 planner가 추구하는 것이기도 합니다.

**실제 차에서 문제가 될 부분.**

- **정확한 연결.** RRT-Connect는 두 tree를 오차 없이 이어야 합니다. Reeds-Shepp 곡선으로는 가능합니다. TargetTree-RRT\*가 쓰는 continuous-curvature 연결은 더 어렵고, 길이가 고정된 δ 안에 들어오지도 않습니다. 그러면 "thread를 한 번만 할당한다"는 가정이 성립하지 않습니다.
- **최적성과 rewiring.** 이런 주차 planner는 대개 RRT\* 계열의 anytime planner입니다. Rewiring을 하려면 tree의 상태가 일관되게 보여야 하는데, 여러 block이 비동기로 동시에 쓰면 그 전제가 무너집니다. pRRTC 자체도 첫 path에서 멈춥니다.
- **하드웨어.** 인식과 함께 돌려도 여유가 남는 CUDA GPU가 있어야 이득을 봅니다. RTX 4090에서 잰 숫자로는 차량용 컴퓨터에서의 성능을 알 수 없습니다. 넓은 주차장의 쉬운 문제는 Panda에서처럼 오히려 느려질 것입니다.

**일주일 안에 해 볼 실험.** 코드가 공개되어 있습니다. 로봇 팔을 차로 바꿉니다. 상태는 (x, y, θ), 차 외곽은 원 몇 개, 장애물은 실제 주차장 지도를 거리 격자로 바꾼 것을 씁니다. 처음에는 (x, y, θ)의 직선 보간을 그대로 둡니다. 차가 실제로 따라갈 수는 없지만 순수한 속도를 잴 수 있습니다. 그다음 sample pose 수를 고정한 Reeds-Shepp edge로 바꿉니다. 좁은 주차 칸 장면에서 평균, 95번째 백분위, 최악 시간을 기존 CPU planner와 비교합니다. Table I과 같은 항목입니다.

**논문 아이디어.** pRRTC의 모든 block은 같은 균일 sampler에서 sample을 뽑습니다. Learned sampling 연구를 여기에 얹을 수 있습니다. 학습한 committed trajectory distribution과 양방향 learned sampler를 block마다 다르게 배정하는 것입니다. 일부 block은 학습한 start 쪽 분포에서, 일부는 goal 쪽 분포에서 뽑고, 나머지는 안전장치로 균일하게 뽑습니다. "Tree별 learned sampler를 쓰는 nonholonomic 주차용 GPU 병렬 양방향 planning"을 이 논문의 꼬리 지표로 평가하는 연구는 이 논문이 남겨 둔 빈자리입니다.

## 용어 정리

- **RRT-Connect**: start와 goal에서 tree를 하나씩 키우면서 둘을 이으려고 시도하는 양방향 RRT.
- **Forward kinematics (FK)**: 관절 각도로부터 각 링크가 공간의 어디에 있는지 계산하는 것. 4×4 행렬을 연달아 곱합니다.
- **SIMT**: single instruction, multiple threads. 많은 GPU thread가 같은 코드를 서로 다른 데이터에 실행하는 방식.
- **Block / warp**: block은 빠른 메모리를 공유하는 GPU thread 묶음, warp는 발을 맞춰 실행되는 thread 32개.
- **Streaming multiprocessor (SM)**: GPU의 물리적인 처리 단위. SM의 shared memory가 동시에 돌릴 수 있는 block 수를 제한합니다.
- **Atomic operation**: 중간에 끊기지 않는 메모리 연산. 여러 block이 공유 tree에 안전하게 쓰는 데 사용합니다.
- **Dynamic-domain sampling**: 장애물 근처 node 주변의 sampling 범위를 제한하는 heuristic.
- **ESDF**: Euclidean signed distance field. 가장 가까운 장애물까지의 거리를 저장한 격자.
