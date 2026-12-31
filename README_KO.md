[English](README.md) · 한국어

# srf-drone-swarm — 드론 여럿, 계획 하나

**드론 여럿이 가는 길에서 부딪히지 않고 함께 난다.** 조장들이 계획 하나를 나눠 갖는다. 드론도 저마다 계획을 갖고 스스로 날아서, 무선이 잠깐 끊겨도 달라지는 것이 없다.

> 실물 드론은 아직 날려 보지 않았다. 시뮬레이터에서 48대로 시험한다: [examples/swarm](https://github.com/dooboostore-robotics/srf-examples/blob/main/examples/swarm/README_KO.md).

```mermaid
flowchart LR
  O["명령<br/>(관제 화면, 프로그램)"] -- swarm/order --> L1["조장 1"]
  L1 <-- swarm/plans --> L2["조장 2"]
  L1 -- "계획 · 누가 어디 있나" --> A["드론 1–24"]
  L2 -- "계획 · 누가 어디 있나" --> B["드론 25–48"]
  A -- "자리 · 장치" --> L1
  B -- "자리 · 장치" --> L2
```

## 들어 있는 것

| 헤더 (`srf_drone_swarm/`) | 내용 |
|---|---|
| `flight.hpp` | `Plan` (장면마다 드론 하나에 점 하나), `assign` (누가 어디로), `Flight` (어느 때의 계획), `preview` (먼저 계산으로 날려 보기) |
| `nodes/swarm_leader_node.hpp` | `SwarmLeaderNode`: 명령을 받고, 계획을 나누고, 서로 어디 있는지 알려 준다 |
| `nodes/swarm_member_node.hpp` | `SwarmMemberNode`: 계획대로 날고, 남을 피하고, 배터리가 다 되면 내려앉는다 |
| `flight_base_hardware.hpp` · `light_base_hardware.hpp` · `battery_base_hardware.hpp` | 드론 쪽에서 구현할 것: 비행 컨트롤러, 있으면 LED 모듈과 배터리 |

## 쓰기

드론에서. `MyFlight` 는 직접 만든 `FlightBaseHardware` 다: 자리와 모터가 도는지를 알려 주고 속도를 받는다.

```cpp
#include "srf_drone_swarm/nodes/swarm_member_node.hpp"

MyFlight flight;
flight.start();
srf_drone_swarm::SwarmMemberNode member(context, flight, /*light=*/nullptr, /*battery=*/nullptr, /*top_speed=*/3.0);
```

조장에서. 붙어 온 App 가운데 이름이 맞는 것이 조원이다.

```cpp
#include "srf_drone_swarm/nodes/swarm_leader_node.hpp"

srf_drone_swarm::SwarmLeaderNode leader(context, "drone.*", {1.0, 0.5, 0.1});
```

명령은 `swarm/order` 에 보내는 JSON 글이다:

```json
{"id": "first", "units": ["drone01", "drone02"], "speed": 1.5,
 "scenes": [{"points": [[0, 0, 3], [1, 0, 3]], "colors": [[1, 0, 0], [0, 0, 1]], "hold": 2}]}
```

| 열쇠 | 뜻 |
|---|---|
| `scenes[].points` | 드론마다 점 하나, m, 세계 좌표. 0.6 m 넘게 떨어져야 한다 |
| `scenes[].colors` | 안 적어도 된다, 0–1. `hold`: 머무는 시간 (초) |
| `loop` | 끝나면 처음부터 다시 |
| `keep` | 1번 드론이 1번 점으로. 없으면 조장이 고른다 |
| `freeze` | 장면 없이: 드론마다 이 말을 들은 그 자리에 선다. 소식이 끊긴 드론이 있어도 나머지는 서고, 모터가 꺼진 드론은 꺼진 채로 있다 |
| `{"pause": id}` · `{"resume": id}` | 멈추고 이어 하기 |

`swarm/check` 는 같은 명령을 받아 날리지 않고, `swarm/preview` 로 길과 가장 가까운 거리와 빠르기를 답한다.

## 왜 안전한가

- **가는 길.** 간 거리의 제곱의 합이 가장 작게 짝을 짓고, 모두 같이 떠나 같이 닿는다. 점들이 넉넉히 떨어져 있으면 곧은 길은 만나지 않는다 (CAPT: Turpin, Michael, Kumar).
- **무선이 끊기면.** 드론은 계획대로 10초를 더 간다 (`alone`). 혼자 서는 것이 오히려 위험하다: 나머지는 계속 가니까. 그래도 소식이 없으면 조장은 그 드론이 서는 바로 그때 모두를 세운다.
- **조장이 죽으면.** 조장마다 같은 계획을 갖고 있다. 드론은 srf-engine 의 [예비 서버](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/peer-network_KO.md) 로 옮겨 간다.
- **드론끼리.** 0.55 m 보다 가까우면 서로 밀어낸다.

## 한계

- **따로 내린 두 명령의 길은 엇갈릴 수 있다.** 서 있는 다른 조를 가로질러 보낼 수도 있다. 서로 밀어내지만 보장은 없다: 21 cm 까지 가까워졌고, 32 cm 인 드론에게는 부딪힌 것이다.
- 무선이 끊긴 드론에게는 `정지` 가 닿지 않는다: 10초까지 계획대로 날고, 선 드론과 부딪힐 수 있다. 다시 닿으면 그때 있는 자리에 선다.
- 땅에 있어도 모터가 돌고 있으면 (PX4 가 스스로 끄기 전), `freeze` 뒤에 GPS 높이가 흔들릴 때 조금 뜰 수 있다.
- 10초를 넘는 끊김 둘이 겹치면 서는 때가 서로 다를 수 있다.
- 드론의 크기 (반지름 0.16 m) 는 코드에 정해져 있다: `flight.hpp` 의 `kSpacing`, `swarm_member_node.cpp` 의 `kNear`.
- 조장들의 시계가 맞아야 한다 (NTP). 드론은 스스로 맞춘다.

## 빌드

srf-engine 과 srf-tf 를 이 저장소 옆에 둔다. 없으면 GitHub 에서 한 번 받는다.

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j 4
ctest --test-dir build --output-on-failure      # srf_drone_swarm_tests
```

내 프로젝트에서는 srf-engine 과 srf-tf 뒤에:

```cmake
add_subdirectory(../srf-drone-swarm srf_drone_swarm)
target_link_libraries(my_drone PRIVATE srf_drone_swarm::srf_drone_swarm)
```

[srf 가족](https://github.com/dooboostore-robotics/srf#the-srf-family)의 하나다.

## 라이선스

MIT — [LICENSE](LICENSE).
