English · [한국어](README_KO.md)

# srf-drone-swarm — many drones, one plan

**Fly many drones together without collisions on the way.** Leaders share one plan. Every drone has the plan and flies it by itself, so a short radio loss changes nothing.

> No real drone has flown this. It is tested in simulation with 48 drones: [examples/swarm](https://github.com/dooboostore-robotics/srf-examples/tree/main/examples/swarm).

```mermaid
flowchart LR
  O["order<br/>(console, program)"] -- swarm/order --> L1["leader 1"]
  L1 <-- swarm/plans --> L2["leader 2"]
  L1 -- "plan · who is where" --> A["drones 1–24"]
  L2 -- "plan · who is where" --> B["drones 25–48"]
  A -- "place · devices" --> L1
  B -- "place · devices" --> L2
```

## What is inside

| Header (`srf_drone_swarm/`) | Contents |
|---|---|
| `flight.hpp` | `Plan` (scenes with one point for each drone), `assign` (who flies where), `Flight` (the plan at a moment), `preview` (fly it in calculation first) |
| `nodes/swarm_leader_node.hpp` | `SwarmLeaderNode`: takes orders, shares the plan, tells everyone where the others are |
| `nodes/swarm_member_node.hpp` | `SwarmMemberNode`: flies the plan, keeps away from the others, lands when the battery is empty |
| `flight_base_hardware.hpp` · `light_base_hardware.hpp` · `battery_base_hardware.hpp` | What your drone implements: the flight controller, and an LED module and a battery if it has them |

## Use

On the drone. `MyFlight` is your `FlightBaseHardware`: it tells the position and whether the motors run, and takes a velocity.

```cpp
#include "srf_drone_swarm/nodes/swarm_member_node.hpp"

MyFlight flight;
flight.start();
srf_drone_swarm::SwarmMemberNode member(context, flight, /*light=*/nullptr, /*battery=*/nullptr, /*top_speed=*/3.0);
```

On the leader. Apps that are connected and whose name matches are its drones.

```cpp
#include "srf_drone_swarm/nodes/swarm_leader_node.hpp"

srf_drone_swarm::SwarmLeaderNode leader(context, "drone.*", {1.0, 0.5, 0.1});
```

An order is a JSON text on `swarm/order`:

```json
{"id": "first", "units": ["drone01", "drone02"], "speed": 1.5,
 "scenes": [{"points": [[0, 0, 3], [1, 0, 3]], "colors": [[1, 0, 0], [0, 0, 1]], "hold": 2}]}
```

| Key | Meaning |
|---|---|
| `scenes[].points` | One point for each drone, m, world frame. At least 0.6 m apart |
| `scenes[].colors` | Optional, 0–1. `hold`: s to stay there |
| `loop` | Begin again after the last scene |
| `keep` | Drone 1 flies to point 1, and so on. Without it, the leader chooses |
| `freeze` | No scenes: stop where you are. Each drone stops where it hears it; silent drones do not hold up the others, and a drone whose motors are off stays off |
| `{"pause": id}` · `{"resume": id}` | Stop and go on |

`swarm/check` takes the same order, flies nothing, and answers on `swarm/preview` with the paths, the nearest distance and the speed.

## How it stays safe

- **On the way.** The leader chooses who goes where so that the sum of the squared distances is the smallest, and all leave and arrive together. Then straight paths do not meet when the points are far enough apart (CAPT: Turpin, Michael, Kumar).
- **When the radio is lost.** A drone goes on with the plan for 10 s (`alone`). Stopping alone would be the danger: the others fly on. If the leader still hears nothing, it stops everybody at the moment when that drone stops too.
- **When a leader dies.** All leaders hold the same plan. The drones move to the next one through srf-engine's [fallback servers](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/peer-network.md).
- **Between drones.** Below 0.55 m they push each other away.

## Limits

- **Two separate orders can cross**, and a group can be sent through another one that stands still. The drones push each other away, but nothing is guaranteed: they came as near as 21 cm, which is a collision for a drone of 32 cm.
- `STOP` does not reach a drone without radio: it flies its plan for up to 10 s, and can hit a drone that has stopped. If it hears again, it stops where it is then.
- A drone that stands on the ground with its motors still running (PX4 has not switched them off yet) can lift a little on `freeze` when its GPS height wavers.
- Two radio losses that both last longer than 10 s and overlap can end at different moments.
- The size of the drone (radius 0.16 m) is fixed in the code: `kSpacing` in `flight.hpp`, `kNear` in `swarm_member_node.cpp`.
- The clocks of the leaders must agree (NTP). The drones correct theirs.

## Build

Put srf-engine and srf-tf next to this repo; without them they are fetched from GitHub once.

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j 4
ctest --test-dir build --output-on-failure      # srf_drone_swarm_tests
```

In your project, after srf-engine and srf-tf:

```cmake
add_subdirectory(../srf-drone-swarm srf_drone_swarm)
target_link_libraries(my_drone PRIVATE srf_drone_swarm::srf_drone_swarm)
```

Part of the [srf family](https://github.com/dooboostore-robotics/srf#the-srf-family).

## License

MIT — see [LICENSE](LICENSE).
