#pragma once
// 드론의 비행 컨트롤러가 앉는 자리: 진짜 드론은 드라이버가, 시뮬레이터는 simulator/hardwares/simulated_flight_hardware.hpp 가 구현한다
#include <optional>

#include "srf_drone_swarm/flight.hpp"
#include "srf_engine/hardware/hardware.hpp"

namespace srf_drone_swarm {

class FlightBaseHardware : public srf_engine::hardware::Hardware {
 public:
  [[nodiscard]] virtual std::optional<Vec3> position() const = 0;  // m, 떼가 같이 쓰는 세계 좌표 (x 동 · y 북 · z 위). 없음 = 아직 · 이제 모른다
  [[nodiscard]] virtual bool flying() const = 0;  // 모터가 돈다. 아니면 정지한 드론에게 아무 속도도 시키지 않는다: 시동이 걸리지 않게
  virtual void set_velocity(const Vec3& velocity) = 0;  // m/s, 세계 좌표. 계속 불러야 한다: 끊기면 그 자리에 선다
};

}  // namespace srf_drone_swarm
