#pragma once
#include <atomic>
#include <map>
#include <mutex>
#include <optional>
#include <string>

#include "srf_drone_swarm/hardware/battery_base_hardware.hpp"
#include "srf_drone_swarm/hardware/flight_base_hardware.hpp"
#include "srf_drone_swarm/hardware/light_base_hardware.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_tf/tf_topics.hpp"

namespace srf_drone_swarm {

// 드론: 조장이 나눠 준 계획을 갖고 스스로 날고, 둘레의 드론은 스스로 피한다.
//   받는 것 swarm/plans (계획), swarm/command (조장이 살아 있다 · 남들이 지금 있는 자리) — swarm_leader_node.hpp
//   내는 것 swarm/pose (PoseStamped), swarm/home (처음 자리, latched), swarm/devices (String JSON) {light: LED 모듈에서 읽은 색, battery: 0 ~ 1, voltage} — null = 모른다
//          tf (map → base_footprint = 바닥에 내린 자리 → base_link = 높이): viz 의 2D · 3D 지도가 드론을 그리게
//   배터리가 5 % 아래면 조장의 말을 듣지 않고 그 자리에 내려앉는다 (떨어지는 것보다 낫다)
//   첫 계획을 받기 전에는 날지 않는다. 정지는 모터가 도는 드론만 세운다: 들은 그 자리에. 꺼진 드론에게는 속도를 시키지 않는다
//   조장의 말이 끊기면 계획대로 Plan::alone 초를 더 가고, 그래도 없으면 그 자리에 떠서 빨간 불을 켜고 기다린다. 그동안 남들도 계획대로 간다고 보고 피한다 — 새 조장에게 붙는 것은 네트워크가 한다 (app.yaml 의 fallback)
class SwarmMemberNode final : public srf_engine::Node {
 public:
  SwarmMemberNode(srf_engine::Context& context, FlightBaseHardware& flight, LightBaseHardware* light, BatteryBaseHardware* battery, double top_speed);
  ~SwarmMemberNode() override { shutdown(); }  // 타이머·구독 콜백이 멤버를 만지기 전에 멈춘다
  [[nodiscard]] bool lost() const { return lost_; }                // 조장의 말이 없다
  [[nodiscard]] std::string leader() const;                        // 마지막으로 나를 부른 조장
  [[nodiscard]] double error() const { return error_; }            // m: 갈 자리까지

 private:
  void command(const srf_engine::msgs::String& text);
  void plans(const srf_engine::msgs::String& text);
  [[nodiscard]] double leader_time(double now);  // 조장의 벽시계
  void tick();

  FlightBaseHardware& flight_;
  LightBaseHardware* light_;
  BatteryBaseHardware* battery_;
  int ticks_ = 0;
  srf_tf::TransformBroadcaster tf_{*this};
  double top_speed_;
  std::optional<Vec3> goal_, home_;  // 갈 자리 (없으면 아직 날지 않는다), 켤 때의 자리
  Vec3 landed_from_{};
  bool landing_ = false;  // 배터리가 다 됐다
  std::optional<Flight> flight_plan_;
  std::size_t place_ = 0;  // 그 계획에서 내 순번
  bool left_out_ = false;  // 정지, 또는 나를 빼고 이어 한다: 그 자리에
  bool hold_ = false;      // 그 말을 막 들었다: 다음에 아는 자리가 설 자리다
  std::optional<Vec3> color_;  // 조장의 색: 계획에 색이 없을 때
  double heard_ = 0.0, ticked_ = 0.0, clock_offset_ = 0.0, clock_when_ = 0.0;  // 단조 시계
  struct Other {
    Vec3 at{};
    double when = 0.0;
  };
  std::map<std::string, Other> others_;
  mutable std::mutex mutex_;  // leader_ 만: 밖에서 읽는다
  std::string leader_;
  std::atomic<bool> lost_{true};
  std::atomic<double> error_{0.0};
  srf_engine::Subscription<srf_engine::msgs::String> subscription_, plans_subscription_;
  srf_engine::Publisher<srf_engine::msgs::PoseStamped> publisher_, home_publisher_;
  srf_engine::Publisher<srf_engine::msgs::String> devices_publisher_;
  srf_engine::Timer timer_;
};

}  // namespace srf_drone_swarm
