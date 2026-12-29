// 드론은 계획을 갖고 스스로 난다: 조장이 조용해도 정해진 만큼 더 가고, 조장이 셈한 바로 그 자리에 선다
#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "srf_drone_swarm/nodes/swarm_leader_node.hpp"
#include "srf_drone_swarm/nodes/swarm_member_node.hpp"
#include "srf_engine/context.hpp"
#include "test_framework.hpp"

using namespace srf_drone_swarm;
using srf_engine::Json;
using srf_engine::msgs::String;

namespace {
double steady() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
double wall() { return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count(); }

class FakeFlight final : public FlightBaseHardware {  // 시킨 속도 그대로
 public:
  void start() override {}
  void stop() override {}
  void connect() override {}
  void disconnect() override {}
  [[nodiscard]] bool is_connected() const override { return true; }
  [[nodiscard]] std::optional<Vec3> position() const override {
    std::lock_guard<std::mutex> lock(mutex_);
    move();
    return at_;
  }
  void set_velocity(const Vec3& velocity) override {
    std::lock_guard<std::mutex> lock(mutex_);
    move(), velocity_ = velocity;
  }

 private:
  void move() const {
    const double now = steady();
    for (int i = 0; i < 3; ++i) at_[i] += velocity_[i] * (now - when_);
    when_ = now;
  }
  mutable std::mutex mutex_;
  mutable Vec3 at_{0.0, 0.0, 1.0};
  mutable double when_ = steady();
  Vec3 velocity_{};
};

struct Rig {
  srf_engine::Context context{[] { srf_engine::Context::Options options; options.name = "d1"; return options; }()};
  FakeFlight device;
  SwarmMemberNode member{context, device, nullptr, nullptr, 3.0};
  srf_engine::Node leader{context, "leader"};
  srf_engine::Publisher<String> command = leader.create_publisher<String>("swarm/command"), plans = leader.create_publisher<String>("swarm/plans", srf_engine::QOS_LATCHED);

  void tell(const Plan& plan) {
    Json list = Json::array();
    list.push(plan.to_json());
    plans.publish(String{list.dump()});
  }
  void alive(double seconds, const char* other = "") {  // 조장이 살아 있는 동안
    for (const double end = steady() + seconds; steady() < end; std::this_thread::sleep_for(std::chrono::milliseconds(50)))
      command.publish(String{R"({"leader":"l","time":)" + std::to_string(wall()) + R"(,"units":{"d1":{"p":[0,0,1],"goal":null,"led":[1,1,1]})" + other + "}}"});
  }
};
void sleep(double seconds) { std::this_thread::sleep_for(std::chrono::duration<double>(seconds)); }
double far(const Vec3& a, const Vec3& b) { return std::hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]); }

Plan flight(double alone) {
  Plan out;
  out.id = "a", out.leader = "l", out.units = {"d1", "d2"}, out.from = {{0, 0, 1}, {0, 2, 1}}, out.keep = true, out.speed = 2.0, out.alone = alone;
  out.scenes = {{{{8, 0, 1}, {8, 2, 1}}, {}, 0.0}};
  out.start = out.ordered = wall();
  return out;
}
}  // namespace

SRF_TEST(nothing_flies_before_a_plan) {
  Rig rig;
  rig.alive(0.4);
  CHECK((*rig.device.position() == Vec3{0.0, 0.0, 1.0}));
}

SRF_TEST(a_drone_without_its_leader_goes_on_and_stops_where_the_leader_expects) {
  Rig rig;
  const Plan plan = flight(1.0);
  rig.tell(plan);
  rig.alive(1.0);
  const double last = wall();
  sleep(0.8);
  CHECK(rig.member.lost());
  Flight expected(plan);
  CHECK(far(*rig.device.position(), expected.at(0, wall()).at) < 0.25);  // 아직 계획대로 간다
  sleep(1.7);
  const Vec3 stopped = *rig.device.position();
  CHECK(far(stopped, expected.at(0, last + 1.0).at) < 0.25);
  CHECK(far(stopped, {8, 0, 1}) > 0.5);  // 끝까지 가지는 않았다
  sleep(0.3);
  CHECK(far(stopped, *rig.device.position()) < 0.02);
}

SRF_TEST(a_newer_plan_wins_and_an_older_one_does_not_come_back) {
  Rig rig;
  const Plan first = flight(5.0);
  Plan second = first;
  second.id = "b", second.ordered += 0.01, second.scenes[0].points = {{0, 0, 3}, {0, 2, 3}};
  rig.tell(first), rig.tell(second);
  rig.alive(0.3);
  rig.tell(first);  // 막 켜진 조장이 옛것을 준다
  rig.alive(2.5);
  CHECK(far(*rig.device.position(), {0, 0, 3}) < 0.1);
}

SRF_TEST(a_drone_left_out_stays_where_it_is) {
  Rig rig;
  Plan plan = flight(5.0);
  rig.tell(plan);
  rig.alive(0.8);
  plan.without = {"d1"}, plan.revision = 1;
  rig.tell(plan);
  rig.alive(0.3);
  const Vec3 at = *rig.device.position();
  rig.alive(1.0);
  CHECK(far(at, *rig.device.position()) < 0.15 && at[0] < 4.0);
}

SRF_TEST(a_silent_neighbor_is_where_the_plan_puts_it) {
  Rig rig;
  Plan plan = flight(5.0);
  plan.from[1] = {0, 0.3, 1}, plan.freeze = true, plan.scenes.clear();  // 둘 다 그 자리에, 너무 가깝다
  rig.tell(plan);
  rig.alive(1.0);  // 조장은 d2 를 말하지 않는다
  CHECK((*rig.device.position())[1] < -0.02);
}

SRF_TEST(a_leader_may_be_closed_while_messages_arrive) {
  // 끄는 동안에도 드론의 소식은 계속 온다: 콜백이 지워진 멤버를 만지면 죽는다
  for (int round = 0; round < 100; ++round) {
    srf_engine::Context context;
    std::atomic<bool> stop{false};
    auto leader = std::make_unique<SwarmLeaderNode>(context, "drone.*", Vec3{1.0, 0.5, 0.1});
    std::vector<std::thread> drones;
    for (int k = 0; k < 4; ++k) drones.emplace_back([&, k] {
      srf_engine::msgs::PoseStamped pose;
      for (int i = 0; !stop; ++i) {
        pose.header.frame_id = std::to_string(k) + "_" + std::to_string(i % 500);
        context.topics().publish("swarm/pose", pose);
        context.topics().publish("swarm/home", pose);
        context.topics().publish("swarm/devices", String{R"({"light": null})"});
      }
    });
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    leader.reset();
    stop = true;
    for (auto& drone : drones) drone.join();
  }
}
