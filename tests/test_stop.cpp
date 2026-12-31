// 하나가 끊긴 채 모두 정지: 나머지는 바로 서고, 끊긴 드론은 돌아온 그 자리에 선다. 진짜 노드로: 조장 둘, 드론 셋, 저마다 자기 App
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <mutex>
#include <string>
#include <thread>

#include "fake_flight.hpp"
#include "srf_drone_swarm/nodes/swarm_leader_node.hpp"
#include "srf_drone_swarm/nodes/swarm_member_node.hpp"
#include "srf_engine/context.hpp"
#include "test_framework.hpp"
#include "test_link.hpp"

using namespace srf_drone_swarm;
using srf_engine::Json;
using srf_engine::msgs::String;

namespace {
void sleep(double seconds) { std::this_thread::sleep_for(std::chrono::duration<double>(seconds)); }
double far(const Vec3& a, const Vec3& b) { return std::hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]); }

srf_engine::Context::Options app(const std::string& name, std::uint16_t server) {
  srf_engine::Context::Options out;
  out.name = out.network.name = name, out.executor_threads = 2;
  out.network.security = false, out.network.announce = false, out.network.host = "127.0.0.1";
  if (server != 0) out.network.add_server("127.0.0.1", server);
  return out;
}

struct Leader {
  srf_engine::Context context;
  SwarmLeaderNode node{context, "d.*", Vec3{1.0, 0.5, 0.1}};
  srf_engine::Node screen{context, "screen"};
  srf_engine::Publisher<String> orders = screen.create_publisher<String>("swarm/order", srf_engine::QOS_KEEP_ALL);
  explicit Leader(const std::string& name, std::uint16_t server = 0) : context(app(name, server)) {}
  std::uint16_t port() { return context.peer_network()->port(); }
};

struct Drone {
  srf_engine::Context context;
  FakeFlight device;
  SwarmMemberNode member{context, device, nullptr, nullptr, 3.0};
  Drone(const std::string& name, std::uint16_t server, const Vec3& at) : context(app(name, server)), device(at) {}
  Vec3 at() const { return *device.position(); }
};

class Plans {  // 그 조장이 마지막으로 낸 계획들
 public:
  explicit Plans(srf_engine::Node& node) : subscription_(node.subscribe<String>("swarm/plans", [this](const String& text) {
    if (srf_engine::net::message_origin().remote()) return;
    std::lock_guard<std::mutex> lock(mutex_);
    last_ = text.data;
  }, srf_engine::QOS_LATCHED)) {}
  std::string last() { std::lock_guard<std::mutex> lock(mutex_); return last_; }

 private:
  std::mutex mutex_;
  std::string last_;
  srf_engine::Subscription<String> subscription_;
};

const String fly{R"({"id":"fly","units":["d1","d2","d3"],"keep":true,"speed":2,"scenes":[{"points":[[20,0,2],[20,2,2],[20,4,2]]}]})"};
const String halt{R"({"id":"stop","units":["d1","d2","d3"],"freeze":true})"};
}  // namespace

SRF_TEST(a_stop_holds_the_others_when_one_drone_is_silent) {
  Leader one("l1"), two("l2", one.port());
  Plans plans_one(one.screen), plans_two(two.screen);
  SlowLink link(one.port(), 1'000'000'000);
  Drone d1("d1", one.port(), {0, 0, 0}), d2("d2", link.port, {0, 2, 0}), d3("d3", two.port(), {0, 4, 0});
  srf_engine::Context lost(app("d4", one.port()));  // 처음부터 제 자리를 모르는 드론
  srf_engine::Node lost_node(lost, "lost");
  auto lost_pose = lost_node.create_publisher<srf_engine::msgs::PoseStamped>("swarm/pose");
  sleep(1.5);
  srf_engine::msgs::PoseStamped nowhere;
  nowhere.header = {1e12, "world"}, nowhere.pose.position.x = std::numeric_limits<double>::quiet_NaN();
  lost_pose.publish(nowhere);

  one.orders.publish(fly), two.orders.publish(fly);
  sleep(3.0);
  CHECK(d1.at()[0] > 0.5 && d2.at()[0] > 0.5 && d3.at()[0] > 0.5);
  link.hold = true;
  sleep(2.5);

  const String stop{R"({"id":"stop","units":["d1","d2","d3","d4","d5"],"freeze":true})"};  // 다른 때에 듣는다. d5 는 아무도 모른다
  one.orders.publish(stop);
  sleep(0.3);
  two.orders.publish(stop);
  sleep(1.0);
  const Vec3 first = d1.at(), third = d3.at(), away = d2.at();
  sleep(1.0);
  CHECK(far(first, d1.at()) < 0.05);
  CHECK(far(third, d3.at()) < 0.05);
  CHECK(d2.at()[0] - away[0] > 0.5);  // 말이 안 닿는 드론은 계획대로 간다
  const auto flown = Json::parse(plans_one.last());
  CHECK(flown && flown->is_array() && flown->as_array().size() == 1 && flown->as_array()[0]["units"].as_array().size() == 5);
  CHECK_EQ(plans_one.last(), plans_two.last());

  const Vec3 back = d2.at();
  link.hold = false;
  sleep(1.5);
  const Vec3 stands = d2.at();
  CHECK(stands[0] > back[0] - 0.05);  // 끊긴 자리로 되돌아가지 않는다
  sleep(1.0);
  CHECK(far(stands, d2.at()) < 0.05);

  const Vec3 held[] = {d1.at(), d2.at(), d3.at()};
  one.orders.publish(String{R"({"id":"on","units":["d1","d2","d3"],"keep":true,"speed":2,"scenes":[{"points":[[0,0,5],[0,2,5],[0,4,5]]}]})"});  // 선 드론은 다음 명령을 듣는다
  sleep(1.5);
  CHECK(far(held[0], d1.at()) > 0.3 && far(held[1], d2.at()) > 0.3 && far(held[2], d3.at()) > 0.3);
}

SRF_TEST(a_stop_right_after_the_radio_is_lost_does_not_call_the_drone_back) {
  Leader leader("l1");
  SlowLink link(leader.port(), 1'000'000'000);
  Drone d1("d1", leader.port(), {0, 0, 0}), d2("d2", link.port, {0, 2, 0});
  sleep(1.5);
  leader.orders.publish(String{R"({"id":"fly","units":["d1","d2"],"keep":true,"speed":2,"scenes":[{"points":[[20,0,2],[20,2,2]]}]})"});
  sleep(4.0);
  link.hold = true;
  sleep(0.1);
  leader.orders.publish(halt);  // 조장에게는 아직 조용한 드론이 아니다. d3 은 모른다
  sleep(0.5);
  const Vec3 stands = d1.at(), lost = d2.at();
  sleep(2.0);
  CHECK(far(stands, d1.at()) < 0.05);
  const Vec3 back = d2.at();
  CHECK(back[0] - lost[0] > 1.0);
  link.hold = false;
  double least = back[0];
  for (int i = 0; i < 60; ++i) sleep(0.05), least = std::min(least, d2.at()[0]);
  CHECK(least > back[0] - 0.05);
  const Vec3 there = d2.at();
  sleep(0.5);
  CHECK(far(there, d2.at()) < 0.05);
}

namespace {
void stop_in_the_air(Leader& leader) {  // 정지 계획이 조장에게 남고, 드론 프로그램은 꺼졌다
  Drone d1("d1", leader.port(), {0, 0, 0});
  sleep(1.5);
  leader.orders.publish(String{R"({"id":"up","units":["d1"],"speed":2,"scenes":[{"points":[[0,0,3]]}]})"});
  sleep(2.5);
  CHECK(d1.at()[2] > 2.0);
  leader.orders.publish(halt);
  sleep(0.3);
}
}  // namespace

SRF_TEST(a_drone_switched_on_in_the_air_holds_its_place_by_an_old_stop) {
  Leader leader("l1");
  stop_in_the_air(leader);
  Drone d1("d1", leader.port(), {0, 0, 3});
  sleep(1.5);
  const Vec3 stands = d1.at();
  d1.device.push({0.4, 0, 0});
  sleep(1.5);
  CHECK(far(stands, d1.at()) < 0.05 && far(stands, {0, 0, 3}) < 0.05);
}

SRF_TEST(a_drone_switched_on_at_the_ground_is_not_started_by_an_old_stop) {
  Leader leader("l1");
  stop_in_the_air(leader);
  Drone d1("d1", leader.port(), {3, 0, 0});  // 배터리를 갈고
  sleep(1.5);
  d1.device.gps({0, 0, -0.4});
  sleep(0.5);
  CHECK_EQ(0.0, d1.device.fastest());
  d1.device.gps({0, 0, 0});
  sleep(0.3);
  leader.orders.publish(String{R"({"id":"on","units":["d1"],"speed":2,"scenes":[{"points":[[3,0,2]]}]})"});
  sleep(2.0);
  CHECK(d1.at()[2] > 1.0);  // 새 명령에는 난다
}

SRF_TEST(a_stop_with_wrong_places_holds_everybody) {
  Leader leader("l1");
  Drone d1("d1", leader.port(), {0, 0, 0}), d2("d2", leader.port(), {0, 2, 0}), d3("d3", leader.port(), {0, 4, 0});
  sleep(1.5);
  leader.orders.publish(fly);
  sleep(3.0);
  const Vec3 was[] = {d1.at(), d2.at(), d3.at()};
  CHECK(was[0][0] > 0.5);
  d1.device.gps({1e300, 0, 0}), d2.device.gps({30, 0, 0});
  sleep(0.12);
  leader.orders.publish(halt);
  sleep(0.3);
  d1.device.gps({0, 0, 0}), d2.device.gps({0, 0, 0});
  sleep(1.0);
  const Vec3 stands[] = {d1.at(), d2.at(), d3.at()};
  sleep(1.0);
  const Vec3 now[] = {d1.at(), d2.at(), d3.at()};
  for (int i = 0; i < 3; ++i) CHECK(far(stands[i], now[i]) < 0.05 && far(was[i], now[i]) < 2.0);  // 튄 동안에는 저마다 제 계획을 따라간다
}

SRF_TEST(a_stop_wins_over_a_plan_of_a_leader_whose_clock_is_ahead) {
  Leader leader("l1");
  srf_engine::Context ahead(app("l2", leader.port()));
  srf_engine::Node node(ahead, "ahead");
  auto plans = node.create_publisher<String>("swarm/plans", srf_engine::QOS_LATCHED);
  Drone d1("d1", leader.port(), {0, 0, 0});
  sleep(1.5);
  const double now = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
  Plan plan;
  plan.id = "fly", plan.leader = "l2", plan.start = now, plan.ordered = now + 60.0, plan.units = {"d1"}, plan.from = {{0, 0, 0}}, plan.scenes = {{{{20, 0, 2}}, {}, 0.0}}, plan.speed = 2.0;
  plans.publish(String{"[" + plan.to_json().dump() + "]"});
  sleep(3.0);
  CHECK(d1.at()[0] > 0.5);
  leader.orders.publish(halt);
  sleep(0.5);
  const Vec3 stands = d1.at();
  sleep(1.0);
  CHECK(far(stands, d1.at()) < 0.05);
  leader.orders.publish(String{R"({"id":"on","units":["d1"],"speed":2,"scenes":[{"points":[[0,0,3]]}]})"});  // 정지 뒤의 새 이동도 듣는다
  sleep(2.0);
  CHECK(far(stands, d1.at()) > 0.3);
}

SRF_TEST(a_stop_of_drones_nobody_knows_and_a_move_with_a_silent_one_are_refused) {
  Leader leader("l1");
  Plans plans(leader.screen);
  leader.orders.publish(String{R"({"id":"a","units":["d1"],"freeze":true})"});
  leader.orders.publish(String{R"({"id":"b","units":["d1"],"scenes":[{"points":[[0,0,1]]}]})"});
  sleep(0.3);
  CHECK_EQ(plans.last(), std::string());
}
