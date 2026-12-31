#include "srf_drone_swarm/nodes/swarm_member_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <exception>
#include <utility>

#include "srf_engine/net/net_peer.hpp"
#include "srf_engine/util/json.hpp"

namespace srf_drone_swarm {
using srf_engine::Json;

namespace {
constexpr double kPeriod = 0.05;    // s
constexpr double kLost = 0.5;       // s
constexpr double kLand = 0.05;      // 남은 배터리
constexpr double kHold = 2.5;      // 1/s: 바람 0.15 m/s 에 6 cm 밀린다. 비행 컨트롤러가 0.15 초 늦게 따라오므로 더 크면 출렁인다
constexpr double kStale = 0.3;      // s: 남의 자리가 이보다 오래되면 계획에서 셈한다
constexpr double kNear = 0.55;      // m: 이보다 가까우면 밀려난다
constexpr double kStray = 1.0;      // m: 세워 둔 드론이 이보다 벗어나 있으면 되돌아가지 않고 새 자리에 선다 (바람, GPS 가 튄 때에 들은 정지)
double steady() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
double length(const Vec3& v) { return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); }
std::optional<Vec3> triple(const Json& json) {
  if (!json.is_array() || json.as_array().size() != 3) return std::nullopt;
  const auto& p = json.as_array();
  const Vec3 out{p[0].as_double(), p[1].as_double(), p[2].as_double()};
  return std::isfinite(length(out)) ? std::optional(out) : std::nullopt;
}
}  // namespace

SwarmMemberNode::SwarmMemberNode(srf_engine::Context& context, FlightBaseHardware& flight, LightBaseHardware* light, BatteryBaseHardware* battery, double top_speed) : Node(context, "swarm_member"), flight_(flight), light_(light), battery_(battery), top_speed_(top_speed) {
  publisher_ = create_publisher<srf_engine::msgs::PoseStamped>("swarm/pose");
  subscription_ = subscribe<srf_engine::msgs::String>("swarm/command", [this](const srf_engine::msgs::String& text) { command(text); });
  plans_subscription_ = subscribe<srf_engine::msgs::String>("swarm/plans", [this](const srf_engine::msgs::String& text) { plans(text); }, srf_engine::QOS_LATCHED);
  home_publisher_ = create_publisher<srf_engine::msgs::PoseStamped>("swarm/home", srf_engine::QOS_LATCHED);
  devices_publisher_ = create_publisher<srf_engine::msgs::String>("swarm/devices");
  timer_ = create_timer(kPeriod, [this] { tick(); });
}

std::string SwarmMemberNode::leader() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return leader_;
}

void SwarmMemberNode::command(const srf_engine::msgs::String& text) {
  const auto json = Json::parse(text.data);
  if (!json) return;
  const Json &units = (*json)["units"], &me = units[context().name()];
  if (!me.contains("goal")) return;  // 내 조장이 아니다
  const std::string leader = (*json)["leader"].as_string();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (leader != leader_) logger().info("leader: %s", leader.c_str()), clock_when_ = 0.0;
    leader_ = leader;
  }
  const double now = steady();
  heard_ = now - std::max(0.0, leader_time(now) - (*json)["time"].as_double());  // 막혔다 풀리면 밀린 옛말이 온다: 들은 때가 아니라 말한 때
  others_.clear();
  for (const auto& [name, unit] : units.as_object())
    if (const auto at = triple(unit["p"]); at && name != context().name()) others_[name] = {*at, heard_ - unit["age"].as_double()};
  if (const auto led = triple(me["led"])) color_ = led;
}

void SwarmMemberNode::plans(const srf_engine::msgs::String& text) {
  const auto json = Json::parse(text.data);
  if (!json || !json->is_array()) return;
  for (const auto& one : json->as_array()) {
    try {
      Plan plan = Plan::from_json(one, false);
      const auto me = std::find(plan.units.begin(), plan.units.end(), context().name());
      if (me == plan.units.end()) continue;
      if (flight_plan_) {
        const Plan& now = flight_plan_->plan();
        if (!(plan.id == now.id ? plan.newer_than(now) : plan.later_than(now))) continue;  // 막 켜진 조장은 옛것을 줄 수 있다
      }
      place_ = static_cast<std::size_t>(me - plan.units.begin());
      // 정지는 듣는 그 자리에: 조장이 적은 자리 (from) 는 늦게 들은 드론에게 되돌아가는 길이고, 땅에서 새로 켠 드론에게는 공중이고, GPS 가 튀면 아무 데나다
      const bool out = plan.freeze || std::count(plan.without.begin(), plan.without.end(), context().name()) != 0;
      hold_ = out && (hold_ || !left_out_), left_out_ = out;
      flight_plan_.emplace(std::move(plan));
    } catch (const std::exception& error) {
      logger().warn("plan refused: %s", error.what());
    }
  }
}

double SwarmMemberNode::leader_time(double now) {
  if (now - clock_when_ > 2.0) {  // 엔진이 2 초마다 잰다
    clock_when_ = now;
    if (auto* network = context().peer_network())
      for (const auto& clock : network->clocks())
        if (clock.name == leader()) clock_offset_ = clock.offset;
  }
  return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count() + clock_offset_;
}

void SwarmMemberNode::tick() {
  if (ticks_++ % 2 == 0) {  // 시킨 것이 아니라 장치에서 읽은 것
    const auto color = light_ != nullptr ? light_->color() : std::nullopt;
    const auto battery = battery_ != nullptr ? battery_->battery() : std::nullopt;
    Json out = Json::object(), rgb = Json::array();
    if (color) for (const double value : *color) rgb.push(std::round(value * 1000.0) / 1000.0);
    out["light"] = color ? rgb : Json(nullptr);
    out["battery"] = battery ? Json(std::round(battery->charge * 1000.0) / 1000.0) : Json(nullptr);
    out["voltage"] = battery ? Json(std::round(battery->voltage * 100.0) / 100.0) : Json(nullptr);
    devices_publisher_.publish(srf_engine::msgs::String{out.dump()});
    if (battery && battery->charge < kLand && !landing_ && goal_) {
      landing_ = true;
      logger().warn("battery %.0f %%: landing here", battery->charge * 100.0);
    }
  }
  const double now = steady();
  const auto place = flight_.position();
  if (!place || !std::isfinite(length(*place))) return flight_.set_velocity({});  // 자리를 모르면 날지 않는다: 조용한 드론이 된다
  const Vec3 at = *place;
  if (!home_) {
    home_ = at;
    srf_engine::msgs::PoseStamped home;
    home.header.frame_id = "world", home.pose.position = {at[0], at[1], at[2]};
    home_publisher_.publish(home);
  }
  srf_engine::msgs::PoseStamped pose;
  pose.header = {leader_time(now), "world"};  // 조장의 벽시계: 얼마나 오래된 자리인지 조장이 안다
  pose.pose.position = {at[0], at[1], at[2]};
  publisher_.publish(pose);
  if (ticks_ % 2 == 0) {  // ponytail: 머리 방향은 내지 않는다 (떼는 방향을 쓰지 않는다)
    srf_engine::msgs::TransformStamped ground, up;
    ground.header = {context().now(), "map"}, ground.child_frame_id = "base_footprint", ground.transform.translation = {at[0], at[1], 0.0};
    up.header = {ground.header.stamp, "base_footprint"}, up.child_frame_id = "base_link", up.transform.translation = {0.0, 0.0, at[2]};
    tf_.send_transform({ground, up});
  }

  const double silent = now - heard_, step = now - ticked_;
  ticked_ = now, lost_ = silent > kLost;
  const double alone = flight_plan_ ? flight_plan_->plan().alone : 0.0;
  const double time = leader_time(now) - std::max(0.0, silent - alone);  // 혼자 갈 시간을 다 쓰면 계획의 시계가 선다
  if (left_out_) {
    if (!flight_.flying()) goal_.reset();  // 땅에서는 아무 속도도 시키지 않는다: GPS 의 높이가 흔들리면 뜨라는 말이 되어 시동이 걸린다
    else if (hold_ || !goal_ || length({at[0] - (*goal_)[0], at[1] - (*goal_)[1], at[2] - (*goal_)[2]}) > kStray) goal_ = at, hold_ = false;
  }
  Vec3 goal_velocity{};
  std::optional<Vec3> color = color_;
  if (flight_plan_ && !left_out_ && !landing_) {
    const auto sample = flight_plan_->at(place_, time);
    if (goal_ && step > 0.0) for (int i = 0; i < 3; ++i) goal_velocity[i] = (sample.at[i] - (*goal_)[i]) / step;  // 뒤처지지 않게 미리 낸다
    if (length(goal_velocity) > top_speed_) goal_velocity = {};  // 새 계획으로 뛴 것
    goal_ = sample.at;
    if (sample.color[3] != 0.0) color = Vec3{sample.color[0], sample.color[1], sample.color[2]};
  }
  if (landing_) {
    if (landed_from_ == Vec3{}) landed_from_ = at;
    goal_ = Vec3{landed_from_[0], landed_from_[1], std::min(at[2], std::max((*home_)[2], at[2] - 0.4))};
  }
  if (silent > std::max(kLost, alone) || landing_) color = Vec3{1.0, 0.05, 0.05};
  if (color && light_ != nullptr) light_->set_color(*color);
  if (!goal_) return flight_.set_velocity({});
  Vec3 v{};
  Vec3 off{};
  for (int i = 0; i < 3; ++i) off[i] = (*goal_)[i] - at[i], v[i] = goal_velocity[i] + kHold * off[i];
  error_ = length(off);
  auto others = others_;
  std::erase_if(others, [&](const auto& one) { return now - one.second.when > 1.0; });
  if (flight_plan_ && !flight_plan_->plan().freeze) {  // 소식이 오래된 드론은 계획대로 있다고 본다. 정지했거나 계획에서 빠진 드론은 거기 없다
    const auto &units = flight_plan_->plan().units, &without = flight_plan_->plan().without;
    for (std::size_t i = 0; i < units.size(); ++i)
      if (const auto other = others.find(units[i]); i != place_ && std::count(without.begin(), without.end(), units[i]) == 0 && (other == others.end() || now - other->second.when > kStale)) others[units[i]] = {flight_plan_->at(i, time).at, now};
  }
  for (const auto& [name, other] : others) {
    const Vec3 away{at[0] - other.at[0], at[1] - other.at[1], at[2] - other.at[2]};
    const double d = length(away);
    if (d >= kNear || d < 1e-6) continue;
    const double push = 3.0 * (kNear - d) / d;
    for (int i = 0; i < 3; ++i) v[i] += push * away[i];
    v[0] -= 0.4 * push * away[1], v[1] += 0.4 * push * away[0];  // 마주 보면 둘 다 같은 쪽으로 비켜 돈다
  }
  const double fast = length(v);
  if (fast > top_speed_)
    for (double& value : v) value *= top_speed_ / fast;
  flight_.set_velocity(v);
}

}  // namespace srf_drone_swarm
