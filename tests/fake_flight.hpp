#pragma once
#include <algorithm>
#include <chrono>
#include <cmath>
#include <mutex>
#include <optional>

#include "srf_drone_swarm/hardware/flight_base_hardware.hpp"

inline double steady() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }

class FakeFlight final : public srf_drone_swarm::FlightBaseHardware {  // 시킨 속도 그대로
  using Vec3 = srf_drone_swarm::Vec3;

 public:
  explicit FakeFlight(const Vec3& at = {0.0, 0.0, 1.0}) : at_(at) {}
  void start() override {}
  void stop() override {}
  void connect() override {}
  void disconnect() override {}
  [[nodiscard]] bool is_connected() const override { return true; }
  [[nodiscard]] std::optional<Vec3> position() const override {
    std::lock_guard<std::mutex> lock(mutex_);
    move();
    return Vec3{at_[0] + gps_[0], at_[1] + gps_[1], at_[2] + gps_[2]};
  }
  [[nodiscard]] bool flying() const override {
    std::lock_guard<std::mutex> lock(mutex_);
    move();
    return at_[2] > 0.05 || velocity_[2] > 0.1;
  }
  void push(const Vec3& by) {  // 바람이나 사람이 옮긴다. 땅까지 내리면 모터도 끈 것이다
    std::lock_guard<std::mutex> lock(mutex_);
    move(), velocity_ = {}, fastest_ = 0.0;
    for (int i = 0; i < 3; ++i) at_[i] += by[i];
  }
  void gps(const Vec3& off) {  // GPS 가 이만큼 틀린다
    std::lock_guard<std::mutex> lock(mutex_);
    gps_ = off;
  }
  double fastest() const {  // m/s: 켠 뒤로, 또는 옮긴 뒤로 시킨 것 가운데
    std::lock_guard<std::mutex> lock(mutex_);
    return fastest_;
  }
  void set_velocity(const Vec3& velocity) override {
    std::lock_guard<std::mutex> lock(mutex_);
    move(), velocity_ = velocity;
    const double fast = std::hypot(velocity[0], velocity[1], velocity[2]);
    fastest_ = std::isfinite(fast) ? std::max(fastest_, fast) : INFINITY;
  }

 private:
  void move() const {
    const double now = steady();
    for (int i = 0; i < 3; ++i) at_[i] += velocity_[i] * (now - when_);
    when_ = now;
  }
  mutable std::mutex mutex_;
  mutable Vec3 at_;
  mutable double when_ = steady();
  Vec3 velocity_{}, gps_{};
  double fastest_ = 0.0;
};
