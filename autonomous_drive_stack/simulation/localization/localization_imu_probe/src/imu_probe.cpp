#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <thread>

#include "loc/live_localizer.hpp"
#include "rclcpp/rclcpp.hpp"
#include "ros2_sensor_interface/sensor_input.hpp"

using namespace std::chrono_literals;

namespace
{

const char* status_name(loc::Status status)
{
  switch (status) {
    case loc::Status::Aligning:
      return "Aligning";
    case loc::Status::WaitingForHeading:
      return "WaitingForHeading";
    case loc::Status::Running:
      return "Running";
  }

  return "Unknown";
}

bool finite_sample(const sensor_msgs::msg::Imu& imu)
{
  return std::isfinite(imu.linear_acceleration.x) &&
         std::isfinite(imu.linear_acceleration.y) &&
         std::isfinite(imu.linear_acceleration.z) &&
         std::isfinite(imu.angular_velocity.x) &&
         std::isfinite(imu.angular_velocity.y) &&
         std::isfinite(imu.angular_velocity.z);
}

}  // namespace

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);

  auto sensors = std::make_shared<ros2_sensor_interface::SensorInput>();
  auto filter = std::make_unique<loc::LiveLocalizer>();

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(sensors);

  const auto logger = rclcpp::get_logger("localization_imu_probe");
  auto last_report = std::chrono::steady_clock::now();

  std::optional<double> last_timestamp;
  std::uint64_t accepted = 0;
  std::uint64_t invalid = 0;
  std::uint64_t duplicates = 0;
  std::uint64_t resets = 0;

  RCLCPP_INFO(
      logger,
      "IMU diagnostic started. This probe does not publish poses or control the car.");

  while (rclcpp::ok()) {
    executor.spin_some();

    auto samples = sensors->drain_imu();
    const auto sensor_status = sensors->status();

    // Do not feed old queued data to the filter after the stream goes stale.
    if (!sensor_status.imu_fresh) {
      samples.clear();
    }

    for (const auto& imu : samples) {
      const double timestamp =
          static_cast<double>(imu.header.stamp.sec) +
          static_cast<double>(imu.header.stamp.nanosec) * 1e-9;

      if (!finite_sample(imu)) {
        ++invalid;
        continue;
      }

      if (last_timestamp && timestamp < *last_timestamp) {
        // Isaac Sim can reset simulation time after Stop.
        filter = std::make_unique<loc::LiveLocalizer>();
        last_timestamp.reset();
        ++resets;

        RCLCPP_WARN(
            logger,
            "IMU timestamp moved backward; localization filter was reset.");
      }

      if (last_timestamp && timestamp == *last_timestamp) {
        ++duplicates;
        continue;
      }

      const loc::Vec3 acceleration(
          imu.linear_acceleration.x,
          imu.linear_acceleration.y,
          imu.linear_acceleration.z);

      const loc::Vec3 angular_velocity(
          imu.angular_velocity.x,
          imu.angular_velocity.y,
          imu.angular_velocity.z);

      filter->on_imu(timestamp, acceleration, angular_velocity);

      last_timestamp = timestamp;
      ++accepted;
    }

    const auto now = std::chrono::steady_clock::now();

    if (now - last_report >= 1s) {
      const loc::Output output = filter->output();

      RCLCPP_INFO(
          logger,
          "IMU fresh=%s | accepted=%llu | invalid=%llu | duplicates=%llu | "
          "time resets=%llu | queue overflows=%llu",
          sensor_status.imu_fresh ? "yes" : "no",
          static_cast<unsigned long long>(accepted),
          static_cast<unsigned long long>(invalid),
          static_cast<unsigned long long>(duplicates),
          static_cast<unsigned long long>(resets),
          static_cast<unsigned long long>(sensor_status.imu_queue_overflows));

      RCLCPP_INFO(
          logger,
          "Filter status=%s | ready=%s | faults=0x%x | state time=%.3f",
          status_name(output.status),
          output.ready ? "yes" : "no",
          output.faults,
          output.t);

      last_report = now;
    }

    std::this_thread::sleep_for(2ms);
  }

  rclcpp::shutdown();
  return 0;
}
