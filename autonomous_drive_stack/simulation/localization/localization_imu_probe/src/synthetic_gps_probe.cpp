#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <thread>

#include <Eigen/Geometry>
#include <GeographicLib/LocalCartesian.hpp>

#include "loc/live_localizer.hpp"
#include "rclcpp/rclcpp.hpp"
#include "ros2_sensor_interface/sensor_input.hpp"

using namespace std::chrono_literals;

namespace
{

	// Simulation-only datum. Isaac world X/Y/Z are treated as east/north/up.
	constexpr double kLatitudeDeg = 35.3;
	constexpr double kLongitudeDeg = -120.6625;
	constexpr double kAltitudeM = 100.0;

	constexpr double kGpsPeriodS = 0.125;  // 8 Hz in simulation time

	// Keep synthetic fixes within the localizer's 150 ms reorder buffer.
	constexpr double kMaximumPoseAgeS = 0.10;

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

	double stamp_seconds(const builtin_interfaces::msg::Time& stamp)
	{
		return static_cast<double>(stamp.sec) +
			static_cast<double>(stamp.nanosec) * 1e-9;
	}

	bool finite_imu(const sensor_msgs::msg::Imu& imu)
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

	loc::Config config;
	auto filter = std::make_unique<loc::LiveLocalizer>(config);
	filter->set_datum(kLatitudeDeg, kLongitudeDeg, kAltitudeM);

	GeographicLib::LocalCartesian enu(
			kLatitudeDeg, kLongitudeDeg, kAltitudeM);

	rclcpp::executors::SingleThreadedExecutor executor;
	executor.add_node(sensors);

	const auto logger = rclcpp::get_logger("synthetic_gps_probe");
	auto last_report = std::chrono::steady_clock::now();

	std::optional<double> last_imu_time;
	std::optional<double> last_gps_time;

	std::optional<std::chrono::steady_clock::time_point> last_gps_wall_time;

	std::uint64_t imu_count = 0;
	std::uint64_t gps_count = 0;
	std::uint64_t invalid_count = 0;
	std::uint64_t time_resets = 0;

	RCLCPP_WARN(
			logger,
			"SIMULATION ONLY: GPS is generated from ground truth. "
			"This probe does not control the vehicle.");

	while (rclcpp::ok()) {
		executor.spin_some();

		auto samples = sensors->drain_imu();
		const auto sensor_status = sensors->status();

		if (!sensor_status.imu_fresh) {
			samples.clear();
		}

		for (const auto& imu : samples) {
			if (!finite_imu(imu)) {
				++invalid_count;
				continue;
			}

			const double t = stamp_seconds(imu.header.stamp);

			if (last_imu_time && t < *last_imu_time) {
				filter = std::make_unique<loc::LiveLocalizer>(config);
				filter->set_datum(kLatitudeDeg, kLongitudeDeg, kAltitudeM);

				last_imu_time.reset();
				last_gps_time.reset();
				last_gps_wall_time.reset();
				++time_resets;

				RCLCPP_WARN(logger, "Simulation time reset; filter was reset.");
			}

			if (last_imu_time && t == *last_imu_time) {
				continue;
			}

			filter->on_imu(
					t,
					loc::Vec3(
						imu.linear_acceleration.x,
						imu.linear_acceleration.y,
						imu.linear_acceleration.z),
					loc::Vec3(
						imu.angular_velocity.x,
						imu.angular_velocity.y,
						imu.angular_velocity.z));

			last_imu_time = t;
			++imu_count;
		}

		const auto truth = sensors->getPosition();

		if (truth && sensor_status.imu_fresh && last_imu_time) {
			const double t = stamp_seconds(truth->header.stamp);
			const double pose_age = *last_imu_time - t;

			const bool due =
				!last_gps_time || t - *last_gps_time >= kGpsPeriodS;

			// A slightly newer pose can be considered on the next loop.
			const bool time_usable =
				pose_age >= 0.0 && pose_age <= kMaximumPoseAgeS;

			if (due && time_usable && truth->header.frame_id == "world") {
				const auto& p = truth->pose.position;
				const auto& q = truth->pose.orientation;

				const bool finite_pose =
					std::isfinite(p.x) && std::isfinite(p.y) &&
					std::isfinite(p.z) && std::isfinite(q.w) &&
					std::isfinite(q.x) && std::isfinite(q.y) &&
					std::isfinite(q.z);

				Eigen::Quaterniond orientation(q.w, q.x, q.y, q.z);

				if (finite_pose && orientation.norm() > 1e-9) {
					orientation.normalize();

					// The checked stage places the IMU at the vehicle-root origin.
					const Eigen::Vector3d imu_world(p.x, p.y, p.z);

					// Convert the filter's body-frame antenna offset to world axes.
					const Eigen::Vector3d antenna_world =
						imu_world + orientation * config.gps_antenna.cast<double>();

					loc::GpsFix fix;
					fix.t = t;

					enu.Reverse(
							antenna_world.x(),
							antenna_world.y(),
							antenna_world.z(),
							fix.lat_deg,
							fix.lon_deg,
							fix.alt_m);

					// Ideal synthetic positions; these values are filter inputs,
					// not measured GPS accuracy.
					fix.h_acc = 0.02;
					fix.v_acc = 0.03;

					// No synthetic velocity in this first diagnostic.
					fix.has_vel = false;

					filter->on_gps(fix);

					last_gps_time = t;
					last_gps_wall_time = std::chrono::steady_clock::now();
					++gps_count;
				} else {
					++invalid_count;
				}
			}
		}

		const auto now = std::chrono::steady_clock::now();

		if (now - last_report >= 1s) {
			const loc::Output output = filter->output();
			const bool gps_recent =
				last_gps_wall_time &&
				std::chrono::duration<double>(now - *last_gps_wall_time).count() <= 2.0;

			const bool diagnostic_ready =
				output.ready &&
				sensor_status.imu_fresh &&
				gps_recent &&
				truth.has_value();

			RCLCPP_INFO(
					logger,
					"IMU fresh=%s | IMU samples=%llu | synthetic GPS fixes=%llu | "
					"invalid=%llu | resets=%llu | queue overflows=%llu",
					sensor_status.imu_fresh ? "yes" : "no",
					static_cast<unsigned long long>(imu_count),
					static_cast<unsigned long long>(gps_count),
					static_cast<unsigned long long>(invalid_count),
					static_cast<unsigned long long>(time_resets),
					static_cast<unsigned long long>(sensor_status.imu_queue_overflows));

			RCLCPP_INFO(
					logger,
					"Filter status=%s | filter_ready=%s | diagnostic_ready=%s | "
					"synthetic_GPS_recent=%s | faults=0x%x | "
					"state time=%.3f | position ENU=(%.3f, %.3f, %.3f) m | "
					"reported horizontal RMS=%.3f m | late=%u",
					status_name(output.status),
					output.ready ? "yes" : "no",
					diagnostic_ready ? "yes" : "no",
					gps_recent ? "yes" : "no",
					output.faults,
					output.t,
					double(output.p_enu.x()),
					double(output.p_enu.y()),
					double(output.p_enu.z()),
					double(output.pos_rms_h),
					output.late_measurements);
			last_report = now;
		}

		std::this_thread::sleep_for(2ms);
	}

	rclcpp::shutdown();
	return 0;
}
