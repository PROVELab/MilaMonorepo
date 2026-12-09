#include "loc/live_localizer.hpp"

#include <GeographicLib/LocalCartesian.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/magnetic_field.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <std_msgs/msg/bool.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>

namespace {

double seconds(const builtin_interfaces::msg::Time& stamp) {
    return static_cast<double>(stamp.sec) + static_cast<double>(stamp.nanosec) * 1e-9;
}

bool finite(double value) {
    return std::isfinite(value);
}

bool finiteVector(const geometry_msgs::msg::Vector3& value) {
    return finite(value.x) && finite(value.y) && finite(value.z);
}

geometry_msgs::msg::Quaternion rpyQuaternion(double roll, double pitch, double yaw) {
    const double cr = std::cos(roll / 2.0), sr = std::sin(roll / 2.0);
    const double cp = std::cos(pitch / 2.0), sp = std::sin(pitch / 2.0);
    const double cy = std::cos(yaw / 2.0), sy = std::sin(yaw / 2.0);
    geometry_msgs::msg::Quaternion q;
    q.w = cr * cp * cy + sr * sp * sy;
    q.x = sr * cp * cy - cr * sp * sy;
    q.y = cr * sp * cy + sr * cp * sy;
    q.z = cr * cp * sy - sr * sp * cy;
    return q;
}

const char* statusName(loc::Status status) {
    switch (status) {
        case loc::Status::Aligning: return "aligning";
        case loc::Status::WaitingForHeading: return "waiting_for_heading";
        case loc::Status::Running: return "running";
    }
    return "unknown";
}

const char* sensorName(loc::Sensor sensor) {
    switch (sensor) {
        case loc::Sensor::GpsPos: return "GPS position";
        case loc::Sensor::GpsVel: return "GPS velocity";
        case loc::Sensor::WheelSpeed: return "wheel speed";
        case loc::Sensor::Steering: return "steering";
        case loc::Sensor::Mag: return "magnetometer";
        case loc::Sensor::ExpectedAccel: return "expected acceleration";
    }
    return "unknown";
}

class RosLocalizationNode final : public rclcpp::Node {
public:
    RosLocalizationNode()
        : Node("mila_localization"), localizer_(), simulation_enu_(0.0, 0.0, 0.0) {
        const auto imu_topic = declare_parameter<std::string>("imu_topic", "/imu_noisy");
        const auto mag_topic = declare_parameter<std::string>("mag_topic", "/mag");
        const auto gps_topic = declare_parameter<std::string>("gps_topic", "/gps/fix");
        const auto truth_topic = declare_parameter<std::string>(
            "simulation_ground_truth_topic", "/ground_truth/odom");
        const auto output_topic = declare_parameter<std::string>("output_topic", "/localization/pose");
        const auto ready_topic = declare_parameter<std::string>("ready_topic", "/localization/ready");
        frame_id_ = declare_parameter<std::string>("frame_id", "map");
        use_magnetometer_ = declare_parameter<bool>("use_magnetometer", true);
        use_simulation_truth_ = declare_parameter<bool>("use_simulation_ground_truth", true);
        const auto simulation_gps_rate_hz = declare_parameter<double>("simulation_gps_rate_hz", 8.0);
        const auto simulation_imu_gap_tolerance_s = declare_parameter<double>(
            "simulation_imu_gap_tolerance_s", 0.25);
        const auto simulation_heading_init_min_speed_mps = declare_parameter<double>(
            "simulation_heading_init_min_speed_mps", 0.5);
        simulation_gps_sigma_m_ = declare_parameter<double>("simulation_gps_sigma_m", 0.02);
        const auto datum_lat = declare_parameter<double>("simulation_datum_lat_deg", 35.3000);
        const auto datum_lon = declare_parameter<double>("simulation_datum_lon_deg", -120.6625);
        const auto datum_alt = declare_parameter<double>("simulation_datum_alt_m", 100.0);
        if (frame_id_.empty() || !finite(simulation_gps_rate_hz) || simulation_gps_rate_hz <= 0 ||
            !finite(simulation_imu_gap_tolerance_s) || simulation_imu_gap_tolerance_s <= 0 ||
            !finite(simulation_heading_init_min_speed_mps) ||
                simulation_heading_init_min_speed_mps < 0 ||
            !finite(simulation_gps_sigma_m_) || simulation_gps_sigma_m_ <= 0 || !finite(datum_lat) ||
            !finite(datum_lon) || !finite(datum_alt)) {
            throw std::invalid_argument("invalid localization ROS parameters");
        }
        simulation_gps_period_s_ = 1.0 / simulation_gps_rate_hz;
        if (use_simulation_truth_) {
            // Isaac may repeat timestamps or run below real time; default sim tolerance is 250 ms.
            localizer_.set_max_imu_gap_s(simulation_imu_gap_tolerance_s);
            // The real car needs a confident GPS course for yaw.  Isaac starts
            // gently, so initialise from its deterministic straight-line
            // course before the controller reaches the real-car 2 m/s limit.
            localizer_.set_heading_init_min_speed(
                static_cast<loc::Scalar>(simulation_heading_init_min_speed_mps));
            // Isaac ground truth is published from the same rigid-body origin
            // as the simulated IMU, not from the real-car GPS antenna.
            localizer_.set_gps_antenna(loc::Vec3::Zero());
            // Isaac world XYZ is treated as local ENU (east, north, up). This
            // keeps the output map-frame coordinates equal to the simulator's
            // ground-truth coordinates while still exercising the real ESKF.
            simulation_enu_.Reset(datum_lat, datum_lon, datum_alt);
            localizer_.set_datum(datum_lat, datum_lon, datum_alt);
        }

        pose_publisher_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
            output_topic, rclcpp::QoS(10));
        ready_publisher_ = create_publisher<std_msgs::msg::Bool>(
            ready_topic, rclcpp::QoS(1).reliable().transient_local());
        imu_subscription_ = create_subscription<sensor_msgs::msg::Imu>(
            imu_topic, rclcpp::SensorDataQoS(),
            [this](sensor_msgs::msg::Imu::ConstSharedPtr message) { onImu(*message); });
        if (use_magnetometer_) {
            mag_subscription_ = create_subscription<sensor_msgs::msg::MagneticField>(
                mag_topic, rclcpp::SensorDataQoS(),
                [this](sensor_msgs::msg::MagneticField::ConstSharedPtr message) { onMag(*message); });
        }
        gps_subscription_ = create_subscription<sensor_msgs::msg::NavSatFix>(
            gps_topic, rclcpp::SensorDataQoS(),
            [this](sensor_msgs::msg::NavSatFix::ConstSharedPtr message) { onGps(*message); });
        if (use_simulation_truth_) {
            truth_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
                truth_topic, rclcpp::SensorDataQoS(),
                [this](nav_msgs::msg::Odometry::ConstSharedPtr message) { onSimulationTruth(*message); });
        }

        RCLCPP_INFO(get_logger(), "Localization: %s%s + %s%s -> %s in frame %s",
            imu_topic.c_str(), use_magnetometer_ ? " + /mag" : "",
            gps_topic.c_str(),
            use_simulation_truth_ ? " + synthetic simulation GPS" : "",
            output_topic.c_str(), frame_id_.c_str());
    }

private:
    struct TruthSample {
        double time = 0.0;
        loc::Vec3 position = loc::Vec3::Zero();
    };

    void onImu(const sensor_msgs::msg::Imu& message) {
        const double stamp = seconds(message.header.stamp);
        if (!finite(stamp) || !finiteVector(message.linear_acceleration) ||
            !finiteVector(message.angular_velocity)) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Ignoring invalid IMU sample");
            return;
        }
        localizer_.on_imu(stamp,
            loc::Vec3(message.linear_acceleration.x, message.linear_acceleration.y,
                      message.linear_acceleration.z),
            loc::Vec3(message.angular_velocity.x, message.angular_velocity.y,
                      message.angular_velocity.z));
        for (const auto& innovation : localizer_.innovations()) {
            if (!innovation.accepted) {
                if (innovation.sensor == loc::Sensor::GpsPos || innovation.sensor == loc::Sensor::GpsVel) {
                    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                        "Rejected %s correction: NIS %.2f > gate %.2f; "
                        "GPS ENU=[%.3f, %.3f, %.3f] filter ENU=[%.3f, %.3f, %.3f] "
                        "residual=[%.3f, %.3f, %.3f]",
                        sensorName(innovation.sensor), static_cast<double>(innovation.nis),
                        static_cast<double>(innovation.gate),
                        static_cast<double>(innovation.measurement[0]),
                        static_cast<double>(innovation.measurement[1]),
                        static_cast<double>(innovation.measurement[2]),
                        static_cast<double>(innovation.predicted[0]),
                        static_cast<double>(innovation.predicted[1]),
                        static_cast<double>(innovation.predicted[2]),
                        static_cast<double>(innovation.y[0]), static_cast<double>(innovation.y[1]),
                        static_cast<double>(innovation.y[2]));
                } else {
                    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                        "Rejected %s correction: NIS %.2f > gate %.2f; residual=[%.3f, %.3f, %.3f]",
                        sensorName(innovation.sensor), static_cast<double>(innovation.nis),
                        static_cast<double>(innovation.gate), static_cast<double>(innovation.y[0]),
                        static_cast<double>(innovation.y[1]), static_cast<double>(innovation.y[2]));
                }
            }
        }
        localizer_.clear_innovations();
        publishEstimate(message.header);
    }

    void onGps(const sensor_msgs::msg::NavSatFix& message) {
        if (message.status.status == sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX ||
            !finite(message.latitude) || !finite(message.longitude) || !finite(message.altitude)) {
            return;
        }
        loc::GpsFix fix;
        fix.t = seconds(message.header.stamp);
        fix.lat_deg = message.latitude;
        fix.lon_deg = message.longitude;
        fix.alt_m = message.altitude;
        fix.h_acc = static_cast<loc::Scalar>(horizontalAccuracy(message));
        fix.v_acc = static_cast<loc::Scalar>(verticalAccuracy(message));
        localizer_.on_gps(fix);
    }

    void onMag(const sensor_msgs::msg::MagneticField& message) {
        const double stamp = seconds(message.header.stamp);
        if (!finite(stamp) || !finiteVector(message.magnetic_field)) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                "Ignoring invalid magnetometer sample");
            return;
        }
        // LiveLocalizer orders this optional reading with the IMU/GPS stream
        // before passing it to the ESKF. The filter normalizes field strength,
        // so sensor_msgs' tesla unit is accepted directly.
        localizer_.on_mag(stamp, loc::Vec3(
            message.magnetic_field.x, message.magnetic_field.y, message.magnetic_field.z));
    }

    void onSimulationTruth(const nav_msgs::msg::Odometry& message) {
        const double stamp = seconds(message.header.stamp);
        const auto& p = message.pose.pose.position;
        if (!finite(stamp) || !finite(p.x) || !finite(p.y) || !finite(p.z)) return;

        const TruthSample current{stamp, loc::Vec3(p.x, p.y, p.z)};
        const bool have_velocity = previous_truth_.has_value() &&
            current.time > previous_truth_->time && current.time - previous_truth_->time <= 1.0;
        loc::Vec3 velocity = loc::Vec3::Zero();
        if (have_velocity) {
            velocity = (current.position - previous_truth_->position) /
                (current.time - previous_truth_->time);
        }
        previous_truth_ = current;
        if (last_simulation_gps_time_ && stamp - *last_simulation_gps_time_ < simulation_gps_period_s_) return;

        loc::GpsFix fix;
        fix.t = stamp;
        simulation_enu_.Reverse(p.x, p.y, p.z, fix.lat_deg, fix.lon_deg, fix.alt_m);
        fix.h_acc = static_cast<loc::Scalar>(simulation_gps_sigma_m_);
        fix.v_acc = static_cast<loc::Scalar>(simulation_gps_sigma_m_);
        fix.has_vel = have_velocity;
        fix.vel_enu = velocity;
        fix.s_acc = static_cast<loc::Scalar>(simulation_gps_sigma_m_);
        localizer_.on_gps(fix);
        last_simulation_gps_time_ = stamp;
    }

    static double horizontalAccuracy(const sensor_msgs::msg::NavSatFix& message) {
        if (message.position_covariance_type == sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_UNKNOWN) {
            return 1.0;
        }
        return std::sqrt(std::max(0.0, std::max(message.position_covariance[0],
            message.position_covariance[4])));
    }

    static double verticalAccuracy(const sensor_msgs::msg::NavSatFix& message) {
        if (message.position_covariance_type == sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_UNKNOWN) {
            return 2.0;
        }
        return std::sqrt(std::max(0.0, message.position_covariance[8]));
    }

    void publishEstimate(const std_msgs::msg::Header& header) {
        const loc::Output output = localizer_.output();
        RCLCPP_INFO_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "Localization status=%s ready=%s faults=0x%X late=%u pos_rms=%.3f m",
            statusName(output.status), output.ready ? "true" : "false", output.faults,
            output.late_measurements, static_cast<double>(output.pos_rms_h));
        std_msgs::msg::Bool ready;
        ready.data = output.ready;
        ready_publisher_->publish(ready);
        if (!output.ready) return;

        geometry_msgs::msg::PoseWithCovarianceStamped pose;
        pose.header = header;
        pose.header.frame_id = frame_id_;
        pose.pose.pose.position.x = output.p_enu.x();
        pose.pose.pose.position.y = output.p_enu.y();
        pose.pose.pose.position.z = output.p_enu.z();
        pose.pose.pose.orientation = rpyQuaternion(output.rpy.x(), output.rpy.y(), output.rpy.z());
        pose.pose.covariance.fill(0.0);
        pose.pose.covariance[0] = output.pos_sigma.x() * output.pos_sigma.x();
        pose.pose.covariance[7] = output.pos_sigma.y() * output.pos_sigma.y();
        pose.pose.covariance[14] = output.pos_sigma.z() * output.pos_sigma.z();
        // The current ESKF output does not expose attitude covariance.
        pose.pose.covariance[21] = 1e6;
        pose.pose.covariance[28] = 1e6;
        pose.pose.covariance[35] = 1e6;
        pose_publisher_->publish(pose);
    }

    loc::LiveLocalizer localizer_;
    GeographicLib::LocalCartesian simulation_enu_;
    std::string frame_id_;
    bool use_magnetometer_ = true;
    bool use_simulation_truth_ = true;
    double simulation_gps_period_s_ = 0.125;
    double simulation_gps_sigma_m_ = 0.02;
    std::optional<TruthSample> previous_truth_;
    std::optional<double> last_simulation_gps_time_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscription_;
    rclcpp::Subscription<sensor_msgs::msg::MagneticField>::SharedPtr mag_subscription_;
    rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr gps_subscription_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr truth_subscription_;
    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_publisher_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr ready_publisher_;
};

}  // namespace

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    try {
        rclcpp::spin(std::make_shared<RosLocalizationNode>());
    } catch (const std::exception& error) {
        RCLCPP_FATAL(rclcpp::get_logger("mila_localization"), "%s", error.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
