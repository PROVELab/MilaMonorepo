#include "loc/live_localizer.hpp"

#include <Eigen/Geometry>
#include <GeographicLib/LocalCartesian.hpp>
#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/magnetic_field.hpp>

#include <cmath>
#include <cstdint>
#include <deque>
#include <memory>
#include <optional>
#include <stdexcept>

static_assert(LOC_USE_MAG == 1, "Link the loc_all target for magnetometer heading.");

namespace {
using Stamp = builtin_interfaces::msg::Time;
using Pose = geometry_msgs::msg::PoseStamped;
using Imu = sensor_msgs::msg::Imu;
using Mag = sensor_msgs::msg::MagneticField;

constexpr double kDatumLat = 35.3;
constexpr double kDatumLon = -120.6625;
constexpr double kDatumAlt = 100.0;
constexpr double kPi = 3.14159265358979323846;
constexpr std::int64_t kFixPeriodNs = 125000000;     // 8 Hz in simulation time
constexpr std::int64_t kCorrectionAgeNs = 120000000;
constexpr std::int64_t kGpsFreshNs = 500000000;
constexpr std::int64_t kMagFreshNs = 500000000;
constexpr std::int64_t kRewindNs = 100000000;

std::int64_t ns(const Stamp& stamp) {
    return std::int64_t{stamp.sec} * 1000000000LL + stamp.nanosec;
}

double seconds(std::int64_t stamp) {
    return static_cast<double>(stamp) * 1e-9;
}

template<class MessageVector>
loc::Vec3 vector(const MessageVector& value) {
    return {value.x, value.y, value.z};
}

struct Fix {
    std::int64_t stamp;
    loc::GpsFix gps;
};

struct Field {
    std::int64_t stamp;
    loc::Vec3 tesla;
};

struct TruthSample {
    std::int64_t stamp;
    loc::Vec3 position;
};

template<class Reading>
void appendReading(std::deque<Reading>& queue, Reading reading) {
    if (!queue.empty() && reading.stamp <= queue.back().stamp) {
        return;
    }
    queue.push_back(reading);
    if (queue.size() > 32) {
        queue.pop_front();
    }
}

class SimLocalizationPose : public rclcpp::Node {
public:
    SimLocalizationPose()
        : Node("sim_localization_pose"),
          datum_(kDatumLat, kDatumLon, kDatumAlt) {
        const double east = declare_parameter<double>("field_east_t", 20e-6);
        const double north = declare_parameter<double>("field_north_t", 8e-6);
        const double up = declare_parameter<double>("field_up_t", -42e-6);
        if (!std::isfinite(east) || !std::isfinite(north) || !std::isfinite(up) ||
            std::hypot(east, north) < 1e-9) {
            throw std::runtime_error("Sim magnetic field needs a finite horizontal component.");
        }

        // Map.usda uses world X/Y/Z as E/N/U for this simulated datum.
        // Its imu_link coincides with Mila_Root, so the virtual GPS is at the IMU.
        config_.gps_antenna.setZero();
        config_.mag_declination_deg = std::atan2(east, north) * 180.0 / kPi;
        config_.mag_inclination_deg = std::atan2(-up, std::hypot(east, north)) * 180.0 / kPi;
        reset();

        publisher_ = create_publisher<Pose>("/localization/pose", 5);
        const auto qos = rclcpp::SensorDataQoS().keep_last(32);
        imu_sub_ = create_subscription<Imu>("/imu_noisy", qos,
            [this](Imu::ConstSharedPtr msg) { onImu(*msg); });
        mag_sub_ = create_subscription<Mag>("/mag", qos,
            [this](Mag::ConstSharedPtr msg) { onMag(*msg); });
        truth_sub_ = create_subscription<Pose>("/ground_truth/pose", qos,
            [this](Pose::ConstSharedPtr msg) { onTruth(*msg); });
        RCLCPP_INFO(get_logger(), "Waiting for /imu_noisy, /mag and synthetic fixes from /ground_truth/pose");
    }

private:
    void reset() {
        filter_ = std::make_unique<loc::LiveLocalizer>(config_);
        filter_->set_datum(kDatumLat, kDatumLon, kDatumAlt);
        previous_truth_.reset();
        last_imu_.reset();
        last_fix_queued_.reset();
        last_fix_used_.reset();
        last_mag_used_.reset();
        fixes_.clear();
        fields_.clear();
    }

    void onTruth(const Pose& message) {
        if (message.header.frame_id != "world") {
            return;
        }
        const auto stamp = ns(message.header.stamp);
        const auto position = vector(message.pose.position);
        if (!position.allFinite()) {
            return;
        }

        loc::GpsFix fix;
        fix.t = seconds(stamp);
        if (previous_truth_) {
            const auto delta = stamp - previous_truth_->stamp;
            if (delta < 0) {
                fixes_.clear();
                last_fix_queued_.reset();
            } else if (delta == 0) {
                return;
            } else if (seconds(delta) <= 0.25) {
                fix.has_vel = true;
                fix.vel_enu = (position - previous_truth_->position) / seconds(delta);
            }
        }
        previous_truth_ = TruthSample{stamp, position};
        if (last_fix_queued_ && stamp - *last_fix_queued_ < kFixPeriodNs) {
            return;
        }

        // Synthetic fixes for the integration test. Orientation is unused.
        datum_.Reverse(position.x(), position.y(), position.z(), fix.lat_deg, fix.lon_deg, fix.alt_m);
        fix.h_acc = 0.02;
        fix.v_acc = 0.04;
        fix.s_acc = 0.20;
        appendReading(fixes_, Fix{stamp, fix});
        last_fix_queued_ = stamp;
    }

    void onMag(const Mag& message) {
        if (message.header.frame_id != "imu_link") {
            return;
        }
        const auto stamp = ns(message.header.stamp);
        const auto field = vector(message.magnetic_field);
        if (!field.allFinite() || field.norm() < 1e-9) {
            return;
        }
        if (!fields_.empty() && stamp + kRewindNs < fields_.back().stamp) {
            fields_.clear();
        }
        appendReading(fields_, Field{stamp, field});
    }

    template<class Reading, class Accept>
    static void drain(std::deque<Reading>& queue, std::int64_t stamp, Accept accept) {
        while (!queue.empty() && queue.front().stamp <= stamp) {
            const auto reading = queue.front();
            queue.pop_front();
            if (stamp - reading.stamp <= kCorrectionAgeNs) {
                accept(reading);
            }
        }
    }

    void onImu(const Imu& message) {
        if (message.header.frame_id != "imu_link") {
            return;
        }
        const auto stamp = ns(message.header.stamp);
        const auto accel = vector(message.linear_acceleration);
        const auto gyro = vector(message.angular_velocity);
        if (!accel.allFinite() || !gyro.allFinite()) {
            return;
        }
        if (last_imu_ && stamp + kRewindNs < *last_imu_) {
            reset();
            RCLCPP_INFO(get_logger(), "Simulation time reset: reinitializing localization");
        }
        if (last_imu_ && stamp <= *last_imu_) {
            return;
        }
        last_imu_ = stamp;
        filter_->on_imu(seconds(stamp), accel, gyro);

        // Buffer corrections until the IMU has reached their simulation time.
        drain(fields_, stamp, [this](const Field& reading) {
            filter_->on_mag(seconds(reading.stamp), reading.tesla);
            last_mag_used_ = reading.stamp;
        });
        drain(fixes_, stamp, [this](const Fix& reading) {
            filter_->on_gps(reading.gps);
            last_fix_used_ = reading.stamp;
        });
        filter_->clear_innovations();
        publishPose(message.header.stamp, stamp);
    }

    void publishPose(const Stamp& header_stamp, std::int64_t stamp) {
        const auto output = filter_->output();
        const bool gps_fresh = last_fix_used_ && stamp - *last_fix_used_ <= kGpsFreshNs;
        const bool mag_fresh = last_mag_used_ && stamp - *last_mag_used_ <= kMagFreshNs;
        const bool publish = output.ready && output.faults == 0 && gps_fresh && mag_fresh &&
            output.p_enu.allFinite() && output.rpy.allFinite() &&
            std::abs(output.t - seconds(stamp)) < 1e-6;
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
            "status=%u faults=0x%x gps=%s mag=%s publish=%s yaw=%+.1f deg rms=%.3f m",
            static_cast<unsigned>(output.status), static_cast<unsigned>(output.faults),
            gps_fresh ? "fresh" : "waiting", mag_fresh ? "fresh" : "waiting",
            publish ? "yes" : "no", output.rpy.z() * 180.0 / kPi, output.pos_rms_h);
        if (!publish) {
            return;
        }

        const auto& rpy = output.rpy;
        const Eigen::Quaterniond q = Eigen::AngleAxisd(rpy.z(), Eigen::Vector3d::UnitZ()) *
                                     Eigen::AngleAxisd(rpy.y(), Eigen::Vector3d::UnitY()) *
                                     Eigen::AngleAxisd(rpy.x(), Eigen::Vector3d::UnitX());
        Pose pose;
        pose.header.frame_id = "world";
        pose.header.stamp = header_stamp;
        pose.pose.position.x = output.p_enu.x();
        pose.pose.position.y = output.p_enu.y();
        pose.pose.position.z = output.p_enu.z();
        pose.pose.orientation.x = q.x();
        pose.pose.orientation.y = q.y();
        pose.pose.orientation.z = q.z();
        pose.pose.orientation.w = q.w();
        publisher_->publish(pose);
    }

    GeographicLib::LocalCartesian datum_;
    loc::Config config_;
    std::unique_ptr<loc::LiveLocalizer> filter_;
    std::optional<TruthSample> previous_truth_;
    std::optional<std::int64_t> last_imu_, last_fix_queued_, last_fix_used_, last_mag_used_;
    std::deque<Fix> fixes_;
    std::deque<Field> fields_;
    rclcpp::Publisher<Pose>::SharedPtr publisher_;
    rclcpp::Subscription<Imu>::SharedPtr imu_sub_;
    rclcpp::Subscription<Mag>::SharedPtr mag_sub_;
    rclcpp::Subscription<Pose>::SharedPtr truth_sub_;
};
}  // namespace

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SimLocalizationPose>());
    rclcpp::shutdown();
    return 0;
}
