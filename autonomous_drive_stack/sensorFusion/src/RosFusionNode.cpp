#include "sensorFusion/RosFusionNode.hpp"
#include "sensorFusion/Association.hpp"
#include "sensorFusion/IsaacSimCalibration.hpp"

#include <Eigen/Geometry>
#include <Eigen/LU>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iterator>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <vision_msgs/msg/detection3_d.hpp>

namespace mila::sensor_fusion
{
    namespace
    {
        using Marker = visualization_msgs::msg::Marker;
        using Markers = visualization_msgs::msg::MarkerArray;

        Markers newFootprintBatch(const builtin_interfaces::msg::Time& stamp)
        {
            Markers batch;
            Marker reset;
            reset.header.stamp = stamp;
            reset.header.frame_id = "world";
            reset.action = Marker::DELETEALL;
            batch.markers.push_back(std::move(reset));
            return batch;
        }

        void appendFootprint(Markers& batch, const std::vector<Eigen::Vector2d>& footprint, double floor_z)
        {
            Marker outline;
            outline.header = batch.markers.front().header;
            outline.ns = "mila_map_cone_footprints";
            outline.id = static_cast<std::int32_t>(batch.markers.size());
            outline.type = Marker::LINE_STRIP;
            outline.action = Marker::ADD;
            outline.pose.orientation.w = 1.0;
            outline.scale.x = 0.02;
            outline.color.r = 1.0F;
            outline.color.g = 0.65F;
            outline.color.a = 1.0F;
            outline.points.reserve(footprint.size() + 1);
            for (const auto& xy : footprint)
            {
                geometry_msgs::msg::Point p;
                p.x = xy.x();
                p.y = xy.y();
                p.z = floor_z;
                outline.points.push_back(p);
            }
            outline.points.push_back(outline.points.front());
            batch.markers.push_back(std::move(outline));
        }

        // Use the message's time domain, rather than the host wall clock.
        double stampSeconds(const builtin_interfaces::msg::Time &stamp)
        {
            return double(stamp.sec) + double(stamp.nanosec) * 1e-9;
        }
    } // namespace

    RosFusionNode::RosFusionNode(const rclcpp::NodeOptions &options)
        : Node("fusion_node", options)
    {
        const auto lidar_topic = declare_parameter<std::string>("lidar_topic", "/point_cloud");
        lidar_frame_ = declare_parameter<std::string>("lidar_frame", "Ouster");
        const auto cloud_reliability = declare_parameter<std::string>("cloud_reliability", "best_effort");
        const bool cloud_diagnostics = declare_parameter<bool>("cloud_diagnostics", false);
        auto cloud_qos = rclcpp::SensorDataQoS();
        if (cloud_reliability == "reliable")
        {
            cloud_qos.reliable();
        }
        else if (cloud_reliability != "best_effort")
        {
            throw std::invalid_argument("cloud_reliability must be best_effort or reliable");
        }
        const auto output_topic = declare_parameter<std::string>("output_topic", "/fusion/detections");
        max_time_difference_ = declare_parameter<double>("max_time_difference", 0.5);
        if (!std::isfinite(max_time_difference_) || max_time_difference_ < 0)
        {
            throw std::invalid_argument("max_time_difference must be finite and nonnegative");
        }
        association_options_.depth_tolerance = declare_parameter<double>("dimension_depth_tolerance", 0.5);
        const auto min_points = declare_parameter<int64_t>("min_dimension_points", 3);
        if (!std::isfinite(association_options_.depth_tolerance) ||
            association_options_.depth_tolerance < 0 || min_points < 3)
        {
            throw std::invalid_argument("dimension_depth_tolerance must be finite and nonnegative; min_dimension_points must be >= 3");
        }
        association_options_.min_dimension_points = static_cast<std::size_t>(min_points);
        fusion_publisher_ = create_publisher<vision_msgs::msg::Detection3DArray>(output_topic, 10);
        const auto scene = declare_parameter<std::string>("calibration_scene", "Prove_sim");
        if (scene != "Prove_sim" && scene != "Map")
        {
            throw std::invalid_argument("calibration_scene must be Prove_sim or Map");
        }
        const bool use_map = scene == "Map";
        map_cone_sparse_bounds_ = declare_parameter<bool>("map_cone_sparse_bounds", false);
        if (map_cone_sparse_bounds_ && !use_map)
        {
            throw std::invalid_argument("map_cone_sparse_bounds requires calibration_scene:=Map");
        }
        if (map_cone_sparse_bounds_)
        {
            RCLCPP_INFO(get_logger(), "Map cone sparse bounds enabled for simulation");
        }
        const auto map_bounds_file = declare_parameter<std::string>("map_unknown_bounds_file", "");
        const auto footprints_topic = declare_parameter<std::string>("map_unknown_footprints_topic", "");
        if (!footprints_topic.empty() && map_bounds_file.empty())
            throw std::invalid_argument("map_unknown_footprints_topic requires map_unknown_bounds_file");
        if (!map_bounds_file.empty())
        {
            if (!use_map)
                throw std::invalid_argument("map_unknown_bounds_file requires calibration_scene:=Map");
            enableMapUnknownBounds(map_bounds_file, output_topic);
        }
        if (!footprints_topic.empty())
        {
            // In footprint mode use the authored upright road cone's height.
            // Image and camera-plane padding are still applied by the clipper.
            map_ground_->min.z() = map_ground_->floor_z - kMapConeFloorToleranceM;
            map_ground_->max.z() = map_ground_->floor_z + kMapConeTopAboveFloorM;
            footprints_pub_ = create_publisher<Markers>(footprints_topic, 10);
            RCLCPP_INFO(get_logger(), "Publishing clipped Map cone footprints on %s",
                        footprints_topic.c_str());
        }
        const std::array<std::string, 3> names{"front", "left", "right"};
        for (std::size_t i = 0; i < cameras_.size(); ++i)
        {
            auto &camera = cameras_[i];
            const auto &name = names[i];
            camera.extrinsics = use_map
                                    ? isaacMapCameraExtrinsic(i)
                                    : isaacSimCameraExtrinsic(i);
            camera.detection_frame = declare_parameter<std::string>(
                name + ".detection_frame",
                use_map && name == "right" ? "Right" : std::string(isaacSimCameraFrames[i]));
            camera.min_detection_confidence = declare_parameter<double>(
                name + ".min_detection_confidence", 0.0);
            if (!std::isfinite(camera.min_detection_confidence) ||
                camera.min_detection_confidence < 0.0 || camera.min_detection_confidence > 1.0)
            {
                throw std::invalid_argument(name + ".min_detection_confidence must be in [0, 1]");
            }
            const auto detection_topic = declare_parameter<std::string>(
                name + ".detections_topic", "/detections/" + name);
            const auto info_topic = declare_parameter<std::string>(
                name + ".camera_info_topic", "/camera/" + name + "/camera_info");
            camera.subscription = create_subscription<vision_msgs::msg::Detection2DArray>(
                detection_topic, rclcpp::SensorDataQoS(),
                [this, i](vision_msgs::msg::Detection2DArray::ConstSharedPtr message)
                {
                    if (message->header.frame_id != cameras_[i].detection_frame)
                    {
                        RCLCPP_WARN(get_logger(), "Detection frame '%s' does not match calibrated frame '%s'",
                                    message->header.frame_id.c_str(), cameras_[i].detection_frame.c_str());
                        cameras_[i].detections.reset();
                        return;
                    }
                    cameras_[i].detections = std::move(message);
                });
            camera.camera_info = create_subscription<sensor_msgs::msg::CameraInfo>(
                info_topic, rclcpp::SensorDataQoS(),
                [this, i](const sensor_msgs::msg::CameraInfo &message)
                {
                    if (message.width == 0 || message.height == 0 ||
                        !std::isfinite(message.k[0]) || message.k[0] <= 0 ||
                        !std::isfinite(message.k[4]) || message.k[4] <= 0 ||
                        !std::isfinite(message.k[2]) || !std::isfinite(message.k[5]))
                    {
                        return;
                    }
                    cameras_[i].intrinsics = {message.k[0], message.k[4], message.k[2],
                                              message.k[5], static_cast<int>(message.width), static_cast<int>(message.height)};
                    cameras_[i].calibrated = true;
                });
        }
        point_cloud_ = create_subscription<sensor_msgs::msg::PointCloud2>(
            lidar_topic, cloud_qos,
            [this, cloud_diagnostics](const sensor_msgs::msg::PointCloud2 &cloud)
            {
                if (cloud_diagnostics)
                    onPointCloudWithDiagnostics(cloud);
                else
                    onPointCloud(cloud);
            });
        if (cloud_diagnostics)
        {
            cloud_diagnostics_timer_ = create_wall_timer(
                std::chrono::seconds(2), [this] { reportCloudDiagnostics(); });
        }
        RCLCPP_INFO(get_logger(), "Fusion: %s + camera detections -> %s",
                    lidar_topic.c_str(), output_topic.c_str());
        RCLCPP_INFO(get_logger(), "Cloud input: reliability=%s, diagnostics=%s",
                    cloud_reliability.c_str(), cloud_diagnostics ? "on" : "off");
    }

    void RosFusionNode::enableMapUnknownBounds(const std::string &filename, const std::string &output_topic)
    {
        std::ifstream input(filename);
        std::string version;
        int width, height;
        double resolution, origin_x, origin_y, meters_per_unit, floor_z;
        if (!(input >> version >> width >> height >> resolution >> origin_x >> origin_y >>
              meters_per_unit >> floor_z) || version != "MILA_WORLD_V1" ||
            width <= 0 || height <= 0 || !std::isfinite(resolution) || resolution <= 0.0 ||
            !std::isfinite(origin_x) || !std::isfinite(origin_y) ||
            !std::isfinite(floor_z) || !std::isfinite(meters_per_unit) || meters_per_unit <= 0.0)
            throw std::invalid_argument("Invalid Map world file: " + filename);

        const double inf = std::numeric_limits<double>::infinity();
        Eigen::Vector2d min_xy = Eigen::Vector2d::Constant(inf);
        Eigen::Vector2d max_xy = Eigen::Vector2d::Constant(-inf);
        for (int vertex = 0; vertex < 5; ++vertex)
        {
            Eigen::Vector2d point;
            if (!(input >> point.x() >> point.y()) || !point.allFinite())
                throw std::invalid_argument("Invalid Map floor polygon: " + filename);
            min_xy = min_xy.cwiseMin(point);
            max_xy = max_xy.cwiseMax(point);
        }
        MapGround map;
        auto &r = map.root_from_lidar.rotation;
        for (Eigen::Index row = 0; row < 3; ++row)
            for (Eigen::Index col = 0; col < 3; ++col)
                if (!(input >> r(row, col)))
                    throw std::invalid_argument("Invalid Map LiDAR rotation: " + filename);
        auto &t = map.root_from_lidar.translation;
        if (!(input >> t.x() >> t.y() >> t.z()) || !r.allFinite() || !t.allFinite() ||
            !(r.transpose() * r).isApprox(Eigen::Matrix3d::Identity(), 1e-6) ||
            std::abs(r.determinant() - 1.0) > 1e-6 || (min_xy.array() >= max_xy.array()).any())
            throw std::invalid_argument("Invalid Map LiDAR transform or polygon: " + filename);

        // A Map cone fits within 0.90 m in every direction. Pad the floor slab
        // and its boundary to cover the asset and pose uncertainty.
        map.min = Eigen::Vector3d(min_xy.x() - 1.10, min_xy.y() - 1.10, floor_z - 0.20);
        map.max = Eigen::Vector3d(max_xy.x() + 1.10, max_xy.y() + 1.10, floor_z + 1.10);
        map.floor_z = floor_z;
        map_ground_ = map;
        unknown_size_pub_ = create_publisher<vision_msgs::msg::Detection3DArray>(
            output_topic + "_unknown_size", 10);
        map_pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
            "/localization/pose", rclcpp::QoS(32).reliable(),
            [this](const geometry_msgs::msg::PoseStamped &message)
            {
                const auto &p = message.pose.position;
                const auto &q = message.pose.orientation;
                const Eigen::Vector3d position(p.x, p.y, p.z);
                const Eigen::Quaterniond orientation(q.w, q.x, q.y, q.z);
                const double norm = orientation.norm();
                if (message.header.frame_id != "world" || !position.allFinite() ||
                    !std::isfinite(norm) || norm < 1e-6)
                    return;
                const double stamp = stampSeconds(message.header.stamp);
                if (!map_lidar_poses_.empty() && stamp < map_lidar_poses_.back().first)
                    map_lidar_poses_.clear();
                if (!map_lidar_poses_.empty() && stamp == map_lidar_poses_.back().first)
                    map_lidar_poses_.pop_back();
                const Eigen::Matrix3d world_from_root = orientation.normalized().toRotationMatrix();
                const auto &mount = map_ground_->root_from_lidar;
                map_lidar_poses_.emplace_back(stamp, RigidTransform{
                    world_from_root * mount.rotation, position + world_from_root * mount.translation});
                while (stamp - map_lidar_poses_.front().first > 1.0)
                    map_lidar_poses_.pop_front();
            });
        RCLCPP_INFO(get_logger(), "Map cone frustum bounds enabled for simulation");
    }

    std::optional<RigidTransform> RosFusionNode::mapLidarPose(double stamp_s) const
    {
        auto nearest = std::lower_bound(map_lidar_poses_.begin(), map_lidar_poses_.end(), stamp_s,
            [](const auto &sample, double query) { return sample.first < query; });
        if (nearest != map_lidar_poses_.begin())
        {
            const auto before = std::prev(nearest);
            if (nearest == map_lidar_poses_.end() ||
                stamp_s - before->first < nearest->first - stamp_s)
                nearest = before;
        }
        if (nearest == map_lidar_poses_.end() || std::abs(nearest->first - stamp_s) > 0.05)
            return std::nullopt;
        return nearest->second;
    }

    void RosFusionNode::onPointCloudWithDiagnostics(const sensor_msgs::msg::PointCloud2 &cloud)
    {
        using Milliseconds = std::chrono::duration<double, std::milli>;
        const auto started = std::chrono::steady_clock::now();
        const double stamp_s = stampSeconds(cloud.header.stamp);
        if (clouds_received_ > 0)
        {
            max_receive_gap_ms_ = std::max(max_receive_gap_ms_,
                                           Milliseconds(started - last_cloud_received_).count());
            max_stamp_gap_ms_ = std::max(max_stamp_gap_ms_, (stamp_s - last_cloud_stamp_s_) * 1000.0);
        }
        last_cloud_received_ = started;
        last_cloud_stamp_s_ = stamp_s;
        ++clouds_received_;

        if (onPointCloud(cloud))
            ++arrays_published_;
        max_callback_ms_ = std::max(max_callback_ms_,
                                    Milliseconds(std::chrono::steady_clock::now() - started).count());
    }

    void RosFusionNode::reportCloudDiagnostics()
    {
        if (clouds_received_ == 0)
            return;

        using Milliseconds = std::chrono::duration<double, std::milli>;
        const auto since_receive = std::chrono::steady_clock::now() - last_cloud_received_;
        RCLCPP_INFO(get_logger(),
                    "Cloud counters: received=%zu published=%zu skipped=%zu "
                    "last_stamp_s=%.9f last_rx_age_ms=%.1f "
                    "interval_max_rx_gap_ms=%.1f interval_max_stamp_gap_ms=%.1f "
                    "interval_max_callback_ms=%.1f",
                    clouds_received_, arrays_published_, clouds_received_ - arrays_published_,
                    last_cloud_stamp_s_, Milliseconds(since_receive).count(),
                    max_receive_gap_ms_, max_stamp_gap_ms_, max_callback_ms_);
        max_receive_gap_ms_ = 0.0;
        max_stamp_gap_ms_ = 0.0;
        max_callback_ms_ = 0.0;
    }

    bool RosFusionNode::onPointCloud(const sensor_msgs::msg::PointCloud2 &cloud)
    {
        // Output positions remain in this frame; no map/base_link transform is applied.
        if (cloud.header.frame_id != lidar_frame_)
        {
            RCLCPP_WARN(get_logger(), "Cloud frame '%s' does not match calibrated LiDAR frame '%s'",
                        cloud.header.frame_id.c_str(), lidar_frame_.c_str());
            return false;
        }
        if (cloud.data.empty())
        {
            vision_msgs::msg::Detection3DArray empty;
            empty.header = cloud.header;
            if (footprints_pub_)
                footprints_pub_->publish(newFootprintBatch(cloud.header.stamp));
            fusion_publisher_->publish(empty);
            if (unknown_size_pub_)
                unknown_size_pub_->publish(empty);
            return true;
        }
        for (const auto *name : {"x", "y", "z"})
        {
            const bool valid = std::any_of(cloud.fields.begin(), cloud.fields.end(),
                                           [&](const auto &field)
                                           {
                                               return field.name == name &&
                                                      field.datatype == sensor_msgs::msg::PointField::FLOAT32 &&
                                                      field.count == 1 &&
                                                      static_cast<std::size_t>(field.offset) + sizeof(float) <= cloud.point_step;
                                           });
            if (!valid)
            {
                RCLCPP_WARN(get_logger(), "Cloud needs FLOAT32 x/y/z fields");
                return false;
            }
        }
        std::vector<Point3D> points;
        try
        {
            sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
            points.reserve(static_cast<std::size_t>(cloud.width) * cloud.height);
            for (; x != x.end(); ++x, ++y, ++z)
            {
                if (std::isfinite(*x) && std::isfinite(*y) && std::isfinite(*z))
                {
                    points.push_back({*x, *y, *z});
                }
            }
        }
        catch (const std::runtime_error &error)
        {
            RCLCPP_WARN(get_logger(), "Cannot read cloud XYZ: %s", error.what());
            return false;
        }

        vision_msgs::msg::Detection3DArray output;
        output.header = cloud.header;
        vision_msgs::msg::Detection3DArray unknown_size;
        unknown_size.header = cloud.header;
        Markers footprint_batch;
        if (footprints_pub_)
            footprint_batch = newFootprintBatch(cloud.header.stamp);
        std::size_t bounded = 0;
        std::size_t ground_contact = 0;
        std::size_t outside_map = 0;
        std::optional<RigidTransform> world_to_lidar;
        if (map_ground_)
        {
            if (const auto pose = mapLidarPose(stampSeconds(cloud.header.stamp)))
                world_to_lidar = RigidTransform{
                    pose->rotation.transpose(), -pose->rotation.transpose() * pose->translation};
        }
        for (const auto &camera : cameras_)
        {
            if (!camera.calibrated || !camera.detections || std::abs(stampSeconds(cloud.header.stamp) - stampSeconds(camera.detections->header.stamp)) > max_time_difference_)
            {
                continue;
            }
            const auto projected = projectCloud(points, camera.intrinsics, camera.extrinsics);
            std::optional<RigidTransform> world_to_camera;
            if (world_to_lidar)
            {
                if (const auto pose = mapLidarPose(stampSeconds(camera.detections->header.stamp)))
                {
                    const Eigen::Matrix3d rotation = camera.extrinsics.rotation * pose->rotation.transpose();
                    world_to_camera = RigidTransform{
                        rotation, camera.extrinsics.translation - rotation * pose->translation};
                }
            }
            for (const auto &detection : camera.detections->detections)
            {
                if (detection.results.empty())
                    continue;
                const auto &hypothesis = detection.results.front().hypothesis;
                if (camera.min_detection_confidence > 0.0 &&
                    (!std::isfinite(hypothesis.score) || hypothesis.score < camera.min_detection_confidence))
                    continue;

                Detection2D box{};
                box.xmin = detection.bbox.center.position.x - detection.bbox.size_x / 2;
                box.xmax = detection.bbox.center.position.x + detection.bbox.size_x / 2;
                box.ymin = detection.bbox.center.position.y - detection.bbox.size_y / 2;
                box.ymax = detection.bbox.center.position.y + detection.bbox.size_y / 2;
                const bool map_cone = map_cone_sparse_bounds_ &&
                    hypothesis.class_id == "yellow_cone";
                const auto association = map_cone
                    ? associateMapConeDetection(box, projected, association_options_)
                    : associateDetection(box, projected, association_options_);
                if (!association)
                    continue;

                vision_msgs::msg::Detection3D fused;
                fused.header = cloud.header;
                fused.bbox.center.position.x = association->position.x;
                fused.bbox.center.position.y = association->position.y;
                fused.bbox.center.position.z = association->position.z;
                fused.bbox.center.orientation.w = 1.0;
                if (association->bounds)
                {
                    fused.bbox.size.x = association->bounds->size.x;
                    fused.bbox.size.y = association->bounds->size.y;
                    fused.bbox.size.z = association->bounds->size.z;
                }
                // Insufficient points: retain the seed position and zero (unknown) size.
                fused.results = detection.results;
                for (auto &result : fused.results)
                {
                    result.pose.pose = fused.bbox.center;
                }
                const auto& size = fused.bbox.size;
                const bool usable_size = std::isfinite(size.x) && size.x > 0.0 &&
                                         std::isfinite(size.y) && size.y > 0.0 &&
                                         std::isfinite(size.z) && size.z > 0.0;
                if (unknown_size_pub_ && !usable_size)
                {
                    unknown_size.detections.push_back(fused);
                    const bool map_cone_class = hypothesis.class_id == "yellow_cone" ||
                        (footprints_pub_ && hypothesis.class_id == "blue_cone");
                    if (map_cone_class && world_to_camera && world_to_lidar)
                    {
                        if (footprints_pub_)
                        {
                            const auto& seed = association->position;
                            const Eigen::Vector3d seed_world = world_to_lidar->rotation.transpose() *
                                (Eigen::Vector3d(seed.x, seed.y, seed.z) - world_to_lidar->translation);
                            const auto footprint = boundMapConeGroundContact(
                                box, camera.intrinsics, *world_to_camera, *world_to_lidar,
                                map_ground_->min, map_ground_->max, map_ground_->floor_z, seed_world);
                            if (!footprint.empty())
                            {
                                appendFootprint(footprint_batch, footprint, map_ground_->floor_z);
                                ++ground_contact;
                                ++bounded;
                                continue;
                            }
                        }
                        const auto envelope = boundMapConeFrustum(
                            box, camera.intrinsics, *world_to_camera, *world_to_lidar,
                            map_ground_->min, map_ground_->max);
                        if (envelope.outside_map)
                        {
                            ++outside_map;
                            continue;
                        }
                        if (footprints_pub_ && !envelope.footprint.empty())
                        {
                            appendFootprint(footprint_batch, envelope.footprint, map_ground_->floor_z);
                            ++bounded;
                            continue;
                        }
                        if (!footprints_pub_ && envelope.bounds)
                        {
                            ++bounded;
                            const auto &bounds = *envelope.bounds;
                            fused.bbox.center.position.x = bounds.center.x;
                            fused.bbox.center.position.y = bounds.center.y;
                            fused.bbox.center.position.z = bounds.center.z;
                            fused.bbox.size.x = bounds.size.x;
                            fused.bbox.size.y = bounds.size.y;
                            fused.bbox.size.z = bounds.size.z;
                            for (auto &result : fused.results)
                                result.pose.pose = fused.bbox.center;
                        }
                    }
                }
                output.detections.push_back(std::move(fused));
            }
        }
        // Empty arrays clear the previous frame; this stream contains no persistent tracks.
        if (footprints_pub_)
            footprints_pub_->publish(footprint_batch);
        fusion_publisher_->publish(output);
        if (unknown_size_pub_)
        {
            unknown_size_pub_->publish(unknown_size);
            if (!unknown_size.detections.empty())
                RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
                    "Unknown-size batch: bounded=%zu ground_contact=%zu outside_map=%zu unresolved=%zu",
                    bounded, ground_contact, outside_map, unknown_size.detections.size() - bounded - outside_map);
        }
        return true;
    }
} // namespace mila::sensor_fusion
